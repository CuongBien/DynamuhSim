"""Collect, inspect, verify and merge native episode shards from a frozen plan."""

import argparse
import json
import multiprocessing
import os
import subprocess
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from pathlib import Path
from tempfile import mkdtemp
from uuid import uuid4

from narrow_nav.dataset.collection_plan import CollectionPlan, read_catalog
from narrow_nav.dataset.collection_runner import (
    ROOT,
    collect_family,
    collection_profile,
    verify_family,
)
from narrow_nav.dataset.collection_store import CollectionStore, _durable_json, lock
from narrow_nav.dataset.episode_archive import read_json
from narrow_nav.evaluation.scenario_cards import fingerprint

_WORKER = None


@lru_cache(maxsize=1)
def _catalog(path):
    return read_catalog(path, repo=ROOT)


def _worker_setup(catalog_path, plan, output, scratch, platform_id, phase, natural_only, retries):
    global _WORKER
    _WORKER = (catalog_path, plan, output, scratch, platform_id, phase, natural_only, retries)


def _one_family(family):
    catalog_path, plan, output, scratch, platform_id, phase, natural_only, retries = _WORKER
    store = CollectionStore(output, plan)
    family_id = family.family_id
    with store.attempt_lock(family_id):
        if complete := store.completed(family_id, verify=True):
            return {"family_id": family_id, "state": "COMPLETED", "attempt_id": complete["attempt_id"], "reused": True}
        last = store.status(family_id)
        if last["state"] in ("RUNNING", "VALIDATING", "RECORDED"):
            store.state(family_id, "INTERRUPTED", previous=last, reason="attempt lock released without a marker")
        record = plan.read(family)
        for _ in range(retries + 1):
            attempt = fingerprint((family_id, uuid4().hex))
            stage = Path(mkdtemp(prefix=f"{attempt}.", dir=scratch))
            store.state(family_id, "RUNNING", attempt_id=attempt, scratch=str(stage))
            try:
                catalog, _ = _catalog(catalog_path)
                collect_family(record, catalog, stage / "archive", scope=plan.scope,
                               platform_id=platform_id, phase=phase, natural_only=natural_only)
                store.state(family_id, "RECORDED", attempt_id=attempt, scratch=str(stage))
                store.state(family_id, "VALIDATING", attempt_id=attempt, scratch=str(stage))
                store.publish(stage / "archive", attempt)
                # Keep quarantined prefixes, remove only verified empty scratch directories.
                if not any(stage.iterdir()):
                    stage.rmdir()
                return {"family_id": family_id, "state": "COMPLETED", "attempt_id": attempt, "reused": False}
            except (Exception, KeyboardInterrupt) as exc:
                failure = {"family_id": family_id, "attempt_id": attempt,
                           "reason": f"{type(exc).__name__}: {exc}", "scratch": str(stage)}
                status = "INTERRUPTED" if isinstance(exc, KeyboardInterrupt) else "FAILED"
                store.state(family_id, status, **{k: v for k, v in failure.items() if k != "family_id"})
                if isinstance(exc, KeyboardInterrupt):
                    raise
        return {"state": "FAILED", **failure}


def _inclusive_range(text):
    try:
        first, last = map(int, text.split(":"))
        if first >= 1 and last >= first:
            return first, last
    except ValueError:
        pass
    raise argparse.ArgumentTypeError("expected an inclusive one-based range START:STOP")


def _scope(args, plan):
    selected = []
    train = 0
    for family in plan.families:
        if family.split == "train":
            train += 1
            if args.train_size is not None and train > args.train_size:
                continue
        if not args.split or family.split in args.split:
            selected.append(family)
    if args.train_size is not None and args.train_size not in plan.header.get("train_nested_sizes", []):
        raise ValueError("train size is outside the plan's declared nested prefixes")
    if args.split and set(args.split) - plan.counts().keys():
        raise ValueError("requested split is absent from the plan")
    return selected


def _select(args, scope, store):
    remote = CollectionStore(args.completed_from, store.plan) if args.completed_from else None
    if args.range:
        first, last = args.range
        if last > len(store.plan.families):
            raise ValueError("range exceeds plan size")
        candidates = [family for family in scope if first <= family.index <= last]
        if remote is not None:
            candidates = [family for family in candidates if remote.completed(family.family_id, verify=True) is None]
    elif args.count is not None or args.target_total is not None:
        candidates, done = [], 0
        for family in scope:
            if store.completed(family.family_id, verify=True) is not None or (
                remote and remote.completed(family.family_id, verify=True) is not None
            ):
                done += 1
            else:
                candidates.append(family)
        needed = args.count if args.count is not None else max(0, args.target_total - done)
        if not 0 <= needed <= len(candidates):
            raise ValueError("requested count exceeds the remaining scope")
        return candidates[:needed]
    else:
        raise ValueError("a range, count or target total is required")
    return candidates


def _reservation(path, plan, platform_id, selected):
    grant = read_json(path)
    expected = {k: v for k, v in grant.items() if k != "reservation_sha256"}
    if (fingerprint(expected) != grant["reservation_sha256"] or grant["scope"] != plan.scope
            or grant["platform"] != platform_id):
        raise ValueError("reservation does not belong to this plan and platform")
    allowed = set(grant["family_ids"])
    if any(f.family_id not in allowed for f in selected):
        raise ValueError("selected episode falls outside the coordinator reservation")


def _reserve(args, plan, store, scope):
    first, last = args.range
    if last > len(plan.families):
        raise ValueError("reservation exceeds the plan")
    selected = [f for f in scope if first <= f.index <= last]
    if not selected:
        raise ValueError("reservation is empty")
    directory = store.path / "reservations"
    directory.mkdir(parents=True, exist_ok=True)
    with lock(store.path / "locks" / "reservation.lock"):
        families = {f.family_id for f in selected}
        for grant in directory.glob("*.json"):
            if families.intersection(read_json(grant)["family_ids"]):
                raise ValueError(f"assignment overlaps {grant.name}")
        store.lock_splits({family.split for family in selected}, args.platform)
        result = {"schema_version": 1, "scope": plan.scope, "platform": args.platform,
                  "range": [first, last], "family_ids": sorted(families)}
        result["reservation_sha256"] = fingerprint(result)
        path = directory / f"{result['reservation_sha256']}.json"
        _durable_json(path, result, exclusive=True)
    return {"reservation": str(path), "families": len(selected)}


def _collect(args, plan, store, scope):
    selected = _select(args, scope, store)
    if args.reservation:
        _reservation(args.reservation, plan, args.platform, selected)
    elif args.platform == "colab" and not args.single_writer:
        raise ValueError("Colab needs a reservation or an explicitly single-writer run")
    if args.dry_run:
        return {**plan.scope, "families": len(selected), "indices": [f.index for f in selected],
                "split_counts": dict(Counter(f.split for f in selected))}
    if any(os.environ.get(key) != "1" for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS")):
        raise ValueError("set OPENBLAS_NUM_THREADS=1 and OMP_NUM_THREADS=1")
    if any(key in os.environ for key in ("DISPLAY", "WAYLAND_DISPLAY")):
        raise ValueError("native collection runs headless")
    if args.platform == "colab":
        if args.runtime_proof is None:
            raise ValueError("Colab collection requires D19-EXEC evidence")
        proof = read_json(args.runtime_proof)
        head = subprocess.check_output(("git", "rev-parse", "HEAD"), cwd=ROOT, text=True).strip()
        if not (proof.get("platform_claim") == "colab" and proof.get("status") in (
            "PASS_COLAB_FIXTURES", "COLAB_FIXTURES_PASS_PARITY_PENDING"
        ) and proof.get("git_commit") == head and proof.get("git_dirty") is False):
            raise ValueError("Colab D19-EXEC proof is not a passing runtime verdict")
    if args.completed_from:
        remote_lock = args.completed_from / "platform_locks.json"
        if remote_lock.is_file():
            remote_platforms = read_json(remote_lock)
            if any(remote_platforms.get(family.split, args.platform) != args.platform for family in selected):
                raise ValueError("the durable destination has a split locked to another platform")
    profile = collection_profile(args.phase, natural_only=args.natural_only)
    store.init(profile)
    store.lock_splits({family.split for family in selected}, args.platform)
    scratch = args.scratch or args.output / "scratch"
    scratch.mkdir(parents=True, exist_ok=True)
    init = (args.catalog, plan, args.output, scratch, args.platform, args.phase, args.natural_only, args.retries)
    jobs = []
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=multiprocessing.get_context("spawn"),
                             initializer=_worker_setup, initargs=init) as pool:
        for result in pool.map(_one_family, selected):
            jobs.append(result)
            print(json.dumps(result, sort_keys=True), file=os.sys.stderr, flush=True)
    return {"families": len(jobs), "states": dict(Counter(row["state"] for row in jobs)), "attempts": jobs}


def _status(args, store, scope, *, verify):
    rows = {family.index: store.status(family.family_id, verify=verify) for family in scope}
    if verify and args.deep:
        for family in scope:
            if rows[family.index]["state"] == "COMPLETED":
                descriptor = store.completed(family.family_id)
                verify_family(store.archive(descriptor))
    return {"plan": store.plan.scope, "states": dict(Counter(row["state"] for row in rows.values())),
            "completed": [index for index, row in rows.items() if row["state"] == "COMPLETED"],
            "issues": {index: row for index, row in rows.items() if row["state"] not in ("COMPLETED", "PENDING")}}


def _trace_index(destination, store, scope):
    destination.parent.mkdir(parents=True, exist_ok=True)
    rows = 0
    with destination.open("x", encoding="utf-8") as stream:
        for family in scope:
            descriptor = store.completed(family.family_id, verify=True)
            if (descriptor is None or descriptor["metadata"]["phase"] != "pilot"
                    or descriptor["metadata"]["collection_mode"] != "family"):
                continue
            meta = descriptor["metadata"]
            for chunk in meta["trace_chunks"]:
                context = {key: meta[key] for key in ("split", "backend", "scenario_card_id", "branch_family_id")}
                path = store.archive(descriptor) / chunk["path"]
                stream.write(json.dumps({"trace_dir": str(path.resolve()), **context}, sort_keys=True) + "\n")
                rows += 1
    return {"traces": rows, "index": str(destination)}



def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="command", required=True)
    for command in ("collect", "status", "verify", "merge", "reserve", "snapshot", "trace-index"):
        sub = actions.add_parser(command)
        sub.add_argument("--catalog", type=Path, required=True)
        sub.add_argument("--plan", type=Path, required=True)
        sub.add_argument("--output", type=Path, required=True)
        sub.add_argument("--split", action="append")
        sub.add_argument("--train-size", type=int)
        if command == "collect":
            mode = sub.add_mutually_exclusive_group(required=True)
            mode.add_argument("--range", type=_inclusive_range)
            mode.add_argument("--count", type=int)
            mode.add_argument("--target-total", type=int)
            sub.add_argument("--scratch", type=Path)
            sub.add_argument("--completed-from", type=Path)
            sub.add_argument("--platform", choices=("local", "colab"), required=True)
            sub.add_argument("--phase", choices=("pilot", "production"), required=True)
            sub.add_argument("--reservation", type=Path)
            sub.add_argument("--single-writer", action="store_true")
            sub.add_argument("--runtime-proof", type=Path)
            sub.add_argument("--workers", type=int, default=1, choices=range(1, 5))
            sub.add_argument("--retries", type=int, default=0)
            sub.add_argument("--natural-only", action="store_true")
            sub.add_argument("--dry-run", action="store_true")
        elif command == "verify":
            sub.add_argument("--deep", action="store_true")
        elif command == "merge":
            sub.add_argument("--source", type=Path, required=True)
        elif command == "reserve":
            sub.add_argument("--range", type=_inclusive_range, required=True)
            sub.add_argument("--platform", choices=("local", "colab"), required=True)
        elif command == "trace-index":
            sub.add_argument("--trace-index", type=Path, required=True)
        elif command == "snapshot":
            sub.add_argument("--snapshot", type=Path, required=True)
            sub.add_argument("--previous", type=Path)
    args = parser.parse_args(argv)
    try:
        catalog, release = _catalog(args.catalog)
        plan = CollectionPlan(args.plan, catalog, release)
        store = CollectionStore(args.output, plan)
        scope = _scope(args, plan)
        if args.command == "collect":
            if args.retries < 0 or args.count is not None and args.count < 1 or (
                args.target_total is not None and args.target_total < 0
            ):
                raise ValueError("invalid retry, count or target")
            if args.natural_only and args.phase != "pilot":
                raise ValueError("natural-only archives are limited to smoke storage")
            result = _collect(args, plan, store, scope)
        elif args.command in ("status", "verify"):
            result = _status(args, store, scope, verify=args.command == "verify")
        elif args.command == "merge":
            if args.source.resolve() == args.output.resolve():
                raise ValueError("source and destination stores must differ")
            result = {"merged": store.merge(CollectionStore(args.source, plan))}
        elif args.command == "reserve":
            result = _reserve(args, plan, store, scope)
        elif args.command == "trace-index":
            result = _trace_index(args.trace_index, store, scope)
        else:
            result = store.snapshot(args.snapshot, previous=args.previous)
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(2, f"{exc}\n")
    print(json.dumps(result, sort_keys=True, indent=2))
    return int(bool(result.get("states", {}).get("FAILED") or result.get("states", {}).get("CORRUPTED")))


if __name__ == "__main__":
    raise SystemExit(main())
