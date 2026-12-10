"""Collect, inspect, verify and merge native episode shards from a frozen plan."""

import argparse
import json
import multiprocessing
import os
import shutil
import subprocess
import sys
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from pathlib import Path
from tempfile import mkdtemp
from uuid import uuid4

from narrow_nav.dataset.collection_assignment import (
    Assignment,
    build_assignment,
    check_collector,
    load_assignment_config,
)
from narrow_nav.dataset.collection_batches import (
    claim_batch,
    confirm_uploaded,
    drop_merged,
    import_batch,
    pack_batch,
)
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
# Researcher 2026-12-09: up to 12 worker processes on a laptop, 11 on Colab.
MAX_WORKERS = {"local": 12, "colab": 11}


@lru_cache(maxsize=1)
def _catalog(path):
    return read_catalog(path, repo=ROOT)


def _worker_setup(catalog_path, plan, output, scratch, platform_id, phase, natural_only, retries,
                  machine_id=None, min_free_gb=0.0):
    global _WORKER
    _WORKER = (catalog_path, plan, output, scratch, platform_id, phase, natural_only, retries,
               machine_id, min_free_gb)


def _wait_for_disk(path, min_free_gb):
    """Pause (researcher 2026-12-09) while the disk holding ``path`` has < ``min_free_gb``."""
    told = None
    while min_free_gb and shutil.disk_usage(path).free < min_free_gb * 1024**3:
        if told is None or time.monotonic() - told > 300:
            free = shutil.disk_usage(path).free / 1024**3
            print(json.dumps({"state": "PAUSED_DISK", "free_gb": round(free, 1), "min_free_gb": min_free_gb,
                              "message": f"Ổ chỉ còn {free:.1f} GB trống (< {min_free_gb} GB): tạm dừng thu. "
                                         "Upload các tệp tar trong outbox rồi chạy confirm-uploaded <lô>."},
                             ensure_ascii=False), file=sys.stderr, flush=True)
            told = time.monotonic()
        time.sleep(30)


def _one_family(family):
    (catalog_path, plan, output, scratch, platform_id, phase, natural_only, retries,
     machine_id, min_free_gb) = _WORKER
    store = CollectionStore(output, plan)
    family_id = family.family_id
    with store.attempt_lock(family_id):
        if complete := store.completed(family_id, verify=True):
            return {"family_id": family_id, "state": "COMPLETED", "attempt_id": complete["attempt_id"], "reused": True}
        if store.offloaded(family_id) is not None:
            return {"family_id": family_id, "state": "OFFLOADED", "reused": True}
        _wait_for_disk(output, min_free_gb)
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
                               platform_id=platform_id, phase=phase, natural_only=natural_only,
                               machine_id=machine_id)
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
        candidates = [family for family in scope if first <= family.index <= last
                      and store.offloaded(family.family_id) is None]
        if remote is not None:
            candidates = [family for family in candidates if remote.completed(family.family_id, verify=True) is None]
    elif args.count is not None or args.target_total is not None:
        candidates, done = [], 0
        for family in scope:
            if store.completed(family.family_id, verify=True) is not None or store.offloaded(family.family_id) or (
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
    if not 1 <= args.workers <= MAX_WORKERS[args.platform]:
        raise ValueError(f"{args.platform} collection uses 1-{MAX_WORKERS[args.platform]} workers")
    if args.phase == "production" and not (args.machine and args.assignment):
        raise ValueError("production collection needs --machine (collector name) and --assignment")
    if bool(args.machine) != bool(args.assignment) or (args.assignment and args.reservation):
        raise ValueError("use --machine with --assignment, or a legacy --reservation")
    selected = _select(args, scope, store)
    assignment = None
    if args.assignment:
        check_collector(args.machine)
        assignment = Assignment.read(args.assignment, plan)
        assignment.check(selected)
    elif args.reservation:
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
    if args.completed_from and assignment is None:
        remote_lock = args.completed_from / "platform_locks.json"
        if remote_lock.is_file():
            remote_platforms = read_json(remote_lock)
            if any(remote_platforms.get(family.split, args.platform) != args.platform for family in selected):
                raise ValueError("the durable destination has a split locked to another platform")
    profile = collection_profile(args.phase, natural_only=args.natural_only)
    store.init(profile)
    if assignment is not None:
        store.pin_assignment(assignment)
    else:
        store.lock_splits({family.split for family in selected}, args.platform)
    scratch = args.scratch or args.output / "scratch"
    scratch.mkdir(parents=True, exist_ok=True)
    init = (args.catalog, plan, args.output, scratch, args.platform, args.phase, args.natural_only, args.retries,
            args.machine, args.min_free_gb)
    jobs = []
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=multiprocessing.get_context("spawn"),
                             initializer=_worker_setup, initargs=init) as pool:
        for result in pool.map(_one_family, selected):
            jobs.append(result)
            print(json.dumps(result, sort_keys=True), file=os.sys.stderr, flush=True)
    return {"families": len(jobs), "states": dict(Counter(row["state"] for row in jobs)), "attempts": jobs}


def _status(args, store, scope, *, verify):
    if getattr(args, "range", None):
        first, last = args.range
        scope = [family for family in scope if first <= family.index <= last]
    rows = {family.index: store.status(family.family_id, verify=verify) for family in scope}
    if verify and args.deep:
        for family in scope:
            if rows[family.index]["state"] == "COMPLETED":
                descriptor = store.completed(family.family_id)
                verify_family(store.archive(descriptor))
    return {"plan": store.plan.scope, "states": dict(Counter(row["state"] for row in rows.values())),
            "completed": [index for index, row in rows.items() if row["state"] == "COMPLETED"],
            "offloaded": [index for index, row in rows.items() if row["state"] == "OFFLOADED"],
            "issues": {index: row for index, row in rows.items()
                       if row["state"] not in ("COMPLETED", "OFFLOADED", "PENDING")}}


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
    for command in ("collect", "status", "verify", "merge", "reserve", "snapshot", "trace-index",
                    "assign", "pack", "confirm-uploaded", "import-batch", "drop-merged", "claim"):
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
            sub.add_argument("--workers", type=int, default=1, choices=range(1, max(MAX_WORKERS.values()) + 1))
            sub.add_argument("--machine", help="collector name recorded in every episode (e.g. colab_an_1)")
            sub.add_argument("--assignment", type=Path, help="sealed assigned.json")
            sub.add_argument("--min-free-gb", type=float, default=0.0,
                             help="pause new families while the output disk has less free space")
            sub.add_argument("--retries", type=int, default=0)
            sub.add_argument("--natural-only", action="store_true")
            sub.add_argument("--dry-run", action="store_true")
        elif command in ("verify", "status"):
            sub.add_argument("--range", type=_inclusive_range, help="only this batch of plan indices")
            if command == "verify":
                sub.add_argument("--deep", action="store_true")
        elif command == "merge":
            sub.add_argument("--source", type=Path, required=True)
            sub.add_argument("--range", type=_inclusive_range, help="only families of these plan indices")
        elif command == "assign":
            sub.add_argument("--config", type=Path, required=True)
            sub.add_argument("--assignment", type=Path, required=True, help="assigned.json to write")
        elif command in ("pack", "confirm-uploaded"):
            sub.add_argument("batch")
            sub.add_argument("--assignment", type=Path, required=True)
            sub.add_argument("--outbox", type=Path, required=True)
            if command == "confirm-uploaded":
                sub.add_argument("--sha256", required=True,
                                 help="SHA-256 of the uploaded tar (from its .sha256 file)")
                sub.add_argument("--drive-copy", type=Path, help="optional local path of the uploaded copy")
        elif command == "claim":
            sub.add_argument("batch")
            sub.add_argument("--assignment", type=Path, required=True)
            sub.add_argument("--claims", type=Path, required=True, help="claims directory, e.g. <Drive>/collection/claims")
            sub.add_argument("--holder", required=True, help="collector name")
            sub.add_argument("--lease-hours", type=float, required=True)
            sub.add_argument("--settle-s", type=float, default=0.0)
            sub.add_argument("--done", action="store_true", help="mark the batch finished")
        elif command == "drop-merged":
            sub.add_argument("--source", type=Path, required=True, help="local store whose merged shards are removed")
            sub.add_argument("--range", type=_inclusive_range, required=True)
        elif command == "import-batch":
            sub.add_argument("--tar", type=Path, required=True)
            sub.add_argument("--assignment", type=Path)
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
            refused = []
            merged = store.merge(CollectionStore(args.source, plan), index_range=args.range, refused=refused)
            result = {"merged": merged, "refused_duplicates": refused}
        elif args.command == "assign":
            sealed = build_assignment(plan, load_assignment_config(args.config))
            args.assignment.parent.mkdir(parents=True, exist_ok=True)
            with args.assignment.open("x", encoding="utf-8") as stream:
                json.dump(sealed, stream, sort_keys=True, indent=1)
                stream.write("\n")
            result = {"assignment": str(args.assignment), "assignment_sha256": sealed["assignment_sha256"],
                      "milestone": sealed["milestone"],
                      "batches": {b["batch"]: {"families": b["families"], "ranges": b["ranges"]} for b in sealed["batches"]}}
        elif args.command == "pack":
            record = pack_batch(store, Assignment.read(args.assignment, plan), args.batch, args.outbox)
            result = {k: record[k] for k in ("batch", "state", "families", "tar", "tar_sha256", "tar_bytes")}
        elif args.command == "confirm-uploaded":
            Assignment.read(args.assignment, plan).batch(args.batch)
            record = confirm_uploaded(store, args.batch, args.outbox, sha256=args.sha256, drive_copy=args.drive_copy)
            result = {k: record.get(k) for k in ("batch", "state", "families", "tar_sha256", "confirmed_at")}
        elif args.command == "claim":
            Assignment.read(args.assignment, plan).batch(args.batch)
            result = claim_batch(args.claims, args.batch, check_collector(args.holder),
                                 lease_hours=args.lease_hours, done=args.done, settle_s=args.settle_s)
        elif args.command == "drop-merged":
            if args.source.resolve() == args.output.resolve():
                raise ValueError("source and destination stores must differ")
            result = drop_merged(store, CollectionStore(args.source, plan), args.range)
        elif args.command == "import-batch":
            assignment = Assignment.read(args.assignment, plan) if args.assignment else None
            result = import_batch(store, args.tar, assignment=assignment)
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
