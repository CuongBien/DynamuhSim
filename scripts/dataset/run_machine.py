"""Collect every batch assigned to one laptop, packing each finished batch for manual upload.

Researcher decision 2026-12-09: a laptop collects its batches (400 families) into a local store;
each finished batch is verified (only its own plan indices), packed into
``<outbox>/<batch>.tar`` with ``.tar.sha256``, and collection goes on with the next batch without
waiting. While the store's disk has less than ``--min-free-gb`` free, new families wait (the
researcher uploads the tars, then runs ``collect confirm-uploaded <batch>``). The runner is
restartable: a COMPLETED family is reused, an OFFLOADED family is skipped, a packed batch is not
packed twice.

    python -m scripts.dataset.run_machine --machine laptop_tv1 --assignment assigned.json \\
        --catalog data/catalogs/p1/v5/catalog.json --plan runs/dataset_v1/inputs/plan_p1_v8.jsonl \\
        --store runs/collection/store --outbox runs/collection/outbox --workers 12
"""

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

from narrow_nav.dataset.collection_assignment import Assignment
from narrow_nav.dataset.collection_batches import batch_state
from narrow_nav.dataset.collection_plan import CollectionPlan, read_catalog
from narrow_nav.dataset.collection_runner import ROOT
from narrow_nav.dataset.collection_store import CollectionStore


def _cli(args, action, *flags):
    command = [sys.executable, "-m", "scripts.dataset.collect", action, "--catalog", str(args.catalog),
               "--plan", str(args.plan), "--output", str(args.store), *map(str, flags)]
    done = subprocess.run(command, check=False, cwd=ROOT, text=True, stdout=subprocess.PIPE)
    if done.returncode not in (0, 1):
        raise SystemExit(f"{action} failed with exit code {done.returncode}")
    return json.loads(done.stdout), done.returncode


def _log(**fields):
    print(json.dumps({"t": time.strftime("%Y-%m-%dT%H:%M:%S"), **fields}, ensure_ascii=False), flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--machine", required=True)
    parser.add_argument("--assignment", type=Path, required=True)
    parser.add_argument("--catalog", type=Path, required=True)
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--store", type=Path, required=True)
    parser.add_argument("--outbox", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=12)
    parser.add_argument("--min-free-gb", type=float, default=20.0)
    parser.add_argument("--retries", type=int, default=1, help="retries of a failed attempt (D18: infrastructure only)")
    args = parser.parse_args(argv)
    catalog, release = read_catalog(args.catalog, repo=ROOT)
    plan = CollectionPlan(args.plan, catalog, release)
    assignment = Assignment.read(args.assignment, plan)
    machine = assignment.machine(args.machine)
    if machine["platform"] != "local":
        parser.error(f"{args.machine} is a {machine['platform']} machine; use the Colab notebook")
    store = CollectionStore(args.store, plan)
    for batch in machine["batches"]:
        name = batch["batch"]
        state = batch_state(store, name)
        if state is not None:
            _log(batch=name, state=state["state"], skipped=True)
            continue
        _log(batch=name, state="COLLECTING", families=batch["families"], ranges=batch["ranges"])
        for first, last in batch["ranges"]:
            result, _ = _cli(args, "collect", "--platform", "local", "--phase", "production",
                             "--machine", args.machine, "--assignment", args.assignment,
                             "--workers", args.workers, "--retries", args.retries,
                             "--min-free-gb", args.min_free_gb, "--range", f"{first}:{last}")
            _log(batch=name, range=[first, last], states=result.get("states"))
        issues = {}
        for first, last in batch["ranges"]:
            checked, _ = _cli(args, "verify", "--range", f"{first}:{last}")
            issues.update(checked["issues"])
        if issues:
            _log(batch=name, state="NOT_PACKED", issues=issues,
                 message="Lô có family lỗi; dừng để xử lý theo D18 (chỉ thu lại lỗi hạ tầng).")
            return 1
        packed, _ = _cli(args, "pack", name, "--assignment", args.assignment, "--outbox", args.outbox)
        _log(batch=name, state="PACKED", tar=str(args.outbox / packed["tar"]), sha256=packed["tar_sha256"],
             message=f"Upload {packed['tar']} và {packed['tar']}.sha256 lên Drive, rồi chạy "
                     f"collect confirm-uploaded {name} --sha256 {packed['tar_sha256']}")
    _log(machine=args.machine, state="ALL_BATCHES_PACKED_OR_CONFIRMED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
