"""Collect chosen batches on a laptop, packing each finished batch for manual upload.

Researcher decisions 2026-12-09/10: any collector may collect any batch of the milestone; only
overlap matters. The laptop claims each batch it starts (``<outbox>/claims/<batch>.json``, long
lease); upload that small file to ``MyDrive/DynamuhSim/collection/claims/`` so Colab sessions
skip the batch. Each finished batch is verified (only its own plan indices), packed into
``<outbox>/<batch>.tar`` with ``.tar.sha256``, and collection goes on with the next batch without
waiting. While the store's disk has less than ``--min-free-gb`` free, new families wait (upload the
tars, then run ``collect confirm-uploaded <batch>``). Restartable: a COMPLETED family is reused,
an OFFLOADED family is skipped, a packed batch is not packed twice.

    python -m scripts.dataset.run_machine --collector laptop_an --batches eval_b01 eval_b02 \\
        --assignment configs/dataset/collection_assignment_v2.json \\
        --catalog data/catalogs/p1/v5/catalog.json --plan runs/dataset_v1/inputs/plan_p1_v8.jsonl \\
        --store runs/collection/store --outbox runs/collection/outbox --workers 12
"""

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

from narrow_nav.dataset.collection_assignment import Assignment, check_collector
from narrow_nav.dataset.collection_batches import batch_state, claim_batch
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
    parser.add_argument("--collector", "--machine", dest="collector", required=True,
                        help="collector name written in every episode (e.g. laptop_an)")
    parser.add_argument("--batches", nargs="+", required=True, help="batches to collect, e.g. eval_b01 train_b07")
    parser.add_argument("--assignment", type=Path, required=True)
    parser.add_argument("--catalog", type=Path, required=True)
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--store", type=Path, required=True)
    parser.add_argument("--outbox", type=Path, required=True)
    parser.add_argument("--claims", type=Path, help="claims directory (default <outbox>/claims)")
    parser.add_argument("--lease-hours", type=float, default=72.0)
    parser.add_argument("--workers", type=int, default=12)
    parser.add_argument("--min-free-gb", type=float, default=20.0)
    parser.add_argument("--retries", type=int, default=1, help="retries of a failed attempt (D18: infrastructure only)")
    args = parser.parse_args(argv)
    check_collector(args.collector)
    catalog, release = read_catalog(args.catalog, repo=ROOT)
    plan = CollectionPlan(args.plan, catalog, release)
    assignment = Assignment.read(args.assignment, plan)
    batches = [assignment.batch(name) for name in args.batches]
    claims = args.claims or args.outbox / "claims"
    store = CollectionStore(args.store, plan)
    for batch in batches:
        name = batch["batch"]
        state = batch_state(store, name)
        if state is not None:
            _log(batch=name, state=state["state"], skipped=True)
            continue
        claim = claim_batch(claims, name, args.collector, lease_hours=args.lease_hours)
        if not claim["claimed"]:
            _log(batch=name, state="SKIPPED", reason=claim["reason"], holder=claim["holder"])
            continue
        _log(batch=name, state="COLLECTING", families=batch["families"], ranges=batch["ranges"],
             message=f"Upload {claims / (name + '.json')} lên MyDrive/DynamuhSim/collection/claims/ "
                     "để các phiên Colab bỏ qua lô này.")
        for first, last in batch["ranges"]:
            result, _ = _cli(args, "collect", "--platform", "local", "--phase", "production",
                             "--machine", args.collector, "--assignment", args.assignment,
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
        claim_batch(claims, name, args.collector, lease_hours=args.lease_hours, done=True)
        _log(batch=name, state="PACKED", tar=str(args.outbox / packed["tar"]), sha256=packed["tar_sha256"],
             message=f"Upload {packed['tar']}, {packed['tar']}.sha256 lên MyDrive/DynamuhSim/uploads/ và "
                     f"{name}.json (claim DONE) lên collection/claims/, rồi chạy "
                     f"collect confirm-uploaded {name} --sha256 {packed['tar_sha256']}")
    _log(collector=args.collector, state="ALL_CHOSEN_BATCHES_DONE_OR_SKIPPED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
