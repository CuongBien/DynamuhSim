"""Build and inspect the local 09.12 window index over immutable episode shards."""

import argparse
import json
from pathlib import Path

from narrow_nav.dataset.collection_plan import CollectionPlan, read_catalog
from narrow_nav.dataset.collection_runner import ROOT
from narrow_nav.dataset.collection_store import CollectionStore
from narrow_nav.dataset.window_index import WindowIndex
from narrow_nav.dataset.windows import WindowSpec


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("build", "snapshot", "sample"))
    parser.add_argument("--catalog", type=Path, required=True)
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--store", type=Path, required=True)
    parser.add_argument("--index", type=Path, required=True)
    parser.add_argument("--snapshot", type=Path)
    parser.add_argument("--split")
    parser.add_argument("--train-size", type=int)
    parser.add_argument("--proprio-dim", choices=(6, 16), type=int, default=6)
    args = parser.parse_args(argv)
    try:
        catalog, release = read_catalog(args.catalog, repo=ROOT)
        plan = CollectionPlan(args.plan, catalog, release)
        index = WindowIndex(args.index, CollectionStore(args.store, plan), WindowSpec(proprio_dim=args.proprio_dim))
        if args.action == "build":
            result = {"windows_inserted": index.append_completed()}
        elif args.action == "snapshot":
            if args.snapshot is None:
                raise ValueError("snapshot action needs --snapshot")
            snapshot = index.snapshot(args.snapshot, train_size=args.train_size)
            result = {key: snapshot[key] for key in ("snapshot_sha256", "windows_by_split")}
        else:
            first = next(index.batches(batch_size=1, split=args.split, train_size=args.train_size), [])
            if not first:
                raise ValueError("no eligible window in the index")
            window = first[0]
            result = {"index": window["index"],
                      "input_shapes": {k: list(v.shape) for k, v in window["inputs"].items() if hasattr(v, "shape")},
                      "future_valid": int(sum(window["labels"]["valid_horizon_mask"]))}
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(2, f"{exc}\n")
    print(json.dumps(result, sort_keys=True, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
