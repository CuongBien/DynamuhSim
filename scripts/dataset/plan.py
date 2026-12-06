"""Qualify a provisional P1 catalog and generate or validate master-plan snapshots."""

import argparse
import json
import sys
from pathlib import Path

from narrow_nav.dataset.master_plan import (
    MasterEpisodePlan,
    StratifiedMasterPlan,
    write_new_jsonlines,
)

ROOT = Path(__file__).resolve().parents[2]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    qualify = sub.add_parser("qualify")
    qualify.add_argument(
        "--profile", type=Path, default=ROOT / "configs/dataset/p1_provisional.yaml"
    )
    target = qualify.add_mutually_exclusive_group(required=True)
    target.add_argument("--output", type=Path)
    target.add_argument(
        "--release-dir",
        type=Path,
        help="immutable catalog release directory, e.g. data/catalogs/p1/v1 (B4)",
    )
    for name in ("dry-run", "build", "extend", "inspect"):
        command = sub.add_parser(name)
        command.add_argument("--catalog", type=Path, required=True)
        command.add_argument(
            "--split-config",
            type=Path,
            help="D18 split/QA config (p1-v2 stratified splits); omit for the p1-v1 plan",
        )
        if name != "inspect":
            command.add_argument("--size", type=int, required=True)
        if name in ("build", "extend"):
            command.add_argument("--output", type=Path, required=True)
        if name in ("extend", "inspect"):
            command.add_argument("--snapshot", type=Path, required=True)
        if name == "inspect":
            command.add_argument("--prefix", type=int)
            command.add_argument("--index", type=int)
    args = parser.parse_args(argv)
    try:
        if args.command == "qualify":
            from narrow_nav.dataset.scenarios import compile_catalog

            catalog = compile_catalog(ROOT, args.profile)
            if args.release_dir is not None:
                from narrow_nav.dataset.catalog_release import write_catalog_release

                release_dir = args.release_dir.resolve()
                write_catalog_release(
                    catalog,
                    release_dir,
                    repo=ROOT,
                    command=" ".join(
                        ["python -m scripts.dataset.plan", *(argv if argv is not None else sys.argv[1:])]
                    ),
                )
            else:
                write_new_jsonlines(args.output, catalog)
            result = {
                "catalog_sha256": catalog["catalog_sha256"],
                "cases": len(catalog["cases"]),
                "layouts": len(catalog["geometry_by_layout_id"]),
                "qualification": catalog["qualification"],
            }
        else:
            from narrow_nav.dataset.catalog_release import verify_catalog_release

            # Preflight: a catalog from a release directory must still match its manifest.
            release = verify_catalog_release(args.catalog.resolve(), repo=ROOT)
            catalog = json.loads(args.catalog.read_text(encoding="utf-8"))
            if args.split_config is None:
                plan = MasterEpisodePlan(catalog)
            else:
                from narrow_nav.dataset.splits import load_split_qa_config

                plan = StratifiedMasterPlan(catalog, load_split_qa_config(args.split_config))
            plan.catalog_release = release
            if args.command == "dry-run":
                header = plan.header(args.size)
                coverage = plan.new_coverage(header["record_count"])
                for record in plan.records(1, header["record_count"]):
                    coverage.add(record)
                result = {"header": header, "coverage": coverage.report()}
            elif args.command == "inspect":
                result = plan.verify_snapshot(args.snapshot, window=args.prefix)
                if args.index is not None:
                    if args.index > result["header"]["record_count"]:
                        raise ValueError("index is outside the snapshot")
                    result["record"] = plan.record(args.index)
            else:
                previous = args.snapshot if args.command == "extend" else None
                result = plan.write_snapshot(args.output, args.size, previous=previous)
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(2, f"{exc}\n")
    print(json.dumps(result, sort_keys=True, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
