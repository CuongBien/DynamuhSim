"""Colab: compile the P1 catalog with a screening (and optionally a replay) record that is not
committed yet. The temporary profile is written outside the repository, so the tree stays clean.

    python scripts/colab/compile_with_records.py --screening WORK/os_screening_v1.json \\
        [--replay WORK/witness_replay_v1.json] --out WORK/catalog_screened.json
"""

from __future__ import annotations

import argparse
import collections
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def main(argv: list[str] | None = None) -> int:
    from omegaconf import OmegaConf

    from narrow_nav.dataset.master_plan import canonical_json
    from narrow_nav.dataset.scenarios import compile_catalog

    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--screening", type=Path, required=True)
    parser.add_argument("--replay", type=Path, default=None)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    p1 = OmegaConf.load(ROOT / "configs/dataset/p1_provisional.yaml")
    p1.d_env.open_space.screening_record = str(args.screening.resolve())
    if args.replay is not None:
        p1.d_env.witness_replay_record = str(args.replay.resolve())
    profile = args.out.with_name(args.out.stem + ".p1.yaml")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    OmegaConf.save(p1, profile)
    catalog = compile_catalog(ROOT, profile)
    args.out.write_text(canonical_json(catalog) + "\n", encoding="utf-8")
    os_cases = [c for c in catalog["cases"] if c["scenario_card_id"] == "OS"]
    print(json.dumps({
        "catalog": str(args.out),
        "cases": len(catalog["cases"]),
        "os_cases": len(os_cases),
        "os_hard": sum(bool(c["selection"].get("mppi_hard")) for c in os_cases),
        "excluded": collections.Counter(e["reason"] for e in catalog["excluded_cases"]),
        "catalog_sha256": catalog["catalog_sha256"],
    }, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
