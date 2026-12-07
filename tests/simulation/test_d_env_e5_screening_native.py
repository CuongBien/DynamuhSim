"""D-ENV E5 native gate: the 3-seed MPPI screening is deterministic (record row reproduced,
trajectory digests included; on another platform this is the D19 parity check)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from omegaconf import OmegaConf

ROOT = Path(__file__).resolve().parents[2]


def test_screening_reproduces_the_recorded_summary():
    from narrow_nav.dataset.mppi_screening import screen_case
    from narrow_nav.dataset.scenarios import compile_catalog

    settings = OmegaConf.load(ROOT / "configs/dataset/p1_provisional.yaml")
    path = settings.d_env.open_space.screening_record
    if not path:
        pytest.skip("no screening record configured")
    record = json.loads((ROOT / path).read_text())
    key = min(record["cells"])
    cell = record["cells"][key]
    row = next(r for r in cell["trials"] if r["trial"] == cell["selected_trials"][0])
    catalog = compile_catalog(ROOT, ROOT / "configs/dataset/p1_provisional.yaml")
    case = next(c for c in catalog["cases"] if c["case_id"] == row["case_id"])
    again = screen_case(case, repo=ROOT)
    for field in ("mppi_hard", "mppi_hard_rate", "seeds_run", "early_stop", "mppi_hard_reasons"):
        assert again[field] == row[field], field
    for mine, recorded in zip(again["seeds"], row["seeds"], strict=True):
        for field in ("mppi_seed", "end_reason", "ticks", "mppi_hard", "first_event", "trajectory_sha256"):
            assert mine[field] == recorded[field], field
