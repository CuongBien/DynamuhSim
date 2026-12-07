"""D-ENV E5 native gate: the MPPI screening run is deterministic (record row reproduced)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from omegaconf import OmegaConf

ROOT = Path(__file__).resolve().parents[2]


def test_screening_reproduces_the_recorded_summary():
    from narrow_nav.dataset.mppi_screening import run_screening_episode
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
    again = run_screening_episode(case, repo=ROOT)
    for field in ("end_reason", "duration_s", "mppi_hard", "mppi_hard_reasons", "longest_stall_s", "max_vy_flips_3s"):
        assert again[field] == row[field], field
