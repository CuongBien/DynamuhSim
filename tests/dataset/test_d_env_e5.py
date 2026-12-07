"""D-ENV E5 (researcher decision 2026-12-06): MPPI screening of OS candidates."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest
from omegaconf import OmegaConf

from narrow_nav.dataset.mppi_screening import classify
from scripts.dataset.os_screening import select_cell

ROOT = Path(__file__).resolve().parents[2]
P1 = ROOT / "configs/dataset/p1_provisional.yaml"
GOAL = (10.0, 0.0)


def _run(speeds, vy=None, dt=0.05):
    t = np.arange(len(speeds) + 1) * dt
    x = np.concatenate([[0.0], np.cumsum(np.asarray(speeds) * dt)])
    return t, np.stack([x, np.zeros_like(x)], axis=1), np.asarray(vy if vy is not None else [0.0] * len(speeds))


def test_hard_reasons():
    t, xy, vy = _run([0.4] * 40 + [0.0] * 41 + [0.4] * 40)  # 2.05 s standing still
    hard, reasons, stats = classify(t, xy, vy, GOAL, 0.33, "goal_reached")
    assert hard and reasons == ["stall"] and stats["longest_stall_s"] >= 2.0
    t, xy, vy = _run([0.4] * 120, vy=[0.2] * 10 + [-0.2] * 10 + [0.2] * 10 + [-0.2] * 10 + [0.0] * 80)
    assert classify(t, xy, vy, GOAL, 0.33, "goal_reached")[1] == ["oscillation"]
    t, xy, vy = _run([0.4] * 128, vy=[0.2] * 32 + [-0.2] * 32 + [0.2] * 32 + [-0.2] * 32)
    assert classify(t, xy, vy, GOAL, 0.33, "goal_reached")[1] == []  # flips 1.6 s apart: 3 span 3.2 s
    t, xy, vy = _run([0.4] * 120)
    assert classify(t, xy, vy, GOAL, 0.33, "time_budget")[1] == ["timeout"]
    assert classify(t, xy, vy, GOAL, 0.33, "robot_contact")[1] == ["collision"]
    t, xy, vy = _run([0.4] * 20 + [0.0] * 60)  # stands still at the goal: not a stall
    assert not classify(t, xy, vy, (0.4, 0.0), 0.33, "goal_reached")[0]


def _rows(flags):
    return [{"trial": k, "status": "screened", "mppi_hard": f, "case_id": f"c{k}"} for k, f in enumerate(flags)]


def test_selection_keeps_the_hard_share_in_the_window():
    chosen = select_cell(_rows([False, False, False, True, False, True, True]), 4, (0.4, 0.6))
    assert [r["trial"] for r in chosen] == [0, 1, 3, 5]
    assert sum(r["mppi_hard"] for r in chosen) == 2
    # Budget spent with one hard case: take the achieved share and fill in trial order.
    final = select_cell(_rows([False, True, False, False, False]), 4, (0.4, 0.6), final=True)
    assert [r["trial"] for r in final] == [0, 1, 2, 3]


@pytest.fixture(scope="module")
def unscreened():
    from narrow_nav.dataset.scenarios import compile_catalog

    return compile_catalog(ROOT, P1)


def test_catalog_uses_the_screening_record_and_refuses_a_stale_one(unscreened, tmp_path):
    from hashlib import sha256

    from narrow_nav.dataset.scenarios import compile_catalog

    settings = OmegaConf.to_container(OmegaConf.load(P1), resolve=True)
    rules = {k: v for k, v in settings["d_env"]["open_space"].items() if k != "screening_record"}
    os_cases = [c for c in unscreened["cases"] if c["scenario_card_id"] == "OS"]
    cells = {}
    for case in os_cases:
        key = f"{case['os_pattern']}|{case['os_room_id']}"
        cell = cells.setdefault(key, {"selected_trials": [], "trials": [], "hard_fraction": 0.5, "window_reached": True})
        hard = len(cell["selected_trials"]) % 2 == 0
        cell["selected_trials"].append(case["os_trial"])
        cell["trials"].append({
            "trial": case["os_trial"], "case_id": case["case_id"], "status": "screened",
            "mppi_hard": hard, "mppi_hard_reasons": ["stall"] if hard else [], "backend": "orca",
            "reaction_class": "H2", "episode_seed": 1, "end_reason": "goal_reached", "duration_s": 10.0,
            "longest_stall_s": 2.5 if hard else 0.0, "max_vy_flips_3s": 0,
        })
    record = {
        "p1_open_space_sha256": sha256(json.dumps(rules, sort_keys=True).encode()).hexdigest(),
        "generator_sha256": sha256((ROOT / "src/narrow_nav/dataset/open_space.py").read_bytes()).hexdigest(),
        "cells": cells,
    }
    path = tmp_path / "record.json"
    path.write_text(json.dumps(record))
    p1 = OmegaConf.load(P1)
    p1.d_env.open_space.screening_record = str(path)
    p1_path = tmp_path / "p1.yaml"
    OmegaConf.save(p1, p1_path)
    screened = compile_catalog(ROOT, p1_path)
    selection = [c["selection"] for c in screened["cases"] if c["scenario_card_id"] == "OS"]
    assert len(selection) == len(os_cases) and all(s["mppi_screened"] for s in selection)
    assert sum(s["mppi_hard"] for s in selection) == len(os_cases) // 2
    assert all(s["mppi_hard_reason"] == ["stall"] for s in selection if s["mppi_hard"])
    record["generator_sha256"] = "0" * 64
    path.write_text(json.dumps(record))
    with pytest.raises(ValueError, match="stale"):
        compile_catalog(ROOT, p1_path)


def test_screening_record_window_and_selection():
    settings = OmegaConf.to_container(OmegaConf.load(P1), resolve=True)
    rules = settings["d_env"]["open_space"]
    if not rules.get("screening_record"):
        pytest.skip("no screening record configured")
    record = json.loads((ROOT / rules["screening_record"]).read_text())
    lo, hi = record["hard_fraction_window"]
    assert len(record["cells"]) == len(rules["patterns"]) * len(rules["rooms_m"])
    for key, cell in record["cells"].items():
        rows = {r["trial"]: r for r in cell["trials"]}
        chosen = [rows[t] for t in cell["selected_trials"]]
        assert len(chosen) == rules["cases_per_cell"], key
        assert all(r["status"] == "screened" for r in chosen)
        hard = sum(r["mppi_hard"] for r in chosen)
        assert cell["hard_count"] == hard
        in_window = lo <= hard / len(chosen) <= hi
        assert cell["window_reached"] == in_window, key
        if not in_window:  # budget spent: every trial of the cell's budget was screened
            assert len(cell["trials"]) >= rules["max_trials_per_pattern"] // len(rules["rooms_m"])
