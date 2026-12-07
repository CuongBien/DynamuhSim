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
        seed = {"episode_seed": 1, "mppi_seed": 100001, "end_reason": "screening_early_stop" if hard else "goal_reached",
                "mppi_hard": hard, "mppi_hard_reasons": ["stall"] if hard else [],
                "first_event": ["stall", 4.0] if hard else None, "ticks": 80, "duration_s": 4.0}
        cell["trials"].append({
            "trial": case["os_trial"], "case_id": case["case_id"], "status": "screened",
            "mppi_hard": hard, "mppi_hard_reasons": ["stall"] if hard else [], "backend": "orca",
            "reaction_class": "H2", "sensor_mode": "full", "mppi_hard_rate": 1.0 if hard else 0.0,
            "seeds_run": 2, "early_stop": True, "seeds": [seed, seed],
        })
    from narrow_nav.dataset.mppi_screening import screening_fingerprints

    record = {
        "schema_version": 2,
        "p1_open_space_sha256": sha256(json.dumps(rules, sort_keys=True).encode()).hexdigest(),
        "generator_sha256": sha256((ROOT / "src/narrow_nav/dataset/open_space.py").read_bytes()).hexdigest(),
        "fingerprints": screening_fingerprints(ROOT),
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
    assert all(s["seeds_run"] == 2 and len(s["seeds"]) == 2 for s in selection)
    # A4: a record whose MPPI fingerprint differs from the current code is refused.
    record["fingerprints"]["configs/navigation/mppi_baseline_v1.yaml"] = "0" * 64
    path.write_text(json.dumps(record))
    with pytest.raises(ValueError, match="fingerprint configs/navigation/mppi_baseline_v1.yaml"):
        compile_catalog(ROOT, p1_path)
    record["fingerprints"] = screening_fingerprints(ROOT)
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


@pytest.mark.parametrize(
    ("labels", "early_stop", "runs", "hard"),
    [
        ((True, True, False), True, 2, True),     # two agree: seed 3 not run
        ((False, False, True), True, 2, False),
        ((True, False, True), True, 3, True),     # disagree: seed 3 decides
        ((False, True, False), True, 3, False),
        ((True, True, False), False, 3, True),    # reference: all three, majority
        ((False, False, True), False, 3, False),
    ],
)
def test_three_seed_majority_and_early_stop_agree(monkeypatch, labels, early_stop, runs, hard):
    import narrow_nav.dataset.mppi_screening as ms

    calls = []

    def fake(case, **kw):
        k = len(calls)
        calls.append(kw["mppi_seed_override"])
        return {"mppi_hard": labels[k], "mppi_hard_reasons": ["stall"] if labels[k] else []}

    monkeypatch.setattr(ms, "run_screening_episode", fake)
    out = ms.screen_case({"case_id": "os_x"}, repo=ROOT, early_stop=early_stop)
    assert out["seeds_run"] == runs and out["mppi_hard"] is hard
    assert out["mppi_hard_rate"] == sum(labels[:runs]) / runs
    assert out["early_stop"] is (runs < 3)
    assert calls == [ms.mppi_seed("os_x", k) for k in range(runs)]
    # Early stop never changes the conclusion: two agreeing seeds are a majority of three.
    assert out["mppi_hard"] is (sum(labels) >= 2)


def test_online_detector_matches_offline_classify():
    import numpy as np

    from narrow_nav.dataset.mppi_screening import HardEventDetector, classify

    rng = np.random.default_rng(3)
    for _ in range(200):
        n = 120
        t = np.arange(n) * 0.05
        speed = np.where(rng.random(n - 1) < 0.3, 0.0, rng.uniform(0, 0.5, n - 1))
        xy = np.concatenate([[0.0], np.cumsum(speed * 0.05)])
        xy = np.stack([xy, np.zeros(n)], axis=1)
        vy = rng.choice([-0.3, 0.0, 0.3], size=n - 1)
        hard, reasons, stats = classify(t, xy, vy, (10.0, 0.0), 0.3, "goal_reached")
        det = HardEventDetector(xy[0], (10.0, 0.0), 0.3)
        det.start(t[0])
        stop = None
        for k in range(n - 1):
            det.command(t[k], vy[k])
            det.motion(t[k + 1], xy[k + 1])
            if det.events and stop is None:
                stop = list(det.events[0])
        assert hard is (stop is not None)
        assert stats["first_event"] == stop
