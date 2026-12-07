"""D-ENV E4 (researcher decision 2026-12-06): card OS, open rooms with groups."""

from __future__ import annotations

import math
from collections import Counter
from pathlib import Path

import pytest
from omegaconf import OmegaConf

from narrow_nav.dataset.open_space import PATTERNS, Rejected, generate

ROOT = Path(__file__).resolve().parents[2]
SETTINGS = OmegaConf.to_container(OmegaConf.load(ROOT / "configs/dataset/p1_provisional.yaml"))
RULES = SETTINGS["d_env"]["open_space"]
HW = [0.35539184119800915, 0.30820898041201744] * 4
KW = {"lane_from_wall_m": 0.35639184, "robot_radius_m": 0.18, "margin_m": 0.05, "max_human_speed_mps": 1.4, "spawn_jitter_m": 0.04}


def _valid(pattern, room, trials=30):
    out = []
    for trial in range(trials):
        try:
            out.append(generate(pattern, room, trial, RULES, HW, **KW))
        except Rejected:
            pass
    return out


def test_generation_is_deterministic_by_hash():
    first, second = _valid("OS_PARALLEL", RULES["rooms_m"][1])[:2]
    again = generate("OS_PARALLEL", RULES["rooms_m"][1], first.trial, RULES, HW, **KW)
    assert again == first
    assert second.params != first.params


@pytest.mark.parametrize("pattern", PATTERNS)
def test_parameters_stay_in_their_ranges(pattern):
    vmin, vmax = RULES["group_speed_mps"]
    jitter = RULES["member_speed_jitter_mps"]
    for room in RULES["rooms_m"]:
        candidates = _valid(pattern, room)
        assert len(candidates) >= 10, (pattern, room)
        width, length = room
        for c in candidates:
            p = c.params
            assert 0 <= len(c.pillars_xy_m) <= 2
            sx, sy, _ = c.robot_start
            gx, gy = c.robot_goal
            assert math.dist((sx, sy), (gx, gy)) >= RULES["robot_min_straight_m"]
            for x, y in ((sx, sy), (gx, gy)):
                assert length / 2 - abs(x) >= RULES["robot_wall_clearance_m"] - 1e-9
                assert width / 2 - abs(y) >= RULES["robot_wall_clearance_m"] - 1e-9
            assert vmin <= p["group_speed"] <= vmax
            for h in c.humans:
                assert vmin - jitter - 1e-9 <= h["speed_mps"] <= min(vmax + jitter, 1.4) + 1e-9
            if pattern == "OS_DISPERSE":
                assert 3 <= len(c.humans) <= 5
                assert 1.5 <= p["center_ahead_m"] <= 3.5 and 0 <= p["center_offset_m"] <= 1.0
                assert 0 <= p["wait_s"] <= 2.0
                assert all(h["legs"][0]["depart_s"] == p["wait_s"] for h in c.humans)
            elif pattern == "OS_CONVERGE":
                assert 3 <= len(c.humans) <= 5 and 2.0 <= p["dwell_s"] <= 6.0
                arrivals = [
                    h["legs"][0]["depart_s"] + math.dist(h["start"], h["legs"][0]["target_xy_m"]) / h["speed_mps"]
                    for h in c.humans
                ]
                assert max(arrivals) - min(arrivals) <= RULES["converge"]["arrival_spread_s"] + 1e-6
                assert all(h["legs"][1]["depart_s"] >= max(arrivals) + 2.0 - 1e-6 for h in c.humans)
            elif pattern == "OS_PARALLEL":
                assert 2 <= len(c.humans) <= RULES["parallel"]["max_humans"] == 5
                lanes = Counter(h["group_id"] for h in c.humans)
                assert 2 <= len(lanes) <= 3 and 1.0 <= p["lane_spacing_m"] <= 2.0
                if p["orientation"] == "crossing":
                    assert 60.0 <= p["crossing_angle_deg"] <= 90.0
                gaps = [v for k, v in p.items() if "_gap_" in k]
                assert all(0.8 <= g <= 3.0 for g in gaps)
            else:
                assert 2 <= len(c.humans) <= 4 and 2.0 <= p["split_distance_m"] <= 3.0
                sides = Counter(
                    math.copysign(1, (h["legs"][-1]["target_xy_m"][0] - sx) * -math.sin(c.robot_start[2])
                                  + (h["legs"][-1]["target_xy_m"][1] - sy) * math.cos(c.robot_start[2]))
                    for h in c.humans
                )
                assert set(sides) == {-1.0, 1.0}  # the group splits to both sides


def test_group_spacing_rules():
    extra, along = RULES["group_lateral_extra_m"], RULES["group_longitudinal_m"]
    for c in _valid("OS_DISPERSE", RULES["rooms_m"][2]):
        starts = [h["start"] for h in c.humans]
        for i, a in enumerate(starts):
            for j in range(i + 1, len(starts)):
                d = math.dist(a, starts[j])
                assert d >= min(HW[i] + HW[j] + extra, along) - 1e-9


@pytest.fixture(scope="module")
def catalog():
    from narrow_nav.dataset.scenarios import compile_catalog

    return compile_catalog(ROOT, ROOT / "configs/dataset/p1_provisional.yaml")


def test_catalog_os_cells_complete_and_all_with_witness(catalog):
    from narrow_nav.dataset.env_rules import validate_catalog_env_rules
    from narrow_nav.dataset.human_lanes import validate_catalog_human_lanes

    validate_catalog_env_rules(catalog)  # re-verifies every witness, OS included
    validate_catalog_human_lanes(catalog)
    os_cases = [c for c in catalog["cases"] if c["scenario_card_id"] == "OS"]
    cells = Counter((c["os_pattern"], c["os_room_id"]) for c in os_cases)
    assert set(cells) == {(p, f"{w:g}x{length:g}") for p in PATTERNS for w, length in RULES["rooms_m"]}
    # Every cell takes cases_per_cell candidates; the witness replay (B2/B4) may then exclude a
    # case whose every backend pair failed (all_backends_excluded).
    after_replay = Counter(
        (e["case_id"].split("_")[1], e["case_id"].split("_")[2]) for e in catalog["excluded_cases"]
        if e["reason"] == "all_backends_excluded"
    )
    for (pattern, room), n in cells.items():
        assert n + after_replay[(pattern.removeprefix("OS_").lower(), room)] == RULES["cases_per_cell"]
    for case in os_cases:
        assert case["solvability"]["status"] == "WITNESS"
        assert case["os_parameters"]["room_id"] == case["os_room_id"]
        assert all("route_legs" in a for k, a in case["actors"].items() if k != "robot")


def test_route_schedule_holds_until_departure_natively(catalog):
    pytest.importorskip("mujoco")
    from narrow_nav.core.actions import RobotAction
    from narrow_nav.core.types import Twist2D
    from narrow_nav.dataset.cooperation import (
        build_cooperation_runtime_config,
        load_cooperation_config,
        resolve_cooperation_settings,
    )
    from narrow_nav.humans.registry import create_human_backend
    from narrow_nav.simulation.mujoco_engine import MuJoCoEngine

    case = next(
        c for c in catalog["cases"]
        if c.get("os_pattern") == "OS_CONVERGE"
        and min(a["route_legs"][0]["depart_s"] for k, a in c["actors"].items() if k != "robot") >= 0.5
    )
    config = load_cooperation_config(ROOT / "configs/dataset/cooperation_v1.yaml")
    coop, _ = resolve_cooperation_settings(config, case, backend_id="orca", episode_seed=1, reaction_classes="H3")
    runtime = build_cooperation_runtime_config(case, backend_id="orca", episode_seed=1, cooperation_block=coop)
    engine = MuJoCoEngine(human_backend=create_human_backend("orca"))
    try:
        engine.load(runtime)
        obs = engine.reset()
        start = {h.entity_id: (h.pose.x, h.pose.y) for h in engine.get_ground_truth().humans}
        for _ in range(8):  # 0.4 s, before every departure
            obs = engine.step(RobotAction("robot", Twist2D(0.0, 0.0, 0.0), obs.stamp.timestamp)).observation
        held = {h.entity_id: (h.pose.x, h.pose.y) for h in engine.get_ground_truth().humans}
        assert all(math.dist(start[k], held[k]) < 0.05 for k in start)
        first = min(a["route_legs"][0]["depart_s"] for k, a in case["actors"].items() if k != "robot")
        for _ in range(int(first / 0.05) + 30):
            obs = engine.step(RobotAction("robot", Twist2D(0.0, 0.0, 0.0), obs.stamp.timestamp)).observation
        moved = {h.entity_id: (h.pose.x, h.pose.y) for h in engine.get_ground_truth().humans}
        assert max(math.dist(start[k], moved[k]) for k in start) > 0.3
    finally:
        engine.close()
