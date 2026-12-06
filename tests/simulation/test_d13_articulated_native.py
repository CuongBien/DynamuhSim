"""D13-PROD native checks on MuJoCo.

N01: the kept upper-body twist code follows the yaw offset (open bay, guard on; profile v2).
N01b: strict xfail recording that the upper-body twist freezes the human in a 1.20 m corridor.
     Layer (a) is not used in release v1 (decision 2026-12-06); track D13-B turns this test
     into whole-body yaw + sidestep clip with the v3 lanes and margin, which must XPASS.
N02: clip digests enter the world sources only in articulated worlds.
N03: with the v3 lane rule and episode margin the FA corridors have no guard blocks; the
     legacy 0.33 m lane without a margin is held back, and per-human counts are consistent.
N04: profile v3 (``human_body_twist_mode: none``) ignores a body yaw offset.
"""

from __future__ import annotations

import json
from itertools import pairwise
from math import pi
from pathlib import Path

import pytest
from omegaconf import OmegaConf

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.types import Twist2D
from narrow_nav.dataset.cooperation import (
    build_cooperation_runtime_config,
    load_cooperation_config,
    resolve_cooperation_settings,
)
from narrow_nav.dataset.human_articulation_profile import (
    apply_profile,
    episode_wall_margin,
    load_profile,
)
from narrow_nav.humans.registry import create_human_backend
from narrow_nav.simulation.lifecycle import SimulationLifecycle
from narrow_nav.simulation.mujoco.adapter import MuJoCoAdapter
from narrow_nav.simulation.mujoco.human_geometry_diagnostics import build_case_config
from narrow_nav.simulation.world_builder import build_world

REPO_ROOT = Path(__file__).resolve().parents[2]
PROFILE = REPO_ROOT / "configs/dataset/d13_articulated_v2.yaml"
PROFILE_V3 = REPO_ROOT / "configs/dataset/d13_articulated_v3.yaml"


@pytest.fixture(scope="module")
def profile_v3():
    return load_profile(PROFILE_V3)


@pytest.fixture(scope="module")
def profile():
    return load_profile(PROFILE)


def _run(config, backend_id: str, ticks: int, twist=(0.35, 0.0, 0.0), seed: int = 90299):
    backend = create_human_backend(backend_id)
    adapter = MuJoCoAdapter(human_motion_enabled=True)
    engine = SimulationLifecycle(adapter, human_backend=backend)
    engine.load(config)
    engine.reset(seed=seed)
    return backend, adapter, engine


def _step_slide_rotate_config(profile):
    catalog = json.loads((REPO_ROOT / "runs/task_09_01_local/catalog.json").read_text("utf-8"))
    case = next(c for c in catalog["cases"] if c["case_id"] == "fa_head_on_w120")
    coop_cfg = load_cooperation_config(REPO_ROOT / "configs/dataset/cooperation_v1.yaml")
    block, _ = resolve_cooperation_settings(
        coop_cfg, case, backend_id="orca", episode_seed=90299, reaction_classes="H1",
        variants="step_slide_rotate", human_collider_mode="articulated",
    )
    rt = build_cooperation_runtime_config(
        case, backend_id="orca", episode_seed=90299, cooperation_block=block,
        terminate_on_contact=False, human_collider_mode="articulated",
    )
    return OmegaConf.create(apply_profile(OmegaConf.to_container(rt, resolve=True), profile))


def _rotate_episode(profile, *, guard: bool) -> dict:
    config = _step_slide_rotate_config(profile)
    assert config.simulation.human_articulation_profile.profile_version == 2
    backend, adapter, engine = _run(config, "orca", 90)
    out = {"rotated_ticks": 0, "blocked_in_rotation": 0, "max_twist": 0.0, "min_wall": float("inf")}
    try:
        adapter.set_human_pose_controls(enforce_articulated_guard=guard)
        assert adapter._visuals.body_twist_mode == "upper_body"
        assert engine._loaded.world.human_body_twist_mode == "upper_body"
        for _ in range(90):
            truth = engine.get_ground_truth()
            res = engine.step(
                RobotAction(truth.robot.entity_id, Twist2D(0.35, 0.0, 0.0), truth.stamp.timestamp)
            )
            if res.clearance.human_wall_m is not None:
                out["min_wall"] = min(out["min_wall"], res.clearance.human_wall_m)
            intents = backend.behavior.last_intents if backend.behavior is not None else ()
            if intents and intents[0].reaction == "step_slide_rotate":
                out["rotated_ticks"] += 1
                out["blocked_in_rotation"] += res.human_motion_blocked_substeps
                assert abs(adapter._human_yaw_offsets["human_01"]) == pytest.approx(pi / 2, abs=1e-6)
                out["max_twist"] = max(out["max_twist"], abs(adapter._visuals.twist_angle("human_01")))
            if res.terminated or res.truncated:
                break
    finally:
        engine.close()
    return out


def test_n01_upper_body_twist_wiring_follows_the_yaw_offset(profile):
    # Open 6 m bay (preset V01), guard on: the body yaw offset reaches the skeleton as an
    # upper-body twist smoothed by the animator transition; legs keep the heading.
    cfg, _, _ = build_case_config(
        "V01", enable_sensors=False, collider_mode="articulated", seed=90260, repo_root=REPO_ROOT
    )
    config = OmegaConf.create(apply_profile(OmegaConf.to_container(cfg, resolve=True), profile))
    _, adapter, engine = _run(config, str(config.humans.backend), 30, seed=90260)
    twists = []
    blocked = 0
    try:
        assert adapter._visuals.body_twist_mode == "upper_body"
        adapter.set_human_pose_controls(yaw_offsets_rad={"human_01": -pi / 2})
        for _ in range(12):
            truth = engine.get_ground_truth()
            res = engine.step(
                RobotAction(truth.robot.entity_id, Twist2D(0.0, 0.0, 0.0), truth.stamp.timestamp)
            )
            blocked += res.human_motion_blocked_substeps
            twists.append(adapter._visuals.twist_angle("human_01"))
            heading = res.ground_truth.humans[0].pose.yaw
            # The root (legs, pelvis) keeps the travel heading; only the chest turns.
            assert abs(heading) < 1e-6
    finally:
        engine.close()
    assert blocked == 0
    # Monotone smoothstep toward the target, reached after the 0.25 s transition (5 ticks).
    assert all(b <= a + 1e-12 for a, b in pairwise(twists))
    assert -pi / 2 < twists[0] < 0
    assert twists[-1] == pytest.approx(-pi / 2, abs=1e-9)


@pytest.mark.xfail(
    strict=True,
    reason=(
        "D13-PROD verification failed (2026-12-06): a -90 deg upper-body twist widens the "
        "wall side to 0.506 m (casual_male) and the guard freezes the human. Layer (a) is not "
        "used in v1; track D13-B replaces this with whole-body yaw + sidestep clip."
    ),
)
def test_n01b_upper_body_twist_passes_the_guard_in_a_1_20_m_corridor(profile):
    out = _rotate_episode(profile, guard=True)
    assert out["min_wall"] >= -1e-4
    assert out["blocked_in_rotation"] == 0
    assert out["max_twist"] == pytest.approx(pi / 2, abs=1e-6)


def test_n02_clip_provenance_only_in_articulated_worlds():
    def sources(mode):
        cfg, _, _ = build_case_config(
            "V04", enable_sensors=False, collider_mode=mode, seed=90260, repo_root=REPO_ROOT
        )
        return dict(build_world(cfg).source_sha256)

    fixed, articulated = sources("fixed_cylinder"), sources("articulated")
    clip_keys = {k for k in articulated if "/clips/" in k}
    # V04 has one human (casual_male).
    assert clip_keys == {f"assets/humans/casual_male/clips/{n}" for n in ("idle", "run", "walk")}
    assert not any("/clips/" in k for k in fixed)
    assert {k: v for k, v in articulated.items() if "/clips/" not in k}.items() >= fixed.items()


def _corridor(case_id: str, margin: float, lane_from_wall: float | None) -> dict:
    """V04/V05 preset over 100 ticks; ``lane_from_wall`` moves the human lanes (diagnosis)."""
    cfg, _, spec = build_case_config(
        case_id, backend_override="orca", enable_sensors=False, collider_mode="articulated",
        terminate_on_contact=False, seed=90260, repo_root=REPO_ROOT,
    )
    raw = OmegaConf.to_container(cfg, resolve=True)
    raw["humans"]["wall_margin_m"] = margin
    raw["simulation"]["human_body_twist_mode"] = "none"
    if lane_from_wall is not None:
        lane = spec.corridor_width_m / 2 - lane_from_wall
        for human in raw["scenarios"]["humans"]:
            side = 1.0 if human["initial_pose"][1] >= 0 else -1.0
            human["initial_pose"][1] = side * lane
            human["goal"][1] = side * lane
    _, _, engine = _run(OmegaConf.create(raw), "orca", 100, seed=90260)
    out = {"blocked": 0, "per_human": {}}
    try:
        for _ in range(100):
            truth = engine.get_ground_truth()
            res = engine.step(
                RobotAction(truth.robot.entity_id, Twist2D(*spec.robot_twist), truth.stamp.timestamp)
            )
            out["blocked"] += res.human_motion_blocked_substeps
            per_tick = dict(res.human_motion_blocked_substeps_by_actor)
            if res.human_motion_blocked_substeps:
                # Every blocked substep names the humans held back.
                assert per_tick and max(per_tick.values()) <= res.human_motion_blocked_substeps
            for human_id, count in per_tick.items():
                out["per_human"][human_id] = out["per_human"].get(human_id, 0) + count
            assert res.clearance.human_wall_m is None or res.clearance.human_wall_m >= -1e-4
    finally:
        engine.close()
    return out


@pytest.mark.parametrize("case_id", ["V04", "V05"])
def test_n03_v3_lanes_and_margin_leave_no_guard_blocks(profile_v3, case_id):
    margin = episode_wall_margin(profile_v3, max_speed_mps=1.4, human_radius_m=0.25)
    # The catalog now places the human lanes by the v3 rule (r + margin + 1 mm from the wall).
    assert _corridor(case_id, margin, None)["blocked"] == 0
    # Evidence for the rule: the legacy P1 lane (0.33 m) without a margin is held back.
    legacy = _corridor(case_id, 0.0, 0.33)
    assert legacy["blocked"] > 0
    assert max(legacy["per_human"].values()) <= legacy["blocked"] <= sum(legacy["per_human"].values())


def test_n04_twist_mode_none_ignores_the_body_yaw_offset(profile_v3):
    """v3 shows no body yaw: the skeleton is identical with and without an offset."""
    cfg, _, _ = build_case_config(
        "V01", enable_sensors=False, collider_mode="articulated", seed=90260, repo_root=REPO_ROOT
    )
    config = OmegaConf.create(apply_profile(OmegaConf.to_container(cfg, resolve=True), profile_v3))
    assert config.simulation.human_body_twist_mode == "none"
    poses = []
    for offset in (0.0, -pi / 2):
        _, adapter, engine = _run(config, str(config.humans.backend), 10, seed=90260)
        try:
            adapter.set_human_pose_controls(yaw_offsets_rad={"human_01": offset})
            for _ in range(8):
                truth = engine.get_ground_truth()
                engine.step(
                    RobotAction(truth.robot.entity_id, Twist2D(0.0, 0.0, 0.0), truth.stamp.timestamp)
                )
            _, data = adapter._native()
            poses.append(data.mocap_pos.copy())
        finally:
            engine.close()
    assert (poses[0] == poses[1]).all()
