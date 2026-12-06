"""D13-PROD: upper-body twist, sidestep selector, ORCA wall margin, guard QA rule, clip
provenance and the versioned articulated-human profile."""

from __future__ import annotations

from dataclasses import replace
from math import atan2, pi
from pathlib import Path

import numpy as np
import pytest
import yaml

from narrow_nav.core.errors import ConfigurationError
from narrow_nav.dataset.human_articulation_profile import (
    apply_profile,
    episode_wall_margin,
    human_lane_from_wall,
    load_profile,
    playable_clips,
    release_excluded_variants,
)
from narrow_nav.dataset.release_qa import (
    EXCLUDE,
    KEEP,
    classify_release,
    guard_root_cause_strata,
)
from narrow_nav.dataset.splits import load_split_qa_config
from narrow_nav.visualization.human_animation import (
    HumanAnimator,
    SidestepSelector,
    SidestepThresholds,
    TwistState,
    UpperBodyTwist,
)
from narrow_nav.visualization.human_bundle import clip_sha256, load_character

ROOT = Path(__file__).resolve().parents[2]
PROFILE = ROOT / "configs/dataset/d13_articulated_v2.yaml"
PROFILE_V3 = ROOT / "configs/dataset/d13_articulated_v3.yaml"
HUMANS = ROOT / "sim/mujoco/assets/humans"


@pytest.fixture(scope="module")
def male():
    return load_character(HUMANS / "casual_male")


def _walk_pose(character, heading=0.3):
    animator = HumanAnimator({"h": character})
    pose = None
    for _ in range(7):
        pose = animator.update("h", 1.0, -2.0, heading, 0.8, "walk", 0.05)
    return pose


# --------------------------------------------------------------------------- upper-body twist


def test_upper_body_twist_turns_only_the_chest_subtree(male):
    names = male.metadata["bone_names"]
    twister = UpperBodyTwist(names, male.parents)
    pose = _walk_pose(male)
    angle = pi / 2
    p, q = twister.apply(pose.bone_positions, pose.bone_quaternions, angle)
    untouched = ~twister.twisted_mask
    # Legs, pelvis and root keep the clip pose bit for bit.
    for leg in ("UpperLeg.L", "LowerLeg.L", "Foot.L", "UpperLeg.R", "LowerLeg.R", "Foot.R", "Hips"):
        assert untouched[names.index(leg)]
    np.testing.assert_array_equal(p[untouched], pose.bone_positions[untouched])
    np.testing.assert_allclose(q[untouched], pose.bone_quaternions[untouched], atol=1e-12)
    for bone in ("Torso", "Shoulder.L", "Shoulder.R", "Head", "Palm.L"):
        assert twister.twisted_mask[names.index(bone)]

    # The shoulder line turns by the full angle about the vertical axis; heights stay.
    def shoulder_yaw(positions):
        d = positions[names.index("Shoulder.L")] - positions[names.index("Shoulder.R")]
        return atan2(d[1], d[0])

    turned = (shoulder_yaw(p) - shoulder_yaw(pose.bone_positions) + pi) % (2 * pi) - pi
    assert turned == pytest.approx(angle, abs=1e-9)
    np.testing.assert_allclose(p[:, 2], pose.bone_positions[:, 2], atol=1e-12)
    # The spine joint is the first pivot: it does not move.
    abdomen = names.index("Abdomen")
    np.testing.assert_allclose(p[abdomen], pose.bone_positions[abdomen], atol=1e-12)
    # Zero angle is the identity.
    p0, q0 = twister.apply(pose.bone_positions, pose.bone_quaternions, 0.0)
    assert p0 is pose.bone_positions and q0 is pose.bone_quaternions


def test_upper_body_twist_rejects_bad_chains(male):
    names = male.metadata["bone_names"]
    with pytest.raises(ValueError, match="sum to 1"):
        UpperBodyTwist(names, male.parents, (("Abdomen", 0.5), ("Torso", 0.4)))
    with pytest.raises(ValueError, match="must not contain the legs"):
        UpperBodyTwist(names, male.parents, (("Body", 1.0),))
    with pytest.raises(ValueError, match="not in the rig"):
        UpperBodyTwist(names, male.parents, (("Spine", 1.0),))
    with pytest.raises(ValueError, match="finite"):
        UpperBodyTwist(names, male.parents).apply(np.zeros((42, 3)), np.zeros((42, 4)), float("nan"))


def test_twist_state_smoothstep_and_snapshot():
    state = TwistState()
    assert state.advance(1.0, 0.125, 0.25) == pytest.approx(0.5)
    saved = state.snapshot()
    assert state.advance(1.0, 0.125, 0.25) == pytest.approx(1.0)
    state.restore(saved)
    assert state.current == pytest.approx(0.5)
    # A new target restarts from the current angle, never jumps.
    assert state.advance(0.0, 0.0625, 0.25) == pytest.approx(0.5 - 0.5 * 0.15625)
    assert TwistState().advance(0.7, 0.05, 0.0) == pytest.approx(0.7)


# ------------------------------------------------------------------------- sidestep selector

# Fixture thresholds only exercise the hysteresis; production thresholds are undecided.
_T = SidestepThresholds(enter_ratio=1.0, exit_ratio=0.7, enter_max_speed_mps=0.6, exit_max_speed_mps=0.8)


def test_sidestep_selector_hysteresis():
    selector = SidestepSelector(_T)
    assert selector.select("a", (0.3, 0.1), 0.0) == "walk"
    assert selector.select("a", (0.1, 0.3), 0.0) == "sidestep"
    # Between the exit and enter bounds the current choice holds.
    assert selector.select("a", (0.3, 0.25), 0.0) == "sidestep"
    assert selector.select("b", (0.3, 0.25), 0.0) == "walk"
    assert selector.select("a", (0.0, 0.7), 0.0) == "sidestep"
    assert selector.select("a", (0.0, 0.85), 0.0) == "walk"
    # The facing frame matters: lateral in a frame turned by 90 degrees is forward here.
    assert selector.select("c", (0.1, 0.3), pi / 2) == "walk"
    assert selector.select("d", (0.0, 0.0), 0.0) == "walk"


@pytest.mark.parametrize(
    "values",
    [
        (1.0, 1.2, 0.6, 0.8),  # exit ratio stricter than enter
        (1.0, 0.7, 0.6, 0.5),  # exit speed stricter than enter
        (0.0, 0.0, 0.6, 0.8),  # nonpositive ratio
    ],
)
def test_sidestep_thresholds_require_hysteresis(values):
    with pytest.raises(ValueError):
        SidestepThresholds(*values)


# ------------------------------------------------------------------------------ clip digests


def test_clip_sha256_is_stable_and_sensitive(male):
    walk = male.clips["walk"]
    digest = clip_sha256(walk)
    assert digest == clip_sha256(replace(walk, positions=walk.positions.copy()))
    assert dict(male.clip_sha256)["walk"] == digest
    moved = walk.positions.copy()
    # One unit in the last place of the stored dtype (the clips are float32).
    moved[3, 5, 1] = np.nextafter(moved[3, 5, 1], np.array(np.inf, dtype=moved.dtype))
    assert clip_sha256(replace(walk, positions=moved)) != digest
    assert clip_sha256(replace(walk, seam_blend_s=walk.seam_blend_s + 0.01)) != digest
    assert clip_sha256(replace(walk, loop=not walk.loop)) != digest


# --------------------------------------------------------------------------- ORCA wall margin


def test_orca_inflate_grows_a_ccw_polygon():
    pytest.importorskip("shapely")
    from narrow_nav.humans.backends.orca import _inflate

    ring = _inflate([(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)], 0.1)
    xs, ys = zip(*ring, strict=True)
    assert (min(xs), max(xs), min(ys), max(ys)) == pytest.approx((-0.1, 1.1, -0.1, 1.1))
    area2 = sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(ring, ring[1:] + ring[:1], strict=True))
    assert area2 == pytest.approx(2 * 1.2 * 1.2)  # positive: counter-clockwise


def _orca_corridor_max_y(margin):
    pytest.importorskip("rvo2")
    from narrow_nav.core.metadata import SnapshotMetadata
    from narrow_nav.core.protocols import HumanBackendConfig
    from narrow_nav.core.states import HumanContext, HumanState, Obstacle
    from narrow_nav.core.types import Point2D, Pose2D, Timestamp, Velocity2D
    from narrow_nav.humans.registry import create_human_backend

    def wall(name, y0, y1):
        return Obstacle(name, ((Point2D(-5, y0), Point2D(-5, y1), Point2D(5, y1), Point2D(5, y0)),))

    stamp = SnapshotMetadata("fixture:0", 71, Timestamp(0, 0))
    human = HumanState("human_0", Pose2D(-2, 0, 0), Velocity2D(0, 0), Point2D(2, 0.4), stamp.timestamp)
    context = HumanContext(
        stamp, "robot", Pose2D(20, 20, 0), Velocity2D(0, 0), 0.18, 0.25, (human,),
        (wall("lower", -3, -0.45), wall("upper", 0.45, 3)),
    )
    backend = create_human_backend("orca")
    params = {
        "speed_mps": 0.8, "neighbor_dist_m": 4.0, "max_neighbors": 10, "time_horizon_s": 2.0,
        "obstacle_horizon_s": 2.0, "robot_profile": "reciprocal_external_observed",
        "wall_margin_m": margin,
    }
    backend.reset(HumanBackendConfig(params, 100_000_000, 0.1, 1.5, 1.4), 71, ("human_0",))
    max_y = -1.0
    for tick in range(1, 60):
        (motion,) = backend.propose(context)
        h = context.humans[0]
        h = replace(
            h,
            pose=Pose2D(h.pose.x + 0.1 * motion.velocity.linear_x, h.pose.y + 0.1 * motion.velocity.linear_y, 0),
            velocity=motion.velocity,
            timestamp=Timestamp(tick, tick * 100_000_000),
        )
        context = replace(context, stamp=replace(stamp, timestamp=h.timestamp), humans=(h,))
        max_y = max(max_y, h.pose.y)
    return max_y


def test_orca_wall_margin_keeps_the_disc_centre_off_the_wall():
    plain = _orca_corridor_max_y(0.0)
    margin = 0.10539184119800915
    padded = _orca_corridor_max_y(margin)
    assert plain > 0.45 - 0.25 - 0.02  # without a margin ORCA plans at the wall
    assert padded <= 0.45 - 0.25 - margin + 0.01
    with pytest.raises(ConfigurationError):
        _orca_corridor_max_y(-0.01)


# ----------------------------------------------------------------------------- guard QA rule


def _valid(per_human):
    return {
        "p5_outcome_label": "SUCCESS",
        "data_validity_status": "VALID_KEEP_FOR_DATASET",
        "quarantine_reasons": [],
        "interrupted": False,
        "non_finite_state": False,
        "human_motion_blocked_substeps_by_actor": per_human,
    }


@pytest.fixture(scope="module")
def qa():
    return load_split_qa_config(ROOT / "configs/dataset/d18_splits_qa_v1.yaml")["qa"]


@pytest.mark.parametrize(
    ("per_human", "category", "flags"),
    [
        ({"human_01": 24, "human_02": 24}, KEEP, ()),  # 48 as a group: never summed
        ({"human_01": 0, "human_02": 25}, KEEP, ("guard_blocked_minor",)),
        ({"human_01": 249}, KEEP, ("guard_blocked_minor",)),
        ({"human_01": 250, "human_02": 3}, EXCLUDE, ()),
        ({}, KEEP, ()),
    ],
)
def test_guard_rule_is_per_human_max(qa, per_human, category, flags):
    guard = qa["human_motion_guard"]
    assert (guard["flag_minor_min"], guard["exclude_min"]) == (25, 250)
    assert guard["aggregation"] == "max_over_humans" and guard["unit"] == "substep_2ms"
    decision = classify_release(_valid(per_human), qa)
    assert decision.category == category
    assert decision.flags == flags
    if category == EXCLUDE:
        assert decision.exclude_reasons == ("human_motion_guard_blocked",)
        assert decision.retry_eligible and decision.retry_expected_to_repeat
        assert decision.checks["human_motion_guard"]["max_human_id"] == "human_01"


def test_guard_rule_without_per_human_evidence_keeps_and_flags(qa):
    evidence = _valid({})
    del evidence["human_motion_blocked_substeps_by_actor"]
    evidence["human_motion_blocked_substeps"] = 900  # the group total is not used
    decision = classify_release(evidence, qa)
    assert decision.category == KEEP
    assert decision.flags == ("guard_not_evaluated",)
    assert decision.checks["human_motion_guard"] == "not_evaluated_no_evidence"
    with pytest.raises(ValueError, match="nonnegative integer"):
        classify_release(_valid({"human_01": -1}), qa)


def test_guard_root_cause_strata_over_twenty_percent(qa):
    def decision(per_human):
        return classify_release(_valid(per_human), qa)

    rows = [("A", decision({"h": 300})) for _ in range(3)] + [
        ("A", decision({"h": 0})) for _ in range(7)
    ]
    rows += [("B", decision({"h": 300})) for _ in range(2)] + [
        ("B", decision({"h": 30})) for _ in range(8)
    ]
    found = guard_root_cause_strata(rows, qa)
    assert [item["stratum"] for item in found] == ["A"]  # 30 % > 20 %; B is exactly 20 %
    assert found[0]["action"] == "root_cause_task"
    assert found[0]["guard_excluded"] == 3 and found[0]["families"] == 10


# -------------------------------------------------------------------------------- profile


def test_profile_v3_release_settings():
    profile = load_profile(PROFILE_V3)
    assert profile["profile_version"] == 3
    assert profile["researcher_approved_for_production"] is True
    assert profile["simulation"]["human_body_twist_mode"] == "none"
    assert profile["simulation"]["human_collider_mode"] == "articulated"
    assert profile["jupedsim"]["wall_rule"] == "lane_rule_only"
    assert release_excluded_variants(profile) == {
        "step_slide_rotate": "requires_sidestep_clip_v1_1"
    }
    assert load_profile(PROFILE_V3)["profile_sha256"] == profile["profile_sha256"]
    # v2 stays loadable as a record of the failed verification.
    assert load_profile(PROFILE)["profile_version"] == 2


def test_episode_margin_follows_the_widest_playable_clip():
    profile = load_profile(PROFILE_V3)
    assert playable_clips(1.4) == ("idle", "walk")
    assert playable_clips(0.05) == ("idle",)
    assert playable_clips(1.4, ("run",)) == ("idle", "walk", "run")
    walk = episode_wall_margin(profile, max_speed_mps=1.4, human_radius_m=0.25)
    assert walk == pytest.approx(0.10539184119800915)
    run = episode_wall_margin(profile, max_speed_mps=1.4, human_radius_m=0.25, clip_overrides=("run",))
    assert run == pytest.approx(0.44616853351867025 - 0.25)
    idle = episode_wall_margin(profile, max_speed_mps=0.0, human_radius_m=0.25)
    assert idle == pytest.approx(0.2919868966978914 - 0.25)
    lane = human_lane_from_wall(profile, max_speed_mps=1.4, human_radius_m=0.25)
    assert lane == pytest.approx(0.25 + 0.10539184119800915 + 0.001)
    # The v2 shape keeps its single stored margin.
    assert episode_wall_margin(
        load_profile(PROFILE), max_speed_mps=1.4, human_radius_m=0.25
    ) == pytest.approx(0.10539184119800915)


def _tampered(tmp_path, edit, source=None):
    raw = yaml.safe_load((source or PROFILE).read_text(encoding="utf-8"))
    edit(raw)
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(raw), encoding="utf-8")
    return path


@pytest.mark.parametrize(
    ("edit", "match"),
    [
        (lambda r: r["animation"]["clip_sha256"]["casual_male"].update(walk="0" * 64), "bump profile_version"),
        (lambda r: r["animation"].update(upper_body_twist_chain=[["Torso", 1.0]]), "twist chain"),
        (lambda r: r["simulation"].update(human_body_twist_mode="hips"), "twist_mode"),
        (lambda r: r["animation"]["sidestep"].update(clip="sidestep"), "lacks the sidestep clip"),
        (lambda r: r.update(profile_version=0), "positive integer"),
        (lambda r: r["envelope"]["half_extent_max_m"].pop("run"), "envelope clips"),
        (lambda r: r["envelope"]["half_extent_max_m"].update(walk=-0.1), "positive"),
        (lambda r: r["jupedsim"].update(wall_rule="shrink"), "wall_rule"),
        (lambda r: r["cooperation"].update(release_excluded_variants={"step_slide_rotate": ""}), "reasons"),
    ],
)
def test_profile_refuses_drift(tmp_path, edit, match):
    with pytest.raises(ConfigurationError, match=match):
        load_profile(_tampered(tmp_path, edit, PROFILE_V3))


def test_profile_v2_refuses_negative_margin(tmp_path):
    with pytest.raises(ConfigurationError, match="nonnegative"):
        load_profile(_tampered(tmp_path, lambda r: r["orca"].update(wall_margin_m=-0.1)))


def test_apply_profile_stamps_version_and_episode_margin_for_every_backend():
    profile = load_profile(PROFILE_V3)
    scen = {"human_profile": {"radius_m": 0.25, "max_speed_mps": 1.4}}
    for backend in ("orca", "sfm_jupedsim", "avm_jupedsim", "csm_jupedsim", "scripted_noncoop"):
        base = {
            "simulation": {"human_collider_mode": "fixed_cylinder"},
            "scenarios": scen,
            "humans": {"backend": backend},
        }
        out = apply_profile(base, profile)
        assert base["simulation"] == {"human_collider_mode": "fixed_cylinder"}  # input untouched
        assert out["simulation"]["human_collider_mode"] == "articulated"
        assert out["simulation"]["human_body_twist_mode"] == "none"
        assert out["simulation"]["human_articulation_profile"] == {
            "profile_id": "d13_articulated",
            "profile_version": 3,
            "profile_sha256": profile["profile_sha256"],
            "wall_margin_m": pytest.approx(0.10539184119800915),
        }
        assert out["humans"]["wall_margin_m"] == pytest.approx(0.10539184119800915)
    with pytest.raises(ConfigurationError, match="human_profile"):
        apply_profile({"humans": {"backend": "orca"}}, profile)


def test_release_exclusion_brings_the_matrix_to_32_of_48():
    from narrow_nav.dataset.cooperation import (
        build_capability_matrix,
        check_combination,
        filter_plan_combinations,
        load_cooperation_config,
    )

    cfg = load_cooperation_config(ROOT / "configs/dataset/cooperation_v1.yaml")
    excluded = release_excluded_variants(load_profile(PROFILE_V3))
    plain = build_capability_matrix(cfg, human_collider_mode="articulated")
    assert plain["supported_count"] == 40 and "release_excluded_variants" not in plain
    for mode in ("articulated", "fixed_cylinder"):
        matrix = build_capability_matrix(
            cfg, human_collider_mode=mode, release_excluded_variants=excluded
        )
        assert (matrix["supported_count"], matrix["total_combinations"]) == (32, 48)
        assert matrix["release_excluded_variants"] == excluded
        reasons = {e["reason"] for e in matrix["entries"] if e["variant"] == "step_slide_rotate"}
        assert reasons == {"requires_sidestep_clip_v1_1"}
    ok, reason = check_combination(
        cfg, "orca", "H1", "step_slide_rotate",
        human_collider_mode="articulated", release_excluded_variants=excluded,
    )
    assert (ok, reason) == (False, "requires_sidestep_clip_v1_1")
    plan = filter_plan_combinations(
        cfg,
        [{"backend": "orca", "cooperation_profile": "H1", "motion_variant": "step_slide_rotate"}],
        human_collider_mode="articulated",
        release_excluded_variants=excluded,
    )
    assert plan["excluded"][0]["exclusion_reason"] == "requires_sidestep_clip_v1_1"


# ------------------------------------------------------------------------------- lane rule


def _lane_catalog(human_y):
    from narrow_nav.dataset.human_lanes import validate_catalog_human_lanes

    case = {
        "case_id": "fixture_w120",
        "layout_id": "L",
        "actors": {
            "robot": {"pose_world_m_rad": [-3.0, -0.27, 0.0], "goal_world_m": [3.0, -0.27]},
            "human_01": {"pose_world_m_rad": [2.6, human_y, 3.14], "goal_world_m": [-4.0, human_y]},
        },
        "spawn_jitter_m": {"human_01": 0.04, "robot": 0.0},
        "spawn_jitter_direction": {"human_01": [-1.0, 0.0]},
        "human_lane_rule": {"required_min_wall_distance_m": 0.25 + 0.10539184119800915},
    }
    catalog = {
        "profile": {"human_articulation_profile": "configs/dataset/d13_articulated_v3.yaml"},
        "geometry_by_layout_id": {
            "L": {"free_space_polygon_world_m": {"exterior": [[-6, -0.6], [6, -0.6], [6, 0.6], [-6, 0.6]], "holes": []}}
        },
        "cases": [case],
    }
    return validate_catalog_human_lanes, catalog


def test_lane_validator_rejects_endpoints_inside_inflated_walls():
    validate, ok = _lane_catalog(0.6 - 0.35639184119800915)
    validate(ok)
    validate, legacy = _lane_catalog(0.27)  # 0.33 m from the wall: the old P1 lane
    with pytest.raises(ValueError, match="inside the inflated walls"):
        validate(legacy)
    del ok["cases"][0]["human_lane_rule"]
    with pytest.raises(ValueError, match="missing human_lane_rule"):
        validate(ok)
    ok["profile"] = {}
    validate(ok)  # catalogs compiled without an articulated profile are not checked


# ------------------------------------------------------------------ per-human guard contract


def test_per_human_blocked_counts_contract():
    from narrow_nav.core.errors import ContractError
    from narrow_nav.core.protocols import _blocked_by_actor

    assert _blocked_by_actor((("human_01", 3), ("human_02", 5)), 6, "f")
    assert _blocked_by_actor((), 7, "f") == ()  # pre-channel callers: aggregate only
    for bad, aggregate in (
        ((("human_01", 3), ("human_02", 5)), 9),  # aggregate above the sum
        ((("human_01", 6),), 5),  # one human above the aggregate
        ((("human_01", 1), ("human_01", 1)), 1),  # repeated ID
        ((("human_01", -1),), 0),
        ((("human_01",),), 0),
    ):
        with pytest.raises(ContractError):
            _blocked_by_actor(bad, aggregate, "f")
