"""Unit tests for TASK 09.02 cooperation capability matrix, gating, and provenance."""

from math import pi
from pathlib import Path

import pytest

from narrow_nav.core.errors import ConfigurationError
from narrow_nav.core.metadata import EpisodeConfig, EpisodeMetadata
from narrow_nav.core.observations import Observation, SensorSlot
from narrow_nav.core.planar_world import PlanarWorld
from narrow_nav.core.protocols import HumanBackendConfig
from narrow_nav.core.types import Point2D
from narrow_nav.dataset.cooperation import (
    NATIVE_ENGINES,
    REACTION_CLASSES,
    assert_observation_has_no_cooperation_leakage,
    build_capability_matrix,
    build_cooperation_runtime_config,
    check_combination,
    filter_plan_combinations,
    load_cooperation_config,
    require_supported_combination,
    resolve_cooperation_settings,
)
from narrow_nav.humans.cooperation import CooperationController, CooperationProfile

ROOT = Path(__file__).resolve().parents[2]
COOP_YAML = ROOT / "configs/dataset/cooperation_v1.yaml"


def _dummy_case():
    return {
        "case_id": "fa_head_on_w210",
        "base_runtime_config": {
            "seed": 123,
            "scenarios": {
                "humans": [
                    {"id": "human_01", "initial_pose": [2.6, 0.36, -3.14159], "goal": [-4.0, 0.36]}
                ]
            },
        },
        "actors": {
            "human_01": {
                "entity_id": "human_01",
                "group_id": "group_01",
                "preferred_speed_mps": 0.8,
            }
        },
        "backend_configs": {
            "orca": {"schema_version": 1, "id": "orca", "backend": "orca", "speed_mps": 0.8, "time_horizon_s": 2.0},
            "sfm_jupedsim": {"schema_version": 1, "id": "sfm_jupedsim", "backend": "sfm_jupedsim", "desired_speed": 0.8, "reaction_time": 0.5},
            "avm_jupedsim": {"schema_version": 1, "id": "avm_jupedsim", "backend": "avm_jupedsim", "desired_speed": 0.8, "anticipation_time": 1.0},
            "csm_jupedsim": {"schema_version": 1, "id": "csm_jupedsim", "backend": "csm_jupedsim", "desired_speed": 0.8, "time_gap": 1.0},
        },
    }


def test_capability_matrix_and_versioned_exclusions():
    cfg = load_cooperation_config(COOP_YAML)
    matrix = build_capability_matrix(cfg)

    assert matrix["profile_id"] == "cooperation_v1"
    assert len(matrix["config_sha256"]) == 64
    assert len(matrix["matrix_sha256"]) == 64
    # 4 engines x 3 profiles x 4 variants (steady, stop_go_turn, late_hesitant, step_slide_rotate)
    assert matrix["total_combinations"] == 48
    # steady: 12, stop_go_turn: 12, late_hesitant: 8 (H1, H2 only) = 32 supported
    assert matrix["supported_count"] == 32
    # late_hesitant+H3: 4, step_slide_rotate: 12 = 16 unsupported
    assert matrix["unsupported_count"] == 16

    for engine in NATIVE_ENGINES:
        for profile in REACTION_CLASSES:
            ok, reason = check_combination(cfg, engine, profile, "step_slide_rotate")
            assert not ok and reason == "yaw_invariant_physical_footprint"
            with pytest.raises(ValueError, match="yaw_invariant_physical_footprint"):
                require_supported_combination(cfg, engine, profile, "step_slide_rotate")

        ok_h3_late, reason_h3_late = check_combination(cfg, engine, "H3", "late_hesitant")
        assert not ok_h3_late
        assert reason_h3_late == "h3_has_no_proactive_reaction_to_delay_or_hesitate"
        with pytest.raises(ValueError, match="h3_has_no_proactive_reaction"):
            require_supported_combination(cfg, engine, "H3", "late_hesitant")

        for profile in ("H1", "H2"):
            assert check_combination(cfg, engine, profile, "late_hesitant") == (True, None)
        for profile in REACTION_CLASSES:
            assert check_combination(cfg, engine, profile, "steady") == (True, None)
            assert check_combination(cfg, engine, profile, "stop_go_turn") == (True, None)


def test_plan_filter_excludes_unsupported_without_relabeling():
    cfg = load_cooperation_config(COOP_YAML)
    plan_items = [
        {"planned_id": "p1", "backend": "orca", "cooperation_profile": "H1", "motion_variant": "steady"},
        {"planned_id": "p2", "backend": "sfm_jupedsim", "cooperation_profile": "H3", "motion_variant": "late_hesitant"},
        {"planned_id": "p3", "backend": "csm_jupedsim", "cooperation_profile": "H1", "motion_variant": "step_slide_rotate"},
        {"planned_id": "p4", "backend": "avm_jupedsim", "cooperation_profile": "H2", "motion_variant": "stop_go_turn"},
    ]
    filtered = filter_plan_combinations(cfg, plan_items)
    assert [x["planned_id"] for x in filtered["eligible"]] == ["p1", "p4"]
    assert [x["planned_id"] for x in filtered["excluded"]] == ["p2", "p3"]
    assert all(x["cooperation_config_version"] == "cooperation_v1" for x in filtered["eligible"])
    assert filtered["excluded"][0]["exclusion_reason"] == "h3_has_no_proactive_reaction_to_delay_or_hesitate"
    assert filtered["excluded"][1]["exclusion_reason"] == "yaw_invariant_physical_footprint"
    # Never relabels excluded items
    assert filtered["excluded"][0]["cooperation_profile"] == "H3"
    assert filtered["excluded"][1]["motion_variant"] == "step_slide_rotate"


def test_seeded_schedule_determinism_and_provenance_contract():
    cfg = load_cooperation_config(COOP_YAML)
    case = _dummy_case()

    block_a, prov_a = resolve_cooperation_settings(
        cfg, case, backend_id="orca", episode_seed=902001, reaction_classes="H1", variants="stop_go_turn"
    )
    block_b, prov_b = resolve_cooperation_settings(
        cfg, case, backend_id="orca", episode_seed=902001, reaction_classes="H1", variants="stop_go_turn"
    )
    assert block_a == block_b
    assert prov_a == prov_b

    h1 = prov_a["human_01"]
    assert h1["entity_id"] == "human_01"
    assert h1["group_id"] == "group_01"
    assert h1["motion_engine"] == "orca"
    assert h1["reaction_class_gt"] == "H1"
    assert h1["reaction_class_gt_channel"] == "ground_truth_only"
    assert h1["inference_feature"] is False
    assert h1["desired_motion_capability"]["available"] is True
    assert h1["parameters"]["reaction_delay_s"] == pytest.approx(0.1)
    assert h1["parameters"]["exogenous_schedule"]["pause"]["reason"] == "waiting_for_scheduled_pickup"
    assert h1["parameters"]["exogenous_schedule"]["turn"]["reason"] == "approach_pickup_waypoint"

    _, prov_sfm = resolve_cooperation_settings(
        cfg, case, backend_id="sfm_jupedsim", episode_seed=902001, reaction_classes="H3", variants="steady"
    )
    h3 = prov_sfm["human_01"]
    assert h3["desired_motion_capability"]["available"] is False
    assert h3["desired_motion_capability"]["reason"] == "engine_does_not_expose_native_desired_velocity"
    assert h3["parameters"]["reaction_delay_s"] is None
    assert h3["parameters"]["reaction_delay_status"] == "not_applicable_h3"


def test_h3_controller_rejects_proactive_parameters():
    pytest.importorskip("shapely")
    floor = (Point2D(-5, -2), Point2D(5, -2), Point2D(5, 2), Point2D(-5, 2))
    world = PlanarWorld(floors=(floor,), solids=(), projection_error_m=0.0)
    base_actor = {
        "reaction_class_gt": "H3",
        "behavior_profile": "cooperation_v1:H3:steady",
        "profile": {"lookahead_s": 0.0, "extra_clearance_m": 0.0, "delay_ticks": 0, "speed_scale": 1.0, "lateral_m": 0.0},
        "preferred_speed_mps": 0.8,
        "group_id": None,
        "added_delay_ticks": 0,
        "hesitation_ticks": 0,
        "pause": None,
        "turn": None,
    }
    bad_variants = [
        {"profile": {**base_actor["profile"], "lookahead_s": 1.0}},
        {"profile": {**base_actor["profile"], "extra_clearance_m": 0.2}},
        {"profile": {**base_actor["profile"], "delay_ticks": 1}},
        {"added_delay_ticks": 3},
        {"hesitation_ticks": 5},
        {"shoulder_yaw_offset_rad": pi / 2.0},
    ]
    for override in bad_variants:
        actor = {**base_actor, **override}
        settings = {
            "schema_version": 1,
            "lateral_forward_m": 0.55,
            "release_hold_ticks": 3,
            "actors": {"human_01": actor},
        }
        cfg = HumanBackendConfig(
            parameters={"cooperation": settings},
            control_dt_ns=100_000_000,
            goal_tolerance_m=0.1,
            max_acceleration_mps2=2.0,
            max_speed_mps=1.5,
            planar_world=world,
        )
        with pytest.raises(ConfigurationError):
            CooperationController.from_config(cfg, ("human_01",))

    with pytest.raises(ConfigurationError):
        CooperationProfile(lookahead_s=-0.1, extra_clearance_m=0.0, delay_ticks=0, speed_scale=1.0, lateral_m=0.0)


def test_articulated_mode_enables_step_slide_rotate_for_h1_h2_only():
    """D13: Articulated human collider mode unlocks step_slide_rotate on H1/H2 (40/48), keeping H3 excluded."""
    cfg = load_cooperation_config(COOP_YAML)
    matrix_art = build_capability_matrix(cfg, human_collider_mode="articulated")
    assert matrix_art["human_collider_mode"] == "articulated"
    assert matrix_art["total_combinations"] == 48
    assert matrix_art["supported_count"] == 40
    assert matrix_art["unsupported_count"] == 8

    for engine in NATIVE_ENGINES:
        for profile in ("H1", "H2"):
            assert check_combination(
                cfg, engine, profile, "step_slide_rotate", human_collider_mode="articulated"
            ) == (True, None)
        ok_h3, reason_h3 = check_combination(
            cfg, engine, "H3", "step_slide_rotate", human_collider_mode="articulated"
        )
        assert not ok_h3 and reason_h3 == "h3_has_no_proactive_reaction_to_step_slide_rotate"

    case = _dummy_case()
    block, prov = resolve_cooperation_settings(
        cfg,
        case,
        backend_id="orca",
        episode_seed=90209,
        reaction_classes="H1",
        variants="step_slide_rotate",
        human_collider_mode="articulated",
    )
    assert block["actors"]["human_01"]["shoulder_yaw_offset_rad"] == pytest.approx(pi / 2.0)
    assert prov["human_01"]["parameters"]["shoulder_yaw_offset_rad"] == pytest.approx(pi / 2.0)
    assert prov["human_01"]["human_collider_mode"] == "articulated"

    rt = build_cooperation_runtime_config(
        case,
        backend_id="orca",
        episode_seed=90209,
        cooperation_block=block,
        human_collider_mode="articulated",
    )
    assert rt.simulation.human_collider_mode == "articulated"
    assert rt.simulation.human_visuals == "quaternius"


def test_observation_leakage_guard():
    meta = EpisodeMetadata(
        run_id="coop_unit",
        episode_ordinal=0,
        config=EpisodeConfig("s", 1, 50_000_000, 2_000_000, 1_000_000_000),
        config_sha256="0" * 64,
        git_commit="0" * 40,
        git_dirty=False,
    )
    clean_obs = Observation(meta.stamp(0), (SensorSlot("depth", "missing", reason="not_configured"),))
    assert_observation_has_no_cooperation_leakage(clean_obs)
    leaked_obs = Observation(meta.stamp(0), (SensorSlot("reaction_class_gt", "missing", reason="bad"),))
    with pytest.raises(AssertionError, match="reaction_class_gt"):
        assert_observation_has_no_cooperation_leakage(leaked_obs)
