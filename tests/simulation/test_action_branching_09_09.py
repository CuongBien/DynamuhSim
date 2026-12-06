"""TASK 09.09 test suite: Closed-loop interaction & counterfactual action branches.

Covers all Required Tests T01-T10 from ``docs/tasks/dataset/TASK_09_09.md`` on native
MuJoCo with TASK 09.01 catalog & MasterEpisodePlan, TASK 09.02 H1-H3 cooperation &
exogenous schedules, TASK 09.06 causal sensors/tracker, TASK 09.07 MPPI baseline,
TASK 09.08 MPPI trace recorder, and TASK 09.10 P5 evaluation.
Emits structured JSON verification evidence to ``runs/task_09_09_local/evidence/``.
"""

from __future__ import annotations

import json
from copy import deepcopy
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from omegaconf import OmegaConf

from narrow_nav.core.errors import ContractError
from narrow_nav.dataset.action_branching import (
    build_action_conditioned_label_record,
    execute_branch_family,
    load_action_branching_config,
    make_natural_closed_loop_spec,
    make_scripted_candidate_plan,
    measure_branch_response_divergence,
    validate_branch_family_splits,
)
from narrow_nav.dataset.cooperation import (
    build_cooperation_runtime_config,
    load_cooperation_config,
    resolve_cooperation_settings,
)
from narrow_nav.dataset.master_plan import MasterEpisodePlan
from narrow_nav.evaluation import load_p5_protocol_config
from narrow_nav.navigation import (
    MPPITraceReader,
    load_mppi_baseline_config,
    load_mppi_trace_profile,
)
from narrow_nav.simulation.configuration import compose_config
from tests.native_jupedsim import requires_native_jupedsim

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG_DIR = REPO_ROOT / "configs"
BRANCH_CFG_PATH = CONFIG_DIR / "dataset" / "action_branching_v1.yaml"
COOP_CFG_PATH = CONFIG_DIR / "dataset" / "cooperation_v1.yaml"
MPPI_CFG_PATH = CONFIG_DIR / "navigation" / "mppi_baseline_v1.yaml"
TRACE_CFG_PATH = CONFIG_DIR / "navigation" / "mppi_trace_v1.yaml"
P5_CFG_PATH = CONFIG_DIR / "evaluation" / "p5_protocol_v1.yaml"
CATALOG_PATH = REPO_ROOT / "runs" / "task_09_01_local" / "catalog.json"
EVIDENCE_DIR = REPO_ROOT / "runs" / "task_09_09_local" / "evidence"


def _write_evidence(name: str, payload: dict[str, Any]) -> Path:
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    path = EVIDENCE_DIR / f"{name}.json"
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    return path


def _load_catalog() -> dict[str, Any]:
    return json.loads(CATALOG_PATH.read_text(encoding="utf-8"))


def _get_case(case_id: str) -> dict[str, Any]:
    cat = _load_catalog()
    for c in cat["cases"]:
        if c["case_id"] == case_id:
            return c
    raise KeyError(f"catalog case {case_id!r} not found")


def _build_branch_sim_cfg(
    case: dict[str, Any],
    *,
    backend_id: str = "orca",
    episode_seed: int = 90901,
    reaction_class: str = "H1",
    variant: str = "steady",
    include_depth: bool = True,
    duration_ns: int = 12_000_000_000,
    goal_override_xy: list[float] | None = None,
    human_start_override: list[float] | None = None,
) -> Any:
    """Attach TASK 09.02 cooperation + full_p22 sensors + P5 experiments onto a P1 catalog case."""
    coop_cfg = load_cooperation_config(COOP_CFG_PATH)
    coop_block, _ = resolve_cooperation_settings(
        coop_cfg,
        case,
        backend_id=backend_id,
        episode_seed=episode_seed,
        reaction_classes=reaction_class,
        variants=variant,
    )
    base_cfg = build_cooperation_runtime_config(
        case,
        backend_id=backend_id,
        episode_seed=episode_seed,
        cooperation_block=coop_block,
        duration_ns=duration_ns,
        human_visuals="proxy",
        terminate_on_contact=True,
    )
    raw = OmegaConf.to_container(base_cfg, resolve=True)
    assert isinstance(raw, dict)
    sensor_config = compose_config(
        CONFIG_DIR,
        overrides=(
            "robots=mecanum_robot",
            "sensors=full_p22",
            "simulation.observation_sensors=[depth,lidar,imu,wheel_encoder,odometry]",
        ),
    )
    sensors_raw = OmegaConf.to_container(sensor_config.sensors, resolve=True)
    assert isinstance(sensors_raw, dict)
    if include_depth:
        raw["sensors"] = sensors_raw
        raw["simulation"]["observation_sensors"] = [
            "depth",
            "lidar",
            "imu",
            "wheel_encoder",
            "odometry",
        ]
    else:
        sensors_raw["depth"] = None
        raw["sensors"] = sensors_raw
        raw["simulation"]["observation_sensors"] = [
            "lidar",
            "imu",
            "wheel_encoder",
            "odometry",
        ]
    raw["experiments"]["goal_tolerance_m"] = 0.33154018
    raw["experiments"]["goal_strict_inequality"] = False
    raw["experiments"]["terminate_on_contact"] = True
    if goal_override_xy is not None:
        raw["scenarios"]["robot"]["goal"] = goal_override_xy
    if human_start_override is not None:
        raw["scenarios"]["humans"][0]["initial_pose"] = human_start_override
    return OmegaConf.create(raw)


def test_t01_active_human_depth_and_mppi_closed_loop(tmp_path: Path) -> None:
    """T01: Active ORCA H1 human + D435i Depth + LiDAR/Proprio + MPPI closed-loop observational trace."""
    branch_cfg = load_action_branching_config(BRANCH_CFG_PATH)
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    trace_profile, _ = load_mppi_trace_profile(TRACE_CFG_PATH, "pilot_full_p23")
    p5_proto = load_p5_protocol_config(P5_CFG_PATH)
    case = _get_case("fa_head_on_w210")

    sim_cfg = _build_branch_sim_cfg(
        case,
        backend_id="orca",
        episode_seed=90901,
        reaction_class="H1",
        variant="steady",
        include_depth=True,
    )
    fam = execute_branch_family(
        sim_cfg,
        branch_family_id="fam_t01_obs",
        split="train",
        episode_seed=90901,
        mppi_seed=190901,
        anchor_time_ns=2_000_000_000,
        human_backend_id="orca",
        mppi_cfg=mppi_cfg,
        branch_cfg=branch_cfg,
        branch_specs=[make_natural_closed_loop_spec()],
        p5_protocol=p5_proto,
        shortest_feasible_path_m=float(case["shortest_feasible_path_m"]),
        scene_feasibility_status=case["feasibility"]["classification"],
        include_depth=True,
        trace_root_dir=tmp_path / "t01_traces",
        trace_profile=trace_profile,
    )
    b = fam["branches"][0]
    assert b["data_regime"] == "observational_natural_closed_loop"
    assert b["supports_counterfactual_causality_claim"] is False
    assert b["depth_samples_total"] >= 95
    assert b["published_mppi_trace_dir"] is not None
    tr_ver = MPPITraceReader(Path(b["published_mppi_trace_dir"])).verify_integrity()
    assert tr_ver["verified"] is True
    assert b["p5_evaluation"]["evaluation_summary"]["collisions"] == 0

    h_init_xy = np.asarray(
        case["base_runtime_config"]["scenarios"]["humans"][0]["initial_pose"][:2],
        dtype=np.float64,
    )
    h_pos = b["future_10hz"]["future_human_states_10hz"][
        b["future_10hz"]["valid_horizon_mask"], 0, :2
    ]
    human_post_travel_m = float(np.sum(np.linalg.norm(np.diff(h_pos, axis=0), axis=1)))
    human_total_disp_m = float(np.linalg.norm(h_pos[-1] - h_init_xy))
    assert human_total_disp_m > 1.0
    assert human_post_travel_m > 0.15

    _write_evidence(
        "t01_active_human_depth_mppi",
        {
            "test": "T01",
            "status": "PASS",
            "branching_config_sha256": branch_cfg.config_sha256,
            "data_regime": b["data_regime"],
            "supports_counterfactual_causality_claim": b[
                "supports_counterfactual_causality_claim"
            ],
            "depth_samples_total": b["depth_samples_total"],
            "mppi_trace_verified": tr_ver["verified"],
            "mppi_trace_plans": tr_ver["num_plans"],
            "human_total_displacement_m": round(human_total_disp_m, 4),
            "human_post_anchor_travel_m": round(human_post_travel_m, 4),
            "collisions": b["p5_evaluation"]["evaluation_summary"]["collisions"],
        },
    )


def test_t02_common_prefix_parity_physics_sensors_tracker_and_controller() -> None:
    """T02: Bit-exact common-prefix parity across physics, human backend, sensors (Depth+LiDAR+Proprio), tracker & MPPI."""
    branch_cfg = load_action_branching_config(BRANCH_CFG_PATH)
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    case = _get_case("fa_head_on_w210")

    sim_cfg = _build_branch_sim_cfg(
        case,
        backend_id="orca",
        episode_seed=90902,
        reaction_class="H1",
        variant="steady",
        include_depth=True,
    )
    fam = execute_branch_family(
        sim_cfg,
        branch_family_id="fam_t02_parity",
        split="train",
        episode_seed=90902,
        mppi_seed=190902,
        anchor_time_ns=2_000_000_000,
        human_backend_id="orca",
        mppi_cfg=mppi_cfg,
        branch_cfg=branch_cfg,
        branch_specs=[
            make_scripted_candidate_plan("scripted_advance", branch_cfg),
            make_scripted_candidate_plan("scripted_stop", branch_cfg),
            make_scripted_candidate_plan("scripted_lateral_right", branch_cfg),
        ],
        include_depth=True,
    )
    assert fam["prefix_parity_verified"] is True
    assert fam["interventional_branch_count"] == 3
    fps = [b["prefix_fingerprint"] for b in fam["branches"]]
    assert fps[0] == fps[1] == fps[2]
    assert fps[0]["sensor_sample_count_up_to_anchor"] > 500  # 100 Hz IMU/Enc/Odom + 20 Hz Depth + 10 Hz LiDAR

    # Negative guard: comparing branches with mismatched prefix fingerprint must raise ContractError.
    tampered = deepcopy(fam["branches"][1])
    tampered["prefix_fingerprint"]["mppi_controller_sha256"] = "0" * 64
    with pytest.raises(ContractError, match="prefix fingerprint"):
        measure_branch_response_divergence(fam["branches"][0], tampered)

    _write_evidence(
        "t02_common_prefix_parity",
        {
            "test": "T02",
            "status": "PASS",
            "branch_count": len(fps),
            "prefix_fingerprint": fps[0],
            "mismatched_prefix_rejected": True,
        },
    )


def test_t03_branch_command_executed_vs_proposed_and_safety_masks() -> None:
    """T03: Preserve proposed/filtered/limited/executed separately & mask safety/clip overrides."""
    branch_cfg = load_action_branching_config(BRANCH_CFG_PATH)
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    p5_proto = load_p5_protocol_config(P5_CFG_PATH)
    case = _get_case("fa_head_on_w120")

    # Tight 1.2 m corridor: scripted_lateral_right drives sideways toward the right corridor
    # wall (away from the human on the left), engaging the active observable
    # lidar_proximity_shield cleanly with 0 collisions. Its 0.45 m strafe exceeds the
    # ~0.34 m from the anchor pose to the shield distance; the left wall sits ~0.40 m away,
    # so lateral_left only reached it when the MPPI prefix left the robot yawed left.
    sim_cfg = _build_branch_sim_cfg(
        case,
        backend_id="orca",
        episode_seed=90903,
        reaction_class="H2",
        variant="steady",
        include_depth=False,
    )
    fam = execute_branch_family(
        sim_cfg,
        branch_family_id="fam_t03_safety_masks",
        split="train",
        episode_seed=90903,
        mppi_seed=190903,
        anchor_time_ns=2_000_000_000,
        human_backend_id="orca",
        mppi_cfg=mppi_cfg,
        branch_cfg=branch_cfg,
        branch_specs=[
            make_scripted_candidate_plan("scripted_lateral_right", branch_cfg),
            make_scripted_candidate_plan("scripted_advance", branch_cfg),
            make_scripted_candidate_plan("scripted_stop", branch_cfg),
        ],
        p5_protocol=p5_proto,
        include_depth=False,
    )
    b_lat = fam["branches"][0]
    b_adv = fam["branches"][1]
    b_stop = fam["branches"][2]
    assert b_lat["safety_shield_active"] is True
    assert b_lat["stress_test_safety_disabled"] is False

    # Native 50 ms channels exist and preserve real execution discrepancy vs proposed.
    nat = b_lat["post_native_50ms"]
    assert nat["requested"].shape == nat["limited"].shape == nat["executed"].shape
    assert not np.array_equal(nat["requested"], nat["executed"])

    f10 = b_lat["future_10hz"]
    valid = f10["valid_horizon_mask"]
    shield_10hz = f10["safety_intervened_10hz_mask"]
    matched_10hz = f10["applied_matches_candidate_mask"]
    assert int(np.sum(shield_10hz)) >= 1
    assert int(np.sum(matched_10hz)) >= 1
    # Any safety-intervened interval MUST be masked out of applied_matches_candidate_mask!
    assert not np.any(shield_10hz & matched_10hz)
    # No forced collision from disabling safety!
    assert b_lat["p5_evaluation"]["evaluation_summary"]["collisions"] == 0

    lbl_lat = build_action_conditioned_label_record(b_lat)
    obj_req = lbl_lat["conditioning_objectives"]["requested_intervention_conditioning"]
    obj_app = lbl_lat["conditioning_objectives"]["applied_sequence_conditioning"]
    assert obj_req["eligible"] is True
    assert obj_app["eligible"] is True
    assert np.array_equal(obj_req["mask"], valid)
    assert np.array_equal(obj_app["mask"], valid & matched_10hz)
    assert obj_app["masked_out_safety_or_clip_count"] >= int(np.sum(shield_10hz))
    shield_reasons = sorted(
        {r for r in nat["safety_override_reasons"] if r is not None}
    )

    _write_evidence(
        "t03_executed_vs_proposed_safety_masks",
        {
            "test": "T03",
            "status": "PASS",
            "lateral_valid_10hz_steps": int(np.sum(valid)),
            "lateral_safety_intervened_10hz_steps": int(np.sum(shield_10hz)),
            "lateral_safety_reasons": shield_reasons,
            "lateral_applied_matched_10hz_steps": int(np.sum(matched_10hz)),
            "lateral_masked_out_count": obj_app["masked_out_safety_or_clip_count"],
            "lateral_collisions": b_lat["p5_evaluation"]["evaluation_summary"]["collisions"],
            "advance_applied_matched_10hz_steps": int(
                np.sum(b_adv["future_10hz"]["applied_matches_candidate_mask"])
            ),
            "stop_applied_matched_10hz_steps": int(
                np.sum(b_stop["future_10hz"]["applied_matches_candidate_mask"])
            ),
            "command_hold_convention": b_lat["command_hold_convention"],
        },
    )


def test_t04_same_exogenous_human_events_across_branches() -> None:
    """T04: Paired branches share identical seeded exogenous human events (stop_go_turn pause & turn)."""
    branch_cfg = load_action_branching_config(BRANCH_CFG_PATH)
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    case = _get_case("fa_head_on_w210")

    sim_cfg = _build_branch_sim_cfg(
        case,
        backend_id="orca",
        episode_seed=90904,
        reaction_class="H1",
        variant="stop_go_turn",
        include_depth=False,
    )
    fam = execute_branch_family(
        sim_cfg,
        branch_family_id="fam_t04_exogenous",
        split="train",
        episode_seed=90904,
        mppi_seed=190904,
        anchor_time_ns=2_000_000_000,
        human_backend_id="orca",
        mppi_cfg=mppi_cfg,
        branch_cfg=branch_cfg,
        branch_specs=[
            make_scripted_candidate_plan("scripted_advance", branch_cfg),
            make_scripted_candidate_plan("scripted_stop", branch_cfg),
        ],
        include_depth=False,
    )
    assert fam["exogenous_human_events_matched"] is True
    exo_a = fam["branches"][0]["exogenous_human_schedule"]
    exo_b = fam["branches"][1]["exogenous_human_schedule"]
    assert exo_a == exo_b
    assert exo_a["cooperation_active"] is True
    actor0 = next(iter(exo_a["actors"].values()))
    assert actor0["pause"] is not None
    assert actor0["turn"] is not None
    assert actor0["pause"]["reason"] == "waiting_for_scheduled_pickup"
    assert actor0["turn"]["reason"] == "approach_pickup_waypoint"
    # Verify scheduled events actually fired during post-anchor rollout on both branches.
    assert len(fam["branches"][0]["post_exogenous_events_seen"]) > 0
    assert len(fam["branches"][1]["post_exogenous_events_seen"]) > 0

    _write_evidence(
        "t04_same_exogenous_human_events",
        {
            "test": "T04",
            "status": "PASS",
            "exogenous_human_schedule": exo_a,
            "branch_a_exogenous_ticks": len(
                fam["branches"][0]["post_exogenous_events_seen"]
            ),
            "branch_b_exogenous_ticks": len(
                fam["branches"][1]["post_exogenous_events_seen"]
            ),
        },
    )


def test_t05_correct_action_conditioned_label_join() -> None:
    """T05: Verify exact action-conditioned label join & separation of observational vs interventional regimes."""
    branch_cfg = load_action_branching_config(BRANCH_CFG_PATH)
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    case = _get_case("fa_head_on_w210")

    sim_cfg = _build_branch_sim_cfg(
        case,
        backend_id="orca",
        episode_seed=90905,
        reaction_class="H1",
        variant="steady",
        include_depth=False,
    )
    fam = execute_branch_family(
        sim_cfg,
        branch_family_id="fam_t05_labels",
        split="validation",
        episode_seed=90905,
        mppi_seed=190905,
        anchor_time_ns=2_000_000_000,
        human_backend_id="orca",
        mppi_cfg=mppi_cfg,
        branch_cfg=branch_cfg,
        branch_specs=[
            make_natural_closed_loop_spec(),
            make_scripted_candidate_plan("scripted_advance", branch_cfg),
            make_scripted_candidate_plan("scripted_stop", branch_cfg),
        ],
        include_depth=False,
    )
    labels = [build_action_conditioned_label_record(b) for b in fam["branches"]]
    lbl_obs, lbl_adv, lbl_stop = labels

    # Observational closed-loop run MUST NOT claim counterfactual causality or anchor-known future sequence!
    assert lbl_obs["data_regime"] == "observational_natural_closed_loop"
    assert lbl_obs["supports_counterfactual_causality_claim"] is False
    assert lbl_obs["known_before_anchor"] is False
    assert lbl_obs["conditioning_objectives"]["requested_intervention_conditioning"]["eligible"] is False

    # Paired interventional branches DO support counterfactual causality and join cleanly to their own rollouts.
    for lbl, b in ((lbl_adv, fam["branches"][1]), (lbl_stop, fam["branches"][2])):
        assert lbl["data_regime"] == "interventional_counterfactual"
        assert lbl["supports_counterfactual_causality_claim"] is True
        assert lbl["known_before_anchor"] is True
        assert lbl["executed_branch_id"] == b["executed_branch_id"]
        assert lbl["candidate_id"] == b["candidate_id"]
        assert lbl["future_timestamps_ns"][0] == 2_100_000_000
        assert lbl["future_timestamps_ns"][-1] == 5_000_000_000
        assert lbl["closed_loop_future_applied_10hz"]["offline_dynamics_supervision_only"] is True
        assert lbl["closed_loop_future_applied_10hz"]["inference_available_at_anchor"] is False
        assert np.array_equal(
            lbl["future_human_states_10hz"],
            b["future_10hz"]["future_human_states_10hz"],
            equal_nan=True,
        )

    # Labels for advance vs stop MUST NOT be swapped or identical (robot trajectories diverge > 0.8 m).
    div = measure_branch_response_divergence(fam["branches"][1], fam["branches"][2])
    assert div["max_robot_delta_m"] > 0.8

    _write_evidence(
        "t05_action_conditioned_label_join",
        {
            "test": "T05",
            "status": "PASS",
            "observational_supports_counterfactual": lbl_obs[
                "supports_counterfactual_causality_claim"
            ],
            "interventional_supports_counterfactual": [
                lbl_adv["supports_counterfactual_causality_claim"],
                lbl_stop["supports_counterfactual_causality_claim"],
            ],
            "future_horizon_len": len(lbl_adv["future_timestamps_ns"]),
            "advance_vs_stop_robot_delta_m": round(div["max_robot_delta_m"], 4),
            "advance_vs_stop_human_delta_m": round(div["max_human_delta_m"], 4),
        },
    )


def test_t06_no_fake_unexecuted_mppi_candidates_as_labels() -> None:
    """T06: Only the 1 executed MPPI candidate yields a label; B-1 unexecuted candidates are rejected."""
    branch_cfg = load_action_branching_config(BRANCH_CFG_PATH)
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    case = _get_case("fa_head_on_w210")

    sim_cfg = _build_branch_sim_cfg(
        case,
        backend_id="orca",
        episode_seed=90906,
        reaction_class="H1",
        variant="steady",
        include_depth=False,
    )
    fam = execute_branch_family(
        sim_cfg,
        branch_family_id="fam_t06_mppi_cand",
        split="train",
        episode_seed=90906,
        mppi_seed=190906,
        anchor_time_ns=2_000_000_000,
        human_backend_id="orca",
        mppi_cfg=mppi_cfg,
        branch_cfg=branch_cfg,
        branch_specs=[
            "mppi_selected_open_loop",
            make_scripted_candidate_plan("scripted_stop", branch_cfg),
        ],
        include_depth=False,
    )
    b_mppi = fam["branches"][0]
    assert b_mppi["candidate_source"] == "anchor_mppi_selected_control_sequence"
    assert b_mppi["extension_policy"] == "none_exact_horizon_match"
    assert b_mppi["future_10hz"]["proposed_candidate_10hz"].shape == (30, 3)
    assert b_mppi["executed_candidate_count"] == 1
    assert b_mppi["unexecuted_mppi_candidates_excluded_from_labels"] == mppi_cfg.num_samples - 1
    assert b_mppi["unexecuted_candidate_human_labels_generated"] is False

    lbl = build_action_conditioned_label_record(b_mppi)
    assert lbl["unexecuted_candidate_human_labels_generated"] is False

    # Negative guard: unexecuted MPPI candidate MUST be rejected by label builder!
    fake_unexecuted = deepcopy(b_mppi)
    fake_unexecuted["executed_in_simulator"] = False
    with pytest.raises(ContractError, match="unexecuted candidate"):
        build_action_conditioned_label_record(fake_unexecuted)

    _write_evidence(
        "t06_no_fake_unexecuted_candidates",
        {
            "test": "T06",
            "status": "PASS",
            "anchor_mppi_num_samples": b_mppi["anchor_mppi_num_samples"],
            "executed_candidate_count": b_mppi["executed_candidate_count"],
            "unexecuted_excluded_count": b_mppi[
                "unexecuted_mppi_candidates_excluded_from_labels"
            ],
            "extension_policy": b_mppi["extension_policy"],
            "unexecuted_candidate_rejected": True,
        },
    )


@requires_native_jupedsim
def test_t07_different_human_response_on_suitable_fixtures_including_h3_and_doorway() -> None:
    """T07: Measure real human response divergence across FA-H1, FA-H3, ND doorway 0.90 m, and SFM JuPedSim."""
    branch_cfg = load_action_branching_config(BRANCH_CFG_PATH)
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    p5_proto = load_p5_protocol_config(P5_CFG_PATH)

    # 1. FA head-on H1 (ORCA): advance vs stop vs lateral_right vs turn_left.
    fa_case = _get_case("fa_head_on_w210")
    cfg_fa_h1 = _build_branch_sim_cfg(
        fa_case, backend_id="orca", episode_seed=90907, reaction_class="H1", include_depth=False
    )
    fam_fa_h1 = execute_branch_family(
        cfg_fa_h1,
        branch_family_id="fam_t07_fa_h1",
        split="test",
        episode_seed=90907,
        mppi_seed=190907,
        anchor_time_ns=2_000_000_000,
        human_backend_id="orca",
        mppi_cfg=mppi_cfg,
        branch_cfg=branch_cfg,
        branch_specs=[
            make_scripted_candidate_plan("scripted_advance", branch_cfg),
            make_scripted_candidate_plan("scripted_stop", branch_cfg),
            make_scripted_candidate_plan("scripted_lateral_right", branch_cfg),
            make_scripted_candidate_plan("scripted_turn_left", branch_cfg),
        ],
        p5_protocol=p5_proto,
        include_depth=False,
    )
    div_fa_h1 = measure_branch_response_divergence(
        fam_fa_h1["branches"][0], fam_fa_h1["branches"][1]
    )
    div_fa_h1_lat = measure_branch_response_divergence(
        fam_fa_h1["branches"][0], fam_fa_h1["branches"][2]
    )
    assert div_fa_h1["max_human_delta_m"] > 0.15

    # 2. FA head-on H3 (ORCA, non-proactive cooperation): operational solver still responds differently!
    # H3 never yields proactively, so the contrast must bring the robot into the human's lane
    # (y = +0.36): scripted_lateral_left vs scripted_stop. A straight scripted_advance keeps the
    # lane offset set by the MPPI prefix heading and, under the H=30 horizon, stays ~0.5 m
    # below the human, where ORCA has no operational reason to deviate.
    cfg_fa_h3 = _build_branch_sim_cfg(
        fa_case, backend_id="orca", episode_seed=90908, reaction_class="H3", include_depth=False
    )
    fam_fa_h3 = execute_branch_family(
        cfg_fa_h3,
        branch_family_id="fam_t07_fa_h3",
        split="test",
        episode_seed=90908,
        mppi_seed=190908,
        anchor_time_ns=2_000_000_000,
        human_backend_id="orca",
        mppi_cfg=mppi_cfg,
        branch_cfg=branch_cfg,
        branch_specs=[
            make_scripted_candidate_plan("scripted_lateral_left", branch_cfg),
            make_scripted_candidate_plan("scripted_stop", branch_cfg),
        ],
        p5_protocol=p5_proto,
        include_depth=False,
    )
    div_fa_h3 = measure_branch_response_divergence(
        fam_fa_h3["branches"][0], fam_fa_h3["branches"][1]
    )
    assert div_fa_h3["max_human_delta_m"] > 0.05
    assert (
        next(iter(fam_fa_h3["exogenous_human_schedule"]["actors"].values()))[
            "reaction_class_gt"
        ]
        == "H3"
    )

    # 3. ND narrow doorway w=0.90 m (ORCA H1): advance toward doorway vs stop/yield outside jamb!
    nd_case = _get_case("nd_doorway_wait_w090")
    cfg_nd = _build_branch_sim_cfg(
        nd_case, backend_id="orca", episode_seed=90909, reaction_class="H1", include_depth=False
    )
    fam_nd = execute_branch_family(
        cfg_nd,
        branch_family_id="fam_t07_nd_doorway",
        split="test",
        episode_seed=90909,
        mppi_seed=190909,
        anchor_time_ns=2_000_000_000,
        human_backend_id="orca",
        mppi_cfg=mppi_cfg,
        branch_cfg=branch_cfg,
        branch_specs=[
            make_scripted_candidate_plan("scripted_advance", branch_cfg),
            make_scripted_candidate_plan("scripted_stop", branch_cfg),
        ],
        p5_protocol=p5_proto,
        include_depth=False,
    )
    div_nd = measure_branch_response_divergence(
        fam_nd["branches"][0], fam_nd["branches"][1]
    )
    assert div_nd["max_human_delta_m"] > 0.05

    # 4. JuPedSim SFM backend multi-engine verification (FA head-on H1).
    cfg_sfm = _build_branch_sim_cfg(
        fa_case,
        backend_id="sfm_jupedsim",
        episode_seed=90910,
        reaction_class="H1",
        include_depth=False,
    )
    fam_sfm = execute_branch_family(
        cfg_sfm,
        branch_family_id="fam_t07_fa_sfm",
        split="test",
        episode_seed=90910,
        mppi_seed=190910,
        anchor_time_ns=2_000_000_000,
        human_backend_id="sfm_jupedsim",
        mppi_cfg=mppi_cfg,
        branch_cfg=branch_cfg,
        branch_specs=[
            make_scripted_candidate_plan("scripted_advance", branch_cfg),
            make_scripted_candidate_plan("scripted_stop", branch_cfg),
        ],
        p5_protocol=p5_proto,
        include_depth=False,
    )
    div_sfm = measure_branch_response_divergence(
        fam_sfm["branches"][0], fam_sfm["branches"][1]
    )
    assert div_sfm["max_human_delta_m"] > 0.10

    _write_evidence(
        "t07_different_human_response",
        {
            "test": "T07",
            "status": "PASS",
            "fa_h1_orca_advance_vs_stop": div_fa_h1,
            "fa_h1_orca_advance_vs_lateral": div_fa_h1_lat,
            "fa_h3_orca_lateral_left_vs_stop": div_fa_h3,
            "nd_w090_h1_orca_advance_vs_stop": div_nd,
            "fa_h1_sfm_jupedsim_advance_vs_stop": div_sfm,
        },
    )


def test_t08_branch_family_split_integrity_and_leakage_guard() -> None:
    """T08: Keep every branch family strictly in one split (integrated with TASK 09.01 MasterEpisodePlan)."""
    cat = _load_catalog()
    plan = MasterEpisodePlan(cat)
    # Collect real P1 records covering validation (1..12), test (13..24), and train (25..30).
    records = [plan.record(i) for i in range(1, 31)]
    report = validate_branch_family_splits(records)
    assert report["verified"] is True
    assert report["families_per_split"] == {"validation": 6, "test": 6, "train": 3}

    # Negative guard: moving one member of a paired family into another split MUST raise ContractError!
    leaked = deepcopy(records)
    assert leaked[0]["branch_family_id"] == leaked[1]["branch_family_id"]
    leaked[1]["split"] = "train"
    with pytest.raises(ContractError, match="split leakage"):
        validate_branch_family_splits(leaked)

    _write_evidence(
        "t08_family_split_integrity",
        {
            "test": "T08",
            "status": "PASS",
            "plan_report": report,
            "cross_split_leakage_rejected": True,
        },
    )


def test_t09_terminal_truncation_no_fabricated_post_terminal_future() -> None:
    """T09: Branch reaching terminal before 3.0 s truncates cleanly with NaN & False mask (no fabrication)."""
    branch_cfg = load_action_branching_config(BRANCH_CFG_PATH)
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    p5_proto = load_p5_protocol_config(P5_CFG_PATH)
    case = _get_case("fa_head_on_w210")

    # Place goal ~1.9 m ahead of start (-3.0 -> -1.1) on the robot's own start lane (y = -0.36) and
    # human far behind so robot passes anchor at t=2.0 s and hits goal_reached cleanly during the
    # 3.0 s branch horizon (< 30 steps). A centerline goal (y = 0) made the outcome hinge on the MPPI
    # heading at the anchor: after the mecanum model update and the H=30 horizon, the straight
    # scripted_advance branch passed outside the 0.33154018 m goal tolerance.
    sim_cfg = _build_branch_sim_cfg(
        case,
        backend_id="orca",
        episode_seed=90911,
        reaction_class="H1",
        variant="steady",
        include_depth=False,
        goal_override_xy=[-1.1, -0.36],
        human_start_override=[3.8, 0.6, -3.14159265],
    )
    fam = execute_branch_family(
        sim_cfg,
        branch_family_id="fam_t09_trunc",
        split="train",
        episode_seed=90911,
        mppi_seed=190911,
        anchor_time_ns=2_000_000_000,
        human_backend_id="orca",
        mppi_cfg=mppi_cfg,
        branch_cfg=branch_cfg,
        branch_specs=[
            make_scripted_candidate_plan("scripted_advance", branch_cfg),
            make_scripted_candidate_plan("scripted_stop", branch_cfg),
        ],
        p5_protocol=p5_proto,
        include_depth=False,
    )
    b_adv = fam["branches"][0]
    f10 = b_adv["future_10hz"]
    k_valid = f10["valid_step_count"]
    assert b_adv["end_reason"] == "goal_reached"
    assert 1 <= k_valid < 30
    assert bool(np.all(f10["valid_horizon_mask"][:k_valid]))
    assert bool(np.all(~f10["valid_horizon_mask"][k_valid:]))
    assert bool(np.all(np.isnan(f10["future_human_states_10hz"][k_valid:])))
    assert bool(np.all(np.isnan(f10["future_robot_pose_10hz"][k_valid:])))
    assert bool(np.all(np.isnan(f10["applied_limited_10hz"][k_valid:])))
    assert bool(np.all(~f10["applied_matches_candidate_mask"][k_valid:]))
    assert b_adv["post_terminal_states_fabricated"] is False

    lbl = build_action_conditioned_label_record(b_adv)
    assert lbl["post_terminal_states_fabricated"] is False

    # Negative guard: fabricating a finite robot pose after terminal MUST be rejected!
    forged = deepcopy(b_adv)
    forged["future_10hz"]["future_robot_pose_10hz"][k_valid] = [0.0, 0.0, 0.0]
    with pytest.raises(ContractError, match="post-terminal"):
        build_action_conditioned_label_record(forged)

    _write_evidence(
        "t09_terminal_truncation",
        {
            "test": "T09",
            "status": "PASS",
            "end_reason": b_adv["end_reason"],
            "valid_future_10hz_steps": k_valid,
            "truncated_nan_steps": 30 - k_valid,
            "post_terminal_states_fabricated": False,
            "forged_post_terminal_rejected": True,
        },
    )


def test_t10_native_branch_family_deterministic_replay() -> None:
    """T10: Full paired branch family (Depth+LiDAR+Proprio + ORCA + MPPI) replays bit-exact identically."""
    branch_cfg = load_action_branching_config(BRANCH_CFG_PATH)
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    p5_proto = load_p5_protocol_config(P5_CFG_PATH)
    case = _get_case("fa_head_on_w210")

    sim_cfg = _build_branch_sim_cfg(
        case,
        backend_id="orca",
        episode_seed=90912,
        reaction_class="H1",
        variant="steady",
        include_depth=True,
    )
    specs = [
        make_natural_closed_loop_spec(),
        make_scripted_candidate_plan("scripted_advance", branch_cfg),
        make_scripted_candidate_plan("scripted_stop", branch_cfg),
    ]
    fam_a = execute_branch_family(
        sim_cfg,
        branch_family_id="fam_t10_replay",
        split="test",
        episode_seed=90912,
        mppi_seed=190912,
        anchor_time_ns=2_000_000_000,
        human_backend_id="orca",
        mppi_cfg=mppi_cfg,
        branch_cfg=branch_cfg,
        branch_specs=specs,
        p5_protocol=p5_proto,
        shortest_feasible_path_m=float(case["shortest_feasible_path_m"]),
        scene_feasibility_status=case["feasibility"]["classification"],
        include_depth=True,
    )
    fam_b = execute_branch_family(
        sim_cfg,
        branch_family_id="fam_t10_replay",
        split="test",
        episode_seed=90912,
        mppi_seed=190912,
        anchor_time_ns=2_000_000_000,
        human_backend_id="orca",
        mppi_cfg=mppi_cfg,
        branch_cfg=branch_cfg,
        branch_specs=specs,
        p5_protocol=p5_proto,
        shortest_feasible_path_m=float(case["shortest_feasible_path_m"]),
        scene_feasibility_status=case["feasibility"]["classification"],
        include_depth=True,
    )

    assert fam_a["prefix_overall_sha256"] == fam_b["prefix_overall_sha256"]
    for ba, bb in zip(fam_a["branches"], fam_b["branches"], strict=True):
        assert ba["prefix_fingerprint"] == bb["prefix_fingerprint"]
        assert ba["end_reason"] == bb["end_reason"]
        assert ba["p5_evaluation"]["evaluation_summary"] == bb["p5_evaluation"]["evaluation_summary"]
        for key in (
            "valid_horizon_mask",
            "applied_limited_10hz",
            "executed_realized_10hz",
            "safety_intervened_10hz_mask",
            "applied_matches_candidate_mask",
            "applied_vs_proposed_l2_10hz",
            "applied_vs_proposed_abs_err_10hz",
            "future_robot_pose_10hz",
            "future_human_states_10hz",
            "future_human_valid_mask",
        ):
            assert np.array_equal(
                ba["future_10hz"][key], bb["future_10hz"][key], equal_nan=True
            ), f"replay mismatch in {ba['branch_name']}.{key}"
        m1_a = ba["future_10hz"]["m1_human_trajectory_target"]
        m1_b = bb["future_10hz"]["m1_human_trajectory_target"]
        assert np.array_equal(m1_a["values"], m1_b["values"], equal_nan=True)
        assert np.array_equal(m1_a["mask"], m1_b["mask"])

    _write_evidence(
        "t10_native_branch_replay",
        {
            "test": "T10",
            "status": "PASS",
            "prefix_overall_sha256": fam_a["prefix_overall_sha256"],
            "branches_verified": [b["branch_name"] for b in fam_a["branches"]],
            "all_tensors_bit_exact_identical": True,
            "all_p5_summaries_identical": True,
        },
    )


def test_t11_d09_m1_target_from_native_branches() -> None:
    """T11: D09 M1 target (Dh=4, cumulative from anchor, anchor_robot_base) on native branches."""
    branch_cfg = load_action_branching_config(BRANCH_CFG_PATH)
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    case = _get_case("fa_head_on_w210")
    sim_cfg = _build_branch_sim_cfg(
        case,
        backend_id="orca",
        episode_seed=90911,
        reaction_class="H1",
        variant="steady",
        include_depth=False,
    )
    fam = execute_branch_family(
        sim_cfg,
        branch_family_id="fam_t11_m1",
        split="validation",
        episode_seed=90911,
        mppi_seed=190911,
        anchor_time_ns=2_000_000_000,
        human_backend_id="orca",
        mppi_cfg=mppi_cfg,
        branch_cfg=branch_cfg,
        branch_specs=[
            make_scripted_candidate_plan("scripted_advance", branch_cfg),
            make_scripted_candidate_plan("scripted_stop", branch_cfg),
        ],
        include_depth=False,
    )
    anchors = []
    for branch in fam["branches"]:
        f10 = branch["future_10hz"]
        target = f10["m1_human_trajectory_target"]
        values, mask = target["values"], target["mask"]
        n_max = f10["future_human_states_10hz"].shape[1]
        assert values.shape == (30, n_max, 4)
        assert target["columns"] == ("dx_m", "dy_m", "vx_mps", "vy_mps")
        assert target["frame_mode"] == "anchor_robot_base"
        assert target["position_mode"] == "cumulative_from_anchor"
        expected_mask = (
            f10["future_human_valid_mask"]
            & f10["valid_horizon_mask"][:, None]
            & f10["anchor_human_valid_mask"][None, :]
        )
        assert np.array_equal(mask, expected_mask) and mask.any()
        assert np.isnan(values[~mask]).all()

        yaw = f10["anchor_robot_pose_world"][2]
        c, s = np.cos(yaw), np.sin(yaw)
        rot = np.array([[c, s], [-s, c]])
        future = f10["future_human_states_10hz"]
        anchor = f10["anchor_human_states_world"]
        for k, slot in zip(*np.nonzero(mask), strict=True):
            np.testing.assert_allclose(
                values[k, slot, 0:2], rot @ (future[k, slot, 0:2] - anchor[slot, 0:2])
            )
            np.testing.assert_allclose(values[k, slot, 2:4], rot @ future[k, slot, 2:4])
        label = build_action_conditioned_label_record(branch)
        assert label["m1_human_trajectory_target"] is target
        anchors.append((f10["anchor_robot_pose_world"], anchor))

    # Every branch of a family shares the anchor origin and frame (common prefix).
    for pose, states in anchors[1:]:
        assert np.array_equal(pose, anchors[0][0])
        assert np.array_equal(states, anchors[0][1], equal_nan=True)

    _write_evidence(
        "t11_d09_m1_target",
        {
            "test": "T11",
            "status": "PASS",
            "target_id": fam["branches"][0]["future_10hz"]["m1_human_trajectory_target"][
                "target_id"
            ],
            "branches_verified": [b["branch_name"] for b in fam["branches"]],
            "valid_cells": [
                int(b["future_10hz"]["m1_human_trajectory_target"]["mask"].sum())
                for b in fam["branches"]
            ],
        },
    )
