"""Pre-collection data consistency tests for unified MPPI & World Model 3.0 s horizon."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from shutil import copytree

import numpy as np
import pytest
from omegaconf import OmegaConf

from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.core.metadata import SnapshotMetadata
from narrow_nav.core.observations import (
    Observation,
    SensorObservation,
    SensorPayload,
    SensorSlot,
)
from narrow_nav.core.types import Pose2D, Timestamp
from narrow_nav.dataset.action_branching import (
    load_action_branching_config,
    make_mppi_selected_candidate_plan,
    validate_pre_collection_horizon_consistency,
)
from narrow_nav.navigation import (
    CRITIC_NAMES,
    MPPIBaselineConfig,
    MPPIBaselineController,
    MPPIPlanResult,
    MPPITraceReader,
    MPPITraceRecorder,
    load_mppi_baseline_config,
    load_mppi_trace_profile,
)
from narrow_nav.navigation.costmap import LocalCostmap
from narrow_nav.perception import (
    CausalSensorSynchronizer,
    PolicyObservationReader,
    SensorSyncSpec,
    build_mecanum_calibration,
)
from narrow_nav.simulation.configuration import (
    compose_config,
    prediction_horizon_from_config,
    validate_config,
)
from narrow_nav.simulation.lidar_config import LIDAR_SENSOR_ID, lidar_from_config
from narrow_nav.simulation.proprioception_config import ODOMETRY_SENSOR_ID

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIGS_DIR = REPO_ROOT / "configs"
MPPI_CFG_PATH = CONFIGS_DIR / "navigation" / "mppi_baseline_v1.yaml"
TRACE_CFG_PATH = CONFIGS_DIR / "navigation" / "mppi_trace_v1.yaml"
BRANCH_CFG_PATH = CONFIGS_DIR / "dataset" / "action_branching_v1.yaml"


def _make_stub_plan(
    *,
    horizon_steps: int,
    model_dt_s: float = 0.10,
    control_dt_s: float = 0.05,
    num_samples: int = 128,
) -> MPPIPlanResult:
    sel = np.tile(np.array([[0.30, 0.05, 0.0]], dtype=np.float64), (horizon_steps, 1))
    pred = np.zeros((horizon_steps + 1, 3), dtype=np.float64)
    sampled_u = np.zeros((num_samples, horizon_steps, 3), dtype=np.float64)
    sampled_t = np.zeros((num_samples, horizon_steps + 1, 3), dtype=np.float64)
    costs = np.ones((num_samples,), dtype=np.float64)
    comps = np.full(
        (num_samples, len(CRITIC_NAMES)), 1.0 / len(CRITIC_NAMES), dtype=np.float64
    )
    weights = np.full((num_samples,), 1.0 / num_samples, dtype=np.float64)
    costmap = LocalCostmap(
        grid=np.zeros((64, 64), dtype=np.float32),
        lethal_mask=np.zeros((64, 64), dtype=bool),
        resolution_m=0.075,
        origin_local_m=(-2.4, -2.4),
        frame_id="robot_base",
        timestamp_ns=0,
        source_sensors=("lidar",),
        obstacle_point_count=0,
    )
    from narrow_nav.core.types import Twist2D

    return MPPIPlanResult(
        plan_id=f"ep_test:plan:{horizon_steps:02d}",
        planning_timestamp_ns=2_000_000_000,
        action_apply_timestamp_ns=2_000_000_000,
        control_dt_s=control_dt_s,
        model_dt_s=model_dt_s,
        optimized_controls=sel.copy(),
        predicted_states=pred,
        sampled_controls=sampled_u,
        sampled_trajectories=sampled_t,
        candidate_costs=costs,
        cost_components=comps,
        critic_names=CRITIC_NAMES,
        candidate_weights=weights,
        optimized_cost=1.0,
        selected_control_sequence=sel,
        action_feasibility_mask=np.ones((num_samples,), dtype=bool),
        cmd_requested=Twist2D(0.30, 0.05, 0.0),
        cmd_filtered=Twist2D(0.30, 0.05, 0.0),
        safety_override=False,
        safety_override_reason=None,
        local_reference_path=np.zeros((16, 3), dtype=np.float64),
        local_costmap=costmap,
        local_goal=np.array([1.5, 0.0, 0.0], dtype=np.float64),
        planning_time_ms=1.0,
        action_valid_mask=True,
        planning_status="success",
        optimizer_executed=True,
        iteration_count=1,
        iteration_index=0,
        iteration_convention="single_iteration",
        iteration_traces=(),
        input_max_sensor_available_time_ns=2_000_000_000,
        local_goal_available=True,
        temperature=0.55,
    )


def test_pre_collection_horizon_consistency_across_all_repo_configs() -> None:
    report = validate_pre_collection_horizon_consistency(repo_root=REPO_ROOT)
    assert report["consistent"] is True
    assert report["unified_horizon_steps"] == 30
    assert report["unified_dt_s"] == pytest.approx(0.10)
    assert report["unified_dt_ns"] == 100_000_000
    assert report["unified_duration_s"] == pytest.approx(3.0)
    assert report["native_control_dt_ns"] == 50_000_000
    assert report["action_sequence_extension_enabled"] is False
    assert report["extension_policy"] == "none_exact_horizon_match"
    assert report["simulation_sensor_noise_enabled"] is False
    assert report["d03_goal_tolerance_m"] == pytest.approx(0.33154018)
    assert "full_p22.yaml" in report["sensor_profiles_checked"]


def test_simulation_config_validates_unified_prediction_horizon() -> None:
    cfg = compose_config(CONFIGS_DIR)
    episode = validate_config(cfg)
    steps, dt_ns = prediction_horizon_from_config(cfg, episode)
    assert steps == 30
    assert dt_ns == 100_000_000
    assert steps * dt_ns == 3_000_000_000

    with pytest.raises(ConfigurationError, match="prediction_horizon_dt_ns"):
        compose_config(CONFIGS_DIR, ["simulation.prediction_horizon_dt_ns=3000000"])
    with pytest.raises(ConfigurationError, match="prediction_horizon_steps"):
        compose_config(CONFIGS_DIR, ["simulation.prediction_horizon_steps=0"])


def test_action_branching_forbids_sequence_extension_and_requires_exact_h30(
    tmp_path: Path,
) -> None:
    branch_cfg = load_action_branching_config(BRANCH_CFG_PATH)
    assert branch_cfg.allow_mppi_candidate_extension is False
    assert branch_cfg.mppi_candidate_extension_policy == "none_exact_horizon_match"
    assert branch_cfg.future_intervals_10hz == 30

    # Exact H=30 @ 0.10 s succeeds without any padding/extension.
    plan_30 = _make_stub_plan(horizon_steps=30, model_dt_s=0.10)
    cand = make_mppi_selected_candidate_plan(plan_30, branch_cfg)
    assert cand.proposed_10hz_controls is not None
    assert cand.proposed_10hz_controls.shape == (30, 3)
    np.testing.assert_array_equal(
        cand.proposed_10hz_controls, plan_30.selected_control_sequence
    )
    assert cand.extension_policy == "none_exact_horizon_match"

    # Legacy H=20 or wrong dt MUST be rejected (no extension allowed).
    plan_20 = _make_stub_plan(horizon_steps=20, model_dt_s=0.10)
    with pytest.raises(ContractError, match="exact unified shape"):
        make_mppi_selected_candidate_plan(plan_20, branch_cfg)

    plan_bad_dt = _make_stub_plan(horizon_steps=30, model_dt_s=0.05)
    with pytest.raises(ContractError, match="model_dt_s"):
        make_mppi_selected_candidate_plan(plan_bad_dt, branch_cfg)

    # Config files attempting to re-enable extension policies MUST fail validation.
    for bad_policy in ("hold_zero_beyond_mppi_horizon", "hold_last_beyond_mppi_horizon"):
        bad_yaml = tmp_path / f"bad_{bad_policy}.yaml"
        raw = OmegaConf.to_container(OmegaConf.load(BRANCH_CFG_PATH), resolve=True)
        assert isinstance(raw, dict)
        raw["conditioning"]["mppi_candidate_extension_policy"] = bad_policy
        OmegaConf.save(raw, bad_yaml)
        with pytest.raises(ConfigurationError, match="forbidden"):
            load_action_branching_config(bad_yaml)

    bad_flag = tmp_path / "bad_flag.yaml"
    raw = OmegaConf.to_container(OmegaConf.load(BRANCH_CFG_PATH), resolve=True)
    assert isinstance(raw, dict)
    raw["conditioning"]["allow_mppi_candidate_extension"] = True
    OmegaConf.save(raw, bad_flag)
    with pytest.raises(ConfigurationError, match="forbidden"):
        load_action_branching_config(bad_flag)


def test_mppi_controller_and_recorder_enforce_unified_h30_and_verify_integrity(
    tmp_path: Path,
) -> None:
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    trace_profile, trace_sha = load_mppi_trace_profile(TRACE_CFG_PATH)
    assert mppi_cfg.horizon_steps == 30
    assert mppi_cfg.model_dt_s == pytest.approx(0.10)
    assert mppi_cfg.horizon_duration_s == pytest.approx(3.0)
    assert trace_profile.expected_horizon_steps == 30
    assert trace_profile.expected_model_dt_s == pytest.approx(0.10)
    assert trace_profile.forbid_action_sequence_extension is True

    # Recorder rejects legacy H=20 or mismatched dt upfront.
    with pytest.raises(ConfigurationError, match="expected_horizon_steps=30"):
        MPPITraceRecorder(
            episode_id="ep_bad_h20",
            mppi_config=replace(mppi_cfg, horizon_steps=20),
            storage_profile=trace_profile,
            trace_config_sha256=trace_sha,
        )
    with pytest.raises(ConfigurationError, match="expected_model_dt_s"):
        MPPITraceRecorder(
            episode_id="ep_bad_dt",
            mppi_config=replace(mppi_cfg, model_dt_s=0.05),
            storage_profile=trace_profile,
            trace_config_sha256=trace_sha,
        )

    # Run MPPIBaselineController with H=30 on causal onboard observation view & record trace.
    sim_cfg = compose_config(
        CONFIGS_DIR,
        [
            "worlds=corridor_120",
            "scenarios=corridor_120",
            "robots=mecanum_robot",
            "sensors=full_p22",
            "simulation.observation_sensors=[depth,lidar,imu,wheel_encoder,odometry]",
        ],
    )
    lidar_cfg = lidar_from_config(sim_cfg)
    assert lidar_cfg is not None
    bundle = build_mecanum_calibration(lidar_config=lidar_cfg)
    sync = CausalSensorSynchronizer(
        (
            SensorSyncSpec(LIDAR_SENSOR_ID, max_age_ns=250_000_000, required=True),
            SensorSyncSpec(ODOMETRY_SENSOR_ID, max_age_ns=100_000_000, required=True),
        )
    )
    stamp = SnapshotMetadata(
        schema_version=1,
        episode_id="ep_h30_check:0",
        episode_seed=42,
        timestamp=Timestamp(tick=0, time_ns=0),
    )
    lidar_obs = SensorObservation(
        sensor_id=LIDAR_SENSOR_ID,
        source="lidar_2d_ideal",
        frame_id="base_scan",
        sample_index=0,
        capture_time_ns=0,
        available_time_ns=0,
        payload=SensorPayload(
            shape=(500,),
            values=(4.0,) * 500,
            valid_mask=(True,) * 500,
        ),
    )
    odom_vals = (
        0.0, 0.0, 0.0,  # pose x, y, yaw
        0.0, 0.0, 0.0,  # twist vx, vy, wz
        1e-4, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-4,  # 3x3 pose cov
        1e-4, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-4,  # 3x3 twist cov
    )
    odom_obs = SensorObservation(
        sensor_id=ODOMETRY_SENSOR_ID,
        source="ekf_odometry",
        frame_id="odom",
        sample_index=0,
        capture_time_ns=0,
        available_time_ns=0,
        payload=SensorPayload(
            shape=(24,),
            values=odom_vals,
            valid_mask=(True,) * 24,
        ),
    )
    sync.ingest_observation(
        Observation(
            stamp=stamp,
            sensors=(
                SensorSlot(LIDAR_SENSOR_ID, "valid", lidar_obs),
                SensorSlot(ODOMETRY_SENSOR_ID, "valid", odom_obs),
            ),
        )
    )
    reader = PolicyObservationReader(
        episode_id="ep_h30_check",
        mission_initial_pose_world=Pose2D(0.0, 0.0, 0.0),
        mission_goal_world_xy=(4.0, 0.0),
        synchronizer=sync,
        calibration=bundle,
    )
    controller = MPPIBaselineController(mppi_cfg, bundle)
    controller.reset(
        episode_id="ep_h30_check",
        mission_initial_pose_world=Pose2D(0.0, 0.0, 0.0),
        mission_goal_world_xy=(4.0, 0.0),
        seed=123,
    )
    plan = controller.plan(reader.build_view(0, tick=0))
    assert plan.optimizer_executed is True
    assert plan.optimized_controls.shape == (30, 3)
    assert plan.selected_control_sequence.shape == (30, 3)
    assert plan.predicted_states.shape == (31, 3)
    assert plan.sampled_controls.shape == (128, 30, 3)
    assert plan.sampled_trajectories.shape == (128, 31, 3)
    assert plan.planning_time_ms < mppi_cfg.max_planning_time_ms

    recorder = MPPITraceRecorder(
        episode_id="ep_h30_check",
        mppi_config=mppi_cfg,
        storage_profile=trace_profile,
        trace_config_sha256=trace_sha,
        mppi_seed=123,
    )
    recorder.record_plan(plan, tick=0)
    out_dir = recorder.publish(tmp_path / "trace_h30")
    summary = MPPITraceReader(out_dir).verify_integrity()
    assert summary["verified"] is True
    assert summary["horizon_steps"] == 30
    assert summary["model_dt_s"] == pytest.approx(0.10)
    assert summary["horizon_duration_s"] == pytest.approx(3.0)
    assert summary["action_sequence_extension_used"] is False


def test_pre_collection_consistency_detects_mismatched_repo_copy(tmp_path: Path) -> None:
    copytree(CONFIGS_DIR, tmp_path / "configs")
    mppi_path = tmp_path / "configs" / "navigation" / "mppi_baseline_v1.yaml"
    data = OmegaConf.to_container(OmegaConf.load(mppi_path), resolve=True)
    assert isinstance(data, dict)
    data["horizon"]["horizon_steps"] = 20
    OmegaConf.save(data, mppi_path)
    with pytest.raises(ConfigurationError, match="mppi.horizon_steps=20 != 30"):
        validate_pre_collection_horizon_consistency(repo_root=tmp_path)


def test_pre_collection_consistency_forbids_simulation_sensor_noise(
    tmp_path: Path,
) -> None:
    copytree(CONFIGS_DIR, tmp_path / "configs")
    sensor_path = tmp_path / "configs" / "sensors" / "full_p22.yaml"
    data = OmegaConf.to_container(OmegaConf.load(sensor_path), resolve=True)
    assert isinstance(data, dict)
    data["wheel_encoder"]["noise"]["enabled"] = True
    OmegaConf.save(data, sensor_path)
    with pytest.raises(ConfigurationError, match="noise.enabled=true is forbidden"):
        validate_pre_collection_horizon_consistency(repo_root=tmp_path)


def test_mppi_baseline_default_dataclass_matches_h30() -> None:
    default_cfg = MPPIBaselineConfig()
    assert default_cfg.horizon_steps == 30
    assert default_cfg.model_dt_s == pytest.approx(0.10)
    assert default_cfg.horizon_duration_s == pytest.approx(3.0)
    iface = default_cfg.horizon_interface_dict()
    assert iface["unified_with_world_model"] is True
    assert iface["action_sequence_extension_enabled"] is False
