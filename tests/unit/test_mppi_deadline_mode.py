"""D20: the MPPI wall-clock deadline is recorded but never acts during simulation capture.

A fake ``perf_counter`` that advances 100 ms per read stands in for a heavily loaded host,
so every plan overruns the 45 ms deadline without any real CPU stress.
"""

from __future__ import annotations

import json
from dataclasses import replace
from itertools import count
from pathlib import Path
from shutil import copytree

import numpy as np
import pytest
from omegaconf import OmegaConf

from narrow_nav.core.errors import ConfigurationError
from narrow_nav.core.metadata import SnapshotMetadata
from narrow_nav.core.observations import (
    Observation,
    SensorObservation,
    SensorPayload,
    SensorSlot,
)
from narrow_nav.core.types import Pose2D, Timestamp
from narrow_nav.dataset.action_branching import (
    execute_branch_family,
    load_action_branching_config,
    make_scripted_candidate_plan,
    validate_pre_collection_horizon_consistency,
)
from narrow_nav.navigation import (
    DETERMINISTIC_PLANNING_DEADLINE_MODE,
    PLANNING_DEADLINE_MODES,
    MPPIBaselineConfig,
    MPPIBaselineController,
    MPPITraceReader,
    MPPITraceRecorder,
    load_mppi_baseline_config,
    load_mppi_trace_profile,
)
from narrow_nav.navigation import mppi as mppi_module
from narrow_nav.perception import (
    CausalSensorSynchronizer,
    PolicyObservationReader,
    SensorSyncSpec,
    build_mecanum_calibration,
)
from narrow_nav.simulation.configuration import compose_config
from narrow_nav.simulation.lidar_config import LIDAR_SENSOR_ID, lidar_from_config
from narrow_nav.simulation.proprioception_config import ODOMETRY_SENSOR_ID

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIGS_DIR = REPO_ROOT / "configs"
MPPI_CFG_PATH = CONFIGS_DIR / "navigation" / "mppi_baseline_v1.yaml"
TRACE_CFG_PATH = CONFIGS_DIR / "navigation" / "mppi_trace_v1.yaml"
BRANCH_CFG_PATH = CONFIGS_DIR / "dataset" / "action_branching_v1.yaml"
SLOW_HOST_STEP_S = 0.100  # Each perf_counter read advances 100 ms (> 45 ms deadline).


def _bundle():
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
    return build_mecanum_calibration(lidar_config=lidar_cfg)


def _view(bundle, *, wall_range_m: float = 4.0):
    """Causal onboard view with one LiDAR scan and one odometry sample at t=0."""
    sync = CausalSensorSynchronizer(
        (
            SensorSyncSpec(LIDAR_SENSOR_ID, max_age_ns=250_000_000, required=True),
            SensorSyncSpec(ODOMETRY_SENSOR_ID, max_age_ns=100_000_000, required=True),
        )
    )
    stamp = SnapshotMetadata(
        schema_version=1,
        episode_id="ep_d20:0",
        episode_seed=42,
        timestamp=Timestamp(tick=0, time_ns=0),
    )
    lidar = SensorObservation(
        sensor_id=LIDAR_SENSOR_ID,
        source="lidar_2d_ideal",
        frame_id="base_scan",
        sample_index=0,
        capture_time_ns=0,
        available_time_ns=0,
        payload=SensorPayload(
            shape=(500,), values=(wall_range_m,) * 500, valid_mask=(True,) * 500
        ),
    )
    cov = (1e-4, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-4)
    odom = SensorObservation(
        sensor_id=ODOMETRY_SENSOR_ID,
        source="ekf_odometry",
        frame_id="odom",
        sample_index=0,
        capture_time_ns=0,
        available_time_ns=0,
        payload=SensorPayload(
            shape=(24,),
            values=(0.0,) * 6 + cov + cov,
            valid_mask=(True,) * 24,
        ),
    )
    sync.ingest_observation(
        Observation(
            stamp=stamp,
            sensors=(
                SensorSlot(LIDAR_SENSOR_ID, "valid", lidar),
                SensorSlot(ODOMETRY_SENSOR_ID, "valid", odom),
            ),
        )
    )
    reader = PolicyObservationReader(
        episode_id="ep_d20",
        mission_initial_pose_world=Pose2D(0.0, 0.0, 0.0),
        mission_goal_world_xy=(4.0, 0.0),
        synchronizer=sync,
        calibration=bundle,
    )
    return reader.build_view(0, tick=0)


def _plan(cfg: MPPIBaselineConfig, bundle, monkeypatch=None):
    if monkeypatch is not None:
        ticks = count()
        monkeypatch.setattr(
            mppi_module, "perf_counter", lambda: next(ticks) * SLOW_HOST_STEP_S
        )
    controller = MPPIBaselineController(cfg, bundle)
    controller.reset(
        episode_id="ep_d20",
        mission_initial_pose_world=Pose2D(0.0, 0.0, 0.0),
        mission_goal_world_xy=(4.0, 0.0),
        seed=2020,
    )
    plan = controller.plan(_view(bundle))
    if monkeypatch is not None:
        monkeypatch.undo()
    return plan


def test_repo_config_and_dataclass_default_record_only() -> None:
    assert PLANNING_DEADLINE_MODES == ("record_only", "enforce_wall_clock")
    assert DETERMINISTIC_PLANNING_DEADLINE_MODE == "record_only"
    assert load_mppi_baseline_config(MPPI_CFG_PATH).planning_deadline_mode == "record_only"
    assert MPPIBaselineConfig().planning_deadline_mode == "record_only"
    with pytest.raises(ConfigurationError, match="planning_deadline_mode must be one of"):
        MPPIBaselineConfig(planning_deadline_mode="best_effort")


def test_record_only_plan_is_identical_on_a_slow_host(monkeypatch) -> None:
    cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    bundle = _bundle()
    fast = _plan(cfg, bundle)
    slow = _plan(cfg, bundle, monkeypatch)

    # The overrun is measured and recorded ...
    assert slow.planning_time_ms > cfg.max_planning_time_ms
    assert slow.planning_deadline_exceeded is True
    assert slow.planning_deadline_mode == "record_only"
    # ... but host timing never reaches the command or the plan tensors.
    assert slow.planning_status == fast.planning_status == "success"
    assert slow.safety_override_reason != "planning_deadline_exceeded"
    assert slow.cmd_filtered == fast.cmd_filtered
    assert slow.cmd_requested == fast.cmd_requested
    for name in (
        "selected_control_sequence",
        "optimized_controls",
        "predicted_states",
        "sampled_controls",
        "candidate_costs",
        "candidate_weights",
    ):
        assert np.array_equal(getattr(slow, name), getattr(fast, name)), name
    assert fast.planning_deadline_exceeded is (
        fast.planning_time_ms > cfg.max_planning_time_ms
    )


def test_enforce_wall_clock_still_stops_on_overrun(monkeypatch) -> None:
    cfg = replace(
        load_mppi_baseline_config(MPPI_CFG_PATH), planning_deadline_mode="enforce_wall_clock"
    )
    plan = _plan(cfg, _bundle(), monkeypatch)
    assert plan.planning_deadline_exceeded is True
    assert plan.planning_status == "fallback"
    assert plan.safety_override is True
    assert plan.safety_override_reason == "planning_deadline_exceeded"
    assert plan.optimizer_executed is True
    assert np.array_equal(plan.selected_control_sequence, np.zeros((30, 3)))


def test_trace_records_deadline_bookkeeping(monkeypatch, tmp_path: Path) -> None:
    cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    profile, trace_sha = load_mppi_trace_profile(TRACE_CFG_PATH)
    plan = _plan(cfg, _bundle(), monkeypatch)
    recorder = MPPITraceRecorder(
        episode_id="ep_d20",
        mppi_config=cfg,
        storage_profile=profile,
        trace_config_sha256=trace_sha,
        mppi_seed=2020,
    )
    recorder.record_plan(plan, tick=0)
    out_dir = recorder.publish(tmp_path / "trace_d20")
    reader = MPPITraceReader(out_dir)
    assert reader.verify_integrity()["verified"] is True
    rows = [
        json.loads(line)
        for line in (Path(out_dir) / "mppi_plans.jsonl").read_text().splitlines()
        if line.strip()
    ]
    assert rows[0]["planning_deadline_mode"] == "record_only"
    assert rows[0]["planning_deadline_exceeded"] is True
    assert rows[0]["planning_status"] == "success"
    summary = plan.to_summary_dict()
    assert summary["planning_deadline_exceeded"] is True
    assert summary["planning_deadline_mode"] == "record_only"


def test_branch_family_rejects_wall_clock_enforcement() -> None:
    branch_cfg = load_action_branching_config(BRANCH_CFG_PATH)
    enforcing = replace(
        load_mppi_baseline_config(MPPI_CFG_PATH), planning_deadline_mode="enforce_wall_clock"
    )
    with pytest.raises(ConfigurationError, match="planning_deadline_mode='enforce_wall_clock'"):
        execute_branch_family(
            {},
            branch_family_id="fam_d20",
            split="train",
            episode_seed=1,
            mppi_seed=2,
            anchor_time_ns=2_000_000_000,
            human_backend_id="orca",
            mppi_cfg=enforcing,
            branch_cfg=branch_cfg,
            branch_specs=[make_scripted_candidate_plan("scripted_stop", branch_cfg)],
            include_depth=False,
        )


def test_pre_collection_gate_rejects_wall_clock_enforcement(tmp_path: Path) -> None:
    assert (
        validate_pre_collection_horizon_consistency(repo_root=REPO_ROOT)[
            "mppi_planning_deadline_mode"
        ]
        == "record_only"
    )
    copytree(CONFIGS_DIR, tmp_path / "configs")
    mppi_path = tmp_path / "configs" / "navigation" / "mppi_baseline_v1.yaml"
    data = OmegaConf.to_container(OmegaConf.load(mppi_path), resolve=True)
    assert isinstance(data, dict)
    data["safety"]["planning_deadline_mode"] = "enforce_wall_clock"
    OmegaConf.save(data, mppi_path)
    with pytest.raises(
        ConfigurationError, match="mppi.planning_deadline_mode=enforce_wall_clock"
    ):
        validate_pre_collection_horizon_consistency(repo_root=tmp_path)
