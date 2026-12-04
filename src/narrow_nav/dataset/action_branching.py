"""TASK 09.09 closed-loop interaction & counterfactual action branching engine.

Builds verifiable action-conditioned robot-human pairs by replaying the full deterministic
prefix from reset (t=0) through ``anchor_time_ns`` (physics, human backend, CooperationController
exogenous events, sensor RNGs/queues, SensorHumanTracker, and MPPIBaselineController),
cryptographically verifying bit-exact common-prefix parity, and then branching into
executed robot action interventions under the active observable safety shield.

Strict scientific invariants:
1. Separates ``observational_natural_closed_loop`` (never claiming counterfactual causality)
   from paired ``interventional_counterfactual`` branches sharing verified identical prefixes
   and identical exogenous human event schedules.
2. Never creates human-reaction labels from unexecuted MPPI candidates (only actually
   executed MuJoCo branches produce supervision labels).
3. Never replaces executed commands with proposed plans; preserves native 50 ms
   ``requested``/``limited``/``executed`` and 100 ms aggregated intervals with explicit
   ``valid_horizon_mask``, ``safety_intervened_10hz_mask``, and ``applied_matches_candidate_mask``.
4. Never fabricates future states after episode terminal (NaN + mask False).
5. Enforces family-level split grouping (all branches sharing ``branch_family_id`` belong
   to the exact same dataset split).
"""

from __future__ import annotations

import json
from collections.abc import Sequence
from copy import deepcopy
from dataclasses import asdict, dataclass
from hashlib import sha256
from math import hypot
from pathlib import Path
from typing import Any, Literal

import numpy as np
from omegaconf import OmegaConf

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.core.geometry import body_velocity_to_world
from narrow_nav.core.types import ROBOT_BASE_FRAME, Twist2D
from narrow_nav.core.validation import identifier, integer, positive
from narrow_nav.dataset.ground_truth import load_gt_primitives_config
from narrow_nav.dataset.m1_targets import (
    build_m1_human_trajectory_target,
    validate_m1_target_config,
)
from narrow_nav.evaluation.p5_protocol import (
    P5ProtocolConfig,
    SceneFeasibilityStatus,
    evaluate_p5_episode,
)
from narrow_nav.humans.registry import create_human_backend
from narrow_nav.navigation import (
    DETERMINISTIC_PLANNING_DEADLINE_MODE,
    MPPIBaselineConfig,
    MPPIBaselineController,
    MPPIPlanResult,
    MPPITraceRecorder,
    MPPITraceStorageProfile,
    load_mppi_baseline_config,
    load_mppi_trace_profile,
)
from narrow_nav.perception import (
    ActionSubtick,
    CausalSensorSynchronizer,
    PolicyObservationReader,
    PolicyObservationView,
    SensorCalibrationBundle,
    SensorHumanTracker,
    SensorSyncSpec,
    TrackerConfig,
    aggregate_action_interval,
    assert_policy_view_clean,
    build_mecanum_calibration,
    lidar_scan_to_robot_base_xy,
)
from narrow_nav.simulation.lidar_config import LIDAR_SENSOR_ID
from narrow_nav.simulation.mujoco_engine import MuJoCoEngine
from narrow_nav.simulation.world_builder import build_world

BRANCHING_SCHEMA_VERSION = 1

DataRegime = Literal[
    "observational_natural_closed_loop",
    "interventional_counterfactual",
    "stress_test_safety_disabled",
]


@dataclass(frozen=True, slots=True)
class ActionBranchingConfig:
    """Resolved, checksummed TASK 09.09 action branching configuration."""

    profile_id: str
    config_sha256: str
    provisional_pending_researcher_approval: bool
    native_control_dt_ns: int
    dataset_grid_dt_ns: int
    min_prefix_history_ns: int
    branch_horizon_ns: int
    command_hold_convention: str
    applied_match_tolerance_l2: float
    allow_mppi_candidate_extension: bool
    mppi_candidate_extension_policy: str
    safety_shield_active_on_interventions: bool
    stress_test_safety_disabled: bool
    scripted_profiles: dict[str, tuple[dict[str, Any], ...]]

    @property
    def future_intervals_10hz(self) -> int:
        return self.branch_horizon_ns // self.dataset_grid_dt_ns

    @property
    def subticks_per_10hz_interval(self) -> int:
        return self.dataset_grid_dt_ns // self.native_control_dt_ns


def load_action_branching_config(path: Path) -> ActionBranchingConfig:
    """Load and validate ``configs/dataset/action_branching_v1.yaml`` with SHA-256."""
    raw = path.read_bytes()
    digest = sha256(raw).hexdigest()
    data = OmegaConf.to_container(
        OmegaConf.load(path), resolve=True, throw_on_missing=True
    )
    if not isinstance(data, dict) or data.get("schema_version") != 1:
        raise ConfigurationError("action_branching config requires schema_version=1")
    t = data["timing"]
    c = data["conditioning"]
    native_dt = integer(int(t["native_control_dt_ns"]), "native_control_dt_ns", minimum=1)
    grid_dt = integer(int(t["dataset_grid_dt_ns"]), "dataset_grid_dt_ns", minimum=1)
    if grid_dt % native_dt != 0:
        raise ConfigurationError(
            "dataset_grid_dt_ns must be an exact multiple of native_control_dt_ns"
        )
    prefix_ns = integer(
        int(t["min_prefix_history_ns"]), "min_prefix_history_ns", minimum=grid_dt
    )
    horizon_ns = integer(
        int(t["branch_horizon_ns"]), "branch_horizon_ns", minimum=grid_dt
    )
    if prefix_ns % grid_dt != 0 or horizon_ns % grid_dt != 0:
        raise ConfigurationError(
            "min_prefix_history_ns and branch_horizon_ns must align to dataset_grid_dt_ns"
        )
    profiles: dict[str, tuple[dict[str, Any], ...]] = {}
    for pname, pdef in data["scripted_profiles"].items():
        identifier(pname, "scripted_profile_name")
        segs = tuple(dict(seg) for seg in pdef["segments"])
        total_iv = sum(int(s["intervals"]) for s in segs)
        if total_iv != horizon_ns // grid_dt:
            raise ConfigurationError(
                f"scripted profile {pname!r} has {total_iv} intervals, expected {horizon_ns // grid_dt}"
            )
        profiles[pname] = segs

    allow_ext = bool(c.get("allow_mppi_candidate_extension", False))
    ext_policy = str(c["mppi_candidate_extension_policy"])
    if allow_ext:
        raise ConfigurationError(
            "allow_mppi_candidate_extension=true is forbidden; MPPI and World Model "
            "must share the exact unified prediction horizon (H=30, dt=0.10 s)"
        )
    if ext_policy != "none_exact_horizon_match":
        raise ConfigurationError(
            f"action-sequence extension policy {ext_policy!r} is forbidden; "
            "expected 'none_exact_horizon_match' with unified H=30, dt=0.10 s"
        )

    return ActionBranchingConfig(
        profile_id=str(data["profile_id"]),
        config_sha256=digest,
        provisional_pending_researcher_approval=bool(
            data["provisional_pending_researcher_approval"]
        ),
        native_control_dt_ns=native_dt,
        dataset_grid_dt_ns=grid_dt,
        min_prefix_history_ns=prefix_ns,
        branch_horizon_ns=horizon_ns,
        command_hold_convention=str(t["command_hold_convention"]),
        applied_match_tolerance_l2=positive(
            float(c["applied_match_tolerance_l2"]), "applied_match_tolerance_l2"
        ),
        allow_mppi_candidate_extension=allow_ext,
        mppi_candidate_extension_policy=ext_policy,
        safety_shield_active_on_interventions=bool(
            c["safety_shield_active_on_interventions"]
        ),
        stress_test_safety_disabled=bool(c["stress_test_safety_disabled"]),
        scripted_profiles=profiles,
    )


@dataclass(frozen=True, slots=True)
class BranchCandidatePlan:
    """Candidate robot action plan frozen strictly BEFORE anchor execution."""

    candidate_id: str
    branch_name: str
    data_regime: DataRegime
    candidate_source: str
    proposed_10hz_controls: np.ndarray | None  # (30, 3) in robot_base, or None for pure natural closed-loop
    intentional_wait_10hz: tuple[bool, ...]  # length 30
    known_before_anchor: bool
    safety_shield_active: bool = True
    stress_test_safety_disabled: bool = False
    extension_policy: str | None = None
    source_anchor_plan_id: str | None = None


def make_natural_closed_loop_spec(
    *, branch_name: str = "natural_closed_loop_mppi"
) -> BranchCandidatePlan:
    """Create a natural closed-loop observational MPPI branch specification."""
    return BranchCandidatePlan(
        candidate_id=f"obs:{branch_name}",
        branch_name=branch_name,
        data_regime="observational_natural_closed_loop",
        candidate_source="closed_loop_mppi_policy",
        proposed_10hz_controls=None,
        intentional_wait_10hz=(False,) * 30,
        known_before_anchor=False,
        safety_shield_active=True,
        stress_test_safety_disabled=False,
    )


def make_scripted_candidate_plan(
    profile_name: str,
    config: ActionBranchingConfig,
    *,
    branch_name: str | None = None,
    stress_test_safety_disabled: bool = False,
) -> BranchCandidatePlan:
    """Construct a deterministic 30 x 100 ms scripted intervention plan known before anchor."""
    if profile_name not in config.scripted_profiles:
        raise ConfigurationError(f"unknown scripted branch profile {profile_name!r}")
    rows: list[list[float]] = []
    waits: list[bool] = []
    for seg in config.scripted_profiles[profile_name]:
        tw = [float(v) for v in seg["twist"]]
        w = bool(seg["intentional_wait"])
        for _ in range(int(seg["intervals"])):
            rows.append(tw)
            waits.append(w)
    seq = np.asarray(rows, dtype=np.float64)
    regime: DataRegime = (
        "stress_test_safety_disabled"
        if stress_test_safety_disabled
        else "interventional_counterfactual"
    )
    bname = branch_name or profile_name
    digest = sha256(seq.tobytes()).hexdigest()[:12]
    return BranchCandidatePlan(
        candidate_id=f"scripted:{profile_name}:{digest}",
        branch_name=bname,
        data_regime=regime,
        candidate_source=f"scripted_profile:{profile_name}",
        proposed_10hz_controls=seq,
        intentional_wait_10hz=tuple(waits),
        known_before_anchor=True,
        safety_shield_active=not stress_test_safety_disabled,
        stress_test_safety_disabled=stress_test_safety_disabled,
    )


def make_mppi_selected_candidate_plan(
    anchor_plan: MPPIPlanResult,
    config: ActionBranchingConfig,
    *,
    branch_name: str = "mppi_selected_open_loop",
) -> BranchCandidatePlan:
    """Freeze the single executed anchor MPPI ``selected_control_sequence`` without extension."""
    n_iv = config.future_intervals_10hz
    expected_dt_s = config.dataset_grid_dt_ns / 1e9
    if config.allow_mppi_candidate_extension or (
        config.mppi_candidate_extension_policy != "none_exact_horizon_match"
    ):
        raise ConfigurationError(
            "action-sequence extension is forbidden; MPPI and World Model must share exact H=30"
        )
    if abs(anchor_plan.model_dt_s - expected_dt_s) > 1e-9:
        raise ContractError(
            f"anchor_plan.model_dt_s={anchor_plan.model_dt_s} != dataset grid dt {expected_dt_s}"
        )
    sel = np.asarray(anchor_plan.selected_control_sequence, dtype=np.float64)
    if sel.ndim != 2 or sel.shape != (n_iv, 3):
        raise ContractError(
            f"anchor_plan.selected_control_sequence must have exact unified shape ({n_iv}, 3), "
            f"got {tuple(sel.shape)} (action-sequence extension is disabled)"
        )
    seq = sel.copy()
    waits = tuple(
        bool(hypot(float(seq[k, 0]), float(seq[k, 1])) < 0.05 and abs(float(seq[k, 2])) < 0.05)
        for k in range(n_iv)
    )
    digest = sha256(seq.tobytes()).hexdigest()[:12]
    return BranchCandidatePlan(
        candidate_id=f"mppi_anchor:{anchor_plan.plan_id}:{digest}",
        branch_name=branch_name,
        data_regime="interventional_counterfactual",
        candidate_source="anchor_mppi_selected_control_sequence",
        proposed_10hz_controls=seq,
        intentional_wait_10hz=waits,
        known_before_anchor=True,
        safety_shield_active=config.safety_shield_active_on_interventions,
        stress_test_safety_disabled=False,
        extension_policy=config.mppi_candidate_extension_policy,
        source_anchor_plan_id=anchor_plan.plan_id,
    )


def validate_pre_collection_horizon_consistency(
    *,
    repo_root: Path | None = None,
    expected_horizon_steps: int = 30,
    expected_dt_s: float = 0.10,
) -> dict[str, Any]:
    """Verify Simulation, MPPI, MPPI Recorder, Action Branching, Sync & GT share exact horizon.

    Must pass before dataset collection so every recorded tensor and World Model window
    uses the exact unified 3.0 s horizon (H=30, dt=0.10 s) with zero sequence extension.
    """
    root = (repo_root or Path(__file__).resolve().parents[3]).resolve()
    configs_dir = root / "configs"
    expected_dt_ns = round(expected_dt_s * 1_000_000_000)
    expected_duration_s = expected_horizon_steps * expected_dt_s
    expected_duration_ns = expected_horizon_steps * expected_dt_ns

    sim_data = OmegaConf.to_container(
        OmegaConf.load(configs_dir / "simulation" / "mujoco.yaml"),
        resolve=True,
        throw_on_missing=True,
    )
    mppi_cfg = load_mppi_baseline_config(configs_dir / "navigation" / "mppi_baseline_v1.yaml")
    trace_profile, trace_sha = load_mppi_trace_profile(
        configs_dir / "navigation" / "mppi_trace_v1.yaml"
    )
    branch_cfg = load_action_branching_config(
        configs_dir / "dataset" / "action_branching_v1.yaml"
    )
    sync_data = OmegaConf.to_container(
        OmegaConf.load(configs_dir / "perception" / "sync_tracking_v1.yaml"),
        resolve=True,
        throw_on_missing=True,
    )
    gt_data = load_gt_primitives_config(configs_dir / "dataset" / "gt_primitives_v1.yaml")

    errors: list[str] = []

    # 1. Simulation config
    sim_steps = int(sim_data.get("prediction_horizon_steps", -1))
    sim_dt_ns = int(sim_data.get("prediction_horizon_dt_ns", -1))
    sim_ctrl_ns = int(sim_data["control_dt_ns"])
    sim_human_ns = int(sim_data["human_control_dt_ns"])
    sim_phys_ns = int(sim_data["physics_dt_ns"])
    if sim_steps != expected_horizon_steps:
        errors.append(
            f"simulation.prediction_horizon_steps={sim_steps} != {expected_horizon_steps}"
        )
    if sim_dt_ns != expected_dt_ns:
        errors.append(
            f"simulation.prediction_horizon_dt_ns={sim_dt_ns} != {expected_dt_ns}"
        )
    if sim_dt_ns % sim_ctrl_ns != 0 or sim_dt_ns % sim_phys_ns != 0:
        errors.append(
            f"simulation.prediction_horizon_dt_ns={sim_dt_ns} must be divisible by "
            f"control_dt_ns={sim_ctrl_ns} and physics_dt_ns={sim_phys_ns}"
        )
    if sim_human_ns != expected_dt_ns:
        errors.append(
            f"simulation.human_control_dt_ns={sim_human_ns} != {expected_dt_ns}"
        )

    # 2. MPPI baseline config
    if mppi_cfg.horizon_steps != expected_horizon_steps:
        errors.append(f"mppi.horizon_steps={mppi_cfg.horizon_steps} != {expected_horizon_steps}")
    if abs(mppi_cfg.model_dt_s - expected_dt_s) > 1e-9:
        errors.append(f"mppi.model_dt_s={mppi_cfg.model_dt_s} != {expected_dt_s}")
    if abs(mppi_cfg.horizon_duration_s - expected_duration_s) > 1e-9:
        errors.append(
            f"mppi.horizon_duration_s={mppi_cfg.horizon_duration_s} != {expected_duration_s}"
        )
    if abs(mppi_cfg.control_dt_s - sim_ctrl_ns / 1e9) > 1e-9:
        errors.append(
            f"mppi.control_dt_s={mppi_cfg.control_dt_s} != simulation.control_dt_ns={sim_ctrl_ns}"
        )
    # D20: a wall-clock fallback would let host CPU load change seeded episodes.
    if mppi_cfg.planning_deadline_mode != DETERMINISTIC_PLANNING_DEADLINE_MODE:
        errors.append(
            f"mppi.planning_deadline_mode={mppi_cfg.planning_deadline_mode} != "
            f"{DETERMINISTIC_PLANNING_DEADLINE_MODE} (wall-clock fallback is forbidden "
            "during simulation capture)"
        )

    # 3. MPPI Trace Recorder contract
    if trace_profile.expected_horizon_steps != expected_horizon_steps:
        errors.append(
            f"mppi_trace.expected_horizon_steps={trace_profile.expected_horizon_steps} "
            f"!= {expected_horizon_steps}"
        )
    if (
        trace_profile.expected_model_dt_s is None
        or abs(trace_profile.expected_model_dt_s - expected_dt_s) > 1e-9
    ):
        errors.append(
            f"mppi_trace.expected_model_dt_s={trace_profile.expected_model_dt_s} != {expected_dt_s}"
        )
    if not trace_profile.forbid_action_sequence_extension:
        errors.append("mppi_trace must forbid action-sequence extension")

    # 4. Action branching / World Model horizon config
    if branch_cfg.dataset_grid_dt_ns != expected_dt_ns:
        errors.append(
            f"action_branching.dataset_grid_dt_ns={branch_cfg.dataset_grid_dt_ns} != {expected_dt_ns}"
        )
    if branch_cfg.branch_horizon_ns != expected_duration_ns:
        errors.append(
            f"action_branching.branch_horizon_ns={branch_cfg.branch_horizon_ns} != {expected_duration_ns}"
        )
    if branch_cfg.future_intervals_10hz != expected_horizon_steps:
        errors.append(
            f"action_branching.future_intervals_10hz={branch_cfg.future_intervals_10hz} "
            f"!= {expected_horizon_steps}"
        )
    if branch_cfg.native_control_dt_ns != sim_ctrl_ns:
        errors.append(
            f"action_branching.native_control_dt_ns={branch_cfg.native_control_dt_ns} "
            f"!= simulation.control_dt_ns={sim_ctrl_ns}"
        )
    if branch_cfg.allow_mppi_candidate_extension or (
        branch_cfg.mppi_candidate_extension_policy != "none_exact_horizon_match"
    ):
        errors.append("action_branching must disable MPPI action-sequence extension")

    # 5. Sync / tracking dataset grid
    grid = sync_data["dataset_grid"]
    if int(grid["dt_ns"]) != expected_dt_ns:
        errors.append(f"sync_tracking.dataset_grid.dt_ns={grid['dt_ns']} != {expected_dt_ns}")
    if int(grid["future_intervals"]) != expected_horizon_steps:
        errors.append(
            f"sync_tracking.dataset_grid.future_intervals={grid['future_intervals']} "
            f"!= {expected_horizon_steps}"
        )
    if int(grid["future_states"]) != expected_horizon_steps:
        errors.append(
            f"sync_tracking.dataset_grid.future_states={grid['future_states']} "
            f"!= {expected_horizon_steps}"
        )

    # 6. GT primitives feasibility horizon
    feas = gt_data["feasibility"]
    if abs(float(feas["horizon_dt_s"]) - expected_dt_s) > 1e-9:
        errors.append(f"gt_primitives.feasibility.horizon_dt_s={feas['horizon_dt_s']} != {expected_dt_s}")
    if int(feas.get("horizon_steps", expected_horizon_steps)) != expected_horizon_steps:
        errors.append(
            f"gt_primitives.feasibility.horizon_steps={feas.get('horizon_steps')} "
            f"!= {expected_horizon_steps}"
        )
    # 6b. D09 M1 target: Dh=4, cumulative from anchor, anchor_robot_base, same horizon.
    if "m1_target" not in gt_data:
        errors.append("gt_primitives.m1_target is missing (approved D09 M1 target)")
    else:
        try:
            validate_m1_target_config(
                gt_data["m1_target"],
                expected_horizon_steps=expected_horizon_steps,
                expected_dt_s=expected_dt_s,
            )
        except ValueError as exc:
            errors.append(f"gt_primitives.{exc}")

    # 7. Clean simulation policy: zero synthetic sensor noise during data collection.
    sensor_profiles_checked: list[str] = []
    for sensor_yaml in sorted((configs_dir / "sensors").glob("*.yaml")):
        sdata = OmegaConf.to_container(
            OmegaConf.load(sensor_yaml), resolve=False, throw_on_missing=False
        )
        if not isinstance(sdata, dict):
            continue
        sensor_profiles_checked.append(sensor_yaml.name)
        top_noise = sdata.get("noise")
        if isinstance(top_noise, dict) and bool(top_noise.get("enabled", False)):
            errors.append(
                f"sensors/{sensor_yaml.name}: noise.enabled=true is forbidden during simulation capture"
            )
        for sub_key in ("depth", "lidar", "imu", "wheel_encoder"):
            sub = sdata.get(sub_key)
            if isinstance(sub, dict):
                sub_noise = sub.get("noise")
                if isinstance(sub_noise, dict) and bool(sub_noise.get("enabled", False)):
                    errors.append(
                        f"sensors/{sensor_yaml.name}:{sub_key}.noise.enabled=true is forbidden "
                        "during simulation capture"
                    )

    # 8. D03 goal tolerance alignment in p5_dataset.yaml.
    p5_exp_path = configs_dir / "experiments" / "p5_dataset.yaml"
    p5_exp = OmegaConf.to_container(
        OmegaConf.load(p5_exp_path), resolve=True, throw_on_missing=True
    )
    if not isinstance(p5_exp, dict) or abs(float(p5_exp.get("goal_tolerance_m", -1.0)) - 0.33154018) > 1e-6:
        errors.append(
            f"experiments/p5_dataset.yaml goal_tolerance_m={p5_exp.get('goal_tolerance_m') if isinstance(p5_exp, dict) else None} "
            "!= 0.33154018 (D03)"
        )

    if errors:
        raise ConfigurationError(
            "Pre-collection unified horizon consistency check failed:\n- "
            + "\n- ".join(errors)
        )

    return {
        "consistent": True,
        "unified_horizon_steps": expected_horizon_steps,
        "unified_dt_s": expected_dt_s,
        "unified_dt_ns": expected_dt_ns,
        "unified_duration_s": expected_duration_s,
        "native_control_dt_ns": sim_ctrl_ns,
        "action_sequence_extension_enabled": False,
        "extension_policy": branch_cfg.mppi_candidate_extension_policy,
        "mppi_planning_deadline_mode": mppi_cfg.planning_deadline_mode,
        "simulation_sensor_noise_enabled": False,
        "d03_goal_tolerance_m": float(p5_exp["goal_tolerance_m"]),
        "m1_target_id": gt_data["m1_target"]["target_id"],
        "sensor_profiles_checked": sensor_profiles_checked,
        "configs_checked": {
            "simulation": "configs/simulation/mujoco.yaml",
            "mppi_baseline": mppi_cfg.config_sha256,
            "mppi_trace": trace_sha,
            "action_branching": branch_cfg.config_sha256,
            "sync_tracking": "configs/perception/sync_tracking_v1.yaml",
            "gt_primitives": gt_data["config_sha256"],
            "p5_dataset": "configs/experiments/p5_dataset.yaml",
        },
    }


def _hash_canonical(obj: Any) -> str:
    payload = json.dumps(obj, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return sha256(payload).hexdigest()


def _sensor_sample_fingerprint(sample: Any) -> dict[str, Any]:
    h = sha256()
    if sample.payload is not None:
        h.update(np.ascontiguousarray(sample.payload.values).tobytes())
        if sample.payload.valid_mask is not None:
            h.update(np.ascontiguousarray(sample.payload.valid_mask).tobytes())
    if sample.rgb is not None:
        h.update(f"rgb8:{sample.rgb.width}x{sample.rgb.height}:".encode("ascii"))
        h.update(sample.rgb.pixels)
    return {
        "sensor_id": sample.sensor_id,
        "sample_index": sample.sample_index,
        "capture_time_ns": sample.capture_time_ns,
        "available_time_ns": sample.available_time_ns,
        "status": sample.status,
        "payload_sha256": h.hexdigest(),
    }


def _extract_exogenous_human_schedule(backend: Any) -> dict[str, Any]:
    """Extract deterministic exogenous human pause/turn schedule & actor policy metadata."""
    coop = getattr(backend, "behavior", None) or getattr(backend, "_cooperation", None)
    if coop is None:
        # Non-cooperative control (scripted_noncoop): no cooperation controller, but
        # each human still carries its ground-truth class so the label lives in the episode.
        if getattr(backend, "reaction_class_gt", None) is not None:
            return {"cooperation_active": False, "actors": backend.actor_summary()}
        return {"cooperation_active": False, "actors": {}}
    actors_raw = getattr(coop, "_actors", {})
    summary = {}
    for eid in sorted(actors_raw):
        a = actors_raw[eid]
        summary[eid] = {
            "reaction_class_gt": a.get("reaction_class_gt"),
            "preferred_speed_mps": a.get("preferred_speed_mps"),
            "pause": a.get("pause"),
            "turn": a.get("turn"),
            "added_delay_ticks": a.get("added_delay_ticks"),
            "hesitation_ticks": a.get("hesitation_ticks"),
        }
    return {"cooperation_active": True, "actors": summary}


def _extract_cooperation_state(backend: Any) -> dict[str, Any]:
    coop = getattr(backend, "behavior", None) or getattr(backend, "_cooperation", None)
    if coop is None:
        return {"cooperation_active": False}
    enc = getattr(coop, "_encounters", {})
    return {
        "cooperation_active": True,
        "last_time_ns": getattr(coop, "last_time_ns", None),
        "turn_completed": sorted(getattr(coop, "_turn_completed", set())),
        "encounters": {
            eid: {
                "detected_ns": st.detected_ns,
                "response_ns": st.response_ns,
                "last_risk_ns": st.last_risk_ns,
                "target": list(st.target) if st.target is not None else None,
            }
            for eid, st in sorted(enc.items())
        },
        "last_intents": [
            {
                "entity_id": it.entity_id,
                "goal": list(it.goal),
                "speed_mps": it.speed_mps,
                "reaction": it.reaction,
                "scheduled_event": it.scheduled_event,
            }
            for it in getattr(coop, "last_intents", ())
        ],
    }


def _apply_observable_branch_safety_shield(
    cmd_requested: Twist2D,
    *,
    view: PolicyObservationView,
    calibration: SensorCalibrationBundle,
    mppi_cfg: MPPIBaselineConfig,
    previous_filtered: Twist2D,
    drive: Any,
    safety_shield_active: bool,
) -> tuple[Twist2D, bool, str | None]:
    """Apply causal observable swept-corridor LiDAR + track safety shield and DriveProfile limits."""
    assert_policy_view_clean(view)
    cmd = Twist2D(
        max(mppi_cfg.min_vx_mps, min(mppi_cfg.max_vx_mps, cmd_requested.linear_x)),
        max(-mppi_cfg.max_vy_mps, min(mppi_cfg.max_vy_mps, cmd_requested.linear_y)),
        max(
            -mppi_cfg.max_omega_radps,
            min(mppi_cfg.max_omega_radps, cmd_requested.angular_z),
        ),
    )
    override = False
    reason: str | None = None

    if safety_shield_active:
        v_lin = hypot(cmd.linear_x, cmd.linear_y)
        if v_lin > 0.03:
            lidar_sample = (
                view.sample(LIDAR_SENSOR_ID)
                if any(s.sensor_id == LIDAR_SENSOR_ID for s in view.sensors)
                else None
            )
            if (
                lidar_sample is not None
                and lidar_sample.payload is not None
                and calibration.lidar_config is not None
            ):
                ranges = np.asarray(lidar_sample.payload.values, dtype=np.float64)
                valid = (
                    np.asarray(lidar_sample.payload.valid_mask, dtype=bool)
                    if lidar_sample.payload.valid_mask is not None
                    else None
                )
                pts_base, mask = lidar_scan_to_robot_base_xy(ranges, valid, calibration)
                if np.any(mask):
                    pts_v = pts_base[mask]
                    ux = cmd.linear_x / v_lin
                    uy = cmd.linear_y / v_lin
                    proj_along = pts_v[:, 0] * ux + pts_v[:, 1] * uy
                    proj_perp = np.abs(-pts_v[:, 0] * uy + pts_v[:, 1] * ux)
                    stop_ahead = mppi_cfg.robot_radius_m + mppi_cfg.lidar_stop_clearance_m
                    corridor_half = mppi_cfg.robot_radius_m + 0.035
                    if np.any(
                        (proj_along > 0.0)
                        & (proj_along <= stop_ahead)
                        & (proj_perp <= corridor_half)
                    ):
                        cmd = Twist2D(0.0, 0.0, 0.0)
                        override = True
                        reason = "lidar_proximity_shield"

        if (
            not override
            and v_lin > 0.02
            and mppi_cfg.use_tracked_humans
            and view.human_tracks.status == "valid"
            and view.human_tracks.frame_id == ROBOT_BASE_FRAME
        ):
            active = np.flatnonzero(view.human_tracks.valid_mask)
            stop_h = (
                mppi_cfg.robot_radius_m
                + mppi_cfg.human_radius_m
                + mppi_cfg.human_stop_clearance_m
            )
            for slot_idx in active:
                row = view.human_tracks.tracks[slot_idx]
                hx0, hy0, hvx, hvy = (
                    float(row[0]),
                    float(row[1]),
                    float(row[2]),
                    float(row[3]),
                )
                curr_d = hypot(hx0, hy0)
                for tp in (0.10, 0.20, mppi_cfg.human_stop_horizon_s):
                    rx_p = cmd.linear_x * tp
                    ry_p = cmd.linear_y * tp
                    next_d = hypot(rx_p - (hx0 + hvx * tp), ry_p - (hy0 + hvy * tp))
                    if next_d <= stop_h and (next_d <= curr_d + 0.02 or curr_d <= stop_h):
                        cmd = Twist2D(0.0, 0.0, 0.0)
                        override = True
                        reason = "human_proximity_shield"
                        break
                if override:
                    break

    cmd_limited = drive.limit(cmd, previous_filtered, mppi_cfg.control_dt_s)
    cmd_filtered = Twist2D(
        max(mppi_cfg.min_vx_mps, cmd_limited.linear_x),
        max(-mppi_cfg.max_vy_mps, min(mppi_cfg.max_vy_mps, cmd_limited.linear_y)),
        max(
            -mppi_cfg.max_omega_radps,
            min(mppi_cfg.max_omega_radps, cmd_limited.angular_z),
        ),
    )
    return cmd_filtered, override, reason


def _default_sync_specs(*, include_depth: bool) -> list[SensorSyncSpec]:
    specs = [
        SensorSyncSpec("lidar", max_age_ns=250_000_000, required=True),
        SensorSyncSpec("imu", max_age_ns=100_000_000, required=True),
        SensorSyncSpec("wheel_encoder", max_age_ns=100_000_000, required=True),
        SensorSyncSpec("odometry", max_age_ns=100_000_000, required=True),
    ]
    if include_depth:
        specs.insert(0, SensorSyncSpec("depth", max_age_ns=200_000_000, required=False))
    return specs


def _trace_row_for_p5(
    truth: Any,
    clearance: Any,
    *,
    intentional_wait: bool = False,
    safety_override_reason: str | None = None,
) -> dict[str, Any]:
    r = truth.robot
    rv_w = body_velocity_to_world(r.velocity, r.pose)
    return {
        "time_ns": truth.stamp.timestamp.time_ns,
        "robot": {
            "xy": (r.pose.x, r.pose.y),
            "yaw": r.pose.yaw,
            "velocity": (rv_w.linear_x, rv_w.linear_y),
        },
        "humans": {
            h.entity_id: {
                "xy": (h.pose.x, h.pose.y),
                "yaw": h.pose.yaw,
                "velocity": (h.velocity.linear_x, h.velocity.linear_y),
            }
            for h in truth.humans
        },
        "clearance": asdict(clearance) if clearance is not None else None,
        "intentional_wait": intentional_wait,
        "safety_override_reason": safety_override_reason,
    }


def _execute_single_branch_from_reset(
    sim_cfg: Any,
    *,
    branch_family_id: str,
    split: str,
    episode_seed: int,
    mppi_seed: int,
    anchor_time_ns: int,
    human_backend_id: str,
    mppi_cfg: MPPIBaselineConfig,
    branch_cfg: ActionBranchingConfig,
    p5_protocol: P5ProtocolConfig | None,
    shortest_feasible_path_m: float | None,
    scene_feasibility_status: SceneFeasibilityStatus,
    include_depth: bool,
    candidate_spec: BranchCandidatePlan | Literal["mppi_selected_open_loop"],
    n_max: int = 6,
    trace_output_dir: Path | None = None,
    trace_profile: MPPITraceStorageProfile | None = None,
) -> dict[str, Any]:
    """Replay full deterministic prefix from reset to ``anchor_time_ns`` then execute branch."""
    if anchor_time_ns < branch_cfg.min_prefix_history_ns:
        raise ContractError(
            f"anchor_time_ns {anchor_time_ns} < min_prefix_history_ns {branch_cfg.min_prefix_history_ns}"
        )
    if anchor_time_ns % branch_cfg.dataset_grid_dt_ns != 0:
        raise ContractError("anchor_time_ns must align to dataset_grid_dt_ns (100 ms)")
    if mppi_cfg.horizon_steps != branch_cfg.future_intervals_10hz:
        raise ConfigurationError(
            f"MPPI horizon_steps={mppi_cfg.horizon_steps} must equal "
            f"branch future_intervals_10hz={branch_cfg.future_intervals_10hz} "
            "(action-sequence extension is disabled)"
        )
    if abs(mppi_cfg.model_dt_s - branch_cfg.dataset_grid_dt_ns / 1e9) > 1e-9:
        raise ConfigurationError(
            f"MPPI model_dt_s={mppi_cfg.model_dt_s} must equal "
            f"branch dataset_grid_dt_ns={branch_cfg.dataset_grid_dt_ns}"
        )
    if mppi_cfg.planning_deadline_mode != DETERMINISTIC_PLANNING_DEADLINE_MODE:
        raise ConfigurationError(
            f"MPPI planning_deadline_mode={mppi_cfg.planning_deadline_mode!r} acts on host "
            "wall-clock time and breaks bit-exact common-prefix replay; branch families "
            f"require {DETERMINISTIC_PLANNING_DEADLINE_MODE!r} (D20)"
        )
    sim_horizon_steps = int(
        OmegaConf.select(sim_cfg, "simulation.prediction_horizon_steps", default=30)
    )
    sim_horizon_dt_ns = int(
        OmegaConf.select(
            sim_cfg, "simulation.prediction_horizon_dt_ns", default=100_000_000
        )
    )
    if sim_horizon_steps != mppi_cfg.horizon_steps or (
        sim_horizon_dt_ns != branch_cfg.dataset_grid_dt_ns
    ):
        raise ConfigurationError(
            f"simulation prediction_horizon ({sim_horizon_steps} @ {sim_horizon_dt_ns} ns) "
            f"must match unified MPPI/WM horizon ({mppi_cfg.horizon_steps} @ "
            f"{branch_cfg.dataset_grid_dt_ns} ns)"
        )

    world = build_world(sim_cfg)
    bundle = build_mecanum_calibration(
        depth_config=world.depth_camera,
        lidar_config=world.lidar,
        imu_config=world.imu,
        wheel_encoder_config=world.wheel_encoder,
        odometry_config=world.odometry,
        lidar_height_m=float(sim_cfg.robots.lidar_height_m),
        depth_camera_height_m=float(sim_cfg.robots.depth_camera_height_m),
    )
    sync = CausalSensorSynchronizer(_default_sync_specs(include_depth=include_depth))
    tracker = SensorHumanTracker(
        bundle,
        TrackerConfig(
            enabled=True,
            use_depth_fusion=include_depth,
            min_confirm_hits=2,
        ),
    )
    branch_label = (
        "mppi_selected_open_loop"
        if isinstance(candidate_spec, str)
        else candidate_spec.branch_name
    )
    ep_id = f"{branch_family_id}__{branch_label}"
    reader = PolicyObservationReader(
        episode_id=ep_id,
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        synchronizer=sync,
        calibration=bundle,
        tracker=tracker,
    )
    controller = MPPIBaselineController(mppi_cfg, bundle)
    controller.reset(
        episode_id=ep_id,
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        seed=mppi_seed,
        static_collision=world.scene.collision,
    )
    drive = mppi_cfg.to_drive_profile()
    trace_recorder = (
        MPPITraceRecorder(
            episode_id=ep_id,
            mppi_config=mppi_cfg,
            storage_profile=trace_profile,
            mppi_seed=mppi_seed,
        )
        if trace_output_dir is not None
        else None
    )

    backend = create_human_backend(human_backend_id)
    engine = MuJoCoEngine(human_backend=backend)

    dt_ns = branch_cfg.native_control_dt_ns
    grid_dt_ns = branch_cfg.dataset_grid_dt_ns
    anchor_tick = anchor_time_ns // dt_ns
    horizon_ticks = branch_cfg.branch_horizon_ns // dt_ns
    total_target_ticks = anchor_tick + horizon_ticks

    past_actions: list[ActionSubtick] = []
    prefix_sensor_fingerprints: list[dict[str, Any]] = []
    prefix_gt_rows: list[dict[str, Any]] = []
    all_p5_rows: list[dict[str, Any]] = []
    all_events: list[dict[str, Any]] = []

    post_requested_50ms: list[list[float]] = []
    post_filtered_50ms: list[list[float]] = []
    post_limited_50ms: list[list[float]] = []
    post_executed_50ms: list[list[float]] = []
    post_safety_override_50ms: list[bool] = []
    post_safety_reason_50ms: list[str | None] = []
    post_limited_subticks: list[ActionSubtick] = []
    post_executed_subticks: list[ActionSubtick] = []
    post_gt_by_time_ns: dict[int, Any] = {}
    post_exogenous_events_seen: list[dict[str, Any]] = []

    anchor_fingerprint: dict[str, Any] | None = None
    anchor_mppi_plan: MPPIPlanResult | None = None
    resolved_candidate: BranchCandidatePlan | None = (
        None if isinstance(candidate_spec, str) else candidate_spec
    )
    exogenous_schedule: dict[str, Any] = {}
    depth_samples_total = 0

    try:
        engine.load(sim_cfg)
        obs = engine.reset(seed=episode_seed)
        sync.ingest_observation(obs)
        for slot in obs.sensors:
            if slot.sample is not None:
                prefix_sensor_fingerprints.append(_sensor_sample_fingerprint(slot.sample))
                if slot.sensor_id == "depth":
                    depth_samples_total += 1
        exogenous_schedule = _extract_exogenous_human_schedule(backend)
        truth = engine.get_ground_truth()
        all_p5_rows.append(_trace_row_for_p5(truth, engine.get_clearance()))
        prefix_gt_rows.append(
            {
                "tick": 0,
                "time_ns": 0,
                "robot": [
                    truth.robot.pose.x,
                    truth.robot.pose.y,
                    truth.robot.pose.yaw,
                    truth.robot.velocity.linear_x,
                    truth.robot.velocity.linear_y,
                    truth.robot.velocity.angular_z,
                ],
                "humans": [
                    [h.entity_id, h.pose.x, h.pose.y, h.pose.yaw, h.velocity.linear_x, h.velocity.linear_y]
                    for h in truth.humans
                ],
            }
        )

        prev_filtered = Twist2D(0.0, 0.0, 0.0)
        terminated_before_anchor = False

        for tick in range(total_target_ticks):
            t_ns = obs.stamp.timestamp.time_ns
            view = reader.build_view(t_ns, tick=tick, past_actions=past_actions)
            assert_policy_view_clean(view)

            # At anchor (t_ns == anchor_time_ns): compute anchor MPPI plan & freeze common-prefix fingerprint!
            if tick <= anchor_tick:
                plan = controller.plan(view)
                if tick == anchor_tick:
                    anchor_mppi_plan = plan
                    if isinstance(candidate_spec, str):
                        resolved_candidate = make_mppi_selected_candidate_plan(
                            anchor_mppi_plan, branch_cfg
                        )
                    # Compute comprehensive bit-exact common-prefix fingerprint BEFORE branch diverges!
                    mppi_fp = {
                        "optimized_controls_sha256": sha256(
                            np.ascontiguousarray(plan.optimized_controls).tobytes()
                        ).hexdigest(),
                        "sampled_controls_sha256": sha256(
                            np.ascontiguousarray(plan.sampled_controls).tobytes()
                        ).hexdigest(),
                        "candidate_costs_sha256": sha256(
                            np.ascontiguousarray(plan.candidate_costs).tobytes()
                        ).hexdigest(),
                        "cmd_filtered": [
                            plan.cmd_filtered.linear_x,
                            plan.cmd_filtered.linear_y,
                            plan.cmd_filtered.angular_z,
                        ],
                    }
                    tracker_fp = {
                        "status": view.human_tracks.status,
                        "valid_mask": view.human_tracks.valid_mask.tolist(),
                        "tracks_sha256": sha256(
                            np.ascontiguousarray(view.human_tracks.tracks).tobytes()
                        ).hexdigest(),
                    }
                    coop_fp = _extract_cooperation_state(backend)
                    phys_sha = _hash_canonical(prefix_gt_rows)
                    sens_sha = _hash_canonical(prefix_sensor_fingerprints)
                    coop_sha = _hash_canonical(coop_fp)
                    trk_sha = _hash_canonical(tracker_fp)
                    ctrl_sha = _hash_canonical(mppi_fp)
                    anchor_fingerprint = {
                        "anchor_time_ns": anchor_time_ns,
                        "anchor_tick": anchor_tick,
                        "physics_gt_sha256": phys_sha,
                        "human_backend_exogenous_sha256": coop_sha,
                        "sensor_queue_sha256": sens_sha,
                        "tracker_state_sha256": trk_sha,
                        "mppi_controller_sha256": ctrl_sha,
                        "sensor_sample_count_up_to_anchor": len(prefix_sensor_fingerprints),
                        "overall_sha256": _hash_canonical(
                            [phys_sha, coop_sha, sens_sha, trk_sha, ctrl_sha]
                        ),
                    }
                if tick < anchor_tick or (
                    resolved_candidate is not None
                    and resolved_candidate.data_regime
                    == "observational_natural_closed_loop"
                ):
                    cmd_req = plan.cmd_requested
                    cmd_filt = plan.cmd_filtered
                    s_ov = plan.safety_override
                    s_reason = plan.safety_override_reason
                    i_wait = plan.safety_override
                    if trace_recorder is not None:
                        trace_recorder.record_plan(plan, tick=tick)
                else:
                    assert resolved_candidate is not None
                    assert resolved_candidate.proposed_10hz_controls is not None
                    iv_idx = (tick - anchor_tick) // branch_cfg.subticks_per_10hz_interval
                    tw = resolved_candidate.proposed_10hz_controls[iv_idx]
                    cmd_req = Twist2D(float(tw[0]), float(tw[1]), float(tw[2]))
                    cmd_filt, s_ov, s_reason = _apply_observable_branch_safety_shield(
                        cmd_req,
                        view=view,
                        calibration=bundle,
                        mppi_cfg=mppi_cfg,
                        previous_filtered=prev_filtered,
                        drive=drive,
                        safety_shield_active=resolved_candidate.safety_shield_active,
                    )
                    i_wait = bool(resolved_candidate.intentional_wait_10hz[iv_idx] or s_ov)
            else:
                assert resolved_candidate is not None
                if resolved_candidate.data_regime == "observational_natural_closed_loop":
                    plan = controller.plan(view)
                    cmd_req = plan.cmd_requested
                    cmd_filt = plan.cmd_filtered
                    s_ov = plan.safety_override
                    s_reason = plan.safety_override_reason
                    i_wait = plan.safety_override
                    if trace_recorder is not None:
                        trace_recorder.record_plan(plan, tick=tick)
                else:
                    assert resolved_candidate.proposed_10hz_controls is not None
                    iv_idx = (tick - anchor_tick) // branch_cfg.subticks_per_10hz_interval
                    tw = resolved_candidate.proposed_10hz_controls[iv_idx]
                    cmd_req = Twist2D(float(tw[0]), float(tw[1]), float(tw[2]))
                    cmd_filt, s_ov, s_reason = _apply_observable_branch_safety_shield(
                        cmd_req,
                        view=view,
                        calibration=bundle,
                        mppi_cfg=mppi_cfg,
                        previous_filtered=prev_filtered,
                        drive=drive,
                        safety_shield_active=resolved_candidate.safety_shield_active,
                    )
                    i_wait = bool(resolved_candidate.intentional_wait_10hz[iv_idx] or s_ov)

            action = RobotAction(
                entity_id=truth.robot.entity_id,
                velocity=cmd_filt,
                timestamp=truth.stamp.timestamp,
            )
            res = engine.step(action)
            if (
                trace_recorder is not None
                and (
                    tick < anchor_tick
                    or (
                        resolved_candidate is not None
                        and resolved_candidate.data_regime
                        == "observational_natural_closed_loop"
                    )
                )
            ):
                trace_recorder.record_execution(plan_id=plan.plan_id, step_result=res)

            end_ns = res.observation.stamp.timestamp.time_ns
            r_lim = res.limited.robot.velocity
            r_exe = res.executed.robot.velocity
            prev_filtered = cmd_filt

            sub_lim = ActionSubtick(
                t_ns, end_ns, r_lim.linear_x, r_lim.linear_y, r_lim.angular_z
            )
            sub_exe = ActionSubtick(
                t_ns, end_ns, r_exe.linear_x, r_exe.linear_y, r_exe.angular_z
            )
            past_actions.append(sub_lim)
            sync.ingest_samples(res.sensor_samples)
            for s_sample in res.sensor_samples:
                if s_sample.sensor_id == "depth":
                    depth_samples_total += 1
                if tick < anchor_tick:
                    prefix_sensor_fingerprints.append(_sensor_sample_fingerprint(s_sample))

            obs = res.observation
            truth = res.ground_truth
            all_p5_rows.append(
                _trace_row_for_p5(
                    truth,
                    res.clearance,
                    intentional_wait=i_wait,
                    safety_override_reason=s_reason,
                )
            )
            for ev in res.contacts:
                all_events.append(asdict(ev))

            if tick < anchor_tick:
                prefix_gt_rows.append(
                    {
                        "tick": tick + 1,
                        "time_ns": end_ns,
                        "robot": [
                            truth.robot.pose.x,
                            truth.robot.pose.y,
                            truth.robot.pose.yaw,
                            truth.robot.velocity.linear_x,
                            truth.robot.velocity.linear_y,
                            truth.robot.velocity.angular_z,
                        ],
                        "humans": [
                            [
                                h.entity_id,
                                h.pose.x,
                                h.pose.y,
                                h.pose.yaw,
                                h.velocity.linear_x,
                                h.velocity.linear_y,
                            ]
                            for h in truth.humans
                        ],
                    }
                )
            else:
                post_requested_50ms.append(
                    [cmd_req.linear_x, cmd_req.linear_y, cmd_req.angular_z]
                )
                post_filtered_50ms.append(
                    [cmd_filt.linear_x, cmd_filt.linear_y, cmd_filt.angular_z]
                )
                post_limited_50ms.append(
                    [r_lim.linear_x, r_lim.linear_y, r_lim.angular_z]
                )
                post_executed_50ms.append(
                    [r_exe.linear_x, r_exe.linear_y, r_exe.angular_z]
                )
                post_safety_override_50ms.append(s_ov)
                post_safety_reason_50ms.append(s_reason)
                post_limited_subticks.append(sub_lim)
                post_executed_subticks.append(sub_exe)
                post_gt_by_time_ns[end_ns] = truth
                coop_st = _extract_cooperation_state(backend)
                for it in coop_st.get("last_intents", ()):
                    if it["scheduled_event"] is not None:
                        post_exogenous_events_seen.append(
                            {
                                "time_ns": end_ns,
                                "entity_id": it["entity_id"],
                                "scheduled_event": it["scheduled_event"],
                            }
                        )

            if res.terminated or res.truncated:
                if tick < anchor_tick:
                    terminated_before_anchor = True
                break

        meta = engine.get_metadata()
    finally:
        engine.close()

    if terminated_before_anchor or anchor_fingerprint is None or resolved_candidate is None:
        raise ContractError(
            f"episode terminated before reaching anchor_time_ns={anchor_time_ns}"
        )

    published_trace = None
    if trace_recorder is not None and trace_output_dir is not None:
        published_trace = str(trace_recorder.publish(trace_output_dir))

    # Build locked 30-step 10 Hz future tensors strictly up to terminal (NaN + False after terminal!).
    n_iv = branch_cfg.future_intervals_10hz
    future_timestamps_ns = [anchor_time_ns + (k + 1) * grid_dt_ns for k in range(n_iv)]
    valid_horizon_mask = np.zeros(n_iv, dtype=bool)
    safety_intervened_10hz = np.zeros(n_iv, dtype=bool)
    applied_matches_candidate_mask = np.zeros(n_iv, dtype=bool)
    intrainterval_change_mask = np.zeros(n_iv, dtype=bool)

    applied_limited_10hz = np.full((n_iv, 3), np.nan, dtype=np.float64)
    executed_realized_10hz = np.full((n_iv, 3), np.nan, dtype=np.float64)
    future_robot_pose_10hz = np.full((n_iv, 3), np.nan, dtype=np.float64)
    future_human_states_10hz = np.full((n_iv, n_max, 4), np.nan, dtype=np.float64)
    future_human_valid_mask = np.zeros((n_iv, n_max), dtype=bool)
    actor_ids_ordered: tuple[str | None, ...] = tuple(
        [h.entity_id for h in world.scene.humans]
        + [None] * (n_max - len(world.scene.humans))
    )

    sub_per_iv = branch_cfg.subticks_per_10hz_interval
    for k in range(n_iv):
        t_start = anchor_time_ns + k * grid_dt_ns
        t_end = t_start + grid_dt_ns
        if t_end not in post_gt_by_time_ns:
            # Terminal occurred before this future 10 Hz grid step -> NEVER fabricate future!
            break
        valid_horizon_mask[k] = True
        gt_k = post_gt_by_time_ns[t_end]
        future_robot_pose_10hz[k] = [
            gt_k.robot.pose.x,
            gt_k.robot.pose.y,
            gt_k.robot.pose.yaw,
        ]
        for h_idx, h in enumerate(gt_k.humans):
            future_human_states_10hz[k, h_idx] = [
                h.pose.x,
                h.pose.y,
                h.velocity.linear_x,
                h.velocity.linear_y,
            ]
            future_human_valid_mask[k, h_idx] = True

        sub_lo = k * sub_per_iv
        sub_hi = min(len(post_limited_subticks), sub_lo + sub_per_iv)
        agg_lim = aggregate_action_interval(
            post_limited_subticks[sub_lo:sub_hi], t_start, t_end
        )
        agg_exe = aggregate_action_interval(
            post_executed_subticks[sub_lo:sub_hi], t_start, t_end
        )
        applied_limited_10hz[k] = agg_lim.mean_twist
        executed_realized_10hz[k] = agg_exe.mean_twist
        intrainterval_change_mask[k] = agg_lim.has_intrainterval_change

        iv_shield = any(post_safety_override_50ms[sub_lo:sub_hi])
        safety_intervened_10hz[k] = iv_shield

        if resolved_candidate.proposed_10hz_controls is not None:
            prop = resolved_candidate.proposed_10hz_controls[k]
            l2_err = float(np.linalg.norm(applied_limited_10hz[k] - prop))
            applied_matches_candidate_mask[k] = (
                (not iv_shield) and l2_err <= branch_cfg.applied_match_tolerance_l2
            )

    # D09 M1 target: origin = each human's own position at the anchor, frame frozen at
    # the anchor robot pose. Both come from the common-prefix GT row at anchor_time_ns.
    anchor_row = next(
        (row for row in reversed(prefix_gt_rows) if row["time_ns"] == anchor_time_ns),
        None,
    )
    if anchor_row is None:
        raise ContractError(f"no prefix GT row at anchor_time_ns={anchor_time_ns}")
    anchor_robot_pose_world = np.asarray(anchor_row["robot"][0:3], dtype=np.float64)
    anchor_humans_by_id = {row[0]: row for row in anchor_row["humans"]}
    anchor_human_states_world = np.full((n_max, 4), np.nan, dtype=np.float64)
    anchor_human_valid_mask = np.zeros(n_max, dtype=bool)
    for h_idx, actor_id in enumerate(actor_ids_ordered):
        if actor_id is not None and actor_id in anchor_humans_by_id:
            _, hx, hy, _hyaw, hvx, hvy = anchor_humans_by_id[actor_id]
            anchor_human_states_world[h_idx] = [hx, hy, hvx, hvy]
            anchor_human_valid_mask[h_idx] = True
    m1_target = build_m1_human_trajectory_target(
        anchor_robot_pose_world=anchor_robot_pose_world,
        anchor_human_states_world=anchor_human_states_world,
        anchor_human_valid_mask=anchor_human_valid_mask,
        future_human_states_world=future_human_states_10hz,
        future_human_valid_mask=future_human_valid_mask,
        valid_horizon_mask=valid_horizon_mask,
        human_actor_ids=actor_ids_ordered,
    )

    p5_eval = (
        evaluate_p5_episode(
            all_p5_rows,
            all_events,
            timing={
                "robot_control_dt_ns": int(sim_cfg.simulation.control_dt_ns),
                "physics_dt_ns": int(sim_cfg.simulation.physics_dt_ns),
            },
            end_reason=meta.end_reason,
            infra_valid=meta.status in ("running", "terminated", "truncated"),
            goals={
                "robot": (world.scene.robot.goal.x, world.scene.robot.goal.y),
                **{h.entity_id: (h.goal.x, h.goal.y) for h in world.scene.humans},
            },
            radii={
                "robot": float(world.scene.robot.radius_m),
                **{
                    h.entity_id: float(sim_cfg.scenarios.human_profile.radius_m)
                    for h in world.scene.humans
                },
            },
            protocol=p5_protocol,
            shortest_feasible_path_m=shortest_feasible_path_m,
            scene_feasibility_status=scene_feasibility_status,
            last_valid_tick=meta.last_valid_tick,
        )
        if p5_protocol is not None
        else None
    )

    mppi_b = int(mppi_cfg.num_samples)
    executed_mppi_cands = 1 if resolved_candidate.source_anchor_plan_id is not None else 0

    return {
        "schema_version": BRANCHING_SCHEMA_VERSION,
        "branching_profile_id": branch_cfg.profile_id,
        "branching_config_sha256": branch_cfg.config_sha256,
        "branch_family_id": branch_family_id,
        "split_group_id": branch_family_id,
        "split": split,
        "episode_id": ep_id,
        "executed_branch_id": f"{ep_id}:seed{episode_seed}:anchor{anchor_time_ns}",
        "episode_seed": episode_seed,
        "mppi_seed": mppi_seed,
        "human_backend_id": human_backend_id,
        "anchor_time_ns": anchor_time_ns,
        "branch_name": resolved_candidate.branch_name,
        "candidate_id": resolved_candidate.candidate_id,
        "candidate_source": resolved_candidate.candidate_source,
        "data_regime": resolved_candidate.data_regime,
        "supports_counterfactual_causality_claim": False,  # Promoted ONLY after family parity check!
        "executed_in_simulator": True,
        "known_before_anchor": resolved_candidate.known_before_anchor,
        "safety_shield_active": resolved_candidate.safety_shield_active,
        "stress_test_safety_disabled": resolved_candidate.stress_test_safety_disabled,
        "extension_policy": resolved_candidate.extension_policy,
        "source_anchor_plan_id": resolved_candidate.source_anchor_plan_id,
        "executed_candidate_count": 1,
        "unexecuted_mppi_candidates_excluded_from_labels": mppi_b - executed_mppi_cands,
        "unexecuted_candidate_human_labels_generated": False,
        "command_hold_convention": branch_cfg.command_hold_convention,
        "prefix_fingerprint": anchor_fingerprint,
        "exogenous_human_schedule": exogenous_schedule,
        "post_exogenous_events_seen": post_exogenous_events_seen,
        "depth_samples_total": depth_samples_total,
        "published_mppi_trace_dir": published_trace,
        "anchor_mppi_num_samples": mppi_b,
        "end_reason": meta.end_reason,
        "status": meta.status,
        "last_valid_tick": meta.last_valid_tick,
        "post_terminal_states_fabricated": False,
        "future_10hz": {
            "timestamps_ns": future_timestamps_ns,
            "valid_horizon_mask": valid_horizon_mask,
            "valid_step_count": int(np.sum(valid_horizon_mask)),
            "proposed_candidate_10hz": (
                resolved_candidate.proposed_10hz_controls.copy()
                if resolved_candidate.proposed_10hz_controls is not None
                else None
            ),
            "applied_limited_10hz": applied_limited_10hz,
            "executed_realized_10hz": executed_realized_10hz,
            "safety_intervened_10hz_mask": safety_intervened_10hz,
            "applied_matches_candidate_mask": applied_matches_candidate_mask,
            "intrainterval_change_mask": intrainterval_change_mask,
            "future_robot_pose_10hz": future_robot_pose_10hz,
            "future_human_states_10hz": future_human_states_10hz,
            "future_human_valid_mask": future_human_valid_mask,
            "human_actor_ids": actor_ids_ordered,
            "anchor_robot_pose_world": anchor_robot_pose_world,
            "anchor_human_states_world": anchor_human_states_world,
            "anchor_human_valid_mask": anchor_human_valid_mask,
            "m1_human_trajectory_target": m1_target,
        },
        "post_native_50ms": {
            "requested": np.asarray(post_requested_50ms, dtype=np.float64),
            "filtered": np.asarray(post_filtered_50ms, dtype=np.float64),
            "limited": np.asarray(post_limited_50ms, dtype=np.float64),
            "executed": np.asarray(post_executed_50ms, dtype=np.float64),
            "safety_override_mask": np.asarray(post_safety_override_50ms, dtype=bool),
            "safety_override_reasons": tuple(post_safety_reason_50ms),
        },
        "p5_evaluation": p5_eval,
    }


def execute_branch_family(
    sim_cfg: Any,
    *,
    branch_family_id: str,
    split: str,
    episode_seed: int,
    mppi_seed: int,
    anchor_time_ns: int,
    human_backend_id: str,
    mppi_cfg: MPPIBaselineConfig,
    branch_cfg: ActionBranchingConfig,
    branch_specs: Sequence[BranchCandidatePlan | Literal["mppi_selected_open_loop"]],
    p5_protocol: P5ProtocolConfig | None = None,
    shortest_feasible_path_m: float | None = None,
    scene_feasibility_status: SceneFeasibilityStatus = "UNSPECIFIED",
    include_depth: bool = True,
    n_max: int = 6,
    trace_root_dir: Path | None = None,
    trace_profile: MPPITraceStorageProfile | None = None,
) -> dict[str, Any]:
    """Execute a verified common-prefix branch family from full deterministic reset replay."""
    identifier(branch_family_id, "branch_family_id")
    if split not in ("train", "validation", "test"):
        raise ConfigurationError(f"unsupported dataset split {split!r}")
    if not branch_specs:
        raise ConfigurationError("branch_specs must contain at least one branch")

    branches: list[dict[str, Any]] = []
    seen_names: set[str] = set()
    for spec in branch_specs:
        bname = spec if isinstance(spec, str) else spec.branch_name
        if bname in seen_names:
            raise ContractError(f"duplicate branch_name {bname!r} in family {branch_family_id!r}")
        seen_names.add(bname)
        t_dir = (
            (trace_root_dir / f"{branch_family_id}_{bname}")
            if trace_root_dir is not None
            else None
        )
        run = _execute_single_branch_from_reset(
            deepcopy(sim_cfg),
            branch_family_id=branch_family_id,
            split=split,
            episode_seed=episode_seed,
            mppi_seed=mppi_seed,
            anchor_time_ns=anchor_time_ns,
            human_backend_id=human_backend_id,
            mppi_cfg=mppi_cfg,
            branch_cfg=branch_cfg,
            p5_protocol=p5_protocol,
            shortest_feasible_path_m=shortest_feasible_path_m,
            scene_feasibility_status=scene_feasibility_status,
            include_depth=include_depth,
            candidate_spec=spec,
            n_max=n_max,
            trace_output_dir=t_dir,
            trace_profile=trace_profile,
        )
        branches.append(run)

    # Verify strict bit-exact common-prefix parity AND exogenous human event parity across ALL branches!
    ref_fp = branches[0]["prefix_fingerprint"]
    ref_exo = branches[0]["exogenous_human_schedule"]
    for b in branches[1:]:
        fp = b["prefix_fingerprint"]
        if fp != ref_fp:
            diffs = [k for k in ref_fp if fp.get(k) != ref_fp.get(k)]
            raise ContractError(
                f"common-prefix parity violation in family {branch_family_id!r} "
                f"for branch {b['branch_name']!r}: mismatched {diffs}"
            )
        if b["exogenous_human_schedule"] != ref_exo:
            raise ContractError(
                f"exogenous human schedule mismatch in family {branch_family_id!r} "
                f"for branch {b['branch_name']!r}"
            )

    # Promote counterfactual causality claim ONLY for verified paired interventional branches!
    interventional_count = sum(
        1 for b in branches if b["data_regime"] == "interventional_counterfactual"
    )
    for b in branches:
        if (
            b["data_regime"] == "interventional_counterfactual"
            and interventional_count >= 2
        ):
            b["supports_counterfactual_causality_claim"] = True
        else:
            b["supports_counterfactual_causality_claim"] = False

    return {
        "schema_version": BRANCHING_SCHEMA_VERSION,
        "branch_family_id": branch_family_id,
        "split_group_id": branch_family_id,
        "split": split,
        "episode_seed": episode_seed,
        "mppi_seed": mppi_seed,
        "anchor_time_ns": anchor_time_ns,
        "human_backend_id": human_backend_id,
        "prefix_parity_verified": True,
        "exogenous_human_events_matched": True,
        "prefix_overall_sha256": ref_fp["overall_sha256"],
        "exogenous_human_schedule": ref_exo,
        "branch_count": len(branches),
        "interventional_branch_count": interventional_count,
        "branches": branches,
    }


def build_action_conditioned_label_record(
    branch_record: dict[str, Any],
) -> dict[str, Any]:
    """Build verified offline action-conditioned WM supervision record for ONE executed branch.

    Strictly rejects unexecuted MPPI candidates and preserves explicit separation between
    decision-time proposed inputs and offline closed-loop applied dynamics logs.
    """
    if branch_record.get("executed_in_simulator") is not True or not branch_record.get(
        "executed_branch_id"
    ):
        raise ContractError(
            "cannot create action-conditioned human label from an unexecuted candidate"
        )
    if branch_record.get("unexecuted_candidate_human_labels_generated") is not False:
        raise ContractError("unexecuted candidate human labels are forbidden")

    f10 = branch_record["future_10hz"]
    valid_mask = np.asarray(f10["valid_horizon_mask"], dtype=bool)
    matched_mask = np.asarray(f10["applied_matches_candidate_mask"], dtype=bool)
    safety_mask = np.asarray(f10["safety_intervened_10hz_mask"], dtype=bool)
    h_states = np.asarray(f10["future_human_states_10hz"], dtype=np.float64)
    r_poses = np.asarray(f10["future_robot_pose_10hz"], dtype=np.float64)

    # Guarantee zero post-terminal fabrication (all invalid future slots MUST be NaN).
    if np.any(~valid_mask) and (
        np.any(np.isfinite(h_states[~valid_mask]))
        or np.any(np.isfinite(r_poses[~valid_mask]))
    ):
        raise ContractError("post-terminal future states must be NaN, never fabricated")

    m1_target = f10.get("m1_human_trajectory_target")
    if m1_target is None:
        raise ContractError("branch record lacks the D09 M1 target; re-run the branch")
    m1_mask = np.asarray(m1_target["mask"], dtype=bool)
    m1_values = np.asarray(m1_target["values"], dtype=np.float64)
    if np.any(m1_mask & ~valid_mask[:, None]) or np.any(np.isfinite(m1_values[~m1_mask])):
        raise ContractError("M1 target must be NaN and masked outside the valid horizon")

    is_interventional = (
        branch_record["data_regime"] == "interventional_counterfactual"
    )
    return {
        "schema_version": BRANCHING_SCHEMA_VERSION,
        "channel": "offline_action_conditioned_supervision_only",
        "inference_input": False,
        "branch_family_id": branch_record["branch_family_id"],
        "split_group_id": branch_record["split_group_id"],
        "split": branch_record["split"],
        "executed_branch_id": branch_record["executed_branch_id"],
        "branch_name": branch_record["branch_name"],
        "candidate_id": branch_record["candidate_id"],
        "candidate_source": branch_record["candidate_source"],
        "data_regime": branch_record["data_regime"],
        "supports_counterfactual_causality_claim": bool(
            branch_record["supports_counterfactual_causality_claim"]
        ),
        "anchor_time_ns": branch_record["anchor_time_ns"],
        "future_timestamps_ns": list(f10["timestamps_ns"]),
        "known_before_anchor": bool(branch_record["known_before_anchor"]),
        "candidate_future_actions_proposed_10hz": f10["proposed_candidate_10hz"],
        "closed_loop_future_applied_10hz": {
            "values": f10["applied_limited_10hz"],
            "offline_dynamics_supervision_only": True,
            "inference_available_at_anchor": False,
        },
        "closed_loop_future_executed_10hz": {
            "values": f10["executed_realized_10hz"],
            "offline_dynamics_supervision_only": True,
            "inference_available_at_anchor": False,
        },
        "conditioning_objectives": {
            "requested_intervention_conditioning": {
                "eligible": bool(is_interventional and branch_record["known_before_anchor"]),
                "mask": valid_mask.copy(),
                "semantics": (
                    "Outcome of executing proposed intervention under declared limiter & safety shield"
                ),
            },
            "applied_sequence_conditioning": {
                "eligible": bool(is_interventional and branch_record["known_before_anchor"]),
                "mask": (valid_mask & matched_mask).copy(),
                "masked_out_safety_or_clip_count": int(
                    np.sum(valid_mask & ~matched_mask)
                ),
                "semantics": (
                    "Only intervals where applied_limited_10hz matches anchor-known proposal within tolerance"
                ),
            },
        },
        "valid_horizon_mask": valid_mask,
        "safety_intervened_10hz_mask": safety_mask,
        "future_robot_pose_10hz": r_poses,
        "future_human_states_10hz": h_states,
        "future_human_valid_mask": np.asarray(f10["future_human_valid_mask"], dtype=bool),
        "human_actor_ids": f10["human_actor_ids"],
        # D09 M1 target (Dh=4, cumulative from anchor, anchor_robot_base).
        "m1_human_trajectory_target": m1_target,
        "post_terminal_states_fabricated": False,
        "unexecuted_candidate_human_labels_generated": False,
    }


def validate_branch_family_splits(
    records_or_families: Sequence[dict[str, Any]],
) -> dict[str, Any]:
    """Verify every ``branch_family_id`` maps to exactly one dataset split (zero leakage)."""
    family_to_split: dict[str, str] = {}
    family_counts: dict[str, int] = {}

    def _visit(rec: dict[str, Any]) -> None:
        fid = rec["branch_family_id"]
        sp = rec["split"]
        sgid = rec.get("split_group_id", fid)
        if sgid != fid:
            raise ContractError(
                f"split_group_id {sgid!r} must match branch_family_id {fid!r}"
            )
        if fid in family_to_split and family_to_split[fid] != sp:
            raise ContractError(
                f"split leakage: branch_family_id {fid!r} appears in both "
                f"{family_to_split[fid]!r} and {sp!r}"
            )
        family_to_split[fid] = sp
        family_counts[fid] = family_counts.get(fid, 0) + 1

    for item in records_or_families:
        if "branches" in item:
            _visit(item)
            for b in item["branches"]:
                _visit(b)
        else:
            _visit(item)

    split_totals: dict[str, int] = {}
    for sp in family_to_split.values():
        split_totals[sp] = split_totals.get(sp, 0) + 1
    return {
        "verified": True,
        "unique_families": len(family_to_split),
        "families_per_split": split_totals,
    }


def measure_branch_response_divergence(
    branch_a: dict[str, Any],
    branch_b: dict[str, Any],
) -> dict[str, Any]:
    """Measure quantitative post-anchor human & robot trajectory divergence between paired branches."""
    if branch_a["branch_family_id"] != branch_b["branch_family_id"]:
        raise ContractError("cannot compare branches from different branch_family_id")
    if branch_a["prefix_fingerprint"] != branch_b["prefix_fingerprint"]:
        raise ContractError("paired branches do not share identical prefix fingerprint")

    fa = branch_a["future_10hz"]
    fb = branch_b["future_10hz"]
    common_mask = np.asarray(fa["valid_horizon_mask"], dtype=bool) & np.asarray(
        fb["valid_horizon_mask"], dtype=bool
    )
    common_steps = int(np.sum(common_mask))
    if common_steps == 0:
        return {
            "common_valid_steps": 0,
            "max_human_delta_m": 0.0,
            "mean_human_delta_m": 0.0,
            "final_human_delta_m": 0.0,
            "max_robot_delta_m": 0.0,
            "per_actor_max_delta_m": {},
        }

    ha = np.asarray(fa["future_human_states_10hz"], dtype=np.float64)[common_mask]
    hb = np.asarray(fb["future_human_states_10hz"], dtype=np.float64)[common_mask]
    va = np.asarray(fa["future_human_valid_mask"], dtype=bool)[common_mask]
    vb = np.asarray(fb["future_human_valid_mask"], dtype=bool)[common_mask]
    hm = va & vb

    ra = np.asarray(fa["future_robot_pose_10hz"], dtype=np.float64)[common_mask, :2]
    rb = np.asarray(fb["future_robot_pose_10hz"], dtype=np.float64)[common_mask, :2]
    r_deltas = np.linalg.norm(ra - rb, axis=1)

    h_deltas = np.linalg.norm(ha[:, :, :2] - hb[:, :, :2], axis=2)
    valid_h = h_deltas[hm]
    per_actor: dict[str, float] = {}
    for idx, aid in enumerate(fa["human_actor_ids"]):
        if aid is not None and np.any(hm[:, idx]):
            per_actor[aid] = float(np.max(h_deltas[hm[:, idx], idx]))

    final_valid = h_deltas[-1, hm[-1]] if np.any(hm[-1]) else np.array([0.0])
    return {
        "common_valid_steps": common_steps,
        "max_human_delta_m": float(np.max(valid_h)) if len(valid_h) else 0.0,
        "mean_human_delta_m": float(np.mean(valid_h)) if len(valid_h) else 0.0,
        "final_human_delta_m": float(np.max(final_valid)),
        "max_robot_delta_m": float(np.max(r_deltas)),
        "per_actor_max_delta_m": per_actor,
    }
