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
from dataclasses import asdict, dataclass, replace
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
from narrow_nav.core.validation import finite, identifier, integer, positive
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
    STRUCTURED_AND_NOMINAL_SAMPLE_COUNT,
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

# v2 (D12A-08/09): future_10hz gains raw applied-vs-proposed errors; branch and label records
# carry the D12a primary objective, applied-sequence role and the match tolerance used.
# v3 (D12b-MIX): branch and label records add ``candidate_source_kind``, the alternative-branch
# selection and the interaction-event anchor context (``anchor_role``, ``interaction_event_id``,
# ``early_anchor_time_ns``). ``candidate_source`` keeps its v2 values.
BRANCHING_SCHEMA_VERSION = 3

CANDIDATE_SOURCE_KINDS = ("mppi_closed_loop", "mppi_selected", "mppi_sampled", "scripted")

CONDITIONING_OBJECTIVES = (
    "requested_intervention_conditioning",
    "applied_sequence_conditioning",
)

DataRegime = Literal[
    "observational_natural_closed_loop",
    "interventional_counterfactual",
    "stress_test_safety_disabled",
]


# Rule identifiers implemented by this module. A config naming any other rule is rejected, so
# a profile can never claim a behaviour the code does not have.
ANCHOR_DISTANCE_RULES = ("center_to_center_xy",)
ANCHOR_APPROACH_RULES = ("distance_strictly_decreasing_on_10hz_grid",)
ANCHOR_TRIGGER_GRID = ("dataset_grid_10hz",)
ANCHOR_INSUFFICIENT_HISTORY_POLICIES = ("check_at_min_history",)
MPPI_SAMPLED_RULES = ("uniform_over_feasible_random_samples",)
MPPI_SAMPLED_FALLBACKS = ("uniform_over_all_random_samples",)
BRANCH_SET_FIXED = ("natural_closed_loop_mppi", "scripted_advance", "scripted_stop")


@dataclass(frozen=True, slots=True)
class StallPolicy:
    """D-ENV E6 (2026-12-06): anchor when the natural MPPI run stalls, profile v3.

    Robot speed on the 10 Hz grid is the displacement over the previous 100 ms divided by
    100 ms. A stall is ``speed < speed_threshold_mps`` on consecutive grid samples covering
    ``duration_ns`` while the robot is not at its goal; its anchor is the grid time at which the
    duration is complete. One anchor per stall; the next needs ``rearm_moving_ns`` of motion.
    """

    definition_id: str
    speed_threshold_mps: float
    duration_ns: int
    rearm_moving_ns: int
    speed_estimate: str
    # Schema 4 (researcher 2026-12-07, B6): slow samples count only once the robot has
    # travelled this path length on the grid since reset (0 = schema 3 behaviour).
    min_travel_m: float = 0.0


@dataclass(frozen=True, slots=True)
class AnchorPolicy:
    """D12b-MIX interaction-event anchors (decided 2026-12-05/06), profile v2; profile v3 adds
    the D-ENV E6 stall anchor."""

    definition_id: str
    distance: str
    threshold_m: float
    require_approaching: bool
    approach_rule: str
    one_event_per_human: bool
    merge_window_ns: int
    trigger_grid: str
    same_rule_all_cards: bool
    insufficient_history_policy: str
    late_offset_ns: int
    require_full_history: bool
    stall: StallPolicy | None = None


@dataclass(frozen=True, slots=True)
class BranchSetPolicy:
    """D12b-MIX K = 4 branch set per intervention anchor, profile v2."""

    k: int
    fixed_branches: tuple[str, ...]
    alternative_selection_version: str
    scripted_pool: tuple[str, ...]
    mppi_sampled_rule: str
    mppi_sampled_fallback: str
    # Schema 4 (B6): flag branch_near_duplicate when the natural and scripted_stop robot
    # futures stay within this distance (None = no check, schemas 2-3).
    near_duplicate_robot_deviation_m: float | None = None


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
    conditioning_provisional_pending_researcher_approval: bool
    primary_objective: str
    applied_sequence_role: str
    allow_mppi_candidate_extension: bool
    mppi_candidate_extension_policy: str
    safety_shield_active_on_interventions: bool
    stress_test_safety_disabled: bool
    scripted_profiles: dict[str, tuple[dict[str, Any], ...]]
    config_schema_version: int = 1
    anchor_policy: AnchorPolicy | None = None
    branch_set: BranchSetPolicy | None = None

    @property
    def future_intervals_10hz(self) -> int:
        return self.branch_horizon_ns // self.dataset_grid_dt_ns

    @property
    def subticks_per_10hz_interval(self) -> int:
        return self.dataset_grid_dt_ns // self.native_control_dt_ns


def load_action_branching_config(path: Path) -> ActionBranchingConfig:
    """Load and validate an action-branching profile (schema 1 or 2) with SHA-256.

    Schema 2 (``action_branching_v2.yaml``) adds the D12b-MIX ``anchor_policy`` and
    ``branch_set`` blocks; schema 1 must not carry them.
    """
    raw = path.read_bytes()
    digest = sha256(raw).hexdigest()
    data = OmegaConf.to_container(
        OmegaConf.load(path), resolve=True, throw_on_missing=True
    )
    if not isinstance(data, dict) or data.get("schema_version") not in (1, 2, 3, 4):
        raise ConfigurationError("action_branching config requires schema_version 1, 2, 3 or 4")
    schema = int(data["schema_version"])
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

    primary_objective = str(c["primary_objective"])
    if primary_objective not in CONDITIONING_OBJECTIVES:
        raise ConfigurationError(
            f"conditioning.primary_objective {primary_objective!r} must be one of "
            f"{CONDITIONING_OBJECTIVES}"
        )
    applied_role = identifier(
        str(c["applied_sequence_conditioning"]["role"]),
        "conditioning.applied_sequence_conditioning.role",
    )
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
        conditioning_provisional_pending_researcher_approval=bool(
            c["provisional_pending_researcher_approval"]
        ),
        primary_objective=primary_objective,
        applied_sequence_role=applied_role,
        allow_mppi_candidate_extension=allow_ext,
        mppi_candidate_extension_policy=ext_policy,
        safety_shield_active_on_interventions=bool(
            c["safety_shield_active_on_interventions"]
        ),
        stress_test_safety_disabled=bool(c["stress_test_safety_disabled"]),
        scripted_profiles=profiles,
        config_schema_version=schema,
        anchor_policy=_parse_anchor_policy(data, schema, grid_dt=grid_dt),
        branch_set=_parse_branch_set(data, schema, profiles),
    )


def _choice(value: object, allowed: tuple[str, ...], field: str) -> str:
    if value not in allowed:
        raise ConfigurationError(f"{field}={value!r} is not implemented; expected one of {allowed}")
    return str(value)


def _flag(value: object, field: str) -> bool:
    if not isinstance(value, bool):
        raise ConfigurationError(f"{field} must be a boolean")
    return value


def _parse_anchor_policy(data: dict[str, Any], schema: int, *, grid_dt: int) -> AnchorPolicy | None:
    if schema == 1:
        if "anchor_policy" in data:
            raise ConfigurationError("anchor_policy requires action_branching schema_version 2")
        return None
    a = data["anchor_policy"]
    e = a["early"]
    late_offset = integer(int(a["late_offset_ns"]), "anchor_policy.late_offset_ns", minimum=grid_dt)
    if late_offset % grid_dt != 0:
        raise ConfigurationError("anchor_policy.late_offset_ns must align to dataset_grid_dt_ns")
    policy = AnchorPolicy(
        definition_id=identifier(str(e["definition_id"]), "anchor_policy.early.definition_id"),
        distance=_choice(e["distance"], ANCHOR_DISTANCE_RULES, "anchor_policy.early.distance"),
        threshold_m=positive(float(e["threshold_m"]), "anchor_policy.early.threshold_m"),
        require_approaching=_flag(e["require_approaching"], "anchor_policy.early.require_approaching"),
        approach_rule=_choice(
            e["approach_rule"], ANCHOR_APPROACH_RULES, "anchor_policy.early.approach_rule"
        ),
        one_event_per_human=_flag(e["one_event_per_human"], "anchor_policy.early.one_event_per_human"),
        merge_window_ns=integer(
            int(e["merge_window_ns"]), "anchor_policy.early.merge_window_ns", minimum=0
        ),
        trigger_grid=_choice(e["trigger_grid"], ANCHOR_TRIGGER_GRID, "anchor_policy.early.trigger_grid"),
        same_rule_all_cards=_flag(e["same_rule_all_cards"], "anchor_policy.early.same_rule_all_cards"),
        insufficient_history_policy=_choice(
            e["insufficient_history_policy"],
            ANCHOR_INSUFFICIENT_HISTORY_POLICIES,
            "anchor_policy.early.insufficient_history_policy",
        ),
        late_offset_ns=late_offset,
        require_full_history=_flag(a["require_full_history"], "anchor_policy.require_full_history"),
    )
    if not (policy.require_approaching and policy.one_event_per_human and policy.same_rule_all_cards):
        raise ConfigurationError(
            "anchor_policy: only require_approaching, one_event_per_human and "
            "same_rule_all_cards = true are implemented"
        )
    if not policy.require_full_history:
        raise ConfigurationError("anchor_policy.require_full_history=false is not implemented")
    stall = a.get("stall")
    if (stall is None) != (schema < 3):
        raise ConfigurationError("anchor_policy.stall is required from schema_version 3 only")
    if stall is not None:
        duration = integer(int(stall["duration_ns"]), "anchor_policy.stall.duration_ns", minimum=grid_dt)
        rearm = integer(int(stall["rearm_moving_ns"]), "anchor_policy.stall.rearm_moving_ns", minimum=grid_dt)
        if duration % grid_dt or rearm % grid_dt:
            raise ConfigurationError("anchor_policy.stall durations must align to dataset_grid_dt_ns")
        if stall["speed_estimate"] != "grid_displacement_over_previous_100ms":
            raise ConfigurationError("anchor_policy.stall.speed_estimate is not implemented")
        policy = replace(
            policy,
            stall=StallPolicy(
                definition_id=identifier(str(stall["definition_id"]), "anchor_policy.stall.definition_id"),
                speed_threshold_mps=positive(float(stall["speed_threshold_mps"]), "stall speed"),
                duration_ns=duration,
                rearm_moving_ns=rearm,
                speed_estimate=str(stall["speed_estimate"]),
                min_travel_m=(
                    finite(float(stall["min_travel_m"]), "anchor_policy.stall.min_travel_m")
                    if schema >= 4
                    else 0.0
                ),
            ),
        )
        if schema >= 4 and policy.stall.min_travel_m < 0:
            raise ConfigurationError("anchor_policy.stall.min_travel_m must be non-negative")
    return policy


def _parse_branch_set(
    data: dict[str, Any], schema: int, profiles: dict[str, tuple[dict[str, Any], ...]]
) -> BranchSetPolicy | None:
    if schema == 1:
        if "branch_set" in data:
            raise ConfigurationError("branch_set requires action_branching schema_version 2")
        return None
    b = data["branch_set"]
    alt = b["alternative"]
    fixed = tuple(str(x) for x in b["fixed_branches"])
    if fixed != BRANCH_SET_FIXED:
        raise ConfigurationError(f"branch_set.fixed_branches must be {BRANCH_SET_FIXED}")
    k = integer(int(b["k"]), "branch_set.k", minimum=1)
    if k != len(fixed) + 1:
        raise ConfigurationError("branch_set.k must equal the fixed branches plus one alternative")
    pool = tuple(str(x) for x in alt["scripted_pool"])
    if not pool or len(set(pool)) != len(pool):
        raise ConfigurationError("branch_set.alternative.scripted_pool must be non-empty and unique")
    for name in (*fixed[1:], *pool):
        if name not in profiles:
            raise ConfigurationError(f"branch_set names unknown scripted profile {name!r}")
    version = str(alt["selection_version"])
    if version != ALTERNATIVE_SELECTION_VERSION:
        raise ConfigurationError(
            f"branch_set.alternative.selection_version {version!r} != {ALTERNATIVE_SELECTION_VERSION!r}"
        )
    sampled = alt["mppi_sampled_candidate"]
    return BranchSetPolicy(
        k=k,
        fixed_branches=fixed,
        alternative_selection_version=version,
        scripted_pool=pool,
        mppi_sampled_rule=_choice(
            sampled["rule"], MPPI_SAMPLED_RULES, "branch_set.alternative.mppi_sampled_candidate.rule"
        ),
        mppi_sampled_fallback=_choice(
            sampled["fallback_when_none_feasible"],
            MPPI_SAMPLED_FALLBACKS,
            "branch_set.alternative.mppi_sampled_candidate.fallback_when_none_feasible",
        ),
        near_duplicate_robot_deviation_m=(
            positive(float(b["near_duplicate_robot_deviation_m"]), "branch_set.near_duplicate_robot_deviation_m")
            if schema >= 4
            else None
        ),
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
    candidate_source_kind: str = "scripted"
    # D12b-MIX alternative (4th) branch only: how it was chosen (hash, kind, 4a sample).
    alternative_selection: dict[str, Any] | None = None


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
        candidate_source_kind="mppi_closed_loop",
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
    waits = _intentional_wait_rows(seq)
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
        candidate_source_kind="mppi_selected",
    )


# D12b-MIX alternative (4th) branch selection. The anchor roles come from the decision of
# 2026-12-05; how anchors and interaction events are located is still open (D12B_ANCHORS_REPORT).
ALTERNATIVE_SELECTION_VERSION = "d12b_mix_alternative_v1"
ANCHOR_ROLES: tuple[str, ...] = ("early", "late")
AlternativeKind = Literal["4a", "4b"]


@dataclass(frozen=True, slots=True)
class AlternativeBranchSelection:
    """Deterministic choice of the 4th branch for one (episode, event, anchor role)."""

    selection_version: str
    logical_episode_id: str
    interaction_event_id: str
    anchor_role: str
    selection_hash_sha256: str
    alternative_kind: AlternativeKind
    # 4a: seed for sampling a non-selected MPPI candidate; 4b: None.
    candidate_sampling_seed: int | None
    # 4b: profile picked uniformly from ``scripted_pool``; 4a: None.
    scripted_profile: str | None
    scripted_pool: tuple[str, ...]


def select_alternative_branch(
    logical_episode_id: str,
    interaction_event_id: str,
    anchor_role: str,
    *,
    scripted_pool: Sequence[str],
) -> AlternativeBranchSelection:
    """Pick 4a (non-selected MPPI candidate) or 4b (scripted profile) 50/50 from a hash.

    The SHA-256 digest of the versioned key gives two independent 64-bit words: the first
    picks 4a/4b by parity and, for 4b, a pool index; the second seeds 4a sampling. The result
    depends only on the three IDs and the ordered pool, never on worker, batch or RNG state.
    """
    _validate_logical_id(logical_episode_id, "logical_episode_id")
    identifier(interaction_event_id, "interaction_event_id")
    if anchor_role not in ANCHOR_ROLES:
        raise ContractError(f"anchor_role must be one of {ANCHOR_ROLES}, got {anchor_role!r}")
    pool = tuple(scripted_pool)
    if not pool:
        raise ConfigurationError("scripted_pool must not be empty")
    for name in pool:
        identifier(name, "scripted_pool entry")
    if len(set(pool)) != len(pool):
        raise ConfigurationError(f"scripted_pool has duplicate profiles: {pool}")
    material = (
        f"narrow_nav/{ALTERNATIVE_SELECTION_VERSION}/"
        f"{logical_episode_id}/{interaction_event_id}/{anchor_role}"
    ).encode("ascii")
    digest = sha256(material).digest()
    word = int.from_bytes(digest[:8], "big")
    seed_word = int.from_bytes(digest[8:16], "big")
    kind: AlternativeKind = "4a" if word % 2 == 0 else "4b"
    return AlternativeBranchSelection(
        selection_version=ALTERNATIVE_SELECTION_VERSION,
        logical_episode_id=logical_episode_id,
        interaction_event_id=interaction_event_id,
        anchor_role=anchor_role,
        selection_hash_sha256=digest.hex(),
        alternative_kind=kind,
        candidate_sampling_seed=seed_word if kind == "4a" else None,
        scripted_profile=pool[(word // 2) % len(pool)] if kind == "4b" else None,
        scripted_pool=pool,
    )


@dataclass(frozen=True, slots=True)
class MPPISampledCandidateRequest:
    """4a branch spec. The candidate is drawn from the anchor MPPI plan, so it resolves inside
    the branch run at the anchor tick, from information available at the anchor only."""

    selection: AlternativeBranchSelection
    branch_name: str = "mppi_sampled_candidate"


BranchSpec = BranchCandidatePlan | MPPISampledCandidateRequest | Literal["mppi_selected_open_loop"]


def _selection_metadata(selection: AlternativeBranchSelection) -> dict[str, Any]:
    return {
        "selection_version": selection.selection_version,
        "logical_episode_id": selection.logical_episode_id,
        "interaction_event_id": selection.interaction_event_id,
        "anchor_role": selection.anchor_role,
        "selection_hash_sha256": selection.selection_hash_sha256,
        "alternative_kind": selection.alternative_kind,
        "candidate_sampling_seed": selection.candidate_sampling_seed,
        "scripted_profile": selection.scripted_profile,
        "scripted_pool": list(selection.scripted_pool),
    }


def select_mppi_sampled_candidate_index(
    feasibility_mask: np.ndarray,
    *,
    seed: int,
    include_structured_candidates: bool,
) -> dict[str, Any]:
    """Pick one random MPPI sample for 4a, uniformly, ignoring importance weights.

    The structured candidates and the warm-start nominal (the first
    ``STRUCTURED_AND_NOMINAL_SAMPLE_COUNT`` samples when structured candidates are on) are
    never eligible. Among the remaining random samples the pick is uniform over the feasible
    ones; if none is feasible it is uniform over all of them, so 4a is never skipped.
    """
    feas = np.asarray(feasibility_mask, dtype=bool)
    if feas.ndim != 1:
        raise ContractError("feasibility_mask must be one-dimensional")
    start = STRUCTURED_AND_NOMINAL_SAMPLE_COUNT if include_structured_candidates else 0
    if feas.size <= start:
        raise ContractError(
            f"MPPI batch of {feas.size} samples has no random sample after index {start}"
        )
    pool = np.arange(start, feas.size)
    feasible_pool = pool[feas[start:]]
    fallback = feasible_pool.size == 0
    eligible = pool if fallback else feasible_pool
    index = int(eligible[int(seed) % eligible.size])
    return {
        "candidate_index": index,
        "random_pool_start_index": start,
        "random_pool_size": int(pool.size),
        "feasible_random_count": int(feasible_pool.size),
        "eligible_count": int(eligible.size),
        "fallback_to_all_random_samples": bool(fallback),
        "candidate_feasible": bool(feas[index]),
        "rule": MPPI_SAMPLED_RULES[0],
        "fallback_rule": MPPI_SAMPLED_FALLBACKS[0],
    }


def _intentional_wait_rows(seq: np.ndarray) -> tuple[bool, ...]:
    return tuple(
        bool(hypot(float(row[0]), float(row[1])) < 0.05 and abs(float(row[2])) < 0.05)
        for row in seq
    )


def make_mppi_sampled_candidate_plan(
    anchor_plan: MPPIPlanResult,
    config: ActionBranchingConfig,
    selection: AlternativeBranchSelection,
    *,
    include_structured_candidates: bool,
    branch_name: str = "mppi_sampled_candidate",
) -> BranchCandidatePlan:
    """Freeze one uniformly drawn random MPPI sample of the anchor plan as the 4a candidate."""
    if selection.alternative_kind != "4a" or selection.candidate_sampling_seed is None:
        raise ContractError("mppi_sampled_candidate needs a 4a selection with a sampling seed")
    n_iv = config.future_intervals_10hz
    if config.allow_mppi_candidate_extension or (
        config.mppi_candidate_extension_policy != "none_exact_horizon_match"
    ):
        raise ConfigurationError(
            "action-sequence extension is forbidden; MPPI and World Model must share exact H=30"
        )
    if abs(anchor_plan.model_dt_s - config.dataset_grid_dt_ns / 1e9) > 1e-9:
        raise ContractError(
            f"anchor_plan.model_dt_s={anchor_plan.model_dt_s} != dataset grid dt"
        )
    samples = np.asarray(anchor_plan.sampled_controls, dtype=np.float64)
    if samples.ndim != 3 or samples.shape[1:] != (n_iv, 3):
        raise ContractError(
            f"anchor_plan.sampled_controls must have shape (B, {n_iv}, 3), got {samples.shape}"
        )
    if not anchor_plan.optimizer_executed:
        raise ContractError("anchor MPPI optimizer did not execute; no sampled candidate exists")
    pick = select_mppi_sampled_candidate_index(
        np.asarray(anchor_plan.action_feasibility_mask, dtype=bool),
        seed=selection.candidate_sampling_seed,
        include_structured_candidates=include_structured_candidates,
    )
    idx = pick["candidate_index"]
    seq = samples[idx].copy()
    digest = sha256(seq.tobytes()).hexdigest()[:12]
    meta = _selection_metadata(selection)
    meta.update(pick)
    # Importance weight of the chosen sample, recorded for analysis only; not used to choose.
    meta["candidate_mppi_weight"] = float(np.asarray(anchor_plan.candidate_weights)[idx])
    meta["mppi_num_samples"] = int(samples.shape[0])
    return BranchCandidatePlan(
        candidate_id=f"mppi_sampled:{anchor_plan.plan_id}:{idx}:{digest}",
        branch_name=branch_name,
        data_regime="interventional_counterfactual",
        candidate_source="anchor_mppi_sampled_control_sequence",
        proposed_10hz_controls=seq,
        intentional_wait_10hz=_intentional_wait_rows(seq),
        known_before_anchor=True,
        safety_shield_active=config.safety_shield_active_on_interventions,
        stress_test_safety_disabled=False,
        extension_policy=config.mppi_candidate_extension_policy,
        source_anchor_plan_id=anchor_plan.plan_id,
        candidate_source_kind="mppi_sampled",
        alternative_selection=meta,
    )


def make_alternative_branch_plan(
    selection: AlternativeBranchSelection,
    config: ActionBranchingConfig,
) -> BranchCandidatePlan | MPPISampledCandidateRequest:
    """Build the 4th branch: 4b is a scripted plan now; 4a resolves at the anchor tick."""
    if selection.alternative_kind == "4a":
        return MPPISampledCandidateRequest(selection=selection)
    if selection.scripted_profile is None:
        raise ContractError("4b selection carries no scripted_profile")
    plan = make_scripted_candidate_plan(selection.scripted_profile, config)
    return replace(plan, alternative_selection=_selection_metadata(selection))


def build_branch_set_specs(
    config: ActionBranchingConfig,
    *,
    logical_episode_id: str,
    interaction_event_id: str,
    anchor_role: str,
) -> tuple[list[BranchSpec], AlternativeBranchSelection]:
    """The K = 4 D12b-MIX branch set for one intervention anchor (profile v2)."""
    bs = config.branch_set
    if bs is None:
        raise ConfigurationError("build_branch_set_specs needs a schema-2 profile with branch_set")
    selection = select_alternative_branch(
        logical_episode_id, interaction_event_id, anchor_role, scripted_pool=bs.scripted_pool
    )
    specs: list[BranchSpec] = [
        make_natural_closed_loop_spec(branch_name=bs.fixed_branches[0]),
        *(make_scripted_candidate_plan(name, config) for name in bs.fixed_branches[1:]),
        make_alternative_branch_plan(selection, config),
    ]
    if len(specs) != bs.k:
        raise ContractError(f"branch set has {len(specs)} branches, expected k={bs.k}")
    return specs, selection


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


def _validate_logical_id(value: str, label: str) -> None:
    if not (len(value) == 64 and all(ch in "0123456789abcdef" for ch in value)):
        identifier(value, label)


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
    route = (
        {"route_leg_index": dict(sorted(coop._leg_index.items()))}
        if any(actor.get("route_legs") for actor in getattr(coop, "_actors", {}).values())
        else {}
    )
    return {
        **route,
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


# The closed-loop reader queries the synchronizer at the current time only (largest sample age
# 250 ms), so 1 s of retained samples gives identical queries while keeping memory flat
# (D435i VGA RGB-D at 30 fps would otherwise grow by ~0.1 GB per simulated second).
CLOSED_LOOP_SYNC_RETENTION_NS = 1_000_000_000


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


@dataclass(frozen=True, slots=True)
class AnchorContext:
    """Where one intervention anchor comes from (D12b-MIX); recorded on every branch."""

    logical_episode_id: str
    interaction_event_id: str
    anchor_role: str
    anchor_time_ns: int
    early_anchor_time_ns: int
    member_entity_ids: tuple[str, ...]
    anchor_policy_id: str

    def __post_init__(self) -> None:
        _validate_logical_id(self.logical_episode_id, "logical_episode_id")
        identifier(self.interaction_event_id, "interaction_event_id")
        if self.anchor_role not in ANCHOR_ROLES:
            raise ContractError(f"anchor_role must be one of {ANCHOR_ROLES}")
        if self.anchor_role == "early" and self.anchor_time_ns != self.early_anchor_time_ns:
            raise ContractError("an early anchor must equal early_anchor_time_ns")
        if self.anchor_role == "late" and self.anchor_time_ns <= self.early_anchor_time_ns:
            raise ContractError("a late anchor must come after its early anchor")

    def to_dict(self) -> dict[str, Any]:
        return {
            "logical_episode_id": self.logical_episode_id,
            "interaction_event_id": self.interaction_event_id,
            "anchor_role": self.anchor_role,
            "anchor_time_ns": self.anchor_time_ns,
            "early_anchor_time_ns": self.early_anchor_time_ns,
            "member_entity_ids": list(self.member_entity_ids),
            "anchor_policy_id": self.anchor_policy_id,
        }


@dataclass(frozen=True, slots=True)
class NaturalReferenceTrajectory:
    """Ground-truth positions of the natural closed-loop run, at every native control tick.

    Offline only: it locates anchors for dataset construction and never reaches a policy input.
    """

    time_ns: np.ndarray  # (T,) int64, tick 0 = reset
    robot_xy: np.ndarray  # (T, 2) world, robot base centre
    human_ids: tuple[str, ...]
    human_xy: np.ndarray  # (T, N, 2) world, human centre; NaN when absent
    terminal_time_ns: int  # end time of the last executed tick
    end_reason: str
    status: str
    # (T - 1,) filtered command vy issued at each tick (outcome label mppi_hard, 2026-12-07 PM);
    # None for trajectories built without the command log.
    cmd_vy: np.ndarray | None = None


@dataclass(frozen=True, slots=True)
class InteractionEvent:
    interaction_event_id: str
    member_entity_ids: tuple[str, ...]
    member_onsets: tuple[dict[str, Any], ...]
    early_anchor_time_ns: int
    late_anchor_time_ns: int | None
    late_dropped_reason: str | None

    def anchor_contexts(self, logical_episode_id: str, policy: AnchorPolicy) -> list[AnchorContext]:
        out = [
            AnchorContext(
                logical_episode_id,
                self.interaction_event_id,
                "early",
                self.early_anchor_time_ns,
                self.early_anchor_time_ns,
                self.member_entity_ids,
                policy.definition_id,
            )
        ]
        if self.late_anchor_time_ns is not None:
            out.append(
                AnchorContext(
                    logical_episode_id,
                    self.interaction_event_id,
                    "late",
                    self.late_anchor_time_ns,
                    self.early_anchor_time_ns,
                    self.member_entity_ids,
                    policy.definition_id,
                )
            )
        return out

    def to_dict(self) -> dict[str, Any]:
        return {
            "interaction_event_id": self.interaction_event_id,
            "member_entity_ids": list(self.member_entity_ids),
            "member_onsets": [dict(m) for m in self.member_onsets],
            "early_anchor_time_ns": self.early_anchor_time_ns,
            "late_anchor_time_ns": self.late_anchor_time_ns,
            "late_dropped_reason": self.late_dropped_reason,
        }


TRIGGER_THRESHOLD_CROSSING = "threshold_crossing"
TRIGGER_STALL_ONSET = "stall_onset"
STALL_ENTITY_ID = "robot"
DROP_STALL_INSUFFICIENT_HISTORY = "stall_insufficient_history"
TRIGGER_ALREADY_WITHIN_AT_MIN_HISTORY = "already_within_at_min_history"
DROP_INSUFFICIENT_HISTORY_AT_CROSSING = "insufficient_history_at_crossing"
DROP_ANCHOR_AT_OR_AFTER_TERMINAL = "anchor_at_or_after_natural_terminal"
DROP_LATE_AT_OR_AFTER_TERMINAL = "late_anchor_at_or_after_natural_terminal"


def _grid_distance_series(
    reference: NaturalReferenceTrajectory, human_index: int, grid_dt_ns: int
) -> dict[int, float]:
    """Robot-human centre distance at every 10 Hz grid time present in the reference."""
    t = np.asarray(reference.time_ns, dtype=np.int64)
    on_grid = np.flatnonzero(t % grid_dt_ns == 0)
    r = np.asarray(reference.robot_xy, dtype=np.float64)[on_grid]
    h = np.asarray(reference.human_xy, dtype=np.float64)[on_grid, human_index]
    d = np.hypot(h[:, 0] - r[:, 0], h[:, 1] - r[:, 1])
    return {int(ti): float(di) for ti, di in zip(t[on_grid], d, strict=True)}


def _triggered(dist: dict[int, float], t_ns: int, grid_dt_ns: int, threshold_m: float) -> bool:
    """``d(t) <= threshold`` while approaching: ``d(t) < d(t - 100 ms)`` on the 10 Hz grid."""
    d_now = dist.get(t_ns)
    d_prev = dist.get(t_ns - grid_dt_ns)
    if d_now is None or d_prev is None or not (np.isfinite(d_now) and np.isfinite(d_prev)):
        return False
    return d_now <= threshold_m and d_now < d_prev


def detect_stall_anchors(
    reference: NaturalReferenceTrajectory,
    stall: StallPolicy,
    *,
    grid_dt_ns: int,
    min_prefix_history_ns: int,
    goal_xy: tuple[float, float] | None,
    goal_tolerance_m: float | None,
) -> list[dict[str, Any]]:
    """D-ENV E6 stall anchors on the 10 Hz grid (see ``StallPolicy``).

    A stall complete before ``min_prefix_history_ns`` is anchored at that time when it still
    holds there (``stall_onset_at_min_history``, as the approach rule does); otherwise it is
    dropped with ``stall_insufficient_history``. From schema 4, grid samples count only once
    the robot has travelled ``min_travel_m`` (path length on the grid) since reset."""
    t = np.asarray(reference.time_ns, dtype=np.int64)
    r = np.asarray(reference.robot_xy, dtype=np.float64)
    index = {int(ti): k for k, ti in enumerate(t) if ti % grid_dt_ns == 0}
    need = stall.duration_ns // grid_dt_ns
    rearm = stall.rearm_moving_ns // grid_dt_ns
    out: list[dict[str, Any]] = []
    slow_run, moving_run, armed, pending = 0, 0, True, None
    travelled = 0.0
    for g in sorted(index):
        prev = index.get(g - grid_dt_ns)
        if prev is None:
            continue
        here = index[g]
        step = float(np.hypot(*(r[here] - r[prev])))
        travelled += step
        speed = step / (grid_dt_ns / 1e9)
        if travelled < stall.min_travel_m:
            # Schema 4: nothing counts before the robot has travelled min_travel_m.
            continue
        at_goal = (
            goal_xy is not None
            and goal_tolerance_m is not None
            and float(np.hypot(r[here][0] - goal_xy[0], r[here][1] - goal_xy[1])) <= goal_tolerance_m
        )
        if speed < stall.speed_threshold_mps and not at_goal:
            slow_run += 1
            moving_run = 0
        else:
            if pending is not None:
                out.append({**pending, "status": "dropped", "reason": DROP_STALL_INSUFFICIENT_HISTORY})
                pending = None
            slow_run = 0
            if speed >= stall.speed_threshold_mps:
                moving_run += 1
                if moving_run >= rearm:
                    armed = True
            continue
        if pending is not None and g >= min_prefix_history_ns:
            out.append({**pending, "stall_time_ns": g, "trigger_rule": "stall_onset_at_min_history"})
            pending = None
        elif armed and slow_run >= need:
            row = {"entity_id": STALL_ENTITY_ID, "stall_time_ns": g,
                   "stall_started_ns": g - need * grid_dt_ns, "trigger_rule": TRIGGER_STALL_ONSET}
            armed = False
            if g >= min_prefix_history_ns:
                out.append(row)
            else:
                pending = row
    if pending is not None:
        out.append({**pending, "status": "dropped", "reason": DROP_STALL_INSUFFICIENT_HISTORY})
    return out


def detect_interaction_events(
    reference: NaturalReferenceTrajectory,
    policy: AnchorPolicy,
    *,
    min_prefix_history_ns: int,
    grid_dt_ns: int,
    goal_xy: tuple[float, float] | None = None,
    goal_tolerance_m: float | None = None,
) -> dict[str, Any]:
    """Locate interaction events and their early/late anchors on the natural trajectory.

    Rule (D12b-MIX, one rule for every card), evaluated on the 10 Hz grid only:

    * trigger at grid time ``t`` when the robot-human centre distance ``d(t) <= threshold_m``
      and the pair is approaching, ``d(t) < d(t - 100 ms)``. The first such ``t`` is the
      crossing of that human; the early anchor is ``t`` (``trigger_rule = threshold_crossing``).
    * if the crossing comes before ``min_prefix_history_ns`` (2.0 s), the trigger is checked
      once at ``t = 2.0 s``: when it holds, the early anchor is 2.0 s
      (``trigger_rule = already_within_at_min_history``); otherwise that human yields no event
      (reason ``insufficient_history_at_crossing``).
    * each human yields at most one event (its first crossing). Humans whose early anchors
      fall less than ``merge_window_ns`` after an event's first anchor join that event; the
      comparison is always against the event's first anchor, never chained.
    * an early anchor must come before the natural terminal; the late anchor is
      ``early + late_offset_ns`` and is dropped, with a reason, when it does not.
    """
    t = np.asarray(reference.time_ns, dtype=np.int64)
    r = np.asarray(reference.robot_xy, dtype=np.float64)
    h = np.asarray(reference.human_xy, dtype=np.float64)
    if t.ndim != 1 or r.shape != (t.size, 2) or h.shape != (t.size, len(reference.human_ids), 2):
        raise ContractError("reference trajectory arrays have inconsistent shapes")
    if t.size < 2 or np.any(np.diff(t) <= 0):
        raise ContractError("reference time_ns must be strictly increasing with >= 2 ticks")
    if min_prefix_history_ns % grid_dt_ns != 0:
        raise ContractError("min_prefix_history_ns must align to the 10 Hz grid")
    terminal = int(reference.terminal_time_ns)
    grid_times = sorted(int(x) for x in t[t % grid_dt_ns == 0])

    per_human: list[dict[str, Any]] = []
    candidates: list[dict[str, Any]] = []
    for j, eid in enumerate(reference.human_ids):
        dist = _grid_distance_series(reference, j, grid_dt_ns)
        crossing = next(
            (g for g in grid_times if _triggered(dist, g, grid_dt_ns, policy.threshold_m)), None
        )
        row: dict[str, Any] = {"entity_id": eid}
        if crossing is None:
            row["status"] = "no_trigger"
            per_human.append(row)
            continue
        row["crossing_time_ns"] = crossing
        row["crossing_distance_m"] = dist[crossing]
        row["crossing_previous_distance_m"] = dist[crossing - grid_dt_ns]
        if crossing >= min_prefix_history_ns:
            anchor, rule = crossing, TRIGGER_THRESHOLD_CROSSING
        elif _triggered(dist, min_prefix_history_ns, grid_dt_ns, policy.threshold_m):
            anchor, rule = min_prefix_history_ns, TRIGGER_ALREADY_WITHIN_AT_MIN_HISTORY
            row["check_distance_m"] = dist[min_prefix_history_ns]
            row["check_previous_distance_m"] = dist[min_prefix_history_ns - grid_dt_ns]
        else:
            row.update(status="dropped", reason=DROP_INSUFFICIENT_HISTORY_AT_CROSSING)
            if min_prefix_history_ns in dist:
                row["check_distance_m"] = dist[min_prefix_history_ns]
            per_human.append(row)
            continue
        row["early_anchor_time_ns"] = anchor
        row["trigger_rule"] = rule
        if anchor >= terminal:
            row.update(status="dropped", reason=DROP_ANCHOR_AT_OR_AFTER_TERMINAL)
        else:
            row["status"] = "candidate"
            candidates.append(row)
        per_human.append(row)

    stalls: list[dict[str, Any]] = []
    if policy.stall is not None:
        # D-ENV E6: stall anchors join the same candidate list, so they merge with approach
        # anchors less than merge_window_ns apart (earlier anchor kept, no chaining).
        for stall in detect_stall_anchors(
            reference, policy.stall, grid_dt_ns=grid_dt_ns,
            min_prefix_history_ns=min_prefix_history_ns, goal_xy=goal_xy,
            goal_tolerance_m=goal_tolerance_m,
        ):
            anchor = stall["stall_time_ns"]
            row = {**stall, "early_anchor_time_ns": anchor,
                   "crossing_time_ns": stall["stall_started_ns"], "crossing_distance_m": None}
            if row.get("status") == "dropped":
                pass
            elif anchor >= terminal:
                row.update(status="dropped", reason=DROP_ANCHOR_AT_OR_AFTER_TERMINAL)
            else:
                row["status"] = "candidate"
                candidates.append(row)
            stalls.append(row)

    candidates.sort(key=lambda c: (c["early_anchor_time_ns"], c["entity_id"]))
    groups: list[list[dict[str, Any]]] = []
    for c in candidates:
        first = groups[-1][0]["early_anchor_time_ns"] if groups else None
        if first is not None and c["early_anchor_time_ns"] - first < policy.merge_window_ns:
            groups[-1].append(c)
        else:
            groups.append([c])

    events: list[InteractionEvent] = []
    for k, group in enumerate(groups):
        early = int(group[0]["early_anchor_time_ns"])
        late: int | None = early + policy.late_offset_ns
        reason = None
        if all(c["entity_id"] == STALL_ENTITY_ID for c in group):
            # A pure stall event has one anchor; the late offset belongs to approach events.
            late, reason = None, "stall_event_single_anchor"
        elif late >= terminal:
            late, reason = None, DROP_LATE_AT_OR_AFTER_TERMINAL
        event_id = f"event_{k:03d}"
        for c in group:
            c["status"] = "event_member"
            c["interaction_event_id"] = event_id
        events.append(
            InteractionEvent(
                interaction_event_id=event_id,
                member_entity_ids=tuple(
                    c["entity_id"] for c in group if c["entity_id"] != STALL_ENTITY_ID
                ),
                member_onsets=tuple(
                    {
                        "entity_id": c["entity_id"],
                        "crossing_time_ns": c["crossing_time_ns"],
                        "crossing_distance_m": c["crossing_distance_m"],
                        "trigger_rule": c["trigger_rule"],
                        "own_early_anchor_time_ns": c["early_anchor_time_ns"],
                    }
                    for c in group
                ),
                early_anchor_time_ns=early,
                late_anchor_time_ns=late,
                late_dropped_reason=reason,
            )
        )
    return {
        "anchor_policy_id": policy.definition_id,
        "terminal_time_ns": terminal,
        "end_reason": reference.end_reason,
        "events": events,
        "per_human": per_human,
        **({"stall_anchors": stalls} if policy.stall is not None else {}),
    }


@dataclass(slots=True)
class _ClosedLoopRuntime:
    world: Any
    bundle: SensorCalibrationBundle
    sync: CausalSensorSynchronizer
    reader: PolicyObservationReader
    controller: MPPIBaselineController
    drive: Any
    backend: Any
    engine: MuJoCoEngine


def _build_closed_loop_runtime(
    sim_cfg: Any,
    *,
    ep_id: str,
    mppi_cfg: MPPIBaselineConfig,
    mppi_seed: int,
    human_backend_id: str,
    include_depth: bool,
    appearance_seed: int | None = None,
    capture_truth: bool = False,
) -> _ClosedLoopRuntime:
    """Construct the world, sensors, tracker, reader, MPPI and engine of one closed-loop run.

    Shared by every branch run and by the natural reference run, so the prefix replayed in a
    branch is built exactly like the natural trajectory its anchors were detected on.
    """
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
    sync = CausalSensorSynchronizer(
        _default_sync_specs(include_depth=include_depth),
        retention_ns=CLOSED_LOOP_SYNC_RETENTION_NS,
    )
    tracker = SensorHumanTracker(
        bundle,
        TrackerConfig(
            enabled=True,
            use_depth_fusion=include_depth,
            min_confirm_hits=2,
        ),
    )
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
    backend = create_human_backend(human_backend_id)
    engine = MuJoCoEngine(
        human_backend=backend, capture_truth=capture_truth, appearance_seed=appearance_seed
    )
    return _ClosedLoopRuntime(world, bundle, sync, reader, controller, drive, backend, engine)


def run_natural_reference_episode(
    sim_cfg: Any,
    *,
    episode_seed: int,
    mppi_seed: int,
    human_backend_id: str,
    mppi_cfg: MPPIBaselineConfig,
    include_depth: bool = True,
    episode_label: str = "natural_reference",
    max_ticks: int = 1_000_000,
    appearance_seed: int | None = None,
) -> NaturalReferenceTrajectory:
    """Run the natural closed-loop MPPI episode from reset to its terminal or truncation.

    Uses the same runtime and the same per-tick calls as the prefix of every branch run, so a
    branch family replaying this episode to an anchor reproduces it bit for bit.
    """
    identifier(episode_label, "episode_label")
    if mppi_cfg.planning_deadline_mode != DETERMINISTIC_PLANNING_DEADLINE_MODE:
        raise ConfigurationError(
            f"natural reference runs require {DETERMINISTIC_PLANNING_DEADLINE_MODE!r} (D20)"
        )
    sim_cfg = deepcopy(sim_cfg)
    rt = _build_closed_loop_runtime(
        sim_cfg,
        ep_id=episode_label,
        mppi_cfg=mppi_cfg,
        mppi_seed=mppi_seed,
        human_backend_id=human_backend_id,
        include_depth=include_depth,
        appearance_seed=appearance_seed,
    )
    human_ids = tuple(hm.entity_id for hm in rt.world.scene.humans)
    times: list[int] = []
    robot: list[tuple[float, float]] = []
    humans: list[list[tuple[float, float]]] = []

    def record(truth: Any) -> None:
        times.append(int(truth.stamp.timestamp.time_ns))
        robot.append((truth.robot.pose.x, truth.robot.pose.y))
        by_id = {hm.entity_id: (hm.pose.x, hm.pose.y) for hm in truth.humans}
        humans.append([by_id.get(eid, (np.nan, np.nan)) for eid in human_ids])

    past_actions: list[ActionSubtick] = []
    cmd_vy: list[float] = []
    try:
        rt.engine.load(sim_cfg)
        obs = rt.engine.reset(seed=episode_seed)
        rt.sync.ingest_observation(obs)
        _extract_exogenous_human_schedule(rt.backend)
        truth = rt.engine.get_ground_truth()
        rt.engine.get_clearance()
        record(truth)
        for tick in range(max_ticks):
            t_ns = obs.stamp.timestamp.time_ns
            view = rt.reader.build_view(t_ns, tick=tick, past_actions=past_actions)
            assert_policy_view_clean(view)
            plan = rt.controller.plan(view)
            cmd_vy.append(float(plan.cmd_filtered.linear_y))
            res = rt.engine.step(
                RobotAction(
                    entity_id=truth.robot.entity_id,
                    velocity=plan.cmd_filtered,
                    timestamp=truth.stamp.timestamp,
                )
            )
            end_ns = res.observation.stamp.timestamp.time_ns
            r_lim = res.limited.robot.velocity
            past_actions.append(
                ActionSubtick(t_ns, end_ns, r_lim.linear_x, r_lim.linear_y, r_lim.angular_z)
            )
            rt.sync.ingest_samples(res.sensor_samples)
            obs = res.observation
            truth = res.ground_truth
            record(truth)
            if res.terminated or res.truncated:
                break
        else:
            raise ContractError(f"natural reference run exceeded max_ticks={max_ticks}")
        meta = rt.engine.get_metadata()
    finally:
        rt.engine.close()
    return NaturalReferenceTrajectory(
        time_ns=np.asarray(times, dtype=np.int64),
        robot_xy=np.asarray(robot, dtype=np.float64),
        human_ids=human_ids,
        human_xy=np.asarray(humans, dtype=np.float64).reshape(len(times), len(human_ids), 2),
        terminal_time_ns=times[-1],
        end_reason=str(meta.end_reason),
        status=str(meta.status),
        cmd_vy=np.asarray(cmd_vy, dtype=np.float64),
    )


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
    candidate_spec: BranchSpec,
    n_max: int = 6,
    trace_output_dir: Path | None = None,
    trace_profile: MPPITraceStorageProfile | None = None,
    anchor_context: AnchorContext | None = None,
    appearance_seed: int | None = None,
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

    branch_label = (
        "mppi_selected_open_loop"
        if isinstance(candidate_spec, str)
        else candidate_spec.branch_name
    )
    episode_prefix = branch_family_id if branch_family_id[0].isalpha() else f"family_{branch_family_id}"
    if anchor_context is not None:
        if anchor_context.anchor_time_ns != anchor_time_ns:
            raise ContractError(
                f"anchor_context.anchor_time_ns={anchor_context.anchor_time_ns} "
                f"!= anchor_time_ns={anchor_time_ns}"
            )
        ep_id = f"{episode_prefix}__{anchor_context.anchor_role}__{branch_label}"
    else:
        ep_id = f"{episode_prefix}__{branch_label}"
    rt = _build_closed_loop_runtime(
        sim_cfg,
        ep_id=ep_id,
        mppi_cfg=mppi_cfg,
        mppi_seed=mppi_seed,
        human_backend_id=human_backend_id,
        include_depth=include_depth,
        appearance_seed=appearance_seed,
    )
    world, bundle, sync, reader = rt.world, rt.bundle, rt.sync, rt.reader
    controller, drive, backend, engine = rt.controller, rt.drive, rt.backend, rt.engine
    dt_ns = branch_cfg.native_control_dt_ns
    # D11-STORAGE: the anchor plan is kept in full in every trace profile, so the 4a draw
    # can be rechecked from the natural episode's trace (verify_mppi_sampled_provenance).
    trace_recorder = (
        MPPITraceRecorder(
            episode_id=ep_id,
            mppi_config=mppi_cfg,
            storage_profile=trace_profile,
            mppi_seed=mppi_seed,
            full_retention_ticks=(anchor_time_ns // dt_ns,),
        )
        if trace_output_dir is not None
        else None
    )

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
        candidate_spec if isinstance(candidate_spec, BranchCandidatePlan) else None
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
                    elif isinstance(candidate_spec, MPPISampledCandidateRequest):
                        resolved_candidate = make_mppi_sampled_candidate_plan(
                            anchor_mppi_plan,
                            branch_cfg,
                            candidate_spec.selection,
                            include_structured_candidates=mppi_cfg.include_structured_candidates,
                            branch_name=candidate_spec.branch_name,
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
    # Raw match errors (D12A-08): NaN outside the valid horizon and on branches without proposal.
    applied_vs_proposed_l2_10hz = np.full(n_iv, np.nan, dtype=np.float64)
    applied_vs_proposed_abs_err_10hz = np.full((n_iv, 3), np.nan, dtype=np.float64)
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
            err = applied_limited_10hz[k] - prop
            l2_err = float(np.linalg.norm(err))
            applied_vs_proposed_l2_10hz[k] = l2_err
            applied_vs_proposed_abs_err_10hz[k] = np.abs(err)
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
        "candidate_source_kind": resolved_candidate.candidate_source_kind,
        "alternative_kind": (
            resolved_candidate.alternative_selection["alternative_kind"]
            if resolved_candidate.alternative_selection is not None
            else None
        ),
        "alternative_selection": deepcopy(resolved_candidate.alternative_selection),
        "anchor_role": anchor_context.anchor_role if anchor_context is not None else None,
        "interaction_event_id": (
            anchor_context.interaction_event_id if anchor_context is not None else None
        ),
        "early_anchor_time_ns": (
            anchor_context.early_anchor_time_ns if anchor_context is not None else None
        ),
        "anchor_context": anchor_context.to_dict() if anchor_context is not None else None,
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
        "primary_objective": branch_cfg.primary_objective,
        "applied_sequence_role": branch_cfg.applied_sequence_role,
        "applied_match_tolerance_l2": branch_cfg.applied_match_tolerance_l2,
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
            "applied_vs_proposed_l2_10hz": applied_vs_proposed_l2_10hz,
            "applied_vs_proposed_abs_err_10hz": applied_vs_proposed_abs_err_10hz,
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
    branch_specs: Sequence[BranchSpec],
    p5_protocol: P5ProtocolConfig | None = None,
    shortest_feasible_path_m: float | None = None,
    scene_feasibility_status: SceneFeasibilityStatus = "UNSPECIFIED",
    include_depth: bool = True,
    n_max: int = 6,
    trace_root_dir: Path | None = None,
    trace_profile: MPPITraceStorageProfile | None = None,
    anchor_context: AnchorContext | None = None,
    appearance_seed: int | None = None,
) -> dict[str, Any]:
    """Execute a verified common-prefix branch family from full deterministic reset replay.

    With ``anchor_context`` (D12b-MIX), the early and late anchors of one interaction event
    share ``branch_family_id`` and ``split_group_id``; episode IDs carry the anchor role.
    """
    _validate_logical_id(branch_family_id, "branch_family_id")
    # p1-v1 plans use train/validation/test; D18 (p1-v2) plans use train/val_id/test_id/test_ood.
    if split not in ("train", "validation", "test", "val_id", "test_id", "test_ood"):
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
            (
                trace_root_dir
                / (
                    f"{branch_family_id}_{anchor_context.anchor_role}_{bname}"
                    if anchor_context is not None
                    else f"{branch_family_id}_{bname}"
                )
            )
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
            anchor_context=anchor_context,
            appearance_seed=appearance_seed,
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

    near_duplicate = None
    if branch_cfg.branch_set is not None and branch_cfg.branch_set.near_duplicate_robot_deviation_m is not None:
        near_duplicate = natural_stop_near_duplicate(
            branches, branch_cfg.branch_set.near_duplicate_robot_deviation_m
        )
        for b in branches:
            b["branch_near_duplicate"] = near_duplicate["flag"] if b["branch_name"] in NEAR_DUPLICATE_PAIR else False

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
        "anchor_context": anchor_context.to_dict() if anchor_context is not None else None,
        "human_backend_id": human_backend_id,
        "prefix_parity_verified": True,
        "exogenous_human_events_matched": True,
        "prefix_overall_sha256": ref_fp["overall_sha256"],
        "exogenous_human_schedule": ref_exo,
        "branch_count": len(branches),
        "interventional_branch_count": interventional_count,
        **({"branch_near_duplicate": near_duplicate} if near_duplicate is not None else {}),
        "branches": branches,
    }


NEAR_DUPLICATE_PAIR = ("natural_closed_loop_mppi", "scripted_stop")


def natural_stop_near_duplicate(branches: list[dict[str, Any]], threshold_m: float) -> dict[str, Any]:
    """B6: the natural and scripted_stop branches are near-duplicates when their robot
    positions over the 3 s horizon (10 Hz future grid, both valid) differ by less than
    ``threshold_m`` at every step. All K branches are kept; the pair is only flagged."""
    by_name = {b["branch_name"]: b for b in branches}
    if not all(name in by_name for name in NEAR_DUPLICATE_PAIR):
        return {"flag": False, "max_deviation_m": None, "threshold_m": threshold_m, "reason": "pair_missing"}
    a, b = (
        np.asarray(by_name[name]["future_10hz"]["future_robot_pose_10hz"], dtype=np.float64)[:, :2]
        for name in NEAR_DUPLICATE_PAIR
    )
    valid = np.isfinite(a).all(axis=1) & np.isfinite(b).all(axis=1)
    if not valid.any():
        return {"flag": False, "max_deviation_m": None, "threshold_m": threshold_m, "reason": "no_common_future"}
    deviation = float(np.max(np.hypot(*(a[valid] - b[valid]).T)))
    return {"flag": deviation < threshold_m, "max_deviation_m": deviation, "threshold_m": threshold_m}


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

    if (
        "applied_vs_proposed_l2_10hz" not in f10
        or "applied_vs_proposed_abs_err_10hz" not in f10
        or "primary_objective" not in branch_record
    ):
        raise ContractError("branch record lacks D12a schema v2 fields; re-run the branch")
    l2_raw = np.asarray(f10["applied_vs_proposed_l2_10hz"], dtype=np.float64)
    abs_err_raw = np.asarray(f10["applied_vs_proposed_abs_err_10hz"], dtype=np.float64)
    if np.any(np.isfinite(l2_raw[~valid_mask])) or np.any(
        np.isfinite(abs_err_raw[~valid_mask])
    ):
        raise ContractError("applied-vs-proposed errors must be NaN outside the valid horizon")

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
        # D12b-MIX (schema v3); None when built from a v2 branch record.
        "candidate_source_kind": branch_record.get("candidate_source_kind"),
        "alternative_kind": branch_record.get("alternative_kind"),
        "alternative_selection": deepcopy(branch_record.get("alternative_selection")),
        "anchor_role": branch_record.get("anchor_role"),
        "interaction_event_id": branch_record.get("interaction_event_id"),
        "early_anchor_time_ns": branch_record.get("early_anchor_time_ns"),
        "data_regime": branch_record["data_regime"],
        "supports_counterfactual_causality_claim": bool(
            branch_record["supports_counterfactual_causality_claim"]
        ),
        "anchor_time_ns": branch_record["anchor_time_ns"],
        "future_timestamps_ns": list(f10["timestamps_ns"]),
        "known_before_anchor": bool(branch_record["known_before_anchor"]),
        "primary_objective": branch_record["primary_objective"],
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
                "role": branch_record["applied_sequence_role"],
                "applied_match_tolerance_l2": float(branch_record["applied_match_tolerance_l2"]),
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
        # Raw D12A-08 errors so any match rule can be recomputed after collection.
        "applied_vs_proposed_l2_10hz": l2_raw,
        "applied_vs_proposed_abs_err_10hz": abs_err_raw,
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
