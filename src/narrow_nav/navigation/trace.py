"""TASK 09.08 P2.3 MPPI planning trace recorder, atomic publisher, reader & verifier.

Records all 21 P2.3 MPPI planning trace fields cleanly separated into:
1. Decision-time plan channel (``mppi_plans.jsonl`` + ``mppi_tensors.npz``), recorded
   BEFORE execution and strictly free of ground-truth or future data.
2. Post-execution command-join channel (``mppi_execution_join.jsonl``), linking
   ``plan_id`` to runtime ``requested``, ``limited``, and ``executed`` stages.
3. Immutable manifest (``manifest.json``) with SHA-256 checksums, retention policy,
   and explicit ``unavailable_fields`` declarations (never silently dropping P2.3 fields).

Strictly engine-independent: never imports MuJoCo or ``GroundTruthState``.
"""

from __future__ import annotations

import json
import os
import shutil
from collections.abc import Iterable
from dataclasses import dataclass
from hashlib import sha256
from math import hypot
from pathlib import Path
from tempfile import mkdtemp
from typing import Any, Literal

import numpy as np
from omegaconf import OmegaConf

from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.core.protocols import SimulationStepResult
from narrow_nav.core.validation import identifier, integer, require_type
from narrow_nav.perception.policy_view import assert_policy_view_clean

from .config import CRITIC_NAMES, MPPIBaselineConfig
from .mppi import MPPIPlanResult

# 2 (D11-STORAGE addendum 2026-12-06): candidate costs are stored in float64 in every profile
# (full, compact, anchor); other tensors keep the profile dtype. 1 = float32 costs (legacy).
TRACE_SCHEMA_VERSION = 2
SUPPORTED_TRACE_SCHEMA_VERSIONS = (1, 2)
COST_DTYPE = np.float64
LEGACY_FLOAT32_COSTS = "legacy_float32_costs"
RETENTION_MODES = ("all", "top_k_by_cost", "top_k_by_cost_plus_random")
RANDOM_RETENTION_POLICY = "uniform_without_replacement_outside_top_k_seeded_by_plan_id_v1"
# Per-candidate arrays kept in full, at native dtype, for every declared anchor tick.
ANCHOR_FULL_KEYS = (
    "anchor_optimized_controls",
    "anchor_sampled_controls",
    "anchor_sampled_trajectories",
    "anchor_candidate_costs",
    "anchor_cost_components",
    "anchor_candidate_weights",
    "anchor_action_feasibility_mask",
)
TRACE_FORMAT_ID = "narrow_nav_mppi_trace_v1"

P23_ALL_21_FIELDS: tuple[str, ...] = (
    "mppi.plan_id",
    "mppi.planning_timestamp_ns",
    "mppi.action_apply_timestamp_ns",
    "mppi.control_dt",
    "mppi.model_dt",
    "mppi.optimized_controls",
    "mppi.predicted_states",
    "mppi.sampled_controls",
    "mppi.sampled_trajectories",
    "mppi.candidate_costs",
    "mppi.cost_components",
    "mppi.candidate_weights",
    "mppi.optimized_cost",
    "mppi.safety_override",
    "mppi.safety_override_reason",
    "mppi.local_reference_path",
    "mppi.local_costmap",
    "mppi.local_goal",
    "mppi.planning_time_ms",
    "mppi.action_valid_mask",
    "mppi.planning_status",
)


@dataclass(frozen=True, slots=True)
class MPPITraceStorageProfile:
    """Explicit retention policy for MPPI trace recording (never silently omits P2.3)."""

    profile_name: str
    researcher_approved_for_production: bool = False
    tensor_dtype: Literal["float32", "float64"] = "float32"
    compress_npz: bool = True
    retain_sampled_controls: bool = True
    retain_sampled_trajectories: bool = True
    retain_candidate_costs: bool = True
    retain_cost_components: bool = True
    retain_candidate_weights: bool = True
    retain_local_costmap: bool = True
    retain_iteration_traces: bool = True
    candidate_retention_mode: Literal["all", "top_k_by_cost", "top_k_by_cost_plus_random"] = "all"
    candidate_retention_k: int | None = None
    # Extra uniformly drawn candidates beyond the top-K (``top_k_by_cost_plus_random``), kept
    # with their original batch index so that poor candidates stay available (D11-STORAGE).
    candidate_retention_random_m: int | None = None
    sampling_policy_version: str = "full_all_candidates_v1"
    expected_horizon_steps: int | None = 30
    expected_model_dt_s: float | None = 0.10
    forbid_action_sequence_extension: bool = True

    def __post_init__(self) -> None:
        identifier(self.profile_name, "profile_name")
        if self.tensor_dtype not in ("float32", "float64"):
            raise ConfigurationError(f"unsupported tensor_dtype {self.tensor_dtype!r}")
        if self.candidate_retention_mode not in RETENTION_MODES:
            raise ConfigurationError(
                f"unsupported candidate_retention_mode {self.candidate_retention_mode!r}"
            )
        if self.candidate_retention_mode != "all":
            if self.candidate_retention_k is None:
                raise ConfigurationError(
                    f"candidate_retention_k is required for {self.candidate_retention_mode} "
                    "mode; under D11-STORAGE it is measured on the pilot full traces "
                    "(topk_weight_mass_rule), not chosen by hand"
                )
            integer(self.candidate_retention_k, "candidate_retention_k", minimum=1)
        if self.candidate_retention_mode == "top_k_by_cost_plus_random":
            if self.candidate_retention_random_m is None:
                raise ConfigurationError(
                    "candidate_retention_random_m is required for top_k_by_cost_plus_random"
                )
            integer(self.candidate_retention_random_m, "candidate_retention_random_m", minimum=1)
        elif self.candidate_retention_random_m is not None:
            raise ConfigurationError(
                "candidate_retention_random_m only applies to top_k_by_cost_plus_random"
            )
        if self.expected_horizon_steps is not None:
            integer(self.expected_horizon_steps, "expected_horizon_steps", minimum=1)
        if self.expected_model_dt_s is not None and self.expected_model_dt_s <= 0.0:
            raise ConfigurationError("expected_model_dt_s must be positive")
        if not self.forbid_action_sequence_extension:
            raise ConfigurationError(
                "action-sequence extension is forbidden under unified 3.0 s horizon"
            )

    @property
    def np_dtype(self) -> Any:
        return np.float32 if self.tensor_dtype == "float32" else np.float64

    def unavailable_p23_fields(self) -> tuple[str, ...]:
        """Explicit list of P2.3 fields omitted under this retention profile."""
        missing: list[str] = []
        if not self.retain_sampled_controls:
            missing.append("mppi.sampled_controls")
        if not self.retain_sampled_trajectories:
            missing.append("mppi.sampled_trajectories")
        if not self.retain_candidate_costs:
            missing.append("mppi.candidate_costs")
        if not self.retain_cost_components:
            missing.append("mppi.cost_components")
        if not self.retain_candidate_weights:
            missing.append("mppi.candidate_weights")
        if not self.retain_local_costmap:
            missing.append("mppi.local_costmap")
        return tuple(missing)

    def to_dict(self) -> dict[str, Any]:
        return {
            "profile_name": self.profile_name,
            "researcher_approved_for_production": self.researcher_approved_for_production,
            "tensor_dtype": self.tensor_dtype,
            "compress_npz": self.compress_npz,
            "retain_sampled_controls": self.retain_sampled_controls,
            "retain_sampled_trajectories": self.retain_sampled_trajectories,
            "retain_candidate_costs": self.retain_candidate_costs,
            "retain_cost_components": self.retain_cost_components,
            "retain_candidate_weights": self.retain_candidate_weights,
            "retain_local_costmap": self.retain_local_costmap,
            "retain_iteration_traces": self.retain_iteration_traces,
            "candidate_retention_mode": self.candidate_retention_mode,
            "candidate_retention_k": self.candidate_retention_k,
            "candidate_retention_random_m": self.candidate_retention_random_m,
            "anchor_tick_full_retention": True,
            "sampling_policy_version": self.sampling_policy_version,
            "expected_horizon_steps": self.expected_horizon_steps,
            "expected_model_dt_s": self.expected_model_dt_s,
            "forbid_action_sequence_extension": self.forbid_action_sequence_extension,
            "unavailable_fields": list(self.unavailable_p23_fields()),
            "all_21_p23_fields_present": len(self.unavailable_p23_fields()) == 0
            and self.candidate_retention_mode == "all",
        }


def load_mppi_trace_profile(
    path: Path, profile_name: str | None = None
) -> tuple[MPPITraceStorageProfile, str]:
    """Load one named storage profile and SHA-256 digest from ``mppi_trace_v1.yaml``."""
    raw_bytes = path.read_bytes()
    digest = sha256(raw_bytes).hexdigest()
    data = OmegaConf.to_container(
        OmegaConf.load(path), resolve=True, throw_on_missing=True
    )
    if not isinstance(data, dict) or data.get("schema_version") != 1:
        raise ConfigurationError("mppi_trace config requires schema_version=1")
    chosen = profile_name or str(data["default_profile"])
    profiles = data["profiles"]
    if chosen not in profiles:
        raise ConfigurationError(f"unknown MPPI trace storage profile {chosen!r}")
    p = profiles[chosen]
    hc = data.get("horizon_contract")
    expected_h: int | None = None
    expected_dt: float | None = None
    forbid_ext = True
    if hc is not None:
        expected_h = integer(int(hc["horizon_steps"]), "horizon_contract.horizon_steps", minimum=1)
        expected_dt = float(hc["model_dt_s"])
        expected_dur = float(hc["horizon_duration_s"])
        if expected_dt <= 0.0 or abs(expected_h * expected_dt - expected_dur) > 1e-9:
            raise ConfigurationError(
                "horizon_contract duration must equal horizon_steps * model_dt_s"
            )
        forbid_ext = bool(hc.get("forbid_action_sequence_extension", True))
        if not forbid_ext:
            raise ConfigurationError(
                "mppi_trace horizon_contract must forbid action-sequence extension"
            )
    return (
        MPPITraceStorageProfile(
            profile_name=chosen,
            researcher_approved_for_production=bool(
                p["researcher_approved_for_production"]
            ),
            tensor_dtype=p["tensor_dtype"],
            compress_npz=bool(p["compress_npz"]),
            retain_sampled_controls=bool(p["retain_sampled_controls"]),
            retain_sampled_trajectories=bool(p["retain_sampled_trajectories"]),
            retain_candidate_costs=bool(p["retain_candidate_costs"]),
            retain_cost_components=bool(p["retain_cost_components"]),
            retain_candidate_weights=bool(p["retain_candidate_weights"]),
            retain_local_costmap=bool(p["retain_local_costmap"]),
            retain_iteration_traces=bool(p["retain_iteration_traces"]),
            candidate_retention_mode=p["candidate_retention_mode"],
            candidate_retention_k=(
                int(p["candidate_retention_k"])
                if p["candidate_retention_k"] is not None
                else None
            ),
            candidate_retention_random_m=(
                int(p["candidate_retention_random_m"])
                if p.get("candidate_retention_random_m") is not None
                else None
            ),
            sampling_policy_version=str(p["sampling_policy_version"]),
            expected_horizon_steps=expected_h,
            expected_model_dt_s=expected_dt,
            forbid_action_sequence_extension=forbid_ext,
        ),
        digest,
    )


def _sha256_file(path: Path) -> str:
    h = sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _fsync_file(path: Path) -> None:
    with path.open("rb") as fh:
        os.fsync(fh.fileno())


def _random_retention_seed(plan_id: str) -> int:
    digest = sha256(f"narrow_nav/mppi_trace/random_retention/v1/{plan_id}".encode()).digest()
    return int.from_bytes(digest[:8], "big")


def _select_candidate_indices(
    plan: MPPIPlanResult,
    profile: MPPITraceStorageProfile,
) -> tuple[np.ndarray, int]:
    """Retained batch indices and how many of them (a prefix) are the top-K by cost.

    ``top_k_by_cost_plus_random`` appends ``M`` indices drawn uniformly without replacement
    from the candidates outside the top-K, with a generator seeded by the plan ID, so the
    draw is the same on every platform and on every replay. They are stored in ascending
    order after the top-K; ``candidate_indices`` keeps the original batch index of each.
    """
    b = int(plan.sampled_controls.shape[0])
    if profile.candidate_retention_mode == "all":
        return np.arange(b, dtype=np.int32), b
    k = min(b, int(profile.candidate_retention_k or b))
    m = int(profile.candidate_retention_random_m or 0)
    total = min(b, k + m)
    if not plan.optimizer_executed or not np.all(np.isfinite(plan.candidate_costs)):
        # No costs to rank: keep a fixed prefix of the batch and say no top-K exists.
        return np.arange(total if m else k, dtype=np.int32), 0
    order = np.argsort(plan.candidate_costs, kind="stable")
    top = order[:k]
    if not m:
        return top.astype(np.int32), k
    rest = np.sort(order[k:])
    rng = np.random.Generator(np.random.PCG64(_random_retention_seed(plan.plan_id)))
    extra = np.sort(rng.choice(rest, size=min(m, rest.size), replace=False))
    return np.concatenate([top, extra]).astype(np.int32), k


class MPPITraceRecorder:
    """Streams causal decision-time P2.3 plans and post-execution joins for one episode."""

    def __init__(
        self,
        *,
        episode_id: str,
        mppi_config: MPPIBaselineConfig,
        storage_profile: MPPITraceStorageProfile | None = None,
        trace_config_sha256: str = "",
        mppi_seed: int | None = None,
        full_retention_ticks: Iterable[int] = (),
    ) -> None:
        """``full_retention_ticks``: anchor ticks whose plan is kept in full (every candidate,
        native dtype) whatever the profile, so 4a provenance can be checked (D11-STORAGE)."""
        identifier(episode_id, "episode_id")
        require_type(mppi_config, MPPIBaselineConfig, "mppi_config")
        self._episode_id = episode_id
        self._cfg = mppi_config
        self._profile = (
            storage_profile
            if storage_profile is not None
            else MPPITraceStorageProfile(profile_name="pilot_full_p23")
        )
        if (
            self._profile.expected_horizon_steps is not None
            and mppi_config.horizon_steps != self._profile.expected_horizon_steps
        ):
            raise ConfigurationError(
                f"MPPI horizon_steps={mppi_config.horizon_steps} does not match "
                f"recorder contract expected_horizon_steps={self._profile.expected_horizon_steps}"
            )
        if (
            self._profile.expected_model_dt_s is not None
            and abs(mppi_config.model_dt_s - self._profile.expected_model_dt_s) > 1e-9
        ):
            raise ConfigurationError(
                f"MPPI model_dt_s={mppi_config.model_dt_s} does not match "
                f"recorder contract expected_model_dt_s={self._profile.expected_model_dt_s}"
            )
        self._trace_config_sha256 = trace_config_sha256
        self._mppi_seed = mppi_seed
        self._full_retention_ticks = frozenset(
            integer(t, "full_retention_tick", minimum=0) for t in full_retention_ticks
        )
        self._anchor_full: dict[str, list[np.ndarray]] = {k: [] for k in ANCHOR_FULL_KEYS}
        self._anchor_rows: list[int] = []
        self._anchor_hashes: list[dict[str, Any]] = []

        self._plan_records: list[dict[str, Any]] = []
        self._exec_records: list[dict[str, Any]] = []
        self._plan_by_id: dict[str, tuple[int, MPPIPlanResult]] = {}
        self._seen_plan_ids: set[str] = set()
        self._joined_plan_ids: set[str] = set()

        # Stacked tensor buffers (axis 0 = plan row index).
        self._opt_controls: list[np.ndarray] = []
        self._sel_controls: list[np.ndarray] = []
        self._pred_states: list[np.ndarray] = []
        self._sampled_controls: list[np.ndarray] = []
        self._sampled_trajs: list[np.ndarray] = []
        self._cand_costs: list[np.ndarray] = []
        self._cost_comps: list[np.ndarray] = []
        self._cand_weights: list[np.ndarray] = []
        self._cand_feas_mask: list[np.ndarray] = []
        self._cand_indices: list[np.ndarray] = []
        self._local_ref_paths: list[np.ndarray] = []
        self._local_costmaps: list[np.ndarray] = []
        self._local_costmap_lethals: list[np.ndarray] = []
        self._local_goals: list[np.ndarray] = []
        self._iter_opt_controls: list[np.ndarray] = []
        self._iter_cand_costs: list[np.ndarray] = []

    @property
    def num_plans(self) -> int:
        return len(self._plan_records)

    @property
    def num_executions(self) -> int:
        return len(self._exec_records)

    def record_plan(self, plan: MPPIPlanResult, *, tick: int) -> int:
        """Record one MPPI plan at decision time BEFORE ``engine.step()`` executes."""
        require_type(plan, MPPIPlanResult, "plan")
        integer(tick, "tick", minimum=0)
        if plan.plan_id in self._seen_plan_ids:
            raise ContractError(f"duplicate mppi.plan_id {plan.plan_id!r}")
        if plan.channel != "policy_observation_only":
            raise ContractError(
                f"MPPI plan must come from policy_observation_only channel, got {plan.channel!r}"
            )
        if plan.planning_timestamp_ns > plan.action_apply_timestamp_ns:
            raise ContractError(
                "planning_timestamp_ns cannot exceed action_apply_timestamp_ns"
            )
        if (
            plan.input_max_sensor_available_time_ns is not None
            and plan.input_max_sensor_available_time_ns > plan.planning_timestamp_ns
        ):
            raise ContractError(
                f"causal violation: sensor available_time_ns "
                f"{plan.input_max_sensor_available_time_ns} > planning_timestamp_ns "
                f"{plan.planning_timestamp_ns}"
            )

        # Validate exact shape and horizon timing contracts before accepting into buffer.
        if abs(plan.model_dt_s - self._cfg.model_dt_s) > 1e-9:
            raise ContractError(
                f"plan.model_dt_s={plan.model_dt_s} does not match config {self._cfg.model_dt_s}"
            )
        if abs(plan.control_dt_s - self._cfg.control_dt_s) > 1e-9:
            raise ContractError(
                f"plan.control_dt_s={plan.control_dt_s} does not match config {self._cfg.control_dt_s}"
            )
        h = self._cfg.horizon_steps
        b = self._cfg.num_samples
        c = len(CRITIC_NAMES)
        l_pts = self._cfg.local_num_points
        h_map = self._cfg.costmap_grid_height
        w_map = self._cfg.costmap_grid_width
        if plan.optimized_controls.shape != (h, 3):
            raise ContractError(f"optimized_controls must have shape ({h}, 3)")
        if plan.selected_control_sequence.shape != (h, 3):
            raise ContractError(f"selected_control_sequence must have shape ({h}, 3)")
        if plan.predicted_states.shape != (h + 1, 3):
            raise ContractError(f"predicted_states must have shape ({h + 1}, 3)")
        if plan.sampled_controls.shape != (b, h, 3):
            raise ContractError(f"sampled_controls must have shape ({b}, {h}, 3)")
        if plan.sampled_trajectories.shape != (b, h + 1, 3):
            raise ContractError(
                f"sampled_trajectories must have shape ({b}, {h + 1}, 3)"
            )
        if plan.candidate_costs.shape != (b,):
            raise ContractError(f"candidate_costs must have shape ({b},)")
        if plan.cost_components.shape != (b, c):
            raise ContractError(f"cost_components must have shape ({b}, {c})")
        if plan.candidate_weights.shape != (b,):
            raise ContractError(f"candidate_weights must have shape ({b},)")
        if plan.action_feasibility_mask.shape != (b,):
            raise ContractError(f"action_feasibility_mask must have shape ({b},)")
        if plan.local_reference_path.shape != (l_pts, 3):
            raise ContractError(f"local_reference_path must have shape ({l_pts}, 3)")
        if plan.local_costmap.grid.shape != (h_map, w_map):
            raise ContractError(f"local_costmap must have shape ({h_map}, {w_map})")
        if plan.local_goal.shape != (3,):
            raise ContractError("local_goal must have shape (3,)")

        # Validate finite costs & normalized softmax weights when optimizer executed.
        if plan.optimizer_executed:
            if not (
                np.all(np.isfinite(plan.candidate_costs))
                and np.all(np.isfinite(plan.cost_components))
                and np.all(np.isfinite(plan.candidate_weights))
                and np.all(np.isfinite(plan.optimized_controls))
                and np.all(np.isfinite(plan.predicted_states))
            ):
                raise ContractError(
                    "non-finite MPPI optimizer tensors on optimizer_executed=True"
                )
            w_sum = float(np.sum(plan.candidate_weights))
            if abs(w_sum - 1.0) > 1e-5 or float(np.min(plan.candidate_weights)) < -1e-12:
                raise ContractError(
                    f"invalid candidate_weights normalization (sum={w_sum:.6f})"
                )
        else:
            if np.any(np.isfinite(plan.candidate_costs)):
                raise ContractError(
                    "candidate_costs must be NaN (never fabricated) when optimizer_executed=False"
                )
            if float(np.sum(np.abs(plan.candidate_weights))) > 1e-12:
                raise ContractError(
                    "candidate_weights must be zero (never fabricated) when optimizer_executed=False"
                )

        row_idx = len(self._plan_records)
        dtype = self._profile.np_dtype
        sel_idx, top_k_count = _select_candidate_indices(plan, self._profile)
        full_anchor = tick in self._full_retention_ticks
        if full_anchor:
            native = {
                "anchor_optimized_controls": plan.optimized_controls,
                "anchor_sampled_controls": plan.sampled_controls,
                "anchor_sampled_trajectories": plan.sampled_trajectories,
                "anchor_candidate_costs": plan.candidate_costs,
                "anchor_cost_components": plan.cost_components,
                "anchor_candidate_weights": plan.candidate_weights,
                "anchor_action_feasibility_mask": plan.action_feasibility_mask,
            }
            for key, value in native.items():
                self._anchor_full[key].append(np.array(value, copy=True))
            self._anchor_rows.append(row_idx)
            self._anchor_hashes.append(
                {
                    "row_index": row_idx,
                    "tick": tick,
                    # Same byte hashes as the MPPI part of the branch prefix_fingerprint.
                    **{
                        f"{key}_sha256": sha256(
                            np.ascontiguousarray(native[key]).tobytes()
                        ).hexdigest()
                        for key in ANCHOR_FULL_KEYS
                    },
                }
            )

        self._opt_controls.append(plan.optimized_controls.astype(dtype, copy=True))
        self._sel_controls.append(plan.selected_control_sequence.astype(dtype, copy=True))
        self._pred_states.append(plan.predicted_states.astype(dtype, copy=True))
        self._cand_indices.append(sel_idx)
        self._cand_feas_mask.append(
            plan.action_feasibility_mask[sel_idx].astype(np.bool_, copy=True)
        )
        if self._profile.retain_sampled_controls:
            self._sampled_controls.append(
                plan.sampled_controls[sel_idx].astype(dtype, copy=True)
            )
        if self._profile.retain_sampled_trajectories:
            self._sampled_trajs.append(
                plan.sampled_trajectories[sel_idx].astype(dtype, copy=True)
            )
        if self._profile.retain_candidate_costs:
            self._cand_costs.append(
                plan.candidate_costs[sel_idx].astype(COST_DTYPE, copy=True)
            )
        if self._profile.retain_cost_components:
            self._cost_comps.append(
                plan.cost_components[sel_idx].astype(dtype, copy=True)
            )
        if self._profile.retain_candidate_weights:
            self._cand_weights.append(
                plan.candidate_weights[sel_idx].astype(dtype, copy=True)
            )
        self._local_ref_paths.append(plan.local_reference_path.astype(dtype, copy=True))
        if self._profile.retain_local_costmap:
            self._local_costmaps.append(plan.local_costmap.grid.astype(dtype, copy=True))
            self._local_costmap_lethals.append(
                plan.local_costmap.lethal_mask.astype(np.bool_, copy=True)
            )
        self._local_goals.append(plan.local_goal.astype(dtype, copy=True))

        if self._profile.retain_iteration_traces and self._cfg.num_iterations > 1:
            if len(plan.iteration_traces) == self._cfg.num_iterations:
                self._iter_opt_controls.append(
                    np.stack(
                        [
                            it.optimized_controls.astype(dtype)
                            for it in plan.iteration_traces
                        ],
                        axis=0,
                    )
                )
                self._iter_cand_costs.append(
                    np.stack(
                        [
                            it.candidate_costs[sel_idx].astype(COST_DTYPE)
                            for it in plan.iteration_traces
                        ],
                        axis=0,
                    )
                )
            else:
                self._iter_opt_controls.append(
                    np.full(
                        (self._cfg.num_iterations, h, 3), np.nan, dtype=dtype
                    )
                )
                self._iter_cand_costs.append(
                    np.full(
                        (self._cfg.num_iterations, len(sel_idx)), np.nan, dtype=dtype
                    )
                )

        rec: dict[str, Any] = {
            "schema_version": TRACE_SCHEMA_VERSION,
            "channel": "mppi_decision_trace_only",
            "episode_id": self._episode_id,
            "row_index": row_idx,
            "tick": tick,
            "plan_id": plan.plan_id,
            "planning_timestamp_ns": plan.planning_timestamp_ns,
            "action_apply_timestamp_ns": plan.action_apply_timestamp_ns,
            "input_max_sensor_available_time_ns": plan.input_max_sensor_available_time_ns,
            "control_dt": plan.control_dt_s,
            "model_dt": plan.model_dt_s,
            "horizon_steps": h,
            "num_samples_total": b,
            "num_samples_retained": len(sel_idx),
            "num_top_k_retained": int(top_k_count),
            "full_retention_anchor": full_anchor,
            "num_critics": c,
            "critic_names": list(plan.critic_names),
            "temperature": float(plan.temperature),
            "optimizer_executed": plan.optimizer_executed,
            "candidates_available": bool(
                plan.optimizer_executed and self._profile.retain_sampled_controls
            ),
            "weights_available": bool(
                plan.optimizer_executed and self._profile.retain_candidate_weights
            ),
            "costs_available": bool(
                plan.optimizer_executed and self._profile.retain_candidate_costs
            ),
            "iteration_count": plan.iteration_count,
            "iteration_index": plan.iteration_index,
            "iteration_convention": plan.iteration_convention,
            "optimized_cost": (
                float(plan.optimized_cost) if plan.optimized_cost is not None else None
            ),
            "optimized_cost_available": plan.optimized_cost is not None,
            "safety_override": plan.safety_override,
            "safety_override_reason": plan.safety_override_reason,
            "local_goal_available": plan.local_goal_available,
            "local_costmap_metadata": plan.local_costmap.metadata_dict(),
            "state_frame_id": plan.state_frame_id,
            "action_frame_id": plan.action_frame_id,
            "planning_time_ms": float(plan.planning_time_ms),
            # D20: host wall-clock bookkeeping, excluded from replay fingerprints.
            "planning_deadline_mode": plan.planning_deadline_mode,
            "planning_deadline_exceeded": bool(plan.planning_deadline_exceeded),
            "action_valid_mask": plan.action_valid_mask,
            "planning_status": plan.planning_status,
            "cmd_requested": [
                plan.cmd_requested.linear_x,
                plan.cmd_requested.linear_y,
                plan.cmd_requested.angular_z,
            ],
            "cmd_filtered": [
                plan.cmd_filtered.linear_x,
                plan.cmd_filtered.linear_y,
                plan.cmd_filtered.angular_z,
            ],
            "feasible_candidate_count": int(np.sum(plan.action_feasibility_mask)),
            "candidate_human_labels_generated": False,
        }
        assert_policy_view_clean(rec, query_time_ns=plan.planning_timestamp_ns)
        self._plan_records.append(rec)
        self._seen_plan_ids.add(plan.plan_id)
        self._plan_by_id[plan.plan_id] = (row_idx, plan)
        return row_idx

    def record_execution(
        self,
        *,
        plan_id: str,
        step_result: SimulationStepResult,
    ) -> None:
        """Record post-execution command join strictly separated from decision-time plans."""
        require_type(step_result, SimulationStepResult, "step_result")
        if plan_id not in self._plan_by_id:
            raise ContractError(f"cannot join unknown plan_id {plan_id!r}")
        if plan_id in self._joined_plan_ids:
            raise ContractError(f"duplicate execution join for plan_id {plan_id!r}")

        row_idx, plan = self._plan_by_id[plan_id]
        start_ts = step_result.requested.stamp.timestamp
        end_ts = step_result.ground_truth.stamp.timestamp
        if start_ts.time_ns != plan.action_apply_timestamp_ns:
            raise ContractError(
                f"step start_time_ns {start_ts.time_ns} does not match "
                f"plan.action_apply_timestamp_ns {plan.action_apply_timestamp_ns}"
            )

        r_req = step_result.requested.robot.velocity
        r_lim = step_result.limited.robot.velocity
        r_exe = step_result.executed.robot.velocity
        f_cmd = plan.cmd_filtered

        disc_filt_req = hypot(
            f_cmd.linear_x - r_req.linear_x,
            hypot(f_cmd.linear_y - r_req.linear_y, f_cmd.angular_z - r_req.angular_z),
        )
        disc_filt_lim = hypot(
            f_cmd.linear_x - r_lim.linear_x,
            hypot(f_cmd.linear_y - r_lim.linear_y, f_cmd.angular_z - r_lim.angular_z),
        )
        disc_lim_exe = hypot(
            r_lim.linear_x - r_exe.linear_x,
            hypot(r_lim.linear_y - r_exe.linear_y, r_lim.angular_z - r_exe.angular_z),
        )
        self._exec_records.append(
            {
                "schema_version": TRACE_SCHEMA_VERSION,
                "channel": "execution_join_qa_only",
                "inference_input": False,
                "episode_id": self._episode_id,
                "row_index": row_idx,
                "plan_id": plan_id,
                "tick": start_ts.tick,
                "action_apply_timestamp_ns": start_ts.time_ns,
                "step_end_time_ns": end_ts.time_ns,
                "mppi_cmd_requested": [
                    plan.cmd_requested.linear_x,
                    plan.cmd_requested.linear_y,
                    plan.cmd_requested.angular_z,
                ],
                "mppi_cmd_filtered": [
                    f_cmd.linear_x,
                    f_cmd.linear_y,
                    f_cmd.angular_z,
                ],
                "runtime_requested": [
                    r_req.linear_x,
                    r_req.linear_y,
                    r_req.angular_z,
                ],
                "runtime_limited": [
                    r_lim.linear_x,
                    r_lim.linear_y,
                    r_lim.angular_z,
                ],
                "runtime_executed": [
                    r_exe.linear_x,
                    r_exe.linear_y,
                    r_exe.angular_z,
                ],
                "safety_override": plan.safety_override,
                "safety_override_reason": plan.safety_override_reason,
                "planning_status": plan.planning_status,
                "discrepancy_filtered_vs_requested_l2": float(disc_filt_req),
                "discrepancy_filtered_vs_limited_l2": float(disc_filt_lim),
                "discrepancy_limited_vs_executed_l2": float(disc_lim_exe),
                "terminated": step_result.terminated,
                "truncated": step_result.truncated,
                "end_reason": step_result.end_reason,
            }
        )
        self._joined_plan_ids.add(plan_id)

    def publish(self, destination_dir: Path) -> Path:
        """Atomically stage, fsync, checksum, and publish the complete P2.3 trace bundle."""
        dest = destination_dir.resolve()
        if dest.exists():
            raise FileExistsError(
                f"refusing to overwrite existing published MPPI trace directory: {dest}"
            )
        if not self._plan_records:
            raise ContractError("cannot publish empty MPPI trace without recorded plans")

        dest.parent.mkdir(parents=True, exist_ok=True)
        stage = Path(mkdtemp(prefix=".mppi_trace_stage_", dir=dest.parent))
        try:
            plans_path = stage / "mppi_plans.jsonl"
            exec_path = stage / "mppi_execution_join.jsonl"
            tensors_path = stage / "mppi_tensors.npz"
            manifest_path = stage / "manifest.json"

            with plans_path.open("w", encoding="utf-8") as fh:
                for rec in self._plan_records:
                    fh.write(json.dumps(rec, sort_keys=True) + "\n")
                fh.flush()
                os.fsync(fh.fileno())

            with exec_path.open("w", encoding="utf-8") as fh:
                for rec in self._exec_records:
                    fh.write(json.dumps(rec, sort_keys=True) + "\n")
                fh.flush()
                os.fsync(fh.fileno())

            arrays: dict[str, np.ndarray] = {
                "optimized_controls": np.stack(self._opt_controls, axis=0),
                "selected_control_sequence": np.stack(self._sel_controls, axis=0),
                "predicted_states": np.stack(self._pred_states, axis=0),
                "candidate_indices": np.stack(self._cand_indices, axis=0),
                "action_feasibility_mask": np.stack(self._cand_feas_mask, axis=0),
                "local_reference_path": np.stack(self._local_ref_paths, axis=0),
                "local_goal": np.stack(self._local_goals, axis=0),
            }
            if self._sampled_controls:
                arrays["sampled_controls"] = np.stack(self._sampled_controls, axis=0)
            if self._sampled_trajs:
                arrays["sampled_trajectories"] = np.stack(self._sampled_trajs, axis=0)
            if self._cand_costs:
                arrays["candidate_costs"] = np.stack(self._cand_costs, axis=0)
            if self._cost_comps:
                arrays["cost_components"] = np.stack(self._cost_comps, axis=0)
            if self._cand_weights:
                arrays["candidate_weights"] = np.stack(self._cand_weights, axis=0)
            if self._local_costmaps:
                arrays["local_costmap"] = np.stack(self._local_costmaps, axis=0)
                arrays["local_costmap_lethal_mask"] = np.stack(
                    self._local_costmap_lethals, axis=0
                )
            if self._iter_opt_controls:
                arrays["iteration_optimized_controls"] = np.stack(
                    self._iter_opt_controls, axis=0
                )
                arrays["iteration_candidate_costs"] = np.stack(
                    self._iter_cand_costs, axis=0
                )
            # Anchor tensors have their own axis 0 (one row per retained anchor plan).
            anchor_arrays: dict[str, np.ndarray] = {}
            if self._anchor_rows:
                anchor_arrays["anchor_row_index"] = np.asarray(self._anchor_rows, dtype=np.int64)
                for key in ANCHOR_FULL_KEYS:
                    anchor_arrays[key] = np.stack(self._anchor_full[key], axis=0)
            arrays.update(anchor_arrays)

            if self._profile.compress_npz:
                np.savez_compressed(tensors_path, **arrays)
            else:
                np.savez(tensors_path, **arrays)
            _fsync_file(tensors_path)

            uncompressed_tensor_bytes = int(
                sum(arr.nbytes for arr in arrays.values())
            )
            file_stats = {}
            for fpath in (plans_path, exec_path, tensors_path):
                file_stats[fpath.name] = {
                    "sha256": _sha256_file(fpath),
                    "bytes": int(fpath.stat().st_size),
                }

            manifest: dict[str, Any] = {
                "schema_version": TRACE_SCHEMA_VERSION,
                "format_id": TRACE_FORMAT_ID,
                "episode_id": self._episode_id,
                "mppi_profile_id": self._cfg.profile_id,
                "mppi_config_sha256": self._cfg.config_sha256,
                "trace_config_sha256": self._trace_config_sha256,
                "mppi_seed": self._mppi_seed,
                "horizon_interface": self._cfg.horizon_interface_dict(),
                "action_sequence_extension_used": False,
                "storage_profile": self._profile.to_dict(),
                "p23_all_21_fields": list(P23_ALL_21_FIELDS),
                "unavailable_fields": list(self._profile.unavailable_p23_fields()),
                "num_plans": len(self._plan_records),
                "num_executions_joined": len(self._exec_records),
                "tensor_shapes": {k: list(v.shape) for k, v in arrays.items()},
                "anchor_full_retention": {
                    "declared_ticks": sorted(self._full_retention_ticks),
                    "rows": list(self._anchor_hashes),
                    "tensor_keys": sorted(anchor_arrays),
                    "random_retention_policy": (
                        RANDOM_RETENTION_POLICY
                        if self._profile.candidate_retention_mode
                        == "top_k_by_cost_plus_random"
                        else None
                    ),
                },
                "tensor_dtypes": {k: str(v.dtype) for k, v in arrays.items()},
                "uncompressed_tensor_bytes": uncompressed_tensor_bytes,
                "payload_disk_bytes": int(
                    sum(info["bytes"] for info in file_stats.values())
                ),
                "total_disk_bytes": int(
                    sum(info["bytes"] for info in file_stats.values())
                ),
                "candidate_human_labels_generated": False,
                "files": file_stats,
            }
            with manifest_path.open("w", encoding="utf-8") as fh:
                fh.write(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
                fh.flush()
                os.fsync(fh.fileno())

            # Atomic publish by renaming completed staging directory into destination.
            os.replace(stage, dest)
        except Exception:
            if stage.exists():
                shutil.rmtree(stage, ignore_errors=True)
            raise
        return dest


class MPPITraceReader:
    """Verified reader for published P2.3 MPPI trace bundles."""

    def __init__(self, trace_dir: Path) -> None:
        self._dir = trace_dir.resolve()
        manifest_path = self._dir / "manifest.json"
        if not manifest_path.is_file():
            raise FileNotFoundError(f"missing MPPI trace manifest at {manifest_path}")
        self._manifest: dict[str, Any] = json.loads(
            manifest_path.read_text(encoding="utf-8")
        )
        if self._manifest.get("format_id") != TRACE_FORMAT_ID:
            raise ContractError(
                f"unexpected MPPI trace format_id {self._manifest.get('format_id')!r}"
            )
        if self._manifest.get("schema_version") not in SUPPORTED_TRACE_SCHEMA_VERSIONS:
            raise ContractError(
                f"unsupported MPPI trace schema_version {self._manifest.get('schema_version')!r}"
            )
        self._plans: tuple[dict[str, Any], ...] | None = None
        self._executions: tuple[dict[str, Any], ...] | None = None
        self._tensors: dict[str, np.ndarray] | None = None

    def _ensure_loaded(self) -> None:
        if self._plans is None:
            self._plans = tuple(
                json.loads(line)
                for line in (self._dir / "mppi_plans.jsonl")
                .read_text(encoding="utf-8")
                .splitlines()
                if line.strip()
            )
        if self._executions is None:
            self._executions = tuple(
                json.loads(line)
                for line in (self._dir / "mppi_execution_join.jsonl")
                .read_text(encoding="utf-8")
                .splitlines()
                if line.strip()
            )
        if self._tensors is None:
            with np.load(self._dir / "mppi_tensors.npz") as npz:
                self._tensors = {k: npz[k].copy() for k in npz.files}

    @property
    def manifest(self) -> dict[str, Any]:
        return self._manifest

    @property
    def plans(self) -> tuple[dict[str, Any], ...]:
        self._ensure_loaded()
        assert self._plans is not None
        return self._plans

    @property
    def executions(self) -> tuple[dict[str, Any], ...]:
        self._ensure_loaded()
        assert self._executions is not None
        return self._executions

    @property
    def tensors(self) -> dict[str, np.ndarray]:
        self._ensure_loaded()
        assert self._tensors is not None
        return self._tensors

    def get_plan_bundle(self, row_index: int) -> dict[str, Any]:
        """Return a dict keyed by all 21 canonical P2.3 field names for ``row_index``."""
        self._ensure_loaded()
        assert self._plans is not None and self._tensors is not None
        rec = self._plans[row_index]
        t = self._tensors
        return {
            "mppi.plan_id": rec["plan_id"],
            "mppi.planning_timestamp_ns": rec["planning_timestamp_ns"],
            "mppi.action_apply_timestamp_ns": rec["action_apply_timestamp_ns"],
            "mppi.control_dt": rec["control_dt"],
            "mppi.model_dt": rec["model_dt"],
            "mppi.optimized_controls": t["optimized_controls"][row_index],
            "mppi.predicted_states": t["predicted_states"][row_index],
            "mppi.sampled_controls": (
                t["sampled_controls"][row_index] if "sampled_controls" in t else None
            ),
            "mppi.sampled_trajectories": (
                t["sampled_trajectories"][row_index]
                if "sampled_trajectories" in t
                else None
            ),
            "mppi.candidate_costs": (
                t["candidate_costs"][row_index] if "candidate_costs" in t else None
            ),
            "mppi.cost_components": (
                t["cost_components"][row_index] if "cost_components" in t else None
            ),
            "mppi.candidate_weights": (
                t["candidate_weights"][row_index] if "candidate_weights" in t else None
            ),
            "mppi.optimized_cost": rec["optimized_cost"],
            "mppi.safety_override": rec["safety_override"],
            "mppi.safety_override_reason": rec["safety_override_reason"],
            "mppi.local_reference_path": t["local_reference_path"][row_index],
            "mppi.local_costmap": (
                {
                    "grid": t["local_costmap"][row_index],
                    "lethal_mask": t["local_costmap_lethal_mask"][row_index],
                    "metadata": rec["local_costmap_metadata"],
                }
                if "local_costmap" in t
                else None
            ),
            "mppi.local_goal": t["local_goal"][row_index],
            "mppi.planning_time_ms": rec["planning_time_ms"],
            "mppi.action_valid_mask": rec["action_valid_mask"],
            "mppi.planning_status": rec["planning_status"],
        }

    def anchor_plan(self, tick: int) -> dict[str, Any]:
        """Full anchor-tick plan (every candidate, native dtype) recorded at ``tick``."""
        self._ensure_loaded()
        assert self._plans is not None and self._tensors is not None
        if "anchor_row_index" not in self._tensors:
            raise ContractError("trace has no full-retention anchor plan")
        rows = [int(r) for r in self._tensors["anchor_row_index"]]
        hits = [i for i, r in enumerate(rows) if self._plans[r]["tick"] == tick]
        if len(hits) != 1:
            raise ContractError(f"no unique full-retention anchor plan at tick {tick}")
        i = hits[0]
        out: dict[str, Any] = {"plan_record": self._plans[rows[i]], "row_index": rows[i]}
        for key in ANCHOR_FULL_KEYS:
            out[key.removeprefix("anchor_")] = self._tensors[key][i]
        return out

    def _verify_anchor_full_retention(self, n_plans: int) -> None:
        assert self._plans is not None and self._tensors is not None
        meta = self._manifest.get("anchor_full_retention")
        if meta is None:
            return  # traces published before D11-STORAGE anchor retention
        declared = set(meta["declared_ticks"])
        rows = (
            [int(r) for r in self._tensors["anchor_row_index"]]
            if "anchor_row_index" in self._tensors
            else []
        )
        flagged = [i for i, rec in enumerate(self._plans) if rec.get("full_retention_anchor")]
        if rows != flagged or len(rows) != len(meta["rows"]):
            raise ContractError("anchor rows disagree between plans, tensors and manifest")
        for i, row in enumerate(rows):
            if not 0 <= row < n_plans or self._plans[row]["tick"] not in declared:
                raise ContractError(f"anchor row {row} is not a declared anchor tick")
            info = meta["rows"][i]
            if info["row_index"] != row:
                raise ContractError("anchor manifest row order mismatch")
            for key in ANCHOR_FULL_KEYS:
                if self._tensors[key].shape[0] != len(rows):
                    raise ContractError(f"anchor tensor {key!r} axis-0 mismatch")
                digest = sha256(np.ascontiguousarray(self._tensors[key][i]).tobytes()).hexdigest()
                if digest != info[f"{key}_sha256"]:
                    raise ContractError(f"anchor tensor {key!r} hash mismatch at row {row}")
            b = int(self._plans[row]["num_samples_total"])
            if self._tensors["anchor_sampled_controls"].shape[1] != b:
                raise ContractError("anchor plan does not retain every candidate")

    def verify_integrity(self) -> dict[str, Any]:
        """Verify SHA-256 checksums, 21 P2.3 contracts, shapes, causality, and joins."""
        files_meta = self._manifest["files"]
        for fname, info in files_meta.items():
            fpath = self._dir / fname
            if not fpath.is_file():
                raise ContractError(f"missing trace artifact file {fname!r}")
            actual_sha = _sha256_file(fpath)
            if actual_sha != info["sha256"]:
                raise ContractError(
                    f"SHA-256 mismatch for {fname!r}: expected {info['sha256']}, got {actual_sha}"
                )

        # Parse files only AFTER file-level SHA-256 integrity succeeds.
        self._ensure_loaded()
        assert (
            self._plans is not None
            and self._executions is not None
            and self._tensors is not None
        )

        n_plans = len(self._plans)
        if n_plans != int(self._manifest["num_plans"]):
            raise ContractError("plan count does not match manifest")
        if len(self._executions) != int(self._manifest["num_executions_joined"]):
            raise ContractError("execution join count does not match manifest")

        # Verify tensor shapes, horizon contract, and row_index alignment.
        h_iface = self._manifest["horizon_interface"]
        expected_h = int(h_iface["horizon_steps_H"])
        expected_dt = float(h_iface["model_dt_s"])
        expected_dur = float(h_iface["horizon_duration_s"])
        if abs(expected_h * expected_dt - expected_dur) > 1e-9:
            raise ContractError(
                f"inconsistent manifest horizon_interface: {expected_h} * {expected_dt} != {expected_dur}"
            )
        if self._manifest.get("action_sequence_extension_used", False) is not False:
            raise ContractError("MPPI trace must not use action-sequence extension")
        sp_meta = self._manifest["storage_profile"]
        if (
            sp_meta.get("expected_horizon_steps") is not None
            and int(sp_meta["expected_horizon_steps"]) != expected_h
        ):
            raise ContractError(
                f"manifest horizon_steps_H={expected_h} mismatches storage profile contract "
                f"{sp_meta['expected_horizon_steps']}"
            )
        if (
            sp_meta.get("expected_model_dt_s") is not None
            and abs(float(sp_meta["expected_model_dt_s"]) - expected_dt) > 1e-9
        ):
            raise ContractError(
                f"manifest model_dt_s={expected_dt} mismatches storage profile contract "
                f"{sp_meta['expected_model_dt_s']}"
            )

        for key, expected_shape in self._manifest["tensor_shapes"].items():
            if key not in self._tensors:
                raise ContractError(f"missing tensor {key!r} declared in manifest")
            if list(self._tensors[key].shape) != expected_shape:
                raise ContractError(
                    f"shape mismatch for {key!r}: {list(self._tensors[key].shape)} != {expected_shape}"
                )
            if key.startswith("anchor_"):
                continue  # anchor tensors are indexed by anchor_row_index (checked below)
            if self._tensors[key].shape[0] != n_plans:
                raise ContractError(f"tensor {key!r} axis-0 does not match num_plans")
        for key in ("optimized_controls", "selected_control_sequence"):
            if self._tensors[key].shape[1:] != (expected_h, 3):
                raise ContractError(
                    f"tensor {key!r} horizon shape {self._tensors[key].shape[1:]} != ({expected_h}, 3)"
                )
        if self._tensors["predicted_states"].shape[1:] != (expected_h + 1, 3):
            raise ContractError(
                f"tensor 'predicted_states' shape {self._tensors['predicted_states'].shape[1:]} "
                f"!= ({expected_h + 1}, 3)"
            )
        if "sampled_controls" in self._tensors and self._tensors["sampled_controls"].shape[2:] != (
            expected_h,
            3,
        ):
            raise ContractError(
                f"tensor 'sampled_controls' horizon shape "
                f"{self._tensors['sampled_controls'].shape[2:]} != ({expected_h}, 3)"
            )
        if "sampled_trajectories" in self._tensors and self._tensors[
            "sampled_trajectories"
        ].shape[2:] != (expected_h + 1, 3):
            raise ContractError(
                f"tensor 'sampled_trajectories' horizon shape "
                f"{self._tensors['sampled_trajectories'].shape[2:]} != ({expected_h + 1}, 3)"
            )

        seen_ids: set[str] = set()
        plan_map: dict[str, dict[str, Any]] = {}
        max_weight_recomp_err = 0.0
        warnings: list[str] = []
        schema = int(self._manifest["schema_version"])
        legacy_costs = False
        for key in ("candidate_costs", "iteration_candidate_costs", "anchor_candidate_costs"):
            if key not in self._tensors:
                continue
            dtype = self._tensors[key].dtype
            if dtype == np.float64:
                continue
            if schema >= 2:
                raise ContractError(f"{key} must be float64 in trace schema {schema}, got {dtype}")
            legacy_costs = True
        if legacy_costs:
            # Old traces stay readable; their float32 costs cannot reproduce the float64
            # softmax to 1e-4, so that one check becomes a warning (components still checked).
            warnings.append(LEGACY_FLOAT32_COSTS)
        max_cost_sum_err = 0.0
        optimizer_executed_count = 0

        for idx, rec in enumerate(self._plans):
            if rec["row_index"] != idx:
                raise ContractError(f"misaligned row_index at {idx}: {rec['row_index']}")
            if int(rec["horizon_steps"]) != expected_h:
                raise ContractError(
                    f"plan {rec['plan_id']!r} horizon_steps={rec['horizon_steps']} != {expected_h}"
                )
            if abs(float(rec["model_dt"]) - expected_dt) > 1e-9:
                raise ContractError(
                    f"plan {rec['plan_id']!r} model_dt={rec['model_dt']} != {expected_dt}"
                )
            pid = rec["plan_id"]
            if pid in seen_ids:
                raise ContractError(f"duplicate plan_id {pid!r}")
            seen_ids.add(pid)
            plan_map[pid] = rec

            # Causality & anti-GT checks on decision-time plan record.
            assert_policy_view_clean(rec, query_time_ns=rec["planning_timestamp_ns"])
            if rec["candidate_human_labels_generated"] is not False:
                raise ContractError("unexecuted candidates must never become human labels")
            max_avail = rec["input_max_sensor_available_time_ns"]
            if max_avail is not None and max_avail > rec["planning_timestamp_ns"]:
                raise ContractError(f"future sensor leakage in plan {pid!r}")
            if rec["planning_timestamp_ns"] > rec["action_apply_timestamp_ns"]:
                raise ContractError(f"planning timestamp after apply timestamp in {pid!r}")

            if rec["optimizer_executed"]:
                optimizer_executed_count += 1
                if (
                    "candidate_costs" in self._tensors
                    and "cost_components" in self._tensors
                ):
                    c_tot = self._tensors["candidate_costs"][idx].astype(np.float64)
                    c_comp = self._tensors["cost_components"][idx].astype(np.float64)
                    if not (np.all(np.isfinite(c_tot)) and np.all(np.isfinite(c_comp))):
                        raise ContractError(f"non-finite costs in plan {pid!r}")
                    abs_diff = np.abs(np.sum(c_comp, axis=1) - c_tot)
                    sum_err = float(np.max(abs_diff))
                    tol = np.maximum(1e-3, 1e-5 * np.abs(c_tot))
                    max_cost_sum_err = max(max_cost_sum_err, sum_err)
                    if bool(np.any(abs_diff > tol)):
                        raise ContractError(
                            f"cost_components sum mismatch ({sum_err:.4e}) in plan {pid!r}"
                        )
                if (
                    "candidate_weights" in self._tensors
                    and "candidate_costs" in self._tensors
                    and self._manifest["storage_profile"]["candidate_retention_mode"]
                    == "all"
                ):
                    w = self._tensors["candidate_weights"][idx].astype(np.float64)
                    c_tot = self._tensors["candidate_costs"][idx].astype(np.float64)
                    if not np.all(np.isfinite(w)) or abs(float(np.sum(w)) - 1.0) > 1e-4:
                        raise ContractError(f"invalid candidate_weights in plan {pid!r}")
                    lam = float(rec["temperature"])
                    scaled = np.clip(-(c_tot - float(np.min(c_tot))) / lam, -60.0, 0.0)
                    exp_w = np.exp(scaled)
                    w_ref = exp_w / float(np.sum(exp_w))
                    w_err = float(np.max(np.abs(w - w_ref)))
                    max_weight_recomp_err = max(max_weight_recomp_err, w_err)
                    if w_err > 1e-4 and not legacy_costs:
                        raise ContractError(
                            f"softmax weight mismatch ({w_err:.4e}) in plan {pid!r}"
                        )
            else:
                if (
                    rec["weights_available"]
                    or rec["costs_available"]
                    or rec["candidates_available"]
                ):
                    raise ContractError(
                        f"pre-optimizer fallback plan {pid!r} must not advertise available weights/costs"
                    )
                if "candidate_weights" in self._tensors:
                    w = self._tensors["candidate_weights"][idx]
                    if float(np.sum(np.abs(w))) > 1e-12:
                        raise ContractError(
                            f"fabricated candidate_weights found on fallback plan {pid!r}"
                        )
                if "candidate_costs" in self._tensors:
                    c_tot = self._tensors["candidate_costs"][idx]
                    if np.any(np.isfinite(c_tot)):
                        raise ContractError(
                            f"fabricated candidate_costs found on fallback plan {pid!r}"
                        )

        self._verify_anchor_full_retention(n_plans)

        # Verify post-execution join consistency.
        for ex in self._executions:
            pid = ex["plan_id"]
            if pid not in plan_map:
                raise ContractError(f"execution join references unknown plan_id {pid!r}")
            p = plan_map[pid]
            if ex["action_apply_timestamp_ns"] != p["action_apply_timestamp_ns"]:
                raise ContractError(f"apply timestamp mismatch on plan_id {pid!r}")
            if ex["tick"] != p["tick"]:
                raise ContractError(f"tick mismatch on plan_id {pid!r}")

        directory_disk_bytes = int(
            sum(p.stat().st_size for p in self._dir.iterdir() if p.is_file())
        )
        return {
            "verified": True,
            "episode_id": self._manifest["episode_id"],
            "horizon_steps": expected_h,
            "model_dt_s": expected_dt,
            "horizon_duration_s": expected_dur,
            "action_sequence_extension_used": False,
            "storage_profile": self._manifest["storage_profile"]["profile_name"],
            "unavailable_fields": self._manifest["unavailable_fields"],
            "num_plans": n_plans,
            "num_executions_joined": len(self._executions),
            "optimizer_executed_count": optimizer_executed_count,
            "max_cost_sum_err": max_cost_sum_err,
            "max_weight_recomp_err": max_weight_recomp_err,
            "trace_schema_version": schema,
            "warnings": warnings,
            "total_disk_bytes": self._manifest["total_disk_bytes"],
            "directory_disk_bytes": directory_disk_bytes,
            "uncompressed_tensor_bytes": self._manifest["uncompressed_tensor_bytes"],
        }


def topk_weight_mass_rule(
    weight_rows: Iterable[np.ndarray],
    *,
    mass_min: float,
    tick_fraction_min: float,
) -> dict[str, Any]:
    """D11-STORAGE rule for K: the smallest K whose top-K candidates keep ``>= mass_min`` of
    the total MPPI weight on at least ``tick_fraction_min`` of the ticks.

    ``weight_rows`` holds the full normalised weight vector of every optimizer-executed tick
    (from ``pilot_full_p23`` traces). Top-K by cost and top-K by weight are the same set, as
    the weights are a softmax of ``-cost / temperature``. Per tick, ``k_t`` is the smallest
    count reaching ``mass_min``; K is the ``ceil(tick_fraction_min * n)``-th smallest ``k_t``.
    """
    if not 0.0 < mass_min <= 1.0 or not 0.0 < tick_fraction_min <= 1.0:
        raise ConfigurationError("mass_min and tick_fraction_min must lie in (0, 1]")
    per_tick: list[int] = []
    batch: int | None = None
    for row in weight_rows:
        w = np.asarray(row, dtype=np.float64)
        if w.ndim != 1 or not np.all(np.isfinite(w)) or float(np.min(w)) < 0.0:
            raise ContractError("weight rows must be finite, non-negative vectors")
        total = float(np.sum(w))
        if abs(total - 1.0) > 1e-4:
            raise ContractError(f"weight row is not normalised (sum={total:.6f})")
        if batch is None:
            batch = int(w.size)
        elif w.size != batch:
            raise ContractError("weight rows must share one batch size")
        cumulative = np.cumsum(np.sort(w)[::-1]) / total
        per_tick.append(int(np.searchsorted(cumulative, mass_min - 1e-12)) + 1)
    if not per_tick:
        raise ContractError("no optimizer-executed tick to measure")
    k_t = np.sort(np.asarray(per_tick, dtype=np.int64))
    n = int(k_t.size)
    rank = int(np.ceil(tick_fraction_min * n - 1e-9))
    k = int(k_t[max(rank, 1) - 1])
    quantiles = {f"p{q}": int(np.percentile(k_t, q, method="higher")) for q in (50, 90, 95, 99)}
    return {
        "rule": "smallest K with top-K weight mass >= mass_min on >= tick_fraction_min of ticks",
        "mass_min": mass_min,
        "tick_fraction_min": tick_fraction_min,
        "ticks": n,
        "batch_size": batch,
        "k": k,
        "fraction_of_ticks_meeting_mass_at_k": float(np.mean(k_t <= k)),
        "k_per_tick_quantiles": quantiles,
        "k_per_tick_max": int(k_t[-1]),
    }


def freeze_compact_k(k_rule: int, *, batch_size: int, random_m: int, multiple: int = 8) -> int:
    """D11-STORAGE addendum: ``K = min(ceil_to_multiple_of_8(K_rule), B - M)``."""
    integer(k_rule, "K_rule", minimum=1)
    integer(batch_size, "batch_size B", minimum=1)
    integer(random_m, "random M", minimum=0)
    integer(multiple, "multiple", minimum=1)
    if batch_size - random_m < 1:
        raise ConfigurationError("B - M must leave room for at least one top-K candidate")
    rounded = -(-k_rule // multiple) * multiple
    return min(rounded, batch_size - random_m)


def trace_weight_rows(reader: MPPITraceReader) -> list[np.ndarray]:
    """Full weight vectors of the optimizer-executed ticks of a ``candidate_retention_mode=all``
    trace (the input of ``topk_weight_mass_rule``)."""
    if reader.manifest["storage_profile"]["candidate_retention_mode"] != "all":
        raise ContractError("the K rule needs traces that keep every candidate")
    weights = reader.tensors["candidate_weights"]
    return [
        weights[i]
        for i, rec in enumerate(reader.plans)
        if rec["optimizer_executed"]
    ]
