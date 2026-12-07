"""TASK 09.02 cooperation qualification, provenance, realism audit, and plan gating.

All cooperation metadata, reaction classes (H1-H3), desired motion, and reaction
evidence belong strictly to the ground-truth / QA provenance channel and are never
exposed through Observation to robot policies or inference models.
"""

from __future__ import annotations

from collections.abc import Callable
from copy import deepcopy
from hashlib import sha256
from itertools import pairwise
from math import cos, dist, hypot, radians, sin
from pathlib import Path
from typing import Any

import numpy as np
from omegaconf import OmegaConf

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.observations import Observation
from narrow_nav.core.seed import derive_seed, make_rng
from narrow_nav.core.types import NS_PER_SECOND, Twist2D
from narrow_nav.evaluation.metrics import STALL_SPEED_MPS, distribution
from narrow_nav.evaluation.scenario_cards import fingerprint

REACTION_CLASSES = ("H1", "H2", "H3")
NATIVE_ENGINES = ("orca", "sfm_jupedsim", "avm_jupedsim", "csm_jupedsim")
# Non-cooperative control: straight-to-goal humans that never read the robot. It is not
# a native engine and NC is not a configured H1-H3 level, so both stay out of the
# qualification matrix and are handled by their own provenance builder below.
NONCOOPERATIVE_ENGINE = "scripted_noncoop"
NONCOOPERATIVE_CLASS = "NC"
# Version 2 (2026-12-07, A2): the wall-avoiding reference path; straight to the goal when free.
NONCOOPERATIVE_BEHAVIOR_PROFILE = "scripted_noncoop_v2:NC:reference_path"
DESIRED_MOTION_CAPABILITY = {
    "orca": {
        "available": True,
        "source": "orca_preferred_velocity_pre_solve",
        "frame_id": "world",
        "unit": "m/s",
        "reason": None,
    },
    "sfm_jupedsim": {
        "available": False,
        "source": None,
        "frame_id": "world",
        "unit": "m/s",
        "reason": "engine_does_not_expose_native_desired_velocity",
    },
    "avm_jupedsim": {
        "available": False,
        "source": None,
        "frame_id": "world",
        "unit": "m/s",
        "reason": "engine_does_not_expose_native_desired_velocity",
    },
    "csm_jupedsim": {
        "available": False,
        "source": None,
        "frame_id": "world",
        "unit": "m/s",
        "reason": "engine_does_not_expose_native_desired_velocity",
    },
}
FORBIDDEN_OBSERVATION_KEYS = frozenset(
    {
        "reaction_class_gt",
        "behavior_profile",
        "cooperation",
        "desired_velocity",
        "reaction_evidence",
        "H1",
        "H2",
        "H3",
    }
)


def load_cooperation_config(path: Path) -> dict[str, Any]:
    """Load and validate a versioned cooperation qualification YAML."""
    raw_bytes = path.read_bytes()
    data = OmegaConf.to_container(
        OmegaConf.load(path), resolve=True, throw_on_missing=True
    )
    if not isinstance(data, dict) or data.get("schema_version") != 1:
        raise ValueError("cooperation config must be a schema_version=1 mapping")
    if set(data.get("profiles", ())) != set(REACTION_CLASSES):
        raise ValueError("cooperation config must define H1, H2, and H3 profiles")
    qual = data.get("qualification", {})
    if tuple(qual.get("engines", ())) != NATIVE_ENGINES:
        raise ValueError("qualification engines must match the four native backends")
    if tuple(qual.get("profiles", ())) != REACTION_CLASSES:
        raise ValueError("qualification profiles must be H1, H2, H3")
    data["config_sha256"] = sha256(raw_bytes).hexdigest()
    return data


def build_capability_matrix(
    config: dict[str, Any],
    *,
    human_collider_mode: str = "fixed_cylinder",
    release_excluded_variants: dict[str, str] | None = None,
) -> dict[str, Any]:
    """Construct the versioned backend x profile x variant capability matrix.

    ``release_excluded_variants`` (variant -> reason) comes from a versioned release profile
    (D13-PROD v3 excludes ``step_slide_rotate`` from release v1); it overrides support in
    every collider mode and is recorded in the matrix and its fingerprint.
    """
    if human_collider_mode not in ("fixed_cylinder", "articulated"):
        raise ValueError(f"unsupported human_collider_mode {human_collider_mode!r}")
    release_excluded = dict(release_excluded_variants or {})
    qual = config["qualification"]
    engines = tuple(qual["engines"])
    profiles = tuple(qual["profiles"])
    variants = qual["variants"]
    articulated_variants = qual.get("articulated_only_variants", {})
    excluded_variants = qual.get("excluded_variants", {})
    excluded_combos = {
        (item["profile"], item["variant"]): item["reason"]
        for item in qual.get("excluded_combinations", ())
    }

    entries: list[dict[str, Any]] = []
    for engine in engines:
        for profile in profiles:
            for variant_name, supported_profiles in variants.items():
                if profile in supported_profiles:
                    status = "SUPPORTED"
                    reason = None
                else:
                    status = "UNSUPPORTED"
                    reason = excluded_combos.get(
                        (profile, variant_name),
                        f"{profile}_not_qualified_for_{variant_name}",
                    )
                entries.append(
                    {
                        "engine": engine,
                        "profile": profile,
                        "variant": variant_name,
                        "human_collider_mode": human_collider_mode,
                        "status": status,
                        "reason": reason,
                        "desired_velocity_available": DESIRED_MOTION_CAPABILITY[engine][
                            "available"
                        ],
                    }
                )
            for excluded_name, excluded_reason in excluded_variants.items():
                if (
                    human_collider_mode == "articulated"
                    and excluded_name in articulated_variants
                ):
                    supported_profiles = articulated_variants[excluded_name]
                    if profile in supported_profiles:
                        status = "SUPPORTED"
                        reason = None
                    else:
                        status = "UNSUPPORTED"
                        reason = excluded_combos.get(
                            (profile, excluded_name),
                            f"{profile}_not_qualified_for_{excluded_name}",
                        )
                else:
                    status = "UNSUPPORTED"
                    reason = excluded_reason
                entries.append(
                    {
                        "engine": engine,
                        "profile": profile,
                        "variant": excluded_name,
                        "human_collider_mode": human_collider_mode,
                        "status": status,
                        "reason": reason,
                        "desired_velocity_available": DESIRED_MOTION_CAPABILITY[engine][
                            "available"
                        ],
                    }
                )

    for entry in entries:
        if entry["variant"] in release_excluded:
            entry["status"] = "UNSUPPORTED"
            entry["reason"] = release_excluded[entry["variant"]]
    matrix = {
        "schema_version": 1,
        "profile_id": config["profile_id"],
        "human_collider_mode": human_collider_mode,
        "config_sha256": config["config_sha256"],
        "qualification_case_id": qual["case_id"],
        "multi_human_case_id": qual.get("multi_human_case_id"),
        "supported_count": sum(e["status"] == "SUPPORTED" for e in entries),
        "unsupported_count": sum(e["status"] == "UNSUPPORTED" for e in entries),
        "total_combinations": len(entries),
        "entries": entries,
    }
    if release_excluded:
        # Only when set, so matrices without release exclusions keep their fingerprints.
        matrix["release_excluded_variants"] = release_excluded
    matrix["matrix_sha256"] = fingerprint(matrix)
    return matrix


def check_combination(
    config: dict[str, Any],
    engine: str,
    profile: str,
    variant: str,
    *,
    human_collider_mode: str = "fixed_cylinder",
    release_excluded_variants: dict[str, str] | None = None,
) -> tuple[bool, str | None]:
    """Return (supported, reason) for one engine x profile x variant tuple."""
    if human_collider_mode not in ("fixed_cylinder", "articulated"):
        return False, f"unsupported_human_collider_mode:{human_collider_mode}"
    if release_excluded_variants and variant in release_excluded_variants:
        return False, release_excluded_variants[variant]
    qual = config["qualification"]
    if engine not in qual["engines"]:
        return False, f"unsupported_engine:{engine}"
    if profile not in qual["profiles"]:
        return False, f"unsupported_profile:{profile}"
    excluded_combos = {
        (item["profile"], item["variant"]): item["reason"]
        for item in qual.get("excluded_combinations", ())
    }
    articulated_variants = qual.get("articulated_only_variants", {})
    if human_collider_mode == "articulated" and variant in articulated_variants:
        if profile in articulated_variants[variant]:
            return True, None
        return False, excluded_combos.get(
            (profile, variant), f"{profile}_not_qualified_for_{variant}"
        )
    excluded_variants = qual.get("excluded_variants", {})
    if variant in excluded_variants:
        return False, excluded_variants[variant]
    variants = qual["variants"]
    if variant not in variants:
        return False, f"unknown_variant:{variant}"
    if profile not in variants[variant]:
        return False, excluded_combos.get(
            (profile, variant), f"{profile}_not_qualified_for_{variant}"
        )
    return True, None


def require_supported_combination(
    config: dict[str, Any],
    engine: str,
    profile: str,
    variant: str,
    *,
    human_collider_mode: str = "fixed_cylinder",
    release_excluded_variants: dict[str, str] | None = None,
) -> None:
    """Reject unsupported engine x profile x variant combinations before execution."""
    supported, reason = check_combination(
        config,
        engine,
        profile,
        variant,
        human_collider_mode=human_collider_mode,
        release_excluded_variants=release_excluded_variants,
    )
    if not supported:
        raise ValueError(
            f"Unsupported combination ({engine}, {profile}, {variant}, "
            f"collider={human_collider_mode}) under {config['profile_id']}: {reason}"
        )


def filter_plan_combinations(
    config: dict[str, Any],
    items: list[dict[str, Any]],
    *,
    human_collider_mode: str = "fixed_cylinder",
    release_excluded_variants: dict[str, str] | None = None,
) -> dict[str, Any]:
    """Exclude unsupported combinations from a plan before collection by version."""
    eligible, excluded = [], []
    for item in items:
        engine = item["backend"]
        profile = item["cooperation_profile"]
        variant = item.get("motion_variant", "steady")
        item_collider = item.get("human_collider_mode", human_collider_mode)
        if engine == NONCOOPERATIVE_ENGINE:
            # The control has one behaviour and no H1-H3 variants, so it bypasses the
            # native qualification matrix instead of being excluded as unsupported.
            if profile == NONCOOPERATIVE_CLASS and variant == "steady":
                eligible.append(
                    {
                        **item,
                        "human_collider_mode": item_collider,
                        "release_eligibility": "QUALIFIED_NONCOOPERATIVE_CONTROL",
                    }
                )
            else:
                excluded.append(
                    {
                        **item,
                        "human_collider_mode": item_collider,
                        "release_eligibility": "EXCLUDED_UNSUPPORTED",
                        "exclusion_reason": "noncooperative_control_has_only_nc_steady",
                    }
                )
            continue
        supported, reason = check_combination(
            config,
            engine,
            profile,
            variant,
            human_collider_mode=item_collider,
            release_excluded_variants=release_excluded_variants,
        )
        if supported:
            eligible.append(
                {
                    **item,
                    "cooperation_config_version": config["profile_id"],
                    "cooperation_config_sha256": config["config_sha256"],
                    "human_collider_mode": item_collider,
                    "release_eligibility": "QUALIFIED_LOCAL_TASK_09_02",
                }
            )
        else:
            excluded.append(
                {
                    **item,
                    "cooperation_config_version": config["profile_id"],
                    "cooperation_config_sha256": config["config_sha256"],
                    "human_collider_mode": item_collider,
                    "release_eligibility": "EXCLUDED_UNSUPPORTED",
                    "exclusion_reason": reason,
                }
            )
    return {
        "profile_id": config["profile_id"],
        "human_collider_mode": human_collider_mode,
        "config_sha256": config["config_sha256"],
        "eligible": eligible,
        "excluded": excluded,
    }


def resolve_cooperation_settings(
    config: dict[str, Any],
    case: dict[str, Any],
    *,
    backend_id: str,
    episode_seed: int,
    reaction_classes: str | dict[str, str],
    variants: str | dict[str, str] = "steady",
    preferred_speeds_mps: dict[str, float] | None = None,
    human_dt_ns: int = 100_000_000,
    pause_overrides: dict[str, dict[str, Any] | None] | None = None,
    turn_overrides: dict[str, dict[str, Any] | None] | None = None,
    human_collider_mode: str = "fixed_cylinder",
    release_excluded_variants: dict[str, str] | None = None,
) -> tuple[dict[str, Any], dict[str, dict[str, Any]]]:
    """Build deterministic runtime cooperation settings and GT provenance per actor.

    Exogenous event schedules (pause jitter, turn waypoints) are derived strictly from
    `episode_seed` and `entity_id` so common-prefix pairs share identical schedules.
    """
    if backend_id not in NATIVE_ENGINES:
        raise ValueError(f"unsupported native backend {backend_id!r}")
    human_ids = tuple(
        actor["id"] for actor in case["base_runtime_config"]["scenarios"]["humans"]
    )
    engine_defaults = deepcopy(case["backend_configs"][backend_id])

    runtime_actors: dict[str, Any] = {}
    provenance: dict[str, dict[str, Any]] = {}

    for entity_id in human_ids:
        reaction_class = (
            reaction_classes
            if isinstance(reaction_classes, str)
            else reaction_classes[entity_id]
        )
        variant_name = (
            variants if isinstance(variants, str) else variants[entity_id]
        )
        require_supported_combination(
            config,
            backend_id,
            reaction_class,
            variant_name,
            human_collider_mode=human_collider_mode,
            release_excluded_variants=release_excluded_variants,
        )

        profile = deepcopy(config["profiles"][reaction_class])
        if variant_name in config["variants"]:
            variant = deepcopy(config["variants"][variant_name])
        else:
            variant = deepcopy(config["articulated_variants"][variant_name])
        case_actor = case["actors"][entity_id]
        base_speed = (
            preferred_speeds_mps[entity_id]
            if preferred_speeds_mps and entity_id in preferred_speeds_mps
            else case_actor["preferred_speed_mps"]
        )
        effective_speed = float(base_speed) * float(variant.get("speed_scale", 1.0))

        # Seeded exogenous schedule jitter (identical across common-prefix branches).
        scope = f"entity.{entity_id}"
        schedule_seed = derive_seed(episode_seed, "human_backend", scope)
        rng = make_rng(episode_seed, "human_backend", scope)
        draw_count = 0

        raw_pause = (
            pause_overrides[entity_id]
            if pause_overrides and entity_id in pause_overrides
            else variant.get("pause")
        )
        resolved_pause = None
        pause_jitter_applied_ticks = 0
        if raw_pause is not None:
            jitter_ticks = int(raw_pause.get("jitter_ticks", 0))
            if jitter_ticks > 0:
                pause_jitter_applied_ticks = rng.randint(-jitter_ticks, jitter_ticks)
                draw_count += 1
            start_ns = max(
                int(raw_pause["start_ns"]) + pause_jitter_applied_ticks * human_dt_ns, 0
            )
            resolved_pause = {
                "start_ns": start_ns,
                "duration_ns": int(raw_pause["duration_ns"]),
                "reason": str(raw_pause["reason"]),
            }

        raw_turn = (
            turn_overrides[entity_id]
            if turn_overrides and entity_id in turn_overrides
            else variant.get("turn")
        )
        resolved_turn = None
        if raw_turn is not None:
            resolved_turn = {
                "start_ns": int(raw_turn["start_ns"]),
                "goal_xy_m": [float(raw_turn["goal_xy_m"][0]), float(raw_turn["goal_xy_m"][1])],
                "reason": str(raw_turn["reason"]),
            }

        added_delay_ticks = int(variant.get("added_delay_ticks", 0))
        hesitation_ticks = int(variant.get("hesitation_ticks", 0))
        shoulder_yaw_offset_deg = float(variant.get("shoulder_yaw_offset_deg", 0.0))
        shoulder_yaw_offset_rad = radians(shoulder_yaw_offset_deg)
        total_delay_ticks = int(profile["delay_ticks"]) + added_delay_ticks

        behavior_profile_id = f"{config['profile_id']}:{reaction_class}:{variant_name}"
        runtime_actors[entity_id] = {
            "reaction_class_gt": reaction_class,
            "behavior_profile": behavior_profile_id,
            "profile": profile,
            "preferred_speed_mps": effective_speed,
            "group_id": case_actor["group_id"],
            "added_delay_ticks": added_delay_ticks,
            "hesitation_ticks": hesitation_ticks,
            "shoulder_yaw_offset_rad": shoulder_yaw_offset_rad,
            "pause": resolved_pause,
            "turn": resolved_turn,
        }
        if case_actor.get("route_legs"):
            # D-ENV E4: scheduled route (waypoints and departures) of the nominal trajectory.
            runtime_actors[entity_id]["route_legs"] = [
                {
                    "target_xy_m": list(leg["target_xy_m"]),
                    "depart_ns": round(leg["depart_s"] * NS_PER_SECOND / human_dt_ns)
                    * human_dt_ns,
                }
                for leg in case_actor["route_legs"]
            ]

        if reaction_class == "H3":
            reaction_delay_s = None
            reaction_delay_status = "not_applicable_h3"
        else:
            reaction_delay_s = total_delay_ticks * (human_dt_ns / NS_PER_SECOND)
            reaction_delay_status = "configured_callback_delay"

        provenance[entity_id] = {
            "entity_id": entity_id,
            "group_id": case_actor["group_id"],
            "motion_engine": backend_id,
            "behavior_profile": behavior_profile_id,
            "reaction_class_gt": reaction_class,
            "reaction_class_gt_channel": "ground_truth_only",
            "inference_feature": False,
            "variant": variant_name,
            "human_collider_mode": human_collider_mode,
            "cooperation_config_version": config["profile_id"],
            "cooperation_config_sha256": config["config_sha256"],
            "parameters": {
                "preferred_speed_mps": effective_speed,
                "base_preferred_speed_mps": float(base_speed),
                "reaction_delay_s": reaction_delay_s,
                "reaction_delay_status": reaction_delay_status,
                "total_delay_ticks": None if reaction_class == "H3" else total_delay_ticks,
                "hesitation_s": (
                    None
                    if reaction_class == "H3"
                    else hesitation_ticks * (human_dt_ns / NS_PER_SECOND)
                ),
                "shoulder_yaw_offset_rad": (
                    None if reaction_class == "H3" else shoulder_yaw_offset_rad
                ),
                "profile_parameters": {
                    **profile,
                    "lateral_forward_m": float(config["lateral_forward_m"]),
                    "release_hold_ticks": int(config["release_hold_ticks"]),
                },
                "exogenous_schedule": {
                    "pause": resolved_pause,
                    "pause_jitter_applied_ticks": pause_jitter_applied_ticks,
                    "turn": resolved_turn,
                    "seed_stream": "human_backend",
                    "seed_scope": scope,
                    "schedule_seed": schedule_seed,
                    "rng_draw_count": draw_count,
                },
                "engine_parameters": {
                    k: v
                    for k, v in engine_defaults.items()
                    if k not in ("schema_version", "id", "backend")
                },
            },
            "desired_motion_capability": deepcopy(DESIRED_MOTION_CAPABILITY[backend_id]),
        }

    cooperation_block = {
        "schema_version": 1,
        "lateral_forward_m": float(config["lateral_forward_m"]),
        "release_hold_ticks": int(config["release_hold_ticks"]),
        "actors": runtime_actors,
    }
    return cooperation_block, provenance


def resolve_noncooperative_provenance(
    case: dict[str, Any],
    *,
    preferred_speeds_mps: dict[str, float] | None = None,
) -> dict[str, dict[str, Any]]:
    """Ground-truth provenance of the scripted_noncoop control, one entry per human.

    It uses the channel and field names of ``resolve_cooperation_settings`` so offline
    labels join on ``reaction_class_gt``. Nothing is injected into the runtime: the
    backend takes no cooperation block and never reads the robot, so there is no
    schedule, delay or reaction to record.
    """
    engine_defaults = deepcopy(case["backend_configs"][NONCOOPERATIVE_ENGINE])
    provenance: dict[str, dict[str, Any]] = {}
    for actor in case["base_runtime_config"]["scenarios"]["humans"]:
        entity_id = actor["id"]
        case_actor = case["actors"][entity_id]
        base_speed = (
            preferred_speeds_mps[entity_id]
            if preferred_speeds_mps and entity_id in preferred_speeds_mps
            else case_actor["preferred_speed_mps"]
        )
        provenance[entity_id] = {
            "entity_id": entity_id,
            "group_id": case_actor["group_id"],
            "motion_engine": NONCOOPERATIVE_ENGINE,
            "behavior_profile": NONCOOPERATIVE_BEHAVIOR_PROFILE,
            "reaction_class_gt": NONCOOPERATIVE_CLASS,
            "reaction_class_gt_channel": "ground_truth_only",
            "inference_feature": False,
            "variant": "steady",
            "parameters": {
                "preferred_speed_mps": float(base_speed),
                "reaction_delay_s": None,
                "reaction_delay_status": "not_applicable_nc",
                "robot_awareness": "none",
                "engine_parameters": {
                    k: v
                    for k, v in engine_defaults.items()
                    if k not in ("schema_version", "id", "backend")
                },
            },
            "desired_motion_capability": {
                "available": False,
                "source": None,
                "frame_id": "world",
                "unit": "m/s",
                "reason": "engine_has_no_separate_desired_velocity",
            },
        }
    return provenance


def build_cooperation_runtime_config(
    case: dict[str, Any],
    *,
    backend_id: str,
    episode_seed: int,
    cooperation_block: dict[str, Any],
    duration_ns: int | None = None,
    human_visuals: str | None = None,
    terminate_on_contact: bool | None = None,
    human_collider_mode: str | None = None,
):
    """Compose a read-only runtime OmegaConf config for one cooperation episode."""
    runtime = deepcopy(case["base_runtime_config"])
    runtime["seed"] = int(episode_seed)
    runtime["humans"] = deepcopy(case["backend_configs"][backend_id])
    runtime["humans"]["cooperation"] = deepcopy(cooperation_block)
    if duration_ns is not None:
        runtime["experiments"]["duration_ns"] = int(duration_ns)
    if human_collider_mode is not None:
        runtime.setdefault("simulation", {})["human_collider_mode"] = human_collider_mode
        if human_collider_mode == "articulated" and human_visuals is None:
            human_visuals = "quaternius"
    if human_visuals is not None:
        runtime.setdefault("simulation", {})["human_visuals"] = human_visuals
    if terminate_on_contact is not None:
        runtime.setdefault("experiments", {})["terminate_on_contact"] = bool(
            terminate_on_contact
        )
    cfg = OmegaConf.create(runtime)
    OmegaConf.set_readonly(cfg, True)
    return cfg


def assert_observation_has_no_cooperation_leakage(observation: Observation) -> None:
    """Verify Observation exposes zero GT or H1-H3 cooperation labels."""
    if not isinstance(observation, Observation):
        raise TypeError("expected core Observation instance")
    for attr in dir(observation):
        if attr in FORBIDDEN_OBSERVATION_KEYS:
            raise AssertionError(f"Observation leaked forbidden attribute {attr!r}")
    for slot in observation.sensors:
        if slot.sensor_id in FORBIDDEN_OBSERVATION_KEYS:
            raise AssertionError(f"Observation leaked forbidden sensor slot {slot.sensor_id!r}")
        if slot.sample is not None and slot.sample.source in FORBIDDEN_OBSERVATION_KEYS:
            raise AssertionError(f"Observation leaked forbidden source {slot.sample.source!r}")


def _extract_desired_velocity(
    backend, backend_id: str, entity_id: str
) -> tuple[list[float] | None, str]:
    """Return (desired_velocity_world_mps, status). Never copy requested."""
    if backend_id == "orca":
        desired_map = getattr(backend, "last_desired_world", None)
        if desired_map is not None and entity_id in desired_map:
            vx, vy = desired_map[entity_id]
            return [float(vx), float(vy)], "available"
        return None, "unavailable"
    return None, "unavailable"


def summarize_actor_realism(
    trace_ticks: list[dict[str, Any]],
    entity_id: str,
    *,
    initial_xy: tuple[float, float],
    goal_xy: tuple[float, float],
    control_dt_s: float,
    human_dt_s: float,
    goal_tolerance_m: float = 0.15,
) -> dict[str, Any]:
    """Compute kinematic realism, progress, clearance, and reaction metrics."""
    positions = [initial_xy]
    exec_vels = []
    lim_vels = []
    req_vels = []
    desired_diffs = []
    threat_ns = None
    response_ns = None
    reactions: set[str] = set()
    exogenous_events: set[str] = set()
    goal_reached_s = None
    min_rh = float("inf")
    min_hw = float("inf")
    min_hh = float("inf")

    for row in trace_ticks:
        actor = row["actors"][entity_id]
        xy = (actor["pose_world_m_rad"][0], actor["pose_world_m_rad"][1])
        positions.append(xy)
        ev = tuple(actor["executed_velocity_world_mps"])
        lv = tuple(actor["limited_velocity_world_mps"])
        rv = tuple(actor["requested_velocity_world_mps"])
        exec_vels.append(ev)
        lim_vels.append(lv)
        req_vels.append(rv)
        if actor["desired_velocity_status"] == "available" and actor["desired_velocity_world_mps"] is not None:
            dv = tuple(actor["desired_velocity_world_mps"])
            desired_diffs.append(dist(dv, rv))
        evd = actor["reaction_evidence"]
        if evd is not None:
            if threat_ns is None and evd["threat_since_ns"] is not None:
                threat_ns = evd["threat_since_ns"]
            if response_ns is None and evd["response_since_ns"] is not None:
                response_ns = evd["response_since_ns"]
            if evd["closed_loop_reaction"] is not None:
                reactions.add(evd["closed_loop_reaction"])
            if evd["exogenous_scheduled_event"] is not None:
                exogenous_events.add(evd["exogenous_scheduled_event"])
        if goal_reached_s is None and dist(xy, goal_xy) <= goal_tolerance_m:
            goal_reached_s = row["end_time_ns"] / NS_PER_SECOND
        clr = row["clearance"]
        if clr["robot_human_m"] is not None:
            min_rh = min(min_rh, clr["robot_human_m"])
        if clr["human_wall_m"] is not None:
            min_hw = min(min_hw, clr["human_wall_m"])
        if clr["human_human_m"] is not None:
            min_hh = min(min_hh, clr["human_human_m"])

    exec_speeds = [hypot(*v) for v in exec_vels]
    exec_accels = [dist(a, b) / control_dt_s for a, b in pairwise(exec_vels)]
    exec_jerks = [
        abs(c - 2 * b + a) / (control_dt_s * control_dt_s)
        for a, b, c in zip(exec_speeds, exec_speeds[1:], exec_speeds[2:], strict=False)
    ]

    # Measure limited acceleration on human callback boundaries.
    callback_stride = max(1, round(human_dt_s / control_dt_s))
    callback_lim = [(0.0, 0.0), *lim_vels[::callback_stride]]
    lim_accels = [dist(a, b) / human_dt_s for a, b in pairwise(callback_lim)]

    # Lateral displacement perpendicular to the nominal start -> goal line.
    gx, gy = goal_xy[0] - initial_xy[0], goal_xy[1] - initial_xy[1]
    glen = hypot(gx, gy) or 1.0
    nx, ny = -gy / glen, gx / glen
    lateral_offsets = [
        abs((p[0] - initial_xy[0]) * nx + (p[1] - initial_xy[1]) * ny)
        for p in positions
    ]
    start_dist = dist(initial_xy, goal_xy)
    end_dist = dist(positions[-1], goal_xy)

    return {
        "speed_mps": distribution(exec_speeds),
        "executed_acceleration_mps2": distribution(exec_accels),
        "limited_callback_acceleration_mps2": distribution(lim_accels),
        "speed_jerk_mps3": distribution(exec_jerks),
        "path_length_m": sum(dist(a, b) for a, b in pairwise(positions)),
        "net_goal_progress_m": start_dist - end_dist,
        "final_goal_distance_m": end_dist,
        "goal_reached_s": goal_reached_s,
        "stall_s": sum(s < STALL_SPEED_MPS for s in exec_speeds) * control_dt_s,
        "max_lateral_offset_m": max(lateral_offsets, default=0.0),
        "min_robot_human_m": None if min_rh == float("inf") else min_rh,
        "min_human_wall_m": None if min_hw == float("inf") else min_hw,
        "min_human_human_m": None if min_hh == float("inf") else min_hh,
        "threat_onset_ns": threat_ns,
        "response_onset_ns": response_ns,
        "measured_delay_ns": (
            None
            if threat_ns is None or response_ns is None
            else response_ns - threat_ns
        ),
        "reactions_observed": sorted(reactions),
        "exogenous_events_observed": sorted(exogenous_events),
        "desired_vs_requested_max_diff_mps": (
            max(desired_diffs) if desired_diffs else None
        ),
    }


def run_cooperation_episode(
    runtime_config,
    backend_id: str,
    *,
    actor_provenance: dict[str, dict[str, Any]],
    ticks: int,
    robot_action_fn: Callable[[int, Observation], tuple[float, float, float]],
) -> dict[str, Any]:
    """Execute one native MuJoCo episode and record GT/QA cooperation evidence."""
    from narrow_nav.humans.registry import create_human_backend
    from narrow_nav.simulation.mujoco_engine import MuJoCoEngine

    backend = create_human_backend(backend_id)
    engine = MuJoCoEngine(human_backend=backend)
    try:
        engine.load(runtime_config)
        observation = engine.reset()
        assert_observation_has_no_cooperation_leakage(observation)
        reset_gt = engine.get_ground_truth()
        metadata = engine.get_metadata()

        initial_xy = {
            h.entity_id: (h.pose.x, h.pose.y) for h in reset_gt.humans
        }
        goal_xy = {
            h.entity_id: (h.goal.x, h.goal.y) for h in reset_gt.humans
        }

        trace_ticks: list[dict[str, Any]] = []
        total_contacts = 0
        total_blocked = 0
        end_reason = None

        for step_index in range(ticks):
            twist = robot_action_fn(step_index, observation)
            step = engine.step(
                RobotAction(
                    reset_gt.robot.entity_id,
                    Twist2D(*twist),
                    observation.stamp.timestamp,
                )
            )
            observation = step.observation
            assert_observation_has_no_cooperation_leakage(observation)

            intents_by_id = (
                {intent.entity_id: intent for intent in backend.behavior.last_intents}
                if getattr(backend, "behavior", None) is not None
                else {}
            )
            req_by_id = {m.entity_id: m for m in step.requested.humans}
            lim_by_id = {m.entity_id: m for m in step.limited.humans}
            exe_by_id = {m.entity_id: m for m in step.executed.humans}

            actors_tick: dict[str, Any] = {}
            for human in step.ground_truth.humans:
                aid = human.entity_id
                desired_vel, desired_status = _extract_desired_velocity(
                    backend, backend_id, aid
                )
                req = req_by_id[aid].velocity
                lim = lim_by_id[aid].velocity
                exe = exe_by_id[aid].velocity
                intent = intents_by_id.get(aid)
                evidence = (
                    {
                        "intent_goal_world_m": [float(intent.goal[0]), float(intent.goal[1])],
                        "intent_speed_mps": float(intent.speed_mps),
                        "direct_target": bool(intent.direct_target),
                        "threat_since_ns": intent.threat_since_ns,
                        "response_since_ns": intent.response_since_ns,
                        "closest_approach_s": intent.closest_approach_s,
                        "predicted_clearance_m": intent.predicted_clearance_m,
                        "closed_loop_reaction": intent.reaction,
                        "exogenous_scheduled_event": intent.scheduled_event,
                    }
                    if intent is not None
                    else None
                )
                actors_tick[aid] = {
                    "pose_world_m_rad": [human.pose.x, human.pose.y, human.pose.yaw],
                    "desired_velocity_world_mps": desired_vel,
                    "desired_velocity_status": desired_status,
                    "requested_velocity_world_mps": [req.linear_x, req.linear_y],
                    "limited_velocity_world_mps": [lim.linear_x, lim.linear_y],
                    "executed_velocity_world_mps": [exe.linear_x, exe.linear_y],
                    "reaction_evidence": evidence,
                }

            contacts = [
                {
                    "kind": c.kind,
                    "first_id": c.first_id,
                    "second_id": c.second_id,
                    "time_ns": c.time_ns,
                }
                for c in step.contacts
            ]
            total_contacts += len(contacts)
            total_blocked += step.human_motion_blocked_substeps
            trace_ticks.append(
                {
                    "step_index": step_index,
                    "start_time_ns": step.requested.stamp.timestamp.time_ns,
                    "end_time_ns": step.ground_truth.stamp.timestamp.time_ns,
                    "robot_pose_world_m_rad": [
                        step.ground_truth.robot.pose.x,
                        step.ground_truth.robot.pose.y,
                        step.ground_truth.robot.pose.yaw,
                    ],
                    "robot_executed_twist": [
                        step.executed.robot.velocity.linear_x,
                        step.executed.robot.velocity.linear_y,
                        step.executed.robot.velocity.angular_z,
                    ],
                    "actors": actors_tick,
                    "clearance": {
                        "robot_wall_m": step.clearance.robot_wall_m,
                        "robot_human_m": step.clearance.robot_human_m,
                        "human_wall_m": step.clearance.human_wall_m,
                        "human_human_m": step.clearance.human_human_m,
                    },
                    "contacts": contacts,
                    "human_motion_blocked_substeps": step.human_motion_blocked_substeps,
                }
            )
            if step.terminated or step.truncated:
                end_reason = step.end_reason
                break

        control_dt_s = metadata.timing.robot_control_dt_ns / NS_PER_SECOND
        human_dt_s = metadata.timing.human_control_dt_ns / NS_PER_SECOND
        actor_summaries = {
            aid: summarize_actor_realism(
                trace_ticks,
                aid,
                initial_xy=initial_xy[aid],
                goal_xy=goal_xy[aid],
                control_dt_s=control_dt_s,
                human_dt_s=human_dt_s,
            )
            for aid in initial_xy
        }
        return {
            "schema_version": 1,
            "channel": "ground_truth_and_qa_only",
            "episode_id": metadata.episode.episode_id,
            "episode_seed": metadata.episode.config.episode_seed,
            "motion_engine": metadata.human_backend_id,
            "motion_engine_version": metadata.human_backend_version,
            "model_sha256": metadata.model_sha256,
            "ticks_executed": len(trace_ticks),
            "end_reason": end_reason,
            "total_contacts": total_contacts,
            "total_blocked_substeps": total_blocked,
            "actor_policies": deepcopy(actor_provenance),
            "actor_summaries": actor_summaries,
            "ticks": trace_ticks,
        }
    finally:
        engine.close()


def audit_visual_vs_physical_footprint(repo_root: Path) -> dict[str, Any]:
    """Audit MuJoCo physical pedestrian collider vs proxy and Quaternius visual meshes."""
    import mujoco

    from narrow_nav.simulation.mujoco.geometry import inspect_actor_geometry
    from narrow_nav.visualization.human_animation import forward_kinematics, rotate
    from narrow_nav.visualization.human_bundle import load_character
    from narrow_nav.visualization.human_skin import bind_pose

    ped_xml = (repo_root / "sim/mujoco/models/humans/pedestrian.xml").read_text(
        encoding="utf-8"
    )
    ped_model = mujoco.MjModel.from_xml_string(ped_xml)
    collision_geom = ped_model.geom("collision")
    visual_geom = ped_model.geom("visual")
    physical_radius_m = float(collision_geom.size[0])
    physical_height_m = float(2.0 * collision_geom.size[1])
    proxy_visual_radius_m = float(visual_geom.size[0])
    proxy_visual_height_m = float(2.0 * visual_geom.size[1])

    # Measure compiled XY projection of the physical collider at multiple yaw angles.
    yaw_checks = {}
    for deg in (0, 30, 45, 90):
        rad = radians(deg)
        qw, qz = cos(rad / 2.0), sin(rad / 2.0)
        scene_xml = f"""
        <mujoco model="pedestrian_yaw_audit">
          <worldbody>
            <geom name="floor" type="box" size="5 5 0.05" pos="0 0 -0.05" group="0" contype="1" conaffinity="1"/>
            <geom name="wall_n" type="box" size="5 0.1 1.0" pos="0 2.0 1.0" group="1" contype="1" conaffinity="1"/>
            <body name="human_01" mocap="true" pos="0 0 0" quat="{qw:.12f} 0 0 {qz:.12f}">
              <geom name="collision" type="cylinder" size="{physical_radius_m} {collision_geom.size[1]}"
                    pos="0 0 {collision_geom.size[1]}" group="3" contype="8" conaffinity="2"/>
            </body>
          </worldbody>
        </mujoco>
        """
        _, measured = inspect_actor_geometry(scene_xml, (), ("human_01",))
        actor = measured["human_01"]
        yaw_checks[f"yaw_{deg}_deg"] = {
            "body_x_width_m": actor["body_x_width_m"],
            "body_y_width_m": actor["body_y_width_m"],
            "collision_primitive_count": actor["collision_primitive_count"],
        }

    # Measure Quaternius skinned mesh XY bounds in idle and walk clips via LBS.
    quaternius_audit = {}
    for bundle_name in ("casual_male", "casual_female"):
        ch = load_character(repo_root / "sim/mujoco/assets/humans" / bundle_name)
        bp, bq = bind_pose(ch)
        bq_inv = bq.copy()
        bq_inv[:, 1:] *= -1.0

        def _skin(pos, rot, character=ch, bind_p=bp, bind_q_inv=bq_inv):
            chunks = []
            for part in character.parts:
                verts = part.vertices
                out = np.zeros_like(verts)
                for bone_idx in range(len(character.parents)):
                    w = part.weights[:, bone_idx]
                    idx = np.flatnonzero(w > 0)
                    if not len(idx):
                        continue
                    local = rotate(bind_q_inv[bone_idx], verts[idx] - bind_p[bone_idx])
                    world = rotate(rot[bone_idx], local) + pos[bone_idx]
                    out[idx] += w[idx, None] * world
                chunks.append(out)
            return np.concatenate(chunks, axis=0)

        clips_report = {}
        for clip_name in ("idle", "walk"):
            clip = ch.clips[clip_name]
            x_spans, y_spans, max_radii = [], [], []
            for t in np.linspace(0.0, clip.duration, 20, endpoint=False):
                lp, lq = clip.sample(float(t))
                wp, wq = forward_kinematics(
                    lp, lq, ch.parents, ch.levels, (0.0, 0.0, 0.0), 0.0
                )
                sv = _skin(wp, wq)
                x_spans.append(float(sv[:, 0].max() - sv[:, 0].min()))
                y_spans.append(float(sv[:, 1].max() - sv[:, 1].min()))
                max_radii.append(float(np.linalg.norm(sv[:, :2], axis=1).max()))
            clips_report[clip_name] = {
                "max_x_extent_m": max(x_spans),
                "max_y_extent_m": max(y_spans),
                "max_xy_radius_m": max(max_radii),
                "overhang_beyond_physical_radius_m": max(max_radii) - physical_radius_m,
            }
        quaternius_audit[bundle_name] = {
            "identifier": ch.identifier,
            "available_clips": sorted(ch.clips.keys()),
            "has_sidestep_or_shoulder_rotate_clip": bool(
                {"sidestep", "shoulder_rotate", "slide"} & set(ch.clips.keys())
            ),
            "clips": clips_report,
        }

    return {
        "schema_version": 1,
        "physical_collider": {
            "type": "cylinder",
            "radius_m": physical_radius_m,
            "diameter_m": 2.0 * physical_radius_m,
            "height_m": physical_height_m,
            "contype": int(collision_geom.contype[0]),
            "conaffinity": int(collision_geom.conaffinity[0]),
            "yaw_checks": yaw_checks,
            "yaw_invariant": True,
        },
        "proxy_visual": {
            "type": "cylinder",
            "radius_m": proxy_visual_radius_m,
            "diameter_m": 2.0 * proxy_visual_radius_m,
            "height_m": proxy_visual_height_m,
            "contype": int(visual_geom.contype[0]),
            "conaffinity": int(visual_geom.conaffinity[0]),
        },
        "quaternius_visual": {
            "collision_enabled": False,
            "mocap_visual_only": True,
            "characters": quaternius_audit,
        },
        "step_slide_rotate_supported": False,
        "step_slide_rotate_exclusion_reason": (
            "Physical human collider is a yaw-invariant 0.500 m cylinder; root yaw "
            "tracks velocity direction without changing lateral clearance, and "
            "Quaternius assets contain only idle/walk visual-only clips."
        ),
    }
