"""D13-PROD articulated-human profile: one versioned bundle of collider mode, body-twist
rendering, wall margin and human lane rule, release exclusions and pinned animation clips.

A profile version changes whenever any of these changes, because clips move the colliders,
colliders change physics, and every earlier fingerprint stops being valid. ``apply_profile``
stamps ``simulation.human_articulation_profile`` (id, version, SHA-256 and the episode margin)
into the runtime config, so the config fingerprint of every episode carries the version.

Version 2 stored one ``orca.wall_margin_m``. From version 3 (D13-PROD addendum 2026-12-06) the
margin is per episode: the collider half-extent of the widest clip the episode can play at
its configured maximum speed, minus the human disc radius; the human lane keeps
``radius + margin + 0.001 m`` from every wall.
"""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path
from typing import Any

from narrow_nav.core.errors import ConfigurationError
from narrow_nav.evaluation.scenario_cards import fingerprint
from narrow_nav.visualization.human_animation import (
    BODY_TWIST_MODES,
    UPPER_BODY_TWIST_CHAIN,
    WALK_SPEED_THRESHOLD_MPS,
)
from narrow_nav.visualization.human_bundle import load_character

REPO_ROOT = Path(__file__).resolve().parents[3]
# Same 1 mm clearance as the cooperation controller's centre space.
LANE_CLEARANCE_EPS_M = 0.001
JUPEDSIM_WALL_RULES = ("lane_rule_only", "inset_walkable_area")


def load_profile(path: Path, *, repo_root: Path = REPO_ROOT) -> dict[str, Any]:
    """Load and verify a profile against the code and the character assets on disk."""
    from omegaconf import OmegaConf

    raw = OmegaConf.to_container(OmegaConf.load(path), resolve=True)
    if not isinstance(raw, dict) or raw.get("schema_version") != 1:
        raise ConfigurationError("articulated-human profile must have schema_version 1")
    version = raw.get("profile_version")
    if type(version) is not int or version < 1:
        raise ConfigurationError("profile_version must be a positive integer")
    sim = raw["simulation"]
    if sim["human_collider_mode"] not in ("fixed_cylinder", "articulated"):
        raise ConfigurationError("unknown human_collider_mode")
    if sim["human_body_twist_mode"] not in BODY_TWIST_MODES:
        raise ConfigurationError("unknown human_body_twist_mode")
    if sim["human_visuals"] != "quaternius":
        raise ConfigurationError("the articulated profile renders Quaternius humans")
    chain = [tuple(item) for item in raw["animation"]["upper_body_twist_chain"]]
    if chain != [tuple(item) for item in UPPER_BODY_TWIST_CHAIN]:
        raise ConfigurationError(
            f"profile twist chain {chain} differs from the code {UPPER_BODY_TWIST_CHAIN}"
        )
    pinned = raw["animation"]["clip_sha256"]
    for character, clips in pinned.items():
        actual = dict(
            load_character(repo_root / "sim/mujoco/assets/humans" / character).clip_sha256
        )
        if actual != clips:
            raise ConfigurationError(
                f"{character}: clip digests differ from the profile; bump profile_version "
                "and re-measure (clips move colliders and physics)"
            )
    if "envelope" in raw:
        _check_envelope(raw, pinned)
    else:
        margin = raw["orca"]["wall_margin_m"]
        if not isinstance(margin, (int, float)) or margin < 0:
            raise ConfigurationError("orca.wall_margin_m must be a nonnegative number")
    jupedsim = raw.get("jupedsim")
    if jupedsim is not None and jupedsim.get("wall_rule") not in JUPEDSIM_WALL_RULES:
        raise ConfigurationError(f"jupedsim.wall_rule must be one of {JUPEDSIM_WALL_RULES}")
    excluded = raw.get("cooperation", {}).get("release_excluded_variants", {})
    if not all(isinstance(k, str) and isinstance(v, str) and v for k, v in excluded.items()):
        raise ConfigurationError("release_excluded_variants maps variant names to reasons")
    sidestep = raw["animation"]["sidestep"]
    if sidestep["clip"] is not None:
        for character in pinned:
            if sidestep["clip"] not in pinned[character]:
                raise ConfigurationError(f"{character} lacks the sidestep clip {sidestep['clip']!r}")
        if sidestep["thresholds"] is None:
            raise ConfigurationError("a sidestep clip needs hysteresis thresholds")
    raw["profile_sha256"] = fingerprint({k: v for k, v in raw.items() if k != "profile_sha256"})
    return raw


def _check_envelope(raw: dict[str, Any], pinned: dict[str, Any]) -> None:
    envelope = raw["envelope"]["half_extent_max_m"]
    clips = {name for character in pinned.values() for name in character}
    if set(envelope) != clips:
        raise ConfigurationError(
            f"envelope clips {sorted(envelope)} must equal the pinned clips {sorted(clips)}"
        )
    for name, value in envelope.items():
        if not isinstance(value, (int, float)) or value <= 0:
            raise ConfigurationError(f"envelope half-extent of {name} must be positive")
    by_character = raw["envelope"].get("half_extent_by_character_m")
    if by_character is None:
        return
    # D-ENV (profile v4): per-character half-widths; their max must be the clip envelope.
    if set(by_character) != set(pinned):
        raise ConfigurationError("half_extent_by_character_m must list every pinned character")
    for name, value in envelope.items():
        widest = max(float(by_character[c][name]) for c in by_character)
        if abs(widest - float(value)) > 1e-12:
            raise ConfigurationError(
                f"half_extent_max_m[{name}] must equal the max over characters ({widest})"
            )
    from narrow_nav.simulation.world_builder import CHARACTER_CYCLE

    assignment = raw.get("character_assignment")
    if (
        assignment is None
        or assignment.get("rule") != "roster_index_mod_cycle"
        or tuple(assignment.get("cycle", ())) != CHARACTER_CYCLE
    ):
        raise ConfigurationError(
            f"character_assignment must be roster_index_mod_cycle over {CHARACTER_CYCLE}"
        )


def playable_clips(max_speed_mps: float, clip_overrides: tuple[str, ...] = ()) -> tuple[str, ...]:
    """Clips HumanVisuals can play for a human capped at ``max_speed_mps``."""
    clips = ["idle"]
    if max_speed_mps > WALK_SPEED_THRESHOLD_MPS:
        clips.append("walk")
    clips.extend(name for name in clip_overrides if name not in clips)
    return tuple(clips)


def episode_wall_margin(
    profile: dict[str, Any],
    *,
    max_speed_mps: float,
    human_radius_m: float,
    clip_overrides: tuple[str, ...] = (),
) -> float:
    """Wall margin of one episode: widest playable clip's collider half-extent minus r."""
    if "envelope" not in profile:
        return float(profile["orca"]["wall_margin_m"])
    envelope = profile["envelope"]["half_extent_max_m"]
    clips = playable_clips(max_speed_mps, clip_overrides)
    missing = [name for name in clips if name not in envelope]
    if missing:
        raise ConfigurationError(f"no measured envelope for clips {missing}")
    return max(0.0, max(float(envelope[name]) for name in clips) - float(human_radius_m))


def human_lane_from_wall(
    profile: dict[str, Any], *, max_speed_mps: float, human_radius_m: float
) -> float:
    """Distance from a wall to a human lane, spawn, waypoint or goal (D13 lane rule)."""
    margin = episode_wall_margin(
        profile, max_speed_mps=max_speed_mps, human_radius_m=human_radius_m
    )
    return float(human_radius_m) + margin + LANE_CLEARANCE_EPS_M


def counterflow_pair_spacing(profile: dict[str, Any]) -> float:
    """S_pair (D13 flow rule 2026-12-06): twice the widest walk half-extent of the profile.

    Two humans walking in opposite directions on lanes closer than this can touch arms."""
    return 2.0 * float(profile["envelope"]["half_extent_max_m"]["walk"])


def release_excluded_variants(profile: dict[str, Any]) -> dict[str, str]:
    return dict(profile.get("cooperation", {}).get("release_excluded_variants", {}))


def apply_profile(runtime_config: dict[str, Any], profile: dict[str, Any]) -> dict[str, Any]:
    """Return a copy of a resolved runtime config with the profile applied and stamped.

    ``humans.wall_margin_m`` is set for every backend: ORCA inflates its walls by it, and the
    cooperation controller of every backend keeps lateral targets and waypoints out of the
    band. JuPedSim keeps its walkable area (``jupedsim.wall_rule: lane_rule_only``).
    """
    out = deepcopy(runtime_config)
    sim = out.setdefault("simulation", {})
    for key in ("human_visuals", "human_collider_mode", "human_body_twist_mode"):
        sim[key] = profile["simulation"][key]
    human_profile = out.get("scenarios", {}).get("human_profile")
    if human_profile is None and "envelope" in profile:
        raise ConfigurationError("the episode wall margin needs scenarios.human_profile")
    margin = episode_wall_margin(
        profile,
        max_speed_mps=float(human_profile["max_speed_mps"]) if human_profile else 0.0,
        human_radius_m=float(human_profile["radius_m"]) if human_profile else 0.0,
    )
    sim["human_articulation_profile"] = {
        "profile_id": profile["profile_id"],
        "profile_version": profile["profile_version"],
        "profile_sha256": profile["profile_sha256"],
        "wall_margin_m": margin,
    }
    humans = out.get("humans")
    if humans is not None:
        humans["wall_margin_m"] = float(margin)
    return out
