"""Resolved runtime of one collected family: cooperation class and D13 human profile.

Plan ``p1-v7`` (INTEGRATE, 2026-12-08) stores in every record the runtime the collector
executes. Plans up to ``p1-v6`` copied the catalog ``base_runtime_config`` unchanged: proxy
visuals, the ``fixed_cylinder`` default collider, no ``humans.wall_margin_m`` and no H1-H3
cooperation block, although qualification replayed every case under the approved
articulated profile (``witness_replay.replay_sim_config``). Here the record runtime goes
through the same two steps as the qualification replay and the D-ENV natural run
(``outcome_labels.natural_sim_config``):

1. cooperative backends receive the ``cooperation_v1`` block of the family's class (H1, H2 or
   H3) with the ``steady`` variant; ``scripted_noncoop`` (NC) receives none;
2. ``apply_profile`` stamps the D13 profile: Quaternius visuals, articulated colliders,
   ``human_body_twist_mode: none``, the episode wall margin and the profile fingerprint.

The collector never chooses a collider; ``check_collection_runtime`` refuses a record whose
runtime is not this resolution.
"""

from __future__ import annotations

from copy import deepcopy
from functools import lru_cache
from pathlib import Path
from typing import Any

from narrow_nav.evaluation.scenario_cards import fingerprint

from .cooperation import (
    NONCOOPERATIVE_CLASS,
    NONCOOPERATIVE_ENGINE,
    load_cooperation_config,
    resolve_cooperation_settings,
)
from .human_articulation_profile import (
    apply_profile,
    load_profile,
    release_excluded_variants,
)

REPO_ROOT = Path(__file__).resolve().parents[3]
COOPERATION_CONFIG = "configs/dataset/cooperation_v1.yaml"
# The only variant of the natural collection run (qualification replay and D-ENV use it too).
COLLECTION_VARIANT = "steady"
RUNTIME_RESOLUTION_VERSION = "collection_runtime_v1"


@lru_cache(maxsize=4)
def _profile(path: str, repo: str) -> dict[str, Any]:
    return load_profile(Path(repo) / path, repo_root=Path(repo))


@lru_cache(maxsize=4)
def _cooperation(repo: str) -> dict[str, Any]:
    return load_cooperation_config(Path(repo) / COOPERATION_CONFIG)


def collection_runtime_pin(catalog: dict[str, Any], *, repo: Path = REPO_ROOT) -> dict[str, Any]:
    """Versioned inputs of the resolution; a plan header records it."""
    path = catalog["profile"]["human_articulation_profile"]
    profile = _profile(path, str(repo))
    cooperation = _cooperation(str(repo))
    return {
        "version": RUNTIME_RESOLUTION_VERSION,
        "human_articulation_profile": {
            "path": path,
            "profile_id": profile["profile_id"],
            "profile_version": profile["profile_version"],
            "profile_sha256": profile["profile_sha256"],
            "human_collider_mode": profile["simulation"]["human_collider_mode"],
            "human_visuals": profile["simulation"]["human_visuals"],
            "human_body_twist_mode": profile["simulation"]["human_body_twist_mode"],
            "clip_sha256": profile["animation"]["clip_sha256"],
            "release_excluded_variants": release_excluded_variants(profile),
        },
        "cooperation": {
            "path": COOPERATION_CONFIG,
            "profile_id": cooperation["profile_id"],
            "config_sha256": cooperation["config_sha256"],
            "variant": COLLECTION_VARIANT,
        },
    }


def human_asset_sources_sha256(repo: Path = REPO_ROOT) -> dict[str, str]:
    """Digests ``build_world`` adds for Quaternius humans with articulated colliders: every
    character file and every clip (``world_builder._skin_actors``), keyed by MJCF-root path."""
    from narrow_nav.simulation.world_builder import CHARACTER_CYCLE
    from narrow_nav.visualization.human_bundle import load_character

    out: dict[str, str] = {}
    for character_id in CHARACTER_CYCLE:
        relative = Path("assets/humans") / character_id
        character = load_character(repo / "sim/mujoco" / relative)
        out.update({(relative / name).as_posix(): digest for name, digest in character.source_sha256})
        out.update({(relative / "clips" / name).as_posix(): digest for name, digest in character.clip_sha256})
    return dict(sorted(out.items()))


def resolve_collection_runtime(
    runtime: dict[str, Any],
    case: dict[str, Any],
    *,
    backend: str,
    cooperation_class: str,
    episode_seed: int,
    catalog: dict[str, Any],
    repo: Path = REPO_ROOT,
) -> dict[str, Any]:
    """Return ``runtime`` (case base config, backend config, seed and spawn jitter applied)
    with the family's cooperation block and the D13 profile."""
    profile = _profile(catalog["profile"]["human_articulation_profile"], str(repo))
    out = deepcopy(runtime)
    if backend == NONCOOPERATIVE_ENGINE:
        if cooperation_class != NONCOOPERATIVE_CLASS:
            raise ValueError("scripted_noncoop runs only the NC class")
        out["humans"].pop("cooperation", None)
    else:
        if cooperation_class not in ("H1", "H2", "H3"):
            raise ValueError(f"cooperative backend {backend} needs H1-H3, got {cooperation_class}")
        block, _ = resolve_cooperation_settings(
            _cooperation(str(repo)),
            case,
            backend_id=backend,
            episode_seed=int(episode_seed),
            reaction_classes=cooperation_class,
            variants=COLLECTION_VARIANT,
            human_collider_mode=profile["simulation"]["human_collider_mode"],
            release_excluded_variants=release_excluded_variants(profile),
        )
        out["humans"]["cooperation"] = block
    return apply_profile(out, profile)


def check_collection_runtime(record: dict[str, Any], pin: dict[str, Any]) -> None:
    """Refuse a p1-v7 record whose runtime is not the pinned collection resolution."""
    runtime = record["resolved_runtime_config"]
    sim = runtime.get("simulation", {})
    want = pin["human_articulation_profile"]
    stamp = sim.get("human_articulation_profile") or {}
    problems = [
        key for key in ("human_collider_mode", "human_visuals", "human_body_twist_mode")
        if sim.get(key) != want[key]
    ]
    if stamp.get("profile_sha256") != want["profile_sha256"]:
        problems.append("profile_sha256")
    if "wall_margin_m" not in runtime.get("humans", {}):
        problems.append("humans.wall_margin_m")
    cooperative = record["backend"] != NONCOOPERATIVE_ENGINE
    block = runtime.get("humans", {}).get("cooperation")
    if cooperative != (block is not None):
        problems.append("cooperation block")
    elif block is not None:
        # The block covers exactly the moving humans of the runtime; a scene without moving
        # humans (OS_CLUTTER may have 0 crossing walkers) carries an empty block.
        roster = {h["id"] for h in runtime["scenarios"]["humans"]}
        actors = block["actors"]
        classes = {a["reaction_class_gt"] for a in actors.values()}
        variants = {a["behavior_profile"].rsplit(":", 1)[-1] for a in actors.values()}
        if set(actors) != roster:
            problems.append("cooperation roster")
        elif actors and (classes != {record["cooperation_profile_candidate"]}
                         or variants != {pin["cooperation"]["variant"]}):
            problems.append("cooperation class or variant")
    if fingerprint(runtime) != record["config_sha256"]:
        problems.append("config_sha256")
    if problems:
        raise ValueError(
            f"record {record.get('logical_index')} ({record.get('case_id')}) runtime differs from "
            f"the pinned collection resolution: {', '.join(problems)}"
        )
