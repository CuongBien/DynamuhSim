"""Native reset gate (INTEGRATE, 2026-12-08): build, compile and reset every case and family.

Qualification works on the 2D geometry of a case and replays its witness natively. A family
of the plan then runs with its own spawn jitter, sensors, appearance and the collection
runtime (``collection_runtime``). The PIPE smoke found a family whose runtime refused the
human spawn (``in_crossing_w150_v4_t019``, ``human_01.initial_pose is outside collision-free
space``): the collector compiled an MJCF that differed from the qualified 2D layout. This gate
runs the collector's own construction up to ``engine.reset`` (world build, MJCF compile, D435i
and LiDAR first frame, human backend initialisation), without running an episode:

* case level (qualify and release): every allowed backend, spawn jitter at both ends of
  its range, nominal and maximal;
* family level (plan release): every family record of a snapshot, through
  ``prepare_episode`` and the exact runtime the collector executes.

A failure is never loosened: the case is marked excluded in the next catalog, receives 0
families and is replaced in its cell by a newly qualified case.
"""

from __future__ import annotations

import hashlib
import json
import traceback
from copy import deepcopy
from pathlib import Path
from typing import Any

from omegaconf import OmegaConf

from narrow_nav.evaluation.scenario_cards import fingerprint

from .collection_runtime import resolve_collection_runtime
from .cooperation import NONCOOPERATIVE_CLASS, NONCOOPERATIVE_ENGINE

RESET_GATE_VERSION = "native_reset_v1"
# Class of a case-level cooperative reset (the qualification replay class).
CASE_LEVEL_CLASS = "H2"
JITTER_ENDS = (("nominal", 0.0), ("max_jitter", 1.0))


def case_backends(case: dict[str, Any], backends: list[str]) -> list[str]:
    """Backends a case may run in a plan: the cooperative ones it keeps, plus NC if allowed."""
    keep = [b for b in backends if b not in case.get("backend_exclusions", {})]
    if case.get("solvability", {}).get("noncooperative_allowed", True):
        keep.append(NONCOOPERATIVE_ENGINE)
    return keep


def case_reset_seed(case_id: str, backend: str, end: str) -> int:
    digest = hashlib.sha256(f"native_reset|{case_id}|{backend}|{end}".encode()).digest()
    return int.from_bytes(digest[:8], "big")


def case_runtime(case: dict[str, Any], backend: str, fraction: float, seed: int) -> dict[str, Any]:
    """Case base runtime with ``backend`` and every human jittered by ``fraction`` of its range
    (the plan draws ``U[0, 1) * spawn_jitter_m`` along ``spawn_jitter_direction``)."""
    runtime = deepcopy(case["base_runtime_config"])
    runtime["seed"] = int(seed)
    runtime["humans"] = deepcopy(case["backend_configs"][backend])
    for actor in runtime["scenarios"]["humans"]:
        entity = actor["id"]
        offset = fraction * float(case["spawn_jitter_m"][entity])
        for axis, component in enumerate(case["spawn_jitter_direction"][entity]):
            actor["initial_pose"][axis] += component * offset
    return runtime


def reset_once(runtime: dict[str, Any], *, backend: str, seed: int, appearance_seed: int | None) -> dict[str, Any]:
    """Collector construction up to the first observation; returns a JSON-safe outcome."""
    from narrow_nav.dataset.action_branching import _build_closed_loop_runtime
    from narrow_nav.dataset.collection_runner import collection_settings
    from narrow_nav.dataset.episode_archive import OBSERVATION_STREAMS

    sensors, _, mppi, _, _ = collection_settings()
    cfg = OmegaConf.create(runtime)
    cfg.sensors = sensors
    cfg.simulation.observation_sensors = list(OBSERVATION_STREAMS)
    engine = None
    try:
        rt = _build_closed_loop_runtime(
            cfg, ep_id="native_reset", mppi_cfg=mppi, mppi_seed=1, human_backend_id=backend,
            include_depth=True, appearance_seed=appearance_seed,
        )
        engine = rt.engine
        engine.load(cfg)
        engine.reset(seed=int(seed))
        truth = engine.get_ground_truth()
        poses = {h.entity_id: [h.pose.x, h.pose.y, h.pose.yaw] for h in truth.humans}
        result = {"ok": True, "human_collider_mode": rt.world.human_collider_mode, "human_poses": poses,
                  "sources_sha256": fingerprint(dict(rt.world.source_sha256))}
    except Exception as exc:  # noqa: BLE001 - every failure is evidence, the caller decides
        result = {"ok": False, "error": f"{type(exc).__name__}: {exc}",
                  "trace_tail": traceback.format_exc().strip().splitlines()[-3:]}
    if engine is not None:
        try:
            engine.close()
        except Exception as exc:  # noqa: BLE001 - a failed release is a failed reset
            result = {"ok": False, "error": f"close: {type(exc).__name__}: {exc}"}
    return result


def reset_case(case: dict[str, Any], catalog: dict[str, Any], *, repo: Path | None = None) -> dict[str, Any]:
    """Case-level gate: every allowed backend x {nominal, maximal} jitter, collection runtime."""
    from .collection_runtime import REPO_ROOT

    repo = repo or REPO_ROOT
    runs = {}
    for backend in case_backends(case, catalog["profile"]["backends"]):
        cls = NONCOOPERATIVE_CLASS if backend == NONCOOPERATIVE_ENGINE else CASE_LEVEL_CLASS
        for end, fraction in JITTER_ENDS:
            seed = case_reset_seed(case["case_id"], backend, end)
            try:
                runtime = resolve_collection_runtime(
                    case_runtime(case, backend, fraction, seed), case, backend=backend,
                    cooperation_class=cls, episode_seed=seed, catalog=catalog, repo=repo,
                )
            except Exception as exc:  # noqa: BLE001
                runs[f"{backend}|{end}"] = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
                continue
            runs[f"{backend}|{end}"] = reset_once(runtime, backend=backend, seed=seed, appearance_seed=None)
    ok = all(run["ok"] for run in runs.values())
    colliders = {run.get("human_collider_mode") for run in runs.values() if run["ok"]}
    return {
        "version": RESET_GATE_VERSION,
        "case_id": case["case_id"],
        "ok": ok and colliders <= {"articulated"},
        "runs": runs,
        "record_sha256": fingerprint(runs),
    }


def reset_family(record: dict[str, Any], catalog: dict[str, Any], *, repo: Path | None = None) -> dict[str, Any]:
    """Family-level gate: ``prepare_episode`` (fingerprint, MJCF sources, layout, lanes), then
    the collector reset of the exact record runtime with the family's appearance seed."""
    from .collection_plan import appearance_seed
    from .collection_runtime import REPO_ROOT
    from .scenarios import prepare_episode

    repo = repo or REPO_ROOT
    out = {"logical_index": record["logical_index"], "branch_family_id": record["branch_family_id"],
           "case_id": record["case_id"], "backend": record["backend"], "config_sha256": record["config_sha256"]}
    try:
        locked = prepare_episode(record, catalog, repo=repo)
    except Exception as exc:  # noqa: BLE001
        return {**out, "ok": False, "stage": "prepare_episode", "error": f"{type(exc).__name__}: {exc}"}
    runtime = OmegaConf.to_container(locked, resolve=True)
    result = reset_once(runtime, backend=record["backend"], seed=record["episode_seed"],
                        appearance_seed=appearance_seed(record["branch_family_id"]))
    result.pop("human_poses", None)
    ok = result["ok"] and result.get("human_collider_mode") == "articulated"
    return {**out, **result, "ok": ok, "stage": "reset"}


def jsonl_line(value: dict[str, Any]) -> str:
    return json.dumps(value, sort_keys=True, allow_nan=False) + "\n"
