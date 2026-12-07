"""D13-PROD readiness: articulated collider envelope, twist overlay checks and ORCA wall margin.

Subcommands (native runtime, ``MUJOCO_GL=egl``):

``envelope``
    For both Quaternius characters, every walk/idle/run keyframe and a 240 Hz walk sweep, pose
    the 13 articulated colliders in MuJoCo (the exact geoms of PoseDependentMotionGuard) under
    three body-yaw renderings: ``none``, ``whole_body`` (09.02R) and ``upper_body`` (D13 v2),
    at body yaw 0/30/45/60/90 deg. Reports per pose family:

    * lateral half-extent of the colliders on each side of the root (wall-side clearance the
      human needs); its maximum over the walk sweep, minus the ORCA disc radius 0.25 m, is the
      measured ORCA wall margin;
    * skin-vs-collider overhang over all keyframes (09.02R T01 metric);
    * foot sliding with the 09.02V ``FootDiagnostics`` on the skinned sole vertices while the
      root moves along +X at the ORCA cruise speed and at the H1 slow speed.

    Renders RGB (skin) and collider-overlay PNGs with the GPU (EGL) for visual inspection.

``corridors``
    Closed-loop native runs (scripted robot as in 09.02R T06) in articulated mode, ORCA with
    ``wall_margin_m`` 0 vs the measured margin, plus SFM/AVM/CSM, over several corridor widths
    and seeds: blocked guard substeps, min human-wall clearance, human progress, ms/tick.
    ``--lane-from-wall D`` instead runs the 2x2 (P1 lane vs lane D from the wall) x (margin 0
    vs measured) on the FA head-on presets; it moves the lanes for diagnosis only.

``p1sweep``
    Every case of the accepted P1 catalogue (H2 steady, scripted straight robot) for ORCA with
    and without the margin and for the JuPedSim backends; ``--collider-mode fixed_cylinder``
    gives the control run.

``rotate``
    Closed-loop H1 ``step_slide_rotate`` (09.02R T07 setup) under ``whole_body`` and
    ``upper_body`` twist, margin 0 vs measured, P1 lane vs a lane outside the margin: blocked
    substeps during the rotation, applied twist angle, lateral width, human progress.
"""

from __future__ import annotations

import argparse
import json
import platform
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from math import cos, radians, sin
from multiprocessing import get_context
from pathlib import Path
from time import perf_counter
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "src"), str(ROOT), str(ROOT / "humans")]

CHARACTERS = ("casual_male", "casual_female")
YAWS_DEG = (0.0, 30.0, 45.0, 60.0, 90.0)
ORCA_RADIUS_M = 0.25
SWEEP_HZ = 240


def _git() -> dict[str, Any]:
    head = subprocess.run(["git", "rev-parse", "HEAD"], check=False, cwd=ROOT, capture_output=True, text=True).stdout.strip()
    dirty = bool(subprocess.run(["git", "status", "--porcelain"], check=False, cwd=ROOT, capture_output=True, text=True).stdout.strip())
    return {"git_head": head, "git_dirty": dirty, "python": platform.python_version()}


# ------------------------------------------------------------------------------- envelope


class _Rig:
    """Isolated articulated human (V01 scene) whose bones are posed directly."""

    def __init__(self, character: str) -> None:
        import mujoco

        from narrow_nav.simulation.mujoco.human_geometry_diagnostics import (
            HumanGeometrySession,
        )
        from narrow_nav.visualization.human_animation import UpperBodyTwist
        from narrow_nav.visualization.human_skin import bind_pose, bone_name

        self.mujoco = mujoco
        self.session = HumanGeometrySession("V01", enable_sensors=False, collider_mode="articulated")
        self.session.set_isolated_character(character)
        self.model, self.data = self.session.model, self.session.data
        actor = self.session.skin_actors[0]
        self.actor_id = actor.actor_id
        self.ch = actor.character
        self.root_mocap = int(self.model.body_mocapid[self.model.body(self.actor_id).id])
        self.bones = np.array(
            [int(self.model.body(bone_name(self.actor_id, i)).mocapid.item()) for i in range(len(self.ch.parents))],
            dtype=np.intp,
        )
        self.twister = UpperBodyTwist(self.ch.metadata["bone_names"], self.ch.parents)
        bp, bq = bind_pose(self.ch)
        bq_inv = bq.copy()
        bq_inv[:, 1:] *= -1.0
        self.bind = (bp, bq_inv)
        self.base = (float(self.data.mocap_pos[self.root_mocap][0]), float(self.data.mocap_pos[self.root_mocap][1]))

    def pose(self, lp, lq, xy, heading, mode, yaw):
        from narrow_nav.visualization.human_animation import forward_kinematics

        h = heading + (yaw if mode == "whole_body" else 0.0)
        wp, wq = forward_kinematics(lp, lq, self.ch.parents, self.ch.levels, (xy[0], xy[1], 0.0), h)
        if mode == "upper_body":
            wp, wq = self.twister.apply(wp, wq, yaw)
        return wp, wq

    def place(self, wp, wq, xy, heading):
        self.data.mocap_pos[self.root_mocap] = (xy[0], xy[1], 0.0)
        self.data.mocap_quat[self.root_mocap] = (cos(heading / 2), 0.0, 0.0, sin(heading / 2))
        self.data.mocap_pos[self.bones] = wp
        self.data.mocap_quat[self.bones] = wq
        self.mujoco.mj_kinematics(self.model, self.data)

    def lateral(self, xy):
        w = self.session.adapter.measure_human_lateral_widths((0.0, 1.0))[self.actor_id]
        return w["max_m"] - xy[1], xy[1] - w["min_m"]

    def skin(self, wp, wq):
        from narrow_nav.simulation.mujoco.human_geometry_diagnostics import (
            _skin_character,
        )

        verts, _, _ = _skin_character(self.ch, wp, wq, bind_pos=self.bind[0], bind_quat_inv=self.bind[1])
        return verts

    def soles(self, verts):
        out, offset = [[], []], 0
        labels_by_part = dict(self.ch.foot_indices)
        for index, part in enumerate(self.ch.parts):
            n = len(part.vertices)
            labels = labels_by_part.get(index)
            if labels is not None:
                for side in (0, 1):
                    out[side].append(verts[offset : offset + n][labels == side])
            offset += n
        return [np.concatenate(s) for s in out]


def _overhang(verts, prims) -> np.ndarray:
    from tests.simulation.test_articulated_human_09_02r import (
        _signed_dist_points_to_articulated,
    )

    return np.maximum(_signed_dist_points_to_articulated(verts, prims), 0.0)


def _envelope_job(job: tuple[str, str, float]) -> dict[str, Any]:
    character, mode, yaw_deg = job
    from human_visual.diagnostics import FootDiagnostics

    from narrow_nav.visualization.human_animation import HumanAnimator

    rig = _Rig(character)
    yaw = radians(yaw_deg)
    xy0 = rig.base
    out: dict[str, Any] = {"character": character, "mode": mode, "yaw_deg": yaw_deg}

    # 1. Lateral half-extent: idle keyframes, walk keyframes and a 240 Hz walk sweep.
    for clip_name in ("idle", "walk", "run"):
        clip = rig.ch.clips[clip_name]
        left = right = 0.0
        times = (
            np.arange(0.0, clip.duration, 1.0 / SWEEP_HZ)
            if clip_name == "walk"
            else clip.times
        )
        for t in times:
            lp, lq = clip.sample(float(t))
            wp, wq = rig.pose(lp, lq, xy0, 0.0, mode, yaw)
            rig.place(wp, wq, xy0, 0.0)
            lt, rt = rig.lateral(xy0)
            left, right = max(left, lt), max(right, rt)
        out[f"{clip_name}_half_extent_left_m"] = left
        out[f"{clip_name}_half_extent_right_m"] = right
        out[f"{clip_name}_half_extent_max_m"] = max(left, right)

    # 2. Overhang of the skin outside the colliders, all keyframes of idle/walk/run.
    for clip_name in ("idle", "walk", "run"):
        clip = rig.ch.clips[clip_name]
        over = []
        for fi in range(len(clip.times)):
            wp, wq = rig.pose(clip.positions[fi], clip.rotations[fi], xy0, 0.0, mode, yaw)
            rig.place(wp, wq, xy0, 0.0)
            prims = rig.session.adapter.export_human_collider_primitives()
            over.append(_overhang(rig.skin(wp, wq), prims))
        ov = np.concatenate(over)
        out[f"{clip_name}_overhang"] = {
            "max_m": float(ov.max()),
            "p95_m": float(np.percentile(ov, 95)),
            "rmse_m": float(np.sqrt(np.mean(ov**2))),
        }

    # 3. Foot sliding while the root travels along +X (09.02V FootDiagnostics on sole vertices).
    for speed in (0.8, 0.36):
        animator = HumanAnimator({"a": rig.ch})
        diag = FootDiagnostics()
        dt = 1.0 / SWEEP_HZ
        x = xy0[0]
        for _ in range(int(4.0 * SWEEP_HZ)):
            x += speed * dt
            pose = animator.update("a", x, xy0[1], 0.0, speed, "walk", dt)
            lp, lq = animator._actors["a"].local_pose
            wp, wq = rig.pose(lp, lq, (x, xy0[1]), 0.0, mode, yaw)
            soles = rig.soles(rig.skin(wp, wq))
            for side in (0, 1):
                diag.update("a", side, soles[side], speed, dt, (x, xy0[1]), 0.0)
            del pose
        out[f"foot_sliding_{speed:.2f}mps"] = diag.summary()
    return out


def _render_twist_images(out_dir: Path) -> list[str]:
    """GPU (EGL) renders: skin only and collider overlay, walk mid-stance, three modes at 90 deg."""
    import mujoco

    from narrow_nav.simulation.mujoco.human_geometry_diagnostics import (
        configure_diagnostic_camera,
        write_png_rgb,
    )

    files = []
    out_dir.mkdir(parents=True, exist_ok=True)
    for character in CHARACTERS:
        rig = _Rig(character)
        clip = rig.ch.clips["walk"]
        lp, lq = clip.sample(0.25 * clip.duration)
        renderer = mujoco.Renderer(rig.model, 480, 640)
        for mode in ("none", "whole_body", "upper_body"):
            wp, wq = rig.pose(lp, lq, rig.base, 0.0, mode, radians(90.0))
            rig.place(wp, wq, rig.base, 0.0)
            for view in ("perspective", "top_down"):
                for layer in ("skin", "colliders"):
                    cam = mujoco.MjvCamera()
                    configure_diagnostic_camera(rig.model, cam, view, rig.base, 0.0)
                    opt = mujoco.MjvOption()
                    opt.geomgroup[3] = 1 if layer == "colliders" else 0
                    opt.geomgroup[4] = 0
                    opt.flags[mujoco.mjtVisFlag.mjVIS_SKIN] = 0 if layer == "colliders" else 1
                    renderer.update_scene(rig.data, camera=cam, scene_option=opt)
                    path = out_dir / f"{character}_walk_yaw90_{mode}_{view}_{layer}.png"
                    write_png_rgb(path, renderer.render())
                    files.append(str(path.resolve().relative_to(ROOT)))
        renderer.close()
    return files


def cmd_envelope(args: argparse.Namespace) -> dict[str, Any]:
    jobs = [(c, "none", 0.0) for c in CHARACTERS]
    jobs += [(c, m, y) for c in CHARACTERS for m in ("whole_body", "upper_body") for y in YAWS_DEG if y > 0]
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=get_context("spawn")) as pool:
        rows = list(pool.map(_envelope_job, jobs))
    straight = [r for r in rows if r["mode"] == "none"]
    walk_half = max(r["walk_half_extent_max_m"] for r in straight)
    margin = walk_half - ORCA_RADIUS_M
    images: list[str] | dict[str, str] = []
    if args.images:
        try:
            images = _render_twist_images(args.out.parent / "images")
        except Exception as exc:  # noqa: BLE001 - keep the measurements if rendering fails
            images = {"render_error": f"{type(exc).__name__}: {exc}"}
    return {
        "rows": rows,
        "orca_wall_margin": {
            "rule": "max over characters and the 240 Hz walk sweep of the collider lateral half-extent "
            "(either side of the root, body yaw 0) minus the ORCA disc radius",
            "walk_half_extent_max_m": walk_half,
            "orca_radius_m": ORCA_RADIUS_M,
            "wall_margin_m": margin,
            "per_character": {
                r["character"]: {
                    "walk_left_m": r["walk_half_extent_left_m"],
                    "walk_right_m": r["walk_half_extent_right_m"],
                    "idle_max_m": r["idle_half_extent_max_m"],
                    "run_max_m": r["run_half_extent_max_m"],
                }
                for r in straight
            },
        },
        "images": images,
    }


# ------------------------------------------------------------------------------ corridors


def _corridor_job(job: tuple) -> dict[str, Any]:
    case_id, backend, margin, twist_mode, seed, ticks = job[:6]
    # Optional diagnostic: human lanes moved to this distance from the nearest corridor wall
    # (FA head-on presets only). Not a scenario change; it isolates the P1 lane placement.
    lane_from_wall = job[6] if len(job) > 6 else None
    collider_mode = job[7] if len(job) > 7 else "articulated"
    # Optional articulated-human profile applied last (twist mode, collider, episode margin
    # for every backend); it supersedes ``margin`` and ``twist_mode``.
    profile_path = job[8] if len(job) > 8 else None
    # Optional human-backend parameter overrides (B2 wall tuning), applied last.
    backend_params = dict(job[9]) if len(job) > 9 and job[9] else {}
    from omegaconf import OmegaConf

    from narrow_nav.core.actions import RobotAction
    from narrow_nav.core.types import Twist2D
    from narrow_nav.humans.registry import create_human_backend
    from narrow_nav.simulation.lifecycle import SimulationLifecycle
    from narrow_nav.simulation.mujoco.adapter import MuJoCoAdapter
    from narrow_nav.simulation.mujoco.human_geometry_diagnostics import (
        build_case_config,
    )

    config, _, spec = build_case_config(
        case_id,
        backend_override=backend,
        enable_sensors=False,
        human_visuals="quaternius",
        collider_mode=collider_mode,
        terminate_on_contact=False,
        seed=seed,
        repo_root=ROOT,
    )
    raw = OmegaConf.to_container(config, resolve=True)
    if backend == "orca":
        raw["humans"]["wall_margin_m"] = float(margin)
    raw["simulation"]["human_body_twist_mode"] = twist_mode
    if lane_from_wall is not None:
        if spec.corridor_width_m is None or not spec.p1_case_id.startswith("fa_head_on"):
            raise ValueError("lane_from_wall applies to the FA head-on corridor presets only")
        lane = spec.corridor_width_m / 2.0 - float(lane_from_wall)
        for human in raw["scenarios"]["humans"]:
            side = 1.0 if human["initial_pose"][1] >= 0 else -1.0
            human["initial_pose"][1] = side * lane
            human["goal"][1] = side * lane
    if profile_path is not None:
        from narrow_nav.dataset.human_articulation_profile import (
            apply_profile,
            load_profile,
        )

        raw = apply_profile(raw, load_profile(ROOT / profile_path))
        margin = float(raw["humans"]["wall_margin_m"])
        twist_mode = raw["simulation"]["human_body_twist_mode"]
    for name, value in backend_params.items():
        if name not in raw["humans"]:
            raise ValueError(f"humans.{name} is not a parameter of {backend}")
        raw["humans"][name] = value
    config = OmegaConf.create(raw)
    adapter = MuJoCoAdapter(human_motion_enabled=True)
    engine = SimulationLifecycle(adapter, human_backend=create_human_backend(backend))
    engine.load(config)
    engine.reset(seed=seed)
    truth = engine.get_ground_truth()
    start_xy = {h.entity_id: (h.pose.x, h.pose.y) for h in truth.humans}
    blocked = 0
    per_human: dict[str, int] = {}
    min_wall = float("inf")
    status = "ok"
    t0 = perf_counter()
    n = 0
    try:
        for _ in range(ticks):
            # Same robot command as the 09.02R T06 benchmark (the preset's twist).
            res = engine.step(
                RobotAction(truth.robot.entity_id, Twist2D(*spec.robot_twist), truth.stamp.timestamp)
            )
            truth = res.ground_truth
            n += 1
            blocked += res.human_motion_blocked_substeps
            for human_id, count in res.human_motion_blocked_substeps_by_actor:
                per_human[human_id] = per_human.get(human_id, 0) + count
            if res.clearance is not None and res.clearance.human_wall_m is not None:
                min_wall = min(min_wall, float(res.clearance.human_wall_m))
            if res.terminated or res.truncated:
                break
    except Exception as exc:  # noqa: BLE001 - reported as infrastructure evidence
        status = f"{type(exc).__name__}: {str(exc)[:200]}"
    finally:
        engine.close()
    ms_per_tick = 1000.0 * (perf_counter() - t0) / max(n, 1)
    tolerance = float(raw["humans"].get("goal_tolerance_m", 0.1))
    goal_distance = {
        h.entity_id: float(np.hypot(h.pose.x - h.goal.x, h.pose.y - h.goal.y)) for h in truth.humans
    }
    progress = {
        h.entity_id: float(np.hypot(h.pose.x - start_xy[h.entity_id][0], h.pose.y - start_xy[h.entity_id][1]))
        for h in truth.humans
    }
    return {
        "case_id": case_id,
        "backend": backend,
        "wall_margin_m": margin,
        "twist_mode": twist_mode,
        "lane_from_wall_m": lane_from_wall,
        "collider_mode": collider_mode,
        "profile": profile_path,
        "blocked_substeps_by_actor_max": max(per_human.values(), default=0),
        "blocked_substeps_by_actor": per_human,
        "seed": seed,
        "ticks": n,
        "status": status,
        "blocked_substeps": blocked,
        "min_human_wall_m": None if min_wall == float("inf") else min_wall,
        "human_displacement_m": progress,
        "human_goal_distance_m": goal_distance,
        "human_goal_reached": {k: v <= tolerance + 0.05 for k, v in goal_distance.items()},
        "backend_params": backend_params,
        "ms_per_tick": ms_per_tick,
    }


def _p1_job(job: tuple) -> dict[str, Any]:
    """One accepted P1 case with the corridor job's measurements (H2 steady, scripted twist)."""
    p1_case_id, backend, margin, seed, ticks = job[:5]
    collider_mode = job[5] if len(job) > 5 else "articulated"
    profile_path = job[6] if len(job) > 6 else None
    backend_params = job[7] if len(job) > 7 else None
    from narrow_nav.simulation.mujoco import human_geometry_diagnostics as hgd

    key = f"P1:{p1_case_id}"
    hgd.PRESET_CASES.setdefault(
        key,
        hgd.PresetSpec(
            case_id=key,
            title=p1_case_id,
            description="D13 readiness sweep over the accepted P1 catalogue",
            p1_case_id=p1_case_id,
            backend_id=backend,
            robot_twist=(0.35, 0.0, 0.0),
            robot_action_source="scripted_constant_twist_not_mppi",
            max_ticks=ticks,
            catalog="production",
        ),
    )
    row = _corridor_job(
        (
            key, backend, margin, "upper_body", seed, ticks, None, collider_mode, profile_path,
            backend_params,
        )
    )
    row["case_id"] = p1_case_id
    return row


def cmd_p1sweep(args: argparse.Namespace) -> dict[str, Any]:
    from narrow_nav.simulation.mujoco.human_geometry_diagnostics import _get_p1_catalog

    cases = sorted(c["case_id"] for c in _get_p1_catalog(ROOT)["cases"])
    if getattr(args, "cases", None):
        unknown = set(args.cases) - set(cases)
        if unknown:
            raise SystemExit(f"unknown cases {sorted(unknown)}")
        cases = sorted(args.cases)
    jobs = []
    mode = args.collider_mode
    params = tuple(
        (name, float(value)) for name, value in (item.split("=", 1) for item in args.backend_param)
    )
    for case in cases:
        for backend in args.backends:
            if args.profile is not None:
                jobs.append(
                    (case, backend, 0.0, args.seed, args.ticks, mode, args.profile, params)
                )
                continue
            jobs.append((case, backend, 0.0, args.seed, args.ticks, mode))
            if backend == "orca":
                jobs.append((case, backend, float(args.margin), args.seed, args.ticks, mode))
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=get_context("spawn")) as pool:
        rows = list(pool.map(_p1_job, jobs))
    return {
        "margin_m": float(args.margin),
        "collider_mode": mode,
        "profile": args.profile,
        "backend_params": dict(params),
        "cases": len(cases),
        "rows": rows,
    }


def _rotate_job(job: tuple[str, str, float, float | None]) -> dict[str, Any]:
    """Closed-loop H1 step_slide_rotate (09.02R T07 setup) under one twist mode."""
    case_id, twist_mode, margin, lane_from_wall = job
    from math import hypot

    from omegaconf import OmegaConf

    from narrow_nav.core.actions import RobotAction
    from narrow_nav.core.types import Twist2D
    from narrow_nav.dataset.cooperation import (
        build_cooperation_runtime_config,
        load_cooperation_config,
        resolve_cooperation_settings,
    )
    from narrow_nav.humans.registry import create_human_backend
    from narrow_nav.simulation.lifecycle import SimulationLifecycle
    from narrow_nav.simulation.mujoco.adapter import MuJoCoAdapter

    catalog = json.loads((ROOT / "runs/task_09_01_local/catalog.json").read_text("utf-8"))
    case = next(c for c in catalog["cases"] if c["case_id"] == case_id)
    block, _ = resolve_cooperation_settings(
        load_cooperation_config(ROOT / "configs/dataset/cooperation_v1.yaml"),
        case,
        backend_id="orca",
        episode_seed=90299,
        reaction_classes="H1",
        variants="step_slide_rotate",
        human_collider_mode="articulated",
    )
    rt = build_cooperation_runtime_config(
        case,
        backend_id="orca",
        episode_seed=90299,
        cooperation_block=block,
        terminate_on_contact=False,
        human_collider_mode="articulated",
    )
    raw = OmegaConf.to_container(rt, resolve=True)
    raw["simulation"]["human_body_twist_mode"] = twist_mode
    raw["humans"]["wall_margin_m"] = float(margin)
    if lane_from_wall is not None:
        half = float(raw["worlds"]["width_m"]) / 2.0
        for human in raw["scenarios"]["humans"]:
            side = 1.0 if human["initial_pose"][1] >= 0 else -1.0
            human["initial_pose"][1] = side * (half - lane_from_wall)
            human["goal"][1] = side * (half - lane_from_wall)
    backend = create_human_backend("orca")
    adapter = MuJoCoAdapter(human_motion_enabled=True)
    engine = SimulationLifecycle(adapter, human_backend=backend)
    engine.load(OmegaConf.create(raw))
    engine.reset(seed=90299)
    start = {h.entity_id: (h.pose.x, h.pose.y) for h in engine.get_ground_truth().humans}
    out: dict[str, Any] = {
        "case_id": case_id,
        "twist_mode": twist_mode,
        "wall_margin_m": margin,
        "lane_from_wall_m": lane_from_wall,
        "rotated_ticks": 0,
        "blocked_substeps": 0,
        "blocked_substeps_in_rotation": 0,
        "max_twist_rad": 0.0,
        "yaw_offset_rad": None,
        "status": "ok",
    }
    widths = []
    try:
        for _ in range(90):
            truth = engine.get_ground_truth()
            res = engine.step(
                RobotAction(truth.robot.entity_id, Twist2D(0.35, 0.0, 0.0), truth.stamp.timestamp)
            )
            out["blocked_substeps"] += res.human_motion_blocked_substeps
            intents = backend.behavior.last_intents if backend.behavior is not None else ()
            if intents and intents[0].reaction == "step_slide_rotate":
                out["rotated_ticks"] += 1
                out["blocked_substeps_in_rotation"] += res.human_motion_blocked_substeps
                out["yaw_offset_rad"] = adapter._human_yaw_offsets.get("human_01")
                out["max_twist_rad"] = max(
                    out["max_twist_rad"], abs(adapter._visuals.twist_angle("human_01"))
                )
                widths.append(adapter.measure_human_lateral_widths((0.0, 1.0))["human_01"]["width_m"])
            if res.terminated or res.truncated:
                break
        final = engine.get_ground_truth()
        out["human_displacement_m"] = {
            h.entity_id: float(hypot(h.pose.x - start[h.entity_id][0], h.pose.y - start[h.entity_id][1]))
            for h in final.humans
        }
    except Exception as exc:  # noqa: BLE001 - reported as evidence
        out["status"] = f"{type(exc).__name__}: {str(exc)[:200]}"
    finally:
        engine.close()
    out["min_lateral_width_in_rotation_m"] = min(widths) if widths else None
    return out


def cmd_rotate(args: argparse.Namespace) -> dict[str, Any]:
    margin = float(args.margin)
    lane = 0.25 + margin + 0.001  # cooperation centre-space rule: r + margin + 1 mm
    jobs = [
        (args.case, mode, m, ln)
        for mode in ("whole_body", "upper_body")
        for m in (0.0, margin)
        for ln in (None, lane)
    ]
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=get_context("spawn")) as pool:
        rows = list(pool.map(_rotate_job, jobs))
    return {"margin_m": margin, "lane_from_wall_m": lane, "rows": rows}


def _tune_score(rows: list[dict[str, Any]]) -> dict[str, Any]:
    ok = [r for r in rows if r["status"] == "ok"]
    displacement = [v for r in ok for v in r["human_displacement_m"].values()]
    return {
        "runs": len(rows),
        "failed_runs": len(rows) - len(ok),
        "blocked_substeps": sum(r["blocked_substeps"] for r in ok),
        "median_human_displacement_m": float(np.median(displacement)) if displacement else 0.0,
        "reached": sorted(
            f"{r['case_id']}/{h}" for r in ok for h, done in r["human_goal_reached"].items() if done
        ),
    }


def _tune_criteria(candidate: dict[str, Any], baseline: dict[str, Any]) -> dict[str, Any]:
    lost = sorted(set(baseline["reached"]) - set(candidate["reached"]))
    c1 = candidate["blocked_substeps"] <= 0.5 * baseline["blocked_substeps"]
    c2 = (not lost) and (
        candidate["median_human_displacement_m"] >= 0.9 * baseline["median_human_displacement_m"]
    )
    c3 = candidate["failed_runs"] <= baseline["failed_runs"]
    return {"c1_blocked_half": c1, "c2_goals_and_progress": c2, "c3_no_new_failures": c3,
            "lost_goals": lost}


def cmd_walltune(args: argparse.Namespace) -> dict[str, Any]:
    """B2 (2026-12-06): sweep one JuPedSim wall parameter upward from its current value; the
    first value is the baseline. Stops at the smallest value meeting criteria (1)-(3);
    criterion (4) (09.02 qualification) is run separately for the chosen value."""
    count = round((args.stop - args.start) / args.step) + 1
    values = [round(args.start + i * args.step, 6) for i in range(count)]
    results = []
    baseline = None
    chosen = None
    for value in values:
        sweep = argparse.Namespace(
            margin=0.0, workers=args.workers, ticks=args.ticks, seed=args.seed,
            collider_mode="articulated", backends=[args.backend], profile=args.profile,
            backend_param=[f"{args.param}={value}"],
        )
        rows = cmd_p1sweep(sweep)["rows"]
        score = _tune_score(rows)
        if baseline is None:
            baseline = score
        criteria = _tune_criteria(score, baseline)
        results.append({"value": value, **{k: v for k, v in score.items() if k != "reached"},
                        "reached_count": len(score["reached"]), **criteria, "rows": rows})
        print(json.dumps({"value": value, "blocked": score["blocked_substeps"],
                          "failed": score["failed_runs"], **criteria}), flush=True)
        if value != values[0] and all(
            criteria[k] for k in ("c1_blocked_half", "c2_goals_and_progress", "c3_no_new_failures")
        ):
            chosen = value
            break
    return {"backend": args.backend, "param": args.param, "values": values,
            "baseline_value": values[0], "chosen_c1_c3": chosen, "results": results}


def cmd_corridors(args: argparse.Namespace) -> dict[str, Any]:
    margin = float(args.margin)
    cases = ("V03", "V04", "V05", "V06") if not args.cases else tuple(args.cases)
    jobs: list[tuple] = []
    if args.lane_from_wall is not None:
        # 2x2 lane placement x ORCA margin on the FA head-on corridors.
        for case in cases:
            for lane in (None, float(args.lane_from_wall)):
                for m in (0.0, margin):
                    jobs.append((case, "orca", m, "upper_body", args.seeds[0], args.ticks, lane))
        with ProcessPoolExecutor(max_workers=args.workers, mp_context=get_context("spawn")) as pool:
            rows = list(pool.map(_corridor_job, jobs))
        return {"margin_m": margin, "lane_from_wall_m": float(args.lane_from_wall), "rows": rows}
    for case in cases:
        for seed in args.seeds:
            # whole_body/0 reproduces the 09.02R baseline; upper_body isolates the twist;
            # upper_body/margin is the proposed profile.
            jobs.append((case, "orca", 0.0, "whole_body", seed, args.ticks))
            jobs.append((case, "orca", 0.0, "upper_body", seed, args.ticks))
            jobs.append((case, "orca", margin, "upper_body", seed, args.ticks))
            jobs.append((case, "orca", margin, "whole_body", seed, args.ticks))
            for backend in ("sfm_jupedsim", "avm_jupedsim", "csm_jupedsim"):
                jobs.append((case, backend, 0.0, "upper_body", seed, args.ticks))
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=get_context("spawn")) as pool:
        rows = list(pool.map(_corridor_job, jobs))
    return {"margin_m": margin, "rows": rows}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = parser.add_subparsers(dest="cmd", required=True)
    env = sub.add_parser("envelope")
    env.add_argument("--out", type=Path, required=True)
    env.add_argument("--workers", type=int, default=12)
    env.add_argument("--images", action="store_true")
    cor = sub.add_parser("corridors")
    cor.add_argument("--out", type=Path, required=True)
    cor.add_argument("--margin", type=float, required=True)
    cor.add_argument("--workers", type=int, default=12)
    cor.add_argument("--ticks", type=int, default=100)
    cor.add_argument("--seeds", type=int, nargs="+", default=[90260])
    cor.add_argument("--cases", nargs="*")
    cor.add_argument("--lane-from-wall", type=float, default=None)
    sweep = sub.add_parser("p1sweep")
    sweep.add_argument("--out", type=Path, required=True)
    sweep.add_argument("--margin", type=float, required=True)
    sweep.add_argument("--workers", type=int, default=12)
    sweep.add_argument("--ticks", type=int, default=200)
    sweep.add_argument("--seed", type=int, default=90260)
    sweep.add_argument("--collider-mode", default="articulated")
    sweep.add_argument("--profile", default=None, help="articulated-human profile (repo path)")
    sweep.add_argument(
        "--backend-param", action="append", default=[], metavar="NAME=VALUE",
        help="human-backend parameter override (float), applied after the profile",
    )
    sweep.add_argument(
        "--backends", nargs="+", default=["orca", "sfm_jupedsim", "avm_jupedsim", "csm_jupedsim"]
    )
    sweep.add_argument("--cases", nargs="*", default=None, help="restrict to these P1 case IDs")
    rot = sub.add_parser("rotate")
    rot.add_argument("--out", type=Path, required=True)
    rot.add_argument("--margin", type=float, required=True)
    rot.add_argument("--case", default="fa_head_on_w120")
    rot.add_argument("--workers", type=int, default=8)
    tune = sub.add_parser("walltune")
    tune.add_argument("--out", type=Path, required=True)
    tune.add_argument("--backend", required=True)
    tune.add_argument("--param", required=True)
    tune.add_argument("--start", type=float, required=True)
    tune.add_argument("--stop", type=float, required=True)
    tune.add_argument("--step", type=float, required=True)
    tune.add_argument("--profile", default="configs/dataset/d13_articulated_v4.yaml")
    tune.add_argument("--workers", type=int, default=12)
    tune.add_argument("--ticks", type=int, default=200)
    tune.add_argument("--seed", type=int, default=90260)
    args = parser.parse_args(argv)
    if args.out.exists():
        raise SystemExit(f"{args.out} exists; refusing to overwrite")
    started = perf_counter()
    commands = {
        "envelope": cmd_envelope,
        "corridors": cmd_corridors,
        "p1sweep": cmd_p1sweep,
        "rotate": cmd_rotate,
        "walltune": cmd_walltune,
    }
    payload = commands[args.cmd](args)
    payload["provenance"] = {**_git(), "wall_s": round(perf_counter() - started, 1), "argv": sys.argv[1:]}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=1, sort_keys=True), encoding="utf-8")
    print(json.dumps({k: v for k, v in payload.items() if k != "rows"}, indent=1)[:4000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
