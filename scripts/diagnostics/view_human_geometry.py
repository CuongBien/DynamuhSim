"""TASK 09.02V — Interactive Human Visual–Collision Diagnostic Viewer & Offscreen Exporter.

Interactive desktop usage (Ubuntu Local):
    env -u PYTHONPATH /tmp/narrow_nav_0900/native/bin/python \\
        scripts/diagnostics/view_human_geometry.py --case V01

Offscreen diagnostic export (headless EGL/OSMesa):
    env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \\
        /tmp/narrow_nav_0900/native/bin/python \\
        scripts/diagnostics/view_human_geometry.py --offscreen --export-all \\
        --output-dir runs/task_09_02v_local
"""

from __future__ import annotations

import argparse
from math import degrees
from pathlib import Path
from time import perf_counter
from typing import Any

import mujoco
import numpy as np

from narrow_nav.core.types import NS_PER_SECOND
from narrow_nav.simulation.mujoco.depth_camera import DepthCamera
from narrow_nav.simulation.mujoco.human_geometry_diagnostics import (
    ALL_VIEW_MODES,
    CAMERA_PRESETS,
    DIAGNOSTIC_YAW_DEGS,
    NATIVE_BACKENDS,
    PRESET_CASES,
    REPO_ROOT,
    VIEW_MODES,
    DiagnosticMeasurement,
    HumanGeometrySession,
    analyze_character_envelopes,
    configure_diagnostic_camera,
    configure_view_option,
    inject_diagnostic_overlays,
    render_offscreen_frame,
    write_json,
    write_measurements_csv,
    write_png_rgb,
)

CONTROLS_TEXT = """
=== TASK 09.02V / 09.02R Interactive Human Visual-Collision Diagnostic Viewer ===
Controls:
  Space       : Pause / Resume simulation
  . or N      : Single-step simulation (1 tick)
  R           : Reset current scenario
  [ / ]       : Slow-motion / speed-up playback (0.1x, 0.25x, 0.5x, 1.0x)
  1..6        : View Mode: 1=Visual | 2=Active Collider | 3=Overlay | 4=Baseline A Cyl | 5=Articulated B | 6=Compare A vs B
  T           : Toggle Collider Mode: fixed_cylinder (Baseline A) <-> articulated (Proposed B)
  C           : Cycle Camera: Perspective -> Side View -> Top-down (View 4)
  P           : Toggle physical footprint & collider overlay
  F           : Toggle visual projected footprint & clip envelope overlay
  L           : Toggle 3D LiDAR 360 rays
  D           : Toggle Depth & RGB diagnostic panel (View 5)
  B           : Toggle BEV & 2D LiDAR diagnostic panel (View 5)
  M           : Toggle human model: casual_male <-> casual_female (V01/V02)
  A           : Cycle animation: idle -> walk -> run -> sidestep (V01/V02)
  Y           : Cycle Shoulder/Body Yaw Override: 0 -> 30 -> 45 -> 60 -> 90 deg (V01/V02)
  K           : Jump/replay exact peak visual overhang keyframe (V01/V02)
  F1..F7      : Switch preset scenario V01..V07
  S           : Save synchronized screenshot PNG + JSON measurement snapshot
  H           : Toggle on-screen help HUD
  Mouse       : Left-drag rotate | Right-drag pan | Scroll zoom
  Esc         : Quit viewer
=================================================================================
""".strip()

HELP_OVERLAY = (
    "Space / . / R\n[ / ]\n1..6 / T\nC\nP / F / L\nD / B\nM / A / Y / K\nF1..F7\nS / H / Esc",
    (
        "pause / step / reset\nslow-motion scale\nview mode / toggle A<->B collider\n"
        "Perspective / Side / Top-down\nphys footprint / vis footprint / LiDAR\n"
        "Depth+RGB panel / BEV+LiDAR panel\nmale-female / anim+sidestep / yaw / peak\n"
        "switch preset V01..V07\nsave PNG / help / quit"
    ),
)

SPEED_STEPS = (0.1, 0.25, 0.5, 1.0)


def _resize_rgb_flat(image: np.ndarray, width: int, height: int) -> np.ndarray:
    rows = (np.arange(height) * image.shape[0]) // height
    cols = (np.arange(width) * image.shape[1]) // width
    return image[rows[:, None], cols[None, :]].ravel()


class InteractiveHumanDiagnosticViewer:
    """GLFW + native MuJoCo interactive diagnostic viewer (Views 1-5 & full controls)."""

    def __init__(
        self,
        case_id: str,
        *,
        backend: str | None,
        character: str,
        animation: str,
        yaw_deg: float | None,
        view_mode: str,
        camera_preset: str,
        output_dir: Path,
        terminate_on_contact: bool,
        collider_mode: str = "fixed_cylinder",
    ) -> None:
        import glfw

        self.glfw = glfw
        self.output_dir = output_dir
        self.backend = backend
        self.collider_mode = collider_mode
        self.terminate_on_contact = terminate_on_contact
        self.view_mode_idx = ALL_VIEW_MODES.index(view_mode)
        self.camera_idx = CAMERA_PRESETS.index(camera_preset)
        self.speed_idx = len(SPEED_STEPS) - 1
        self.paused = case_id in ("V01", "V02")
        self.show_help = True
        self.show_physical = True
        self.show_visual = True
        self.show_lidar = True
        self.show_depth_panel = True
        self.show_bev_panel = True
        self.yaw_cycle_idx = 0
        self._buttons: set[int] = set()
        self._shot_counter = 0

        if not glfw.init():
            raise RuntimeError(
                "GLFW initialization failed; run on an Ubuntu desktop session with DISPLAY/WAYLAND_DISPLAY, "
                "or pass --offscreen with MUJOCO_GL=egl for headless export."
            )
        glfw.window_hint(glfw.SAMPLES, 4)
        self.window = glfw.create_window(
            1600, 900, f"NarrowNav 09.02V Diagnostic Viewer - {case_id}", None, None
        )
        if not self.window:
            glfw.terminate()
            raise RuntimeError("Could not create GLFW diagnostic window")
        glfw.make_context_current(self.window)
        glfw.swap_interval(1)

        self.session: HumanGeometrySession | None = None
        self.context: mujoco.MjrContext | None = None
        self.scene: mujoco.MjvScene | None = None
        self.depth_camera: DepthCamera | None = None
        self.option = mujoco.MjvOption()
        self.camera = mujoco.MjvCamera()

        self._load_case(case_id, character=character, animation=animation, yaw_deg=yaw_deg)

        self._cursor = glfw.get_cursor_pos(self.window)
        glfw.set_key_callback(self.window, self._on_key)
        glfw.set_mouse_button_callback(self.window, self._on_button)
        glfw.set_cursor_pos_callback(self.window, self._on_cursor)
        glfw.set_scroll_callback(self.window, self._on_scroll)

    def _load_case(
        self,
        case_id: str,
        *,
        character: str = "casual_male",
        animation: str = "walk",
        yaw_deg: float | None = None,
    ) -> None:
        if self.session is not None:
            self.session.close()
        if self.context is not None:
            self.context.free()
            self.context = None

        self.session = HumanGeometrySession(
            case_id,
            backend_override=self.backend,
            enable_sensors=True,
            human_visuals="quaternius",
            collider_mode=self.collider_mode,
            terminate_on_contact=self.terminate_on_contact,
        )
        if self.session.spec.isolated_human:
            self.session.active_animation_name = animation
            self.session.diagnostic_yaw_override_deg = yaw_deg
            if character != "casual_male":
                self.session.set_isolated_character(character)
            else:
                self.session.reset()
        else:
            self.session.reset()

        model = self.session.model
        model.vis.headlight.active = 1
        model.vis.headlight.ambient[:] = (0.65, 0.65, 0.65)
        model.vis.headlight.diffuse[:] = (0.55, 0.55, 0.55)
        self.context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_150)
        self.session.adapter.use_viewer_context(self.context)
        self.scene = mujoco.MjvScene(model, maxgeom=max(12_000, 2 * model.ngeom + 512))
        truth = self.session.engine.get_ground_truth()
        self.depth_camera = DepthCamera(model, f"{truth.robot.entity_id}/depth_camera")
        self._apply_camera_preset()
        self.glfw.set_window_title(
            self.window,
            f"NarrowNav 09.02V/R [{self.collider_mode}] - {case_id}: {self.session.spec.title}",
        )

    def _apply_camera_preset(self) -> None:
        assert self.session is not None
        _, overlays = self.session.current_measurements_and_overlays()
        truth = self.session.engine.get_ground_truth()
        if overlays:
            target = (overlays[0]["pose"][0], overlays[0]["pose"][1])
            yaw = overlays[0]["pose"][2]
        else:
            target = (truth.robot.pose.x, truth.robot.pose.y)
            yaw = truth.robot.pose.yaw
        configure_diagnostic_camera(
            self.session.model,
            self.camera,
            CAMERA_PRESETS[self.camera_idx],
            target,
            yaw,
            corridor_width_m=self.session.spec.corridor_width_m,
        )

    def _on_key(self, window, key: int, scancode: int, action: int, mods: int) -> None:
        glfw = self.glfw
        if action != glfw.PRESS:
            return
        assert self.session is not None
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif key == glfw.KEY_SPACE:
            self.paused = not self.paused
        elif key in (glfw.KEY_PERIOD, glfw.KEY_N):
            self.paused = True
            self.session.step()
        elif key == glfw.KEY_R:
            self.session.reset()
        elif key == glfw.KEY_LEFT_BRACKET:
            self.speed_idx = max(0, self.speed_idx - 1)
        elif key == glfw.KEY_RIGHT_BRACKET:
            self.speed_idx = min(len(SPEED_STEPS) - 1, self.speed_idx + 1)
        elif key == glfw.KEY_1:
            self.view_mode_idx = 0
        elif key == glfw.KEY_2:
            self.view_mode_idx = 1
        elif key == glfw.KEY_3:
            self.view_mode_idx = 2
        elif key == glfw.KEY_4:
            self.view_mode_idx = 3
        elif key == glfw.KEY_5:
            self.view_mode_idx = 4
        elif key == glfw.KEY_6:
            self.view_mode_idx = 5
        elif key == glfw.KEY_T:
            self.collider_mode = (
                "articulated"
                if self.collider_mode == "fixed_cylinder"
                else "fixed_cylinder"
            )
            self._load_case(
                self.session.case_id,
                character=self.session.active_character_name,
                animation=self.session.active_animation_name,
                yaw_deg=self.session.diagnostic_yaw_override_deg,
            )
        elif key == glfw.KEY_C:
            self.camera_idx = (self.camera_idx + 1) % len(CAMERA_PRESETS)
            self._apply_camera_preset()
        elif key == glfw.KEY_P:
            self.show_physical = not self.show_physical
        elif key == glfw.KEY_F:
            self.show_visual = not self.show_visual
        elif key == glfw.KEY_L:
            self.show_lidar = not self.show_lidar
        elif key == glfw.KEY_D:
            self.show_depth_panel = not self.show_depth_panel
        elif key == glfw.KEY_B:
            self.show_bev_panel = not self.show_bev_panel
        elif key == glfw.KEY_H:
            self.show_help = not self.show_help
        elif key == glfw.KEY_M and self.session.spec.isolated_human:
            nxt = (
                "casual_female"
                if self.session.active_character_name == "casual_male"
                else "casual_male"
            )
            self.session.set_isolated_character(nxt)
            if self.context is not None:
                self.context.free()
            self.context = mujoco.MjrContext(
                self.session.model, mujoco.mjtFontScale.mjFONTSCALE_150
            )
            self.session.adapter.use_viewer_context(self.context)
            self.scene = mujoco.MjvScene(
                self.session.model, maxgeom=max(12_000, 2 * self.session.model.ngeom + 512)
            )
            truth = self.session.engine.get_ground_truth()
            self.depth_camera = DepthCamera(
                self.session.model, f"{truth.robot.entity_id}/depth_camera"
            )
        elif key == glfw.KEY_A and self.session.spec.isolated_human:
            order = ("idle", "walk", "run", "sidestep")
            cur = (
                order.index(self.session.active_animation_name)
                if self.session.active_animation_name in order
                else 0
            )
            self.session.active_animation_name = order[(cur + 1) % len(order)]
            self.session.manual_clip_frame = None
            self.session.apply_isolated_pose()
        elif key == glfw.KEY_Y and self.session.spec.isolated_human:
            self.yaw_cycle_idx = (self.yaw_cycle_idx + 1) % len(DIAGNOSTIC_YAW_DEGS)
            self.session.diagnostic_yaw_override_deg = DIAGNOSTIC_YAW_DEGS[
                self.yaw_cycle_idx
            ]
            self.session.apply_isolated_pose()
        elif key == glfw.KEY_K and self.session.spec.isolated_human:
            self.paused = True
            fi = self.session.jump_to_peak_overhang_frame()
            print(f"[09.02V] Jumped to peak overhang keyframe #{fi}", flush=True)
        elif key == glfw.KEY_S:
            self._save_snapshot()
        elif glfw.KEY_F1 <= key <= glfw.KEY_F7:
            idx = key - glfw.KEY_F1 + 1
            self._load_case(f"V0{idx}")

    def _on_button(self, window, button: int, action: int, mods: int) -> None:
        glfw = self.glfw
        if action == glfw.RELEASE:
            self._buttons.discard(button)
        elif action == glfw.PRESS:
            self._buttons.add(button)

    def _on_cursor(self, window, x: float, y: float) -> None:
        glfw = self.glfw
        dx, dy = x - self._cursor[0], y - self._cursor[1]
        self._cursor = (x, y)
        if not self._buttons or self.session is None:
            return
        if glfw.MOUSE_BUTTON_RIGHT in self._buttons:
            act = mujoco.mjtMouse.mjMOUSE_MOVE_V
        elif glfw.MOUSE_BUTTON_LEFT in self._buttons:
            act = mujoco.mjtMouse.mjMOUSE_ROTATE_V
        else:
            act = mujoco.mjtMouse.mjMOUSE_ZOOM
        height = max(1, glfw.get_window_size(window)[1])
        mujoco.mjv_moveCamera(
            self.session.model, act, dx / height, dy / height, self.camera
        )

    def _on_scroll(self, window, x_off: float, y_off: float) -> None:
        if self.session is None:
            return
        mujoco.mjv_moveCamera(
            self.session.model, mujoco.mjtMouse.mjMOUSE_ZOOM, 0.0, 0.05 * y_off, self.camera
        )

    def _save_snapshot(self) -> None:
        assert self.session is not None and self.context is not None and self.depth_camera is not None
        self._shot_counter += 1
        width, height = self.glfw.get_framebuffer_size(self.window)
        rgb_bu = np.empty((height, width, 3), dtype=np.uint8)
        mujoco.mjr_readPixels(rgb_bu, None, mujoco.MjrRect(0, 0, width, height), self.context)
        stem = f"{self.session.case_id}_shot_{self._shot_counter:03d}"
        png_path = self.output_dir / "screenshots" / f"{stem}.png"
        json_path = self.output_dir / "screenshots" / f"{stem}.json"
        write_png_rgb(png_path, rgb_bu[::-1])
        meas, _ = self.session.current_measurements_and_overlays()
        write_json(json_path, {"measurements": [m.to_flat_dict() for m in meas]})
        print(f"[09.02V] Saved snapshot: {png_path}", flush=True)

    def _hud_text(self, measurements: list[DiagnosticMeasurement]) -> tuple[str, str]:
        assert self.session is not None
        view_name = ALL_VIEW_MODES[self.view_mode_idx]
        cam_name = CAMERA_PRESETS[self.camera_idx]
        spd = SPEED_STEPS[self.speed_idx]
        m = measurements[0] if measurements else None
        labels = [
            "Case / Backend",
            "Collider Mode",
            "Robot action",
            "View / Camera",
            "Playback",
        ]
        values = [
            f"{self.session.case_id} ({self.session.backend_id or 'isolated'})",
            self.collider_mode,
            self.session.spec.robot_action_source,
            f"{view_name} / {cam_name}",
            f"{'PAUSED' if self.paused else 'RUNNING'} ({spd:.2f}x)",
        ]
        if m is not None:
            labels.extend(
                [
                    "Actor / Anim",
                    "Collider",
                    "Visual X / Y (lat)",
                    "Max XY r / Clip env",
                    "Visual overhang",
                    "Peak bone / part",
                    "Phys / Vis clr",
                    "Contact / Wall ov",
                ]
            )
            yaw_tag = (
                f" [DIAGNOSTIC_YAW_OVERRIDE {m.diagnostic_yaw_override_deg:.0f} deg]"
                if m.diagnostic_yaw_override_deg is not None
                else ""
            )
            phys_s = (
                "-"
                if m.robot_human_physical_clearance_m is None
                else f"{m.robot_human_physical_clearance_m:+.3f} m"
            )
            vis_s = (
                "-"
                if m.robot_human_visual_clearance_m is None
                else f"{m.robot_human_visual_clearance_m:+.3f} m"
            )
            values.extend(
                [
                    f"{m.character_id} {m.animation_name} f#{m.animation_frame} ({m.animation_phase:.2f}){yaw_tag}",
                    f"r={m.collider_radius_m:.2f}m d={m.collider_width_m:.2f}m yaw={degrees(m.human_yaw_rad):+.1f} deg",
                    f"X={m.visual_width_x_m:.3f}m  Y={m.visual_lateral_width_m:.3f}m",
                    f"{m.visual_max_xy_radius_m:.4f}m / env={m.clip_envelope_max_xy_radius_m:.4f}m",
                    f"{m.visual_overhang_m:+.4f}m beyond r={m.collider_radius_m:.2f}m",
                    f"{m.peak_overhang_bone} ({m.peak_overhang_part})",
                    f"phys={phys_s}  vis={vis_s}",
                    f"contact={m.robot_human_contact}  vis_wall={m.visual_wall_overlap}  phys_wall={m.physical_wall_overlap}",
                ]
            )
        return "\n".join(labels), "\n".join(values)

    def _render(self) -> None:
        assert self.session is not None and self.context is not None and self.scene is not None and self.depth_camera is not None
        width, height = self.glfw.get_framebuffer_size(self.window)
        if width <= 0 or height <= 0:
            return
        measurements, overlays = self.session.current_measurements_and_overlays()
        bundle = self.session.synchronized_sensor_and_bev_bundle(
            self.context, self.depth_camera
        )
        truth = self.session.engine.get_ground_truth()
        view_mode = ALL_VIEW_MODES[self.view_mode_idx]
        configure_view_option(self.option, view_mode, collider_mode=self.collider_mode)
        mujoco.mjv_updateScene(
            self.session.model,
            self.session.data,
            self.option,
            None,
            self.camera,
            mujoco.mjtCatBit.mjCAT_ALL,
            self.scene,
        )
        inject_diagnostic_overlays(
            self.scene,
            view_mode=view_mode,
            robot_pose=(truth.robot.pose.x, truth.robot.pose.y, truth.robot.pose.yaw),
            robot_radius_m=float(self.session.config.robots.radius_m),
            actors_overlay=overlays,
            collider_mode=self.collider_mode,
            show_physical_footprint=self.show_physical,
            show_visual_footprint=self.show_visual,
            show_lidar_rays=self.show_lidar,
            lidar_origin_world=bundle["lidar_origin_world"],
            lidar_yaw_rad=truth.robot.pose.yaw,
            lidar_ranges=bundle["observed_lidar_m"],
            lidar_valid=bundle["observed_lidar_valid"],
            has_contact=any(m.robot_human_contact for m in measurements),
        )

        show_side = self.show_depth_panel or self.show_bev_panel
        panel_w = int(0.36 * width) if show_side else 0
        main_rect = mujoco.MjrRect(0, 0, width - panel_w, height)
        mujoco.mjr_setBuffer(mujoco.mjtFramebuffer.mjFB_WINDOW, self.context)
        mujoco.mjr_render(main_rect, self.scene, self.context)

        font = mujoco.mjtFontScale.mjFONTSCALE_150
        grid = mujoco.mjtGridPos
        mujoco.mjr_overlay(
            font, grid.mjGRID_BOTTOMLEFT, main_rect, *self._hud_text(measurements), self.context
        )
        if self.show_help:
            mujoco.mjr_overlay(font, grid.mjGRID_TOPLEFT, main_rect, *HELP_OVERLAY, self.context)

        if show_side and panel_w > 20:
            mujoco.mjr_rectangle(
                mujoco.MjrRect(width - panel_w, 0, panel_w, height), 0.08, 0.09, 0.11, 1.0
            )
            tiles: list[tuple[str, np.ndarray]] = []
            if self.show_depth_panel:
                tiles.extend(
                    [
                        ("Robot RGB (Quaternius)", bundle["robot_rgb"][::-1]),
                        ("Clean Depth (0.3-6m)", bundle["clean_depth_rgb"][::-1]),
                        ("In-range Depth (D435i)", bundle["observed_depth_rgb"][::-1]),
                        ("Valid Mask", bundle["valid_mask_rgb"][::-1]),
                    ]
                )
            if self.show_bev_panel:
                bev_lbl = (
                    "GT BEV 80x80 (Articulated B)"
                    if self.collider_mode == "articulated"
                    else "GT BEV 80x80 (Baseline A r=0.25m)"
                )
                tiles.extend(
                    [
                        ("LiDAR 360 (cyan=reference, orange=observed)", bundle["lidar_rgb"][::-1]),
                        (bev_lbl, bundle["bev_rgb"][::-1]),
                    ]
                )
            cols = 2
            rows = (len(tiles) + 1) // 2
            tw = max(1, (panel_w - 12) // cols)
            th = max(1, (height - 12) // max(rows, 1))
            for idx, (label, img_bu) in enumerate(tiles):
                r, c = divmod(idx, cols)
                rx = width - panel_w + 4 + c * (tw + 4)
                ry = height - (r + 1) * th - 4
                rect = mujoco.MjrRect(rx, max(0, ry), tw, max(1, th - 4))
                mujoco.mjr_drawPixels(
                    _resize_rgb_flat(img_bu, rect.width, rect.height),
                    None,
                    rect,
                    self.context,
                )
                mujoco.mjr_overlay(
                    mujoco.mjtFontScale.mjFONTSCALE_100,
                    grid.mjGRID_TOPLEFT,
                    rect,
                    label,
                    "",
                    self.context,
                )

        self.glfw.swap_buffers(self.window)

    def run(self) -> None:
        print(CONTROLS_TEXT, flush=True)
        last = perf_counter()
        budget = 0.0
        while not self.glfw.window_should_close(self.window):
            self.glfw.poll_events()
            now = perf_counter()
            dt = min(now - last, 0.25)
            last = now
            assert self.session is not None
            control_dt = (
                self.session.engine.get_metadata().timing.robot_control_dt_ns
                / NS_PER_SECOND
            )
            if not self.paused:
                budget += dt * SPEED_STEPS[self.speed_idx]
                while budget >= control_dt:
                    self.session.step()
                    budget -= control_dt
            else:
                budget = 0.0
            self._render()

    def close(self) -> None:
        if self.session is not None:
            self.session.close()
        if self.context is not None:
            self.context.free()
        self.glfw.destroy_window(self.window)
        self.glfw.terminate()


def export_all_diagnostics(output_dir: Path, *, repo_root: Path = REPO_ROOT) -> dict[str, Any]:
    """Run all Work Package A/D/E offscreen captures, CSV/JSON measurements, and screenshots."""
    output_dir.mkdir(parents=True, exist_ok=True)
    shots = output_dir / "screenshots"
    shots.mkdir(parents=True, exist_ok=True)

    # 1. Work Package A full keyframe envelope audit
    wp_a = analyze_character_envelopes(repo_root)
    write_json(output_dir / "work_package_a_audit.json", wp_a)

    summaries: dict[str, Any] = {}

    # 2. Case V01: Isolated male & female at peak overhang frames (Visual / Collision / Overlay + Side + Top-down)
    v01_records: list[DiagnosticMeasurement] = []
    for char_name in ("casual_male", "casual_female"):
        sess = HumanGeometrySession("V01", enable_sensors=True, repo_root=repo_root)
        try:
            if char_name != "casual_male":
                sess.set_isolated_character(char_name)
            else:
                sess.reset()
            for anim in ("idle", "walk", "run"):
                sess.active_animation_name = anim
                peak_fi = sess.jump_to_peak_overhang_frame()
                meas, _ = sess.current_measurements_and_overlays()
                v01_records.extend(meas)
                if anim == "walk":
                    for mode in VIEW_MODES:
                        img, _, _ = render_offscreen_frame(
                            sess,
                            view_mode=mode,
                            camera_preset="perspective",
                            show_lidar_rays=False,
                        )
                        write_png_rgb(
                            shots / f"v01_{char_name}_walk_f{peak_fi:02d}_{mode}.png", img
                        )
                    for cam_p in ("side", "top_down"):
                        img, _, _ = render_offscreen_frame(
                            sess,
                            view_mode="overlay",
                            camera_preset=cam_p,
                            show_lidar_rays=False,
                        )
                        write_png_rgb(
                            shots / f"v01_{char_name}_walk_f{peak_fi:02d}_overlay_{cam_p}.png",
                            img,
                        )
                elif anim == "run" and char_name == "casual_male":
                    img, _, _ = render_offscreen_frame(
                        sess,
                        view_mode="overlay",
                        camera_preset="side",
                        show_lidar_rays=False,
                    )
                    write_png_rgb(
                        shots / f"v01_{char_name}_run_f{peak_fi:02d}_overlay_side.png", img
                    )
        finally:
            sess.close()
    write_measurements_csv(output_dir / "measurements_v01_isolated.csv", v01_records)
    summaries["V01"] = {
        "records": len(v01_records),
        "peak_male_walk_r_m": wp_a["characters"]["casual_male"]["clips"]["walk"][
            "peak_overhang_frame"
        ]["max_xy_radius_m"],
        "peak_female_walk_r_m": wp_a["characters"]["casual_female"]["clips"]["walk"][
            "peak_overhang_frame"
        ]["max_xy_radius_m"],
    }

    # 3. Case V02: Human rotation (yaw 0, 30, 45, 90 deg) with DIAGNOSTIC_YAW_OVERRIDE
    v02_records: list[DiagnosticMeasurement] = []
    sess = HumanGeometrySession("V02", enable_sensors=True, repo_root=repo_root)
    try:
        sess.reset()
        sess.active_animation_name = "walk"
        sess.jump_to_peak_overhang_frame()
        for deg in DIAGNOSTIC_YAW_DEGS:
            sess.diagnostic_yaw_override_deg = deg
            sess.apply_isolated_pose()
            img, meas, _ = render_offscreen_frame(
                sess,
                view_mode="overlay",
                camera_preset="top_down",
                show_lidar_rays=False,
                distance_scale=0.8,
            )
            v02_records.extend(meas)
            write_png_rgb(shots / f"v02_rotation_yaw_{int(deg):02d}deg_topdown.png", img)
    finally:
        sess.close()
    write_measurements_csv(output_dir / "measurements_v02_rotation.csv", v02_records)
    summaries["V02"] = {
        "yaws_tested_deg": list(DIAGNOSTIC_YAW_DEGS),
        "collider_widths_m": [m.collider_width_m for m in v02_records],
        "visual_max_xy_radii_m": [m.visual_max_xy_radius_m for m in v02_records],
    }

    # 4. Cases V03 (2.10m), V04 (1.20m), V05 (0.90m), V06 (narrow doorway) + V07 (4 backends on 1.20m)
    def _run_interactive_case(
        case_key: str,
        backend_id: str,
        tag: str,
        *,
        save_view5: bool = True,
    ) -> dict[str, Any]:
        sess = HumanGeometrySession(
            case_key,
            backend_override=backend_id,
            enable_sensors=True,
            human_visuals="quaternius",
            terminate_on_contact=False,
            repo_root=repo_root,
        )
        records: list[DiagnosticMeasurement] = []
        best_tick = 0
        min_vis_clr = float("inf")
        min_vis_z_clr = float("inf")
        min_phys_clr = float("inf")
        visual_overlap_without_contact_ticks = 0
        visual_z_overlap_without_contact_ticks = 0
        physical_contact_ticks = 0
        visual_wall_overlap_ticks = 0
        physical_wall_overlap_ticks = 0
        try:
            sess.reset()
            for tick in range(sess.spec.max_ticks):
                res = sess.step()
                meas, _ = sess.current_measurements_and_overlays()
                records.extend(meas)
                m = meas[0]
                if m.robot_human_physical_clearance_m is not None:
                    min_phys_clr = min(min_phys_clr, m.robot_human_physical_clearance_m)
                if (
                    m.robot_human_visual_clearance_m is not None
                    and m.robot_human_visual_clearance_m < min_vis_clr
                ):
                    min_vis_clr = m.robot_human_visual_clearance_m
                    best_tick = tick
                if m.robot_human_visual_clearance_z_band_m is not None:
                    min_vis_z_clr = min(
                        min_vis_z_clr, m.robot_human_visual_clearance_z_band_m
                    )
                if m.robot_human_contact:
                    physical_contact_ticks += 1
                if (
                    m.robot_human_visual_clearance_m is not None
                    and m.robot_human_visual_clearance_m < 0.0
                    and not m.robot_human_contact
                ):
                    visual_overlap_without_contact_ticks += 1
                if (
                    m.robot_human_visual_clearance_z_band_m is not None
                    and m.robot_human_visual_clearance_z_band_m < 0.0
                    and not m.robot_human_contact
                ):
                    visual_z_overlap_without_contact_ticks += 1
                if m.visual_wall_overlap:
                    visual_wall_overlap_ticks += 1
                if m.physical_wall_overlap:
                    physical_wall_overlap_ticks += 1
                if res is not None and (res.terminated or res.truncated):
                    break

            # Replay deterministically to exact closest-visual-approach tick to capture View 4 + View 5!
            if save_view5:
                sess.reset()
                for _ in range(best_tick + 1):
                    sess.step()
                img_top, _, _ = render_offscreen_frame(
                    sess,
                    view_mode="overlay",
                    camera_preset="top_down",
                    show_lidar_rays=True,
                    include_view5=False,
                    focus_midpoint=True,
                    distance_scale=0.9,
                )
                write_png_rgb(shots / f"{tag}_tick{best_tick:03d}_topdown.png", img_top)
                img_v5, _, _ = render_offscreen_frame(
                    sess,
                    view_mode="overlay",
                    camera_preset="perspective",
                    show_lidar_rays=True,
                    include_view5=True,
                    focus_midpoint=True,
                    distance_scale=0.95,
                )
                write_png_rgb(shots / f"{tag}_tick{best_tick:03d}_view5_sync.png", img_v5)
        finally:
            sess.close()

        write_measurements_csv(output_dir / f"measurements_{tag}.csv", records)
        return {
            "case_id": case_key,
            "backend_id": backend_id,
            "robot_action_source": PRESET_CASES[case_key].robot_action_source,
            "ticks_recorded": len(records),
            "closest_visual_tick": best_tick,
            "min_physical_clearance_m": None
            if min_phys_clr == float("inf")
            else min_phys_clr,
            "min_visual_clearance_all_z_m": None
            if min_vis_clr == float("inf")
            else min_vis_clr,
            "min_visual_clearance_robot_z_band_m": None
            if min_vis_z_clr == float("inf")
            else min_vis_z_clr,
            "physical_contact_ticks": physical_contact_ticks,
            "visual_overlap_without_contact_ticks": visual_overlap_without_contact_ticks,
            "visual_z_overlap_without_contact_ticks": visual_z_overlap_without_contact_ticks,
            "visual_wall_overlap_ticks": visual_wall_overlap_ticks,
            "physical_wall_overlap_ticks": physical_wall_overlap_ticks,
            "max_instantaneous_visual_radius_m": max(
                (r.visual_max_xy_radius_m for r in records), default=0.0
            ),
            "max_instantaneous_visual_overhang_m": max(
                (r.visual_overhang_m for r in records), default=0.0
            ),
        }

    for ck, tag in (
        ("V03", "v03_corridor_210_orca"),
        ("V04", "v04_corridor_120_orca"),
        ("V05", "v05_corridor_090_orca"),
        ("V06", "v06_doorway_090_orca"),
    ):
        summaries[ck] = _run_interactive_case(ck, "orca", tag, save_view5=True)

    v07_map: dict[str, Any] = {}
    for backend_id in NATIVE_BACKENDS:
        v07_map[backend_id] = _run_interactive_case(
            "V07", backend_id, f"v07_corridor_120_{backend_id}", save_view5=True
        )
    summaries["V07"] = v07_map

    write_json(output_dir / "scenario_summaries.json", summaries)
    return summaries


def export_09_02r_diagnostics(
    output_dir: Path, *, repo_root: Path = REPO_ROOT
) -> dict[str, Any]:
    """Export TASK 09.02R Baseline A vs Proposed B screenshots and quantitative summaries."""
    output_dir.mkdir(parents=True, exist_ok=True)
    shots = output_dir / "screenshots"
    shots.mkdir(parents=True, exist_ok=True)
    summary: dict[str, Any] = {}

    # 1. Isolated human comparison: Visual, Baseline A Cylinder, Articulated B, Compare A vs B
    for char_name in ("casual_male", "casual_female"):
        sess = HumanGeometrySession(
            "V01",
            enable_sensors=True,
            collider_mode="articulated",
            repo_root=repo_root,
        )
        try:
            if char_name != "casual_male":
                sess.set_isolated_character(char_name)
            else:
                sess.reset()
            sess.active_animation_name = "walk"
            peak_fi = sess.jump_to_peak_overhang_frame()
            for mode in (
                "visual_only",
                "baseline_cylinder",
                "articulated_only",
                "overlay",
                "compare_a_vs_b",
            ):
                img, _, _ = render_offscreen_frame(
                    sess,
                    view_mode=mode,
                    camera_preset="perspective",
                    show_lidar_rays=False,
                )
                write_png_rgb(
                    shots / f"r01_{char_name}_walk_f{peak_fi:02d}_{mode}.png", img
                )
            for cam_p in ("side", "top_down"):
                img, _, _ = render_offscreen_frame(
                    sess,
                    view_mode="compare_a_vs_b",
                    camera_preset=cam_p,
                    show_lidar_rays=False,
                )
                write_png_rgb(
                    shots / f"r01_{char_name}_walk_f{peak_fi:02d}_compare_{cam_p}.png",
                    img,
                )
        finally:
            sess.close()

    # 2. Shoulder rotation 0/30/45/60/90 deg top-down (Articulated B vs Baseline A ring)
    rot_rows: list[dict[str, Any]] = []
    sess = HumanGeometrySession(
        "V02",
        enable_sensors=True,
        collider_mode="articulated",
        repo_root=repo_root,
    )
    try:
        sess.reset()
        sess.active_animation_name = "idle"
        sess.manual_clip_frame = 0
        for deg in DIAGNOSTIC_YAW_DEGS:
            sess.diagnostic_yaw_override_deg = deg
            sess.apply_isolated_pose()
            lat = sess.adapter.measure_human_lateral_widths((0.0, 1.0))["human_01"]
            img, meas, _ = render_offscreen_frame(
                sess,
                view_mode="compare_a_vs_b",
                camera_preset="top_down",
                show_lidar_rays=False,
                distance_scale=0.72,
            )
            write_png_rgb(
                shots / f"r02_shoulder_yaw_{int(deg):02d}deg_topdown.png", img
            )
            rot_rows.append(
                {
                    "yaw_deg": deg,
                    "baseline_a_width_m": 0.50,
                    "articulated_b_width_m": lat["width_m"],
                    "visual_lateral_width_m": meas[0].visual_lateral_width_m,
                }
            )
    finally:
        sess.close()
    summary["shoulder_rotation_idle"] = rot_rows

    # 3. Sidestep pose illustration
    sess = HumanGeometrySession(
        "V01",
        enable_sensors=True,
        collider_mode="articulated",
        repo_root=repo_root,
    )
    try:
        sess.reset()
        sess.active_animation_name = "sidestep"
        sess._isolated_phase_s = 0.60
        sess.apply_isolated_pose()
        img, _, _ = render_offscreen_frame(
            sess,
            view_mode="compare_a_vs_b",
            camera_preset="perspective",
            show_lidar_rays=False,
        )
        write_png_rgb(shots / "r03_sidestep_compare_perspective.png", img)
    finally:
        sess.close()

    # 4. Narrow corridor synchronized View 5 comparison (Baseline A vs Proposed B) at closest approach
    corridor_summary: dict[str, Any] = {}
    for case_key, tag, max_t in (
        ("V05", "corridor_090", 140),
        ("V04", "corridor_120", 130),
        ("V06", "doorway_090", 110),
    ):
        corridor_summary[tag] = {}
        for mode_label, cmode in (("baseline_a", "fixed_cylinder"), ("proposed_b", "articulated")):
            sess = HumanGeometrySession(
                case_key,
                backend_override="orca",
                enable_sensors=True,
                collider_mode=cmode,
                terminate_on_contact=False,
                repo_root=repo_root,
            )
            try:
                sess.reset()
                min_rh = float("inf")
                min_hw = float("inf")
                best_tick = 0
                contacts = 0
                blocked_total = 0
                for t in range(max_t):
                    res = sess.step()
                    clr = res.clearance
                    if clr.robot_human_m is not None and clr.robot_human_m < min_rh:
                        min_rh = clr.robot_human_m
                        best_tick = t
                    if clr.human_wall_m is not None:
                        min_hw = min(min_hw, clr.human_wall_m)
                    if any(c.kind == "robot_human" for c in res.contacts):
                        contacts += 1
                    blocked_total += res.human_motion_blocked_substeps
                    if res.terminated or res.truncated:
                        break
                # Replay deterministically to exact closest robot-human approach tick
                sess.reset()
                for _ in range(best_tick + 1):
                    sess.step()
                img_v5, _, _ = render_offscreen_frame(
                    sess,
                    view_mode="overlay" if cmode == "fixed_cylinder" else "compare_a_vs_b",
                    camera_preset="perspective",
                    show_lidar_rays=True,
                    include_view5=True,
                    focus_midpoint=True,
                    distance_scale=0.95,
                )
                write_png_rgb(shots / f"r04_{tag}_{mode_label}_view5.png", img_v5)
                img_top, _, _ = render_offscreen_frame(
                    sess,
                    view_mode="overlay" if cmode == "fixed_cylinder" else "compare_a_vs_b",
                    camera_preset="top_down",
                    show_lidar_rays=True,
                    include_view5=False,
                    focus_midpoint=True,
                    distance_scale=0.85,
                )
                write_png_rgb(shots / f"r04_{tag}_{mode_label}_topdown.png", img_top)
                corridor_summary[tag][mode_label] = {
                    "closest_tick": best_tick,
                    "min_robot_human_clearance_m": min_rh,
                    "min_human_wall_clearance_m": min_hw,
                    "robot_human_contact_ticks": contacts,
                    "blocked_substeps": blocked_total,
                }
            finally:
                sess.close()
    summary["corridor_snapshots"] = corridor_summary
    write_json(output_dir / "task_09_02r_visual_summary.json", summary)
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(
        description="TASK 09.02V / 09.02R Interactive Human Visual-Collision Diagnostic Viewer."
    )
    parser.add_argument(
        "--case",
        choices=sorted(PRESET_CASES),
        default="V01",
        help="Preset diagnostic scenario V01..V07 (default: V01)",
    )
    parser.add_argument(
        "--backend",
        choices=NATIVE_BACKENDS,
        default=None,
        help="Native human backend override for V03..V07 (default: orca)",
    )
    parser.add_argument(
        "--collider-mode",
        choices=("fixed_cylinder", "articulated"),
        default="fixed_cylinder",
        help="Human physical collider mode: fixed_cylinder (Baseline A) or articulated (Proposed B)",
    )
    parser.add_argument(
        "--character",
        choices=("casual_male", "casual_female"),
        default="casual_male",
        help="Initial Quaternius character on V01/V02",
    )
    parser.add_argument(
        "--animation",
        choices=("idle", "walk", "run", "sidestep"),
        default="walk",
        help="Initial animation clip on V01/V02",
    )
    parser.add_argument(
        "--yaw-deg",
        type=float,
        default=None,
        help="Optional shoulder/body yaw override in degrees on V01/V02 (e.g. 0, 30, 45, 60, 90)",
    )
    parser.add_argument(
        "--view",
        choices=ALL_VIEW_MODES,
        default="overlay",
        help="Initial view mode (default: overlay)",
    )
    parser.add_argument(
        "--camera",
        choices=CAMERA_PRESETS,
        default="perspective",
        help="Initial camera angle (default: perspective)",
    )
    parser.add_argument(
        "--peak-frame",
        action="store_true",
        help="Jump immediately to the exact keyframe of maximum visual overhang (V01/V02)",
    )
    parser.add_argument(
        "--terminate-on-contact",
        action="store_true",
        help="Stop episode on first physical contact (default: false to allow full inspection)",
    )
    parser.add_argument(
        "--offscreen",
        action="store_true",
        help="Run headless offscreen rendering and export PNG/CSV/JSON instead of opening GLFW GUI",
    )
    parser.add_argument(
        "--export-all",
        action="store_true",
        help="With --offscreen, export all TASK 09.02V V01..V07 diagnostics, measurements, and screenshots",
    )
    parser.add_argument(
        "--export-09-02r",
        action="store_true",
        help="With --offscreen, export all TASK 09.02R Baseline A vs Proposed B screenshots and summaries",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=REPO_ROOT / "runs/task_09_02v_local",
        help="Output directory for screenshots and CSV/JSON measurements",
    )
    args = parser.parse_args()

    if args.offscreen:
        if args.export_09_02r:
            out_dir = (
                REPO_ROOT / "runs/task_09_02r_local"
                if args.output_dir == REPO_ROOT / "runs/task_09_02v_local"
                else args.output_dir
            )
            res = export_09_02r_diagnostics(out_dir)
            print(f"[09.02R] Exported Baseline A vs Proposed B visuals to {out_dir}")
            for k, v in res.items():
                print(f"  {k}: {v}")
            return
        if args.export_all:
            summaries = export_all_diagnostics(args.output_dir)
            print(f"[09.02V] Exported all V01..V07 diagnostics to {args.output_dir}")
            for k, v in summaries.items():
                print(f"  {k}: {v}")
            return
        sess = HumanGeometrySession(
            args.case,
            backend_override=args.backend,
            enable_sensors=True,
            human_visuals="quaternius",
            collider_mode=args.collider_mode,
            terminate_on_contact=args.terminate_on_contact,
        )
        try:
            if sess.spec.isolated_human:
                sess.active_animation_name = args.animation
                sess.diagnostic_yaw_override_deg = args.yaw_deg
                if args.character != "casual_male":
                    sess.set_isolated_character(args.character)
                else:
                    sess.reset()
                if args.peak_frame:
                    sess.jump_to_peak_overhang_frame()
            else:
                sess.reset()
                for _ in range(min(30, sess.spec.max_ticks)):
                    sess.step()
            img, meas, _ = render_offscreen_frame(
                sess,
                view_mode=args.view,
                camera_preset=args.camera,
                include_view5=True,
            )
            out_png = (
                args.output_dir
                / "screenshots"
                / f"{args.case}_{args.collider_mode}_{args.view}_{args.camera}.png"
            )
            out_csv = args.output_dir / f"measurements_{args.case}_{args.collider_mode}.csv"
            write_png_rgb(out_png, img)
            write_measurements_csv(out_csv, meas)
            print(f"[09.02V/R] Saved {out_png} and {out_csv}")
        finally:
            sess.close()
        return

    viewer = InteractiveHumanDiagnosticViewer(
        args.case,
        backend=args.backend,
        character=args.character,
        animation=args.animation,
        yaw_deg=args.yaw_deg,
        view_mode=args.view,
        camera_preset=args.camera,
        output_dir=args.output_dir,
        terminate_on_contact=args.terminate_on_contact,
        collider_mode=args.collider_mode,
    )
    try:
        if args.peak_frame and viewer.session is not None and viewer.session.spec.isolated_human:
            viewer.session.jump_to_peak_overhang_frame()
        viewer.run()
    finally:
        viewer.close()


if __name__ == "__main__":
    main()
