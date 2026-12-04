"""Narrow-space social navigation PSC metrics (Kirby 2010 + Vega et al. 2018, 2019).

Strictly engine-independent (never imports MuJoCo). Computes wall-adaptive asymmetric
personal-space intrusion metrics using exact 2D static-wall raycasts on
``WorldCollision`` (or an optional caller-supplied wall-clearance callback):

- ``ISC`` (Intimate Space Compliance): fraction of ticks with surface clearance >= d_intimate.
- ``PSC_adapt`` (Context-Adaptive PSC): fraction of ticks with max Kirby+Vega intrusion < tau_ps.
- ``PSC_active`` (Active Intrusion Compliance): excludes passive intrusions when the robot
  is stopped/yielding (``v_R <= v_stop``).
- ``PSC_classic_1.2m``: classic circular Hall 1.2 m baseline for comparison.
- ``PII_sec``: integrated intrusion exposure ``sum(max_i I_i^adj(t) * dt)`` in seconds.
- ``Min_Surf_Dist_m`` & ``Passing_Speed_mps``: closest surface separation and robot speed at
  that closest-approach instant.

All metrics here are descriptive social-navigation quality indicators (NEVER PASS/FAIL gates
and NEVER episode termination conditions).
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from math import atan2, cos, exp, hypot, log, sin, sqrt
from statistics import fmean
from typing import Any

from narrow_nav.core.errors import ConfigurationError
from narrow_nav.core.validation import positive
from narrow_nav.simulation.world_geometry import WorldCollision

XY = tuple[float, float]
WallClearanceFn = Callable[[XY, XY], float]


@dataclass(frozen=True, slots=True)
class NarrowSpacePSCConfig:
    """Versioned parameters for Kirby (2010) + Vega et al. (2018, 2019) narrow-space PSC."""

    sigma_0_m: float = 0.80
    k_vel_s_per_m: float = 0.50
    side_ratio: float = 2.0 / 3.0
    rear_ratio: float = 0.50
    tau_ps: float = 0.50
    d_intimate_m: float = 0.25
    r_classic_m: float = 1.20
    v_stop_mps: float = 0.05
    human_heading_min_speed_mps: float = 0.05
    open_space_wall_clearance_m: float = 5.0

    def __post_init__(self) -> None:
        positive(self.sigma_0_m, "narrow_space_psc.sigma_0_m")
        if self.k_vel_s_per_m < 0.0:
            raise ConfigurationError("narrow_space_psc.k_vel_s_per_m must be >= 0")
        positive(self.side_ratio, "narrow_space_psc.side_ratio")
        positive(self.rear_ratio, "narrow_space_psc.rear_ratio")
        if not (0.0 < self.tau_ps < 1.0):
            raise ConfigurationError("narrow_space_psc.tau_ps must be strictly in (0, 1)")
        positive(self.d_intimate_m, "narrow_space_psc.d_intimate_m")
        positive(self.r_classic_m, "narrow_space_psc.r_classic_m")
        if self.v_stop_mps < 0.0:
            raise ConfigurationError("narrow_space_psc.v_stop_mps must be >= 0")
        if self.human_heading_min_speed_mps < 0.0:
            raise ConfigurationError(
                "narrow_space_psc.human_heading_min_speed_mps must be >= 0"
            )
        positive(
            self.open_space_wall_clearance_m,
            "narrow_space_psc.open_space_wall_clearance_m",
        )

    @property
    def k_sigma(self) -> float:
        """Contour scale factor ``sqrt(-2 ln(tau_ps))`` (~1.17741 at tau_ps = 0.50)."""
        return float(sqrt(-2.0 * log(self.tau_ps)))


def compute_kirby_vega_intrusion(
    robot_xy: Sequence[float],
    human_xy: Sequence[float],
    human_vel_xy: Sequence[float],
    *,
    human_heading_rad: float,
    robot_radius_m: float,
    human_radius_m: float,
    wall_clearance_m: float,
    config: NarrowSpacePSCConfig | None = None,
) -> dict[str, float]:
    """Evaluate Kirby (2010) asymmetric Gaussian with Vega et al. (2018, 2019) wall scaling."""
    cfg = config or NarrowSpacePSCConfig()
    rx, ry = float(robot_xy[0]), float(robot_xy[1])
    hx, hy = float(human_xy[0]), float(human_xy[1])
    hvx, hvy = float(human_vel_xy[0]), float(human_vel_xy[1])

    dx = rx - hx
    dy = ry - hy
    d_center = hypot(dx, dy)
    r_sum = float(robot_radius_m) + float(human_radius_m)
    d_surf = d_center - r_sum

    # 1. Project robot into human-local frame aligned with heading theta_h (Kirby 2010).
    cos_t = cos(float(human_heading_rad))
    sin_t = sin(float(human_heading_rad))
    x_local = dx * cos_t + dy * sin_t
    y_local = -dx * sin_t + dy * cos_t

    # 2. Nominal asymmetric variances (front : side : rear = 1 : 2/3 : 1/2).
    v_h = hypot(hvx, hvy)
    sigma_front_nom = cfg.sigma_0_m * (1.0 + cfg.k_vel_s_per_m * v_h)
    sigma_side_nom = cfg.side_ratio * sigma_front_nom
    sigma_rear_nom = cfg.rear_ratio * sigma_front_nom

    # 3. Wall-adaptive lateral contraction bounded below by intimate floor (Vega et al. 2018/2019).
    k_sigma = cfg.k_sigma
    d_wall = max(0.0, float(wall_clearance_m))
    d_avail = max(0.0, d_wall - r_sum)
    sigma_min = (r_sum + cfg.d_intimate_m) / k_sigma
    sigma_side_adj = max(sigma_min, min(d_avail / k_sigma, sigma_side_nom))
    gamma = min(1.0, sigma_side_adj / max(sigma_side_nom, 1e-6))
    sigma_front_adj = max(sigma_min, gamma * sigma_front_nom)

    sigma_x = sigma_front_adj if x_local >= 0.0 else sigma_rear_nom
    sigma_y = sigma_side_adj

    # 4. Asymmetric 2D Gaussian intrusion density I(x', y') in (0, 1].
    exponent = -(
        (x_local * x_local) / (2.0 * sigma_x * sigma_x)
        + (y_local * y_local) / (2.0 * sigma_y * sigma_y)
    )
    intrusion = float(exp(exponent))

    return {
        "intrusion": intrusion,
        "d_center_m": float(d_center),
        "d_surf_m": float(d_surf),
        "x_local_m": float(x_local),
        "y_local_m": float(y_local),
        "d_wall_m": float(d_wall),
        "d_avail_m": float(d_avail),
        "sigma_min_m": float(sigma_min),
        "sigma_side_nom_m": float(sigma_side_nom),
        "sigma_side_adj_m": float(sigma_side_adj),
        "sigma_front_nom_m": float(sigma_front_nom),
        "sigma_front_adj_m": float(sigma_front_adj),
        "sigma_rear_nom_m": float(sigma_rear_nom),
        "gamma": float(gamma),
    }


class NarrowSpacePSCEvaluator:
    """Engine-independent evaluator for narrow-space PSC metrics (Kirby + Vega et al.)."""

    def __init__(
        self,
        *,
        collision: WorldCollision | None = None,
        wall_clearance_fn: WallClearanceFn | None = None,
        robot_radius_m: float = 0.18,
        human_radius_m: float = 0.25,
        dt_s: float = 0.05,
        config: NarrowSpacePSCConfig | None = None,
    ) -> None:
        self._collision = collision
        self._wall_clearance_fn = wall_clearance_fn
        self._robot_radius_m = positive(float(robot_radius_m), "robot_radius_m")
        self._default_human_radius_m = positive(float(human_radius_m), "human_radius_m")
        self._dt_s = positive(float(dt_s), "dt_s")
        self._config = config or NarrowSpacePSCConfig()
        self.reset()

    @property
    def config(self) -> NarrowSpacePSCConfig:
        return self._config

    @property
    def wall_clearance_source(self) -> str:
        if self._wall_clearance_fn is not None:
            return "custom_callback"
        if self._collision is not None:
            return "world_collision_raycast_2d"
        return "open_space_default"

    def reset(self) -> None:
        self._total_ticks = 0
        self._ticks_with_humans = 0
        self._intimate_ok: list[float] = []
        self._psc_classic_ok: list[float] = []
        self._psc_adapt_ok: list[float] = []
        self._psc_active_ok: list[float] = []
        self._max_intrusion_vals: list[float] = []
        self._min_surf_dists: list[float | None] = []
        self._robot_speeds: list[float] = []
        self._min_wall_clearances: list[float | None] = []
        self._last_human_headings: dict[str | int, float] = {}

    def _query_wall_clearance_on_passing_side(
        self, h_pos: XY, r_pos: XY
    ) -> float:
        """Distance from human center to nearest static wall/obstacle toward the robot."""
        if self._wall_clearance_fn is not None:
            val = float(self._wall_clearance_fn(h_pos, r_pos))
            return max(0.0, val)
        if self._collision is not None:
            dx = r_pos[0] - h_pos[0]
            dy = r_pos[1] - h_pos[1]
            return self._collision.ray_distance(
                h_pos,
                (dx, dy),
                max_range_m=self._config.open_space_wall_clearance_m,
            )
        return self._config.open_space_wall_clearance_m

    def step(
        self,
        robot_xy: Sequence[float],
        robot_vel_xy: Sequence[float],
        humans: Mapping[str, Mapping[str, Any]] | Sequence[Sequence[float]],
        human_velocities: Sequence[Sequence[float]] | None = None,
        *,
        human_yaws: Sequence[float] | None = None,
        radii: Mapping[str, float] | None = None,
    ) -> dict[str, Any]:
        """Ingest one post-reset control tick and update narrow-space PSC accumulators.

        ``humans`` may be either:
        - A P5 trace mapping ``{human_id: {"xy": (x, y), "velocity": (vx, vy), "yaw": yaw}}``, or
        - A sequence/array of 2D positions ``[(x, y), ...]`` paired with ``human_velocities``.
        """
        r_pos: XY = (float(robot_xy[0]), float(robot_xy[1]))
        v_r = hypot(float(robot_vel_xy[0]), float(robot_vel_xy[1]))
        self._total_ticks += 1
        self._robot_speeds.append(v_r)

        parsed_humans: list[tuple[str | int, XY, XY, float | None, float]] = []
        if isinstance(humans, Mapping):
            for hid, h_state in humans.items():
                h_xy = (float(h_state["xy"][0]), float(h_state["xy"][1]))
                h_vel = (
                    float(h_state["velocity"][0]),
                    float(h_state["velocity"][1]),
                )
                h_yaw = (
                    float(h_state["yaw"]) if h_state.get("yaw") is not None else None
                )
                h_rad = (
                    float(radii.get(hid, self._default_human_radius_m))
                    if radii is not None
                    else self._default_human_radius_m
                )
                parsed_humans.append((hid, h_xy, h_vel, h_yaw, h_rad))
        else:
            if human_velocities is None:
                raise ConfigurationError(
                    "human_velocities is required when passing positional human arrays"
                )
            if len(humans) != len(human_velocities):
                raise ConfigurationError(
                    "humans and human_velocities must have the same length"
                )
            for idx, (pos_i, vel_i) in enumerate(
                zip(humans, human_velocities, strict=True)
            ):
                h_yaw = (
                    float(human_yaws[idx])
                    if human_yaws is not None and idx < len(human_yaws)
                    else None
                )
                parsed_humans.append(
                    (
                        idx,
                        (float(pos_i[0]), float(pos_i[1])),
                        (float(vel_i[0]), float(vel_i[1])),
                        h_yaw,
                        self._default_human_radius_m,
                    )
                )

        if not parsed_humans:
            self._min_surf_dists.append(None)
            self._min_wall_clearances.append(None)
            return {
                "has_humans": False,
                "max_intrusion": None,
                "min_surf_dist_m": None,
                "robot_speed_mps": v_r,
            }

        self._ticks_with_humans += 1
        cfg = self._config
        min_surf_d = float("inf")
        min_center_d = float("inf")
        min_wall_d = float("inf")
        max_intrusion = 0.0

        for hid, h_pos, h_vel, h_yaw, h_rad in parsed_humans:
            v_h = hypot(h_vel[0], h_vel[1])
            if v_h > cfg.human_heading_min_speed_mps:
                theta_h = atan2(h_vel[1], h_vel[0])
                self._last_human_headings[hid] = theta_h
            elif hid in self._last_human_headings:
                theta_h = self._last_human_headings[hid]
            elif h_yaw is not None:
                theta_h = h_yaw
            else:
                theta_h = 0.0

            d_wall = self._query_wall_clearance_on_passing_side(h_pos, r_pos)
            res = compute_kirby_vega_intrusion(
                r_pos,
                h_pos,
                h_vel,
                human_heading_rad=theta_h,
                robot_radius_m=self._robot_radius_m,
                human_radius_m=h_rad,
                wall_clearance_m=d_wall,
                config=cfg,
            )
            min_center_d = min(min_center_d, res["d_center_m"])
            min_surf_d = min(min_surf_d, res["d_surf_m"])
            min_wall_d = min(min_wall_d, res["d_wall_m"])
            max_intrusion = max(max_intrusion, res["intrusion"])

        is_intimate_ok = float(min_surf_d >= cfg.d_intimate_m - 1e-12)
        is_classic_ok = float(min_center_d >= cfg.r_classic_m - 1e-12)
        is_adapt_ok = float(max_intrusion < cfg.tau_ps)
        is_active_ok = float(not (max_intrusion >= cfg.tau_ps and v_r > cfg.v_stop_mps))

        self._intimate_ok.append(is_intimate_ok)
        self._psc_classic_ok.append(is_classic_ok)
        self._psc_adapt_ok.append(is_adapt_ok)
        self._psc_active_ok.append(is_active_ok)
        self._max_intrusion_vals.append(max_intrusion)
        self._min_surf_dists.append(min_surf_d)
        self._min_wall_clearances.append(min_wall_d)

        return {
            "has_humans": True,
            "max_intrusion": max_intrusion,
            "min_surf_dist_m": min_surf_d,
            "min_wall_clearance_m": min_wall_d,
            "robot_speed_mps": v_r,
            "intimate_ok": bool(is_intimate_ok),
            "psc_adapt_ok": bool(is_adapt_ok),
            "psc_active_ok": bool(is_active_ok),
            "psc_classic_ok": bool(is_classic_ok),
        }

    def summarize(self) -> dict[str, Any]:
        """Return JSON-safe narrow-space social metrics with provenance and denominators."""
        cfg = self._config
        params = {
            "sigma_0_m": cfg.sigma_0_m,
            "k_vel_s_per_m": cfg.k_vel_s_per_m,
            "side_ratio": cfg.side_ratio,
            "rear_ratio": cfg.rear_ratio,
            "tau_ps": cfg.tau_ps,
            "k_sigma": round(cfg.k_sigma, 8),
            "d_intimate_m": cfg.d_intimate_m,
            "r_classic_m": cfg.r_classic_m,
            "v_stop_mps": cfg.v_stop_mps,
            "robot_radius_m": self._robot_radius_m,
            "default_human_radius_m": self._default_human_radius_m,
            "open_space_wall_clearance_m": cfg.open_space_wall_clearance_m,
        }
        base: dict[str, Any] = {
            "model_reference": (
                "Kirby (2010) asymmetric Gaussian + Vega et al. "
                "(WAF 2018 / Sensors 2019) wall-adaptive social zone"
            ),
            "is_pass_fail_gate": False,
            "wall_clearance_source": self.wall_clearance_source,
            "denominator_ticks": self._total_ticks,
            "ticks_with_humans": self._ticks_with_humans,
            "dt_s": self._dt_s,
            "parameters": params,
        }

        if self._total_ticks == 0:
            return {
                **base,
                "status": "empty",
                "ISC": None,
                "PSC_adapt": None,
                "PSC_active": None,
                "PSC_classic_1.2m": None,
                "PII_sec": None,
                "Min_Surf_Dist_m": None,
                "Passing_Speed_mps": None,
                "closest_tick_index": None,
                "per_tick": {
                    "max_intrusion": [],
                    "min_surf_dist_m": [],
                    "robot_speed_mps": [],
                    "min_wall_clearance_m": [],
                },
            }

        if self._ticks_with_humans == 0:
            return {
                **base,
                "status": "no_humans_in_scene",
                "ISC": None,
                "PSC_adapt": None,
                "PSC_active": None,
                "PSC_classic_1.2m": None,
                "PII_sec": None,
                "Min_Surf_Dist_m": None,
                "Passing_Speed_mps": None,
                "closest_tick_index": None,
                "per_tick": {
                    "max_intrusion": [],
                    "min_surf_dist_m": [],
                    "robot_speed_mps": [round(v, 6) for v in self._robot_speeds],
                    "min_wall_clearance_m": [],
                },
            }

        valid_pairs = [
            (idx, d_surf)
            for idx, d_surf in enumerate(self._min_surf_dists)
            if d_surf is not None
        ]
        closest_idx, min_surf = min(valid_pairs, key=lambda item: item[1])
        passing_speed = float(self._robot_speeds[closest_idx])

        return {
            **base,
            "status": "evaluated",
            "ISC": float(fmean(self._intimate_ok)),
            "PSC_adapt": float(fmean(self._psc_adapt_ok)),
            "PSC_active": float(fmean(self._psc_active_ok)),
            "PSC_classic_1.2m": float(fmean(self._psc_classic_ok)),
            "PII_sec": float(sum(self._max_intrusion_vals) * self._dt_s),
            "Min_Surf_Dist_m": float(min_surf),
            "Passing_Speed_mps": passing_speed,
            "closest_tick_index": int(closest_idx),
            "units": {
                "ISC": "ratio",
                "PSC_adapt": "ratio",
                "PSC_active": "ratio",
                "PSC_classic_1.2m": "ratio",
                "PII_sec": "s",
                "Min_Surf_Dist_m": "m",
                "Passing_Speed_mps": "m/s",
            },
            "per_tick": {
                "max_intrusion": [round(v, 6) for v in self._max_intrusion_vals],
                "min_surf_dist_m": [
                    round(d, 6) if d is not None else None for d in self._min_surf_dists
                ],
                "robot_speed_mps": [round(v, 6) for v in self._robot_speeds],
                "min_wall_clearance_m": [
                    round(w, 6) if w is not None else None
                    for w in self._min_wall_clearances
                ],
            },
        }
