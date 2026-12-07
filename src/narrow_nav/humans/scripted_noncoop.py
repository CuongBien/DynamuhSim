"""Non-cooperative human for world-model training data.

The human walks its wall-avoiding reference path at a constant preferred speed and brakes
only for the goal. The robot is never read, so the human does not slow down, side-step or
stop when the robot is in the way.

Version 2 (researcher decision 2026-12-07): ``parameters["reference_paths_xy_m"]`` may give a
bent world-XY polyline (spawn, vertices, goal) per human, computed offline by
``narrow_nav.dataset.nc_paths`` in the free space shrunk by the D13-A lane distance. Such a
human follows the polyline with a carrot one tick ahead of its arc-length progress, and on the
last segment walks straight to the goal exactly as version 1. A human without a polyline (its
segment spawn -> goal is free) runs the version 1 code unchanged, so its trajectory is bit for
bit that of version 1.

The backend exists as its own ID so that every episode records
``human_backend_id == "scripted_noncoop"``. That gives the offline labels a ground
truth for "this human did not yield", which the world model needs in order to learn
when a human is not interacting with the robot.
"""

from itertools import pairwise
from math import hypot, isfinite
from typing import Any

from narrow_nav.core.actions import HumanMotionRequest
from narrow_nav.core.errors import ContractError
from narrow_nav.core.protocols import HumanBackendConfig
from narrow_nav.core.states import HumanContext
from narrow_nav.core.types import Velocity2D

from .scripted import ScriptedHumanBackend

PATH_FOLLOWING = "reference_path_carrot_v1"


class _Polyline:
    def __init__(self, points: list[tuple[float, float]]) -> None:
        self.points = points
        self.starts = [0.0]
        for a, b in pairwise(points):
            self.starts.append(self.starts[-1] + hypot(b[0] - a[0], b[1] - a[1]))
        self.length = self.starts[-1]
        # Arc length at which the last segment (straight to the goal) begins.
        self.final_start = self.starts[-2]

    def project(self, x: float, y: float, s_min: float, window_m: float) -> float:
        """Largest-progress closest point among segments starting before ``s_min + window``;
        never below ``s_min``."""
        best_d, best_s = float("inf"), s_min
        for k in range(len(self.points) - 1):
            if self.starts[k + 1] < s_min - 1e-12:
                continue
            if self.starts[k] > s_min + window_m:
                break
            (ax, ay), (bx, by) = self.points[k], self.points[k + 1]
            seg = self.starts[k + 1] - self.starts[k]
            if seg <= 0.0:
                continue
            f = ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / (seg * seg)
            f = min(1.0, max(0.0, f))
            d = hypot(ax + f * (bx - ax) - x, ay + f * (by - ay) - y)
            if d < best_d - 1e-12:
                best_d, best_s = d, self.starts[k] + f * seg
        return max(s_min, best_s)

    def point(self, s: float) -> tuple[float, float]:
        s = min(max(s, 0.0), self.length)
        for k in range(len(self.points) - 1):
            if s <= self.starts[k + 1] or k == len(self.points) - 2:
                seg = self.starts[k + 1] - self.starts[k]
                f = 0.0 if seg <= 0.0 else (s - self.starts[k]) / seg
                (ax, ay), (bx, by) = self.points[k], self.points[k + 1]
                return (ax + f * (bx - ax), ay + f * (by - ay))
        return self.points[-1]


class ScriptedNonCooperativeHumanBackend(ScriptedHumanBackend):
    backend_id = "scripted_noncoop"
    backend_version = "2"
    path_following = PATH_FOLLOWING
    # Ground-truth class of every human it drives. Only the dataset ground-truth channel
    # reads this; it never reaches the robot policy.
    reaction_class_gt = "NC"

    def __init__(self) -> None:
        super().__init__()
        self._paths: dict[str, _Polyline] = {}
        self._progress: dict[str, float] = {}

    def reset(
        self, config: HumanBackendConfig, seed: int, entity_ids: tuple[str, ...]
    ) -> None:
        super().reset(config, seed, entity_ids)
        following = config.parameters.get("path_following", PATH_FOLLOWING)
        if following != PATH_FOLLOWING:
            raise ContractError(f"scripted_noncoop v2 implements {PATH_FOLLOWING}, not {following!r}")
        raw = config.parameters.get("reference_paths_xy_m") or {}
        if not isinstance(raw, dict):
            raise ContractError("humans.reference_paths_xy_m must map human IDs to polylines")
        unknown = set(raw) - set(entity_ids)
        if unknown:
            raise ContractError(f"reference paths for unknown humans {sorted(unknown)}")
        self._paths, self._progress = {}, {}
        for entity_id, points in sorted(raw.items()):
            pts = [(float(p[0]), float(p[1])) for p in points]
            if len(pts) < 3 or not all(isfinite(v) for p in pts for v in p):
                raise ContractError(
                    f"reference path of {entity_id} needs >= 3 finite points (a straight path is not stored)"
                )
            self._paths[entity_id] = _Polyline(pts)
            self._progress[entity_id] = 0.0

    def propose(self, context: HumanContext) -> tuple[HumanMotionRequest, ...]:
        # Version 1 motion for every human (arrival state included); bent paths override it
        # until their last segment.
        requests = super().propose(context)
        if not self._paths:
            return requests
        step = self._speed * self._dt_s
        out = []
        for human, request in zip(context.humans, requests, strict=True):
            path = self._paths.get(human.entity_id)
            if path is None:
                out.append(request)
                continue
            s = path.project(
                human.pose.x, human.pose.y, self._progress[human.entity_id], window_m=2 * step + 0.5
            )
            self._progress[human.entity_id] = s
            if s >= path.final_start:
                out.append(request)
                continue
            tx, ty = path.point(s + step)
            vx, vy = (tx - human.pose.x) / self._dt_s, (ty - human.pose.y) / self._dt_s
            norm = hypot(vx, vy)
            if norm > self._speed:
                vx, vy = vx / norm * self._speed, vy / norm * self._speed
            out.append(HumanMotionRequest(human.entity_id, Velocity2D(vx, vy), context.stamp.timestamp))
        return tuple(out)

    def actor_summary(self) -> dict[str, dict[str, Any]]:
        """Per-human ground-truth summary in the shape of the native cooperation actors.

        There is no pause, turn or delay: the human walks its reference path to the goal.
        """
        return {
            entity_id: {
                "reaction_class_gt": self.reaction_class_gt,
                "preferred_speed_mps": self._speed,
                "pause": None,
                "turn": None,
                "added_delay_ticks": 0,
                "hesitation_ticks": 0,
            }
            for entity_id in sorted(self._ids or ())
        }
