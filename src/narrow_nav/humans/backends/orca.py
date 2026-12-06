"""RVO2-only human proposals, resynchronized to measured world state."""

from importlib import import_module
from importlib.metadata import version
from math import fsum, hypot

from narrow_nav.core.actions import HumanMotionRequest
from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.core.protocols import HumanBackendConfig
from narrow_nav.core.states import HumanContext
from narrow_nav.core.types import NS_PER_SECOND, Velocity2D
from narrow_nav.core.validation import (
    finite,
    identifier,
    integer,
    ordered_ids,
    positive,
    require_type,
    uint64,
)

from ..cooperation import CooperationController
from ..goal import goal_speed_limit

_ZERO = (0.0, 0.0)
_ROBOT_PROFILE = "reciprocal_external_observed"


def _inflate(vertices: list[tuple[float, float]], margin: float) -> list[tuple[float, float]]:
    """Grow a counter-clockwise obstacle polygon outward by ``margin`` with mitre joins."""
    from shapely.geometry import Polygon
    from shapely.geometry.polygon import orient

    grown = Polygon(vertices).buffer(margin, join_style="mitre", mitre_limit=10.0)
    if grown.geom_type != "Polygon" or grown.is_empty or len(grown.interiors):
        raise ContractError("ORCA obstacle inflation must yield one simple polygon")
    ring = list(orient(grown, sign=1.0).exterior.coords)[:-1]
    return [(float(x), float(y)) for x, y in ring]


class OrcaHumanBackend:
    backend_id = "orca"

    def __init__(self) -> None:
        try:
            self._rvo2 = import_module("rvo2")
            self.backend_version = f"1+pyrvo2.{version('pyrvo2')}"
        except ImportError as exc:
            raise ConfigurationError(
                "ORCA requires the pinned pyrvo2 binding (human-orca extra)"
            ) from exc
        self._sim = None

    def reset(
        self, config: HumanBackendConfig, seed: int, entity_ids: tuple[str, ...]
    ) -> None:
        self._sim = None
        uint64(seed, "human backend seed")
        require_type(entity_ids, tuple, "human IDs")
        ordered_ids(
            tuple(identifier(key, "human ID") for key in entity_ids), "human IDs"
        )
        params = config.parameters
        if params.get("robot_profile") != _ROBOT_PROFILE:
            raise ConfigurationError(f"ORCA robot_profile must be {_ROBOT_PROFILE!r}")
        self._dt_s = (
            integer(config.control_dt_ns, "human control_dt_ns", minimum=1)
            / NS_PER_SECOND
        )
        self._speed = finite(params.get("speed_mps"), "humans.speed_mps")
        if self._speed < 0:
            raise ConfigurationError("humans.speed_mps must be nonnegative")
        self._goal_tolerance = positive(
            config.goal_tolerance_m, "humans.goal_tolerance_m"
        )
        self._max_speed = positive(config.max_speed_mps, "human max_speed_mps")
        self._acceleration = positive(
            config.max_acceleration_mps2, "human max_acceleration_mps2"
        )
        # D13-PROD: RVO2 keeps a disc of radius r off the walls. Articulated humans swing
        # their arms wider than r, so walls are inflated by ``wall_margin_m`` (measured as the
        # walk collider half-extent minus r) while agent-agent radii stay unchanged.
        self._wall_margin = finite(params.get("wall_margin_m", 0.0), "humans.wall_margin_m")
        if self._wall_margin < 0:
            raise ConfigurationError("humans.wall_margin_m must be nonnegative")
        self.behavior = CooperationController.from_config(config, entity_ids)
        self.last_desired_world = {}
        self._ids = entity_ids
        self._slots: dict[str, int] = {}
        self._robot_slot = None
        self._arrived: set[str] = set()
        self._sim = self._rvo2.PyRVOSimulator(
            self._dt_s,
            positive(params.get("neighbor_dist_m"), "humans.neighbor_dist_m"),
            integer(params.get("max_neighbors"), "humans.max_neighbors"),
            positive(params.get("time_horizon_s"), "humans.time_horizon_s"),
            positive(params.get("obstacle_horizon_s"), "humans.obstacle_horizon_s"),
            0.0,  # Per-agent radii arrive in the first HumanContext.
            self._max_speed,
        )

    def _initialize_scene(self, context: HumanContext) -> None:
        sim = self._sim
        for obstacle in sorted(context.obstacles, key=lambda item: item.entity_id):
            for polygon in obstacle.polygons:
                vertices = [(point.x, point.y) for point in polygon]
                twice_area = fsum(
                    x0 * y1 - x1 * y0
                    for (x0, y0), (x1, y1) in zip(
                        vertices, vertices[1:] + vertices[:1], strict=True
                    )
                )
                if twice_area == 0:
                    raise ContractError(
                        f"degenerate ORCA obstacle {obstacle.entity_id!r}"
                    )
                if twice_area < 0:
                    vertices = vertices[::-1]
                if self._wall_margin > 0:
                    vertices = _inflate(vertices, self._wall_margin)
                sim.addObstacle(vertices)
        sim.processObstacles()
        for human in context.humans:
            self._slots[human.entity_id] = sim.addAgent((human.pose.x, human.pose.y))
        self._robot_slot = sim.addAgent((context.robot_pose.x, context.robot_pose.y))

    def propose(self, context: HumanContext) -> tuple[HumanMotionRequest, ...]:
        sim = self._sim
        if sim is None or self._ids != tuple(
            human.entity_id for human in context.humans
        ):
            raise ContractError("ORCA backend requires reset with the current roster")
        if not self._ids:
            return ()
        if self._robot_slot is None:
            self._initialize_scene(context)
        robot = self._robot_slot
        observed_robot_velocity = (
            context.robot_world_velocity.linear_x,
            context.robot_world_velocity.linear_y,
        )
        sim.setAgentPosition(robot, (context.robot_pose.x, context.robot_pose.y))
        sim.setAgentVelocity(robot, observed_robot_velocity)
        sim.setAgentPrefVelocity(robot, observed_robot_velocity)
        sim.setAgentRadius(robot, context.robot_radius_m)
        sim.setAgentMaxSpeed(robot, hypot(*observed_robot_velocity))

        intents = (
            {intent.entity_id: intent for intent in self.behavior.update(context)}
            if self.behavior
            else {}
        )
        self.last_desired_world = {}
        for human in context.humans:
            slot = self._slots[human.entity_id]
            sim.setAgentPosition(slot, (human.pose.x, human.pose.y))
            sim.setAgentVelocity(
                slot, (human.velocity.linear_x, human.velocity.linear_y)
            )
            sim.setAgentRadius(slot, context.human_radius_m)
            intent = intents.get(human.entity_id)
            goal_x, goal_y = intent.goal if intent else (human.goal.x, human.goal.y)
            dx, dy = goal_x - human.pose.x, goal_y - human.pose.y
            distance = hypot(dx, dy)
            if distance <= self._goal_tolerance and not intent:
                self._arrived.add(human.entity_id)
            if human.entity_id in self._arrived:
                sim.setAgentMaxSpeed(slot, 0.0)
                preferred = _ZERO
            else:
                sim.setAgentMaxSpeed(slot, self._max_speed)
                speed = min(
                    intent.speed_mps if intent else self._speed,
                    goal_speed_limit(distance, self._dt_s, self._acceleration),
                )
                preferred = (
                    (dx / distance * speed, dy / distance * speed)
                    if distance > self._goal_tolerance
                    else _ZERO
                )
            sim.setAgentPrefVelocity(slot, preferred)
            self.last_desired_world[human.entity_id] = preferred
        sim.doStep()
        # Only velocities survive the solve. All internal positions/velocities
        # are overwritten from measured state on the next callback.
        return tuple(
            HumanMotionRequest(
                key,
                Velocity2D(
                    *(
                        _ZERO
                        if key in self._arrived
                        else sim.getAgentVelocity(self._slots[key])
                    )
                ),
                context.stamp.timestamp,
            )
            for key in self._ids
        )
