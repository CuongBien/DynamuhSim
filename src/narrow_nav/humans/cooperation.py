"""Opt-in pedestrian intent before a native operational solver.

Only the human backend reads this evidence. Coordinates are world XY and times are
integer nanoseconds from reset. Delays count human callbacks, not physics steps.
"""

from dataclasses import dataclass
from math import hypot

from narrow_nav.core.errors import ConfigurationError
from narrow_nav.core.states import HumanContext
from narrow_nav.core.validation import finite, identifier, integer, positive

XY = tuple[float, float]


@dataclass(frozen=True, slots=True)
class CooperationProfile:
    lookahead_s: float
    extra_clearance_m: float
    delay_ticks: int
    speed_scale: float
    lateral_m: float

    def __post_init__(self):
        for name in ("lookahead_s", "extra_clearance_m", "lateral_m"):
            if finite(getattr(self, name), name) < 0:
                raise ConfigurationError(f"{name} must be nonnegative")
        integer(self.delay_ticks, "delay_ticks")
        if not 0 < finite(self.speed_scale, "speed_scale") <= 1:
            raise ConfigurationError("cooperation speed_scale must be in (0,1]")


@dataclass(frozen=True, slots=True)
class Intent:
    entity_id: str
    goal: XY
    speed_mps: float
    direct_target: bool
    threat_since_ns: int | None
    response_since_ns: int | None
    closest_approach_s: float | None
    predicted_clearance_m: float | None
    reaction: str | None
    scheduled_event: str | None
    shoulder_yaw_offset_rad: float = 0.0


@dataclass(slots=True)
class _Encounter:
    detected_ns: int | None = None
    response_ns: int | None = None
    last_risk_ns: int | None = None
    target: XY | None = None


class CooperationController:
    @classmethod
    def from_config(cls, config, entity_ids):
        settings = config.parameters.get("cooperation")
        return None if settings is None else cls(settings, config, entity_ids)

    def __init__(self, settings, config, entity_ids):
        if settings.get("schema_version") != 1 or config.planar_world is None:
            raise ConfigurationError(
                "cooperation needs schema v1 and compiled planar geometry"
            )
        from .jupedsim_bridge.geometry import build_walkable

        self._polygon = build_walkable(config.planar_world).polygon
        self._centre_space = None
        # D13-PROD: a backend that keeps its human centres further from walls (ORCA
        # ``wall_margin_m``) must not be given lateral targets inside that band.
        self._wall_margin_m = finite(
            config.parameters.get("wall_margin_m", 0.0), "humans.wall_margin_m"
        )
        if self._wall_margin_m < 0:
            raise ConfigurationError("humans.wall_margin_m must be nonnegative")
        self._dt = config.control_dt_ns
        self._goal_tolerance = config.goal_tolerance_m
        self._advance_m = positive(settings["lateral_forward_m"], "lateral forward")
        self._release = (
            integer(settings["release_hold_ticks"], "release hold") * self._dt
        )
        self._actors = settings["actors"]
        if set(self._actors) != set(entity_ids):
            raise ConfigurationError("cooperation roster must match native actor IDs")
        self._profiles = {}
        for entity_id, actor in self._actors.items():
            reaction_class = actor["reaction_class_gt"]
            if reaction_class not in ("H1", "H2", "H3"):
                raise ConfigurationError("unknown cooperation class")
            profile = CooperationProfile(**actor["profile"])
            active = profile.lookahead_s > 0
            if active == (reaction_class == "H3") or (
                not active
                and (
                    profile.extra_clearance_m
                    or profile.delay_ticks
                    or profile.speed_scale != 1.0
                    or profile.lateral_m
                )
            ):
                raise ConfigurationError(
                    "H3 disables only the extra robot-specific initiative"
                )
            self._profiles[entity_id] = profile
            speed = positive(actor["preferred_speed_mps"], "preferred_speed_mps")
            if speed > config.max_speed_mps:
                raise ConfigurationError(
                    "preferred speed exceeds the human runtime cap"
                )
            if actor["group_id"] is not None:
                identifier(actor["group_id"], "group_id")
            for field in ("added_delay_ticks", "hesitation_ticks"):
                value = integer(actor[field], field)
                if reaction_class == "H3" and value:
                    raise ConfigurationError(
                        f"H3 does not support proactive {field}"
                    )
            shoulder_yaw = finite(
                actor.get("shoulder_yaw_offset_rad", 0.0), "shoulder_yaw_offset_rad"
            )
            if reaction_class == "H3" and shoulder_yaw != 0.0:
                raise ConfigurationError(
                    "H3 does not support proactive shoulder_yaw_offset_rad"
                )
            pause, turn = actor["pause"], actor["turn"]
            for event in (pause, turn):
                if event is not None and (
                    integer(event["start_ns"], "event onset") % self._dt
                    or not event["reason"]
                ):
                    raise ConfigurationError(
                        "scheduled event needs a reason and native-grid onset"
                    )
            if (
                pause is not None
                and integer(pause["duration_ns"], "pause duration", minimum=1)
                % self._dt
            ):
                raise ConfigurationError(
                    "pause duration must align with the human clock"
                )
            if turn is not None:
                x, y = turn["goal_xy_m"]
                finite(x, "turn x")
                finite(y, "turn y")
        for entity_id, actor in self._actors.items():
            legs = actor.get("route_legs") or ()
            previous = 0
            for leg in legs:
                x, y = leg["target_xy_m"]
                finite(x, "route leg x")
                finite(y, "route leg y")
                depart = integer(leg["depart_ns"], "route leg depart_ns")
                if depart % self._dt or depart < previous:
                    raise ConfigurationError(
                        "route legs need nondecreasing departures on the human clock"
                    )
                previous = depart
        self._encounters = {entity_id: _Encounter() for entity_id in entity_ids}
        self._turn_completed = set()
        # D-ENV E4 route schedule: current leg per human (waypoints, scheduled departures).
        self._leg_index = {entity_id: 0 for entity_id in entity_ids}
        self.last_intents: tuple[Intent, ...] = ()
        self.last_time_ns = None

    def update(self, context: HumanContext):
        from shapely.geometry import LineString, Point

        if self._centre_space is None:
            self._centre_space = self._polygon.buffer(
                -(context.human_radius_m + self._wall_margin_m + 0.001)
            )
            for actor in self._actors.values():
                if actor["turn"] and not self._centre_space.contains(
                    Point(actor["turn"]["goal_xy_m"])
                ):
                    raise ConfigurationError(
                        "scheduled waypoint does not fit the actor's footprint"
                    )
                for leg in actor.get("route_legs") or ():
                    if not self._centre_space.contains(Point(leg["target_xy_m"])):
                        raise ConfigurationError("route waypoint does not fit the actor's footprint")
        stamp_ns = context.stamp.timestamp.time_ns
        intents = []
        for human in context.humans:
            entity_id = human.entity_id
            actor = self._actors[entity_id]
            profile = self._profiles[entity_id]
            state = self._encounters[entity_id]
            source = (human.pose.x, human.pose.y)
            robot = (context.robot_pose.x, context.robot_pose.y)
            goal = (human.goal.x, human.goal.y)
            speed = actor["preferred_speed_mps"]
            pause, turn = actor["pause"], actor["turn"]
            event = None
            legs = actor.get("route_legs") or ()
            if legs:
                # Walk the scheduled legs in order; hold in place before a leg's departure.
                index = self._leg_index[entity_id]
                while index < len(legs) - 1 and hypot(
                    legs[index]["target_xy_m"][0] - source[0],
                    legs[index]["target_xy_m"][1] - source[1],
                ) <= self._goal_tolerance:
                    index += 1
                self._leg_index[entity_id] = index
                goal = tuple(legs[index]["target_xy_m"])
                if stamp_ns < legs[index]["depart_ns"]:
                    speed, event = 0.0, "scheduled_route_hold"
            if (
                turn
                and stamp_ns >= turn["start_ns"]
                and entity_id not in self._turn_completed
            ):
                waypoint = tuple(turn["goal_xy_m"])
                if (
                    hypot(waypoint[0] - source[0], waypoint[1] - source[1])
                    <= self._goal_tolerance
                ):
                    self._turn_completed.add(entity_id)
                else:
                    goal, event = waypoint, turn["reason"]
            paused = (
                pause
                and pause["start_ns"]
                <= stamp_ns
                < pause["start_ns"] + pause["duration_ns"]
            )
            if paused:
                event, speed = pause["reason"], 0.0

            dx, dy = goal[0] - source[0], goal[1] - source[1]
            distance = hypot(dx, dy)
            rx, ry = robot[0] - source[0], robot[1] - source[1]
            closest = clearance = None
            risk = False
            if profile.lookahead_s and speed and distance > self._goal_tolerance:
                ux, uy = dx / distance, dy / distance
                vx = context.robot_world_velocity.linear_x - speed * ux
                vy = context.robot_world_velocity.linear_y - speed * uy
                squared = vx * vx + vy * vy
                tau = -(rx * vx + ry * vy) / squared if squared else 0.0
                closest = min(max(tau, 0.0), profile.lookahead_s)
                clearance = (
                    hypot(rx + closest * vx, ry + closest * vy)
                    - context.robot_radius_m
                    - context.human_radius_m
                )
                risk = (
                    tau > 0
                    and clearance <= profile.extra_clearance_m
                    and self._polygon.covers(LineString((source, robot)))
                )
            if risk:
                if state.detected_ns is None:
                    state.detected_ns = stamp_ns
                state.last_risk_ns = stamp_ns
            elif (
                state.last_risk_ns is None
                or stamp_ns - state.last_risk_ns > self._release
                or paused
            ):
                state = self._encounters[entity_id] = _Encounter()

            reaction = None
            shoulder_yaw_rad = 0.0
            configured_shoulder_yaw = abs(float(actor.get("shoulder_yaw_offset_rad", 0.0)))
            if (
                state.detected_ns is not None
                and speed
                and distance > self._goal_tolerance
            ):
                delay = (profile.delay_ticks + actor["added_delay_ticks"]) * self._dt
                if (
                    state.response_ns is None
                    and risk
                    and stamp_ns - state.detected_ns >= delay
                ):
                    state.response_ns = stamp_ns
                    if profile.lateral_m:
                        nx, ny = -uy, ux
                        away = -1 if nx * rx + ny * ry > 0 else 1
                        side = (
                            source[0]
                            + min(distance, self._advance_m) * ux
                            + away * profile.lateral_m * nx,
                            source[1]
                            + min(distance, self._advance_m) * uy
                            + away * profile.lateral_m * ny,
                        )
                        if self._centre_space.contains(
                            Point(side)
                        ) and self._centre_space.covers(LineString((source, side))):
                            state.target = side
                if state.response_ns is not None:
                    if (
                        stamp_ns - state.response_ns
                        < actor["hesitation_ticks"] * self._dt
                    ):
                        speed, reaction = 0.0, "hesitate"
                    else:
                        speed *= profile.speed_scale
                        reaction = "slow"
                        if configured_shoulder_yaw > 0.0:
                            ux_cur, uy_cur = dx / distance, dy / distance
                            nx_cur, ny_cur = -uy_cur, ux_cur
                            away_sign = -1.0 if nx_cur * rx + ny_cur * ry > 0 else 1.0
                            shoulder_yaw_rad = away_sign * configured_shoulder_yaw
                            reaction = "step_slide_rotate"
                        if state.target is not None:
                            robot_stopped = (
                                hypot(
                                    context.robot_world_velocity.linear_x,
                                    context.robot_world_velocity.linear_y,
                                )
                                < 0.05
                            )
                            reached_target = (
                                hypot(
                                    state.target[0] - source[0],
                                    state.target[1] - source[1],
                                )
                                <= self._goal_tolerance
                            )
                            settled_at_side = (
                                stamp_ns - state.response_ns >= 5 * self._dt
                                and hypot(
                                    human.velocity.linear_x, human.velocity.linear_y
                                )
                                < 0.05
                            )
                            # Recheck the local target from the executed pose after native avoidance;
                            # release it once reached or settled if the robot is stationary so the human
                            # passes around the parked robot instead of deadlocking.
                            if not (
                                robot_stopped and (reached_target or settled_at_side)
                            ) and self._centre_space.covers(
                                LineString((source, state.target))
                            ):
                                goal = state.target
                                reaction = (
                                    "step_slide_rotate"
                                    if configured_shoulder_yaw > 0.0
                                    else "lateral_yield"
                                )
                            else:
                                state.target = None
            intents.append(
                Intent(
                    entity_id,
                    goal,
                    speed,
                    reaction in ("lateral_yield", "step_slide_rotate")
                    and state.target is not None,
                    state.detected_ns,
                    state.response_ns,
                    closest,
                    clearance,
                    reaction,
                    event,
                    shoulder_yaw_offset_rad=shoulder_yaw_rad,
                )
            )
        self.last_intents = tuple(intents)
        self.last_time_ns = stamp_ns
        return self.last_intents
