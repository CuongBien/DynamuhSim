"""Build self-contained MJCF from a resolved NarrowNav configuration."""

from copy import deepcopy
from dataclasses import dataclass
from hashlib import sha256
from math import cos, hypot, radians, sin
from pathlib import Path
from typing import Literal
from xml.etree import ElementTree as ET

import numpy as np
from omegaconf import DictConfig

from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.core.metadata import EpisodeConfig
from narrow_nav.core.types import NS_PER_SECOND
from narrow_nav.core.validation import positive
from narrow_nav.visualization.human_bundle import load_character
from narrow_nav.visualization.human_skin import SkinActor, append_visuals

from .configuration import (
    HumanProp,
    SceneGeometry,
    Spawn,
    _required,
    drive_from_config,
    mecanum_sensor_heights,
    validate_scene_config,
)
from .depth_config import (
    DepthCameraConfig,
    PinholeCalibration,
    depth_from_config,
    depth_optical_rotation,
)
from .lidar_config import LidarConfig, lidar_from_config
from .proprioception_config import (
    ImuConfig,
    OdometryConfig,
    WheelEncoderConfig,
    imu_from_config,
    odometry_from_config,
    wheel_encoder_from_config,
)
from .robot_controller import DriveProfile
from .world_assets import MJCF_ROOT, WorldAsset
from .world_geometry import Circle, Rectangle


@dataclass(frozen=True, slots=True)
class BuiltWorld:
    mjcf: str
    scene: SceneGeometry
    episode: EpisodeConfig
    source_sha256: tuple[tuple[str, str], ...] = ()
    skin_actors: tuple[SkinActor, ...] = ()
    visual_assets: tuple[tuple[str, bytes], ...] = ()
    depth_camera: DepthCameraConfig | None = None
    lidar: LidarConfig | None = None
    imu: ImuConfig | None = None
    wheel_encoder: WheelEncoderConfig | None = None
    odometry: OdometryConfig | None = None
    human_collider_mode: Literal["fixed_cylinder", "articulated"] = "fixed_cylinder"
    # How a body yaw offset is shown on the skeleton (D13-PROD); see HumanVisuals.
    human_body_twist_mode: Literal["whole_body", "upper_body", "none"] = "whole_body"


def _read_mjcf(root: Path, path: str, sources: list[tuple[str, str]]) -> ET.Element:
    content = (root / path).read_bytes()
    sources.append((path, sha256(content).hexdigest()))
    return ET.fromstring(content)


def _numbers(*values: float) -> str:
    return " ".join(format(value, ".17g") for value in values)


def _set_camera_intrinsics(camera: ET.Element, calibration: PinholeCalibration) -> None:
    width, height = calibration.width, calibration.height
    camera.attrib.pop("fovy", None)
    camera.set("resolution", f"{width} {height}")
    camera.set("sensorsize", _numbers(width * 1e-5, height * 1e-5))
    camera.set("focalpixel", _numbers(calibration.fx_px, calibration.fy_px))
    # RealSense indexes pixel centres from the top-left.
    camera.set(
        "principalpixel",
        _numbers(
            width / 2 - calibration.cx_px - 0.5, height / 2 - calibration.cy_px - 0.5
        ),
    )


def _add_box(
    parent: ET.Element,
    name: str,
    kind: str,
    rect: Rectangle,
    z_min: float,
    z_max: float,
) -> None:
    ET.SubElement(
        parent,
        "geom",
        name=name,
        attrib={"class": kind},
        pos=_numbers(
            (rect.x_min + rect.x_max) / 2,
            (rect.y_min + rect.y_max) / 2,
            (z_min + z_max) / 2,
        ),
        size=_numbers(
            (rect.x_max - rect.x_min) / 2,
            (rect.y_max - rect.y_min) / 2,
            (z_max - z_min) / 2,
        ),
    )


def _add_environment(
    worldbody: ET.Element, scene: SceneGeometry, sources: list[tuple[str, str]]
) -> None:
    spec = scene.spec
    if isinstance(spec, WorldAsset):
        worldbody.extend(ET.fromstring(spec.worldbody))
        sources.append((spec.relative_path, spec.fingerprint))
    else:
        for index, floor in enumerate(scene.collision.floors):
            _add_box(worldbody, f"floor_{index}", "floor", floor, -0.1, 0)
        proxy_ids = {prop.entity_id for prop in scene.human_props}
        for index, wall in enumerate(scene.collision.walls):
            if isinstance(wall, Circle):
                # D-ENV E4 pillar: a static obstacle (SC), named so the GT classifies it.
                name = f"pillar_{index}"
                height = 1.7 if name in proxy_ids else spec.wall_height_m
                ET.SubElement(
                    worldbody,
                    "geom",
                    name=name,
                    attrib={"class": "wall"},
                    type="cylinder",
                    pos=_numbers(wall.x, wall.y, height / 2),
                    size=_numbers(wall.radius_m, height / 2),
                )
                continue
            kind = "obstacle" if index >= len(scene.collision.walls) - len(spec.boxes_xywh_m) else "wall"
            height = max(wall.x_max - wall.x_min, wall.y_max - wall.y_min) if kind == "obstacle" else spec.wall_height_m
            _add_box(worldbody, f"{kind}_{index}", "wall", wall, 0, height)
        if spec.layout in ("blind_corner", "passing_bay"):
            _add_box(
                worldbody,
                "yield_bay_main_cap",
                "wall",
                scene.collision.floors[-1],
                spec.yield_bay_opening_height_m,
                spec.wall_height_m,
            )
    for actor in (scene.robot, *scene.humans):
        for marker, point in (("start", actor.pose), ("goal", actor.goal)):
            ET.SubElement(
                worldbody,
                "site",
                name=f"{actor.entity_id}/{marker}",
                pos=_numbers(point.x, point.y, 0.005),
                size="0.045 0.005",
                type="cylinder",
                rgba="0.2 0.7 0.4 0.6" if marker == "goal" else "0.2 0.4 0.8 0.6",
            )


def _place_actor(body: ET.Element, spawn: Spawn, z: float) -> None:
    body.set("pos", _numbers(spawn.pose.x, spawn.pose.y, z))
    half_yaw = spawn.pose.yaw / 2
    body.set("quat", _numbers(cos(half_yaw), 0, 0, sin(half_yaw)))
    for node in body.iter():
        if "name" in node.attrib:
            node.set("name", f"{spawn.entity_id}/{node.attrib['name']}")
    body.set("name", spawn.entity_id)


def _add_robot(
    worldbody: ET.Element,
    root: ET.Element,
    spawn: Spawn,
    config: DictConfig,
    mjcf_root: Path,
    sources: list[tuple[str, str]],
) -> None:
    drive = drive_from_config(config)
    mass = positive(_required(config, "robots.mass_kg"), "robots.mass_kg")
    wheel_mass = positive(
        _required(config, "robots.wheel_mass_kg"), "robots.wheel_mass_kg"
    )
    wheel_width = positive(
        _required(config, "robots.wheel_width_m"), "robots.wheel_width_m"
    )
    template = "mobile_robot" if drive.drive == "differential" else "mecanum_robot"
    robot = _read_mjcf(mjcf_root, f"models/robots/{template}/robot.xml", sources)
    body = robot.find("worldbody/body")
    if drive.drive == "differential":
        _configure_differential(
            body, spawn.radius_m, drive, mass, wheel_mass, wheel_width
        )
    else:
        mounts_mass = _configure_mecanum_mounts(body, drive.wheel_radius_m, config)
        _configure_mecanum(
            body, spawn.radius_m, drive, mass, wheel_mass, wheel_width, mounts_mass
        )

    _place_actor(body, spawn, drive.wheel_radius_m)
    worldbody.append(body)
    actuators = robot.find("actuator")
    for actuator in actuators:
        actuator.set(
            "ctrlrange",
            _numbers(-drive.wheel_speed_limit_radps, drive.wheel_speed_limit_radps),
        )
        for attribute in ("name", "joint"):
            actuator.set(attribute, f"{spawn.entity_id}/{actuator.attrib[attribute]}")
    root.append(actuators)


def _configure_differential(
    body: ET.Element,
    radius: float,
    drive: DriveProfile,
    mass: float,
    wheel_mass: float,
    wheel_width: float,
) -> None:
    wheel_radius, separation = drive.wheel_radius_m, drive.wheel_separation_m
    if mass <= 2 * wheel_mass:
        raise ConfigurationError("robots.mass_kg must exceed the total wheel mass")
    if (
        separation <= wheel_width
        or hypot(wheel_radius, (separation + wheel_width) / 2) > radius
    ):
        raise ConfigurationError(
            "robot wheels must be separated and fit inside the robot footprint"
        )

    chassis = body.find("geom[@name='chassis_collision']")
    chassis.set("size", _numbers(radius, 0.055))
    chassis.set("mass", _numbers(mass - 2 * wheel_mass))
    body.find("geom[@name='chassis_visual']").set("size", _numbers(0.9 * radius, 0.05))

    for side, direction in (("left", 1), ("right", -1)):
        wheel = body.find(f"body[@name='{side}_wheel']")
        wheel.set("pos", _numbers(0, direction * separation / 2, 0))
        tire = wheel.find("geom")
        tire.set("size", _numbers(wheel_radius, wheel_width / 2))
        tire.set("mass", _numbers(wheel_mass))
    support_radius = min(0.018, 0.15 * radius)
    for name, direction in (("front_support", 1), ("rear_support", -1)):
        support = body.find(f"geom[@name='{name}']")
        support.set("size", _numbers(support_radius))
        support.set(
            "pos", _numbers(direction * 0.6 * radius, 0, support_radius - wheel_radius)
        )


def _configure_mecanum_mounts(
    body: ET.Element, wheel_radius: float, config: DictConfig
) -> float:
    """Place sensor origins relative to the nominal ground under the wheel axles."""
    lidar = body.find("body[@name='base_scan']")
    camera = body.find("body[@name='camera_link']")
    lidar_height, camera_height = mecanum_sensor_heights(config)
    lidar_z, camera_z = lidar_height - wheel_radius, camera_height - wheel_radius
    for sensor, z in ((lidar, lidar_z), (camera, camera_z)):
        x, y, _ = map(float, sensor.get("pos").split())
        sensor.set("pos", _numbers(x, y, z))

    housing = lidar.find("geom[@name='lidar_collision']")
    lidar_bottom = (
        lidar_z
        + float(housing.get("pos").split()[-1])
        - float(housing.get("size").split()[-1])
    )
    crossbar = camera.find("geom[@name='camera_crossbar']")
    crossbar_bottom = (
        camera_z
        + float(crossbar.get("pos").split()[-1])
        - float(crossbar.get("size").split()[-1])
    )
    imu = body.find("body[@name='imu_link']")
    mounts_mass = sum(
        float(inertial.get("mass"))
        for link in (imu, lidar, camera)
        for inertial in link.findall(".//inertial")
    )
    for mount_name, post_names, top in (
        ("lidar_pedestal", ("lidar_pedestal_post",), lidar_bottom),
        (
            "camera_mast",
            (
                "camera_mast_post_front_left",
                "camera_mast_post_rear_left",
                "camera_mast_post_front_right",
                "camera_mast_post_rear_right",
            ),
            crossbar_bottom,
        ),
    ):
        mount = body.find(f"body[@name='{mount_name}']")
        deck = float(mount.get("pos").split()[-1])
        half_height = positive((top - deck) / 2, f"{mount_name} half-height")
        for post_name in post_names:
            post = mount.find(f"geom[@name='{post_name}']")
            *cross_section, _ = map(float, post.get("size").split())
            px, py, _ = map(float, post.get("pos").split())
            post.set("size", _numbers(*cross_section, half_height))
            post.set("pos", _numbers(px, py, half_height))
        mounts_mass += sum(float(geom.get("mass")) for geom in mount.findall("geom"))
    return mounts_mass


def _configure_mecanum(
    body: ET.Element,
    radius: float,
    drive: DriveProfile,
    mass: float,
    wheel_mass: float,
    wheel_width: float,
    mounts_mass: float,
) -> None:
    wheel_radius, separation = drive.wheel_radius_m, drive.wheel_separation_m
    chassis = body.find("inertial")
    chassis_mass = mass - 4 * wheel_mass - mounts_mass
    if chassis_mass <= 0:
        raise ConfigurationError(
            "robots.mass_kg must exceed the total wheel and mount mass"
        )
    roller_radius = 0.15 * wheel_radius
    half_projection = wheel_width / 4
    wheel_envelope = (
        hypot(wheel_radius - roller_radius, half_projection) + roller_radius
    )
    if (
        separation <= wheel_width
        or drive.wheelbase_m <= 2 * wheel_envelope
        or max(
            hypot(0.12, 0.10),
            hypot(
                drive.wheelbase_m / 2 + wheel_envelope, separation / 2 + wheel_width / 2
            ),
        )
        > radius
    ):
        raise ConfigurationError(
            "mecanum chassis and separated wheels must fit inside the robot footprint"
        )
    inertia_scale = chassis_mass / float(chassis.get("mass"))
    nominal_inertia = map(float, chassis.get("diaginertia").split())
    chassis.set(
        "diaginertia",
        _numbers(*(value * inertia_scale for value in nominal_inertia)),
    )
    chassis.set("mass", _numbers(chassis_mass))
    body.find("site[@name='base_footprint']").set("pos", _numbers(0, 0, -wheel_radius))
    for name, x_sign, y_sign, roller_sign in zip(
        drive.wheels, (1, 1, -1, -1), (1, -1, 1, -1), (-1, 1, 1, -1), strict=True
    ):
        wheel = body.find(f"body[@name='{name}_wheel']")
        wheel.set(
            "pos", _numbers(x_sign * drive.wheelbase_m / 2, y_sign * separation / 2, 0)
        )
        hub = wheel.find("inertial")
        hub.set("mass", _numbers(0.98 * wheel_mass))
        scale = wheel_mass / 0.25 * (wheel_radius / 0.04) ** 2
        hub.set(
            "diaginertia",
            _numbers(*(value * scale for value in (0.00012, 0.00020, 0.00012))),
        )
        # Keep the display hub inside the rollers so their diagonal axes are visible.
        wheel.find("geom").set(
            "size", _numbers(wheel_radius - 2 * roller_radius, 0.3 * wheel_width)
        )
        roller = wheel.find("replicate/body")
        roller.set("pos", _numbers(0, 0, roller_radius - wheel_radius))
        geom = roller.find("geom")
        geom.set("size", _numbers(roller_radius))
        geom.set(
            "mass",
            _numbers(0.02 * wheel_mass / int(wheel.find("replicate").get("count"))),
        )
        geom.set(
            "fromto",
            _numbers(
                -half_projection,
                -roller_sign * half_projection,
                0,
                half_projection,
                roller_sign * half_projection,
                0,
            ),
        )


def _add_humans(
    worldbody: ET.Element,
    humans: tuple[Spawn, ...],
    mjcf_root: Path,
    sources: list[tuple[str, str]],
    *,
    skinned: bool,
    articulated: bool = False,
) -> None:
    if not humans:
        return
    pedestrian = _read_mjcf(mjcf_root, "models/humans/pedestrian.xml", sources).find(
        "worldbody/body"
    )
    for spawn in humans:
        body = deepcopy(pedestrian)
        collision = body.find("geom[@name='collision']")
        collision.set("size", _numbers(spawn.radius_m, 0.85))
        if articulated:
            # Keep the legacy cylinder as an inactive reference/broad-phase visual in group 4
            # (contype=0, conaffinity=0) so physics contacts and LiDAR group 3 use only the
            # pose-dependent articulated multi-colliders attached to the Quaternius bones.
            collision.set("group", "4")
            collision.set("contype", "0")
            collision.set("conaffinity", "0")
        visual = body.find("geom[@name='visual']")
        if skinned:
            body.remove(visual)
        else:
            visual.set("size", _numbers(0.8 * spawn.radius_m, 0.78))
        _place_actor(body, spawn, 0)
        worldbody.append(body)


# Character of the k-th human (roster order, then props): the D13 profile records this cycle
# (``character_assignment``) and D-ENV computes each human's walk half-width from it.
CHARACTER_CYCLE = ("casual_male", "casual_female")


def _skin_actors(
    scene: SceneGeometry,
    mjcf_root: Path,
    sources: list[tuple[str, str]],
    *,
    clip_provenance: bool = False,
) -> tuple[SkinActor, ...]:
    characters = {}
    actors = []
    for index, spawn in enumerate((*scene.humans, *scene.human_props)):
        character_id = CHARACTER_CYCLE[index % len(CHARACTER_CYCLE)]
        if character_id not in characters:
            relative = Path("assets/humans") / character_id
            try:
                character = load_character(mjcf_root / relative)
                if character.identifier != character_id:
                    raise ValueError(f"expected character {character_id}")
            except (OSError, KeyError, TypeError, ValueError) as exc:
                raise ConfigurationError(f"{relative}: {exc}") from exc
            sources.extend(
                ((relative / file).as_posix(), digest)
                for file, digest in character.source_sha256
            )
            # D13-PROD provenance: each animation clip by content digest, when clips move the
            # articulated colliders. Fixed-cylinder worlds keep their qualified fingerprints
            # (the clips are already inside the character.npz digest above).
            if clip_provenance:
                sources.extend(
                    ((relative / "clips" / name).as_posix(), digest)
                    for name, digest in character.clip_sha256
                )
            characters[character_id] = character
        pose = spawn.pose
        actors.append(
            SkinActor(
                spawn.entity_id,
                characters[character_id],
                (pose.x, pose.y, pose.yaw),
                fixed=isinstance(spawn, HumanProp),
                seat_height_m=spawn.seat_height_m
                if isinstance(spawn, HumanProp)
                else None,
                idle_offset_s=index * 0.41,
            )
        )
    return tuple(actors)


def build_world(config: DictConfig, *, mjcf_root: Path = MJCF_ROOT) -> BuiltWorld:
    """Generate a scene without opening a renderer or mutating the input files."""
    episode, scene = validate_scene_config(config, mjcf_root=mjcf_root)
    depth = depth_from_config(config)
    lidar = lidar_from_config(config)
    imu = imu_from_config(config)
    wheel_encoder = wheel_encoder_from_config(config)
    odometry = odometry_from_config(config)
    sources: list[tuple[str, str]] = []
    root = ET.Element("mujoco", model=config.worlds.id)
    defaults = _read_mjcf(mjcf_root, "templates/world_defaults.xml", sources)
    defaults.find("option").set(
        "timestep", _numbers(episode.physics_dt_ns / NS_PER_SECOND)
    )
    root.extend(defaults)
    worldbody = ET.SubElement(root, "worldbody")
    _add_environment(worldbody, scene, sources)
    skinned = config.simulation.get("human_visuals") == "quaternius"
    collider_mode = config.simulation.get("human_collider_mode", "fixed_cylinder")
    articulated = collider_mode == "articulated"
    if skinned:
        for prop in scene.human_props:
            worldbody.find(f"geom[@name='{prop.entity_id}']").set("group", "3")
    try:
        _add_robot(worldbody, root, scene.robot, config, mjcf_root, sources)
        if depth is not None:
            calibration = depth.calibration
            camera_name = f"{scene.robot.entity_id}/depth_camera"
            camera_body = worldbody.find(f".//camera[@name='{camera_name}']/..")
            if camera_body is None:
                raise ConfigurationError("D435i camera is missing from the robot MJCF")
            camera = camera_body.find(f"camera[@name='{camera_name}']")
            rotation = np.asarray(depth_optical_rotation(depth.upward_pitch_deg))
            camera.set("xyaxes", _numbers(*rotation[:, 0], *-rotation[:, 1]))
            camera_module = camera_body.find(
                f"body[@name='{scene.robot.entity_id}/camera_module']"
            )
            if camera_module is not None:
                camera_module.set(
                    "euler", _numbers(0.0, -radians(depth.upward_pitch_deg), 0.0)
                )
            _set_camera_intrinsics(camera, calibration)
            camera.set("ipd", _numbers(calibration.baseline_m))
            width, height = calibration.width, calibration.height
            if depth.rgb is not None:
                rgb = depth.rgb
                rgb_rotation = rotation @ np.asarray(rgb.rotation_to_depth)
                depth_position = np.fromstring(camera.attrib["pos"], sep=" ")
                rgb_position = depth_position + rotation @ rgb.translation_to_depth_m
                rgb_camera = ET.SubElement(
                    camera_body,
                    "camera",
                    name=f"{scene.robot.entity_id}/rgb_camera",
                    pos=_numbers(*rgb_position),
                    xyaxes=_numbers(*rgb_rotation[:, 0], *-rgb_rotation[:, 1]),
                )
                _set_camera_intrinsics(rgb_camera, rgb)
            visual = root.find("visual")
            if visual is None:
                visual = ET.SubElement(root, "visual")
            buffer = visual.find("global")
            if buffer is None:
                buffer = ET.SubElement(visual, "global")
            buffer.set("offwidth", str(max(width, int(buffer.get("offwidth", 640)))))
            buffer.set("offheight", str(max(height, int(buffer.get("offheight", 480)))))
        if lidar is not None:
            site = worldbody.find(
                f".//site[@name='{scene.robot.entity_id}/base_scan_origin']"
            )
            if site is None:
                raise ConfigurationError(
                    "LiDAR base_scan_origin site is missing from the robot MJCF"
                )
        if imu is not None:
            imu_site = worldbody.find(
                f".//site[@name='{scene.robot.entity_id}/imu_link_origin']"
            )
            if imu_site is None:
                raise ConfigurationError(
                    "IMU imu_link_origin site is missing from the robot MJCF"
                )
        if wheel_encoder is not None:
            drive = drive_from_config(config)
            for wheel in drive.wheels:
                joint = worldbody.find(
                    f".//joint[@name='{scene.robot.entity_id}/{wheel}_axle']"
                )
                if joint is None:
                    raise ConfigurationError(
                        f"wheel joint {wheel}_axle is missing from the robot MJCF"
                    )
        _add_humans(
            worldbody,
            scene.humans,
            mjcf_root,
            sources,
            skinned=skinned,
            articulated=articulated,
        )
    except ConfigurationError:
        raise
    except ContractError as exc:
        raise ConfigurationError(str(exc)) from exc
    actors = (
        _skin_actors(scene, mjcf_root, sources, clip_provenance=articulated) if skinned else ()
    )
    assets = (
        append_visuals(
            root,
            {actor.actor_id: actor.character for actor in actors},
            initial_poses={actor.actor_id: actor.initial_bones() for actor in actors},
            articulated_colliders=articulated,
        )
        if actors
        else {}
    )
    return BuiltWorld(
        ET.tostring(root, encoding="unicode"),
        scene,
        episode,
        tuple(sources),
        actors,
        tuple(assets.items()),
        depth,
        lidar,
        imu,
        wheel_encoder,
        odometry,
        collider_mode,
        config.simulation.get("human_body_twist_mode", "whole_body"),
    )
