from math import cos, hypot, radians, sin

import mujoco
import pytest

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.core.types import Twist2D
from narrow_nav.simulation.configuration import compose_config
from narrow_nav.simulation.mujoco_engine import MuJoCoEngine
from narrow_nav.simulation.robot_controller import MECANUM_WHEELS
from narrow_nav.simulation.world_builder import build_world


def _run(engine, velocity, ticks):
    for _ in range(ticks):
        robot = engine.get_ground_truth().robot
        result = engine.step(RobotAction(robot.entity_id, velocity, robot.timestamp))
    return result


def test_differential_limits_drive_and_stop():
    engine = MuJoCoEngine()
    engine.load(compose_config(overrides=("robots.wheel_speed_limit_radps=5",)))
    engine.reset()
    initial = engine.get_ground_truth().robot
    _run(engine, Twist2D(0, 0, 0), 40)
    idle = engine.get_ground_truth().robot
    assert hypot(idle.pose.x - initial.pose.x, idle.pose.y - initial.pose.y) < 1e-4
    with pytest.raises(ContractError, match="linear_y"):
        _run(engine, Twist2D(0, 0.2, 0), 1)
    first = _run(engine, Twist2D(10, 0, 0), 1)
    assert first.requested.robot.velocity.linear_x == 10
    assert first.limited.robot.velocity.linear_x == pytest.approx(0.05)
    forward = _run(engine, Twist2D(10, 0, 0), 19)
    assert forward.limited.robot.velocity.linear_x == pytest.approx(0.35)
    assert 0.2 < forward.ground_truth.robot.pose.x - initial.pose.x < 0.4
    assert abs(forward.ground_truth.robot.pose.y - initial.pose.y) < 0.01
    assert forward.executed.robot.velocity.linear_x > 0.25
    stopped = engine.stop()
    assert stopped.requested.robot.velocity.linear_x == 0
    assert stopped.limited.robot.velocity.linear_x == pytest.approx(0.30)
    for _ in range(20):
        stopped = engine.stop()
    assert stopped.limited.robot.velocity.linear_x == 0
    assert abs(stopped.executed.robot.velocity.linear_x) < 0.01

    engine.reset()
    turn = _run(engine, Twist2D(0, 0, 0.7), 30)
    assert turn.limited.robot.velocity.angular_z == pytest.approx(0.7)
    assert turn.ground_truth.robot.pose.yaw > 0.6
    assert turn.executed.robot.velocity.angular_z > 0.5
    engine.close()


def test_mecanum_sdf_dimensions_and_physical_strafe():
    config = compose_config(overrides=("robots=mecanum_robot",))
    model = mujoco.MjSpec.from_string(build_world(config).mjcf).compile()
    assert model.nu == 4 and model.njnt == 53
    assert model.body_subtreemass[model.body("robot").id] == pytest.approx(4.7)
    assert tuple(model.geom("robot/chassis_collision").size) == pytest.approx(
        (0.12, 0.10, 0.04)
    )
    assert tuple(model.body("robot/front_left_wheel").pos) == pytest.approx(
        (0.08, 0.10, 0)
    )
    for name in MECANUM_WHEELS:
        hub = model.geom(f"robot/{name}_hub_visual")
        assert tuple(hub.size[:2]) == pytest.approx((0.028, 0.009))
        assert hub.contype == hub.conaffinity == 0
    assert tuple(model.cam_resolution[model.camera("robot/depth_camera").id]) == (
        424,
        240,
    )
    assert (
        model.site("robot/base_scan_origin").id >= 0
        and model.site("robot/imu_link_origin").id >= 0
    )
    engine = MuJoCoEngine()
    engine.load(config)
    for direction in (1, -1):
        engine.reset()
        initial = engine.get_ground_truth().robot.pose
        strafe = _run(engine, Twist2D(0, direction * 0.4, 0), 20)
        pose = strafe.ground_truth.robot.pose
        assert direction * (pose.y - initial.y) > 0.25
        assert abs(pose.x - initial.x) < 0.02 and abs(pose.yaw - initial.yaw) < 0.05
        assert direction * strafe.executed.robot.velocity.linear_y > 0.25
    engine.reset()
    turn = _run(engine, Twist2D(0, 0, 0.8), 20)
    assert turn.ground_truth.robot.pose.yaw > 0.5
    engine.close()


@pytest.mark.parametrize(
    ("overrides", "lidar_height", "camera_height"),
    [
        ((), 0.20, 0.50),
        (
            ("robots.wheel_radius_m=0.05", "robots.depth_camera_height_m=0.55"),
            0.20,
            0.55,
        ),
    ],
)
def test_mecanum_sensor_heights_and_mounts(overrides, lidar_height, camera_height):
    built = build_world(compose_config(overrides=("robots=mecanum_robot", *overrides)))
    model = mujoco.MjModel.from_xml_string(built.mjcf, dict(built.visual_assets))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    ground = data.site("robot/base_footprint").xpos[2]
    base_xy = data.site("robot/base_footprint").xpos[:2]
    lidar = data.site("robot/base_scan_origin").xpos
    camera = data.camera("robot/depth_camera")
    assert ground == pytest.approx(0)
    assert lidar[:2] == pytest.approx((base_xy[0] + 0.070, base_xy[1]))
    assert lidar[2] - ground == pytest.approx(lidar_height)
    assert camera.xpos[:2] == pytest.approx(base_xy)
    assert camera.xpos[2] - ground == pytest.approx(camera_height)
    pitch = radians(5.0)
    assert tuple(-camera.xmat.reshape(3, 3)[:, 2]) == pytest.approx(
        (cos(pitch), 0.0, sin(pitch))
    )
    assert model.body_subtreemass[model.body("robot").id] == pytest.approx(4.7)

    def limits(name):
        geom = model.geom(f"robot/{name}")
        half_height = geom.size[
            1 if geom.type.item() == mujoco.mjtGeom.mjGEOM_CYLINDER else 2
        ]
        center = data.geom(geom.id).xpos[2]
        return center - half_height, center + half_height

    deck = limits("chassis_collision")[1]
    assert limits("lidar_pedestal_post") == pytest.approx(
        (deck, limits("lidar_collision")[0])
    )
    crossbar_bottom, crossbar_top = limits("camera_crossbar")
    for post_name, expected_x, expected_y in (
        ("camera_mast_post_front_left", 0.010, 0.085),
        ("camera_mast_post_rear_left", -0.010, 0.085),
        ("camera_mast_post_front_right", 0.010, -0.085),
        ("camera_mast_post_rear_right", -0.010, -0.085),
    ):
        post_geom = model.geom(f"robot/{post_name}")
        assert post_geom.type.item() == mujoco.mjtGeom.mjGEOM_CYLINDER
        assert post_geom.size[0] == pytest.approx(0.002)  # 4 mm diameter rod
        assert data.geom(post_geom.id).xpos[0] == pytest.approx(
            base_xy[0] + expected_x
        )
        assert data.geom(post_geom.id).xpos[1] == pytest.approx(
            base_xy[1] + expected_y
        )
        assert limits(post_name) == pytest.approx((deck, crossbar_bottom))
    # Verify exact 2.0 cm center-to-center spacing between the two rods on each side.
    for side in ("left", "right"):
        front_x = data.geom(model.geom(f"robot/camera_mast_post_front_{side}").id).xpos[0]
        rear_x = data.geom(model.geom(f"robot/camera_mast_post_rear_{side}").id).xpos[0]
        assert front_x - rear_x == pytest.approx(0.020)
    assert crossbar_top == pytest.approx(limits("camera_bracket")[0])


def test_mecanum_rejects_a_sensor_mount_below_the_deck():
    config = compose_config(
        overrides=("robots=mecanum_robot", "robots.lidar_height_m=0.1")
    )
    with pytest.raises(ConfigurationError, match="lidar_pedestal half-height"):
        build_world(config)
