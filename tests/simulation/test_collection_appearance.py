"""The renderer-only appearance stream changes RGB and preserves native controls and states."""

from dataclasses import replace

from narrow_nav.core.actions import RobotAction
from narrow_nav.dataset.action_branching import _build_closed_loop_runtime
from narrow_nav.dataset.collection_runner import PROFILE_ROOT, collection_settings
from narrow_nav.navigation.trace import MPPITraceReader, MPPITraceRecorder
from narrow_nav.simulation.configuration import compose_config


def test_family_rgb_seed_preserves_depth_lidar_physics_and_mppi_bits(tmp_path):
    _, _, mppi, _, _ = collection_settings()
    cfg = compose_config(PROFILE_ROOT, overrides=(
        "robots=mecanum_robot", "sensors=full_p22_vga", "humans=orca", "scenarios=head_on",
        "simulation.observation_sensors=[depth,lidar,imu,wheel_encoder,odometry]",
    ))

    def measure(appearance, output):
        rt = _build_closed_loop_runtime(
            cfg, ep_id="appearance_test", mppi_cfg=mppi, mppi_seed=20261208,
            human_backend_id="orca", include_depth=True, capture_truth=True, appearance_seed=appearance,
        )
        trace = MPPITraceRecorder(episode_id="appearance_test", mppi_config=mppi, mppi_seed=20261208)
        snapshots, rgb, measurements = [], [], []
        try:
            rt.engine.load(cfg)
            observation = rt.engine.reset(seed=5083)
            rt.sync.ingest_observation(observation)
            for _ in range(5):
                measurements.append(tuple(replace(sample, rgb=None) for sample in rt.engine.get_captured_samples()))
                rgb.extend(sample.rgb.pixels for sample in rt.engine.get_captured_samples() if sample.rgb)
                truth = rt.engine.get_ground_truth()
                snapshots.append((truth.robot, truth.humans, rt.engine.get_clearance()))
                tick = observation.stamp.timestamp.tick
                view = rt.reader.build_view(observation.stamp.timestamp.time_ns, tick=tick, past_actions=())
                plan = rt.controller.plan(view)
                trace.record_plan(plan, tick=tick)
                result = rt.engine.step(RobotAction(truth.robot.entity_id, plan.cmd_filtered, truth.stamp.timestamp))
                trace.record_execution(plan_id=plan.plan_id, step_result=result)
                rt.sync.ingest_samples(result.sensor_samples)
                observation = result.observation
            trace.publish(output)
        finally:
            rt.engine.close()
        return measurements, snapshots, rgb, MPPITraceReader(output)

    sensors, physics, rgb, baseline = measure(None, tmp_path / "baseline")
    tinted_sensors, tinted_physics, tinted_rgb, tinted = measure(89433, tmp_path / "appearance")
    assert sensors == tinted_sensors and physics == tinted_physics
    assert len(rgb) == len(tinted_rgb) and rgb and any(a != b for a, b in zip(rgb, tinted_rgb, strict=True))
    for a, b in zip(baseline.plans, tinted.plans, strict=True):
        # Host elapsed time and its deadline flag are telemetry (D20 record_only) and are
        # never fed back to MPPI; the flag flips with host load.
        telemetry = ("planning_time_ms", "planning_deadline_exceeded")
        assert {k: v for k, v in a.items() if k not in telemetry} == {
            k: v for k, v in b.items() if k not in telemetry
        }
    for key, tensor in baseline.tensors.items():
        assert tensor.tobytes() == tinted.tensors[key].tobytes(), key
    assert baseline.executions == tinted.executions
