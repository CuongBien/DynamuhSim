"""INTEGRATE (2026-12-08): collection runtime of plan p1-v7 and the native reset gate.

Plans up to p1-v6 stored the catalog base runtime (proxy visuals, ``fixed_cylinder``
default, no cooperation block, no wall margin). These tests pin the replacement: every p1-v7
record carries the approved articulated D13 profile and its H1-H3 cooperation block, the
collector refuses anything else, and the native reset gate builds the collector's runtime.
"""

import json
from copy import deepcopy
from pathlib import Path

import pytest

from narrow_nav.dataset.collection_runtime import (
    check_collection_runtime,
    collection_runtime_pin,
    resolve_collection_runtime,
)
from narrow_nav.dataset.native_reset import case_backends, case_runtime, reset_case
from narrow_nav.evaluation.scenario_cards import fingerprint

ROOT = Path(__file__).resolve().parents[2]
V4 = ROOT / "data/catalogs/p1/v4/catalog.json"


@pytest.fixture(scope="module")
def catalog():
    return json.loads(V4.read_bytes())


def _case(catalog, case_id):
    return next(c for c in catalog["cases"] if c["case_id"] == case_id)


def _record(catalog, case, backend, cls, seed=7):
    runtime = case_runtime(case, backend, 0.5, seed)
    resolved = resolve_collection_runtime(
        runtime, case, backend=backend, cooperation_class=cls, episode_seed=seed, catalog=catalog
    )
    return {"logical_index": 1, "case_id": case["case_id"], "backend": backend,
            "cooperation_profile_candidate": cls, "resolved_runtime_config": resolved,
            "config_sha256": fingerprint(resolved), "episode_seed": seed}


def test_resolution_pins_articulated_profile_and_cooperation(catalog):
    case = _case(catalog, "fa_head_on_w120")
    pin = collection_runtime_pin(catalog)
    profile = pin["human_articulation_profile"]
    assert profile["human_collider_mode"] == "articulated"
    assert profile["human_visuals"] == "quaternius"
    assert profile["human_body_twist_mode"] == "none"
    assert profile["release_excluded_variants"] == {"step_slide_rotate": "requires_sidestep_clip_v1_1"}
    assert set(profile["clip_sha256"]) == {"casual_male", "casual_female"}
    for backend, cls in (("orca", "H1"), ("avm_jupedsim", "H2"), ("csm_jupedsim", "H3"),
                         ("sfm_jupedsim", "H1"), ("scripted_noncoop", "NC")):
        record = _record(catalog, case, backend, cls)
        sim = record["resolved_runtime_config"]["simulation"]
        assert sim["human_collider_mode"] == "articulated" and sim["human_visuals"] == "quaternius"
        assert sim["human_articulation_profile"]["profile_sha256"] == profile["profile_sha256"]
        humans = record["resolved_runtime_config"]["humans"]
        assert humans["wall_margin_m"] == pytest.approx(0.10539184119800915)
        if backend == "scripted_noncoop":
            assert "cooperation" not in humans
        else:
            actors = humans["cooperation"]["actors"].values()
            assert {a["reaction_class_gt"] for a in actors} == {cls}
            assert {a["behavior_profile"] for a in actors} == {f"cooperation_v1:{cls}:steady"}
        check_collection_runtime(record, pin)


def test_collector_check_refuses_fixed_cylinder_and_mislabelled_rows(catalog):
    case = _case(catalog, "fa_head_on_w120")
    pin = collection_runtime_pin(catalog)
    legacy = deepcopy(case["base_runtime_config"])
    legacy["humans"] = deepcopy(case["backend_configs"]["orca"])
    row = {"logical_index": 3, "case_id": case["case_id"], "backend": "orca",
           "cooperation_profile_candidate": "H1", "resolved_runtime_config": legacy,
           "config_sha256": fingerprint(legacy)}
    with pytest.raises(ValueError, match="human_collider_mode"):
        check_collection_runtime(row, pin)
    record = _record(catalog, case, "orca", "H1")
    record["cooperation_profile_candidate"] = "H3"
    with pytest.raises(ValueError, match="cooperation class"):
        check_collection_runtime(record, pin)
    record = _record(catalog, case, "orca", "H1")
    record["resolved_runtime_config"]["simulation"]["human_collider_mode"] = "fixed_cylinder"
    with pytest.raises(ValueError, match="human_collider_mode"):
        check_collection_runtime(record, pin)
    with pytest.raises(ValueError, match="NC"):
        _record(catalog, case, "scripted_noncoop", "H1")


def test_case_backends_follow_nc_and_b4_exclusions(catalog):
    for case in catalog["cases"][:200]:
        backends = case_backends(case, catalog["profile"]["backends"])
        assert ("scripted_noncoop" in backends) == case["solvability"]["noncooperative_allowed"]
        assert not set(backends) & set(case.get("backend_exclusions", {}))


def test_native_reset_gate_builds_the_articulated_collection_runtime(catalog):
    # The PIPE smoke failure (in_crossing_w150_v4_t019): the runtime compiled the junction at
    # x = 0 instead of the qualified shifted centre. Native reset of every allowed backend at
    # both jitter ends must pass with the articulated collider and the shifted junction.
    case = _case(catalog, "in_crossing_w150_v4_t019")
    assert case["base_runtime_config"]["worlds"]["intersection_center_x_m"] == pytest.approx(0.5787875744234438)
    result = reset_case(case, catalog, repo=ROOT)
    assert result["ok"], result
    assert set(result["runs"]) == {f"{b}|{e}" for b in case_backends(case, catalog["profile"]["backends"])
                                   for e in ("nominal", "max_jitter")}
    assert {run["human_collider_mode"] for run in result["runs"].values()} == {"articulated"}


def test_native_reset_gate_reports_a_spawn_outside_free_space(catalog):
    case = deepcopy(_case(catalog, "in_crossing_w150_v4_t019"))
    # Undo the D-WORLD-2 junction shift: the 2D-qualified spawn is outside the compiled world.
    case["base_runtime_config"]["worlds"]["intersection_center_x_m"] = 0.0
    result = reset_case(case, catalog, repo=ROOT)
    assert not result["ok"]
    errors = {run.get("error") for run in result["runs"].values()}
    assert "ConfigurationError: human_01.initial_pose is outside collision-free space" in errors


def _shortest_case(catalog, card):
    cases = [c for c in catalog["cases"] if c["scenario_card_id"] == card]
    return min(cases, key=lambda c: (c["shortest_feasible_path_m"], c["case_id"]))


@pytest.mark.parametrize("card", ["BC", "FA", "FP", "IN", "MG", "ND", "OS", "OT"])
def test_articulated_appearance_changes_rgb_only(catalog, card, tmp_path):
    """Family appearance seed on/off under the articulated collection runtime: RGB differs;
    depth, LiDAR, IMU/odometry, ground truth, clearance and every MPPI tensor match bit for bit."""
    from dataclasses import replace

    from omegaconf import OmegaConf

    from narrow_nav.core.actions import RobotAction
    from narrow_nav.dataset.action_branching import _build_closed_loop_runtime
    from narrow_nav.dataset.collection_runner import collection_settings
    from narrow_nav.dataset.episode_archive import OBSERVATION_STREAMS
    from narrow_nav.navigation.trace import MPPITraceReader, MPPITraceRecorder

    sensors, _, mppi, _, _ = collection_settings()
    case = _shortest_case(catalog, card)
    backend = "orca" if "orca" not in case.get("backend_exclusions", {}) else "avm_jupedsim"
    record = _record(catalog, case, backend, "H2", seed=20261208)
    cfg = OmegaConf.create(record["resolved_runtime_config"])
    cfg.sensors = sensors
    cfg.simulation.observation_sensors = list(OBSERVATION_STREAMS)

    def measure(appearance, output):
        rt = _build_closed_loop_runtime(
            cfg, ep_id="appearance_articulated", mppi_cfg=mppi, mppi_seed=11, human_backend_id=backend,
            include_depth=True, capture_truth=True, appearance_seed=appearance,
        )
        assert rt.world.human_collider_mode == "articulated"
        trace = MPPITraceRecorder(episode_id="appearance_articulated", mppi_config=mppi, mppi_seed=11)
        samples, states, rgb = [], [], []
        try:
            rt.engine.load(cfg)
            observation = rt.engine.reset(seed=record["episode_seed"])
            rt.sync.ingest_observation(observation)
            for _ in range(8):
                captured = rt.engine.get_captured_samples()
                samples.append(tuple(replace(s, rgb=None) for s in captured))
                rgb.extend(s.rgb.pixels for s in captured if s.rgb)
                truth = rt.engine.get_ground_truth()
                states.append((truth.robot, truth.humans, rt.engine.get_clearance()))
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
        return samples, states, rgb, MPPITraceReader(output)

    samples, states, rgb, plain = measure(None, tmp_path / "plain")
    tinted_samples, tinted_states, tinted_rgb, tinted = measure(appearance_seed_for(case), tmp_path / "tinted")
    assert samples == tinted_samples and states == tinted_states
    assert rgb and len(rgb) == len(tinted_rgb) and any(a != b for a, b in zip(rgb, tinted_rgb, strict=True))
    # Host wall-clock telemetry (D20 record_only): recorded, never fed back to the command.
    telemetry = ("planning_time_ms", "planning_deadline_exceeded")
    for a, b in zip(plain.plans, tinted.plans, strict=True):
        assert {k: v for k, v in a.items() if k not in telemetry} == {
            k: v for k, v in b.items() if k not in telemetry
        }
    for key, tensor in plain.tensors.items():
        assert tensor.tobytes() == tinted.tensors[key].tobytes(), key
    assert plain.executions == tinted.executions


def appearance_seed_for(case):
    from narrow_nav.dataset.collection_plan import appearance_seed

    return appearance_seed(fingerprint((case["case_id"], "appearance_test")))


def test_collector_check_accepts_scenes_without_moving_humans(catalog):
    # OS_CLUTTER may place 0 crossing walkers: the cooperation block is empty, not mislabelled.
    case = next(c for c in catalog["cases"] if c["people_count"] == 0 and "orca" not in c.get("backend_exclusions", {}))
    pin = collection_runtime_pin(catalog)
    record = _record(catalog, case, "orca", "H2")
    assert record["resolved_runtime_config"]["humans"]["cooperation"]["actors"] == {}
    check_collection_runtime(record, pin)
    record["resolved_runtime_config"]["humans"]["cooperation"]["actors"]["ghost"] = {
        "reaction_class_gt": "H2", "behavior_profile": "cooperation_v1:H2:steady"}
    record["config_sha256"] = fingerprint(record["resolved_runtime_config"])
    with pytest.raises(ValueError, match="cooperation roster"):
        check_collection_runtime(record, pin)
