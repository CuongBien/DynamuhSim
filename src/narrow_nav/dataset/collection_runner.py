"""Execute and validate natural and D12b branches for a frozen collection family."""

import json
import os
import platform
from dataclasses import asdict
from functools import lru_cache
from hashlib import sha256
from importlib.metadata import PackageNotFoundError, version
from pathlib import Path

import numpy as np
from omegaconf import OmegaConf

from narrow_nav.core.actions import RobotAction
from narrow_nav.evaluation.p5_protocol import (
    evaluate_p5_episode,
    load_p5_protocol_config,
)
from narrow_nav.evaluation.scenario_cards import fingerprint
from narrow_nav.navigation import load_mppi_baseline_config
from narrow_nav.navigation.trace import (
    MPPITraceReader,
    MPPITraceRecorder,
    load_mppi_trace_profile,
)
from narrow_nav.perception.policy_view import ActionSubtick, assert_policy_view_clean
from narrow_nav.simulation.configuration import compose_config

from .action_branching import (
    AnchorContext,
    _build_closed_loop_runtime,
    _extract_cooperation_state,
    _extract_exogenous_human_schedule,
    _hash_canonical,
    _sensor_sample_fingerprint,
    _trace_row_for_p5,
    build_branch_set_specs,
    detect_interaction_events,
    execute_branch_family,
    load_action_branching_config,
    run_natural_reference_episode,
    validate_pre_collection_horizon_consistency,
)
from .collection_plan import appearance_seed, file_sha256
from .episode_archive import (
    OBSERVATION_STREAMS,
    EpisodeObservations,
    NativeArchiveWriter,
    branch_json,
    iter_jsonl,
    read_json,
    write_json,
)
from .scenarios import prepare_episode
from .trace_storage_policy import (
    check_profile_matches_policy,
    load_trace_storage_policy,
    select_trace_profile,
    verify_mppi_sampled_provenance,
)

ROOT = Path(__file__).resolve().parents[3]
PROFILE_ROOT = ROOT / "configs"
TRACE_CHUNK_TICKS = 64


def runtime_stamp(platform_id: str) -> dict:
    if platform_id not in ("local", "colab"):
        raise ValueError("platform must be local or colab")
    packages = {}
    for package in ("narrow-nav", "numpy", "mujoco", "shapely", "jupedsim", "pyrvo2", "rvo2"):
        try:
            packages[package] = version(package)
        except PackageNotFoundError:
            continue
    runtime = {
        "python": platform.python_version(), "system": platform.system(),
        "machine": platform.machine(), "libc": platform.libc_ver(),
        "packages": packages, "mujoco_gl": os.environ.get("MUJOCO_GL", "platform_default"),
    }
    return {"platform": platform_id, "runtime": runtime, "runtime_sha256": fingerprint(runtime)}


@lru_cache(maxsize=1)
def collection_settings():
    gate = validate_pre_collection_horizon_consistency(repo_root=ROOT)
    if not gate["consistent"]:
        raise ValueError(f"pre-collection horizon gate failed: {gate}")
    source = compose_config(PROFILE_ROOT, overrides=(
        "robots=mecanum_robot", "sensors=full_p22_vga",
        "simulation.observation_sensors=[depth,lidar,imu,wheel_encoder,odometry]",
    ))
    sensors = OmegaConf.to_container(source.sensors, resolve=True)
    for name, sensor in sensors.items():
        if isinstance(sensor, dict) and sensor.get("noise", {}).get("enabled", False):
            raise ValueError(f"D04-CLEAN failed for {name}")
    branch = load_action_branching_config(PROFILE_ROOT / "dataset/action_branching_v4.yaml")
    if branch.stress_test_safety_disabled or not branch.safety_shield_active_on_interventions:
        raise ValueError("collection requires the shield on every intervention")
    if branch.branch_set is None or branch.branch_set.k != 4 or branch.anchor_policy is None:
        raise ValueError("collection requires the D12b event and four-branch profile")
    return (
        sensors, branch, load_mppi_baseline_config(PROFILE_ROOT / "navigation/mppi_baseline_v1.yaml"),
        load_p5_protocol_config(PROFILE_ROOT / "evaluation/p5_protocol_v1.yaml"),
        load_trace_storage_policy(PROFILE_ROOT / "dataset/d11_trace_storage_v1.yaml"),
    )


def _profile_for(record: dict, policy: dict, phase: str):
    name = select_trace_profile(record, policy, phase=phase)["profile"]
    profile, digest = load_mppi_trace_profile(ROOT / policy["trace_config"], name)
    check_profile_matches_policy(record, profile, policy, phase=phase)
    return profile, digest


def collection_profile(phase: str, *, natural_only: bool) -> str:
    paths = (
        "sensors/full_p22.yaml", "sensors/full_p22_vga.yaml", "sensors/d435i_vga.yaml",
        "navigation/mppi_baseline_v1.yaml", "navigation/mppi_trace_v1.yaml",
        "dataset/action_branching_v4.yaml", "dataset/d11_trace_storage_v1.yaml",
        "evaluation/p5_protocol_v1.yaml",
    )
    return fingerprint({"phase": phase, "natural_only": natural_only,
                        "configs": {relative: file_sha256(PROFILE_ROOT / relative) for relative in paths}})


def _append_json(stream, value) -> None:
    stream.write(json.dumps(value, sort_keys=True, allow_nan=False) + "\n")


def _anchor_entries(result, family_id):
    for event in result["events"]:
        for role in ("early", "late"):
            timestamp = getattr(event, f"{role}_anchor_time_ns")
            if timestamp is not None:
                yield AnchorContext(
                    family_id, event.interaction_event_id, role, timestamp,
                    event.early_anchor_time_ns, event.member_entity_ids, result["anchor_policy_id"],
                )


def _record_stamp(record, catalog, scope, platform_id, phase, appearance, natural_only, machine_id=None):
    geometry = record["geometry_sha256"]
    card = record["scenario_card_id"]
    novelty = catalog.get("world_diversity_v2", {}).get("eval_iou_by_geometry", {}).get(geometry, {})
    score = novelty.get("by_card", {}).get(card, novelty.get("iou_max_train"))
    return {
        **scope, **runtime_stamp(platform_id),
        "logical_episode_id": record["branch_family_id"], "branch_family_id": record["branch_family_id"],
        "split_group_id": record["split_group_id"], "record_index": record["logical_index"],
        "split": record["split"], "case_id": record["case_id"], "scenario_card_id": card,
        "geometry_sha256": geometry, "width_nominal_m": record.get("width_nominal_m"),
        "cooperation_class": record["cooperation_profile_candidate"],
        "backend": record["backend"], "complexity_tier": record.get("complexity", {}).get("complexity_tier"),
        "iou_max_train": score, "appearance_seed": appearance, "config_sha256_planned": record["config_sha256"],
        "phase": phase, "collection_profile_sha256": collection_profile(phase, natural_only=natural_only),
        "collection_mode": "natural_smoke" if natural_only else "family",
        # D19-PARITY (researcher 2026-12-09): each episode names the machine that collected it.
        "machine_id": machine_id,
    }


def collect_family(record, catalog, run, *, scope, platform_id, phase, natural_only=False, machine_id=None):
    sensors, branch, mppi, p5, policy = collection_settings()
    storage, trace_digest = _profile_for(record, policy, phase)
    if release := catalog.get("dataset_v1_release"):
        # INTEGRATE: the dataset v1 catalog only runs records with the pinned collection
        # runtime (articulated colliders, cooperation class); never a fixed_cylinder row.
        # Q1 (2026-12-09): only p1-v8 records, whose engine goal test is the P5 goal test the
        # episode is evaluated with (p1-v7 ended episodes at 0.1 m instead of epsilon_g).
        from .collection_runtime import check_collection_runtime
        from .goal_termination import check_goal_termination

        if record.get("generator_version") != "p1-v8":
            raise ValueError("the dataset v1 catalog requires a p1-v8 plan record")
        check_collection_runtime(record, release["collection_runtime"])
        check_goal_termination(record["resolved_runtime_config"], p5)
    locked = prepare_episode(record, catalog, repo=ROOT)
    cfg = OmegaConf.create(OmegaConf.to_container(locked, resolve=True))
    cfg.sensors = sensors
    cfg.simulation.observation_sensors = list(OBSERVATION_STREAMS)
    family_id = record["branch_family_id"]
    appearance = appearance_seed(family_id)
    mppi_seed = record["seed_streams"]["robot_policy"]["global"]
    episode_seed = record["episode_seed"]
    sim_args = {
        "episode_seed": episode_seed, "mppi_seed": mppi_seed, "mppi_cfg": mppi,
        "human_backend_id": record["backend"], "appearance_seed": appearance,
    }
    if natural_only:
        detection = {"events": [], "per_human": [], "anchor_policy_id": branch.anchor_policy.definition_id}
    else:
        reference = run_natural_reference_episode(cfg, episode_label=f"family_{family_id}", **sim_args)
        detection = detect_interaction_events(
            reference, branch.anchor_policy, min_prefix_history_ns=branch.min_prefix_history_ns,
            grid_dt_ns=branch.dataset_grid_dt_ns, goal_xy=tuple(record["robot_init_state"]["goal_world_m"]),
            goal_tolerance_m=p5.goal_tolerance_m,
        )
    anchors = list(_anchor_entries(detection, family_id))
    dt = int(cfg.simulation.control_dt_ns)
    stamp = _record_stamp(record, catalog, scope, platform_id, phase, appearance, natural_only, machine_id)
    stamp["human_slots"] = max(c["people_count"] for c in catalog["cases"])
    _record_natural(
        cfg, run, stamp, record, mppi, p5, storage, trace_digest, mppi_seed, episode_seed,
        {anchor.anchor_time_ns // dt for anchor in anchors},
    )
    write_json(run / "interaction_anchors.json", {
        **detection, "events": [event.to_dict() for event in detection["events"]],
    })
    (run / "branches").mkdir()
    for context in anchors:
        specs, _ = build_branch_set_specs(
            branch, logical_episode_id=family_id, interaction_event_id=context.interaction_event_id,
            anchor_role=context.anchor_role,
        )
        result = execute_branch_family(
            cfg, branch_family_id=family_id, split=record["split"], anchor_time_ns=context.anchor_time_ns,
            anchor_context=context, branch_cfg=branch, branch_specs=specs, p5_protocol=p5,
            shortest_feasible_path_m=record["shortest_feasible_path_m"],
            scene_feasibility_status=record["feasibility_class"],
            n_max=stamp["human_slots"], **sim_args,
        )
        key = f"{context.interaction_event_id}_{context.anchor_role}"
        write_json(run / "branches" / f"{key}.json", branch_json(result))
    verify_family(run)
    return read_json(run / "manifest.json")


def _record_natural(cfg, run, stamp, record, mppi, p5, storage, trace_digest,
                    mppi_seed, episode_seed, anchors):
    family_id = stamp["branch_family_id"]
    rt = _build_closed_loop_runtime(
        cfg, ep_id=f"family_{family_id}", mppi_cfg=mppi, mppi_seed=mppi_seed, human_backend_id=record["backend"],
        include_depth=True, capture_truth=True, appearance_seed=stamp["appearance_seed"],
    )
    engine = rt.engine
    rows, events, past_actions, chunks = [], [], [], []

    def new_trace():
        return MPPITraceRecorder(
            episode_id=f"family_{family_id}", mppi_config=mppi, storage_profile=storage,
            trace_config_sha256=trace_digest, mppi_seed=mppi_seed, full_retention_ticks=anchors,
        )

    def flush(trace, end_tick):
        path = f"trace/{len(chunks):05d}"
        trace.publish(run / path)
        MPPITraceReader(run / path).verify_integrity()
        chunks.append({"path": path, "from_tick": end_tick - trace.num_plans, "to_tick": end_tick - 1})

    try:
        engine.load(cfg)
        observation = engine.reset(seed=episode_seed)
        truth = engine.get_ground_truth()
        rt.sync.ingest_observation(observation)
        _extract_exogenous_human_schedule(rt.backend)
        rows.append(_trace_row_for_p5(truth, engine.get_clearance()))
        trace = new_trace()
        with NativeArchiveWriter(run, engine, engine.get_archive_scene(), rt.bundle) as out:
            out.record(observation)
            for slot in observation.sensors:
                if slot.sample is not None:
                    _append_json(out.fingerprints, {"publication_ns": 0, **_sensor_sample_fingerprint(slot.sample)})
            while engine.get_metadata().status == "running":
                tick = observation.stamp.timestamp.tick
                timestamp = observation.stamp.timestamp.time_ns
                view = rt.reader.build_view(timestamp, tick=tick, past_actions=past_actions)
                assert_policy_view_clean(view)
                plan = rt.controller.plan(view)
                if tick in anchors:
                    _append_json(out.anchor_evidence, {
                        "tick": tick, "human_backend": _extract_cooperation_state(rt.backend),
                        "tracker": {"status": view.human_tracks.status, "valid_mask": view.human_tracks.valid_mask.tolist(),
                                    "tracks_sha256": sha256(np.ascontiguousarray(view.human_tracks.tracks).tobytes()).hexdigest()},
                    })
                trace.record_plan(plan, tick=tick)
                step = engine.step(RobotAction(truth.robot.entity_id, plan.cmd_filtered, truth.stamp.timestamp))
                trace.record_execution(plan_id=plan.plan_id, step_result=step)
                observation, truth = step.observation, step.ground_truth
                end = observation.stamp.timestamp.time_ns
                limited = step.limited.robot.velocity
                past_actions.append(ActionSubtick(timestamp, end, limited.linear_x, limited.linear_y, limited.angular_z))
                rt.sync.ingest_samples(step.sensor_samples)
                for sample in step.sensor_samples:
                    _append_json(out.fingerprints, {"publication_ns": end, **_sensor_sample_fingerprint(sample)})
                rows.append(_trace_row_for_p5(truth, step.clearance, intentional_wait=plan.safety_override,
                                              safety_override_reason=plan.safety_override_reason))
                events.extend(asdict(event) for event in step.contacts)
                out.record(observation, step)
                if trace.num_plans == TRACE_CHUNK_TICKS or step.terminated or step.truncated:
                    flush(trace, tick + 1)
                    trace = new_trace()
        metadata = engine.get_metadata()
        actors = (rt.world.scene.robot, *rt.world.scene.humans)
        evaluation = evaluate_p5_episode(
            rows, events, timing={"robot_control_dt_ns": int(cfg.simulation.control_dt_ns),
                                  "physics_dt_ns": int(cfg.simulation.physics_dt_ns)},
            end_reason=metadata.end_reason, infra_valid=True,
            goals={actor.entity_id: (actor.goal.x, actor.goal.y) for actor in actors},
            radii={actor.entity_id: actor.radius_m for actor in actors}, protocol=p5,
            shortest_feasible_path_m=record["shortest_feasible_path_m"],
            scene_feasibility_status=record["feasibility_class"], last_valid_tick=metadata.last_valid_tick,
        )
        if evaluation["data_validity_status"] != "VALID_KEEP_FOR_DATASET":
            raise ValueError(f"P5 quarantines the episode: {evaluation['quarantine_reasons']}")
        write_json(run / "p5_evaluation.json", evaluation)
        out.finish({
            **stamp, "trace_profile": storage.profile_name, "mppi_trace_config_sha256": trace_digest,
            "trace_chunks": chunks, "terminal_time_ns": observation.stamp.timestamp.time_ns,
            "mppi_seed": mppi_seed, "mppi_config_sha256": mppi.config_sha256,
            "include_structured_candidates": mppi.include_structured_candidates,
            "native_control_dt_ns": int(cfg.simulation.control_dt_ns),
            "appearance_profile": "render_only_v1", "candidate_channel": "trace",
            "branching_ratio": {"observational": 1, "interventional": 1, "branches_per_anchor": 4},
        })
    finally:
        engine.close()


def _physics_row(row):
    def state(actor):
        pose, v = actor["pose"], actor["velocity"]
        return [pose["x"], pose["y"], pose["yaw"], v["linear_x"], v["linear_y"]]
    robot = row["robot"]
    return {"tick": row["tick"], "time_ns": row["time_ns"],
            "robot": [*state(robot), robot["velocity"]["angular_z"]],
            "humans": [[actor["entity_id"], *state(actor)] for actor in row["humans"]]}


def _prefix_from_archive(run, manifest, tick, trace):
    end = tick * manifest["native_control_dt_ns"]
    physics = [_physics_row(row) for row in iter_jsonl(run / "ground_truth.jsonl") if row["tick"] <= tick]
    samples = [{k: v for k, v in row.items() if k != "publication_ns"}
               for row in iter_jsonl(run / "ground_truth/prefix_samples.jsonl") if row["publication_ns"] <= end]
    evidence = next(row for row in iter_jsonl(run / "ground_truth/anchor_evidence.jsonl") if row["tick"] == tick)
    anchor = trace.anchor_plan(tick)
    mppi = {f"{key}_sha256": sha256(np.ascontiguousarray(anchor[key]).tobytes()).hexdigest()
            for key in ("optimized_controls", "sampled_controls", "candidate_costs")}
    mppi["cmd_filtered"] = anchor["plan_record"]["cmd_filtered"]
    parts = [_hash_canonical(value) for value in (physics, evidence["human_backend"], samples, evidence["tracker"], mppi)]
    return {
        **dict(zip(("physics_gt_sha256", "human_backend_exogenous_sha256", "sensor_queue_sha256",
                    "tracker_state_sha256", "mppi_controller_sha256"), parts, strict=True)),
        "anchor_time_ns": end, "anchor_tick": tick, "sensor_sample_count_up_to_anchor": len(samples),
        "overall_sha256": _hash_canonical(parts),
    }


def verify_family(run: Path) -> None:
    archive = EpisodeObservations(run)
    manifest = archive.manifest
    terminal = manifest["terminal_time_ns"]
    for sensor in OBSERVATION_STREAMS:
        profile = manifest[f"{sensor}_stream"]["profile"]
        latency = manifest[f"{sensor}_stream"]["latency_ns"]
        fps = profile.get("capture_fps")
        expected_count = 1 + (terminal * fps // 1_000_000_000 if fps else terminal // profile["period_ns"])
        count = 0
        for sample in archive.samples(sensor):
            if (sample.capture_time_ns > terminal or sample.available_time_ns != sample.capture_time_ns + latency
                    or sample.sample_index != count):
                raise ValueError(f"invalid {sensor} capture clock")
            if sensor == "depth" and (sample.rgb.width, sample.rgb.height) != (640, 480):
                raise ValueError("expected paired native VGA RGB-D")
            count += 1
        if count != expected_count or count != manifest["raw_streams"][sensor]["sample_count"]:
            raise ValueError(f"incomplete {sensor} archive")
    expected_start = 0
    for chunk in manifest["trace_chunks"]:
        if chunk["from_tick"] != expected_start:
            raise ValueError("discontinuous MPPI trace chunks")
        expected_start = chunk["to_tick"] + 1
    if expected_start != manifest["step_count"]:
        raise ValueError("MPPI trace does not cover the natural episode")
    branches_root = run / "branches"
    if any(path.suffix != ".json" or not path.is_file() for path in branches_root.iterdir()):
        raise ValueError("branch storage accepts only typed branch records")
    for path in branches_root.glob("*.json"):
        result = read_json(path)
        if result["branch_count"] != 4 or len(result["branches"]) != 4:
            raise ValueError("incomplete intervention family")
        if result["branch_family_id"] != manifest["branch_family_id"] or result["split"] != manifest["split"]:
            raise ValueError("branch does not reference the archived natural episode")
        dt = manifest["native_control_dt_ns"]
        tick = result["anchor_time_ns"] // dt
        chunk = next(c for c in manifest["trace_chunks"] if c["from_tick"] <= tick <= c["to_tick"])
        trace = MPPITraceReader(run / chunk["path"])
        prefix = _prefix_from_archive(run, manifest, tick, trace)
        for branch in result["branches"]:
            selection = branch.get("alternative_selection")
            if selection and selection["logical_episode_id"] != manifest["branch_family_id"]:
                raise ValueError("fourth branch selection did not use the plan family ID")
            if (branch["prefix_fingerprint"] != prefix or branch["stress_test_safety_disabled"]
                    or any(key in branch for key in ("observations", "sensor_samples", "raw_streams"))):
                raise ValueError("branch violates the archive prefix or sensor-retention contract")
            if branch["candidate_source_kind"] == "mppi_sampled":
                verify_mppi_sampled_provenance(
                    branch, trace, control_dt_ns=dt,
                    include_structured_candidates=manifest["include_structured_candidates"],
                )
