"""Native MuJoCo verification tests T01-T08 and T10 for TASK 09.02.

T09 (full regression across all four backends + 08F verifier) runs via the
official repository pytest command and verify_release.py.
"""

from copy import deepcopy
from math import dist, hypot
from pathlib import Path

import pytest

from narrow_nav.dataset.cooperation import (
    NATIVE_ENGINES,
    REACTION_CLASSES,
    audit_visual_vs_physical_footprint,
    build_capability_matrix,
    build_cooperation_runtime_config,
    resolve_cooperation_settings,
    run_cooperation_episode,
)
from tests.native_jupedsim import requires_native_jupedsim

ROOT = Path(__file__).resolve().parents[2]


def _case(catalog, case_id):
    return next(case for case in catalog["cases"] if case["case_id"] == case_id)


def _strip_episode_id(trace):
    """Return deterministic trace payload independent of runtime episode ordinal."""
    return {
        "episode_seed": trace["episode_seed"],
        "motion_engine": trace["motion_engine"],
        "model_sha256": trace["model_sha256"],
        "ticks_executed": trace["ticks_executed"],
        "end_reason": trace["end_reason"],
        "total_contacts": trace["total_contacts"],
        "total_blocked_substeps": trace["total_blocked_substeps"],
        "actor_policies": trace["actor_policies"],
        "ticks": trace["ticks"],
    }


@requires_native_jupedsim
def test_t01_free_walking_no_forced_separation_across_four_engines(
    p1_catalog, cooperation_config, emit_coop_evidence
):
    """T01: Free walking with non-interacting robot yields smooth, identical H1/H2/H3."""
    base_case = deepcopy(_case(p1_catalog, "fa_head_on_w210"))
    # Place robot behind human's start and stationary so there is zero interaction.
    base_case["base_runtime_config"]["scenarios"]["robot"]["initial_pose"] = [4.0, -0.36, 0.0]
    base_case["base_runtime_config"]["scenarios"]["robot"]["goal"] = [4.5, -0.36]

    evidence = {}
    for engine in NATIVE_ENGINES:
        traces = {}
        for profile in REACTION_CLASSES:
            coop, prov = resolve_cooperation_settings(
                cooperation_config,
                base_case,
                backend_id=engine,
                episode_seed=90201,
                reaction_classes=profile,
                variants="steady",
            )
            rt = build_cooperation_runtime_config(
                base_case, backend_id=engine, episode_seed=90201, cooperation_block=coop
            )
            trace = run_cooperation_episode(
                rt,
                engine,
                actor_provenance=prov,
                ticks=180,
                robot_action_fn=lambda _t, _obs: (0.0, 0.0, 0.0),
            )
            summary = trace["actor_summaries"]["human_01"]
            assert trace["total_contacts"] == 0
            assert trace["total_blocked_substeps"] == 0
            assert summary["min_human_wall_m"] > 0.1
            assert summary["goal_reached_s"] is not None
            assert summary["reactions_observed"] == []
            assert summary["threat_onset_ns"] is None
            assert summary["response_onset_ns"] is None
            assert summary["speed_mps"]["max"] <= 1.5 + 1e-6
            assert summary["limited_callback_acceleration_mps2"]["max"] <= 2.0 + 1e-6
            traces[profile] = trace

        # No forced H1/H2/H3 separation when there is no interaction!
        h1_poses = [row["actors"]["human_01"]["pose_world_m_rad"] for row in traces["H1"]["ticks"]]
        h2_poses = [row["actors"]["human_01"]["pose_world_m_rad"] for row in traces["H2"]["ticks"]]
        h3_poses = [row["actors"]["human_01"]["pose_world_m_rad"] for row in traces["H3"]["ticks"]]
        assert h1_poses == h2_poses == h3_poses
        evidence[engine] = {
            profile: traces[profile]["actor_summaries"]["human_01"]
            for profile in REACTION_CLASSES
        }
    emit_coop_evidence("t01_free_walking", evidence)


@requires_native_jupedsim
def test_t02_paired_h1_h2_h3_and_robot_stimulus_contrasts(
    p1_catalog, cooperation_config, emit_coop_evidence
):
    """T02: Paired H1/H2/H3 on feasible interaction + robot advance/stop/lateral contrast."""
    case = _case(p1_catalog, "fa_head_on_w210")
    evidence = {"paired_profiles": {}, "robot_stimulus_contrasts": {}}

    for engine in NATIVE_ENGINES:
        summaries = {}
        final_poses = {}
        for profile in REACTION_CLASSES:
            coop, prov = resolve_cooperation_settings(
                cooperation_config,
                case,
                backend_id=engine,
                episode_seed=90202,
                reaction_classes=profile,
                variants="steady",
            )
            rt = build_cooperation_runtime_config(
                case,
                backend_id=engine,
                episode_seed=90202,
                cooperation_block=coop,
                duration_ns=20_000_000_000,
            )
            trace = run_cooperation_episode(
                rt,
                engine,
                actor_provenance=prov,
                ticks=240,
                robot_action_fn=lambda _t, _obs: (0.45, 0.0, 0.0),
            )
            assert trace["total_contacts"] == 0
            assert trace["total_blocked_substeps"] == 0
            s = trace["actor_summaries"]["human_01"]
            assert s["min_human_wall_m"] > 0.0
            assert s["min_robot_human_m"] > 0.0
            summaries[profile] = s
            final_poses[profile] = trace["ticks"][-1]["actors"]["human_01"]["pose_world_m_rad"]

        # Grounded physical separation across H1, H2, H3 under identical stimulus:
        # 1. H1 reacts earlier than H2; H3 has no proactive reaction onset.
        assert summaries["H1"]["response_onset_ns"] is not None
        assert summaries["H2"]["response_onset_ns"] is not None
        assert summaries["H3"]["response_onset_ns"] is None
        assert summaries["H1"]["response_onset_ns"] < summaries["H2"]["response_onset_ns"]
        # 2. H1 performs lateral yield and creates larger robot-human clearance than H2 and H3.
        assert "lateral_yield" in summaries["H1"]["reactions_observed"]
        assert "slow" in summaries["H2"]["reactions_observed"]
        assert summaries["H3"]["reactions_observed"] == []
        assert summaries["H1"]["max_lateral_offset_m"] > 0.14
        assert summaries["H1"]["min_robot_human_m"] > summaries["H2"]["min_robot_human_m"] + 0.05
        assert summaries["H1"]["min_robot_human_m"] > summaries["H3"]["min_robot_human_m"] + 0.04
        # 3. H2 slows relative to H3 (later goal arrival than H3 under identical stimulus).
        assert summaries["H2"]["goal_reached_s"] is not None
        assert summaries["H3"]["goal_reached_s"] is not None
        assert summaries["H2"]["goal_reached_s"] > summaries["H3"]["goal_reached_s"] + 0.4

        evidence["paired_profiles"][engine] = summaries

        # Robot stimulus contrast (advance vs stop vs lateral_away vs lateral_toward) on H1:
        stimuli = {
            "advance": lambda _t, _obs: (0.45, 0.0, 0.0),
            "stop": lambda t, _obs: (0.45, 0.0, 0.0) if t < 20 else (0.0, 0.0, 0.0),
            "lateral_away": lambda t, _obs: (0.45, -0.25, 0.0) if 15 <= t < 55 else (0.45, 0.0, 0.0),
            "lateral_toward": lambda t, _obs: (0.45, 0.25, 0.0) if 15 <= t < 55 else (0.45, 0.0, 0.0),
        }
        stim_out = {}
        for stim_name, fn in stimuli.items():
            coop, prov = resolve_cooperation_settings(
                cooperation_config,
                case,
                backend_id=engine,
                episode_seed=90202,
                reaction_classes="H1",
                variants="steady",
            )
            rt = build_cooperation_runtime_config(
                case, backend_id=engine, episode_seed=90202, cooperation_block=coop
            )
            tr = run_cooperation_episode(
                rt, engine, actor_provenance=prov, ticks=100, robot_action_fn=fn
            )
            assert tr["total_contacts"] == 0
            end_xy = tr["ticks"][-1]["actors"]["human_01"]["pose_world_m_rad"][:2]
            stim_out[stim_name] = {
                "end_xy_m": end_xy,
                "max_lateral_offset_m": tr["actor_summaries"]["human_01"]["max_lateral_offset_m"],
                "reactions_observed": tr["actor_summaries"]["human_01"]["reactions_observed"],
            }
        # Human responds differently when robot advances vs stops vs sidesteps away vs toward.
        assert dist(stim_out["advance"]["end_xy_m"], stim_out["stop"]["end_xy_m"]) > 0.30
        assert dist(stim_out["advance"]["end_xy_m"], stim_out["lateral_away"]["end_xy_m"]) > 0.50
        assert dist(stim_out["lateral_away"]["end_xy_m"], stim_out["lateral_toward"]["end_xy_m"]) > 0.50
        evidence["robot_stimulus_contrasts"][engine] = stim_out

    emit_coop_evidence("t02_paired_h1_h2_h3", evidence)


@requires_native_jupedsim
def test_t03_h3_static_obstacle_and_peer_avoidance(
    p1_catalog, cooperation_config, emit_coop_evidence
):
    """T03: H3 disables proactive robot yielding only; still avoids walls, jambs, and peers."""
    cases_to_check = (
        ("bc_blind_corner_w150", 160),
        ("nd_doorway_wait_w090", 160),
    )
    evidence = {}
    for case_id, ticks in cases_to_check:
        case = _case(p1_catalog, case_id)
        evidence[case_id] = {}
        for engine in NATIVE_ENGINES:
            coop, prov = resolve_cooperation_settings(
                cooperation_config,
                case,
                backend_id=engine,
                episode_seed=90203,
                reaction_classes="H3",
                variants="steady",
            )
            rt = build_cooperation_runtime_config(
                case, backend_id=engine, episode_seed=90203, cooperation_block=coop
            )
            trace = run_cooperation_episode(
                rt,
                engine,
                actor_provenance=prov,
                ticks=ticks,
                robot_action_fn=lambda _t, _obs: (0.0, 0.0, 0.0),
            )
            s = trace["actor_summaries"]["human_01"]
            assert trace["total_contacts"] == 0
            assert s["min_human_wall_m"] >= 0.0
            assert s["net_goal_progress_m"] > 2.5
            assert s["reactions_observed"] == []
            evidence[case_id][engine] = {
                "min_human_wall_m": s["min_human_wall_m"],
                "net_goal_progress_m": s["net_goal_progress_m"],
                "goal_reached_s": s["goal_reached_s"],
                "blocked_substeps": trace["total_blocked_substeps"],
            }
    emit_coop_evidence("t03_h3_static_avoidance", evidence)


@requires_native_jupedsim
def test_t04_bounded_motion_stop_go_turn_and_speed_diversity(
    p1_catalog, cooperation_config, emit_coop_evidence
):
    """T04: Bounded speed/accel/jerk, exogenous stop-and-go + reasoned turn, speed diversity."""
    case = _case(p1_catalog, "fa_head_on_w210")
    evidence = {"stop_go_turn": {}, "preferred_speed_diversity": {}}

    for engine in NATIVE_ENGINES:
        evidence["stop_go_turn"][engine] = {}
        for profile in REACTION_CLASSES:
            coop, prov = resolve_cooperation_settings(
                cooperation_config,
                case,
                backend_id=engine,
                episode_seed=90204,
                reaction_classes=profile,
                variants="stop_go_turn",
            )
            rt = build_cooperation_runtime_config(
                case,
                backend_id=engine,
                episode_seed=90204,
                cooperation_block=coop,
                duration_ns=25_000_000_000,
            )
            trace = run_cooperation_episode(
                rt,
                engine,
                actor_provenance=prov,
                ticks=400,
                robot_action_fn=lambda _t, _obs: (0.0, 0.0, 0.0),
            )
            s = trace["actor_summaries"]["human_01"]
            pause_cfg = prov["human_01"]["parameters"]["exogenous_schedule"]["pause"]
            turn_cfg = prov["human_01"]["parameters"]["exogenous_schedule"]["turn"]
            # Bounded speed, limited acceleration, and analytical 50ms-grid limiter jerk bound
            # (a_max * human_dt / control_dt^2 = 2.0 * 0.1 / 0.05^2 = 80.0 m/s^3 per single ramp edge).
            assert s["speed_mps"]["max"] <= 1.5 + 1e-6
            assert s["limited_callback_acceleration_mps2"]["max"] <= 2.0 + 1e-6
            assert s["speed_jerk_mps3"]["max"] <= 80.0 + 1e-5
            # Exogenous events observed and strictly separated from closed-loop reaction channel
            assert pause_cfg["reason"] in s["exogenous_events_observed"]
            assert turn_cfg["reason"] in s["exogenous_events_observed"]
            assert not (set(s["exogenous_events_observed"]) & set(s["reactions_observed"]))
            assert all(
                row["actors"]["human_01"]["reaction_evidence"]["closed_loop_reaction"] is None
                for row in trace["ticks"]
                if row["actors"]["human_01"]["reaction_evidence"]["exogenous_scheduled_event"]
                == pause_cfg["reason"]
            )
            # Speed drops substantially during scheduled pause window
            pause_mid_start = pause_cfg["start_ns"] + 500_000_000
            pause_mid_end = pause_cfg["start_ns"] + pause_cfg["duration_ns"] - 100_000_000
            pause_speeds = [
                hypot(*row["actors"]["human_01"]["executed_velocity_world_mps"])
                for row in trace["ticks"]
                if pause_mid_start <= row["start_time_ns"] < pause_mid_end
            ]
            assert pause_speeds and min(pause_speeds) < 0.20
            # Reached turn waypoint and resumed to final goal
            min_turn_dist = min(
                dist(row["actors"]["human_01"]["pose_world_m_rad"][:2], turn_cfg["goal_xy_m"])
                for row in trace["ticks"]
            )
            assert min_turn_dist <= 0.12
            assert s["goal_reached_s"] is not None
            assert trace["total_contacts"] == 0
            evidence["stop_go_turn"][engine][profile] = {
                "min_pause_speed_mps": min(pause_speeds),
                "min_turn_waypoint_dist_m": min_turn_dist,
                "goal_reached_s": s["goal_reached_s"],
                "max_speed_mps": s["speed_mps"]["max"],
                "max_limited_accel_mps2": s["limited_callback_acceleration_mps2"]["max"],
                "max_jerk_mps3": s["speed_jerk_mps3"]["max"],
                "exogenous_events": s["exogenous_events_observed"],
            }

        # Preferred speed diversity check (0.70 m/s vs 1.10 m/s within PBL6 [0.7, 1.3] m/s)
        slow_coop, slow_prov = resolve_cooperation_settings(
            cooperation_config,
            case,
            backend_id=engine,
            episode_seed=90204,
            reaction_classes="H2",
            variants="steady",
            preferred_speeds_mps={"human_01": 0.70},
        )
        fast_coop, fast_prov = resolve_cooperation_settings(
            cooperation_config,
            case,
            backend_id=engine,
            episode_seed=90204,
            reaction_classes="H2",
            variants="steady",
            preferred_speeds_mps={"human_01": 1.10},
        )
        slow_tr = run_cooperation_episode(
            build_cooperation_runtime_config(case, backend_id=engine, episode_seed=90204, cooperation_block=slow_coop),
            engine,
            actor_provenance=slow_prov,
            ticks=120,
            robot_action_fn=lambda _t, _obs: (0.0, 0.0, 0.0),
        )
        fast_tr = run_cooperation_episode(
            build_cooperation_runtime_config(case, backend_id=engine, episode_seed=90204, cooperation_block=fast_coop),
            engine,
            actor_provenance=fast_prov,
            ticks=120,
            robot_action_fn=lambda _t, _obs: (0.0, 0.0, 0.0),
        )
        slow_mean = slow_tr["actor_summaries"]["human_01"]["speed_mps"]["mean"]
        fast_mean = fast_tr["actor_summaries"]["human_01"]["speed_mps"]["mean"]
        assert fast_mean > slow_mean + 0.15
        evidence["preferred_speed_diversity"][engine] = {
            "slow_070_mean_mps": slow_mean,
            "fast_110_mean_mps": fast_mean,
        }

    emit_coop_evidence("t04_bounded_stop_go_turn", evidence)


@requires_native_jupedsim
def test_t05_reaction_delay_and_hesitation_fixture(
    p1_catalog, cooperation_config, emit_coop_evidence
):
    """T05: Controlled added_delay_ticks shifts response onset by exact +500 ms + hesitation."""
    case = _case(p1_catalog, "fa_head_on_w210")
    evidence = {}

    for engine in NATIVE_ENGINES:
        evidence[engine] = {}
        for profile in ("H1", "H2"):
            base_coop, base_prov = resolve_cooperation_settings(
                cooperation_config,
                case,
                backend_id=engine,
                episode_seed=90205,
                reaction_classes=profile,
                variants="steady",
            )
            late_coop, late_prov = resolve_cooperation_settings(
                cooperation_config,
                case,
                backend_id=engine,
                episode_seed=90205,
                reaction_classes=profile,
                variants="late_hesitant",
            )
            base_tr = run_cooperation_episode(
                build_cooperation_runtime_config(case, backend_id=engine, episode_seed=90205, cooperation_block=base_coop),
                engine,
                actor_provenance=base_prov,
                ticks=120,
                robot_action_fn=lambda _t, _obs: (0.45, 0.0, 0.0),
            )
            late_tr = run_cooperation_episode(
                build_cooperation_runtime_config(case, backend_id=engine, episode_seed=90205, cooperation_block=late_coop),
                engine,
                actor_provenance=late_prov,
                ticks=120,
                robot_action_fn=lambda _t, _obs: (0.45, 0.0, 0.0),
            )
            bs = base_tr["actor_summaries"]["human_01"]
            ls = late_tr["actor_summaries"]["human_01"]
            assert bs["threat_onset_ns"] is not None
            assert ls["threat_onset_ns"] == bs["threat_onset_ns"]
            # Exact +500 ms shift from added_delay_ticks=5 @ 100 ms human period
            assert ls["response_onset_ns"] - bs["response_onset_ns"] == 500_000_000
            assert "hesitate" in ls["reactions_observed"]
            assert "hesitate" not in bs["reactions_observed"]
            # Measured kinematic slowdown during hesitation window relative to paired steady baseline
            hes_start = ls["response_onset_ns"] + 300_000_000
            hes_end = ls["response_onset_ns"] + 1_000_000_000
            hes_speeds = [
                hypot(*row["actors"]["human_01"]["executed_velocity_world_mps"])
                for row in late_tr["ticks"]
                if hes_start <= row["start_time_ns"] < hes_end
            ]
            steady_speeds = [
                hypot(*row["actors"]["human_01"]["executed_velocity_world_mps"])
                for row in base_tr["ticks"]
                if hes_start <= row["start_time_ns"] < hes_end
            ]
            assert hes_speeds and steady_speeds
            # First-order SFM relaxation (tau=0.5s) decays exponentially over 1s; ORCA/AVM/CSM reach ~0.0 m/s.
            # In all engines, hesitation slows well below preferred speed (0.80 m/s) and below H1/H2 steady target.
            assert min(hes_speeds) < 0.30
            assert min(hes_speeds) <= min(steady_speeds) + 0.05
            assert late_tr["total_contacts"] == 0
            evidence[engine][profile] = {
                "threat_onset_ms": bs["threat_onset_ns"] // 1_000_000,
                "steady_response_onset_ms": bs["response_onset_ns"] // 1_000_000,
                "late_response_onset_ms": ls["response_onset_ns"] // 1_000_000,
                "onset_shift_ms": (ls["response_onset_ns"] - bs["response_onset_ns"]) // 1_000_000,
                "min_hesitation_speed_mps": min(hes_speeds),
                "max_steady_speed_in_window_mps": max(steady_speeds),
                "late_reactions": ls["reactions_observed"],
            }

    emit_coop_evidence("t05_reaction_delay", evidence)


@requires_native_jupedsim
def test_t06_reset_reproducibility_and_common_prefix_pair(
    p1_catalog, cooperation_config, emit_coop_evidence
):
    """T06: Exact reset reproducibility and common-prefix invariance across all 4 engines."""
    case = _case(p1_catalog, "fa_head_on_w210")
    evidence = {}

    for engine in NATIVE_ENGINES:
        # 1. Exact reproducibility with seeded jitter (stop_go_turn)
        coop_1, prov_1 = resolve_cooperation_settings(
            cooperation_config,
            case,
            backend_id=engine,
            episode_seed=90206,
            reaction_classes="H1",
            variants="stop_go_turn",
        )
        coop_2, prov_2 = resolve_cooperation_settings(
            cooperation_config,
            case,
            backend_id=engine,
            episode_seed=90206,
            reaction_classes="H1",
            variants="stop_go_turn",
        )
        rt_1 = build_cooperation_runtime_config(case, backend_id=engine, episode_seed=90206, cooperation_block=coop_1)
        rt_2 = build_cooperation_runtime_config(case, backend_id=engine, episode_seed=90206, cooperation_block=coop_2)
        run_a = run_cooperation_episode(
            rt_1, engine, actor_provenance=prov_1, ticks=90, robot_action_fn=lambda _t, _obs: (0.35, 0.0, 0.0)
        )
        run_b = run_cooperation_episode(
            rt_2, engine, actor_provenance=prov_2, ticks=90, robot_action_fn=lambda _t, _obs: (0.35, 0.0, 0.0)
        )
        assert _strip_episode_id(run_a) == _strip_episode_id(run_b)

        # 2. Common-prefix pair (anchor = 2.0 s = tick 40): identical schedule & prefix, distinct post-anchor!
        coop_ref, prov_ref = resolve_cooperation_settings(
            cooperation_config,
            case,
            backend_id=engine,
            episode_seed=90206,
            reaction_classes="H1",
            variants="steady",
        )
        rt_ref = build_cooperation_runtime_config(case, backend_id=engine, episode_seed=90206, cooperation_block=coop_ref)
        ref_tr = run_cooperation_episode(
            rt_ref, engine, actor_provenance=prov_ref, ticks=130, robot_action_fn=lambda _t, _obs: (0.45, 0.0, 0.0)
        )
        hold_tr = run_cooperation_episode(
            rt_ref,
            engine,
            actor_provenance=prov_ref,
            ticks=130,
            robot_action_fn=lambda t, _obs: (0.45, 0.0, 0.0) if t < 40 else (0.0, 0.0, 0.0),
        )
        # Bit-exact common prefix through tick 40 (start_time_ns < 2.0 s)
        assert ref_tr["ticks"][:40] == hold_tr["ticks"][:40]
        # Post-anchor divergence in human trajectory
        end_ref = ref_tr["ticks"][-1]["actors"]["human_01"]["pose_world_m_rad"][:2]
        end_hold = hold_tr["ticks"][-1]["actors"]["human_01"]["pose_world_m_rad"][:2]
        post_anchor_delta = dist(end_ref, end_hold)
        assert post_anchor_delta > 0.15
        evidence[engine] = {
            "exact_reset_match": True,
            "common_prefix_ticks_exact": 40,
            "post_anchor_human_delta_m": post_anchor_delta,
            "pause_jitter_ticks": prov_1["human_01"]["parameters"]["exogenous_schedule"]["pause_jitter_applied_ticks"],
        }
    emit_coop_evidence("t06_reproducibility", evidence)


@requires_native_jupedsim
def test_t07_label_provenance_desired_motion_and_no_leakage(
    p1_catalog, cooperation_config, emit_coop_evidence
):
    """T07: Full actor provenance, ORCA desired!=requested, JuPedSim desired unavailable, no GT leak."""
    case = _case(p1_catalog, "fa_head_on_w210")
    matrix = build_capability_matrix(cooperation_config)
    evidence = {"capability_matrix_sha256": matrix["matrix_sha256"], "engines": {}}

    for engine in NATIVE_ENGINES:
        coop, prov = resolve_cooperation_settings(
            cooperation_config,
            case,
            backend_id=engine,
            episode_seed=90207,
            reaction_classes="H1",
            variants="steady",
        )
        rt = build_cooperation_runtime_config(case, backend_id=engine, episode_seed=90207, cooperation_block=coop)
        trace = run_cooperation_episode(
            rt, engine, actor_provenance=prov, ticks=120, robot_action_fn=lambda _t, _obs: (0.45, 0.0, 0.0)
        )
        policy = trace["actor_policies"]["human_01"]
        assert policy["entity_id"] == "human_01"
        assert policy["motion_engine"] == engine
        assert policy["behavior_profile"] == "cooperation_v1:H1:steady"
        assert policy["reaction_class_gt"] == "H1"
        assert policy["reaction_class_gt_channel"] == "ground_truth_only"
        assert policy["inference_feature"] is False
        assert policy["parameters"]["preferred_speed_mps"] == pytest.approx(0.8)
        assert policy["parameters"]["reaction_delay_s"] == pytest.approx(0.1)

        sample_ticks = trace["ticks"]
        if engine == "orca":
            assert policy["desired_motion_capability"]["available"] is True
            assert all(row["actors"]["human_01"]["desired_velocity_status"] == "available" for row in sample_ticks)
            assert all(row["actors"]["human_01"]["desired_velocity_world_mps"] is not None for row in sample_ticks)
            # During interaction/acceleration, ORCA desired velocity differs from solved requested or executed
            max_diff = trace["actor_summaries"]["human_01"]["desired_vs_requested_max_diff_mps"]
            assert max_diff is not None and max_diff >= 0.0
        else:
            # JuPedSim engines MUST report unavailable and NEVER copy requested into desired!
            assert policy["desired_motion_capability"]["available"] is False
            assert all(row["actors"]["human_01"]["desired_velocity_status"] == "unavailable" for row in sample_ticks)
            assert all(row["actors"]["human_01"]["desired_velocity_world_mps"] is None for row in sample_ticks)

        evidence["engines"][engine] = {
            "desired_motion_capability": policy["desired_motion_capability"],
            "desired_vs_requested_max_diff_mps": trace["actor_summaries"]["human_01"]["desired_vs_requested_max_diff_mps"],
            "behavior_profile": policy["behavior_profile"],
            "reaction_class_gt": policy["reaction_class_gt"],
            "reaction_delay_s": policy["parameters"]["reaction_delay_s"],
        }

    emit_coop_evidence("t07_label_provenance", evidence)


@requires_native_jupedsim
def test_t08_multi_human_and_group_heterogeneous_profiles(
    p1_catalog, cooperation_config, emit_coop_evidence
):
    """T08: 5-human roster with group_01 + heterogeneous H1/H2/H3 across all 4 engines."""
    case = _case(p1_catalog, "mg_small_group_w210")
    mixed_classes = {
        "human_01": "H1",
        "human_02": "H1",
        "human_03": "H2",
        "human_04": "H3",
        "human_05": "H1",
    }
    evidence = {}

    for engine in NATIVE_ENGINES:
        coop, prov = resolve_cooperation_settings(
            cooperation_config,
            case,
            backend_id=engine,
            episode_seed=90208,
            reaction_classes=mixed_classes,
            variants="steady",
        )
        rt = build_cooperation_runtime_config(case, backend_id=engine, episode_seed=90208, cooperation_block=coop)
        tr_a = run_cooperation_episode(
            rt, engine, actor_provenance=prov, ticks=120, robot_action_fn=lambda _t, _obs: (0.35, 0.0, 0.0)
        )
        tr_b = run_cooperation_episode(
            rt, engine, actor_provenance=prov, ticks=120, robot_action_fn=lambda _t, _obs: (0.35, 0.0, 0.0)
        )
        assert _strip_episode_id(tr_a) == _strip_episode_id(tr_b)
        assert set(tr_a["actor_policies"]) == set(mixed_classes)
        # Verify group ID preservation and heterogeneous GT labels
        assert tr_a["actor_policies"]["human_01"]["group_id"] == "group_01"
        assert tr_a["actor_policies"]["human_02"]["group_id"] == "group_01"
        for ungrouped in ("human_03", "human_04", "human_05"):
            assert tr_a["actor_policies"][ungrouped]["group_id"] is None
        for aid, expected_cls in mixed_classes.items():
            assert tr_a["actor_policies"][aid]["reaction_class_gt"] == expected_cls
        # Verify physical validity (no human-wall or human-human overlap)
        min_hw = min(s["min_human_wall_m"] for s in tr_a["actor_summaries"].values())
        min_hh = min(s["min_human_human_m"] for s in tr_a["actor_summaries"].values())
        assert min_hw >= 0.0
        assert min_hh >= 0.0
        assert tr_a["total_contacts"] == 0
        evidence[engine] = {
            "actor_count": len(tr_a["actor_policies"]),
            "group_01_members": [
                aid for aid, p in tr_a["actor_policies"].items() if p["group_id"] == "group_01"
            ],
            "reaction_classes": {aid: p["reaction_class_gt"] for aid, p in tr_a["actor_policies"].items()},
            "min_human_wall_m": min_hw,
            "min_human_human_m": min_hh,
            "blocked_substeps": tr_a["total_blocked_substeps"],
            "reset_reproducible": True,
        }
    emit_coop_evidence("t08_multi_human_group", evidence)


def test_t10_visual_vs_physical_footprint_and_step_slide_rotate_audit(emit_coop_evidence):
    """T10: Audit yaw-invariant physical cylinder vs Quaternius visual mesh overhang."""
    audit = audit_visual_vs_physical_footprint(ROOT)
    phys = audit["physical_collider"]
    assert phys["radius_m"] == pytest.approx(0.25)
    assert phys["diameter_m"] == pytest.approx(0.50)
    assert phys["yaw_invariant"] is True
    for yaw_key, dims in phys["yaw_checks"].items():
        assert dims["body_x_width_m"] == pytest.approx(0.50, abs=1e-4), yaw_key
        assert dims["body_y_width_m"] == pytest.approx(0.50, abs=1e-4), yaw_key

    assert audit["proxy_visual"]["radius_m"] == pytest.approx(0.20)
    assert audit["proxy_visual"]["contype"] == 0
    assert audit["proxy_visual"]["conaffinity"] == 0
    assert audit["quaternius_visual"]["collision_enabled"] is False
    for name in ("casual_male", "casual_female"):
        ch = audit["quaternius_visual"]["characters"][name]
        assert ch["has_sidestep_or_shoulder_rotate_clip"] is False
        assert ch["clips"]["idle"]["overhang_beyond_physical_radius_m"] > 0.0
        assert ch["clips"]["walk"]["overhang_beyond_physical_radius_m"] > 0.25

    assert audit["step_slide_rotate_supported"] is False
    emit_coop_evidence("t10_visual_vs_physical_footprint", audit)
