"""D18-QA: exclude simulator/infrastructure defects, keep mission failures, flag human response."""

from copy import deepcopy
from pathlib import Path

import numpy as np
import pytest

from narrow_nav.dataset.release_qa import (
    EXCLUDE,
    KEEP,
    classify_release,
    human_response_flag,
)
from narrow_nav.dataset.splits import load_split_qa_config

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def qa():
    return load_split_qa_config(ROOT / "configs/dataset/d18_splits_qa_v1.yaml")["qa"]


def _valid(label):
    return {
        "p5_outcome_label": label,
        "data_validity_status": "VALID_KEEP_FOR_DATASET",
        "quarantine_reasons": [],
        "interrupted": False,
        "non_finite_state": False,
        "max_step_m": {"robot": 0.03, "human_01": 0.05},
    }


@pytest.mark.parametrize("label", ["SUCCESS", "DELAYED_SUCCESS", "COLLISION", "TIMEOUT", "INCOMPLETE"])
def test_q01_mission_outcomes_are_kept(qa, label):
    decision = classify_release(_valid(label), qa)
    assert decision.category == KEEP
    assert decision.exclude_reasons == ()
    assert decision.mission_outcome == label
    assert decision.retry_eligible is False  # a valid failure is final (DATA_QA_PROTOCOL)
    assert label in qa["keep_outcomes"]


@pytest.mark.parametrize(
    ("change", "reasons", "repeats"),
    [
        (
            {"p5_outcome_label": "INVALID_INFRA", "data_validity_status": "QUARANTINE_INFRA_CRASH"},
            ("invalid_infra",),
            False,
        ),
        ({"interrupted": True}, ("invalid_infra",), False),
        (
            {"data_validity_status": "QUARANTINE_SCHEMA_OR_PROVENANCE_ERROR"},
            ("schema_or_provenance_mismatch",),
            False,
        ),
        (
            {
                "data_validity_status": "QUARANTINE_PHYSICS_ANOMALY",
                "quarantine_reasons": ["human_geometry_overlap"],
            },
            ("human_penetration",),
            True,
        ),
        (
            {
                "data_validity_status": "QUARANTINE_PHYSICS_ANOMALY",
                "quarantine_reasons": ["human_geometry_overlap", "unclassified_solver_contact"],
            },
            ("human_penetration", "unclassified_solver_contact"),
            True,
        ),
        (
            {"p5_outcome_label": "INVALID_SENSOR", "data_validity_status": "QUARANTINE_SENSOR_INVALID"},
            ("sensor_invalid",),
            False,
        ),
        ({"non_finite_state": True}, ("non_finite_state",), True),
    ],
)
def test_q02_infrastructure_and_simulator_defects_are_excluded(qa, change, reasons, repeats):
    evidence = {**_valid("SUCCESS"), **change}
    decision = classify_release(evidence, qa)
    assert decision.category == EXCLUDE
    assert decision.exclude_reasons == reasons
    assert decision.retry_eligible is True
    assert decision.retry_expected_to_repeat is repeats


def test_q03_collision_with_penetration_is_excluded_for_the_penetration_only(qa):
    evidence = {
        **_valid("COLLISION"),
        "data_validity_status": "QUARANTINE_PHYSICS_ANOMALY",
        "quarantine_reasons": ["human_geometry_overlap"],
    }
    decision = classify_release(evidence, qa)
    assert decision.category == EXCLUDE
    assert decision.exclude_reasons == ("human_penetration",)
    assert decision.mission_outcome == "COLLISION"


def test_q04_teleport_threshold_pending_or_applied(qa):
    decision = classify_release(_valid("SUCCESS"), qa)
    assert qa["teleport_max_step_m"] is None
    assert decision.checks["teleport"] == "not_evaluated_threshold_pending"
    assert decision.category == KEEP
    with_threshold = deepcopy(qa)
    with_threshold["teleport_max_step_m"] = 0.04
    decision = classify_release(_valid("SUCCESS"), with_threshold)
    assert decision.exclude_reasons == ("teleport",)
    assert decision.checks["teleport"]["actors_over"] == ["human_01"]


def test_q05_unknown_inputs_are_rejected(qa):
    with pytest.raises(ValueError, match="unknown data validity"):
        classify_release({**_valid("SUCCESS"), "data_validity_status": "MAYBE"}, qa)
    with pytest.raises(ValueError, match="without a known quarantine reason"):
        classify_release(
            {**_valid("SUCCESS"), "data_validity_status": "QUARANTINE_PHYSICS_ANOMALY"}, qa
        )
    narrowed = deepcopy(qa)
    narrowed["exclude_reasons"] = ["invalid_infra"]
    with pytest.raises(ValueError, match="not declared"):
        classify_release({**_valid("SUCCESS"), "non_finite_state": True}, narrowed)


def _branch(name, final_human_xy, *, peak_offset=0.0):
    steps = 30
    humans = np.zeros((steps, 1, 4))
    humans[:, 0, 0] = np.linspace(0.0, final_human_xy[0], steps)
    humans[:, 0, 1] = np.linspace(0.0, final_human_xy[1], steps)
    humans[steps // 2, 0, 1] += peak_offset
    return {
        "branch_name": name,
        "branch_family_id": "fam",
        "prefix_fingerprint": {"overall_sha256": "same"},
        "future_10hz": {
            "valid_horizon_mask": [True] * steps,
            "future_human_states_10hz": humans.tolist(),
            "future_human_valid_mask": [[True]] * steps,
            "future_robot_pose_10hz": np.zeros((steps, 3)).tolist(),
            "human_actor_ids": ["human_01"],
        },
    }


def test_q06_human_response_flag_uses_fde_between_advance_and_stop(qa):
    stop = _branch("scripted_stop", (1.0, 0.0))
    near = _branch("scripted_advance", (1.0, 0.2))
    far = _branch("scripted_advance", (1.0, 0.3))
    low = human_response_flag(near, stop, "H1", qa)
    high = human_response_flag(far, stop, "H1", qa)
    assert low["metric"] == "final_human_delta_m"
    assert low["value_m"] == pytest.approx(0.2)
    assert low["human_response_flag"] is False
    assert high["value_m"] == pytest.approx(0.3)
    assert high["human_response_flag"] is True
    # Only the final displacement decides: a large mid-horizon gap alone does not flag.
    swerve = _branch("scripted_advance", (1.0, 0.0), peak_offset=1.0)
    out = human_response_flag(swerve, stop, "H2", qa)
    assert out["value_m"] == pytest.approx(0.0)
    assert out["max_human_delta_m"] == pytest.approx(1.0)
    assert out["human_response_flag"] is False


def test_q07_nc_has_its_own_flag_not_no_interaction(qa):
    stop = _branch("scripted_stop", (1.0, 0.0))
    advance = _branch("scripted_advance", (1.0, 0.0))
    out = human_response_flag(advance, stop, "NC", qa)
    assert out["human_response_flag"] is None
    assert out["class_flag"] == "noncooperative_by_design"
    assert out["value_m"] == pytest.approx(0.0)


def test_q08_wrong_branch_pair_is_rejected(qa):
    stop = _branch("scripted_stop", (1.0, 0.0))
    left = _branch("scripted_lateral_left", (1.0, 0.0))
    with pytest.raises(ValueError, match="compares"):
        human_response_flag(left, stop, "H1", qa)
    with pytest.raises(ValueError, match="compares"):
        human_response_flag(stop, left, "H1", qa)
