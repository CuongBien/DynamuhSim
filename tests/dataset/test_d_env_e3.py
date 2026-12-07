"""D-ENV E3 (researcher decision 2026-12-06): per-case widening keeps nominal IDs and strata,
recomputes E1/E2 at the actual width and shares one geometry across backends."""

from __future__ import annotations

from pathlib import Path

import pytest
from omegaconf import OmegaConf

ROOT = Path(__file__).resolve().parents[2]
P1 = ROOT / "configs/dataset/p1_provisional.yaml"
OVERRIDES = {"mg_small_group_w210": 0.10, "fa_head_on_w150": 0.05}


@pytest.fixture(scope="module")
def widened(tmp_path_factory):
    from narrow_nav.dataset.scenarios import compile_catalog

    settings = OmegaConf.load(P1)
    settings.d_env.width_delta_overrides_m = OVERRIDES
    settings.d_env.witness_replay_record = None  # a fixture catalog: the record covers the real one
    if "open_space" in settings.d_env:
        settings.d_env.open_space = None  # corridors only
    path = tmp_path_factory.mktemp("p1") / "p1_widened.yaml"
    OmegaConf.save(settings, path)
    return compile_catalog(ROOT, path)


def test_override_widens_the_case_and_keeps_its_nominal_identity(widened):
    from narrow_nav.dataset.env_rules import validate_catalog_env_rules

    validate_catalog_env_rules(widened)  # E1 + exact witness re-check at the actual width
    cases = {c["case_id"]: c for c in widened["cases"]}
    for case_id, delta in OVERRIDES.items():
        case = cases[case_id]
        nominal = case["width_nominal_m"]
        assert case_id.endswith(f"w{round(nominal * 100):03d}")
        assert case["width_actual_m"] == pytest.approx(nominal + delta)
        assert case["corridor_geometry"]["corridor_width_m"] == pytest.approx(nominal + delta)
        assert case["env_rules"]["width_actual_m"] == pytest.approx(nominal + delta)
        # One geometry for every backend: the base config and the layout are per case.
        assert set(case["backend_configs"]) >= {"orca", "sfm_jupedsim", "avm_jupedsim", "csm_jupedsim"}
    mg = cases["mg_small_group_w210"]
    assert mg["people_count"] == 5  # roster identity follows the nominal width
    assert mg["env_rules"]["multi_human_allowed"]


def test_strata_use_the_nominal_width(widened):
    from narrow_nav.dataset.master_plan import StratifiedMasterPlan
    from narrow_nav.dataset.splits import load_split_qa_config

    plan = StratifiedMasterPlan(widened, load_split_qa_config(ROOT / "configs/dataset/d18_splits_qa_v1.yaml"))
    widths = {(s.scenario_card_id, s.corridor_width_m) for s in plan.allocation.designs["train"].strata()}
    assert ("MG", 2.1) in widths and ("MG", 2.2) not in widths
    assert ("FA", 1.5) in widths and ("FA", 1.55) not in widths


def test_delta_choice_is_the_smallest_passing_for_every_backend():
    from narrow_nav.dataset.env_rules import choose_width_delta

    ok, bad = 10, 400
    results = {
        0.05: {"orca": ok, "sfm_jupedsim": ok, "avm_jupedsim": ok, "csm_jupedsim": bad},
        0.10: {"orca": ok, "sfm_jupedsim": ok, "avm_jupedsim": ok, "csm_jupedsim": ok},
        0.15: {"orca": ok, "sfm_jupedsim": ok, "avm_jupedsim": ok, "csm_jupedsim": ok},
    }
    assert choose_width_delta(results, exclude_min=250) == {"delta_m": 0.10, "status": "widened"}
    results[0.10]["orca"] = results[0.15]["sfm_jupedsim"] = bad
    assert choose_width_delta(results, exclude_min=250) == {"delta_m": 0.0, "status": "guard_qa_limitation"}
    # A backend never measured is not evidence; one measured at the nominal width must be
    # measured (and pass) at the chosen delta.
    results = {0.05: {"orca": ok, "csm_jupedsim": None}, 0.10: {"orca": ok, "csm_jupedsim": ok}}
    assert choose_width_delta(results, exclude_min=250)["delta_m"] == 0.05
    assert choose_width_delta(results, exclude_min=250, required=["csm_jupedsim"])["delta_m"] == 0.10
