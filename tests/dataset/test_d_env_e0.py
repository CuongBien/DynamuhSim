"""D-ENV E0/E1 quantities (researcher decision 2026-12-06): computed from profile and configs."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
from omegaconf import OmegaConf

from narrow_nav.core.errors import ConfigurationError
from narrow_nav.dataset.env_rules import (
    RouteLeg,
    counterflow_lane_violations,
    load_env_quantities,
    max_shared_cross_section,
    nominal_track,
)
from narrow_nav.dataset.human_articulation_profile import load_profile

ROOT = Path(__file__).resolve().parents[2]
PROFILE = ROOT / "configs/dataset/d13_articulated_v4.yaml"
SETTINGS = OmegaConf.to_container(OmegaConf.load(ROOT / "configs/dataset/p1_provisional.yaml"))


def _quantities(profile_path=PROFILE):
    return load_env_quantities(ROOT, SETTINGS, load_profile(profile_path, repo_root=ROOT))


def test_quantities_come_from_profile_and_configs():
    q = _quantities()
    assert q.hw_by_character_m == {
        "casual_male": pytest.approx(0.35539184119800915),
        "casual_female": pytest.approx(0.30820898041201744),
    }
    assert q.d_robot_m == pytest.approx(0.36)
    assert q.planning_margin_m == pytest.approx(0.05)
    limits = q.limits
    assert (limits.min_vx_mps, limits.max_vx_mps, limits.max_vy_mps) == (0.0, 0.6, 0.45)
    assert (limits.max_omega_radps, limits.max_accel_mps2, limits.max_alpha_radps2) == (1.8, 1.5, 3.0)
    assert q.soft_timeout_factor == 2.0
    # Roster order: human_01 male, human_02 female, human_03 male.
    hw = q.hw_by_human(["human_01", "human_02", "human_03"])
    assert hw["human_01"] == hw["human_03"] > hw["human_02"]
    # 2 humans + robot -> + 4 m.
    two_male = q.w_multi_min([hw["human_01"], hw["human_03"]])
    assert two_male == pytest.approx(2 * 0.71078368239601830 + 0.36 + 4 * 0.05)
    assert q.w_multi_min([hw["human_01"]]) == pytest.approx(0.71078368 + 0.36 + 3 * 0.05)


def test_changing_hw_in_the_profile_changes_the_result(tmp_path):
    text = PROFILE.read_text(encoding="utf-8")
    # A wider male walk clip in a fixture: per-character value and the clip max both change.
    patched = text.replace("0.35539184119800915", "0.40000000000000000")
    path = tmp_path / "profile.yaml"
    path.write_text(patched, encoding="utf-8")
    base, wider = _quantities(), _quantities(path)
    assert wider.hw_by_character_m["casual_male"] == pytest.approx(0.4)
    assert wider.w_multi_min([0.4, 0.4]) - base.w_multi_min([0.35539184119800915] * 2) == pytest.approx(
        4 * (0.4 - 0.35539184119800915)
    )
    inconsistent = text.replace("      walk: 0.35539184119800915", "      walk: 0.36")
    path.write_text(inconsistent, encoding="utf-8")
    with pytest.raises(ConfigurationError, match="max over characters"):
        load_profile(path, repo_root=ROOT)


def test_profile_without_character_widths_is_refused():
    with pytest.raises(ConfigurationError, match="half_extent_by_character_m"):
        load_env_quantities(
            ROOT, SETTINGS, load_profile(ROOT / "configs/dataset/d13_articulated_v3.yaml", repo_root=ROOT)
        )


def test_nominal_track_holds_then_walks():
    track = nominal_track((0.0, 0.0), [RouteLeg((1.0, 0.0), depart_s=0.5)], 1.0, 2.0)
    assert track[5].tolist() == [0.0, 0.0]
    assert track[10, 0] == pytest.approx(0.5)
    assert track[-1].tolist() == [1.0, 0.0]  # stays at its goal


def test_shared_cross_section_head_on_vs_single_file():
    hw = {"a": 0.355, "b": 0.308}
    head_on = {
        "a": nominal_track((-3.0, 0.3), [RouteLeg((3.0, 0.3))], 0.8, 8.0),
        "b": nominal_track((3.0, -0.3), [RouteLeg((-3.0, -0.3))], 0.8, 8.0),
    }
    assert max_shared_cross_section(head_on, hw, (0, 0), (1, 0)) == ("a", "b")
    single_file = {
        "a": nominal_track((-3.0, 0.0), [RouteLeg((3.0, 0.0))], 0.8, 8.0),
        "b": nominal_track((-1.5, 0.0), [RouteLeg((4.5, 0.0))], 0.8, 8.0),
    }
    assert len(max_shared_cross_section(single_file, hw, (0, 0), (1, 0))) == 1
    assert isinstance(head_on["a"], np.ndarray)


def test_counterflow_lane_spacing():
    hw = {"a": 0.355, "b": 0.308}
    routes = {"a": [(-3, 0.3), (3, 0.3)], "b": [(3, -0.3), (-3, -0.3)]}
    assert counterflow_lane_violations(routes, hw, 0.05)  # 0.6 < 0.713
    routes["b"] = [(3, -0.45), (-3, -0.45)]
    assert not counterflow_lane_violations(routes, hw, 0.05)
