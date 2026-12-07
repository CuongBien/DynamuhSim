"""B3: release_scope_v2 keeps P4.11/P4.12/D18-DEPLOY verbatim, records the final profile, and
cannot be exported while the researcher's D01 text is pending."""

from pathlib import Path

import pytest

from narrow_nav.dataset.human_articulation_profile import load_profile
from narrow_nav.dataset.release_scope import load_release_scope, require_exportable

ROOT = Path(__file__).resolve().parents[2]
V1 = ROOT / "configs/dataset/release_scope_v1.yaml"
V2 = ROOT / "configs/dataset/release_scope_v2.yaml"
CARD = ROOT / "docs/benchmarks/DATASET_CARD_TEMPLATE.md"


def test_v2_keeps_final_statements_and_records_the_profile():
    v1, v2 = load_release_scope(V1), load_release_scope(V2)
    for name in ("P4_11_late_hesitant", "P4_12_path_irregularity_and_comfort",
                 "D18_evaluation_vs_deployed_model"):
        assert v2["statements"][name] == v1["statements"][name]
        assert v2["statement_status"][name] == "FINAL"
        assert v2["statements"][name] in CARD.read_text(encoding="utf-8")
    assert v2["statement_status"]["D01_actor_dimensions"] == "PENDING_RESEARCHER_TEXT"
    dims = v2["actor_dimensions"]
    assert dims["release_human_collider_mode"] == "articulated"
    profile = load_profile(ROOT / dims["release_human_articulation_profile"]["path"])
    pinned = dims["release_human_articulation_profile"]
    assert (pinned["profile_version"], pinned["profile_sha256"]) == (
        profile["profile_version"], profile["profile_sha256"]
    )


def test_pending_statement_blocks_export():
    require_exportable(load_release_scope(V1))
    with pytest.raises(ValueError, match="pending statements: \\['D01_actor_dimensions'\\]"):
        require_exportable(load_release_scope(V2))


def test_v3_adds_the_open_space_statement_and_pins_profile_v4():
    v2, v3 = load_release_scope(V2), load_release_scope(ROOT / "configs/dataset/release_scope_v3.yaml")
    for name, text in v2["statements"].items():
        assert v3["statements"][name] == text
    statement = v3["statements"]["D_ENV_open_space_selection"]
    assert v3["statement_status"]["D_ENV_open_space_selection"] == "FINAL"
    assert "selected on purpose" in statement
    pinned = v3["actor_dimensions"]["release_human_articulation_profile"]
    profile = load_profile(ROOT / pinned["path"])
    assert (pinned["profile_version"], pinned["profile_sha256"]) == (4, profile["profile_sha256"])


def test_v4_replaces_the_os_statement_with_balance_and_difficulty():
    """Researcher 2026-12-07 PM: no selection on MPPI results; v4 = v3 with that one change."""
    v3 = load_release_scope(ROOT / "configs/dataset/release_scope_v3.yaml")
    v4 = load_release_scope(ROOT / "configs/dataset/release_scope_v4.yaml")
    assert "D_ENV_open_space_selection" not in v4["statements"]
    statement = v4["statements"]["D_ENV_balance_and_difficulty"]
    assert v4["statement_status"]["D_ENV_balance_and_difficulty"] == "FINAL"
    assert "nothing is selected on MPPI results" in statement and "complexity_tier" in statement
    assert statement in CARD.read_text(encoding="utf-8")
    for name, text in v3["statements"].items():
        if name != "D_ENV_open_space_selection":
            assert v4["statements"][name] == text
    assert v4["actor_dimensions"] == v3["actor_dimensions"]
