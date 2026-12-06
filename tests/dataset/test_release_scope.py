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
