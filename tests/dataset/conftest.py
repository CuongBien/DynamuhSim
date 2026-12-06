import json
import os
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
PROFILE = ROOT / "configs/dataset/p1_provisional.yaml"
COOPERATION_PROFILE = ROOT / "configs/dataset/cooperation_v1.yaml"
GT_PRIMITIVES_PROFILE = ROOT / "configs/dataset/gt_primitives_v1.yaml"


@pytest.fixture(scope="session")
def gt_primitives_config():
    from narrow_nav.dataset.ground_truth import load_gt_primitives_config

    return load_gt_primitives_config(GT_PRIMITIVES_PROFILE)


@pytest.fixture
def emit_gt_evidence():
    def emit(name, payload):
        directory = os.environ.get("NARROW_NAV_GT_TEST_EVIDENCE")
        if directory:
            destination = Path(directory) / f"{name}.json"
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_text(
                json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n",
                encoding="utf-8",
            )

    return emit


@pytest.fixture(scope="session")
def cooperation_config():
    from narrow_nav.dataset.cooperation import load_cooperation_config

    return load_cooperation_config(COOPERATION_PROFILE)


@pytest.fixture
def emit_coop_evidence():
    def emit(name, payload):
        directory = os.environ.get("NARROW_NAV_COOP_TEST_EVIDENCE")
        if directory:
            destination = Path(directory) / f"{name}.json"
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_text(
                json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n",
                encoding="utf-8",
            )

    return emit


@pytest.fixture(scope="session")
def p1_catalog():
    for module in ("mujoco", "shapely", "jupedsim", "rvo2"):
        pytest.importorskip(module)
    from narrow_nav.dataset.scenarios import compile_catalog

    return compile_catalog(ROOT, PROFILE)


@pytest.fixture(scope="session")
def p1_catalog_without_d_env(tmp_path_factory):
    """The P1 catalog without the D-ENV head-count rule (keeps fa_head_on_w090 with N = 2):
    a runtime fixture for N-dependent code, not a production catalog."""
    for module in ("mujoco", "shapely", "jupedsim", "rvo2"):
        pytest.importorskip(module)
    from narrow_nav.dataset.scenarios import compile_catalog

    text = PROFILE.read_text(encoding="utf-8")
    start = text.index("d_env:")
    end = text.index("\n", text.index("decision:", start)) + 1
    legacy = tmp_path_factory.mktemp("p1") / "p1_without_d_env.yaml"
    legacy.write_text(text[:start] + text[end:], encoding="utf-8")
    return compile_catalog(ROOT, legacy)


@pytest.fixture
def emit_evidence():
    def emit(name, payload):
        directory = os.environ.get("NARROW_NAV_P1_TEST_EVIDENCE")
        if directory:
            destination = Path(directory) / f"{name}.json"
            destination.write_text(
                json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n",
                encoding="utf-8",
            )

    return emit
