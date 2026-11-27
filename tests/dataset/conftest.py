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
