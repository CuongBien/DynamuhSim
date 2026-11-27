import json
import os
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
PROFILE = ROOT / "configs/dataset/p1_provisional.yaml"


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
