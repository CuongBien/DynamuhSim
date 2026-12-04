"""Skip helpers for tests that drive JuPedSim backends through the native 04U bridge.

The stock ``jupedsim==1.4.2`` wheel lacks the external-actor coupling APIs, so the
``*_jupedsim`` backends refuse to start there. Mirroring ``requires_04u`` in
``tests/integration/test_jupedsim_universal.py``, the stock interpreter skips these
cases and the isolated ``1.4.2+task04u`` interpreter runs them in full.
"""

from importlib.metadata import PackageNotFoundError, version

import pytest

NATIVE_JUPEDSIM_BUILD = "1.4.2+task04u"
SKIP_REASON = f"requires isolated JuPedSim {NATIVE_JUPEDSIM_BUILD} build"


def _jupedsim_build() -> str | None:
    try:
        return version("jupedsim")
    except PackageNotFoundError:
        return None


HAS_NATIVE_JUPEDSIM = _jupedsim_build() == NATIVE_JUPEDSIM_BUILD

requires_native_jupedsim = pytest.mark.skipif(
    not HAS_NATIVE_JUPEDSIM, reason=SKIP_REASON
)


def skip_unless_native_backend(backend_id: str) -> None:
    """Skip at runtime when ``backend_id`` is a JuPedSim backend without the 04U build."""
    if backend_id.endswith("_jupedsim") and not HAS_NATIVE_JUPEDSIM:
        pytest.skip(f"{backend_id} {SKIP_REASON}")
