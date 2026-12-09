"""Goal termination of the collection runtime from the P5 protocol (researcher Q1, 2026-12-09).

Plans up to ``p1-v7`` copied ``experiments.goal_tolerance_m = 0.1`` from the catalog base
runtime, so the engine ended an episode with ``goal_reached`` only at d < 0.1 m, while D03 and
P5 count a success at d <= epsilon_g = sqrt(L^2 + W^2) = 0.33154018 m. In the TASK 09.13 pilot,
14 % of the episodes entered epsilon_g and then waited for the time budget (labelled TIMEOUT).

Plan ``p1-v8`` writes the P5 goal tolerance and comparison into every record runtime. The only
source is ``configs/evaluation/p5_protocol_v1.yaml`` (``termination.goal_tolerance_m`` and
``termination.goal_comparison``); the plan header pins the file digest and the collector refuses
a record whose runtime differs from the protocol it evaluates with.
"""

from __future__ import annotations

from copy import deepcopy
from hashlib import sha256
from pathlib import Path
from typing import Any

P5_PROTOCOL_PATH = "configs/evaluation/p5_protocol_v1.yaml"
GOAL_TERMINATION_VERSION = "collection_goal_termination_v1"
_STRICT = {"le": False, "strict_lt": True}


def _engine_fields(tolerance_m: float, comparison: str) -> dict[str, Any]:
    if comparison not in _STRICT:
        raise ValueError(f"unsupported P5 goal comparison {comparison!r}")
    return {"goal_tolerance_m": float(tolerance_m), "goal_strict_inequality": _STRICT[comparison]}


def goal_termination_pin(repo: Path) -> dict[str, Any]:
    """Versioned goal-termination input of a plan: the P5 protocol file and its two fields."""
    from narrow_nav.evaluation.p5_protocol import load_p5_protocol_config

    path = Path(repo) / P5_PROTOCOL_PATH
    protocol = load_p5_protocol_config(path)
    return {
        "version": GOAL_TERMINATION_VERSION,
        "source": P5_PROTOCOL_PATH,
        "source_sha256": sha256(path.read_bytes()).hexdigest(),
        "goal_tolerance_m": float(protocol.goal_tolerance_m),
        "goal_comparison": str(protocol.goal_comparison),
        "experiments": _engine_fields(protocol.goal_tolerance_m, protocol.goal_comparison),
    }


def apply_goal_termination(runtime: dict[str, Any], pin: dict[str, Any]) -> dict[str, Any]:
    """Return ``runtime`` whose engine goal test equals the P5 goal test of ``pin``."""
    out = deepcopy(runtime)
    out.setdefault("experiments", {}).update(_engine_fields(pin["goal_tolerance_m"], pin["goal_comparison"]))
    return out


def check_goal_termination(runtime: dict[str, Any], protocol: Any) -> None:
    """Refuse a runtime whose engine goal test differs from the P5 protocol ``protocol``."""
    want = _engine_fields(protocol.goal_tolerance_m, protocol.goal_comparison)
    have = {key: runtime.get("experiments", {}).get(key) for key in want}
    if have != want:
        raise ValueError(f"engine goal termination {have} differs from the P5 protocol {want}")
