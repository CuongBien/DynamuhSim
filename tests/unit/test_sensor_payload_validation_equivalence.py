"""PERF-02: bulk SensorPayload validation is equivalent to the per-element reference.

``_reference_post_init`` is a verbatim copy of ``SensorPayload.__post_init__`` before PERF-02
(HEAD ``b7a2337e``). For every generated input, the current ``SensorPayload`` constructor and
the reference must both accept, or both raise the same exception type with the same message.
Accepted payloads must keep the exact same stored tuples (identity of every element).
"""

from __future__ import annotations

import math
import random
from decimal import Decimal
from fractions import Fraction
from math import prod
from typing import Any

import numpy as np
import pytest

from narrow_nav.core.errors import ContractError
from narrow_nav.core.observations import SensorPayload
from narrow_nav.core.validation import finite, integer, require_type

N_CASES = 3000


def _reference_post_init(shape: Any, values: Any, valid_mask: Any) -> None:
    """Verbatim body of ``SensorPayload.__post_init__`` before PERF-02."""
    require_type(shape, tuple, "shape")
    require_type(values, tuple, "values")
    if not shape:
        raise ContractError("sensor payload must have at least one dimension")
    for dimension in shape:
        integer(dimension, "shape dimension", minimum=1)
    if prod(shape) != len(values):
        raise ContractError("sensor values must match shape")
    for value in values:
        finite(value, "sensor value")
    if valid_mask is not None:
        require_type(valid_mask, tuple, "valid_mask")
        if len(valid_mask) != len(values):
            raise ContractError("valid_mask must match shape")
        for valid in valid_mask:
            require_type(valid, bool, "mask value")


def _outcome(fn: Any, *args: Any) -> tuple[str, Any]:
    try:
        result = fn(*args)
    except Exception as exc:  # noqa: BLE001 - the exception itself is what we compare
        return ("raise", (type(exc), str(exc)))
    return ("ok", result)


class _FakeFloat:
    """Not a float, but claims to be one through ``__class__``."""

    @property  # type: ignore[misc]
    def __class__(self):
        return float


_ODD_VALUES: list[Any] = [
    math.nan,
    math.inf,
    -math.inf,
    -0.0,
    5e-324,
    1.7976931348623157e308,
    True,
    False,
    0,
    7,
    -3,
    10**400,  # finite int that overflows float()
    np.float64(1.5),  # float subclass
    np.float64(np.nan),
    np.float32(1.5),
    np.int64(3),
    np.bool_(True),
    Decimal("1.5"),
    Fraction(1, 3),
    1 + 2j,
    "1.0",
    None,
    [1.0],
    (1.0,),
    object(),
    _FakeFloat(),
]

_ODD_MASK: list[Any] = [True, False, 1, 0, np.bool_(True), None, "True", 1.0, [True]]


def _gen_case(rng: random.Random) -> tuple[Any, Any, Any]:
    kind = rng.random()
    n = rng.choice([1, 2, 3, 7, 16, 64, 500, 4096])
    values: list[Any] = [rng.uniform(-50.0, 50.0) for _ in range(n)]
    # Inject odd elements at random positions in about 60 % of the cases.
    if rng.random() < 0.6:
        for _ in range(rng.choice([1, 1, 2, 3])):
            values[rng.randrange(n)] = rng.choice(_ODD_VALUES)
    mask: Any = None
    if rng.random() < 0.7:
        mask = [rng.random() < 0.8 for _ in range(n)]
        if rng.random() < 0.3:
            mask[rng.randrange(n)] = rng.choice(_ODD_MASK)
        mask = tuple(mask)
        if rng.random() < 0.05:
            mask = list(mask)  # wrong container
        elif rng.random() < 0.05:
            mask = mask[:-1]  # wrong length
    shape: Any = (n,)
    if kind < 0.05:
        shape = (n + 1,)  # wrong size
    elif kind < 0.08:
        shape = ()  # no dimension
    elif kind < 0.10:
        shape = (n, True)  # bool dimension
    elif kind < 0.12:
        shape = [n]  # wrong container
    elif kind < 0.20 and n % 2 == 0:
        shape = (n // 2, 2)
    vals: Any = tuple(values)
    if rng.random() < 0.03:
        vals = values  # list instead of tuple
    return shape, vals, mask


def test_tc1_bulk_validation_matches_reference_on_random_inputs() -> None:
    rng = random.Random(20261206)
    accepted = rejected = 0
    messages: set[str] = set()
    for _ in range(N_CASES):
        shape, values, mask = _gen_case(rng)
        ref = _outcome(_reference_post_init, shape, values, mask)
        new = _outcome(SensorPayload, shape, values, mask)
        assert ref[0] == new[0], (shape, values, mask, ref, new)
        if ref[0] == "raise":
            assert new[1] == ref[1], (ref[1], new[1])
            rejected += 1
            messages.add(ref[1][1])
        else:
            accepted += 1
    # The generator must exercise both outcomes and every error path.
    assert accepted >= 500 and rejected >= 500, (accepted, rejected)
    assert messages >= {
        "sensor value must be a finite number",
        "mask value must be bool",
        "sensor values must match shape",
        "valid_mask must match shape",
        "values must be tuple",
        "valid_mask must be tuple",
        "shape must be tuple",
        "sensor payload must have at least one dimension",
        "shape dimension must be an integer >= 1",
    }, messages


@pytest.mark.parametrize("bad", _ODD_VALUES, ids=lambda v: type(v).__name__ + ":" + repr(v)[:20])
@pytest.mark.parametrize("position", [0, 1, 300_000, 307_199])
def test_tc1_each_odd_value_at_each_position_in_a_depth_sized_payload(bad: Any, position: int) -> None:
    values = [0.5] * (480 * 640)
    values[position] = bad
    vals = tuple(values)
    ref = _outcome(lambda: _reference_post_init((480, 640), vals, None))
    new = _outcome(lambda: SensorPayload((480, 640), vals, None))
    assert ref[0] == new[0]
    if ref[0] == "raise":
        assert new[1] == ref[1]


@pytest.mark.parametrize("bad", _ODD_MASK, ids=lambda v: type(v).__name__ + ":" + repr(v)[:20])
def test_tc1_each_odd_mask_value(bad: Any) -> None:
    mask = [True] * 500
    mask[250] = bad
    m = tuple(mask)
    vals = tuple(float(i) for i in range(500))
    ref = _outcome(lambda: _reference_post_init((500,), vals, m))
    new = _outcome(lambda: SensorPayload((500,), vals, m))
    assert ref[0] == new[0]
    if ref[0] == "raise":
        assert new[1] == ref[1]


def test_tc1_value_error_is_reported_before_mask_error() -> None:
    vals = (1.0, math.nan)
    mask = (True, "x")
    ref = _outcome(lambda: _reference_post_init((2,), vals, mask))
    new = _outcome(lambda: SensorPayload((2,), vals, mask))
    assert ref == new
    assert ref[1][1] == "sensor value must be a finite number"


def test_tc2_valid_payload_stores_identical_elements() -> None:
    rng = np.random.default_rng(7)
    depth = rng.uniform(0.0, 8.0, size=(480, 640)).astype(np.float32)
    valid = depth > 0.3
    vals = tuple(depth.ravel().tolist())
    mask = tuple(valid.ravel().tolist())
    p = SensorPayload(depth.shape, vals, mask)
    _reference_post_init(depth.shape, vals, mask)  # the reference accepts it too
    assert type(p.values) is tuple and type(p.valid_mask) is tuple
    assert p.values is vals and p.valid_mask is mask
    assert len(p.values) == len(vals)
    assert all(a is b for a, b in zip(p.values, vals, strict=True))
    assert np.asarray(p.values, dtype=np.float64).tobytes() == np.asarray(vals, dtype=np.float64).tobytes()
    assert p.shape == (480, 640)
