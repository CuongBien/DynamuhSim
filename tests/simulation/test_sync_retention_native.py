"""Closed-loop runs with the 1 s synchronizer retention are bit-identical to keeping every
sample (depth on): the retention only bounds memory."""

from __future__ import annotations

from typing import Any

import pytest

import narrow_nav.dataset.action_branching as ab
from narrow_nav.navigation import load_mppi_baseline_config
from tests.simulation.test_action_branching_09_09 import (
    MPPI_CFG_PATH,
    _build_branch_sim_cfg,
    _get_case,
)

SEED = 90911


def _run(retention: int | None) -> Any:
    sim = _build_branch_sim_cfg(
        _get_case("fa_head_on_w120"), backend_id="orca", episode_seed=SEED, reaction_class="H2",
        variant="steady", include_depth=True, duration_ns=8_000_000_000,
    )
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(ab, "CLOSED_LOOP_SYNC_RETENTION_NS", retention)
        return ab.run_natural_reference_episode(
            sim, episode_seed=SEED, mppi_seed=100000 + SEED, human_backend_id="orca",
            mppi_cfg=load_mppi_baseline_config(MPPI_CFG_PATH), include_depth=True,
        )


def test_retention_does_not_change_the_closed_loop_run():
    kept, pruned = _run(None), _run(ab.CLOSED_LOOP_SYNC_RETENTION_NS)
    assert kept.terminal_time_ns == pruned.terminal_time_ns and kept.end_reason == pruned.end_reason
    for field in ("time_ns", "robot_xy", "human_xy"):
        assert getattr(kept, field).tobytes() == getattr(pruned, field).tobytes(), field
