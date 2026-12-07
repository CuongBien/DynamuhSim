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


def test_rss_stays_bounded_over_60_simulated_seconds():
    """C11 regression for 88a19f9f: 60 s of the closed-loop sensor stream (VGA depth on, the
    1 s retention) keeps the synchronizer queues and the process RSS bounded (runs inside the
    local 4 GB cgroup)."""
    import resource

    from narrow_nav.core.actions import RobotAction
    from narrow_nav.core.types import Twist2D

    sim = _build_branch_sim_cfg(
        _get_case("fa_head_on_w120"), backend_id="orca", episode_seed=SEED, reaction_class="H2",
        variant="steady", include_depth=True, duration_ns=61_000_000_000,
    )
    rt = ab._build_closed_loop_runtime(
        sim, ep_id="c11", mppi_cfg=load_mppi_baseline_config(MPPI_CFG_PATH), mppi_seed=100000 + SEED,
        human_backend_id="orca", include_depth=True,
    )

    def rss_mib() -> float:
        with open("/proc/self/statm") as f:
            return int(f.read().split()[1]) * 4096 / 2**20

    samples, largest = {}, 0
    try:
        rt.engine.load(sim)
        obs = rt.engine.reset(seed=SEED)
        rt.sync.ingest_observation(obs)
        truth = rt.engine.get_ground_truth()
        tick = 0
        while tick < 1200:  # 60 s at 20 Hz; the robot stands still, the sensors keep streaming
            res = rt.engine.step(RobotAction("robot", Twist2D(0.0, 0.0, 0.0), truth.stamp.timestamp))
            rt.sync.ingest_samples(res.sensor_samples)
            truth = res.ground_truth
            tick += 1
            largest = max(largest, max(rt.sync.queue_sizes().values()))
            if tick % 200 == 0:
                samples[tick // 20] = rss_mib()
            if res.terminated or res.truncated:
                break
    finally:
        rt.engine.close()
    assert tick == 1200
    assert largest <= 120  # ~1 s of the fastest stream plus the kept sample
    assert samples[60] - samples[10] < 150, samples
    assert resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024 < 3500
