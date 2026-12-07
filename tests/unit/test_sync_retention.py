"""Synchronizer retention: bounded memory, identical queries at or after the retained window."""

from __future__ import annotations

import pytest

from narrow_nav.core.observations import SensorObservation, SensorPayload
from narrow_nav.perception.synchronizer import CausalSensorSynchronizer, SensorSyncSpec

MS = 1_000_000


def _sample(sensor, index, period_ms, latency_ms, invalid=False):
    capture = index * period_ms * MS
    return SensorObservation(
        sensor_id=sensor,
        source="test",
        frame_id="base",
        sample_index=index,
        capture_time_ns=capture,
        available_time_ns=capture + latency_ms * MS,
        payload=None if invalid else SensorPayload(shape=(1,), values=(float(index),), valid_mask=(True,)),
        **({"status": "invalid", "reason": "test_invalid"} if invalid else {}),
    )


def _streams(seconds):
    """Depth 30 Hz (40 ms latency), lidar 10 Hz, imu 100 Hz, merged in availability order."""
    out = []
    for sensor, period, latency, n in (("depth", 33, 40, 30), ("lidar", 100, 0, 10), ("imu", 10, 0, 100)):
        out += [_sample(sensor, k, period, latency, invalid=(sensor == "depth" and k % 17 == 5))
                for k in range(int(seconds * n))]
    return sorted(out, key=lambda s: (s.available_time_ns, s.sensor_id, s.sample_index))


def _specs():
    return [SensorSyncSpec("depth", max_age_ns=200 * MS), SensorSyncSpec("lidar", max_age_ns=250 * MS),
            SensorSyncSpec("imu", max_age_ns=100 * MS)]


def test_queries_match_the_unpruned_synchronizer_and_memory_stays_bounded():
    full = CausalSensorSynchronizer(_specs())
    pruned = CausalSensorSynchronizer(_specs(), retention_ns=1000 * MS)
    largest = 0
    for sample in _streams(12.0):
        full.ingest(sample)
        pruned.ingest(sample)
        now = sample.available_time_ns
        # Closed-loop use: query at the current time (and anywhere in the retained window).
        for query in (now, max(0, now - 500 * MS), max(0, now - 999 * MS)):
            assert pruned.query(query).status_summary() == full.query(query).status_summary()
        largest = max(largest, max(pruned.queue_sizes().values()))
    assert full.queue_sizes()["imu"] == 1200
    assert largest <= 102  # ~1 s of the 100 Hz stream + the kept sample


def test_default_keeps_everything_and_retention_is_validated():
    sync = CausalSensorSynchronizer(_specs())
    for sample in _streams(3.0):
        sync.ingest(sample)
    assert len(sync.native_samples("depth")) == 90
    with pytest.raises(Exception, match="retention_ns"):
        CausalSensorSynchronizer(_specs(), retention_ns=0)
