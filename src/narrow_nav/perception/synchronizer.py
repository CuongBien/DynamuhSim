"""Causal multi-rate sensor synchronization and 10 Hz action-interval aggregation.

Enforces strict causality: at any query timestamp ``t_query_ns``, only samples with
``available_time_ns <= t_query_ns`` may be selected. Future samples are never used
for interpolation, backfill, or forward-fill.
"""

from __future__ import annotations

from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from typing import Any

from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.core.metadata import SnapshotMetadata
from narrow_nav.core.observations import Observation, SensorObservation, SensorSlot
from narrow_nav.core.validation import finite, identifier, integer, require_type

DEFAULT_DATASET_GRID_DT_NS = 100_000_000  # 10 Hz reference grid for downstream windows.


@dataclass(frozen=True, slots=True)
class SensorSyncSpec:
    """Synchronization policy for one sensor stream."""

    sensor_id: str
    max_age_ns: int | None = None
    required: bool = False

    def __post_init__(self) -> None:
        identifier(self.sensor_id, "sensor_id")
        if self.max_age_ns is not None:
            integer(self.max_age_ns, f"max_age_ns[{self.sensor_id}]", minimum=1)
        require_type(self.required, bool, f"required[{self.sensor_id}]")


@dataclass(frozen=True, slots=True)
class SynchronizedFrame:
    """Causal snapshot of all configured sensor slots at ``query_time_ns``."""

    query_time_ns: int
    slots: tuple[SensorSlot, ...]
    ages_ns: tuple[tuple[str, int | None], ...]
    grid_index: int | None = None
    causal_verified: bool = True

    def __post_init__(self) -> None:
        integer(self.query_time_ns, "query_time_ns", minimum=0)
        for slot in self.slots:
            require_type(slot, SensorSlot, "slot")
            if (
                slot.sample is not None
                and slot.sample.available_time_ns > self.query_time_ns
            ):
                raise ContractError(
                    f"causal violation: sensor {slot.sensor_id!r} sample available at "
                    f"{slot.sample.available_time_ns} > query {self.query_time_ns}"
                )

    def slot(self, sensor_id: str) -> SensorSlot:
        for entry in self.slots:
            if entry.sensor_id == sensor_id:
                return entry
        raise KeyError(f"sensor_id {sensor_id!r} not present in SynchronizedFrame")

    def sample(self, sensor_id: str) -> SensorObservation | None:
        slot = self.slot(sensor_id)
        return slot.sample if slot.status == "valid" else None

    def age_ns(self, sensor_id: str) -> int | None:
        return dict(self.ages_ns)[sensor_id]

    def to_observation(self, stamp: SnapshotMetadata) -> Observation:
        if stamp.timestamp.time_ns != self.query_time_ns:
            raise ContractError(
                "SnapshotMetadata timestamp must match SynchronizedFrame query_time_ns"
            )
        return Observation(stamp=stamp, sensors=self.slots)

    def status_summary(self) -> dict[str, dict[str, Any]]:
        ages = dict(self.ages_ns)
        return {
            slot.sensor_id: {
                "status": slot.status,
                "reason": slot.reason,
                "age_ns": ages[slot.sensor_id],
                "sample_index": (
                    slot.sample.sample_index if slot.sample is not None else None
                ),
                "capture_time_ns": (
                    slot.sample.capture_time_ns if slot.sample is not None else None
                ),
                "available_time_ns": (
                    slot.sample.available_time_ns if slot.sample is not None else None
                ),
            }
            for slot in self.slots
        }


class CausalSensorSynchronizer:
    """Multi-rate causal queue supporting native rates and downstream 10 Hz alignment.

    Each ingested sample preserves its original ``capture_time_ns`` and
    ``available_time_ns``. Querying at ``t_query_ns`` selects the latest eligible
    sample with ``available_time_ns <= t_query_ns`` without ever looking ahead.

    ``retention_ns`` (default ``None``: keep every sample) bounds the memory of long
    closed-loop runs: per sensor, samples made available more than ``retention_ns`` before
    the newest one are dropped, except the latest of them (by the query key). Every query at
    a time ``>= newest available - retention_ns`` therefore returns exactly what it returns
    without pruning; ``native_samples`` and ``align_to_grid`` then cover the window only.
    """

    def __init__(
        self, specs: Sequence[SensorSyncSpec], *, retention_ns: int | None = None
    ) -> None:
        if not specs:
            raise ConfigurationError("CausalSensorSynchronizer requires at least one spec")
        seen: set[str] = set()
        ordered = sorted(specs, key=lambda s: s.sensor_id)
        for spec in ordered:
            require_type(spec, SensorSyncSpec, "spec")
            if spec.sensor_id in seen:
                raise ConfigurationError(f"duplicate sensor_id {spec.sensor_id!r}")
            seen.add(spec.sensor_id)
        self._specs: tuple[SensorSyncSpec, ...] = tuple(ordered)
        self._spec_map: dict[str, SensorSyncSpec] = {s.sensor_id: s for s in ordered}
        self._queues: dict[str, list[SensorObservation]] = {s.sensor_id: [] for s in ordered}
        if retention_ns is not None:
            integer(retention_ns, "retention_ns", minimum=1)
        self._retention_ns = retention_ns

    @property
    def sensor_ids(self) -> tuple[str, ...]:
        return tuple(s.sensor_id for s in self._specs)

    def reset(self) -> None:
        """Clear all queued native samples cleanly between episodes."""
        for sid in self._queues:
            self._queues[sid].clear()

    def queue_sizes(self) -> dict[str, int]:
        return {sid: len(samples) for sid, samples in self._queues.items()}

    def ingest(self, sample: SensorObservation) -> None:
        """Append one native sensor sample into its causal stream buffer."""
        require_type(sample, SensorObservation, "sample")
        if sample.sensor_id not in self._queues:
            raise ContractError(
                f"unconfigured sensor_id {sample.sensor_id!r} for synchronizer"
            )
        queue = self._queues[sample.sensor_id]
        # Avoid duplicate ingestion of the exact same sample (e.g. from repeated Observation slots).
        for existing in reversed(queue):
            if (
                existing.sample_index == sample.sample_index
                and existing.capture_time_ns == sample.capture_time_ns
                and existing.available_time_ns == sample.available_time_ns
            ):
                if existing != sample:
                    raise ContractError(
                        f"conflicting duplicate sample for {sample.sensor_id!r} "
                        f"at sample_index={sample.sample_index}"
                    )
                return
        queue.append(sample)
        queue.sort(
            key=lambda s: (s.available_time_ns, s.capture_time_ns, s.sample_index)
        )
        if self._retention_ns is not None:
            self._prune(queue)

    def _prune(self, queue: list[SensorObservation]) -> None:
        cutoff = queue[-1].available_time_ns - self._retention_ns
        old = [s for s in queue if s.available_time_ns <= cutoff]
        if len(old) <= 1:
            return
        # The sample any query at t >= cutoff would pick among the old ones (same key as query).
        keep = max(old, key=lambda s: (s.capture_time_ns, s.available_time_ns, s.sample_index))
        queue[:] = [keep, *(s for s in queue if s.available_time_ns > cutoff)]

    def ingest_samples(self, samples: Iterable[SensorObservation]) -> None:
        for sample in samples:
            self.ingest(sample)

    def ingest_observation(self, observation: Observation) -> None:
        """Ingest all valid samples published in a runtime ``Observation``."""
        require_type(observation, Observation, "observation")
        for slot in observation.sensors:
            if slot.sensor_id in self._queues and slot.sample is not None:
                self.ingest(slot.sample)

    def native_samples(self, sensor_id: str) -> tuple[SensorObservation, ...]:
        """Return all preserved original native-rate samples for ``sensor_id``."""
        if sensor_id not in self._queues:
            raise KeyError(f"unknown sensor_id {sensor_id!r}")
        return tuple(self._queues[sensor_id])

    def query(
        self, query_time_ns: int, *, grid_index: int | None = None
    ) -> SynchronizedFrame:
        """Select the latest strictly causal sample per sensor at ``query_time_ns``."""
        integer(query_time_ns, "query_time_ns", minimum=0)
        slots: list[SensorSlot] = []
        ages: list[tuple[str, int | None]] = []

        for spec in self._specs:
            sid = spec.sensor_id
            eligible = [
                s for s in self._queues[sid] if s.available_time_ns <= query_time_ns
            ]
            if not eligible:
                slots.append(SensorSlot(sid, "missing", reason="awaiting_initial_sample"))
                ages.append((sid, None))
                continue

            # Latest captured sample among those already available by query_time_ns.
            latest = max(
                eligible,
                key=lambda s: (s.capture_time_ns, s.available_time_ns, s.sample_index),
            )
            age_ns = query_time_ns - latest.capture_time_ns
            if latest.status == "invalid":
                slots.append(
                    SensorSlot(
                        sid,
                        "invalid",
                        reason=latest.reason or "invalid_sensor_sample",
                    )
                )
                ages.append((sid, age_ns))
                continue

            if spec.max_age_ns is not None and age_ns > spec.max_age_ns:
                slots.append(SensorSlot(sid, "stale", reason="sample_expired"))
                ages.append((sid, age_ns))
                continue

            slots.append(SensorSlot(sid, "valid", latest))
            ages.append((sid, age_ns))

        return SynchronizedFrame(
            query_time_ns=query_time_ns,
            slots=tuple(slots),
            ages_ns=tuple(ages),
            grid_index=grid_index,
            causal_verified=True,
        )

    def align_to_grid(
        self,
        *,
        start_time_ns: int = 0,
        end_time_ns: int,
        grid_dt_ns: int = DEFAULT_DATASET_GRID_DT_NS,
    ) -> tuple[SynchronizedFrame, ...]:
        """Causally sample preserved native streams onto a regular downstream grid (default 10 Hz)."""
        integer(start_time_ns, "start_time_ns", minimum=0)
        integer(end_time_ns, "end_time_ns", minimum=start_time_ns)
        integer(grid_dt_ns, "grid_dt_ns", minimum=1)
        frames: list[SynchronizedFrame] = []
        idx = 0
        t_ns = start_time_ns
        while t_ns <= end_time_ns:
            frames.append(self.query(t_ns, grid_index=idx))
            idx += 1
            t_ns = start_time_ns + idx * grid_dt_ns
        return tuple(frames)


@dataclass(frozen=True, slots=True)
class ActionSubtick:
    """One native-rate controller action command spanning ``[start_time_ns, end_time_ns]``."""

    start_time_ns: int
    end_time_ns: int
    linear_x_mps: float
    linear_y_mps: float
    angular_z_radps: float

    def __post_init__(self) -> None:
        integer(self.start_time_ns, "start_time_ns", minimum=0)
        integer(self.end_time_ns, "end_time_ns", minimum=self.start_time_ns + 1)
        finite(self.linear_x_mps, "linear_x_mps")
        finite(self.linear_y_mps, "linear_y_mps")
        finite(self.angular_z_radps, "angular_z_radps")

    @property
    def twist(self) -> tuple[float, float, float]:
        return (self.linear_x_mps, self.linear_y_mps, self.angular_z_radps)


@dataclass(frozen=True, slots=True)
class ActionIntervalAggregation:
    """10 Hz dataset action-interval record compatible with 20 Hz (50 ms) control subticks.

    Prevents silently taking a single 50 ms command to represent a 100 ms dataset
    interval when the two subtick commands differ.
    """

    interval_start_ns: int
    interval_end_ns: int
    mean_twist: tuple[float, float, float]
    subtick_twists: tuple[tuple[float, float, float], ...]
    subtick_durations_ns: tuple[int, ...]
    coverage_fraction: float
    is_piecewise_constant: bool
    has_intrainterval_change: bool
    single_subtick_representation_safe: bool
    max_subtick_delta: tuple[float, float, float]


def aggregate_action_interval(
    subticks: Sequence[ActionSubtick],
    interval_start_ns: int,
    interval_end_ns: int,
    *,
    const_tol: float = 1e-9,
) -> ActionIntervalAggregation:
    """Aggregate native controller actions (e.g. two 50 ms ticks) over a 100 ms interval.

    Raises ``ContractError`` if no subtick overlaps the interval or if any supplied
    subtick starts after ``interval_end_ns`` (future-action contamination guard).
    """
    integer(interval_start_ns, "interval_start_ns", minimum=0)
    integer(interval_end_ns, "interval_end_ns", minimum=interval_start_ns + 1)
    if not subticks:
        raise ContractError("cannot aggregate empty action subtick sequence")

    total_span_ns = interval_end_ns - interval_start_ns
    overlapping: list[tuple[ActionSubtick, int]] = []
    for sub in subticks:
        require_type(sub, ActionSubtick, "subtick")
        if sub.start_time_ns >= interval_end_ns:
            raise ContractError(
                f"future action subtick [{sub.start_time_ns}, {sub.end_time_ns}] "
                f"exceeds interval end {interval_end_ns}"
            )
        ov_start = max(sub.start_time_ns, interval_start_ns)
        ov_end = min(sub.end_time_ns, interval_end_ns)
        if ov_end > ov_start:
            overlapping.append((sub, ov_end - ov_start))

    if not overlapping:
        raise ContractError(
            f"no action subticks overlap interval [{interval_start_ns}, {interval_end_ns}]"
        )

    covered_ns = sum(dur for _, dur in overlapping)
    vx = sum(sub.linear_x_mps * dur for sub, dur in overlapping) / covered_ns
    vy = sum(sub.linear_y_mps * dur for sub, dur in overlapping) / covered_ns
    wz = sum(sub.angular_z_radps * dur for sub, dur in overlapping) / covered_ns

    twists = tuple(sub.twist for sub, _ in overlapping)
    durations = tuple(dur for _, dur in overlapping)
    deltas = tuple(
        max(t[axis] for t in twists) - min(t[axis] for t in twists) for axis in range(3)
    )
    is_const = all(d <= const_tol for d in deltas)
    coverage = covered_ns / total_span_ns
    return ActionIntervalAggregation(
        interval_start_ns=interval_start_ns,
        interval_end_ns=interval_end_ns,
        mean_twist=(float(vx), float(vy), float(wz)),
        subtick_twists=twists,
        subtick_durations_ns=durations,
        coverage_fraction=float(coverage),
        is_piecewise_constant=is_const,
        has_intrainterval_change=not is_const,
        single_subtick_representation_safe=bool(is_const and coverage >= 1.0 - 1e-9),
        max_subtick_delta=(float(deltas[0]), float(deltas[1]), float(deltas[2])),
    )
