"""Read native sensor samples for downstream synchronization and features."""

from collections.abc import Iterator
from json import loads
from pathlib import Path

import numpy as np

from narrow_nav.core.observations import RgbImage, SensorObservation, SensorPayload
from narrow_nav.simulation.depth_config import (
    DEPTH_FRAME_ID,
    DEPTH_SENSOR_ID,
    RGB_FRAME_ID,
)
from narrow_nav.simulation.rgbd_archive import decode_depth_arrays


def iter_depth_sensor_stream(run: Path) -> Iterator[SensorObservation]:
    """Expose archived paired RGB-D to the same synchronizer used by the runtime."""
    manifest = loads((run / "manifest.json").read_text())
    stream = manifest.get("raw_streams", {}).get(DEPTH_SENSOR_ID)
    if stream is None:
        raise ValueError("no recorded depth stream")
    previous_capture = -1
    for index in range(stream["sample_count"]):
        path = run / stream["path_pattern"].format(sample_index=index)
        with np.load(path, allow_pickle=False) as data:
            capture_time = data["capture_time_ns"].item()
            if (
                data["episode_id"].item() != manifest["episode_id"]
                or data["schema_version"].item() != manifest["schema_version"]
                or data["sample_index"].item() != index
                or data["sensor_id"].item() != DEPTH_SENSOR_ID
                or data["frame_id"].item() != DEPTH_FRAME_ID
                or data["rgb_frame_id"].item() != RGB_FRAME_ID
                or capture_time <= previous_capture
            ):
                raise ValueError(f"invalid metadata for depth sample {index}")
            metres, mask = decode_depth_arrays(data)
            rgb = data["rgb"]
            if rgb.dtype != np.uint8 or rgb.shape != (*metres.shape, 3):
                raise ValueError(f"invalid paired RGB image for depth sample {index}")
            sample = SensorObservation(
                sensor_id=DEPTH_SENSOR_ID,
                source=data["source"].item(),
                frame_id=data["frame_id"].item(),
                sample_index=index,
                capture_time_ns=capture_time,
                available_time_ns=data["available_time_ns"].item(),
                payload=SensorPayload(
                    metres.shape,
                    tuple(metres.ravel().tolist()),
                    tuple(mask.ravel().tolist()),
                ),
                rgb=RgbImage(metres.shape[1], metres.shape[0], rgb.tobytes()),
            )
        previous_capture = capture_time
        yield sample


def iter_numeric_sensor_stream(
    run: Path, sensor_id: str
) -> Iterator[SensorObservation]:
    """Read an archived numeric stream on its capture clock with causal timestamps."""
    manifest = loads((run / "manifest.json").read_text())
    stream = manifest.get("raw_streams", {}).get(sensor_id)
    if stream is None or "path" not in stream:
        raise ValueError(f"no recorded numeric stream for {sensor_id!r}")

    count = 0
    previous_capture = -1
    with (run / stream["path"]).open() as source:
        for line in source:
            record = loads(line)
            if (
                record.pop("schema_version") != manifest["schema_version"]
                or record.pop("episode_id") != manifest["episode_id"]
                or record["sensor_id"] != sensor_id
                or record["sample_index"] != count
                or record["capture_time_ns"] <= previous_capture
            ):
                raise ValueError(f"invalid metadata for {sensor_id!r} sample {count}")
            payload = record.pop("payload")
            if payload is not None:
                mask = payload["valid_mask"]
                payload = SensorPayload(
                    tuple(payload["shape"]),
                    tuple(payload["values"]),
                    tuple(mask) if mask is not None else None,
                )
            sample = SensorObservation(**record, payload=payload)
            previous_capture = sample.capture_time_ns
            count += 1
            yield sample
    if count != stream["sample_count"]:
        raise ValueError(f"incomplete numeric stream for {sensor_id!r}")
