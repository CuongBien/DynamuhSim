from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from narrow_nav.dataset.rgbd_preprocessing import (
    RgbdPreprocessor,
    load_rgbd_preprocessing_config,
)
from narrow_nav.simulation.configuration import compose_config
from narrow_nav.simulation.depth_config import DepthOutputConfig, depth_from_config
from narrow_nav.simulation.rgbd_archive import (
    decode_depth_arrays,
    encode_depth_mm,
    read_recorded_rgbd,
)

ROOT = Path(__file__).resolve().parents[2]


def test_depth_mm_conversion_and_legacy_depth_decoding():
    depth = np.array([[0, 1.2344, 1.2346, 65.535, 65.536, np.nan]], dtype=np.float32)
    millimetres, mask = encode_depth_mm(depth, np.ones(depth.shape, dtype=bool))
    assert millimetres.dtype == np.uint16
    np.testing.assert_array_equal(millimetres, [[0, 1234, 1235, 65535, 0, 0]])
    decoded, decoded_mask = decode_depth_arrays(
        {"depth_mm": millimetres, "depth_unit_m": np.array(0.001), "valid_mask": mask}
    )
    np.testing.assert_allclose(decoded[mask], depth[mask], atol=0.0005, rtol=0)
    np.testing.assert_array_equal(decoded_mask, mask)

    old_depth, old_mask = decode_depth_arrays({"depth_m": depth, "valid_mask": mask})
    np.testing.assert_array_equal(old_depth, depth)
    np.testing.assert_array_equal(old_mask, mask)


def test_read_native_archive_and_preprocess_matches_inference(tmp_path):
    config = load_rgbd_preprocessing_config(
        ROOT / "configs/dataset/rgbd_preprocessing_v1.yaml"
    )
    capture = depth_from_config(
        compose_config(overrides=("robots=mecanum_robot", "sensors=d435i_vga"))
    )
    assert config.model_image_shape == (256, 256)
    assert config.geometry is None
    native_pipeline = RgbdPreprocessor(config, capture.calibration, capture.rgb)
    rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    rgb[..., 0] = np.arange(640) % 256
    depth_mm = np.full((480, 640), 2000, dtype=np.uint16)
    depth_mm[:240, :320] = 6000
    depth_mm[:, 320:] = 0
    valid = depth_mm > 0
    path = tmp_path / "depth_00000002.npz"
    np.savez_compressed(
        path,
        rgb=rgb,
        depth_mm=depth_mm,
        depth_unit_m=0.001,
        valid_mask=valid,
        sample_index=2,
        capture_time_ns=68_000_000,
        available_time_ns=108_000_000,
        rgb_frame_id="rgb_optical",
        frame_id="depth_optical",
    )
    frame = read_recorded_rgbd(path)
    assert (frame.sample_index, frame.capture_time_ns, frame.available_time_ns) == (
        2,
        68_000_000,
        108_000_000,
    )
    native = native_pipeline.prepare_for_training(
        frame.rgb, frame.depth_m, frame.valid_mask
    )
    assert native.rgb.shape == frame.rgb.shape
    assert native.depth.shape == frame.depth_m.shape
    np.testing.assert_array_equal(native.valid_mask, frame.valid_mask)
    assert native_pipeline.depth_calibration == capture.calibration
    assert native_pipeline.rgb_calibration == capture.rgb

    # Select geometry explicitly for this test, independent of the capture profile.
    height, width = config.model_image_shape
    config = replace(
        config, geometry=DepthOutputConfig(width, height, "center_crop_nearest")
    )
    pipeline = RgbdPreprocessor(config, capture.calibration, capture.rgb)
    model = pipeline.prepare_for_training(frame.rgb, frame.depth_m, frame.valid_mask)
    robot = pipeline.prepare_for_inference(rgb, depth_mm)
    np.testing.assert_array_equal(model.rgb, robot.rgb)
    np.testing.assert_array_equal(model.depth, robot.depth)
    np.testing.assert_array_equal(model.valid_mask, robot.valid_mask)
    assert model.rgb.shape == (256, 256, 3)
    assert model.depth.shape == (256, 256)
    assert model.depth.dtype == model.rgb.dtype == np.float32
    assert model.rgb[0, 0, 0] == pytest.approx(80 / 255)
    np.testing.assert_array_equal(np.unique(model.depth[model.valid_mask]), [2.0, 6.0])
    np.testing.assert_array_equal(model.depth[~model.valid_mask], 0.0)
    for original, new in (
        (capture.calibration, pipeline.depth_calibration),
        (capture.rgb, pipeline.rgb_calibration),
    ):
        assert new.fx_px == pytest.approx(original.fx_px * 256 / 480)
        assert new.cx_px == pytest.approx((original.cx_px - 80 + 0.5) * 256 / 480 - 0.5)
    assert pipeline.rgb_calibration.rotation_to_depth == capture.rgb.rotation_to_depth


def test_augmentation_is_deterministic_and_training_only():
    config = load_rgbd_preprocessing_config(
        ROOT / "configs/dataset/rgbd_preprocessing_v1.yaml"
    )
    profile = depth_from_config(
        compose_config(overrides=("robots=mecanum_robot", "sensors=d435i_vga"))
    )
    config = replace(
        config,
        geometry=DepthOutputConfig(320, 240, "resize_nearest"),
        rgb_sigma=4.0,
        depth_noise=replace(config.depth_noise, enabled=True),
    )
    pipeline = RgbdPreprocessor(config, profile.calibration, profile.rgb)
    rgb = np.full((480, 640, 3), 100, dtype=np.uint8)
    depth = np.full((480, 640), 2000, dtype=np.uint16)
    inference = pipeline.prepare_for_inference(rgb, depth)
    pipeline.reset_training(42)
    first = pipeline.prepare_for_training(rgb, depth)
    pipeline.reset_training(42)
    replay = pipeline.prepare_for_training(rgb, depth)
    assert not np.array_equal(first.rgb, inference.rgb)
    assert not np.array_equal(first.depth, inference.depth)
    np.testing.assert_array_equal(first.rgb, replay.rgb)
    np.testing.assert_array_equal(first.depth, replay.depth)
    np.testing.assert_array_equal(
        inference.rgb, pipeline.prepare_for_inference(rgb, depth).rgb
    )
    np.testing.assert_array_equal(rgb, 100)
    np.testing.assert_array_equal(depth, 2000)
