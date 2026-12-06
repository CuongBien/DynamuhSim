# PERF-01: Đo nền và chụp "ảnh chuẩn" trước khi tối ưu `SensorPayload`

- **Ngày:** `2026-12-06` · **HEAD:** `b7a2337e` (dirty) · **Runtime:** native (`runs/native_runtime/venv`, Python `3.12.3`, numpy `2.5.4`, MuJoCo `4.0.0`, `MUJOCO_GL=egl`).
- **Phụ thuộc:** [RG-04](RG-04.md) PASS. Chỉ đo, không sửa mã sản phẩm.

## File đã đổi

| File | Thay đổi |
| --- | --- |
| [perf_sensor_payload_baseline.py](../../../../scripts/diagnostics/perf_sensor_payload_baseline.py) | Script mới. Chạy family cố định 6 lần: 3 lần đo bằng `perf_counter`, 3 lần dưới cProfile. Băm SHA-256 chuẩn hóa (float theo bit IEEE-754; mảng theo dtype, shape, byte) cho từng bản ghi nhánh và các khối `prefix_fingerprint`, `future_10hz`, `post_native_50ms`; dừng với lỗi nếu hash khác nhau giữa các lần. Kiểm kê shape và kiểu phần tử payload theo cảm biến. Ghi provenance (HEAD, dirty, SHA-256 của `observations.py`) |

## XÁC MINH 1: mọi nơi tạo `SensorPayload` (TC1)

Tìm bằng `grep -rn "SensorPayload(" src tests scripts`, cộng các helper gián tiếp (`_payload`, `_flat_payload`; LiDAR import `_payload` từ `depth_camera`). Cột "Kiểu phần tử" lấy từ phần kiểm kê trong `baseline.json` (mẫu thật của lần chạy) và từ việc đọc mã.

| # | Vị trí | Cảm biến / dữ liệu | Shape | Kiểu `values` | Kiểu `valid_mask` | Số lần mỗi lần chụp |
| ---: | --- | --- | --- | --- | --- | --- |
| 1 | [depth_camera.py:126](../../../../src/narrow_nav/simulation/mujoco/depth_camera.py#L126) `_payload` ← `D435iCapture.capture` (dòng 200, 204) | Depth quan sát và `CleanDepthFrame` | `(480, 640)` | `float` (từ `float32.ravel().tolist()`) | `bool` (từ `ndarray[bool].tolist()`) | 2 (observed + clean) |
| 2 | [lidar_sensor.py:103](../../../../src/narrow_nav/simulation/mujoco/lidar_sensor.py#L103), 106 (gọi `_payload` của depth) | LiDAR quan sát và `CleanLidarScan` | `(500,)` | `float` | `bool` | 2 |
| 3 | [proprioception_sensors.py:36](../../../../src/narrow_nav/simulation/mujoco/proprioception_sensors.py#L36) `_flat_payload` ← dòng 79/82 | IMU quan sát + clean | `(6,)` | `float` (`float(v)`) | `bool` (toàn `True`) | 2 |
| 4 | như trên ← dòng 120/123 | Wheel encoder quan sát + clean | `(4,)` | `float` | `bool` | 2 |
| 5 | như trên ← dòng 174, 196, 231 | Odometry clean + quan sát (reset và mỗi lần chụp) | `(24,)` | `float` | `bool` | 2 |
| 6 | [raw_episode.py:50](../../../../src/narrow_nav/dataset/raw_episode.py#L50) | Đọc lại Depth từ archive NPZ | `(480, 640)` | `float` (từ `float32` mét `.tolist()`) | `bool` | 1 mỗi mẫu đọc |
| 7 | [raw_episode.py:86](../../../../src/narrow_nav/dataset/raw_episode.py#L86) | Đọc lại stream số từ JSON lines | theo `payload["shape"]` | kiểu JSON (`float`, hoặc `int` nếu file ghi số nguyên) | `bool` hoặc `None` | 1 mỗi mẫu đọc |
| 8 | [test_teleop_depth.py:67](../../../../tests/simulation/test_teleop_depth.py#L67), 68 | Test | `(2, 2)` | `float` | `bool` | — |
| 9 | [test_sync_tracking_09_06.py:123](../../../../tests/simulation/test_sync_tracking_09_06.py#L123) | Test | `(1,)` | `float` | `bool` | — |
| 10 | [test_core_actions.py:51](../../../../tests/unit/test_core_actions.py#L51) | Test | `(2,)` | `float` | `None` | — |
| 11 | [test_horizon_consistency.py:261](../../../../tests/unit/test_horizon_consistency.py#L261), 280 | Test (LiDAR, odometry giả) | `(500,)`, `(24,)` | `float` | `bool` | — |
| 12 | [test_mppi_deadline_mode.py:100](../../../../tests/unit/test_mppi_deadline_mode.py#L100), 112 | Test (LiDAR, odometry giả) | `(500,)`, `(24,)` | `float` | `bool` | — |

Các nơi khác chỉ *nhận* `SensorPayload` (không tạo): `core/states.py` (5 kiểu `Clean*` gọi `require_type(payload, SensorPayload, …)`), `simulation/record_depth.py` (`_write_depth`), `simulation/proprioception_config.py` (`parse_odometry_payload`), và `perception` (`calibration.py`, `tracker.py`).

Sai khác với đề bài: task ghi `src/narrow_nav/sensors/depth_camera.py`; file thật là `src/narrow_nav/simulation/mujoco/depth_camera.py`. Chỉ khác đường dẫn, hàm `_payload` vẫn như mô tả.

## XÁC MINH 2: các kiểm tra trong `SensorPayload.__post_init__` và thông điệp lỗi (TC2)

[observations.py](../../../../src/narrow_nav/core/observations.py) (trước PERF-02). Mọi lỗi là `ContractError`, trừ một trường hợp ở mục 6. Thông điệp không chứa chỉ số phần tử.

| # | Kiểm tra (theo thứ tự) | Hàm | Điều kiện lỗi | Thông điệp |
| ---: | --- | --- | --- | --- |
| 1 | `shape` là `tuple` | `require_type(shape, tuple, "shape")` | `not isinstance(shape, tuple)` | `shape must be tuple` |
| 2 | `values` là `tuple` | `require_type(values, tuple, "values")` | `not isinstance(values, tuple)` | `values must be tuple` |
| 3 | `shape` không rỗng | trực tiếp | `not shape` | `sensor payload must have at least one dimension` |
| 4 | Mỗi chiều là số nguyên ≥ 1, không phải `bool` | `integer(d, "shape dimension", minimum=1)` | `not isinstance(d, int) or isinstance(d, bool) or d < 1` | `shape dimension must be an integer >= 1` |
| 5 | Số phần tử khớp shape | trực tiếp | `prod(shape) != len(values)` | `sensor values must match shape` |
| 6 | **Mỗi phần tử** của `values` là số hữu hạn | `finite(v, "sensor value")`, vòng lặp Python | (a) `not isinstance(v, (int, float)) or isinstance(v, bool)`; (b) `float(v)` gây `OverflowError` (số nguyên quá lớn); (c) `not math.isfinite(float(v))` | `sensor value must be a finite number` cho (a)–(c). Nếu `isinstance(v, float)` đúng nhưng `float(v)` gây lỗi khác `OverflowError` (ví dụ đối tượng giả dạng `float` qua `__class__`), lỗi gốc (`TypeError`) đi ra nguyên vẹn |
| 7 | `valid_mask` (nếu khác `None`) là `tuple` | `require_type(mask, tuple, "valid_mask")` | không phải `tuple` | `valid_mask must be tuple` |
| 8 | Độ dài mask khớp | trực tiếp | `len(mask) != len(values)` | `valid_mask must match shape` |
| 9 | **Mỗi phần tử** của mask là `bool` | `require_type(m, bool, "mask value")`, vòng lặp Python | `not isinstance(m, bool)` (`np.bool_`, `int`, `None` đều bị từ chối) | `mask value must be bool` |

Hệ quả cho các kiểu đặc biệt: `True`/`False` bị từ chối làm `values`; `int` được chấp nhận; `numpy.float64` (lớp con của `float`) được chấp nhận nếu hữu hạn; `numpy.float32`, `numpy.int64`, `Decimal`, `Fraction`, `str`, `None` bị từ chối. Vòng lặp dừng ở phần tử lỗi **đầu tiên**, và mọi lỗi giá trị được báo trước mọi lỗi mask.

## Lệnh

```bash
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B \
  scripts/diagnostics/perf_sensor_payload_baseline.py --out runs/perf_sensor_payload/baseline.json
```

Fixture: `fa_head_on_w120`, ORCA `H2`, seed `90903`, MPPI seed `190903`, anchor `2.0 s`, depth bật, K = 4 (`natural_closed_loop_mppi`, `scripted_advance`, `scripted_stop`, `scripted_lateral_left`, profile `action_branching_v1.yaml`, cùng bộ nhánh với `d12b_render_budget.py`).

## Ảnh chuẩn (TC3)

`runs/perf_sensor_payload/baseline.json` (SHA-256 file `48bf4fcc56346bae…`; `observations.py` lúc đo `d1be956e169e0065…`). Cả 6 lần chạy cho cùng một bộ hash (`deterministic_across_runs = true`). 16 ký tự đầu của từng hash:

| Nhánh | Bản ghi nhánh | `prefix_fingerprint` | `future_10hz` | `post_native_50ms` |
| --- | --- | --- | --- | --- |
| `natural_closed_loop_mppi` | `88d295b9f6bf714f…` | `7fb0029c85f9f9c9…` | `2552a5d0dc4951c5…` | `51969b0d3e3309db…` |
| `scripted_advance` | `0c09cc8168361705…` | `7fb0029c85f9f9c9…` | `f3c2e41e4fd2a0dc…` | `05dd58e6df8b292d…` |
| `scripted_stop` | `ec3ca00e0ca9ed11…` | `7fb0029c85f9f9c9…` | `bb24520eef379ff7…` | `410276dfdcaa2e4f…` |
| `scripted_lateral_left` | `3f427c1a2c711600…` | `7fb0029c85f9f9c9…` | `48f718a9930347af…` | `ae093f800bbe45f4…` |

Bốn nhánh có chung `prefix_fingerprint`, đúng với parity tiền tố.

## Thời gian (trung vị 3 lần)

**Đo bằng `perf_counter`** (bộ hẹn giờ bọc `SensorPayload.__post_init__`, overhead thấp). Đây là số đại diện cho thời gian thực:

| Nhánh | Tổng nhánh (s) | `__post_init__` (s) | Tỷ lệ | Lần gọi | 3 lần đo tổng (s) | 3 lần đo `__post_init__` (s) |
| --- | ---: | ---: | ---: | ---: | --- | --- |
| `natural_closed_loop_mppi` | 14.81 | 7.63 | 51.5% | 3310 | 16.30 / 14.81 / 14.70 | 7.88 / 7.63 / 7.49 |
| `scripted_advance` | 13.64 | 7.45 | 54.6% | 3310 | 14.99 / 13.64 / 13.46 | 7.87 / 7.45 / 7.31 |
| `scripted_stop` | 13.81 | 7.58 | 54.9% | 3310 | 14.84 / 13.46 / 13.81 | 7.81 / 7.35 / 7.58 |
| `scripted_lateral_left` | 13.99 | 7.57 | 54.1% | 3310 | 13.99 / 14.05 / 13.96 | 7.57 / 7.57 / 7.59 |

**Dưới cProfile**. Overhead của profiler làm phồng cả tổng nhánh lẫn `__post_init__`, vì vòng lặp gọi `finite()` khoảng 62 triệu lần mỗi nhánh:

| Nhánh | Tổng nhánh (s) | `__post_init__` (s) | Tỷ lệ | Lần gọi | 3 lần đo tổng (s) | 3 lần đo `__post_init__` (s) |
| --- | ---: | ---: | ---: | ---: | --- | --- |
| `natural_closed_loop_mppi` | 51.34 | 43.40 | 84.5% | 3310 | 51.34 / 51.89 / 50.14 | 43.40 / 43.92 / 42.51 |
| `scripted_advance` | 50.57 | 43.67 | 86.4% | 3310 | 51.74 / 50.57 / 50.46 | 44.36 / 43.67 / 43.56 |
| `scripted_stop` | 53.49 | 45.84 | 85.7% | 3310 | 53.49 / 50.71 / 54.05 | 46.17 / 44.11 / 45.84 |
| `scripted_lateral_left` | 53.08 | 45.42 | 85.6% | 3310 | 56.46 / 50.30 / 53.08 | 48.59 / 43.61 / 45.42 |

Mỗi nhánh gọi `__post_init__` `3310` lần; phần lớn thời gian nằm ở khoảng `200` payload Depth `640×480` (observed + clean).

## Kết quả

| TC | Kết quả |
| --- | --- |
| TC1 | **PASS**: bảng 12 nơi tạo `SensorPayload` (7 trong `src`, 5 trong `tests`) kèm cảm biến, shape và kiểu phần tử |
| TC2 | **PASS**: danh sách 9 kiểm tra theo thứ tự cùng thông điệp lỗi hiện tại |
| TC3 | **PASS**: `baseline.json` có SHA-256 của 4 bản ghi nhánh và 3 khối mỗi nhánh, cùng thời gian trung vị 3 lần (cả hai cách đo) |

## Giới hạn

- Một lần chạy test unit khoảng 5 s (`test_sensor_payload_validation_equivalence.py` trên mã cũ) chạy song song với lần đo `timer` đầu tiên. Lần đó chậm hơn hai lần sau khoảng 1–1.5 s ở nhánh tự nhiên; trung vị không bị ảnh hưởng.
- Số đo trên một máy, một fixture.

## Exit

**PASS**
