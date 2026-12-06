# PERF-02: Tối ưu kiểm tra trong `SensorPayload.__post_init__`, giữ nguyên dạng lưu tuple

- **Ngày:** `2026-12-06` · **HEAD:** `b7a2337e` (dirty) · **Runtime:** native (`runs/native_runtime/venv`, `MUJOCO_GL=egl`) cho mọi lệnh pytest; `ruff` từ `.venv`.
- **Phụ thuộc:** [PERF-01](PERF-01.md) PASS. Ảnh chuẩn: `runs/perf_sensor_payload/baseline.json`.

## File đã đổi

| File | Thay đổi |
| --- | --- |
| [validation.py](../../../../src/narrow_nav/core/validation.py) | Thêm 2 hàm mới `finite_each(values, field)` và `require_type_each(values, expected, field)`. **Không sửa** `finite` hay `require_type` |
| [observations.py](../../../../src/narrow_nav/core/observations.py) | `SensorPayload.__post_init__`: thay vòng lặp `for value in values: finite(...)` bằng `finite_each(self.values, "sensor value")`, và vòng lặp mask bằng `require_type_each(self.valid_mask, bool, "mask value")`. Import đổi theo. Thứ tự kiểm tra, các kiểm tra `shape`/`values`/`valid_mask` khác, và trường lưu trữ giữ nguyên |
| [test_sensor_payload_validation_equivalence.py](../../../../tests/unit/test_sensor_payload_validation_equivalence.py) (mới) | Test TC1/TC2. Chứa `_reference_post_init`, bản sao nguyên văn của `__post_init__` trước PERF-02, làm chuẩn so sánh |

Không sửa test cũ nào.

### Cách hoạt động

```python
def finite_each(values, field):
    if set(map(type, values)) <= {float} and all(map(math.isfinite, values)):
        return                      # đường nhanh: mọi phần tử đúng kiểu float và hữu hạn
    for value in values:            # đường dự phòng: đúng vòng lặp cũ
        finite(value, field)
```

- **Đường nhanh** chỉ nhận tuple mà mọi phần tử có kiểu *chính xác* `float` (`type(v) is float`) và hữu hạn. Với các phần tử đó, `finite(v)` cũ chắc chắn chấp nhận, nên kết quả trùng. `map` lặp ở tầng C, nên không có vòng lặp Python và không gọi hàm Python cho từng phần tử.
- **Mọi trường hợp khác** đi qua vòng lặp cũ từ đầu: có `int`, `bool`, lớp con của `float` như `numpy.float64`, đối tượng giả `__class__`, NaN/±inf, hoặc kiểu lạ. Vì vậy phần tử lỗi đầu tiên ném đúng ngoại lệ và thông điệp như trước, kể cả `TypeError` gốc của đối tượng giả `float` và `OverflowError`→`ContractError` của số nguyên quá lớn.
- `require_type_each` làm tương tự với `bool`: `type(v) is bool` thì chắc chắn `isinstance(v, bool)` đúng. `np.bool_`, `int` và `None` rơi về vòng lặp cũ rồi bị từ chối như trước.
- `type(v)` không đọc thuộc tính `__class__` mà đối tượng tự khai báo, nên đối tượng giả dạng `float` không lọt vào đường nhanh.

### Vì sao không dùng numpy

Task ghi "vector hóa". Tôi không dùng numpy trong `core`, vì [quy tắc phụ thuộc](../../../architecture/03_DEPENDENCY_RULES.md) quy định "`core` chỉ dùng thư viện chuẩn cho hợp đồng nền tảng". Dùng numpy ở đây sẽ đổi hướng phụ thuộc, và việc đó cần ADR. `validation.py` hiện chỉ import `math`, `re`, `collections.abc` và `typing`. Lặp ở tầng C bằng `map` của thư viện chuẩn đạt phần lớn lợi ích mà không vi phạm quy tắc. Ngoài ra, chuyển tuple sang `ndarray` chỉ để kiểm tra cũng tốn chi phí cho mỗi payload.

## Lệnh test

```bash
# TC1, TC2
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -rs -p no:cacheprovider \
  tests/unit/test_sensor_payload_validation_equivalence.py

# TC3 (native): mọi file test của nơi tạo/dùng SensorPayload (danh sách ở PERF-01, XÁC MINH 1)
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -rfs -p no:cacheprovider \
  tests/simulation/test_d435i_depth.py tests/simulation/test_exteroception_09_04.py \
  tests/simulation/test_proprioception_09_05.py tests/simulation/test_sync_tracking_09_06.py \
  tests/simulation/test_teleop_depth.py tests/simulation/test_mppi_baseline_09_07.py \
  tests/simulation/test_mppi_trace_09_08.py tests/simulation/test_p5_termination_evaluation_09_10.py \
  tests/simulation/test_robot_control.py tests/simulation/test_human_visual_collision_09_02v.py \
  tests/unit/test_core_actions.py tests/unit/test_core_states.py tests/unit/test_horizon_consistency.py \
  tests/unit/test_mppi_deadline_mode.py tests/dataset/test_rgbd_preprocessing.py

# TC3 bổ sung (native, máy rảnh): các file dùng payload gián tiếp mà lần đầu bỏ sót
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -rfs -p no:cacheprovider \
  tests/simulation/test_action_branching_09_09.py tests/simulation/test_d12a_conditioning_record.py \
  tests/simulation/test_d12a_hold_convention.py tests/simulation/test_d12b_branch_set.py \
  tests/simulation/test_articulated_human_09_02r.py

# TC4
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -rs -p no:cacheprovider \
  tests/unit tests/dataset
.venv/bin/ruff check .
```

## Kết quả

| TC | Kết quả |
| --- | --- |
| TC1 | **PASS**: `116 passed`. Gồm 3000 ca ngẫu nhiên (seed `20261206`; 1–4096 phần tử, có chèn giá trị lạ và mask lạ, shape/values/mask sai container hoặc sai độ dài). Ca mới và ca cũ cùng chấp nhận, hoặc cùng ném cùng kiểu ngoại lệ với cùng thông điệp; test cũng xác nhận đủ 9 thông điệp lỗi đều xuất hiện. Thêm 26 giá trị lạ × 4 vị trí (0, 1, 300 000, 307 199) trong payload cỡ 640×480, 9 giá trị mask lạ, và một ca kiểm tra lỗi giá trị được báo trước lỗi mask. Giá trị lạ gồm NaN, ±inf, `-0.0`, số subnormal, `True`/`False`, `int`, `10**400`, `np.float64` (cả NaN), `np.float32`, `np.int64`, `np.bool_`, `Decimal`, `Fraction`, `complex`, `str`, `None`, `list`, `tuple`, `object()` và đối tượng giả `float`. Cùng file test cũng đạt trên mã cũ (chuẩn so với chính nó) |
| TC2 | **PASS** (trong 116 test trên): với payload Depth hợp lệ 640×480, `p.values is vals`, `p.valid_mask is mask`, từng phần tử là chính đối tượng đầu vào (`is`), và byte `float64` trùng khớp. Dạng lưu vẫn là `tuple` |
| TC3 | **PASS trên máy rảnh.** Lần chạy dưới tải: `2 failed, 118 passed`; cả 2 lỗi đều là test đo thời gian thực (xem dưới). Chạy lại 2 test đó khi máy rảnh: `2 passed in 16.06s`. Bổ sung 5 file dùng payload gián tiếp (qua thu cảm biến và `prefix_fingerprint`): `test_action_branching_09_09.py` (11), `test_d12a_conditioning_record.py` (6), `test_d12a_hold_convention.py` (14), `test_d12b_branch_set.py` (4) và `test_articulated_human_09_02r.py` (7): `42 passed in 294.16s`, không skip. Tổng TC3: 162 test đạt |
| TC4 | **PASS**: `318 passed in 587.41s` (202 test cũ cộng 116 test mới); `ruff check .`: `All checks passed!` |

### Về 2 lỗi của TC3 khi máy tải nặng

Lúc chạy TC3, một job ngoài repo chiếm khoảng 10/16 lõi (load average 13–20), và TC4 cũng chạy song song.

| Test | Lỗi dưới tải | Bản chất |
| --- | --- | --- |
| `test_mppi_baseline_09_07.py::test_t10_latency_p95_fallback_and_horizon_interface` | `assert 56.72 < 45.0` (p95 thời gian lập kế hoạch MPPI) | Đo độ trễ wall-clock |
| `test_mppi_trace_09_08.py::test_t08_native_closed_loop_trace_and_deterministic_replay` | `{'planning_deadline_exceeded': True} != {…: False}` giữa 2 lần replay; mọi tensor và 39 trường khác của plan trùng | Cờ `planning_deadline_exceeded` là phép đo wall-clock, chỉ ghi lại (`record_only`, D20) và không đổi lệnh. Test bỏ qua `planning_time_ms` khi so sánh, nhưng vẫn so sánh cờ này |

Để kiểm chứng lỗi không do PERF-02, tôi chạy T08 trên mã cũ, dưới cùng mức tải. Cách làm: bản sao `src` trong scratchpad, `observations.py` và `validation.py` lấy từ `HEAD` (sha256 `d1be956e…`, khớp PERF-01), chạy qua `PYTHONPATH`. Kết quả: **lỗi 2/2 lần, cùng trường**. Trên máy rảnh, cả 2 test đều đạt với mã mới.

## Lợi ích đo nhanh (microbenchmark)

Một payload Depth 640×480 (`float` từ `float32.tolist()`, mask `bool`), `timeit` 5×20 lần, máy rảnh (load average ≈ 1.8):

| | min / payload | trung vị / payload |
| --- | ---: | ---: |
| Cũ (vòng lặp từng phần tử) | 38.91 ms | 40.11 ms |
| Mới (`finite_each` + `require_type_each`) | 7.99 ms | 8.17 ms |

Số đo trên toàn nhánh nằm ở [PERF-03](PERF-03.md).

## Giới hạn

- Đường nhanh chỉ áp cho payload toàn `float` đúng kiểu. Payload từ JSON có số nguyên (`raw_episode.py:86`) hoặc payload chứa `numpy.float64` vẫn đi vòng lặp cũ. Kết quả vẫn đúng, chỉ không nhanh hơn. Theo kiểm kê của PERF-01, mọi payload cảm biến khi thu đều là `float`/`bool`.
- Với payload hợp lệ, đường nhanh duyệt tuple 2 lần (một lần lấy kiểu, một lần kiểm `isfinite`). Payload có lỗi duyệt thêm một lần nữa qua vòng lặp cũ; khi đó chậm hơn trước một chút, nhưng chỉ xảy ra khi đằng nào cũng ném lỗi.
- TC3 lần đầu chạy song song với TC4 và với job ngoài repo, nên phải chạy lại 2 test đo thời gian riêng khi máy rảnh.
- Danh sách TC3 lần đầu thiếu 5 file dùng payload gián tiếp; đã chạy bổ sung (42 passed). Trong đó `test_d12a_*` và `test_d12b_branch_set.py` là test mới của các task D12a/D12b trước, không phải test cũ của repo.

## Exit

**PASS** (TC1–TC4).
