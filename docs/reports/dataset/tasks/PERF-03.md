# PERF-03: Chứng minh bit-exact native và đo lợi ích của PERF-02

- **Ngày:** `2026-12-06` · **HEAD:** `b7a2337e` (dirty) · **Runtime:** native (`runs/native_runtime/venv`, Python `3.12.3`, numpy `2.5.4`, `MUJOCO_GL=egl`).
- **Phụ thuộc:** [PERF-01](PERF-01.md) (ảnh chuẩn `runs/perf_sensor_payload/baseline.json`, `observations.py` sha256 `d1be956e…`) và [PERF-02](PERF-02.md) (code mới, `observations.py` sha256 `0a77994d…`).
- Không sửa file mã nào. Output nằm dưới `runs/`, đã được `.gitignore` bỏ qua.

## Lệnh

```bash
# Đo lại bằng đúng script PERF-01, code mới; máy rảnh (load average 2.4 → 2.9), không chạy việc nặng nào khác song song
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B \
  scripts/diagnostics/perf_sensor_payload_baseline.py --out runs/perf_sensor_payload/after.json --runs 3

# TC1: so sánh golden_hashes của after.json với baseline.json (so toàn bộ chuỗi hex, từng trường)
# TC2
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -rfs \
  -p no:cacheprovider tests/simulation/test_action_branching_09_09.py -k t10
```

Fixture như PERF-01: `fa_head_on_w120`, ORCA H2, seed `90903`, MPPI seed `190903`, anchor 2.0 s, Depth bật, profile v1. Gồm 4 nhánh: `natural_closed_loop_mppi`, `scripted_advance`, `scripted_stop` và `scripted_lateral_left`. Script tự kiểm tra rằng mọi lần chạy (3 timer + 3 cProfile) cho cùng hash: `deterministic_across_runs: true`.

## Kết quả

| TC | Kết quả |
| --- | --- |
| TC1 | **PASS**: `after.json["golden_hashes"] == baseline.json["golden_hashes"]` với đủ 4 nhánh × 4 trường (`branch_record`, `prefix_fingerprint`, `future_10hz`, `post_native_50ms`); không trường nào khác |
| TC2 | **PASS**: `1 passed, 10 deselected in 54.77s` |
| TC3 | Bảng thời gian dưới |
| TC4 | Không kích hoạt (TC1 PASS); PERF-02 giữ nguyên |

### TC1: hash (16 ký tự đầu; khớp toàn bộ chuỗi)

| Nhánh | `branch_record` | `prefix_fingerprint` | `future_10hz` | `post_native_50ms` |
| --- | --- | --- | --- | --- |
| `natural_closed_loop_mppi` | `88d295b9f6bf714f` | `7fb0029c85f9f9c9` | `2552a5d0dc4951c5` | `51969b0d3e3309db` |
| `scripted_advance` | `0c09cc8168361705` | `7fb0029c85f9f9c9` | `f3c2e41e4fd2a0dc` | `05dd58e6df8b292d` |
| `scripted_stop` | `ec3ca00e0ca9ed11` | `7fb0029c85f9f9c9` | `bb24520eef379ff7` | `410276dfdcaa2e4f` |
| `scripted_lateral_left` | `3f427c1a2c711600` | `7fb0029c85f9f9c9` | `48f718a9930347af` | `ae093f800bbe45f4` |

### TC3: thời gian trước/sau (trung vị 3 lần, giây)

Chế độ **timer**: `SensorPayload.__post_init__` được bọc bằng `perf_counter`. Đây là số gần với chạy thật nhất.

| Nhánh | Tổng nhánh trước | Tổng nhánh sau | Đổi | `__post_init__` trước | `__post_init__` sau | Đổi | Tỷ lệ trước | Tỷ lệ sau |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `natural_closed_loop_mppi` | 14.81 | 9.95 | −32.8% | 7.63 | 1.74 | −77.2% | 51.5% | 17.5% |
| `scripted_advance` | 13.64 | 8.61 | −36.9% | 7.45 | 1.73 | −76.8% | 54.6% | 20.1% |
| `scripted_stop` | 13.81 | 8.51 | −38.4% | 7.58 | 1.72 | −77.3% | 54.9% | 20.2% |
| `scripted_lateral_left` | 13.99 | 8.63 | −38.3% | 7.57 | 1.70 | −77.5% | 54.1% | 19.7% |
| **Cả họ 4 nhánh** | 56.25 | 35.71 | −36.5% | 30.23 | 6.89 | −77.2% | | |

Chế độ **cProfile** (profiler làm phóng đại chi phí của vòng lặp Python cũ):

| Nhánh | Tổng nhánh trước | Tổng nhánh sau | `__post_init__` trước | `__post_init__` sau | Tỷ lệ trước | Tỷ lệ sau |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `natural_closed_loop_mppi` | 51.34 | 9.97 | 43.40 | 1.65 | 84.5% | 16.6% |
| `scripted_advance` | 50.57 | 8.88 | 43.67 | 1.69 | 86.4% | 19.1% |
| `scripted_stop` | 53.49 | 8.77 | 45.84 | 1.67 | 85.7% | 19.1% |
| `scripted_lateral_left` | 53.08 | 8.86 | 45.42 | 1.67 | 85.6% | 18.9% |

Số lần gọi `__post_init__` mỗi nhánh không đổi: 3310 trước và sau.

## Giới hạn

- Chỉ đo trên một fixture (một họ 4 nhánh, Depth bật) và một máy.
- Lần đo trước (PERF-01) có một unit test 5 s chạy chồng lên lần timer đầu; lần đo sau chạy khi máy rảnh. Lần timer đầu của PERF-01 chậm hơn khoảng 1–1.5 s ở nhánh tự nhiên; trung vị chọn một trong hai lần không bị chồng, nên số "trước" không bị phồng vì việc này.
- Thời gian `__post_init__` của chế độ timer có kèm chi phí của lớp bọc `perf_counter` (3310 lần gọi mỗi nhánh, rất nhỏ so với 1.7 s).
- TC2 chạy T10 riêng. Bộ test đầy đủ của 09.09 không thuộc task này.

## Cần researcher quyết định

1. **`__post_init__` vẫn chiếm quanh ngưỡng 20%.** Ở chế độ timer, `__post_init__` chiếm 20.1% (`scripted_advance`) và 20.2% (`scripted_stop`) thời gian nhánh, vượt ngưỡng 20% của task; hai nhánh còn lại 17.5% và 19.7%; ở chế độ cProfile cả 4 nhánh dưới 20% (16.6–19.1%). Theo điều kiện của task, phương án đổi dạng lưu `values`/`valid_mask` từ `tuple` sang `ndarray` được ghi ở đây để researcher cân nhắc. Phương án này đổi dạng lưu đã chốt ở RG-04 ("chỉ tối ưu kiểm tra, không đổi lưu trữ"), và sẽ đụng [quy tắc phụ thuộc](../../../architecture/03_DEPENDENCY_RULES.md) của `core` (chỉ dùng thư viện chuẩn). Tôi không đề xuất và không làm gì thêm.

## Exit

**PASS** (TC1, TC2 PASS; TC3 đã báo cáo; TC4 không kích hoạt).
