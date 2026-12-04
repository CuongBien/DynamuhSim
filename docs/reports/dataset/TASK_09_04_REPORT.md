# TASK 09.04 · Mô phỏng Depth D435i và LiDAR 2D (P2.2)

> **Bản ghi D435i hiện hành (2026-12-04).** Mọi profile thu đồng thời RGB–Depth clean `640×480`. Recorder lưu RGB uint8, Depth uint16 mm, mask, hiệu chuẩn và timestamp trong định dạng NPZ nén lossless. Tiền xử lý mô hình được quản lý bằng YAML dùng chung với robot. Các kết quả bên dưới giữ cấu hình và model version của từng lượt kiểm thử đã ghi. [ADR-0008](../../decisions/ADR-0008-native-rgbd-archive.md) · [Profile và lệnh thu](../../MUJOCO_D435I_DEPTH.md#thu-ảnh-nguồn-640480)

> **LiDAR ở lượt kiểm định D05.** C1M1 dùng `500` tia, `0,72°/tia`, `10 Hz`, `0,05–8,0 m` và `σ = 0,015 m`. Bốn trụ camera che `12/500` tia. Phần từ Kết luận đến bàn giao ghi kết quả nghiệm thu profile thử nghiệm trước D05. Xem cập nhật C1M1 ở cuối báo cáo hoặc [thiết kế runtime](../../architecture/05_MUJOCO_RUNTIME.md#lidar-2d-rplidar-c1m1).

> **D04-CLEAN (2026-12-04).** Các profile D435i hiện thu toàn bộ Depth và RGB8 clean. Mô hình disparity dưới đây thuộc lượt đo cũ và hiện chỉ dùng ngoại tuyến khi training. [Quyết định áp dụng](../../research/RESEARCHER_DECISION_REGISTER.md#d04-clean--thu-ảnh-clean-và-thêm-nhiễu-khi-huấn-luyện)

> **Cập nhật cảm biến clean ngày 2026-12-04.** LiDAR hiện công bố quét clean. Gaussian và dropout trong báo cáo là dữ liệu lịch sử hoặc mô hình offline. Giữ nguyên vùng mù do trụ, dải đo và lịch quét. [Quyết định mô phỏng clean](../../research/RESEARCHER_DECISION_REGISTER.md#cảm-biến-clean-và-dead-reckoning)

## Kết luận

**`PASS` cho cổng Local của TASK 09.04 (cổng Colab vẫn `NOT_EXECUTED_ON_COLAB`; thông số mô phỏng mang trạng thái `PROVISIONAL_LOCAL` chờ chốt trước phát hành production).** Đã bảo toàn nguyên vẹn profile `d435i` cũ (`424×240`, `0,105–6,0 m`, trễ `0 ms`), bổ sung profile exteroception P2.2 (`configs/sensors/d435i_lidar_p22.yaml`) kết hợp:
1. **Depth D435i `128×160`:** Render native `424×240` và giữ nguyên mô hình nhiễu stereo disparity đã kiểm định (`d435i_disparity_v1`), phạm vi `0,30–6,0 m`, crop tâm bảo toàn pixel vuông (`300×240`, `scale = 8/15`) kèm nearest-pixel sampling không pha trộn pixel invalid `0.0`, biến đổi intrinsics chuẩn pinhole (`fx' = fy' = 113,128 px`) và hàng đợi trễ nhân quả `40 ms`.
2. **LiDAR 2D 360° native:** Raycasting bằng `mujoco.mj_multiRay` tại site `robot/base_scan_origin` (`z = 0,20 m`), 360 tia (`1°/tia`), `0,15–12,0 m`, nhịp độc lập `10 Hz`, nhiễu Gaussian `σ = 0,01 m` (`±2 cm @ 2σ`), dropout `1,5%` (trong khoảng `1–2%` PBL6), bắn trúng chính xác cả tường tĩnh và collider vật lý người di chuyển, phân biệt rõ profile mô phỏng với phần cứng thật X3/A2.
3. **Cổng Clean Reference & Causal Contract:** Tách `CleanDepthFrame` và `CleanLidarScan` riêng cho QA (`get_clean_depth()`, `get_clean_lidar()`), bổ sung hàng đợi nhân quả `missing` (`awaiting_initial_sample`) / `valid` / `stale` (`sample_expired`) trên `SimulationLifecycle`, không thêm RGB khi chưa được duyệt.
4. **Kiểm chứng & Throughput:** Đạt **9/9 test T01–T09** của TASK 09.04, **6/6 test legacy D435i**, **385 passed / 4 skipped / 0 failed** trên toàn repository native và `verify_release.py` 08F `PASS`. [Đặc tả TASK 09.04](../../tasks/dataset/TASK_09_04.md) · [Hợp đồng chung](../../tasks/dataset/COMMON_CONTRACT.md) · [Preflight 09.00E](TASK_09_00E_REPORT.md)

## Kiểm tra đầu vào (Entry Gate) và nguồn gốc (Provenance)

| Hạng mục | Kết quả xác minh |
| --- | --- |
| Entry Gate | Kế thừa TASK 09.00 (`PASS`, quyết định D04 `RESOLVED_BY_SPEC` và D05 calibration LiDAR) và TASK 09.00E (`PASS_LOCAL` cho EGL/OSMesa trên MuJoCo 4.0.0; Colab `NOT_EXECUTED_ON_COLAB`). |
| Repository & Git | Nhánh `mujoco`, HEAD `86b92707`, working tree `git_dirty=true` (mang thay đổi TASK 09.02, 09.03 và 09.04; bảo toàn `configs/sensors/d435i.yaml`, `d435i_noise.py`, artifact 08F và DOCX chuẩn). |
| Nguồn chuẩn | `docs/research/PBL6_DATASET_SPECIFICATION.docx` (SHA-256 `d998beb2dab042ba4acaa20962d550f82cb525d8f3c23ec602375caa31c44d64`), P2.1 STT 12, P2.2 STT 1–2, P3 Bảng 6.2. |
| Môi trường Local native | `/tmp/narrow_nav_0900/native/bin/python`: CPython 3.12.3, Linux x86_64 glibc 2.39, MuJoCo 4.0.0, JuPedSim `1.4.2+task04u`, Python-RVO2 `0.0.0`, Shapely `2.1.2`, pytest `9.2.0`. |
| Fingerprint cấu hình | `configs/sensors/d435i_lidar_p22.yaml` SHA-256 `9b86c717a74d61040e347a742b520874bc4a924b5d025c0ff8b20835584a7069` (kiểm tại [runtime_identity.txt](../../../runs/task_09_04_local/runtime_identity.txt)). |

## Thiết kế kỹ thuật và thay đổi tệp/symbol

| Tệp | Thay đổi chính |
| --- | --- |
| [configs/sensors/d435i_lidar_p22.yaml](../../../configs/sensors/d435i_lidar_p22.yaml) | Profile P2.2 mới: Depth `d435i_p22` (`128×160`, `0,30–6,0 m`, `latency_ns=40 ms`, `stale_after_ns=200 ms`, giữ nguyên `d435i_disparity_v1`) + LiDAR `lidar_2d_p22` (`360` tia, `0,15–12,0 m`, `10 Hz`, `σ=0,01 m`, dropout `1,5%`, `stale_after_ns=250 ms`). Không gồm RGB. |
| [src/narrow_nav/core/states.py](../../../src/narrow_nav/core/states.py), [src/narrow_nav/core/protocols.py](../../../src/narrow_nav/core/protocols.py) | Thêm `CleanLidarScan` và trường tùy chọn `AdapterSnapshot.clean_lidar` (mặc định `()`, tương thích ngược 100%). |
| [src/narrow_nav/simulation/depth_config.py](../../../src/narrow_nav/simulation/depth_config.py), [src/narrow_nav/simulation/mujoco/depth_camera.py](../../../src/narrow_nav/simulation/mujoco/depth_camera.py) | Thêm `DepthOutputConfig`, `preprocess_depth_output` (center-crop `300×240` → `128×160` nearest sampling không pha trộn pixel `0.0`, biến đổi intrinsics `fx'=fy'=113,128 px`), hỗ trợ `latency_ns`/`stale_after_ns` và giữ nguyên profile `d435i` cũ. |
| [src/narrow_nav/simulation/lidar_config.py](../../../src/narrow_nav/simulation/lidar_config.py), [src/narrow_nav/simulation/lidar_noise.py](../../../src/narrow_nav/simulation/lidar_noise.py), [src/narrow_nav/simulation/mujoco/lidar_sensor.py](../../../src/narrow_nav/simulation/mujoco/lidar_sensor.py) | Cấu hình `LidarConfig`/`LidarNoiseConfig`, mô hình nhiễu `LidarNoiseModel` (`PCG64`, Gaussian + dropout + quy ước `0.0`/`False`), bộ chụp `Lidar2DCapture` dùng `mujoco.mj_multiRay` tại `robot/base_scan_origin` (quét Group 0/1/3, loại trừ tự thân vỏ mount Group 2). |
| [src/narrow_nav/simulation/backend.py](../../../src/narrow_nav/simulation/backend.py), [src/narrow_nav/simulation/configuration.py](../../../src/narrow_nav/simulation/configuration.py), [src/narrow_nav/simulation/world_builder.py](../../../src/narrow_nav/simulation/world_builder.py), [src/narrow_nav/simulation/mujoco/adapter.py](../../../src/narrow_nav/simulation/mujoco/adapter.py), [src/narrow_nav/simulation/lifecycle.py](../../../src/narrow_nav/simulation/lifecycle.py) | Thêm `LidarStreamMetadata`, đăng ký frame `base_scan`, seed độc lập `sensor.lidar`, cổng QA `get_clean_lidar()`, và hàng đợi nhân quả `_pending_samples` hỗ trợ `missing` (`awaiting_initial_sample`) / `valid` / `stale` (`sample_expired`). |
| [src/narrow_nav/dataset/ground_truth.py](../../../src/narrow_nav/dataset/ground_truth.py) | Nối tham số tùy chọn `clean_lidar_scans` vào `extract_gt_tick` để công bố `sensor_clean_reference.lidar.status = "available"` khi LiDAR hoạt động. |
| [tests/simulation/test_exteroception_09_04.py](../../../tests/simulation/test_exteroception_09_04.py) | Bộ 9 test native + thống kê phủ trọn T01–T09 kèm xuất bằng chứng JSON. |

## Kết quả kiểm thử T01–T09

| Test | Trạng thái | Bằng chứng đo thực tế |
| --- | --- | --- |
| T01 · Depth shape & intrinsics | **PASS** | Legacy `d435i` giữ `[240, 424]`, trễ `0 ms`. Profile `d435i_lidar_p22` cho `[128, 160]`, `0,30–6,0 m`, trễ `40 ms`, pixel vuông `fx'=fy'=113,1278 px`, `cx'=79,6137 px`, `cy'=62,6627 px`. [t01_depth_shape_intrinsics.json](../../../runs/task_09_04_local/evidence/t01_depth_shape_intrinsics.json) |
| T02 · Known plane Z & range clipping | **PASS** | Tường phẳng đặt đúng `Z = 2,000 m` trước tâm quang học đo được `2,00000024 m` (sai số tuyệt đối `2,38e-7 m`); vật dưới ngưỡng `0,30 m` bị cắt về `0.0` và `valid_mask=False`. [t02_known_plane_z.json](../../../runs/task_09_04_local/evidence/t02_known_plane_z.json) |
| T03 · Occlusion, invalid mask & clean ref | **PASS** | Người ở tiền cảnh che tường (`min_clean_z = 1,827 m`), `valid_fraction = 0,975`, toàn bộ pixel invalid bằng `0.0`, kênh clean tách biệt hoàn toàn với measured. [t03_occlusion_mask.json](../../../runs/task_09_04_local/evidence/t03_occlusion_mask.json) |
| T04 · Thống kê nhiễu & dropout | **PASS** | Depth disparity giữ nguyên luật `σ_z ∝ z²`: RMS tăng từ `0,00772 m` (`1 m`) → `0,03123 m` (`2 m`, 4,04×) → `0,12565 m` (`4 m`, 16,27×). LiDAR 500 lượt (180.000 tia): `σ = 0,00999 m` (cấu hình `0,010 m`, `±2 cm @ 2σ`), dropout `1,497%` (cấu hình `1,5%`). [t04_noise_statistics.json](../../../runs/task_09_04_local/evidence/t04_noise_statistics.json) |
| T05 · LiDAR 360° góc/range & xoay yaw | **PASS** | Ở `yaw=0`: tia 90° (`+Y`) = `0,450 m`, tia 270° (`-Y`) = `0,450 m`, tia 180° (`-X`) = `2,065 m`, tia 0° (`> 12 m`) invalid `0.0`. Xoay `yaw=+90°`: tia 0° = `0,385 m`, tia 90° = `2,000 m`, tia 180° = `0,515 m` (khớp chính xác offset `x=+0,065 m` của `base_scan_origin`). [t05_lidar_angle_range.json](../../../runs/task_09_04_local/evidence/t05_lidar_angle_range.json) |
| T06 · Bắn trúng người di chuyển & nối GT | **PASS** | Tia 0° trúng hình trụ người ORCA đang tiến gần: giảm từ `3,685 m` xuống `3,460002 m` (lý thuyết `3,459997 m`, sai số `5 µm`); `extract_gt_tick` 09.03 ghi nhận `sensor_clean_reference.lidar = available`. [t06_dynamic_person_ray_hit.json](../../../runs/task_09_04_local/evidence/t06_dynamic_person_ray_hit.json) |
| T07 · Lặp lại theo seed | **PASS** | Cùng `episode_seed` tái lập từng bit chuỗi `depth` + `lidar` measured và clean; đổi seed giữ nguyên clean reference và đổi độc lập nhiễu measured từng kênh. [t07_seed_repeatability.json](../../../runs/task_09_04_local/evidence/t07_seed_repeatability.json) |
| T08 · Hợp đồng missing / stale / latency | **PASS** | Trễ depth `40 ms`: tại `t=0` slot `depth` trả `missing` (`awaiting_initial_sample`), tại `t=50 ms` công bố mẫu `index=0` (`available=40 ms <= 50 ms`) và giữ mẫu `index=1` (`available=90 ms`) trong hàng đợi. Với `stale_after_ns=60 ms`, LiDAR tại `t=100 ms` chuyển `stale` (`sample_expired`) và phục hồi `valid` khi chụp ở `t=150 ms`. `imu`/`odometry` giữ `missing`. [t08_latency_stale_contract.json](../../../runs/task_09_04_local/evidence/t08_latency_stale_contract.json) |
| T09 · Headless throughput & hồi quy toàn repo | **PASS** | Xem bảng throughput EGL/OSMesa bên dưới. Toàn bộ `test_d435i_depth.py` (6/6) đạt. Full native pytest toàn repository: **385 passed, 4 skipped, 0 failed** trong `372,44 s` (4 skip baseline stock/04R/04S). `verify_release.py` 08F: **PASS** (900 slot, 9.474 checksum, 9 replay khớp). `ruff check .` và `git diff --check` đạt 0 lỗi. [full_native_pytest.log](../../../runs/task_09_04_local/full_native_pytest.log) · [verify_08f.log](../../../runs/task_09_04_local/verify_08f.log) |

### Đo hiệu năng Headless Local (EGL GPU vs OSMesa CPU)

Số liệu thực đo trên 20 control tick (`1,0 s` mô phỏng, `physics_dt = 2 ms`, `control_dt = 50 ms`, `depth = 20 Hz`, `lidar = 10 Hz`) lưu tại [throughput_benchmark.json](../../../runs/task_09_04_local/throughput_benchmark.json):

| Backend đồ họa | Renderer thực tế | Profile | Tốc độ (tick/s) | Thời gian (ms/tick) |
| --- | --- | --- | ---: | ---: |
| `MUJOCO_GL=egl` | `Mesa Intel(R) Iris(R) Xe Graphics (RPL-P)` | `legacy_d435i_424x240` | 18,34 | 54,53 |
| `MUJOCO_GL=egl` | `Mesa Intel(R) Iris(R) Xe Graphics (RPL-P)` | `p22_depth128x160_lidar360_orca` | 32,80 | 30,49 |
| `MUJOCO_GL=osmesa` | `llvmpipe (LLVM 20.1.2, 256 bits)` | `legacy_d435i_424x240` | 19,51 | 51,25 |
| `MUJOCO_GL=osmesa` | `llvmpipe (LLVM 20.1.2, 256 bits)` | `p22_depth128x160_lidar360_orca` | 33,41 | 29,93 |

*Ghi chú:* Không thay đổi semantics render native `424×240` hay mô hình nhiễu `disparity_v1`; tốc độ cao hơn ở `p22_depth128x160_lidar360_orca` đến từ chi phí đóng gói `SensorPayload` (20.480 pixel ở `128×160` so với 101.760 pixel ở `424×240`) trong khi raycast `mj_multiRay` 360 tia ở 10 Hz có chi phí rất nhỏ. Throughput Colab chưa đo (`NOT_EXECUTED_ON_COLAB`).

### Lệnh tái lập thực tế

```bash
native=/tmp/narrow_nav_0900/native/bin/python
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY \
  NARROW_NAV_SENSOR_TEST_EVIDENCE="$PWD/runs/task_09_04_local/evidence" \
  "$native" -m pytest -q -ra --junitxml=runs/task_09_04_local/sensor_junit.xml \
  tests/simulation/test_exteroception_09_04.py tests/simulation/test_d435i_depth.py
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY \
  NARROW_NAV_GT_TEST_EVIDENCE="$PWD/runs/task_09_03_local/evidence" \
  NARROW_NAV_SENSOR_TEST_EVIDENCE="$PWD/runs/task_09_04_local/evidence" \
  "$native" -m pytest -q -ra --junitxml=runs/task_09_04_local/full_native_junit.xml
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY "$native" -B \
  scripts/benchmarks/verify_release.py runs/task_08f/release_manifest.json --root "$PWD"
.venv/bin/ruff check .
git diff --check
```

## Giới hạn, quyết định provisional và bàn giao

- **Quyết định provisional (`PROVISIONAL_LOCAL`):**
  1. **Crop & downsample Depth (`center_crop_nearest`):** Cắt tâm `300×240` rồi lấy mẫu nearest sang `128×160` (`HFOV ≈ 70,5°`, `VFOV ≈ 56,5°`) để bảo toàn pixel vuông và tránh flying pixels; có thể đảo ngược sang chế độ khác nếu researcher muốn giữ trọn `HFOV ≈ 90°` với tỉ lệ khác.
  2. **Tham số mô phỏng LiDAR (`pbl6_p2_2_provisional_2d_lidar_sim_profile`):** `0,15–12,0 m`, `360` tia, `10 Hz`, `σ = 0,01 m` (`±2 cm @ 2σ`), dropout `1,5%`, `exclude_robot_self_geoms = true`. Khác biệt với datasheet phần cứng thật YDLIDAR X3 (tầm 8 m) / RPLIDAR A2 (tầm 12 m) và góc che khuất cột camera phía sau `180°` được ghi minh bạch; không phát hành production trước khi chốt calibration cuối.
- **Giới hạn & phần chờ task sau:**
  - Chưa đo throughput và parity hình ảnh/depth trên Colab (`NOT_EXECUTED_ON_COLAB`, thuộc cổng 09.00E / 09.11C).
  - Kênh `imu`, `odometry`, `encoder` thuộc **TASK 09.05**; đồng bộ đa cảm biến lên lưới 10 Hz và tracker người từ Depth/LiDAR thuộc **TASK 09.06**.
  - Kết quả kiểm định ở trên dùng profile P2.2 cũ. Xem mục kiểm chứng VGA và cập nhật C1M1 bên dưới cho các cấu hình sau đó.
- **Trạng thái kết thúc:** **`PASS`** (cổng Local; thông số provisional D04/D05 không dùng trực tiếp cho phát hành production trước khi qua phê duyệt researcher tại [Hồ sơ quyết định D04 & D05](../../research/RESEARCHER_DECISION_REGISTER.md#d04--depth-camera-profile)).

## Kiểm chứng profile Intel RealSense D435i VGA ngày 2026-11-29

- Kiểm MuJoCo native xác nhận camera Depth ngẩng `5°`, tâm quang học cao `0,50 m` và camera RGB dùng nội chuẩn VGA riêng cùng ngoại chuẩn RGB → Depth từ bản xuất SDK tham chiếu.
- Recorder kiểm đọc lại ảnh Depth `float32 [480,640]` (m), mask và RGB8 `[480,640,3]` trong cùng NPZ. Lịch mô phỏng `30 fps` cho các mốc đầu `0, 34, 68, 100 ms` ở bước vật lý `2 ms`, với trễ công bố `40 ms`. Mask và Depth sạch thuộc các kênh tương ứng trong schema.
- Lệnh hồi quy `env -u DISPLAY -u WAYLAND_DISPLAY PYTHONPATH=/tmp/narrow-nav-mppi-audit.pEiVKj MUJOCO_GL=egl .venv/bin/python -m pytest -q -rs tests/simulation/test_d435i_depth.py tests/simulation/test_teleop_depth.py tests/simulation/test_exteroception_09_04.py` cho **33 pass**. `PYTHONPATH` nạp binding RVO2 có sẵn cho các ca native ORCA. Kiểm `test_t02_common_prefix_parity_physics_sensors_tracker_and_controller` của 09.09 cũng đạt với binding ORCA và Shapely cục bộ.
- Lệnh `env -u DISPLAY -u WAYLAND_DISPLAY -u PYTHONPATH MUJOCO_GL=egl .venv/bin/python -m narrow_nav.simulation.mujoco.depth_camera_comparison --output /tmp/narrow-nav-d435i-5deg-comparison.html` tạo báo cáo có 16 cặp PNG `640×480` và mở ở góc `5°`.
- Kết quả dùng thiết bị tham chiếu và mô hình nhiễu Depth `d435i_disparity_v1`. Hiệu chuẩn rig vật lý và hợp nhất vào writer P1–P5 là các bước nghiệm thu riêng. [Sổ quyết định](../../research/RESEARCHER_DECISION_REGISTER.md#d04-mount--góc-và-độ-cao-camera)


---

## Cập nhật phần cứng LiDAR chính thức: SLAMTEC RPLIDAR C1 (C1M1) — giới hạn tầm 8,0 m (`D05`)

- **Cấu hình cập nhật:** [d435i_lidar_p22.yaml](../../../configs/sensors/d435i_lidar_p22.yaml), [full_p22.yaml](../../../configs/sensors/full_p22.yaml) (`full_p22_vga.yaml` tự kế thừa), [lidar_config.py](../../../src/narrow_nav/simulation/lidar_config.py) và [robot.xml](../../../sim/mujoco/models/robots/mecanum_robot/robot.xml):
  - `id: rplidar_c1m1`, `hardware_reference: slamtec_rplidar_c1m1_dtof_8m`
  - Tần số quét `10 Hz` (`period_ns = 100.000.000`), tốc độ mẫu `5.000 Hz` → **`500` tia/vòng**, độ phân giải góc **`0,72°/tia`** (`0,0125663706 rad`).
  - Vùng mù / tầm tối thiểu **`0,05 m`** (`50 mm`); **giới hạn tầm xa tối đa `8,0 m`** (phần cứng danh định `12,0 m` mục tiêu trắng 70% / `6,0 m` mục tiêu đen 10%) nhằm bảo toàn độ chính xác bản đồ và tránh trôi dạt map.
  - Độ chính xác đo khoảng cách **`±30 mm`** (`range_sigma_m = 0,015 m` tại `2σ`), độ phân giải `15 mm`, dropout `1,5%`.
  - Vỏ vật lý MJCF cập nhật đúng kích thước **`55,6 × 55,6 × 41,3 mm`**, khối lượng **`110 g`** (`0,110 kg`), mặt phẳng quét `base_scan_origin` giữ nguyên cao `0,20 m` và nằm kín bên trong footprint vật lý Mecanum.

### Hồi quy khi đồng bộ hình học và profile ngày 2026-12-04

Trên MuJoCo 4.0.0 với EGL, **35 test đạt**, gồm recorder Depth–RGB VGA, lịch thu và trễ, teleop Depth, góc quét và vùng mù C1M1, tích hợp năm cảm biến và hiệu chuẩn. Lệnh chạy từ gốc repository với binding ORCA đã build trong workspace.

```bash
env -u DISPLAY -u WAYLAND_DISPLAY PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl \
  PYTHONPATH=experiments/social_navigation/vendor/Python-RVO2/build/lib.linux-x86_64-cpython-312:experiments/social_navigation/vendor/Python-RVO2 \
  .venv/bin/python -m pytest -q -rs -p no:cacheprovider \
  tests/simulation/test_d435i_depth.py tests/simulation/test_teleop_depth.py \
  tests/simulation/test_exteroception_09_04.py \
  tests/simulation/test_proprioception_09_05.py::test_t09_passive_control_regression_and_full_p22_stack \
  tests/simulation/test_sync_tracking_09_06.py::test_t04_calibration_transforms_projection_and_pointgoal_roundtrip
```

### Kiểm chứng D04-CLEAN ngày 2026-12-04

Recorder `full_p22_vga` xuất bốn cặp RGB8–Depth VGA trong một episode fixture `100 ms`. Mọi pixel Depth hợp lệ khớp từng giá trị với tham chiếu renderer. Mẫu giữ mask dải đo và trễ `40 ms`. Metadata ghi `d435i_clean_v1` với seed/RNG camera là `null`. LiDAR tiếp tục dùng cấu hình nhiễu riêng.

```bash
env -u DISPLAY -u WAYLAND_DISPLAY PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl \
  PYTHONPATH=experiments/social_navigation/vendor/Python-RVO2/build/lib.linux-x86_64-cpython-312:experiments/social_navigation/vendor/Python-RVO2 \
  .venv/bin/python -m pytest -q -rs -p no:cacheprovider \
  tests/simulation/test_d435i_depth.py tests/simulation/test_teleop_depth.py \
  tests/simulation/test_exteroception_09_04.py tests/simulation/test_proprioception_09_05.py \
  tests/simulation/test_sync_tracking_09_06.py
```

Kết quả `49 passed, 1 failed` trên MuJoCo 4.0.0 với EGL. T06 của 09.06 có precision `26,3%` với ngưỡng `85%`. Ca đối chứng dùng mã và cấu hình tại `1f502637` cho cùng precision. Các suite MPPI 09.07–09.09 dừng lúc import vì môi trường thiếu Shapely.

## Kiểm định lưu RGB–Depth gốc ngày 2026-12-04

**61 test pass** và smoke recorder MuJoCo/EGL pass. Smoke ghi bốn cặp RGB–Depth native, đọc đúng RGB8 và Depth uint16 mm, xác nhận mốc capture 100 ms và công bố 140 ms của mẫu cuối, dựng tensor 160×128 từ archive và tạo báo cáo SVG. Suite kiểm RGB round-trip, giới hạn lượng tử Depth, đọc Depth v1, mask, hình học camera, đồng bộ, tracking, MPPI và tái lập common prefix. Test tiền xử lý đối chiếu đầu vào archive với Z16 theo đường suy luận. Việc chạy trên D435i vật lý và tích hợp trainer World Model thuộc các lần triển khai tương ứng. [Hợp đồng và API](../../MUJOCO_D435I_DEPTH.md)

```bash
env -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl .venv/bin/python \
  -m narrow_nav.simulation.record_depth --report --output-root "$(mktemp -d)" \
  robots=mecanum_robot sensors=d435i_vga worlds=corridor_090 scenarios=corridor_090 \
  simulation.human_visuals=proxy experiments.duration_ns=100000000

env -u DISPLAY -u WAYLAND_DISPLAY PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl \
  PYTHONPATH=experiments/social_navigation/vendor/Python-RVO2/build/lib.linux-x86_64-cpython-312:experiments/social_navigation/vendor/Python-RVO2 \
  .venv/bin/python -m pytest -q -rs -p no:cacheprovider \
  tests/dataset/test_rgbd_preprocessing.py tests/simulation/test_d435i_depth.py \
  tests/simulation/test_exteroception_09_04.py tests/simulation/test_proprioception_09_05.py \
  tests/simulation/test_teleop_depth.py tests/simulation/test_sync_tracking_09_06.py \
  tests/unit/test_module_dependencies.py \
  tests/simulation/test_mppi_baseline_09_07.py::test_t01_empty_route_navigation \
  tests/simulation/test_action_branching_09_09.py::test_t02_common_prefix_parity_physics_sensors_tracker_and_controller

.venv/bin/ruff check .
git diff --check
```

### Đầu vào training 256×256

Researcher chốt đầu vào ảnh mô hình `256×256` và tự chọn phép biến đổi khi training. YAML ghi kích thước đích với `geometry: null`. Lượt kiểm định ở trên dùng tensor 160×128 của cấu hình thử tại thời điểm đó. Sau khi cập nhật, 28 test liên quan đạt. Lệnh recorder MuJoCo/EGL vẫn ghi đủ 4 cặp nguồn RGB uint8 và Depth uint16 mm ở lưới `640×480`. [Hợp đồng training](../../tasks/dataset/TASK_09_12.md)

```bash
env -u DISPLAY -u WAYLAND_DISPLAY PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl \
  PYTHONPATH=experiments/social_navigation/vendor/Python-RVO2/build/lib.linux-x86_64-cpython-312:experiments/social_navigation/vendor/Python-RVO2 \
  .venv/bin/python -m pytest -q -rs -p no:cacheprovider \
  tests/dataset/test_rgbd_preprocessing.py tests/simulation/test_d435i_depth.py \
  tests/simulation/test_exteroception_09_04.py tests/unit/test_module_dependencies.py
```

## Kiểm chứng archive native đa cảm biến

**50 test đạt trên MuJoCo/EGL**. Kiểm hồi quy common prefix 09.09 cũng đạt trong lượt chạy tích hợp có 51 test. Fixture archive mở lại từng stream, kiểm RGB/Depth/LiDAR cho kết quả visibility độc lập tại mốc chụp, kiểm mẫu IMU công bố sau terminal vẫn được lưu, và dựng D6/D16 downstream sau khi căn nhân quả. Policy view từ chối visibility GT.

Smoke native 1 giây dùng người hoạt động và twist cố định. Archive ghi 31 cặp RGB–Depth, 11 mẫu LiDAR, 101 mẫu cho mỗi stream IMU, encoder và odometry, 20 khoảng lệnh và 21 snapshot GT control. Đây là kiểm định recorder native. Giao thức thu production bằng runner MPPI và ablation mô hình thuộc các phần triển khai tương ứng. [Schema archive](../../schemas/EPISODE_SCHEMA.md#archive-raw-đa-cảm-biến) · [Điểm nối training](../../tasks/dataset/TASK_09_12.md#điểm-nối-từ-archive-đến-training)

```bash
env -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl .venv/bin/python \
  -m narrow_nav.simulation.record_depth --active-humans --vx 0.20 \
  --output-root "$(mktemp -d)" \
  robots=mecanum_robot sensors=full_p22_vga worlds=corridor_090 scenarios=corridor_090 \
  'simulation.observation_sensors=[depth,lidar,imu,wheel_encoder,odometry]' \
  experiments.duration_ns=1000000000

env -u DISPLAY -u WAYLAND_DISPLAY PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl \
  PYTHONPATH=experiments/social_navigation/vendor/Python-RVO2/build/lib.linux-x86_64-cpython-312:experiments/social_navigation/vendor/Python-RVO2 \
  .venv/bin/python -m pytest -q -rs -p no:cacheprovider \
  tests/dataset/test_rgbd_preprocessing.py tests/simulation/test_d435i_depth.py \
  tests/simulation/test_exteroception_09_04.py tests/simulation/test_proprioception_09_05.py \
  tests/simulation/test_sync_tracking_09_06.py tests/unit/test_module_dependencies.py
```
