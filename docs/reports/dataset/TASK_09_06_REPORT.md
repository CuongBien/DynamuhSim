# TASK 09.06 · Đồng bộ cảm biến nhân quả, hiệu chuẩn, Visibility và Tracking (P2.1 / P2.2 / P3)

> **Profile thu hiện hành (2026-11-29).** Intel RealSense D435i VGA thu Depth và RGB ở `640×480`, chung lịch mặc định `30 fps` và trễ công bố `40 ms`. Tâm quang học Depth cao `0,50 m` và trục nhìn hướng lên `5°`. Hai camera dùng nội chuẩn riêng và ngoại chuẩn theo D435i tham chiếu. Các kết quả bên dưới giữ cấu hình của lượt kiểm thử đã ghi. [Quyết định D04](../../research/RESEARCHER_DECISION_REGISTER.md#d04-vga--độ-phân-giải-và-nhịp-thu-depthrgb) · [Profile và lệnh thu](../../MUJOCO_D435I_DEPTH.md#thu-ảnh-nguồn-640480)

> **Ngoại chuẩn hiện hành.** Tâm Depth nằm tại `(0, 0, 0,50) m`, ngẩng `5°`. LiDAR C1M1 quét tại `(+0,070, 0, 0,200) m`, `500` tia, `10 Hz`, `0,05–8,0 m`. Các số đo và pose khác bên dưới thuộc fixture nghiệm thu ban đầu. [Hiệu chuẩn hiện hành](../../../configs/perception/sync_tracking_v1.yaml) · [Runtime](../../architecture/05_MUJOCO_RUNTIME.md)

> **Cập nhật cảm biến clean ngày 2026-12-04.** Các fixture tracker ban đầu dùng profile của lượt nghiệm thu. Hồi quy với cảm biến clean sau bản sửa tách cụm LiDAR đạt 8/8 ca và 0 track ảo ở góc khuất. [Quyết định mô phỏng clean](../../research/RESEARCHER_DECISION_REGISTER.md#cảm-biến-clean-và-dead-reckoning)

## Kết luận

**`PASS` cho cổng Local của TASK 09.06 (cổng Colab vẫn `NOT_EXECUTED_ON_COLAB`; cấu hình đồng bộ/tracking tùy chọn `sync_tracking_v1.yaml` và quy ước gộp visibility giữ trạng thái `PROVISIONAL_LOCAL` chờ phê duyệt researcher).** Đã hoàn thiện toàn bộ 4 gói công việc của TASK 09.06 theo đúng ranh giới kiến trúc (`src/narrow_nav/perception/` độc lập MuJoCo và không đọc GT; `src/narrow_nav/dataset/` chỉ dành cho GT/QA ngoại tuyến):

1. **Đồng bộ đa tần số nhân quả & bảo toàn nhịp gốc (`src/narrow_nav/perception/synchronizer.py`, `src/narrow_nav/simulation/lifecycle.py`):**
   - `CausalSensorSynchronizer` quản lý hàng đợi `(capture_time_ns, available_time_ns)` cho toàn bộ cảm biến (`depth`, `lidar`, `imu`, `wheel_encoder`, `odometry`), chọn mẫu hợp lệ mới nhất thỏa `available_time_ns <= query_time_ns`, hỗ trợ đầy đủ trạng thái `valid` / `missing` / `invalid` / `stale` theo `max_age_ns`, reset sạch hàng đợi giữa các episode, và **cấm tuyệt đối** dùng mẫu tương lai để nội suy hay điền khuyết.
   - Bảo toàn toàn bộ chuỗi gốc theo nhịp native (`physics 500 Hz`, `robot_control 20 Hz`, `depth 20 Hz + trễ 40 ms`, `lidar 10 Hz`, `imu/wheel_encoder/odometry 100 Hz`), đồng thời căn nhân quả xuống lưới dataset `10 Hz` (`Δt = 100 ms`, `21` mốc quan sát trong `2,0 s`) qua `align_to_grid()`.
   - Bổ sung `aggregate_action_interval()` tương thích giữa hai tick điều khiển `50 ms` và một khoảng lưới `100 ms` (cho 09.12): tính trung bình trọng số thời gian, lưu đủ danh sách subtick và gắn cờ tường minh `has_intrainterval_change` / `single_subtick_representation_safe=False` khi hai lệnh `50 ms` khác nhau — ngăn tuyệt đối việc lấy một lệnh `50 ms` đại diện sai cho cả khoảng `100 ms`.
   - Bổ sung xử lý `latest.status == "invalid"` trên `SimulationLifecycle._make_observation()` để công bố `SensorSlot(..., "invalid", reason=...)` nhất quán.
2. **Hiệu chuẩn extrinsics/intrinsics/time offsets & GT Visibility đa cảm biến (`src/narrow_nav/perception/calibration.py`, `src/narrow_nav/dataset/visibility_qa.py`):**
   - `SensorCalibrationBundle` và `ExtrinsicSE3` chuẩn hóa chính xác phép biến đổi 3D `robot_base` (`base_footprint`, `z = 0`) ↔ `depth_optical` (`[-0,027; 0; 0,500] m`), `base_scan` (`[+0,065; 0; 0,200] m`), `imu_link` (`[0; 0; 0,100] m`), cùng intrinsics hậu-crop (`128×160`: `fx'=fy'=113,1278 px`, `HFOV=70,53°`, `VFOV=59,00°`) và offset thời gian (`latency_ns`). Khớp hình học MJCF biên dịch của MuJoCo tới `< 1e-9 m` và khớp ảnh depth render thực của tường phẳng MuJoCo tới **`0,33 mm`**.
   - `compute_calibrated_gt_visibility()` (tích hợp trực tiếp vào `extract_gt_tick()` khi truyền `sensor_calibration`) hoàn tất `P2.1.08` (`visibility_status = "calibrated_multi_sensor_visibility"`): tính riêng `depth_visibility_mask`, `lidar_visibility_mask` và `human_visibility_mask` (`depth_or_lidar`) theo FOV hiệu dụng, tầm đo, đường nhìn khuất tường/khuất người và kiểm chéo kênh sạch (`CleanDepthFrame`, `CleanLidarScan`). Độc lập hoàn toàn với `human_valid_mask`.
3. **Tracker người thuần cảm biến tùy chọn — KHÔNG ngụy trang GT (`src/narrow_nav/perception/tracker.py`, `src/narrow_nav/dataset/visibility_qa.py`):**
   - `SensorHumanTracker` (`mode="sensor_lidar_depth_kf_v1"`) hoạt động **100% từ cảm biến onboard** (`obs_lidar`, `obs_depth`, `obs_odometry` + `SensorCalibrationBundle`): phân cụm 360° có nối qua 1 tia dropout, tách tường thẳng chủ đạo + lọc cạnh hốc tường phẳng theo độ cong, bù bán kính mặt trước trụ người, xác nhận/tinh chỉnh bằng vùng thân người trên ảnh Depth, và lọc Kalman vận tốc hằng 2D trong frame `odom` rồi xuất `[Nmax, 6]` `(x, y, vx, vy, track_id, visibility_flag)` kèm `covariances [Nmax, 4, 4]` và `ages [Nmax]`.
   - Profile tắt tracking xuất `disabled_human_tracks_output()` tường minh (`status="disabled_in_profile"`, `reason="human_tracking_disabled_in_profile"`, `valid_mask` toàn `False`). Không sử dụng GT-derived proxy để ngụy trang thành tracker thật.
   - Bộ đánh giá ngoại tuyến `evaluate_tracker_against_gt()` (`channel="ground_truth_qa_only"`, `inference_input=False`) đo sai số vị trí, recall, precision, số lần đổi ID (`id_switches`) và xác minh hành vi coasting/mất dấu khi khuất tường.
4. **Ngữ cảnh điều hướng quan sát được & Ranh giới Policy Reader/View (`src/narrow_nav/perception/policy_view.py`):**
   - `world_goal_to_odom_goal()` chuyển tọa độ mục tiêu nhiệm vụ sang frame `odom` **duy nhất một lần lúc reset**; mọi bước sau tính `pointgoal_gps_compass [rho, phi]` (trong `robot_base`) và `heading_rad` (trong `odom`, `[-π, π)`) thuần từ `obs_odometry` qua `compute_pointgoal_and_heading()` — hoàn toàn không đọc `GroundTruthState`.
   - `PolicyObservationReader` và `PolicyObservationView` khóa chặt ranh giới đầu vào cho MPPI (09.07) / WM inference qua `assert_policy_view_clean()`: chặn mọi khóa GT/clean/visibility/H1–H3, đối tượng `GroundTruthState`/`Clean*`, hành động tương lai và mẫu cảm biến có `available_time_ns > query_time_ns`.
5. **Kiểm chứng & Hồi quy:** Đạt **8/8 test T01–T08** của TASK 09.06 (`5,27 s`), hồi quy toàn repository trên native runtime đạt **415 passed, 4 skipped, 0 failed** (`486,34 s`), `ruff check .` đạt `0` lỗi, `git diff --check` đạt `0` lỗi và `verify_release.py` 08F `PASS`. [Đặc tả TASK 09.06](../../tasks/dataset/TASK_09_06.md) · [Hợp đồng chung](../../tasks/dataset/COMMON_CONTRACT.md) · [Ma trận P1–P5](../../schemas/EPISODE_IMPLEMENTATION_MATRIX.md) · [Hồ sơ quyết định researcher](../../research/RESEARCHER_DECISION_REGISTER.md)

---

## Kiểm tra đầu vào (Entry Gate) và nguồn gốc (Provenance)

| Hạng mục | Kết quả xác minh |
| --- | --- |
| Entry Gate | Kế thừa TASK 09.00 (`PASS`), TASK 09.00E (`PASS_LOCAL` trên MuJoCo 4.0.0; Colab `NOT_EXECUTED_ON_COLAB`), TASK 09.03 (`READY_WITH_LIMITATIONS`, cổng Local `PASS`), TASK 09.04 (`PASS` cổng Local) và TASK 09.05 (`PASS` cổng Local). |
| Repository & Git | Nhánh `mujoco`, HEAD `bf721d926b5ea53b347d0582bb129f7a2118037b`, working tree `git_dirty=true` (bảo toàn toàn bộ thay đổi hiện có, artifact 08F và DOCX chuẩn). |
| Nguồn chuẩn | `docs/research/PBL6_DATASET_SPECIFICATION.docx` (SHA-256 `d998beb2dab042ba4acaa20962d550f82cb525d8f3c23ec602375caa31c44d64`), P2.1 STT 8 (`human_visibility_mask`), P2.2 STT 1–5 (`obs_depth`, `obs_lidar`, `obs_odometry`, `obs_human_tracks`, `pointgoal_gps_compass`, `heading`), P3 Bảng 6.2 (`10 Hz` grid, `21` observation / `20` past intervals / `30` future intervals). |
| Môi trường Local native | `/tmp/narrow_nav_0900/native/bin/python`: CPython 3.12.3, Linux x86_64, MuJoCo 4.0.0, JuPedSim `1.4.2+task04u`, Python-RVO2, Shapely `2.1.2`, pytest `9.2.0`, `MUJOCO_GL=egl`. |
| Fingerprint cấu hình | `configs/perception/sync_tracking_v1.yaml` SHA-256 `651581382f032e027e65aaaa92ffdf24da92b9cbd96066988865421130adaeaf`; `configs/sensors/full_p22.yaml` SHA-256 `57cd5f37704d897c9fa89f1226627e9f247c04739725dd9f36a0f3c8282bd622`. |

---

## Thiết kế kỹ thuật và thay đổi tệp/symbol

| Tệp | Thay đổi chính |
| --- | --- |
| [configs/perception/sync_tracking_v1.yaml](../../../configs/perception/sync_tracking_v1.yaml) | Profile provisional có phiên bản (`schema_version: 1`) khai báo nhịp native, lưới `10 Hz`, `max_age_ns`, extrinsics `robot_base` ↔ `depth_optical`/`base_scan`/`imu_link`, quy tắc GT visibility đa cảm biến, tham số `SensorHumanTracker` và chính sách `PolicyObservationView`. |
| [src/narrow_nav/perception/calibration.py](../../../src/narrow_nav/perception/calibration.py) | `ExtrinsicSE3`, `SensorCalibrationBundle`, `build_mecanum_calibration`, phép chiếu hai chiều `depth_pixel_to_robot_base` ↔ `robot_base_to_depth_pixel`, `lidar_scan_to_robot_base_xy`, `robot_base_to_odom_xy` ↔ `odom_to_robot_base_xy`, `world_goal_to_odom_goal` và `compute_pointgoal_and_heading` thuần `obs_odometry`. |
| [src/narrow_nav/perception/synchronizer.py](../../../src/narrow_nav/perception/synchronizer.py) | `SensorSyncSpec`, `SynchronizedFrame`, `CausalSensorSynchronizer` (hàng đợi nhân quả `available_time_ns <= t_query`, `missing`/`invalid`/`stale`, `align_to_grid(10 Hz)`, `reset()`), cùng `ActionSubtick`, `ActionIntervalAggregation` và `aggregate_action_interval()` tương thích `50 ms → 100 ms`. |
| [src/narrow_nav/perception/tracker.py](../../../src/narrow_nav/perception/tracker.py) | `TrackerConfig`, `HumanTracksOutput`, `disabled_human_tracks_output` và `SensorHumanTracker` (`sensor_lidar_depth_kf_v1`: phân cụm 360°, lọc tường thẳng + cạnh hốc tường phẳng, bù bán kính mặt trước, xác nhận Depth, lọc Kalman 2D trong `odom`, xuất `[Nmax, 6]` + covariance + age, hoàn toàn không dùng GT). |
| [src/narrow_nav/perception/policy_view.py](../../../src/narrow_nav/perception/policy_view.py) | `FORBIDDEN_POLICY_VIEW_KEYS`, `assert_policy_view_clean`, `PolicyObservationView` và `PolicyObservationReader` khóa chặt ranh giới dữ liệu cho policy (cấm GT, đối tượng `Clean*`, người khuất/ngoài FOV, và timestamp tương lai). |
| [src/narrow_nav/perception/\_\_init\_\_.py](../../../src/narrow_nav/perception/__init__.py) | Công bố API gói `narrow_nav.perception` (không import `mujoco`). |
| [src/narrow_nav/dataset/visibility_qa.py](../../../src/narrow_nav/dataset/visibility_qa.py) | `compute_calibrated_gt_visibility()` (GT visibility theo từng nguồn `depth` + `lidar` + kết hợp, tách biệt `human_valid_mask`) và `evaluate_tracker_against_gt()` (QA ngoại tuyến đo RMSE vị trí/vận tốc, recall, precision, `id_switches` và occlusion loss). |
| [src/narrow_nav/dataset/ground_truth.py](../../../src/narrow_nav/dataset/ground_truth.py) | Nối tham số tùy chọn `sensor_calibration` vào `extract_gt_tick()` để xuất `visibility_status="calibrated_multi_sensor_visibility"` trong khi bảo toàn tương thích ngược 100% cho mọi caller cũ. |
| [src/narrow_nav/simulation/lifecycle.py](../../../src/narrow_nav/simulation/lifecycle.py) | Xử lý mẫu `status="invalid"` trong `SimulationLifecycle._make_observation()` để công bố `SensorSlot(..., "invalid", reason=...)` nhất quán với `CausalSensorSynchronizer`. |
| [tests/simulation/test_sync_tracking_09_06.py](../../../tests/simulation/test_sync_tracking_09_06.py) | Bộ 8 bài kiểm thử `T01–T08` phủ trọn yêu cầu của TASK 09.06 (kết hợp unit/fixture và MuJoCo native) kèm xuất bằng chứng JSON vào `runs/task_09_06_local/evidence/`. |

---

## Kết quả kiểm thử T01–T08 và hồi quy toàn repository

| Test | Trạng thái | Bằng chứng đo thực tế |
| --- | --- | --- |
| **T01** · Delayed frame 100 ms không sẵn sàng trước tương lai | **PASS** | Với frame `depth` chụp lúc `0 ms`, trễ `100 ms` (`available = 100 ms`): cả `CausalSensorSynchronizer` (tại `0 ms`, `50 ms`, `99,999 ms`) và `SimulationLifecycle` MuJoCo native (tại `0 ms` và `50 ms`) đều trả `status="missing"`, chỉ phát `sample_index=0` từ đúng `t = 100 ms` (`capture_time_ns=0`, `available_time_ns=100_000_000`); truyền mẫu tương lai vào `SynchronizedFrame` bị chặn bởi `ContractError`. [t01_delayed_frame_100ms.json](../../../runs/task_09_06_local/evidence/t01_delayed_frame_100ms.json) |
| **T02** · Multi-rate native, drop, jitter & action aggregation `10 Hz` | **PASS** | Bảo toàn nguyên vẹn mẫu native (`depth: 10`, `lidar: 5`, `imu/wheel_encoder/odometry: 51`) và căn xuống `6` mốc `10 Hz` (`0..500 ms`): khi LiDAR #2 bị drop ở `200 ms` giữ nhân quả #1; khi LiDAR #3 jitter `+5 ms` (`available = 305 ms`) tại `t = 300 ms` tuyệt đối không nhìn trước sang #3; khi IMU #40 lỗi tại `400 ms` phát `status="invalid", reason="imu_crc_error"`. `aggregate_action_interval()` xác nhận hai subtick giống nhau → `safe=True`, hai subtick khác nhau (`(0,5;0;0)` và `(0,1;0,2;-0,4)`) → `safe=False`, `has_intrainterval_change=True`, `mean=(0,3;0,1;-0,2)` và từ chối subtick tương lai. [t02_multirate_drop_jitter_10hz.json](../../../runs/task_09_06_local/evidence/t02_multirate_drop_jitter_10hz.json) |
| **T03** · Stale expiration & reset sạch hàng đợi | **PASS** | Mẫu chụp tại `t=0` với `max_age_ns=150 ms` chuyển chính xác từ `valid` (`150 ms`) sang `stale` (`sample_expired`, `sample=None`) tại `150,000001 ms`. Sau `sync.reset()`, hàng đợi về `0`; trên MuJoCo native với độ trễ `100 ms`, episode 1 để lại mẫu chờ ở `t=50 ms`, sau `engine.reset()` sang episode 2 cả `t=0` và `t=50 ms` đều sạch (`missing`), không rò mẫu từ episode trước. [t03_stale_and_queue_reset.json](../../../runs/task_09_06_local/evidence/t03_stale_and_queue_reset.json) |
| **T04** · Hiệu chuẩn extrinsics, chiếu 3D↔2D & pointgoal/heading | **PASS** | Sai lệch extrinsics so với `MjData` MuJoCo biên dịch: `base_scan = 5,55e-17 m`, `imu_link = 0,0 m`, `depth_camera = 3,09e-16 m`. Sai số khứ hồi toán học `robot_base ↔ depth_optical ↔ (u,v,z)`: `1,67e-16 m`; `odom ↔ robot_base`: `4,44e-16 m`. Đối chiếu ảnh Depth `128×160` render thực từ MuJoCo: sai số chiếu tường phẳng hành lang là **`0,000329 m` (`0,33 mm`)**, sai số mặt trước trụ người ở `5,83 m` là `0,0576 m`. `compute_pointgoal_and_heading()` tại reset cho chính xác `rho=6,000 m, phi=0,0 rad, heading=0,0 rad`. [t04_calibration_projection_roundtrip.json](../../../runs/task_09_06_local/evidence/t04_calibration_projection_roundtrip.json) |
| **T05** · GT visibility hiệu chuẩn đa nguồn độc lập `human_valid_mask` | **PASS** | (1) Góc khuất `blind_corner`: `human_valid_mask[0]=True` nhưng `depth_visible=False`, `lidar_visible=False` (`occluded_by_wall`), `combined_visible=False`; (2) Hành lang đối mặt: cả hai `True` (`visible_depth_and_lidar`); (3) Robot quay lưng (`yaw=-π`): `depth_visible=False` (`outside_fov`), `lidar_visible=True`, `combined_visible=True` (`visible_lidar_only`); (4) Hai người che nhau thẳng hàng: người sau `visible=False` (`occluded_by_human`) trong khi `valid_mask=True`. [t05_visibility_occlusion_independence.json](../../../runs/task_09_06_local/evidence/t05_visibility_occlusion_independence.json) |
| **T06** · Sensor-only tracker (vị trí, recall, ID switch, che khuất & tắt profile) | **PASS** | (1) Hành lang đối đầu `head_on` + ORCA + nhiễu `full_p22` (`21` khung `10 Hz`): **`position_rmse_m = 0,0515 m` (`5,15 cm`)**, `mean = 0,0466 m`, `max = 0,0757 m`, `velocity_rmse = 0,130 m/s`, `recall_visible = 95,24%` (`20/21`, chỉ 1 khung khởi tạo chờ `min_confirm_hits=2`), `precision = 100%`, **`id_switches = 0`**; (2) Góc khuất `blind_corner`: **`total_active_tracks = 0`**, `occluded_false_visible_tracks = 0` (không sinh track ảo từ hốc tường hay người khuất); (3) Chu trình che khuất: cờ `visibility_flag` chuyển sang `[False, False, False, False, False]` trong 5 nhịp coasting rồi hủy track (`tracks_lost_increment = 1`, `final_active = 0`); (4) Profile tắt tracking công bố tường minh `status="disabled_in_profile"`. [t06_sensor_only_tracker_qa.json](../../../runs/task_09_06_local/evidence/t06_sensor_only_tracker_qa.json) |
| **T07** · Chống rò rỉ tương lai & GT qua PolicyObservationReader/View | **PASS** | Trên `blind_corner`: `PolicyObservationView` đạt `assert_policy_view_clean` & `assert_policy_input_excludes_gt`, `active_tracks=0` (người khuất không rò sang policy). Tiêm bất kỳ khóa cấm nào (`gt_robot_pose_world`, `gt_human_state`, `human_valid_mask`, `human_visibility_mask`, `reaction_class_gt`, `clean_depth`, `privileged_gt_proxy`), đối tượng `GroundTruthState`/`CleanDepthFrame`, mẫu cảm biến tương lai hoặc action tương lai đều bị chặn lập tức bằng `ContractError`. [t07_policy_boundary_anti_leakage.json](../../../runs/task_09_06_local/evidence/t07_policy_boundary_anti_leakage.json) |
| **T08** · Vòng kín 5 cảm biến `full_p22` trên MuJoCo native | **PASS** | Chạy `40` tick điều khiển `20 Hz` (`2,0 s`) với bộ điều khiển phản xạ chỉ đọc `PolicyObservationView` (không đọc GT) và người ORCA di chuyển chủ động: giữ nguyên nhịp gốc (`depth: 40`, `lidar: 21`, `imu/wheel_encoder/odometry: 201`), căn lưới `10 Hz` đúng `21` observation và `20` action interval (`coverage = 1,0`, `2` subtick/khoảng), tracker ngoại tuyến đạt **`position_rmse_m = 0,0424 m` (`4,24 cm`)**, `recall_visible = 100%` (`20/20`), `precision = 100%`, **`id_switches = 0`**. [t08_closed_loop_native.json](../../../runs/task_09_06_local/evidence/t08_closed_loop_native.json) |
| **Hồi quy toàn repo & 08F** | **PASS** | Toàn repository native: **`415 passed, 4 skipped, 0 failed`** (`486,34 s`, 4 test skip là test phụ thuộc nền tảng/Colab vốn có từ trước). `.venv/bin/ruff check .`: `All checks passed!` (`0` lỗi). `git diff --check`: `0` lỗi. `verify_release.py` 08F: **`PASS`** (`900` unique slots, `9.474` checksums, `9` matched replays). |

### Lệnh tái lập thực tế

```bash
native=/tmp/narrow_nav_0900/native/bin/python
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
  "$native" -m pytest -v tests/simulation/test_sync_tracking_09_06.py
.venv/bin/ruff check .
git diff --check
"$native" scripts/benchmarks/verify_release.py --root . runs/task_08f/release_manifest.json
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
  "$native" -m pytest -q
```

---

## Giới hạn, quyết định provisional và bàn giao

- **Quyết định provisional (`PROVISIONAL_LOCAL`, đã ghi riêng trong [RESEARCHER_DECISION_REGISTER.md](../../research/RESEARCHER_DECISION_REGISTER.md)):**
  1. **Bật/tắt các kênh tùy chọn (`D06/D08`):** `configs/perception/sync_tracking_v1.yaml` tạm bật `obs_human_tracks` (`sensor_lidar_depth_kf_v1`, `n_max=6`, frame `robot_base`), bật `pointgoal_gps_compass` và `heading`, tắt `static_map`. Profile không dùng tracking đã hỗ trợ công bố tường minh `disabled_in_profile`. Researcher sẽ chốt bộ kênh chính thức cho cửa sổ WM ở **TASK 09.12 / 09.13**.
  2. **Quy ước hợp nhất `human_visibility_mask` (`depth_or_lidar`):** Hiện lưu đồng thời cả 3 mặt nạ (`depth_visibility_mask`, `lidar_visibility_mask`, `human_visibility_mask = depth | lidar`) và lý do từng nguồn để **TASK 09.11 / 09.12** có thể lưu đầy đủ hoặc chọn mặt nạ mục tiêu theo quyết định researcher.
  3. **Ngưỡng hình học detector LiDAR + Depth & bộ lọc Kalman:** Phù hợp chặt với cả trụ người cố định `r = 0,25 m` và hành lang hẹp/góc khuất hiện tại (`RMSE 4,2–5,1 cm`, nằm ngay trong mục tiêu `5–15 cm` của P2.2). Nếu researcher chọn phương án collider khớp nối Quaternius (`articulated`, quyết định `D13`), nên hiệu chuẩn lại tham số `lidar_radial_offset_max_m` và ngưỡng cụm chân trong **TASK 09.07 / 09.13**.
- **Giới hạn & phần chờ task sau:**
  - Cổng Colab vẫn `NOT_EXECUTED_ON_COLAB` (theo dõi tại `D19`).
  - Bộ điều khiển MPPI baseline (tiêu thụ `PolicyObservationView`, không dùng WM, không đọc GT) và trace MPPI P2.3 thuộc **TASK 09.07 – 09.08**.
  - Đóng gói cửa sổ dữ liệu `[21, ...]`, `[20, 3]`, `[30, ...]` và lưu shard bền vững thuộc **TASK 09.11 – 09.12**.
- **Trạng thái kết thúc:** **`PASS`** (cổng Local; sẵn sàng bàn giao `PolicyObservationView`, `CausalSensorSynchronizer`, `SensorCalibrationBundle` và `SensorHumanTracker` cho **TASK 09.07**).

## Kiểm chứng tracker với cảm biến clean ngày 2026-12-04

Ca góc khuất có năm tia liên tiếp ở hai mặt tường. Một tia nằm trên mặt thứ nhất và bốn tia nằm trên mặt còn lại. Bộ tách cũ bỏ qua cụm dưới tám điểm, nên hình dạng gộp qua góc bị phân loại thành người. Bộ tách hiện dùng các tia kề nhau để phát hiện góc gấp trong cụm từ năm đến bảy điểm. Bộ lọc đường thẳng loại các đoạn tường sau khi tách, sử dụng duy nhất số đo LiDAR. Kiểm thử T06 xác nhận 0 phát hiện thô và 0 track trong cả sáu mốc góc khuất. Trong ca đối đầu, precision là 100%, recall là 95,2% và không có ID switch.

```bash
env -u DISPLAY -u WAYLAND_DISPLAY PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl \
  PYTHONPATH=experiments/social_navigation/vendor/Python-RVO2/build/lib.linux-x86_64-cpython-312:experiments/social_navigation/vendor/Python-RVO2 \
  .venv/bin/python -m pytest -q -rs -p no:cacheprovider \
  tests/simulation/test_d435i_depth.py tests/simulation/test_teleop_depth.py \
  tests/simulation/test_exteroception_09_04.py tests/simulation/test_proprioception_09_05.py \
  tests/simulation/test_sync_tracking_09_06.py tests/simulation/test_engine_lifecycle.py \
  tests/unit/test_module_dependencies.py
```

Kết quả: 58 ca đạt trên MuJoCo 4.0.0 với EGL.
