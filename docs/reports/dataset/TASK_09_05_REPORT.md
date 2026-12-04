# TASK 09.05 · Mô phỏng IMU, Wheel Encoders và Odometry (P2.2)

> **Cập nhật cảm biến clean ngày 2026-12-04.** IMU và encoder hiện cấp số đo native clean, odometry là dead-reckoning. Thống kê bias, jitter và trượt tổng hợp 2–5% dưới đây thuộc fixture lịch sử. Trượt thật do tiếp xúc bánh–sàn vẫn xuất hiện khi MuJoCo tính động lực học. [Quyết định mô phỏng clean](../../research/RESEARCHER_DECISION_REGISTER.md#cảm-biến-clean-và-dead-reckoning)

## Kết luận

**`PASS` cho cổng Local của TASK 09.05 (cổng Colab vẫn `NOT_EXECUTED_ON_COLAB`; bộ tham số nhiễu/trượt và chiều đặc trưng `D=6`/`D=16` giữ trạng thái `PROVISIONAL_LOCAL` chờ ablation 09.12/09.13 và phê duyệt researcher).** Đã hoàn thiện toàn bộ tầng proprioception P2.2 (`obs_imu`, `obs_wheel_encoder`, `obs_odometry`) hoàn toàn độc lập với Ground Truth pose:
1. **IMU 6 trục native (`imu` / `imu_link`):** Đọc gia tốc động học (`mj_objectAcceleration`) và vận tốc góc (`mj_objectVelocity`) tại site `robot/imu_link_origin`, chuyển đổi sang specific force `a_local - R^T g_world` (quy ước `specific_force_plus_z_up` cho `[0, 0, +9,81] m/s²` khi đứng yên), đi kèm mô hình nhiễu `ImuNoiseModel` (`PCG64`: bias khởi tạo + random walk + white noise) và `CleanImuSample` tách riêng cho QA.
2. **Wheel Encoders vật lý 4 bánh (`wheel_encoder` / `robot_base`):** Đọc trực tiếp vận tốc góc khớp hinge vật lý `data.qvel` theo đúng thứ tự bánh `("front_left", "front_right", "rear_left", "rear_right")` (tuyệt đối KHÔNG dùng `data.ctrl`), áp mô hình trượt Mecanum `2–5%` (`WheelEncoderNoiseModel`: hệ số trượt hệ thống theo bánh `1 + U[0,02; 0,05]` + jitter + white noise) và xuất `CleanWheelEncoderSample` tách riêng cho QA.
3. **Dead-Reckoning EKF Odometry thuần cảm biến (`odometry` / `odom`):** Tích phân RK2 từ động học thuận Mecanum (`DriveProfile.forward_kinematics`) kết hợp dung hợp phương sai ngược (inverse-variance fusion) với `imu.gyro_z`, khởi tạo gốc `odom` tại `[0, 0, 0]` lúc reset và lan truyền ma trận hiệp phương sai giải tích EKF `P_{k+1} = F P_k F^T + G Q G^T` (đối xứng, nửa xác định dương PSD, tăng đơn điệu theo chuyển động — không bịa đặt số). Tuyệt đối không nhận Ground Truth pose; cấu hình từ chối bật `odometry` khi thiếu `wheel_encoder`.
4. **Tách biệt Raw Streams, Feature Builder tùy chọn (`D=6`/`D=16`) và QA ATE/RPE:** Raw streams `imu [6]`, `wheel_encoder [4]`, `odometry [24]` giữ nguyên trong `Observation`. Tầng dataset (`src/narrow_nav/dataset/proprioception.py`) cung cấp `build_proprioception_feature(..., dim=6|16)` thuần `Observation` (chốt `D` cuối để lại 09.12/09.13 theo D07) và `compute_ate_rpe()` đối chiếu `obs_odometry` với `CleanOdometryReference` cùng gốc `odom` chỉ cho QA.
5. **Kiểm chứng & Hồi quy:** Đạt **9/9 test T01–T09** của TASK 09.05 (kể cả cấu hình tổng hợp 5 cảm biến `full_p22.yaml` gồm Depth + LiDAR + IMU + Wheel Encoder + Odometry với `unavailable_sensors=[]`), **394 passed / 4 skipped / 0 failed** trên toàn repository native và `verify_release.py` 08F `PASS`. [Đặc tả TASK 09.05](../../tasks/dataset/TASK_09_05.md) · [Hợp đồng chung](../../tasks/dataset/COMMON_CONTRACT.md) · [Hồ sơ quyết định researcher](../../research/RESEARCHER_DECISION_REGISTER.md)

## Kiểm tra đầu vào (Entry Gate) và nguồn gốc (Provenance)

| Hạng mục | Kết quả xác minh |
| --- | --- |
| Entry Gate | Kế thừa TASK 09.00 (`PASS`, D07 `PROVISIONAL_CONFIG`), TASK 09.00E (`PASS_LOCAL` trên MuJoCo 4.0.0; Colab `NOT_EXECUTED_ON_COLAB`), và lõi `core`/runtime cùng TASK 09.03–09.04 đã nghiệm thu cổng Local. |
| Repository & Git | Nhánh `mujoco`, HEAD `86b92707`, working tree `git_dirty=true` (mang thay đổi TASK 09.02–09.05; bảo toàn `d435i.yaml`, `mujoco.yaml`, artifact 08F và DOCX chuẩn). |
| Nguồn chuẩn | `docs/research/PBL6_DATASET_SPECIFICATION.docx` (SHA-256 `d998beb2dab042ba4acaa20962d550f82cb525d8f3c23ec602375caa31c44d64`), P2.1 STT 12 (`sensor_clean_reference`), P2.2 STT 3 (`obs_odometry_imu`, `obs_imu`, `obs_wheel_encoder`, `obs_odometry`, `model_features`), P2.2 STT 5 (`heading`), P3 Bảng 6.2. |
| Môi trường Local native | `/tmp/narrow_nav_0900/native/bin/python`: CPython 3.12.3, Linux x86_64 glibc 2.39, MuJoCo 4.0.0, JuPedSim `1.4.2+task04u`, Python-RVO2 `0.0.0`, Shapely `2.1.2`, pytest `9.2.0`. |
| Fingerprint cấu hình | `configs/sensors/proprioception_p22.yaml` SHA-256 `1ffeedc1a3e1fcc6b9d0f07b5a9180cb970e15ee83d8b03ce5a326598c8839a2`; `configs/sensors/full_p22.yaml` SHA-256 `57cd5f37704d897c9fa89f1226627e9f247c04739725dd9f36a0f3c8282bd622`. |

## Thiết kế kỹ thuật và thay đổi tệp/symbol

| Tệp | Thay đổi chính |
| --- | --- |
| [configs/sensors/proprioception_p22.yaml](../../../configs/sensors/proprioception_p22.yaml) | Profile P2.2 proprioception 100 Hz (`imu` 6 trục `specific_force_plus_z_up`, `wheel_encoder` 4 bánh có trượt `2–5%`, `odometry` EKF fusion gyro Z). Không yêu cầu OpenGL. |
| [configs/sensors/full_p22.yaml](../../../configs/sensors/full_p22.yaml) | Profile P2.2 đầy đủ 5 cảm biến onboard: Depth `128×160` (20 Hz, trễ 40 ms) + LiDAR `360°` (10 Hz) + IMU/Wheel Encoder/Odometry (100 Hz). Không gồm RGB. |
| [src/narrow_nav/core/states.py](../../../src/narrow_nav/core/states.py), [src/narrow_nav/core/protocols.py](../../../src/narrow_nav/core/protocols.py) | Thêm `CleanImuSample`, `CleanWheelEncoderSample`, `CleanOdometryReference` và các trường tùy chọn mặc định rỗng trên `AdapterSnapshot` (tương thích ngược 100%). |
| [src/narrow_nav/simulation/robot_controller.py](../../../src/narrow_nav/simulation/robot_controller.py) | Bổ sung `DriveProfile.forward_kinematics()` là nghịch đảo đại số chính xác của `wheel_speeds()` cho cả Mecanum 4 bánh và Differential 2 bánh. |
| [src/narrow_nav/simulation/proprioception_config.py](../../../src/narrow_nav/simulation/proprioception_config.py), [src/narrow_nav/simulation/proprioception_models.py](../../../src/narrow_nav/simulation/proprioception_models.py) | Schema cấu hình + parser (`imu_from_config`, `wheel_encoder_from_config`, `odometry_from_config`, `parse_odometry_payload`), mô hình nhiễu `ImuNoiseModel`, `WheelEncoderNoiseModel` và bộ ước lượng thuần cảm biến `OdometryEstimator` (EKF covariance PSD). |
| [src/narrow_nav/simulation/mujoco/proprioception_sensors.py](../../../src/narrow_nav/simulation/mujoco/proprioception_sensors.py) | `ImuCapture`, `WheelEncoderCapture` (đọc `data.qvel[dofadr]`) và `OdometryCapture` (tích phân thuần cảm biến + `CleanOdometryReference` quy chiếu về mốc `odom` lúc reset chỉ cho QA). |
| [src/narrow_nav/simulation/backend.py](../../../src/narrow_nav/simulation/backend.py), [src/narrow_nav/simulation/configuration.py](../../../src/narrow_nav/simulation/configuration.py), [src/narrow_nav/simulation/world_builder.py](../../../src/narrow_nav/simulation/world_builder.py), [src/narrow_nav/simulation/mujoco/adapter.py](../../../src/narrow_nav/simulation/mujoco/adapter.py), [src/narrow_nav/simulation/lifecycle.py](../../../src/narrow_nav/simulation/lifecycle.py) | Metadata stream (`ImuStreamMetadata`, `WheelEncoderStreamMetadata`, `OdometryStreamMetadata`), xác thực site `imu_link_origin` và 4 khớp `*_axle`, seed độc lập (`sensor.imu`, `sensor.wheel_encoder`), mở slot `wheel_encoder` tương thích ngược với `unavailable_sensors` cũ, hàng đợi nhân quả và getters QA (`get_clean_imu`, `get_clean_wheel_encoder`, `get_clean_odometry`). |
| [src/narrow_nav/dataset/proprioception.py](../../../src/narrow_nav/dataset/proprioception.py), [src/narrow_nav/dataset/ground_truth.py](../../../src/narrow_nav/dataset/ground_truth.py) | Thêm `build_proprioception_feature` (`D=6` / `D=16` thuần `Observation`) và `compute_ate_rpe` (QA only); nối `clean_imu_samples`, `clean_wheel_encoder_samples`, `clean_odometry_refs` vào `extract_gt_tick` và bổ sung các khóa `clean_*` vào `FORBIDDEN_POLICY_INPUT_KEYS`. |
| [tests/simulation/test_proprioception_09_05.py](../../../tests/simulation/test_proprioception_09_05.py), [tests/dataset/test_gt_primitives_unit.py](../../../tests/dataset/test_gt_primitives_unit.py) | Bộ 9 test native phủ trọn T01–T09 kèm xuất bằng chứng JSON vào `runs/task_09_05_local/evidence/`; cập nhật kiểm tra trạng thái `sensor_clean_reference` trong unit test 09.03. |

## Kết quả kiểm thử T01–T09

| Test | Trạng thái | Bằng chứng đo thực tế |
| --- | --- | --- |
| T01 · Quy ước IMU tĩnh & nhiễu | **PASS** | Chế độ ideal: `mean_accel = [0,00031; -6,88e-19; +9,81000] m/s²` (`specific_force_plus_z_up` tại `imu_link`), `mean_gyro ≈ [0; -1,18e-5; 0] rad/s`, pose odom giữ `< 1e-3 m`. Chế độ noisy: `mean_az = 9,8152 m/s²`, `std_az = 0,0186 m/s²` (cấu hình `0,02 m/s²`). [t01_stationary_imu.json](../../../runs/task_09_05_local/evidence/t01_stationary_imu.json) |
| T02 · Chạy thẳng +X, FK & nhịp 100 Hz | **PASS** | 5 mẫu/sensor mỗi tick 50 ms. Cuối chặng 1,5 s (`vx=0,4 m/s`): 4 bánh `[9,915; 9,915; 9,221; 9,221] rad/s`, `odom_pose_est = [0,5417 m; 0; 0]` so với `clean_odom_pose = [0,5441 m; 0; 0]` (lệch 2,3 mm do trượt roller MuJoCo vật lý). [t02_straight.json](../../../runs/task_09_05_local/evidence/t02_straight.json) |
| T03 · Dịch ngang Mecanum +Y | **PASS** | Nghịch đảo đại số `wheel_speeds ↔ forward_kinematics` chính xác `< 1e-12`. Chạy strafe `vy=0,30 m/s`: vận tốc 4 bánh `[-7,526; +7,529; +7,512; -7,511] rad/s` (đúng dấu đối xứng Mecanum `-, +, +, -`), `odom_pose_est = [-0,0001; +0,2112 m; +0,0005 rad]` vs `clean_odom = [-0,0002; +0,2088 m; +0,0006 rad]`. [t03_lateral.json](../../../runs/task_09_05_local/evidence/t03_lateral.json) |
| T04 · Quay thuần & wrap yaw qua `±π` | **PASS** | Quay `wz=1,2 rad/s` trong 3,5 s: yaw vượt mượt từ `+3,1228 rad` sang `-3,1025 rad` luôn nằm trong `[-π, π)`, `mean_steady_gyro_z = +1,1571 rad/s`, sai số góc wrap cực đại với `CleanOdometryReference` là `0,00477 rad` (`0,27°`). [t04_rotation_yaw_wrap.json](../../../runs/task_09_05_local/evidence/t04_rotation_yaw_wrap.json) |
| T05 · Trượt bánh, `qvel != ctrl` & EKF covariance | **PASS** | Sai khác `||qvel - target_ctrl||_2` cực đại đạt `1,214 rad/s` (xác nhận đọc joint vật lý, không đọc lệnh). Tỉ số `noisy/clean` 4 bánh `[1,0295; 1,0266; 1,0253; 1,0387]` nằm trong dải trượt `2–5%`. `pose_covariance` và `twist_covariance` đối xứng, nửa xác định dương (PSD), `trace(P)` tăng đơn điệu từ `0,0` lên `3,168e-6`. [t05_slip_and_covariance.json](../../../runs/task_09_05_local/evidence/t05_slip_and_covariance.json) |
| T06 · ATE/RPE drift, `D=6`/`D=16` & GT refs | **PASS** | Quỹ đạo đa đoạn `1,054 m` (thẳng + ngang + rẽ cong): chế độ ideal (chỉ trượt vật lý MuJoCo) có `ATE pos RMSE = 0,00518 m`, `final drift = 0,00817 m (0,78%)`, `RPE trans RMSE = 0,00109 m`; chế độ `proprioception_p22` (noisy + trượt 2–5%) có `ATE pos RMSE = 0,01442 m`, `final drift = 0,02543 m (2,41%)`, `RPE trans RMSE = 0,00231 m`, `ATE yaw RMSE = 0,00371 rad`. Builder `D=6` và `D=16` hoạt động thuần `Observation`, chặn input ngoài `SensorObservation`; `extract_gt_tick` ghi nhận `available` cho `imu`, `encoder`, `odometry`. [t06_ate_rpe_drift.json](../../../runs/task_09_05_local/evidence/t06_ate_rpe_drift.json) |
| T07 · Tái lập reset & seed | **PASS** | Cùng seed `707` tái lập từng bit cả raw streams và clean references; đổi seed sang `808` giữ nguyên 100% vật lý (`clean_*` trùng khớp) và phân tách độc lập chuỗi noisy (`imu`, `wheel_encoder`, `odometry`). [t07_repeatability.json](../../../runs/task_09_05_local/evidence/t07_repeatability.json) |
| T08 · Chống rò rỉ GT & bất biến gốc world | **PASS** | Dịch chuyển điểm xuất phát world `1,806 m` và xoay `0,650 rad`: cả hai lần chạy vẫn bắt đầu tại `odom = [0, 0, 0]` và quỹ đạo `obs_odometry` khớp nhau tới `1,82e-5 m` và `4,49e-4 rad`, chứng minh cấu trúc `OdometryEstimator` không hề đọc GT world pose. Guard `assert_policy_input_excludes_gt` đạt mọi tick; cấu hình cấm bật `odometry` khi `wheel_encoder=null`. [t08_no_gt_injection.json](../../../runs/task_09_05_local/evidence/t08_no_gt_injection.json) |
| T09 · Hồi quy thụ động, tổ hợp 5 cảm biến `full_p22` & full repo | **PASS** | Quỹ đạo GT khi bật `proprioception_p22` trùng khớp từng bit với khi `observation_sensors=[]` (cảm biến hoàn toàn thụ động). `full_p22` chạy đồng thời cả 5 cảm biến P2.2 (`depth [128,160]`, `lidar [360]`, `imu [6]`, `wheel_encoder [4]`, `odometry [24]`) với `unavailable_sensors=[]`. Hồi quy toàn repo native: **394 passed, 4 skipped, 0 failed** (`383,29 s`); `verify_release.py` 08F **PASS** (900 slot, 9.474 checksum, 9 replay khớp). `ruff check .` và `git diff --check` đạt 0 lỗi. [t09_full_p22_and_regression.json](../../../runs/task_09_05_local/evidence/t09_full_p22_and_regression.json) · [JUnit 09.05](../../../runs/task_09_05_local/task_09_05_junit.xml) · [Full JUnit](../../../runs/task_09_05_local/full_native_junit.xml) |

### Lệnh tái lập thực tế

```bash
native=/tmp/narrow_nav_0900/native/bin/python
.venv/bin/ruff check .
NARROW_NAV_PROPRIO_TEST_EVIDENCE="$PWD/runs/task_09_05_local/evidence" \
  env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY "$native" -m pytest -v -ra \
  --junitxml=runs/task_09_05_local/task_09_05_junit.xml \
  tests/simulation/test_proprioception_09_05.py
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY "$native" -m pytest -q -ra \
  --junitxml=runs/task_09_05_local/full_native_junit.xml
env -u PYTHONPATH "$native" scripts/benchmarks/verify_release.py \
  runs/task_08f/release_manifest.json --root "$PWD"
git diff --check
```

## Giới hạn, quyết định provisional và bàn giao

- **Quyết định provisional (`PROVISIONAL_LOCAL`):**
  1. **Tham số nhiễu IMU/Encoder & mô hình trượt (`configs/sensors/proprioception_p22.yaml`):** `accel_sigma=0,02 m/s²`, `gyro_sigma=0,005 rad/s`, bias init/walk và biên trượt `2–5%` (theo dải nêu tại PBL6 P2.2 STT 3) là thông số mô phỏng provisional chưa hiệu chuẩn theo một phần cứng IMU/bánh Mecanum cụ thể.
  2. **Lựa chọn chiều feature `D=6` vs `D=16` (D07):** Đã triển khai cả hai biến thể trong `build_proprioception_feature` tách biệt khỏi raw streams; quyết định chốt `D` cho mô hình chính thức giữ mở cho ablation ở **TASK 09.12 / 09.13**.
  3. **Bố cục payload `obs_odometry` (24 float):** `[pose_est(3), twist_est(3), pose_covariance(9), twist_covariance(9)]` giải mã qua `parse_odometry_payload`; có thể tách trường riêng ở định dạng lưu trữ shard tại **TASK 09.11** mà không đổi ngữ nghĩa.
- **Giới hạn & phần chờ task sau:**
  - Chưa chạy và đối chiếu parity trên Colab (`NOT_EXECUTED_ON_COLAB`, theo dõi tại D19 trong [Hồ sơ quyết định researcher](../../research/RESEARCHER_DECISION_REGISTER.md)).
  - Đồng bộ đa cảm biến (Depth 20 Hz + trễ 40 ms, LiDAR 10 Hz, IMU/Encoder/Odom 100 Hz) lên lưới 10 Hz và tracker người thuộc **TASK 09.06**.
  - Đóng gói lịch sử `[21, D]` và ablation `D=6` vs `D=16` thuộc **TASK 09.12**.
- **Trạng thái kết thúc:** **`PASS`** (cổng Local; sẵn sàng bàn giao đầu vào proprioception cho **TASK 09.06**).

## Kiểm chứng cảm biến clean và dead-reckoning ngày 2026-12-04

Đo chặng thẳng tại Local trên MuJoCo 4.0.0, profile `proprioception_p22`, world/scenario `corridor_090`, seed `42` và lệnh `Twist2D(0.55, 0, 0)` qua `MuJoCoEngine.step()`. Lấy mẫu đầu tiên mà GT trong `odom` đạt mỗi mốc. So sánh `pose_est_odom` trong observation với kênh riêng `get_clean_odometry()` để tính sai lệch XY.

| Mốc | GT theo trục tiến (m) | Odometry theo trục tiến (m) | Sai lệch XY (m) |
| --- | ---: | ---: | ---: |
| 7 m | 7,0262 | 6,9898 | 0,0364 |
| 8 m | 8,0065 | 7,9627 | 0,0439 |
| 10 m | 10,0208 | 9,9623 | 0,0585 |

Đây là phép đo dead-reckoning theo lệnh thẳng, không phải kết quả đến đích của MPPI trên IN/BC/OT/MG.

```bash
env -u DISPLAY -u WAYLAND_DISPLAY PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl \
  PYTHONPATH=experiments/social_navigation/vendor/Python-RVO2/build/lib.linux-x86_64-cpython-312:experiments/social_navigation/vendor/Python-RVO2 \
  .venv/bin/python -m pytest -q -rs -p no:cacheprovider \
  tests/simulation/test_d435i_depth.py tests/simulation/test_teleop_depth.py \
  tests/simulation/test_exteroception_09_04.py tests/simulation/test_proprioception_09_05.py \
  tests/simulation/test_sync_tracking_09_06.py
```

Kết quả: 53 đạt, một ca tracker T06 không đạt vì báo 5 track hoạt động ở fixture góc khuất (ngưỡng 0). Chạy riêng đoạn góc khuất trên mã và cấu hình gốc `1f502637` cũng cho 10 track, xác nhận lỗi đã có trong cấu hình cũ. Suite MPPI 09.07 dừng khi import do môi trường thiếu Shapely.

Bản sửa tách cụm LiDAR sau lượt đo trên đã đưa T06 về trạng thái đạt với 0 track ảo ở góc khuất. [Hồi quy tracker](TASK_09_06_REPORT.md#kiểm-chứng-tracker-với-cảm-biến-clean-ngày-2026-12-04)
