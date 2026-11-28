# Lộ trình NarrowNav

Hướng nghiên cứu hiện tại là **Action-Conditioned World Model + MPPI** trên MuJoCo với robot Mecanum. World Model dự báo quỹ đạo người (M1), occupancy BEV tương lai (M2) và nhóm hợp tác H1–H3 (M3). Kiểm định MPPI baseline dùng quan sát có sẵn tại thời điểm quyết định trước khi tích hợp Risk Map từ dự báo.

## Tiến độ

Runtime MuJoCo có điều khiển vi sai/Mecanum, backend người active qua registry, provenance, GT và contact. D435i là kênh cảm biến đã công bố; recorder hiện hành ghi depth với lệnh twist cố định và người đứng yên. Benchmark Human Navigation 08F là bằng chứng đối chứng với giới hạn nghiên cứu đã ghi. [Runtime](architecture/05_MUJOCO_RUNTIME.md) · [Thu depth](MUJOCO_D435I_DEPTH.md) · [Nghiệm thu 08F](reports/human_models/TASK_08F_REPORT.md)

TASK 09.00 đã closeout 19 quyết định; hồ sơ làm rõ chi tiết các quyết định trọng tâm đang chờ phê duyệt của researcher (`D13`, `D10`, `D04`, `D05`, `D19`) được tập trung tại [Hồ sơ quyết định researcher](research/RESEARCHER_DECISION_REGISTER.md). Cổng Local 09.00E đã đạt cho fixture native của 09.01. Cổng Colab chưa chạy và áp dụng trước khi phân công thu trên Colab. [Ma trận P1–P5](schemas/EPISODE_IMPLEMENTATION_MATRIX.md) · [Đầu vào TASK 09.01](reports/dataset/TASK_09_00_REPORT.md#đầu-vào-task-0901) · [Báo cáo 09.00E](reports/dataset/TASK_09_00E_REPORT.md)

TASK 09.01 có catalog P1 theo sáu Card, validator chạy MuJoCo và Master Episode Plan bảo toàn prefix. [Báo cáo TASK 09.01](reports/dataset/TASK_09_01_REPORT.md)

TASK 09.02 hoàn thiện ánh xạ hợp tác H1–H3 (`cooperation_v1`), đa dạng chuyển động (`steady`, `stop_go_turn`, `late_hesitant`), ma trận năng lực 48 tổ hợp (32 hỗ trợ, 16 loại trừ có phiên bản gồm `H3 × late_hesitant` và `step_slide_rotate`) và kiểm định T01–T10 trên cả 4 backend native. Hai hạng mục chẩn đoán & hình học bổ sung (`09.02V` Viewer chẩn đoán trực quan không can thiệp vật lý và `09.02R` Articulated Multi-Collider 13 đoạn phụ thuộc tư thế với `PoseDependentMotionGuard`, tùy chọn `simulation.human_collider_mode=articulated`, bảo toàn mặc định `fixed_cylinder` và schema P1–P5) đã hoàn tất kiểm định cổng Local phục vụ quyết định `D13`. TASK 09.03 hoàn thiện tầng Ground Truth & Label Primitives (`gt_primitives_v1`: pose/twist đa frame, padding roster `Nmax`, BEV nhị phân `80×80` khóa anchor, feasibility oracle, substep contacts, tách visibility/valid và guard chống rò rỉ GT). TASK 09.04 hoàn thiện exteroception P2.2 (`d435i_lidar_p22`: Depth D435i `128×160` kèm intrinsics sau crop+nearest và trễ nhân quả 40 ms, LiDAR 2D 360° native dùng `mj_multiRay`, hàng đợi `missing`/`valid`/`stale`, tách `CleanLidarScan` QA và bảo toàn profile `424×240` cũ). TASK 09.05 hoàn thiện proprioception P2.2 (`proprioception_p22` và tổ hợp 5 cảm biến `full_p22`: IMU 6 trục `specific_force_plus_z_up`, encoder 4 bánh đọc `data.qvel` vật lý có trượt 2–5%, EKF odometry tích phân thuần cảm biến với covariance PSD giải tích, builder `D=6`/`D=16` tách rời raw streams và bộ đánh giá QA ATE/RPE). TASK 09.06 hoàn thiện đồng bộ nhân quả đa tần số, hiệu chuẩn extrinsics/intrinsics, GT visibility đa cảm biến và tracker người thuần cảm biến (`src/narrow_nav/perception/` & `configs/perception/sync_tracking_v1.yaml`: `CausalSensorSynchronizer` căn lưới 10 Hz giữ nhịp gốc + `aggregate_action_interval`, `SensorCalibrationBundle` khớp MuJoCo `< 1e-9 m`, `compute_calibrated_gt_visibility` tách `human_valid_mask`, `SensorHumanTracker` thuần LiDAR+Depth+Odometry không ngụy trang GT đạt RMSE 4,2–5,1 cm / 0 ID switch và `PolicyObservationReader`/`PolicyObservationView` khóa ranh giới chống rò GT/tương lai). TASK 09.07 hoàn thiện baseline điều hướng Mecanum MPPI không World Model (`src/narrow_nav/navigation/` & `configs/navigation/mppi_baseline_v1.yaml`: local costmap `64×64` thuần quan sát, static reference path trong `odom`, bộ tối ưu hóa Mecanum MPPI `H=20 @ model_dt=0,10 s`, `B=128`, `C=7` critic, swept-corridor safety shield, fallback thiếu cảm biến/quá deadline, không tìm hốc nhường đường, không lùi chủ động `min_vx=0`, hook đủ 21 trường P2.3 cho 09.08; đạt `10/10` fixture T01–T10 với `0` va chạm và độ trễ lập kế hoạch `P95 = 4,28 ms`). Cổng Colab vẫn `NOT_EXECUTED_ON_COLAB`. [Báo cáo 09.02](reports/dataset/TASK_09_02_REPORT.md) · [Báo cáo 09.02V](reports/dataset/TASK_09_02V_REPORT.md) · [Báo cáo 09.02R](reports/dataset/TASK_09_02R_REPORT.md) · [Báo cáo 09.03](reports/dataset/TASK_09_03_REPORT.md) · [Báo cáo 09.04](reports/dataset/TASK_09_04_REPORT.md) · [Báo cáo 09.05](reports/dataset/TASK_09_05_REPORT.md) · [Báo cáo 09.06](reports/dataset/TASK_09_06_REPORT.md) · [Báo cáo 09.07](reports/dataset/TASK_09_07_REPORT.md)

## Sensor và Dataset

| Task | Đầu ra dự kiến |
| --- | --- |
| 09.00, 09.00E | Đối chiếu schema, ghi quyết định và kiểm tra môi trường chạy thật trên Local và Colab theo từng cổng riêng. |
| 09.01 | P1 và Master Episode Plan đã qua cổng Local. Giữ catalog cùng checksum khi mở rộng plan. |
| 09.02 → 09.03 | Kiểm profile H1–H3 theo backend, trích xuất GT và oracle kiểm định. |
| 09.04 → 09.06 | Depth/LiDAR, IMU/encoder/odometry, căn đồng hồ và track người từ sensor. Các profile cảm biến có thể phát triển song song. |
| 09.07 → 09.08 | MPPI baseline không WM từ đầu vào được phép và bản ghi trace lập kế hoạch. Phạm vi baseline dùng tiến, giảm tốc, chờ, dịch ngang và quay theo giới hạn đã duyệt. Tìm hốc và recovery lùi chủ động nằm ngoài phạm vi. |
| 09.09 → 09.10 | Nhánh thực thi vật lý từ prefix chung, điều kiện dừng và đánh giá episode. |
| 09.11, 09.11B, 09.11C | Runner/writer/reader thống nhất, thu tăng dần và resume theo plan, merge các shard bất biến. Colab dùng cùng collector với profile runtime đã qua cổng tương thích. |
| 09.12 | Gán split theo nhóm từ plan trước khi cắt cửa sổ. Lưới 10 Hz có 21 mốc quan sát, 20 khoảng hành động quá khứ, 30 khoảng lệnh ứng viên và 30 state tương lai. Kênh nguồn giữ nhịp native. |
| 09.13 → 09.14 | Pilot, kiểm dữ liệu/nhãn/leakage và chỉ thu theo quy mô researcher yêu cầu sau khi qua cổng production. Chốt release bất biến theo membership và checksum. |
| 09.15 | Bàn giao data scaling với tập đánh giá cố định, các tập train lồng nhau và giao thức kiểm định sim-to-real. |
| Sau TASK 09 | Huấn luyện và đánh giá World Model, tích hợp Risk Map vào MPPI, kiểm chứng trên robot thật. ROS 2 là biên tích hợp. |

[Danh mục TASK 09](tasks/dataset/README.md) · [Hợp đồng chung](tasks/dataset/COMMON_CONTRACT.md) · [Định danh, plan và release](schemas/EPISODE_SCHEMA.md#hợp-đồng-vận-hành-dự-kiến-trong-task-09)

## TASK 04B–04C · Từ schema đến dataset

Các mốc TASK 01–03 xây dựng nền tảng Python, MJCF và vòng đời headless. TASK 04A–04C trong lộ trình ban đầu mô tả hành vi người và tiến trình từ sensor tới dataset. Lộ trình điều hướng cũ đề xuất PPO no-WM, WM-PPO và đối chứng hệ thống Nav2/MPPI. [Lịch sử đối chứng](research/BASELINE_MATRIX.md#phương-án-lịch-sử)

Hợp đồng bàn giao 08F lưu trạng thái của snapshot đối chứng. Trạng thái runtime và cổng vào hiện hành nằm trong audit TASK 09.00. [Bàn giao 08F](handoff/TASK_09_ENTRY_CONTRACT.md) · [Audit và đầu vào TASK 09.01](reports/dataset/TASK_09_00_REPORT.md#đầu-vào-task-0901)
