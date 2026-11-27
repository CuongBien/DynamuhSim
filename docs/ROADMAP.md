# Lộ trình NarrowNav

Hướng nghiên cứu hiện tại là **Action-Conditioned World Model + MPPI** trên MuJoCo với robot Mecanum. World Model dự báo quỹ đạo người (M1), occupancy BEV tương lai (M2) và nhóm hợp tác H1–H3 (M3). MPPI dùng quan sát có sẵn tại thời điểm quyết định và, khi tích hợp dự báo, dùng Risk Map đã căn thời gian.

## Tiến độ

Runtime MuJoCo có điều khiển vi sai/Mecanum, backend người active qua registry, provenance, GT và contact. D435i là kênh cảm biến đã công bố; recorder hiện hành ghi depth với lệnh twist cố định và người đứng yên. Benchmark Human Navigation 08F là bằng chứng đối chứng với giới hạn nghiên cứu đã ghi. [Runtime](architecture/05_MUJOCO_RUNTIME.md) · [Thu depth](MUJOCO_D435I_DEPTH.md) · [Nghiệm thu 08F](reports/human_models/TASK_08F_REPORT.md)

TASK 09.00 đối chiếu đặc tả P1–P5 với mã nguồn. TASK 09.01 bắt đầu từ bộ sinh kịch bản, định danh và hình học đã có. Xem các quyết định còn mở trước khi khóa profile khởi tạo. [Ma trận P1–P5](schemas/EPISODE_IMPLEMENTATION_MATRIX.md) · [Đầu vào TASK 09.01](reports/dataset/TASK_09_00_REPORT.md#đầu-vào-task-0901)

## Sensor và Dataset

| Task | Đầu ra dự kiến |
| --- | --- |
| 09.01 → 09.03 | Khởi tạo và provenance, profile H1–H3, trích xuất GT và oracle kiểm định. |
| 09.04 → 09.06 | Depth/LiDAR, IMU/encoder/odometry, căn đồng hồ và track người từ sensor. Các profile cảm biến có thể phát triển song song. |
| 09.07 → 09.08 | MPPI baseline từ đầu vào được phép và bản ghi trace lập kế hoạch. |
| 09.09 → 09.10 | Nhánh thực thi vật lý từ prefix chung, điều kiện dừng và đánh giá episode. |
| 09.11 → 09.12 | Writer/reader thống nhất, split theo nhóm trước khi cắt cửa sổ. Lưới 10 Hz với 21 mốc quan sát, 20 khoảng quá khứ và 30 khoảng lệnh tương lai, giữ nhịp native ở kênh nguồn. |
| 09.13 → 09.14 | Pilot, kiểm dữ liệu/nhãn/leakage và thu tập đầy đủ sau nghiệm thu pilot. |
| Sau TASK 09 | Huấn luyện và đánh giá World Model, tích hợp Risk Map vào MPPI, kiểm chứng trên robot thật. ROS 2 là biên tích hợp. |

## TASK 04B–04C · Từ schema đến dataset

Các mốc TASK 01–03 xây dựng nền tảng Python, MJCF và vòng đời headless. TASK 04A–04C trong lộ trình ban đầu mô tả hành vi người và tiến trình từ sensor tới dataset. Lộ trình điều hướng cũ đề xuất PPO no-WM, WM-PPO và đối chứng hệ thống Nav2/MPPI. [Lịch sử đối chứng](research/BASELINE_MATRIX.md#phương-án-lịch-sử)

Hợp đồng bàn giao 08F lưu trạng thái của snapshot đối chứng. Trạng thái runtime và cổng vào hiện hành nằm trong audit TASK 09.00. [Bàn giao 08F](handoff/TASK_09_ENTRY_CONTRACT.md) · [Audit và đầu vào TASK 09.01](reports/dataset/TASK_09_00_REPORT.md#đầu-vào-task-0901)
