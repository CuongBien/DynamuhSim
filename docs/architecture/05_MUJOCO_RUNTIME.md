# 05 · Runtime MuJoCo

## Biên API

`MuJoCoEngine` thực thi `SimulationBackend`. Gọi `load(config)` với cấu hình Hydra đã compose, rồi `reset(seed=None, scenario=None)` để bắt đầu episode và lấy quan sát đầu tiên. `scenario` là ID kiểm tra tùy chọn. Để đổi scene, gọi `load` với cấu hình khác. `step(RobotAction)` nhận đúng ID robot và timestamp của tick hiện tại. `stop()` gửi lệnh zero qua cùng limiter. Sau khi kết thúc hoặc lỗi vật lý, gọi `reset` trước khi chạy tiếp. `close()` giải phóng model/data và có thể gọi nhiều lần.

`SimulationLifecycle` điều phối các hợp đồng Python. Adapter trong `simulation/mujoco/` biên dịch chuỗi MJCF bằng `MjSpec`, tạo `MjData`, dùng `mj_resetData` và `mj_forward` khi reset, rồi `mj_step` và `mj_forward` cho từng substep. Adapter xuất snapshot bất biến từ pose và vận tốc native, lấy vận tốc tại gốc body và chiếu twist robot theo yaw. Model, data, index native và mảng NumPy nằm trong adapter.

`get_metadata()` chứa header episode, cấu hình đã resolve với seed thực tế, SHA-256 cấu hình và MJCF, hash các template, phiên bản Python/dự án/MuJoCo, Git commit và dirty flag, clock và trạng thái kết thúc. Mỗi reset tạo ID episode mới và khởi tạo lại RNG của adapter từ luồng `engine`. Camera dùng luồng `sensor.depth` riêng. Provenance lấy từ Git checkout. Sau lỗi, metadata và snapshot hợp lệ cuối vẫn đọc được. Recorder D435i dùng metadata này để lưu episode.

## Timing và giới hạn lệnh

| Đồng hồ | Khóa YAML | Mặc định |
| --- | --- | --- |
| Vật lý | `simulation.physics_dt_ns` | 2 ms |
| Robot | `simulation.control_dt_ns` | 50 ms |
| Người | `simulation.human_control_dt_ns` | 100 ms |
| Quan sát | `simulation.observation_dt_ns` | 50 ms |

Tất cả period là số nguyên dương và chia hết cho bước vật lý. Đồng hồ quan sát có thể lệch biên tick robot. Profile stationary chỉ ghi mốc lịch người. Metadata công bố mốc lịch gần nhất của từng đồng hồ. Mỗi step robot tăng đúng một tick và chạy đủ substep. Sai lệch giữa thời gian MuJoCo và lưới nguyên được kiểm bằng dung sai lớn hơn giữa 1 ns và `1e-10 × thời gian mô phỏng`.

Entry point smoke tạo một backend qua registry theo `humans.backend`. Caller Python có thể dùng `MuJoCoEngine(human_backend=create_human_backend("scripted"))` với cùng cấu hình. Profile active yêu cầu period người là bội của period robot. Constructor mặc định chạy stationary. `get_metadata()` ghi mode và ID, phiên bản, seed backend khi active. Khi chọn `sensors=d435i`, adapter thu tại reset và sau từng substep đến lịch. Nó cập nhật pose hiển thị theo chuyển động thực thi trước khi render. Cả hai profile dùng cùng adapter và một đồng hồ vật lý. [Biên điều khiển người](HUMAN_2D_3D_BRIDGE_NOTES.md) · [Thu depth D435i](../MUJOCO_D435I_DEPTH.md)

Bộ điều khiển giới hạn chuẩn Euclid của vận tốc phẳng, biên vận tốc góc, và tốc độ quay bánh theo profile. Sau đó nội suy từ lệnh limited trước với một hệ số đủ thỏa giới hạn gia tốc tuyến tính và góc. Vi sai yêu cầu vận tốc ngang bằng zero. Mecanum chấp nhận đủ ba thành phần twist. Adapter giữ tốc độ bánh mục tiêu trong tick và MuJoCo tính chuyển động từ mô-men, ma sát, trọng lực và tiếp xúc. `executed` lấy dịch chuyển thực chia cho thời lượng tick, dùng frame robot tại đầu khoảng và tổng biến thiên yaw qua các substep. Ưu tiên kết thúc là contact robot nếu cấu hình bật, đạt đích, rồi hết ngân sách tick.

Ở đầu tick, backend người nhận `HumanContext` tại mốc lệnh nếu đến lịch. Bộ điều phối giữ ba giai đoạn `requested`, `limited` và `executed`. Requested lưu đề xuất gốc, limited áp giới hạn tốc độ và gia tốc theo period người, còn executed là dịch chuyển thực tế chia cho thời lượng tick robot. Giữa hai callback, runtime giữ requested và limited rồi gắn timestamp đầu tick hiện tại.

## Mecanum chuyển từ SDF

Profile `robots=mecanum_robot` chuyển hình học từ mẫu Small Mecanum Robot của DynamuhSim Team sang MJCF. Chassis hộp 0,24 × 0,20 × 0,08 m. Bốn bánh đường kính 0,08 m, rộng 0,03 m, cách trục trước–sau 0,16 m và trái–phải 0,20 m. Mỗi bánh nặng 0,25 kg tính cả con lăn. Tổng khối lượng danh định là 4,7 kg, trong đó chassis chiếm 3,330 kg và cụm cảm biến cùng giá đỡ chiếm 0,370 kg. Khối lượng và quán tính của trụ và giá đỡ là giả định mô hình. Footprint tròn 0,18 m bao quanh chassis và cụm bánh.

Mỗi hub có hinge chủ động theo +Y và 12 con lăn thụ động có trục nghiêng 45°. Trục con lăn xen kẽ theo bốn hướng trong mẫu SDF. Tiếp xúc con lăn–sàn thay cho ma sát định hướng của SDF. Phần moay-ơ hiển thị nằm phía trong các con lăn để thấy rõ góc nghiêng. Kích thước và quán tính con lăn là giả định mô hình. Bốn servo giới hạn mô-men điều khiển theo thứ tự trước trái, trước phải, sau trái, sau phải.

Mặt phẳng quét của **SLAMTEC RPLIDAR C1 (C1M1)** lấy mốc tại `robot/base_scan_origin`, đặt ở đầu xe tại `x = +0,070 m` (cách mép trước chassis `x = +0,120 m` đúng **5,0 cm**), mặc định cao **0,20 m**. Tâm quang học của D435i tại `robot/depth_camera` nằm chính giữa xe (`x = 0,000 m, y = 0,000 m`), cao **0,50 m** so với mặt đất (`robot/base_footprint`), chếch lên **+5°** so với phương ngang, độ phân giải gốc 424 × 240 (hoặc 640 × 480 ở `d435i_vga`). Profile thu D435i dùng intrinsics rectified từ SDK, còn viewer debug dùng FOV ngang danh định 87°. Hai độ cao tính từ `robot/base_footprint` theo +Z khi robot đứng phẳng. Cấu hình `robots.lidar_height_m` và `robots.depth_camera_height_m` điều chỉnh cùng chiều dài chân đế hoặc hai trụ đỡ. Vỏ RPLIDAR C1M1 dùng đúng kích thước danh định **55,6 × 55,6 × 41,3 mm**, khối lượng **110 g** (`0,110 kg`), tốc độ mẫu **5 kHz @ 10 Hz** (`500` tia/vòng, `0,72°/tia`), vùng mù **0,05 m**, độ chính xác **±30 mm** (`σ = 0,015 m`) và giới hạn tầm quét **8,0 m** để tránh trôi dạt bản đồ. Vỏ D435i có kích thước danh định 90 × 25 × 25 mm, được cố định chính giữa trên **thanh ngang phía trên** (`camera_crossbar`, 30 × 178 × 8 mm) bắt qua **4 trụ ống tròn chống hai bên** (mỗi bên 2 trụ đường kính **4 mm**, `r = 2 mm`, cách nhau đúng **2,0 cm** dọc trục X tại `x = ±0,010 m, y = ±0,085 m`). Trong `Lidar2DCapture` (`exclude_robot_self_geoms = false`, `mask_robot_self_hits = true`), 4 trụ Ø4 mm chắn tia LiDAR tự nhiên tạo 4 vùng mù hẹp đối xứng phía sau (`[124,12°; 126,32°]`, `[132,28°; 134,25°]`, `[225,75°; 227,72°]`, `[233,68°; 235,88°]`; tổng góc mù **8,33°**, tương ứng **12/500 tia = 2,40%**) được mask thành `range = 0.0, valid_mask = False` giống bộ lọc `laser_filters` thực tế, trong khi vẫn giữ sạch 100% các hướng `0°/90°/180°/270°`. Trụ, thanh ngang, giá đỡ và vỏ dùng geom collision, các chi tiết mặt quang học dùng geom hiển thị riêng. [SLAMTEC RPLIDAR C1](https://www.slamtec.com/en/C1) · [RealSense D435i](https://www.realsenseai.com/products/depth-camera-d435i/)

## Quan sát và contact

`get_observation()` chỉ trả các slot cấu hình cho phép. Profile D435i công bố phép đo depth mới nhất đã sẵn sàng, mặc định có nhiễu. Các slot chưa có nguồn là `missing` với mã `capability_unavailable`. `get_ground_truth()` trả trạng thái robot và người. `get_clean_depth()` trả riêng các frame sạch mới thu tại reset hoặc step thành công gần nhất. [Thu depth D435i](../MUJOCO_D435I_DEPTH.md)

Contact lấy từ cặp geom native đang có ràng buộc solver với `dist <= 0` trong mỗi substep. Registry ánh xạ geom về ID actor hoặc tường và gộp nhiều điểm cùng cặp. Mô hình quan sát được robot–tường và robot–người. Mask hiện tại loại người–tường và người–người, được báo trong `not_observable_solver`. `SimulationStepResult.clearance` và `get_clearance()` trả khoảng hở footprint tại snapshot. `human_motion_blocked_substeps` ghi các substep mà guard kinematic giữ pose. [Phạm vi quan sát](HUMAN_2D_3D_BRIDGE_NOTES.md#thực-thi-và-quan-sát)

## Kiểm chứng

Bộ kiểm tra gồm 1.000 substep, lệnh zero, tiến/quay/đi ngang, giới hạn bánh và gia tốc, contact native, lỗi trạng thái không hữu hạn, nhịp bất đồng bộ, reset lặp lại và giải phóng tài nguyên. Replay so sánh các giá trị liên tục với dung sai tuyệt đối `1e-9` trong cùng môi trường. Hai smoke run mặc định chạy 40 tick, tương ứng 1.000 bước và 2 giây mô phỏng. [Lệnh chạy](../../README.md)
