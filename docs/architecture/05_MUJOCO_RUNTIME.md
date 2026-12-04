# 05 · Runtime MuJoCo

## Biên API

`MuJoCoEngine` thực thi `SimulationBackend`. Gọi `load(config)` với cấu hình Hydra đã compose, rồi `reset(seed=None, scenario=None)` để bắt đầu episode và lấy quan sát đầu tiên. `scenario` là ID kiểm tra tùy chọn. Để đổi scene, gọi `load` với cấu hình khác. `step(RobotAction)` nhận đúng ID robot và timestamp của tick hiện tại. `stop()` gửi lệnh zero qua cùng limiter. Sau khi kết thúc hoặc lỗi vật lý, gọi `reset` trước khi chạy tiếp. `close()` giải phóng model/data và có thể gọi nhiều lần.

`SimulationLifecycle` điều phối các hợp đồng Python. Adapter trong `simulation/mujoco/` biên dịch chuỗi MJCF bằng `MjSpec`, tạo `MjData`, dùng `mj_resetData` và `mj_forward` khi reset, rồi `mj_step` và `mj_forward` cho từng substep. Adapter xuất snapshot bất biến từ pose và vận tốc native, lấy vận tốc tại gốc body và chiếu twist robot theo yaw. Model, data, index native và mảng NumPy nằm trong adapter.

`get_metadata()` chứa header episode, cấu hình đã resolve với seed thực tế, SHA-256 cấu hình và MJCF, hash các template, phiên bản Python/dự án/MuJoCo, Git commit và dirty flag, clock và trạng thái kết thúc. Mỗi reset tạo ID episode mới và khởi tạo lại RNG của adapter từ luồng `engine`. Các luồng camera, LiDAR, IMU và encoder chạy clean. Metadata của chúng ghi `seed`, `seed_scope` và `rng` là `null`. Provenance lấy từ Git checkout. Sau lỗi, metadata và snapshot hợp lệ cuối vẫn đọc được. Recorder D435i dùng metadata này để lưu episode.

## Timing và giới hạn lệnh

| Đồng hồ | Khóa YAML | Mặc định |
| --- | --- | --- |
| Vật lý | `simulation.physics_dt_ns` | 2 ms |
| Robot | `simulation.control_dt_ns` | 50 ms |
| Người | `simulation.human_control_dt_ns` | 100 ms |
| Quan sát | `simulation.observation_dt_ns` | 50 ms |

Các period trong bảng là số nguyên dương và chia hết cho bước vật lý. Đồng hồ quan sát có thể lệch biên tick robot. Profile stationary chỉ ghi mốc lịch người. Metadata công bố mốc lịch gần nhất của từng đồng hồ. Mỗi step robot tăng đúng một tick và chạy đủ substep. Sai lệch giữa thời gian MuJoCo và lưới nguyên được kiểm bằng dung sai lớn hơn giữa 1 ns và `1e-10 × thời gian mô phỏng`.

Entry point smoke tạo một backend qua registry theo `humans.backend`. Caller Python có thể dùng `MuJoCoEngine(human_backend=create_human_backend("scripted"))` với cùng cấu hình. Profile active yêu cầu period người là bội của period robot. Constructor mặc định chạy stationary. `get_metadata()` ghi mode và ID, phiên bản, seed backend khi active. Adapter thu các cảm biến đã cấu hình tại reset và sau substep đến lịch riêng của từng stream. Nó cập nhật pose hiển thị theo chuyển động thực thi trước khi render. Các profile có period cố định thu theo bội của bước vật lý. Profile D435i VGA thu tại substep đầu tiên đạt mốc `sample_index / capture_fps`. Các profile dùng cùng đồng hồ vật lý. [Biên điều khiển người](HUMAN_2D_3D_BRIDGE_NOTES.md) · [Thu depth D435i](../MUJOCO_D435I_DEPTH.md)

Bộ điều khiển giới hạn chuẩn Euclid của vận tốc phẳng, biên vận tốc góc, và tốc độ quay bánh theo profile. Sau đó nội suy từ lệnh limited trước với một hệ số đủ thỏa giới hạn gia tốc tuyến tính và góc. Vi sai yêu cầu vận tốc ngang bằng zero. Mecanum chấp nhận đủ ba thành phần twist. Adapter giữ tốc độ bánh mục tiêu trong tick và MuJoCo tính chuyển động từ mô-men, ma sát, trọng lực và tiếp xúc. `executed` lấy dịch chuyển thực chia cho thời lượng tick, dùng frame robot tại đầu khoảng và tổng biến thiên yaw qua các substep. Ưu tiên kết thúc là contact robot nếu cấu hình bật, đạt đích, rồi hết ngân sách tick.

Ở đầu tick, backend người nhận `HumanContext` tại mốc lệnh nếu đến lịch. Bộ điều phối giữ ba giai đoạn `requested`, `limited` và `executed`. Requested lưu đề xuất gốc, limited áp giới hạn tốc độ và gia tốc theo period người, còn executed là dịch chuyển thực tế chia cho thời lượng tick robot. Giữa hai callback, runtime giữ requested và limited rồi gắn timestamp đầu tick hiện tại.

## Cảm biến clean và odometry

Runtime công bố RGB–Depth, LiDAR, IMU và encoder trực tiếp từ phép đo mô phỏng. Các bộ nạp profile từ chối `noise.enabled=true` ở mọi cảm biến. Mọi profile D435i thu cặp RGB–Depth `640×480` tại cùng substep, giữ lưới và áp quy ước Depth invalid theo dải đo. LiDAR giữ tia hụt, min/max range và vùng che từ mô hình lắp đặt. IMU đọc specific force và gyro native. Encoder đọc `data.qvel` vật lý theo thứ tự FL/FR/RL/RR. Crop, resize, normalization và augmentation camera thuộc pipeline sau capture. [Thu và lưu RGB–Depth](../MUJOCO_D435I_DEPTH.md)

Baseline giữ dead-reckoning từ encoder và IMU trong frame `odom`. EKF tích phân động học và báo covariance theo các ngưỡng bất định của estimator. Các ngưỡng là tham số tính toán, không sinh nhiễu lên số đo hoặc pose. Ma sát, chuyển động, tiếp xúc và trượt tự nhiên của bánh–sàn vẫn do MuJoCo tính. Vì vậy sai số odometry có thể tích lũy dù cảm biến clean. Pose MuJoCo chỉ dùng cho đối chiếu ATE/RPE ở kênh QA. Phiên bản odometry dùng input clean là `mecanum_ekf_odom_clean_v1`. [Quyết định mô phỏng clean](../research/RESEARCHER_DECISION_REGISTER.md#cảm-biến-clean-và-dead-reckoning)

## Mecanum chuyển từ SDF

Profile `robots=mecanum_robot` chuyển hình học từ mẫu Small Mecanum Robot của DynamuhSim Team sang MJCF. Chassis hộp 0,24 × 0,20 × 0,08 m. Bốn bánh đường kính 0,08 m, rộng 0,03 m, cách trục trước–sau 0,16 m và trái–phải 0,20 m. Mỗi bánh nặng 0,25 kg tính cả con lăn. Tổng khối lượng danh định là 4,7 kg, trong đó chassis chiếm 3,330 kg và cụm cảm biến cùng giá đỡ chiếm 0,370 kg. Khối lượng và quán tính của trụ và giá đỡ là giả định mô hình. Footprint tròn 0,18 m bao quanh chassis và cụm bánh.

Mỗi hub có hinge chủ động theo +Y và 12 con lăn thụ động có trục nghiêng 45°. Trục con lăn xen kẽ theo bốn hướng trong mẫu SDF. Tiếp xúc con lăn–sàn thay cho ma sát định hướng của SDF. Phần moay-ơ hiển thị nằm phía trong các con lăn để thấy rõ góc nghiêng. Kích thước và quán tính con lăn là giả định mô hình. Bốn servo giới hạn mô-men điều khiển theo thứ tự trước trái, trước phải, sau trái, sau phải.

### Lắp đặt camera D435i

Tâm quang học Depth tại `robot/depth_camera` nằm ở `(0, 0, 0,50) m` trong `robot_base`, với trục nhìn chếch lên `5°` so với phương ngang. Chiều cao đo từ `robot/base_footprint` khi robot đứng phẳng. `robots.depth_camera_height_m` điều chỉnh độ cao và chiều dài trụ đỡ. Vỏ D435i danh định `90 × 25 × 25 mm` nằm trên thanh ngang dài `178 mm`, bắt vào bốn trụ Ø4 mm. Trụ, thanh ngang, giá đỡ và vỏ dùng geom collision. Chi tiết mặt quang học dùng geom hiển thị riêng. [MJCF Mecanum](../../sim/mujoco/models/robots/mecanum_robot/robot.xml) · [Profile D435i và hiệu chuẩn](../MUJOCO_D435I_DEPTH.md#chọn-profile-cảm-biến)

### LiDAR 2D RPLIDAR C1M1

Profile `rplidar_c1m1` (`slamtec_rplidar_c1m1_dtof_8m`) có trong `d435i_lidar_p22`, `full_p22` và `full_p22_vga`. Vỏ MJCF có kích thước `55,6 × 55,6 × 41,3 mm` và khối lượng `110 g`. Site `robot/base_scan_origin` nằm tại `(+0,070, 0, 0,200) m` trong `robot_base`, cách mép trước chassis `5 cm`. Frame `base_scan` có cùng hướng trục với `robot_base`. Có thể đổi độ cao bằng `robots.lidar_height_m`. [Cấu hình LiDAR](../../configs/sensors/d435i_lidar_p22.yaml) · [Hiệu chuẩn ngoại tại](../../configs/perception/sync_tracking_v1.yaml)

`Lidar2DCapture` gọi `mujoco.mj_multiRay` để đo mặt phẳng XY của site với `500` tia cách đều `0,72°` từ `0°` đến `359,28°`. Các tia `0`, `125`, `250`, `375` lần lượt chỉ trước, trái, sau, phải. Một scan dùng pose tại một thời điểm, lặp mỗi `100 ms` (`10 Hz`, tương đương `5.000` tia/s). Vật cản và người được đo tại giao điểm gần nhất với hình học MuJoCo tham gia raycasting. Mô hình hiện tại bỏ qua motion skew trong vòng quét, cường độ hồi đáp và ảnh hưởng độ phản xạ lên tầm đo. [Mã raycasting](../../src/narrow_nav/simulation/mujoco/lidar_sensor.py)

Dải đo mô phỏng là `0,05–8,0 m`. Thông số đối chiếu của thiết bị ghi trong cấu hình là tối đa `12 m` với mục tiêu trắng phản xạ 70% và `6 m` với mục tiêu đen phản xạ 10%. D05 chọn trần chung `8 m` cho mô phỏng. Tầm và vùng mù tạo mask hình học. Capture dùng khoảng cách raycast, không áp Gaussian hay dropout ngẫu nhiên. Sai số danh định và độ phân giải thiết bị được giữ làm thông số đối chiếu, còn mô phỏng giữ khoảng cách dạng số thực. [Quyết định D05](../research/RESEARCHER_DECISION_REGISTER.md#d05--lidar-simulation-profile)

Đầu quét loại vỏ của chính nó khỏi raycasting. Cấu hình `exclude_robot_self_geoms=false` giữ hình học robot để bốn trụ camera chắn tia. `mask_robot_self_hits=true` đánh dấu tia chạm thân là `range=0.0`, `valid_mask=False`. Với hình học danh định, bốn vùng mù nằm tại `124,12–126,32°`, `132,28–134,25°`, `225,75–227,72°` và `233,68–235,88°`. Tổng góc che xấp xỉ `8,33°` (`12/500` tia), với khe quét giữa hai trụ mỗi bên. [Hình học lắp đặt](../../sim/mujoco/models/robots/mecanum_robot/robot.xml) · [Kiểm thử vùng mù](../../tests/simulation/test_exteroception_09_04.py)

## Quan sát và contact

`get_observation()` chỉ trả các slot cấu hình cho phép. Depth clean và LiDAR công bố mẫu mới nhất có `available_time_ns ≤ observation.time_ns`. LiDAR mặc định có trễ `0 ms` và tuổi tối đa `250 ms`. Depth P2.2 và VGA mặc định có trễ `40 ms` và tuổi tối đa `200 ms`. Slot thiếu nguồn có trạng thái `missing` (`capability_unavailable`). Slot đang chờ mẫu đầu cũng là `missing` (`awaiting_initial_sample`), còn mẫu quá tuổi theo thời điểm capture là `stale` (`sample_expired`).

`get_ground_truth()` trả trạng thái robot và người. `get_clean_depth()` và `get_clean_lidar()` trả riêng các mẫu QA mới thu tại reset hoặc step thành công gần nhất. Quét LiDAR QA khớp giá trị và mask của kênh quan sát, gồm dải đo và che khuất hình học. [Schema payload, frame và trạng thái mẫu](../schemas/STATE_AND_ACTION_SCHEMA.md)

Contact lấy từ cặp geom native đang có ràng buộc solver với `dist <= 0` trong mỗi substep. Registry ánh xạ geom về ID actor hoặc tường và gộp nhiều điểm cùng cặp. Mô hình quan sát được robot–tường và robot–người. Mask hiện tại loại người–tường và người–người, được báo trong `not_observable_solver`. `SimulationStepResult.clearance` và `get_clearance()` trả khoảng hở footprint tại snapshot. `human_motion_blocked_substeps` ghi các substep mà guard kinematic giữ pose. [Phạm vi quan sát](HUMAN_2D_3D_BRIDGE_NOTES.md#thực-thi-và-quan-sát)

## Kiểm chứng

Bộ kiểm tra gồm 1.000 substep, lệnh zero, tiến/quay/đi ngang, giới hạn bánh và gia tốc, contact native, lỗi trạng thái không hữu hạn, nhịp bất đồng bộ, reset lặp lại và giải phóng tài nguyên. Replay so sánh các giá trị liên tục với dung sai tuyệt đối `1e-9` trong cùng môi trường. Hai smoke run mặc định chạy 40 tick, tương ứng 1.000 bước và 2 giây mô phỏng. [Lệnh chạy](../../README.md)
