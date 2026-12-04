# Episode

Hợp đồng logic `schema_version = 1` cho episode mô phỏng. Mỗi episode ghi một lần thử reset và các step thành công liên tục của đúng một scenario. Recorder D435i triển khai tập kênh dưới đây bằng JSONL và NPZ. [Thu depth D435i](../MUJOCO_D435I_DEPTH.md) · [Lộ trình](../ROADMAP.md)

Đặc tả nghiên cứu P1–P5 của TASK 09 có phạm vi rộng hơn hợp đồng runtime và định dạng recorder hiện tại. Ma trận audit liệt kê yêu cầu từng trường, năng lực đã có, điểm khác và task phụ trách. [Ma trận triển khai](EPISODE_IMPLEMENTATION_MATRIX.md)

Trong TASK 01, `EpisodeConfig` giữ `scenario_id`, `episode_seed`, `control_dt_ns`, `physics_dt_ns`, `duration_ns` và phiên bản schema. Bước điều khiển phải chia hết cho bước vật lý, thời lượng phải chia hết cho bước điều khiển. `max_ticks` và `timestamp(tick)` được suy ra từ các trường này.

`EpisodeMetadata` là header dùng trước reset, gồm `run_id`, `episode_ordinal`, `config`, `config_sha256`, `git_commit` và `git_dirty`. Nó tạo `episode_id` và `stamp(tick)` cho các bản ghi. Bảng bên dưới quy định manifest hoàn chỉnh khi có runtime và persistence, gồm thông tin tài nguyên, phiên bản và kết quả kết thúc được thu thập trong run.

## Manifest

| Nhóm | Trường bắt buộc |
| --- | --- |
| Định danh | `schema_version`, `run_id`, `episode_id`, `episode_ordinal`, `scenario_id`, `episode_seed`. `run_id` duy nhất cho mỗi lần chạy và có dạng `[a-z0-9][a-z0-9_-]*`. `episode_ordinal` là số nguyên không âm và duy nhất trong run. `episode_id` có dạng `<run_id>:<episode_ordinal>`, với ordinal ở hệ thập phân và không thêm số 0 ở đầu. |
| Cấu hình | Cấu hình đã resolve hoặc tham chiếu tới bản sao bất biến cùng `config_sha256` tính trên byte của bản sao. Ghi ID và tham số của backend người, robot policy, sensor, frame, profile chuyển động, lịch bước và tiêu chí dừng. |
| Nguồn gốc | Commit đầy đủ, trạng thái working tree clean/dirty, phiên bản Python, MuJoCo, phần mềm dự án, backend, robot policy và dependency runtime liên quan. Ghi nền tảng chạy và chế độ backend/device cảm biến nếu có. Các run dùng làm bằng chứng chính thức cần checkout sạch. |
| Tài nguyên | Danh sách đường dẫn tương đối và SHA-256 của từng MJCF/asset thực tế đã nạp, kể cả tài nguyên qua include. |
| Vòng đời | `status`, `end_reason`, `last_valid_tick`, số step đã công bố. `last_valid_tick` để trống nếu reset thất bại. Với lỗi, ghi giai đoạn lỗi, tick đang xử lý và mã lỗi. |

Seed episode do kế hoạch thực nghiệm cấp và được lưu cùng manifest. Từ seed đó, dẫn xuất luồng `spawn`, `sensor`, `robot_policy`, `human_backend` và `engine` theo công thức sau. Lấy 8 byte đầu của SHA-256 theo thứ tự big-endian trên chuỗi ASCII `narrow_nav/v1/<episode_seed>/<stream>/<scope>`. Seed ở hệ thập phân, không thêm số 0 ở đầu. Scope là `global`, `entity.<entity_id>` hoặc `sensor.<sensor_id>`. Ghi stream, scope, seed đã dùng và loại bộ sinh số ngẫu nhiên cho mỗi thành phần. Backend có thể thêm lần rút số trong luồng của nó mà vẫn giữ các luồng khác độc lập.

Metadata runtime profile active ghi `human_backend_id`, `human_backend_version` và `human_backend_seed` với scope global.

Khi dùng skin Quaternius, `SimulationMetadata.mjcf_source_sha256` bao gồm manifest, mảng rig/animation và tệp texture nếu có của từng bundle đã nạp. `model_sha256` tính trên chuỗi MJCF lắp ghép. Chế độ render được ghi trong `resolved_config`.

## Bản ghi và căn chỉnh thời gian

| Bản ghi | Nội dung |
| --- | --- |
| `reset` | `tick = 0`, `time_ns = 0`, `Observation` ban đầu, `GroundTruthState` ban đầu và danh sách mẫu sensor đã sẵn sàng tại reset. Không có lệnh hoặc khoảng step. |
| `step` | `step_index = k`, `start_time_ns = t_k`, `end_time_ns = t_{k+1}`. Ghi ba batch chuyển động mang tick `k`, `Observation` và `GroundTruthState` mang tick `k + 1`, các mẫu sensor mới sẵn sàng trong `(t_k, t_{k+1}]`, sự kiện tiếp xúc và cờ kết thúc. |
| Sự kiện tiếp xúc | Danh sách sự kiện adapter quan sát sau các substep trong `(t_k, t_{k+1}]`. Mỗi sự kiện mang `time_ns`, cặp ID đã chuẩn hóa (entity hoặc vật cản trong registry scenario) và `kind` nếu phân loại được. Các loại là `robot_wall`, `robot_human`, `human_wall` và `human_human`. Giữ sự kiện thoáng qua ở giữa hai control tick. |

Mở rộng tùy chọn v1 trong runtime. `not_observable_solver` liệt kê các nhóm cặp ngoài phạm vi solver. Clearance cuối tick và `human_motion_blocked_substeps` thuộc kênh kiểm định. Khi lỗi callback hoặc vật lý, `failure_traceback` đi cùng lỗi và tick trong metadata. Giá trị mặc định giữ khả năng dùng caller v1. [Biên điều khiển người](../architecture/HUMAN_2D_3D_BRIDGE_NOTES.md)

Một manifest nối các kênh theo episode ID. Bản ghi step bắt đầu ở 0 và liên tục. Mốc cuối của step trước là mốc đầu của step sau. Slot hợp lệ của `Observation` tham chiếu mẫu đã sẵn sàng và có thể tái sử dụng mẫu đó ở các tick sau. Mẫu còn chờ khi đóng episode chỉ thuộc bản ghi nguồn nếu recorder lưu riêng.

Định dạng `narrow_nav_rgbd_npz_v2` lưu cặp RGB–Depth clean gốc bằng NPZ nén Deflate lossless dưới `observations/`. Mỗi file chứa `rgb` kiểu uint8 `[480,640,3]` theo thứ tự RGB, `depth_mm` kiểu uint16 `[480,640]`, `depth_unit_m=0.001` và `valid_mask` bool cùng shape Depth. Giá trị 0 biểu thị Depth invalid với mask false. Độ sâu runtime theo mét được làm tròn đến mm khi ghi. Mỗi cặp chia sẻ `sample_index`, `capture_time_ns`, `available_time_ns` trên đồng hồ mô phỏng và ghi `frame_id=depth_optical`, `rgb_frame_id=rgb_optical`. Camera giữ nguyên lưới rectified của từng ảnh.

Mỗi sample index được lưu một lần theo biên capture, kể cả khi thời điểm công bố nằm sau terminal. `captured_depth_indices` trong JSONL truy mẫu nguồn, còn `new_depth_indices` và `sensors` đánh dấu công bố nhân quả. Manifest lưu `rgb_stream`, `rgbd_encoding`, nhịp thu, nội chuẩn hai camera, baseline, ngoại chuẩn RGB → Depth trong `depth_stream.profile`, phép biến đổi Depth → robot base, model version `d435i_native_rgbd_clean_v1` và provenance. Kênh `ground_truth/` giữ Depth tham chiếu theo cùng sample index/capture time, với mask hit của renderer biểu diễn được bằng uint16 mm. Recorder công bố run bằng một lần đổi tên thư mục staging và có thể công bố prefix hợp lệ cùng trạng thái failed. [Chi tiết định dạng và lệnh](../MUJOCO_D435I_DEPTH.md#dataset-tái-lập-và-báo-cáo)

Các stream RGB–Depth, LiDAR, IMU và encoder của runtime clean không có RNG. Manifest ghi `seed`, `seed_scope` và `rng` là `null` cho các stream này. Dùng cấu hình đã resolve và model version để phân biệt dữ liệu lịch sử từng có nhiễu.

Công cụ đọc Depth và báo cáo tiếp tục hỗ trợ `narrow_nav_depth_npz_v1`. `read_recorded_rgbd` đọc cặp nguồn dùng cho downstream. Cấu hình ảnh `256×256` là một lựa chọn phía training. [Cấu hình tùy chọn](../../configs/dataset/rgbd_preprocessing_v1.yaml)

### Archive raw đa cảm biến

Manifest `raw_episode_schema_version=1` khai báo `raw_streams`, `scene_path` và `capture_visibility_path`. `storage_format` của cặp RGB–Depth tiếp tục là `narrow_nav_rgbd_npz_v2`.

| Kênh | Hợp đồng |
| --- | --- |
| `observations/{lidar,imu,wheel_encoder,odometry}.jsonl` | Một dòng theo thứ tự capture với `schema_version`, `episode_id`, sensor ID, source, frame ID, index, capture/available times (ns), status/reason và payload gốc gồm shape, values, mask. Giữ mỗi mẫu kể cả khi công bố sau terminal. |
| `observations.jsonl` | Slot mới nhất tại biên control. `captured_sample_indices` và `new_sample_indices` lần lượt nối capture với công bố nhân quả cho từng stream. Hai khóa Depth cũ tiếp tục khả dụng. RGB dùng index của Depth. |
| `scene.json` | Pose spawn danh định, đích robot trong `world` (m và rad) và bản đồ tĩnh gồm đa giác floor/solid của hình học đã resolve, giữ ID vật cản và cận xấp xỉ hình chiếu nếu có. Đích của từng người nằm trong GT. |
| `ground_truth/capture_visibility.jsonl` | Một dòng trên mỗi mốc physics có capture exteroception, gồm timestamp, physics tick, snapshot robot/người và `sensor_visibility` chỉ cho các stream chụp tại mốc đó. Mỗi mục RGB, Depth, LiDAR có frame, index, cờ và lý do theo danh sách `human_ids` động của episode. RGB dùng hình học frustum/line of sight, Depth và LiDAR dùng thêm số đo tham chiếu. Đây là visibility xấp xỉ theo điểm thăm dò, không phải segmentation. Visibility người không áp dụng cho IMU, encoder và odometry. |
| `ground_truth/actor_profiles.json` | Tùy chọn khi backend người đang chạy và có profile cooperation. Giữ metadata nguồn cho M3. |
| `actions.jsonl`, `ground_truth.jsonl` | Lịch sử requested/limited theo khoảng control và executed cùng GT trong kênh kiểm định. |

Tầng training chọn representation, nguồn feature, lưới thời gian, chiều tensor, mask và mục tiêu bằng ablation. D6/D16, Human Tracks, Pointgoal, Static Map và Visibility Mask được dựng downstream. Các visibility GT dành cho nhãn/QA. Nếu dùng visibility làm input, tạo nó từ dữ liệu quan sát được ở mốc suy luận. M1–M3 là mục tiêu trọng tâm; Future Depth và Future Robot Trajectory được chọn riêng. [Loader stream số](../../src/narrow_nav/dataset/raw_episode.py) · [Giao thức training](../tasks/dataset/TASK_09_12.md)

Tách kênh quan sát, lệnh `requested/limited` và kênh kiểm định gồm ground truth, `executed`, tiếp xúc. Đánh giá hoặc tạo nhãn có thể join bằng episode ID và tick. Reader cho suy luận chỉ lấy dữ liệu có quyền và có thời điểm sẵn sàng không muộn hơn tick quyết định. Tách split theo episode và nhóm scenario/seed đã khai báo trước khi tạo cửa sổ thời gian để tránh chia sẻ các đoạn chồng lấn giữa tập.

TASK 09.12 dựng cửa sổ World Model từ các kênh giữ nhịp gốc. Lưới 10 Hz là profile tham chiếu để thử nghiệm, đồng nhất Prediction Horizon giữa Simulation, MPPI, MPPI Trace Recorder và World Model tại **`3,0 s` (`H = 30`, `dt = 0,10 s`)** và **không sử dụng cơ chế nối dài chuỗi hành động**. Manifest của recorder lưu `prediction_horizon` (`horizon_steps = 30`, `dt_ns = 100_000_000`, `duration_s = 3,0`). Các episode và nhánh robot từ cùng trạng thái gốc dùng chung một split. Chuỗi lệnh ứng viên dùng làm input phải có sẵn tại mốc quyết định. Chuyển động robot và người đo được sau mốc đó thuộc kênh nhãn hoặc kiểm định. [Luồng dữ liệu](../architecture/02_DATA_FLOW.md)

#### Nhãn M1 quỹ đạo người (`D09`)

Mỗi nhánh thực thi ghi `future_10hz.m1_human_trajectory_target` trong kênh GT (`channel = ground_truth_only`, `inference_feature = false`), `target_id = m1_cumulative_delta_vel_v1`. Lịch sử `[t_k − 2 s, t_k]` chỉ là input.

| Trường | Shape | Nội dung |
| --- | --- | --- |
| `values` | `[30, N_max, 4]` float64 | Cột `(dx_m, dy_m, vx_mps, vy_mps)` của bước `k = 1..30`. `(dx, dy) = p(t_k + k·0,1 s) − p(t_k)` tích lũy từ vị trí người tại anchor. `(vx, vy)` là vận tốc GT. Cả hai xoay vào `anchor_robot_base` (khung robot cố định tại anchor). Ô không hợp lệ là `NaN` |
| `mask` | `[30, N_max]` bool | Người có mặt tại anchor và tại bước `k`, và bước `k` trước terminal |
| `human_actor_ids` | `N_max` | Roster đệm cố định, cùng thứ tự với `future_human_states_10hz` |
| `anchor_robot_pose_world` | `[3]` | `(x, y, yaw)` robot tại anchor, định nghĩa khung `anchor_robot_base` |

Cùng nhánh còn lưu `anchor_human_states_world [N_max, 4]` và `anchor_human_valid_mask [N_max]` để tái lập nhãn. `build_action_conditioned_label_record` chuyển tiếp nhãn và từ chối nhánh thiếu nhãn. ADE/FDE dùng trực tiếp `(dx, dy)`. Khối `m1_target` trong [gt_primitives_v1.yaml](../../configs/dataset/gt_primitives_v1.yaml) khóa quy ước này. [Mã](../../src/narrow_nav/dataset/m1_targets.py) · [Quyết định D09](../research/RESEARCHER_DECISION_REGISTER.md#d09--m1-human-trajectory-target)

Profile kiểm định người xuất GT trên các mốc nguyên 100 ms từ snapshot hợp lệ, giữ nhịp physics, điều khiển và contact gốc. Khi dùng TTC footprint, tại mốc đo dùng vị trí tương đối `p` (m) và vận tốc tương đối `v` (m/s) trong `world`. TTC là thời gian không âm nhỏ nhất `t` thỏa `‖p + v t‖ ≤ r_a + r_b`, bằng 0 nếu đã giao lấn hoặc chạm và vô cực về mặt toán học nếu hai footprint không gặp nhau theo mô hình vận tốc hằng. Jerk là đạo hàm gia tốc theo thời gian, đơn vị m/s³. Tầng evaluation phải công bố cửa sổ đo, quy tắc sai phân và cách biểu diễn TTC vô cực khi ghi file. Các định nghĩa này không thêm trường v1. [Metric benchmark](../benchmarks/METRICS_AND_THRESHOLDS.md)

## Kết thúc và lỗi

| `status` | Quy tắc |
| --- | --- |
| `terminated` | Điều kiện kết thúc của nhiệm vụ xảy ra, ví dụ đạt đích hoặc va chạm được cấu hình là điều kiện dừng. Step cuối có `terminated = true`, `truncated = false`. |
| `truncated` | Dừng ở giới hạn ngoại sinh đã cấu hình, ví dụ hết ngân sách tick. Step cuối có `terminated = false`, `truncated = true`. Khi cùng tick thỏa điều kiện nhiệm vụ, ưu tiên `terminated`. Thứ tự các lý do trong cùng nhóm do protocol cấu hình và ghi trong manifest. |
| `failed` | Reset, callback, tiến vật lý, kiểm dữ liệu hoặc ghi kết quả thất bại. Giữ prefix hợp lệ, không tạo step giả hoặc cờ kết thúc nhiệm vụ. Lỗi reset có thể tạo manifest mà không có bản ghi reset. |

Hai cờ kết thúc đều false ở step thường. Một episode đang mở chưa phải kết quả hoàn tất. Tick chỉ thuộc prefix hợp lệ khi các kênh của nó đã được công bố đồng bộ. Step mang cờ kết thúc và manifest tương ứng được công bố cùng nhau. Nếu không thể hoàn tất lần ghi cuối, lần thử chưa hoàn tất hoặc được ghi nhận là failed nếu có thể lưu trạng thái lỗi. Dừng khi kết thúc hoặc lỗi. Reset tiếp theo luôn tạo episode ID mới, kể cả khi lặp lại scenario và seed.

Kiểm các bất biến frame, ID, shape và thời gian theo [schema state/action](STATE_AND_ACTION_SCHEMA.md). Giao thức so sánh dùng [kiểm định mô phỏng](../protocols/SIMULATION_VALIDATION_PROTOCOL.md) để xử lý episode lỗi hoặc chưa hoàn tất.

## Hợp đồng vận hành dự kiến trong TASK 09

Phần này quy định các bất biến cho master plan và công bố dữ liệu của các task sau. Hợp đồng runtime v1 ở trên vẫn dùng `episode_id = <run_id>:<episode_ordinal>` cho một lần reset. Các khái niệm dưới đây thuộc lớp orchestration. [COMMON_CONTRACT](../tasks/dataset/COMMON_CONTRACT.md) · [Audit TASK 09.00](../reports/dataset/TASK_09_00_REPORT.md)

| Khái niệm | Bất biến cần kiểm |
| --- | --- |
| Planned ID (logical episode) | Một vị trí trong master plan, có logical index bắt đầu từ 1, ID ổn định, seed và stream seeds, fingerprint cấu hình đã resolve, nhóm/split và định danh branch đã khóa. Chạy lại hoặc đổi worker, nền tảng, batch size hay thứ tự thực thi đều giữ định danh và các giá trị đã khóa. TASK 09.01 sở hữu quy tắc sinh ID và phiên bản generator. |
| Attempt ID | Định danh riêng cho mỗi lần thực thi một planned ID. Mỗi lần thử giữ liên kết với planned ID, `episode_id` của runtime nếu reset cấp được, provenance môi trường, kết quả nhiệm vụ và trạng thái kiểm dữ liệu. Retry cùng plan/seed tạo attempt mới. Episode hợp lệ về dữ liệu có thể mang outcome nhiệm vụ thất bại. |
| Plan bất biến | Mỗi snapshot khóa membership, thứ tự, cấu hình và split. Mở rộng công bố snapshot mới theo append-only hoặc tái sinh tất định giữ nguyên prefix. Kiểm cấu hình, seed, split và fingerprint của các record cũ trước khi nhận phần bổ sung. |
| Release bất biến | Snapshot tham chiếu plan đã khóa và profile runtime tương thích, tập planned ID và bản ghi canonical đã nghiệm thu, content checksum, split và phiên bản dẫn xuất. Chỉ công bố `COMPLETED` sau khi ghi dữ liệu bền vững và đọc lại để xác minh. Resume chỉ chạy mục thiếu hoặc chưa hợp lệ theo plan/seed cũ. Nếu cần sửa lỗi hoặc thêm dữ liệu, công bố snapshot mới có provenance. |
| Local và Colab | Dùng cùng plan, release tương thích và cấu hình đã khóa. Phân công range hoặc family không giao nhau, chạy từng môi trường trên scratch riêng và công bố shard/manifest bất biến. Coordinator có một writer hợp nhất và xác minh. Bản trùng khớp đầy đủ được đối soát như một bản ghi. Xung đột ID, config hoặc checksum được cách ly để kiểm. |

Kiểm fixture native theo profile nền tảng và tiêu chí tương thích đã duyệt. Đối chiếu ID, membership, cấu hình và schema theo giá trị đã khóa, xác minh byte/checksum của artifact tại nơi lưu, và so dữ liệu vật lý/cảm biến giữa các nền tảng theo tolerance đã duyệt. Khi môi trường chưa đạt gate, chỉ thu ở profile đã được duyệt. Checkpoint, batch và số lượng thu là cấu hình do researcher cấp. [Cổng native 09.00E](../tasks/dataset/TASK_09_00E.md) · [Thu tăng dần 09.11B](../tasks/dataset/TASK_09_11B.md) · [Colab 09.11C](../tasks/dataset/TASK_09_11C.md)

### Catalog và plan P1 của TASK 09.01

Catalog lưu hình học world XY, kích thước footprint đã đo và chứng cứ QA theo case/layout. Mỗi record plan giữ chỉ số từ 1, planned ID, seed và scope, split, family/branch, cấu hình đã resolve và SHA-256. Giữ trọn family khi xuất snapshot. Kích thước yêu cầu cắt qua family được làm tròn lên và header ghi cả hai kích thước. `inspect` kiểm record theo catalog đóng băng và từ chối execution key trùng. `attempt_key` nối planned ID với episode ID runtime sau khi so seed/config. Tọa độ, path và feasibility witness trong catalog thuộc kiểm định offline. [Báo cáo TASK 09.01](../reports/dataset/TASK_09_01_REPORT.md)
