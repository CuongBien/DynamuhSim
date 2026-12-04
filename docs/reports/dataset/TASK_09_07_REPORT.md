# TASK 09.07 · Fair MPPI Baseline & Physical Interaction Fixtures (P2.2 / P2.3 / P4)

> **Cập nhật cảm biến clean ngày 2026-12-04.** D17 giữ dead-reckoning, nhưng mọi profile mô phỏng hiện dùng dữ liệu cảm biến clean. Các số dư 0,33–0,44 m và mốc 0,30 m bên dưới thuộc lượt kiểm thử cũ có trượt tổng hợp. Chúng không phải kết quả đánh giá MPPI với cấu hình clean và ngưỡng P5 hiện hành. [Quyết định mô phỏng clean](../../research/RESEARCHER_DECISION_REGISTER.md#cảm-biến-clean-và-dead-reckoning)

## Kết luận

**`PASS` cho cổng Local của TASK 09.07 (cổng Colab vẫn `NOT_EXECUTED_ON_COLAB`; cấu hình baseline `mppi_baseline_v1.yaml` được đóng băng ở trạng thái `PROVISIONAL_LOCAL` cho pilot và ghi riêng trong hồ sơ quyết định researcher).** Đã triển khai hoàn chỉnh bộ điều khiển **Mecanum MPPI baseline không World Model** tại `src/narrow_nav/navigation/` tuân thủ nghiêm ngặt phạm vi `D17`, ranh giới chống rò rỉ GT của TASK 09.06 và sẵn sàng hook dữ liệu P2.3 cho TASK 09.08:

1. **Kiến trúc `src/narrow_nav/navigation/` độc lập engine & không đọc GT:**
   - **Đường tham chiếu tĩnh (`reference_path.py`):** Dựng duy nhất một lần lúc khởi tạo nhiệm vụ từ đa giác tĩnh được phép công bố (`WorldCollision` tường + sàn, không chứa người động) qua `centre_space`/`shortest_path`, chuyển sang frame `odom` tại pose reset (`build_static_reference_path_odom`) và trích cửa sổ cục bộ `L = 16` điểm (`extract_local_reference`). Bảo toàn tuyệt đối `allow_pocket_search = false` (không rẽ vào hốc nhường đường).
   - **Local Costmap thuần quan sát (`costmap.py`):** `LocalCostmapBuilder` xây lưới `64×64` (`0,075 m/ô`, phủ `4,8 × 4,8 m` quanh `robot_base`) hoàn toàn từ cảm biến onboard trong `PolicyObservationView` (`obs_lidar`, `obs_depth` cắt theo dải chiều cao vật cản `[0,14; 1,35] m`, và `obs_human_tracks` tùy chọn) với kernel nở biên cứng `r_hard = 0,230 m` và biên mềm `0,34 m`.
   - **Bộ tối ưu hóa Mecanum MPPI vectorized & Safety Shield (`mppi.py`, `config.py`):**
     - Định nghĩa rành mạch giao diện chân trời độc lập: `control_dt = 0,05 s` (`20 Hz`), `model_dt = 0,10 s` (`10 Hz`), `H = 20` bước (`2,0 s`, tách biệt rõ khỏi WM `30` bước / `3,0 s`), `B = 128` quỹ đạo ứng viên, `C = 7` critic có tên cố định (`goal_progress`, `path_tracking`, `heading_alignment`, `obstacle_cost`, `dynamic_human_cost`, `smoothness`, `wait_progress`), `num_iterations = 1`, `temperature = 0,55`, cùng `risk_map_hook` dự phòng cho đối chứng WM công bằng sau này.
     - Ép cứng mọi giới hạn vật lý Mecanum (`min_vx = 0,0 m/s` không lùi chủ động, `max_vx = 0,60 m/s`, `|vy| <= 0,45 m/s`, `hypot(vx, vy) <= 0,60 m/s`, `|wz| <= 1,80 rad/s`, giới hạn tốc độ 4 bánh `32,0 rad/s`, gia tốc tuyến tính `1,5 m/s²` và góc `3,0 rad/s²`).
     - Bổ sung **Swept-Corridor Safety Shield** thuần cảm biến (kiểm tra tính khả thi của mean tối ưu, quét hành lang dịch chuyển trực tiếp từ tia `obs_lidar` để không kích hoạt nhầm lên cạnh cửa song song, kiểm tra khoảng cách dự báo tới `obs_human_tracks`, fallback dừng an toàn khi thiếu `odometry`/`lidar` hoặc quá deadline `45 ms`) và khớp lệnh cuối qua `DriveProfile.limit()`.
     - Mỗi chu kỳ lập kế hoạch trả `MPPIPlanResult` chứa đầy đủ payload của **21 trường P2.3** cùng `action_feasibility_mask [B]` thuần quan sát (`P2.2.09`) sẵn sàng nối vào trace recorder ở TASK 09.08.
2. **Kiểm chứng trên 10 bài test native `T01–T10` & hồi quy toàn repository:**
   - Đạt **10/10 bài test `T01–T10`** trên MuJoCo native (`74,32 s`) với **`0` va chạm (`robot_wall` và `robot_human`)** trên tất cả fixture (`empty`, `static_obstacle`, `FA`, `ND`, `infeasible_0.90m`, `IN`, `BC`, `OT`, `MG`), độ trễ lập kế hoạch **`mean = 3,87 ms`, `P95 = 4,28 ms`** (`< 50 ms` chu kỳ điều khiển).
   - Hồi quy toàn repository trên native runtime đạt **`425 passed, 4 skipped, 0 failed`** (`561,83 s`), `.venv/bin/ruff check .` đạt `0` lỗi, `git diff --check` đạt `0` lỗi, và `verify_release.py` 08F `PASS`. [Đặc tả TASK 09.07](../../tasks/dataset/TASK_09_07.md) · [Hợp đồng chung](../../tasks/dataset/COMMON_CONTRACT.md) · [Ma trận P1–P5](../../schemas/EPISODE_IMPLEMENTATION_MATRIX.md) · [Hồ sơ quyết định researcher](../../research/RESEARCHER_DECISION_REGISTER.md)

---

## Kiểm tra đầu vào (Entry Gate) và nguồn gốc (Provenance)

| Hạng mục | Kết quả xác minh |
| --- | --- |
| Entry Gate | Kế thừa TASK 09.01 (`PASS` Local), TASK 09.04 (`PASS` Local), TASK 09.05 (`PASS` Local) và TASK 09.06 (`PASS` Local — `CausalSensorSynchronizer`, `SensorCalibrationBundle`, `SensorHumanTracker`, `PolicyObservationReader`/`PolicyObservationView`). |
| Repository & Git | Nhánh `mujoco`, HEAD `bf721d926b5ea53b347d0582bb129f7a2118037b`, working tree `git_dirty=true` (bảo toàn toàn bộ thay đổi hiện có, artifact 08F và DOCX chuẩn). |
| Nguồn chuẩn | `docs/research/PBL6_DATASET_SPECIFICATION.docx` (SHA-256 `d998beb2dab042ba4acaa20962d550f82cb525d8f3c23ec602375caa31c44d64`), P2.2 STT 6–9 (`cmd_requested`, `cmd_filtered`, `selected_control_sequence`, `action_feasibility_mask`), P2.3 (21 trường MPPI), P4 (`MPPI feedback robot`), P5.01 (`d < 0,30 m`) và quyết định `D17`. |
| Môi trường Local native | `/tmp/narrow_nav_0900/native/bin/python`: CPython 3.12.3, Linux x86_64, MuJoCo 4.0.0, JuPedSim `1.4.2+task04u`, Python-RVO2, Shapely `2.1.2`, pytest `9.2.0`, `MUJOCO_GL=egl`. |
| Fingerprint cấu hình đóng băng | `configs/navigation/mppi_baseline_v1.yaml` SHA-256 `e81842645b146ff04472bf611860a2a647a4e2e4e265ec301f5184d34f2ca5d7`. |

---

## Thiết kế kỹ thuật và thay đổi tệp/symbol

| Tệp | Thay đổi chính |
| --- | --- |
| [configs/navigation/mppi_baseline_v1.yaml](../../../configs/navigation/mppi_baseline_v1.yaml) | Cấu hình baseline MPPI đóng băng cho pilot (`H=20 @ model_dt=0,10 s`, `control_dt=0,05 s`, `B=128`, `C=7`, `temperature=0,55`, `min_vx_mps=0,0`, `allow_reverse_recovery=false`, `allow_pocket_search=false`, local costmap `64×64`, trọng số critic và ngưỡng safety shield). |
| [src/narrow_nav/navigation/config.py](../../../src/narrow_nav/navigation/config.py) | `CRITIC_NAMES`, `MPPIBaselineConfig`, `load_mppi_baseline_config()` (tính SHA-256 cấu hình, từ chối bật reverse recovery / pocket search / `min_vx < 0`), `to_drive_profile()` và `horizon_interface_dict()`. |
| [src/narrow_nav/navigation/costmap.py](../../../src/narrow_nav/navigation/costmap.py) | `LocalCostmap`, `LocalCostmapBuilder` (dựng grid `64×64` trong `robot_base` thuần từ `obs_lidar`, `obs_depth` và `obs_human_tracks` trong `PolicyObservationView`) và `sample_costmap_points()` vectorized. |
| [src/narrow_nav/navigation/reference_path.py](../../../src/narrow_nav/navigation/reference_path.py) | `ReferencePathOdom`, `build_static_reference_path_odom()` (dựng đường đi tĩnh từ `WorldCollision` tường+sàn lúc reset không tìm hốc, quy đổi sang `odom`) và `extract_local_reference()` (`L=16` điểm). |
| [src/narrow_nav/navigation/mppi.py](../../../src/narrow_nav/navigation/mppi.py) | `project_mecanum_controls()`, `rollout_mecanum_odom()` (RK2 vectorized), `MPPIPlanResult` (đủ hook 21 trường P2.3 + `action_feasibility_mask`) và `MPPIBaselineController` (sampler `PCG64`, 7 critics + `risk_map_hook`, swept-corridor safety shield, fallback thiếu cảm biến / quá deadline). |
| [src/narrow_nav/navigation/\_\_init\_\_.py](../../../src/narrow_nav/navigation/__init__.py) | Công bố API gói `narrow_nav.navigation` (không import `mujoco` hoặc `GroundTruthState`). |
| [tests/simulation/test_mppi_baseline_09_07.py](../../../tests/simulation/test_mppi_baseline_09_07.py) | Bộ 10 bài test native `T01–T10` kèm lưu bằng chứng JSON & native trace tại `runs/task_09_07_local/evidence/`. |

---

## Kết quả kiểm thử T01–T10 và hồi quy toàn repository

| Test | Trạng thái | Bằng chứng đo thực tế trên MuJoCo native |
| --- | --- | --- |
| **T01** · Tuyến trống (`empty_route`) | **PASS** | Hành lang thẳng trống `6,0 m` (`full_p22` cả Depth+LiDAR+Proprio): **`goal_reached`** sau `228` tick (`11,40 s`), `0` va chạm, `min_wall_clearance = 0,574 m`, `final_goal_dist = 0,299 m`, `P95 = 4,30 ms`. [t01_empty_route.json](../../../runs/task_09_07_local/evidence/t01_empty_route.json) |
| **T02** · Rollout Mecanum vs thực thi MuJoCo (`1,0 s`) | **PASS** | Sai số vị trí/góc sau `20` tick `50 ms`: chạy thẳng `forward`: **`0,0072 m` (`7,2 mm`) / `0,000 rad`**; dịch ngang `lateral_left`: **`0,0109 m` (`10,9 mm`) / `0,0007 rad`**; đi chéo kết hợp quay `diagonal_turn`: **`0,0116 m` (`11,6 mm`) / `0,0151 rad`**. [t02_mecanum_rollout_vs_exec.json](../../../runs/task_09_07_local/evidence/t02_mecanum_rollout_vs_exec.json) |
| **T03** · Vật cản tĩnh chắn giữa đường | **PASS** | Vật cản trụ đứng tại `(0,0; 0,0)` trong hành lang `2,1 m` (`full_p22`): MPPI né ngang mượt (`y_max = +0,741 m`, `max \|vy\| = 0,360 m/s`), **`goal_reached`** sau `223` tick (`11,15 s`), `0` va chạm, `min_human_clearance = 0,311 m`, `min_wall_clearance = 0,129 m`, `min_vx = 0,075 m/s` (không lùi). [t03_static_obstacle.json](../../../runs/task_09_07_local/evidence/t03_static_obstacle.json) |
| **T04** · FA rộng `2,1 m` né ngang qua người ORCA | **PASS** | Đối đầu người ORCA chủ động (`full_p22`): Mecanum dịch ngang sang phải (`y_min = -0,495 m`, `max \|vy\| = 0,400 m/s`), **`goal_reached`** sau `293` tick (`14,65 s`), `0` va chạm, `min_human_clearance = 0,218 m`, `min_wall_clearance = 0,375 m`, `min_vx = 0,013 m/s`. [t04_fa_lateral_pass.json](../../../runs/task_09_07_local/evidence/t04_fa_lateral_pass.json) |
| **T05** · ND cửa hẹp `1,0 m` chờ nhường rồi đi tiếp | **PASS** | `benchmark_doorway` (`w = 1,0 m`) với người ORCA đi qua cửa: robot nhường lệch sang `y = -0,665 m` ngoài cửa (`min_human_clearance = 0,373 m`), sau khi người rời cửa thì nhập trục qua cửa (`min_wall_clearance = 0,171 m`) và **`goal_reached`** sau `233` tick (`11,65 s`), `0` va chạm. [t05_nd_wait_resume.json](../../../runs/task_09_07_local/evidence/t05_nd_wait_resume.json) |
| **T06** · Ca vô nghiệm `0,90 m` dừng an toàn (không giả success) | **PASS** | Hành lang `0,90 m` bị người đứng chắn tâm `(0, 0)` (khe hai bên `0,20 m < 0,24 m` bề rộng robot): robot dừng an toàn tại `x = -0,783 m` (`min_human_clearance = 0,355 m`, `min_wall_clearance = 0,209 m`), **`0` va chạm**, **`end_reason = tick_cap_reached != goal_reached`**, `min_vx = 0,0 m/s` (không lùi), tốc độ cuối về `~0`. [t06_infeasible_safe_stop.json](../../../runs/task_09_07_local/evidence/t06_infeasible_safe_stop.json) |
| **T07** · Giao cắt động `IN`, góc khuất `BC`, bám đuôi `OT`, nhóm 3 người `MG` | **PASS** | Toàn bộ 4 kịch bản với người ORCA đều đạt **`0` va chạm** và `min_vx >= 0`: `IN` (`min_h = 0,593 m`, dừng ở `0,39 m` cách đích sau `8,0 m`), `BC` (vòng trọn góc khuất 90° tránh người xuất hiện bất ngờ, `min_h = 0,190 m`, dừng ở `0,44 m` cách đích sau `10,0 m`), `OT` (`min_h = 0,854 m`, bám sau người chậm `0,45 m/s`), `MG` (`min_h = 0,279 m`, đi xuyên qua nhóm 3 người). [t07_dynamic_crossing_occlusion_ot_mg.json](../../../runs/task_09_07_local/evidence/t07_dynamic_crossing_occlusion_ot_mg.json) |
| **T08** · Ràng buộc hành động & chống rò GT | **PASS** | Khóa cấu hình từ chối `allow_reverse_recovery=True`, `allow_pocket_search=True`, `min_vx_mps < 0`. AST kiểm toàn bộ `src/narrow_nav/navigation/*.py` có **`0` import `mujoco` hoặc `GroundTruthState`**. Tiêm trực tiếp `GroundTruthState` vào `plan()` bị chặn bằng `ContractError`. Trên `30` tick chạy thực: `min_vx = 0,075 >= 0`, `max_wheel = 16,47 <= 32,0 rad/s`, `max_lin_accel = 1,50 <= 1,50 m/s²`, `max_ang_accel = 2,64 <= 3,00 rad/s²`. [t08_constraints_and_no_gt.json](../../../runs/task_09_07_local/evidence/t08_constraints_and_no_gt.json) |
| **T09** · Tính tái lập của sampler `PCG64` | **PASS** | Cùng seed `424242` tái lập **khớp từng bit** toàn bộ `sampled_controls [128, 20, 3]`, `sampled_trajectories`, `candidate_costs`, `cost_components [128, 7]`, `candidate_weights`, `optimized_controls` và `cmd_filtered`; đổi seed `999999` cho tập mẫu khác biệt. [t09_reproducible_sampler.json](../../../runs/task_09_07_local/evidence/t09_reproducible_sampler.json) |
| **T10** · Độ trễ P95, fallback & tách chân trời | **PASS** | Hồ sơ `80` tick với `full_p22`: **`mean = 3,87 ms`, `P50 = 3,84 ms`, `P95 = 4,28 ms`, `max = 4,55 ms`** (vượt xa ngưỡng `45 ms` / chu kỳ `50 ms`, biên an toàn `> 11×` trên CPU). Kiểm fallback thiếu `odometry`/`lidar` → `status="fallback", safety_override=True, cmd=(0,0,0)`; kiểm quá deadline `0,0001 ms` → `status="fallback", reason="planning_deadline_exceeded"`. Khóa ranh giới `H=20 @ 0,10 s (2,0 s) != control_dt=0,05 s != WM 30 (3,0 s)`. [t10_latency_fallback_profile.json](../../../runs/task_09_07_local/evidence/t10_latency_fallback_profile.json) |
| **Hồi quy toàn repo & 08F** | **PASS** | Toàn repository native: **`425 passed, 4 skipped, 0 failed`** (`561,83 s`, 4 test skip là test phụ thuộc Colab/nền tảng vốn có). `.venv/bin/ruff check .`: `All checks passed!` (`0` lỗi). `git diff --check`: `0` lỗi. `verify_release.py` 08F: **`PASS`** (`900` unique slots, `9.474` checksums, `9` matched replays). |

### Lệnh tái lập thực tế

```bash
native=/tmp/narrow_nav_0900/native/bin/python
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
  "$native" -m pytest -v tests/simulation/test_mppi_baseline_09_07.py
.venv/bin/ruff check .
git diff --check
"$native" scripts/benchmarks/verify_release.py --root . runs/task_08f/release_manifest.json
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
  "$native" -m pytest -q
```

---

## Giới hạn, quyết định provisional và bàn giao

- **Giới hạn kỹ thuật thực tế đã đo định lượng (không che giấu hay gian lận bằng GT):**
  1. **Trôi dạt dead-reckoning odometry trên hành trình dài `> 7 m`:** Do `MPPIBaselineController` chỉ sử dụng `obs_odometry` thuần cảm biến (có độ trượt bánh `2–5%` theo TASK 09.05 và chưa có định vị LiDAR SLAM/AMCL), sai số tích lũy dọc trục đạt `~4%` chiều dài chặng (`~0,25–0,29 m` trên chặng `6,0–6,5 m`, đạt `goal_reached` dưới dung sai `0,30 m` của P5.01; và `~0,33–0,44 m` trên các chặng dài `7,5–10,0 m` như `IN`, `BC`, `OT`, `MG`, khiến robot dừng êm khi tọa độ `odom` đạt đích dù còn cách đích `world` `0,33–0,44 m`). Vấn đề này được ghi minh bạch vào [RESEARCHER_DECISION_REGISTER.md](../../research/RESEARCHER_DECISION_REGISTER.md) để researcher chọn giữa giữ dead-reckoning thuần hay bổ sung định vị scan-matching/AMCL trước thu production.
  2. **Không có World Model, không tìm hốc nhường đường, không lùi chủ động (`D17`):** Trong hành lang siêu hẹp `0,90 m` bị chắn hoàn toàn (`T06`), baseline dừng an toàn trước vật cản mà không lùi và không tự tạo success.
  3. **Cổng Colab:** Vẫn ở trạng thái `NOT_EXECUTED_ON_COLAB` (theo dõi tại `D19`).
- **Quyết định provisional (`PROVISIONAL_LOCAL`):**
  - Bộ tham số [mppi_baseline_v1.yaml](../../../configs/navigation/mppi_baseline_v1.yaml) (`H=20 @ 0,10 s`, `B=128`, `C=7`, `temperature=0,55`, `LocalCostmap 64×64`, swept-corridor shield) được đóng băng làm baseline công bằng dùng chung khi tích hợp Risk Map từ World Model về sau (`risk_map_hook`).
- **Bàn giao cho TASK 09.08:** `MPPIBaselineController.plan()` đã xuất đầy đủ `MPPIPlanResult` với đủ 21 trường P2.3, `action_feasibility_mask [B]`, `cmd_requested`/`cmd_filtered`, `safety_override`/`safety_override_reason` và `planning_time_ms` để TASK 09.08 xây dựng tầng ghi/kiểm hợp đồng trace bền vững và liên kết plan-to-apply.
- **Trạng thái kết thúc:** **`PASS`** (cổng Local; sẵn sàng bàn giao cho **TASK 09.08**).

## Kiểm lại tuyến thẳng với profile clean ngày 2026-12-04

Kiểm thử `test_t01_empty_route_navigation` trên `full_p22` trả `goal_reached`, 0 va chạm và khoảng cách cuối `0,3139 m`. Chạy lại cùng harness trên `corridor_090`, từ `(-13, 0)` tới `(-3, 0)`, với `scenarios.humans=[]`, episode seed `90701`, MPPI seed `101` và ngân sách 500 tick. Kết quả là `goal_reached` ở tick 358, 0 va chạm, khoảng cách cuối `0,3243 m` theo ngưỡng P5 `0,33154018 m` và lệch ngang tuyệt đối tối đa `0,0297 m`. Các ca này kiểm hành lang trống, còn IN/BC/OT/MG là các fixture riêng.

Shapely `2.2.0` dùng phiên bản trong lockfile. Extra `navigation` khai báo trực tiếp dependency dựng đường tham chiếu của MPPI.

```bash
env -u DISPLAY -u WAYLAND_DISPLAY PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl \
  .venv/bin/python -m pytest -q -rs -p no:cacheprovider \
  tests/simulation/test_mppi_baseline_09_07.py::test_t01_empty_route_navigation
```

Phép chạy thẳng độc lập bằng lệnh tiến `0,55 m/s` trên `full_p22_vga` kết thúc tại tick 368 và cách đích 10 m khoảng `0,0880 m`. Ca này kiểm motion và capture clean với ngưỡng `0,10 m` của smoke.

```bash
env -u DISPLAY -u WAYLAND_DISPLAY PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl \
  .venv/bin/python -m narrow_nav.simulation.smoke --ticks 480 --vx 0.55 \
  robots=mecanum_robot sensors=full_p22_vga worlds=corridor_090 scenarios=corridor_090 \
  'simulation.observation_sensors=[depth,lidar,imu,wheel_encoder,odometry]' \
  'scenarios.humans=[]' 'scenarios.robot.goal=[-3.0,0.0]' experiments.duration_ns=25000000000
```
