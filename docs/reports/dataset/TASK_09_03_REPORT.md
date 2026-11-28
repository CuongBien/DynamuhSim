# TASK 09.03 · Ground Truth và Label Primitives (P2.1)

## Kết luận

**`READY_WITH_LIMITATIONS` (đạt toàn bộ Exit Gate phần độc lập của TASK 09.03 trên cổng Local; ghi rõ các kênh đang chờ dependency 09.04/09.05/09.06/09.10/09.12 theo đúng Exit Gate).** Đã triển khai tầng trích xuất Ground Truth P2.1 thống nhất (`src/narrow_nav/dataset/ground_truth.py`) kế thừa `core/states.py`, `state_extractor.py`, `collision_monitor.py`, `entity_registry.py` và `dataset/cooperation.py`, khóa cấu hình `gt_primitives_v1` (BEV nhị phân `80×80`, độ phân giải `0,075 m/ô`, miền `6×6 m` theo D10 provisional, tách lớp static/dynamic phục vụ QA, hỗ trợ phép biến đổi cố định theo `anchor_pose`), xây dựng oracle tính khả thi hành động GT, lưu tiếp xúc từng substep 2 ms và cờ tương tác, tách biệt tuyệt đối `human_visibility_mask` khỏi `human_valid_mask` và kiểm chứng 11/11 test (3 unit + 8 native T01–T08) với `0` lỗi và `0` rò rỉ GT sang kênh suy luận. Không điền số 0 giả cho bất kỳ kênh nào còn thiếu nguồn (`lidar`/`imu`/`odometry`/`encoder` clean ref, visibility chưa hiệu chuẩn, deadlock online, future window). Không phát hành dataset trước khi hoàn tất các task phụ thuộc. [Đặc tả TASK 09.03](../../tasks/dataset/TASK_09_03.md) · [Hợp đồng chung](../../tasks/dataset/COMMON_CONTRACT.md) · [Báo cáo 09.02](TASK_09_02_REPORT.md)

## Kiểm tra đầu vào (Entry Gate) và nguồn gốc (Provenance)

| Hạng mục | Kết quả xác minh |
| --- | --- |
| Entry Gate | Kế thừa TASK 09.00 (`PASS`, D09/D10 provisional), TASK 09.00E (`PASS_LOCAL`), TASK 09.01 (`PASS` cổng Local) và TASK 09.02 (`PASS` cổng Local — 365 passed, 4 skipped, 0 failed; `cooperation_v1` và `capability_matrix.json` đã nghiệm thu). |
| Repository & Git | Nhánh `mujoco`, HEAD `86b92707`, working tree `git_dirty=true` (mang thay đổi TASK 09.02 và TASK 09.03; bảo toàn mã nguồn cũ, artifact 08F, DOCX chuẩn). |
| Nguồn chuẩn | `docs/research/PBL6_DATASET_SPECIFICATION.docx` (SHA-256 `d998beb2dab042ba4acaa20962d550f82cb525d8f3c23ec602375caa31c44d64`), phần P2.1 (STT 1–13), P3 (M1/M2/M3) và D09/D10 trong `TASK_09_00_REPORT.md`. |
| Môi trường Local native | `/tmp/narrow_nav_0900/native/bin/python`: CPython 3.12.3, MuJoCo 4.0.0, JuPedSim `1.4.2+task04u`, Python-RVO2 `0.0.0`, Shapely `2.1.2`, pytest `9.2.0`. |

## Kiến trúc GT Primitives và xử lý kênh chờ phụ thuộc

- **Trạng thái robot & người (WP1):** Ghi đồng thời `gt_robot_pose_world` (`[x, y, yaw]` frame `world`), `gt_robot_vel_body_inst` (`[vx, vy, omega]` frame `robot_base`), `gt_robot_vel_world_inst` (`world`) và `robot_executed_twist_body` (trung bình dịch chuyển/dt; trả `null` với trạng thái `not_applicable_at_reset` ở tick 0). Roster người sắp xếp tăng dần theo `entity_id` với kích thước cố định `Nmax=6`, kèm `human_actor_ids`, `human_group_ids`, `human_valid_mask`, `gt_human_state [Nmax, 4]` (`x, y, vx, vy` trong `world`), `human_model_policy` (`motion_engine`, `behavior_profiles`, `reaction_class_gt` chỉ thuộc kênh GT), `human_desired_motion` (khả dụng trên ORCA, `unavailable` kèm `valid_mask=False` trên SFM/AVM/CSM V2) và ba tầng `requested`/`limited`/`executed`.
- **BEV Occupancy `[80, 80]` & Action Feasibility Oracle (WP2):** Dùng cấu hình `gt_primitives_v1` theo D10 (`80×80`, `0,075 m/ô`, `6×6 m`, gốc cục bộ `[-3,0; -3,0] m`, trục `(x_forward_m, y_left_m)` theo quy ước tâm ô `origin + (index + 0.5) * res`, raster hóa `cell_center_inside_collider`). Nhãn chính `gt_bev_occupancy` là lưới nhị phân `uint8` (`static_total | dynamic_human`); lớp phân tách `static_wall_occupancy`, `out_of_floor_mask`, `dynamic_human_occupancy` nằm riêng ở `qa_bev_layers` (không thêm head WM mới). Hỗ trợ khóa `anchor_pose` tùy ý (kể cả góc quay bất kỳ). `compute_action_feasibility_mask_gt` tích phân động học phẳng từng ứng viên `(B, H, 3)`, kiểm khoảng hở tường và người với biên `planning_margin_m=0,05 m`, gắn cờ `channel="ground_truth_only"`, `inference_input=False`.
- **Tiếp xúc substep, Visibility & Clean Sensor References (WP3–WP4):** Giữ trọn danh sách `substep_contacts` ở lưới 2 ms kèm `is_collision_wall`, `is_collision_human`, `has_transient_substep_contact`, khoảng hở mép–mép (`min_distance_to_human_edge_m`) và tâm–tâm (`min_distance_to_human_center_m`) tách bạch. Các kênh chưa có nguồn dùng trạng thái tường minh thay vì điền số 0 giả:
  - `human_visibility_mask`: trả `null` + `visibility_status="pending_sensor_calibration_09_06"` khi không truyền calibration; cung cấp hàm `compute_geometric_visibility_mask` (ray-wall + FOV + range) tách hẳn khỏi `human_valid_mask` để phối hợp với TASK 09.06.
  - `sensor_clean_reference`: `depth` đọc từ `CleanDepthFrame` khi cấu hình D435i; `lidar` (`pending_task_09_04`), `odometry`/`imu`/`encoder` (`pending_task_09_05`).
  - `is_deadlock`: `null` + `deadlock_status="deferred_to_task_09_10"`.
  - `future_tensors`: `null` + `status="offline_constructed_in_task_09_12"` (không giả lập tương lai tại tick hiện tại).

## Thay đổi tệp và symbol

| Tệp | Thay đổi chính |
| --- | --- |
| [configs/dataset/gt_primitives_v1.yaml](../../../configs/dataset/gt_primitives_v1.yaml) | Khóa thông số BEV 80×80 (D10), roster `Nmax=6`, feasibility margin và bảng trạng thái pending dependency. |
| [src/narrow_nav/dataset/ground_truth.py](../../../src/narrow_nav/dataset/ground_truth.py) | `load_gt_primitives_config`, `rasterize_gt_bev`, `compute_geometric_visibility_mask`, `compute_action_feasibility_mask_gt`, `extract_gt_tick`, `export_policy_observation_bundle`, `assert_policy_input_excludes_gt`. |
| [tests/dataset/test_gt_primitives_unit.py](../../../tests/dataset/test_gt_primitives_unit.py), [tests/dataset/test_gt_primitives_native.py](../../../tests/dataset/test_gt_primitives_native.py), [tests/dataset/conftest.py](../../../tests/dataset/conftest.py) | 3 test unit và 8 test native phủ đủ T01–T08, xuất bằng chứng JSON vào `runs/task_09_03_local/evidence/`. |

## Kết quả kiểm thử T01–T08

| Test | Trạng thái | Bằng chứng đo thực tế |
| --- | --- | --- |
| Unit (3 test) | **PASS** | BEV 80×80 và phép quay anchor +90°, oracle feasibility phân loại `safe`/`human_collision`/`wall_collision`, padding `Nmax=6`, trạng thái pending tường minh và guard chặn rò rỉ GT. |
| T01 · GT vs native pose/frame | **PASS** | Ở pose `yaw = 0,9438 rad` (robot quay + tiến + dịch ngang), `gt_robot_pose_world`, `gt_robot_vel_body_inst` và `gt_robot_vel_world_inst` khớp tuyệt đối `MuJoCo` native (`max_pose_err_m = 0,0`, sai số `< 1e-9`). [t01_gt_vs_native.json](../../../runs/task_09_03_local/evidence/t01_gt_vs_native.json) |
| T02 · Instantaneous vs executed velocity | **PASS** | Trong tick tăng tốc 50 ms từ trạng thái nghỉ trên SFM, vận tốc tức thời cuối tick (`0,0676 m/s`) lớn hơn vận tốc trung bình khoảng thực thi (`0,0533 m/s`, chênh `0,0143 m/s`), `sfm_desired_status = unavailable`. [t02_inst_vs_executed.json](../../../runs/task_09_03_local/evidence/t02_inst_vs_executed.json) |
| T03 · Actor ID, group & padding | **PASS** | Khớp ổn định giữa reset và step cho `N = 1, 2, 5` với `Nmax = 6`; bảo toàn `group_01` (`human_01`, `human_02`) trong `mg_small_group_w210`; các slot padding giữ 0 với `human_valid_mask = False`. [t03_actor_padding.json](../../../runs/task_09_03_local/evidence/t03_actor_padding.json) |
| T04 · Visibility occluded nhưng valid | **PASS** | Trên `bc_blind_corner_w150` tại `t=0`, người sau góc khuất có `human_valid_mask = True` nhưng `human_visibility_mask = False` (`occluded_by_wall`), lộ diện tại tick 99 (`4,95 s`); khi không cấp calibration trả `null` (`pending_sensor_calibration_09_06`). [t04_visibility_occluded_valid.json](../../../runs/task_09_03_local/evidence/t04_visibility_occluded_valid.json) |
| T05 · BEV wall/human & rotation transform | **PASS** | Lưới `80×80` `0,075 m/ô` trên `fa_head_on_w210`: lớp tường tĩnh khóa theo anchor khớp từng bit qua thời gian (`4.160` ô), đĩa người di chuyển từ `35` sang `34` ô, xoay anchor 45° vẫn bảo toàn raster người (`36` ô) và tường. [t05_bev_raster.json](../../../runs/task_09_03_local/evidence/t05_bev_raster.json) |
| T06 · Contact giữa các control tick | **PASS** | Robot dịch ngang chạm tường ở hành lang 0,90 m tạo 8 substep contacts trong tick 21 (`1.000 → 1.050 ms`), lần chạm đầu lúc `1.036 ms` (`has_transient_substep_contact=True`, `is_collision_wall=True`, `is_collision_human=False`). [t06_substep_contacts.json](../../../runs/task_09_03_local/evidence/t06_substep_contacts.json) |
| T07 · Feasibility oracle fixture | **PASS** | Trên `fa_head_on_w120` native, 4 ứng viên `(hold, retreat, advance_into_human, strafe_into_wall)` được phân loại chính xác `[True, True, False, False]` với lý do `[None, None, 'human_collision', 'wall_collision']` và khoảng hở định lượng. [t07_feasibility_oracle.json](../../../runs/task_09_03_local/evidence/t07_feasibility_oracle.json) |
| T08 · No GT input export | **PASS** | Kiểm 11 tick liên tiếp (reset + 10 step): `Observation` và `export_policy_observation_bundle` không chứa bất kỳ khóa GT/BEV/feasibility/H1–H3 nào; guard chặn lỗi ngay khi thử truyền kênh GT. [t08_no_gt_export.json](../../../runs/task_09_03_local/evidence/t08_no_gt_export.json) |

Tổng kết suite 09.03: **11 passed, 0 failed, 0 skipped** trong `9,56 s`; `ruff check` đạt 0 lỗi. Sau khi nối thêm TASK 09.04 (`sensor_clean_reference.lidar` đã khả dụng qua `clean_lidar_scans`), hồi quy toàn repository đạt **385 passed, 4 skipped, 0 failed** trong `372,44 s` và `verify_release.py` 08F đạt `PASS`. [Log pytest 09.03](../../../runs/task_09_03_local/gt_pytest.log) · [JUnit 09.03](../../../runs/task_09_03_local/gt_junit.xml) · [Full regression log](../../../runs/task_09_04_local/full_native_pytest.log)

### Lệnh tái lập thực tế

```bash
native=/tmp/narrow_nav_0900/native/bin/python
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY \
  NARROW_NAV_GT_TEST_EVIDENCE="$PWD/runs/task_09_03_local/evidence" \
  "$native" -m pytest -q -ra --junitxml=runs/task_09_03_local/gt_junit.xml \
  tests/dataset/test_gt_primitives_unit.py tests/dataset/test_gt_primitives_native.py
.venv/bin/ruff check src/narrow_nav/dataset/ground_truth.py \
  tests/dataset/test_gt_primitives_unit.py tests/dataset/test_gt_primitives_native.py
```

## Giới hạn, quyết định provisional và bàn giao

- **Quyết định provisional (`PROVISIONAL_LOCAL`):** Cấu hình BEV `80×80` `0,075 m/ô` `6×6 m`, trục `(x_forward_m, y_left_m)` và quy tắc `cell_center_inside_collider` kế thừa baseline D10 từ TASK 09.00; biên khả thi `planning_margin_m=0,05 m` kế thừa D01/09.01.
- **Kênh còn phụ thuộc (chưa phát hành dataset trước khi hoàn tất):**
  1. `human_visibility_mask` đầy đủ theo FOV + occlusion của cảm biến đã hiệu chuẩn → hoàn thiện tại **TASK 09.06**.
  2. `sensor_clean_reference.lidar` → hoàn thiện tại **TASK 09.04**; `odometry`/`imu`/`encoder` → hoàn thiện tại **TASK 09.05**.
  3. `gt_interaction_events.is_deadlock` → chốt theo P5 tại **TASK 09.10**.
  4. `gt_human_trajectories_future` (`[30, Nmax, Dh]`) và `gt_bev_occupancy_future` (`[30, 80, 80]`) → dựng offline ở **TASK 09.12**.
- **Vấn đề cần researcher xác nhận trước release:** Miền giá trị chính thức của biểu thức M2 bị khuyết sau token `∈` trong DOCX gốc và bộ thông số BEV (xem hồ sơ đầy đủ tại [Hồ sơ quyết định D10](../../research/RESEARCHER_DECISION_REGISTER.md#d10--m2-future-bev-occupancy)) cùng quy ước `d_h` mép–mép vs tâm–tâm cho đánh giá cuối ở P5 (D15 / TASK 09.10).
- **Trạng thái kết thúc:** **`READY_WITH_LIMITATIONS`** (100% phần độc lập và T01–T08 của 09.03 đạt `PASS` cổng Local; giới hạn là các dependency downstream 09.04/09.05/09.06/09.10/09.12 được đánh dấu tường minh, không che blocker).

---

## Cập nhật theo quyết định Researcher (`D10` & `D14` `SC`)

- **Nội dung cập nhật:**
  1. **BEV đa lớp `6 × 6 m`, `120 × 120`, `0,05 m/ô` (`5 cm/ô`):** Cập nhật [gt_primitives_v1.yaml](../../../configs/dataset/gt_primitives_v1.yaml), [ground_truth.py](../../../src/narrow_nav/dataset/ground_truth.py), [world_geometry.py](../../../src/narrow_nav/simulation/world_geometry.py) và [human_geometry_diagnostics.py](../../../src/narrow_nav/simulation/mujoco/human_geometry_diagnostics.py). `gt_bev_occupancy` xuất lưới `uint8 (120, 120)` gồm 4 lớp (`0=free`, `1=wall`, `2=static_obstacle`, `3=human`) kèm tensor kênh tách `gt_bev_class_channels (4, 120, 120)` và `qa_bev_layers` (`static_wall_occupancy`, `static_obstacle_occupancy`, `out_of_floor_mask`, `static_total_occupancy`, `dynamic_human_occupancy`, `binary_occupancy`).
  2. **Tách va chạm vật cản tĩnh (`SC`) khỏi tường (`WC`):** `extract_gt_tick` xuất `is_collision_wall` tách biệt `is_collision_static_obstacle` dựa trên `is_static_obstacle_id` (bảo toàn `ContactEvent.kind` của 08F).
- **Kiểm chứng thực tế:** Unit `test_gt_primitives_unit.py` (`4/4` PASS, kiểm đủ 4 lớp `{0,1,2,3}` và tách `WC`/`SC`) + Native `test_gt_primitives_native.py` (`8/8` PASS; [t05_bev_raster.json](../../../runs/task_09_03_local/evidence/t05_bev_raster.json): `120×120`, `0,05 m/ô`, `dynamic_cells_t1=78`, `t2=77`, `rot45=79`, `anchor_static_identical=true`; `arena_dataset` xác minh lớp `2` vật cản tĩnh và `is_collision_static_obstacle=True, is_collision_wall=False`) + `09.02V`/`09.02R` đồng bộ. Toàn bộ native suite đạt **`457 passed, 4 skipped, 0 failed`**.
