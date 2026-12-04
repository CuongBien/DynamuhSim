# Báo cáo Nghiệm thu TASK 09.10 — Termination, Interaction Events & Evaluation (P5)

- **Trạng thái cổng thoát (Exit Status):** `READY_WITH_LIMITATIONS`
  - **Cổng kỹ thuật Local:** `PASS` 100% (`11/11` bài kiểm T01–T11 PASS trên MuJoCo native; toàn bộ hồi quy repository `444 passed, 4 skipped, 0 failed`; `ruff check .` 0 lỗi; `verify_release.py` 08F `PASS`).
  - **Lý do giữ `READY_WITH_LIMITATIONS` (không tự ý gắn `PASS` cho phần cần phê duyệt khoa học):** Exit gate yêu cầu *"P5 rule được phê duyệt"*, trong khi các quyết định nghiên cứu `D14` (`AC`, hệ số timeout `1,5` vs `2,0`) và `D15` (`intentional_wait` vs `deadlock_freezing` với trần `12,0 s`, hướng/ngưỡng/quy ước khoảng cách `PSC` & `DH_min`, `STL`, công thức `PLR`, và `jerk_vector` vs `jerk_speed`) thuộc thẩm quyền phê duyệt của researcher theo `COMMON_CONTRACT.md` và đang được ghi tách riêng tại [RESEARCHER_DECISION_REGISTER.md](../../research/RESEARCHER_DECISION_REGISTER.md). Đồng thời TASK 09.09 (fixture rẽ nhánh đối chứng) chưa chạy và cổng Colab giữ `NOT_EXECUTED_ON_COLAB`.
- **Nhiệm vụ:** [TASK_09_10.md](../../tasks/dataset/TASK_09_10.md) · [COMMON_CONTRACT.md](../../tasks/dataset/COMMON_CONTRACT.md) · [AGENTS.md](../../../AGENTS.md)
- **Nguồn đặc tả gốc:** [PBL6_DATASET_SPECIFICATION.docx](../../research/PBL6_DATASET_SPECIFICATION.docx) (SHA-256 `d998beb2dab042ba4acaa20962d550f82cb525d8f3c23ec602375caa31c44d64` — giữ nguyên vẹn)
- **Báo cáo phụ thuộc:** [TASK_09_00_REPORT.md](TASK_09_00_REPORT.md) (`PASS`) · [TASK_09_01_REPORT.md](TASK_09_01_REPORT.md) (`PASS` Local) · [TASK_09_03_REPORT.md](TASK_09_03_REPORT.md) (`READY_WITH_LIMITATIONS` Local) · [TASK_09_07_REPORT.md](TASK_09_07_REPORT.md) (`PASS` Local) · [TASK_09_08_REPORT.md](TASK_09_08_REPORT.md) (`PASS` Local)

---

## 1. Xác minh Entry Gate & Provenance

| Hạng mục | Giá trị xác minh |
| --- | --- |
| Git branch / HEAD SHA | `mujoco` / `bf721d926b5ea53b347d0582bb129f7a2118037b` |
| Git working tree | `git_dirty=true` (bảo toàn toàn bộ thay đổi sẵn có từ 09.00–09.08; không commit/push/reset/stash) |
| Runtime native | `/tmp/narrow_nav_0900/native/bin/python` (CPython `3.12.3`, MuJoCo `4.0.0`, JuPedSim `1.4.2+task04u`, Python-RVO2, Shapely `2.1.2`, pytest `9.2.0`, `MUJOCO_GL=egl`) |
| Entry gate 09.01 & 09.03 | `09.01 PASS` (49 case P1, `shortest_feasible_path_m`, phân loại khả thi độc lập); `09.03 READY_WITH_LIMITATIONS` (GT primitives + substep contacts 2 ms + đánh dấu `is_deadlock` chờ 09.10) |
| Entry gate fixture (09.07 / 09.09) | `09.07 PASS` (baseline MPPI không WM dùng cho fixture vòng kín T11); `09.08 PASS`; `09.09` chưa chạy (nhánh đối chứng sẽ tái sử dụng `evaluate_p5_episode` khi triển khai 09.09) |
| Integrity 08F & legacy smoke | `verify_release.py` 08F `PASS` (`900 unique slots, 9474 checksums, 9 matched replays`, `fab6357035d3f7dfe4848921c1e124102b73e98395a63638e681871fa1aee1eb`); `configs/experiments/smoke.yaml` giữ nguyên vẹn |
| Resolved config `p5_protocol_v1.yaml` | SHA-256 `d5a89981f81645d5ff9fceba10096869a718432e65186ecb4631bc9263c04a25` |

---

## 2. Thiết kế Kỹ thuật & Thay đổi Tệp/Symbol

### 2.1. Mở rộng Lifecycle & Quy tắc Dừng P5 (tương thích ngược 100%)

- **Điều kiện chạm đích `P5.01` (`D03`):** Bổ sung cấu hình Hydra [p5_dataset.yaml](../../../configs/experiments/p5_dataset.yaml) và tùy chọn `experiments.goal_strict_inequality` (mặc định `False` để bảo toàn `smoke.yaml <= 0,10 m`, bật `True` với `goal_tolerance_m = 0,30 m` cho chuẩn P5 `d < 0,30 m`).
- **Thứ tự ưu tiên an toàn tuyệt đối (`P5.01`–`P5.02`):** Trong cả `SimulationLifecycle.step()` lẫn `evaluate_p5_episode()` (defense-in-depth), bất kỳ tiếp xúc substep 2 ms nào thuộc `robot_wall` hoặc `robot_human` xảy ra trong cùng control tick với chạm đích đều cưỡng chế `end_reason = "robot_contact"`, `S = 0`, `C ≥ 1`, `mission_outcome = "POLICY_SAFETY_FAILURE"` (không bao giờ báo thành công thiếu an toàn).
- **Ngân sách Timeout `P5.03` (`D14`):** `compute_p5_timeout_budget_ns(shortest_feasible_path_m, reference_speed_mps, timeout_factor, control_dt_ns)` tính chính xác $T_{\max} = \lceil (S_{\text{path}} / v_{\text{ref}}) \cdot f / \Delta t \rceil \cdot \Delta t$ hỗ trợ cả hai hệ số `{1,5; 2,0}` của PBL6 và tách bạch hoàn toàn với deadlock.
- **Tách bạch `observed_stall`, `intentional_wait` và `deadlock_freezing` (`P5.04`–`P5.05`, `D15`):**
  - **Không tự sửa ngưỡng đặc tả:** Luôn tính và xuất nguyên vẹn `fp_p5_literal` theo đúng chữ trong DOCX (`v < 0,05 m/s` liên tục `> 5,0 s`).
  - **Quy tắc phân tách chờ hợp lệ (provisional `p5_protocol_v1.yaml`):** Một tick tốc độ thấp (`v < 0,05 m/s`) được xếp `intentional_wait` khi có tín hiệu nhường đường nhân quả (lịch `intentional_wait=True` hoặc safety shield MPPI) **và** bằng chứng GT hậu kiểm xác nhận có ít nhất một người trong bán kính `wait_justification_radius_m = 4,0 m` đang di chuyển tích cực (`≥ 0,10 m/s`), với trần tối đa `max_intentional_wait_s = 12,0 s` (có căn cứ từ witness cửa `ND w=0,90 m` của TASK 09.01 cần `8,50 s` để người đi qua cửa).
  - **Bế tắc thật (`fp_effective_deadlock = 1`):** Kích hoạt rõ 3 nhánh: (1) `no_progress_stuck` (đứng yên không có người đang di chuyển mở lối `> 5,0 s`), (2) `mutual_standoff` (cả robot lẫn người chắn trong `1,5 m` đều `< 0,05 m/s` liên tục `> 5,0 s`, kể cả khi có cờ `intentional_wait`), và (3) `max_wait_exceeded` (chờ vượt trần `12,0 s`). Bộ giám sát online trong `SimulationLifecycle._update_deadlock_monitor()` chỉ bật khi `experiments.terminate_on_deadlock=true` và **hoàn toàn tách khỏi `Observation`/`PolicyObservationView`** (không rò rỉ GT/oracle sang controller).

### 2.2. Bộ Metrics P5 Đầy đủ Đơn vị, Mẫu số & Phân tách 4 Trục Độc lập

- **`SPL` & `PLR` (`P5.08`–`P5.09`):** Dùng trực tiếp `shortest_feasible_path_m` từ TASK 09.01 (trả `null` với trạng thái `"missing_shortest_feasible_path"` nếu thiếu, không thay thế bằng đường thẳng Euclid). `PLR = PL / L_ref` trên ca `S = 1`, `null` (`"not_applicable_on_failure"`) khi fail.
- **`PSC` & `DH_min` (`P5.10`–`P5.11`):** Do DOCX có mâu thuẫn nội tại giữa `[B#108]` (`PSC ≈ 0%` vi phạm) và `[B#118]` (`PSC: 0,98` tuân thủ `d > 0,45 m`), `evaluate_p5_episode()` tính và xuất đồng thời **đủ 8 biến thể** (`compliance_rate` & `violation_rate` × ngưỡng `0,45/0,50 m` × quy ước `edge_clearance_m`/`center_distance_m`) cùng cả `min_human_edge_clearance_m` và `min_human_center_distance_m` kèm mẫu số tick/cặp.
- **`TTC` & sự kiện tương tác (`P5.12`, `P3.out.06b/d/e`):** Xuất `min_ttc_s` (đơn vị `"s"`), mẫu số cặp `(robot, human)`, và trạng thái tường minh `finite` / `no_predicted_contact` / `no_humans_in_scene` / `unavailable` (không trả `inf` hoặc `0` giả). Phát hiện bổ sung `near_miss_events` và `passage_opening_events` từng tick.
- **`AA`, `Jerk`, `AC` & `STL` (`P5.02c`, `P5.06`, `P5.13`–`P5.14`):** Xuất song song `jerk_vector_mps3` (`‖a[k]-a[k-1]‖/dt`) và `jerk_speed_mps3` (tương thích 08F). Không bịa giá trị cho hai trường chưa được đặc tả trong DOCX: `other_actor_collisions_ac = None` (`undefined_in_pbl6_spec_and_no_ac_collider_in_runtime`) và `stl_value = None` (`undefined_in_pbl6_spec_separate_from_st`).
- **Tách bạch 4 trục độc lập (không đánh đồng failure nhiệm vụ với lỗi dữ liệu):**
  1. `scene_feasibility_status` (bất biến theo P1: `SPATIALLY_FEASIBLE` / `TEMPORALLY_FEASIBLE` / `INFEASIBLE_UNDER_DECLARED_CONSTRAINTS` / `UNKNOWN`).
  2. `mission_outcome` (`TASK_SUCCESS`, `POLICY_SAFETY_FAILURE`, `POLICY_DEADLOCK_FAILURE`, `POLICY_TIMEOUT_FAILURE`, `POLICY_INCOMPLETE`, `NOT_EVALUABLE_SENSOR_INVALID`, `NOT_EVALUABLE_RUNTIME_FAILED`).
  3. `data_validity_status` (**`VALID_KEEP_FOR_DATASET`** cho mọi success và failure vật lý hợp lệ gồm va chạm/deadlock/timeout; cách ly riêng `QUARANTINE_INFRA_CRASH`, `QUARANTINE_PHYSICS_ANOMALY`, `QUARANTINE_SENSOR_INVALID`, `QUARANTINE_SCHEMA_OR_PROVENANCE_ERROR`).
  4. `valid_window_eligibility` (tính riêng số tick prefix hợp lệ đến mốc terminal/lỗi; `post_terminal_states_fabricated = False`).

### 2.3. Danh mục tệp và ký hiệu thay đổi

| Tệp | Loại | Ký hiệu / nội dung chính |
| --- | --- | --- |
| [configs/evaluation/p5_protocol_v1.yaml](../../../configs/evaluation/p5_protocol_v1.yaml) | Tạo mới | Cấu hình P5 khóa phiên bản (`provisional_pending_researcher_approval: true`) cho termination, wait vs deadlock, contacts/events, quality metrics và data validity. |
| [configs/experiments/p5_dataset.yaml](../../../configs/experiments/p5_dataset.yaml) | Tạo mới | Profile thí nghiệm Hydra cho P5 (`d < 0,30 m`, `terminate_on_contact=true`, `terminate_on_deadlock=true`), giữ nguyên `smoke.yaml`. |
| [src/narrow_nav/evaluation/p5_protocol.py](../../../src/narrow_nav/evaluation/p5_protocol.py) | Tạo mới | `P5ProtocolConfig`, `load_p5_protocol_config`, `compute_p5_timeout_budget_ns`, `goal_distance_satisfied`, `analyze_wait_and_deadlock`, `evaluate_p5_episode`. Độc lập hoàn toàn với MuJoCo. |
| [src/narrow_nav/evaluation/\_\_init\_\_.py](../../../src/narrow_nav/evaluation/__init__.py) | Cập nhật | Export công khai toàn bộ API giao thức P5. |
| [src/narrow_nav/simulation/lifecycle.py](../../../src/narrow_nav/simulation/lifecycle.py) | Cập nhật | Bổ sung tùy chọn tương thích ngược `goal_strict_inequality` và `terminate_on_deadlock` (`_update_deadlock_monitor`, `end_reason="deadlock_freezing"`), hoàn toàn cô lập khỏi `Observation`. |
| [src/narrow_nav/dataset/ground_truth.py](../../../src/narrow_nav/dataset/ground_truth.py) | Cập nhật | Bổ sung tham số tùy chọn `deadlock_state` trên `extract_gt_tick()` để ghi `gt_interaction_events.is_deadlock` / `deadlock_type` (giữ mặc định `deferred_to_task_09_10` khi không truyền). |
| [tests/simulation/test_p5_termination_evaluation_09_10.py](../../../tests/simulation/test_p5_termination_evaluation_09_10.py) | Tạo mới | Bộ 11 bài kiểm native T01–T10 + tích hợp vòng kín MPPI T11, xuất 11 tệp bằng chứng JSON tại `runs/task_09_10_local/evidence/`. |
| [docs/schemas/EPISODE_IMPLEMENTATION_MATRIX.md](../../schemas/EPISODE_IMPLEMENTATION_MATRIX.md) | Cập nhật | Giữ nguyên 147 hàng (`93 IMPLEMENTED / 36 PARTIAL / 8 MISSING / 2 CONFLICT / 7 OPTIONAL / 1 UNVERIFIED`). |
| [docs/research/RESEARCHER_DECISION_REGISTER.md](../../research/RESEARCHER_DECISION_REGISTER.md) | Cập nhật | Bổ sung 4 hàng tách riêng `D15a`, `D15b`, `D14/P5.02c`, `D15c/P5.06–09–14`. |
| [docs/ROADMAP.md](../../ROADMAP.md) | Cập nhật | Ghi nhận hoàn thành kỹ thuật TASK 09.10 và trạng thái chờ duyệt P5. |

---

## 3. Kết quả Kiểm định T01–T11 & Hồi quy Toàn Repository

### 3.1. Các lệnh đã thực thi thực tế

```bash
# 1. Bộ kiểm định bắt buộc T01–T10 + tích hợp MPPI T11, linter, diff hygiene & 08F release
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
  /tmp/narrow_nav_0900/native/bin/python -m pytest -v tests/simulation/test_p5_termination_evaluation_09_10.py && \
  .venv/bin/ruff check . && git diff --check && \
  /tmp/narrow_nav_0900/native/bin/python scripts/benchmarks/verify_release.py --root . runs/task_08f/release_manifest.json

# 2. Toàn bộ hồi quy repository trên native runtime
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
  /tmp/narrow_nav_0900/native/bin/python -m pytest -q
```

### 3.2. Chi tiết kết quả T01–T11 (MuJoCo native)

| Test | Mục tiêu | Kết quả | Bằng chứng định lượng đo thực tế | Tệp bằng chứng |
| --- | --- | --- | --- | --- |
| **T01** | Goal success `d < 0,30 m` & summary đủ đơn vị/mẫu số | **PASS** | Tick áp chót `d = 0,3111 m` (chưa dừng) → tick cuối `d = 0,2865 m < 0,30 m` (`goal_reached`), `S=1, C=0, TO=0, FP=0, SPL=1,0, PSC=1,0, AC=null, STL=null, result=PASS` | [t01_p5_goal_success.json](../../../runs/task_09_10_local/evidence/t01_p5_goal_success.json) |
| **T02** | Wall (`WC`) & human (`HC`) collision tại substep 2 ms | **PASS** | Tường: chạm substep đầu lúc `1.266 ms` (18 mẫu trong tick `1.300 ms`), `WC=1`; Người: chạm substep đầu lúc `1.148 ms` (2 mẫu trong tick `1.150 ms`), `HC=1`; cả hai đều giữ **`VALID_KEEP_FOR_DATASET`** | [t02_substep_wall_human_collisions.json](../../../runs/task_09_10_local/evidence/t02_substep_wall_human_collisions.json) |
| **T03** | Collision + goal đồng tick precedence | **PASS** | Trong cùng tick có `d_goal = 0,2867 m < 0,30 m` và `7` substep contact: runtime trả `end_reason = "robot_contact"`, `collision_precedence_triggered = True`, `S = 0` (kể cả defense-in-depth khi caller truyền nhầm `goal_reached`) | [t03_collision_goal_precedence.json](../../../runs/task_09_10_local/evidence/t03_collision_goal_precedence.json) |
| **T04** | Timeout budget `{1,5; 2,0}` & timeout không deadlock | **PASS** | Chặng `6,0 m @ 0,35 m/s`: `2,0× → 34,30 s` (`686` tick), `1,5× → 25,75 s` (`515` tick); native `40` tick tiến đều dừng `time_budget` (`TO=1, FP=0, S=0`, `VALID_KEEP_FOR_DATASET`) | [t04_timeout_budget.json](../../../runs/task_09_10_local/evidence/t04_timeout_budget.json) |
| **T05** | Intentional wait (cửa ND & nhóm MG) rồi tiếp tục | **PASS** | `nd_doorway_wait_w090` (0,90 m + ORCA): chờ `6,0 s` (`intentional_wait=5,1 s`), `fp_p5_literal=1` nhưng **`fp_effective_deadlock=0`**, qua cửa đạt đích (`S=1`); `mg_small_group_w210` (5 ORCA): chờ `5,6 s` (`intentional_wait=4,7 s`), `fp_p5_literal=1`, **`fp_effective_deadlock=0`**, nhãn `intentional_wait_resumed` | [t05_intentional_wait_vs_deadlock.json](../../../runs/task_09_10_local/evidence/t05_intentional_wait_vs_deadlock.json) |
| **T06** | True deadlock & dừng online `deadlock_freezing` | **PASS** | (a) `no_progress_stuck` dừng đúng tick `101` (`5,05 s`), nối `extract_gt_tick → is_deadlock=True`, giữ `VALID_KEEP_FOR_DATASET`; (b) `mutual_standoff` dừng đúng tick `101` (`5,05 s`); (c) `max_wait_exceeded` kích hoạt tại `12,05 s` | [t06_true_deadlock.json](../../../runs/task_09_10_local/evidence/t06_true_deadlock.json) |
| **T07** | Infeasible classification độc lập với outcome | **PASS** | Trên `nd_doorway_centerline_counterexample_w090` (`INFEASIBLE_UNDER_DECLARED_CONSTRAINTS`): 2 lượt chạy cho `POLICY_TIMEOUT_FAILURE` và `POLICY_SAFETY_FAILURE` đều giữ nguyên nhãn feasibility độc lập và `VALID_KEEP_FOR_DATASET` | [t07_infeasible_classification_independence.json](../../../runs/task_09_10_local/evidence/t07_infeasible_classification_independence.json) |
| **T08** | `SPL=1` & `PLR=1` trên đường ngắn nhất đã biết | **PASS** | Golden path `L_ref=3,0 m`: `SPL=1,0`, `PLR=1,0`; native đi thẳng `PL=2,959 m → SPL=1,0`; native đi vòng `PL=3,296 m → SPL=0,9102`, `PLR=1,0987`; fail `→ SPL=0,0, PLR=null`; thiếu ref `→ SPL=null, PLR=null` | [t08_spl_plr_known_path.json](../../../runs/task_09_10_local/evidence/t08_spl_plr_known_path.json) |
| **T09** | `TTC` trạng thái tường minh & không va chạm | **PASS** | Song song 0 va chạm: `min_ttc_s=None`, `status="no_predicted_contact"` (`40` cặp); tiếp cận dừng trước va chạm: `min_ttc_s=0,652 s` (`status="finite"`, `14` tick near-miss); cảnh không người: `status="no_humans_in_scene"` | [t09_ttc_explicit_status.json](../../../runs/task_09_10_local/evidence/t09_ttc_explicit_status.json) |
| **T10** | Tách bạch crash / anomaly / sensor / QA status | **PASS** | Native crash (`qvel[0]=NaN`, `last_valid_tick=3`): `QUARANTINE_INFRA_CRASH` (`valid_prefix_ticks=3`, `eligible=False`); `sensor_invalid → QUARANTINE_SENSOR_INVALID`; `human_wall=-0,05 m → QUARANTINE_PHYSICS_ANOMALY`; lỗi schema `→ QUARANTINE_SCHEMA_OR_PROVENANCE_ERROR`; timeout hợp lệ `→ VALID_KEEP_FOR_DATASET` (`eligible=True`) | [t10_crash_qa_status_separation.json](../../../runs/task_09_10_local/evidence/t10_crash_qa_status_separation.json) |
| **T11** | Tích hợp vòng kín MPPI (09.07) + P5 (09.10) | **PASS** | `head_on` + ORCA + cảm biến nhân quả + MPPI (`235` tick, `0` rò GT): `S=1, C=0, FP=0, SPL=1,0, PL=5,826 m`, `PSC=0,936`, `DH_min_edge=0,319 m` (`center=0,749 m`), `TTC=2,029 s`, `AA=0,644 m/s²`, `jerk_speed=8,03` vs `jerk_vector=18,51 m/s³`, `VALID_KEEP_FOR_DATASET` | [t11_mppi_closed_loop_p5_integration.json](../../../runs/task_09_10_local/evidence/t11_mppi_closed_loop_p5_integration.json) |

### 3.3. Hồi quy toàn repository

- **TASK 09.10 (`test_p5_termination_evaluation_09_10.py`):** `11 passed, 0 failed, 0 skipped` (`20,48 s`).
- **Toàn bộ native `pytest -q`:** **`444 passed, 4 skipped, 0 failed`** trong `586,22 s` (`0:09:46`). Bốn test `skipped` là các test mặc định đã có từ baseline (0 test 09.10 bị skip/fail).
- **Linter & vệ sinh mã:** `.venv/bin/ruff check .` `0` lỗi; `git diff --check` `0` lỗi; `verify_release.py` 08F `PASS`.

---

## 4. Hạn chế, Quyết định Provisional & Danh mục Cần Researcher Phê duyệt

### 4.1. Quyết định kỹ thuật provisional (đã cấu hình phiên bản hóa tại `p5_protocol_v1.yaml`)

- Lưu song song `fp_p5_literal` và `fp_effective_deadlock`, song song `jerk_vector_mps3` và `jerk_speed_mps3`, song song đủ 8 biến thể `PSC` (`compliance`/`violation` × `0,45/0,50 m` × `edge`/`center`) và cả 2 quy ước `DH_min` (mép/tâm) để không làm mất bất kỳ dữ liệu thô nào trước khi researcher khóa protocol cuối.
- Giữ `other_actor_collisions_ac = None` và `stl_value = None` với mã trạng thái tường minh thay vì tự điền `0`.

### 4.2. Các thông số riêng biệt chờ Researcher phê duyệt (chi tiết trong [RESEARCHER_DECISION_REGISTER.md](../../research/RESEARCHER_DECISION_REGISTER.md))

1. **`D15a (09.10)` — Quy tắc miễn trừ `intentional_wait` & trần chờ tối đa:** Phê duyệt dùng `fp_effective_deadlock` với `max_intentional_wait_s = 12,0 s` và `wait_justification_radius_m = 4,0 m` (có căn cứ T05 cửa `ND w=0,90 m` và nhóm `MG`) hay giữ cứng `fp_p5_literal` (`> 5,0 s` mọi trường hợp).
2. **`D15b (09.10)` — Hướng & quy ước khoảng cách `PSC` và `DH_min`:** Chốt `PSC` là tỷ lệ tuân thủ (`d > thresh`, đích `1,0`) theo `[B#118]` hay tỷ lệ vi phạm (`d ≤ thresh`, đích `0,0`) theo `[B#108]`; chốt quy ước `edge_clearance_m` vs `center_distance_m` và ngưỡng `0,45 m` vs `0,50 m`.
3. **`D14 / P5.02c (09.10)` — Hạng va chạm `AC` & hệ số timeout:** Xác nhận v1 không có đối tượng `AC` ngoài tường (`WC`) và người (`HC`) (hoặc bổ sung định nghĩa `AC`), và chốt hệ số timeout `2,0` hay `1,5` cùng tốc độ `v_ref`.
4. **`D15c / P5.06–09–14 (09.10)` — Làm rõ `STL`, công thức `PLR` và chuẩn `jerk`:** Xác nhận `STL` có trùng `ST` hay có công thức riêng; chốt `PLR = PL / L_ref` (khi `S=1`); và chốt `jerk_vector_mps3` vs `jerk_speed_mps3` (bằng chứng T11: `18,51` vs `8,03 m/s³`).

### 4.3. Hạn chế phạm vi

- TASK 09.09 (rẽ nhánh đối chứng từ anchor) chưa triển khai, nên fixture T01–T11 dùng catalog 09.01, GT 09.03 và MPPI vòng kín 09.07.
- Cổng Colab giữ `NOT_EXECUTED_ON_COLAB` (độc lập với cổng Local).
- **Trạng thái kết thúc:** **`READY_WITH_LIMITATIONS`** (100% Work Packages và 11/11 test native Local đạt `PASS`; chờ researcher phê duyệt chính thức bộ quy tắc `D14`/`D15` trong `p5_protocol_v1.yaml` để khóa cổng production P5).

---

## Cập nhật theo quyết định Researcher (`D14` & `D15a`)

- **Nội dung cập nhật (`p5_protocol_v1.yaml`, `p5_dataset.yaml`, `p5_protocol.py`, `lifecycle.py`):**
  1. **`D14` — Thay `AC` bằng `SC` (`C = WC + SC + HC`):** Phân tách `robot_wall` kiến trúc (`WC`) và vật cản tĩnh (`SC` — `static_obstacle_collisions_sc`) dựa trên `is_static_obstacle_id`, giữ nguyên `ContactEvent` 08F.
  2. **`D14` — `v_ref = 0,35 m/s` cố định & Soft (`α = 2,0`) / Hard (`α = 3,0`) Timeout:** Bổ sung `compute_p5_timeout_budgets_ns` và phân tách tường minh `TASK_SUCCESS` (`SUCCESS`, `t ≤ T_soft`), `TASK_DELAYED_SUCCESS` (`DELAYED_SUCCESS`, `T_soft < t ≤ T_hard`) và `POLICY_TIMEOUT_FAILURE` (`TIMEOUT`, `t ≥ T_hard`).
  3. **`D15a` — Bộ phân loại 5 trạng thái tương tác HRI:** Loại bỏ quy tắc cứng `v < 0,05 m/s > 5 s → FP = 1` (`fp_p5_literal`), loại bỏ trần cứng `max_intentional_wait_s = 12,0 s` và bán kính cố định `4,0 m`. Triển khai phân loại theo tồn tại hành động an toàn + xung đột hành lang/TTC + tiến độ mục tiêu + dao động: `intentional_wait`, `temporary_blockage`, `stagnation`, `oscillation`, `deadlock` (+ `moving_progress`). Đứng yên đơn lẻ KHÔNG kết luận deadlock; cho phép nhường đường tới Hard Timeout; `fp_effective_deadlock` là metric chính; gắn cờ `calibration_status: pilot_calibration_required_before_schema_lock` để hiệu chuẩn ngưỡng trong **Pilot Data Collection** (09.13).
  4. **Giữ nguyên ngoài phạm vi:** Toàn bộ các mục `D15b` (8 biến thể `PSC`, `DH_min` mép/tâm) và `D15c` (`STL`, `PLR`, `jerk_vector` vs `jerk_speed`) giữ nguyên chờ quyết định riêng của researcher.
- **Kiểm chứng thực tế (`11/11` test native `test_p5_termination_evaluation_09_10.py` PASS; toàn repo `457 passed, 4 skipped, 0 failed`):**
  - `T02` ([t02_substep_wall_human_collisions.json](../../../runs/task_09_10_local/evidence/t02_substep_wall_human_collisions.json)): xác minh đủ 3 loại va chạm `WC` (`1266 ms`, 18 substeps), `SC` trên `arena_dataset`/`static_cylinder_b` (`1508 ms`, 22 substeps, `WC=0`) và `HC` (`1148 ms`, 2 substeps), thỏa `C = WC + SC + HC`.
  - `T04` ([t04_timeout_budget.json](../../../runs/task_09_10_local/evidence/t04_timeout_budget.json)): trên `6,0 m` (`v_ref=0,35 m/s`) cho `T_soft = 34,30 s` (`686` tick) / `T_hard = 51,45 s` (`1029` tick); kiểm chứng đủ 3 mức `SUCCESS` (`1,85 s`), `DELAYED_SUCCESS` (`7,0 s`) và `TIMEOUT` (`3,0 s`).
  - `T05` ([t05_intentional_wait_vs_deadlock.json](../../../runs/task_09_10_local/evidence/t05_intentional_wait_vs_deadlock.json)): trên cửa hẹp `nd_doorway_w090` với người bắt đầu cách `4,5621 m`, robot nhường đường `16,2 s` (`> 12 s`) rồi về đích an toàn (`fp_effective_deadlock = 0`, `SUCCESS`); `mg_small_group_w210` chờ `5,8 s` (`fp = 0`); `temporary_blockage` `3,0 s` được giải tỏa về đích (`fp = 0`, `SUCCESS`).
  - `T06` ([t06_true_deadlock.json](../../../runs/task_09_10_local/evidence/t06_true_deadlock.json)): bắt đúng `stagnation_deadlock` (`tick 100`, `stagnation_s = 4,95 s`), `mutual_standoff_deadlock` (`tick 100`), `oscillation_deadlock` (`tick 161`, `oscillation_s = 5,0 s`), và xác nhận đứng yên `16,0 s` khi người đang di chuyển xuyên hành lang từ `5,5 m` có `fp_effective_deadlock = 0`.
- **Trạng thái kết thúc sau cập nhật:** **`READY_WITH_LIMITATIONS`** (các phần `D14` đã hoàn tất & đóng; `D15a` đã triển khai cơ chế được duyệt và chờ hiệu chuẩn ngưỡng trên dữ liệu Pilot 09.13; còn `D15b`/`D15c` chờ phê duyệt riêng của researcher).

---

## Cập nhật theo quyết định Researcher (`D15b` — Chuẩn hóa `PSC` và `DH_min` cho robot Mecanum)

### 1. Phương pháp xác định footprint đa giác vật lý của robot Mecanum
Kiểm chứng trực tiếp trên mô hình MJCF đã compile [sim/mujoco/models/robots/mecanum_robot/robot.xml](../../../sim/mujoco/models/robots/mecanum_robot/robot.xml) bằng quét toàn bộ 55 collider dưới cây thân `robot` qua mọi pha quay trục bánh xe (`0°..30°`, chu kỳ 12 con lăn):
- **`chassis_collision`:** hộp `0,240 × 0,200 m` → `x ∈ [-0,12000, +0,12000] m`, `y ∈ [-0,10000, +0,10000] m`.
- **4 bánh Mecanum + 48 con lăn (`*_roller_contact`):** tâm bánh tại `(±0,080; ±0,100) m`, bán kính vòng tâm con lăn `0,034 m`, bán kính capsule `0,006 m`, nửa chiều dài nghiêng 45° là `0,0075 m`:
  - Nhô ngang ra ngoài chassis **`+13,50 mm` mỗi bên**: `|y|_max = 0,100 + 0,0075 + 0,006 = 0,113500 m` (tổng bề rộng `0,22700 m`).
  - Nhô dọc vượt chassis **`+0,817 mm` mỗi đầu** ở pha quay con lăn bất lợi nhất (`φ ≈ 12,44°`): `|x|_max = 0,080 + sqrt(0,034² + 0,0075²) + 0,006 = 0,1208174 m`.
- **LiDAR (`lidar_collision`, `lidar_optical_band`) & trụ/vỏ camera D435i (`camera_mast_*`, `camera_housing`):** nằm hoàn toàn bên trong bao hình chiếu XY của chassis + bánh (`x ∈ [-0,0930, +0,0995] m`, `y ∈ [-0,0450, +0,0450] m`).
- **Footprint đa giác chính thức (`robot_base`, gốc `base_footprint`, CCW, theo chuẩn [Nav2 Tuning Guide – Robot Footprint](https://docs.nav2.org/tuning/index.html)):**
  - `[[+0.12082, +0.11350], [-0.12082, +0.11350], [-0.12082, -0.11350], [+0.12082, -0.11350]]` (`half_x = 0,12082 m`, `half_y = 0,11350 m`, bán kính góc `0,16577 m < 0,18 m`).
  - Không dùng kích thước chassis thuần (`0,120 × 0,100 m`, cắt lẹm vào bánh) và không mặc định dùng hình tròn guard `r = 0,18 m`. Khóa phiên bản trong [p5_protocol_v1.yaml](../../../configs/evaluation/p5_protocol_v1.yaml) (`schema_version = 3` trong [p5_protocol.py](../../../src/narrow_nav/evaluation/p5_protocol.py)).

### 2. Công thức thống nhất duy nhất cho `PSC` và `DH_min`
- **`PSC` (Personal Space Compliance — hiệu chỉnh từ SocNavGym IEEE RO-MAN 2023 cho robot có footprint không tròn; không tuyên bố là công thức nguyên bản của tác giả):**
  - Với mỗi bước hậu-reset $t \in \{1, \dots, T\}$ tại tần số đánh giá **`20 Hz`** (`dt = 50 ms`, mẫu số `denominator_ticks = T = len(rows) - 1`), đưa tâm từng người $p_{h,j}(t)$ về hệ `robot_base` qua phép quay nghịch đảo $R(-\theta_r(t))(p_{h,j}(t) - p_r(t))$ và tính khoảng cách Euclidean ngắn nhất $d_{\text{poly}}(p_{h,j}(t), P_{\text{robot}}(t))$ tới đa giác lồi $P_{\text{robot}}$ (`0,0 m` nếu nằm trong/trên biên):
    $$d_{\text{psc}}(t) = \min_{j \in \{1,\dots,N_h\}} d_{\text{poly}}\big(p_{h,j}(t), P_{\text{robot}}(x_r(t), y_r(t), \theta_r(t))\big), \qquad \text{PSC} = \frac{1}{T}\sum_{t=1}^{T}\mathbb{I}\!\left[d_{\text{psc}}(t) \ge 0{,}45\text{ m}\right] \in [0, 1]$$
  - Ngưỡng cố định `0,45 m` (càng cao càng tốt; **không** tự điều chỉnh theo bề rộng hành lang; **không** đặt `0,98` làm PASS/FAIL; **không** dùng làm điều kiện dừng, đánh dấu fail hay quarantine; **không** đưa làm ràng buộc cứng trong MPPI). Hỗ trợ `scenario_context` để phân tầng kết quả PSC theo độ rộng hành lang/cửa/mật độ người dùng cùng một protocol cho MPPI baseline và World Model + MPPI.
- **`DH_min` (Minimum Distance to Human — SocNavGym + Francis et al. ACM THRI 2025, Table I):**
  - Định nghĩa chính thức duy nhất: khoảng cách Euclidean **tâm–tâm** nhỏ nhất trên toàn episode ($T \times N_h$ cặp):
    $$DH_{\min} = \min_{t \in \{1,\dots,T\}} \min_{j \in \{1,\dots,N_h\}} \|p_{h,j}(t) - p_r(t)\|_2$$
  - Giữ tách biệt trường `min_human_edge_clearance_m` cho khoảng cách vật lý giữa collider robot và người (**không** áp chung ngưỡng `0,45 m` của PSC cho khoảng cách mép–mép) và lưu đầy đủ dữ liệu khoảng cách thô theo từng tick (`raw_distances`) phục vụ kiểm chứng.
- **Xử lý episode không có người (`N_h = 0`):** `personal_space_compliance_psc = None`, `dh_min_m = None`, `min_human_edge_clearance_m = None`, trạng thái tường minh `"no_humans_in_scene"` (không bịa `0,0` hay `1,0`).

### 3. Tài liệu tham chiếu khoa học
1. SocNavGym (IEEE RO-MAN 2023): https://arxiv.org/abs/2304.14102
2. Mã nguồn SocNavGym (`socnavenv_v2.py` L2870–L2951): https://github.com/gnns4hri/SocNavGym/blob/287a9550cf2d37f60c404681b8861d4dc37d6efc/socnavgym/envs/socnavenv_v2.py#L2870-L2951
3. Francis et al., *Principles and Guidelines for Evaluating Social Robot Navigation Algorithms* (ACM THRI 2025), Section III Principle P8, Section VI-E Guideline M3, Table I, Section VII: https://arxiv.org/html/2306.16740#S6
4. Nav2 Tuning Guide – Robot Footprint: https://docs.nav2.org/tuning/index.html

### 4. Kết quả kiểm thử D15b
- **Bộ kiểm thử D15b chuyên biệt ([test_d15b_psc_dh_min_09_10.py](../../../tests/simulation/test_d15b_psc_dh_min_09_10.py)):** **`4 passed, 0 failed`** (`1,33 s`):
  - `D15b-01` ([d15b_01_mecanum_physical_footprint.json](../../../runs/task_09_10_local/evidence/d15b_01_mecanum_physical_footprint.json)): xác minh footprint đa giác bao kín 100% 55 collider Mecanum trên mọi pha quay bánh (`swept_max = [0,120816; 0,113500] m`, nhô ngang `+13,5 mm` và nhô dọc `+0,816 mm` vượt chassis, góc `0,16577 m < 0,18 m`).
  - `D15b-02` ([d15b_02_polygon_geometry_and_boundaries.json](../../../runs/task_09_10_local/evidence/d15b_02_polygon_geometry_and_boundaries.json)): kiểm cạnh trước/sau/trái/phải, góc 45°, điểm trong, bất biến SE(2) trên 7 góc `yaw`, nhạy hướng xoay (`0,44918 m < 0,45 < 0,45650 m` giữa `0°` và `90°`), đa người và biên `<0,45 / ==0,45 / >0,45` (`PSC = 0,60`, `DH_min = 0,5645 m`, `min_edge_clearance_m = 0,1345 m`).
  - `D15b-03` ([d15b_03_socnavgym_circular_equivalence.json](../../../runs/task_09_10_local/evidence/d15b_03_socnavgym_circular_equivalence.json)): đối chứng tương đương với SocNavGym tròn trên `360` điểm (`3` bán kính × `24` góc × `5` khoảng hở), sai số lớn nhất `1,31e-6 m`, trùng khớp 100% nhãn tuân thủ và tỷ lệ PSC toàn episode (`0,5 == 0,5`).
  - `D15b-04` ([d15b_04_narrow_corridor_and_zero_human.json](../../../runs/task_09_10_local/evidence/d15b_04_narrow_corridor_and_zero_human.json)): MuJoCo native hành lang hẹp `0,90 m` — `PSC = 0,3333 < 0,98` (ngưỡng cố định `0,45 m`), `0` va chạm, vẫn đạt `TASK_SUCCESS` (`result = PASS`) và `VALID_KEEP_FOR_DATASET`; cảnh 0 người trả `None` + `no_humans_in_scene`.
- **Hồi quy trên `.venv` hiện hành:**
  - `test_p5_termination_evaluation_09_10.py` (`T01, T02, T03, T04, T06, T09, T10`): **`7 passed, 0 failed`** (`9,38 s`). *Ghi chú trung thực:* `T05, T07, T08, T11` cần `pyrvo2`/`shapely` (môi trường `/tmp/narrow_nav_0900/native` bị xóa sau restart máy chủ) nên chưa chạy lại trong lượt `.venv` này; đã rà soát tĩnh xác nhận không tham chiếu trường cũ bị gỡ.
  - `tests/unit/`: **`44 passed, 8 skipped, 0 failed`** (`1,44 s`).
  - `.venv/bin/ruff check .`: **PASS** (`0` lỗi); `git diff --check`: **PASS**; 08F `verify_release.py`: **PASS** (`900` slot, `9.474` checksum, `9` replay).
- **Đồng bộ DOCX & trạng thái kết thúc:** Tệp nhị phân [PBL6_DATASET_SPECIFICATION.docx](../../research/PBL6_DATASET_SPECIFICATION.docx) được giữ nguyên theo quy tắc bảo vệ đặc tả đóng băng (researcher cập nhật mục P5 của DOCX master khớp định nghĩa D15b trên khi phát hành bản đặc tả mới). Trạng thái TASK 09.10 giữ **`READY_WITH_LIMITATIONS`** vì còn **`D15c`** (`STL`, `PLR`, `jerk`) chưa chốt và **`D15a`** chờ hiệu chuẩn ngưỡng trong Pilot Data Collection (09.13); riêng **`D15b`** đã hoàn tất & đóng (`APPROVED_AND_IMPLEMENTED`).


---

## Cập nhật theo quyết định Researcher (Bỏ toàn bộ deadlock & chuẩn hóa $\varepsilon_g = \sqrt{L^2 + W^2}$)

- **Quy tắc dừng & thất bại thống nhất toàn repository (`schema_version = 4`):**
  1. **Chỉ 3 trường hợp tính là thất bại (`FAIL`) / dừng sớm ngoài chạm đích:**
     - **Va chạm người** (`HC`, `robot_human`),
     - **Va chạm tường / vật cản tĩnh** (`WC` + `SC`, `robot_wall` / `robot_static_obstacle`),
     - **Timeout** (`time_budget`, Hard Timeout).
  2. **Bỏ toàn bộ quy định, dừng sớm và đánh giá deadlock:**
     - Gỡ bỏ `_update_deadlock_monitor` và `end_reason="deadlock_freezing"` khỏi [lifecycle.py](../../../src/narrow_nav/simulation/lifecycle.py).
     - Gỡ bỏ `analyze_wait_and_deadlock`, `POLICY_DEADLOCK_FAILURE`, `DEADLOCK`, `deadlock_fp_effective`, `deadlock_s`, `wait_and_deadlock` khỏi [p5_protocol.py](../../../src/narrow_nav/evaluation/p5_protocol.py) và [p5_protocol_v1.yaml](../../../configs/evaluation/p5_protocol_v1.yaml) (giữ `stall_diagnostics` thuần động học chỉ để đo `stalled_time_st_s`, không dừng hay đánh fail episode; từ chối `terminate_on_deadlock: true`).
     - Gỡ bỏ `FP` khỏi hard constraint & `episode_task_pass` trong [metrics.py](../../../src/narrow_nav/evaluation/metrics.py) và cột `FP` trong [reporting.py](../../../src/narrow_nav/evaluation/reporting.py) (giữ nguyên toàn bộ artifact 08F đóng băng để `verify_release.py` tiếp tục PASS).
     - Gỡ bỏ `deadlock_state`, `is_deadlock`, `deadlock_status`, `deadlock_type` khỏi [ground_truth.py](../../../src/narrow_nav/dataset/ground_truth.py) và `online_deadlock_label` khỏi [gt_primitives_v1.yaml](../../../configs/dataset/gt_primitives_v1.yaml).
  3. **Ngưỡng chạm đích theo đường kính hình tròn ngoại tiếp footprint:**
     - Từ footprint vật lý Mecanum đã kiểm chứng trên MuJoCo (`L = 0,24164 m`, `W = 0,22700 m`):
       $$\varepsilon_g = \sqrt{L^2 + W^2} = \sqrt{0{,}24164^2 + 0{,}22700^2} = 0{,}331540177957\text{ m} \approx 0{,}33154018\text{ m}$$
     - Chạm đích khi $d(\text{robot}, \text{goal}) \le \varepsilon_g$ (`goal_comparison: le`, `goal_strict_inequality: false`) trong [p5_protocol_v1.yaml](../../../configs/evaluation/p5_protocol_v1.yaml) và [p5_dataset.yaml](../../../configs/experiments/p5_dataset.yaml), đồng bộ kiểm tra bằng `compute_footprint_circumscribed_diameter_m()`.


---

## Bổ sung bộ chỉ số không gian hẹp theo Kirby (2010) & Vega et al. (2018, 2019)

- **Kiến trúc độc lập engine:** Bổ sung `WorldCollision.ray_distance()` trong [world_geometry.py](../../../src/narrow_nav/simulation/world_geometry.py) (giao tia 2D giải tích với `Rectangle`, `RotatedRectangle`, `Circle` — đã kiểm chứng trùng khớp `mujoco.mj_ray` sai số `< 1e-6 m`) và triển khai [narrow_space_psc.py](../../../src/narrow_nav/evaluation/narrow_space_psc.py) (`NarrowSpacePSCConfig`, `compute_kirby_vega_intrusion`, `NarrowSpacePSCEvaluator`), cấu hình phiên bản hóa dưới `quality_metrics.narrow_space_psc` trong [p5_protocol_v1.yaml](../../../configs/evaluation/p5_protocol_v1.yaml) và tích hợp tự động vào `evaluate_p5_episode()` trong [p5_protocol.py](../../../src/narrow_nav/evaluation/p5_protocol.py).
- **Tập chỉ số xuất đồng bộ (`quality_metrics.social.narrow_space_psc` và `evaluation_summary`, chỉ dùng để đánh giá chất lượng — KHÔNG là PASS/FAIL hay điều kiện dừng):**
  - `ISC` (`intimate_space_compliance_isc`): tỷ lệ tick duy trì khoảng hở bề mặt $d_{\text{surf}} \ge d_{\text{intimate}} = 0{,}25\text{ m}$.
  - `PSC_adapt` (`psc_adapt`): tỷ lệ tick thỏa $\max_i I_i^{\text{adj}}(t) < \tau_{\text{ps}} = 0{,}50$ theo hàm Gauss bất đối xứng Kirby (2010) ($\sigma_0 = 0{,}80\text{ m}$, $k_v = 0{,}50\text{ s/m}$, tỷ lệ $1 : \tfrac{2}{3} : \tfrac{1}{2}$) kết hợp co giãn phương sai theo tường Vega et al. (2018, 2019) có sàn an toàn thân mật $\sigma_{\min}$.
  - `PSC_active` (`psc_active`): miễn phạt pha robot đã dừng nhường đường ($v_R \le 0{,}05\text{ m/s}$).
  - `PSC_classic_1.2m` (`psc_classic_1_2m`): đối chứng vòng tròn Hall $1{,}20\text{ m}$.
  - `PII_sec` (`pii_s`): tích phân phơi nhiễm $\sum_t \max_i I_i^{\text{adj}}(t)\,\Delta t$ (giây).
  - `Min_Surf_Dist_m` (`min_surf_dist_m`) và `Passing_Speed_mps` (`passing_speed_mps`): khoảng hở bề mặt nhỏ nhất và tốc độ robot tại chính thời điểm lướt gần nhất $t^* = \arg\min_t d_{\text{surf}}(t)$.
- **Kiểm chứng:** [test_narrow_space_psc.py](../../../tests/simulation/test_narrow_space_psc.py) đạt `6/6 PASS`.
