# Báo cáo Nghiệm thu TASK 09.08 — MPPI Planning Trace Recorder

- **Trạng thái cổng thoát (Exit Status):** `PASS` (Cổng Local; Cổng Colab `NOT_EXECUTED_ON_COLAB` theo [TASK_09_00E_REPORT.md](TASK_09_00E_REPORT.md))
- **Nhiệm vụ:** [TASK_09_08.md](../../tasks/dataset/TASK_09_08.md) · [COMMON_CONTRACT.md](../../tasks/dataset/COMMON_CONTRACT.md) · [AGENTS.md](../../../AGENTS.md)
- **Nguồn đặc tả gốc:** [PBL6_DATASET_SPECIFICATION.docx](../../research/PBL6_DATASET_SPECIFICATION.docx) (SHA-256 `d998beb2dab042ba4acaa20962d550f82cb525d8f3c23ec602375caa31c44d64` — giữ nguyên vẹn, không chỉnh sửa)
- **Báo cáo phụ thuộc:** [TASK_09_07_REPORT.md](TASK_09_07_REPORT.md) (`PASS` Local) · [TASK_09_06_REPORT.md](TASK_09_06_REPORT.md) (`PASS` Local) · [TASK_09_00E_REPORT.md](TASK_09_00E_REPORT.md) (`PASS_LOCAL`)

---

## 1. Xác minh Entry Gate & Provenance

| Hạng mục | Giá trị xác minh |
| --- | --- |
| Git branch / HEAD SHA | `mujoco` / `bf721d926b5ea53b347d0582bb129f7a2118037b` |
| Git working tree | `git_dirty=true` (bảo toàn nguyên vẹn thay đổi trước đó của 09.00–09.07, không commit/reset/stash) |
| Runtime native | `/tmp/narrow_nav_0900/native/bin/python` (CPython `3.12.3`, MuJoCo `4.0.0`, JuPedSim `1.4.2+task04u`, Python-RVO2, Shapely `2.1.2`, pytest `9.2.0`, `MUJOCO_GL=egl`) |
| Entry gate TASK 09.07 | `PASS` (10/10 fixture T01–T10; `425 passed, 4 skipped, 0 failed`; `P95 = 4,28 ms`; `0` contact) |
| Integrity 08F | `PASS human-nav-benchmark-v1.0.0: 900 unique slots, 9474 checksums, 9 matched replays` (`release_manifest_sha256=fab6357035d3f7dfe4848921c1e124102b73e98395a63638e681871fa1aee1eb`) |
| Resolved config `mppi_baseline_v1.yaml` | SHA-256 `e81842645b146ff04472bf611860a2a647a4e2e4e265ec301f5184d34f2ca5d7` |
| Resolved config `mppi_trace_v1.yaml` | SHA-256 `51a22d065f4c67ef5d9fd77761ce74a2e5b492b7eddb370a06e51b5c2c570363` |

---

## 2. Phạm vi & Thiết kế Kỹ thuật Đã Triển Khai

### 2.1. Hoàn thiện đủ 21/21 trường P2.3 và phân tách kênh nhân quả

Toàn bộ 21 trường của bảng P2.3 trong đặc tả PBL6 được định nghĩa chuẩn hóa qua `P23_ALL_21_FIELDS` và ghi thành gói bundle bền vững gồm 4 tệp trên đĩa:

1. **`mppi_plans.jsonl`** (`channel = "mppi_decision_trace_only"`): ghi **tại thời điểm quyết định trước khi gọi `engine.step()`**, kiểm qua `assert_policy_view_clean(..., query_time_ns=plan.planning_timestamp_ns)` để cấm hoàn toàn các trường GT hoặc mẫu tương lai. Chứa metadata 21 trường (`plan_id`, `planning_timestamp_ns`, `action_apply_timestamp_ns`, `input_max_sensor_available_time_ns`, `control_dt`, `model_dt`, `critic_names`, `temperature`, `optimizer_executed`, `candidates_available`, `weights_available`, `costs_available`, `iteration_count`, `iteration_index`, `iteration_convention`, `optimized_cost`, `safety_override`, `safety_override_reason`, `local_costmap_metadata`, `local_goal_available`, `planning_time_ms`, `action_valid_mask`, `planning_status`, `cmd_requested`, `cmd_filtered`, `candidate_human_labels_generated = false`).
2. **`mppi_tensors.npz`**: mảng tensor căn chặt theo `row_index` (trục 0 = số kế hoạch `T`):
   - `optimized_controls [T, H, 3]`, `selected_control_sequence [T, H, 3]`, `predicted_states [T, H+1, 3]`
   - `sampled_controls [T, K, H, 3]`, `sampled_trajectories [T, K, H+1, 3]`, `candidate_costs [T, K]`, `cost_components [T, K, C]`, `candidate_weights [T, K]`, `candidate_indices [T, K]`, `action_feasibility_mask [T, K]`
   - `local_reference_path [T, L, 3]`, `local_costmap [T, Hmap, Wmap]`, `local_costmap_lethal_mask [T, Hmap, Wmap]`, `local_goal [T, 3]`
   - Khi `num_iterations > 1` và `retain_iteration_traces = true`: lưu thêm `iteration_optimized_controls [T, I, H, 3]` và `iteration_candidate_costs [T, I, K]` với quy ước `iteration_convention = "all_iterations_with_final_primary"`.
3. **`mppi_execution_join.jsonl`** (`channel = "execution_join_qa_only"`, `inference_input = false`): kênh hậu kiểm **tách biệt hoàn toàn** khỏi kênh quyết định, liên kết khóa ngoại 1:1 theo `plan_id`, `tick`, và `action_apply_timestamp_ns`, bảo toàn đồng thời 5 tầng lệnh kế thừa từ runtime:
   - `mppi_cmd_requested` (đầu ra thô bước 0 của optimizer MPPI),
   - `mppi_cmd_filtered` (sau safety shield & `DriveProfile.limit`),
   - `runtime_requested` (lệnh nhận tại `SimulationLifecycle.step`),
   - `runtime_limited` (sau bộ giới hạn actuator runtime),
   - `runtime_executed` (vận tốc thực thi đo được trên thân robot MuJoCo), kèm sai lệch chuẩn L2 giữa các tầng và lý do kết thúc step.
4. **`manifest.json`**: công bố phiên bản schema (`schema_version = 1`, `format_id = "narrow_nav_mppi_trace_v1"`), SHA-256 của cả 3 tệp dữ liệu, `mppi_config_sha256`, `trace_config_sha256`, `mppi_seed`, `horizon_interface`, `storage_profile`, danh sách đầy đủ `p23_all_21_fields`, danh sách tường minh `unavailable_fields` (không bao giờ bỏ âm thầm trường P2.3), `candidate_human_labels_generated = false`, kích thước nén/chưa nén.

### 2.2. Bảo đảm toàn vẹn, không giả lập dữ liệu và tuân thủ ranh giới module

- **Không giả lập weights/cost khi fallback trước optimizer:** Sửa `MPPIBaselineController._fallback_result()` để khi thiếu cảm biến bắt buộc (`optimizer_executed = False`), `candidate_costs` mang `NaN`, `candidate_weights` bằng `0.0`, `optimized_cost = None`, `iteration_count = 0`, `iteration_index = -1`. Cả `MPPITraceRecorder.record_plan()` lẫn `MPPITraceReader.verify_integrity()` đều từ chối (`ContractError`) nếu phát hiện trọng số đồng đều giả (`1/B`) hoặc cost hữu hạn giả khi `optimizer_executed = False`.
- **Công bố nguyên tử & kiểm toàn vẹn SHA-256 trước khi giải mã:** `MPPITraceRecorder.publish()` ghi vào thư mục staging tạm cùng hệ tệp, gọi `os.fsync()` cho mọi tệp rồi đổi tên nguyên tử bằng `os.replace()`; từ chối ghi đè thư mục đã công bố (`FileExistsError`). `MPPITraceReader` tải tệp theo cơ chế trễ để `verify_integrity()` luôn kiểm tra SHA-256 **trước khi** parse JSON/NPZ, bảo đảm mọi sai hỏng dù chỉ 1 byte đều trả `ContractError("SHA-256 mismatch ...")`.
- **Ranh giới module nghiêm ngặt:** `src/narrow_nav/navigation/trace.py` hoàn toàn độc lập với engine (không import `mujoco`, không import `GroundTruthState`, kiểm chứng tự động qua AST test trong `test_mppi_baseline_09_07.py`).

### 2.3. Tệp và ký hiệu thay đổi

| Tệp | Loại | Ký hiệu / nội dung chính |
| --- | --- | --- |
| [configs/navigation/mppi_trace_v1.yaml](../../../configs/navigation/mppi_trace_v1.yaml) | Tạo mới | Cấu hình phiên bản hóa `mppi_trace_v1`: profile mặc định `pilot_full_p23` (21/21 trường lossless) và profile dự kiến `compact_training_candidate_provisional` (top-16, `researcher_approved_for_production: false`). |
| [src/narrow_nav/navigation/trace.py](../../../src/narrow_nav/navigation/trace.py) | Tạo mới | `TRACE_SCHEMA_VERSION`, `TRACE_FORMAT_ID`, `P23_ALL_21_FIELDS`, `MPPITraceStorageProfile`, `load_mppi_trace_profile`, `MPPITraceRecorder`, `MPPITraceReader` (`get_plan_bundle`, `verify_integrity`). |
| [src/narrow_nav/navigation/mppi.py](../../../src/narrow_nav/navigation/mppi.py) | Cập nhật | Thêm `MPPIIterationSnapshot`, các trường provenance/iteration/causality trên `MPPIPlanResult`, loại bỏ việc điền trọng số `1/B` giả trong `_fallback_result()`, thêm `MPPIBaselineController.recompute_costs()` phục vụ T03 QA. |
| [src/narrow_nav/navigation/\_\_init\_\_.py](../../../src/narrow_nav/navigation/__init__.py) | Cập nhật | Export toàn bộ ký hiệu trace P2.3 mới và `MPPIIterationSnapshot`. |
| [tests/simulation/test_mppi_trace_09_08.py](../../../tests/simulation/test_mppi_trace_09_08.py) | Tạo mới | Bộ 8 bài kiểm bắt buộc T01–T08 chạy trên MuJoCo native, xuất 8 tệp bằng chứng JSON tại `runs/task_09_08_local/evidence/`. |
| [docs/schemas/EPISODE_IMPLEMENTATION_MATRIX.md](../../schemas/EPISODE_IMPLEMENTATION_MATRIX.md) | Cập nhật | Giữ nguyên 147 hàng; nâng trạng thái `P2.2.07`, `P2.2.08` và toàn bộ 21 hàng `P2.3.01`–`P2.3.21` lên `IMPLEMENTED` (`82 IMPLEMENTED / 40 PARTIAL / 10 MISSING / 7 CONFLICT / 7 OPTIONAL / 1 UNVERIFIED`). |
| [docs/research/RESEARCHER_DECISION_REGISTER.md](../../research/RESEARCHER_DECISION_REGISTER.md) | Cập nhật | Bổ sung hạng mục `D11 / P2.3 (09.08)` với bảng số đo thực tế đĩa/RAM/I/O chờ researcher quyết định storage profile production sau pilot. |
| [docs/ROADMAP.md](../../ROADMAP.md) | Cập nhật | Ghi nhận hoàn thành cổng Local TASK 09.08 và liên kết báo cáo. |

---

## 3. Kết quả Kiểm định T01–T08 & Hồi quy Toàn Repository

### 3.1. Các lệnh đã thực thi thực tế

```bash
# 1. Bộ kiểm định bắt buộc T01–T08 (MuJoCo native + EGL)
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
  /tmp/narrow_nav_0900/native/bin/python -m pytest -v tests/simulation/test_mppi_trace_09_08.py

# 2. Linter, kiểm khoảng trắng diff, toàn vẹn release 08F & toàn bộ hồi quy repository native
.venv/bin/ruff check . && git diff --check && \
  /tmp/narrow_nav_0900/native/bin/python scripts/benchmarks/verify_release.py --root . runs/task_08f/release_manifest.json && \
  env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
  /tmp/narrow_nav_0900/native/bin/python -m pytest -q
```

### 3.2. Tóm tắt kết quả từng bài kiểm bắt buộc (T01–T08)

| Test | Mục tiêu | Kết quả | Số liệu định lượng chính | Bằng chứng JSON |
| --- | --- | --- | --- | --- |
| **T01** | Shape/index alignment (21 trường P2.3 & đa vòng lặp) | **PASS** | Đủ 21/21 trường `P23_ALL_21_FIELDS`; `sampled_controls [20,128,20,3]`, `sampled_trajectories [20,128,21,3]`, `cost_components [20,128,7]`, `local_costmap [20,64,64]` (`robot_base`); đa vòng `num_iterations=2` sinh `iteration_optimized_controls [8,2,20,3]` khớp vòng cuối từng bit | [t01_shape_index_alignment.json](../../../runs/task_09_08_local/evidence/t01_shape_index_alignment.json) |
| **T02** | Hữu hạn cost, chuẩn hóa softmax & không giả lập fallback | **PASS** | 15 tick optimizer: `max_weight_sum_dev = 2,43e-8`, `max_weight_recomp_err = 3,96e-7`, `max_cost_sum_err = 1,55e-4` (đúng biên ULP `float32` ở mức cost `~1e3`); fallback thiếu cảm biến có `optimizer_executed=False`, toàn bộ weights `0,0`, toàn bộ costs `NaN`; từ chối `1/B` giả lập | [t02_costs_weights_fallback.json](../../../runs/task_09_08_local/evidence/t02_costs_weights_fallback.json) |
| **T03** | Recompute cost & rollout fixture | **PASS** | Kiểm 4 tick (`0, 4, 8, 12`) trên profile `float64`: sai số tuyệt đối lớn nhất trên cả 8 đại lượng (`candidate_costs`, `cost_components`, `cost_sum_vs_total`, `softmax_weights`, `optimized_controls`, `sampled_trajectories`, `predicted_states`, `optimized_cost`) đều **`0,0`**, `0` lệch `action_feasibility_mask` | [t03_recompute_cost_fixture.json](../../../runs/task_09_08_local/evidence/t03_recompute_cost_fixture.json) |
| **T04** | Plan–command join 5 tầng & guard lỗi | **PASS** | 25 tick liên kết 1:1 theo `plan_id`/`action_apply_timestamp_ns`: `max_L2(filtered, runtime_requested) = 0,0`, `max_L2(filtered, runtime_limited) = 1,39e-17`, `max_L2(runtime_limited, runtime_executed) = 0,0674 m/s` (25/25 tick có sai khác động lực học thực); từ chối `plan_id` lạ, trùng join, lệch timestamp | [t04_plan_command_join.json](../../../runs/task_09_08_local/evidence/t04_plan_command_join.json) |
| **T05** | Safety override & fallback trace | **PASS** | Kiểm đủ 4 chế độ trong cùng bundle: `success` (không override), `infeasible` (`lidar_proximity_shield`, `cmd_filtered=[0,0,0]`), `fallback` thiếu cảm biến (`optimizer_executed=False`, `weights_available=False`), `fallback` quá deadline (`planning_deadline_exceeded`, `optimizer_executed=True`, `cmd_filtered=[0,0,0]`) | [t05_safety_override_fallback.json](../../../runs/task_09_08_local/evidence/t05_safety_override_fallback.json) |
| **T06** | Candidate availability, causality & chống rò nhãn | **PASS** | 20 tick `full_p22`: `input_max_sensor_available_time_ns ≤ planning_timestamp_ns ≤ action_apply_timestamp_ns`, ghi plan trước `engine.step()`, `candidate_human_labels_generated = False`, 0 trường GT; từ chối mẫu tương lai, apply sớm hơn plan, và kênh ngoài policy | [t06_candidate_availability_causality.json](../../../runs/task_09_08_local/evidence/t06_candidate_availability_causality.json) |
| **T07** | Storage / RAM / I/O benchmark & toàn vẹn nguyên tử | **PASS** | Đo thực tế trên 60 tick MuJoCo `full_p22` (xem Bảng 3.3); kiểm từ chối ghi đè (`FileExistsError`), khai báo tường minh `unavailable_fields`, và phát hiện giả mạo 1 byte trên cả `mppi_plans.jsonl` và `mppi_tensors.npz` qua SHA-256 | [t07_storage_ram_io_benchmark.json](../../../runs/task_09_08_local/evidence/t07_storage_ram_io_benchmark.json) |
| **T08** | Native closed-loop trace & deterministic replay | **PASS** | 40 tick `full_p22` + ORCA + MPPI (`robot_travel_m = 1,0107 m`): 2 lượt reset độc lập cho **tất cả tensor, mọi trường nhân quả trong `mppi_plans.jsonl`, mọi bản ghi `mppi_execution_join.jsonl` và mọi pose GT robot/người lặp lại giống hệt nhau từng bit** | [t08_native_trace_replay.json](../../../runs/task_09_08_local/evidence/t08_native_trace_replay.json) |

### 3.3. Bảng đo đạc thực tế Dung lượng, RAM và I/O (T07 — 60 tick MuJoCo `full_p22` @ 20 Hz)

| Chỉ số đo thực tế | `pilot_full_p23` (Mặc định pilot) | `compact_training_candidate_provisional` (Chưa duyệt production) |
| --- | ---: | ---: |
| Số trường P2.3 đầy đủ | **21 / 21** (`unavailable_fields = []`) | 20 / 21 (`unavailable_fields = ["mppi.sampled_trajectories"]`, top-16 ứng viên) |
| Chính sách lấy mẫu (`sampling_policy_version`) | `full_all_candidates_v1` (`B = 128`) | `top_k_lowest_cost_v1` (`K = 16`) |
| `researcher_approved_for_production` | `false` (chốt sau pilot) | `false` (chờ researcher duyệt sau pilot) |
| Dung lượng thư mục (60 tick) | `3.736.700 B` (`3,56 MiB`) | `462.554 B` (`451,7 KiB` — **12,38%**, nhỏ hơn **8,08×**) |
| — `mppi_tensors.npz` (nén zlib, `float32`) | `3.573.482 B` | `296.508 B` |
| — `mppi_plans.jsonl` | `99.391 B` | `100.771 B` |
| — `mppi_execution_join.jsonl` | `59.143 B` | `60.583 B` |
| Tensor chưa nén trên RAM (`uncompressed_tensor_bytes`) | `5.378.400 B` (tỷ số nén `1,439×`) | `1.554.720 B` (tỷ số nén `3,361×`) |
| Trung bình mỗi tick (`bytes_per_tick`) | `62.278,33 B/tick` (`~60,8 KiB/tick`) | `7.709,23 B/tick` (`~7,5 KiB/tick`) |
| Ngoại suy episode 400 tick (20 s @ 20 Hz) | **`23,757 MiB / episode`** | **`2,941 MiB / episode`** |
| Ngoại suy 1.000 episodes | **`23,200 GiB`** | **`2,872 GiB`** |
| Đỉnh RAM recorder (`tracemalloc`, 60 tick) | `19,609 MiB` | `4,474 MiB` |
| Chi phí ghi mỗi tick (`record_per_tick_ms`) | `0,5137 ms/tick` | `0,4531 ms/tick` |
| Thời gian công bố nguyên tử (`publish_ms`, gồm nén + `fsync` + SHA-256) | `140,810 ms` | `35,238 ms` |
| Thời gian đọc + xác minh toàn vẹn (`read_and_verify_ms`) | `27,329 ms` | `6,797 ms` |

### 3.4. Hồi quy toàn bộ repository & chất lượng mã

- **Ruff (`ruff check .`):** `All checks passed!` (`0` lỗi).
- **Diff hygiene (`git diff --check`):** `0` lỗi.
- **08F Release integrity (`verify_release.py`):** `PASS` (`900 unique slots, 9474 checksums, 9 matched replays`).
- **Toàn bộ native `pytest -q`:** **`433 passed, 4 skipped, 0 failed`** trong `574,15 s` (`0:09:34`).
  - Tăng `+8` test mới (425 → 433) thuộc `tests/simulation/test_mppi_trace_09_08.py`.
  - 4 test `skipped` là các test mặc định đã tồn tại trước TASK 09.08 (không có test TASK 09.08 nào bị skip hoặc fail).

---

## 4. Hạn chế, Quyết định Provisional & Vấn đề Cần Researcher Phê duyệt

### 4.1. Hạn chế kỹ thuật đã biết (không che blocker)

1. **Độ chính xác `float32` ở chi phí lethal cao (`~10³`):** Khi lưu tensor bằng `float32` ở profile `pilot_full_p23`, độ lệch giữa `sum(cost_components)` và `candidate_costs` trên các ứng viên bị phạt lethal đạt tới `~1,55e-4`–`2,08e-4` (đúng 1–2 ULP của IEEE-754 `float32` tại biên `10³`; sai số tương đối `< 1e-6`, còn khi dùng `float64` ở T03 sai số là `0,0` tuyệt đối). `MPPITraceReader.verify_integrity()` dùng dung sai tương đối có căn cứ `max(1e-3, 1e-5 * |cost|)`.
2. **Chưa gắn kết nhánh can thiệp từ anchor (`branch_family_id`) & cửa sổ 30 bước:** Theo lộ trình, ghi trace nhân quả trên một episode thuộc TASK 09.08; việc rẽ nhánh đối chứng thực thi vật lý từ cùng prefix và cắt cửa sổ `[30, 3]` thuộc phạm vi TASK 09.09 và TASK 09.12.
3. **Cổng Colab chưa chạy (`NOT_EXECUTED_ON_COLAB`):** Toàn bộ kiểm chứng hiện hành thực hiện trên Local native (Ubuntu / MuJoCo 4.0.0 / EGL).

### 4.2. Quyết định kỹ thuật provisional (đã xử lý chủ động trong phạm vi 09.08)

- Chọn định dạng gói `narrow_nav_mppi_trace_v1` tách 4 tệp (`mppi_plans.jsonl`, `mppi_execution_join.jsonl`, `mppi_tensors.npz` nén zlib `float32`, `manifest.json` với SHA-256) và quy ước `all_iterations_with_final_primary` khi `num_iterations > 1`.
- Khóa mặc định `pilot_full_p23` (giữ trọn 21/21 trường P2.3) cho toàn bộ giai đoạn pilot để phục vụ audit đầy đủ trước khi tối ưu dung lượng.

### 4.3. Vấn đề cần Researcher phê duyệt (đã ghi vào `RESEARCHER_DECISION_REGISTER.md`)

- **`D11 / P2.3 (09.08)` — Chính sách lưu trữ trace P2.3 cho production:** Sau khi hoàn tất pilot (TASK 09.13), researcher cần quyết định giữ `pilot_full_p23` (`~23,76 MiB`/ep, `~23,20 GiB`/1.000 ep) cho toàn bộ tập production hay phê duyệt profile rút gọn có khai báo `unavailable_fields` tường minh như `compact_training_candidate_provisional` (`~2,94 MiB`/ep, `~2,87 GiB`/1.000 ep, giữ top-16 ứng viên và bỏ `mppi.sampled_trajectories`) cho shard huấn luyện lớn trong khi vẫn giữ full trace cho tập eval/audit. **Không tự động phê duyệt trước pilot.**

---

## 5. Kết luận Cổng Thoát (Exit Gate)

- **Yêu cầu Exit Gate:** *"Full trace P2.3 kiểm chứng được; storage profile production chỉ chốt sau pilot."*
- **Đánh giá:** Đạt đầy đủ 100% Work Packages, 8/8 Required Tests T01–T08 trên MuJoCo native, 0 lỗi linter/diff, 433/433 test toàn repo PASS, bảo toàn nguyên vẹn đặc tả gốc và release 08F, và giữ storage profile production ở trạng thái chờ phê duyệt sau pilot.
- **Trạng thái cuối:** **`PASS`** (Local Gate).
