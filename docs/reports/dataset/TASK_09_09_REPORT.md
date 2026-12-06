# Báo cáo Nghiệm thu TASK 09.09 — Closed-Loop Interaction & Counterfactual Action Branches

> **Profile thu hiện hành (2026-11-29).** Intel RealSense D435i VGA thu Depth và RGB ở `640×480`, chung lịch mặc định `30 fps` và trễ công bố `40 ms`. Tâm quang học Depth cao `0,50 m` và trục nhìn hướng lên `5°`. Hai camera dùng nội chuẩn riêng và ngoại chuẩn theo D435i tham chiếu. Các kết quả bên dưới giữ cấu hình của lượt kiểm thử đã ghi. [Quyết định D04](../../research/RESEARCHER_DECISION_REGISTER.md#d04-vga--độ-phân-giải-và-nhịp-thu-depthrgb) · [Profile và lệnh thu](../../MUJOCO_D435I_DEPTH.md#thu-ảnh-nguồn-640480)

- **Trạng thái cổng Local:** `PASS`
- **Trạng thái cổng Colab:** `NOT_EXECUTED_ON_COLAB` (không chặn cổng Local; áp dụng trước khi phân công thu trên Colab theo `09.00E` / `09.11C`)
- **Nhiệm vụ:** [TASK_09_09.md](../../tasks/dataset/TASK_09_09.md) · [COMMON_CONTRACT.md](../../tasks/dataset/COMMON_CONTRACT.md)
- **Nguồn đặc tả gốc (không sửa đổi):** [PBL6_DATASET_SPECIFICATION.docx](../../research/PBL6_DATASET_SPECIFICATION.docx) (SHA-256 `d998beb2dab042ba4acaa20962d550f82cb525d8f3c23ec602375caa31c44d64`)
- **Tài liệu liên kết:** [Ma trận P1–P5 (147 hàng)](../../schemas/EPISODE_IMPLEMENTATION_MATRIX.md) · [Hồ sơ quyết định researcher](../../research/RESEARCHER_DECISION_REGISTER.md) · [Lộ trình](../../ROADMAP.md)

---

## 1. Tóm tắt điều hành

TASK 09.09 hoàn thiện hạ tầng tạo cặp hành động–phản ứng người hợp lệ trong vòng kín MuJoCo để phục vụ huấn luyện Action-Conditioned World Model (`M1–M3`) mà không làm hỏng ranh giới nhân quả, không vô hiệu safety để tạo va chạm nhân tạo, không biến ứng viên MPPI chưa thực thi thành nhãn người và không bịa trạng thái tương lai sau terminal.

Toàn bộ 4 Work Packages và 10 bài kiểm thử bắt buộc (`T01`–`T10`) đã được triển khai và xác minh trên môi trường MuJoCo native (`MuJoCo 4.0.0`, `pyrvo2`, `JuPedSim 1.4.2+task04u`, `EGL` headless):

- **TASK 09.09 Native Gate (`tests/simulation/test_action_branching_09_09.py`):** `10 passed, 0 failed, 0 skipped` (`120,96 s`).
- **Hồi quy toàn repository (`pytest -q`):** `454 passed, 4 skipped, 0 failed` (`1067,39 s` — 0 hồi quy trên toàn bộ 444 bài kiểm trước đó của 08F và 09.01–09.10).
- **Kiểm tra tĩnh & 08F release integrity:** `.venv/bin/ruff check .` (`0` lỗi), `git diff --check` (`0` lỗi), `verify_release.py` 08F (`PASS`, 900 slots, 9.474 checksums, 9 matched replays).
- **Cập nhật Ma trận P1–P5:** Giữ đúng `147` hàng; nâng `7` hàng lên `IMPLEMENTED` (`P1.02b`, `P2.2.06b`, `P4.05`, `P4.06`, `P4.07`, `P4.08`, `P4.09`), nâng tổng tiến độ lên **`100 IMPLEMENTED, 29 PARTIAL, 8 MISSING, 2 CONFLICT, 7 OPTIONAL, 1 UNVERIFIED = 147`**.

---

## 2. Xác minh Entry Gate

| Task phụ thuộc | Trạng thái kế thừa (Cổng Local) | Thành phần kế thừa trực tiếp trong 09.09 | Báo cáo tham chiếu |
| --- | --- | --- | --- |
| TASK 09.01 | `PASS` | `catalog.json`, `MasterEpisodePlan` (`branch_family_id`, `split_group_id`, `split`, `shortest_feasible_path_m`) | [TASK_09_01_REPORT.md](TASK_09_01_REPORT.md) |
| TASK 09.02 | `PASS` | `cooperation_v1.yaml`, `resolve_cooperation_settings`, `build_cooperation_runtime_config`, `CooperationController` (`H1`–`H3`, `steady`, `stop_go_turn`) | [TASK_09_02_REPORT.md](TASK_09_02_REPORT.md) |
| TASK 09.06 | `PASS` | `CausalSensorSynchronizer`, `aggregate_action_interval`, `SensorCalibrationBundle`, `SensorHumanTracker`, `PolicyObservationReader`, `assert_policy_view_clean` | [TASK_09_06_REPORT.md](TASK_09_06_REPORT.md) |
| TASK 09.07 | `PASS` | `mppi_baseline_v1.yaml`, `MPPIBaselineController`, swept-corridor LiDAR + track safety shield, `DriveProfile` | [TASK_09_07_REPORT.md](TASK_09_07_REPORT.md) |
| TASK 09.08 | `PASS` | `mppi_trace_v1.yaml`, `MPPITraceRecorder`, `MPPITraceReader.verify_integrity()` | [TASK_09_08_REPORT.md](TASK_09_08_REPORT.md) |
| TASK 09.10 | `READY_WITH_LIMITATIONS` (`11/11` native PASS) | `p5_protocol_v1.yaml`, `evaluate_p5_episode` (tích hợp QA P5 không ép nhãn/outcome) | [TASK_09_10_REPORT.md](TASK_09_10_REPORT.md) |

Toàn bộ Entry Gate của TASK 09.09 (`09.02`, `09.06`, `09.07`, `09.08`) đều đạt `PASS` trên cổng Local.

---

## 3. Phạm vi và Thiết kế Triển khai (Work Packages)

### 3.1. WP1 — Replay Common-Prefix Đầy đủ & Xác minh Parity Mật mã học

- Kế thừa nguyên tắc common-prefix từ 08F/09.01 và thực thi qua `execute_branch_family` / `_execute_single_branch_from_reset` trong [action_branching.py](../../../src/narrow_nav/dataset/action_branching.py).
- Mỗi nhánh được khởi chạy sạch từ `reset(seed=episode_seed)`, replay deterministic đầy đủ tối thiểu `2,0 s` (`40` tick `50 ms` = `21` mốc quan sát / `20` khoảng `100 ms`) đến đúng `anchor_time_ns` (bội của `100 ms`). Tuyệt đối **không** reset nhánh từ pose thô đơn lẻ.
- Tại `anchor_time_ns`, trước khi nhánh phân kỳ, hệ thống tính chữ ký SHA-256 độc lập cho 5 tầng trạng thái và bắt buộc **khớp từng bit** trên mọi nhánh trong cùng `branch_family_id`:
  1. `physics_gt_sha256`: toàn bộ quỹ đạo pose/twist robot và người từ `t = 0` đến `anchor_time_ns`.
  2. `human_backend_exogenous_sha256`: trạng thái nội bộ `CooperationController` (`backend.behavior`: `_encounters`, `_turn_completed`, `last_intents`, `last_time_ns`) và đối chiếu 100% lịch sự kiện ngoại sinh `exogenous_human_schedule` (`pause`, `turn`, `preferred_speed_mps`, `reaction_class_gt`).
  3. `sensor_queue_sha256`: toàn bộ mẫu cảm biến đến `anchor_time_ns` (Depth D435i `20 Hz` trễ `40 ms`, LiDAR `10 Hz`, IMU/Encoder/Odometry `100 Hz`).
  4. `tracker_state_sha256`: trạng thái `SensorHumanTracker` (`status`, `valid_mask`, ma trận track).
  5. `mppi_controller_sha256`: trạng thái và kết quả lập kế hoạch `MPPIBaselineController` tại anchor (`optimized_controls`, `sampled_controls`, `candidate_costs`, `cmd_filtered`).
- Bất kỳ sai lệch nào giữa các nhánh hoặc khi truyền vào `measure_branch_response_divergence` đều bị chặn bằng `ContractError`.

### 3.2. WP2 — Tách bạch Natural Closed-Loop vs Scripted/MPPI Intervention & Quy ước 50 ms → 100 ms

- Cấu hình khóa phiên bản tại [action_branching_v1.yaml](../../../configs/dataset/action_branching_v1.yaml) (SHA-256 `51e2f05cf91b813a8150de59f76cf76e4759e722c37314089e22456e8e25dcc7`) định nghĩa:
  - **Chế độ quan sát vòng kín tự nhiên (`observational_natural_closed_loop`):** `make_natural_closed_loop_spec()` chạy `MPPIBaselineController` liên tục sau anchor, `known_before_anchor = False`, luôn giữ `supports_counterfactual_causality_claim = False` (cấm tuyệt đối tuyên bố nhân quả đối chứng).
  - **Chế độ can thiệp đối chứng (`interventional_counterfactual`):**
    - 6 hồ sơ scripted khóa trước anchor `30 × 100 ms`: `scripted_advance`, `scripted_slow`, `scripted_stop`, `scripted_lateral_left`, `scripted_lateral_right`, `scripted_turn_left` (tôn trọng giới hạn động học Mecanum baseline `min_vx >= 0,0`, không dùng recovery lùi chủ động).
    - Ứng viên từ MPPI tại anchor: `make_mppi_selected_candidate_plan` lấy `selected_control_sequence` (`H = 20 @ 0,10 s = 2,0 s`) và nối dài lên `30` khoảng (`3,0 s`) theo `mppi_candidate_extension_policy` khai báo tường minh (`hold_zero_beyond_mppi_horizon` mặc định hoặc `hold_last_beyond_mppi_horizon`).
- Quy ước giữ lệnh `hold_100ms_two_50ms_subticks`: mỗi khoảng ứng viên `100 ms` được áp cố định qua 2 tick điều khiển gốc `50 ms`, dưới **swept-corridor LiDAR + track safety shield thuần quan sát luôn bật** (`safety_shield_active = True`, `stress_test_safety_disabled = False`) và `DriveProfile`.
- Toàn bộ 4 tầng lệnh gốc `50 ms` (`requested`, `filtered`, `limited`, `executed`) cùng `safety_override_mask` / `safety_override_reasons` được lưu tách bạch; tầng tổng hợp `10 Hz` dùng `aggregate_action_interval` trên đúng lát 2 subtick `[t_start, t_end]` (bảo toàn guard chống rò tương lai), tuyệt đối không thay chuỗi thực thi bằng plan dự kiến.

### 3.3. WP3 — Ngữ nghĩa Conditioning, Chống Nhãn Ứng viên Giả & Phân kênh Offline Supervision

- `build_action_conditioned_label_record` xuất tách bạch 2 mục tiêu conditioning cho nhánh `interventional_counterfactual`:
  - `requested_intervention_conditioning`: hợp lệ trên toàn bộ `valid_horizon_mask` (học phản ứng môi trường dưới intervention + limiter/safety đã khai báo).
  - `applied_sequence_conditioning`: hợp lệ trên `valid_horizon_mask & applied_matches_candidate_mask`, trong đó `applied_matches_candidate_mask[k]` chỉ `True` khi không có `safety_intervened_10hz_mask[k]` và sai lệch `‖applied_limited_10hz[k] - proposed_candidate_10hz[k]‖₂ ≤ 0,05`. Mọi khoảng bị safety shield hoặc bộ giới hạn gia tốc/vận tốc cắt gọt đều được đếm và che mask tường minh (`masked_out_safety_or_clip_count`).
- **Cấm tạo nhãn từ ứng viên chưa thực thi:** chỉ đúng `1` chuỗi thực thi vật lý trong MuJoCo được sinh nhãn; `B - 1 = 127` ứng viên MPPI không thực thi được ghi rõ `unexecuted_mppi_candidates_excluded_from_labels = 127`, `unexecuted_candidate_human_labels_generated = False`, và mọi bản ghi có `executed_in_simulator = False` bị `build_action_conditioned_label_record` từ chối bằng `ContractError`.
- **Phân kênh supervision ngoại tuyến:** chuỗi lệnh áp tương lai vòng kín (`closed_loop_future_applied_10hz`) mang cờ cứng `offline_dynamics_supervision_only = True`, `inference_available_at_anchor = False`.
- **Cắt cụt terminal không bịa tương lai:** khi nhánh dừng sớm trước `3,0 s` (như `goal_reached` hoặc `robot_contact`), các bước còn lại trong tensor `[30, ...]` mang `valid_horizon_mask = False` và giá trị `NaN`; mọi nỗ lực điền số hữu hạn sau terminal bị chặn bằng `ContractError`.

### 3.4. WP4 — Toàn vẹn Split Theo Family & Đo Phân kỳ Phản ứng Người Thật

- `validate_branch_family_splits` tích hợp trực tiếp với `MasterEpisodePlan` (09.01), cưỡng chế mỗi `branch_family_id` (`split_group_id == branch_family_id`) chỉ thuộc duy nhất một split (`train`, `validation` hoặc `test`) và từ chối mọi rò rỉ chéo split bằng `ContractError`.
- Kết quả (`outcome`, P5 summary, va chạm) phát sinh hoàn toàn tự nhiên từ MuJoCo dưới safety shield đang bật; `measure_branch_response_divergence` đo chênh lệch thực tế quỹ đạo người/robot giữa các nhánh cùng prefix (kể cả `H3` và cửa hẹp `ND w = 0,90 m` và đa engine `ORCA` + `JuPedSim SFM`).

---

## 4. Thay đổi Tệp và Symbol

| Tệp | Loại thay đổi | Symbol / Thành phần chính |
| --- | --- | --- |
| [configs/dataset/action_branching_v1.yaml](../../../configs/dataset/action_branching_v1.yaml) | Tạo mới | Profile khóa phiên bản `action_branching_v1` (timing, `hold_100ms_two_50ms_subticks`, `applied_match_tolerance_l2=0.05`, `hold_zero_beyond_mppi_horizon`, 6 scripted profiles) |
| [src/narrow_nav/dataset/action_branching.py](../../../src/narrow_nav/dataset/action_branching.py) | Tạo mới | `ActionBranchingConfig`, `load_action_branching_config`, `BranchCandidatePlan`, `make_natural_closed_loop_spec`, `make_scripted_candidate_plan`, `make_mppi_selected_candidate_plan`, `execute_branch_family`, `build_action_conditioned_label_record`, `validate_branch_family_splits`, `measure_branch_response_divergence` (không import `mujoco` trực tiếp — tuân thủ ranh giới module) |
| [tests/simulation/test_action_branching_09_09.py](../../../tests/simulation/test_action_branching_09_09.py) | Tạo mới | 10 bài kiểm cổng native `T01`–`T10` xuất 10 tệp bằng chứng JSON |
| [docs/schemas/EPISODE_IMPLEMENTATION_MATRIX.md](../../schemas/EPISODE_IMPLEMENTATION_MATRIX.md) | Cập nhật | Giữ `147` hàng; cập nhật `P1.01b`, `P1.02b`, `P2.2.06b`, `P3.in.05`, `P3.future`, `P4.05`–`P4.11` (`100 IMPLEMENTED / 29 PARTIAL / 8 MISSING / 2 CONFLICT / 7 OPTIONAL / 1 UNVERIFIED`) |
| [docs/research/RESEARCHER_DECISION_REGISTER.md](../../research/RESEARCHER_DECISION_REGISTER.md) | Cập nhật | Bổ sung 2 hàng tách bạch `D12a (09.09)` và `D12b (09.09)` vào bảng tổng hợp quyết định chờ researcher |
| [docs/ROADMAP.md](../../ROADMAP.md) | Cập nhật | Bổ sung tiến độ hoàn tất cổng Local TASK 09.09 và liên kết báo cáo |
| [docs/reports/dataset/TASK_09_09_REPORT.md](TASK_09_09_REPORT.md) | Tạo mới | Báo cáo nghiệm thu TASK 09.09 |

---

## 5. Provenance & Môi trường Thực thi

- **Repository / Nhánh:** `/home/haduckien/nav_ws`, nhánh `mujoco`
- **Git HEAD:** `bf721d926b5ea53b347d0582bb129f7a2118037b` (`git_dirty = true` — thay đổi TASK 09.09 chưa commit theo quy định)
- **Python & Native Runtime:** `/tmp/narrow_nav_0900/native/bin/python` (`CPython 3.12.3`, `MuJoCo 4.0.0`, `JuPedSim 1.4.2+task04u`, `pyrvo2`, `Shapely 2.1.2`, `pytest 9.2.0`, `MUJOCO_GL=egl`)
- **Checksum bảo toàn:**
  - `configs/dataset/action_branching_v1.yaml`: `51e2f05cf91b813a8150de59f76cf76e4759e722c37314089e22456e8e25dcc7`
  - `docs/research/PBL6_DATASET_SPECIFICATION.docx`: `d998beb2dab042ba4acaa20962d550f82cb525d8f3c23ec602375caa31c44d64` (nguyên vẹn)
  - `runs/task_08f/release_manifest.json`: `fab6357035d3f7dfe4848921c1e124102b73e98395a63638e681871fa1aee1eb` (nguyên vẹn)

---

## 6. Kết quả Kiểm thử Thực tế

### 6.1. Lệnh đã chạy và kết quả tổng hợp

| Hạng mục kiểm tra | Lệnh thực thi chính xác | Kết quả |
| --- | --- | --- |
| Bộ kiểm thử cổng TASK 09.09 (`T01–T10`) | `MUJOCO_GL=egl /tmp/narrow_nav_0900/native/bin/python -m pytest -v tests/simulation/test_action_branching_09_09.py` | **PASS** — `10 passed in 120.96s` |
| Static lint (`ruff`) | `.venv/bin/ruff check .` | **PASS** — `All checks passed!` (`0` lỗi) |
| Kiểm tra whitespace/diff | `git diff --check` | **PASS** — `0` lỗi |
| Toàn vẹn gói phát hành 08F | `/tmp/narrow_nav_0900/native/bin/python scripts/benchmarks/verify_release.py --root . runs/task_08f/release_manifest.json` | **PASS** — `900 unique slots, 9474 checksums, 9 matched replays` |
| Hồi quy đầy đủ toàn repository | `MUJOCO_GL=egl /tmp/narrow_nav_0900/native/bin/python -m pytest -q` | **PASS** — `454 passed, 4 skipped in 1067.39s` (`0 failed`) |

> **Ghi chú về 4 test `skipped` trong bộ hồi quy toàn repo:** Đây là 4 test pre-existing đã được ghi nhận nhất quán từ 09.00–09.10 (không thuộc `test_action_branching_09_09.py`; 100% bài kiểm của TASK 09.09 đều chạy native không skip).

### 6.2. Chi tiết 10 bài kiểm cổng `T01`–`T10` và số đo định lượng

| Test ID | Nội dung kiểm chứng | Trạng thái | Số đo & Bằng chứng định lượng | Tệp bằng chứng |
| --- | --- | --- | --- | --- |
| **T01** | Active human (`ORCA H1`) + Depth D435i (`128×160`) + LiDAR/Proprio + MPPI vòng kín tự nhiên | **PASS** | `data_regime = observational_natural_closed_loop`, `supports_counterfactual_causality_claim = False`, `depth_samples_total = 100`, `MPPITraceReader.verify_integrity()` đạt `100` plans, `collisions = 0`, người dịch chuyển tổng `1,4492 m` (`0,2320 m` né ngang sau anchor) | [t01_active_human_depth_mppi.json](../../../runs/task_09_09_local/evidence/t01_active_human_depth_mppi.json) |
| **T02** | Common-prefix parity toàn diện (vật lý GT, `CooperationController`, hàng đợi 5 cảm biến, tracker, MPPI) + negative guard | **PASS** | `3` nhánh (`advance`/`stop`/`lateral_right`) khớp từng bit tại `anchor_tick = 40` (`2,0 s`) qua `664` mẫu cảm biến, `overall_sha256 = a73011b8...e75bd50`; sửa 1 trường `mppi_controller_sha256` bị chặn bằng `ContractError` | [t02_common_prefix_parity.json](../../../runs/task_09_09_local/evidence/t02_common_prefix_parity.json) |
| **T03** | Lệnh `proposed`/`filtered`/`limited`/`executed`, quy ước giữ lệnh `100 ms` và mask can thiệp safety/clip | **PASS** | Trên `fa_head_on_w120` (ORCA `H2`, seed `90903`, anchor `2,0 s`, MPPI `H = 30`): `scripted_lateral_right` đạt `30` bước hợp lệ, **`19` bước `lidar_proximity_shield` can thiệp**, **`7` bước khớp dung sai `L2 ≤ 0,05`**, `23` bước bị mask khỏi `applied_sequence_conditioning`, **`0` va chạm**; `advance` khớp `21/30`, `stop` khớp `27/30`. *Đối soát `2026-12-05` (D12A-01, chạy lại native tại HEAD `b7a2337e`):* số cũ (`lateral_left` `14` shield / `12` khớp / `18` mask, `advance` `29/30`) đo ở commit `b112ae45` với MPPI `H = 20`; commit `be38d58a` đổi `horizon_steps` `20 → 30` trong `mppi_baseline_v1.yaml` nên tiền tố 2 s và trạng thái tại anchor đổi, và commit `b7a2337e` đổi nhánh T03 từ `scripted_lateral_left` sang `scripted_lateral_right` trong `test_action_branching_09_09.py` ([phân tích](D12A_CONDITIONING_TOLERANCE_REPORT.md#2-đối-soát-số-liệu-t03)) | [t03_executed_vs_proposed_safety_masks.json](../../../runs/task_09_09_local/evidence/t03_executed_vs_proposed_safety_masks.json) |
| **T04** | Đồng nhất sự kiện ngoại sinh của người (`stop_go_turn` pause & turn) giữa các nhánh đối chứng | **PASS** | `cooperation_active = True`, `pause` lúc `1,7 s` (dài `1,7 s`, `"waiting_for_scheduled_pickup"`) và `turn` lúc `3,7 s` (`"approach_pickup_waypoint"`) khớp 100% ở cả 2 nhánh với đúng `54` tick sự kiện sau anchor trên mỗi nhánh | [t04_same_exogenous_human_events.json](../../../runs/task_09_09_local/evidence/t04_same_exogenous_human_events.json) |
| **T05** | Join nhãn action-conditioned đúng & tách bạch chế độ observational vs interventional | **PASS** | Observational `supports_counterfactual = False`, `known_before_anchor = False`; cặp interventional `[True, True]`, `future_timestamps_ns` trải đúng `2,1 s → 5,0 s` (`30` mốc), `offline_dynamics_supervision_only = True`; chênh lệch `advance vs stop`: robot `1,2588 m`, người `1,2758 m` | [t05_action_conditioned_label_join.json](../../../runs/task_09_09_local/evidence/t05_action_conditioned_label_join.json) |
| **T06** | Cấm tạo nhãn người từ `B - 1` ứng viên MPPI chưa thực thi | **PASS** | Anchor MPPI `B = 128`: đúng `1` ứng viên thực thi (`hold_zero_beyond_mppi_horizon`), **`127` ứng viên chưa thực thi bị loại khỏi nhãn**; đối tượng giả `executed_in_simulator = False` bị `build_action_conditioned_label_record` từ chối bằng `ContractError` | [t06_no_fake_unexecuted_candidates.json](../../../runs/task_09_09_local/evidence/t06_no_fake_unexecuted_candidates.json) |
| **T07** | Đo độ phân kỳ phản ứng người thật trên nhiều fixture phù hợp (gồm `H3`, cửa hẹp `ND 0,90 m` và `JuPedSim SFM`) | **PASS** | `FA-H1` ORCA `advance vs stop`: max **`1,1849 m`** (mean `0,5646 m`); `FA-H1` ORCA `advance vs lateral_right`: max **`1,8442 m`** (mean `0,7481 m`); **`FA-H3` ORCA** `advance vs stop`: max **`0,0904 m`** (mean `0,0457 m`); **cửa hẹp `ND w = 0,90 m`** ORCA `H1`: max **`0,9109 m`** (mean `0,3351 m`); **`JuPedSim SFM` `H1`**: max **`1,2964 m`** (mean `0,4958 m`) | [t07_different_human_response.json](../../../runs/task_09_09_local/evidence/t07_different_human_response.json) |
| **T08** | Toàn vẹn split theo `branch_family_id` trên `MasterEpisodePlan` + chặn rò rỉ chéo split | **PASS** | `15` family thực từ `MasterEpisodePlan` (`6` validation, `6` test, `3` train) hợp lệ; chuyển 1 nhánh sang split khác bị chặn ngay bằng `ContractError("split leakage")` | [t08_family_split_integrity.json](../../../runs/task_09_09_local/evidence/t08_family_split_integrity.json) |
| **T09** | Cắt cụt khi đạt terminal `< 3,0 s` (`NaN` + `False` mask) & chặn bịa trạng thái sau terminal | **PASS** | Dừng `goal_reached` với **`18` bước 10 Hz hợp lệ** và **`12` bước cắt cụt `NaN`/`False`**, `post_terminal_states_fabricated = False`; sửa 1 ô sau terminal thành số hữu hạn bị chặn bằng `ContractError` | [t09_terminal_truncation.json](../../../runs/task_09_09_local/evidence/t09_terminal_truncation.json) |
| **T10** | Replay deterministic đầy đủ gia đình 3 nhánh (Depth+LiDAR+Proprio + ORCA + MPPI) từ hai lần reset độc lập | **PASS** | `prefix_overall_sha256 = a953ad27...69baee48` và toàn bộ 7 tensor 10 Hz cùng `evaluation_summary` P5 của cả 3 nhánh (`natural_closed_loop_mppi`, `scripted_advance`, `scripted_stop`) **khớp từng bit** | [t10_native_branch_replay.json](../../../runs/task_09_09_local/evidence/t10_native_branch_replay.json) |

### 6.3. Vấn đề kỹ thuật đã phát hiện và xử lý chủ động trong quá trình kiểm thử

1. **Định danh `episode_id` theo hợp đồng `core.validation.identifier`:** Quy ước nối nhánh ban đầu dùng dấu `:` (`<family>:<branch>`) bị `PolicyObservationReader` từ chối vì `identifier()` chỉ cho phép `[a-z][a-z0-9_]*`; đã chuẩn hóa sang `<family>__<branch>`.
2. **Bảo toàn guard chống rò tương lai trong `aggregate_action_interval` (09.06):** Khi tổng hợp khoảng `[t_start, t_end]` cho bước `k`, truyền nguyên danh sách subtick hậu anchor bị `aggregate_action_interval` chặn đúng như thiết kế; đã cắt lát nhân quả `post_*_subticks[sub_lo:sub_hi]` đúng theo 2 subtick của từng khoảng `100 ms`.
3. **Đọc đúng thuộc tính `CooperationController` trên cả `OrcaHumanBackend` và `CoupledHumanBackend`:** Cả hai backend lưu bộ điều khiển hợp tác ở `backend.behavior` (không phải `_cooperation`); đã sửa `_extract_exogenous_human_schedule` và `_extract_cooperation_state` đọc `backend.behavior`, giúp hash prefix `human_backend_exogenous_sha256` bao phủ trọn vẹn trạng thái `CooperationController` sống và xác minh 54 tick sự kiện `stop_go_turn` khớp nhau tuyệt đối ở `T04`.

---

## 7. Đường dẫn Artifact & Bằng chứng

- Cấu hình phiên bản: [configs/dataset/action_branching_v1.yaml](../../../configs/dataset/action_branching_v1.yaml)
- Mã nguồn lõi: [src/narrow_nav/dataset/action_branching.py](../../../src/narrow_nav/dataset/action_branching.py)
- Bộ kiểm thử native: [tests/simulation/test_action_branching_09_09.py](../../../tests/simulation/test_action_branching_09_09.py)
- Thư mục bằng chứng JSON (`T01`–`T10`): `runs/task_09_09_local/evidence/t01_active_human_depth_mppi.json` đến `t10_native_branch_replay.json`

---

## 8. Giới hạn Hiện tại & Các Quyết định Provisional Chờ Researcher Phê duyệt

TASK 09.09 không tự phê duyệt các lựa chọn khoa học còn mở; toàn bộ cấu hình provisional được đánh dấu `provisional_pending_researcher_approval: true` trong [action_branching_v1.yaml](../../../configs/dataset/action_branching_v1.yaml) và ghi riêng vào [RESEARCHER_DECISION_REGISTER.md](../../research/RESEARCHER_DECISION_REGISTER.md):

1. **`D12a (09.09)` — Mục tiêu conditioning chính, dung sai `L2` và quy ước giữ lệnh:**
   - Hiện triển khai song song cả `requested_intervention_conditioning` (`valid_horizon_mask`) và `applied_sequence_conditioning` (`valid_horizon_mask & applied_matches_candidate_mask`) với `applied_match_tolerance_l2 = 0,05` và `command_hold_convention = hold_100ms_two_50ms_subticks`.
   - Researcher cần chốt mục tiêu loss chính cho World Model ở TASK 09.12 và xác nhận dung sai `0,05`.
2. **`D12b (09.09)` — Nối dài ứng viên MPPI `H=20 → 30`, tỷ lệ trộn nhánh & chính sách stress-test:**
   - Mặc định nối dài từ `H = 20` (`2,0 s`) lên `30` khoảng (`3,0 s`) bằng `hold_zero_beyond_mppi_horizon` (có sẵn tùy chọn `hold_last_beyond_mppi_horizon`), chỉ chạy với `safety_shield_active = True` (`stress_test_safety_disabled = False`).
   - Researcher cần chốt chính sách nối dài, tỷ lệ trộn giữa `observational_natural_closed_loop` và `interventional_counterfactual` cho pilot/production (09.12–09.13), và có/không phê duyệt stress-test riêng biệt.
3. **Phụ thuộc mở kế thừa từ các task trước (không chặn cổng Local 09.09):**
   - `D13`: Hành vi *Step–Slide–Rotate* (`P4.10 MISSING`) và đối chiếu dữ liệu người thật cho `late_hesitant` (`P4.11 UNVERIFIED`) vẫn giữ trạng thái chờ quyết định `D13` / `09.13`.
   - `D19`: Cổng Colab (`NOT_EXECUTED_ON_COLAB`) vẫn cần chạy trước TASK 09.11C.
   - Đóng gói tensor cửa sổ 10 Hz (`[21, ...]`, `[20, 3]`, `[30, 3]`, `[30, ...]`) vào shard bền vững thuộc phạm vi TASK 09.11 và 09.12.

---

## 9. Đối chiếu Exit Gate

| Tiêu chí Exit Gate (`TASK_09_09.md`) | Kết quả kiểm chứng | Trạng thái |
| --- | --- | --- |
| Có branch fixtures hợp lệ từ common-prefix đầy đủ (không reset từ pose đơn thuần) | `T02`, `T04`, `T07`, `T10` xác minh parity từng bit 5 tầng trạng thái trên `FA-H1`, `FA-H3`, `ND w=0,90 m`, `ORCA` & `JuPedSim SFM` | **ĐẠT** |
| Phân loại rõ dữ liệu `natural closed-loop` vs `intervention` | `data_regime` tách cứng `observational_natural_closed_loop` vs `interventional_counterfactual` trên cả runner lẫn label builder (`T01`, `T05`) | **ĐẠT** |
| Không claim counterfactual causality ở observational samples | `supports_counterfactual_causality_claim = False` và `requested_intervention_conditioning.eligible = False` trên mọi observational run (`T01`, `T05`) | **ĐẠT** |
| Không biến `B - 1` ứng viên MPPI chưa thực thi thành nhãn người & không bịa tương lai sau terminal | `T06` (`127` ứng viên loại bỏ + guard `ContractError`), `T09` (`18` hợp lệ / `12` `NaN`/`False` + guard `ContractError`) | **ĐẠT** |
| Toàn bộ kiểm thử bắt buộc `T01`–`T10`, lint, 08F release và hồi quy toàn repo đạt | `10/10` 09.09 PASS, `454 passed / 4 skipped / 0 failed` toàn repo, `ruff` 0 lỗi, `08F verify_release` PASS | **ĐẠT** |

**Kết luận nghiệm thu:** **TASK 09.09 — `PASS` (Cổng Local)**; sẵn sàng làm đầu vào cho TASK 09.11 (không tự chuyển sang task tiếp theo).
