# TASK 09.02 · Mức hợp tác người H1–H3 và đa dạng chuyển động

## Kết luận

**`PASS` cho cổng Local của TASK 09.02.** Đã kiểm toán bốn backend người native (`orca`, `sfm_jupedsim`, `avm_jupedsim`, `csm_jupedsim`), ánh xạ cấu hình hợp tác H1/H2/H3 độc lập với tên backend, triển khai các biến thể chuyển động tham số hóa (`steady`, `stop_go_turn`, `late_hesitant`) có lịch sự kiện ngoại sinh tách khỏi phản ứng vòng kín, khóa ma trận năng lực `backend × profile × variant` gồm **48 tổ hợp (32 `SUPPORTED`, 16 `UNSUPPORTED`)** loại bỏ tổ hợp không hỗ trợ theo phiên bản trước khi thu (`H3 × late_hesitant` và `step_slide_rotate`), và chứng minh toàn bộ T01–T10 trên MuJoCo native. Không tuyên bố *Step–Slide–Rotate* hay *human-realism* vượt ngoài bằng chứng vật lý đo được. Cổng Colab vẫn `NOT_EXECUTED_ON_COLAB`. [Đặc tả TASK 09.02](../../tasks/dataset/TASK_09_02.md) · [Hợp đồng chung](../../tasks/dataset/COMMON_CONTRACT.md) · [Báo cáo 09.01](TASK_09_01_REPORT.md)

## Kiểm tra đầu vào (Entry Gate) và nguồn gốc (Provenance)

| Hạng mục | Kết quả xác minh |
| --- | --- |
| Entry Gate | Kế thừa TASK 09.00 `PASS` (19 quyết định closeout), TASK 09.00E `PASS_LOCAL` (`READY_WITH_LIMITATIONS` do Colab chưa chạy) và TASK 09.01 `PASS` cổng Local (catalog 49 case, 36 layout, SHA-256 `7fa108199490c999deeb1ae6de8167e2cff520b0d113f95dc63495ad799c00de`). |
| Repository & Git | Nhánh `mujoco`, HEAD `86b92707` (`done task 9.1`), working tree `git_dirty=true` (chứa thay đổi trong phạm vi 09.02; không sửa/xóa artifact 08F, DOCX chuẩn hay fixture 09.01). |
| Nguồn chuẩn | `docs/research/PBL6_DATASET_SPECIFICATION.docx` (SHA-256 `d998beb2dab042ba4acaa20962d550f82cb525d8f3c23ec602375caa31c44d64`), phần P1, P2.1 (STT 2, 3, 5, 6), P3 (M3), P4 (H1–H3, Step–Slide–Rotate, phân vân/chờ). |
| Môi trường Local native | `/tmp/narrow_nav_0900/native/bin/python`: CPython 3.12.3, Linux x86_64 glibc 2.39, MuJoCo & mujoco-core 4.0.0, JuPedSim `1.4.2+task04u`, Python-RVO2 `0.0.0`, Shapely `2.1.2`, pytest `9.2.0`. Chạy qua `env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY python -m pytest`. |
| Fingerprint cấu hình & ma trận | `configs/dataset/cooperation_v1.yaml` SHA-256 `de8c3976c871171d6d8c61e60388bffa77337bcfc12d94c5001bdb6c06b3bf7c`; `capability_matrix.json` SHA-256 `f0e5698e82ef4bbec2487509c8615091e11b8a38e2de6b7491edf519034c1a88`. [Runtime identity](../../../runs/task_09_02_local/runtime_identity.txt) · [Capability matrix](../../../runs/task_09_02_local/capability_matrix.json) |

## Kiểm toán backend và ánh xạ H1–H3

| Backend | Cơ chế tương tác robot gốc | Nguồn `desired_velocity` | Ánh xạ H1/H2/H3 |
| --- | --- | --- | --- |
| `orca` | `robot_profile=reciprocal_external_observed`, cập nhật proxy robot mỗi callback từ `HumanContext`. | **Khả dụng (`available`)**: `last_desired_world` tính trước `sim.doStep()`, tách biệt với `requested` sau giải ORCA (chênh cực đại đo được `0,052 m/s` ở T07). | Tiền tầng ý định `CooperationController` cấp mục tiêu/tốc độ mong muốn cho solver ORCA gốc; bảo toàn tránh tường/người/vật lý. |
| `sfm_jupedsim` | External actor `1.4.2+task04u`, lực xã hội `agent_scale=2000`, `reaction_time=0.5 s` (hồi đáp quán tính bậc nhất). | **Không khả dụng (`unavailable`)**: JuPedSim không xuất vector vận tốc mong muốn trước giải lực; ghi `null`, không sao chép `requested`. | Tiền tầng `CooperationController` cập nhật `desired_speed` và chuyển stage `waypoint`/`direct_steering` trước `apply_coupled_state` và `iterate(10)`. |
| `avm_jupedsim` | External actor `1.4.2+task04u`, `anticipation_time=1.0 s`, `robot_anticipation_time=1.0 s`, `goal_approach=braking_envelope`. | **Không khả dụng (`unavailable`)**: ghi `null`, không sao chép `requested`. | Dùng chung `CooperationController`; `AvmHumanBackend.propose` hãm theo mục tiêu hiện hành của `intent.goal`. |
| `csm_jupedsim` | External actor `1.4.2+task04u`, `native_velocity=False`, `time_gap=1.0 s`, lực đẩy lân cận/tường. | **Không khả dụng (`unavailable`)**: ghi `null`, không sao chép `requested`. | Dùng chung `CooperationController` qua `CoupledHumanBackend._apply_intents`. |

### Quy ước hành vi H1–H3 và biến thể chuyển động (`cooperation_v1`)

- **H1 (Hợp tác cao):** `lookahead_s=2.6`, `extra_clearance_m=0.45`, `delay_ticks=1` (`100 ms`), `speed_scale=0.45`, `lateral_m=0.24` (dịch ngang vào `centre_space` đã kiểm khoảng hở tường; khi robot đứng yên và người đã đạt hoặc ổn định tại vị trí né ngang, tự thả mục tiêu ngang để đi chậm vòng qua robot tĩnh thay vì deadlock).
- **H2 (Hợp tác một phần):** `lookahead_s=1.7`, `extra_clearance_m=0.39`, `delay_ticks=2` (`200 ms`), `speed_scale=0.75`, `lateral_m=0.0` (giảm tốc chia sẻ trách nhiệm tránh, không bước né ngang chủ động).
- **H3 (Không chủ động nhường robot):** `lookahead_s=0.0`, `extra_clearance_m=0.0`, `delay_ticks=0`, `speed_scale=1.0`, `lateral_m=0.0`, từ chối mọi `added_delay_ticks`/`hesitation_ticks` khác 0. Vẫn giữ nguyên solver gốc để tránh tường, khe cửa và người khác, tuân thủ giới hạn vật lý.
- **Biến thể tham số hóa:**
  - `steady`: tốc độ danh định `speed_scale=1.0`.
  - `stop_go_turn`: `speed_scale=1.1`, lịch dừng ngoại sinh `pause` (`1,8 s`, kéo dài `1,7 s`, jitter ±1 tick sinh tất định từ `episode_seed` + `entity_id`, lý do `waiting_for_scheduled_pickup`) và lịch rẽ ngoại sinh `turn` (`3,7 s`, waypoint `[-1,4; 0,64]`, lý do `approach_pickup_waypoint`). Nhãn ngoại sinh tách biệt hoàn toàn với phản ứng vòng kín.
  - `late_hesitant`: `added_delay_ticks=5` (+500 ms), `hesitation_ticks=10` (1.000 ms ngập ngừng `speed=0` trước khi giảm tốc/né ngang). Chỉ hợp lệ cho `H1`, `H2`; bị loại trừ cho `H3`.
  - `step_slide_rotate`: **bị loại trừ theo phiên bản** (`yaw_invariant_physical_footprint`) vì collider vật lý hình trụ đối xứng xoay (`r=0,25 m`).

## Thay đổi tệp và symbol

| Tệp | Thay đổi chính |
| --- | --- |
| [configs/dataset/cooperation_v1.yaml](../../../configs/dataset/cooperation_v1.yaml) | Khai báo profile H1–H3, 3 biến thể hỗ trợ, danh mục loại trừ có phiên bản (`H3 × late_hesitant`, `step_slide_rotate`) và fixture kiểm định. |
| [src/narrow_nav/humans/cooperation.py](../../../src/narrow_nav/humans/cooperation.py) | `CooperationProfile`, `Intent`, `CooperationController`: tách lịch sự kiện ngoại sinh khỏi phản ứng vòng kín, khóa kiểm tra chặt H3, tự giải phóng né ngang khi gặp robot đứng yên đã ổn định vị trí. |
| [src/narrow_nav/humans/backends/orca.py](../../../src/narrow_nav/humans/backends/orca.py) | Tích hợp `CooperationController` tùy chọn và ghi `last_desired_world` trước `sim.doStep()`. |
| [src/narrow_nav/humans/jupedsim_bridge/coupled_backend.py](../../../src/narrow_nav/humans/jupedsim_bridge/coupled_backend.py) | Tích hợp `_apply_intents` cho SFM/AVM/CSM V2 trên native JuPedSim 04U (chuyển `waypoint`/`direct_steering` stage và `desired_speed`). |
| [src/narrow_nav/humans/backends/jupedsim_avm.py](../../../src/narrow_nav/humans/backends/jupedsim_avm.py) | Đồng bộ `goal_approach=braking_envelope` theo `intent.goal` khi `CooperationController` hoạt động. |
| [src/narrow_nav/dataset/cooperation.py](../../../src/narrow_nav/dataset/cooperation.py) | `load_cooperation_config`, `build_capability_matrix`, `check_combination`, `require_supported_combination`, `filter_plan_combinations`, `resolve_cooperation_settings`, `build_cooperation_runtime_config`, `assert_observation_has_no_cooperation_leakage`, `summarize_actor_realism`, `run_cooperation_episode`, `audit_visual_vs_physical_footprint`. |
| [tests/dataset/test_cooperation_unit.py](../../../tests/dataset/test_cooperation_unit.py), [tests/dataset/test_cooperation_native.py](../../../tests/dataset/test_cooperation_native.py), [tests/dataset/conftest.py](../../../tests/dataset/conftest.py) | 5 test unit kiểm định ma trận/gating/provenance/chống rò rỉ và 9 test native phủ đủ T01–T08, T10 kèm xuất bằng chứng JSON. |

## Ma trận năng lực (Capability Matrix)

Tổng **48 tổ hợp** (`4 engine × 3 profile × 4 variant`): **32 `SUPPORTED`**, **16 `UNSUPPORTED`** (chi tiết từng ô tại [capability_matrix.json](../../../runs/task_09_02_local/capability_matrix.json)).

| Variant | `orca` (H1/H2/H3) | `sfm_jupedsim` (H1/H2/H3) | `avm_jupedsim` (H1/H2/H3) | `csm_jupedsim` (H1/H2/H3) | Ghi chú / Lý do loại trừ |
| --- | --- | --- | --- | --- | --- |
| `steady` | S / S / S | S / S / S | S / S / S | S / S / S | 12/12 hỗ trợ; đã kiểm định T01, T02, T03, T08. |
| `stop_go_turn` | S / S / S | S / S / S | S / S / S | S / S / S | 12/12 hỗ trợ; lịch dừng/rẽ ngoại sinh tất định theo seed (T04, T06). |
| `late_hesitant` | S / S / U | S / S / U | S / S / U | S / S / U | 8/12 hỗ trợ (`H1`, `H2`); 4/12 loại (`H3`: `h3_has_no_proactive_reaction_to_delay_or_hesitate`). |
| `step_slide_rotate` | U / U / U | U / U / U | U / U / U | U / U / U | 12/12 loại (`yaw_invariant_physical_footprint`, kiểm định T10). |

## Kết quả kiểm thử T01–T10

| Test | Trạng thái | Bằng chứng đo thực tế trên MuJoCo native |
| --- | --- | --- |
| Unit (5 test) | **PASS** | Ma trận 48 ô (32/16), `filter_plan_combinations` loại tổ hợp unsupported không gán giả nhãn, tính tất định lịch seed, chặn H3 có tham số chủ động, kiểm biên chống rò rỉ `Observation`. |
| T01 · Free walking | **PASS** | Khi robot đứng ngoài vùng xung đột, cả 4 engine về đích an toàn (`0` contact, `0` blocked), tốc độ `≤ 1,5 m/s`, gia tốc giới hạn `≤ 1,5 m/s²`, quỹ đạo H1 = H2 = H3 khớp từng bit (không ép phân biệt khi không tương tác). [t01_free_walking.json](../../../runs/task_09_02_local/evidence/t01_free_walking.json) |
| T02 · Paired H1/H2/H3 & kích thích robot | **PASS** | Trên `fa_head_on_w210` (`vx=0,45 m/s`), cả 4 engine tách rõ: H1 phản ứng sớm (`1,8–2,1 s`), né ngang `0,166–0,245 m`, khoảng hở `min_rh = 0,453–0,478 m`; H2 phản ứng muộn hơn (`2,9–3,2 s`), giảm tốc (`goal_s` muộn hơn H3 `0,55–0,65 s`), `min_rh = 0,230–0,399 m`; H3 không có onset chủ động. Đối chứng kích thích `advance` / `stop` / `lateral_away` / `lateral_toward` tạo sai khác quỹ đạo `> 0,50 m` trên cả 4 engine. [t02_paired_h1_h2_h3.json](../../../runs/task_09_02_local/evidence/t02_paired_h1_h2_h3.json) |
| T03 · H3 tránh vật cản tĩnh | **PASS** | Trên `bc_blind_corner_w150` và `nd_doorway_wait_w090`, H3 ở cả 4 engine giữ `0` contact, `min_human_wall_m ≥ 0` (`0,0002–0,269 m` góc khuất; `0,198–0,200 m` cửa 0,90 m) và tiến độ `> 2,67 m`. [t03_h3_static_avoidance.json](../../../runs/task_09_02_local/evidence/t03_h3_static_avoidance.json) |
| T04 · Chuyển động có chặn, stop-go, turn & tốc độ | **PASS** | 12/12 tổ hợp `engine × H1/H2/H3` chạy `stop_go_turn` giảm tốc trong cửa sổ dừng (`0,000 m/s` ở ORCA/AVM/CSM; `0,135 m/s` ở SFM do quán tính `τ=0,5 s`), đi qua waypoint rẽ (`≤ 0,095 m`), về đích cuối (`9,35–18,1 s`), `max_a_lim = 1,50 ≤ 2,0 m/s²`, `max_jerk ≤ 60,0 ≤ 80,0 m/s³` (cận phân tích của limiter 100 ms trên lưới 50 ms). Tốc độ ưa thích `0,70` vs `1,10 m/s` phân tách rõ ở cả 4 engine. [t04_bounded_stop_go_turn.json](../../../runs/task_09_02_local/evidence/t04_bounded_stop_go_turn.json) |
| T05 · Reaction delay & hesitation | **PASS** | Trên cả 4 engine × `{H1, H2}`, `late_hesitant` giữ nguyên `threat_onset` và dịch `response_onset` muộn đúng `+500 ms` (`5 × 100 ms`); pha ngập ngừng giảm tốc về `0,000 m/s` (ORCA/AVM/CSM) và `0,253–0,263 m/s` (SFM `τ=0,5 s`), `0` contact. [t05_reaction_delay.json](../../../runs/task_09_02_local/evidence/t05_reaction_delay.json) |
| T06 · Tái lập reset & common-prefix pair | **PASS** | Hai lần reset `stop_go_turn` có jitter seed khớp từng bit trên cả 4 engine. Cặp đối chứng `reference` vs `hold` tại anchor `2,0 s` (40 tick) khớp từng bit ở 40 tick tiền tố và phân tách quỹ đạo người `0,467–1,426 m` sau anchor. [t06_reproducibility.json](../../../runs/task_09_02_local/evidence/t06_reproducibility.json) |
| T07 · Provenance nhãn & không rò rỉ | **PASS** | Đủ `entity_id`, `group_id`, `motion_engine`, `behavior_profile`, `reaction_class_gt` (`ground_truth_only`, `inference_feature=False`), tham số và `reaction_evidence`. ORCA xuất `desired_velocity` khả dụng (`diff_max=0,052 m/s`); SFM/AVM/CSM báo `unavailable` (`null`), không sao chép `requested`. `Observation` không rò nhãn. [t07_label_provenance.json](../../../runs/task_09_02_local/evidence/t07_label_provenance.json) |
| T08 · Nhiều người & nhóm (`mg_small_group_w210`) | **PASS** | Roster 5 người có `group_01` (`human_01`, `human_02`) và cấu hình hỗn hợp `H1/H1/H2/H3/H1` chạy tái lập từng bit trên cả 4 engine, `0` contact, `0` blocked substeps, `min_human_wall_m ≥ 0,056 m`, `min_human_human_m ≥ 0,121 m`. [t08_multi_human_group.json](../../../runs/task_09_02_local/evidence/t08_multi_human_group.json) |
| T09 · Hồi quy 4 backend & verifier 08F | **PASS** | Full native pytest: **365 passed, 4 skipped, 0 failed** trong `367,65 s` (4 skip baseline stock/04R/04S không đổi). `verify_release.py` 08F: **PASS** (900 slot, 9.474 checksum, 9 replay khớp, SHA `fab6357035d3f7dfe4848921c1e124102b73e98395a63638e681871fa1aee1eb`). `ruff check .` và `git diff --check` đạt 0 lỗi. [full_native_pytest.log](../../../runs/task_09_02_local/full_native_pytest.log) · [t09_verify_release.log](../../../runs/task_09_02_local/t09_verify_release.log) |
| T10 · Visual vs physical footprint | **PASS** | Collider vật lý hình trụ `r=0,250 m` (`0,500 × 0,500 m` bất biến ở mọi yaw `0°/30°/45°/90°`). Proxy visual `r=0,200 m` (`contype=0, conaffinity=0`). Quaternius visual-only (`idle`/`walk`/`run`, không có clip sidestep/xoay vai): `casual_male` `idle` `max_r=0,278 m` (`+0,028 m`), `walk` `max_r=0,541 m` (`+0,291 m`); `casual_female` `idle` `max_r=0,273 m` (`+0,023 m`), `walk` `max_r=0,534 m` (`+0,284 m`). Xác nhận loại trừ `step_slide_rotate`. [t10_visual_vs_physical_footprint.json](../../../runs/task_09_02_local/evidence/t10_visual_vs_physical_footprint.json) |

### Lệnh tái lập thực tế

```bash
native=/tmp/narrow_nav_0900/native/bin/python
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY \
  NARROW_NAV_COOP_TEST_EVIDENCE="$PWD/runs/task_09_02_local/evidence" \
  "$native" -m pytest -q -ra --junitxml=runs/task_09_02_local/coop_junit.xml \
  tests/dataset/test_cooperation_unit.py tests/dataset/test_cooperation_native.py
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY \
  NARROW_NAV_COOP_TEST_EVIDENCE="$PWD/runs/task_09_02_local/evidence" \
  "$native" -m pytest -q -ra --junitxml=runs/task_09_02_local/full_native_junit.xml
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY "$native" -B \
  scripts/benchmarks/verify_release.py runs/task_08f/release_manifest.json --root "$PWD"
.venv/bin/ruff check .
git diff --check
```

## Giới hạn, quyết định provisional và bàn giao TASK 09.03

- **Quyết định provisional (`PROVISIONAL_LOCAL`):** Bộ tham số `cooperation_v1` (ngưỡng lookahead/clearance/delay/lateral của H1–H3, lịch pause/turn mẫu và ngưỡng phát hiện ổn định `< 0,05 m/s` trước robot đứng yên) là cấu hình kỹ thuật có thể đảo ngược và có checksum riêng. Không tuyên bố tương đương thống kê với người thật (*human-realism*) khi chưa có tập dữ liệu người thật đối chiếu (như NavWareSet/SCAND ở giai đoạn thẩm định).
- **Giới hạn vật lý đã kiểm định:** (1) Collider hình trụ bất biến yaw nên không hỗ trợ *Step–Slide–Rotate*; (2) Ở hành lang rất hẹp (`w=0,90 m`), bước né ngang `0,24 m` không lọt `centre_space` nên H1 tự động lùi về giảm tốc an toàn; (3) Phần tay/chân của mesh Quaternius khi bước đi vươn ngoài hình trụ collider tới `+0,291 m` (lưu ý cho QA cảm biến depth/occlusion ở 09.04/09.06); (4) Ba backend JuPedSim không xuất `desired_velocity` gốc nên luôn báo `unavailable`; (5) Trong ca robot vượt người (`ot_robot_overtaking`), tốc độ người danh định `0,70 m/s` nhanh hơn robot `0,55 m/s`, cần biến thể dừng/chậm ngoại sinh hoặc phân bố tốc độ riêng nếu muốn robot vượt mà không cần người dừng.
- **Vấn đề cần researcher xác nhận trước production:** Duyệt chính thức việc loại trừ `step_slide_rotate` khỏi release v1 (theo T10/D13 — xem hồ sơ đầy đủ tại [Hồ sơ quyết định D13](../../research/RESEARCHER_DECISION_REGISTER.md#d13--stepsliderotate)), duyệt bảng phân bổ biến thể `steady`/`stop_go_turn`/`late_hesitant` trong master plan production, và chạy lại kiểm định trên Colab khi mở cổng Colab ([D19](../../research/RESEARCHER_DECISION_REGISTER.md#d19--localcolab-runtime-compatibility)).
- **Trạng thái kết thúc:** **`PASS`** (cổng Local; Colab `NOT_EXECUTED_ON_COLAB`). Đủ điều kiện bàn giao behavior labels và provenance cho **TASK 09.03**.

---

## Cập nhật theo quyết định Researcher (`D13` — Articulated `step_slide_rotate`)

- **Nội dung cập nhật:** Thực hiện định hướng của researcher về việc World Model học các tín hiệu tư thế/xoay vai người thật (Depth + RGB + posture; không đưa LiDAR vào WM). Bổ sung cấu hình `articulated_variants.step_slide_rotate` trong [cooperation_v1.yaml](../../../configs/dataset/cooperation_v1.yaml), trường `shoulder_yaw_offset_rad` trong [humans/cooperation.py](../../../src/narrow_nav/humans/cooperation.py), hỗ trợ `human_collider_mode="articulated"` trong [dataset/cooperation.py](../../../src/narrow_nav/dataset/cooperation.py) (`40/48` tổ hợp hỗ trợ cho `H1`/`H2`, giữ `H3` loại trừ) và truyền `shoulder_yaw_offset_rad` vòng kín qua [lifecycle.py](../../../src/narrow_nav/simulation/lifecycle.py) tới `MuJoCoAdapter.set_human_pose_controls`. Chế độ legacy `fixed_cylinder` (`32/48` tổ hợp) được bảo toàn 100% tương thích ngược.
- **Kiểm chứng thực tế:** `test_articulated_mode_enables_step_slide_rotate_for_h1_h2_only` (`PASS`) và native `test_t07_closed_loop_step_slide_rotate_articulated_narrow_corridor` ([t07_closed_loop_step_slide_rotate.json](../../../runs/task_09_02r_local/evidence/t07_closed_loop_step_slide_rotate.json)) — trên `fa_head_on_w120` + ORCA + `H1`, người xoay vai `±90°` trong `28` tick, thu hẹp bề rộng ngang `0,5703 m → 0,4428 m` với `min_human_wall_clearance_m = +1,25e-5 m` (`0` xuyên tường) và phản ánh trực tiếp vào GT BEV `120×120`. Toàn bộ native suite đạt **`457 passed, 4 skipped, 0 failed`**.
- **Giới hạn còn lại:** Quaternius chưa có clip mesh sidestep/rotate chuyên biệt và bộ giải ORCA/JuPedSim vẫn là đĩa tròn 2D; profile thu D04 hiện ghi RGB và Depth `640×480` từ Intel RealSense D435i. [Profile camera](../../MUJOCO_D435I_DEPTH.md#thu-ảnh-nguồn-640480).
