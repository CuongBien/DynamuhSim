# D12B_BRANCH_SET_REPORT: D12b-MIX phần 2 (bộ 4 nhánh và nhánh thay thế)

- **Ngày:** `2026-12-06`
- **HEAD:** `b7a2337e51fb4fa0e2707a10e03e2f4103aeaa43`, nhánh `mujoco`, working tree dirty. Các thay đổi dirty có từ trước, do D12A, RG và người dùng.
- **Môi trường:** `runs/native_runtime/venv` (Python `3.12.3`, MuJoCo `4.0.0`, `MUJOCO_GL=egl`); lint bằng `.venv/bin/ruff`.
- **Config:**
  - `action_branching_v2.yaml`, SHA-256 `cbf24d206523f955…` (khối `branch_set`).
  - `mppi_baseline_v1.yaml` không đổi: `num_samples = 128`, `num_iterations = 1`, `include_structured_candidates = true`.
- **Exit:** **READY_WITH_LIMITATIONS**. Lần chạy đầu cùng ngày là BLOCKED (4a và P2). Researcher đã chốt quy tắc 4a và P2, và cả hai đã được cài đặt.

## Phạm vi

Mỗi anchor can thiệp (early và late) chạy đúng `K = 4` nhánh:

1. `natural_closed_loop_mppi`
2. `scripted_advance`
3. `scripted_stop`
4. Một nhánh thay thế, chọn 50/50 theo hash xác định của `(logical_episode_id, interaction_event_id, anchor_role)`:
   - **4a:** một ứng viên MPPI;
   - **4b:** một kịch bản trong `{scripted_slow, scripted_lateral_left, scripted_lateral_right, scripted_turn_left}`.

Shield luôn bật, `stress_test_safety_disabled = false`. Horizon là `30 × 100 ms` với quy ước `hold_100ms_two_50ms_subticks`, không nối dài.

## Lịch sử: XÁC MINH ban đầu

Plan MPPI tại anchor có đủ `sampled_controls (128, 30, 3)`, `candidate_weights` và `action_feasibility_mask`. Nhưng "ứng viên được chọn" là **trung bình có trọng số** `u_opt`, không phải một mẫu. Ở 7/8 anchor đã đo, mẫu gần `selected` nhất vẫn cách `0,44–0,71` (L2 trên cả chuỗi). Trọng số cũng rất tập trung (ESS `1,0–6,2`). Vì vậy câu "loại ứng viên được chọn, lấy mẫu theo trọng số" không xác định, và tôi đã dừng 4a. Bằng chứng: [d12b_mppi_anchor_weights.py](../../../scripts/diagnostics/d12b_mppi_anchor_weights.py), `runs/task_d12b_local/evidence/d12b_mppi_anchor_weights.json` (`6d109df104129fc7…`).

## Quyết định researcher (`2026-12-06`)

| Điểm | Quyết định | Cài đặt |
| --- | --- | --- |
| Mẫu nào cho 4a | Bỏ mẫu cấu trúc và nominal, chọn đều trong các mẫu ngẫu nhiên còn lại, không dùng ε | Loại `STRUCTURED_AND_NOMINAL_SAMPLE_COUNT = 8` mẫu đầu (0–6 cấu trúc, 7 nominal) khi `include_structured_candidates`. Chọn chỉ số `eligible[seed mod n]`, trong đó `seed` là `candidate_sampling_seed` lấy từ hash |
| Tên | `mppi_sampled_candidate` (MPPI không "chọn" mẫu nào) | Tên nhánh `mppi_sampled_candidate`, `candidate_source_kind = mppi_sampled`, `candidate_source = anchor_mppi_sampled_control_sequence` |
| Trọng số dồn vào một mẫu | Không còn là vấn đề vì không dùng trọng số | Trọng số chỉ được ghi lại (`candidate_mppi_weight`) để phân tích |
| Không có mẫu khả thi | Chọn đều trong toàn pool; không bỏ 4a ở anchor nào | `eligible` = các mẫu ngẫu nhiên khả thi; nếu rỗng thì lấy mọi mẫu ngẫu nhiên, với `fallback_to_all_random_samples = true` |
| 4a khác nhánh tự nhiên quá ít | Chấp nhận; D12B-17 sẽ đo | Chưa đo trong task này |
| Tên trường | Thêm `candidate_source_kind`, giữ trường cũ | `candidate_source` giữ giá trị v2. `candidate_source_kind` ∈ `{mppi_closed_loop, mppi_selected, mppi_sampled, scripted}` |

Giá trị `candidate_source_kind` của các nhánh không phải nhánh thay thế được researcher xác nhận ngày `2026-12-06`: nhánh tự nhiên `mppi_closed_loop`, nhánh MPPI được chọn `mppi_selected`. Đã ghi vào sổ quyết định.

## Cài đặt

| File | Thay đổi |
| --- | --- |
| [mppi.py](../../../src/narrow_nav/navigation/mppi.py), [navigation/\_\_init\_\_.py](../../../src/narrow_nav/navigation/__init__.py) | Hằng số `STRUCTURED_AND_NOMINAL_SAMPLE_COUNT = 8` thay cho số `8` viết cứng trong `_sample_controls`; không đổi hành vi |
| [action_branching.py](../../../src/narrow_nav/dataset/action_branching.py) | Xem các mục ngay dưới bảng |
| [action_branching_v2.yaml](../../../configs/dataset/action_branching_v2.yaml) | `branch_set`: `k: 4`, `fixed_branches`, `alternative.selection_version`, `mppi_sampled_candidate.rule` / `fallback_when_none_feasible`, `scripted_pool` |
| [test_d12b_alternative_selection.py](../../../tests/unit/test_d12b_alternative_selection.py) | Test 4b kiểm tên profile và metadata; 4a trả về một request thay vì báo blocked |
| [test_d12b_anchors_and_sampled_candidate.py](../../../tests/unit/test_d12b_anchors_and_sampled_candidate.py), [test_d12b_branch_set.py](../../../tests/simulation/test_d12b_branch_set.py) | Unit và native (dùng chung với P2) |
| [EPISODE_SCHEMA.md](../../schemas/EPISODE_SCHEMA.md) | Mục schema v3 |

Các thay đổi trong `action_branching.py`:

- **Chọn và dựng 4a:** `select_mppi_sampled_candidate_index`, `make_mppi_sampled_candidate_plan` và `MPPISampledCandidateRequest`. Request được resolve **tại tick anchor** bên trong lần chạy nhánh, từ plan MPPI tính trên quan sát tại anchor; ứng viên sau đó được thực thi thật.
- **Bộ nhánh:** `make_alternative_branch_plan` trả về plan scripted cho 4b (tên nhánh = tên profile, kèm `alternative_selection`) hoặc request cho 4a. `build_branch_set_specs` dựng đủ 4 nhánh từ profile v2.
- **Metadata:** `BranchCandidatePlan` có thêm `candidate_source_kind` và `alternative_selection`. Bản ghi nhánh v3 ghi `candidate_source_kind`, `alternative_kind` và `alternative_selection`; label builder chuyển tiếp các trường này.
- **Dùng chung:** waits của `mppi_selected` dùng chung helper `_intentional_wait_rows`.

**Metadata 4a** (`alternative_selection`): `candidate_index`, `random_pool_start_index`, `random_pool_size`, `feasible_random_count`, `eligible_count`, `fallback_to_all_random_samples`, `candidate_feasible`, `candidate_mppi_weight`, `mppi_num_samples`, `rule`, `fallback_rule`, cùng khóa hash, `selection_hash_sha256` và `candidate_sampling_seed`.

**Bước 5 (cùng `branch_family_id`):** 4 nhánh của một anchor nằm trong một family. Theo P2, hai anchor của cùng sự kiện cũng chung family / split group; test native kiểm cả hai.

**T06 vẫn đúng:** nhánh 4a có `executed_candidate_count = 1` và `unexecuted_mppi_candidates_excluded_from_labels = B − 1`. Chỉ mẫu đã thực thi mới sinh nhãn, và label builder vẫn từ chối mọi bản ghi `executed_in_simulator ≠ True`.

## Test

Các lệnh giống [D12B_ANCHORS_REPORT](D12B_ANCHORS_REPORT.md#test).

| Bộ / TC | Kết quả |
| --- | --- |
| Unit D12b | `47 passed in 0.84s` (các TC anchor ở [D12B_ANCHORS_REPORT](D12B_ANCHORS_REPORT.md#kết-quả-theo-tc-unit-quỹ-đạo-tổng-hợp-robot-đứng-yên-tại-gốc)) |
| ・ Lựa chọn 4a/4b xác định; giá trị vàng; mỗi trường khóa đều đổi hash | **PASS** |
| ・ Tỷ lệ 4a:4b trên 4.000 khóa giả | **PASS**: `1.971 : 2.029`, giới hạn ±4σ = ±126 |
| ・ 4b chia đều 4 kịch bản | **PASS**: `494 / 508 / 523 / 504` |
| ・ 4a không bao giờ chọn mẫu 0–7 (2.000 seed, mask ngẫu nhiên) | **PASS** |
| ・ 4a chọn đều trong các mẫu ngẫu nhiên khả thi (4 mẫu × 4.000 seed, mỗi mẫu trong ±4σ); mẫu cấu trúc khả thi không được chọn | **PASS** |
| ・ Không có mẫu ngẫu nhiên khả thi → chọn đều trong cả 120 mẫu ngẫu nhiên, có cờ fallback | **PASS** |
| ・ Plan 4a giữ đúng `sampled_controls[idx]`, `known_before_anchor = True`, shield bật; trọng số dồn vào mẫu cấu trúc không ảnh hưởng; xác định | **PASS** |
| ・ 4a từ chối selection 4b, horizon khác 30, và optimizer không chạy | **PASS** |
| ・ Bộ nhánh có 4 nhánh không trùng tên với cả 4a và 4b; v1 không dựng được bộ nhánh | **PASS** |
| Native [test_d12b_branch_set.py](../../../tests/simulation/test_d12b_branch_set.py) | `4 passed in 42.86s` |
| ・ Mỗi anchor chạy đủ 4 nhánh, label record hợp lệ cho cả 8 nhánh | **PASS** |
| ・ Anchor early → 4b `scripted_lateral_left`; anchor late → 4a `mppi_sampled_candidate` | **PASS** |
| ・ 4a: `candidate_index ≥ 8`, đã thực thi, `B − 1` ứng viên chưa thực thi bị loại khỏi nhãn | **PASS** |
| ・ Chạy lại nhánh 4a: `alternative_selection`, `candidate_id`, fingerprint tiền tố, toàn bộ `future_10hz` (gồm M1) và `post_native_50ms` trùng byte | **PASS** |
| Hồi quy 09.09 T01–T11 (gồm **T06**, **T10**) + D12A | `31 passed in 245.07s` |
| Hồi quy `tests/unit tests/dataset` | `202 passed in 271.22s` |
| `ruff check .` | `All checks passed!` |

### Native: kết quả và thời gian mỗi nhánh

`fa_head_on_w120`, ORCA `H2`, seed `90903`, không depth, `event_000`:

| Anchor | Nhánh | `candidate_source_kind` | Bước hợp lệ | Bước có shield | Bước khớp | Thời gian thực (s) |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| early 2,2 s | `natural_closed_loop_mppi` | `mppi_closed_loop` | 30 | 6 | — | 3,34 |
| | `scripted_advance` | `scripted` | 30 | 12 | 17 | 2,70 |
| | `scripted_stop` | `scripted` | 30 | 0 | 27 | 2,47 |
| | `scripted_lateral_left` (4b) | `scripted` | 30 | 0 | 26 | 2,48 |
| late 3,2 s | `natural_closed_loop_mppi` | `mppi_closed_loop` | 30 | 8 | — | 3,51 |
| | `scripted_advance` | `scripted` | 30 | 15 | 15 | 2,89 |
| | `scripted_stop` | `scripted` | 30 | 0 | 28 | 2,82 |
| | `mppi_sampled_candidate` (4a) | `mppi_sampled` | 30 | 14 | 6 | 3,10 |

Nhánh 4a ở anchor late lấy mẫu `123`, một trong `12` mẫu ngẫu nhiên khả thi (trên `120`), không cần fallback; trọng số của mẫu này là `0,0148`. Dù mẫu khả thi theo bộ đánh giá MPPI, shield vẫn can thiệp 14/30 bước khi thực thi mở vòng.

**Ước lượng ngân sách:** hai lần chạy native trên cùng máy cho mỗi nhánh `4,2–5,4 s` (lần đầu) và `2,47–3,51 s` (lần chạy lại sau khi sửa quy tắc anchor), không depth; lần chạy tham chiếu mất khoảng `10,5 s`. Dao động giữa hai lần là do tải máy: các nhánh không đổi một bit nhãn nào. Bật depth làm mỗi nhánh tăng lên khoảng `21–38 s` ([D12B_BRANCH_RENDER_BUDGET_REPORT](D12B_BRANCH_RENDER_BUDGET_REPORT.md)).

Evidence: `runs/task_d12b_local/evidence/d12b_anchors_branch_set_native.json` (`32089a5d159d7259…`).

## Giới hạn

- Native mới chạy một episode; chưa có thống kê độ khác biệt giữa 4a và nhánh tự nhiên (D12B-17).
- Khi `include_structured_candidates = false` thì không có mẫu nominal trong batch, nên pool 4a là cả batch. Cấu hình hiện tại không dùng trường hợp này; nó chỉ có unit test.
- Phép chọn `seed mod n` có độ lệch khoảng `n / 2⁶⁴`, không đáng kể.

## Cần researcher xác nhận

1. ~~Tên `candidate_source_kind` cho nhánh tự nhiên / nhánh MPPI được chọn.~~ Đã xác nhận `2026-12-06`: `mppi_closed_loop` / `mppi_selected`.
2. D12B-17: đo độ khác biệt 4a so với nhánh tự nhiên trên nhiều episode.

## Exit

**READY_WITH_LIMITATIONS.** Đã có đủ bộ K = 4 với 4a và 4b, metadata, profile v2 và schema v3. Unit, native, replay, T06 và T10 PASS. Còn giới hạn: native mới chạy một episode, và D12B-17 chưa đo.

## Tóm tắt

Nhánh 4a giờ là `mppi_sampled_candidate`: một mẫu ngẫu nhiên của plan MPPI tại anchor, chọn đều trong các mẫu ngẫu nhiên khả thi, không bao giờ là mẫu cấu trúc hay nominal, và không bao giờ bị bỏ. Mẫu được thực thi thật, nên nhãn đến từ mô phỏng. Bản ghi có thêm `candidate_source_kind` (giữ nguyên `candidate_source` cũ) cùng metadata lựa chọn đầy đủ. Trên `fa_head_on_w120`, anchor early chạy 4b và anchor late chạy 4a, đủ 4 nhánh mỗi anchor, và chạy lại cho kết quả trùng byte. T06 và T10 vẫn PASS.
