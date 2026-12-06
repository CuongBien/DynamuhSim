# D11-STORAGE: hồ sơ MPPI trace theo split, tick anchor đủ trace và K đo được

- **Ngày:** `2026-12-06` · **HEAD:** `b7a2337e` (dirty) · **Runtime:** native (`runs/native_runtime/venv`, Python `3.12.3`, numpy `2.5.4`, `MUJOCO_GL=egl`); `ruff` từ `.venv`.
- **Phạm vi:** writer chọn hồ sơ trace theo split; tick anchor lưu đủ trace trong mọi hồ sơ; compact = top-`K` + `M` mẫu ngẫu nhiên kèm chỉ số gốc; quy tắc đo `K` cùng một lần đo sơ bộ. Không chạy pilot hay production. Writer 09.11 chưa có, nên phần này cung cấp hàm, cấu hình, test và đặc tả để writer gọi.
- **Exit:** `READY_WITH_LIMITATIONS`. `K` phải đo trên trace của pilot, và `M` cần researcher chọn (xem [Cần researcher quyết định](#cần-researcher-quyết-định)).

> **Cập nhật `2026-12-06`, addendum D11-STORAGE (bản sửa):** researcher đã chốt `M`, quy trình chốt `K`, phương án (i) cho verifier và việc duyệt production. Kết quả cài đặt nằm ở [mục Addendum](#addendum-2026-12-06-bản-sửa). Exit vẫn là `READY_WITH_LIMITATIONS` vì `K` chỉ chốt được sau pilot.

## Quyết định áp dụng

| Mục | Cài đặt |
| --- | --- |
| Hồ sơ theo split, chọn lúc ghi | `val_id`, `test_id`, `test_ood` (cùng `validation`, `test` của plan `p1-v1`) → `pilot_full_p23`. `train` → `compact_train_topk_random`, trừ mẫu kiểm toán |
| Mẫu kiểm toán 5% của train | `int(sha256(utf-8(branch_family_id)).hexdigest(), 16) % 20 == 0` → `pilot_full_p23`. Không dùng RNG, nên Local, Colab và lần chạy lại sau gián đoạn chọn giống nhau |
| Tick anchor | Mọi hồ sơ, kể cả compact, giữ đủ plan tại tick anchor: mọi ứng viên, dtype gốc `float64`, khối tensor `anchor_*` riêng |
| Compact | Top-`K` theo cost, cộng `M` mẫu rút đều không lặp từ phần còn lại, mỗi ứng viên kèm chỉ số gốc (`candidate_indices`) |
| `K` | Đo, không chọn tay: `K` nhỏ nhất sao cho top-`K` giữ ≥ `99%` tổng trọng số MPPI ở ≥ `95%` số tick, đo trên trace `pilot_full_p23` của pilot |

## File đã đổi

| File | Thay đổi |
| --- | --- |
| [trace.py](../../../src/narrow_nav/navigation/trace.py) | Thêm chế độ `top_k_by_cost_plus_random` và trường `candidate_retention_random_m`. `_select_candidate_indices` trả cả số phần tử top-`K`; mẫu ngẫu nhiên rút bằng `PCG64`, seed theo `plan_id`. `MPPITraceRecorder(full_retention_ticks=...)` lưu khối `anchor_*` (7 tensor, dtype gốc) kèm SHA-256 từng hàng trong manifest. Plan record có thêm `num_top_k_retained` và `full_retention_anchor`. `MPPITraceReader.anchor_plan(tick)` đọc plan anchor; `verify_integrity` kiểm khối anchor (hàng, tick khai báo, hash, đủ `B` ứng viên). Thêm `topk_weight_mass_rule` và `trace_weight_rows`. Hồ sơ có `K` hoặc `M` còn `null` thì từ chối nạp |
| [mppi_trace_v1.yaml](../../../configs/navigation/mppi_trace_v1.yaml) | Thêm hồ sơ `compact_train_topk_random` (`K: null`, `M: null`, `candidate_retention_k_rule`). `pilot_full_p23` và `compact_training_candidate_provisional` giữ nguyên |
| [d11_trace_storage_v1.yaml](../../../configs/dataset/d11_trace_storage_v1.yaml) (mới) | Ánh xạ split → hồ sơ, mẫu kiểm toán (`modulus 20`, `residue 0`), `anchor_tick_full_retention: true` |
| [trace_storage_policy.py](../../../src/narrow_nav/dataset/trace_storage_policy.py) (mới) | `select_trace_profile`, `train_audit_bucket`, `check_profile_matches_policy` (chặn writer ghi sai hồ sơ), `verify_mppi_sampled_provenance` |
| [action_branching.py](../../../src/narrow_nav/dataset/action_branching.py) | Bộ chạy nhánh truyền tick anchor vào recorder |
| [d11_topk_weight_mass.py](../../../scripts/diagnostics/d11_topk_weight_mass.py) (mới) | Đo `K`: đọc trace đã công bố (`--traces`, đầu vào của pilot) hoặc chạy sơ bộ (`--simulate`) |
| Test mới | [test_d11_trace_storage.py](../../../tests/unit/test_d11_trace_storage.py), [test_d11_trace_native.py](../../../tests/simulation/test_d11_trace_native.py) |
| [test_d18_splits_unit.py](../../../tests/dataset/test_d18_splits_unit.py) | Tách catalog nhẹ thành hàm `fixture_catalog()` để test D11 dùng chung. Không đổi kiểm tra nào |
| Tài liệu | [TASK_09_11](../../tasks/dataset/TASK_09_11.md#hồ-sơ-mppi-trace-theo-split-d11-storage-2026-12-06) (mục mới và test (e)–(f)), [EPISODE_SCHEMA](../../schemas/EPISODE_SCHEMA.md#hồ-sơ-mppi-trace-theo-split-d11-storage-2026-12-06), [register](../../research/RESEARCHER_DECISION_REGISTER.md), [ROADMAP](../../ROADMAP.md) |

## Vì sao tick anchor phải đủ trace

Nhánh 4a `mppi_sampled_candidate` chọn đều trong các mẫu ngẫu nhiên khả thi tại anchor. Mẫu cấu trúc và nominal (chỉ số `0–7`) bị loại khỏi pool, và trọng số không được dùng để chọn. Vì vậy chỉ số 4a thường không nằm trong top-`K` theo cost. Test D10 dựng ca có chỉ số 4a nằm ngoài top-`4` + `2`.

Có khối anchor đủ ứng viên ở dtype gốc, `verify_mppi_sampled_provenance` kiểm được từ trace của nhánh tự nhiên:

1. Byte của plan anchor (`optimized_controls`, `sampled_controls`, `candidate_costs`, `cmd_filtered`) tái tạo đúng `prefix_fingerprint.mppi_controller_sha256` của nhánh 4a.
2. Rút lại với `candidate_sampling_seed` đã ghi cho ra đúng `candidate_index`.
3. Chuỗi lệnh tại chỉ số đó trùng từng bit với `future_10hz.proposed_candidate_10hz`.

Nhánh can thiệp không ghi plan ở tick anchor; điều này đã kiểm native ở N3. Theo W11-01, plan anchor nằm trong trace của episode tự nhiên. Khối anchor cũng giúp test (d) của W11-01: phần plan MPPI của `prefix_fingerprint` giờ tính lại được từ trace.

## Quy tắc K và lần đo sơ bộ

`topk_weight_mass_rule` tính, ở mỗi tick, `k_t` là số ứng viên nhỏ nhất (xếp theo trọng số giảm dần) có tổng trọng số ≥ `99%`. `K` là giá trị `k_t` thứ `⌈0,95·n⌉`. Top-`K` theo cost và top-`K` theo trọng số là cùng một tập, vì trọng số là softmax của `−cost/λ`.

**Lệnh:**

```bash
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B \
  scripts/diagnostics/d11_topk_weight_mass.py --simulate --trace-root <scratchpad>/d11_traces \
  --out runs/d11_topk_weight_mass/preliminary.json --workers 7
```

**Phạm vi đo:** **sơ bộ, chưa phải pilot.** 54 episode tự nhiên MPPI vòng kín: 6 card (OT chỉ `robot_overtaking`) × bề rộng `0,9 / 1,5 / 2,1 m` × ORCA/AVM/CSM, H1–H3 luân phiên. Có `20 943` tick optimizer đã chạy, `B = 128`, chạy trong `164 s`. Mỗi trace được ghi `pilot_full_p23`, đọc lại bằng `MPPITraceReader` rồi xóa.

| Kết quả | Giá trị |
| --- | --- |
| **K theo quy tắc** | **`35`** (đạt ở `95,08%` số tick) |
| `k_t` trung vị / p90 / p95 / p99 / max | `15 / 30 / 35 / 44 / 59` |
| K theo backend | ORCA `36`, AVM `35`, CSM `35` |
| K theo card | FA `30`, OT `27`, BC `35`, MG `36`, IN `39`, ND `40` |
| K theo lớp | H1 `36`, H2 `35`, H3 `35` |
| `K = 16` tạm thời | Trung vị `k_t` là `15`, nên `16` ứng viên giữ đủ `99%` trọng số chỉ ở khoảng một nửa số tick |
| Độ khác nhau (RMS giữa các cặp chuỗi lệnh) | Trong top-`16`: `0,204`; trong cả batch: `0,234` (trung vị theo tick) |

Dung lượng chưa nén của mỗi ứng viên được giữ mỗi tick là `401 B` (`sampled_controls` 360, cost 4, 7 thành phần cost 28, trọng số 4, mask 1, chỉ số 4). Ví dụ:

| Số ứng viên giữ mỗi tick | Dung lượng chưa nén |
| --- | --- |
| `K = 16` | `6,4 KB` |
| `K = 35` | `14,0 KB` |
| Full (`B = 128`) | `51,3 KB` |

Chưa gồm `M`, costmap, phần nén và khối anchor.

## Test

```bash
R="env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -rfs -p no:cacheprovider"
$R tests/unit/test_d11_trace_storage.py tests/simulation/test_d11_trace_native.py
$R tests/unit tests/dataset
$R tests/simulation/test_mppi_trace_09_08.py tests/simulation/test_mppi_baseline_09_07.py \
   tests/simulation/test_action_branching_09_09.py tests/simulation/test_d12b_branch_set.py \
   tests/simulation/test_d11_trace_native.py tests/simulation/test_d12a_conditioning_record.py
.venv/bin/ruff check .
```

| Bộ test | Kết quả |
| --- | --- |
| `test_d11_trace_storage.py` | `13 passed`: split eval → full (D01); mẫu kiểm toán theo hash, `≈ 5%`, ổn định và khớp công thức (D02); trên plan D18 thật: `500` family `val_id`, `1000` `test_ood`, kiểm toán `400–600`/`10 000` train (D03); chặn writer dùng sai hồ sơ và cấu hình tắt anchor (D04); hồ sơ compact từ chối nạp khi `K`/`M` `null`, hồ sơ 09.08 giữ nguyên (D05); top-`K` rồi `M` ngẫu nhiên kèm chỉ số gốc, tất định khi replay, có ứng viên tệ hơn cả top-`K` (D06); mẫu ngẫu nhiên phân bố đều ngoài top-`K` (D07); tick anchor đủ trace ở dtype gốc với cả compact lẫn full (D08); phát hiện sửa hash anchor (D09); kiểm lại 4a từ trace compact khi chỉ số nằm ngoài top-`K` + `M`, kèm 3 ca âm (D10); quy tắc `K` trên dữ liệu dựng sẵn (D11); quy tắc `K` chỉ nhận trace full (D12) |
| `test_d11_trace_native.py` | `3 passed`: family native gồm nhánh tự nhiên và nhánh 4a với hồ sơ compact (`K = 8`, `M = 8` chỉ cho test). Trace tự nhiên giữ đủ tick anchor (N1); `verify_mppi_sampled_provenance` đạt (N2); trace nhánh can thiệp dừng trước anchor (N3) |
| `tests/unit` + `tests/dataset` | `361 passed in 239.55s` (348 test cũ + 13 test mới), không fail, không skip |
| Mô phỏng: 09.08, 09.07, 09.09, D12b, D11 native, D12a | `43 passed in 383.68s` |
| `ruff check .` | `All checks passed!` |

## Phát hiện: verifier 09.08 báo sai trên trace full có cost lớn

`MPPITraceReader.verify_integrity()` (có từ 09.08, không do task này) tính lại softmax từ `candidate_costs` đã lưu ở `float32`, rồi so với trọng số đã ghi theo ngưỡng `1e-4`. Khi cost lớn, phép làm tròn `float32` làm lệch kết quả. Ở `fa_head_on_w090` × CSM × H3, tick 86, cost nằm trong khoảng `28 572–63 989` và λ = `0,55`. Tính lại từ cost `float64` gốc cho sai số `0`; từ cost `float32` cho sai số `5,9e-4`, nên verifier báo `softmax weight mismatch`.

Trong lần đo sơ bộ, `5/54` trace full bị lỗi này (CSM 4, ORCA 1). Dữ liệu không sai: trọng số đã ghi đúng là trọng số MPPI dùng lúc chạy. Script đo chỉ bỏ qua đúng lỗi này và vẫn dừng với mọi lỗi toàn vẹn khác. Nếu không sửa, pilot sẽ gặp lỗi verify trên chính các trace `pilot_full_p23`.

## Giới hạn

- `K = 35` là số sơ bộ: đo trên 54 episode chọn tay, chưa gồm SFM (OOD), `following`, `pedestrian_overtaking` và bề rộng `1,2 / 1,7 / 1,9 m`, Depth tắt. Hồ sơ compact vẫn để `K: null` cho tới khi đo trên trace của pilot.
- Chưa có số đo dung lượng nén của hồ sơ mới, vì chưa có `M`.
- Writer 09.11 chưa có, nên test (e)–(f) mới kiểm ở mức hàm và một family native, chưa kiểm trên writer thật.
- Khối anchor chưa giữ `iteration_*` (hiện `num_iterations = 1`, nên chưa có dữ liệu này).

## Cần researcher quyết định

1. **Giá trị `M`** (số mẫu ngẫu nhiên thêm vào sau top-`K`). Yêu cầu chỉ ghi "một số mẫu", chưa có số. Hồ sơ compact từ chối nạp khi `M` còn `null`.
2. **Chốt `K` sau pilot.** Bước này chạy `d11_topk_weight_mass.py --traces <trace pilot>`. Số sơ bộ hiện tại (`35`) chỉ để tham khảo, cho thấy `16` thấp hơn nhiều so với quy tắc.
3. **Cách xử lý lỗi verifier softmax trên `float32`.** Các phương án:
   - (i) lưu `candidate_costs` ở `float64` (thêm `512 B`/tick ở full);
   - (ii) đặt dung sai của verifier theo sai số làm tròn `float32` của cost (`≈ |c|·2⁻²⁴/λ`);
   - (iii) lưu cost dưới dạng `c − min(c)` ở `float32`.

   Phương án nào cũng đổi hợp đồng trace 09.08, nên tôi chưa sửa.
4. **Duyệt production** cho `compact_train_topk_random` (hiện `researcher_approved_for_production: false`).

## Addendum 2026-12-06 (bản sửa)

Exit: **`READY_WITH_LIMITATIONS`**. Đã cài cả 5 mục. Giới hạn duy nhất: `K` chỉ chốt được sau pilot, bằng `--freeze-k`.

| Mục | Cài đặt |
| --- | --- |
| 0. Pilot ghi full mọi split | `select_trace_profile(record, policy, *, phase)` và `check_profile_matches_policy(..., *, phase)`. `phase` bắt buộc, không có mặc định: `pilot` → `pilot_full_p23` cho mọi split (lý do `pilot_all_full`); `production` → luật theo split như cũ. [d11_trace_storage_v1.yaml](../../../configs/dataset/d11_trace_storage_v1.yaml) khai báo `phases: {pilot: all_full, production: by_split}`; loader từ chối khai báo khác |
| 1. `M = 16`, `B` từ cấu hình MPPI | `candidate_retention_random_m: 16` trong [mppi_trace_v1.yaml](../../../configs/navigation/mppi_trace_v1.yaml). `B` đọc từ `num_samples` của [mppi_baseline_v1.yaml](../../../configs/navigation/mppi_baseline_v1.yaml) qua `load_mppi_baseline_config`; không hard-code `128` |
| 2. `K` tự chốt sau pilot | `freeze_compact_k(K_rule, batch_size=B, random_m=M)` = `min(ceil_to_multiple_of_8(K_rule), B − M)`. `d11_topk_weight_mass.py --freeze-k --trace-index INDEX.jsonl`: chỉ đo trace có `split == "train"`; dừng nếu trace nào không verify hoặc có batch khác `B`; ghi evidence JSON, rồi ghi `candidate_retention_k`, `candidate_retention_k_evidence` và tăng `sampling_policy_version` (`…_v1` → `…_v2`). Từ chối chạy khi `K` đã có giá trị, nên `K` đóng băng suốt production. `K` theo backend/card chỉ nằm trong evidence |
| 3. Verifier (i) | Trace schema `2` (`TRACE_SCHEMA_VERSION`). `candidate_costs` và `iteration_candidate_costs` lưu `float64` ở mọi hồ sơ; `anchor_candidate_costs` vốn giữ dtype gốc `float64`; tensor khác vẫn `float32`. Ở schema `2`, verifier đòi cả ba tensor cost là `float64`, giữ ngưỡng softmax `1e-4` và kiểm tổng thành phần. Trace schema `1` cost `float32` vẫn đọc được: chỉ kiểm softmax hạ thành cảnh báo `legacy_float32_costs` trong `verify_integrity()["warnings"]`. Reader từ chối schema ngoài `{1, 2}` |
| 4. Duyệt production và cổng | `pilot_full_p23` và `compact_train_topk_random`: `researcher_approved_for_production: true`. `compact_training_candidate_provisional`: `false`, `deprecated: true`; chính sách từ chối dùng hồ sơ chưa duyệt hoặc deprecated. Thêm `pilot_storage_gate` và `production_shard_gate` trong [trace_storage_policy.py](../../../src/narrow_nav/dataset/trace_storage_policy.py); trượt cổng ném `ContractError` (bug phải sửa, không nới) |

Tham khảo, không phải `K` chốt: với `K_rule = 35` của lần đo sơ bộ, công thức cho `K = 40`.

### Quyết định tạm (quy tắc mặc định: giữ dữ liệu đầy đủ hơn)

1. `iteration_candidate_costs` cũng lưu `float64`, vì nó là cost ứng viên giống `candidate_costs`. Hiện `num_iterations = 1` nên chưa có dữ liệu.
2. Trace không verify được khi chốt `K` thì script dừng (invariant "trace không verify được"), không bỏ qua trace đó.
3. Writer 09.11 chưa có, nên ánh xạ trace → split khi chốt `K` lấy từ một file index (`trace_dir`, `split`, `backend`, `scenario_card_id`) do pilot xuất ra.
4. Cổng pilot đòi trace của mọi family dùng `pilot_full_p23`, ngoài ba kiểm tra đã liệt kê, vì mục 0 yêu cầu như vậy.
5. Test 09.08 T07 đổi một assert: `pilot_full_p23.researcher_approved_for_production` giờ là `true` theo quyết định.

### Test

| Lệnh (runtime native, `env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -p no:cacheprovider …`) | Kết quả |
| --- | --- |
| `tests/unit/test_d11_trace_storage.py` (thêm d12–d18: pha pilot, chính sách từ chối hồ sơ chưa duyệt/deprecated, `M = 16` và công thức `K`, cost `float64` ở mọi hồ sơ, hạ cấp cảnh báo legacy, hai cổng, `--freeze-k` ghi một lần rồi từ chối) | `20 passed` |
| `tests/unit tests/dataset` | `401 passed` |
| `tests/simulation tests/integration` (gồm 09.08 T01–T08, D11 native, 09.09) | `350 passed, 4 skipped, 1 xfailed` (skip là các cổng có sẵn; xfail là N01b của D13) |
| `.venv/bin/ruff check .`, `git diff --check` | sạch |
