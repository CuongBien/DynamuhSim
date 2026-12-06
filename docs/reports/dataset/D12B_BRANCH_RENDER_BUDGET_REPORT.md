# D12B_BRANCH_RENDER_BUDGET_REPORT: D12b-MIX phần 3 (render và lưu ảnh tương lai ở nhánh can thiệp)

- **Ngày:** `2026-12-06`
- **HEAD:** `b7a2337e51fb4fa0e2707a10e03e2f4103aeaa43`, nhánh `mujoco`, working tree dirty. Các thay đổi dirty có từ trước, do D12A, RG, P2, P3 và người dùng.
- **Môi trường:** `runs/native_runtime/venv` (Python `3.12.3`, MuJoCo `4.0.0`, `MUJOCO_GL=egl`).
- **Config:** `action_branching_v1.yaml` (`6ca299d6809cf4f4…`) và `mppi_baseline_v1.yaml`, không đổi.
- **Exit:** **BLOCKED**. Không đổi mã sản phẩm và không đổi config.

## Phạm vi

Mục tiêu của P4 là giảm chi phí nhánh can thiệp mà không đổi nhãn, bằng cách chỉ render các cảm biến mà shield/tracker cần và không lưu ảnh tương lai. Có ba lý do chặn:

- **Phụ thuộc:** P4 cần P3 PASS. Lúc viết báo cáo này, [D12B_BRANCH_SET_REPORT](D12B_BRANCH_SET_REPORT.md) là BLOCKED. *Cập nhật cùng ngày:* sau quyết định researcher, P2 và P3 đạt READY_WITH_LIMITATIONS, `action_branching_v2.yaml` đã có, và 4a đổi tên thành `mppi_sampled_candidate`. Các chặn còn lại của P4 không phụ thuộc vào thay đổi đó (xem Exit).
- **Bước 2 vướng hợp đồng runtime:** cảm biến duy nhất bỏ được là RGB, nhưng runtime bắt buộc mọi mẫu depth có RGB ghép cặp.
- **Kết quả đo:** render chiếm khoảng 1–2% thời gian một nhánh, nên bỏ RGB gần như không giảm chi phí. Chi phí chính nằm ở bước dựng payload depth trong `core`, nằm ngoài phạm vi P4.

Tôi đã làm bước 1 (xác minh), bước 5 (chứng minh bit-exact bằng diagnostic, không đổi mã sản phẩm), bước 6 (đo thời gian) và T10.

## Bước 1, XÁC MINH: shield và tracker dùng cảm biến nào sau anchor

Trong 3 s sau anchor, nhánh can thiệp (scripted, và sau này `mppi_nonselected`, vốn cũng chạy mở vòng theo chuỗi đề xuất) **không chạy MPPI**. Mỗi tick 50 ms, `_execute_single_branch_from_reset` gọi `reader.build_view` rồi `_apply_observable_branch_safety_shield` ([action_branching.py](../../../src/narrow_nav/dataset/action_branching.py)).

| Thành phần | Cảm biến đọc thật | Bằng chứng |
| --- | --- | --- |
| Shield nhánh: luật `lidar_proximity_shield` | **LiDAR** (`view.sample(LIDAR_SENSOR_ID)` rồi `lidar_scan_to_robot_base_xy`) | `_apply_observable_branch_safety_shield` |
| Shield nhánh: luật `human_proximity_shield` | **`view.human_tracks`**, tức output của tracker | Cùng hàm |
| Human tracker `SensorHumanTracker` (`sensor_lidar_depth_kf_v1`) | **LiDAR**, **odometry** và **Depth** khi `use_depth_fusion = include_depth = True`. Depth tinh chỉnh vị trí người `est_xy` bằng patch torso, nên ảnh hưởng thẳng tới `human_proximity_shield` | [tracker.py](../../../src/narrow_nav/perception/tracker.py): `_detect_humans_from_lidar_and_depth`, `update` |
| Bộ đồng bộ `CausalSensorSynchronizer` | Bắt buộc có `lidar`, `imu`, `wheel_encoder`, `odometry`; `depth` là tùy chọn khi `include_depth` | `_default_sync_specs` |
| **RGB** | **Không thành phần nào đọc.** Trong `perception`, `navigation` và `core` không có chỗ nào đọc `.rgb`; RGB chỉ được băm vào fingerprint tiền tố (`tick < anchor`) | `grep` trên `src/narrow_nav` |

**Kết luận bước 1:**

- Shield/tracker sau anchor cần **LiDAR, Depth, odometry**; synchronizer còn đòi IMU và wheel encoder.
- **Chỉ RGB không được dùng.**
- Ý "World Model không cần ảnh RGB–Depth tương lai" vẫn đúng ở mức nhãn, nhưng shield vẫn cần **depth tương lai** qua tracker. Vì vậy không được bỏ render depth: bỏ depth sẽ đổi track, rồi đổi lệnh shield, rồi đổi nhãn.

## Bước 2–3: chưa triển khai (BLOCKED)

- **Bỏ render RGB vi phạm hợp đồng runtime.** [lifecycle.py](../../../src/narrow_nav/simulation/lifecycle.py) (khoảng dòng 546) từ chối mọi mẫu D435i có `sample.rgb is None` với lỗi `ContractError("invalid D435i capture pair")`. Tôi đã thử bằng diagnostic và gặp đúng lỗi này. Đây là hợp đồng RGB–Depth ghép cặp của simulation. Đổi nó là đổi ranh giới dữ liệu giữa simulation và dataset, nên theo AGENTS.md phải có ADR cùng cập nhật schema. Việc đó vượt phạm vi P4 và tôi không tự làm.
- **Không có archive để chặn.** `execute_branch_family` không ghi ảnh: bản ghi nhánh chỉ có số mẫu depth (`depth_samples_total`) và fingerprint tiền tố. Writer shard 09.11 chưa tồn tại (cùng phát hiện với [D12A-09](tasks/D12A-09.md)). Yêu cầu "không lưu ảnh tương lai của nhánh can thiệp" hiện đã thỏa vì chưa có gì lưu ảnh. Từ `2026-12-06`, yêu cầu này nằm trong đặc tả writer ([W11-01](../../tasks/dataset/TASK_09_11.md#lưu-trữ-theo-loại-nhánh-d12b-mix-2026-12-06)), mở rộng ra mọi khung cảm biến sau anchor chứ không riêng ảnh.
- **Nhánh `natural_closed_loop_mppi`** giữ nguyên toàn bộ render (bước 3); diagnostic không chạm vào nhánh này.

## Bước 4: cờ `intervention_branch_future_rendering` (BLOCKED)

`action_branching_v2.yaml` chưa tồn tại (P2 BLOCKED). Tôi không tạo profile và không thêm metadata bản ghi.

## Bước 5: chứng minh không đổi nhãn (diagnostic, PASS)

Script [d12b_render_budget.py](../../../scripts/diagnostics/d12b_render_budget.py) chạy cùng một family hai lần:

- Cảnh `fa_head_on_w120`, ORCA `H2`, seed `90903`, anchor `2,0 s`, **depth bật**.
- Bốn nhánh là bộ K = 4 của fixture P3: tự nhiên, `scripted_advance`, `scripted_stop` và `scripted_lateral_left` (nhánh 4b).

Hai chế độ:

- **`full`:** render đầy đủ như production.
- **`rgb_off_post_anchor`:** chỉ ở nhánh can thiệp và chỉ với các lần chụp sau anchor, **bỏ pass render RGB**. Hợp đồng ghép cặp vẫn đòi một RGB, nên vị trí đó nhận một ảnh toàn số 0 đúng kích thước. Ảnh này không render và không ghi ra đâu.

Cổng được gắn bằng `pytest.MonkeyPatch` quanh `D435iCapture.capture` và `DepthCamera.capture_rgb`, nên không đổi mã sản phẩm.

| Nhánh | Mẫu RGB thay bằng ảnh rỗng | Trường nhãn bit-exact | Trường khác của bản ghi |
| --- | ---: | --- | --- |
| `natural_closed_loop_mppi` | 0 | **có** | không lệch |
| `scripted_advance` | 60 | **có** | không lệch |
| `scripted_stop` | 60 | **có** | không lệch |
| `scripted_lateral_left` | 60 | **có** | không lệch |

- **Trường nhãn được so** (so từng byte, kể cả NaN): toàn bộ `future_10hz` (gồm `m1_human_trajectory_target`, các mask, `applied_vs_proposed_*`), toàn bộ `post_native_50ms` (lệnh 50 ms `requested/filtered/limited/executed`, `safety_override_mask` và lý do), `valid_step_count`, `end_reason`, `status`, `last_valid_tick`, `prefix_fingerprint` và `depth_samples_total`.
- **Trường khác:** mọi khóa còn lại, gồm `p5_evaluation`, cũng không lệch (bỏ qua các định danh family/episode vốn khác nhau theo tên family).

**Kết luận:** nội dung RGB sau anchor không ảnh hưởng nhãn, và kết luận này khớp với bước 1. Đây là bằng chứng cho chế độ "bỏ RGB", **không** phải cho "bỏ depth".

## Bước 6: thời gian mỗi nhánh

Cùng lần chạy trên, đơn vị giây:

| Nhánh | Chế độ | Pass RGB | Pass depth | Dựng payload depth | Tổng nhánh |
| --- | --- | ---: | ---: | ---: | ---: |
| `natural_closed_loop_mppi` | full | 0,39 | 0,62 | 14,39 | 24,29 |
| | rgb_off | 0,34 | 0,56 | 13,68 | 23,41 |
| `scripted_advance` | full | 0,37 | 0,59 | 13,61 | 21,67 |
| | rgb_off | 0,15 | 0,54 | 12,43 | 19,47 |
| `scripted_stop` | full | 0,37 | 0,53 | 13,74 | 21,70 |
| | rgb_off | 0,15 | 0,51 | 10,19 | 15,66 |
| `scripted_lateral_left` | full | 0,34 | 0,51 | 13,19 | 21,12 |
| | rgb_off | 0,12 | 0,45 | 9,27 | 14,43 |

Cách đọc bảng:

- **Phần tiết kiệm thật của RGB là khoảng `0,22 s` mỗi nhánh can thiệp**, tức khoảng `1%` của tổng: pass RGB giảm từ `0,34–0,37` xuống `0,12–0,15 s`, vì 60/100 lần chụp nằm sau anchor.
- Tổng nhánh giảm nhiều hơn mức đó (tới 6,7 s), nhưng phần chênh nằm ở **dựng payload depth**, bước không phụ thuộc RGB. Nhánh tự nhiên, vốn không bị đổi gì, cũng dao động khoảng 0,9 s. Phần chênh này là nhiễu tải máy giữa hai lần chạy, không phải tiết kiệm. Một probe trước đó với cùng family cho tổng 34–38 s mỗi nhánh, cho thấy thời gian thực trên máy này dao động mạnh.
- **Render (RGB + depth) chỉ chiếm khoảng `2,5–4,5%` thời gian nhánh.** Phần lớn, **`59–63%`**, là dựng payload depth.

### Nguyên nhân chính của chi phí (ngoài phạm vi P4)

cProfile một nhánh `scripted_stop` có depth cho tổng 106,7 s (có overhead của profiler):

| Hàm | Thời gian tích lũy |
| --- | ---: |
| `depth_camera._payload` (304 lần gọi) | 95,3 s |
| `SensorPayload.__post_init__` ([observations.py](../../../src/narrow_nav/core/observations.py)) | 91,5 s |
| `validation.finite` (62.153.467 lần gọi, 1 lần mỗi pixel) | 52,9 s |
| `mjr_readPixels` (cả RGB và depth) | 0,75 s |
| Tracker `_detect_humans_from_lidar_and_depth` | 1,32 s |
| `mj_step` | 0,59 s |

`SensorPayload` lưu ảnh depth 640×480 dưới dạng `tuple` các float, rồi kiểm `finite()` và `require_type(bool)` cho **từng phần tử** bằng vòng lặp Python. Mỗi lần chụp, hàm này chạy cho cả ảnh quan sát lẫn ảnh clean. Đây là đòn bẩy giảm chi phí thật, áp dụng cho mọi nhánh kể cả nhánh tự nhiên và cho cả việc thu episode. Tuy vậy `SensorPayload` là kiểu dữ liệu của `core` dùng chung toàn repo, nên cần một task riêng có kiểm bit-exact, không nên làm trong P4.

## Test

| Lệnh | Kết quả |
| --- | --- |
| `env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B scripts/diagnostics/d12b_render_budget.py` | `all_label_fields_bit_exact=True` (bước 5, diagnostic native) |
| `env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -rs -p no:cacheprovider tests/simulation/test_action_branching_09_09.py -k t10` | `1 passed, 10 deselected in 84.73s` (T10 replay) |
| `.venv/bin/ruff check .` | `All checks passed!` |
| Test "archive không chứa ảnh tương lai nhánh can thiệp" | **Chưa có, BLOCKED**: chưa có writer archive 09.11. Bản ghi nhánh hiện không chứa ảnh |
| Test pytest bit-exact cho chế độ mới | **Chưa có**: chế độ chưa được triển khai. Bằng chứng bước 5 là diagnostic ở trên, không báo là test PASS của một tính năng |

Probe cProfile và probe thời gian render đầu tiên là script tạm trong scratchpad, không đưa vào repo. Số của chúng chỉ dùng để định vị nguyên nhân.

## Artifact

| Artifact | SHA-256 (16 ký tự đầu) |
| --- | --- |
| `runs/task_d12b_local/evidence/d12b_render_budget.json` | `d7a0a3373111c616` |

## File đã đổi

| File | Thay đổi |
| --- | --- |
| [d12b_render_budget.py](../../../scripts/diagnostics/d12b_render_budget.py) | File mới: diagnostic bước 5–6 |
| [RESEARCHER_DECISION_REGISTER.md](../../research/RESEARCHER_DECISION_REGISTER.md) | §3, mục `D12b-MIX`: thêm một dòng liên kết tới báo cáo này |
| `docs/reports/dataset/D12B_BRANCH_RENDER_BUDGET_REPORT.md` | File mới: báo cáo này |

Không đổi mã sản phẩm, config hay test.

## Giới hạn

- Chỉ đo một family, một cảnh, một máy. Thời gian thực dao động mạnh giữa các lần chạy.
- Kết luận bước 1 cho 4a: `mppi_sampled_candidate` giờ đã có. Trong `_execute_single_branch_from_reset`, sau anchor nó đi đúng nhánh mã mở vòng của scripted (`proposed_10hz_controls` cộng `_apply_observable_branch_safety_shield`), không chạy MPPI. Phép đo thời gian và so bit-exact ở trên chưa chạy lại với 4a.
- Ảnh rỗng trong diagnostic chỉ để thỏa hợp đồng ghép cặp. Nếu sau này bật chế độ bỏ RGB thật, cần quyết định hợp đồng (xem dưới) rồi chạy lại phép so bit-exact bằng mã thật.

## Cần researcher quyết định

1. ~~Có còn theo đuổi chế độ `shield_tracker_only` không?~~ **Đã chốt `2026-12-06`: không triển khai** (task `D12B-09` / `D12B-10`). Lợi ích ≈ `1%` không đáng để sửa hợp đồng RGB–Depth và viết ADR; giữ render đầy đủ cho mọi nhánh; không tạo cờ `intervention_branch_future_rendering`.
2. ~~Có mở task riêng tối ưu `SensorPayload` của `core` không?~~ **Đã chốt `2026-12-06`: mở `PERF-01`…`PERF-03`**, chỉ đổi cách kiểm tra, giữ lưu trữ `tuple`.
3. ~~Ghi yêu cầu "không lưu ảnh tương lai của nhánh can thiệp" vào đặc tả writer 09.11.~~ **Đã chốt `2026-12-06`** và đã ghi thành [W11-01](../../tasks/dataset/TASK_09_11.md#lưu-trữ-theo-loại-nhánh-d12b-mix-2026-12-06): nhánh tự nhiên lưu đủ cảm biến cả episode; nhánh can thiệp chỉ lưu nhãn và metadata; tiền tố 2 s không lưu lặp, tham chiếu qua `branch_family_id`; kèm 4 test (a)–(d).
4. Phần phụ thuộc P2/P3 đã chốt ngày `2026-12-06`. Nếu bật chế độ mới, thêm cờ `intervention_branch_future_rendering` vào `action_branching_v2.yaml` (tăng phiên bản profile).

## Exit

**BLOCKED.**

- **Đã làm:** bước 1 xác minh (shield/tracker dùng LiDAR, Depth, odometry, còn RGB không được dùng); bước 5 chứng minh nhãn bit-exact khi bỏ RGB sau anchor (diagnostic native); bước 6 đo thời gian; T10 PASS.
- **Còn chặn:**
  - Bước 2: bỏ RGB vi phạm hợp đồng RGB–Depth ghép cặp; không bỏ được depth vì tracker cần.
  - Bước 4: chưa có `v2`.
  - Test archive: chưa có writer 09.11.
  - Phụ thuộc P3 lúc chạy chưa PASS (nay READY_WITH_LIMITATIONS).

## Tóm tắt

Sau anchor, shield của nhánh can thiệp dùng LiDAR và track người; tracker lại dùng depth để tinh chỉnh vị trí người. Vì vậy chỉ RGB là không cần, còn depth tương lai vẫn phải render. Bỏ RGB sau anchor không đổi một bit nhãn nào trên 4 nhánh, nhưng chỉ tiết kiệm khoảng 0,22 s mỗi nhánh (khoảng 1%). Muốn làm thật còn phải sửa hợp đồng RGB–Depth ghép cặp của runtime. Chi phí lớn nằm ở chỗ khác: khoảng 60% thời gian mỗi nhánh có depth là để `SensorPayload` của `core` kiểm từng pixel bằng Python. Đây là hướng tối ưu đáng làm, nhưng cần một task riêng. Tôi không đổi mã sản phẩm hay config, và không tạo `v2`.
