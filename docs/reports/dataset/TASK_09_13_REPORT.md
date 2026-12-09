# TASK 09.13 · Pilot tương tác, QA và nghiệm thu Local

**Exit status: `READY_WITH_LIMITATIONS` (Local) · Colab `BLOCKED`.** Các quyết định ở mục 9 đã được researcher chốt ngày 2026-12-09; dataset v1 được đóng băng lại với plan `p1-v8` ([báo cáo](FREEZE_P1V8_REPORT.md), [sổ quyết định 3h](../../research/RESEARCHER_DECISION_REGISTER.md#3h-đóng-băng-lại-dataset-v1-plan-p1-v8--2026-12-09)). Đây là pilot Local, không phải `READY_FOR_PRODUCTION`. Các cổng bắt buộc chạy được trên Local đều đạt. Bốn quyết định researcher còn chặn việc thu production trên máy này (mục 9). Lý do Colab `BLOCKED`: D19-EXEC chưa chạy, theo quyết định researcher; đây không phải lỗi. Phần parity Local–Colab được bỏ.

[Yêu cầu 09.13](../../tasks/dataset/TASK_09_13.md) · [Hợp đồng chung](../../tasks/dataset/COMMON_CONTRACT.md) · [INTEGRATE](INTEGRATE_REPORT.md) · [Bản đóng băng v1](../../../configs/dataset/dataset_v1_freeze.json) · [Sổ quyết định, mục 3g](../../research/RESEARCHER_DECISION_REGISTER.md#3g-pilot-0913--2026-12-09)

## 1. Phạm vi

| Hạng mục | Giá trị |
| --- | --- |
| Nền tảng | Local. i5-1340P (4P + 8E, 16 luồng), 23 GiB RAM, 8 GiB swap, không có GPU NVIDIA. Render bằng `MUJOCO_GL=egl` trên Mesa (iGPU Intel), giống smoke INTEGRATE và notebook |
| Quy mô | 100 family của plan `p1-v7`, pha `pilot`, trace `pilot_full_p23` cho mọi episode (addendum D11 2026-12-06) |
| Dữ liệu ra | `runs/task_09_13/pilot/store` (durable), tách khỏi dữ liệu production. Pilot không tính vào release |
| Không thay đổi | Catalog `p1/v5`, plan `p1-v7`, code release, ngưỡng, quota |
| Thay đổi trong repo | `K` trong [mppi_trace_v1.yaml](../../../configs/navigation/mppi_trace_v1.yaml) qua `--freeze-k`, kèm [evidence](evidence/d11_freeze_k_task_09_13.json). Ba test D11 theo trạng thái đã chốt (mục 6, T11). Báo cáo này. Mục 3g trong sổ quyết định |
| DOCX PBL6 | Chỉ dùng để đối chiếu. Mô phỏng thực tế là chuẩn |

## 2. Entry checks

| Kiểm tra | Kết quả |
| --- | --- |
| Git | `mujoco` @ `a418b59eb3d534b53d479b8cb6cc66f7e6060feb`, cây sạch lúc thu. Mọi manifest episode ghi `runtime_sha256`, commit và trạng thái dirty qua stamp runtime |
| Catalog `p1/v5` | `catalog.json` `9375f1d3…204a`, `MANIFEST.json` `beb2e6bb…b58` khớp bản đóng băng |
| Plan `p1-v7` | `runs/integrate/release/plan_p1_v7.jsonl` `074033e9…b6`, `plan_id` `ddad8312…441` khớp |
| Hồ sơ collider | `d13_articulated_v4.yaml` `b12a3b17…ed2d` khớp |
| Ổ đĩa | 136 GB trống trước pilot. Pilot dùng ~31 GiB (durable 15 GiB, local 15 GiB, scratch 1 GiB). Còn 106 GB |
| Runtime-proof Local (09.00E) | **BLOCKED.** Bằng chứng cũ nằm ở `/tmp` và đã mất. Lượt chạy lại `preflight_dataset_runtime.py --platform local` trên HEAD dừng ở dòng `stack differs from the archived 08F native compatibility profile`. Script ghim `shapely==2.1.2`, còn `pyproject.toml`/`uv.lock` ghim `2.2.0`. Hash native JuPedSim/pyrvo2 khớp. Script không được vá. Bằng chứng: `runs/task_09_13/preflight/` |
| Thay thế cho runtime-proof | CLI `collect --platform local` không đòi bằng chứng này. Cả 100 episode có `runtime_sha256` `7dc50a7d…ff79` và `collection_profile_sha256` `8527a563…4b10`, **trùng từng bit với 8 episode smoke INTEGRATE**, tức stack đã qualify release v5 |
| Reservation | Mỗi family một grant `collect reserve --range i:i --platform local` (100 grant trong `pilot/store/reservations/`). Bốn split khóa `local` trong `platform_locks.json` của store pilot |
| Dry-run | `collect --dry-run` đúng 100 family: train 60, val_id 10, test_id 10, test_ood 20, khớp danh sách chọn |

## 3. Chọn 100 family

Script `runs/task_09_13/tools/select_families.py` (ngoài Git) chỉ đọc trường plan cố định trước khi thu. Script không dùng kết quả MPPI, thời lượng hay dung lượng.

- **Ngân sách theo phần:** train 60, val_id 10, test_id 10, test_ood trục backend (SFM) 10, test_ood trục card (IN) 10.
- **Phủ tham lam trong từng phần.** Mỗi bước chọn family thêm nhiều đặc trưng chưa phủ nhất, theo trọng số: (card, bề rộng) ×3, (card, backend × H/NC) ×2, (backend × H/NC) ×2, (bề rộng, backend × H/NC) ×1, (card, số người) ×1, (card, complexity_tier) ×1. Không lặp lại ô đầy đủ (card, bề rộng, backend, H/NC).
- **Hòa:** xếp tăng dần theo `sha256("task_09_13_pilot_v1|" + family_id)`.
- **Phủ đạt được:** 100 ô đầy đủ khác nhau trên tổng 593 ô của plan. Card × bề rộng **47/47**. Backend × H/NC **13/13**. Card × lớp 85/101. Số người 0–8. Tầng easy/medium/hard = 69/20/11. NC = 9 family, ít hơn tỷ lệ 19% của plan vì NC chỉ là 1 trong 13 lớp.
- **Lô:** 10 lô, mỗi lô 10 family theo thứ tự chỉ số plan. Danh sách đầy đủ, gồm `family_id`, có trong `runs/task_09_13/selection.json`.

Chỉ số plan của 100 family:

| Phần | Chỉ số plan |
| --- | --- |
| val_id | 73, 91, 104, 245, 295, 373, 382, 387, 494, 495 |
| test_id | 510, 627, 707, 726, 740, 776, 813, 904, 938, 973 |
| test_ood (SFM) | 1069, 1070, 1080, 1209, 1270, 1276, 1328, 1367, 1414, 1488 |
| test_ood (IN) | 1506, 1550, 1575, 1704, 1735, 1747, 1756, 1779, 1953, 1954 |
| train | 2297, 2345, 2543, 2828, 2868, 2955, 3161, 3220, 3275, 3413, 3497, 3608, 3719, 3806, 3930, 3933, 4084, 4272, 4393, 4547, 5076, 5561, 5619, 5840, 5884, 6040, 6334, 6457, 6682, 6999, 7142, 7433, 7741, 8061, 8211, 8235, 8276, 8565, 8585, 8937, 8939, 9022, 9067, 9139, 9419, 9513, 9952, 10153, 10211, 10802, 10812, 10871, 10945, 11003, 11538, 11678, 11740, 11754, 11838, 11995 |

## 4. Lệnh thực tế

Môi trường chung: `runs/native_runtime/venv/bin/python` (JuPedSim 1.4.2+task04u), `MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONPATH=src:. PYTHONDONTWRITEBYTECODE=1`, không có `DISPLAY`/`WAYLAND_DISPLAY`. `C` = `--catalog data/catalogs/p1/v5/catalog.json --plan runs/integrate/release/plan_p1_v7.jsonl`.

```bash
# Preflight Local (BLOCKED, mục 2)
python -B scripts/diagnostics/preflight_dataset_runtime.py --platform local \
  --expected-commit a418b59eb3d534b53d479b8cb6cc66f7e6060feb \
  --scratch-dir runs/task_09_13/preflight/scratch --publish-dir runs/task_09_13/preflight/publish
# Chọn family, reservation + dry-run, thu (driver chạy nền bằng setsid nohup)
python -B runs/task_09_13/tools/select_families.py <catalog> <plan> runs/task_09_13/selection.json
python -B runs/task_09_13/tools/pilot_driver.py prepare   # reserve --range i:i, collect --dry-run
python -B runs/task_09_13/tools/pilot_driver.py run 12    # lần 1, bị ngắt có chủ đích (T09)
python -B runs/task_09_13/tools/pilot_driver.py run 10    # lần 2, sau khi swap xuất hiện
#   mỗi family:  /usr/bin/time -v python -m scripts.dataset.collect collect $C --output pilot/local_store \
#     --platform local --phase pilot --reservation <grant> --workers 1 --completed-from pilot/store --range i:i
#   mỗi lô 10:   collect merge $C --output pilot/store --source pilot/local_store ; collect verify $C --output pilot/store
# Sau thu
python -m scripts.dataset.collect verify $C --output pilot/store --deep
python -m scripts.dataset.collect trace-index $C --output pilot/store --trace-index qa/trace_index.jsonl
python -m scripts.dataset.collect snapshot $C --output pilot/store --snapshot qa/store_snapshot.json
python -m scripts.dataset.windows build|build|snapshot|sample $C --store pilot/store --index qa/windows.sqlite3 ...
python -B runs/task_09_13/tools/guard_replay.py pilot/store qa/guard.jsonl -j10 <100 chỉ số>
python -B runs/task_09_13/tools/qa_analyze.py
python -B scripts/diagnostics/d11_topk_weight_mass.py --freeze-k --trace-index runs/task_09_13/qa/trace_index.jsonl \
  --out docs/reports/dataset/evidence/d11_freeze_k_task_09_13.json
python -B runs/task_09_13/tools/estimate.py 48 16
python -B runs/task_09_13/tools/visual_replay.py runs/task_09_13/visual <chỉ số:nhãn> ...
runs/task_09_13/tools/pytest_shards.sh runs/task_09_13/pytest 6
.venv/bin/ruff check --no-cache .
```

**Vì sao mỗi family một coordinator.** CLI chỉ nhận `--workers` từ 1 đến 4 và `--range` là đoạn liên tục, trong khi 100 family nằm rải trên plan. Store khóa coordinator bằng `flock` và khóa từng family, nên nhiều coordinator ghi chung một store là cơ chế được hỗ trợ sẵn. Không sửa CLI.

**Worker và RAM.** Lần chạy đầu dùng 12 coordinator. Swap tăng 372 MiB sau 30 s, nên driver hạ còn **10 slot** cho mọi lượt khởi chạy sau (ghi trong `pilot/driver.jsonl`). Nguyên nhân: mỗi coordinator giữ index plan + catalog ~375 MiB trong lúc chờ worker (12 × 375 MiB ≈ 4,5 GiB). Thêm vào đó, 12 worker × ~1,0 GiB và ~6,9 GiB ứng dụng desktop (VS Code, Claude). Swap ổn định ở 2–4 GiB, swap-in thấp và RSS worker không đổi, nên không có thrashing.

## 5. Provenance

| Trường | Giá trị |
| --- | --- |
| Episode | 100 COMPLETED, 100 `episode_id` khác nhau, 100 `family_id` khác nhau |
| Nền tảng / pha / trace | `local` 100 · `pilot` 100 · `pilot_full_p23` 100 |
| Runtime | Python 3.12.3, Linux 7.0.0-44, mujoco 4.0.0, jupedsim 1.4.2+task04u, numpy 2.5.4, shapely 2.2.0, `mujoco_gl: egl`. `runtime_sha256` `7dc50a7db44f20735532226900a8d1a1eaf2e3fddf3dea5873908b45a14bff79` |
| Hồ sơ thu | `collection_profile_sha256` `8527a563b315ae78d7f17f87f5e669da8063a435f6d8fa02dcedcde29dd94b10` |
| Snapshot store | `qa/store_snapshot.json`: `snapshot_sha256` `d917fb40b47ef87528969dd3f3f9e6a5aa83100bd69419672f9677a1e9f2f669`, 100 thành viên |
| Snapshot cửa sổ | `qa/windows_snapshot.json`: `snapshot_sha256` `669609383049ed73f28bd4398dd251caa85f0fdb750eef6849416db193d039d8` |
| Sau khi chốt K | `mppi_trace_v1.yaml` đổi, nên `collection_profile_sha256` của production sẽ khác pilot. Đây là kỳ vọng: pilot và production dùng store riêng. Bundle Colab `a418b59e` vẫn chứa K `null` và cần dựng lại sau khi commit |

## 6. Kết quả test

| Test | Kết quả | Bằng chứng chính |
| --- | --- | --- |
| **T01** smoke native complete | **PASS** | 100/100 COMPLETED, **0 attempt FAILED**. `verify --deep` rc 0 trên 100 family (prefix fingerprint, hợp đồng lưu nhánh, provenance 4a, đồng hồ cảm biến, RGB–Depth VGA) |
| **T02** ma trận phủ tương tác | **PASS (có giới hạn)** | Phủ như mục 3. 279 anchor từ 144 sự kiện, 1.116 nhánh (279 tự nhiên, 700 scripted, 137 `mppi_sampled` 4a). 10 family không có anchor (OS 0 người hoặc FP/OT/MG không đủ gần), chỉ có cửa sổ tự nhiên. Tỷ lệ kết quả theo tầng ở mục 7. Không đặt tỷ lệ 50/50 |
| **T03** phân biệt thành công/thất bại hợp lệ | **PASS, có phát hiện chờ researcher** | P5: 68 SUCCESS, 29 TIMEOUT, 3 COLLISION, tất cả giữ lại. Phát hiện F1 (ngưỡng đích engine 0,1 m ↔ D03 0,3315 m) ở mục 8 |
| **T04** witness FA spatial / ND temporal / infeasible | **PASS** | FA, BC, MG, OT: `SPATIALLY_FEASIBLE`. ND, FP, IN, đa số OS: `TEMPORALLY_FEASIBLE`. Catalog v5: 1.841/1.841 case có `solvability.status = WITNESS` (E2). Một case `INFEASIBLE_UNDER_DECLARED_CONSTRAINTS` (đối chứng ND) có 0 family. Phát hiện F4: 36 case giữ nhãn `feasibility_class: UNKNOWN` cũ |
| **T05** bằng chứng phản ứng H1–H3 | **PASS (mô tả, không tuyên bố sim-to-real)** | Cờ FDE người advance–stop > 0,25 m (D18): H1 40/94 anchor, H2 18/88, H3 17/64; NC 33 anchor mang `noncooperative_by_design`. Trung vị FDE 0,015 m. Đây là mức hợp tác được cấu hình, không phải nhãn phản ứng mỗi tick |
| **T06** đầu vào nhân quả và tính toàn vẹn nhãn | **PASS** | `assert_policy_view_clean` chạy ở mọi tick lúc thu. 137/137 nhánh 4a qua `verify_mppi_sampled_provenance`. Index 09.12: 21.429 cửa sổ (train 13.630, val_id 2.437, test_id 2.679, test_ood 2.683). Dựng lại chèn 0 cửa sổ. Mẫu mỗi split đủ 30 bước tương lai |
| **T07** visual replay | **PASS** | 17 hình trong `runs/task_09_13/visual/`, chọn trước theo quy tắc: family đầu tiên của mỗi card; mọi COLLISION; mọi ca bị loại vì guard; ca TIMEOUT sát đích đầu tiên; ca TIMEOUT FP đầu tiên |
| **T08** lưu trữ và throughput | **PASS (đo thật)** | Mục 7. Phát hiện F2 (dung lượng vượt ổ) và F3 (checkpoint O(N²)) |
| **T09** Local–Colab merge/recovery | **Local PASS · Colab BLOCKED** | Ngắt có chủ đích bằng SIGINT nhóm tiến trình lúc 08:57:55, khi 10 family đang chạy. Kết quả: 22 shard durable và 23 shard local có trước giữ nguyên `attempt`, mtime và `content_sha256`. 10 family chuyển `INTERRUPTED`, scratch được giữ, rồi COMPLETED bằng attempt mới. Family #904 (COMPLETED local, chưa merge) trả `reused: true` cùng `attempt_id`. Không family nào có hai shard COMPLETED. 10 checkpoint merge → verify đạt, 0 family thiếu. `resume_test/resume_check.json` |
| **T10** snapshot và split | **PASS** | 0 rò rỉ `family_id`/`case_id`/`geometry_sha256` qua split trong index cửa sổ. 0 khóa cửa sổ trùng. Index plan từ chối rò rỉ case/geometry khi nạp. Cổng D11: dry-run `select_trace_profile` cho 12.000 family nhất quán (`evaluation_split` 4.000 bản ghi, `train_audit_sample` 994, `train_compact` 19.006) |
| **T11** không có hồi quy nghiêm trọng | **PASS sau cập nhật test D11** | Xem dưới bảng |
| Cổng pilot D11 (100%) | **PASS** | `pilot_storage_gate`: 750/750 trace `verify_integrity`, 137/137 family 4a đạt provenance, 12.000 family plan nhất quán, 0 cảnh báo |
| ruff | PASS | `.venv/bin/ruff check --no-cache .` → All checks passed |

**Chi tiết T11:**
- **Lượt toàn bộ**, sau khi chốt K nhưng trước khi sửa test: `tools/pytest_shards.sh`, 6 shard, native 04U. Kết quả 892 test: 884 passed, **3 failed**, 4 skipped, 1 xfailed; 4 test JuPedSim stock passed. Ba test fail là `test_d11_trace_storage.py::{test_d05, test_d14, test_d18}`; cả ba khẳng định `K is None` trong YAML của repo, tức trạng thái trước pilot.
- **Cách sửa:** cập nhật đúng ba test theo trạng thái đã chốt, giữ nguyên ý kiểm định. Hồ sơ compact vẫn phải từ chối nạp khi K null (kiểm trên bản YAML tạm). `--freeze-k` vẫn ghi đúng một lần trên bản chưa chốt. Repo phải có K = 48 cùng evidence.
- **Chạy lại sau khi sửa:** `test_d11_trace_storage.py` 20/20 passed, `tests/simulation/test_d11_trace_native.py` 3/3 passed. Chạy lại toàn bộ shard 2 (16 tệp, gồm tệp D11): **158 passed, 1 skipped, 1 xfailed, 0 failed** (`runs/task_09_13/pytest_rerun/shard_2.log`). Tổng sau cập nhật: 887 passed, 0 failed trên 892 test native, cộng 4/4 test stock.
- **Skip và xfail:** 4 skip là test chỉ dành cho JuPedSim stock, đã chạy trên stock venv và đạt. xfail là `test_n01b_upper_body_twist…`, theo thiết kế D13-B.

## 7. Số đo

### 7.1 Kết quả nhiệm vụ và QA phát hành

| | Giá trị |
| --- | --- |
| `end_reason` | `goal_reached` 68 · `time_budget` 29 · `robot_contact` 3 |
| Theo card (SUCCESS/TIMEOUT/COLLISION) | BC 7/1/2 · FA 9/3/0 · **FP 0/13/0** · IN 9/0/1 · MG 10/4/0 · ND 7/4/0 · OS 16/1/0 · OT 10/3/0 |
| Theo tầng độ khó | easy 51/17/1 · medium 9/9/2 · hard 8/3/0 |
| Theo phần | train 38/21/1 · val_id 7/3/0 · test_id 6/4/0 · OOD-SFM 8/1/1 · OOD-IN 9/0/1 |
| D18-QA | KEEP 96 · `EXCLUDE_INFRA` 4 (đều `human_motion_guard_blocked`) · cờ `guard_blocked_minor` 17 |
| Lỗi hạ tầng (crash, NaN, provenance, quarantine P5) | **0/100 attempt** |
| Teleport | Ngưỡng `teleport_max_step_m` còn `null` (D18 mở (b)), nên `not_evaluated_threshold_pending`. Bước lớn nhất mỗi tick: người 0,0599 m (p99 0,0591), robot 0,0298 m |
| Tỷ lệ loại `r` (D18 mở (c)) | **r = 4/100 = 4%**, đều là lỗi simulator tất định (thu lại cùng seed sẽ lặp lại). Lỗi hạ tầng ngẫu nhiên: 0%. Áp công thức `pool = ⌈quota / (1 − r)⌉` là quyết định của researcher; pilot không hiệu chỉnh quota |

**Guard D13-PROD (theo từng người, substep 2 ms).** Số đo lấy bằng replay tất định chỉ đọc, vì archive thu không lưu `human_motion_blocked_substeps_by_actor`. 100/100 replay khớp từng bit quỹ đạo robot và người với `ground_truth.jsonl`, cùng `end_reason` và số tick.

| Family | Case | Backend/H | Guard max | Kết quả P5 |
| ---: | --- | --- | ---: | --- |
| 707 | `bc_blind_corner_w150_v4_t024` (test_id) | CSM/H3 | 562 | SUCCESS |
| 813 | `os_split_10x12_t001` (test_id) | AVM/H3 | 8.366 | SUCCESS |
| 1779 | `in_crossing_w190` (OOD-IN) | CSM/H2 | 470 | SUCCESS |
| 8939 | `bc_blind_corner_w120_v2_t003` (train) | CSM/H2 | 11.932 | TIMEOUT |

Luật > 20% family bị loại vì guard trong một tầng:
- **Mức card:** BC 2/10 = 20% (bằng, không vượt). Các card khác ≤ 1/17.
- **Mức backend:** CSM 3/39, AVM 1/28, ORCA 0, SFM 0, NC 0.
- **Mức card × bề rộng:** vượt ở BC 1,2 m (1/2), BC 1,5 m (1/4), IN 1,9 m (1/2).
- **Mức card × lớp:** vượt ở 4 ô, mỗi ô 1/1.

Các tầng mịn chỉ có 1–4 family nên không đủ cỡ mẫu để kết luận. Báo cáo liệt kê, không mở task root-cause tự động và không nâng ngưỡng (mục 9, Q3). Đáng chú ý: CSM chiếm 3/4 ca loại và 12/17 cờ minor.

**Cửa sổ 09.12.**
- 14,3% cửa sổ tự nhiên cụt ở terminal (val_id 294, test_id 295, test_ood 579, train 1.772). Chúng được giữ kèm mask theo D18, nên **0 cửa sổ bị mất**.
- 21/1.116 tương lai nhánh bị cụt.
- Không family nào có 0 cửa sổ.

### 7.2 Throughput và dung lượng trên máy này

Thời gian thực toàn pilot là 07:57:16 → 12:58:58, gồm 73 s ngắt có chủ đích, tức ≈ 5 giờ cho 100 family. Trạng thái ổn định đạt ~25–29 family/giờ với 10 slot.

Định nghĩa các cột:
- **CPU:** `user + sys` của cả cây tiến trình CLI (GNU `time`), gồm ~10 s CPU coordinator.
- **Wall:** thời gian thực của lời gọi CLI khi 10 family (lúc đầu là 12) chạy cùng lúc.
- **RSS:** tiến trình lớn nhất trong cây, tức worker.
- **Dung lượng:** RGB = thành viên `rgb*` trong npz RGB–Depth. Depth = `depth*` + `valid_mask` + phần chứa npz. Trace = `trace/`. GT = `ground_truth*`. Khác = LiDAR/IMU/odometry/encoder + nhánh + metadata.

| Card | n | CPU TB (s) | Wall TB (s) | Wall max (s) | Tick TB | RGB | Depth | Trace full | GT | Khác | Tổng (MiB) | Trace compact K=48 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| BC | 10 | 715 | 736 | 1.234 | 284 | 4,5 | 25,2 | 24,2 | 26,9 | 5,4 | 86,2 | 7,4 |
| FA | 12 | 1.291 | 1.326 | 4.032 | 417 | 14,2 | 42,0 | 35,8 | 47,9 | 8,3 | 148,1 | 10,7 |
| FP | 13 | 1.927 | 1.977 | 3.789 | 884 | 9,9 | 55,8 | 73,6 | 68,4 | 15,7 | 223,5 | 22,0 |
| IN | 10 | 730 | 749 | 1.056 | 236 | 3,7 | 26,2 | 20,6 | 28,0 | 4,7 | 83,2 | 6,3 |
| MG | 14 | 1.861 | 1.907 | 4.123 | 490 | 24,2 | 54,2 | 42,0 | 61,7 | 9,8 | 191,9 | 12,6 |
| ND | 11 | 955 | 981 | 1.871 | 428 | 12,3 | 29,6 | 36,0 | 35,0 | 8,1 | 120,9 | 10,7 |
| OS | 17 | 1.998 | 2.045 | 4.983 | 400 | 14,4 | 33,2 | 34,6 | 42,6 | 8,2 | 133,1 | 10,5 |
| OT | 13 | 1.089 | 1.120 | 2.618 | 391 | 17,0 | 45,5 | 33,7 | 50,2 | 7,3 | 153,7 | 10,0 |
| **Tất cả** | 100 | **1.397** | **1.433** | 4.983 | 433 | 13,2 | 38,3 | 38,5 | 46,4 | 8,6 | **146,5** | 11,5 |

- **RSS đỉnh worker:** 1.105 MiB, trung bình 1.062 MiB. Mỗi coordinator chờ thêm ~375 MiB.
- **CPU mỗi tick 50 ms:** 3,09 s, kể cả nhánh (smoke INTEGRATE với 4 worker là 1,56 s). Khi chạy 10 tiến trình trên CPU lai 4P + 8E, mỗi đơn vị việc tốn CPU gần gấp đôi.
- **Tổng dung lượng pilot:** 14,31 GiB.
- **GT chiếm 46,4 MiB/family, phần lớn là `ground_truth/depth_*.npz`** (4,17 GiB = 29,1% tổng). Trong 2.758 khung lấy mẫu, 1.554 khung (56%) trùng từng bit với depth quan sát. Các khung còn lại chỉ khác ở pixel ngoài tầm D435i: GT giữ giá trị, quan sát đánh dấu invalid.
- **Trace compact** (K = 48, M = 16, B = 128) **≈ 30% trace full.** Ước lượng theo từng thành phần npz: thành phần trục ứng viên × (K + M) / B, bỏ `sampled_trajectories`, giữ khối `anchor_*`. Kiểm chéo phương pháp: với K = 16, M = 0 cho 12,1%, khớp số D11 đã đo thực là 12,4%.

### 7.3 Ước lượng production trên Local

Mô hình tính:
- Trung bình theo card lấy từ pilot.
- Hỗn hợp card lấy từ tiền tố train lồng nhau (`--train-size N`) cộng 2.000 family eval cố định.
- Trace full cho val/test/test_ood và mẫu kiểm toán 5% train (theo dry-run chính sách); compact K = 48 cho phần train còn lại.
- Thời gian máy = tổng wall / 10 slot. Con số này **chưa tính thời gian checkpoint** (F3) và chưa trừ thời gian chạy thừa do F1.

| Mốc | Family | Kiểm toán full | CPU (giờ) | **Ngày máy (10 slot)** | RGB | Depth | GT | Trace | Khác | **Tổng (GiB)** | Nếu mọi trace full |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 2k + eval | 4.000 | 90 | 1.466 | **6,3** | 49 | 152 | 176 | 95 | 33 | **505** | 557 |
| 5k + eval | 7.000 | 234 | 2.638 | **11,3** | 89 | 272 | 315 | 134 | 59 | **869** | 1.000 |
| 10k + eval | 12.000 | 497 | 4.590 | **19,6** | 157 | 471 | 547 | 199 | 103 | **1.477** | 1.737 |

**Cả ba mốc đều vượt ổ hiện tại**: còn 106 GB sau pilot, khoảng 136 GB nếu xóa dữ liệu pilot. Riêng 2.000 family eval đã cần ~285 GiB. Các phương án lưu trữ khả thi (tôi không tự chọn):

1. **Ổ ngoài làm store durable.** SSD/HDD USB 3 hoặc Thunderbolt ≥ 2 TB cho mốc 10k (cộng dư phòng). Ổ NVMe trong máy chỉ làm scratch. Notebook đã có ô dọn scratch sau khi verify.
2. **Đẩy cuốn chiếu ra store từ xa** (NAS, hoặc Google Drive qua mount) bằng đúng vòng `merge` → `verify` hiện có. Local chỉ giữ các lô đang chạy, cỡ vài GiB. Băng thông cần ~146 MiB × 25 family/giờ ≈ 1 MB/s. Nơi nhận vẫn phải chứa đủ 505/869/1.477 GiB.
3. **Thu theo mốc rồi chuyển đi**, ví dụ 2k + eval trước. Mỗi mốc vẫn vượt ổ, nên vẫn cần phương án 1 hoặc 2.
4. **Giảm dung lượng ở mức định dạng.** Ví dụ không lưu lặp depth GT trùng quan sát (~29% byte, 56% khung trùng), hoặc dùng compact cho eval. Mọi lựa chọn này đổi archive hoặc chính sách D11, nên cần quyết định researcher, phiên bản mới và bản đóng băng mới, trái với luật "không đổi giữa các mốc". Không làm trong 09.13.
5. **Nén trong suốt ở tầng filesystem** gần như vô ích: npz đã nén, còn JSONL chỉ ~2 MiB/family, zstd nén còn 13%, nên tiết kiệm dưới 2%.

## 8. Phát hiện

**F1 · Ngưỡng đích của engine lệch D03 (quan trọng nhất).**
- **Hiện trạng:** cả 24.000 bản ghi plan ghim `experiments.goal_tolerance_m = 0,1` (engine kết thúc `goal_reached` khi d < 0,1 m). D03 chốt ε_g = √(L² + W²) = 0,33154018 m cho P5. `configs/experiments/p5_dataset.yaml` có sẵn 0,3315 nhưng runtime thu không dùng tệp này. MPPI đặt đích nội bộ 0,06 m.
- **Định lượng trên pilot:** 14/29 TIMEOUT (14% số episode) đã vào vùng d ≤ ε_g ở giây 12–17, rồi đứng yên hoặc bò quanh d = 0,11–0,21 m cho tới hết ngân sách (31–45 s). Các episode này bị gán TIMEOUT. Mọi episode `goal_reached` có d ≤ 0,09998 m.
- **Chi phí:** phần chạy sau khi vào ε_g chiếm 16,6% tổng thời gian mô phỏng tự nhiên của pilot, và sinh nhiều cửa sổ "đứng yên sát đích".
- **Xử lý:** đây là tham số thuộc plan và release đã đóng băng, nên không sửa (mục 9, Q1).

**F2 · Dung lượng production vượt ổ.** Xem mục 7.3.

**F3 · Checkpoint verify toàn store có chi phí O(N²).**
- Mỗi checkpoint chạy `merge` (verify lại mọi shard nguồn) rồi `verify` toàn store durable (băm lại mọi tệp).
- Ở 22 → 100 family, mỗi checkpoint mất 127–362 s.
- Ngoại suy tới 12.000 family (~1,5 TiB), mỗi checkpoint phải băm vài TiB và mất nhiều giờ. Vòng lặp của notebook vì thế không dùng nguyên được cho production Local.
- Cần một chế độ `verify` theo phạm vi lô (`--range`) hoặc dọn store local sau mỗi lô. Đây là thay đổi CLI, cần quyết định; chưa làm.

**F4 · Nhãn `feasibility_class: UNKNOWN` cũ.**
- 36 case trong catalog v5 (399 family, 3,3% plan, rải ở mọi split) mang `feasibility.classification = UNKNOWN` của bước P1, trước bước sửa E2.
- `solvability.status` của các case này là `WITNESS`, nên không vi phạm invariant E2.
- Tuy vậy, `scene_feasibility_status` của P5 nhận nhãn `UNKNOWN` này (6 family trong pilot). Nhãn cần được đồng bộ ở phiên bản sau (Q5).

**F5 · Card FP 13/13 TIMEOUT.**
- Robot vẫn di chuyển (vận tốc trung bình 0,24–0,30 m/s, stall ≤ 0,6 s) nhưng đã đi 1,3–1,9 lần `shortest_feasible_path_m`. Lúc hết ngân sách 2 × sfp / 0,35 m/s, robot còn cách đích 0,8–2,6 m.
- Visual replay #91: sau khi vào phòng, MPPI bò ~0,05 m/s và dao động `vy`/`wz` liên tục trong 40 s, cả khi người đã đi qua.
- Đây là thất bại hợp lệ của baseline nên được giữ (D18). Tuy nhiên card FP sẽ có 0% success trong dataset nếu tỷ lệ này giữ nguyên ở production (Q4).

**F6 · Runtime-proof Local BLOCKED** vì pin `shapely` trong preflight cũ (mục 2). Đề xuất sửa: đồng bộ pin của `preflight_dataset_runtime.py` (và `NARROW_NAV_SHAPELY_VERSION=2.1.2` trong `production_collection.ipynb`/bootstrap Colab) với `pyproject.toml`. Nếu không, Local và Colab sẽ chạy hai bản shapely khác nhau. Việc sửa cần researcher duyệt vì đổi hồ sơ D19.

## 9. Quyết định cần researcher xác nhận

Chi tiết theo giao thức báo cáo ở [sổ quyết định, mục 3g](../../research/RESEARCHER_DECISION_REGISTER.md#3g-pilot-0913--2026-12-09).

| # | Câu hỏi | Phương án | Chặn |
| --- | --- | --- | --- |
| Q1 | Ngưỡng đích engine 0,1 m hay ε_g 0,3315 m (F1)? | (a) Giữ 0,1 m, chấp nhận 14% TIMEOUT sát đích và ~17% thời gian chạy thừa. (b) Đặt `experiments.goal_tolerance_m` = ε_g. Phương án này đổi plan, cần plan `p1-v8` và bản đóng băng mới, phải làm trước khi thu production. (c) Giữ engine, gán lại nhãn P5 offline theo d ≤ ε_g. Phương án này không bỏ được thời gian chạy thừa | Production |
| Q2 | Lưu trữ cho 2k/5k/10k trên Local (F2), cùng cách verify theo lô (F3) | Mục 7.3 phương án 1–5. Thêm chế độ verify theo phạm vi lô, hoặc dọn store local mỗi lô | Production Local |
| Q3 | Guard: CSM chiếm 3/4 ca loại; các tầng mịn > 20% chỉ có n = 1–4 | Mở task root-cause CSM hoặc BC hẹp, hoặc chờ số liệu production đầu tiên rồi tính lại theo tầng | Không chặn |
| Q4 | Card FP 0/13 success (F5) | Giữ như kết quả hợp lệ của baseline (D18), hoặc xem lại ngân sách thời gian/tham chiếu của FP ở phiên bản sau | Không chặn v1 |
| Q5 | Nhãn `feasibility_class: UNKNOWN` cũ của 36 case (F4) | Đồng bộ nhãn từ `solvability` ở phiên bản catalog sau, hoặc ghi chú trong dataset card | Không chặn |
| Q6 | Pin `shapely` của preflight D19 (F6) | Sửa preflight và bootstrap Colab theo `pyproject.toml` (2.2.0), hoặc hạ repo về 2.1.2. Phương án hạ phiên bản sẽ đổi stack đã qualify | D19-EXEC, runtime-proof |
| Q7 | Cập nhật ba test D11 theo K đã chốt (T11) | Chấp nhận, hoặc yêu cầu cách khác | Không chặn |
| — | D18 mở (a) FDE/max, (b) ngưỡng teleport, (c) `r` | (c) đã đo: r = 4% (mục 7.1). (a) và (b) vẫn mở | Không chặn |

## 10. Phạm vi công bố (release_scope_v4)

Theo [release_scope_v4.yaml](../../../configs/dataset/release_scope_v4.yaml), chép nguyên văn, không sửa câu chữ.

- **Kích thước collider thực, song song số danh định DOCX:**
  - Robot: collider lúc reset `0,240 × 0,227 m`, polygon vật lý `0,24164 × 0,22700 m`, guard `0,18 m` (DOCX `b_r = 0,35 m`).
  - Người: trụ `r = 0,25 m`; articulated (hồ sơ `d13_articulated` v4) nửa bề rộng walk tối đa `0,35539 m` (DOCX `b_h = 0,60 m`, `r_h = 0,30 m`).
  - `planning_margin` mỗi tác nhân `0,05 m` (tạm).
- **D01_actor_dimensions:** `null`, trạng thái `PENDING_RESEARCHER_TEXT`. **Câu D01 vẫn chờ văn bản của researcher.** Tôi không tự viết.
- **P4_11_late_hesitant:** "The late_hesitant variant (500 ms delayed onset and 1000 ms hesitation, H1/H2, four human backends) is verified only inside the simulator. It has not been compared with real human data, so the release makes no claim that it reproduces real human hesitation."
- **P4_12_path_irregularity_and_comfort:** "Path Irregularity (PI) and surveyed human comfort ratings are not part of release v1: PI has no approved definition or independent evidence in the benchmark, and no human survey was run. Social and comfort claims of release v1 rest only on the P5 metrics it reports."


## 11. Đường dẫn artifact

Toàn bộ nằm dưới `runs/task_09_13/` (gitignore), trừ evidence K.

| Đường dẫn | Nội dung |
| --- | --- |
| `selection.json` | Quy tắc chọn, chỉ số phủ, 100 thành viên (`family_id`, split, ô, lô) |
| `pilot/store/` | Store durable: 100 shard, 100 reservation, `platform_locks.json`, `runtime_locks.json` |
| `pilot/local_store/` | Store local: bản sao merge nguồn, cùng 10 scratch của attempt bị ngắt (966 MiB) |
| `pilot/driver.jsonl`, `driver_run{1,2}.out`, `memory.jsonl`, `logs/<index>.<ts>.{log,time}` | Nhật ký driver, RAM/swap mỗi 15 s, log CLI và GNU `time` mỗi attempt |
| `pilot/dry_run.json` | Dry-run 100 family |
| `resume_test/` | Trạng thái trước/sau ngắt, đối chiếu sau khi chạy lại |
| `qa/families.jsonl`, `qa/summary.json`, `qa/deep_analysis.txt` | QA từng family và tổng hợp |
| `qa/guard.jsonl` | Replay guard theo từng người, đối chiếu bit quỹ đạo |
| `qa/verify_deep.json`, `qa/trace_index.jsonl`, `qa/store_snapshot.json`, `qa/windows.sqlite3`, `qa/windows_*.json`, `qa/windows_qa.txt` | Kết quả CLI chính thức |
| `qa/estimate.json`, `qa/k_bootstrap.txt`, `qa/gt_depth_duplication.txt`, `qa/t04_feasibility.txt` | Số đo T08, độ ổn định K, lặp depth, T04 |
| `visual/*.png` | 17 visual replay |
| `pytest/`, `pytest_rerun/` | JUnit/log của T11 |
| `preflight/` | Preflight Local BLOCKED (manifest + tarball) |
| `tools/` | Script dùng trong task (chọn, driver, replay guard, QA, ước lượng, visual, pytest) |
| [docs/reports/dataset/evidence/d11_freeze_k_task_09_13.json](evidence/d11_freeze_k_task_09_13.json) | Evidence chốt K (trong Git) |

## 12. Chốt K (D11-STORAGE addendum)

| | Giá trị |
| --- | --- |
| Dữ liệu | 473 trace của 60 family train pilot, 28.536 tick. 277 trace không thuộc train bị loại khỏi phép đo |
| Luật | `K` nhỏ nhất sao cho top-K giữ ≥ 99% trọng số ở ≥ 95% số tick → **K_rule = 43**: 95,9% tick đạt; K mỗi tick p50 21, p90 40, p95 43, p99 47, max 57 |
| Công thức | K = min(ceil8(43), B − M) = min(48, 128 − 16) = **48**. `sampling_policy_version` → `top_k_lowest_cost_plus_uniform_random_v2` |
| Độ ổn định | Bootstrap theo family 200 lần (seed 20261209): K_rule ∈ [41; 44] (2,5–97,5%), **ceil8 = 48 ở 200/200 lần**. Hai nửa dữ liệu đều cho K_rule = 43 |
| Theo nhóm (chỉ báo cáo) | Backend: AVM 43, CSM 43, ORCA 43, NC 38. Card: BC 43, FA 44, FP 31, MG 44, ND 43, OS 44, OT 42. Chưa có SFM/IN, vì K chỉ áp cho train |
| Kết luận | 60 family train đủ để chốt K, không cần đoán thêm |

## 13. Giới hạn

- Colab chưa chạy: D19-EXEC `NOT_EXECUTED_ON_COLAB`. Không có parity Local–Colab, đúng quyết định researcher.
- Runtime-proof Local BLOCKED (F6). Bù lại bằng trùng `runtime_sha256` với stack đã qualify.
- Đo với 10 slot (12 slot trong ~1 giờ đầu) trên máy có ứng dụng desktop đang chạy. CPU mỗi tick cao hơn smoke 4 worker.
- Số guard theo người lấy từ replay ngoài collector, vì collector không lưu số này. Replay được kiểm bằng đối chiếu bit quỹ đạo 100/100.
- Ước lượng production dùng trung bình theo card trên 10–17 family mỗi card. Dung lượng compact là ước lượng theo thành phần, đã kiểm chéo với D11.
- Các tầng mịn (card × bề rộng × lớp) có n = 1–4, chưa đủ để kết luận tỷ lệ loại theo tầng.
- **36 case `feasibility_class: UNKNOWN` (Q5, researcher 2026-12-09: giới hạn của v1, không đổi catalog).**
  - 36 case của catalog `p1/v5` (399 family của plan, 3,3%, ở mọi split) mang nhãn `feasibility.classification = UNKNOWN` từ bước P1, trước khi E2 sửa spawn.
  - `solvability.status` của chúng là `WITNESS`, tức đã có witness E2.
  - `scene_feasibility_status` của P5 chép nhãn `UNKNOWN` này. Nhãn đó không nói lên việc thiếu lời giải.
- Sau khi researcher quyết định ngày 2026-12-09, dữ liệu pilot (store, store local, trace, index) đã được xóa. Giữ lại báo cáo này, evidence K (`docs/reports/dataset/evidence/`), hình visual replay (`runs/task_09_13/visual/`) và các tệp tóm tắt QA nhỏ.
