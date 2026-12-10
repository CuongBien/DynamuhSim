# Sổ Quyết định Nghiên cứu Còn Mở (Researcher Decision Register)

Tài liệu này tổng hợp **duy nhất các hạng mục chưa giải quyết** (đồng bộ theo trạng thái mã nguồn và tài liệu ngày `2026-12-04`, cập nhật sau khi chốt `D09` và tỷ lệ `NC`) để researcher lên lịch chốt dứt điểm phục vụ thu dữ liệu, đóng gói cửa sổ, chạy pilot/production và kiểm định Colab/Sim-to-Real.

> [!IMPORTANT]
> **Trạng thái cổng vào thu dữ liệu (`2026-12-04`):**
> - **`TASK 09.11` (thu 1 episode Local) KHÔNG còn quyết định chặn.** Toàn bộ hợp đồng **không mô phỏng nhiễu trong lúc thu data simulation** (cảm biến clean 100%), RGB–Depth VGA `640×480` (`narrow_nav_rgbd_npz_v2`), archive raw đa cảm biến ([ADR-0008](../decisions/ADR-0008-native-rgbd-archive.md)), LiDAR C1M1 + vùng mù 4 trụ, đồng nhất Prediction Horizon `3,0 s` (`H = 30`, `dt = 0,10 s`), đo kiểm `D17-MEASURE` chặng dài (`IN/BC/OT/MG`), M2 BEV `120×120` 4 lớp, target M1 `Dh = 4` tích lũy từ anchor (`D09`), luật dừng P5 (`D03`, `D14`, `D15a` bỏ deadlock, `D15b` PSC/DH_min + Kirby–Vega) và backend `scripted_noncoop` đều đã chốt và đồng bộ.
> - Các lựa chọn biểu diễn đầu vào/đầu ra (`D04-RAW` `256×256`, `D04-CLEAN`/`D05` nhiễu augmentation, `D07` `D=6/16`, `D06/D08` kênh tùy chọn, `D16` optional heads) đã được tách chính thức sang **ablation phía training** theo [ADR-0008](../decisions/ADR-0008-native-rgbd-archive.md) nên không chặn việc thu archive gốc.
> - Nguồn đặc tả gốc đóng băng: [PBL6_DATASET_SPECIFICATION.docx](PBL6_DATASET_SPECIFICATION.docx) · Liên kết nhanh: [Lộ trình](../ROADMAP.md) · [Schema episode](../schemas/EPISODE_SCHEMA.md) · [Ma trận P1–P5](../schemas/EPISODE_IMPLEMENTATION_MATRIX.md) · [ADR-0008](../decisions/ADR-0008-native-rgbd-archive.md).

---

## Bảng tổng hợp lịch giải quyết (chỉ gồm các mục chưa chốt)

Mẫu điền quyết định vào cột cuối: `<giá trị / phương án chọn> · <phạm vi> · <ngày duyệt>`.

| Đợt · Mốc chặn | ID | Hạng mục chưa giải quyết | Hiện trạng / Provisional | Phương án lựa chọn | Researcher chốt · ngày |
| --- | --- | --- | --- | --- | --- |
| **Đợt 2** · Khóa `09.12` (Windowing) | `D12a` | Mục tiêu conditioning chính, dung sai L2 và quy ước giữ lệnh (`P3.in.05`) | Tạm lưu cả 2 target (`requested_intervention` & `applied_sequence`), `applied_match_tolerance_l2 = 0,05`, `hold_100ms_two_50ms_subticks` | (A) Chính là `requested_intervention_conditioning` (học hệ quả có safety shield); (B) Chính là `applied_sequence_conditioning` trên bước khớp mask; chốt ngưỡng L2 và xác nhận hold 100 ms | Loss chính = `requested_intervention_conditioning`; `applied_sequence_conditioning` chỉ là chỉ số đánh giá phụ trên tập con khớp; `applied_match_tolerance_l2 = 0,05` kèm lưu L2 thô từng bước; `hold_100ms_two_50ms_subticks` **chốt** sau kiểm chứng native D12A-02…06 PASS ([D12A-06](../reports/dataset/tasks/D12A-06.md)) · `09.12` · `2026-12-05` |
| **Đợt 2** · Khóa `09.12` (Splits) | `D18-SPLIT` | Quy mô `2k/5k/10k`, quota `val/test` cố định & điều kiện OOD held-out | Mốc tạm `2k/5k/10k` chưa chốt là `train-only` hay `total`; thiếu danh sách điều kiện OOD cố định | Chốt rõ: (1) `train-only` vs `total` (tránh `2k total - 2k eval = 0 train`); (2) quota cố định `val_id / test_id / test_ood`; (3) danh sách held-out OOD (Card/width/backend/H); (4) chính sách cửa sổ cụt terminal | `2k/5k/10k` là `train-only`, lồng nhau `2k ⊂ 5k ⊂ 10k`; eval cố định `val_id 500 / test_id 500 / test_ood 1000`; tổng thu cho mốc `10k` = `12.000` episode; `test_ood` tách 2 trục độc lập, mỗi trục `500`: (i) backend người giữ riêng = `SFM` (đã xác minh `2026-12-06`: `147/147` episode sạch hạ tầng trên `6` card × `6` bề rộng × `H1–H3`), chạy trên các card có trong train, (ii) scenario card giữ riêng = `IN_Crossing_Paths` (`2026-12-06`), chạy với backend ID + `NC`; `NC` và `H1–H3` có mặt ở mọi split; đơn vị split là family (= 1 episode tự nhiên); `val_id`/`test_id` phân tầng Card × Width × Backend × H/NC đúng tỷ lệ train; train xếp xen kẽ giữa các tầng, trong tầng theo hash `family_id`; cửa sổ cụt terminal giữ toàn bộ kèm mask, yêu cầu đủ `2 s` lịch sử, không ngưỡng số bước tối thiểu · `09.12` · `2026-12-05`, bổ sung `2026-12-06` ([D18_SPLIT_QA_REPORT](../reports/dataset/D18_SPLIT_QA_REPORT.md)) |
| **Đợt 3** · Pilot `09.13` → Prod `09.14` | `D13-PROD` | Collider mặc định production & clip animation Quaternius *(hướng xoay vai đã chốt)* | Hỗ trợ song song `articulated` (`40/48` tổ hợp, physics `~3,3×`) và `fixed_cylinder` (`32/48`); chưa có clip sidestep/rotate riêng | (1) Chốt chế độ mặc định production (`articulated` hay hỗn hợp); (2) Chốt có tạo/nhập clip Quaternius sidestep/rotate hay giữ 3 clip hiện có | Collider `articulated` cho toàn bộ dataset (không trộn `fixed_cylinder`); bổ sung clip sidestep/rotate · `09.13–09.14` · `2026-12-05`; **`2026-12-06`**: lượt đầu `NOT_READY_TO_ENABLE`; **addendum cùng ngày**: hồ sơ v3 duyệt production (articulated, `twist: none`, `step_slide_rotate` loại trừ `32/48`, luật làn `r + biên + 0,001`, guard theo người `25/250`), D13-A `READY_WITH_LIMITATIONS` (nghiệm thu JuPedSim không đạt), D13-B loại khỏi dataset v1 ([D13_ARTICULATED_READINESS_REPORT](../reports/dataset/D13_ARTICULATED_READINESS_REPORT.md)); **`2026-12-08` INTEGRATE**: plan `p1-v7` ghim articulated cho 24.000/24.000 bản ghi (0 `fixed_cylinder`), D13-B chốt cuối 32/48 (không có UAL), dataset v1 đóng băng ([3f](#3f-integrate--đóng-băng-dataset-v1--2026-12-08)) |
| **Đợt 3** · Hậu-Pilot `09.13 → 09.14` | `D11-STORAGE` | Hồ sơ lưu trữ MPPI trace P2.3 cho tập production | Pilot giữ mặc định `pilot_full_p23` (21/21 trường, `~23,2 GiB`/1.000 ep); có sẵn bản nháp `compact` (`~2,87 GiB`/1.000 ep, `-87,6%`) | (A) Giữ full 21/21 cho cả production; (B) Full cho pilot + eval/audit, `compact` (chốt top-`K`) cho training shards | `compact` cho shard train; full cho `val`, `test` và mẫu kiểm toán `5%` của train · `09.13–09.14` · `2026-12-05`; **bổ sung `2026-12-06`**: writer chọn hồ sơ cho từng episode lúc ghi theo split trong plan (`val_id`/`test_id`/`test_ood` → `pilot_full_p23`; train → `compact_train_topk_random`, trừ mẫu kiểm toán `int(sha256(branch_family_id)) mod 20 == 0` → full); tick anchor luôn lưu đủ trace; compact = top-`K` theo cost + `M` mẫu ngẫu nhiên kèm chỉ số gốc; `K` đo ở pilot theo luật ≥ `99%` tổng trọng số ở ≥ `95%` số tick (không dùng `16` tạm); `M` chờ researcher ([D11_TRACE_STORAGE_REPORT](../reports/dataset/D11_TRACE_STORAGE_REPORT.md)); **addendum `2026-12-06`**: pilot ghi full mọi split, `M = 16`, `K = min(ceil8(K_rule), B − M)` tự chốt sau pilot trên trace train rồi đóng băng, cost `float64` (trace schema `2`), hai hồ sơ được duyệt production, cổng pilot/shard |
| **Đợt 3** · Pilot `09.13` → Prod `09.14` | `D18-QA` | Tỷ lệ kịch bản/backend (gồm `scripted_noncoop`) & ngưỡng QA release | `p1_provisional.yaml` đang dùng phân bổ thử nghiệm; tỷ lệ `scripted_noncoop` đã chốt `20%` (`2026-12-04`), còn thiếu ngưỡng lọc QA | Chốt phân bổ Card × Width × Backend (ORCA/SFM/AVM/CSM) × H1–H3 và ngưỡng đạt/loại QA cho release v1 | Phân bổ cân bằng giai thừa theo scenario card × width; ~~4 backend hợp tác (`ORCA/SFM/AVM/CSM`) chia đều `80%`~~ → **sửa `2026-12-06`** (khớp `D18-SPLIT`, `SFM` chỉ ở `test_ood`): 3 backend hợp tác `ORCA/AVM/CSM` chia đều `80%` (mỗi backend `≈ 26,7%`), `scripted_noncoop` `20%`; `H1/H2/H3` mỗi mức `1/3` trong phần hợp tác; luật QA cứng 3 loại: **loại** lỗi simulator/hạ tầng (`INVALID_INFRA`, xuyên vật thể, teleport, NaN, provenance lệch); **giữ** va chạm, timeout và mọi thất bại nhiệm vụ; **chỉ gắn cờ** khi FDE người giữa nhánh tiến và nhánh dừng `> 0,25 m` (`NC` có cờ riêng, không ghi là "không tương tác"); bù episode bị loại: chỉ thu lại ca lỗi hạ tầng, thu dư theo tỷ lệ loại đo ở pilot · `09.13–09.14` · `2026-12-05`, sửa `2026-12-06` |
| **Đợt 3** · Phạm vi công bố (`09.13`) | `D01` & `P4.11/12` | Sai khác collider thực vs DOCX (`P1.08b CONFLICT`), kiểm chứng `late_hesitant`, `PI` & comfort | Runtime dùng `robot 0,242×0,227 m`, `human r=0,25 m`, `planning_margin=0,05 m` (DOCX ghi `b_r=0,35 m`, `b_h=0,60 m`); `P4.11` `UNVERIFIED`, `P4.12` `MISSING` | (1) Xác nhận dùng kích thước collider kiểm chứng khi công bố; (2) Xác nhận `P4.11` (đối chiếu người thật) và `P4.12` (`PI` + khảo sát) thuộc v1 hay loại trừ có tuyên bố | Báo cáo theo collider thực tế, ghi rõ khác biệt với DOCX; `P4.11` và `P4.12` loại khỏi v1 kèm tuyên bố giới hạn · v1 (`09.13`) · `2026-12-05` |
| **Đợt 4** · Trước chạy Colab (`09.11C`) | `D19-EXEC` | Thực thi preflight native + Google Drive trên Colab Pro | Local `PASS_LOCAL` (`09.00E`); Colab **`NOT_EXECUTED_ON_COLAB`** | Chạy lệnh preflight ở mục [D19](#d19--localcolab-runtime-compatibility) trên Colab Pro CPU + GPU và nộp bộ `.tar.gz` + `.sha256` | — |
| **Đợt 5** · Sim-to-Real (`09.15`) & DOCX | `09.15-REAL` | Hiệu chuẩn rig thật, LiDAR motion skew/latency & cập nhật DOCX v2 | Camera mount `0,50 m / +5°` là giá trị danh định; LiDAR `latency = 0 ms`, snapshot tức thời; DOCX master đóng băng | Khi có robot thật: (1) nhập pose/nhiễu đo thực tế; (2) chốt có cần motion skew / `latency > 0` cho LiDAR không; (3) đồng bộ DOCX v2 nếu phát hành | — |

---

## Chi tiết các hạng mục chưa giải quyết

### 1. `D15c` — Khóa 3 chỉ số P5 còn lại (`STL`, `PLR`, `average_jerk`) · Đợt 1 (`TASK 09.10`)

- **File liên quan:** [p5_protocol_v1.yaml](../../configs/evaluation/p5_protocol_v1.yaml) · [p5_protocol.py](../../src/narrow_nav/evaluation/p5_protocol.py) · [Báo cáo 09.10](../reports/dataset/TASK_09_10_REPORT.md).
- **Chốt 2026-12-08.** STL thuộc 0 chỉ số trong bảng P5 v1 vì DOCX chỉ nêu tên. Giữ thời gian chững lại ST như số đo chẩn đoán.
- **PLR.** Tỷ số quãng đường đi được và đường ngắn nhất khả thi có ý nghĩa trên các ca thành công. Khi robot dừng trong vùng đích trước tâm, ghi tỷ số gốc và đánh dấu nếu áp cận dưới 1,0 cho PLR công bố.
- **Jerk.** average_jerk công bố theo jerk vector, đơn vị m/s³. Giữ jerk theo độ lớn tốc độ để đối chiếu 08F. Trên fixture né người, hai số đo trước đây lần lượt là 18,51 và 8,03 m/s³.

### 2. `D12a` — Action Conditioning · Đợt 2 (`TASK 09.12`)

- **File liên quan:** [action_branching_v1.yaml](../../configs/dataset/action_branching_v1.yaml) · [gt_primitives_v1.yaml](../../configs/dataset/gt_primitives_v1.yaml) · [TASK_09_12.md](../tasks/dataset/TASK_09_12.md) · [Báo cáo 09.09](../reports/dataset/TASK_09_09_REPORT.md).
- **`D09` đã chốt ngày `2026-12-04`** (target M1 `Dh = 4`, tích lũy từ anchor): xem [D09 — M1 Human Trajectory Target](#d09--m1-human-trajectory-target) trong phụ lục.
- **`D12a` (`P3.in.05` — Action Conditioning):**
  - Bằng chứng T03 & T05 TASK 09.09 trên `fa_head_on_w120`: nhánh `scripted_lateral_left` có `14/30` bước bị `lidar_proximity_shield` can thiệp và `4/30` bước cắt biên gia tốc (chỉ `12/30` bước khớp chính xác ứng viên ban đầu).
  - Bằng chứng định lượng `2026-12-05` (HEAD `b7a2337e`, `H = 30`, 120 nhánh native × 30 bước): [D12A_CONDITIONING_TOLERANCE_REPORT.md](../reports/dataset/D12A_CONDITIONING_TOLERANCE_REPORT.md). Số `14/30`–`12/30` ở trên thuộc `H = 20` (commit `b112ae45`); ở HEAD, evidence T03 đo nhánh `lateral_right` (`19` shield, `7` khớp, `advance` `21/30`). Báo cáo trình bày riêng ba thông số: tolerance (`τ = 0,05` lệch đơn vị; tiêu chí tách trục ở nửa ngân sách limiter đạt 0 lỗi phân loại), mục tiêu loss (B chỉ giữ `27,6%` bước người < `0,82 m` so với `74,3%` bước xa) và quy ước giữ lệnh (`3.600/3.600` khoảng đúng 2 subtick).
  - Cần chốt: (i) mục tiêu huấn luyện chính là `requested_intervention_conditioning` (học hệ quả thực tế dưới safety shield/limiter chuẩn trên toàn `valid_horizon_mask`) hay `applied_sequence_conditioning` (chỉ tính loss trên các bước khớp `applied_matches_candidate_mask`), (ii) dung sai `applied_match_tolerance_l2` (đang tạm `0,05`), và (iii) xác nhận quy ước `hold_100ms_two_50ms_subticks`.

### 3. `D12b-MIX`, `D13-PROD`, `D11-STORAGE` & `D18` — Pilot & Production · Đợt 2–3 (`TASK 09.12 – 09.14`)

- **`D12b-MIX` (Tỷ lệ nhánh hành động & stress-test):**
  - Phần đồng nhất horizon (`3,0 s`, `H = 30`, `dt = 0,10 s`, bỏ nối dài `20→30`) **đã chốt và triển khai**.
  - Còn mở: tỷ lệ pha trộn giữa mẫu `observational_natural_closed_loop` và mẫu `interventional_counterfactual` (cùng số nhánh trên mỗi anchor) cho pilot/production, và có/không cho phép nhánh `stress_test_safety_disabled`.
  - Anchor sớm/muộn (`2026-12-06`): **READY_WITH_LIMITATIONS**. Cài theo quyết định cùng ngày trong `action_branching_v2.yaml` (định nghĩa `robot_human_center_distance_trigger_v2`, lưới `10 Hz`); 15 TC unit PASS; native `fa_head_on_w120` cho early `2,2 s` và late `3,2 s`, prefix tái lập quỹ đạo tham chiếu, replay trùng byte. Giới hạn: bước 4 chờ 09.11/09.12 ([D12B_ANCHORS_REPORT.md](../reports/dataset/D12B_ANCHORS_REPORT.md)).
  - Bộ 4 nhánh (`2026-12-06`): **READY_WITH_LIMITATIONS**. Có đủ 4a `mppi_sampled_candidate` và 4b, `candidate_source_kind`, metadata lựa chọn và schema bản ghi v3; native chạy cả 4a lẫn 4b; T06 và T10 vẫn PASS. Còn đo D12B-17 ([D12B_BRANCH_SET_REPORT.md](../reports/dataset/D12B_BRANCH_SET_REPORT.md)).
  - Render nhánh can thiệp, task `D12B-09` / `D12B-10` (chế độ render rút gọn `shield_tracker_only`): **không triển khai — lợi ích ≈ 1%, xem [D12B_BRANCH_RENDER_BUDGET_REPORT](../reports/dataset/D12B_BRANCH_RENDER_BUDGET_REPORT.md)**. Shield/tracker sau anchor cần LiDAR, Depth và odometry; chỉ RGB không dùng. Bỏ RGB giữ nhãn bit-exact nhưng chỉ tiết kiệm khoảng `1%` thời gian. Không tạo cờ `intervention_branch_future_rendering` trong `action_branching_v2.yaml`.
  - **Chốt `2026-12-06` (ngân sách render và lưu trữ nhánh):**
    1. **Không làm chế độ bỏ RGB** (`shield_tracker_only`). Lợi ích đo được ≈ `1%` thời gian nhánh, không đáng để sửa hợp đồng RGB–Depth ghép cặp và viết ADR. Giữ render đầy đủ cho mọi nhánh. Giữ diagnostic [d12b_render_budget.py](../../scripts/diagnostics/d12b_render_budget.py) làm bằng chứng.
    2. **Mở task tối ưu `SensorPayload`** (`PERF-01`…`PERF-03`): chỉ đổi cách kiểm tra, không đổi cách lưu dữ liệu (vẫn là `tuple`). Dữ liệu không đổi nên mọi fingerprint, replay và episode cũ giữ nguyên.
    3. **Ghi vào đặc tả writer 09.11** (`W11-01`): nhánh can thiệp chỉ lưu nhãn và metadata, không lưu khung cảm biến sau anchor; nhánh tự nhiên lưu đủ luồng cảm biến của cả episode.
  - Lưu trữ nhánh (`2026-12-06`, **chốt**): nhánh tự nhiên lưu đủ cảm biến cả episode; nhánh can thiệp chỉ lưu nhãn và metadata, không lưu khung cảm biến nào sau anchor; tiền tố `2 s` dùng chung không lưu lặp, nhánh can thiệp tham chiếu episode tự nhiên qua `branch_family_id`. Đã ghi vào đặc tả writer: [W11-01](../tasks/dataset/TASK_09_11.md#lưu-trữ-theo-loại-nhánh-d12b-mix-2026-12-06) với 4 test (a)–(d).
- **`D13-PROD` (Collider production & Animation Quaternius):**
  - Định hướng World Model dùng RGB–Depth + tư thế/xoay vai và cơ chế `articulated` (13 collider gắn xương, giảm `88,1%` overhang, mở `step_slide_rotate ±90°` trên `40/48` tổ hợp) **đã chốt hướng và kiểm chứng Local** ([Báo cáo 09.02R](../reports/dataset/TASK_09_02R_REPORT.md)).
  - Còn mở cho `09.13`: (i) chọn `articulated` (tốn physics `~3,3×`: `~33,6 ms/tick` vs `~10,1 ms/tick`) làm mặc định toàn bộ production hay dùng có chọn lọc theo hành lang hẹp, và (ii) có bổ sung clip Quaternius sidestep/rotate riêng hay giữ 3 clip `idle`/`walk`/`run` hiện có.
  - **Cài đặt `2026-12-06` theo chỉ dẫn "chưa bật articulated"** (**NOT_READY_TO_ENABLE**, [D13_ARTICULATED_READINESS_REPORT](../reports/dataset/D13_ARTICULATED_READINESS_REPORT.md)):
    1. **Biên tường ORCA** `humans.wall_margin_m = 0,10539 m`, đo bằng nửa bề rộng ngang lớn nhất của collider khi walk (`0,3554 m`, `casual_male`) trừ `r = 0,25 m`. Trên 49 case P1, tổng substep bị guard chặn của ORCA giảm `58.798 → 18.503` (`−68,5%`); card `BC` về `0`. Phần còn lại ở FA/IN hẹp do compiler P1 đặt làn người cách tường `r + 0,08 = 0,33 m` < `r + biên`: dời làn ra `0,356 m` thì V04/V05 về `0`.
    2. **Luật QA** `human_motion_guard_blocked` (Exclude, lặp lại khi chạy lại cùng seed) trong [release_qa.py](../../src/narrow_nav/dataset/release_qa.py); ngưỡng `guard_blocked_substeps_max: null`. JuPedSim cũng bị chặn khi articulated (CSM `35.983`), nên luật áp cho mọi backend.
    3. **Lớp (a) xoay thân trên** (`human_body_twist_mode: upper_body`, `Abdomen`/`Torso` `0,5`/`0,5`): không thêm trượt chân (p95 `0,127 m/s` như không xoay; `whole_body` trượt `0,41–1,02 m/s`), overhang không đổi. **Xác minh thất bại**: clip walk vẫn vung tay trong khung ngực, `−90°` làm phía tường rộng `0,506 m`; trong `fa_head_on_w120` H1 `step_slide_rotate`, guard chặn `700/700` substep của pha xoay và người đứng yên. Dừng, không tự sửa.
    4. **Lớp (b) sidestep: BLOCKED**. FBX nguồn không có clip; gói UAL (CC0) phải tải tay từ itch.io và retarget bằng Blender. `SidestepSelector` có hysteresis nhưng chưa nối, ngưỡng chờ researcher.
    5. **Provenance**: `clip_sha256` từng clip vào `source_sha256` ở chế độ articulated (fixed giữ fingerprint đã qualify); hồ sơ [d13_articulated_v2.yaml](../../configs/dataset/d13_articulated_v2.yaml) (v2) ghim SHA, đóng dấu `simulation.human_articulation_profile`. 09.02R chạy lại `7/7` PASS. Chi phí physics đo lại ở pilot T08.
  - ~~**Còn mở sau `2026-12-06`:** hướng sửa lớp (a); dời làn người P1 hay để QA xử lý; ngưỡng guard; biên cho JuPedSim; tải và retarget clip sidestep cùng 4 ngưỡng hysteresis; biên có phủ run không (`0,446 m`).~~ → chốt bằng addendum dưới đây.
  - **Addendum D13-PROD, quyết định researcher `2026-12-06`, áp dụng ngay:**
    - **D13-A (chặn bật articulated, làm trước):**
      1. Lớp (a) không dùng cho v1: `human_body_twist_mode: none`. Loại `step_slide_rotate` khỏi v1 bằng loại trừ có phiên bản (`requires_sidestep_clip_v1_1`), ma trận về `32/48`. Giữ code `upper_body`. Không chấp nhận xoay thân trên `90°` với hông cố định.
      2. Làn người: `lane_from_wall = human_disc_r + wall_margin_m + 0,001`, lấy từ hồ sơ D13 (không hard-code), áp mọi card. Validator từ chối plan có spawn/waypoint/goal người nằm trong vật cản đã nở biên.
      3. Guard QA theo từng người (max qua người, không cộng nhóm), đơn vị substep `2 ms`: `<25` bình thường; `25–249` giữ + cờ `guard_blocked_minor`; `≥250` `EXCLUDE_INFRA`, thay bằng pool dự phòng. Không nâng ngưỡng. Pilot: tầng `> 20%` bị loại vì guard → task root-cause; không sửa được thì loại trừ ô có phiên bản + ghi tuyên bố giới hạn.
      4. JuPedSim: cách A = inset walkable area người thêm `wall_margin_m`, proxy robot vẫn đối chiếu hình học gốc. Nếu API không cho hoặc số run lỗi footprint tăng so với 7 → cách B: chỉ áp luật làn. Nghiệm thu p1sweep articulated: substep bị chặn AVM/CSM/SFM giảm ≥ `50%`, run lỗi không tăng.
      5. Biên theo episode: `wall_margin = envelope(clip rộng nhất episode có thể phát ở tốc độ cấu hình max) − r`. P1 hiện tại → walk (`0,10539`). Không phủ run toàn cục.
      6. Sau đó: hồ sơ `d13_articulated` v3, `researcher_approved_for_production: true`, chạy lại 09.02R + test D13, rồi qualify lại catalog production.
    - **D13-B loại khỏi dataset v1, 2026-12-08.** Thư mục nguồn UAL có 0 clip và bản Blender 4.2 LTS theo đường dẫn quy định vắng mặt. Do đó có 0 clip retarget, 0 SHA clip mới, 0 phép đo foot-skate/overhang và 0 lần nghiệm thu N01b cho sidestep. Chốt phạm vi D13-A 32/48; loại 8 tổ hợp step_slide_rotate mà D13-B dự kiến mở. [Báo cáo D13-B](../reports/dataset/D13B_REPORT.md)
    - **Quy tắc mặc định:** tình huống chưa có trong danh sách → chọn phương án giữ dữ liệu + gắn cờ, ghi vào "Quyết định tạm" của báo cáo, tiếp tục; chỉ dừng khi vi phạm invariant (rò GT, rò split, mất tái lập, người khởi tạo trong vật cản, trace không verify được).
  - **Cài đặt D13-A `2026-12-06`: `READY_WITH_LIMITATIONS`** ([báo cáo, mục Addendum D13-A](../reports/dataset/D13_ARTICULATED_READINESS_REPORT.md#addendum-d13-a-quyết-định-researcher-2026-12-06)):
    - Đã cài mục 1–3, 5–6. Hồ sơ [d13_articulated_v3.yaml](../../configs/dataset/d13_articulated_v3.yaml) đã duyệt. Catalog qualify lại tại `runs/d13_v3_catalog/` (49/49 case qua luật làn).
    - Mục 4: cách A không khả thi (polygon duy nhất của JuPedSim 04U kiểm cả proxy robot), dùng cách B. **Nghiệm thu không đạt:** ORCA `−81,2%`, nhưng AVM `−1,8%`, CSM `−11,0%`, SFM `+69,4%`; run lỗi không tăng (26).
    - D13-B đã chốt loại khỏi dataset v1 vì thiếu UAL.
  - **INTEGRATE `2026-12-08`:** toàn bộ dataset v1 chạy collider `articulated` (plan `p1-v7`, 24.000/24.000 bản ghi), D13-B chốt cuối 32/48 vì không có UAL. Chi tiết ở mục [3f](#3f-integrate--đóng-băng-dataset-v1--2026-12-08).
- **`D11-STORAGE` (Hồ sơ lưu trữ MPPI trace P2.3 sau pilot):**
  - [mppi_trace_v1.yaml](../../configs/navigation/mppi_trace_v1.yaml) giữ mặc định `pilot_full_p23` (đủ 21/21 trường) cho toàn bộ giai đoạn pilot (`~23,76 MiB`/ep 400 tick ≈ `23,20 GiB`/1.000 ep theo T07 09.08).
  - Sau pilot, chốt giữ nguyên `pilot_full_p23` hay duyệt `compact_training_candidate_provisional` (`~2,94 MiB`/ep ≈ `2,87 GiB`/1.000 ep, giảm `87,62%`, chỉ giữ top-`K` ứng viên) cho training shards.
  - **Chốt và cài `2026-12-06`** ([D11_TRACE_STORAGE_REPORT](../reports/dataset/D11_TRACE_STORAGE_REPORT.md)):
    1. **Hồ sơ phụ thuộc split, chọn lúc ghi.** Không chỉ đổi `default_profile`. Writer đọc split của family trong plan: `val_id`, `test_id`, `test_ood` (và `validation`/`test` của plan `p1-v1`) dùng `pilot_full_p23`; `train` dùng `compact_train_topk_random`, trừ mẫu kiểm toán `5%` chọn bằng `int(sha256(branch_family_id)) mod 20 == 0`, không dùng RNG, nên Local, Colab và lần chạy lại sau gián đoạn chọn giống nhau. Cấu hình [d11_trace_storage_v1.yaml](../../configs/dataset/d11_trace_storage_v1.yaml), code [trace_storage_policy.py](../../src/narrow_nav/dataset/trace_storage_policy.py).
    2. **Tick anchor lưu đủ trace trong mọi hồ sơ** (mọi ứng viên, dtype gốc `float64`, khối `anchor_*`), để kiểm lại được nguồn gốc nhánh 4a `mppi_sampled_candidate` (chọn đều trong mẫu ngẫu nhiên khả thi, nằm ngoài top-`K`). `verify_mppi_sampled_provenance` kiểm 3 điều từ trace nhánh tự nhiên: byte plan anchor khớp phần MPPI của `prefix_fingerprint`, rút lại chỉ số 4a từ seed ra đúng chỉ số đã ghi, và chuỗi lệnh khớp từng bit.
    3. **Compact = top-`K` theo cost + `M` mẫu ngẫu nhiên** (đều, không lặp, ngoài top-`K`, seed theo `plan_id`), mỗi ứng viên kèm chỉ số gốc (`candidate_indices`).
    4. **`K` đo, không chọn tay:** `K` nhỏ nhất sao cho top-`K` giữ ≥ `99%` tổng trọng số MPPI ở ≥ `95%` số tick, đo trên trace `pilot_full_p23` của pilot (`topk_weight_mass_rule`, [d11_topk_weight_mass.py](../../scripts/diagnostics/d11_topk_weight_mass.py)). Hồ sơ compact từ chối nạp khi `K` hoặc `M` còn `null`.
  - ~~**Còn mở:** giá trị `M`; `K` sau pilot; duyệt production cho `compact_train_topk_random`.~~ → chốt bằng addendum dưới đây.
  - **Addendum D11-STORAGE (bản sửa), quyết định researcher `2026-12-06`, áp dụng ngay:**
    0. Trong pilot (09.13): **mọi** episode, mọi split, dùng `pilot_full_p23`. Chính sách theo split (val/test/test_ood → full; train → `compact_train_topk_random`, trừ audit `5%`) chỉ bật từ production (09.14).
    1. `M = 16` cố định. `B` lấy từ config MPPI (`num_samples`), không hard-code `128`.
    2. `K` tự chốt sau pilot, không cần duyệt lại: chạy `d11_topk_weight_mass.py` trên trace pilot của các episode thuộc split `train` (`K` chỉ áp cho shard train; split khác luôn lưu full). `K = min(ceil_to_multiple_of_8(K_rule), B − M)`. Script ghi `K` vào YAML + đường dẫn evidence, tăng `sampling_policy_version`; `K` đóng băng suốt production. `K` theo backend/card chỉ để báo cáo.
    3. Verifier: chọn (i). `candidate_costs` lưu `float64` ở mọi hồ sơ (full, compact, anchor); tensor khác giữ `float32`; giữ ngưỡng softmax `1e-4` và kiểm tổng thành phần. Tăng `schema_version` trace. Trace cũ (cost `float32`): đọc được, kiểm softmax hạ thành cảnh báo `legacy_float32_costs`. Không chọn (ii)/(iii).
    4. `researcher_approved_for_production: true` cho `compact_train_topk_random` và `pilot_full_p23`; `compact_training_candidate_provisional` giữ `false`, ghi deprecated. Cổng pilot (100%): `verify_integrity` mọi trace; `verify_mppi_sampled_provenance` mọi family 4a; `select_trace_profile` (dry-run) khớp chính sách cho mọi family của plan. Cổng shard production đầu tiên: hồ sơ thực tế khớp chính sách, audit `5%` train có trace full. Trượt cổng = bug phải sửa, không nới.
    - Quy tắc mặc định: tình huống chưa có trong danh sách → chọn phương án giữ dữ liệu đầy đủ hơn + ghi vào "Quyết định tạm" của báo cáo, tiếp tục; chỉ dừng khi vi phạm invariant (rò GT, rò split, mất tái lập, trace không verify được).
  - **Cài đặt addendum `2026-12-06`:** xong cả 5 mục; `K` chờ pilot (sẽ chốt bằng `--freeze-k`). Chi tiết: [D11_TRACE_STORAGE_REPORT, mục Addendum](../reports/dataset/D11_TRACE_STORAGE_REPORT.md#addendum-2026-12-06-bản-sửa).
- **`D18` (Quy mô dataset, Fixed Splits & QA Quotas):**
  - Xem yêu cầu bắt buộc tại [TASK_09_12.md](../tasks/dataset/TASK_09_12.md#work-packages) và [p1_provisional.yaml](../../configs/dataset/p1_provisional.yaml):
    1. Chốt cách hiểu mốc `2k / 5k / 10k` là **train-only** hay **total** (nếu giữ fixed eval `500/500/1000 = 2.000` mà gọi `2k total` thì sẽ còn `0` train).
    2. Chốt quota cố định cho `val_id`, `test_id`, `test_ood` và danh sách điều kiện held-out cho OOD (không chỉ khác seed).
    3. Chốt tỷ lệ phân bổ theo Scenario Card × Width × Backend (ORCA, SFM, AVM, CSM) × H1–H3, cách xử lý cửa sổ bị cắt terminal và ngưỡng QA đạt/loại. Riêng `scripted_noncoop` (`NC`) đã chốt `20%` số family ngày `2026-12-04`.
  - **Chốt `2026-12-06` (gỡ mâu thuẫn `D18-SPLIT` × `D18-QA`, chọn OOD card, cài đặt):**
    1. **`SFM` là backend OOD**, chỉ có trong `test_ood` (`500` family, H1–H3, trên các card có trong train). Lý do: `ORCA`, `AVM`, `CSM` điều khiển trực tiếp bằng vận tốc; `SFM` là mô hình lực có quán tính, hay dao động, nên động học khác nhiều nhất. `train`, `val_id`, `test_id` dùng `ORCA/AVM/CSM` (mỗi backend `≈ 26,7%`) + `NC 20%`. Bỏ "chờ xác minh": `SFM` chạy sạch hạ tầng `147/147` episode trên đủ `6` card × `6` bề rộng × `H1–H3` ([d18_sfm_stability.py](../../scripts/diagnostics/d18_sfm_stability.py)).
    2. **OOD card = `IN_Crossing_Paths`** (`500` family, backend ID + `NC`, cùng tỷ lệ train). Hành lang và người cắt ngang hướng robot đã có ở card khác, chỉ tổ hợp là mới. Không chọn `ND` (tranh chấp cửa, nhường người là hành vi cốt lõi cần học), `MG` (giữ riêng sẽ thành test tổng quát hóa số người), `FA` (ca cơ bản). Phương án thay thế là `BC`, nhưng card này có che khuất mà card khác ít gặp, nên khó hơn nhiều.
    3. **Cài đặt split:** đơn vị là family (= 1 episode tự nhiên, khớp `split_group_id`). Mọi phần phân tầng Card × Width × Backend × H/NC đúng tỷ lệ train. Thứ tự xen kẽ hai cấp: lớp (backend × H hoặc `NC`) theo weighted round-robin, ô card × width xoay vòng theo thứ tự chéo; trong tầng theo hash `family_id`. Ba mốc `2k ⊂ 5k ⊂ 10k` là đoạn đầu của cùng một thứ tự, nên mốc `2k` cũng cân bằng. Code: [splits.py](../../src/narrow_nav/dataset/splits.py), plan `p1-v2` trong [master_plan.py](../../src/narrow_nav/dataset/master_plan.py), cấu hình [d18_splits_qa_v1.yaml](../../configs/dataset/d18_splits_qa_v1.yaml).
    4. **Luật QA 3 loại** ([release_qa.py](../../src/narrow_nav/dataset/release_qa.py)): loại lỗi hạ tầng/simulator; giữ va chạm, timeout, thất bại nhiệm vụ; chỉ gắn cờ FDE advance–stop `> 0,25 m`, `NC` có cờ riêng `noncooperative_by_design`. Bù episode bị loại: chỉ thu lại ca lỗi hạ tầng theo [DATA_QA_PROTOCOL](../benchmarks/DATA_QA_PROTOCOL.md); thu dư theo tỷ lệ loại đo ở pilot (`pool = ⌈quota / (1 − r)⌉` mỗi tầng).
  - **D18-DEPLOY (quyết định researcher `2026-12-06`):**
    - Model đánh giá (báo cáo, data-scaling 2k/5k/10k): chỉ train trên split `train`; `test_ood` (SFM, IN) giữ sạch.
    - Model triển khai (robot thật, 09.15): sau khi chốt số liệu báo cáo, train lại một lần trên `train` + `test_ood` (+ `val`/`test` nếu không còn dùng để chọn model). Ghi rõ trong release: số liệu báo cáo thuộc model đánh giá.
    - Đã ghi: tuyên bố `D18_evaluation_vs_deployed_model` trong [release_scope_v1.yaml](../../configs/dataset/release_scope_v1.yaml) (dataset card trích nguyên văn) và yêu cầu trong [TASK_09_15](../tasks/dataset/TASK_09_15.md).
  - **Còn mở sau `2026-12-06`** (chi tiết: [D18_SPLIT_QA_REPORT](../reports/dataset/D18_SPLIT_QA_REPORT.md#cần-researcher-quyết-định)): (a) FDE hay max cho cờ tương tác (evidence 09.09 hiện tại: FA-H1 ORCA advance–stop có max `0,686 m` nhưng FDE `0,143 m`); (b) ngưỡng teleport; (c) tỷ lệ loại hạ tầng `r` đo ở pilot; (d) case phản ví dụ `nd_doorway_centerline_counterexample_w090` có vào dataset không; (e) catalog production phải qualify lại (catalog local `runs/task_09_01_local` thiếu `scripted_noncoop` và lệch `robot.xml`).

### 3b. Đợt cuối trước pilot (`B0`–`B5`) và `D-ENV` — quyết định researcher `2026-12-06`

- **`B0`–`B5` (đợt cuối trước pilot):**
  - `B0` commit theo nhóm logic, không push: **đã làm**.
  - `B1` luật dòng người (MG hẹp chuyển cùng chiều, `S_pair`): **đã cài rồi bị `D-ENV` thay** (gỡ khỏi code ở commit E1).
  - `B2` hiệu chỉnh tường JuPedSim: **thay bằng `D-ENV` E3** (baseline mới v4 + E1/E2).
  - `B3` `release_scope_v2`: **đã làm**, câu D01 còn chờ văn bản researcher (bản dán chỉ là placeholder), export bị chặn.
  - `B4` catalog production bất biến `data/catalogs/p1/v<N>/` + MANIFEST + preflight: **code đã có**; qualify một lần sau `D-ENV` E7.
  - `B5` (09.11 → 09.11B → 09.12 → 09.13): chưa bắt đầu.
- **`D-ENV` — môi trường đa dạng, đúng vật lý, luôn có lời giải (thay `B1`–`B2`).** Thứ tự `E0` → `E7`, mỗi bước có test riêng, commit theo bước, không push:
  - `E0` đại lượng chung từ hồ sơ/config (không hard-code): `hw(c)` walk theo nhân vật (hồ sơ D13), `d_robot = 2 × r_robot`, `m = planning_margin_m`; `W_multi_min = Σ 2·hw(c) + d_robot + (số thực thể + 1)·m` trên người cùng lúc trong mặt cắt; hành động witness = tập dataset sinh ra (`vx ∈ [0; 0,60]`, `|vy| ≤ 0,45`, `|ω| ≤ 1,80`, gia tốc MPPI, không lùi).
  - `E1` hành lang: `W < W_multi_min` → đúng 1 người di chuyển; MG chỉ ở ô thỏa (ô khác loại trừ có phiên bản `corridor_below_multi_min`, bỏ đề xuất `B1`); cặp ngược chiều cách làn `≥ hw(a) + hw(b) + m`.
  - `E2` mọi case production có witness (spatial / temporal / gap) trong ngân sách Soft với người không nhường; tìm bằng space-time search `0,05 m × 0,1 s`; sửa theo thứ tự dời spawn ±0,5 s/±0,5 m (tối đa 3 lần) → nới W theo E3 → loại `no_witness`; UNKNOWN/INFEASIBLE không vào production; không kẹt vĩnh viễn; NC theo quỹ đạo NC.
  - `E3` JuPedSim: AVM `wall_buffer_distance` 0,10→0,40/0,025; CSM `range_geometry_repulsion` 0,02→0,30/0,02; SFM `force_distance` 0,08→0,40/0,02; chọn nhỏ nhất đạt (i) chặn ≤ 50% baseline, (ii) không mất đích + trung vị quãng đường giảm ≤ 10%, (iii) run lỗi không tăng, (iv) 09.02 T01–T10 (SFM thêm `d18_sfm_stability`); không đạt → ít chặn nhất trong số đạt (ii)–(iv). Case còn ≥ 250 substep một người → nới `δ ∈ {0,05; 0,10; 0,15}` nhỏ nhất đạt cho mọi backend; tầng theo `width_nominal`.
  - `E4` card OS: phòng `{6×8; 8×10; 10×12} m`, 0–2 cột `Ø0,4 m`, nhóm 2–5 người, 4 mẫu `OS_DISPERSE`, `OS_CONVERGE`, `OS_PARALLEL`, `OS_SPLIT` (`OS_MIRROR` tùy chọn, DEFER v1.1 nếu cần backend mới); tham số theo hash, ghi vào catalog; mọi mẫu qua E2.
  - `E5` sàng MPPI cho OS (đứng yên ≥ 2 s, dao động vy ≥ 3 lần/3 s, timeout, va chạm) bằng runtime production; nhận sao cho tỷ lệ khó 40–60% (200 mẫu thử không đạt → nhận theo tỷ lệ đạt được); `selection: mppi_screened`, `mppi_hard_reason`; `release_scope` thêm câu về OS.
  - `E6` anchor `stall_onset` (`|v| < 0,05 m/s` liên tục 1,0 s, chưa tới đích, ≥ 2 s lịch sử; 1 anchor/đoạn kẹt; kẹt mới sau ≥ 2 s di chuyển; gộp với anchor tiếp cận < 1 s, giữ anchor sớm hơn, không nối chuỗi; K = 4 nhánh; tăng version action_branching).
  - `E7` plan `p1-v3`: card ID FA, ND, BC, OT, MG, OS (chia đều phần hợp tác), OOD card IN, OOD backend SFM, NC 20%; ô bị loại dồn quota cho ô còn lại cùng card; qualify catalog production một lần theo `B4` (`data/catalogs/p1/v1/`).
  - **Quy tắc mặc định:** tình huống chưa có → chọn phương án giữ được lời giải và đúng vật lý, giữ dữ liệu + gắn cờ, ghi "Quyết định tạm", tiếp tục; chỉ dừng khi vi phạm invariant (rò GT, rò split, mất tái lập, người khởi tạo trong vật cản, case không có witness lọt vào catalog, working tree dirty khi thu).
  - **Cài đặt:** xem [D_ENV_REPORT](../reports/dataset/D_ENV_REPORT.md) (trạng thái từng bước, số liệu, quyết định tạm).
- **Phản hồi researcher `2026-12-07` (bản thay thế toàn bộ):**
  - `A1` **CSM `range_geometry_repulsion = 0,04`: CHỐT.** Test cũ `tests/integration/test_jupedsim_universal.py` khẳng định thế kẹt khi hai người cắt ngang trước robot đứng yên với CSM; ở 0,04 thế kẹt được gỡ (cả hai người tới đích), nên kỳ vọng của test theo `config_version` của CSM (v2: phải tới đích). Lý do: giá trị nhỏ nhất đạt tiêu chí E3 (i)–(iv), chặn giảm `12011 → 5851` substep.
  - `A2` **NC ở BC: sửa backend `scripted_noncoop` (v2), không bỏ NC ở BC.** Người NC đi đường tham chiếu tránh tường (A* visibility graph 09.01) trên miền co D13-A (`r + biên + 0,001`), tốc độ cố định, không đọc robot. Đường thẳng → không lưu đường, mã v1 chạy nguyên (bất biến bit). Đỉnh của đường gấp lùi thêm `0,005 m` khỏi tường (bù dây cung một tick `v·dt`). Gỡ loại NC khỏi BC (`4c29d37e`); NC 20% đều trên 6 card. `release_scope` không có câu giới hạn NC/BC nào để bỏ.
  - `A3` `/Claude outputs/` trong `.gitignore` đã commit; mọi file untracked khác vẫn làm cây dirty; notebook Colab ghi ra ngoài cây repo (`/content/work`, Drive).
  - `A4` sàng E5 trên Colab: chấp nhận; bản ghi mang platform, commit, fingerprint MPPI / cảm biến / backend / generator, bundle, số worker, GPU; compiler từ chối bản ghi có fingerprint lệch.
  - `B1`–`B6` (đối chiếu bản vá D-ENV) và `C0`–`C13` (Colab tăng tốc): trạng thái từng mục ở [D_ENV_REPORT](../reports/dataset/D_ENV_REPORT.md#phản-hồi-researcher-2026-12-07).
- **Thay đổi researcher `2026-12-07` chiều (bản chốt, theo thông lệ Waymo Open Motion, nuPlan, Argoverse 2, SONG): KHÔNG chọn mẫu theo kết quả MPPI.**
  - Bỏ sàng E5 (và `B5`, `C4`, `C5`, `C9`); bỏ vòng hiệu chỉnh quota theo pilot. Card OS sinh thẳng từ các khoảng E4, tham số theo hash; quota đều theo loại (mẫu × phòng × backend × H/NC).
  - **Thẻ độ phức tạp trước thu** cho mọi case (catalog + bản ghi episode): (a) độ dài đường tham chiếu, (b) số lần đổi hướng > 40°, (c) số người trong 3 m quanh robot theo quỹ đạo danh định, (d) bề rộng tự do trung bình; mỗi yếu tố 3 nhóm theo phân vị, điểm 0/1/2, `complexity_score` 0–8, `complexity_tier` easy/medium/hard; ngưỡng chốt trên catalog v1, ghi vào MANIFEST. Chỉ để báo cáo/phân tầng đánh giá, không chọn hay loại case.
  - **Thẻ kết quả sau thu** `mppi_hard` + `mppi_hard_reason` (sự kiện đầu tiên) từ log nhánh tự nhiên bằng 4 tiêu chí E5; mã công cụ sàng thành bộ gán nhãn offline (`outcome_labels.py`). Chỉ để báo cáo.
  - `release_scope_v4`: "card OS và mọi card được cân bằng theo loại; không chọn lọc theo kết quả của MPPI; độ khó được mô tả bằng complexity_tier (tính trước) và mppi_hard (nhãn sau thu)."
  - Pilot 09.13 chỉ đo dung lượng, chốt K, kiểm parity Local–Colab (12 trial); không hiệu chỉnh quota.
  - Giữ nguyên: NC ở BC, E2 witness, E6 `stall_onset`, bản vá B (trừ B5), công cụ Colab C2, C3, C6–C8, C10–C13. Thứ tự: B + NC-BC → qualify `p1/v1` → dry-run 1 episode mỗi ô OS → 09.11 → 09.11B → 09.12 → 09.13 pilot → đóng băng K → production.
  - Cài đặt và số đo: [D_ENV_REPORT](../reports/dataset/D_ENV_REPORT.md#bản-chốt-2026-12-07-chiều-không-chọn-mẫu-theo-mppi).
  - **Trạng thái `2026-12-07`:** catalog `data/catalogs/p1/v1` đã qualify (`87` case, `catalog_sha256 192bb9eb…`, commit `ef3b3076`, MANIFEST sạch, ngưỡng độ phức tạp chốt trong MANIFEST); dry-run 1 episode mỗi ô OS xong (`mppi_hard` 7/12, số đo). Quyết định tạm mới cần researcher xem: NC trượt replay → loại cặp (case, NC) thay vì cả case (9 case OS); B4 loại 28 cặp CONVERGE; 1 case OS bị loại vì mất mọi backend. Chờ Colab (parity 12 trial, dry-run toàn catalog, pytest toàn bộ) trước 09.11.

### 3c. D-LAYOUT · Catalog `p1/v2` và plan `p1-v4` · 2026-12-07

- Catalog `p1/v2` có 554 case và 539 fingerprint hình học. Payload của 87 case `p1/v1` giữ nguyên. Catalog thêm 24 case mỗi ô OS và 8 mỗi bề rộng ND. Hai case ND hai người qua E1 ở bề rộng 2,10 m. Ca đối chứng ND centerline nằm ngoài plan. [MANIFEST](../../data/catalogs/p1/v2/MANIFEST.json) · [Báo cáo](../reports/dataset/D_LAYOUT_REPORT.md)
- Plan `p1-v4` khóa cùng split cho các case chung fingerprint hình học. Các ô giữ width hoặc room danh định, mẫu OS, backend và H/NC. IN nằm trong OOD card. SFM nằm trong OOD backend. Có 12.000 family, trong đó 2.300 NC (19,17%). Mọi case có episode của plan xuất hiện trong một split duy nhất. [Cấu hình D18](../../configs/dataset/d18_splits_qa_v3.yaml)
- **Quyết định tạm.** Thẻ độ phức tạp tính lại trên toàn bộ catalog và lưu ở `complexity_by_case_id` để giữ nguyên case gốc. Các cặp mới vượt guard 250 substep, lỗi mô phỏng replay hoặc trượt gate NC/B4 bị loại theo bằng chứng. MG dành đủ ba bố cục hợp lệ theo backend ID trong ngân sách 24 lượt của ô 2,10 m. ND thay đổi giờ đến bằng vị trí spawn và lịch chờ hợp tác hiện có. Chọn case theo hash và cổng vật lý.
- Qualify local đã hoàn tất trong giới hạn ba giờ. Các ô BC 0,9/1,2 m, FA 0,9 m và OT 0,9 m hết budget trước khi đạt 8 case mới. Năm ô MG còn lại bị loại theo E1. D19 tiếp tục dùng quy trình parity đã ghi ở mục tương ứng.

### 4. `D01` & `P4.11 / P4.12` — Xác nhận phạm vi công bố khoa học · Đợt 3 (`TASK 09.13`)

- **`D01` (`P1.05e`, `P1.07a`, `P1.08b CONFLICT`):** Collider thực tế đã kiểm chứng trong MuJoCo là robot `0,24164 × 0,22700 m` và người trụ `r = 0,25 m` (đường kính `0,50 m`, hoặc `articulated` 13 bộ phận), khác số danh định trong DOCX (`b_r = 0,35 m`, `b_h = 0,60 m / r_h = 0,30 m`), kèm `planning_margin_m = 0,05 m` tạm thời. Cần xác nhận chính thức sử dụng kích thước vật lý thực làm chuẩn khi viết báo cáo/bài báo.
- **`P4.11` & `P4.12`:** Xác nhận rõ cho phạm vi phát hành v1: (i) `P4.11` (`late_hesitant`) chỉ kiểm định nội bộ mô phỏng hay yêu cầu đối chiếu dữ liệu người thật, và (ii) `P4.12` (`Path Irregularity` và *Surveyed Human Rating*) có nằm trong bộ metric đánh giá v1 hay loại trừ minh bạch khỏi scope v1.
- **Đã viết sẵn `2026-12-06` (không code):** [release_scope_v1.yaml](../../configs/dataset/release_scope_v1.yaml) ghi kích thước collider thực (robot `0,240 × 0,227 m` lúc reset, polygon vật lý `0,24164 × 0,22700 m`, guard `0,18 m`; người `r = 0,25 m`) song song số danh định DOCX (`b_r = 0,35 m`, `b_h = 0,60 m`, `r_h = 0,30 m`), cùng 3 tuyên bố giới hạn D01, P4.11, P4.12. Writer release 09.14 chép nguyên khối vào manifest (`release_scope` + SHA-256); [mẫu dataset card](../benchmarks/DATASET_CARD_TEMPLATE.md) trích nguyên văn; [TASK_09_13](../tasks/dataset/TASK_09_13.md) và [TASK_09_14](../tasks/dataset/TASK_09_14.md) đã có yêu cầu tương ứng.

### 3d. D-WORLD · 2026-12-08

- **D12b-MIX đã chốt.** Training lấy mẫu quan sát : họ can thiệp theo tỷ lệ `1:1`, `K = 4` cho mỗi anchor và `stress_test_safety_disabled = false`. Xem lịch anchor và lựa chọn nhánh thứ tư tại [quyết định D12b-MIX](#3-d12b-mix-d13-prod-d11-storage--d18--pilot--production--đợt-23-task-0912--0914).
- **Giới hạn FA/BC.** Hai ô danh định `0,90 m` không có case có lời giải dưới E1–E2 đã chốt. Quota của ô thiếu được chia lại trong cùng card. ND đối chứng chỉ giữ làm bằng chứng hình học và nhận 0 family.
- **Quyết định tạm.** Dùng 16 bố cục mục tiêu mỗi ô rộng `2,4/3,0/3,6 m`, chiều dài `10–18 m`. FA hai luồng `2–4` người, OT cùng chiều `1–3` người và MG nhóm `2–4` người. Mọi scene áp `W_multi_min`, biên làn D13-A và ngưỡng guard 250 bước con ở 2 ms. [Thí nghiệm tạo làn](https://arxiv.org/abs/1710.10263), [HuNavSim](https://arxiv.org/abs/2305.01303)
- **IN và OS.** Tối đa tám bố cục IN mỗi lớp bề rộng cũ và chỉ phân bổ vào trục card OOD. OS_CIRCLE dùng `3–8` người, vòng `3–5 m` với trần `(min(room) − 2)/2` và perturbation điểm cuối tối đa `0,50 m`. OS_SQUARE dùng `3–8` người, ít nhất hai đoạn cắt trong bán kính `1,50 m` từ giữa đường robot. Lớp phòng `6 × 8 m` thiếu bề rộng cho vòng tối thiểu 3 m. [HuNavSim](https://arxiv.org/abs/2305.01303), [CrowdNav](https://arxiv.org/abs/1809.08835)
- **OS P1.** OS_STATIC dùng `1–4` proxy trụ `r = 0,25 m` ở vùng chờ, clip idle và `1–3` người đi cắt. OS_CLUTTER dùng `3–12` hộp `0,4–0,8 m`, mật độ `5–25%`, `0–3` người đi cắt và thông thủy witness ít nhất `d_robot + 2m`. Điểm đặt lấy mẫu theo vùng lối vào, chờ và cắt. [CrowdNav](https://arxiv.org/abs/1809.08835), [BARN](https://arxiv.org/abs/2008.13315), [Arena 4.0](https://arxiv.org/abs/2409.12471)
- Tách hình học theo SHA-256 và ưu tiên eval ID có max IoU ô chiếm chỗ `≤ 0,85` so với train cùng card, lưới `0,10 m`. Tag báo cáo dùng chiều dài, số người gần, clearance nhỏ nhất dọc witness và tortuosity với ngưỡng tam phân vị ghim trong MANIFEST. [BARN](https://arxiv.org/abs/2008.13315)

### 3e. D-WORLD-2 · Phạm vi dataset v1 · 2026-12-08

- **FP được đưa vào dataset v1.** Cổng native đạt 141/271 ứng viên và phân 123 hình học vào train. FP nhận một phần bảy quota theo quy tắc làm tròn, xuất hiện trong train, val ID, test ID và trục backend SFM của test OOD. Nguồn họ FP được gắn theo case. Các nguồn của IN, OS và hành lang mở rộng nằm trong trường `literature_ref` của catalog. [HuNavSim](https://arxiv.org/abs/2305.01303) · [Arena 4.0](https://arxiv.org/abs/2409.12471) · [ProcTHOR](https://arxiv.org/abs/2206.06994) · [HSSD](https://arxiv.org/abs/2306.11290)
- **Khóa trần train.** Tối đa 40 family và trung bình mỗi card không quá 12 family trên một fingerprint hình học. Chuyển 45 family BC từ 1,20 sang 1,50 m, giữ backend và lớp H/NC. Giữ 0 family cho đối chứng ND. FA và BC 0,90 m có 0 case có lời giải dưới cổng E1–E2. [Bảng quota và giới hạn đo được](../reports/dataset/D_WORLD2_REPORT.md)
- **Bù ô MG 2,10 m.** Đạt 18/19 trong lượt qualification riêng với đội hình hàng dọc trong làn D13-A. Ô có 27 hình học, gồm 24 hình học train và 356 family train. Quota chuyển từ 2,10 sang 2,40 m giảm từ 116 xuống 0 family. TB/max toàn card MG train là 10,13/15. [Kết quả trước và sau](../reports/dataset/D_WORLD2_REPORT.md#bù-hình-học-mg-210-m)
- **Loại Approaching và Accompanying khỏi dataset v1.** Có 0 cấu hình của hai hành vi này trong plan. Đích người phụ thuộc robot sẽ đổi ý nghĩa can thiệp và nhãn H1–H3.
- **Loại bottleneck xếp hàng khỏi dataset v1.** Có 0 case xếp hàng riêng. Tình huống đi theo và qua khe được phủ bằng 9 case OT ở 0,90 m và các ô ND. Ca đối chứng ND vẫn chỉ để kiểm định.
- **Loại nhiễu tham số hành vi kiểu HuNavSim 2.0 khỏi dataset v1.** Có 0 profile nhiễu thêm. Giữ hiệu chuẩn backend và phân tầng H1–H3/NC. Đa dạng hành vi dùng năm backend, với SFM ở trục backend OOD. [D18-SPLIT và D18-QA](#3-d12b-mix-d13-prod-d11-storage--d18--pilot--production--đợt-23-task-0912--0914)
- **Loại OS_MIRROR và lật ảnh train khỏi dataset v1.** Có 0 case OS_MIRROR và 0 phép lật ảnh trong thiết kế này. OS_MIRROR cần backend riêng. Lật ảnh phá quy ước làn D13-A.

### 3f. INTEGRATE · Đóng băng dataset v1 · 2026-12-08

- **Collider production (D13-PROD).** Nguyên nhân gốc: plan đến `p1-v6` chép nguyên `base_runtime_config` của catalog vào từng bản ghi. Cấu hình này có `human_visuals: proxy`, không có `human_collider_mode` (mặc định `fixed_cylinder`), không có `humans.wall_margin_m` và không có khối cooperation H1–H3. Trong khi đó qualify đã replay mọi case dưới hồ sơ `d13_articulated` v4. Plan `p1-v7` giải runtime theo đúng cách của qualify: khối `cooperation_v1` của lớp H (biến thể `steady`), rồi `apply_profile`. Collector từ chối mọi bản ghi khác bản ghim. Kết quả: **24.000/24.000 bản ghi `articulated`, 0 `fixed_cylinder`**. Replay witness + guard trên mẫu phân tầng 69 case trùng **340/340** lượt với bằng chứng qualify, nên không case nào phải qualify lại. [Báo cáo](../reports/dataset/INTEGRATE_REPORT.md)
- **Reset native.** Cổng `native_reset_v1` dựng, compile và reset runtime của collector ở hai mức. Mức case (mọi backend được phép × hai đầu jitter): **1.841/1.841 case, 17.024 lần reset đạt**. Mức family của `p1-v7`: **12.000/12.000 đạt**. Lỗi `in_crossing_w150_v4_t019` của PIPE do nhánh PIPE thiếu `worlds.intersection_center_x_m` (D-WORLD-2), nên giao lộ bị dựng tại `x = 0` thay vì tâm đã dịch. Sau merge case này đạt. Cổng đã gắn vào qualify (`world2_qualify`) và `release_blockers`. Có 0 case loại và 0 case thay thế.
- **D13-B · quyết định cuối.** Không có gói UAL ở `humans/assets/source/ual/`, nên giữ **32/48** và loại `step_slide_rotate` (`requires_sidestep_clip_v1_1`) cho toàn bộ dataset v1. [D13-B](../reports/dataset/D13B_REPORT.md)
- **Dataset v1 FINAL.** Catalog `p1/v5` (`catalog.json` sha256 `9375f1d3ce223906d5841a69b84958e7f9d09aa1ce53d21e870981f4edba204a`, `catalog_sha256` `034de0d6926694a6b110b76923c0a0c5ac375715b455fc5b898f4fc15eb36f48`) chứa nguyên 1.841 case của `p1/v4`. Plan `p1-v7` (`plan_id` `ddad8312ac0f6f2972133694a6327d03538e4bece27821caa2d5a255aef77441`, snapshot sha256 `074033e90b6b2104dfd6bee7658d9a3c73119f9ad606740310a47f22f4fdb8b6`) có 24.000 bản ghi. NC 2.295/12.000 (19,125%), `2k ⊂ 5k ⊂ 10k`, trần 40 / TB ≤ 12 ở mọi card train, IN chỉ ở `test_ood`. Hồ sơ collider là `d13_articulated` v4 (`profile_sha256` `dda8b5eb7999ee9fa1f536d6b1e0899f0b880f8a91149b17c20b389bbb7875d6`) với 6 SHA clip ghim. Bản ghi đóng băng: [dataset_v1_freeze.json](../../configs/dataset/dataset_v1_freeze.json). **Từ đây không đổi catalog, plan hoặc code release giữa các mốc 2k → 5k → 10k.**

### 3g. Pilot 09.13 · 2026-12-09

Pilot Local 100 family của `p1-v7`, trace `pilot_full_p23`, store riêng. Exit Local `READY_WITH_LIMITATIONS`, Colab `BLOCKED` (D19-EXEC chưa chạy). [Báo cáo](../reports/dataset/TASK_09_13_REPORT.md)

- **Đã chốt theo addendum D11 (tự chốt, không cần duyệt lại):** `K = min(ceil8(43), 128 − 16) = 48`, đo trên 28.536 tick train của 60 family. Bootstrap 200/200 cho 48. `sampling_policy_version` lên `…_v2`. [Evidence](../reports/dataset/evidence/d11_freeze_k_task_09_13.json)
- **D18 mở (c), đã đo:** r = 4% (4/100, đều do guard ≥ 250, tất định), lỗi hạ tầng ngẫu nhiên 0%. Áp `pool = ⌈quota/(1 − r)⌉` hay không là quyết định của researcher.
- **Còn mở, cần researcher quyết định** (chi tiết, số đo và phương án ở mục 8–9 của báo cáo):
  - `Q1` **Ngưỡng đích engine.**
    - Đặc tả: D03 ε_g = 0,33154018 m.
    - Runtime thu: plan ghim `experiments.goal_tolerance_m = 0,1 m` cho 24.000/24.000 bản ghi; MPPI đặt đích 0,06 m.
    - Pilot: 14/100 episode vào d ≤ ε_g ở giây 12–17 nhưng kết thúc `time_budget` (TIMEOUT), chiếm 16,6% thời gian mô phỏng tự nhiên.
    - Phương án: (a) giữ nguyên; (b) đặt bằng ε_g, cần plan `p1-v8` và bản đóng băng mới trước production; (c) gán lại nhãn P5 offline.
    - Chặn: production 09.14.
  - `Q2` **Lưu trữ Local.**
    - Ước lượng (K = 48): 2k + eval 505 GiB, 5k 869 GiB, 10k 1.477 GiB; ổ còn ~106–136 GB.
    - Checkpoint verify toàn store có chi phí O(N²).
    - Phương án: ổ ngoài, đẩy cuốn chiếu ra store từ xa, thu theo mốc, đổi định dạng (cần bản đóng băng mới), verify theo lô.
    - Chặn: production Local.
  - `Q3` **Guard.**
    - CSM gây 3/4 ca loại và 12/17 cờ minor.
    - BC 2/10 (= 20%, không vượt ngưỡng).
    - Các tầng mịn vượt 20% chỉ có n = 1–4.
    - Không nâng ngưỡng.
  - `Q4` **Card FP 0/13 success.** Robot còn di chuyển lúc hết ngân sách 2 × sfp / 0,35 m/s. Đây là thất bại hợp lệ và được giữ.
  - `Q5` **Nhãn `feasibility_class: UNKNOWN` cũ.** 36 case (399 family) mang nhãn này dù `solvability = WITNESS`, và nhãn đi vào `scene_feasibility_status` của P5.
  - `Q6` **Pin `shapely` của preflight D19.** Preflight ghim 2.1.2, repo ghim 2.2.0, nên runtime-proof Local bị `BLOCKED`.
  - `Q7` **Ba test D11.** Đã được cập nhật theo trạng thái sau khi chốt K.
- **D01** vẫn chờ văn bản của researcher. Không tự viết.

### 3h. Đóng băng lại dataset v1 (plan `p1-v8`) · 2026-12-09

Quyết định researcher sau pilot 09.13 ([báo cáo pilot](../reports/dataset/TASK_09_13_REPORT.md), [báo cáo đóng băng lại](../reports/dataset/FREEZE_P1V8_REPORT.md)). Catalog `p1/v5` giữ nguyên.

- **Q1 = (b) · ngưỡng kết thúc episode = ε_g D03 = 0,33154018 m.**
  - Runtime thu đọc `goal_tolerance_m` và `goal_comparison` từ một nguồn duy nhất là [p5_protocol_v1.yaml](../../configs/evaluation/p5_protocol_v1.yaml), qua [goal_termination.py](../../src/narrow_nav/dataset/goal_termination.py).
  - Bỏ giá trị 0,1 m ghim trong plan.
  - Plan `p1-v8` giữ nguyên family, split và seed của `p1-v7`. Collector từ chối bản ghi có ngưỡng khác P5.
- **K = 48 giữ nguyên.**
  - Kiểm offline trên trace pilot sau khi bỏ các tick từ lần đầu d ≤ ε_g: K_rule = 37, tức K = 40, với bootstrap 200/200.
  - Researcher chọn giữ 48. Ở K = 48, 99,8% tick vẫn giữ ≥ 99% trọng số.
- **Q3:** không mở task CSM (loại 4% < ngưỡng 20%); theo dõi tỷ lệ guard theo backend trong production.
- **Q4:** giữ FP là thất bại hợp lệ, không đổi ngân sách thời gian.
- **Q5:** không đổi catalog trong v1; 36 case mang nhãn `feasibility_class: UNKNOWN` cũ được ghi vào phần giới hạn.
- **Q6:** pin shapely của preflight D19, notebook và bootstrap Colab đồng bộ về 2.2.0 theo `pyproject.toml`/`uv.lock`.
- **Q7:** chấp nhận ba test D11 đã sửa theo K đã chốt.
- **D19-PARITY sửa** (thay bản chốt 2026-12-08):
  - Train được thu trên nhiều máy: laptop TV1, laptop TV2, Colab TV1, Colab TV2.
  - Ràng buộc duy nhất là mỗi máy một đoạn chỉ số rời nhau, ghi trong `assigned.json` (v1, thay bằng v2 ngày 2026-12-10) (cấu hình: `collection_assignment_v1.yaml` (v1, thay bằng v2 ngày 2026-12-10)).
  - Mỗi episode ghi `machine_id`. Store từ chối family trùng hoặc family của máy khác.
  - Eval (`val_id`, `test_id`, `test_ood`) chỉ thu trên laptop TV1.
  - Mốc 5k train + 2.000 eval:

    | Máy | Phần thu | Chỉ số plan |
    | --- | --- | --- |
    | Laptop TV1 | Eval | 1–2000 |
    | Colab TV1 | Train 1–600, 2001–2900 | 2001–2600, 4001–4900 |
    | Colab TV2 | Train 601–1200, 2901–3800 | 2601–3200, 4901–5800 |
    | Laptop TV2 | Train 1201–2000, 3801–5000 | 3201–4000, 5801–7000 |
- **D19 sửa lần 2 · 2026-12-10 (thay phần gán máy ở trên):**
  - Ai thu lô nào không quan trọng; chỉ cần episode không trùng.
  - Mốc 5k + 2.000 eval được chia thành 18 lô chung ([collection_assignment_v2.json](../../configs/dataset/collection_assignment_v2.json)). Mọi người thu được nhận bất kỳ lô nào qua claim có hạn trong `MyDrive/DynamuhSim/collection/claims/`: Colab hạn 1 giờ, tự gia hạn; laptop hạn 72 giờ, upload tệp claim.
  - Store giữ một bản COMPLETED cho mỗi family và từ chối bản thứ hai.
  - Mỗi episode ghi tên người thu và runtime.
  - Bỏ ràng buộc eval chỉ ở laptop TV1, bỏ khóa runtime theo máy.
- **Lưu trữ (không dùng rclone):**
  - Laptop thu theo lô 400 family. Mỗi lô xong được đóng gói thành `runs/collection/outbox/<lô>.tar` kèm `.sha256`, rồi thu tiếp lô sau.
  - Researcher tự upload tệp tar lên Drive.
  - `collect confirm-uploaded <lô> --sha256 <sha>` kiểm SHA của tệp đã upload rồi mới xóa bản local.
  - Ổ còn dưới 20 GB trống thì tạm dừng thu.
  - Colab ghép tar bằng `collect import-batch` vào `MyDrive/DynamuhSim/collection/`.
- **Worker:** `collect --workers` tối đa 12 (Local) / 11 (Colab). Mỗi checkpoint chỉ verify đoạn chỉ số vừa thu (`verify --range`, `merge --range`).

### D19 — Local–Colab Runtime Compatibility

**D19-PARITY · Chốt 2026-12-08.** Mỗi split được thu từ đúng một nền tảng đã khóa trước lần thu đầu tiên. Bản ghi episode và manifest phải có dấu nền tảng. Kết quả parity 12 trial Local–Colab dùng để chẩn đoán, kể cả khi hai nền tảng có khác biệt. Với cổng tương thích runtime, xem D19-EXEC.

- **Mốc chặn:** Đợt 4 (`TASK 09.11C` / trước khi thu dữ liệu trên Colab Pro).

- **Hiện trạng:** Cổng Local đã đạt `PASS_LOCAL` ([TASK_09_00E_REPORT.md](../reports/dataset/TASK_09_00E_REPORT.md), exact parity 10/10 giữa EGL và OSMesa). Cổng Colab hiện là **`NOT_EXECUTED_ON_COLAB`**, chặn trực tiếp [TASK_09_11C.md](../tasks/dataset/TASK_09_11C.md) và mọi đợt thu trên Colab Pro + Google Drive.
- **Yêu cầu binary & ABI cho D19-EXEC (từ 08F):**
  - Nền tảng `Linux x86_64`, `CPython 3.12.3`, `uv == 0.13.7`, `mujoco == 4.0.0`, `numpy == 2.5.4`, `shapely == 2.1.2`.
  - `jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl`: SHA-256 `76997cc89c2cbfd44fb7279925cfa2ac884a06802b14bd2c3f1bed8d8eebd94c` (cần tối đa `GLIBC_2.35`, `GLIBCXX_3.4.32`).
  - `pyrvo2-cp312-installed.tar.gz`: SHA-256 `9a14d2c641249502e056ddee80494acd77e63cdb9ac0443a4e0af6ab800f9617` (cần tối đa `GLIBCXX_3.4.29`).
- Qualification hình học và dry-run của D-WORLD dùng `shapely == 2.2.0` theo môi trường đã ghim trong [notebook Colab](../../scripts/colab/d_env_colab.ipynb).
- **Quy trình researcher cần chạy trên Colab Pro** (tối thiểu 1 CPU VM và 1 GPU VM có mount Google Drive thật):
  - *Cell 1 (Python):*
    ```python
    from google.colab import drive
    drive.mount("/content/drive")
    ```
  - *Cell 2 (`%%bash` — kiểm tra OS, ABI, GPU và Drive):*
    ```bash
    set -euo pipefail
    uname -a
    ldd --version | head -n 1
    strings /usr/lib/x86_64-linux-gnu/libstdc++.so.6 | grep -E 'GLIBCXX_3\.4\.(29|32)' || true
    nvidia-smi || echo "CPU_ONLY_VM"
    df -h /content /content/drive
    ```
  - *Cell 3 (`%%bash` — cài venv `cp312`, kiểm SHA-256 và chạy `preflight_dataset_runtime.py`):*
    ```bash
    set -euo pipefail
    unset PYTHONPATH DISPLAY WAYLAND_DISPLAY
    cd /content/DynamuhSim
    expected="<COMMIT_SHA_DA_CHECKOUT_TREN_COLAB>"
    storage="/content/drive/MyDrive/DynamuhSim"
    local_bundle="<TEN_FILE_BUNDLE_LOCAL>.tar.gz"
    inputs="$storage/native-inputs"
    work=$(mktemp -d /content/dynamuhsim_preflight.XXXXXX)
    venv="$work/venv"

    test "$(git rev-parse HEAD)" = "$expected"
    test -f scripts/diagnostics/preflight_dataset_runtime.py
    mountpoint -q /content/drive
    mkdir -p "$storage/preflight-results"

    cp "$inputs/jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl" "$work/"
    cp "$inputs/pyrvo2-cp312-installed.tar.gz" "$work/"
    cp "$inputs/$local_bundle" "$inputs/$local_bundle.sha256" "$work/"
    cd "$work"
    sha256sum --check <<'SUMS'
    76997cc89c2cbfd44fb7279925cfa2ac884a06802b14bd2c3f1bed8d8eebd94c  jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl
    9a14d2c641249502e056ddee80494acd77e63cdb9ac0443a4e0af6ab800f9617  pyrvo2-cp312-installed.tar.gz
    SUMS
    sha256sum --check "$local_bundle.sha256"
    mkdir local-reference
    tar -xzf "$local_bundle" -C local-reference manifest.json parity_traces.json

    python3 -m venv "$work/tools"
    "$work/tools/bin/python" -m pip install 'uv==0.13.7'
    uv="$work/tools/bin/uv"
    "$uv" venv --seed --python 3.12.3 "$venv"
    cd /content/DynamuhSim
    UV_PROJECT_ENVIRONMENT="$venv" "$uv" sync --locked --inexact --extra dev --extra sim --python "$venv/bin/python"
    "$venv/bin/python" -m pip install 'shapely==2.1.2' 'Deprecated==1.2.18' 'wrapt==1.17.3'
    "$venv/bin/python" -m pip install --no-deps --no-index "$work/jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl"
    site=$("$venv/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
    tar -xzf "$work/pyrvo2-cp312-installed.tar.gz" -C "$site"
    "$venv/bin/python" -m pip check

    "$venv/bin/python" scripts/diagnostics/preflight_dataset_runtime.py \
      --platform colab --expected-commit "$expected" --scratch-dir "$work" \
      --publish-dir "$storage/preflight-results" --local-reference "$work/local-reference"
    ```
- **Artifact cần nộp lại:** `task_09_00e_*.tar.gz`, `task_09_00e_*.tar.gz.sha256` (gồm `manifest.json`, `parity_traces.json`, `pytest.xml`, log `gl_egl.*`/`gl_osmesa.*`) và output của Cell 2.
- **Điểm còn mở của D19-EXEC.** Quyết định về profile build riêng cho Colab chờ kết quả preflight nếu image Colab khác ABI hoặc Python.

### 6. Hạng mục hậu kỳ `TASK 09.15` (Sim-to-Real & Đồng bộ DOCX) · Đợt 5

- Khi có rig robot thật: đo lại ngoại chuẩn lắp camera (`D04-MOUNT`), hiệu chuẩn phân bố nhiễu augmentation ngoại tuyến (`D04-CLEAN`, `D05`) và xác nhận có cần thêm mô phỏng motion skew / `latency > 0` cho LiDAR C1M1 hay giữ snapshot tức thời `0 ms`.
- Nếu phát hành đặc tả Word v2 thay thế [PBL6_DATASET_SPECIFICATION.docx](PBL6_DATASET_SPECIFICATION.docx), cập nhật đồng bộ các điểm đã đổi (`D03`, `D04-VGA/RAW/CLEAN`, `D05 C1M1`, `D10 120×120 4-class`, `D12b H=30`, `D14 SC + Soft/Hard`, `D15a` bỏ deadlock, `D15b` PSC/DH_min).

---

## Phụ lục tra cứu nhanh — Các quyết định đã chốt & đồng bộ (không cần xử lý lại)

Mục này chỉ tóm tắt ngắn các quyết định đã phê duyệt và giữ nguyên anchor để không gãy liên kết từ các tài liệu kiến trúc, task và báo cáo.

| ID | Nội dung đã chốt | Tài liệu / cấu hình nguồn |
| --- | --- | --- |
| `D02` | 6 Scenario Cards (`FA/ND/BC/IN/OT/MG`), 6 bề rộng `{0,9; 1,2; 1,5; 1,7; 1,9; 2,1} m`, phân tầng khả thi | [Báo cáo 09.01](../reports/dataset/TASK_09_01_REPORT.md) |
| `D03` | Ngưỡng chạm đích $\varepsilon_g = \sqrt{L^2 + W^2} = 0{,}33154018\text{ m}$ (`d ≤ ε_g`, `schema_version = 4`) | [p5_protocol_v1.yaml](../../configs/evaluation/p5_protocol_v1.yaml) |
| `D04-RAW` & Ablation | Archive raw đa cảm biến lưu đủ 6 stream clean ở nhịp gốc + visibility riêng từng cảm biến; `D04-RAW` (`256×256`), `D07` (`D=6/16`), `D06/D08` (tracks/pointgoal/map/visibility input) và `D16` (Future Depth/Robot Traj) chọn bằng ablation khi train | [ADR-0008](../decisions/ADR-0008-native-rgbd-archive.md) · [EPISODE_SCHEMA.md](../schemas/EPISODE_SCHEMA.md#archive-raw-đa-cảm-biến) |
| `D06` / `D11` | Giữ nhịp native (`2/50/100 ms`) + lưới `10 Hz` (`21/20/30/30`); tách lệnh `requested`/`limited`/`executed` + đủ 21 trường P2.3 | [EPISODE_SCHEMA.md](../schemas/EPISODE_SCHEMA.md) · [Báo cáo 09.08](../reports/dataset/TASK_09_08_REPORT.md) |
| `D12b-HORIZON` | Đồng nhất Prediction Horizon `3,0 s` (`H = 30`, `dt = 0,10 s`) trên cả 6 cấu hình; bỏ hoàn toàn nối dài `20→30` | [ROADMAP.md](../ROADMAP.md) · [test_horizon_consistency.py](../../tests/unit/test_horizon_consistency.py) |
| `D14` | Thay `AC` bằng `SC` (`C = WC + SC + HC`); `v_ref = 0,35 m/s` cố định; Soft `α = 2,0` / Hard `α = 3,0` (`SUCCESS` / `DELAYED_SUCCESS` / `TIMEOUT`) | [p5_protocol_v1.yaml](../../configs/evaluation/p5_protocol_v1.yaml) |
| `D15a` | Bãi bỏ hoàn toàn deadlock; chỉ 3 loại thất bại là `HC`, `WC`/`SC`, `TIMEOUT` | [p5_protocol_v1.yaml](../../configs/evaluation/p5_protocol_v1.yaml) · [p5_dataset.yaml](../../configs/experiments/p5_dataset.yaml) |
| `D15b` | Chuẩn hóa 1 định nghĩa `PSC` đa giác Mecanum (`≥ 0,45 m`, không PASS/FAIL), 1 định nghĩa `DH_min` tâm–tâm, và bộ chỉ số không gian hẹp Kirby–Vega (`ISC`, `PSC_adapt`, `PSC_active`, `PSC_classic_1.2m`, `PII_sec`, `Passing_Speed_mps`, `Min_Surf_Dist_m`) | [p5_protocol_v1.yaml](../../configs/evaluation/p5_protocol_v1.yaml) · [Báo cáo 09.10](../reports/dataset/TASK_09_10_REPORT.md) |
| `D17-MEASURE` & Clean Sim | **Chốt không mô phỏng nhiễu trong lúc thu data simulation** (`noise.enabled=false` cưỡng chế trên mọi cảm biến + kiểm tra trước thu). Đo lại MPPI baseline chặng dài (`IN/BC/OT/MG`) ở `H=30`, cảm biến clean + `D03` (`0,33154018 m`): `4/4 goal_reached`, `0` va chạm, sai số dead-reckoning `2,68–6,30 cm` (thay cho `0,33–0,44 m` dưới trượt giả lập cũ) | [test_mppi_baseline_09_07.py](../../tests/simulation/test_mppi_baseline_09_07.py) · [test_horizon_consistency.py](../../tests/unit/test_horizon_consistency.py) |
| `scripted_noncoop` | Backend người đi thẳng không hợp tác (`0,8 m/s`, không đọc trạng thái robot) tạo mẫu người không nhường đường cho WM; nhãn GT riêng `NC` (ghi trong plan record và `exogenous_human_schedule` của episode); chiếm `20%` số family (`assignment_slots = 3`, chốt `2026-12-04`) | [SCRIPTED_NONCOOP.md](../backends/SCRIPTED_NONCOOP.md) |
| `D20` | Deadline MPPI `45 ms` theo đồng hồ thật **chỉ ghi nhận** khi mô phỏng/thu dữ liệu (`planning_deadline_mode = record_only`): vẫn ghi `planning_time_ms` và `planning_deadline_exceeded` nhưng không phanh, nên tải CPU không đổi được episode cùng seed; `enforce_wall_clock` dành cho robot thật và test độ trễ (chốt `2026-12-05`) | [mppi_baseline_v1.yaml](../../configs/navigation/mppi_baseline_v1.yaml) · [test_mppi_deadline_mode.py](../../tests/unit/test_mppi_deadline_mode.py) |
| `D09` | Target M1 `predicted_human_traj` (`P3.out.01`): `Dh = 4` gồm `(dx, dy, vx, vy)`; `(dx, dy) = p(t_k + k·dt) − p(t_k)` tích lũy từ vị trí người tại anchor, `(vx, vy)` là vận tốc GT; cả hai xoay vào `anchor_robot_base` cố định tại anchor; `k = 1..30`, `dt = 0,10 s` | [m1_targets.py](../../src/narrow_nav/dataset/m1_targets.py) · [gt_primitives_v1.yaml](../../configs/dataset/gt_primitives_v1.yaml) |

### D04 — Depth Camera Profile

Đã chốt và triển khai trọn bộ theo `D04-MOUNT`, `D04-VGA`, `D04-CLEAN` và [ADR-0008](../decisions/ADR-0008-native-rgbd-archive.md). Xem chi tiết cấu hình hiện hành tại [MUJOCO_D435I_DEPTH.md](../MUJOCO_D435I_DEPTH.md).

#### D04-MOUNT — Góc và độ cao camera

Đã chốt ngày `2026-11-29`: tâm quang học Depth cao `0,50 m` tính từ mặt sàn, trục Depth ngẩng lên `+5°` so với phương ngang; pose RGB suy từ ngoại chuẩn D435i và lưu đủ translation + rotation vào metadata episode ([mecanum_robot.yaml](../../configs/robots/mecanum_robot.yaml)).

#### D04-VGA — Độ phân giải và nhịp thu Depth–RGB

Đã chốt ngày `2026-11-29`: Intel RealSense D435i thu đồng thời RGB (`[480,640,3]`, `uint8`) và Depth (`[480,640]`, `uint16` mm + `valid_mask`) ở `640×480` nén lossless (`narrow_nav_rgbd_npz_v2`), mặc định `30 fps`, trễ công bố `40 ms`, chung sample index/timestamp và lưu đủ intrinsics/extrinsics ([d435i_vga.yaml](../../configs/sensors/d435i_vga.yaml) · [full_p22_vga.yaml](../../configs/sensors/full_p22_vga.yaml)).

#### D04-CLEAN — Thu ảnh clean và thêm nhiễu khi huấn luyện

Đã chốt Phương án 3 ngày `2026-12-04`: thu toàn bộ RGB–Depth clean (`d435i_ideal`, không RNG trong capture); nhiễu tổng hợp chỉ áp ngoại tuyến lên bản sao trong pipeline training.

### Cảm biến clean và dead-reckoning

Đã chốt ngày `2026-12-04`: **không mô phỏng nhiễu trong lúc thu data simulation** — toàn bộ cảm biến MuJoCo (RGB–Depth, LiDAR C1M1, IMU, Wheel Encoders) thu clean 100%, không thêm nhiễu cảm biến hay trượt giả lập khi di chuyển/đi tới đích; mọi bộ nạp profile và bộ kiểm định trước thu `validate_pre_collection_horizon_consistency()` đều từ chối `noise.enabled=true`. Nhiễu tổng hợp nếu cần chỉ là augmentation ngoại tuyến lên bản sao khi huấn luyện. Baseline `D17` giữ dead-reckoning từ encoder và gyro native (`mecanum_ekf_odom_clean_v1`); LiDAR phục vụ local costmap/tracker/safety; scan-matching/AMCL là biến thể riêng nếu cần ([05_MUJOCO_RUNTIME.md](../architecture/05_MUJOCO_RUNTIME.md)).

**Kết quả đo lại thực nghiệm `D17-MEASURE` (`2026-12-04`):** Chạy `test_d17_measure_long_route_clean_sensors_and_d03` trên MuJoCo headless (`MUJOCO_GL=egl`, `full_p22` clean, `H = 30`, `dt = 0,10 s`, ngưỡng đích `D03 ε_g = 0,33154018 m`, trên cả `scripted` và `scripted_noncoop`; lưu bằng chứng tại `runs/task_09_07_local/evidence/d17_measure_clean_h30_d03.json`):

| Kịch bản chặng dài | Kết quả (`scripted` & `scripted_noncoop`) | Thời gian (ticks) | Va chạm | `gt_dist_goal` (m) | `ATE RMSE` (m) | `Max odom err` (m) | `Final odom err` (m) | `MPPI P95` (ms) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `IN_crossing` | `goal_reached` | `15,05 s` (`301`) | `0` | `0,3198` | `0,0337` | `0,0472` | `0,0268` | `4,54–4,63` |
| `BC_blind_corner` | `goal_reached` | `16,95 s` (`339`) | `0` | `0,3233` | `0,0295` | `0,0393` | `0,0341` | `4,49–4,58` |
| `OT_following` | `goal_reached` | `14,85 s` (`297`) | `0` | `0,3280` | `0,0393` | `0,0700` | `0,0630` | `4,61–4,86` |
| `MG_small_group` | `goal_reached` | `13,85 s` (`277`) | `0` | `0,3311` | `0,0272` | `0,0584` | `0,0583` | `4,78–4,81` |

So với số liệu lịch sử (`0,33–0,44 m` dưới trượt encoder giả lập `2–5%` và ngưỡng cũ `0,30 m`), cấu hình clean + `D03` giảm sai số dead-reckoning xuống còn **`2,68–6,30 cm`** (ATE RMSE `2,72–3,93 cm`), đạt **`8/8 goal_reached`** với **`0` va chạm** và `P95 ≤ 4,86 ms` (`< 45 ms`). *(Ghi chú phạm vi: lượt chạy trong `.venv` Local dùng `scripted` và `scripted_noncoop`; đối chiếu thêm với `orca`/JuPedSim chạy qua `test_t07` trên môi trường native có wheel `pyrvo2`/`jupedsim`.)*

### D20 — Deadline MPPI chỉ ghi nhận khi mô phỏng

Researcher chốt ngày `2026-12-05` và đã triển khai. Mỗi chu kỳ MPPI có ngưỡng `max_planning_time_ms = 45 ms` đo bằng đồng hồ thật của máy (`perf_counter`). Trước đây khi vượt ngưỡng, controller phanh (`planning_deadline_exceeded`). Vì thời gian thật phụ thuộc tải CPU, cùng một seed có thể cho episode khác nhau: dưới tải nhân tạo 16 tiến trình, `30/123` chu kỳ vượt `45 ms` và parity tiền tố branch family (`T02`/`T10`) bị vỡ.

| Chế độ (`safety.planning_deadline_mode`) | Khi vượt `45 ms` | Dùng cho |
| --- | --- | --- |
| `record_only` (mặc định repo) | Ghi `planning_time_ms`, `planning_deadline_exceeded = true`; lệnh và tensor plan không đổi | Mô phỏng, thu dữ liệu, branch family |
| `enforce_wall_clock` | Phanh, `planning_status = fallback`, lý do `planning_deadline_exceeded` | Robot thật, test độ trễ |

- **Cổng kiểm tra:** `execute_branch_family` và `validate_pre_collection_horizon_consistency()` từ chối `enforce_wall_clock`.
- **Bằng chứng:** dưới cùng tải 16 tiến trình, `T02` ghi `25/123` chu kỳ vượt ngưỡng và `T10` ghi `64/364`, cả hai `0` lần phanh và replay khớp bit. [test_mppi_deadline_mode.py](../../tests/unit/test_mppi_deadline_mode.py) giả lập máy chậm bằng đồng hồ giả và kiểm plan `record_only` trùng từng bit với plan trên máy nhanh.
- **Báo cáo:** tỷ lệ `planning_deadline_exceeded` trong trace cho biết máy thu có đủ nhanh cho chạy thời gian thực hay không; con số này không ảnh hưởng nhãn.

### D09 — M1 Human Trajectory Target

Researcher chốt ngày `2026-12-04` và đã triển khai. Tại anchor `t_k`, model nhìn lịch sử `[t_k − 2 s, t_k]` (chỉ là input) và dự đoán `k = 1..30` bước, `dt = 0,10 s`. Nhãn mỗi bước, cho mỗi người, là 4 giá trị:

| Cột | Công thức | Ý nghĩa |
| --- | --- | --- |
| `dx_m`, `dy_m` | `R(ψ_k)ᵀ · (p(t_k + k·dt) − p(t_k))` | Người cách chỗ đứng lúc anchor bao xa (tích lũy, không phải từng bước) |
| `vx_mps`, `vy_mps` | `R(ψ_k)ᵀ · v(t_k + k·dt)` | Vận tốc GT của người tại bước `k` |

`ψ_k` là yaw robot tại anchor, nên hệ `anchor_robot_base` đứng yên suốt cửa sổ và nhãn chỉ mô tả chuyển động của người, không lẫn chuyển động robot. Một ô chỉ hợp lệ khi người có mặt tại anchor, có mặt tại bước `k` và bước `k` trước terminal; ô không hợp lệ là `NaN` và không bịa sau terminal. ADE/FDE tính trực tiếp trên `(dx, dy)`.

- **Triển khai:** `build_m1_human_trajectory_target` trong [m1_targets.py](../../src/narrow_nav/dataset/m1_targets.py); mỗi nhánh của [action_branching.py](../../src/narrow_nav/dataset/action_branching.py) ghi `future_10hz.m1_human_trajectory_target` (`values [30, N_max, 4]`, `mask [30, N_max]`) cùng `anchor_robot_pose_world` và `anchor_human_states_world`; `build_action_conditioned_label_record` chuyển tiếp nhãn này và từ chối bản ghi thiếu nhãn.
- **Cấu hình và cổng kiểm tra:** khối `m1_target` trong [gt_primitives_v1.yaml](../../configs/dataset/gt_primitives_v1.yaml) (`target_id = m1_cumulative_delta_vel_v1`); `load_gt_primitives_config` và `validate_pre_collection_horizon_consistency` từ chối mọi cấu hình lệch `D09` hoặc lệch horizon `H = 30`.
- **Kiểm thử:** [test_m1_targets_unit.py](../../tests/dataset/test_m1_targets_unit.py) (`11` test) và `T11` native MuJoCo trong [test_action_branching_09_09.py](../../tests/simulation/test_action_branching_09_09.py); `T10` replay kiểm thêm nhãn M1 bit-exact.

### D05 — LiDAR Simulation Profile

Đã chốt và triển khai: **SLAMTEC RPLIDAR C1M1** (`500` tia @ `10 Hz`, bước `0,72°`, dải `0,05–8,0 m`, vỏ `55,6×55,6×41,3 mm`), thu clean (`latency = 0 ms`, snapshot tức thời) và bật che khuất cơ khí thật của 4 trụ camera `Ø4 mm` (`12/500 = 2,40%` tia bị mask thành vùng mù) ([d435i_lidar_p22.yaml](../../configs/sensors/d435i_lidar_p22.yaml) · [05_MUJOCO_RUNTIME.md](../architecture/05_MUJOCO_RUNTIME.md#lidar-2d-rplidar-c1m1)).

### D10 — M2 Future BEV Occupancy

Đã chốt và triển khai: lưới **`6,0 × 6,0 m`**, **`120 × 120`**, **`0,05 m/ô`** (`5 cm/ô`), hệ quy chiếu cố định `anchor_robot_base`, 4 lớp `multiclass_uint8` (`0 = free`, `1 = wall` gồm ngoài sàn, `2 = static_obstacle`, `3 = human`) kèm `gt_bev_class_channels [4, 120, 120]` ([gt_primitives_v1.yaml](../../configs/dataset/gt_primitives_v1.yaml)).

### D13 — Step–Slide–Rotate

Đã chốt định hướng và triển khai Local: World Model dùng Depth + RGB + tín hiệu tư thế/xoay vai (LiDAR cho MPPI); chế độ `simulation.human_collider_mode=articulated` (13 collider gắn xương) + `quaternius` đã mở vòng kín `step_slide_rotate` (`±90°`) cho `H1`/`H2` (`40/48` tổ hợp; giữ `fixed_cylinder` `32/48` tương thích ngược) ([cooperation_v1.yaml](../../configs/dataset/cooperation_v1.yaml) · [Báo cáo 09.02R](../reports/dataset/TASK_09_02R_REPORT.md)). Phần chọn mặc định production và clip animation theo dõi ở mục `D13-PROD` phía trên.
