# D-ENV: môi trường đa dạng, đúng vật lý, luôn có lời giải

Quyết định researcher ngày `2026-12-06`, thay `B1`–`B2` của addendum trước ([sổ quyết định, mục 3b](../../research/RESEARCHER_DECISION_REGISTER.md#3b-đợt-cuối-trước-pilot-b0b5-và-d-env--quyết-định-researcher-2026-12-06)). Làm theo thứ tự `E0` → `E7`; mỗi bước có test riêng và một commit, không push. Hai phản hồi ngày `2026-12-07` thay một phần: buổi sáng (A1–A4, B1–B6, C0–C13, [mục dưới](#phản-hồi-researcher-2026-12-07)), buổi chiều là **bản chốt**: không chọn mẫu theo kết quả MPPI, bỏ E5 ([mục dưới](#bản-chốt-2026-12-07-chiều-không-chọn-mẫu-theo-mppi)).

**Trạng thái:** `catalog `data/catalogs/p1/v1` đã qualify (commit `ef3b3076`, `catalog_sha256 192bb9eb…`, MANIFEST sạch); dry-run 1 episode mỗi ô OS xong (12/12). Chờ Colab: kiểm tương đương C0 trên Colab, parity Local–Colab 12 trial, dry-run toàn catalog, pytest toàn bộ. Chưa bắt đầu 09.11`

## Tóm tắt số liệu

| Hạng mục | Kết quả |
| --- | --- |
| Case hành lang trước → sau | `49` → `40` (loại `9`: `5` × `corridor_below_multi_min`, `4` × `no_witness`) |
| Case OS | `47` (4 mẫu × 3 phòng × 4 ứng viên có lời giải đầu tiên theo hash, không chọn theo MPPI; `os_converge_10x12_t002` bị loại `all_backends_excluded` sau replay) |
| Catalog `p1/v1` | `87` case, mọi case có witness kiểm lại chính xác và đã replay native trên mọi backend; `40` cặp (case, backend) bị loại |
| Loại witness (hành lang) | temporal `26`, spatial `14` |
| Loại witness (OS) | gap `32`, temporal `15`; khoảng cách nhỏ nhất `0,0600 m` |
| Nới hành lang | E2: `4` case; E3.2: `0` case. `6` case vượt guard (không δ nào đạt cho mọi backend) giữ δ witness + cờ `guard_limit` (B1) |
| Cờ `guard_limit` | `41` case (`6` hành lang theo sweep E3.2, `35` OS theo replay) |
| NC (scripted_noncoop v2) | `78/87` case cho phép NC (BC `5/5`); `30` người đi đường tham chiếu gấp (BC + OS có cột); `8` case OS mất NC vì replay NC trượt |
| Thẻ độ phức tạp (trước thu) | easy `30`, medium `33`, hard `24` (điểm `1–5` trên thang `0–8`) |
| Tham số JuPedSim | AVM `wall_buffer_distance` giữ `0,10`; CSM `range_geometry_repulsion` `0,02 → 0,04` (`config_version: 2`); SFM `force_distance` giữ `0,08` |
| `mppi_hard` (nhãn sau thu) trên dry-run 1 episode mỗi ô OS | `7/12 (OS_CONVERGE 3/3, DISPERSE 2/3, PARALLEL 2/3, SPLIT 0/3; tier hard 4/6, medium 3/6)` |
| Anchor `stall_onset` trên dry-run | `dry-run OS: `2` anchor trên `2/12` episode (OS_CONVERGE 8×10 và 10×12, stall thật 9,6 s và 11,3 s); toàn catalog: notebook cell 8` |

## E0. Đại lượng dùng chung

Mọi đại lượng đọc từ hồ sơ hoặc config, ghi vào catalog (`env_quantities`) và vào từng case (`env_rules`). Code: [env_rules.py](../../../src/narrow_nav/dataset/env_rules.py).

| Đại lượng | Nguồn | Giá trị |
| --- | --- | --- |
| `hw(c)` walk | [d13_articulated_v4.yaml](../../../configs/dataset/d13_articulated_v4.yaml) `half_extent_by_character_m` | nam `0,35539`, nữ `0,30821` m |
| Nhân vật của người thứ k | hồ sơ v4 `character_assignment` = `world_builder.CHARACTER_CYCLE` | k chẵn nam, k lẻ nữ (human_01 nam) |
| `d_robot` | `configs/robots/mecanum_robot.yaml` `radius_m` × 2 | `0,36` m |
| `m` | `p1_provisional.yaml` `planning_margin_m` | `0,05` m |
| Hành động witness | `mppi_baseline_v1.yaml` `motion_limits` | `vx ∈ [0; 0,60]`, `|vy| ≤ 0,45`, `|v| ≤ 0,60`, `|ω| ≤ 1,80`, `1,5 m/s²`, `3,0 rad/s²`, không lùi |
| Ngân sách Soft | `p5_protocol_v1.yaml` (D14) | `α = 2,0`, `v_ref = 0,35 m/s` (= `timeout_s` của case) |
| Ngưỡng tới đích | `p5_protocol_v1.yaml` (D03) | `0,33154 m` |

Hồ sơ D13 tăng lên **v4**: thêm bề rộng theo nhân vật và chu kỳ gán nhân vật (bộ nạp kiểm max theo nhân vật bằng envelope clip và chu kỳ khớp code). Vật lý không đổi. Test: [test_d_env_e0.py](../../../tests/dataset/test_d_env_e0.py) (`6 passed`, gồm fixture đổi `hw` thì kết quả đổi theo).

## E1. Bố trí người trong hành lang

`W_multi_min` của mỗi case tính trên những người **cùng lúc chung một mặt cắt** theo quỹ đạo danh định (thân phủ `[s − hw, s + hw]` dọc trục robot), với nhân vật thật của case.

| Case | Người chung mặt cắt | `W_multi_min` | Kết quả |
| --- | --- | ---: | --- |
| `fa_head_on_w090` | human_01 (2 người đi nối đuôi, không chung mặt cắt) | `1,2208` | `0,90 <` → còn 1 người (bỏ human_02) |
| `mg_small_group_w090…w190` | human_01 + human_03 (hai nam, ngược chiều) | `1,9816` | loại có phiên bản `corridor_below_multi_min` |
| `mg_small_group_w210` | human_01 + human_03 | `1,9816` | giữ 5 người; làn ngược chiều cách `1,389 m ≥ hw + hw + m` |

Luật làn D13-A giữ nguyên. Code `B1` (MG hẹp cùng chiều, `S_pair`) đã gỡ. Plan từ chối catalog có > 1 người dưới `W_multi_min` (`validate_catalog_env_rules`). Test: [test_d_env_e1.py](../../../tests/dataset/test_d_env_e1.py) (`4 passed`, gồm hồ sơ hw hẹp hơn mở thêm ô MG).

## E2. Bảo đảm có lời giải

[solvability.py](../../../src/narrow_nav/dataset/solvability.py):

- **Tìm kiếm** A* có trọng số trên lưới không-thời gian `0,05 m × 0,1 s`. Vị trí liên tục; ô lưới chỉ để khử trùng lặp (trạng thái đang chạy gộp theo khung 1 s, trạng thái đứng yên giữ thời điểm chính xác). Vận tốc đổi tối đa `a·dt = 0,15 m/s` mỗi bước. Có macro đứng chờ `0,5–8 s`.
- **Kiểm lại chính xác** witness tìm được ở 10 bước con mỗi bước: giới hạn hành động, ngân sách, tới đích, khoảng cách `≥ m` tới tường và tới thân quét (`hw + jitter`) của mọi người.
- **Tính đúng đắn:** witness trả về luôn đúng; không tìm thấy (`UNKNOWN`) không có nghĩa là không tồn tại. Cả `UNKNOWN` và `INFEASIBLE` đều bị loại.
- **E2.4:**
  - Mọi người phải rời vùng tương tác trước `timeout_soft − thời gian đi tự do`.
  - Người đứng yên quá 5 s trong vùng thì phải để lối đi liên thông. Kiểm bằng witness, với người đó coi là vật cản tĩnh.
- **NC (v2, A2 `2026-12-07`):** đi đường tham chiếu tránh tường của case (thẳng khi đoạn spawn → goal nằm trong miền co D13-A, gấp quanh góc / cột khi không). Case không có witness NC được đánh dấu `noncooperative_allowed: false`, và plan không gán NC cho case đó.
- **Sửa theo thứ tự:**
  1. Dời spawn dọc tuyến `−0,5 / +0,5 / −0,25 m`.
  2. Nới `δ = 0,05 / 0,10 / 0,15 m`, mỗi mức lại thử dời spawn.
  3. Loại `no_witness`.

| Case | Kết quả |
| --- | --- |
| `fa_head_on_w090`, `bc_blind_corner_w090`, `ot_robot_overtaking_w090`, `ot_pedestrian_overtaking_w090` | `no_witness` (16 lần thử) |
| `fa_head_on_w120`, `ot_pedestrian_overtaking_w120` | `δ = 0,05` |
| `bc_blind_corner_w120`, `ot_robot_overtaking_w120` | `δ = 0,15` |
| Còn lại | witness tại bề rộng danh định, không dời spawn |

Khoảng cách nhỏ nhất của witness hành lang là `0,0600 m` (`≥ m`). Plan từ chối catalog có witness không kiểm lại được. Test: [test_d_env_e2.py](../../../tests/dataset/test_d_env_e2.py) (`11 passed`: spatial / temporal / gap dựng sẵn; robot kẹt giữa hành lang hẹp đối đầu NC → không witness; có vùng chờ ngoài thân quét → temporal; người đứng chắn vĩnh viễn → loại; verifier từ chối `vx < 0`).

## E3. JuPedSim: hiệu chỉnh và nới hành lang

Harness: `d13_articulated_readiness.py walltune` / `p1sweep`, chạy trên catalog v4 + E1/E2 (40 case hành lang). Harness dùng người articulated (hồ sơ v4) và robot chạy twist cố định `0,35 m/s` (không MPPI), dài 400 tick (20 s). Bằng chứng nằm trong `runs/d_env_e3/`.

**Tiêu chí (ii)** "không mất khả năng tới đích" được hiểu là: người đã tới đích ở baseline thì vẫn phải tới đích (sai số `goal_tolerance + 0,05 m`) trong 20 s, và trung vị quãng đường người đi được giảm ≤ 10%.

**Run lỗi.** 11–13 run lỗi ở mọi giá trị có chung nguyên nhân `synchronization footprint intersects geometry`: robot chạy thẳng đâm vào tường ở các khúc rẽ (BC, ND, IN). Đây là giới hạn của harness, không phải lỗi backend, và số lỗi giống nhau giữa các giá trị.

| Backend | Baseline (chặn / lỗi) | Kết quả sweep | Chọn |
| --- | --- | --- | --- |
| AVM `wall_buffer_distance` | `0,10`: `0` / 12 | baseline đã đạt (i)–(iii) | **`0,10` (giữ)** |
| CSM `range_geometry_repulsion` | `0,02`: `12.011` / 13 | `0,04`: `5.851` (−51,3%), không mất đích, lỗi 13; (iv) 09.02 T01–T08, T10 + unit `15 passed` | **`0,04`**, `config_version: 2` |
| SFM `force_distance` | `0,08`: `628` / 12 | mọi giá trị `0,10–0,40` làm người mất đích (vd. `0,12`: 262 chặn nhưng mất đích ở FA w150, IN w170, MG w210) | **`0,08` (giữ)**: chỉ baseline đạt (ii)–(iv). SFM không đổi nên `d18_sfm_stability` không có lỗi mới |

Hồ sơ D13 không ghim tham số backend, nên không cần tăng version vì E3 (bản v4 là do E0).

**E3.2 — nới hành lang theo guard.** Chạy p1sweep trên 4 backend với tham số đã chọn. Sáu case có một người bị chặn ≥ 250 substep ở bề rộng catalog. Tôi thử `δ = 0,05 / 0,10 / 0,15` cho riêng các case này ([d_env_widening.py](../../../scripts/diagnostics/d_env_widening.py), `runs/d_env_e3/widening_decision.json`). Luật chọn: δ nhỏ nhất mà mọi backend đo được ở bề rộng catalog cũng đo được và giữ mọi người dưới 250.

| Case | Max substep/người ở bề rộng catalog | δ = 0,05 / 0,10 / 0,15 | Quyết định |
| --- | --- | --- | --- |
| `fa_head_on_w120` (E2 đã nới 0,05) | CSM 889 | CSM 889 / 752 / 563 | δ giữ, guard QA |
| `in_crossing_w090` | CSM 303 | AVM 445, CSM 313 / AVM, CSM không chạy được / như trên | δ giữ, guard QA |
| `in_crossing_w120` | ORCA 338 | ORCA 245 / 28 / 57, nhưng AVM (đo được ở catalog) không chạy được khi nới | δ giữ, guard QA |
| `mg_small_group_w210` | CSM 367 | CSM 349 / 6.847 / 310 | δ giữ, guard QA |
| `nd_doorway_centerline_counterexample_w090` | CSM 463 | CSM 538 / 465 / 545 | δ giữ, guard QA |
| `ot_pedestrian_overtaking_w120` (E2 đã nới 0,05) | CSM 2.981 | CSM 2.981 / 2.748 / 592 | δ giữ, guard QA |

Không δ nào đạt cho mọi backend, nên `width_delta_overrides_m` để rỗng. Các episode này sẽ do luật guard QA xử lý: `≥ 250` thì loại và bù từ pool dự phòng; tầng nào bị loại quá 20% thì mở task root-cause. Phát hiện trong quá trình làm: bề rộng đã nới từng làm mất roster MG (đếm người theo `index(width)`). Đã sửa: danh sách người theo bề rộng danh định, hình học theo bề rộng thực. Test: [test_d_env_e3.py](../../../tests/dataset/test_d_env_e3.py) (`3 passed`: δ đúng, ID và tầng theo bề rộng danh định, E1/E2 tính lại ở bề rộng thực, luật chọn δ chặt).

## E4. Card OS

- **Phòng:** `{6×8; 8×10; 10×12} m` (layout corridor cỡ phòng), 0–2 cột trụ `Ø0,4 m`. Cột là `Circle` trong `WorldCollision`, MuJoCo `cylinder` tên `pillar_*` (GT xếp loại SC). LiDAR, ORCA, polygon walkable và JuPedSim dùng chung một hình học. Cột theo hash, cách start/goal robot ít nhất `r + m + 0,3 m`.
- **Robot:** start/goal ở hai cạnh ngắn, cách tường `≥ 1,0 m`, khoảng cách thẳng `≥ 5 m`.
- **Mẫu:** [open_space.py](../../../src/narrow_nav/dataset/open_space.py), tham số trong `p1_provisional.yaml` `d_env.open_space`, rút theo hash `(mẫu, phòng, trial)` và ghi vào `os_parameters` của case.
- **Chọn case:** mỗi ô lấy `4` ứng viên có lời giải đầu tiên theo thứ tự trial (hash), không xét kết quả MPPI (bản chốt `2026-12-07` chiều).
- **Lịch trình tuyến** (waypoint, giờ khởi hành, dừng tụm) cài trong lớp hợp tác `CooperationController.route_legs`, nên áp cho ORCA và JuPedSim. NC đi đường tham chiếu tránh tường/cột tới goal, bỏ qua lịch trình tuyến (đúng định nghĩa NC, witness NC tính theo đó).
- **Mọi case OS qua E2.** `1/48` case không có witness NC, nên chỉ cấm NC cho case đó.

| Ô (mẫu × phòng) | Trial được lấy | Số người | Trial bị từ chối trước đó | Tier |
| --- | --- | --- | ---: | --- |
| `OS_CONVERGE` 6×8 | 0, 1, 2, 3 | 4, 3, 4, 3 | 0 | 3 medium, 1 easy |
| `OS_CONVERGE` 8×10 | 0, 1, 2, 3 | 4, 3, 3, 5 | 0 | 2 hard, 2 medium |
| `OS_CONVERGE` 10×12 | 0, 1, 2, 3 | 4, 3, 3, 3 | 0 | 3 medium, 1 hard |
| `OS_DISPERSE` 6×8 | 2, 3, 4, 5 | 5, 5, 3, 4 | 2 | 2 hard, 2 medium |
| `OS_DISPERSE` 8×10 | 0, 1, 2, 4 | 5, 3, 5, 3 | 1 | 2 medium, 1 hard, 1 easy |
| `OS_DISPERSE` 10×12 | 0, 1, 2, 3 | 4, 5, 3, 5 | 0 | 3 hard, 1 medium |
| `OS_PARALLEL` 6×8 | 0, 1, 2, 3 | 5, 4, 5, 5 | 0 | 2 medium, 1 hard, 1 easy |
| `OS_PARALLEL` 8×10 | 0, 2, 5, 6 | 4, 5, 4, 5 | 3 | 3 medium, 1 hard |
| `OS_PARALLEL` 10×12 | 0, 1, 3, 4 | 4, 5, 5, 5 | 1 | 2 medium, 2 hard |
| `OS_SPLIT` 6×8 | 0, 2, 4, 6 | 4, 3, 3, 2 | 3 | 2 medium, 1 hard, 1 easy |
| `OS_SPLIT` 8×10 | 0, 1, 2, 3 | 3, 2, 4, 4 | 0 | 3 hard, 1 medium |
| `OS_SPLIT` 10×12 | 0, 1, 2, 3 | 3, 4, 3, 2 | 0 | 3 hard, 1 medium |

Trial bị từ chối là ứng viên phạm luật cứng của E4 (khoảng cách làn tới tường/cột, ...) hoặc không có witness; bản ghi `open_space_rejected_trials` của catalog ghi lý do. `47/48` case OS cho phép NC.

Test: [test_d_env_e4.py](../../../tests/dataset/test_d_env_e4.py) (`8 passed`: tất định theo hash, tham số trong khoảng, khoảng cách nhóm, đủ 12 ô có witness 100%, native: người đứng chờ đến giờ khởi hành rồi đi).

## E5. Sàng MPPI cho OS

**Đã bỏ (bản chốt researcher `2026-12-07` chiều).** Sàng MPPI để chọn case OS (cài ở `1ba97395`, nâng 3 seed ở `13424a05`) không còn trong pipeline: theo thông lệ của Waymo Open Motion, nuPlan, Argoverse 2 và SONG, dữ liệu không được chọn theo kết quả của planner sẽ được đánh giá. Mã phát hiện 4 tiêu chí của công cụ sàng giữ lại thành **bộ gán nhãn sau thu** `mppi_hard` ([outcome_labels.py](../../../src/narrow_nav/dataset/outcome_labels.py)), xem [bản chốt](#bản-chốt-2026-12-07-chiều-không-chọn-mẫu-theo-mppi). `release_scope_v3` (câu "card OS được chọn có chủ đích…") được thay bằng `release_scope_v4`. Không có bản ghi sàng nào được tạo.

## E6. Anchor khi MPPI kẹt

[action_branching_v3.yaml](../../../configs/dataset/action_branching_v3.yaml) (`schema_version 3`) thêm `anchor_policy.stall`; bản hiện hành là [action_branching_v4.yaml](../../../configs/dataset/action_branching_v4.yaml) (B6: chỉ tính stall sau khi robot đi `≥ 0,5 m`, cờ `branch_near_duplicate`).

- **Phát hiện:** tốc độ robot trên lưới 10 Hz bằng dịch chuyển trong 100 ms trước đó. Kẹt là `< 0,05 m/s` trên 10 mốc liên tiếp (1,0 s) khi chưa tới đích. Anchor đặt tại mốc vừa đủ 1,0 s.
- **Mỗi đoạn kẹt một anchor:** anchor mới chỉ có sau `≥ 2 s` robot di chuyển lại.
- **Gộp:** cùng danh sách ứng viên với anchor tiếp cận, nên anchor `< 1 s` sau anchor đầu của một sự kiện sẽ gộp vào sự kiện đó (giữ anchor sớm hơn, không nối chuỗi).
- **Số anchor:** sự kiện chỉ gồm stall có một anchor (không có late). Sự kiện có người tiếp cận giữ anchor late `+1 s`.
- **K = 4 nhánh** như D12b-MIX.
- **Bản v2** cho kết quả y hệt như trước.

Test: [test_d_env_e6_stall.py](../../../tests/unit/test_d_env_e6_stall.py) (`6 passed`) và native [test_d_env_e6_stall_native.py](../../../tests/simulation/test_d_env_e6_stall_native.py) (`2 passed`). Trong test native, `in_crossing_w120` (ORCA H3) cho anchor stall thật tại 4,2 s; họ K = 4 nhánh và replay khớp từng bit.

## E7. Plan `p1-v3`, split, quota

[d18_splits_qa_v2.yaml](../../../configs/dataset/d18_splits_qa_v2.yaml) → plan `p1-v3` ([splits.py](../../../src/narrow_nav/dataset/splits.py)):

- **Card ID:** FA, ND, BC, OT, MG, OS. Mỗi card nhận `1/6` của mọi lớp ID.
- **Ô trong card:** chia đều phần của card. Ô bị loại tự dồn phần của nó cho các ô còn lại của card (FA: 5 ô × `1/30`; MG: 1 ô × `1/6`).
- **Ô OS:** phòng × mẫu (12 ô).
- **Giữ nguyên:** OOD card IN, OOD backend SFM, NC 20%.
- **Báo cáo:** card mất hết ô được ghi ở `cards_without_cells` (hiện rỗng).
- **p1-v2:** không đổi.

Test: [test_d_env_e7.py](../../../tests/dataset/test_d_env_e7.py) (`7 passed`):
- Không rò split.
- Tỷ lệ card `1/6` chính xác, NC 20% ±1% ở mọi mốc lồng nhau.
- Ô bị loại dồn quota đúng; NC chỉ gán cho case có witness NC.
- Card mất hết ô được báo cáo.
- p1-v2 không đổi.

Catalog production: ``data/catalogs/p1/v1` (`catalog_sha256 192bb9eb…`, commit `ef3b3076`), xem [mục replay và catalog](#replay-witness-toàn-catalog-b2b4b5-và-catalog-p1v1)`.

## Phản hồi researcher 2026-12-07

Bản thay thế toàn bộ: `A1`–`A4` chốt quyết định, `B1`–`B6` đối chiếu bản vá D-ENV (chặn trước khi sàng và dựng bundle), `C0`–`C13` bản Colab tăng tốc.

### A2. NC ở BC theo đường tham chiếu

[nc_paths.py](../../../src/narrow_nav/dataset/nc_paths.py), backend [scripted_noncoop.py](../../../src/narrow_nav/humans/scripted_noncoop.py) `backend_version 2`, cấu hình `path_following: reference_path_carrot_v1`, nhãn GT `scripted_noncoop_v2:NC:reference_path`.

- **Đường tham chiếu:** đường ngắn nhất (A* visibility graph của 09.01) từ spawn tới goal trong miền tự do co theo luật D13-A (`lane_from_wall = r + biên + 0,001 = 0,3564 m`).
- **Đường thẳng:** không lưu gì, backend chạy nguyên mã v1. Test so bit trên **mọi** case NC ngoài BC (vòng điều khiển người 100 ms, đúng bộ giới hạn chuyển động của simulator) đạt: không cần phương án dự phòng "không NC ở BC".
- **Đường gấp (5 case BC, OS có cột):** người theo "cà rốt" đi trước một tick trên đường gấp, đoạn cuối đi thẳng tới goal như v1. Đỉnh của đường gấp lùi thêm `0,005 m` khỏi tường vì mỗi tick người đi một dây cung `v·dt = 0,08 m`, cắt vào cung tròn `2,3 mm` (Quyết định tạm).
- **Kiểm:** đường của mọi case BC cách tường `≥ r + biên`; quỹ đạo dây cung (vòng động học) cách tường `≥ r + biên`; native `bc_blind_corner_w150`: tâm người cách tường tối thiểu `0,3591 m ≥ 0,3554 m`, robot replay witness NC tới đích, không va chạm. Witness E2 của NC tính theo quỹ đạo mới (5/5 BC có witness NC).
- **Plan:** gỡ loại NC khỏi BC (`4c29d37e`); NC 20% đều trên 6 card. `release_scope_v3` không có câu giới hạn NC/BC nào cần bỏ.

![Quỹ đạo NC ở bc_blind_corner_w150 (replay witness NC native)](figures/d_env_a2_bc_nc_w150.png)

### Đối chiếu bản vá D-ENV (B)

| Mục | Trước phản hồi | Đã làm |
| --- | --- | --- |
| B1 δ duy nhất E2/E3 | δ theo witness; E3.2 không δ nào đạt guard, 6 case để guard QA (không cờ) | Bản ghi sweep E3.2 có phiên bản [d_env_guard_v1.json](../../../configs/dataset/d_env_guard_v1.json); 6 case giữ δ witness nhỏ nhất + cờ `env_rules.guard_limit` (kèm bằng chứng). Không δ thỏa witness → `no_witness` (như cũ) |
| B2 replay witness mở vòng | chưa có | [witness_replay.py](../../../src/narrow_nav/dataset/witness_replay.py): robot chạy chuỗi hành động witness, người chạy một backend. `scripted_noncoop` (witness NC) phải tới đích không va chạm, trượt → loại `witness_replay_fail` (ở mức cặp (case, NC), Quyết định tạm 19); JuPedSim/ORCA chỉ ghi `witness_replay_ok` theo backend. Ứng viên OS replay NC trước khi sàng. Catalog không release được khi còn case chưa replay |
| B3 tìm witness ≤ 60 s CPU | chưa có | Vượt → `witness_timeout` → loại. Thời gian CPU không ghi vào catalog (giữ catalog giống từng byte giữa các máy); lần biên dịch local: tối đa `2,4 s` / 270 lần tìm |
| B4 điểm hẹn CONVERGE | lịch trình `route_legs` (chờ trước giờ đi = waiting stage của lớp hợp tác, mọi backend) | Giữ cách dựng; replay đo thời điểm mỗi người tới điểm hẹn. Độ lệch đo được `≤` độ lệch thiết kế (`1,5 s`) `+ 0,3 s`, không đạt → `backend_exclusions` cho cặp (case, backend); plan bỏ cặp đó, quota dồn trong card (E7.2) |
| B5 sàng 3 seed | 1 seed | Đã cài (`13424a05`), rồi **bỏ cùng E5** theo bản chốt chiều. Phần guard dry-run OS giữ: replay witness mọi backend (`guard_blocked_max ≥ 250` → `guard_limit`) |
| B6 E6 | gộp so với anchor đầu nhóm (đã có) | `action_branching_v4`: stall chỉ tính sau khi robot đi `≥ 0,5 m` (quãng đường trên lưới) từ reset; cờ `branch_near_duplicate` khi quỹ đạo robot 3 s của `natural` và `scripted_stop` lệch `< 0,05 m` (giữ đủ 4 nhánh) |

Replay thử local (`bc_blind_corner_w150`, `fa_head_on_w120`, `os_converge_6x8_t000` × NC / ORCA / CSM): `9/9` tới đích không va chạm, mỗi run `6–23 s`, đỉnh `~160 MB`. Robot thực thi lệnh trễ khoảng một tick nên đi sau witness vài cm (lệch tối đa `0,07–0,26 m`) và dừng hụt goal khi witness kết thúc đúng ở biên dung sai; replay giữ lệnh cuối thêm tối đa `1 s` rồi dừng (Quyết định tạm). `os_converge_6x8_t000`: điểm hẹn lệch `0,70 s` (ORCA), `1,10 s` (CSM) `≤ 1,8 s`; ORCA giữ một người `569` substep → `guard_limit`.

### Colab tăng tốc (C)

**C1, đo trước khi tối ưu** ([d_env_profile.py](../../../scripts/diagnostics/d_env_profile.py), cProfile, local, 1 tiến trình, `os_converge_8x10_t000`, sim `9,55 s`, wall `62 s`):

| Pha | Trước | Sau |
| --- | ---: | ---: |
| Người articulated: FK + va chạm (`_step_articulated_humans`) | 38.8 s (58.1 %) | 13.4 s (32.8 %) |
| Depth: render + đóng gói payload | 10.5 s (15.7 %) | 10.7 s (26.2 %) |
| RGB render | 1.3 s (1.9 %) | 1.3 s (3.1 %) |
| MPPI (`plan`, gồm costmap) | 3.1 s (4.6 %) | 3.0 s (7.3 %) |
| Witness (biên dịch ứng viên) | 3.0 s (4.5 %) | 2.8 s (6.8 %) |
| Vật lý `mj_step` | 0.9 s (1.3 %) | 0.8 s (1.9 %) |
| LiDAR | 0.1 s (0.1 %) | 0.1 s (0.2 %) |
| Người: ORCA `propose` | 0.0 s (0.0 %) | 0.0 s (0.0 %) |
| Còn lại (engine, synchronizer, tracker, quan sát) | 9.1 s (13.6 %) | 8.7 s (21.3 %) |
| **Tổng (dưới cProfile)** | **66.8 s** | **40.8 s** (1.64×) |

Pha thực sự tốn nhất không nằm trong danh sách dự kiến: **động học thuận (FK) hoạt hình người articulated** (`human_animation.forward_kinematics`, gọi mỗi substep vật lý cho mỗi người; cùng kiểm tra va chạm articulated là `58 %`), trong đó riêng `np.cross` trên vector 3 phần tử tốn `21 s` (chi phí `moveaxis` mỗi lần gọi). Kế đến là đóng gói/kiểm tra payload depth (`~16 %`, đã tối ưu ở PERF-02, phần còn lại là hợp đồng tuple, không đổi); render GPU thật (`mjr_readPixels`) chỉ `~3 %`. Sau tối ưu, người articulated (`33 %`) và payload depth (`26 %`) vẫn trên 10 %: ứng viên cho v1.1 (FK theo lô cho mọi người, payload dạng mảng), cùng đề xuất tối ưu MPPI; không làm trong đợt này. Bảng đo trên Colab L4: `chờ notebook cell 5`.

| Mục | Áp dụng? | Nội dung / lý do |
| --- | --- | --- |
| C0 bất biến | có | Mỗi tối ưu kèm so bit; MPPI không đổi (không GPU/float32, không đổi thứ tự rút mẫu; đề xuất tối ưu MPPI để v1.1); kết quả theo seed hash, không phụ thuộc worker/thứ tự/resume; file nặng ở `/content/work`, Drive theo lô |
| C1 đo trước | có | Bảng trên; chỉ tối ưu pha `> 10 %` |
| Tối ưu FK (trong `58 %`) | có | `_cross` theo chỉ số: cùng tích và hiệu theo đúng thứ tự của `np.cross`, giống bit (kiểm ngẫu nhiên 10 000 lần + C0) |
| Tối ưu va chạm articulated (trong `58 %`) | có | Lọc cầu bao vectơ hoá numpy, cùng phép toán float64 cùng thứ tự, `mj_geomDistance` gọi theo đúng thứ tự cũ |
| Payload depth (`~16 %`) | không | Đã tối ưu (PERF-02); phần còn lại là chuyển đổi tuple theo hợp đồng `SensorPayload`, đổi hợp đồng nằm ngoài đợt này |
| C2 song song | có | Pool `spawn`, mỗi tác vụ một tiến trình mới (không `fork` sau EGL); worker = min(vCPU − 1, RAM trống / 1,2 GB, GPU trống / 400 MB), in ra |
| C3 EGL | có | [egl_check.py](../../../scripts/colab/egl_check.py) in vendor/renderer OpenGL, FAIL nếu có GPU mà render phần mềm (llvmpipe) |
| C4 tắt RGB-D khi sàng | bỏ (bản chốt) | Không còn sàng. Trước đó cũng không áp dụng: MPPI dùng depth, RGB chỉ `~2 %` |
| C5 dừng sớm | bỏ (bản chốt) | Không còn sàng; bộ phát hiện tăng dần giữ lại làm bộ gán nhãn offline |
| C6 witness numba | không | Witness `0,3–4,7 %` (< 10 %); tối đa `2,4 s` CPU/lần tìm |
| C7 pytest | có | Shard theo file song song (pytest-xdist không có trong lockfile; shard theo file cho cùng độ song song, không thêm dependency), chạy lại test lỗi một lần (flaky / consistent), `pytest_summary.md` |
| C8 chống ngắt | có | `bg.sh` + `monitor.py`: job nền, cell chỉ theo dõi (% ô, ETA, RSS, GPU); nhật ký từng trial, file từng ô, bản ghi tổng khi xong; khôi phục nhật ký từ Drive |
| C9 ước lượng | bỏ (bản chốt) | Không còn sàng |
| C10 debug một case | có | [d_env_debug_case.py](../../../scripts/diagnostics/d_env_debug_case.py): log, `trajectory.npz`, ảnh quỹ đạo + khoảng cách tối thiểu, GIF, witness, anchor |
| C11 RAM | có | Cảnh báo episode > 1,5 GB hoặc RSS tăng > 50 MB/phút; test hồi quy 60 s (`test_rss_stays_bounded_over_60_simulated_seconds`); runner test 09.07/09.08 dùng retention 1 s (đỉnh phiên pytest `4,1 → 1,2 GB`) |
| C12 parity | có | [d_env_parity.py](../../../scripts/diagnostics/d_env_parity.py): 12 episode dry-run (1/ô OS) chạy ở local trong cgroup 4 GB, notebook cell 7 chạy lại trên Colab và so từng bit: `chờ notebook cell 7` |
| C13 | có | Mỗi cell chính in "Kết quả cần gửi lại" |

**C0 (kiểm tương đương, local, 12 trial = 1 mỗi ô OS):** `**PASS 12/12** ([d_env_equivalence.py](../../../scripts/diagnostics/d_env_equivalence.py), REF = mã tham chiếu `np.cross` + vòng lặp va chạm cũ, chạy đủ, 1 worker, thứ tự xuôi; OPT = mã hiện tại, dừng sớm, 2 worker, thứ tự ngược). Quỹ đạo robot và người của OPT giống từng bit phần đầu tương ứng của REF; nhãn khó (7/12 khó) và sự kiện khó đầu tiên trùng; mọi trial không khó chạy đủ (cùng số tick). Thời gian: tối ưu mã `1,17–1,25×` trên trial chạy đủ (2 worker chạy song song trên cùng máy), dừng sớm `2,8–3,3×` trên trial khó (oscillation tại `4,9–6,0 s`); tổng `754 s → 512 s`. Bằng chứng `sha256 371cfb4e…`; đỉnh RAM `0,76 GB`, `18 min 43 s` trong cgroup 4 GB. Test so bit đơn vị: [test_d_env_c1_speedups.py](../../../tests/unit/test_d_env_c1_speedups.py) (`7 passed`)`.

## Bản chốt 2026-12-07 chiều: không chọn mẫu theo MPPI

Theo thông lệ xây dữ liệu (Waymo Open Motion, nuPlan, Argoverse 2, SONG). Thay đổi:

1. **Card OS** sinh thẳng từ các khoảng E4, tham số theo hash; mỗi ô lấy 4 ứng viên có lời giải đầu tiên. Quota đều theo loại: tầng plan `p1-v3` là (card, bề rộng/phòng, mẫu OS) × (backend, H1–H3) + NC, nên trong card OS mọi mẫu × phòng × backend × H/NC nhận phần bằng nhau.
2. **Thẻ độ phức tạp trước thu** ([complexity.py](../../../src/narrow_nav/dataset/complexity.py), cấu hình `d_env.complexity`), cho mọi case, ghi vào catalog (`case.complexity`, `catalog.complexity`), vào mỗi bản ghi episode của plan (`record.complexity`) và vào MANIFEST của release (`complexity_thresholds`). Chỉ để báo cáo / phân tầng đánh giá: biên dịch lại với thẻ tắt cho đúng cùng tập case và cùng danh sách loại (test).
3. **Nhãn kết quả sau thu** `mppi_hard`, `mppi_hard_reason` (sự kiện đầu tiên) tính từ log nhánh tự nhiên bằng đúng 4 tiêu chí E5; nhánh tự nhiên nay ghi thêm `cmd_vy` từng tick (chỉ ghi, quỹ đạo không đổi). Test tất định + chạy lại bit-exact: [test_outcome_labels.py](../../../tests/dataset/test_outcome_labels.py), [test_outcome_labels_native.py](../../../tests/simulation/test_outcome_labels_native.py).
4. **`release_scope_v4`**: câu "The OS card and every other card are balanced by type; nothing is selected on MPPI results; difficulty is described by complexity_tier (computed before collection) and mppi_hard (a label assigned after collection)." thay câu chọn lọc OS của v3; dataset card trích nguyên văn.
5. **Số đo** (không có mục tiêu): bên dưới và trong báo cáo pilot.
6. **Pilot 09.13** chỉ đo dung lượng, chốt K, kiểm parity Local–Colab (12 trial); không hiệu chỉnh quota.

### Thẻ độ phức tạp trên catalog v1

| Yếu tố | Định nghĩa | Ngưỡng q⅓ / q⅔ | Nhóm 0 / 1 / 2 |
| --- | --- | --- | --- |
| (a) `path_length_m` | độ dài đường tham chiếu của robot (09.01) | `5,438 / 7,396 m` | `29 / 29 / 29` |
| (b) `turns_over_threshold` | số lần đổi hướng `> 40°` sau giản lược Douglas-Peucker `0,05 m` | `0 / 0` | `84 / 0 / 3` |
| (c) `humans_near_path` | số người có quỹ đạo danh định cách robot `≤ 3 m` cùng thời điểm (robot đi đường tham chiếu ở `0,35 m/s`) | `1 / 3` | `39 / 24 / 24` |
| (d) `mean_free_width_m` | trung bình `2 ×` khoảng cách tới tường/cột, mỗi `0,05 m` dọc đường (hẹp hơn = khó hơn) | `1,863 / 3,619 m` | `29 / 29 / 29` (điểm đảo) |
| `complexity_score` | tổng 4 điểm, `0–8` (thực tế `1–5`: `9 / 21 / 33 / 18 / 6`) | `2 / 3` | easy `30`, medium `33`, hard `24` |

Ngưỡng này chốt trong `data/catalogs/p1/v1/MANIFEST.json` (`complexity_thresholds`).

Phân bố tier theo card:

| Card | easy | medium | hard |
| --- | ---: | ---: | ---: |
| FA | 0 | 5 | 0 |
| ND | 7 | 0 | 0 |
| BC | 2 | 0 | 3 |
| OT | 11 | 5 | 0 |
| MG | 0 | 0 | 1 |
| IN | 6 | 0 | 0 |
| OS | 4 | 23 | 20 |
| **Tổng** | 30 | 33 | 24 |

Hành lang phần lớn là easy (đường ngắn, không rẽ gấp, ít người); OS phần lớn medium/hard (nhiều người, đường dài hơn). (b) gần như không phân biệt được case: `84/87` case có `0` lần đổi hướng > 40° (hành lang thẳng, phòng mở; chỉ 3 case BC hẹp rẽ gấp). Giữ đúng định nghĩa; nhóm của (b) không thể cùng tần suất (Quyết định tạm).

### Replay witness toàn catalog (B2/B4/B5) và catalog `p1/v1`

Bản ghi [witness_replay_v1.json](../../../configs/dataset/witness_replay_v1.json): `439` run (mọi case × ORCA/AVM/CSM/SFM + NC nơi cho phép), local, 1 worker, cgroup 4 GB, `1 h 54 min` + 7 run chạy lại, đỉnh `0,16 GB`. Bản ghi ghi `git.dirty: true` (khi chạy: bản nháp báo cáo chưa commit và bản sửa xử lý lỗi của script driver cho 7 run cuối); mã có fingerprint trong bản ghi không đổi.

| Backend | Đạt (tới goal, không va chạm) | Va chạm | Simulation từ chối bước |
| --- | ---: | ---: | ---: |
| `scripted_noncoop` (bắt buộc) | `78/87` | `3` | `0` |
| ORCA | `65/88` | `13` | `0` |
| AVM | `64/88` | `12` | `1` |
| CSM | `66/88` | `7` | `5` |
| SFM | `62/88` | `16` | `1` |

- **NC trượt (9 case OS):** 6 case robot không tới goal (lệch witness `0,56–1,41 m`, guard chặn người NC tới `7594` substep), 3 case robot chạm người (khe `−0,1 mm` đến `−1,3 mm`). Nguyên nhân chung: trong nhóm OS, các người NC đi thẳng và **không tránh nhau**, chen vào nhau, bị guard giữ lại, nên lệch khỏi quỹ đạo NC danh định mà witness NC giả định. Quyết định tạm: loại cặp (case, NC), giữ case cho backend hợp tác (phương án thay thế: loại cả 9 case). Một trong 9 case (`os_converge_10x12_t002`) mất mọi backend → loại case.
- **Backend hợp tác** (chỉ ghi): va chạm khi replay tập trung ở BC và OS, nơi người hợp tác phản ứng với robot và lệch khỏi quỹ đạo danh định. "Simulation từ chối bước" là lỗi tất định của cầu nối JuPedSim (`synchronization footprint intersects geometry`, robot mở vòng bị ép sát), ghi là kết quả của run.
- **NC ở BC:** cả 5 case đạt; tâm người cách tường tối thiểu `0,3569–0,3592 m ≥ 0,3554 m`.
- **B4 CONVERGE:** người tới điểm hẹn trễ `2–7 s` so với thiết kế (chậm lại khi tụm), hoặc không vào được `0,15 m` quanh vị trí (chỗ đã chật). Cặp bị loại (sau khi loại case trên): SFM `10`, AVM `9`, ORCA `6`, CSM `3` trên `11` case CONVERGE còn lại; mỗi backend vẫn còn case CONVERGE, quota ô bị loại dồn trong card OS.
- **Guard dry-run (B5):** `35` case OS có người bị chặn `≥ 250` substep ở ít nhất một backend → `guard_limit`.

**Catalog `p1/v1`** ([MANIFEST](../../../data/catalogs/p1/v1/MANIFEST.json)): `python -m scripts.dataset.plan qualify --release-dir data/catalogs/p1/v1` từ commit `220ba98c`, cây sạch (`dirty: false`), `87` case, `catalog_sha256 192bb9eb8840923808e537b6edf96f826bf0bc9720bc146c4f420b5acc8521aa`; preflight `verify_catalog_release` đạt. Lần qualify đầu ghi `dirty: true` vì hàm release đếm chính thư mục release mới tạo; đã sửa (trạng thái git lấy trước khi ghi file, `220ba98c`), bản đầu chuyển sang `runs/d_env_c/rejected_release_v1_dirty_manifest/` (không xoá).

### Dry-run 1 episode mỗi ô OS

[d_env_dryrun.py](../../../scripts/diagnostics/d_env_dryrun.py) `--one-per-os-cell` trên `data/catalogs/p1/v1`: case đầu tiên của mỗi ô, nhánh MPPI tự nhiên với runtime production (ORCA H2 steady, VGA RGB-D, người articulated, seed theo hash case), local, 1 worker, cgroup 4 GB, `10 min 52 s`, đỉnh `0,78 GB`. `12/12` chạy xong, không lỗi. Số đo, không có mục tiêu:

| Case | Tier (điểm) | Kết thúc | `mppi_hard` | Sự kiện đầu tiên |
| --- | --- | --- | --- | --- |
| `os_converge_6x8_t000` | medium (3) | `robot_contact` 5,65 s | có | oscillation 2,65 s |
| `os_converge_8x10_t000` | hard (4) | goal 19,2 s | có | stall 9,55 s |
| `os_converge_10x12_t000` | hard (4) | goal 26,65 s | có | stall 11,25 s |
| `os_disperse_6x8_t002` | hard (5) | `robot_contact` 5,5 s | có | collision 5,5 s |
| `os_disperse_8x10_t000` | medium (3) | goal 14,0 s | không | — |
| `os_disperse_10x12_t000` | hard (4) | goal 22,75 s | có | oscillation 4,75 s |
| `os_parallel_6x8_t000` | medium (3) | `robot_contact` 7,05 s | có | collision 7,05 s |
| `os_parallel_8x10_t000` | medium (3) | goal 15,8 s | không | — |
| `os_parallel_10x12_t000` | medium (3) | goal 21,45 s | có | oscillation 9,05 s |
| `os_split_6x8_t000` | hard (4) | goal 11,15 s | không | — |
| `os_split_8x10_t000` | medium (3) | goal 16,15 s | không | — |
| `os_split_10x12_t000` | hard (4) | goal 20,3 s | không | — |

- **Tỷ lệ `mppi_hard`:** OS `7/12`; theo mẫu: CONVERGE `3/3`, DISPERSE `2/3`, PARALLEL `2/3`, SPLIT `0/3`; theo tier: hard `4/6`, medium `3/6` (không có case easy trong 12 case này). Lý do đầu tiên: oscillation `3`, stall `2`, collision `2`.
- **Anchor `stall_onset` (v4):** `2` anchor trên `2/12` episode (hai stall ở OS_CONVERGE).
- **Theo card / toàn catalog:** notebook cell 8 (Colab) chạy 1 episode cho mọi case; báo cáo pilot 09.13 lặp lại các bảng này trên dữ liệu thu.
- **Parity:** 12 episode này là tập parity Local–Colab (`runs/d_env_c/parity_subset.json`, đi kèm bundle; notebook cell 7 chạy lại trên Colab).

## Quyết định tạm (quy tắc mặc định)

Theo quy tắc mặc định (giữ lời giải, đúng vật lý, tái lập; giữ dữ liệu + gắn cờ; tiếp tục):

| # | Quyết định tạm | Lý do / phương án thay thế |
| --- | --- | --- |
| 1 | Sửa E2.3 dời spawn theo thứ tự `−0,5 / +0,5 / −0,25 m` dọc tuyến | đề bài cho ±0,5 m, tối đa 3 lần |
| 2 | Witness giữ hướng ban đầu (`ω = 0`), tập con hợp lệ của hành động dataset | tìm kiếm 2D + thời gian đủ nhanh; witness luôn đúng (không đầy đủ: `UNKNOWN` ≠ không tồn tại) |
| 3 | Loại witness: `temporal` theo ống quét `r + hw + m` | định nghĩa đo được, tất định |
| 4 | NC v2: đỉnh của đường gấp lùi thêm `0,005 m` | dây cung một tick `v·dt` cắt cung `2,3 mm` |
| 5 | CSM: test kẹt cũ đổi kỳ vọng theo `config_version` | A1 đã chốt 0,04 |
| 6 | Stall trước `2 s` lịch sử: anchor tại `2 s` nếu còn kẹt | như luật anchor tiếp cận |
| 7 | OS: phân số điểm hẹn, dời ngang của SPLIT, `PARALLEL` tối đa 5 người | tham số tự đặt trong khoảng E4 |
| 8 | Catalog `geometry_fixture` cho diagnostics cũ | giữ các preset hình học không theo D-ENV |
| 9 | Retention synchronizer `1 s` | giống bit, chặn RAM |
| 10 | `/Claude outputs/` trong `.gitignore` | A3 đã chốt |
| 11 | Replay giữ lệnh cuối tối đa `1 s` rồi dừng `1 s`; đạt = tới goal, không va chạm | robot thực thi trễ ~1 tick; độ lệch được ghi |
| 12 | CONVERGE: lệch thời điểm tới điểm hẹn `≤ 1,5 s + 0,3 s` (đã tính tăng/giảm tốc) | không loại khi người tới trễ đều |
| 13 | Thời gian CPU tìm witness không ghi vào catalog | catalog giống từng byte giữa các máy |
| 14 | pytest song song theo shard file, không thêm pytest-xdist | không đổi lockfile |
| 15 | Độ phức tạp (b): giữ định nghĩa, nhóm không cùng tần suất (`84/0/3`) | `84/87` case không có góc rẽ > 40° |
| 16 | Độ phức tạp (c): robot danh định đi đường tham chiếu ở `v_ref = 0,35 m/s` (D14), người theo quỹ đạo danh định của witness E2 | "thời điểm gần nhất" = khoảng cách nhỏ nhất cùng thời điểm |
| 17 | Dry-run / nhãn `mppi_hard`: ORCA H2 steady, seed theo hash của case | một lớp cố định để so được giữa các ô |
| 18 | Ngưỡng độ phức tạp tính trên chính catalog v1 (phân vị nội suy tuyến tính), chốt trong MANIFEST | catalog sau dùng `d_env.complexity.thresholds` |
| 19 | Replay NC trượt → loại cặp (case, NC), giữ case cho backend hợp tác | NC chen nhau trong nhóm OS; phương án thay thế: loại cả case (OS còn 39) |
| 20 | Case mất mọi cặp backend → loại `all_backends_excluded` | không episode nào chạy được case đó |
| 21 | Simulation từ chối bước khi replay (lỗi tất định của cầu nối JuPedSim) → kết quả run `ok: false`, không phải lỗi hạ tầng | chạy lại cho cùng kết quả |
| 22 | B4 loại ở mức cặp (case, backend), ô (mẫu × backend) bị loại khi mọi case của ô bị loại | cùng một luật cho cả hai mức |

## Test và lệnh

Mọi lượt chạy local: tuần tự, 1 tiến trình mô phỏng, trong `systemd-run --user -p MemoryMax=4G -p MemorySwapMax=512M` + `/usr/bin/time -v`; lệnh pytest: `env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -p no:cacheprovider -rfE <đích>`.

| Commit | Kiểm tra | Kết quả | Đỉnh RAM |
| --- | --- | --- | ---: |
| `13424a05` (A, B) | `tests/unit tests/dataset` | `479 passed, 1 skipped` (sau khi sửa test E7 cho NC đều) | `0,29 GB` |
| `13424a05` | sync retention, E6 stall native, E5 native (khi đó), MPPI 09.07 | `15 passed, 1 skipped` | `3,9 GB` → nguyên nhân: runner test 09.07 không retention |
| `a341d0ef` (C) | MPPI 09.07 + trace 09.08 (retention 1 s) | `19 passed` | `1,19 GB` |
| `a341d0ef` | `test_d_env_c1_speedups.py` | `7 passed` | — |
| `a341d0ef` | C0 `d_env_equivalence.py` (12 trial) | PASS `12/12` | `0,76 GB` |
| `d41e75ea` (bản chốt) | `tests/unit tests/dataset` | `479 passed` | `0,28 GB` |
| `d41e75ea` | nhãn native, E6 stall native, sync retention, action branching 09.09 | `16 passed` | `2,7 GB` |
| `d41e75ea` | replay witness toàn catalog (1 worker) | `439/439` run, NC `78/87` đạt (xem mục replay) | |
| | dry-run 1 episode mỗi ô OS (1 worker) | `12/12` episode, không lỗi | |

`ruff check src scripts tests`: sạch. Chưa chạy ở local: toàn bộ `tests/simulation` + `tests/integration` (notebook cell 9 trên Colab).

## Giới hạn

- **Witness không đầy đủ:** `UNKNOWN` không chứng minh không có lời giải; 4 case hành lang `w090` bị loại vì không tìm được witness.
- **Guard:** 6 case hành lang và các case OS có `guard_limit` vẫn có thể bị guard QA loại khi thu (`≥ 250` substep); luật dồn từ pool dự phòng áp dụng.
- **Replay mở vòng** lệch witness vài cm (độ trễ thực thi); chỉ NC bắt buộc đạt. Backend hợp tác có thể va chạm khi replay (người phản ứng khác quỹ đạo danh định), chỉ ghi `witness_replay_ok`.
- **Thẻ độ phức tạp:** (b) gần như hằng số trên catalog v1; thẻ mô tả kịch bản trước thu, không dự đoán kết quả MPPI.
- **`mppi_hard`** mới đo trên dry-run (1 lớp ORCA H2, 1 seed mỗi case); tỷ lệ theo card/tier đầy đủ đến từ pilot 09.13 và dữ liệu thu.
- **Parity Local–Colab** (D19) chưa đóng: tập 12 trial chờ Colab (notebook cell 7).
- **Tốc độ:** sau tối ưu, người articulated (`33 %`) và payload depth (`26 %`) vẫn > 10 % một episode; MPPI không tối ưu trong đợt này (đề xuất v1.1).
