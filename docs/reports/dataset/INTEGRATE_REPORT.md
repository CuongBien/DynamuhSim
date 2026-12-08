# INTEGRATE · Đóng băng dataset v1 (catalog p1/v5, plan p1-v7)

**Trạng thái** `PASS_LOCAL` cho mục 1–8 của task INTEGRATE (researcher, `2026-12-08`). Dataset v1 đã đóng băng. Cổng Colab D19-EXEC vẫn `NOT_EXECUTED_ON_COLAB`, nên Colab chưa được nghiệm thu. Công việc dừng trước TASK 09.13.

| Mục | Kết quả |
| --- | --- |
| 1 · Merge | `feat/collect-pipeline` @ `e766e3bd` rồi `feat/d-world-2` @ `1a332b83` vào `mujoco` (merge `e7d64c13`, `f06bab9a`). Không xung đột, chỉ sổ quyết định chồng lấn và tự gộp. Pytest + ruff đạt (mục Kiểm chứng) |
| 2 · Collider | Nguyên nhân gốc nằm ở bộ sinh plan. Plan `p1-v7` có **24.000/24.000 bản ghi `articulated`, 0 `fixed_cylinder`**. Cổng qualify phụ thuộc collider được kiểm lại: 340/340 lượt replay trùng bằng chứng |
| 3 · D13-B | Không có UAL, quyết định cuối **32/48**. [D13-B](D13B_REPORT.md) |
| 4 · Reset native | **1.841/1.841 case** (17.024 lần reset) và **12.000/12.000 family** đạt. Lỗi IN của PIPE đến từ việc nhánh PIPE thiếu mã dịch tâm giao lộ. 0 case loại |
| 5 · Phát hành | Catalog `p1/v5` và plan `p1-v7` mỗi thứ dựng hai lần, khớp từng byte. Dry-run, build và inspect đạt |
| 6 · Smoke | 8/8 card COMPLETED với `articulated`. Round-trip `verify --deep` đạt, index 09.12 có 1.581 cửa sổ. Bật/tắt ngoại hình giữ nguyên từng bit |
| 7 · Đóng băng | [dataset_v1_freeze.json](../../../configs/dataset/dataset_v1_freeze.json), [sổ quyết định 3f](../../research/RESEARCHER_DECISION_REGISTER.md#3f-integrate--đóng-băng-dataset-v1--2026-12-08) |
| 8 · Bundle | [make_bundle.sh](../../../scripts/colab/make_bundle.sh) và notebook preflight/production trỏ tới bản đóng băng. Worktree đã merge được gỡ |

## 2 · Nguyên nhân gốc của `fixed_cylinder`

`MasterEpisodePlan._member_record` dựng `resolved_runtime_config` bằng cách chép `case["base_runtime_config"]` của catalog và gắn cấu hình backend. Cấu hình gốc của catalog được compile ở chế độ proxy cho qualify 2D: `simulation.human_visuals: proxy`, không có `human_collider_mode` (nên `configuration.py` dùng mặc định `fixed_cylinder`), không có `humans.wall_margin_m` và không có khối `humans.cooperation`. Qualify lại replay mọi case qua `witness_replay.replay_sim_config`. Hàm này áp khối `cooperation_v1` rồi `apply_profile(d13_articulated v4)`. Vì vậy bằng chứng qualify thuộc runtime articulated, còn plan lại ghim runtime khác. Hệ quả phụ: lớp H1–H3 trong plan cũ chỉ là nhãn, chưa đi vào runtime.

**Sửa.** [collection_runtime.py](../../../src/narrow_nav/dataset/collection_runtime.py) gom cách giải runtime về một chỗ: khối `cooperation_v1` của lớp H (biến thể `steady`; NC không có khối), rồi `apply_profile`. Bộ sinh `p1-v7` trong [master_plan.py](../../../src/narrow_nav/dataset/master_plan.py) dùng hàm này cho mọi bản ghi, và header ghim `collection_runtime` (hồ sơ, SHA clip, digest tài sản Quaternius, cấu hình cooperation). Collector ([collection_runner.py](../../../src/narrow_nav/dataset/collection_runner.py)) từ chối mọi bản ghi của catalog dataset v1 không khớp bản ghim. `prepare_episode` chỉ nhận digest `assets/humans/*` trùng bản ghim. Test [test_dataset_v1_release.py](../../../tests/dataset/test_dataset_v1_release.py) duyệt đủ 24.000 bản ghi: 24.000 `articulated`, 0 `fixed_cylinder`, mọi bản ghi qua bộ kiểm của collector.

**Cổng phụ thuộc collider.** Bằng chứng E2/NC/guard/B4 của D-WORLD-2 và các bản trước được dựng dưới hồ sơ articulated v4. Để kiểm lại, `scripts.dataset.witness_replay` chạy lại một mẫu phân tầng 69 case (một case mỗi ô card × bề rộng × mẫu OS, cộng `in_crossing_w150_v4_t019`), ở mọi backend được phép. Kết quả **340/340 lượt trùng từng trường** với bằng chứng gốc. Các lượt này gồm guard theo người, va chạm, độ lệch witness và hẹn gặp OS. 60 case trùng `record_sha256` của catalog. 4 case P0/P1 trùng bản ghi trong `configs/dataset/witness_replay_v1.json` (catalog băm cả tệp). 5 case D-LAYOUT trùng bản ghi `layout_diversity.witness_replays` ở mọi backend được phép (lượt NC cũ không replay vì NC không được phép). Không có case nào cần qualify lại và không nới ngưỡng nào. Kiểm tĩnh và reset native nằm ở mục 4.

## 4 · Reset native

Cổng mới [native_reset.py](../../../src/narrow_nav/dataset/native_reset.py) chạy cấu trúc của collector đến `engine.reset`: dựng world, compile MJCF, khung đầu D435i và LiDAR, khởi tạo backend người dưới runtime thu. Cổng có hai mức:

| Mức | Phạm vi | Kết quả |
| --- | --- | --- |
| Case (qualify và release) | Mọi backend được phép × jitter `0` và cực đại, lớp H2/NC | 1.841/1.841 case, 17.024 reset, 0 lỗi, 21,4 phút với 8 worker |
| Family (release plan) | Đủ 12.000 family của `p1-v7`: `prepare_episode` rồi reset đúng runtime, có seed ngoại hình | 12.000/12.000, collider duy nhất `articulated`, 16,9 phút với 8 worker |

**Case `in_crossing_w150_v4_t019`.** Nhánh PIPE gốc `adafdf7a` chưa có trường `WorldSpec.intersection_center_x_m` và `configuration._world_spec` chưa đọc `worlds.intersection_center_x_m`. Hai thay đổi này thuộc D-WORLD-2 (`1a332b83`). Runtime PIPE vì thế dựng giao lộ tại `x = 0`, trong khi hình học qualify dịch tâm `+0,579 m`. Người tại `x = 0,735 m` nằm ngoài nửa bề rộng `0,75 m − r`. Sau merge, case đạt reset ở mọi backend và cả hai đầu jitter. Test `test_native_reset_gate_reports_a_spawn_outside_free_space` bỏ dịch tâm và tái hiện đúng lỗi `human_01.initial_pose is outside collision-free space`. Có 0 case loại, nên catalog v5 có 0 case thay thế. Cơ chế loại có lý do, 0 family và thay thế cùng ô đã có trong [integrate_release.py](../../../scripts/dataset/integrate_release.py) và `release_blockers`.

**Đưa vào cổng.** `world2_qualify` chỉ nhận ứng viên qua reset native, với lý do loại `native_reset_failed`. `release_blockers` của catalog dataset v1 đòi bằng chứng reset cho mọi case. Một case lỗi phải được đánh dấu loại, có 0 family và có thay thế.

**Lỗi bắt được khi kiểm.** Lần phát hành đầu, test toàn plan phát hiện 55 family OS_CLUTTER có 0 người đi cắt. Khối cooperation rỗng của chúng là đúng, nhưng bộ kiểm collector so tập lớp rỗng với lớp family nên sẽ từ chối nhầm. Bộ kiểm giờ đối chiếu roster ([32a1d637](../../../src/narrow_nav/dataset/collection_runtime.py)) và có test hồi quy. Chuỗi phát hành chạy lại từ đầu trên commit đã sửa. Bản v5 của lần đầu chưa commit và được lưu làm bằng chứng tại `runs/integrate/superseded_attempt1/`.

## 5 · Phát hành dataset v1

| Thành phần | Giá trị |
| --- | --- |
| Catalog `data/catalogs/p1/v5/catalog.json` | sha256 `9375f1d3ce223906d5841a69b84958e7f9d09aa1ce53d21e870981f4edba204a`, `catalog_sha256` `034de0d6926694a6b110b76923c0a0c5ac375715b455fc5b898f4fc15eb36f48`, 1.841 case (nguyên payload v4), 0 loại, 0 thay thế |
| MANIFEST | sha256 `beb2e6bbd8ceffe3e7dbcffe0e8769920657f01783142aaed91ecca0117b5a58`, commit `32a1d6371489140a942501753795ecb95545541b`, `dirty: false` |
| Plan `p1-v7` | `plan_id` `ddad8312ac0f6f2972133694a6327d03538e4bece27821caa2d5a255aef77441`, snapshot sha256 `074033e90b6b2104dfd6bee7658d9a3c73119f9ad606740310a47f22f4fdb8b6`, 24.000 bản ghi / 12.000 family |
| Split | train 10.000, val_id 500, test_id 500, test_ood 1.000 (SFM 500, IN 500). NC 2.295 (19,125%). `2k ⊂ 5k ⊂ 10k`. Trần 40 / TB ≤ 12 ở mọi card train. IN chỉ ở `test_ood`. Đối chứng ND có 0 family |
| Hồ sơ collider | `d13_articulated` v4, `profile_sha256` `dda8b5eb7999ee9fa1f536d6b1e0899f0b880f8a91149b17c20b389bbb7875d6`, `articulated`, `twist: none`, 6 SHA clip ghim |
| Tái lập | Hai preview catalog (`PYTHONHASHSEED` 31/98) và bản release khớp byte. Hai lần build plan khớp byte. Header của dry-run, build và inspect trùng nhau, inspect kiểm lại 24.000 bản ghi |

## 6 · Smoke Local

Mỗi card lấy family có đường khả thi trung vị trong các family của card (hòa thì chọn chỉ số plan nhỏ nhất). Mỗi family thu đủ một episode tự nhiên cùng các anchor (mỗi anchor bốn nhánh), pha `pilot` (trace `pilot_full_p23`), qua đường `scripts.dataset.collect._one_family`, 4 worker `spawn`. CPU là `time.process_time()` của worker quanh lần thu family. Dung lượng tách theo thành viên trong `npz` RGB–Depth (RGB = `rgb*`; Depth = `depth*` + `valid_mask`). Cột Khác gồm LiDAR/IMU/odometry/encoder, JSON nhánh, action, P5 và metadata.

| Card | Dòng plan | Case | Split | Backend | Kết thúc | Tick | Cặp RGB–Depth | Anchor | CPU (s) | RGB (MiB) | Depth (MiB) | Trace MPPI (MiB) | GT (MiB) | Khác (MiB) | Tổng (MiB) |
| --- | ---: | --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| BC | 9808 | `bc_blind_corner_w170` | train | scripted_noncoop | robot_contact | 90 | 136 | 2 | 198 | 3,8 | 5,0 | 8,0 | 5,8 | 2,3 | 24,9 |
| FA | 8904 | `fa_head_on_w170_v4_t015` | train | scripted_noncoop | goal_reached | 279 | 419 | 2 | 385 | 5,3 | 33,3 | 24,3 | 37,4 | 6,2 | 106,6 |
| FP | 11524 | `fp_w240_v4_t099` | train | scripted_noncoop | time_budget | 908 | 1.363 | 2 | 1.010 | 8,7 | 43,8 | 75,5 | 63,3 | 19,0 | 210,3 |
| IN | 1531 | `in_crossing_w210_v3_t018` | test_ood | csm_jupedsim | goal_reached | 281 | 422 | 2 | 348 | 4,1 | 24,6 | 24,3 | 27,3 | 6,3 | 86,6 |
| MG | 2193 | `mg_small_group_w240_v3_t009` | train | orca | time_budget | 845 | 1.268 | 6 | 1.478 | 39,6 | 68,4 | 71,3 | 79,9 | 19,7 | 278,9 |
| ND | 10167 | `nd_doorway_wait_w210` | train | csm_jupedsim | goal_reached | 239 | 359 | 2 | 420 | 5,6 | 10,7 | 20,7 | 13,1 | 5,4 | 55,5 |
| OS | 2690 | `os_split_8x10_v2_t069` | train | orca | goal_reached | 314 | 472 | 4 | 894 | 12,7 | 26,4 | 27,5 | 36,8 | 7,9 | 111,4 |
| OT | 11280 | `ot_robot_overtaking_w120_v4_t023` | train | scripted_noncoop | goal_reached | 389 | 584 | 2 | 487 | 16,1 | 45,1 | 33,7 | 49,4 | 8,6 | 152,9 |

**Số sơ bộ cho pilot.** Trung bình 8 family: CPU 653 s, tức khoảng 1,56 s CPU mỗi tick 50 ms kể cả nhánh. Dung lượng trung bình 128 MiB, gồm RGB 12,0, Depth 32,2, trace 35,7 và GT 39,1 MiB. RSS đỉnh của worker là 1.091 MiB. Đây là pha pilot với trace full ở mọi split. Production dùng trace `compact` cho train, nên trace sẽ nhỏ hơn sau khi chốt `K`. Mẫu 8 family nên chưa đủ để ước lượng theo tầng. Số liệu chỉ để lập kế hoạch pilot 09.13.

**Kiểm định.** `collect verify --deep` đọc lại cả 8 archive, 0 lỗi. Index 09.12 có 1.581 cửa sổ (train 1.454, test_ood 127). Lần dựng thứ hai chèn thêm 0 cửa sổ. Snapshot sha256 `898bc780bed53e0dfc170b3b959cd2c78e1f8157e975591c9f3eb8e773e5cf27`. Mẫu cửa sổ có shape RGB/Depth `21 × 256 × 256` và đủ 30 bước tương lai hợp lệ. Bật/tắt ngoại hình được kiểm hai cách:

- Test `test_articulated_appearance_changes_rgb_only`, 8 card, 8 tick dưới runtime articulated: depth, LiDAR, IMU/odometry, GT, clearance, mọi tensor và mọi lệnh MPPI khớp bit, chỉ RGB khác.
- Trọn episode tự nhiên cho BC/NC (91 tick) và ND/CSM (240 tick): quỹ đạo GT robot/người, `cmd_vy`, thời điểm và lý do kết thúc khớp bit.

## Kiểm chứng

| Lệnh | Kết quả |
| --- | --- |
| `.venv/bin/ruff check --no-cache .` | All checks passed |
| `runs/integrate/pytest_shards.sh <out> 6` (toàn bộ `tests/`, native 04U) | 892 test: 887 passed, 1 xfailed, 0 failed, 0 error. 4 test chỉ dành cho JuPedSim stock bị skip dưới 04U được chạy lại trên `.venv` stock: 4 passed |
| `tests/dataset` trước khi chốt mã | 215 passed |
| Test phát hành và runtime (`test_dataset_v1_release.py`, `test_integrate_collection_runtime.py`) | 21 passed (trước khi thêm test bản ghi đóng băng; test đó đạt riêng) |

Bốn test chỉ dành cho JuPedSim stock (skip theo thiết kế dưới bản native 04U) chạy trên `.venv` stock và đạt. `test_n01b_upper_body_twist_passes_the_guard_in_a_1_20_m_corridor` là `xfail` có lý do. Test này ghi nhận lớp (a) bị loại, đúng với quyết định D13-B. Hai test so sánh tất định có so cả cờ `planning_deadline_exceeded`. Cờ này là telemetry đồng hồ thực của D20 `record_only` và không đi vào lệnh; khi máy tải nặng nó đổi giá trị. Hai test giờ bỏ cờ này giống `planning_time_ms`, và lệnh thực thi vẫn được so từng bit. Benchmark độ trễ `test_t10_latency_p95_fallback_and_horizon_interface` (ngưỡng 45 ms giữ nguyên) trượt một lần khi 12 tiến trình nặng chạy song song, với p95 49,0 ms. Chạy lại lúc máy rảnh thì đạt.

## Quyết định tạm

1. Runtime thu dùng biến thể cooperation `steady` cho mọi family hợp tác, giống replay qualify và lượt tự nhiên D-ENV. Plan không có trục biến thể.
2. Cổng qualify phụ thuộc collider được kiểm bằng mẫu phân tầng 340 lượt thay vì replay lại toàn bộ 1.841 case. Mẫu trùng bằng chứng gốc từng trường. Việc chạy lại toàn bộ sẽ tất định cho cùng kết quả.
3. Reset mức case dùng lớp H2 (lớp của replay qualify). Lớp thật của từng family được phủ ở reset mức family.
4. Case thay thế (nếu có trong lần phát hành sau) nhận thẻ complexity theo ngưỡng v4 đã đóng băng, nên thẻ của case v4 không đổi. Lần này có 0 case thay thế.
5. Smoke chọn family có đường khả thi trung vị mỗi card và thu đủ family ở pha pilot.

## Giới hạn

- D19-EXEC chưa chạy trên Colab. Bundle và notebook đã sẵn sàng, nhưng Colab chưa được nghiệm thu.
- Số CPU/dung lượng chỉ từ 8 family, đo trên máy 16 vCPU với 4 worker song song.
- Câu D01 trong `release_scope_v4` vẫn chờ văn bản researcher. `K` của trace compact chốt sau pilot.

## Tệp và lệnh tái lập

Lệnh chuỗi phát hành: `runs/integrate/release_pipeline.sh` (log `runs/integrate/release_pipeline.log`). Bằng chứng: `runs/integrate/release/` (reset case và family, preview, build, inspect), `runs/integrate/requalify/compare.json`, `runs/integrate/smoke/` (store, tóm tắt, index, so ngoại hình), `runs/integrate/pytest_final2/`. Bằng chứng D-WORLD-2 và PIPE từ các worktree đã gỡ được giữ tại `runs/d_world2/`, `runs/task_pipe/` và `runs/integrate/worktree_runs/`.
