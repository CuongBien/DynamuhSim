# D18-SPLIT + D18-QA: split theo điều kiện, OOD giữ riêng và luật QA phát hành

- **Ngày:** `2026-12-06` · **HEAD:** `b7a2337e` (dirty) · **Runtime:** native (`runs/native_runtime/venv`, Python `3.12.3`, `MUJOCO_GL=egl`); `ruff` từ `.venv`.
- **Phạm vi:** gỡ mâu thuẫn `D18-SPLIT` × `D18-QA`, xác minh `SFM`, chọn OOD card, viết lại bước gán split, luật QA 3 loại và chính sách bù episode bị loại. Không chạy production, không huấn luyện WM.
- **Exit:** `READY_WITH_LIMITATIONS` (xem [Giới hạn](#giới-hạn) và [Cần researcher quyết định](#cần-researcher-quyết-định)).

## Vấn đề ban đầu

1. **Code chưa có split theo điều kiện.** Trong `master_plan.py` (`p1-v1`), split gán theo thứ tự family: `N` family đầu vào validation, `N` family kế tiếp vào test, phần còn lại vào train. Không có `test_ood` và không có điều kiện held-out. Chỉ đổi `{6, 6}` thành `500/500/1000` là không đủ.
2. **Hai quyết định mâu thuẫn nhau.** `D18-QA` chia đều `80%` cho 4 backend hợp tác, gồm cả `SFM`. Trong khi đó `D18-SPLIT` giữ riêng `SFM` làm backend OOD. Nếu `SFM` có trong train thì trục backend của `test_ood` không còn là OOD.

## Quyết định áp dụng (`2026-12-06`)

| Mục | Quyết định |
| --- | --- |
| Backend ID | `train`, `val_id`, `test_id` dùng `ORCA`, `AVM`, `CSM`, mỗi backend `≈ 26,7%`, cộng `NC 20%`; trong phần hợp tác, `H1/H2/H3` mỗi mức `1/3` |
| OOD trục backend | `SFM`, chỉ trong `test_ood` (`500` family, H1–H3, trên 5 card có trong train) |
| OOD trục card | `IN_Crossing_Paths` (`500` family, backend ID + `NC`, cùng tỷ lệ train). Không chọn `ND`, `MG` hay `FA`; phương án thay thế là `BC` |
| Đơn vị split | Family = 1 episode tự nhiên (`split_group_id = branch_family_id`) |
| Phân tầng | Card × Width × Backend × H/NC, mọi phần giữ đúng tỷ lệ train |
| Mốc lồng nhau | `2k ⊂ 5k ⊂ 10k` là đoạn đầu của cùng một thứ tự xen kẽ giữa các tầng; trong mỗi tầng xếp theo hash `family_id` |
| Luật QA | Loại lỗi hạ tầng/simulator; giữ mọi thất bại nhiệm vụ; chỉ gắn cờ FDE advance–stop `> 0,25 m`; `NC` có cờ riêng |
| Bù episode bị loại | Chỉ thu lại ca lỗi hạ tầng (theo `DATA_QA_PROTOCOL`); thu dư mỗi tầng `⌈quota / (1 − r)⌉`, với `r` đo ở pilot |

## Xác minh `SFM` trên 6 card × 6 bề rộng

**Lệnh:**

```bash
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B \
  scripts/diagnostics/d18_sfm_stability.py --out runs/d18_sfm_stability/result.json --workers 8
```

**Cách chạy.** Script dùng episode tự nhiên MPPI vòng kín, với đúng runtime mà dataset dùng (`action_branching._build_closed_loop_runtime`) và backend `sfm_jupedsim`. Nó chạy trên cả 49 case của catalog local: 6 card × 6 bề rộng, OT có 3 interaction, cộng case phản ví dụ ND. Mỗi case chạy với H1, H2 và H3, từ reset đến timeout của case. Tổng cộng 147 episode, 8 worker, `299 s` wall. Depth tắt để rút ngắn thời gian (xem giới hạn).

**Kết quả:** `147/147` episode sạch hạ tầng.

| Kiểm tra | Kết quả |
| --- | --- |
| Exception khi load/reset/step | `0` |
| Trạng thái engine | `terminated 112`, `truncated 35` (hết thời gian), không có `failed` |
| Xuyên vật thể của người (luật P5: clearance `< −1e−4 m`) | `0`; người–tường nhỏ nhất `+0,0872 m`, người–người nhỏ nhất `+0,0272 m` (MG) |
| Loại tiếp xúc solver lạ | `0`; chỉ có `robot_human` (2 episode) |
| Trạng thái không hữu hạn | `0` |
| Bước dịch lớn nhất mỗi tick (bằng chứng teleport) | người `1,099 m/s` (OT `pedestrian_overtaking`, tốc độ ưa thích `1,1 m/s`), robot `0,60 m/s`; không có bước nhảy bất thường |

Kết quả nhiệm vụ (được giữ, không phải lỗi hạ tầng). Ký hiệu: G đến đích, T hết thời gian, R robot va người; số đi kèm là số episode.

| Card | 0,9 m | 1,2 m | 1,5 m | 1,7 m | 1,9 m | 2,1 m |
| --- | --- | --- | --- | --- | --- | --- |
| BC | T3 | T3 | G3 | G3 | G3 | G3 |
| FA | T3 | T3 | G3 | G3 | G3 | G3 |
| IN | G3 | G3 | G3 | G3 | G3 | G3 |
| MG | T3 | T3 | G1 T2 | T3 | T3 | G3 |
| ND | G4 T2 | G3 | G2 T1 | G3 | G3 | G3 |
| OT | G5 R1 T3 | G6 T3 | G8 R1 | G9 | G9 | G9 |

**Phát hiện phụ.** Mọi episode đều báo `models/robots/mecanum_robot/robot.xml` khác bản trong catalog local `runs/task_09_01_local/catalog.json` (qualify ngày 27/11, trước commit sửa model camera/LiDAR). Catalog đó cũng chưa có backend `scripted_noncoop`. Lỗi lệch này áp cho mọi backend, nên tôi không tính vào kết luận về SFM. Tuy vậy, plan production phải dùng catalog qualify lại.

## Cài đặt split (`p1-v2`)

| File | Thay đổi |
| --- | --- |
| [d18_splits_qa_v1.yaml](../../../configs/dataset/d18_splits_qa_v1.yaml) (mới) | Backend ID, `NC 1/5`, OOD (`sfm_jupedsim`, `IN`), quota (`2000/5000/10000`, `500`, `500`, `500 + 500`), `pilot_infra_reject_rate: null`, luật QA, `teleport_max_step_m: null` |
| [splits.py](../../../src/narrow_nav/dataset/splits.py) (mới) | `SplitAllocation`, `PartDesign` (xen kẽ hai cấp), `diagonal_order`, `select_release`, `nested_train_subsets`, `check_split_isolation` |
| [master_plan.py](../../../src/narrow_nav/dataset/master_plan.py) | Tách `_member_record` từ `record` (nội dung không đổi); `new_coverage`; thêm `StratifiedMasterPlan` (`p1-v2`) và `SplitCoverage` |
| [plan.py](../../../scripts/dataset/plan.py) | Tùy chọn `--split-config` cho `dry-run/build/extend/inspect`; không truyền thì vẫn là `p1-v1` |
| [action_branching.py](../../../src/narrow_nav/dataset/action_branching.py) | `execute_branch_family` nhận thêm tên split `val_id`, `test_id`, `test_ood` |
| [release_qa.py](../../../src/narrow_nav/dataset/release_qa.py) (mới) | `classify_release`, `human_response_flag` |
| [d18_sfm_stability.py](../../../scripts/diagnostics/d18_sfm_stability.py) (mới) | Chẩn đoán SFM ở trên |
| Test mới | [test_d18_splits_unit.py](../../../tests/dataset/test_d18_splits_unit.py), [test_d18_release_qa_unit.py](../../../tests/dataset/test_d18_release_qa_unit.py) |
| Tài liệu | [Register](../../research/RESEARCHER_DECISION_REGISTER.md) (dòng `D18-SPLIT`, `D18-QA`, mục `D18`), [EPISODE_SCHEMA](../../schemas/EPISODE_SCHEMA.md#plan-split-p1-v2-d18-2026-12-06), [DATA_QA_PROTOCOL](../../benchmarks/DATA_QA_PROTOCOL.md#dataset-release-classes-d18-qa-2026-12-06), [TASK_09_12](../../tasks/dataset/TASK_09_12.md), [README dataset](../../tasks/dataset/README.md), [ROADMAP](../../ROADMAP.md) |

### Thứ tự xen kẽ

Bản đầu chỉ dùng weighted round-robin trên cả 300 tầng, với hòa điểm phân xử theo thứ tự khóa. Mỗi tầng chỉ lệch dưới 1 family, nhưng lệch dồn theo card: ở `val_id`, BC/FA có 126 family còn ND/OT chỉ 72 (mục tiêu 100), và NC ở mốc 2k chỉ đạt 19,5%. Bản cài đặt hiện tại xen kẽ hai cấp:

1. Lớp (backend × H, hoặc NC) theo smooth weighted round-robin trên trọng số lớp: ở tỷ lệ ID, NC có trọng số `9`, mỗi lớp hợp tác `4`.
2. Mỗi lớp đi vòng qua các ô card × width theo thứ tự chéo. Bước `k` lấy card `k mod 5` và width `(k + ⌊k / lcm⌋) mod 6`, nên card và width đổi ở mọi bước. Điểm bắt đầu của mỗi lớp được trải đều trên các ô.

Trong mỗi tầng, family xếp theo `family_id` (sha256). Ô có nhiều case (OT 3 interaction; ND 0,9 m có thêm case phản ví dụ) thì xoay vòng case theo thứ tự đó.

### Kết quả phân bổ trên catalog qualify lại (`214506c1…`, 49 case)

| Phần | Family | Tầng | Thành phần |
| --- | ---: | ---: | --- |
| `val_id` | 500 | 300 | ORCA/AVM/CSM + NC; 5 card ID |
| `test_id` | 500 | 300 | như `val_id` |
| `test_ood` backend | 500 | 90 | `sfm_jupedsim` H1–H3; 5 card ID |
| `test_ood` card | 500 | 60 | `IN`; ORCA/AVM/CSM + NC |
| `train` | 10 000 | 300 | NC đúng `2000`; mỗi backend ID `2666–2667`; dùng đủ 43 case của 5 card ID |

Độ lệch lớn nhất so với mục tiêu, tính theo số family:

| Tập | Tầng | Lớp | NC | Card | Width |
| --- | ---: | ---: | ---: | ---: | ---: |
| `val_id` / `test_id` | 0,67 | 0,56 | 0 | 0 | 2,33 |
| train mốc 2k | 0,93 | 0,78 | 0 (400) | 1,0 | 2,67 |
| train mốc 5k | 0,81 | 0,56 | 0 (1000) | 0 | 1,67 |
| train mốc 10k | 0,67 | 0,89 | 0 (2000) | 1,0 | 3,33 |

**CLI** (trên catalog qualify lại):
- `dry-run --size 4000` cho `val_id 500 / test_id 500 / test_ood 1000` family.
- `build --size 24000` ghi 24 000 record trong `10 s`; `inspect` xác minh lại đủ 24 000 record.
- `--size 24001` bị từ chối (`the plan holds 24000 records`, exit `2`).

**`p1-v1` không đổi.** Tôi hash các record 1–1500 trên 2 catalog (local và qualify lại), trước và sau khi tách `_member_record`: 2 file kết quả trùng nhau từng byte.

## Luật QA phát hành

| Loại | Thành viên | Xử lý |
| --- | --- | --- |
| Loại | `INVALID_INFRA` hoặc bị ngắt; schema/provenance lệch; người xuyên vật thể; tiếp xúc solver lạ; trạng thái không hữu hạn; teleport; cảm biến onboard không hợp lệ | Rời release, được phép retry. Lỗi simulator tất định sẽ lặp lại khi chạy cùng seed (`retry_expected_to_repeat`), nên slot được thay bằng family dự trữ cùng tầng |
| Giữ | Đến đích, đến đích muộn, va chạm, hết thời gian, chưa hoàn tất | Không bao giờ lọc |
| Chỉ gắn cờ | `final_human_delta_m` giữa `scripted_advance` và `scripted_stop` `> 0,25 m` | Là nhãn, không phải bộ lọc; family `NC` nhận `human_response_flag = null` và `class_flag = noncooperative_by_design` |

`classify_release` dùng lại trục data validity sẵn có của P5 (`QUARANTINE_*`), cộng thêm các trường `interrupted`, `non_finite_state` và `max_step_m`. Lý do loại nào chưa khai báo trong cấu hình đều bị từ chối.

## Test

```bash
# Test mới (native)
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -rfs -p no:cacheprovider \
  tests/dataset/test_d18_splits_unit.py tests/dataset/test_d18_release_qa_unit.py
# Hồi quy: toàn bộ tests/dataset (gồm plan p1-v1, NC, CLI, P1 native) và tests/unit
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -rfs -p no:cacheprovider \
  tests/dataset tests/unit
# Nơi dùng execute_branch_family và MasterEpisodePlan
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -rfs -p no:cacheprovider \
  tests/simulation/test_action_branching_09_09.py tests/simulation/test_d12b_branch_set.py
.venv/bin/ruff check .
```

| Bộ test | Kết quả |
| --- | --- |
| `test_d18_splits_unit.py` | `12 passed`: quota và đơn vị family (S01); không lộ family giữa các split, OOD đúng trục, `NC` và H1–H3 có ở mọi split (S02); tỷ lệ mọi phần theo train (S03); mốc lồng nhau là đoạn đầu và cân bằng (S04); thứ tự hash trong tầng và xoay vòng case (S05); family bị loại được thay trong cùng tầng, kể cả ở tập eval cố định (S06); thiếu dự trữ thì báo lỗi (S07); tất định và có phiên bản (S08); snapshot `build/verify/extend` (S09); chặn cấu hình sai và catalog thiếu backend (S10); thứ tự chéo (S11); catalog thật qualify lại (S12) |
| `test_d18_release_qa_unit.py` | `18 passed`: giữ 5 kết quả nhiệm vụ (Q01); loại 7 dạng lỗi, kèm cờ retry (Q02); va chạm có xuyên vật thể chỉ bị loại vì xuyên (Q03); teleport khi chưa có và khi có ngưỡng (Q04); đầu vào lạ bị từ chối (Q05); cờ dùng FDE và lưu kèm max (Q06); `NC` có cờ riêng (Q07); sai cặp nhánh bị từ chối (Q08) |
| `tests/dataset` + `tests/unit` | `348 passed in 264.71s` (318 test cũ + 30 test mới), không fail, không skip |
| 09.09 + bộ 4 nhánh D12b | `15 passed in 162.54s` |
| `ruff check .` | `All checks passed!` |

## Giới hạn

- Script SFM chạy với Depth tắt (LiDAR, IMU, encoder và odometry vẫn bật). Render Depth giống nhau với mọi backend, nên không thuộc phạm vi phép kiểm backend này.
- Script SFM chạy trên catalog local cũ (case từ catalog, MJCF từ code hiện tại). So với catalog qualify lại, cả 49 case trùng `geometry_sha256`, hình học hành lang, timeout và cấu hình `sfm_jupedsim`. Chỗ khác chỉ là số primitive va chạm của robot (`55` so với `60`, do `robot.xml`), hai trường `prediction_horizon_*` được thêm sau, và backend `scripted_noncoop`.
- Sau lần chạy, `d18_sfm_stability.py` được sửa cho sạch `ruff` (bỏ `int()` thừa, thêm `check=False`, ghi lỗi `close` thay vì nuốt lỗi). Các sửa này không đổi phép đo.
- Chưa có thu dư: `pilot_infra_reject_rate: null` nên plan chưa có family dự trữ, và header ghi `PENDING_PILOT_REJECT_RATE`.
- Kiểm teleport đang báo `not_evaluated_threshold_pending` vì chưa có ngưỡng.
- `release_qa` mới có test đơn vị; chưa nối vào writer 09.11 hay pipeline pilot 09.13 (các task đó chưa có).
- Kiểm liên kết 7 tài liệu đã sửa: `178 links, 1 broken`. Liên kết gãy duy nhất là `../protocols/HUMAN_MODELS_RUNTIME_CONTRACT.md` ở dòng 3 của `DATA_QA_PROTOCOL.md`. Liên kết này đã có trong `HEAD` từ trước và nằm ngoài phạm vi task, nên tôi không sửa.

## Cần researcher quyết định

1. **Cờ tương tác dùng FDE hay max?** Quyết định ghi "FDE > 0,25 m" và dẫn số 09.09: H3 `0,09 m`, H1 `1,18–1,84 m`. Nhưng các số đó là `max_human_delta_m` (cực đại trên horizon), không phải FDE. Evidence 09.09 hiện tại ([t07_different_human_response.json](../../../runs/task_09_09_local/evidence/t07_different_human_response.json), chạy lại sau báo cáo) cho thấy FA-H1 ORCA advance–stop có max `0,686 m` nhưng FDE chỉ `0,143 m`. Nghĩa là một episode H1 có tương tác rõ vẫn **không** bị gắn cờ nếu dùng FDE. Code đang dùng FDE (`metric: final_human_delta_m`) đúng như văn bản quyết định, và lưu kèm giá trị max. Đổi sang max chỉ cần sửa 1 dòng cấu hình. Ngoài ra, các số trong báo cáo 09.09 (FA-H1 `1,1849 m`, FA-H3 `0,0904 m`) không còn khớp evidence hiện tại.
2. **Ngưỡng teleport** (`teleport_max_step_m`). Chưa có số đã duyệt. Dữ liệu SFM cho thấy bước lớn nhất là `1,10 m/s × 0,05 s ≈ 0,055 m`/tick.
3. **`r` đo ở pilot** (09.13), để bật thu dư.
4. **Case phản ví dụ `nd_doorway_centerline_counterexample_w090`** (`INFEASIBLE_UNDER_DECLARED_CONSTRAINTS`) đang chiếm một nửa ô ND 0,9 m (168 family train), giống cách `p1-v1` đưa mọi case catalog vào plan. Có giữ case này trong dataset không?
5. **Cảm biến onboard không hợp lệ** được xếp vào "loại": cảm biến trong mô phỏng là clean, nên cảm biến hỏng là lỗi simulator. Quyết định ban đầu không liệt kê mục này.
6. **Catalog production** phải qualify lại từ `p1_provisional.yaml` và MJCF hiện tại trước khi đóng băng plan `p1-v2`.
7. *Thông tin thêm:* `MG` không phải card duy nhất có nhiều người. `fa_head_on_w090` có 2 người. Điều này không đổi lựa chọn `IN`.
