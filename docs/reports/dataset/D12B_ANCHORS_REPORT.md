# D12B_ANCHORS_REPORT: D12b-MIX phần 1 (anchor sớm/muộn cho sự kiện tương tác)

- **Ngày:** `2026-12-06`
- **HEAD:** `b7a2337e51fb4fa0e2707a10e03e2f4103aeaa43`, nhánh `mujoco`, working tree dirty. Các thay đổi dirty có từ trước, do D12A, RG và người dùng.
- **Môi trường:** `runs/native_runtime/venv` (Python `3.12.3`, MuJoCo `4.0.0`, `MUJOCO_GL=egl`); lint bằng `.venv/bin/ruff`.
- **Config:** `configs/dataset/action_branching_v2.yaml`, SHA-256 `cbf24d206523f955…`. `action_branching_v1.yaml` không đổi (`6ca299d6809cf4f4…`).
- **Exit:** **READY_WITH_LIMITATIONS**.

## Phạm vi

1. Xác minh định nghĩa sự kiện tương tác và anchor ≈ 3 m.
2. Thêm `anchor_policy` vào profile mới `action_branching_v2.yaml`, không sửa v1.
3. Gắn metadata cho từng anchor.
4. Xác minh cửa sổ quan sát của 09.12.

## Lịch sử

1. **XÁC MINH ban đầu: BLOCKED.** Repo chưa có định nghĩa máy đọc được cho sự kiện tương tác hay anchor ≈ 3 m robot–người. Chỗ duy nhất nhắc ≤ 3 m là tiêu chí gán nhãn của Card 2, đo **tới tâm cửa**.
2. **Lần cài đặt thứ nhất** theo 5 điểm researcher chốt. Bốn chi tiết tôi tự chọn được đưa ra để xác nhận: so khoảng cách giữa hai tick 50 ms; bỏ onset trước 2 s; gộp so với anchor đầu tiên; đặt tên `natural_closed_loop`.
3. **Researcher xác nhận và sửa** (bên dưới). Bốn quy tắc/tên trong lần xác nhận này trước đó **chưa có** trong sổ quyết định hay trong `docs/` (đã tìm: `mppi_closed_loop`, `already_within_at_min_history`, `insufficient_history_at_crossing`, `d(t − 100 ms)`). Nay chúng đã được ghi vào sổ, ở hàng `D12b-MIX`.

## Quyết định researcher (`2026-12-06`)

| Điểm | Quyết định | Cài đặt |
| --- | --- | --- |
| Khoảng cách | Tâm–tâm | `distance: center_to_center_xy`: tâm robot base tới tâm người, `world` XY |
| Ngưỡng | `≤ 3 m` kèm điều kiện đang tiến lại gần | `threshold_m: 3.0`, `require_approaching: true` |
| "Đang tiến lại gần" | `d(t) < d(t − 100 ms)` trên lưới 10 Hz, **không** dùng tick 50 ms | `approach_rule: distance_strictly_decreasing_on_10hz_grid`, `trigger_grid: dataset_grid_10hz`. Mọi phép xét chỉ dùng các mốc lưới của quỹ đạo tham chiếu |
| Làm tròn | Lên | Vì chỉ xét trên lưới, anchor là mốc lưới đầu tiên kể từ lúc vượt ngưỡng |
| Vượt ngưỡng trước 2,0 s | **Không bỏ hẳn.** Xét lại tại 2,0 s: nếu vẫn `≤ 3,0 m` và `d(2,0 s) < d(1,9 s)` thì anchor `= 2,0 s` với `trigger_rule = already_within_at_min_history`; không thì không tạo sự kiện, lý do `insufficient_history_at_crossing` | `insufficient_history_policy: check_at_min_history`. Vượt ngưỡng từ 2,0 s trở đi thì `trigger_rule = threshold_crossing` |
| Sự kiện | Mỗi người một sự kiện; gộp so với **anchor đầu tiên** của sự kiện, không nối chuỗi | `one_event_per_human: true`, `merge_window_ns: 1000000000`, dùng `<` |
| Card | Một quy tắc chung | `same_rule_all_cards: true` |
| Tên `candidate_source_kind` | Nhánh tự nhiên `mppi_closed_loop`; nhánh MPPI được chọn `mppi_selected` | Đã đổi trong mã, schema doc và test |

Theo prompt P2 (đã chốt từ trước):

- `late_offset_ns: 1000000000` trên nhánh tự nhiên.
- `require_full_history: true`.
- Bỏ anchor late, kèm lý do, khi nó không trước terminal.
- Anchor early phải trước terminal (`<`), vì một nhánh không thể bắt đầu đúng tại tick terminal.

**Quản lý phiên bản.** `action_branching_v2.yaml` được sửa tại chỗ vì profile này tạo trong cùng ngày và chưa dùng để thu dữ liệu nào. `definition_id` đổi từ `robot_human_center_distance_onset_v1` thành `robot_human_center_distance_trigger_v2` để phân biệt với quy tắc cũ.

## Cài đặt

| File | Thay đổi |
| --- | --- |
| [action_branching.py](../../../src/narrow_nav/dataset/action_branching.py) | `detect_interaction_events` viết lại trên lưới 10 Hz (`_grid_distance_series`, `_triggered`), với hằng số `TRIGGER_THRESHOLD_CROSSING`, `TRIGGER_ALREADY_WITHIN_AT_MIN_HISTORY`, `DROP_INSUFFICIENT_HISTORY_AT_CROSSING`, `DROP_ANCHOR_AT_OR_AFTER_TERMINAL` và `DROP_LATE_AT_OR_AFTER_TERMINAL`. `AnchorPolicy.trigger_grid` thay cho `grid_rounding`. Loader chỉ nhận đúng các quy tắc đã cài. `CANDIDATE_SOURCE_KINDS` và `make_natural_closed_loop_spec` dùng `mppi_closed_loop`. Các phần còn lại giữ như lần cài thứ nhất: `AnchorContext`, `NaturalReferenceTrajectory`, `InteractionEvent`, `run_natural_reference_episode`, `_build_closed_loop_runtime`, `execute_branch_family(..., anchor_context=…)`, `BRANCHING_SCHEMA_VERSION = 3` |
| [action_branching_v2.yaml](../../../configs/dataset/action_branching_v2.yaml) | Khối `anchor_policy.early` theo bảng trên |
| [EPISODE_SCHEMA.md](../../schemas/EPISODE_SCHEMA.md) | Mục "Anchor sự kiện tương tác và bộ 4 nhánh" mô tả quy tắc lưới 10 Hz, `trigger_rule` và `mppi_closed_loop` |
| [test_d12b_anchors_and_sampled_candidate.py](../../../tests/unit/test_d12b_anchors_and_sampled_candidate.py) | TC1–TC15 (bên dưới); test loader cập nhật theo các trường mới |
| [test_d12b_branch_set.py](../../../tests/simulation/test_d12b_branch_set.py) | Kiểm anchor native trên lưới 10 Hz và tên `mppi_closed_loop` |
| [RESEARCHER_DECISION_REGISTER.md](../../research/RESEARCHER_DECISION_REGISTER.md) | Ghi 4 điểm xác nhận và các tên vào hàng `D12b-MIX` |

Bản ghi sự kiện ghi cho mỗi thành viên: `crossing_time_ns`, `crossing_distance_m`, `trigger_rule` và `own_early_anchor_time_ns`. Bảng `per_human` có thêm `status` (`no_trigger` / `dropped` / `event_member`), `reason` khi bị bỏ, và khoảng cách kiểm tại 2,0 s khi cần xét lại.

## Bước 4: cửa sổ quan sát 09.12

Không đổi: chưa có window builder 09.12, và chưa có writer 09.11. Quy tắc lưu trữ cho writer đã ghi thành [W11-01](../../tasks/dataset/TASK_09_11.md#lưu-trữ-theo-loại-nhánh-d12b-mix-2026-12-06).

## Test

```bash
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -v \
  -p no:cacheprovider tests/unit/test_d12b_anchors_and_sampled_candidate.py -k tc
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -rs \
  -p no:cacheprovider tests/unit/test_d12b_anchors_and_sampled_candidate.py tests/unit/test_d12b_alternative_selection.py
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -v \
  -p no:cacheprovider tests/simulation/test_d12b_branch_set.py
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -rs \
  -p no:cacheprovider tests/simulation/test_action_branching_09_09.py tests/simulation/test_d12a_hold_convention.py \
  tests/simulation/test_d12a_conditioning_record.py
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -rs \
  -p no:cacheprovider tests/unit tests/dataset
.venv/bin/ruff check .
```

### Kết quả theo TC (unit, quỹ đạo tổng hợp, robot đứng yên tại gốc)

| TC | Quy tắc | Ca kiểm | Kết quả |
| --- | --- | --- | --- |
| TC1 | Kích hoạt trên lưới; late = early + 1 s | `d = 6,02 − t`: `d(3,0) = 3,02`, `d(3,1) = 2,92`, nên anchor `3,1 s`, late `4,1 s`, `threshold_crossing` | **PASS** |
| TC2 | So với `t − 100 ms`, không với tick 50 ms | Mốc lưới ở 2,5 m, tick xen giữa ở 2,6 m: so với tick 50 ms trước thì thỏa, nhưng `d(t) = d(t − 100 ms)` nên không kích hoạt. Quy tắc tick 50 ms cũ sẽ kích hoạt ở ca này | **PASS** |
| TC3 | Trong 3 m nhưng không tiến lại gần | Đứng yên ở 2,5 m → `no_trigger` | **PASS** |
| TC4 | Rời xa, hoặc không bao giờ vào 3 m | Rời xa từ 2 m; đứng ở 5 m → `no_trigger` (2 ca) | **PASS** |
| TC5 | Ngưỡng tính cả dấu bằng | `d(3,0 s) = 3,0 m` → anchor `3,0 s` | **PASS** |
| TC6 | Bỏ late tại terminal | Terminal `4,1 s` = late → chỉ còn anchor early, lý do `late_anchor_at_or_after_natural_terminal` | **PASS** |
| TC7 | Bỏ early tại terminal | Terminal `3,1 s` = early → `dropped`, `anchor_at_or_after_natural_terminal` | **PASS** |
| TC8 | Vượt trước 2 s, vẫn thỏa tại 2 s | `d = 3,45 − t`: vượt ở `0,5 s`; `d(2,0) = 1,45 < d(1,9) = 1,55` → anchor `2,0 s`, `already_within_at_min_history`, late `3,0 s` | **PASS** |
| TC9 | Vượt trước 2 s, không thỏa tại 2 s | (a) dừng lại từ 1,5 s nên `d(2,0) = d(1,9)`; (b) quay ra ngoài 3 m. Cả hai: không có sự kiện, `insufficient_history_at_crossing` | **PASS** (2 ca) |
| TC10 | Mỗi người một sự kiện | Tiến lại gần hai lần → 1 sự kiện | **PASS** |
| TC11 | Gộp so với anchor đầu, không nối chuỗi | 3 người kích hoạt ở `+0 / +0,7 / +1,4 s` (`3,0 / 3,7 / 4,4 s`) → 2 sự kiện `{human_01, human_02}` và `{human_03}`. Nếu nối chuỗi sẽ ra 1 sự kiện | **PASS** |
| TC12 | Cửa sổ gộp dùng `<` | Cách `0,8 s` → gộp; `1,1 s` và đúng `1,0 s` → tách | **PASS** |
| TC13 | Bỏ qua tick vắng người | Xuất hiện ở `3,5 s` (không có `d(3,4 s)`) → anchor `3,6 s` | **PASS** |
| TC14 | Xác định | Hai lần dò cho kết quả giống hệt | **PASS** |
| TC15 | Ràng buộc `AnchorContext` | early = `early_anchor_time_ns`; late > early; role hợp lệ | **PASS** |

TC11 dùng mốc tương đối (`+0 / +0,7 / +1,4 s`) đặt sau 2 s. Nếu đặt đúng ở 0 / 0,7 / 1,4 s tuyệt đối, cả ba đều rơi vào trường hợp TC8/TC9 (xét lại tại 2,0 s) và phép kiểm gộp không còn ý nghĩa.

`-k tc`: `18 passed` (15 TC, TC4 và TC9 mỗi TC có 2 ca). Cả hai file unit D12b: `47 passed in 0.84s`.

### Native, hồi quy, lint

| Bộ | Kết quả |
| --- | --- |
| Native [test_d12b_branch_set.py](../../../tests/simulation/test_d12b_branch_set.py) | `4 passed in 42.86s`: anchor đúng quy tắc lưới (đối chiếu độc lập trên quỹ đạo tham chiếu); hai anchor chung family; 8 nhánh có prefix trùng byte với tham chiếu; replay trùng byte; `candidate_source_kind` của nhánh tự nhiên là `mppi_closed_loop` |
| Hồi quy 09.09 T01–T11 + D12A hold + D12A record | `31 passed in 245.07s`; evidence T03 (`19c1619566b3…`) và T10 (`bbfc0977d555…`) không đổi |
| Hồi quy `tests/unit tests/dataset` | `202 passed in 271.22s` |
| `ruff check .` | `All checks passed!` |

### Kết quả native

`fa_head_on_w120`, ORCA `H2`, seed `90903`, MPPI seed `190903`, không depth, `logical_episode_id = fa_head_on_w120_orca_h2_s90903`:

| Mục | Giá trị |
| --- | --- |
| Lần chạy tham chiếu | `241` tick, `time_budget` / `truncated` ở `12,0 s` |
| Vượt ngưỡng `human_01` | `2,2 s`: `d(2,2 s) = 2,9996 m < d(2,1 s) = 3,1278 m`, nên `threshold_crossing` |
| `event_000` | early `2,2 s`, late `3,2 s` |

Anchor native giống lần cài thứ nhất, vì tick 50 ms đầu tiên dưới 3 m (2,2 s) cũng là một mốc lưới.

Evidence: `runs/task_d12b_local/evidence/d12b_anchors_branch_set_native.json` (`32089a5d159d7259…`).

## Giới hạn

- Native mới chạy một cảnh một người, không depth. Việc gộp nhiều người, trường hợp xét lại tại 2 s và việc bỏ tại terminal mới có unit test trên quỹ đạo tổng hợp.
- Mỗi logical episode tốn thêm một lần chạy tham chiếu trước các family.
- Bước 4 chờ 09.11/09.12.

## Exit

**READY_WITH_LIMITATIONS.** Quy tắc anchor đã cài đúng các quyết định đã xác nhận. 15 TC unit, test native, replay và hồi quy đều PASS. Giới hạn: bước 4 chưa xác minh được, và native mới có một cảnh.

## Tóm tắt

Anchor giờ được xét hoàn toàn trên lưới 10 Hz: kích hoạt khi khoảng cách tâm–tâm ≤ 3 m và nhỏ hơn giá trị 100 ms trước đó. Vượt ngưỡng trước 2 s thì xét lại tại 2,0 s, thay vì bỏ hẳn. Gộp sự kiện so với anchor đầu tiên. Nhánh tự nhiên mang `candidate_source_kind = mppi_closed_loop`. Cả 15 TC PASS; TC2 phân biệt được quy tắc 100 ms với quy tắc 50 ms cũ, và TC11 phân biệt được gộp theo anchor đầu với nối chuỗi. Anchor native của `fa_head_on_w120` vẫn là 2,2 s / 3,2 s; hồi quy và evidence 09.09 không đổi.
