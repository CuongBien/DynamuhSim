# D12a — Bằng chứng định lượng cho dung sai khớp lệnh, mục tiêu conditioning và quy ước giữ lệnh

**Exit status: `READY_WITH_LIMITATIONS`** — đủ bằng chứng để researcher quyết định ba thông số `D12a`. Giới hạn: writer `TASK 09.11` chưa tồn tại nên mục 6 chỉ kiểm được bản ghi trong bộ nhớ; tập fixture gồm 5 kịch bản ORCA với vận tốc anchor do tiền tố MPPI quyết định (xem [Giới hạn](#giới-hạn)).

Báo cáo này chỉ phân tích. Không đổi schema, config, test hay giá trị `applied_match_tolerance_l2`; không chọn ngưỡng thay researcher. [Sổ quyết định D12a](../../research/RESEARCHER_DECISION_REGISTER.md#2-d12a--action-conditioning--đợt-2-task-0912) · [Báo cáo 09.09](TASK_09_09_REPORT.md) · [action_branching_v1.yaml](../../../configs/dataset/action_branching_v1.yaml)

## 1. Provenance và lệnh thực tế

| Mục | Giá trị |
| --- | --- |
| Git | nhánh `mujoco`, HEAD `b7a2337e51fb4fa0e2707a10e03e2f4103aeaa43`, working tree sạch lúc bắt đầu (`git status --porcelain` rỗng) |
| Runtime | `runs/native_runtime/venv/bin/python` (CPython `3.12.3`, MuJoCo `4.0.0`, NumPy `2.5.4`, JuPedSim `1.4.2+task04u`, RVO2 08F); `.venv` stock cho lượt README; Linux `7.0.0-44-generic` x86_64, 16 CPU, `MUJOCO_GL=egl` |
| Config đo | `action_branching_v1.yaml` (`applied_match_tolerance_l2 = 0,05`, `hold_100ms_two_50ms_subticks`, shield bật), `mppi_baseline_v1.yaml` (`H = 30`, `planning_deadline_mode = record_only`), `mecanum_robot.yaml` |
| Artifact | [`runs/d12a_conditioning_evidence/`](../../../runs/d12a_conditioning_evidence/) — `d12a_steps.jsonl` (3.600 bước, SHA-256 `3e83fc3c…e876`), `d12a_analysis.json` (`b9735e38…78cb`), `d12a_synthetic.json` (`1811eef5…8387`), `rule_confusion.txt`, `attrib_*.txt`, script trong `scripts/`, `SHA256SUMS` |

```bash
# Mục 2 — T03 theo lệnh README (stock) và runtime native
source .venv/bin/activate
env -u DISPLAY -u WAYLAND_DISPLAY pytest -q -rs -p no:cacheprovider \
  tests/simulation/test_action_branching_09_09.py::test_t03_branch_command_executed_vs_proposed_and_safety_masks
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -rs \
  -p no:cacheprovider tests/simulation/test_action_branching_09_09.py::test_t03_branch_command_executed_vs_proposed_and_safety_masks
# Mục 2 — quy nguyên nhân: cùng family T03 trên từng commit (worktree tách rời, đã gỡ sau khi đo)
env -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl PYTHONPATH="$WT/src:$WT" $P -B scripts/t03_attribution.py "$WT"
# Mục 4–8 — quét native, phân tích, phát lại limiter
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl $P -B scripts/d12a_sweep.py . d12a_steps.jsonl
$P -B scripts/d12a_analyze.py d12a_steps.jsonl d12a_analysis.json
$P -B scripts/d12a_synthetic.py . d12a_steps.jsonl d12a_synthetic.json
```

`$P` là `runs/native_runtime/venv/bin/python`; script nằm trong `runs/d12a_conditioning_evidence/scripts/`. Script quét chỉ gọi API công khai `execute_branch_family` và bọc `_apply_observable_branch_safety_shield` để đọc lệnh tại anchor, không đổi hành vi.

## 2. Đối soát số liệu T03

**Kết quả test:** T03 `1 passed` trên cả `.venv` (lệnh README) và runtime native. File evidence sinh lại trùng byte với bản có trước (sao lưu `t03_evidence_before_rerun.json`).

**Cả hai bộ số đều đúng, nhưng đo hai thứ khác nhau.** Cùng family T03 (`fa_head_on_w120`, ORCA H2, seed `90903`, anchor `2,0 s`) chạy trên từng commit:

| Commit | `H` | `lateral_left` shield / khớp | `lateral_right` shield / khớp | `advance` khớp | Lệnh tại anchor `(vx, vy, ω)` |
| --- | ---: | ---: | ---: | ---: | --- |
| `b112ae45` (viết báo cáo 09.09) | 20 | **14 / 12** | 9 / 18 | **29 / 30** | `(0,544; −0,095; 0,398)` |
| `909acd28` | 20 | 14 / 12 | 9 / 18 | 29 / 30 | như trên |
| `f7edf660` (model robot) | 20 | 16 / 11 | 9 / 18 | 27 / 30 | `(0,535; −0,128; 0,468)` |
| `1a42879b` (cảm biến clean) | 20 | 15 / 12 | 9 / 18 | 29 / 30 | `(0,544; −0,098; 0,430)` |
| `be38d58a` (`H = 30`) | 30 | 0 / 26 | 19 / 7 | 21 / 30 | `(0,529; 0,215; −0,180)` |
| `b7a2337e` (HEAD) | 30 | 0 / 26 | **19 / 7** | **21 / 30** | như trên |

- Báo cáo 09.09 đo `lateral_left` ở `H = 20`; tái lập chính xác ở `b112ae45` và `909acd28`.
- Evidence hiện tại đo **`lateral_right`** ở `H = 30`. Hai thay đổi chồng nhau. (1) `be38d58a` đổi horizon MPPI 20→30, nên tiền tố 2 s khác và robot tới anchor với `vy = +0,215`, `ω = −0,18`. Hệ quả: `advance` bị shield 8 bước (29→21 khớp) và `lateral_left` không còn chạm tường. (2) `b7a2337e` đổi nhánh T03 từ `lateral_left` sang `lateral_right` để lá chắn còn kích hoạt. Thay đổi này do phiên Claude trước thực hiện và được commit trong `b7a2337e`.
- **Không phải do D09:** `be38d58a` (chưa có D09) và HEAD (có D09) cho số giống hệt. D09 chỉ thêm nhãn M1 sau anchor, không đổi động lực học.
- Khóa evidence `lateral_*` không ghi tên profile, nên hai bộ số trông như mâu thuẫn. Số `14/30` và `12/30` trong mục D12a của sổ quyết định là số lịch sử của `H = 20`.

## 3. Limiter thực tế (`DriveProfile.limit`)

Nguồn: [robot_controller.py `DriveProfile.limit`](../../../src/narrow_nav/simulation/robot_controller.py).

1. Vận tốc thẳng được chặn theo **chuẩn vector** `hypot(vx, vy) ≤ 0,6 m/s`; `ω` bị kẹp trong `±1,8 rad/s`; sau đó cả ba trục được co chung để tốc độ bánh không vượt `32 rad/s`.
2. Giới hạn gia tốc **không cắt từng trục**. Ngân sách tuyến tính tính trên chuẩn `hypot(Δvx, Δvy) ≤ a_lin·dt`; ngân sách góc là `|Δω| ≤ a_ang·dt`. Một hệ số `fraction = min(b_lin/‖Δv‖, b_ang/|Δω|)` duy nhất nhân cho **cả ba trục**, nên hướng của bước đổi được giữ nguyên và một trục bão hòa sẽ làm chậm cả trục kia.
3. Giá trị đang dùng: `a_lin = 1,5 m/s²`, `a_ang = 3,0 rad/s²`, `dt = 0,05 s`, tức mỗi subtick tối đa **`0,075 m/s`** và **`0,15 rad/s`**. MPPI (`mppi_cfg.to_drive_profile()`, dùng trong shield nhánh) và runtime (`robots.mecanum_robot`, dùng trong `SimulationLifecycle.step`) có hồ sơ **giống hệt** (`drives_identical = True`).
4. Mỗi subtick đi qua hai lần: shield nhánh giới hạn so với `prev_filtered`, rồi engine giới hạn lại so với `_last_limited`. Shield nhánh còn kẹp thêm `vx ≥ 0`, `|vy| ≤ 0,45`.
5. **`applied_limited_10hz` không chứa yếu tố vật lý.** Nó là trung bình theo thời lượng của hai lệnh `limited` (không phải vận tốc đo). Phát lại limiter ngoại tuyến từ lệnh tại anchor cho kết quả trùng native với sai khác tối đa `1,1·10⁻¹⁶` trên 75 nhánh không có shield. Do đó L2 chỉ phản ánh limiter và shield.

**Hệ quả giải tích** (bước nhảy tuyến tính Δ, giữ 2 subtick): L2 của khoảng đầu bằng `0` nếu Δ ≤ 0,075; bằng `(Δ − 0,075)/2` nếu Δ ≤ 0,15 (tối đa **`0,0375`**); bằng `Δ − 0,1125` nếu Δ ≤ 0,225. Với bước góc Δω, ranh giới tương ứng là **`0,075`** tại Δω = 0,30 rad/s. L2 **liên tục** theo Δ nên không có khoảng trống tự nhiên; ranh giới "đạt lệnh trong khoảng 100 ms" nằm ở **nửa ngân sách một subtick** của mỗi trục.

## 4. Thiết kế quét native

- **Profile:** cả 6 profile trong `action_branching_v1.yaml`, shield bật như cấu hình.
- **Kịch bản (5):** `fa_head_on_w120` ORCA H2; `fa_head_on_w210` ORCA H1; `nd_doorway_wait_w090` ORCA H1 (cửa hẹp); và hai bản đối chứng **không có người gần** của w120/w210, trong đó người được đặt đứng yên tại `x = 5,2 m` (khoảng cách tâm–tâm nhỏ nhất ghi nhận `5,66 m`).
- **Anchor (4):** `2,0 / 2,5 / 3,0 / 3,5 s`, cho 20 trạng thái lệnh tại anchor: `vx ∈ [0,443; 0,551]`, `vy ∈ [0,062; 0,340]`, `ω ∈ [−0,359; 0,308]`.
- **Quy mô:** 120 nhánh × 30 bước = **3.600 bước hợp lệ**. Không có terminal sớm; parity tiền tố đúng ở mọi family; mask tính lại với `τ = 0,05` khớp mask của code **3.600/3.600**.
- **Mỗi bước ghi:** `proposed`, `applied`, `executed`, L2, `Δvx/Δvy/Δω`, chuẩn tuyến tính, cờ shield và lý do theo subtick, độ lệch limiter theo subtick, mask hiện tại, khoảng cách người–robot nhỏ nhất.
- **Bổ sung:** lưới tổng hợp 581 trạng thái anchor (`vx` 0–0,6; `vy` ±0,3; `ω` ±0,6) phát lại limiter của repo, đã chứng minh trùng native.

**Phân lớp bước không shield** theo hai subtick của khoảng: **exact** (cả hai subtick bằng lệnh), **bậc thang** (subtick 1 bị limiter, subtick 2 đã đạt lệnh), **ramp** (subtick 2 chưa đạt lệnh).

## 5. Kết quả phân tích

### (a) Phân bố L2 trên các bước không bị shield (2.932 bước)

- **2.502 bước (85,3%) L2 = 0 tuyệt đối**; 430 bước có L2 > 0.
- Phân vị của 430 bước khác 0: p25 `0,073`, p50 `0,223`, p75 `0,333`, p90 `0,485`, max `0,693`.

| Khoảng L2 | `[0, 1e-9)` | `–0,01` | `–0,02` | `–0,03` | `–0,0375` | `–0,04` | `–0,05` | `–0,06` | `–0,075` | `–0,10` | `–0,15` | `–0,20` | `–0,30` | `–0,45` | `–0,70` |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Số bước | 2.502 | 10 | 17 | 18 | 16 | 2 | 11 | 11 | 25 | 14 | 35 | 37 | 99 | 84 | 51 |

Bước limiter-mask tập trung ở `k = 0–3` (chuyển tiếp từ lệnh tại anchor: 119/103/51/16 bước) và ở điểm đổi segment (`k = 10` của `turn_left`, `k = 15–16` của `lateral`).

### (b) Khoảng trống giữa "bậc thang" và "ramp"

| Lớp | Số bước | L2 min | L2 max | ≤ 0,0375 | ≤ 0,05 |
| --- | ---: | ---: | ---: | ---: | ---: |
| exact | 2.502 | 0 | 1,1·10⁻¹⁶ | 2.502 | 2.502 |
| bậc thang | 81 | 0,0004 | 0,0759 | 61 | 73 |
| ramp | 349 | 0,0440 | 0,6928 | 0 | 1 |

- **Không có khoảng trống sạch theo L2.** Hai lớp chồng nhau trong `[0,044; 0,0759]`. Đây đúng là vùng chứa `0,05`: 8 bước bậc thang bị loại (5 bước góc của `turn_left` ở `k = 2`) và 1 bước ramp được giữ.
- Các khoảng trống lớn nhất của L2 nằm ở vùng `> 0,36`, không liên quan đến việc chọn ngưỡng.
- Nguyên nhân là trộn đơn vị: bậc thang tuyến tính tối đa `0,0375`, bậc thang góc tối đa `0,075`.
- **Một quy tắc tách theo trục tách hai lớp không sai bước nào:**

| Quy tắc khớp (bước không shield) | Bậc thang giữ /81 | Ramp giữ /349 | Phân loại sai | Bước giữ /2.932 |
| --- | ---: | ---: | ---: | ---: |
| `L2 ≤ 0,0375` | 61 | 0 | 20 | 2.563 |
| `L2 ≤ 0,05` (**hiện tại**) | 73 | 1 | 9 | 2.576 |
| `L2 ≤ 0,06` | 79 | 6 | 8 | 2.587 |
| `L2 ≤ 0,08` | 81 | 33 | 33 | 2.616 |
| `‖Δv_lin‖ ≤ 0,0375` **và** `|Δω| ≤ 0,075` | 81 | 0 | **0** | 2.583 |
| `max(‖Δv_lin‖/0,075, |Δω|/0,15) ≤ 0,5` (tương đương) | 81 | 0 | **0** | 2.583 |
| `‖Δv_lin‖ ≤ 0,05` và `|Δω| ≤ 0,10` | 81 | 2 | 2 | 2.585 |

Có thể chứng minh trực tiếp từ hàm `limit` ở mục 3: khi không có shield, lệnh đề xuất nằm trong các giới hạn kẹp và được giữ hai subtick, điều kiện `max(‖Δv_lin‖/b_lin, |Δω|/b_ang) ≤ 0,5` **tương đương** với "lệnh limited đạt đúng lệnh đề xuất ở cuối khoảng 100 ms". Ngưỡng này suy ra từ `a_lin`, `a_ang` và `dt` của repo, không phải hằng số tự chọn; nếu đổi giới hạn gia tốc thì ngưỡng đổi theo.

### (c) Số bước bị loại theo ngưỡng L2 (chỉ do limiter; bước shield bị loại ở mọi ngưỡng)

| Profile (bước không shield) | 0,01 | 0,02 | 0,03 | 0,04 | **0,05** | 0,06 | 0,07 | 0,08 | 0,10 | 0,15 | 0,20 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `advance` (317) | 32 | 29 | 26 | 24 | **22** | 21 | 20 | 20 | 19 | 13 | 9 |
| `slow` (569) | 60 | 57 | 54 | 47 | **43** | 40 | 40 | 40 | 39 | 37 | 30 |
| `stop` (600) | 76 | 72 | 63 | 60 | **60** | 60 | 60 | 60 | 59 | 55 | 40 |
| `lateral_left` (571) | 80 | 79 | 78 | 78 | **77** | 74 | 74 | 55 | 54 | 42 | 40 |
| `lateral_right` (301) | 90 | 86 | 86 | 85 | **84** | 83 | 83 | 78 | 73 | 65 | 60 |
| `turn_left` (574) | 82 | 80 | 78 | 73 | **70** | 67 | 65 | 63 | 62 | 59 | 55 |
| **Tất cả (2.932)** | 420 | 403 | 385 | 367 | **356** | 345 | 342 | 316 | 306 | 271 | 234 |

- Đường cong **phẳng** trong `0,04–0,07`: tổng số bước thay đổi `367 → 342`, tức ≈ 0,9% số bước không shield. Phần lớn bước bị loại có L2 lớn (trung vị `0,22`), nên **chọn τ trong vùng này ảnh hưởng ít tới tỷ lệ dữ liệu giữ lại**; nó chủ yếu quyết định cách xử lý bước bậc thang.
- Bước nhảy `0,07 → 0,08` (−26) do cụm `L2 = 0,0729` của `lateral` ở `k = 16`: phần dư bước hai sau khi đổi segment từ `(0,15; ±0,30)` sang `(0,30; 0)`.
- Lưới tổng hợp 581 trạng thái anchor cho cùng hình dạng: số bước bị loại trung bình mỗi nhánh tại `τ = 0,05` là 1,7 (`advance`), 1,6 (`slow`), 2,0 (`stop`), 4,2 (`lateral_*`), 2,9 (`turn_left`).

### (d) Trộn đơn vị m/s và rad/s

| Profile | Loại bởi limiter (`L2 ≤ 0,05`) | trong đó trục góc trội | `‖Δv_lin‖ ≤ 0,05` (bỏ ω) | lin `0,05` + ω `0,10` | không gian bánh `hypot(Δv_lin; 0,18·Δω) ≤ 0,05` | Chuẩn hóa ngân sách `≤ 1` |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `turn_left` | 70 | **54** | 45 | 65 | 65 | 62 |
| `advance` | 22 | 11 | 21 | 21 | 21 | 19 |
| `lateral_left` | 77 | 4 | 74 | 74 | 74 | 55 |
| các profile còn lại | — | 0 | không đổi | không đổi | không đổi | — |

- Với `turn_left`, 54/70 bước bị loại là do trục góc. Cùng một ngưỡng `0,05` có nghĩa là 0,67 ngân sách subtick ở trục tuyến tính nhưng chỉ 0,33 ngân sách ở trục góc, vì vậy bậc thang góc (tới `0,075 rad/s`) bị loại còn bậc thang tuyến tính tương đương thì được giữ.
- Quy đổi qua bán kính bánh `(L + W)/2 = 0,18 m` hoặc qua ngân sách limiter đều xếp lại `turn_left` (5–25 bước trên 600). Các profile thuần tuyến tính hầu như không đổi.
- Lỗi góc tích lũy cũng ảnh hưởng tư thế khác lỗi tuyến tính: `0,05 rad/s` kéo dài 3 s cho sai lệch hướng `0,15 rad`.

### (e) Nguyên nhân loại bỏ (`τ = 0,05`)

| Profile | Shield | Limiter | Giữ ở B |
| --- | ---: | ---: | ---: |
| `advance` | 47,2% | 3,7% | 49,2% |
| `slow` | 5,2% | 7,2% | 87,7% |
| `stop` | 0,0% | 10,0% | 90,0% |
| `lateral_left` | 4,8% | 12,8% | 82,3% |
| `lateral_right` | 49,8% | 14,0% | 36,2% |
| `turn_left` | 4,3% | 11,7% | 84,0% |
| **Tất cả** | **18,6%** | **9,9%** | **71,6%** |

- Shield gồm 612 bước `lidar_proximity_shield` và 56 bước `human_proximity_shield`.
- Shield chủ yếu do **tường**. Kịch bản w210 có người và không có người cho shield giống hệt từng bước (720/720 bước trùng cờ). Nhánh `advance` chạy thẳng theo hệ robot nên giữ yaw và `vy` của tiền tố MPPI rồi dạt vào tường (ví dụ anchor `(0,50; 0,27; 0,31)`).
- Theo kịch bản, tỷ lệ giữ ở B: w120 có người 60,6%; w120 không người 70,0%; w210 71,9% (cả hai); cửa `w090` 83,3%.

## 6. Bản ghi có đủ trường để tính lại mask sau khi thu?

- **Writer/shard `TASK 09.11` chưa tồn tại** ở HEAD: không có code shard, không có báo cáo 09.11, ROADMAP ghi 09.11 là bước kế tiếp. [EPISODE_SCHEMA.md](../../schemas/EPISODE_SCHEMA.md) cũng chưa định nghĩa cách lưu bản ghi nhánh. Vì vậy không kiểm được shard thật.
- **Bản ghi nhánh trong bộ nhớ** (`_execute_single_branch_from_reset`) **đủ** để tính lại mọi biến thể mask. Nó có `proposed_candidate_10hz`, `applied_limited_10hz`, `executed_realized_10hz`, `safety_intervened_10hz_mask`, `applied_matches_candidate_mask`, `intrainterval_change_mask`, `post_native_50ms` (`requested/filtered/limited/executed`, mask và lý do shield từng subtick) cùng `branching_config_sha256`.
- **Bản ghi nhãn** (`build_action_conditioned_label_record`) giữ `proposed`, `applied` và `executed` (values) cùng `safety_intervened_10hz_mask`. Như vậy vẫn tính lại được mask L2 hoặc mask tách trục với ngưỡng bất kỳ.
- Bản ghi nhãn **thiếu** các trường sau: giá trị `applied_match_tolerance_l2` đã dùng, `branching_config_sha256`, `post_native_50ms`, `intrainterval_change_mask` và lệnh tại anchor. Nếu writer chỉ lưu bản ghi nhãn thì mask hiện có không truy được ngưỡng tạo ra nó, và tiêu chí "đạt lệnh cuối khoảng" phải dựa vào luồng `limited` 50 ms của recorder native (TASK 09.11 yêu cầu ghi `requested/limited/executed`).
- **Đề xuất (chưa triển khai):** writer 09.11 nên lưu `applied_match_tolerance_l2`, `branching_config_sha256` và `post_native_50ms` cạnh bản ghi nhãn. Có thể lưu thêm L2 thô và `(Δvx, Δvy, Δω)` mỗi bước (30 × 4 float), dù các giá trị này suy ra được từ `proposed − applied`.

## 7. Quy ước `hold_100ms_two_50ms_subticks`

- **Code:** `iv_idx = (tick − anchor_tick) // subticks_per_10hz_interval`, với `subticks_per_10hz_interval = 100 ms / 50 ms = 2`, nên mỗi khoảng 100 ms áp cùng một lệnh đề xuất cho hai tick điều khiển. `applied_limited_10hz[k]` là trung bình theo thời lượng của đúng hai subtick đó.
- **Runtime:** cả 3.600/3.600 khoảng hợp lệ có đúng 2 subtick và cả hai đều có `requested == proposed[k]` (0 vi phạm). Mỗi khoảng chỉ hợp lệ khi `t_start + 100 ms` trùng mốc kết thúc một bước engine, nên hai subtick đều dài 50 ms.
- **Test phủ:** `test_horizon_consistency.py` kiểm `native_control_dt_ns = 50 ms` khớp `simulation.control_dt_ns` qua `validate_pre_collection_horizon_consistency`. **Chưa có test** khẳng định trực tiếp hai subtick mang cùng lệnh: T03 chỉ kiểm hình dạng `post_native_50ms` và `requested ≠ executed`.
- **Ràng buộc lúc chạy:** `execute_branch_family` không tự đối chiếu `sim_cfg.simulation.control_dt_ns` với `native_control_dt_ns`; chỉ cổng trước khi thu làm việc này trên config repo.

## 8. Phương án A và B, thiên lệch chọn mẫu

Khoảng cách được đo **tâm–tâm** giữa robot và người gần nhất tại mỗi bước 10 Hz (GT, chỉ dùng cho QA). Ngưỡng chính **1,20 m** là `narrow_space_psc.r_classic_m` trong [p5_protocol_v1.yaml](../../../configs/evaluation/p5_protocol_v1.yaml) (D15b đã duyệt). Độ nhạy kiểm thêm ở **0,82 m** (biên vùng mềm tránh người của MPPI: `0,18 + 0,25 + 0,07 + 0,32`) và **2,0 m**.

| Ngưỡng | Bước gần người ở A | Giữ ở B | Tỷ lệ giữ: gần | Tỷ lệ giữ: xa | Tỷ lệ gần trong bước bị loại do shield | … do limiter |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 0,82 m | 210 (5,8%) | 58 (2,3%) | **27,6%** | 74,3% | 22,2% | 1,1% |
| 1,20 m | 541 (15,0%) | 329 (12,8%) | **60,8%** | 73,5% | 30,5% | 2,2% |
| 2,00 m | 1.453 (40,4%) | 1.001 (38,9%) | 68,9% | 73,4% | 55,5% | 22,8% |

- **Giả thuyết thiên lệch được xác nhận bằng số đo.** Phương án B giữ 71,6% bước nói chung nhưng chỉ giữ 27,6% bước tương tác gần (< 0,82 m), tức B làm mất phần lớn tình huống mà WM cần học nhất.
- Thiên lệch đến **từ shield**, không từ τ: bước bị loại do limiter hầu như không gần người (1,1–2,2%). Thay τ trong `0,0375–0,08` không sửa được thiên lệch này.
- Theo profile (< 1,20 m, A → B): `advance` 89 → 21, `lateral_right` 83 → 26, `lateral_left` 91 → 58, `turn_left` 96 → 66, `slow` 90 → 66, `stop` 92 → 92.

## 9. Quyết định cần researcher

Ba thông số được trình bày tách riêng theo Researcher Decision Reporting Protocol.

### 9.1 `applied_match_tolerance_l2`

| Mục | Nội dung |
| --- | --- |
| Yêu cầu nghiên cứu | DOCX P3 (input "Chuỗi lệnh ứng viên cần đánh giá `[30, 3]`", nhãn tương lai 3 s); nhãn action-conditioned phải khớp can thiệp thực thi ([COMMON_CONTRACT](../../tasks/dataset/COMMON_CONTRACT.md)) |
| Thông số trong đặc tả | **Không có.** DOCX không định nghĩa dung sai hay đơn vị |
| Thông số trong code | `L2 = ‖applied_limited_10hz[k] − proposed[k]‖₂` trên `[vx, vy, ω]`, trộn m/s và rad/s; khớp khi không shield và `L2 ≤ τ` |
| Provisional | `τ = 0,05` (`provisional_pending_researcher_approval: true`) |
| Sai khác và nguyên nhân | `0,05` không nằm trên ranh giới vật lý nào: ranh giới đạt lệnh trong khoảng là `0,0375 m/s` (tuyến tính) và `0,075 rad/s` (góc). Hệ quả: 8 bước bậc thang góc bị loại và 1 bước ramp được giữ |
| Kết quả định lượng | Mục 5b–5d: τ trong `0,04–0,07` chỉ đổi ≈ 0,9% số bước; quy tắc tách trục đạt 0 lỗi phân loại; `turn_left` nhạy nhất |
| Căn cứ | Giải tích của `DriveProfile.limit` (mục 3); phát lại limiter trùng native tới `1e-16` |
| Phương án | **(T1)** giữ `L2 ≤ 0,05`; **(T2)** đổi số trong L2 (ví dụ `0,0375` hoặc `0,06`); **(T3)** tách trục `‖Δv_lin‖ ≤ 0,0375 m/s`, `|Δω| ≤ 0,075 rad/s`, tức `max(·/ngân sách) ≤ 0,5`; **(T4)** tiêu chí trực tiếp "subtick cuối của khoảng: `limited == requested`", không dùng τ |
| Ảnh hưởng | T1: đơn giản, không đổi code, lệch đơn vị (9 bước sai lớp). T2: 0,0375 loại thêm 20 bậc thang; 0,06 nhận 6 ramp. T3/T4: 0 lỗi, có cơ sở vật lý, cần đổi schema/config (hai ngưỡng có đơn vị, hoặc cờ boolean) và test; T3 phụ thuộc `a_lin`, `a_ang`, `dt`; T4 cần lưu luồng 50 ms |
| Câu hỏi | (1) "Khớp" nghĩa là "đạt lệnh đề xuất trong khoảng 100 ms" (T3/T4) hay "gần đúng theo một chuẩn" (T1/T2)? (2) Nếu T1/T2, chấp nhận trộn đơn vị m/s và rad/s hay chuẩn hóa trục góc? (3) Ghi đơn vị của τ thế nào? |
| TASK bị ảnh hưởng | 09.12 (windowing và mask loss), 09.11 (trường writer phải lưu), 09.13 (QA pilot) |

### 9.2 Mục tiêu loss chính (A hay B)

| Mục | Nội dung |
| --- | --- |
| Yêu cầu nghiên cứu | DOCX "Action-Conditioned Transition Dynamics": so sánh phản ứng người theo action, action-conditioned prediction |
| Thông số trong đặc tả | Không chọn giữa A và B |
| Thông số trong code | Lưu song song `requested_intervention_conditioning` (mask = `valid_horizon_mask`) và `applied_sequence_conditioning` (mask = `valid & matched`) |
| Provisional | Chưa chọn mục tiêu chính |
| Kết quả định lượng | B giữ 71,6% bước. Bước gần người còn 27,6% (< 0,82 m) và 60,8% (< 1,20 m), so với 74,3%/73,5% ở bước xa. Shield gây 18,6% loại bỏ và tập trung gần người/tường; limiter gây 9,9% và tập trung ở `k = 0–3` cùng các điểm đổi segment |
| Căn cứ | A học hệ quả của *lệnh đề xuất* qua limiter và shield, nên khớp với cách WM dùng lúc suy luận (đánh giá chuỗi ứng viên chưa đi qua shield). B học hệ quả của *chuỗi đã áp*, sạch nhân quả hơn nhưng bỏ đúng những bước shield can thiệp |
| Phương án | **(A)** A là chính; **(B)** B là chính; **(C)** A là chính, B là loss phụ hoặc tập đánh giá; **(D)** B có trọng số bù (importance weighting theo khoảng cách người) |
| Ảnh hưởng | A: giữ toàn bộ tương tác gần; nhãn hòa trộn hành vi shield vào "phản ứng với lệnh"; cần ghi rõ shield là một phần dynamics. B: giảm dữ liệu gần người khoảng 3,6 lần (< 0,82 m: 210 → 58 bước), có nguy cơ WM kém ở vùng nguy hiểm nhất. C/D: phức tạp hơn khi huấn luyện |
| Câu hỏi | (1) Shield có được coi là một phần "dynamics" mà WM phải học (A) không? (2) Chấp nhận mất khoảng 72% bước tương tác < 0,82 m ở B không? (3) Nếu chọn C/D, cố định tỷ trọng ở 09.12 hay để ablation? |
| TASK bị ảnh hưởng | 09.12 (mask/loss), 09.15 (giao thức đối chứng WM/MPPI), `D12b-MIX` (tỷ lệ nhánh) |

### 9.3 Quy ước giữ lệnh `hold_100ms_two_50ms_subticks`

| Mục | Nội dung |
| --- | --- |
| Yêu cầu nghiên cứu | Dataset 10 Hz, future 30 khoảng; robot điều khiển gốc 20 Hz |
| Thông số trong đặc tả | Không quy định cách ánh xạ lệnh 10 Hz sang tick 50 ms |
| Thông số trong code | Mỗi khoảng 100 ms giữ nguyên lệnh đề xuất qua 2 tick 50 ms; `applied` là trung bình hai `limited` |
| Provisional | `hold_100ms_two_50ms_subticks` |
| Kết quả định lượng | 3.600/3.600 khoảng đúng 2 subtick cùng lệnh. 85,3% bước không shield hoàn toàn không bị limiter can thiệp (cả hai subtick bằng lệnh). Chuyển tiếp lệnh luôn phân bố đúng 2 subtick nên ranh giới đạt lệnh là nửa ngân sách |
| Căn cứ | Khớp chu kỳ `control_dt = 50 ms` của MPPI và runtime; lệnh WM 10 Hz giữ bậc (zero-order hold) |
| Phương án | **(H1)** giữ zero-order hold 2 subtick; **(H2)** nội suy tuyến tính giữa các khoảng; **(H3)** áp lệnh ở subtick đầu, giữ lệnh trước đó ở subtick sau (trễ 50 ms) |
| Ảnh hưởng | H1: đơn giản, đã kiểm chứng. H2/H3: đổi mọi `applied`, tolerance và tái lập; cần chạy lại 09.09 |
| Câu hỏi | (1) Xác nhận zero-order hold 100 ms? (2) Có cần test hồi quy khẳng định hai subtick cùng lệnh và kiểm `control_dt` lúc chạy nhánh không (hiện chỉ có cổng trước khi thu)? |
| TASK bị ảnh hưởng | 09.09 (branch runtime), 09.12 (căn chỉnh action history `[20, 3]` và candidate `[30, 3]`) |

## Giới hạn

- **Mục 6:** chưa có writer 09.11, nên chỉ kiểm được bản ghi trong bộ nhớ.
- **Phạm vi fixture:** 5 kịch bản, chỉ ORCA, mỗi kịch bản 1 seed. Vận tốc tại anchor do tiền tố MPPI quyết định nên luôn đang chạy (`vx ≈ 0,44–0,55`); không có anchor đứng yên. Lưới tổng hợp (581 trạng thái, gồm `vx = 0`) bù phần limiter vì đã chứng minh trùng native, nhưng **không** bù tỷ lệ shield.
- **Tỷ lệ shield** phụ thuộc mạnh vào hình học hành lang và heading tại anchor; không ngoại suy cho phân bố production (`D18-QA`).
- **Ngưỡng gần người** 0,82/1,20/2,0 m đo trên GT tâm–tâm, chỉ để kiểm thiên lệch; không phải đề xuất metric.

## Tóm tắt

- **T03:** pass trên cả hai interpreter. Số liệu 14/12/29 của báo cáo 09.09 thuộc `H = 20` với nhánh `lateral_left`; số liệu 19/7/21 của evidence thuộc HEAD (`H = 30`, nhánh `lateral_right`). Cả hai đều tái lập chính xác, không liên quan D09.
- **Limiter:** giới hạn theo chuẩn vector với một hệ số chung cho ba trục (0,075 m/s và 0,15 rad/s mỗi subtick). `applied_limited_10hz` không chứa yếu tố vật lý.
- **Dung sai:** L2 liên tục nên không có khoảng trống. `τ = 0,05` gần ranh giới nhưng lệch đơn vị (9 lỗi phân loại); tiêu chí tách trục ở nửa ngân sách đạt 0 lỗi. τ trong 0,04–0,07 chỉ đổi khoảng 0,9% số bước.
- **A/B:** B giữ 71,6% bước nhưng chỉ 27,6% bước gần người < 0,82 m; thiên lệch đến từ shield, không phải từ τ.
- **Hold:** đúng 2 subtick cùng lệnh ở 100% khoảng, nhưng thiếu test trực tiếp.
