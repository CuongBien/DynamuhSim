# D13-PROD: mức sẵn sàng của người articulated — biên tường ORCA, luật QA guard, xoay thân trên, provenance clip

- **Ngày:** `2026-12-06` · **HEAD:** `b7a2337e` (dirty) · **Runtime:** native (`runs/native_runtime/venv`, Python `3.12.3`, MuJoCo `4.0.0`, `MUJOCO_GL=egl` trên Mesa Intel Iris Xe); `ruff` từ `.venv`.
- **Phạm vi:** chuẩn bị bật `articulated` theo chỉ dẫn D13-PROD. Chưa bật articulated, không chạy pilot hay production, không đổi tham số kịch bản P1.
- **Exit:** `NOT_READY_TO_ENABLE`. Hạ tầng đã cài và có test: biên tường ORCA đo được, luật QA guard, hồ sơ có phiên bản, SHA clip trong provenance. Ba điều chặn việc bật:
  1. Bước xác minh lớp (a) sai giả định. Xoay thân trên làm rộng phía tay vung, nên trong hành lang `1,20 m` người bị guard giữ đứng yên suốt pha xoay. Theo chỉ dẫn, dừng ở đây và báo cáo, không tự sửa.
  2. Lớp (b) sidestep `BLOCKED`: nguồn FBX không có clip sidestep.
  3. Biên tường chỉ giải quyết một phần, vì làn người của P1 nằm trong vùng biên. Ngưỡng guard chưa có.

> **Cập nhật `2026-12-06`, addendum D13-PROD (D13-A):** researcher đã quyết định các điểm mở. Kết quả cài đặt nằm ở mục [Addendum D13-A](#addendum-d13-a-quyết-định-researcher-2026-12-06). Exit của D13-A là `READY_WITH_LIMITATIONS`: hồ sơ v3 đã duyệt production, nhưng tiêu chí nghiệm thu JuPedSim (giảm ≥ `50%`) **không đạt**. Track D13-B chưa bắt đầu vì chưa có `humans/assets/source/ual/`. Các mục bên dưới là lượt đánh giá ban đầu, giữ nguyên làm bằng chứng.

## Quyết định áp dụng

| Mục chỉ dẫn | Cài đặt | Trạng thái |
| --- | --- | --- |
| Tăng khoảng cách tới tường của ORCA thêm khoảng nửa bề rộng vai | `humans.wall_margin_m` nở rộng mọi đa giác vật cản của ORCA (shapely, mitre). Bán kính người–người giữ `0,25 m`. Giá trị đo, không chọn tay: `0,10539 m` | Cài xong, hiệu quả một phần |
| Luật QA đếm substep bị guard chặn | `human_motion_guard_blocked` thuộc lớp Exclude (lỗi simulator, lặp lại khi chạy lại cùng seed). Ngưỡng `guard_blocked_substeps_max: null`, nên check báo `not_evaluated_threshold_pending` | Cài xong, chờ ngưỡng |
| (a) Xoay thân trên trên nền walk | `simulation.human_body_twist_mode: upper_body`: chuỗi `Abdomen 0,5` + `Torso 0,5` quay quanh trục đứng qua khớp; chân giữ bước theo hướng đi; collider theo xương; không thêm asset; xác định. Góc được làm mượt `smoothstep` trong `0,25 s` | Cài xong, **xác minh thất bại** |
| (b) Clip sidestep thật | `SidestepSelector` có hysteresis (vào/ra theo tỉ lệ vận tốc ngang/dọc và tốc độ) | **BLOCKED**: không có clip, chưa nối vào animator |
| Chạy lại test 09.02R, SHA clip vào provenance, tăng phiên bản hồ sơ | `clip_sha256` từng clip; hồ sơ `d13_articulated` v2 ghim SHA và đóng dấu vào config; 09.02R `7/7` PASS | Xong |
| Đo lại chi phí physics ở pilot T08 | Ghi trong hồ sơ (`physics_ms_per_tick: measure_in_pilot_t08`). Không ước lượng | Chờ pilot |

## File đã đổi

| File | Thay đổi |
| --- | --- |
| [human_animation.py](../../../src/narrow_nav/visualization/human_animation.py) | `UPPER_BODY_TWIST_CHAIN`, `UpperBodyTwist` (kiểm trọng số tổng `1`, cấm chuỗi chứa chân), `TwistState` (smoothstep, snapshot/restore), `SidestepThresholds` (bắt buộc hysteresis), `SidestepSelector`, `HumanAnimator.transition_s` |
| [human_visuals.py](../../../src/narrow_nav/simulation/mujoco/human_visuals.py) | Tham số `body_twist_mode`. `whole_body` giữ hành vi cũ (cộng offset vào yaw cả khung xương). `upper_body` giữ heading, áp `UpperBodyTwist` sau FK. Snapshot/restore của guard có thêm trạng thái xoay |
| [world_builder.py](../../../src/narrow_nav/simulation/world_builder.py), [adapter.py](../../../src/narrow_nav/simulation/mujoco/adapter.py), [configuration.py](../../../src/narrow_nav/simulation/configuration.py) | `BuiltWorld.human_body_twist_mode`; kiểm `upper_body` cần `quaternius`. Ở chế độ articulated, `source_sha256` có thêm mục `assets/humans/<nhân vật>/clips/<clip>`; `fixed_cylinder` giữ nguyên fingerprint đã qualify |
| [human_bundle.py](../../../src/narrow_nav/visualization/human_bundle.py) | `clip_sha256(clip)` và trường `Character.clip_sha256` |
| [orca.py](../../../src/narrow_nav/humans/backends/orca.py), [cooperation.py](../../../src/narrow_nav/humans/cooperation.py) | `wall_margin_m` (mặc định `0`, phải ≥ `0`), `_inflate`. Vùng tâm hợp lệ của controller hợp tác co thêm cùng biên. Với `0`, hành vi trùng HEAD |
| [release_qa.py](../../../src/narrow_nav/dataset/release_qa.py), [d18_splits_qa_v1.yaml](../../../configs/dataset/d18_splits_qa_v1.yaml) | Luật `human_motion_guard_blocked`, khóa `guard_blocked_substeps_max: null`. Thêm khóa làm đổi `split_config_sha256` và `plan_id` của plan `p1-v2` |
| [human_articulation_profile.py](../../../src/narrow_nav/dataset/human_articulation_profile.py) (mới), [d13_articulated_v2.yaml](../../../configs/dataset/d13_articulated_v2.yaml) (mới) | `load_profile` đối chiếu hồ sơ với code (chuỗi xoay) và asset (SHA clip), từ chối khi lệch; `apply_profile` đặt chế độ, biên ORCA và đóng dấu `simulation.human_articulation_profile` |
| [d13_articulated_readiness.py](../../../scripts/diagnostics/d13_articulated_readiness.py) (mới) | Lệnh `envelope`, `corridors`, `p1sweep`, `rotate` |
| Test mới | [test_d13_articulated_profile.py](../../../tests/unit/test_d13_articulated_profile.py), [test_d13_articulated_native.py](../../../tests/simulation/test_d13_articulated_native.py) |
| Tài liệu | [DATA_QA_PROTOCOL](../../benchmarks/DATA_QA_PROTOCOL.md), [EPISODE_SCHEMA](../../schemas/EPISODE_SCHEMA.md), [register](../../research/RESEARCHER_DECISION_REGISTER.md), [ROADMAP](../../ROADMAP.md) |

## Biên tường ORCA: đo, không chọn

Quy tắc: lấy max, trên cả hai nhân vật và quét clip walk ở `240 Hz`, của nửa bề rộng ngang của 13 collider (mỗi bên tâm, yaw thân `0`), rồi trừ bán kính đĩa ORCA `0,25 m`. Lệnh: `d13_articulated_readiness.py envelope --images`, `74,3 s` với 12 worker.

| Nhân vật | walk trái / phải (m) | idle max (m) | run max (m) |
| --- | --- | --- | --- |
| `casual_male` | **`0,3554`** / `0,3315` | `0,2920` | `0,4462` |
| `casual_female` | `0,3082` / `0,3030` | `0,2802` | `0,4282` |

`wall_margin_m = 0,35539 − 0,25 = 0,10539 m`, khớp mô tả "khoảng nửa bề rộng vai" trong chỉ dẫn. Run rộng hơn (`0,446 m`). Biên không phủ run, vì người trong P1 đi ở `0,8 m/s` và không có trạng thái run ở hành lang hẹp. Nếu muốn phủ run, đó là một quyết định riêng.

## Hiệu quả biên trong vòng kín

### Hai preset hành lang FA và phép thử 2×2

Lệnh `corridors` (V03–V06, ORCA, 100 tick, lệnh robot như T06 09.02R) và `corridors --lane-from-wall 0,35639`. Ô số là tổng substep bị guard chặn.

| Preset | Làn P1 (`0,33 m` từ tường), biên `0` | Làn P1, biên `0,105` | Làn `0,356 m`, biên `0` | Làn `0,356 m`, biên `0,105` |
| --- | --- | --- | --- | --- |
| V04 `fa_head_on_w120` (1 người) | `489` | `75` | `0` | **`0`** |
| V05 `fa_head_on_w090` (2 người) | `614` | `48` | `185` | **`0`** |

Quãng đường người đi tăng theo biên: V04 `2,78 → 3,33 m`, V05 `2,48/2,96 → 2,96/3,34 m`. V03 (`2,10 m`) và V06 (cửa `0,90 m`) không bị chặn ở mọi chế độ. Ba seed `90260–90262` cho kết quả giống hệt nhau, vì preset có vị trí cố định.

Nguyên nhân 75/48 substep còn lại: mọi lần chặn là cẳng tay phải (`col_forearm_r`) chạm tường. Compiler P1 đặt làn người FA ở `y = ±(W/2 − 0,33)`, tức cách tường `r + 0,08 m`. Con số này nhỏ hơn `r + biên = 0,355 m`, nên người xuất phát ngay trong vật cản đã nở; RVO2 không đẩy agent ra khỏi vật cản. Nửa bề rộng walk bên phải của nam là `0,3315 m`, vượt `0,33 m` khoảng `1,5 mm`. Dời làn ra `0,356 m` (chỉ để chẩn đoán, không đổi P1) thì về `0`. Ở V05, chỉ dời làn mà không có biên vẫn còn `185`, vì ORCA né người kia sát tường. Cả hai điều kiện đều cần.

### Quét toàn catalogue P1

Lệnh `p1sweep`: 49 case (6 card × bề rộng), H2 steady, robot chạy thẳng `0,35 m/s` theo kịch bản chẩn đoán (không phải MPPI), 200 tick, `814 s`. Chạy thêm một lượt đối chứng `--collider-mode fixed_cylinder` (`163 s`).

| Backend | articulated: tổng substep bị chặn (số case > 0) | fixed_cylinder: tổng (số case > 0) | Run lỗi articulated / fixed |
| --- | --- | --- | --- |
| ORCA, biên `0` | `58.798` (21/49) | `5.398` (11/49) | `0` / `0` |
| ORCA, biên `0,105` | **`18.503`** (13/49), giảm `68,5%` | `4.044` | `0` / `0` |
| AVM | `4.383` (4/42) | `2.241` (1/43) | `7` / `6` |
| CSM | `35.983` (20/37) | `6.484` (5/42) | `12` / `7` |
| SFM | `2.571` (14/42) | `43` (2/43) | `7` / `6` |

- Với biên, card `BC` về `0` ở mọi bề rộng (trước: `2.316–4.474` mỗi case). Còn chặn ở `fa_head_on_w090/w120` (`824`, `215`), `in_crossing_w120` (`138`), `mg_small_group` mọi bề rộng (`287–4.532`) và `ot_*` hẹp (`2.111`). Riêng `ot_*` giữ đúng `2.111` dù có hay không có biên: người bị kẹt cố định, không do tường hành lang.
- Quãng đường người đi: biên tốt hơn ở 14 case, như cũ ở 31, kém hơn ở 4. Case kém nhiều nhất là `fa_head_on_w090` (`5,32 → 4,07 m`): biên làm hành lang `0,90 m` quá hẹp cho hai đĩa ORCA.
- Backend JuPedSim không có biên ORCA nhưng cũng bị chặn khi articulated, nhất là CSM (`35.983`). Vì vậy luật QA guard cần cho mọi backend, không chỉ ORCA.
- **Run lỗi** `RuntimeError: synchronization footprint intersects geometry` (báo từ thư viện JuPedSim native). 19 run lỗi ở **cả hai** chế độ collider, tức không do articulated. Trong đó 18 là `nd_doorway_wait_*`, lỗi ở tick `138` khi robot chẩn đoán chạy thẳng đâm vào tường cửa. Chỉ **7** run lỗi riêng ở articulated: `fa_head_on_w090` SFM, `in_crossing_w090` AVM, `in_crossing_w120/w150` CSM, `mg_small_group_w090/w120/w150` CSM. HEAD `b7a2337e` cho cùng lỗi (kiểm trên bản `git archive` của HEAD), nên đây không phải hồi quy của task này. Trong release các run này rơi vào `invalid_infra`.

## Luật QA guard

`classify_release` đọc `human_motion_blocked_substeps`, tổng theo episode của `SimulationStepResult.human_motion_blocked_substeps`. Kết quả:
- vượt ngưỡng → `EXCLUDE_INFRA` với lý do `human_motion_guard_blocked`, `retry_expected_to_repeat = true` (chạy lại cùng seed sẽ lặp lại, nên lấp slot từ phần thu dư);
- ngưỡng `null` → `not_evaluated_threshold_pending`;
- thiếu evidence → `not_evaluated_no_evidence`;
- giá trị âm hoặc không phải số nguyên → `ValueError`.

Ngưỡng là quyết định của researcher. Hai bảng trên cho thấy cùng một bố cục có thể từ `0` lên hàng nghìn substep tùy backend và chế độ collider, nên ngưỡng nên đặt trên số đo của pilot.

## Lớp (a) xoay thân trên: kết quả xác minh

### Những gì đạt

- Không thêm trượt chân. Ở `0,8 m/s`, p95 trượt khi chạm đất của `upper_body` bằng không xoay: nam `0,127 m/s`, nữ `0,126 m/s`. `whole_body` (hành vi cũ) trượt nặng: median `0,41 / 0,61 / 0,80 / 1,02 m/s` ở `30 / 45 / 60 / 90°`. Đây là artifact RGB mà chỉ dẫn mô tả (cả người quay `90°` trong khi chân vẫn bước walk).
- Overhang skin–collider không đổi: max nam `0,0346 m`, nữ `0,0335 m`; p95 walk của nam tăng nhẹ `0,0163 → 0,0173 m`.
- Wiring vòng kín đúng (test N01, khoang mở `6 m`, guard bật): góc tăng đơn điệu, đạt đúng offset sau `0,25 s`, root giữ heading, `0` substep bị chặn.
- Ảnh render GPU (EGL, `runs/d13_articulated/images/`, 24 ảnh skin và collider, góc phối cảnh và từ trên xuống) cho thấy chân bước theo hướng đi, thân trên quay `90°`.

### Giả định sai: xoay thân trên không làm người hẹp lại

Clip walk vẫn vung tay trong khung ngực. Khi ngực quay `90°`, cú vung tay chuyển sang phương ngang. Nửa bề rộng walk (quét `240 Hz`):

| Góc xoay thân trên | nam trái / phải (m) | nữ trái / phải (m) |
| --- | --- | --- |
| `0°` | `0,355` / `0,331` | `0,308` / `0,303` |
| `+90°` | `0,523` / `0,216` | `0,437` / `0,202` |
| `−90°` | `0,231` / **`0,506`** | `0,211` / **`0,420`** |
| `−10°` | `0,352` / `0,368` | `0,304` / `0,328` |

Hàng `±90°` dương lấy từ lệnh `envelope`; hàng âm đo bằng cùng hàm `_envelope_job` của script (`("casual_male", "upper_body", -90.0)`, …).

Trong vòng kín (lệnh `rotate`: `fa_head_on_w120`, H1 `step_slide_rotate`, thiết lập T07 09.02R; controller hợp tác chọn offset `−π/2` với heading `−π`, nên phía phải, tức phía tay vung rộng, là phía tường):

| Chế độ | Biên / làn | Tick xoay | Substep bị chặn khi xoay | Góc đạt (rad) | Quãng đường người (m) |
| --- | --- | --- | --- | --- | --- |
| `whole_body` | mọi tổ hợp | `28` | `5` | (cả khung xương) | `2,02` |
| `upper_body` | làn P1, biên `0` hoặc `0,105` | `28` | **`700` / `700`** | `0,0012` | `1,65` |
| `upper_body` | làn `0,356 m`, biên `0` hoặc `0,105` | `28` | `674` | `0,1756` (≈ `10°`) | `1,68` |

Với guard, người đứng yên suốt pha xoay; góc dừng ở khoảng `10°`, đúng góc mà phía phải (`0,368 m`) vượt khoảng cách tới tường (`0,356 m`). Tắt guard thì lifecycle báo `executed human footprints overlap solid geometry`, tức tay xuyên tường thật. `whole_body` hẹp hơn trong pha xoay (bề rộng ngang nhỏ nhất `0,443 m`, khớp T07 09.02R) nhưng trượt chân như đã nêu.

Không tự sửa. Các cách sửa đều cần tham số mới: giảm biên độ vung tay khi xoay, giới hạn góc xoay thân trên, chọn chiều xoay quay tay vung ra xa tường, hoặc dùng clip đi ngang thật (lớp b). Test N01b ghi giới hạn này dưới dạng `xfail(strict=True)`; khi có cách sửa, test sẽ báo XPASS để gỡ đánh dấu.

## Lớp (b) sidestep: BLOCKED

- Các FBX Quaternius trong `humans/assets/source/` chỉ có `Clapping, Death, Idle, Jump, Punch, Run, RunningJump, Sitting, Standing, SwordSlash, Walk`, không có sidestep hay shuffle.
- Nguồn có clip di chuyển nhiều hướng là Quaternius Universal Animation Library (CC0). Gói này chỉ tải thủ công qua itch.io, dùng rig khác, và cần retarget trong Blender (máy chưa có Blender; `bpy 5.3` cần Python `3.13`).
- `SidestepSelector` và `SidestepThresholds` đã có và có test hysteresis. Ngưỡng là quyết định của researcher, nên selector chưa nối vào animator. Hồ sơ ghi `sidestep: {status: BLOCKED, clip: null, thresholds: null}`, và loader từ chối hồ sơ có clip mà thiếu ngưỡng, hoặc tên clip mà nhân vật không có.

## Provenance clip và phiên bản hồ sơ

- `clip_sha256` băm thời điểm mẫu, vị trí và quaternion xương (`float64` little-endian, kèm shape) cùng `loop`, `reference_speed_mps`, `seam_blend_s`. Dữ liệu clip lưu `float32`; test xác nhận đổi `1 ULP` là đổi SHA.
- SHA ghim trong [d13_articulated_v2.yaml](../../../configs/dataset/d13_articulated_v2.yaml) (`idle`, `run`, `walk` của cả hai nhân vật). `load_profile` từ chối khi asset trên đĩa lệch, và yêu cầu tăng `profile_version` rồi đo lại.
- Hồ sơ **v2** (v1 là chế độ articulated của 09.02R: xoay cả người, không biên ORCA). `profile_sha256 = e96ba090118d1e58b3238e26e7d85f7d1a65509c6f2eaff2734709e99b647abb` (tính lại mỗi lần nạp). `researcher_approved_for_production: false`, `upper_body_twist_verification: FAILED_ARM_SWING_WIDENS_WALL_SIDE`.
- Mục clip trong `source_sha256` chỉ thêm ở chế độ articulated. Catalog P1 ghim `mjcf_sources_sha256`, và `human_visuals` mặc định là `quaternius`, nên thêm vô điều kiện sẽ làm mọi catalog `fixed_cylinder` đã qualify bị `prepare_episode` từ chối. Clip vốn đã nằm trong digest `character.npz`.

## Phát hiện phụ

1. **Số baseline 09.02R đã cũ.** [Báo cáo 09.02R](TASK_09_02R_REPORT.md) ghi `195` substep ở `1,20 m` và `707` ở `0,90 m`. Cùng đường đo T06 (`HumanGeometrySession`, seed `90260`) trên HEAD `b7a2337e` (bản `git archive`, không có thay đổi nào của task này) cho `489` và `614`, trùng với cây làm việc. Số trong báo cáo 09.02R đo trên code cũ hơn.
2. Chế độ `fixed_cylinder` cũng có guard chặn (ORCA `5.398`, CSM `6.484` trên catalogue), không chỉ articulated.
3. Seed không đổi kết quả của preset V03–V06, vì vị trí cố định. Muốn đa dạng phải quét catalogue như trên.

## Chi phí

Không đo chi phí chính thức. Máy đang chạy một job khác (`~9` lõi) trong lúc chẩn đoán, nên ms/tick đo được (median ORCA articulated `76,6`, JuPedSim `63–72`) không dùng để kết luận. Theo chỉ dẫn, đo lại trong pilot T08, không ước lượng từ con số `3,3×` của 09.02R.

## Test

| Lệnh | Kết quả |
| --- | --- |
| `env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -rfs -p no:cacheprovider tests/unit/test_d13_articulated_profile.py` | `19 passed` |
| `… -m pytest -q -rfsxX -p no:cacheprovider tests/simulation/test_d13_articulated_native.py` | `4 passed, 1 xfailed` (N01b, giới hạn đã đo) |
| `… -m pytest -q -rfsxX -p no:cacheprovider tests/simulation/test_articulated_human_09_02r.py` | `7 passed` (T01–T07; overhang, trượt chân, hành lang, xoay vòng kín) |
| `… -m pytest -q -p no:cacheprovider tests/unit tests/dataset` | `380 passed` |
| `.venv/bin/ruff check .` | sạch |

Test đơn vị bao phủ: twist chỉ quay cây con ngực (chân, hông giữ nguyên từng bit; đường vai quay đúng góc; độ cao không đổi), chuỗi sai bị từ chối, `TwistState`, hysteresis của selector, `clip_sha256` ổn định và nhạy, `_inflate` (CCW, đúng biên), ORCA giữ tâm cách tường `r + biên`, luật QA guard, nạp/áp hồ sơ và 6 kiểu hồ sơ lệch. Test native: wiring xoay (N01), giới hạn xoay trong hành lang (N01b, xfail strict), provenance clip chỉ ở articulated (N02), biên giảm số chặn và về `0` khi làn ngoài biên (N03, V04 và V05).

## Giới hạn

- Robot trong `corridors` và `p1sweep` chạy kịch bản thẳng, không phải MPPI. Số chặn tuyệt đối sẽ khác trong pilot. Kết luận so sánh (có/không biên, articulated/fixed) không phụ thuộc điều này.
- `p1sweep` dùng H2 steady, một seed, 200 tick; không phủ `step_slide_rotate` trên toàn catalogue.
- Ảnh render chỉ kiểm bằng mắt, không có số đo ảnh.

## Cần researcher quyết định

1. **Lớp (a):** chọn một hướng cho xoay thân trên trong hành lang hẹp. Mỗi hướng là một tham số mới cần đo lại:
   - giảm vung tay theo góc xoay;
   - giới hạn góc;
   - chọn chiều xoay đưa tay vung ra xa tường;
   - giữ `whole_body` cho vật lý và chỉ dùng `upper_body` cho hình ảnh (khi đó collider không theo hình);
   - chờ clip đi ngang của lớp (b).

   Cũng cần xác nhận về mặt giải phẫu: quay thân trên `90°` mà hông không quay có chấp nhận được cho RGB không.
2. **Làn người P1:** compiler đặt làn FA cách tường `r + 0,08 = 0,33 m`, nhỏ hơn `r + biên = 0,355 m`. Có dời làn (đổi catalog và fingerprint, phải qualify lại) hay chấp nhận phần chặn còn lại cho QA xử lý?
3. **Ngưỡng `guard_blocked_substeps_max`**, nên đặt sau khi pilot đo phân bố.
4. **Biên cho backend JuPedSim** (CSM bị chặn nhiều nhất) có cần tương tự hay không.
5. **Sidestep:** duyệt tải UAL qua itch.io, cài Blender để retarget, và chọn 4 ngưỡng hysteresis.
6. **Biên có phủ run không** (`0,446 m` so với walk `0,355 m`).
7. Ghi chú: 7 run JuPedSim × articulated lỗi đồng bộ footprint là lỗi hạ tầng, đã được luật QA loại; cần theo dõi tỉ lệ này ở pilot.

## Addendum D13-A: quyết định researcher 2026-12-06

Exit: **`READY_WITH_LIMITATIONS`**. Hồ sơ [d13_articulated_v3.yaml](../../../configs/dataset/d13_articulated_v3.yaml) đã duyệt production (`researcher_approved_for_production: true`, `profile_sha256 07b4087d…`). Catalog đã qualify lại. Tiêu chí nghiệm thu JuPedSim không đạt (mục 4).

### Cài đặt theo từng mục

| Mục | Cài đặt | Kết quả |
| --- | --- | --- |
| 1. Lớp (a) không dùng cho v1 | Thêm `human_body_twist_mode: none` (bỏ qua độ lệch yaw; code `upper_body` giữ nguyên). Hồ sơ v3 khai báo `cooperation.release_excluded_variants: {step_slide_rotate: requires_sidestep_clip_v1_1}`. `build_capability_matrix`, `check_combination`, `filter_plan_combinations`, `resolve_cooperation_settings` nhận danh sách này. [cooperation_v1.yaml](../../../configs/dataset/cooperation_v1.yaml) không đổi, nên bằng chứng 09.02R vẫn hợp lệ | Ma trận `32/48` ở cả hai chế độ collider; lý do `requires_sidestep_clip_v1_1` |
| 2. Luật làn | `lane_from_wall = r + wall_margin + 0,001`, lấy từ hồ sơ qua `human_lane_from_wall`, với `r` và tốc độ max từ `scenarios.human_profile`. [p1_provisional.yaml](../../../configs/dataset/p1_provisional.yaml) trỏ tới hồ sơ v3. Compiler áp cho làn người mọi card (FA, BC, OT, MG; ND và IN vốn ở tâm); làn robot giữ nguyên. Validator [human_lanes.py](../../../src/narrow_nav/dataset/human_lanes.py) từ chối khi spawn, hai cực jitter hoặc goal gần tường hơn `r + biên`. Validator chạy ở `compile_catalog`, `MasterEpisodePlan` và `prepare_episode` | 49/49 case qualify; khoảng cách đầu mút nhỏ nhất `0,3564 m` ≥ `0,35539 m`; 14 case đổi làn |
| 3. Guard QA theo từng người | Kênh mới `human_motion_blocked_substeps_by_actor` trong `AdapterStepResult` và `SimulationStepResult` (tương thích v1; kiểm `max ≤ tổng ≤ Σ`). [release_qa.py](../../../src/narrow_nav/dataset/release_qa.py) lấy max qua người: `<25` bình thường, `25–249` giữ kèm cờ `guard_blocked_minor`, `≥250` `EXCLUDE_INFRA`. Thêm `guard_root_cause_strata` cho tầng `> 20%` | Ngưỡng nằm trong [d18_splits_qa_v1.yaml](../../../configs/dataset/d18_splits_qa_v1.yaml) (`qa.human_motion_guard`) |
| 4. JuPedSim | Cách A không khả thi qua API, xem dưới. Chuyển sang **cách B**: chỉ áp luật làn; `humans.wall_margin_m` đặt cho mọi backend để controller hợp tác giữ mục tiêu ngang và waypoint ngoài dải biên | **Nghiệm thu không đạt**, xem bảng dưới |
| 5. Biên theo episode | `episode_wall_margin` = max nửa bề rộng của các clip phát được ở tốc độ max cấu hình − `r`. Quy tắc chọn clip giống `HumanVisuals`: `walk` khi > `0,05 m/s`, `run` chỉ khi override. Bảng `envelope` (idle/walk/run) ghi trong hồ sơ | P1 (max `1,4 m/s`): walk → `0,10539 m`; không phủ run toàn cục |
| 6. Hồ sơ v3, chạy lại test, qualify catalog | v3 mới; v2 giữ làm hồ sơ lịch sử (vẫn nạp được). Catalog `runs/d13_v3_catalog/catalog.json` (`catalog_sha256 87cf6d2b…`); dry-run plan `p1-v2` 2000 family qua validator (`plan_id 4aa7bef4…`) | Xem mục Test |

### Vì sao cách A (inset walkable) không làm được

JuPedSim 04U dựng mỗi simulation trên **một** polygon. `apply_coupled_state` đồng bộ cả robot (external actor) lẫn người vào cùng polygon đó. Probe trên hành lang `1,20 m` cho kết quả:

| Hình học | Robot `r = 0,18 m` cách tường gốc `0,25 m` | Robot cách tường gốc `0,20 m` |
| --- | --- | --- |
| Gốc | OK | OK |
| Inset `0,105 m` | `synchronization footprint intersects geometry` | `synchronization footprint intersects geometry` |

Proxy robot không thể đối chiếu hình học gốc khi người dùng hình học inset. Giảm bán kính robot để bù sẽ làm người né robot gần hơn, tức đổi hành vi, nên không làm.

### Nghiệm thu p1sweep articulated (hồ sơ v3)

Lệnh: `d13_articulated_readiness.py p1sweep --profile configs/dataset/d13_articulated_v3.yaml --out runs/d13_articulated/p1sweep_v3.json` (196 run, `396 s`). So với lượt trước addendum (ORCA đã có biên, làn P1 cũ):

| Backend | Tổng substep bị chặn trước → v3 | Thay đổi | Run lỗi trước → v3 |
| --- | --- | --- | --- |
| ORCA | `18.503` → `3.487` | **`−81,2%`** | `0` → `0` |
| AVM | `4.383` → `4.305` | `−1,8%` | `7` → `7` |
| CSM | `35.983` → `32.030` | `−11,0%` | `12` → `12` |
| SFM | `2.571` → `4.355` | **`+69,4%`** | `7` → `7` |

- **"AVM/CSM/SFM giảm ≥ 50%": KHÔNG ĐẠT.** **"Run lỗi không tăng": ĐẠT** (cùng 26 run; 7 run riêng của articulated giống hệt trước).
- Phân loại theo luật guard mới trên 170 run chạy hết: `136` bình thường, `10` giữ kèm `guard_blocked_minor`, `24` loại (≥ `250` substep trên một người).
- Nguyên nhân đo bằng hook trên guard:
  - CSM và SFM: cẳng tay chạm tường khi agent JuPedSim né hoặc vào góc. Walkable không inset, nên đĩa người vẫn đi sát tường lúc né (ví dụ `bc_blind_corner_w150` CSM tại góc `(3,83; 1,625)`).
  - AVM `mg_small_group_w120`: bàn chân và cẳng tay hai người chạm nhau. Luật làn dời hai làn MG ở `1,20 m` còn `±0,244 m`, nên hai người đi ngược chiều cách nhau `0,488 m`, nhỏ hơn hai lần `r`. Đây là tác dụng phụ của luật làn ở MG hẹp.
- Robot trong sweep vẫn chạy thẳng theo kịch bản, không phải MPPI. Số tuyệt đối sẽ khác ở pilot.

### Quyết định tạm (quy tắc mặc định: giữ dữ liệu + gắn cờ, ghi lại, tiếp tục)

1. **Nghiệm thu JuPedSim không đạt** nhưng không vi phạm invariant. Hồ sơ v3 giữ trạng thái duyệt theo quyết định researcher. Episode bị chặn nhiều do luật guard xử lý (loại ≥ `250`, cờ `25–249`). Tầng vượt `20%` ở pilot sẽ mở task root-cause theo mục 3.
2. Không có bằng chứng guard theo từng người (caller cũ) → **giữ kèm cờ `guard_not_evaluated`**; không dùng tổng nhóm thay cho max.
3. Chế độ `fixed_cylinder` kiểm guard chung cho cả nhóm, nên mỗi lần chặn được tính cho **mọi người đang di chuyển**.
4. Làn robot không đổi; luật chỉ áp cho làn người như quyết định ghi.
5. `humans.wall_margin_m` đặt cho **mọi** backend. ORCA nở tường; controller hợp tác của mọi backend dùng nó cho vùng tâm (mục tiêu ngang, waypoint). JuPedSim bỏ qua khóa này trong tham số native.
6. Waypoint: plan hiện chưa mang biến thể chuyển động, nên waypoint `turn` được kiểm lúc chạy bởi `CooperationController` (vùng tâm có biên → `ConfigurationError`). Validator plan kiểm spawn, jitter và goal.
7. Không sửa `cooperation_v1.yaml`; loại trừ đi theo hồ sơ có phiên bản. Matrix không có loại trừ giữ nguyên `matrix_sha256` cũ.
8. Văn bản "addendum D18-QA mục 6" không có trong repo. Catalog qualify vào `runs/d13_v3_catalog/` (không ghi đè catalog cũ) và kiểm bằng dry-run plan `p1-v2`. Chọn vị trí catalog production chính thức để researcher quyết.
9. Câu D01 trong [release_scope_v1.yaml](../../../configs/dataset/release_scope_v1.yaml) vẫn mô tả trụ `r = 0,25 m`; có articulated thì cần `release_scope_v2` và quyết định researcher. Chỉ cập nhật ghi chú, không sửa câu.
10. N01b giữ `xfail(strict=True)` với lý do mới. D13-B sẽ đổi test này sang whole-body yaw + clip sidestep, làn và biên mới, và test phải XPASS.

### Test sau addendum

| Lệnh (runtime native, `env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q -p no:cacheprovider …`) | Kết quả |
| --- | --- |
| `tests/unit/test_d13_articulated_profile.py` (luật guard theo người, tầng root-cause, hồ sơ v3, biên theo episode, ma trận `32/48`, validator làn, hợp đồng đếm theo người) | `33 passed` |
| `tests/simulation/test_d13_articulated_native.py` (N03: làn v3 + biên → `0` chặn ở V04/V05, làn cũ không biên bị chặn và đếm theo người nhất quán; N04: `none` bỏ qua offset) | `5 passed, 1 xfailed` |
| `tests/unit tests/dataset` | `394 passed` |
| `tests/simulation tests/integration` (gồm 09.02R T01–T07) | `350 passed, 4 skipped, 1 xfailed` (skip là các cổng stock interpreter vốn có) |
| `.venv/bin/ruff check .`, `git diff --check` | sạch |

### D13-B

**Chưa bắt đầu.** `humans/assets/source/ual/` chưa có; theo quyết định, track chỉ bắt đầu khi researcher đặt thư mục này. Hồ sơ v3 ghi `sidestep.status: DEFERRED_V1_1`.

### Cần researcher xem

- Tiêu chí JuPedSim không đạt bằng cách B. Hai nguyên nhân đo được (tay chạm tường lúc né; hai làn MG `1,20 m` cách nhau `0,488 m`) gợi ý cần quyết định riêng cho MG hẹp và cho cách giữ biên của JuPedSim. Mọi hướng đều là tham số hoặc thay đổi API mới.
- Câu D01 cho release có articulated (`release_scope_v2`).
- Vị trí catalog production chính thức (mục 8).
