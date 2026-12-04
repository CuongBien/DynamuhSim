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
| **Đợt 1** · Khóa trọn `09.10` / P5 | `D15c-STL` | Định nghĩa `STL` (`P5.06`) | Trả `stl_value: null` (`undefined_in_pbl6_spec_separate_from_st`) | (A) Đồng nhất `STL = ST` (`stalled_time`); (B) Công thức riêng (nêu rõ); (C) Loại khỏi bảng P5 | — |
| **Đợt 1** · Khóa trọn `09.10` / P5 | `D15c-PLR` | Quy ước tử/mẫu `PLR` (`P5.09`) | Tạm tính `PL / L_ref` trên `S = 1`, `null` khi fail | (A) Giữ `PL / L_ref` (`≥ 1,0`, gần `1,0` là tốt); (B) Nghịch đảo `L_ref / PL` (`≤ 1,0`) | — |
| **Đợt 1** · Khóa trọn `09.10` / P5 | `D15c-JERK` | Công thức chính `average_jerk` (`P5.14`) | Xuất song song `jerk_vector_mps3` (`18,51 m/s³`) và `jerk_speed_mps3` (`8,03 m/s³`) | (A) Chốt `jerk_vector_mps3` làm chuẩn P5 (giữ `jerk_speed` đối chiếu 08F); (B) Giữ `jerk_speed_mps3` | — |
| **Đợt 2** · Khóa `09.12` (Windowing) | `D12a` | Mục tiêu conditioning chính, dung sai L2 và quy ước giữ lệnh (`P3.in.05`) | Tạm lưu cả 2 target (`requested_intervention` & `applied_sequence`), `applied_match_tolerance_l2 = 0,05`, `hold_100ms_two_50ms_subticks` | (A) Chính là `requested_intervention_conditioning` (học hệ quả có safety shield); (B) Chính là `applied_sequence_conditioning` trên bước khớp mask; chốt ngưỡng L2 và xác nhận hold 100 ms | — |
| **Đợt 2** · Khóa `09.12` (Splits) | `D18-SPLIT` | Quy mô `2k/5k/10k`, quota `val/test` cố định & điều kiện OOD held-out | Mốc tạm `2k/5k/10k` chưa chốt là `train-only` hay `total`; thiếu danh sách điều kiện OOD cố định | Chốt rõ: (1) `train-only` vs `total` (tránh `2k total - 2k eval = 0 train`); (2) quota cố định `val_id / test_id / test_ood`; (3) danh sách held-out OOD (Card/width/backend/H); (4) chính sách cửa sổ cụt terminal | — |
| **Đợt 3** · Pilot `09.13` → Prod `09.14` | `D12b-MIX` | Tỷ lệ trộn nhánh quan sát / can thiệp & ngoại lệ stress-test *(horizon `H=30` đã chốt)* | `action_branching_v1.yaml` tách `natural_closed_loop` và `interventional`; safety shield luôn bật | (1) Chốt tỷ lệ `observational : interventional` (và số nhánh/anchor); (2) Xác nhận có/không cho phép nhánh `stress_test_safety_disabled` | — |
| **Đợt 3** · Pilot `09.13` → Prod `09.14` | `D13-PROD` | Collider mặc định production & clip animation Quaternius *(hướng xoay vai đã chốt)* | Hỗ trợ song song `articulated` (`40/48` tổ hợp, physics `~3,3×`) và `fixed_cylinder` (`32/48`); chưa có clip sidestep/rotate riêng | (1) Chốt chế độ mặc định production (`articulated` hay hỗn hợp); (2) Chốt có tạo/nhập clip Quaternius sidestep/rotate hay giữ 3 clip hiện có | — |
| **Đợt 3** · Hậu-Pilot `09.13 → 09.14` | `D11-STORAGE` | Hồ sơ lưu trữ MPPI trace P2.3 cho tập production | Pilot giữ mặc định `pilot_full_p23` (21/21 trường, `~23,2 GiB`/1.000 ep); có sẵn bản nháp `compact` (`~2,87 GiB`/1.000 ep, `-87,6%`) | (A) Giữ full 21/21 cho cả production; (B) Full cho pilot + eval/audit, `compact` (chốt top-`K`) cho training shards | — |
| **Đợt 3** · Pilot `09.13` → Prod `09.14` | `D18-QA` | Tỷ lệ kịch bản/backend (gồm `scripted_noncoop`) & ngưỡng QA release | `p1_provisional.yaml` đang dùng phân bổ thử nghiệm; tỷ lệ `scripted_noncoop` đã chốt `20%` (`2026-12-04`), còn thiếu ngưỡng lọc QA | Chốt phân bổ Card × Width × Backend (ORCA/SFM/AVM/CSM) × H1–H3 và ngưỡng đạt/loại QA cho release v1 | — |
| **Đợt 3** · Phạm vi công bố (`09.13`) | `D01` & `P4.11/12` | Sai khác collider thực vs DOCX (`P1.08b CONFLICT`), kiểm chứng `late_hesitant`, `PI` & comfort | Runtime dùng `robot 0,242×0,227 m`, `human r=0,25 m`, `planning_margin=0,05 m` (DOCX ghi `b_r=0,35 m`, `b_h=0,60 m`); `P4.11` `UNVERIFIED`, `P4.12` `MISSING` | (1) Xác nhận dùng kích thước collider kiểm chứng khi công bố; (2) Xác nhận `P4.11` (đối chiếu người thật) và `P4.12` (`PI` + khảo sát) thuộc v1 hay loại trừ có tuyên bố | — |
| **Đợt 4** · Trước chạy Colab (`09.11C`) | `D19-EXEC` | Thực thi preflight native + Google Drive trên Colab Pro | Local `PASS_LOCAL` (`09.00E`); Colab **`NOT_EXECUTED_ON_COLAB`** | Chạy lệnh preflight ở mục [D19](#d19--localcolab-runtime-compatibility) trên Colab Pro CPU + GPU và nộp bộ `.tar.gz` + `.sha256` | — |
| **Đợt 4** · Trước chạy Colab (`09.11C`) | `D19-PARITY` | Chính sách tương thích Local–Colab & build ABI riêng | `preflight_dataset_runtime.py` đang yêu cầu exact match 10 trace GT | (A) Yêu cầu bit-exact (chỉ thu 1 nền tảng); (B) Cho phép dung sai định lượng (chốt ngưỡng pose/yaw/contact/depth) và/hoặc profile build riêng cho Colab | — |
| **Đợt 5** · Sim-to-Real (`09.15`) & DOCX | `09.15-REAL` | Hiệu chuẩn rig thật, LiDAR motion skew/latency & cập nhật DOCX v2 | Camera mount `0,50 m / +5°` là giá trị danh định; LiDAR `latency = 0 ms`, snapshot tức thời; DOCX master đóng băng | Khi có robot thật: (1) nhập pose/nhiễu đo thực tế; (2) chốt có cần motion skew / `latency > 0` cho LiDAR không; (3) đồng bộ DOCX v2 nếu phát hành | — |

---

## Chi tiết các hạng mục chưa giải quyết

### 1. `D15c` — Khóa 3 chỉ số P5 còn lại (`STL`, `PLR`, `average_jerk`) · Đợt 1 (`TASK 09.10`)

- **File liên quan:** [p5_protocol_v1.yaml](../../configs/evaluation/p5_protocol_v1.yaml) · [p5_protocol.py](../../src/narrow_nav/evaluation/p5_protocol.py) · [Báo cáo 09.10](../reports/dataset/TASK_09_10_REPORT.md).
- **Bằng chứng thực tế (T08 & T11 — TASK 09.10):**
  - `STL` (`P5.06`): Đặc tả nhắc tên ở phần Success nhưng không có công thức; code hiện xuất `stl_value: null` để tránh bịa định nghĩa.
  - `PLR` (`P5.09`): Đặc tả ghi `PLR ≈ 1,0` nhưng không nêu tử/mẫu; code đang tính `PL / L_ref` trên các ca `S = 1` (`1,0` trên đường thẳng, `1,099` khi đi vòng, `null` khi fail).
  - `average_jerk` (`P5.14`): Trên đường thẳng cả hai công thức cùng cho `3,90 m/s³`, nhưng trên quỹ đạo MPPI né người Mecanum, `jerk_vector_mps3 = 18,51 m/s³` cao hơn `2,3×` so với `jerk_speed_mps3 = 8,03 m/s³` vì `jerk_speed` bỏ sót thành phần đổi hướng dịch ngang.
- **Cần chốt:** Xác nhận 3 lựa chọn cho `STL`, `PLR` và `average_jerk` để chuyển `TASK 09.10` từ `READY_WITH_LIMITATIONS` sang hoàn tất trọn vẹn.

### 2. `D12a` — Action Conditioning · Đợt 2 (`TASK 09.12`)

- **File liên quan:** [action_branching_v1.yaml](../../configs/dataset/action_branching_v1.yaml) · [gt_primitives_v1.yaml](../../configs/dataset/gt_primitives_v1.yaml) · [TASK_09_12.md](../tasks/dataset/TASK_09_12.md) · [Báo cáo 09.09](../reports/dataset/TASK_09_09_REPORT.md).
- **`D09` đã chốt ngày `2026-12-04`** (target M1 `Dh = 4`, tích lũy từ anchor): xem [D09 — M1 Human Trajectory Target](#d09--m1-human-trajectory-target) trong phụ lục.
- **`D12a` (`P3.in.05` — Action Conditioning):**
  - Bằng chứng T03 & T05 TASK 09.09 trên `fa_head_on_w120`: nhánh `scripted_lateral_left` có `14/30` bước bị `lidar_proximity_shield` can thiệp và `4/30` bước cắt biên gia tốc (chỉ `12/30` bước khớp chính xác ứng viên ban đầu).
  - Cần chốt: (i) mục tiêu huấn luyện chính là `requested_intervention_conditioning` (học hệ quả thực tế dưới safety shield/limiter chuẩn trên toàn `valid_horizon_mask`) hay `applied_sequence_conditioning` (chỉ tính loss trên các bước khớp `applied_matches_candidate_mask`), (ii) dung sai `applied_match_tolerance_l2` (đang tạm `0,05`), và (iii) xác nhận quy ước `hold_100ms_two_50ms_subticks`.

### 3. `D12b-MIX`, `D13-PROD`, `D11-STORAGE` & `D18` — Pilot & Production · Đợt 2–3 (`TASK 09.12 – 09.14`)

- **`D12b-MIX` (Tỷ lệ nhánh hành động & stress-test):**
  - Phần đồng nhất horizon (`3,0 s`, `H = 30`, `dt = 0,10 s`, bỏ nối dài `20→30`) **đã chốt và triển khai**.
  - Còn mở: tỷ lệ pha trộn giữa mẫu `observational_natural_closed_loop` và mẫu `interventional_counterfactual` (cùng số nhánh trên mỗi anchor) cho pilot/production, và có/không cho phép nhánh `stress_test_safety_disabled`.
- **`D13-PROD` (Collider production & Animation Quaternius):**
  - Định hướng World Model dùng RGB–Depth + tư thế/xoay vai và cơ chế `articulated` (13 collider gắn xương, giảm `88,1%` overhang, mở `step_slide_rotate ±90°` trên `40/48` tổ hợp) **đã chốt hướng và kiểm chứng Local** ([Báo cáo 09.02R](../reports/dataset/TASK_09_02R_REPORT.md)).
  - Còn mở cho `09.13`: (i) chọn `articulated` (tốn physics `~3,3×`: `~33,6 ms/tick` vs `~10,1 ms/tick`) làm mặc định toàn bộ production hay dùng có chọn lọc theo hành lang hẹp, và (ii) có bổ sung clip Quaternius sidestep/rotate riêng hay giữ 3 clip `idle`/`walk`/`run` hiện có.
- **`D11-STORAGE` (Hồ sơ lưu trữ MPPI trace P2.3 sau pilot):**
  - [mppi_trace_v1.yaml](../../configs/navigation/mppi_trace_v1.yaml) giữ mặc định `pilot_full_p23` (đủ 21/21 trường) cho toàn bộ giai đoạn pilot (`~23,76 MiB`/ep 400 tick ≈ `23,20 GiB`/1.000 ep theo T07 09.08).
  - Sau pilot, chốt giữ nguyên `pilot_full_p23` hay duyệt `compact_training_candidate_provisional` (`~2,94 MiB`/ep ≈ `2,87 GiB`/1.000 ep, giảm `87,62%`, chỉ giữ top-`K` ứng viên) cho training shards.
- **`D18` (Quy mô dataset, Fixed Splits & QA Quotas):**
  - Xem yêu cầu bắt buộc tại [TASK_09_12.md](../tasks/dataset/TASK_09_12.md#work-packages) và [p1_provisional.yaml](../../configs/dataset/p1_provisional.yaml):
    1. Chốt cách hiểu mốc `2k / 5k / 10k` là **train-only** hay **total** (nếu giữ fixed eval `500/500/1000 = 2.000` mà gọi `2k total` thì sẽ còn `0` train).
    2. Chốt quota cố định cho `val_id`, `test_id`, `test_ood` và danh sách điều kiện held-out cho OOD (không chỉ khác seed).
    3. Chốt tỷ lệ phân bổ theo Scenario Card × Width × Backend (ORCA, SFM, AVM, CSM) × H1–H3, cách xử lý cửa sổ bị cắt terminal và ngưỡng QA đạt/loại. Riêng `scripted_noncoop` (`NC`) đã chốt `20%` số family ngày `2026-12-04`.

### 4. `D01` & `P4.11 / P4.12` — Xác nhận phạm vi công bố khoa học · Đợt 3 (`TASK 09.13`)

- **`D01` (`P1.05e`, `P1.07a`, `P1.08b CONFLICT`):** Collider thực tế đã kiểm chứng trong MuJoCo là robot `0,24164 × 0,22700 m` và người trụ `r = 0,25 m` (đường kính `0,50 m`, hoặc `articulated` 13 bộ phận), khác số danh định trong DOCX (`b_r = 0,35 m`, `b_h = 0,60 m / r_h = 0,30 m`), kèm `planning_margin_m = 0,05 m` tạm thời. Cần xác nhận chính thức sử dụng kích thước vật lý thực làm chuẩn khi viết báo cáo/bài báo.
- **`P4.11` & `P4.12`:** Xác nhận rõ cho phạm vi phát hành v1: (i) `P4.11` (`late_hesitant`) chỉ kiểm định nội bộ mô phỏng hay yêu cầu đối chiếu dữ liệu người thật, và (ii) `P4.12` (`Path Irregularity` và *Surveyed Human Rating*) có nằm trong bộ metric đánh giá v1 hay loại trừ minh bạch khỏi scope v1.

### D19 — Local–Colab Runtime Compatibility

- **Mốc chặn:** Đợt 4 (`TASK 09.11C` / trước khi thu dữ liệu trên Colab Pro).

- **Hiện trạng:** Cổng Local đã đạt `PASS_LOCAL` ([TASK_09_00E_REPORT.md](../reports/dataset/TASK_09_00E_REPORT.md), exact parity 10/10 giữa EGL và OSMesa). Cổng Colab hiện là **`NOT_EXECUTED_ON_COLAB`**, chặn trực tiếp [TASK_09_11C.md](../tasks/dataset/TASK_09_11C.md) và mọi đợt thu trên Colab Pro + Google Drive.
- **Yêu cầu binary & ABI đã khóa (từ 08F):**
  - Nền tảng `Linux x86_64`, `CPython 3.12.3`, `uv == 0.13.7`, `mujoco == 4.0.0`, `numpy == 2.5.4`, `shapely == 2.1.2`.
  - `jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl`: SHA-256 `76997cc89c2cbfd44fb7279925cfa2ac884a06802b14bd2c3f1bed8d8eebd94c` (cần tối đa `GLIBC_2.35`, `GLIBCXX_3.4.32`).
  - `pyrvo2-cp312-installed.tar.gz`: SHA-256 `9a14d2c641249502e056ddee80494acd77e63cdb9ac0443a4e0af6ab800f9617` (cần tối đa `GLIBCXX_3.4.29`).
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
    expected="<COMMIT_SHA_DA_PUSH_TREN_MUJOCO>"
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
- **Chính sách cần chốt sau khi có kết quả:** (1) Yêu cầu bit-exact (thu trên 1 nền tảng duy nhất) hay đặt ngưỡng dung sai định lượng cho `pose (m)`, `yaw (rad)`, `contact (ms)`, `depth (m)` khi trộn shard Local–Colab; (2) Cho phép hay không tạo profile build native riêng cho Colab nếu image Colab khác ABI/Python.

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
