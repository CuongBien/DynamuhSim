# DynamuhSim — Bộ TASK triển khai dataset Local + Colab

Nguồn gồm PBL6 DOCX (2), P1–P5, snapshot audit `eea92801ef7e653fbae0e37c9503f5fe1a0cccaf`, TASK 08F và hợp đồng TASK 09. Orchestration, feasibility witnesses, resume/merge và data scaling là yêu cầu triển khai bổ sung từ researcher. Closeout 09.00 và preflight 09.00E Local đã có bằng chứng. Cổng Colab chờ chạy thực tế. [Closeout](../../reports/dataset/TASK_09_00_REPORT.md) · [Kết quả và workflow 09.00E](../../reports/dataset/TASK_09_00E_REPORT.md)

Trạng thái mới nhất và thứ tự việc cần làm trước khi thu dữ liệu nằm ở [Bước tiếp theo để thu dữ liệu](../../ROADMAP.md#bước-tiếp-theo-để-thu-dữ-liệu).

## Cách sử dụng

1. Mở repository trong Codex, đưa DOCX gốc vào workspace hoặc đính kèm. Chọn model GPT-6.2 và reasoning effort High nếu giao diện Codex có tùy chọn tương ứng. Không có yêu cầu phải dùng một tên model nội bộ cụ thể.
2. Chạy từng file `TASK_*.md` theo dependency. Mỗi file đã chứa hợp đồng thực thi chung, có thể copy toàn bộ. Không gửi cả bộ một lượt. Nếu 09.00 đã xong, dùng prompt 09.00 kiểm delta, không làm lại vô ích.
3. Đọc báo cáo và xác nhận gate trước khi chạy task phụ thuộc. Task độc lập có thể làm song song bằng các nhánh/worktree riêng và tích hợp có test; nếu làm một mình, thứ tự file là thứ tự triển khai tham chiếu. 09.03/04/05 có thể làm song song, 09.06 hoàn thiện cross-sensor; 09.07–09.09 phụ thuộc observation/planner.
4. Chạy preflight Colab sớm; sau khi có recorder và collection manager, chạy notebook production. Colab không có nghĩa physics tự động chạy GPU. Mỗi máy thu range riêng, xuất immutable shard, coordinator merge/verify, không dùng live SQLite chung qua Drive.
5. Chỉ thu số episode researcher chỉ định sau 09.13. Cơ chế batch/resume không yêu cầu phải thu 10000 ngay. Quy mô pilot và release là cấu hình.

## Release protocol

- Cùng logical episode plan, split assignment và compatible release; stable planned ID, separate attempt IDs. Không đổi seed/config vì episode bị collision. Không overwrite valid canonical record.
- 1–100 Local, 101–200 Colab là ví dụ; có thể đảo hoặc chia ranges khác. Checkpoint từng shard nhỏ (gợi ý 10), commit sau read-back verify; mất phiên chỉ retry episode chưa durable. Một coordinator hợp nhất catalog, phát hiện conflict. Không auto-resume đồng thời nếu không có reservation.
- Tập 2000 và 10000: `D18-SPLIT` đã chốt ngày `2026-12-05` là số train-only, lồng nhau 2k ⊂ 5k ⊂ 10k, với fixed eval val_id 500 / test_id 500 / test_ood 1000; mốc 10k thu tổng 12.000 episode. OOD: backend `SFM` (đã xác minh) và card `IN_Crossing_Paths`, chốt `2026-12-06`; split `p1-v2` cài trong `splits.py` ([sổ quyết định](../../research/RESEARCHER_DECISION_REGISTER.md#bảng-tổng-hợp-lịch-giải-quyết-chỉ-gồm-các-mục-chưa-chốt)). Không tự điều chỉnh test theo kết quả model.
- Các case thành công/thất bại đều giữ nếu dữ liệu hợp lệ. Không ép outcome, không ép người hành xử phi vật lý. Tách case infeasible do giới hạn điều hướng khỏi lỗi baseline và lỗi simulator.

## Gate chính

| Gate | Tasks | Điều kiện |
|---|---|---|
| G0 | 09.00, 09.00E | Mapping + native preflight Local, Colab riêng |
| G1 | 09.01–09.03 | Plan ổn định, interaction feasibility, human profiles, GT |
| G2 | 09.04–09.06 | Sensors, calibration, causal observations |
| G3 | 09.07–09.10 | Fair MPPI, full trace, branch labels, evaluation |
| G4 | 09.11, 09.11B, 09.11C | Atomic recorder, resume, cross-platform merge |
| G5 | 09.12–09.13 | Valid windows, split/QA, native pilot |
| G6 | 09.14–09.15 | Immutable releases + WM training handoff |

## Kiểm tra profile camera theo TASK

Theo [D04-MOUNT](../../research/RESEARCHER_DECISION_REGISTER.md#d04-mount--góc-và-độ-cao-camera), tâm Depth cao `0,50 m` và ngẩng `5°`. Mọi [profile D435i](../../MUJOCO_D435I_DEPTH.md#chọn-profile-cảm-biến) thu cặp RGB–Depth clean gốc `640×480` và lưu RGB8, Depth uint16 mm nén lossless, kèm hiệu chuẩn và timestamp. Profile hậu tố VGA chạy mặc định `30 fps`. Ảnh `256×256` là cấu hình tham chiếu phía training. Phép biến đổi và feature do researcher chọn theo ablation rồi dùng lại khi triển khai robot. Augmentation chỉ chạy trên bản sao dùng cho train. Kết quả theo profile camera ngang tiếp tục là bằng chứng cho cấu hình cũ.

| TASK | Kiểm tra khi áp dụng profile camera ngẩng |
| --- | --- |
| 09.00, 09.00E | Đối chiếu quyết định với code rồi chạy smoke headless bằng cấu hình đã resolve trên từng nền tảng được dùng để thu. |
| 09.01, 09.02, 09.02V, 09.02R, 09.03 | Khóa cấu hình vào plan. Dùng thân/vai người trong ca Step–Slide–Rotate và vật cản thấp làm fixture cảm biến. Kiểm lại visibility GT theo góc mới, giữ nhãn tồn tại actor độc lập với visibility. |
| 09.04, 09.05, 09.06 | 09.04 cập nhật mounting và kiểm camera native. 09.06 kiểm ngoại chuẩn, phép chiếu, visibility và tracker. 09.05 cung cấp cùng frame `robot_base` cho ghép ego-motion. |
| 09.07, 09.08, 09.09, 09.10 | Chạy lại fixture costmap và an toàn với profile mới. Truy trace về hiệu chuẩn đã dùng, kiểm prefix chung và chạy lại các ca P5 có policy dùng cảm biến. |
| 09.11, 09.11B, 09.11C | Recorder lưu ngoại chuẩn đầy đủ và kiểm round-trip. Resume/merge kiểm fingerprint profile. Local và Colab kiểm cùng pose và phép chiếu trước khi trộn shard. |
| 09.12, 09.13 | Loader đọc đúng ngoại chuẩn theo episode. Pilot đo vật cản thấp, độ phủ thân/vai, occlusion, tracking và ảnh hưởng đến lệnh an toàn. |
| 09.14, 09.15 | Khóa profile vào release và đối chiếu chiều cao tâm quang học, góc ngẩng của rig thật với pose đã resolve. |

## CLI Master Episode Plan đã có

Từ repository root, dùng `python -m scripts.dataset.plan` với `qualify`, `dry-run`, `build`, `extend` hoặc `inspect`. Chạy `qualify` bằng native runtime Local và dùng cùng catalog đóng băng cho mọi tiến trình lập kế hoạch. Hướng dẫn, lệnh tái lập và kết quả 09.01 nằm trong báo cáo. Các nhánh và H1–H3 tại đây là kế hoạch kiểm định. [Báo cáo TASK 09.01](../../reports/dataset/TASK_09_01_REPORT.md)

## CLI thu dữ liệu

Mọi lệnh chạy từ repository root. Dùng một catalog và snapshot đã ghim. Sau khi đặt `OPENBLAS_NUM_THREADS=1`, `OMP_NUM_THREADS=1`, `MUJOCO_GL=egl` và bỏ DISPLAY/WAYLAND_DISPLAY, thử dry-run trước. Các range bên dưới dùng thứ tự **family đánh số từ 1** trong plan. Mỗi family tạo một episode tự nhiên và liên kết các nhánh của nó. Trong lần thử 09.11, `--phase pilot` chỉ chọn hồ sơ trace full.

```bash
catalog=data/catalogs/p1/v5/catalog.json   # dataset v1 (đóng băng)
plan=runs/integrate/release/plan_p1_v7.jsonl   # sha256 theo configs/dataset/dataset_v1_freeze.json
local_store=runs/task_pipe/local_smoke
persistent=runs/task_pipe/persistent
args=(--catalog "$catalog" --plan "$plan")
python -m scripts.dataset.collect collect "${args[@]}" --output "$local_store" \
  --range 985:985 --platform local --phase pilot --workers 1 --dry-run
python -m scripts.dataset.collect collect "${args[@]}" --output "$local_store" \
  --range 985:985 --platform local --phase pilot --workers 1
python -m scripts.dataset.collect verify "${args[@]}" --output "$local_store" --deep
python -m scripts.dataset.collect merge "${args[@]}" --output "$persistent" --source "$local_store"
python -m scripts.dataset.collect status "${args[@]}" --output "$persistent"
python -m scripts.dataset.windows build "${args[@]}" --store "$persistent" --index runs/task_pipe/windows.sqlite3
python -m scripts.dataset.windows sample "${args[@]}" --store "$persistent" --index runs/task_pipe/windows.sqlite3
```

`--count N` chọn thêm N family theo thứ tự plan. `--target-total N` chỉ bổ sung phần thiếu. `--train-size` dùng prefix train đã ghi trong header và giữ các split eval cố định. Khi giao cho nhiều máy, coordinator dùng `reserve` cấp family, rồi dùng `merge` xác minh từng shard. `snapshot` ghim membership. Colab dùng checkpoint theo lô và kiểm đọc lại ở Drive. [Notebook](../../../scripts/colab/production_collection.ipynb)

## Trạng thái TASK PIPE

| Hạng mục | Trạng thái |
| --- | --- |
| 09.10 và D15c | PASS. [P5](../../reports/dataset/TASK_09_10_REPORT.md) |
| D13-B | Loại khỏi dataset v1. D13-A giữ phạm vi 32/48. [Sidestep](../../reports/dataset/D13B_REPORT.md) |
| 09.11 | PASS Local. [Archive native](../../reports/dataset/TASK_09_11_REPORT.md) |
| 09.11B | PASS Local. [Resume và merge](../../reports/dataset/TASK_09_11B_REPORT.md) |
| 09.11C | READY_WITH_LIMITATIONS. Cổng D19-EXEC chờ bằng chứng Colab. [Nghiệm thu Colab](../../reports/dataset/TASK_09_11C_REPORT.md) |
| 09.12 | PASS Local. [Index và cửa sổ](../../reports/dataset/TASK_09_12_REPORT.md) |

## Trạng thái INTEGRATE (2026-12-08)

| Hạng mục | Trạng thái |
| --- | --- |
| Merge PIPE + D-WORLD-2 vào `mujoco` | PASS. Không xung đột. |
| Collider production | PASS. Plan `p1-v7`: 24.000/24.000 bản ghi `articulated`, 0 `fixed_cylinder`. |
| D13-B | Quyết định cuối 32/48, vì không có UAL. [D13-B](../../reports/dataset/D13B_REPORT.md) |
| Reset native | PASS. 1.841/1.841 case (17.024 lần reset), 12.000/12.000 family, 0 case loại. |
| Dataset v1 | Đóng băng: catalog `p1/v5` + plan `p1-v7`. [Bản ghi đóng băng](../../../configs/dataset/dataset_v1_freeze.json) |
| Smoke 8 card + bundle | Xem [báo cáo INTEGRATE](../../reports/dataset/INTEGRATE_REPORT.md). Dừng trước 09.13. |

Nghiệm thu TASK PIPE đạt **273 kiểm thử riêng biệt, 0 lỗi, 0 skip**. Bộ dataset và các ca native liên quan đạt 240 test, bộ trace và D11 đạt 31, lượt kiểm lại mã cập nhật đạt 8. JUnit tại `runs/task_pipe/`. Ruff sạch toàn repository.

## Danh sách TASK

| TASK | Tên | Dependency |
|---|---|---|
| 09.00 | Schema-to-code alignment & decision register | TASK 08F; DOCX gốc |
| 09.00E | Local & Colab runtime preflight | 09.00 (phần liên quan runtime) |
| 09.01 | Interaction-centric scenario generator & master episode plan | 09.00; 09.00E Local cho test native |
| 09.02 | Human cooperation H1–H3 & realistic motion diversity | 09.01; backend preflight |
| 09.03 | Ground truth & label primitives | 09.01; 09.02 cho behavior labels |
| 09.04 | Depth D435i & LiDAR simulation | 09.00E; 09.00 decision liên quan calibration |
| 09.05 | IMU, wheel encoders & odometry | 09.00E; core/runtime |
| 09.06 | Causal sensor synchronization, visibility & tracking | 09.03, 09.04, 09.05 |
| 09.07 | Fair MPPI baseline & physical interaction fixtures | 09.01, 09.04–09.06 |
| 09.08 | MPPI planning trace recorder | 09.07 |
| 09.09 | Closed-loop interaction & counterfactual action branches | 09.02, 09.06, 09.07, 09.08 |
| 09.10 | Termination, interaction events & evaluation | 09.01, 09.03; 09.07/09.09 cho fixtures |
| 09.11 | Unified episode runner, writer & reader | 09.01–09.10 (các gate bắt buộc) |
| 09.11B | Incremental collection manager, resume & cross-machine merge | 09.01, 09.11 |
| 09.11C | Colab production adapter & notebook | 09.00E, 09.11B |
| 09.12 | World Model windows, incremental index & fixed splits | 09.11B, 09.09, 09.03, 09.06 |
| 09.13 | Interaction pilot, QA & Local–Colab acceptance | 09.01–09.12; 09.11C Colab gate nếu dùng cloud |
| 09.14 | Production incremental collection & immutable releases | 09.13 production gate |
| 09.15 | Data-scaling readiness & Sim-to-Real validation handoff | 09.12, 09.13; snapshot from 09.14 |

