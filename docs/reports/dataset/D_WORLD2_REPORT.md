# D-WORLD-2 · Catalog p1/v4 và plan p1-v6

Commit gốc `adafdf7a2faef484bd8167d2c0ce6778f6d4938f`. Qualification chạy trong worktree riêng trên nhánh `feat/d-world-2`, với tối đa 10 tiến trình `spawn` và 4 GiB không gian địa chỉ mỗi worker. BLAS và OpenMP dùng một thread, không dùng DISPLAY hoặc WAYLAND_DISPLAY. Venv và journal của D-WORLD được đọc từ checkout gốc. Mọi journal D-WORLD-2 được ghi dưới `runs/d_world2/`.

Catalog `p1/v4` có **1.823 case và 1.808 hình học duy nhất**, tăng 538 case và 538 hình học so với `p1/v3`. SHA-256 của cả ba catalog v1–v3 và MANIFEST giữ nguyên. Plan `p1-v6` giữ 10.000 family train, 500 val ID, 500 test ID và 1.000 test OOD, trong đó mỗi trục OOD có 500 family. NC là **2.295/12.000 (19,125%)**. [Catalog](../../../data/catalogs/p1/v4/catalog.json) · [MANIFEST](../../../data/catalogs/p1/v4/MANIFEST.json) · [Sổ quyết định 3e](../../research/RESEARCHER_DECISION_REGISTER.md#3e-d-world-2--phạm-vi-dataset-v1--2026-12-08)

## Ước lượng trước khi chạy

| Pha | Ước lượng local | Cơ sở |
| --- | --- | --- |
| Thử FP và các ô thiếu | 4–9 phút với 10 worker | Một rank hash mỗi ô, đến năm replay native nếu đạt NC |
| FP và các ô thiếu | 75–150 phút với 10 worker | 120 FP và tối đa 40 mục tiêu IN/OS, tùy tỷ lệ qua witness và replay |
| Bù hình học và cập nhật plan | 90–200 phút với 10 worker | Ước lượng 175–230 hình học bổ sung, chủ yếu BC và ND, sẽ chốt sau plan nháp có FP |
| Cổng bản phát hành | 15–35 phút | Dựng hai lần, kiểm toàn bộ dataset, kiểm snapshot 24.000 bản ghi |

## Cách dựng và kiểm định

- **Bảo toàn dữ liệu.** Catalog v4 giữ payload, ID và hình học của mọi case v3. Mỗi case mới có bản ghi witness nominal/NC, replay của NC và các backend hợp tác, lý do loại cặp và fingerprint đầu vào. Dấu vết kỹ thuật của v4 nằm tại `world_diversity_v2`. Các pha ghi theo khóa từ catalog gốc, mã nguồn và phiên bản native.
- **Trần hình học.** Plan nháp lập quota cho từng card và ô danh định. Mỗi ô cần tối thiểu `ceil(F/30)` hình học train và một hình học cho mỗi phần eval có quota. Phần thiếu để đạt TB 12 được tính theo tổng card. Phân bổ thêm theo tỷ lệ qua cổng đã đo để tận dụng các lớp bề rộng đủ khả năng. Plan cấp chỗ trong ô ban đầu trước. Khi ô đạt trần 40, family dư chuyển tới bề rộng đủ điều kiện gần nhất cùng card, backend và lớp H/NC. Mỗi lần chuyển được ghi ở `world_diversity_v2.geometry_quota_transfers`.
- **FP.** World MuJoCo ghép hành lang và nhánh L, hành lang với ngã T dẫn vào phòng, hoặc hành lang ghép phòng qua cửa. Các vùng spawn và goal được ghi theo frame world, theo mét. Nhãn bề rộng lấy theo đoạn hẹp nhất trên đường tham chiếu rồi ánh xạ vào lớp danh định. Cửa được lấy mẫu từ phần khả thi của khoảng cho phép, với khe 1,06–1,18 m và tường 0,10–0,25 m. Cổng kiểm chiều dài khả thi 6–16 m và ít nhất một route người cắt đường tham chiếu. [HuNavSim](https://arxiv.org/abs/2305.01303) · [Arena 4.0](https://arxiv.org/abs/2409.12471) · [ProcTHOR](https://arxiv.org/abs/2206.06994) · [HSSD](https://arxiv.org/abs/2306.11290)
- **IN và OS.** IN dịch tâm giao lộ vật lý dọc trục X trong khoảng ±0,90 m, dùng hai nhánh vuông góc dài 3,50–6,00 m và bù điểm đầu/cuối theo hash. OS_CIRCLE phòng 6 × 8 m có vòng 2,00 m và 3–5 người. Các phòng OS_CIRCLE 8 × 10 m và 10 × 12 m giữ dữ liệu đã phát hành. OS_CONVERGE mới lấy ba người từ biên, đi tới ba vị trí tụm trong vùng cắt và rời đi qua các điểm riêng. [HuNavSim](https://arxiv.org/abs/2305.01303) · [CrowdNav](https://arxiv.org/abs/1809.08835) · [Arena 4.0](https://arxiv.org/abs/2409.12471)
- **Quyết định tạm về novelty.** Thuật toán chọn hình học có max IoU nhỏ nhất trong các ứng viên đủ điều kiện tầng đang thiếu nhất. Tập so sánh trong bước chọn gồm hình học cùng card còn đủ điều kiện train và thu hẹp khi giữ chỗ eval. Sau khi phân family, max IoU được tính lại trên các hình học train thực sự có family. Dùng lưới chiếm chỗ 0,10 m. Mục `world_diversity_v2.eval_iou_by_geometry` khóa theo `geometry_sha256`, ghi `split`, `part`, `iou_max_train`, `by_card` và `used_in_plan` cho mọi hình học được gán eval. Giá trị `null` biểu thị trục card IN không có hình học train cùng card.
- **Độ phức tạp.** `complexity_v3` có chiều dài đường khả thi, số người gần, bề rộng thông thủy nhỏ nhất dọc witness, số người có route cắt đường robot và khoảng cách đồng thời không quá 1,5 m, cùng tỷ số diện tích footprint vật cản nằm trong không gian đi lại trên diện tích tự do. Ngưỡng tam phân vị ghim trong MANIFEST. Thẻ dùng để báo cáo. [BARN](https://arxiv.org/abs/2008.13315)

## Kết quả qualification

| Pha | Yêu cầu và thời gian ước lượng | Ứng viên đã xét | Đạt | Loại | Thời gian theo log | RSS đỉnh |
| --- | --- | ---: | ---: | ---: | --- | ---: |
| Lô thử | Một rank, 4–9 phút | 15 | 8 | 7 | 1,64 phút | 456,5 MiB |
| FP, IN và OS | 158 case, 75–150 phút | 345 | 157 | 188 | 7,06 phút ở lượt đầu và 31,35 phút sau resume | 458,2 MiB |
| Bù hình học vòng 1 | 383 case, trần 1.915 lượt, 134–306 phút | 876 | 358 | 518 | 60,65 phút | 665,2 MiB |
| Bù hình học vòng 2 | 25 case, trần 125 lượt, 9–20 phút | 68 | 23 | 45 | 6,55 phút | 531,3 MiB |
| Rà vòng 3 | 0 lượt theo ngân sách còn lại | 0 | 0 | 0 | Tính lại plan nháp | — |

Tổng số của ba pha tạo release là **1.289 lượt, 538 case đạt và 751 case loại**. Lô thử dùng chung cache với pha đầu. Tổng thời gian theo các mốc log là khoảng 107 phút, gồm lô thử và lượt trước resume. Môi trường dùng CPython 3.12.3, MuJoCo 4.0.0, Shapely 2.2.0 và JuPedSim 1.4.2+task04u. Journal cũ khớp nguyên 332 case P0 và 399 case P1 kế thừa. Khi sửa tâm giao lộ và nhóm CONVERGE, hai witness FP/OS_CIRCLE mẫu biên dịch lại trùng JSON sau khi bỏ số đo RSS. Tiếp tục từ cache FP/OS_CIRCLE và chạy lại ứng viên IN/CONVERGE đã đổi.

| Hạng mục | Kết quả cuối |
| --- | --- |
| Trần train | Đạt ở cả bảy card. TB cao nhất là 11,81 ở BC, max toàn plan là 40. |
| Ô thiếu train | BC 1,20 m có 6 hình học train so với mục tiêu 10, thêm 3/40 ứng viên và 37 lượt thiếu witness. MG 2,10 m có 6 so với mục tiêu 12, thêm 0/90, gồm 87 lượt thiếu khoảng cách endpoint và 3 lượt thiếu witness. Chuyển 45 và 116 family tương ứng sang bề rộng kề. |
| IN | Bù 20 hình học. Mỗi bề rộng có 8 biến thể từ D-WORLD và D-WORLD-2 cộng 1 case kế thừa. Chỉ ở trục card của test OOD. |
| OS_CIRCLE 6 × 8 m | Đạt 15 case sau đủ 80 lượt cho mục tiêu thiết kế 16. Loại phần thiếu khỏi dataset v1 vì 54 lượt trượt khoảng cách endpoint và 11 lượt thiếu witness. |
| OS_CONVERGE | Mỗi phòng 8 × 10 và 10 × 12 m thêm đúng một case có witness và replay NC đạt. |
| FP | Đạt 141 hình học, gồm 120 ngã T/phòng, 11 góc L và 10 cửa/phòng. Có 123 hình học train và nhận 1.429 family train, 72 family trong mỗi val ID, test ID và trục SFM của test OOD. |
| Độ phức tạp | Tính lại năm yếu tố cho 1.823 case. Q1/Q2 của `crossing_count` là 0/1 và của `static_obstacle_ratio` là 0/0,0010633. |
| Loại khỏi dataset v1 | Approaching, Accompanying, bottleneck xếp hàng, nhiễu tham số kiểu HuNavSim 2.0, OS_MIRROR và lật ảnh train nhận 0 case hoặc phép biến đổi mới. Các lý do khóa trong quyết định 3e. |

### Giới hạn novelty đo được

Ở các cohort thực sự có family, 35/70 hình học val ID và 27/66 hình học test ID có max IoU ≤0,85. FA, FP, MG, ND và OT đạt ít nhất một nửa ở mỗi split. BC đạt 0/5 ở cả hai split. Trong 136 hình học BC, quota và trần trung bình buộc tối thiểu 120 hình học vào train. Một hình học eval chỉ có thể thấp hơn hoặc bằng 0,85 nếu có tối đa 15 láng giềng trên ngưỡng trong toàn card. Chỉ 2 hình học thỏa điều kiện cần này, trong khi hai cohort BC hiện có cần tổng ít nhất 6 hình học đạt. OS đạt 7/32 ở val ID và 4/28 ở test ID. Với train đã cấp, 17/24 ô OS thiếu ứng viên có max IoU ≤0,85, kể cả khi đối chiếu toàn bộ case trong ô với train cùng card. Các quota eval giữ nguyên.

## Kiểm chứng và lệnh tái lập

Bộ `tests/dataset` chạy theo sáu shard và đạt **194 test, 0 lỗi, 0 skip**. Lượt kiểm tra đầu bắt được lỗi lấy lại thứ tự trước chuyển quota khi dựng tập train lồng nhau. Sau khi cố định thứ tự theo slot đã lập, cổng kiểm chứng xác nhận cả ba prefix và lịch của mọi split. `ruff check --no-cache .` đạt. Hai bản dựng cuối với `PYTHONHASHSEED=31` và `98` khớp từng byte. Catalog chính thức có cùng byte và MANIFEST ghi cây sạch. SHA-256 của tệp catalog là `4f58f9b9f2b08675b8c5999a4020edbf366fc6a3bf024fc39c318cf8c6af934d`.

Các lệnh `dry-run`, `build` và `inspect` đều đạt. Snapshot `runs/d_world2/plan_p1_v6.jsonl` có **24.000 bản ghi** và thêm một dòng header. `inspect` kiểm đúng số lượng, định danh plan `ac993d0bcd1b1717f86ac0dfda760a1be8a5e072b7b151cf019c9009938fa920` và cùng header với `dry-run`. Smoke `prepare_episode` biên dịch đúng geometry hash và roster từ bảy bản ghi thật, gồm ba recipe FP, IN, ND, OS_CIRCLE 6 × 8 và OS_CONVERGE.

Các lệnh bên dưới chạy từ worktree D-WORLD-2. Đường dẫn venv tuyệt đối giữ đúng môi trường gốc và `PYTHONPATH` ưu tiên mã của worktree.

```bash
dw_python=/home/haduckien/nav_ws/runs/d_world_venv/bin/python
export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/src:$PWD"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
unset DISPLAY WAYLAND_DISPLAY
work=runs/d_world2

"$dw_python" -m scripts.dataset.world2_qualify --work-dir "$work" --workers 10 \
  --batch-ranks 2 --output "$work/initial_qualified.json"
stages=("$work/initial_qualified.json")
for n in 1 2; do
  "$dw_python" -m scripts.dataset.world2_release --qualified "${stages[@]}" \
    --draft "$work/round_${n}_targets.json"
  "$dw_python" -m scripts.dataset.world2_qualify --work-dir "$work" --workers 10 \
    --batch-ranks 2 --targets "$work/round_${n}_targets.json" \
    --prior "${stages[@]}" --output "$work/round_${n}_qualified.json"
  stages+=("$work/round_${n}_qualified.json")
done
PYTHONHASHSEED=31 "$dw_python" -m scripts.dataset.world2_release \
  --qualified "${stages[@]}" --preview "$work/v4_verified.json"
PYTHONHASHSEED=98 "$dw_python" -m scripts.dataset.world2_release \
  --qualified "${stages[@]}" --preview "$work/v4_verified_repeat.json"
cmp "$work/v4_verified.json" "$work/v4_verified_repeat.json"

D_WORLD2_TEST_CATALOG="$work/v4_verified.json" "$dw_python" -m pytest -q tests/dataset
"$dw_python" -m scripts.dataset.world2_release --qualified "${stages[@]}" \
  --release-dir data/catalogs/p1/v4
catalog=data/catalogs/p1/v4/catalog.json
"$dw_python" -m scripts.dataset.plan dry-run --catalog "$catalog" --size 24000
"$dw_python" -m scripts.dataset.plan build --catalog "$catalog" --size 24000 \
  --output "$work/plan_p1_v6.jsonl"
"$dw_python" -m scripts.dataset.plan inspect --catalog "$catalog" \
  --snapshot "$work/plan_p1_v6.jsonl"
"$dw_python" -m scripts.dataset.world2_report --catalog "$catalog" --out "$work/report_tables.md"
```

Đối chiếu từng byte dùng ba tệp qualification đã khóa của lần phát hành. Các lần qualification mới ghi fingerprint của mã và phiên bản môi trường tại thời điểm chạy.

## Hình học theo card

| Card | Catalog | train | val_id | test_id | test_ood |
| --- | --- | --- | --- | --- | --- |
| BC | 42 → 136 | 27 → 121 | 5 → 5 | 5 → 5 | 5 → 5 |
| FA | 93 → 147 | 69 → 123 | 8 → 8 | 8 → 8 | 8 → 8 |
| FP | 0 → 141 | 0 → 123 | 0 → 6 | 0 → 6 | 0 → 6 |
| IN | 34 → 54 | 0 → 0 | 0 → 0 | 0 → 0 | 34 → 54 |
| MG | 57 → 135 | 45 → 123 | 4 → 4 | 4 → 4 | 4 → 4 |
| ND | 54 → 141 | 36 → 123 | 6 → 6 | 6 → 6 | 6 → 6 |
| OS | 888 → 905 | 811 → 803 | 17 → 32 | 17 → 28 | 26 → 27 |
| OT | 102 → 149 | 75 → 122 | 9 → 9 | 9 → 9 | 9 → 9 |

## Hình học theo ô

| Card | m | Mẫu OS | Catalog | train | val_id | test_id | test_ood |
| --- | --- | --- | --- | --- | --- | --- | --- |
| BC | 0.9 |  | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |
| BC | 1.2 |  | 6 → 9 | 3 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| BC | 1.5 |  | 9 → 23 | 6 → 20 | 1 → 1 | 1 → 1 | 1 → 1 |
| BC | 1.7 |  | 9 → 31 | 6 → 28 | 1 → 1 | 1 → 1 | 1 → 1 |
| BC | 1.9 |  | 9 → 35 | 6 → 32 | 1 → 1 | 1 → 1 | 1 → 1 |
| BC | 2.1 |  | 9 → 38 | 6 → 35 | 1 → 1 | 1 → 1 | 1 → 1 |
| FA | 0.9 |  | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |
| FA | 1.2 |  | 9 → 16 | 6 → 13 | 1 → 1 | 1 → 1 | 1 → 1 |
| FA | 1.5 |  | 9 → 16 | 6 → 13 | 1 → 1 | 1 → 1 | 1 → 1 |
| FA | 1.7 |  | 9 → 17 | 6 → 14 | 1 → 1 | 1 → 1 | 1 → 1 |
| FA | 1.9 |  | 9 → 17 | 6 → 14 | 1 → 1 | 1 → 1 | 1 → 1 |
| FA | 2.1 |  | 9 → 17 | 6 → 14 | 1 → 1 | 1 → 1 | 1 → 1 |
| FA | 2.4 |  | 16 → 22 | 13 → 19 | 1 → 1 | 1 → 1 | 1 → 1 |
| FA | 3.0 |  | 16 → 20 | 13 → 17 | 1 → 1 | 1 → 1 | 1 → 1 |
| FA | 3.6 |  | 16 → 22 | 13 → 19 | 1 → 1 | 1 → 1 | 1 → 1 |
| FP | 1.2 |  | 0 → 24 | 0 → 21 | 0 → 1 | 0 → 1 | 0 → 1 |
| FP | 1.5 |  | 0 → 23 | 0 → 20 | 0 → 1 | 0 → 1 | 0 → 1 |
| FP | 1.7 |  | 0 → 24 | 0 → 21 | 0 → 1 | 0 → 1 | 0 → 1 |
| FP | 1.9 |  | 0 → 24 | 0 → 21 | 0 → 1 | 0 → 1 | 0 → 1 |
| FP | 2.1 |  | 0 → 24 | 0 → 21 | 0 → 1 | 0 → 1 | 0 → 1 |
| FP | 2.4 |  | 0 → 22 | 0 → 19 | 0 → 1 | 0 → 1 | 0 → 1 |
| IN | 0.9 |  | 6 → 9 | 0 → 0 | 0 → 0 | 0 → 0 | 6 → 9 |
| IN | 1.2 |  | 4 → 9 | 0 → 0 | 0 → 0 | 0 → 0 | 4 → 9 |
| IN | 1.5 |  | 5 → 9 | 0 → 0 | 0 → 0 | 0 → 0 | 5 → 9 |
| IN | 1.7 |  | 7 → 9 | 0 → 0 | 0 → 0 | 0 → 0 | 7 → 9 |
| IN | 1.9 |  | 6 → 9 | 0 → 0 | 0 → 0 | 0 → 0 | 6 → 9 |
| IN | 2.1 |  | 6 → 9 | 0 → 0 | 0 → 0 | 0 → 0 | 6 → 9 |
| MG | 2.1 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| MG | 2.4 |  | 16 → 40 | 13 → 37 | 1 → 1 | 1 → 1 | 1 → 1 |
| MG | 3.0 |  | 16 → 46 | 13 → 43 | 1 → 1 | 1 → 1 | 1 → 1 |
| MG | 3.6 |  | 16 → 40 | 13 → 37 | 1 → 1 | 1 → 1 | 1 → 1 |
| ND | 0.9 |  | 9 → 24 | 6 → 21 | 1 → 1 | 1 → 1 | 1 → 1 |
| ND | 1.2 |  | 9 → 24 | 6 → 21 | 1 → 1 | 1 → 1 | 1 → 1 |
| ND | 1.5 |  | 9 → 24 | 6 → 21 | 1 → 1 | 1 → 1 | 1 → 1 |
| ND | 1.7 |  | 9 → 23 | 6 → 20 | 1 → 1 | 1 → 1 | 1 → 1 |
| ND | 1.9 |  | 9 → 23 | 6 → 20 | 1 → 1 | 1 → 1 | 1 → 1 |
| ND | 2.1 |  | 9 → 23 | 6 → 20 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 6.0 | OS_CIRCLE | 0 → 15 | 0 → 12 | 0 → 1 | 0 → 1 | 0 → 1 |
| OS | 6.0 | OS_CLUTTER | 64 → 64 | 61 → 59 | 0 → 1 | 0 → 1 | 1 → 1 |
| OS | 6.0 | OS_CONVERGE | 28 → 28 | 24 → 20 | 0 → 3 | 0 → 2 | 1 → 1 |
| OS | 6.0 | OS_DISPERSE | 29 → 29 | 26 → 25 | 0 → 2 | 0 → 1 | 1 → 1 |
| OS | 6.0 | OS_PARALLEL | 28 → 28 | 25 → 23 | 0 → 2 | 0 → 1 | 1 → 1 |
| OS | 6.0 | OS_SPLIT | 29 → 29 | 26 → 26 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 6.0 | OS_SQUARE | 36 → 36 | 33 → 33 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 6.0 | OS_STATIC | 64 → 64 | 61 → 59 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 8.0 | OS_CIRCLE | 25 → 25 | 22 → 22 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 8.0 | OS_CLUTTER | 64 → 64 | 61 → 60 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 8.0 | OS_CONVERGE | 28 → 29 | 23 → 24 | 2 → 1 | 2 → 2 | 1 → 1 |
| OS | 8.0 | OS_DISPERSE | 28 → 28 | 23 → 22 | 1 → 1 | 1 → 1 | 3 → 3 |
| OS | 8.0 | OS_PARALLEL | 29 → 29 | 26 → 24 | 1 → 1 | 1 → 2 | 1 → 1 |
| OS | 8.0 | OS_SPLIT | 29 → 29 | 26 → 24 | 1 → 2 | 1 → 1 | 1 → 1 |
| OS | 8.0 | OS_SQUARE | 37 → 37 | 34 → 34 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 8.0 | OS_STATIC | 64 → 64 | 61 → 60 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 10.0 | OS_CIRCLE | 30 → 30 | 27 → 27 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 10.0 | OS_CLUTTER | 64 → 64 | 61 → 60 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 10.0 | OS_CONVERGE | 27 → 28 | 22 → 23 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 10.0 | OS_DISPERSE | 29 → 29 | 25 → 24 | 1 → 2 | 1 → 1 | 2 → 2 |
| OS | 10.0 | OS_PARALLEL | 29 → 29 | 26 → 24 | 1 → 2 | 1 → 2 | 1 → 1 |
| OS | 10.0 | OS_SPLIT | 29 → 29 | 26 → 25 | 0 → 2 | 0 → 1 | 1 → 1 |
| OS | 10.0 | OS_SQUARE | 37 → 37 | 34 → 34 | 0 → 1 | 0 → 1 | 1 → 1 |
| OS | 10.0 | OS_STATIC | 64 → 64 | 61 → 59 | 0 → 1 | 0 → 1 | 1 → 1 |
| OT | 0.9 |  | 7 → 9 | 4 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| OT | 1.2 |  | 11 → 17 | 8 → 14 | 1 → 1 | 1 → 1 | 1 → 1 |
| OT | 1.5 |  | 9 → 14 | 6 → 11 | 1 → 1 | 1 → 1 | 1 → 1 |
| OT | 1.7 |  | 9 → 15 | 6 → 12 | 1 → 1 | 1 → 1 | 1 → 1 |
| OT | 1.9 |  | 9 → 15 | 6 → 12 | 1 → 1 | 1 → 1 | 1 → 1 |
| OT | 2.1 |  | 9 → 15 | 6 → 12 | 1 → 1 | 1 → 1 | 1 → 1 |
| OT | 2.4 |  | 16 → 21 | 13 → 18 | 1 → 1 | 1 → 1 | 1 → 1 |
| OT | 3.0 |  | 16 → 22 | 13 → 19 | 1 → 1 | 1 → 1 | 1 → 1 |
| OT | 3.6 |  | 16 → 21 | 13 → 18 | 1 → 1 | 1 → 1 | 1 → 1 |

## Lượt lặp, NC và chuyển quota

| Card | Split | TB / max v3 | TB / max v4 | NC v3 | NC v4 |
| --- | --- | --- | --- | --- | --- |
| BC | test_id | 17.80 / 18 | 14.40 / 16 | 17/89 (19.10%) | 14/72 (19.44%) |
| BC | test_ood | 16.80 / 18 | 14.40 / 15 | 0/84 (0.00%) | 0/72 (0.00%) |
| BC | train | 62.00 / 112 | 11.81 / 40 | 334/1674 (19.95%) | 286/1429 (20.01%) |
| BC | val_id | 17.80 / 18 | 14.40 / 16 | 17/89 (19.10%) | 14/72 (19.44%) |
| FA | test_id | 11.12 / 12 | 9.00 / 10 | 17/89 (19.10%) | 14/72 (19.44%) |
| FA | test_ood | 10.50 / 12 | 9.00 / 9 | 0/84 (0.00%) | 0/72 (0.00%) |
| FA | train | 24.14 / 35 | 11.62 / 14 | 334/1666 (20.05%) | 286/1429 (20.01%) |
| FA | val_id | 11.12 / 12 | 9.00 / 10 | 17/89 (19.10%) | 14/72 (19.44%) |
| FP | test_id | — | 12.00 / 14 | — | 14/72 (19.44%) |
| FP | test_ood | — | 12.00 / 12 | — | 0/72 (0.00%) |
| FP | train | — | 11.62 / 13 | — | 286/1429 (20.01%) |
| FP | val_id | — | 12.00 / 14 | — | 14/72 (19.44%) |
| IN | test_ood | 14.71 / 21 | 9.26 / 10 | 100/500 (20.00%) | 100/500 (20.00%) |
| MG | test_id | 21.00 / 23 | 17.75 / 20 | 17/84 (20.24%) | 14/71 (19.72%) |
| MG | test_ood | 21.00 / 21 | 17.75 / 18 | 0/84 (0.00%) | 0/71 (0.00%) |
| MG | train | 37.00 / 112 | 11.62 / 40 | 333/1665 (20.00%) | 286/1429 (20.01%) |
| MG | val_id | 21.00 / 23 | 17.75 / 20 | 17/84 (20.24%) | 14/71 (19.72%) |
| ND | test_id | 13.33 / 21 | 11.83 / 14 | 17/80 (21.25%) | 14/71 (19.72%) |
| ND | test_ood | 14.00 / 15 | 11.83 / 12 | 0/84 (0.00%) | 0/71 (0.00%) |
| ND | train | 46.25 / 47 | 11.61 / 12 | 333/1665 (20.00%) | 285/1428 (19.96%) |
| ND | val_id | 13.33 / 21 | 11.83 / 14 | 17/80 (21.25%) | 14/71 (19.72%) |
| OS | test_id | 4.65 / 10 | 2.54 / 4 | 16/79 (20.25%) | 14/71 (19.72%) |
| OS | test_ood | 3.19 / 6 | 2.63 / 3 | 0/83 (0.00%) | 0/71 (0.00%) |
| OS | train | 2.05 / 16 | 1.78 / 6 | 333/1665 (20.00%) | 285/1428 (19.96%) |
| OS | val_id | 4.65 / 10 | 2.22 / 4 | 16/79 (20.25%) | 14/71 (19.72%) |
| OT | test_id | 8.78 / 11 | 7.89 / 9 | 16/79 (20.25%) | 14/71 (19.72%) |
| OT | test_ood | 9.00 / 9 | 7.89 / 8 | 0/81 (0.00%) | 0/71 (0.00%) |
| OT | train | 22.20 / 69 | 11.70 / 27 | 333/1665 (20.00%) | 285/1428 (19.96%) |
| OT | val_id | 8.78 / 11 | 7.89 / 9 | 16/79 (20.25%) | 14/71 (19.72%) |

| Card | Bề rộng nguồn | Mẫu nguồn | Bề rộng đích | Mẫu đích | Backend | H/NC | Family |
| --- | --- | --- | --- | --- | --- | --- | --- |
| BC | 1.2 |  | 1.5 |  | avm_jupedsim | H1 | 4 |
| BC | 1.2 |  | 1.5 |  | avm_jupedsim | H2 | 3 |
| BC | 1.2 |  | 1.5 |  | avm_jupedsim | H3 | 3 |
| BC | 1.2 |  | 1.5 |  | csm_jupedsim | H1 | 4 |
| BC | 1.2 |  | 1.5 |  | csm_jupedsim | H2 | 4 |
| BC | 1.2 |  | 1.5 |  | csm_jupedsim | H3 | 5 |
| BC | 1.2 |  | 1.5 |  | orca | H1 | 4 |
| BC | 1.2 |  | 1.5 |  | orca | H2 | 5 |
| BC | 1.2 |  | 1.5 |  | orca | H3 | 4 |
| BC | 1.2 |  | 1.5 |  | scripted_noncoop | NC | 9 |
| MG | 2.1 |  | 2.4 |  | avm_jupedsim | H1 | 8 |
| MG | 2.1 |  | 2.4 |  | avm_jupedsim | H2 | 8 |
| MG | 2.1 |  | 2.4 |  | avm_jupedsim | H3 | 7 |
| MG | 2.1 |  | 2.4 |  | csm_jupedsim | H1 | 18 |
| MG | 2.1 |  | 2.4 |  | csm_jupedsim | H2 | 18 |
| MG | 2.1 |  | 2.4 |  | csm_jupedsim | H3 | 19 |
| MG | 2.1 |  | 2.4 |  | orca | H1 | 7 |
| MG | 2.1 |  | 2.4 |  | orca | H2 | 7 |
| MG | 2.1 |  | 2.4 |  | orca | H3 | 8 |
| MG | 2.1 |  | 2.4 |  | scripted_noncoop | NC | 16 |

## FP và qualification

| Lượt thử FP | Đạt native | Hình học train | Đưa vào dataset v1 |
| --- | --- | --- | --- |
| 271 | 141 | 123 | Có |

| Cấu trúc FP | Case |
| --- | --- |
| door_room | 10 |
| elbow | 11 |
| tee_room | 120 |

| Pha | Card | m | Mẫu OS | Thử | Đạt | Mục tiêu | Lý do bị loại |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | FP | 1.2 |  | 34 | 20 | 20 | floorplan_missing_crossing 7, floorplan_reference_length 1, nc_replay_not_qualified 6 |
| 1 | FP | 1.5 |  | 41 | 20 | 20 | floorplan_missing_crossing 13, floorplan_reference_length 1, nc_replay_not_qualified 7 |
| 1 | FP | 1.7 |  | 33 | 20 | 20 | floorplan_missing_crossing 5, invalid_geometry_or_roster 1, nc_replay_not_qualified 7 |
| 1 | FP | 1.9 |  | 38 | 20 | 20 | endpoint_separation 2, floorplan_missing_crossing 7, floorplan_reference_length 2, invalid_geometry_or_roster 1, nc_replay_not_qualified 6 |
| 1 | FP | 2.1 |  | 38 | 20 | 20 | endpoint_separation 2, floorplan_missing_crossing 10, floorplan_reference_length 1, nc_replay_not_qualified 5 |
| 1 | FP | 2.4 |  | 54 | 20 | 20 | endpoint_separation 5, floorplan_missing_crossing 17, floorplan_reference_length 4, nc_replay_not_qualified 8 |
| 1 | IN | 0.9 |  | 4 | 3 | 3 | near_duplicate 1 |
| 1 | IN | 1.2 |  | 7 | 5 | 5 | nc_replay_not_qualified 1, near_duplicate 1 |
| 1 | IN | 1.5 |  | 5 | 4 | 4 | nc_replay_not_qualified 1 |
| 1 | IN | 1.7 |  | 2 | 2 | 2 |  |
| 1 | IN | 1.9 |  | 4 | 3 | 3 | near_duplicate 1 |
| 1 | IN | 2.1 |  | 3 | 3 | 3 |  |
| 1 | OS | 6.0 | OS_CIRCLE | 80 | 15 | 16 | endpoint_separation 54, no_witness 11 |
| 1 | OS | 8.0 | OS_CONVERGE | 1 | 1 | 1 |  |
| 1 | OS | 10.0 | OS_CONVERGE | 1 | 1 | 1 |  |
| 2 | BC | 1.2 |  | 40 | 3 | 8 | no_witness 37 |
| 2 | BC | 1.5 |  | 80 | 14 | 16 | nc_replay_not_qualified 1, near_duplicate 1, no_witness 64 |
| 2 | BC | 1.7 |  | 92 | 22 | 22 | near_duplicate 3, no_witness 67 |
| 2 | BC | 1.9 |  | 79 | 23 | 23 | near_duplicate 1, no_witness 55 |
| 2 | BC | 2.1 |  | 93 | 27 | 27 | near_duplicate 2, no_witness 64 |
| 2 | FA | 1.2 |  | 7 | 7 | 7 |  |
| 2 | FA | 1.5 |  | 7 | 7 | 7 |  |
| 2 | FA | 1.7 |  | 8 | 8 | 8 |  |
| 2 | FA | 1.9 |  | 9 | 8 | 8 | near_duplicate 1 |
| 2 | FA | 2.1 |  | 8 | 8 | 8 |  |
| 2 | FA | 2.4 |  | 9 | 6 | 6 | near_duplicate 2, no_witness 1 |
| 2 | FA | 3.0 |  | 10 | 4 | 4 | near_duplicate 1, no_witness 5 |
| 2 | FA | 3.6 |  | 10 | 6 | 6 | near_duplicate 1, no_witness 3 |
| 2 | FP | 1.2 |  | 12 | 4 | 4 | invalid_geometry_or_roster 3, nc_replay_not_qualified 1, no_witness 4 |
| 2 | FP | 1.5 |  | 4 | 3 | 3 | nc_replay_not_qualified 1 |
| 2 | FP | 1.7 |  | 4 | 4 | 4 |  |
| 2 | FP | 1.9 |  | 5 | 4 | 4 | endpoint_separation 1 |
| 2 | FP | 2.1 |  | 6 | 4 | 4 | floorplan_reference_length 1, nc_replay_not_qualified 1 |
| 2 | FP | 2.4 |  | 2 | 2 | 2 |  |
| 2 | MG | 2.1 |  | 90 | 0 | 18 | endpoint_separation 87, no_witness 3 |
| 2 | MG | 2.4 |  | 43 | 18 | 18 | corridor_below_multi_min 3, near_duplicate 4, no_witness 18 |
| 2 | MG | 3.0 |  | 61 | 24 | 24 | near_duplicate 7, no_witness 30 |
| 2 | MG | 3.6 |  | 37 | 18 | 18 | near_duplicate 4, no_witness 15 |
| 2 | ND | 0.9 |  | 16 | 15 | 15 | nc_replay_not_qualified 1 |
| 2 | ND | 1.2 |  | 16 | 15 | 15 | nc_replay_not_qualified 1 |
| 2 | ND | 1.5 |  | 17 | 15 | 15 | nc_replay_not_qualified 2 |
| 2 | ND | 1.7 |  | 16 | 14 | 14 | nc_replay_not_qualified 2 |
| 2 | ND | 1.9 |  | 14 | 14 | 14 |  |
| 2 | ND | 2.1 |  | 16 | 14 | 14 | endpoint_separation 1, nc_replay_not_qualified 1 |
| 2 | OT | 0.9 |  | 6 | 2 | 2 | endpoint_separation 1, no_witness 3 |
| 2 | OT | 1.2 |  | 8 | 6 | 6 | endpoint_separation 1, near_duplicate 1 |
| 2 | OT | 1.5 |  | 5 | 5 | 5 |  |
| 2 | OT | 1.7 |  | 7 | 6 | 6 | endpoint_separation 1 |
| 2 | OT | 1.9 |  | 6 | 6 | 6 |  |
| 2 | OT | 2.1 |  | 7 | 6 | 6 | endpoint_separation 1 |
| 2 | OT | 2.4 |  | 10 | 5 | 5 | near_duplicate 2, no_witness 3 |
| 2 | OT | 3.0 |  | 8 | 6 | 6 | near_duplicate 1, no_witness 1 |
| 2 | OT | 3.6 |  | 8 | 5 | 5 | near_duplicate 2, no_witness 1 |
| 3 | BC | 1.7 |  | 10 | 0 | 2 | no_witness 10 |
| 3 | BC | 1.9 |  | 10 | 3 | 3 | no_witness 7 |
| 3 | BC | 2.1 |  | 6 | 2 | 2 | no_witness 4 |
| 3 | MG | 2.4 |  | 11 | 6 | 6 | corridor_below_multi_min 1, no_witness 4 |
| 3 | MG | 3.0 |  | 18 | 6 | 6 | near_duplicate 5, no_witness 7 |
| 3 | MG | 3.6 |  | 13 | 6 | 6 | near_duplicate 2, no_witness 5 |

| Lý do loại case | Số lượt |
| --- | --- |
| corridor_below_multi_min | 4 |
| endpoint_separation | 156 |
| floorplan_missing_crossing | 59 |
| floorplan_reference_length | 10 |
| invalid_geometry_or_roster | 5 |
| nc_replay_not_qualified | 52 |
| near_duplicate | 43 |
| no_witness | 422 |

| Backend | Lý do loại cặp | Số cặp |
| --- | --- | --- |
| csm_jupedsim | guard | 24 |
| csm_jupedsim | replay_simulation_error | 1 |
| orca | guard | 1 |
| sfm_jupedsim | guard | 7 |
| sfm_jupedsim | replay_simulation_error | 2 |

## Novelty và thẻ độ phức tạp

Catalog ghi IoU cho 259 hình học được gán eval, gồm 4 hình học không có family trong plan.

| Phần eval | Card | Hình học | Thiếu train cùng card | ≤0,85 | >0,85 | % đạt | min / P25 / P50 / P75 / P95 / max |
| --- | --- | --- | --- | --- | --- | --- | --- |
| test_id | BC | 5 | 0 | 0 | 5 | 0.0% | 0.930 / 0.937 / 0.938 / 0.941 / 0.952 / 0.955 |
| test_id | FA | 8 | 0 | 6 | 2 | 75.0% | 0.710 / 0.756 / 0.806 / 0.856 / 0.910 / 0.921 |
| test_id | FP | 6 | 0 | 3 | 3 | 50.0% | 0.807 / 0.818 / 0.847 / 0.859 / 0.870 / 0.873 |
| test_id | MG | 4 | 0 | 3 | 1 | 75.0% | 0.800 / 0.812 / 0.819 / 0.852 / 0.924 / 0.942 |
| test_id | ND | 6 | 0 | 6 | 0 | 100.0% | 0.431 / 0.477 / 0.583 / 0.597 / 0.639 / 0.652 |
| test_id | OS | 28 | 0 | 4 | 24 | 14.3% | 0.547 / 0.934 / 0.952 / 0.969 / 1.000 / 1.000 |
| test_id | OT | 9 | 0 | 5 | 4 | 55.6% | 0.696 / 0.773 / 0.815 / 0.898 / 0.930 / 0.939 |
| test_ood_backend | BC | 5 | 0 | 0 | 5 | 0.0% | 0.950 / 0.952 / 0.954 / 0.958 / 0.963 / 0.964 |
| test_ood_backend | FA | 8 | 0 | 1 | 7 | 12.5% | 0.850 / 0.898 / 0.926 / 1.000 / 1.000 / 1.000 |
| test_ood_backend | FP | 6 | 0 | 0 | 6 | 0.0% | 0.874 / 0.883 / 0.895 / 0.923 / 0.930 / 0.931 |
| test_ood_backend | MG | 4 | 0 | 0 | 4 | 0.0% | 0.935 / 0.984 / 1.000 / 1.000 / 1.000 / 1.000 |
| test_ood_backend | ND | 6 | 0 | 5 | 1 | 83.3% | 0.622 / 0.661 / 0.675 / 0.791 / 0.881 / 0.899 |
| test_ood_backend | OS | 27 | 0 | 3 | 24 | 11.1% | 0.564 / 0.948 / 0.969 / 1.000 / 1.000 / 1.000 |
| test_ood_backend | OT | 9 | 0 | 2 | 7 | 22.2% | 0.771 / 0.896 / 0.917 / 1.000 / 1.000 / 1.000 |
| test_ood_scenario_card | IN | 54 | 54 | 0 | 0 | — |  |
| val_id | BC | 5 | 0 | 0 | 5 | 0.0% | 0.862 / 0.901 / 0.927 / 0.929 / 0.949 / 0.954 |
| val_id | FA | 8 | 0 | 7 | 1 | 87.5% | 0.512 / 0.662 / 0.707 / 0.755 / 0.860 / 0.909 |
| val_id | FP | 6 | 0 | 5 | 1 | 83.3% | 0.780 / 0.797 / 0.822 / 0.839 / 0.849 / 0.852 |
| val_id | MG | 4 | 0 | 3 | 1 | 75.0% | 0.776 / 0.786 / 0.799 / 0.841 / 0.921 / 0.940 |
| val_id | ND | 6 | 0 | 6 | 0 | 100.0% | 0.387 / 0.430 / 0.508 / 0.581 / 0.592 / 0.595 |
| val_id | OS | 32 | 0 | 7 | 25 | 21.9% | 0.534 / 0.925 / 0.936 / 0.958 / 0.993 / 1.000 |
| val_id | OT | 9 | 0 | 7 | 2 | 77.8% | 0.546 / 0.689 / 0.707 / 0.786 / 0.887 / 0.890 |

| Phạm vi | easy | medium | hard |
| --- | --- | --- | --- |
| catalog (case) | 860 | 485 | 478 |
| train (family) | 7323 | 1971 | 706 |
| val_id (family) | 343 | 96 | 61 |
| test_id (family) | 348 | 112 | 40 |
| test_ood (family) | 836 | 127 | 37 |

| Yếu tố | Q1 | Q2 |
| --- | --- | --- |
| crossing_count | 0.0 | 1.0 |
| humans_near_path | 1.0 | 3.0 |
| min_clearance_m | 0.8999999999999999 | 2.297066580836487 |
| path_length_m | 5.909116508534823 | 7.444118138215117 |
| static_obstacle_ratio | 0.0 | 0.0010633016448363816 |
| score | 3.0 | 5.0 |
