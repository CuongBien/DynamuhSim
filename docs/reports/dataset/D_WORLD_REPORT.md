# D-WORLD · Họ world và độ đa dạng hình học P1

D-WORLD phát hành `p1/v3` với **1.285 case và 1.270 hình học**, từ 554 case và 539 hình học ở `p1/v2`. P0 thêm 332 case và P1 thêm 399 case. Bản phát hành giữ nguyên toàn bộ payload và ID của các case kế thừa. Đơn vị đếm hình học là `geometry_sha256` của không gian đi lại biên dịch từ MuJoCo. [Catalog](../../../data/catalogs/p1/v3/catalog.json) · [Manifest](../../../data/catalogs/p1/v3/MANIFEST.json) · [Quyết định D-WORLD](../../research/RESEARCHER_DECISION_REGISTER.md#3d-d-world--2026-12-08)

Plan `p1-v5` có 12.000 family và 24.000 bản ghi, với NC 19,17%. Train đạt trung bình 9,41 family mỗi hình học. Tối đa 112 vượt mốc 40. Phân bổ giữ quota đã chốt. Các bảng split đếm hình học có family thực tế trong plan và bỏ qua family dự phòng.

## Điều kiện hình học và sàng lọc

| Họ world | Phạm vi lấy mẫu | Điều kiện |
| --- | --- | --- |
| FA_WIDE | Hành lang danh định 2,4 / 3,0 / 3,6 m, dài 10–18 m, 2–4 người | Hai luồng ngược chiều. Làn và roster theo D13-A và E1. [Thí nghiệm dòng người](https://arxiv.org/abs/1710.10263), [HuNavSim](https://arxiv.org/abs/2305.01303) |
| OT_WIDE | Cùng ba lớp hành lang rộng, 1–3 người | Giữ ba subtype OT, vị trí dọc làn cấp theo hash. [HuNavSim](https://arxiv.org/abs/2305.01303) |
| MG_WIDE | Cùng ba lớp hành lang rộng, 2–4 người | Nhóm cùng chiều hoặc hai luồng. Mỗi làn giữ thứ tự dọc giữa điểm đầu và điểm đích. [Thí nghiệm dòng người](https://arxiv.org/abs/1710.10263) |
| IN_JUNCTION | Sáu width cũ, nhánh dài 3,9–5,0 m, tối đa tám bố cục mới mỗi width | Góc cắt giữa hai quỹ đạo thay đổi theo vị trí đầu/cuối. Hai nhánh vật lý vuông góc để JuPedSim lập lưới ổn định. Chỉ thuộc `test_ood` trục card. [HuNavSim](https://arxiv.org/abs/2305.01303) |
| OS_CIRCLE | 3–8 người, bán kính 3–5 m và không vượt `(min(room) − 2)/2` | Start/goal robot đối xứng tâm trên vòng. Dịch hai đầu đoạn người theo tiếp tuyến, tổng độ lệch mỗi đầu tối đa 0,50 m, kể cả jitter spawn. Ô 6 × 8 m thiếu bề rộng để đặt vòng. [CrowdNav](https://arxiv.org/abs/1809.08835) |
| OS_SQUARE | 3–8 người, điểm trong phòng theo hash | Ít nhất hai đoạn đi cắt đường robot trong 1,50 m kể từ trung điểm đường robot. Dùng khoảng cách giữa các quỹ đạo thẳng để tránh dồn người vào cùng điểm cùng lúc. [CrowdNav](https://arxiv.org/abs/1809.08835) |
| OS_STATIC | 1–4 người đứng và 1–3 người cắt ngang | Người đứng là proxy trụ bán kính 0,25 m ở vùng chờ, với skin cố định ở clip idle. Robot phải duy trì clearance E2.4. [CrowdNav](https://arxiv.org/abs/1809.08835), [Arena 4.0](https://arxiv.org/abs/2409.12471) |
| OS_CLUTTER | 3–12 hộp có cạnh 0,4–0,8 m, phủ 5–25% diện tích phòng, 0–3 người cắt ngang | Đặt bằng lấy mẫu Poisson disk theo hash. Hai witness qua cùng cổng tĩnh và động. Ngưỡng thông thủy tĩnh dọc witness là đường kính robot cộng hai lần biên an toàn. [BARN](https://arxiv.org/abs/2008.13315), [Arena 4.0](https://arxiv.org/abs/2409.12471) |

Ứng viên được compile bằng P1 hiện có, xác minh E1, kiểm chứng witness E2 và replay native. Cổng giữ giới hạn tìm witness 60 s CPU. NC phải tới đích, giữ biên guard và đạt kiểm tra tĩnh. Các backend hợp tác được ghi riêng theo luật B4, với ngưỡng guard 250 bước con mỗi người. Phép chọn không dùng kết quả MPPI. FA và BC danh định 0,90 m vẫn trống do cổng lời giải. Ta giữ ca đối chứng ND trong catalog và cấp 0 family.

**Quyết định tạm.** Với OS_CIRCLE, hai đầu đoạn người dùng cùng offset tiếp tuyến quanh hai điểm đối xứng danh định. Cách này giữ giới hạn perturbation và giảm việc các walker NC đi qua cùng tâm ở cùng một nhịp. Hash của lần rút phụ thuộc mẫu, phòng, trial và tên trường. Thứ tự lô và số worker có thể đổi mà thứ tự quyết định vẫn theo hash trong từng ô.

**Quyết định tạm.** P1 lưu vùng lối vào ở hai cạnh ngắn, vùng chờ sát hai cạnh dài và vùng cắt ở giữa phòng. OS_STATIC và OS_CLUTTER lấy điểm trực tiếp từ vùng. Các biến thể mẫu cũ giữ cách dựng tương tác và kiểm tra điểm theo vùng. OS_DISPERSE chọn điểm tụm ở vùng chờ hoặc vùng cắt và đích ở biên. OS_CONVERGE kiểm tra điểm tụm ở vùng cắt. OS_SPLIT bắt đầu và kết thúc ở hai lối vào đối diện. Bảng vùng của mọi case OS nằm ngoài payload case để giữ nguyên các bản ghi kế thừa. OS_CLUTTER dùng hộp trục song song XYZ, dạng đã được biểu diễn bằng đa giác tĩnh khi chuyển sang JuPedSim. [Arena 4.0](https://arxiv.org/abs/2409.12471), [BARN](https://arxiv.org/abs/2008.13315)

## Môi trường và cách tái lập

Lượt đo local dùng MuJoCo 4.0.0, Shapely 2.2.0, JuPedSim 1.4.2+task04u được kiểm SHA-256 và venv cô lập. MuJoCo giới hạn môi trường mô phỏng headless. Phép qualify chạy tiến trình `spawn`, trần không gian địa chỉ 4 GiB mỗi worker. Từ lượt D-LAYOUT và chi phí replay mẫu, ước lượng ban đầu cho P0 là 2–3 giờ với 15 worker. Lưu witness và replay theo từng khóa job tại `runs/d_world/` để tiếp tục. Các lô chọn năm rank hash mỗi lần, ghi số thử, số replay, số chấp nhận và RSS đỉnh.

```bash
env -u DISPLAY -u WAYLAND_DISPLAY OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  runs/d_world_venv/bin/python -m scripts.dataset.world_diversity \
  --work-dir runs/d_world --workers 15 --batch-rounds 5
```

Nếu cần chuyển qualification sang Colab, notebook dùng đúng bundle và kiểm lại phiên bản native trước khi resume journal khớp fingerprint. Lượt dry-run chẩn đoán của notebook lấy một episode tự nhiên mỗi ô có quota trong plan cùng 60 case theo hash. D19-PARITY so 12 trial giữa hai nền tảng để chẩn đoán. Dataset của từng split dùng nền tảng duy nhất và ghi dấu nền tảng khi thu. [Notebook](../../../scripts/colab/d_env_colab.ipynb)

Lượt P0 hoàn tất sau 22 lô với 332 case mới đạt và 499 ứng viên bị loại. Bản kiểm tra nội bộ gồm 886 case và 871 hình học. Hai lần dựng từ cùng journal với `PYTHONHASHSEED=17` và `84` trùng từng byte. Cổng P0 đạt 9 test và hồi quy E6 đạt 11 test. Witness và các replay NC/hợp tác của sáu họ P0 đều khớp từng byte trên mẫu chạy lạnh.

P1 đọc journal hoàn chỉnh của P0 để loại trùng với các case đã qua cổng. Ước lượng trước khi chạy là 1–2 giờ local với 15 worker và thời gian chạy cộng dồn khoảng 119 phút, kể cả lô thử và các lượt kiểm lại. RSS đỉnh của worker ghi trong journal là 810,2 MiB. P1 có 399 case đạt từ 771 ứng viên, trong đó OS_STATIC và OS_CLUTTER đạt 64 case ở mỗi cỡ phòng. Kiểm tra toàn bộ 384 case của hai mẫu xác nhận khoảng thông thủy dọc witness và các giới hạn hình học. Witness và replay NC/SFM ở ba mẫu P1 chạy lại khớp từng byte, gồm OS_STATIC, OS_CLUTTER và một biến thể OS_SPLIT trước lần hiệu chỉnh khoảng cách nhóm.

Cổng tổng hợp lần đầu phát hiện tám biến thể OS có khoảng cách giữa điểm đầu hoặc điểm đích dưới ngưỡng D-WORLD. Bản đó được giữ trong `runs/` để chẩn đoán. Sau khi bổ sung cổng khoảng cách vào qualification và release, OS_DISPERSE và OS_SPLIT được sinh lại với biên đủ cho jitter của cả hai người. Đầu vào và mã sinh, replay của các job tái sử dụng được đối chiếu với journal cũ. Các job thay đổi được chạy lại. Các ô OS_CONVERGE 8 × 10 m và 10 × 12 m thiếu biến thể P1 sau chín lượt thử mỗi ô. Các case kế thừa vẫn có dữ liệu vùng ngữ nghĩa.

## Kiểm chứng bản phát hành

- Hai lần dựng bản cuối từ cùng journal, với `PYTHONHASHSEED=31` và `98`, khớp từng byte. `catalog.json` của release khớp với bản đã kiểm thử. SHA-256 của tệp là `13ee25c2bc48b7682443faf620a0864d1cef2f7abc3d5520bf6cf3ba7c46eb17`.
- Bộ dataset chạy đạt 188 test, 0 skip. Cổng `python -m pytest -q tests/dataset/test_world_diversity.py` với catalog cuối đạt 12 test, gồm bảo toàn SHA-256 của catalog/manifest v1 và v2, payload case cũ, witness và NC của từng case mới, cách ly split, novelty và lồng train `2k ⊂ 5k ⊂ 10k`.
- Entry point `plan` hoàn tất cả `dry-run`, `build` và `inspect`. `inspect` kiểm đủ 24.000 bản ghi trong snapshot local `runs/d_world/plan_p1_v5.jsonl`.
- Kiểm tra shell và cú pháp 13 cell notebook đạt. Cell parity lưu cả kết quả khác biệt khi hoàn tất 12 trial. Phiên chạy xác nhận Local–Colab vẫn chờ thực hiện trên Colab.

```bash
python -m scripts.dataset.world_release \
  --qualified runs/d_world/p0_qualified.json runs/d_world/p1_qualified.json \
  --release-dir data/catalogs/p1/v3
python -m scripts.dataset.plan dry-run --catalog data/catalogs/p1/v3/catalog.json --size 24000
python -m scripts.dataset.plan build --catalog data/catalogs/p1/v3/catalog.json \
  --size 24000 --output runs/d_world/plan_p1_v5.jsonl
python -m scripts.dataset.plan inspect --catalog data/catalogs/p1/v3/catalog.json \
  --snapshot runs/d_world/plan_p1_v5.jsonl
```

## Số hình học trước và sau

Các bảng đếm fingerprint hình học tĩnh. Tỷ lệ NC và lượt lặp dùng đơn vị family.

## Theo họ world

| Họ | Catalog | train | val_id | test_id | test_ood |
| --- | --- | --- | --- | --- | --- |
| BC | 42 → 42 | 27 → 27 | 5 → 5 | 5 → 5 | 5 → 5 |
| FA | 45 → 45 | 30 → 30 | 5 → 5 | 5 → 5 | 5 → 5 |
| FA_WIDE | 0 → 48 | 0 → 39 | 0 → 3 | 0 → 3 | 0 → 3 |
| IN | 6 → 6 | 0 → 0 | 0 → 0 | 0 → 0 | 6 → 6 |
| IN_JUNCTION | 0 → 28 | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 28 |
| MG | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| MG_WIDE | 0 → 48 | 0 → 39 | 0 → 3 | 0 → 3 | 0 → 3 |
| ND | 54 → 54 | 36 → 36 | 6 → 6 | 6 → 6 | 6 → 6 |
| OS_CIRCLE | 0 → 55 | 0 → 49 | 0 → 2 | 0 → 2 | 0 → 2 |
| OS_CLUTTER | 0 → 192 | 0 → 183 | 0 → 2 | 0 → 2 | 0 → 3 |
| OS_CONVERGE | 82 → 83 | 67 → 69 | 6 → 3 | 6 → 3 | 3 → 3 |
| OS_DISPERSE | 83 → 86 | 71 → 74 | 3 → 2 | 3 → 2 | 6 → 6 |
| OS_PARALLEL | 83 → 86 | 74 → 77 | 3 → 2 | 3 → 2 | 3 → 3 |
| OS_SPLIT | 84 → 87 | 75 → 78 | 3 → 2 | 3 → 2 | 3 → 3 |
| OS_SQUARE | 0 → 110 | 0 → 101 | 0 → 2 | 0 → 2 | 0 → 3 |
| OS_STATIC | 0 → 192 | 0 → 183 | 0 → 2 | 0 → 2 | 0 → 3 |
| OT | 54 → 54 | 36 → 36 | 6 → 6 | 6 → 6 | 6 → 6 |
| OT_WIDE | 0 → 48 | 0 → 39 | 0 → 3 | 0 → 3 | 0 → 3 |

## Theo card

| Card | Catalog | train | val_id | test_id | test_ood |
| --- | --- | --- | --- | --- | --- |
| BC | 42 → 42 | 27 → 27 | 5 → 5 | 5 → 5 | 5 → 5 |
| FA | 45 → 93 | 30 → 69 | 5 → 8 | 5 → 8 | 5 → 8 |
| IN | 6 → 34 | 0 → 0 | 0 → 0 | 0 → 0 | 6 → 34 |
| MG | 9 → 57 | 6 → 45 | 1 → 4 | 1 → 4 | 1 → 4 |
| ND | 54 → 54 | 36 → 36 | 6 → 6 | 6 → 6 | 6 → 6 |
| OS | 329 → 888 | 284 → 811 | 15 → 17 | 15 → 17 | 15 → 26 |
| OT | 54 → 102 | 36 → 75 | 6 → 9 | 6 → 9 | 6 → 9 |

## Theo ô danh định

| Card | m | Mẫu OS | Catalog | train | val_id | test_id | test_ood |
| --- | --- | --- | --- | --- | --- | --- | --- |
| BC | 0.9 |  | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |
| BC | 1.2 |  | 6 → 6 | 3 → 3 | 1 → 1 | 1 → 1 | 1 → 1 |
| BC | 1.5 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| BC | 1.7 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| BC | 1.9 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| BC | 2.1 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| FA | 0.9 |  | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |
| FA | 1.2 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| FA | 1.5 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| FA | 1.7 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| FA | 1.9 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| FA | 2.1 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| FA | 2.4 |  | 0 → 16 | 0 → 13 | 0 → 1 | 0 → 1 | 0 → 1 |
| FA | 3.0 |  | 0 → 16 | 0 → 13 | 0 → 1 | 0 → 1 | 0 → 1 |
| FA | 3.6 |  | 0 → 16 | 0 → 13 | 0 → 1 | 0 → 1 | 0 → 1 |
| IN | 0.9 |  | 1 → 6 | 0 → 0 | 0 → 0 | 0 → 0 | 1 → 6 |
| IN | 1.2 |  | 1 → 4 | 0 → 0 | 0 → 0 | 0 → 0 | 1 → 4 |
| IN | 1.5 |  | 1 → 5 | 0 → 0 | 0 → 0 | 0 → 0 | 1 → 5 |
| IN | 1.7 |  | 1 → 7 | 0 → 0 | 0 → 0 | 0 → 0 | 1 → 7 |
| IN | 1.9 |  | 1 → 6 | 0 → 0 | 0 → 0 | 0 → 0 | 1 → 6 |
| IN | 2.1 |  | 1 → 6 | 0 → 0 | 0 → 0 | 0 → 0 | 1 → 6 |
| MG | 0.9 |  | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |
| MG | 1.2 |  | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |
| MG | 1.5 |  | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |
| MG | 1.7 |  | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |
| MG | 1.9 |  | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |
| MG | 2.1 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| MG | 2.4 |  | 0 → 16 | 0 → 13 | 0 → 1 | 0 → 1 | 0 → 1 |
| MG | 3.0 |  | 0 → 16 | 0 → 13 | 0 → 1 | 0 → 1 | 0 → 1 |
| MG | 3.6 |  | 0 → 16 | 0 → 13 | 0 → 1 | 0 → 1 | 0 → 1 |
| ND | 0.9 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| ND | 1.2 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| ND | 1.5 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| ND | 1.7 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| ND | 1.9 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| ND | 2.1 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 6.0 | OS_CIRCLE | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |
| OS | 6.0 | OS_CLUTTER | 0 → 64 | 0 → 61 | 0 → 0 | 0 → 0 | 0 → 1 |
| OS | 6.0 | OS_CONVERGE | 27 → 28 | 22 → 24 | 2 → 0 | 2 → 0 | 1 → 1 |
| OS | 6.0 | OS_DISPERSE | 28 → 29 | 25 → 26 | 1 → 0 | 1 → 0 | 1 → 1 |
| OS | 6.0 | OS_PARALLEL | 27 → 28 | 24 → 25 | 1 → 0 | 1 → 0 | 1 → 1 |
| OS | 6.0 | OS_SPLIT | 28 → 29 | 25 → 26 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 6.0 | OS_SQUARE | 0 → 36 | 0 → 33 | 0 → 1 | 0 → 1 | 0 → 1 |
| OS | 6.0 | OS_STATIC | 0 → 64 | 0 → 61 | 0 → 1 | 0 → 1 | 0 → 1 |
| OS | 8.0 | OS_CIRCLE | 0 → 25 | 0 → 22 | 0 → 1 | 0 → 1 | 0 → 1 |
| OS | 8.0 | OS_CLUTTER | 0 → 64 | 0 → 61 | 0 → 1 | 0 → 1 | 0 → 1 |
| OS | 8.0 | OS_CONVERGE | 28 → 28 | 23 → 23 | 2 → 2 | 2 → 2 | 1 → 1 |
| OS | 8.0 | OS_DISPERSE | 27 → 28 | 22 → 23 | 1 → 1 | 1 → 1 | 3 → 3 |
| OS | 8.0 | OS_PARALLEL | 28 → 29 | 25 → 26 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 8.0 | OS_SPLIT | 28 → 29 | 25 → 26 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 8.0 | OS_SQUARE | 0 → 37 | 0 → 34 | 0 → 1 | 0 → 1 | 0 → 1 |
| OS | 8.0 | OS_STATIC | 0 → 64 | 0 → 61 | 0 → 1 | 0 → 1 | 0 → 1 |
| OS | 10.0 | OS_CIRCLE | 0 → 30 | 0 → 27 | 0 → 1 | 0 → 1 | 0 → 1 |
| OS | 10.0 | OS_CLUTTER | 0 → 64 | 0 → 61 | 0 → 1 | 0 → 1 | 0 → 1 |
| OS | 10.0 | OS_CONVERGE | 27 → 27 | 22 → 22 | 2 → 1 | 2 → 1 | 1 → 1 |
| OS | 10.0 | OS_DISPERSE | 28 → 29 | 24 → 25 | 1 → 1 | 1 → 1 | 2 → 2 |
| OS | 10.0 | OS_PARALLEL | 28 → 29 | 25 → 26 | 1 → 1 | 1 → 1 | 1 → 1 |
| OS | 10.0 | OS_SPLIT | 28 → 29 | 25 → 26 | 1 → 0 | 1 → 0 | 1 → 1 |
| OS | 10.0 | OS_SQUARE | 0 → 37 | 0 → 34 | 0 → 0 | 0 → 0 | 0 → 1 |
| OS | 10.0 | OS_STATIC | 0 → 64 | 0 → 61 | 0 → 0 | 0 → 0 | 0 → 1 |
| OT | 0.9 |  | 7 → 7 | 4 → 4 | 1 → 1 | 1 → 1 | 1 → 1 |
| OT | 1.2 |  | 11 → 11 | 8 → 8 | 1 → 1 | 1 → 1 | 1 → 1 |
| OT | 1.5 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| OT | 1.7 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| OT | 1.9 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| OT | 2.1 |  | 9 → 9 | 6 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| OT | 2.4 |  | 0 → 16 | 0 → 13 | 0 → 1 | 0 → 1 | 0 → 1 |
| OT | 3.0 |  | 0 → 16 | 0 → 13 | 0 → 1 | 0 → 1 | 0 → 1 |
| OT | 3.6 |  | 0 → 16 | 0 → 13 | 0 → 1 | 0 → 1 | 0 → 1 |

## Thiếu hụt và lý do loại

| Pha | Card | m | Mẫu | Thử | Đạt | Mục tiêu | Thiếu | Lý do |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| p0 | FA | 2.4 |  | 27 | 16 | 16 | 0 | near_duplicate 2, no_witness 9 |
| p0 | FA | 3.0 |  | 36 | 16 | 16 | 0 | near_duplicate 3, no_witness 17 |
| p0 | FA | 3.6 |  | 26 | 16 | 16 | 0 | near_duplicate 3, no_witness 7 |
| p0 | IN | 0.9 |  | 24 | 5 | 8 | 3 | near_duplicate 19 |
| p0 | IN | 1.2 |  | 24 | 3 | 8 | 5 | nc_replay_not_qualified 1, near_duplicate 20 |
| p0 | IN | 1.5 |  | 24 | 4 | 8 | 4 | nc_replay_not_qualified 2, near_duplicate 18 |
| p0 | IN | 1.7 |  | 24 | 6 | 8 | 2 | near_duplicate 18 |
| p0 | IN | 1.9 |  | 24 | 5 | 8 | 3 | near_duplicate 19 |
| p0 | IN | 2.1 |  | 24 | 5 | 8 | 3 | near_duplicate 19 |
| p0 | MG | 2.4 |  | 33 | 16 | 16 | 0 | corridor_below_multi_min 2, near_duplicate 1, no_witness 14 |
| p0 | MG | 3.0 |  | 24 | 16 | 16 | 0 | no_witness 8 |
| p0 | MG | 3.6 |  | 32 | 16 | 16 | 0 | no_witness 16 |
| p0 | OS | 6.0 | OS_CIRCLE | 0 | 0 | 36 | 36 | circle_radius_below_minimum_for_room |
| p0 | OS | 6.0 | OS_SQUARE | 108 | 35 | 36 | 1 | nc_replay_not_qualified 4, no_witness 12, robot_start_goal_below_minimum 16, square_missing_central_crossings 41 |
| p0 | OS | 8.0 | OS_CIRCLE | 108 | 24 | 36 | 12 | endpoint_separation 67, nc_replay_not_qualified 8, no_witness 9 |
| p0 | OS | 8.0 | OS_SQUARE | 57 | 36 | 36 | 0 | nc_replay_not_qualified 9, no_witness 6, square_missing_central_crossings 6 |
| p0 | OS | 10.0 | OS_CIRCLE | 108 | 29 | 36 | 7 | endpoint_separation 43, nc_replay_not_qualified 22, no_witness 14 |
| p0 | OS | 10.0 | OS_SQUARE | 62 | 36 | 36 | 0 | nc_replay_not_qualified 15, no_witness 2, square_missing_central_crossings 9 |
| p0 | OT | 2.4 |  | 22 | 16 | 16 | 0 | no_witness 6 |
| p0 | OT | 3.0 |  | 21 | 16 | 16 | 0 | near_duplicate 1, no_witness 4 |
| p0 | OT | 3.6 |  | 23 | 16 | 16 | 0 | near_duplicate 1, no_witness 6 |
| p1 | OS | 6.0 | OS_CIRCLE | 0 | 0 | 1 | 1 | circle_radius_below_minimum_for_room |
| p1 | OS | 6.0 | OS_CLUTTER | 143 | 64 | 64 | 0 | clutter_poisson_disk_exhausted 30, nc_replay_not_qualified 22, no_crossing_route_from_semantic_zone 7, no_witness 3, robot_start_goal_below_minimum 17 |
| p1 | OS | 6.0 | OS_CONVERGE | 8 | 1 | 1 | 0 | all_cooperative_backends_excluded 1, endpoint_separation 3, human_02 point (0.313339437384108, -1.3328410507426747) breaks the lane distance 1, nc_replay_not_qualified 2 |
| p1 | OS | 6.0 | OS_DISPERSE | 7 | 1 | 1 | 0 | human_01 point (-0.35768444009476785, 0.010629171375947655) breaks the lane distance 1, nc_replay_not_qualified 5 |
| p1 | OS | 6.0 | OS_PARALLEL | 1 | 1 | 1 | 0 |  |
| p1 | OS | 6.0 | OS_SPLIT | 2 | 1 | 1 | 0 | human_01 point (-0.41823111495528414, -1.0336129093605475) breaks the lane distance 1 |
| p1 | OS | 6.0 | OS_SQUARE | 1 | 1 | 1 | 0 |  |
| p1 | OS | 6.0 | OS_STATIC | 139 | 64 | 64 | 0 | nc_replay_not_qualified 11, no_crossing_route_from_semantic_zone 16, no_witness 1, robot_start_goal_below_minimum 13, stationary_proxies_overlap 3, stationary_proxy_overlaps_robot_endpoint 4, waiting_group_leaves_region 27 |
| p1 | OS | 8.0 | OS_CIRCLE | 2 | 1 | 1 | 0 | no_witness 1 |
| p1 | OS | 8.0 | OS_CLUTTER | 93 | 64 | 64 | 0 | clutter_poisson_disk_exhausted 2, nc_replay_not_qualified 27 |
| p1 | OS | 8.0 | OS_CONVERGE | 9 | 0 | 1 | 1 | endpoint_separation 5, nc_replay_not_qualified 3, near_duplicate 1 |
| p1 | OS | 8.0 | OS_DISPERSE | 1 | 1 | 1 | 0 |  |
| p1 | OS | 8.0 | OS_PARALLEL | 1 | 1 | 1 | 0 |  |
| p1 | OS | 8.0 | OS_SPLIT | 1 | 1 | 1 | 0 |  |
| p1 | OS | 8.0 | OS_SQUARE | 3 | 1 | 1 | 0 | nc_replay_not_qualified 1, square_missing_central_crossings 1 |
| p1 | OS | 8.0 | OS_STATIC | 93 | 64 | 64 | 0 | nc_replay_not_qualified 13, no_crossing_route_from_semantic_zone 1, stationary_proxies_overlap 1, waiting_group_leaves_region 14 |
| p1 | OS | 10.0 | OS_CIRCLE | 5 | 1 | 1 | 0 | endpoint_separation 2, nc_replay_not_qualified 1, no_witness 1 |
| p1 | OS | 10.0 | OS_CLUTTER | 120 | 64 | 64 | 0 | nc_replay_not_qualified 56 |
| p1 | OS | 10.0 | OS_CONVERGE | 9 | 0 | 1 | 1 | endpoint_separation 4, human_03 point (-0.7269517273224564, -0.028517688777833228) breaks the lane distance 1, nc_replay_not_qualified 3, no_nc_witness 1 |
| p1 | OS | 10.0 | OS_DISPERSE | 7 | 1 | 1 | 0 | nc_replay_not_qualified 6 |
| p1 | OS | 10.0 | OS_PARALLEL | 3 | 1 | 1 | 0 | nc_replay_not_qualified 1, no_witness 1 |
| p1 | OS | 10.0 | OS_SPLIT | 1 | 1 | 1 | 0 |  |
| p1 | OS | 10.0 | OS_SQUARE | 2 | 1 | 1 | 0 | nc_replay_not_qualified 1 |
| p1 | OS | 10.0 | OS_STATIC | 120 | 64 | 64 | 0 | nc_replay_not_qualified 26, no_witness 1, stationary_proxies_overlap 2, stationary_proxy_overlaps_robot_endpoint 2, waiting_group_leaves_region 25 |

| Lý do loại case | Số lượt |
| --- | --- |
| all_cooperative_backends_excluded | 1 |
| clutter_poisson_disk_exhausted | 32 |
| corridor_below_multi_min | 2 |
| endpoint_separation | 124 |
| human_01 point (-0.35768444009476785, 0.010629171375947655) breaks the lane distance | 1 |
| human_01 point (-0.41823111495528414, -1.0336129093605475) breaks the lane distance | 1 |
| human_02 point (0.313339437384108, -1.3328410507426747) breaks the lane distance | 1 |
| human_03 point (-0.7269517273224564, -0.028517688777833228) breaks the lane distance | 1 |
| nc_replay_not_qualified | 239 |
| near_duplicate | 125 |
| no_crossing_route_from_semantic_zone | 24 |
| no_nc_witness | 1 |
| no_witness | 138 |
| robot_start_goal_below_minimum | 46 |
| square_missing_central_crossings | 57 |
| stationary_proxies_overlap | 6 |
| stationary_proxy_overlaps_robot_endpoint | 6 |
| waiting_group_leaves_region | 66 |

| Backend | Lý do loại cặp | Số cặp |
| --- | --- | --- |
| avm_jupedsim | converge_timing | 1 |
| avm_jupedsim | guard | 15 |
| avm_jupedsim | replay_simulation_error | 18 |
| csm_jupedsim | converge_timing | 1 |
| csm_jupedsim | guard | 12 |
| csm_jupedsim | replay_simulation_error | 13 |
| orca | converge_timing | 2 |
| orca | guard | 7 |
| sfm_jupedsim | converge_timing | 1 |
| sfm_jupedsim | guard | 8 |
| sfm_jupedsim | replay_simulation_error | 11 |

## Lượt lặp và tỷ lệ NC

| Card | Split | TB / max v2 | TB / max v3 | NC v2 | NC v3 |
| --- | --- | --- | --- | --- | --- |
| BC | test_id | 17.80 / 18 | 17.80 / 18 | 17/89 (19.10%) | 17/89 (19.10%) |
| BC | test_ood | 16.80 / 18 | 16.80 / 18 | 0/84 (0.00%) | 0/84 (0.00%) |
| BC | train | 62.00 / 112 | 62.00 / 112 | 334/1674 (19.95%) | 334/1674 (19.95%) |
| BC | val_id | 17.80 / 18 | 17.80 / 18 | 17/89 (19.10%) | 17/89 (19.10%) |
| FA | test_id | 17.80 / 18 | 11.12 / 12 | 17/89 (19.10%) | 17/89 (19.10%) |
| FA | test_ood | 16.80 / 18 | 10.50 / 12 | 0/84 (0.00%) | 0/84 (0.00%) |
| FA | train | 55.53 / 56 | 24.14 / 35 | 334/1666 (20.05%) | 334/1666 (20.05%) |
| FA | val_id | 17.80 / 18 | 11.12 / 12 | 17/89 (19.10%) | 17/89 (19.10%) |
| IN | test_ood | 83.33 / 85 | 14.71 / 21 | 100/500 (20.00%) | 100/500 (20.00%) |
| MG | test_id | 84.00 / 84 | 21.00 / 23 | 17/84 (20.24%) | 17/84 (20.24%) |
| MG | test_ood | 84.00 / 84 | 21.00 / 21 | 0/84 (0.00%) | 0/84 (0.00%) |
| MG | train | 277.50 / 445 | 37.00 / 112 | 333/1665 (20.00%) | 333/1665 (20.00%) |
| MG | val_id | 84.00 / 84 | 21.00 / 23 | 17/84 (20.24%) | 17/84 (20.24%) |
| ND | test_id | 13.33 / 21 | 13.33 / 21 | 17/80 (21.25%) | 17/80 (21.25%) |
| ND | test_ood | 14.00 / 14 | 14.00 / 15 | 0/84 (0.00%) | 0/84 (0.00%) |
| ND | train | 46.25 / 47 | 46.25 / 47 | 333/1665 (20.00%) | 333/1665 (20.00%) |
| ND | val_id | 13.33 / 21 | 13.33 / 21 | 17/80 (21.25%) | 17/80 (21.25%) |
| OS | test_id | 5.27 / 11 | 4.65 / 10 | 16/79 (20.25%) | 16/79 (20.25%) |
| OS | test_ood | 5.53 / 7 | 3.19 / 6 | 0/83 (0.00%) | 0/83 (0.00%) |
| OS | train | 5.86 / 35 | 2.05 / 16 | 333/1665 (20.00%) | 333/1665 (20.00%) |
| OS | val_id | 5.27 / 11 | 4.65 / 10 | 16/79 (20.25%) | 16/79 (20.25%) |
| OT | test_id | 13.17 / 21 | 8.78 / 11 | 16/79 (20.25%) | 16/79 (20.25%) |
| OT | test_ood | 13.50 / 14 | 9.00 / 9 | 0/81 (0.00%) | 0/81 (0.00%) |
| OT | train | 46.25 / 105 | 22.20 / 69 | 333/1665 (20.00%) | 333/1665 (20.00%) |
| OT | val_id | 13.17 / 21 | 8.78 / 11 | 16/79 (20.25%) | 16/79 (20.25%) |

| Card | NC v2 mọi split | NC v3 mọi split |
| --- | --- | --- |
| BC | 368/1936 (19.01%) | 368/1936 (19.01%) |
| FA | 368/1928 (19.09%) | 368/1928 (19.09%) |
| IN | 100/500 (20.00%) | 100/500 (20.00%) |
| MG | 367/1917 (19.14%) | 367/1917 (19.14%) |
| ND | 367/1909 (19.22%) | 367/1909 (19.22%) |
| OS | 365/1906 (19.15%) | 365/1906 (19.15%) |
| OT | 365/1904 (19.17%) | 365/1904 (19.17%) |

- v2 train có 419 hình học, trung bình / tối đa 23.87 / 445 family mỗi hình học.
- v3 train có 1063 hình học, trung bình / tối đa 9.41 / 112 family mỗi hình học.
- NC toàn plan v3 2300/12000 (19.17%).

Cảnh báo lượt lặp train. Mốc trung bình 12 và tối đa 40 family mỗi hình học.

## IoU novelty và tag độ phức tạp

| Split | Hình học | Thiếu train cùng card | ≤0,85 | >0,85 | min / P25 / P50 / P75 / P95 / max |
| --- | --- | --- | --- | --- | --- |
| val_id | 57 | 0 | 26 | 31 | 0.431 / 0.712 / 0.886 / 0.947 / 0.974 / 1.000 |
| test_id | 58 | 0 | 20 | 38 | 0.544 / 0.772 / 0.929 / 0.961 / 1.000 / 1.000 |

| Phạm vi | easy | medium | hard |
| --- | --- | --- | --- |
| catalog (case) | 478 | 571 | 236 |
| train (family) | 4204 | 4936 | 860 |
| val_id (family) | 219 | 255 | 26 |
| test_id (family) | 213 | 218 | 69 |
| test_ood (family) | 734 | 214 | 52 |

| Yếu tố | Q1 | Q2 |
| --- | --- | --- |
| humans_near_path | 2.0 | 3.0 |
| min_clearance_m | 1.1799999999999997 | 2.4 |
| path_length_m | 6.040737134998929 | 7.600307028490444 |
| tortuosity | 1.0 | 1.0 |
| complexity_score | 2.0 | 4.0 |

## Việc cần chốt cho v1.1

- Bottleneck xếp hàng đơn chờ quyết định thay đổi E1. Approaching và Accompanying chờ hành vi backend. OS_MIRROR và nhiễu tham số hành vi kiểu HuNavSim 2.0 chờ chốt nghiên cứu.
- P2 được hoãn sang v1.1, gồm FLOORPLAN nối module và ngẫu nhiên hóa vật liệu, ánh sáng chỉ tác động RGB. P2-B cần kiểm chứng hình học, vật lý, LiDAR và depth giống từng bit. [ProcTHOR](https://arxiv.org/abs/2206.06994), [HSSD](https://arxiv.org/abs/2306.11290)
