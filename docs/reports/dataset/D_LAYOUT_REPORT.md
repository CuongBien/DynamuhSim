# D-LAYOUT · Catalog bố cục P1 v2

Kết quả PASS · Ngày 2026-12-07 · Nhánh `feat/layout-diversity` · Nguồn sinh catalog `28036b4dc4d4fd941cc19d41c3456fe04ca47a54`

Catalog `p1/v2` có **554 case và 539 hình học tĩnh**, tăng **467 case và 467 hình học** so với `p1/v1` (87 case, 72 hình học). Cả 12 ô OS đạt 24 case mới. Cả sáu bề rộng ND đạt 8 case mới, gồm hai biến thể hai người tại 2,10 m. Bốn ô hành lang hết lượt thử trước khi đủ mục tiêu và năm ô MG thiếu điều kiện E1. Catalog cũ khóa tại `ef3b3076`. So sánh sử dụng cùng quota D18, với 12.000 family gồm 10.000 train và bốn phần đánh giá 500 family. Master Plan xuất hai record kế hoạch mỗi family, tổng 24.000 record. Các phép đếm lượt lặp và NC dùng family làm đơn vị. Các bảng đếm bố cục theo `geometry_sha256` của walkable polygon đã biên dịch trong MuJoCo. Một bố cục có thể được dùng cho nhiều tương tác OT hoặc nhiều case OS cũ.

- Catalog v1 giữ nguyên hai SHA-256 cấp file và 87 payload case trong catalog v2. Ca đối chứng `nd_doorway_centerline_counterexample_w090` thuộc catalog, ngoài allocation `p1-v4`. [MANIFEST v1](../../../data/catalogs/p1/v1/MANIFEST.json)
- Pipeline sinh trial theo SHA-256 trong từng ô. Room OS theo kích thước danh định, room jitter ±0,5 m, robot lệch ngang tối đa 1,0 m, cách tường ít nhất 1,0 m, khoảng thẳng start–goal ít nhất 5,0 m, cột Ø0,4 m, nhóm và lịch trình theo E4. FA, ND, BC, OT, MG giữ width danh định và không thêm vật cản trong lối thông thủy. IN giữ danh mục OOD có sẵn.
- E0 biên dịch MuJoCo, rồi E1 xác minh head count, thân quét và làn. E2 dùng witness và verifier hiện có, giới hạn CPU tìm kiếm 60 s. Thời lượng episode mô phỏng theo D14 vẫn là trường riêng. E3 chỉ thử các δ đã duyệt sau các repair dời spawn. ND khóa cả aperture đo được và width danh định.
- Replay chạy native trên ORCA, AVM, CSM, SFM và NC khi witness NC cho phép. B4 loại cặp CONVERGE sai timing. Biên guard giữ 250 substep 2 ms trên từng người. Catalog v2 loại cặp mới vượt guard hoặc thiếu đo guard do lỗi mô phỏng, rồi loại case nếu hết cặp có thể dùng. Cooperative replay contact là outcome theo B2. MPPI không được dùng ở bất kỳ cổng chọn case nào. [D-ENV](D_ENV_REPORT.md)
- Dedupe so occupancy raster world XY với ô 0,1 m. Hai lưới dùng cùng khung chữ nhật bao cả hai footprint bản đồ và một ô viền. Ngưỡng IoU ô chiếm chỗ >0,95, đồng thời cả start và goal cách nhau <0,30 m. Case xuất hiện trước trong thứ tự catalog v1 hoặc hash v2 được giữ. Ngưỡng và budget được ghim trong MANIFEST v2.
- Quota vẫn phân theo Card × Width/Room danh định × Backend × H/NC, kèm mẫu OS. Các split giữ nguyên điều kiện holdout SFM và IN. Kế hoạch dành layout riêng theo fingerprint cho các phần đánh giá, ưu tiên bảo toàn độ phủ train, rồi dồn quota trong cùng card nếu thiếu layout cho một ô. [Cấu hình split](../../../configs/dataset/d18_splits_qa_v3.yaml)

## Quyết định tạm

- Budget như số **case mới** theo ô. Target 24 mới cho mỗi mẫu × lớp phòng OS và 8 mới cho mỗi card × width đủ điều kiện. Mỗi ô thử tối đa ba lần target. Nhóm OT luân phiên ba subtype trong cùng ô theo thứ tự trial hash. MG giữ các ô không đạt E1 trong bảng thiếu hụt. Tám case MG mới ban đầu chỉ cung cấp hai hình học chạy CSM khi tính cả case v1. Trong budget 24 trial, lượt thứ 17 tìm được `mg_small_group_w210_v2_t005` (CSM 189 substep, đạt đích cả năm replay). Case này thay `mg_small_group_w210_v2_t010` (CSM 796 substep). Cả ba split ID có đủ lựa chọn CSM và tổng slot MG vẫn là tám case mới.
- Giờ đến cửa ND sớm được mô hình hóa qua spawn gần hơn. Giờ đến muộn dùng lịch khởi hành của lớp hợp tác đã có, lượng tử 0,1 s. NC giữ quy luật đi ngay, với witness và kiểm replay riêng. Người được khởi tạo ở reset.
- Thẻ v2 lưu trong `complexity_by_case_id` để giữ nguyên 87 payload gốc. Điểm thô được đo lại trên toàn danh mục và cắt tam phân vị tại phân bố v2. Các ngưỡng có giá trị trùng vì yếu tố rời rạc nên số case từng tier không nhất thiết bằng nhau. Thẻ chỉ dùng để báo cáo và đánh giá phân tầng.

## Fingerprint và tài nguyên

| Artifact | SHA-256 |
| --- | --- |
| `p1/v1/catalog.json` | `92d024292aa80db530ca76510a7b69aa43e616df867187b525164e11102c05fc` |
| `p1/v1/MANIFEST.json` | `b05d7b2c0ffd75c037748f0183bdd1ee2b938a9023b8ec90655214f6685793ca` |
| `p1/v2/catalog_sha256` | `f30ad2d217a91b8014c1058874029f50d1e6db254f4f8aa22f65de8c49933371` |
| `p1/v2/catalog.json` | `1b4348d62f4a0e5e2b5ca58e2eef0fd8bb75d8414337343f2454edc0664803c0` |
| `p1/v2/MANIFEST.json` | `0894f9b841a66bb7ed97c32dffc1614876b36c80f6430773f7c1c1bd7e2045fd` |

MANIFEST ghi `dirty: false`. Cả hai file v2 được dựng lại từ journal với một worker rồi đối chiếu bằng `cmp`, khớp từng byte. Hai case ND và OS được tìm witness và chạy lại ORCA/NC độc lập. Bốn bản ghi replay khớp từng byte sau khi bỏ chẩn đoán thời gian và RAM. [MANIFEST v2](../../../data/catalogs/p1/v2/MANIFEST.json)

Lượt qualify local dùng 14 rồi 15 worker spawn, trần không gian địa chỉ 4 GiB/worker. Ước lượng ban đầu là 2–3 giờ. Sau ba lô, ước lượng từ replay OS có thể vượt ba giờ. Sắp lịch replay nặng trước trong từng lô và tính trước các lượt độc lập khi còn CPU trống đã đưa lần chạy chính về dưới mốc ba giờ. Tổng thời gian ghi theo ba chặng khoảng 177,3 phút. Lô 41 hoàn tất; journal ghi 686 lượt ứng viên được xét, 2.473 lượt replay dùng trong quyết định và RSS đỉnh 477,63 MiB/worker. MuJoCo `4.0.0`, Shapely `2.2.0`, JuPedSim `1.4.2+task04u`. Qualification chỉ chạy vật lý headless. Hai lượt tính trước OS hết hạn riêng và các job còn thiếu được xử lý qua journal chính. Hai lần chuyển journal sau khi đổi lịch chạy và điều kiện phủ MG đã so phần biên dịch/replay để giữ nguyên kết quả vật lý đã lưu.

Auto-review chặn tải bundle mã/lịch sử Git và tarball chứa catalog đầu vào lên `My Drive/DynamuhSim/bundles/`. Tệp checksum staging `SHA256SUMS_571410a72983` đã được tải vào thư mục riêng này. Lượt chính hoàn tất trên local. Parity Colab của D19 chưa được kiểm trong task này.

## Catalog và split

| Card | Case v1 → v2 | Hình học v1 → v2 | train | val_id | test_id | test_ood |
| --- | --- | --- | --- | --- | --- | --- |
| BC | 5 → 42 | 5 → 42 | 5 → 27 | 5 → 5 | 5 → 5 | 5 → 5 |
| FA | 5 → 45 | 5 → 45 | 5 → 30 | 5 → 5 | 5 → 5 | 5 → 5 |
| IN | 6 → 6 | 6 → 6 | 0 → 0 | 0 → 0 | 0 → 0 | 6 → 6 |
| MG | 1 → 9 | 1 → 9 | 1 → 6 | 1 → 1 | 1 → 1 | 1 → 1 |
| ND | 7 → 55 | 6 → 54 | 6 → 36 | 6 → 6 | 6 → 6 | 6 → 6 |
| OS | 47 → 335 | 41 → 329 | 41 → 284 | 19 → 15 | 19 → 15 | 22 → 15 |
| OT | 16 → 62 | 8 → 54 | 8 → 36 | 8 → 6 | 8 → 6 | 8 → 6 |
| Tổng duy nhất | 87 → 554 | 72 → 539 | 66 → 419 | 44 → 38 | 44 → 38 | 53 → 44 |

| Hai split | Case giao v1 → v2 | Hình học giao v1 → v2 |
| --- | --- | --- |
| train × val_id | 53 → 0 | 44 → 0 |
| train × test_id | 53 → 0 | 44 → 0 |
| train × test_ood | 60 → 0 | 47 → 0 |
| val_id × test_id | 53 → 0 | 44 → 0 |
| val_id × test_ood | 46 → 0 | 38 → 0 |
| test_id × test_ood | 46 → 0 | 38 → 0 |

| Chỉ số | v1 | v2 |
| --- | --- | --- |
| Family | 12000 | 12000 |
| Hình học xuất hiện trong plan | 72 | 539 |
| Family mỗi hình học trong plan | 166.67 | 22.26 |
| Case có family | 87 | 553 |
| Family nhiều nhất trên một hình học | 1917 | 445 |
| Đối chứng ND trong plan | Có | 0 family |

## Số lượng và lý do theo ô

| Card | Lớp danh định (m) | Mẫu | Case v1 → v2 | Layout v1 → v2 | Train / val / test ID / OOD v1 → v2 | Lượt thử | Đạt / mục tiêu mới | Lý do thiếu |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| BC | 0.9 |  | 0 → 0 | 0 → 0 | 0 → 0 / 0 → 0 / 0 → 0 / 0 → 0 | 24 | 0/8 | no_witness 24 |
| BC | 1.2 |  | 1 → 6 | 1 → 6 | 1 → 3 / 1 → 1 / 1 → 1 / 1 → 1 | 24 | 5/8 | no_witness 19 |
| BC | 1.5 |  | 1 → 9 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 16 | 8/8 | — |
| BC | 1.7 |  | 1 → 9 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 11 | 8/8 | — |
| BC | 1.9 |  | 1 → 9 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 10 | 8/8 | — |
| BC | 2.1 |  | 1 → 9 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 8 | 8/8 | — |
| FA | 0.9 |  | 0 → 0 | 0 → 0 | 0 → 0 / 0 → 0 / 0 → 0 / 0 → 0 | 24 | 0/8 | no_witness 24 |
| FA | 1.2 |  | 1 → 9 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 9 | 8/8 | — |
| FA | 1.5 |  | 1 → 9 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 9 | 8/8 | — |
| FA | 1.7 |  | 1 → 9 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 8 | 8/8 | — |
| FA | 1.9 |  | 1 → 9 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 8 | 8/8 | — |
| FA | 2.1 |  | 1 → 9 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 8 | 8/8 | — |
| IN | 0.9 |  | 1 → 1 | 1 → 1 | 0 → 0 / 0 → 0 / 0 → 0 / 1 → 1 | — | —/— | — |
| IN | 1.2 |  | 1 → 1 | 1 → 1 | 0 → 0 / 0 → 0 / 0 → 0 / 1 → 1 | — | —/— | — |
| IN | 1.5 |  | 1 → 1 | 1 → 1 | 0 → 0 / 0 → 0 / 0 → 0 / 1 → 1 | — | —/— | — |
| IN | 1.7 |  | 1 → 1 | 1 → 1 | 0 → 0 / 0 → 0 / 0 → 0 / 1 → 1 | — | —/— | — |
| IN | 1.9 |  | 1 → 1 | 1 → 1 | 0 → 0 / 0 → 0 / 0 → 0 / 1 → 1 | — | —/— | — |
| IN | 2.1 |  | 1 → 1 | 1 → 1 | 0 → 0 / 0 → 0 / 0 → 0 / 1 → 1 | — | —/— | — |
| MG | 0.9 |  | 0 → 0 | 0 → 0 | 0 → 0 / 0 → 0 / 0 → 0 / 0 → 0 | 0 | 0/8 | corridor_below_multi_min |
| MG | 1.2 |  | 0 → 0 | 0 → 0 | 0 → 0 / 0 → 0 / 0 → 0 / 0 → 0 | 0 | 0/8 | corridor_below_multi_min |
| MG | 1.5 |  | 0 → 0 | 0 → 0 | 0 → 0 / 0 → 0 / 0 → 0 / 0 → 0 | 0 | 0/8 | corridor_below_multi_min |
| MG | 1.7 |  | 0 → 0 | 0 → 0 | 0 → 0 / 0 → 0 / 0 → 0 / 0 → 0 | 0 | 0/8 | corridor_below_multi_min |
| MG | 1.9 |  | 0 → 0 | 0 → 0 | 0 → 0 / 0 → 0 / 0 → 0 / 0 → 0 | 0 | 0/8 | corridor_below_multi_min |
| MG | 2.1 |  | 1 → 9 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 17 | 8/8 | — |
| ND | 0.9 |  | 2 → 10 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 8 | 8/8 | — |
| ND | 1.2 |  | 1 → 9 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 8 | 8/8 | — |
| ND | 1.5 |  | 1 → 9 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 8 | 8/8 | — |
| ND | 1.7 |  | 1 → 9 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 8 | 8/8 | — |
| ND | 1.9 |  | 1 → 9 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 8 | 8/8 | — |
| ND | 2.1 |  | 1 → 9 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 8 | 8/8 | — |
| OS | 6.0 | OS_CONVERGE | 4 → 28 | 3 → 27 | 3 → 22 / 2 → 2 / 2 → 2 / 1 → 1 | 39 | 24/24 | — |
| OS | 6.0 | OS_DISPERSE | 4 → 28 | 4 → 28 | 4 → 25 / 3 → 1 / 3 → 1 / 3 → 1 | 31 | 24/24 | — |
| OS | 6.0 | OS_PARALLEL | 4 → 28 | 3 → 27 | 3 → 24 / 1 → 1 / 1 → 1 / 2 → 1 | 34 | 24/24 | — |
| OS | 6.0 | OS_SPLIT | 4 → 28 | 4 → 28 | 4 → 25 / 1 → 1 / 1 → 1 / 2 → 1 | 38 | 24/24 | — |
| OS | 8.0 | OS_CONVERGE | 4 → 28 | 4 → 28 | 4 → 23 / 2 → 2 / 2 → 2 / 0 → 1 | 41 | 24/24 | — |
| OS | 8.0 | OS_DISPERSE | 4 → 28 | 3 → 27 | 3 → 22 / 1 → 1 / 1 → 1 / 2 → 3 | 26 | 24/24 | — |
| OS | 8.0 | OS_PARALLEL | 4 → 28 | 4 → 28 | 4 → 25 / 1 → 1 / 1 → 1 / 3 → 1 | 30 | 24/24 | — |
| OS | 8.0 | OS_SPLIT | 4 → 28 | 4 → 28 | 4 → 25 / 1 → 1 / 1 → 1 / 3 → 1 | 31 | 24/24 | — |
| OS | 10.0 | OS_CONVERGE | 3 → 27 | 3 → 27 | 3 → 22 / 2 → 2 / 2 → 2 / 0 → 1 | 34 | 24/24 | — |
| OS | 10.0 | OS_DISPERSE | 4 → 28 | 4 → 28 | 4 → 24 / 1 → 1 / 1 → 1 / 3 → 2 | 27 | 24/24 | — |
| OS | 10.0 | OS_PARALLEL | 4 → 28 | 4 → 28 | 4 → 25 / 3 → 1 / 3 → 1 / 3 → 1 | 30 | 24/24 | — |
| OS | 10.0 | OS_SPLIT | 4 → 28 | 4 → 28 | 4 → 25 / 3 → 1 / 3 → 1 / 3 → 1 | 34 | 24/24 | — |
| OT | 0.9 |  | 1 → 7 | 1 → 7 | 1 → 4 / 1 → 1 / 1 → 1 / 1 → 1 | 24 | 6/8 | near_duplicate 2 · no_witness 16 |
| OT | 1.2 |  | 3 → 11 | 3 → 11 | 3 → 8 / 3 → 1 / 3 → 1 / 3 → 1 | 8 | 8/8 | — |
| OT | 1.5 |  | 3 → 11 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 10 | 8/8 | — |
| OT | 1.7 |  | 3 → 11 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 8 | 8/8 | — |
| OT | 1.9 |  | 3 → 11 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 8 | 8/8 | — |
| OT | 2.1 |  | 3 → 11 | 1 → 9 | 1 → 6 / 1 → 1 / 1 → 1 / 1 → 1 | 9 | 8/8 | — |

| Lý do loại ứng viên | Số lượng |
| --- | --- |
| all_backends_excluded | 12 |
| guard | 14 |
| invalid_geometry_or_roster | 68 |
| near_duplicate | 14 |
| no_backend_coverage_gain | 7 |
| no_witness | 103 |
| replaced_for_backend_coverage | 1 |

| Lý do loại cặp mới case × backend | Số lượng |
| --- | --- |
| converge_timing | 231 |
| guard | 272 |
| replay_simulation_error | 21 |
| witness_replay_fail | 86 |


Hai biến thể ND hai người là `nd_doorway_wait_w210_v2_t003` và `nd_doorway_wait_w210_v2_t004`. Cả hai có `W_actual = 2,10 m` và `W_multi_min = 1,8872 m`. Trong 179 case hành lang/cửa mới, số case theo δ E3 bằng `0 / 0,05 / 0,10 / 0,15 m` lần lượt là `156 / 13 / 2 / 8`. Toàn bộ ND giữ δ bằng 0. Các biến thể BC thay cả chiều dài nhánh và tâm hốc. FA, OT và MG dùng hành lang hiện có cùng chiều ngang danh định.

Bảng lỗi cặp gồm các cặp được ghi từ ứng viên đã replay, kể cả ứng viên bị loại sau đó. Có 208 case mới được giữ với ít nhất một kết quả replay chạm ngưỡng guard. Các backend vượt ngưỡng trên những case này bị loại ở mức cặp. Lỗi bước mô phỏng làm mất bằng chứng guard của cặp và được ghi `replay_simulation_error`. Lượt replay cooperative kết thúc do tiếp xúc hoặc hết lệnh vẫn giữ outcome B2 riêng.

## Descriptor

Mỗi ô có dạng `n · min / trung vị / max`. Hai phòng ND tính thành hai phép đo. Chiều dài từng phòng ND đo từ tim cửa. Góc đoạn đầu đo giữa hai hướng dịch chuyển trong frame world.

| Descriptor | v1 | v2 |
| --- | --- | --- |
| BC chiều dài nhánh (m) | 5 · 4.00 / 4.00 / 4.00 | 42 · 3.93 / 4.36 / 5.00 |
| BC tâm hốc dọc X (m) | 5 · -2.80 / -2.80 / -2.80 | 42 · -3.00 / -2.38 / -1.85 |
| Góc giữa hướng đoạn đầu của robot và người (°) | 226 · 0.00 / 100.20 / 180.00 | 1525 · 0.00 / 107.44 / 180.00 |
| Hành lang FA/BC/OT/MG chiều dài chính (m) | 27 · 10.00 / 16.00 / 16.00 | 158 · 8.57 / 12.85 / 17.48 |
| ND bề dày vách cửa (m) | 7 · 0.25 / 0.25 / 0.25 | 55 · 0.16 / 0.25 / 0.40 |
| ND bề rộng cửa đo được (m) | 7 · 0.90 / 1.50 / 2.10 | 55 · 0.90 / 1.50 / 2.10 |
| ND chiều dài phòng (m) | 14 · 5.00 / 5.00 / 5.00 | 110 · 4.50 / 4.99 / 5.50 |
| ND chiều rộng phòng (m) | 14 · 4.50 / 5.10 / 5.70 | 110 · 4.04 / 5.12 / 6.16 |
| ND thời gian chờ khởi hành người (s) | 7 · 0.00 / 0.00 / 0.00 | 55 · 0.00 / 0.00 / 1.40 |
| ND vị trí cửa theo Y (m) | 7 · 0.00 / 0.00 / 0.00 | 55 · -0.62 / 0.00 / 0.63 |
| OS PARALLEL góc cắt (°) | 12 · 64.20 / 75.49 / 88.92 | 59 · 60.10 / 75.62 / 89.99 |
| OS chiều dài phòng (m) | 47 · 8.00 / 10.00 / 12.00 | 335 · 7.51 / 10.00 / 12.49 |
| OS chiều rộng phòng (m) | 47 · 6.00 / 8.00 / 10.00 | 335 · 5.50 / 8.00 / 10.49 |
| OS số cột | 47 · 0.00 / 1.00 / 2.00 | 335 · 0.00 / 1.00 / 3.00 |
| OS số nhóm | 47 · 1.00 / 1.00 / 3.00 | 335 · 1.00 / 1.00 / 3.00 |
| Robot khoảng cách thẳng start–goal (m) | 87 · 4.00 / 6.00 / 11.65 | 554 · 3.55 / 6.13 / 11.65 |
| Số người mỗi case | 87 · 1.00 / 3.00 / 5.00 | 554 · 1.00 / 3.00 / 5.00 |
| Số nhóm mỗi case | 87 · 0.00 / 1.00 / 3.00 | 554 · 0.00 / 1.00 / 3.00 |
| Tốc độ danh định mỗi người (m/s) | 226 · 0.52 / 0.88 / 1.25 | 1525 · 0.52 / 0.86 / 1.29 |

| Descriptor rời rạc | v1 | v2 |
| --- | --- | --- |
| OS số cột | 0 → 9, 1 → 16, 2 → 22 | 0 → 93, 1 → 93, 2 → 94, 3 → 55 |
| OS số nhóm | 1 → 35, 2 → 4, 3 → 8 | 1 → 251, 2 → 40, 3 → 44 |
| Số người mỗi case | 1 → 39, 2 → 3, 3 → 15, 4 → 14, 5 → 16 | 1 → 208, 2 → 40, 3 → 89, 4 → 115, 5 → 102 |
| Số nhóm mỗi case | 0 → 39, 1 → 36, 2 → 4, 3 → 8 | 0 → 210, 1 → 260, 2 → 40, 3 → 44 |

## Thẻ độ phức tạp và NC

| Yếu tố | Min / trung vị / max v1 | Min / trung vị / max v2 | q⅓ / q⅔ v1 → v2 |
| --- | --- | --- | --- |
| humans_near_path | 87 · 1.00 / 2.00 / 5.00 | 554 · 1.00 / 3.00 / 5.00 | 1.0000 / 3.0000 → 1.0000 / 4.0000 |
| mean_free_width_m | 87 · 0.66 / 2.46 / 6.87 | 554 · 0.66 / 2.93 / 7.20 | 1.8627 / 3.6194 → 2.1673 / 4.1503 |
| path_length_m | 87 · 4.00 / 6.00 / 11.65 | 554 · 3.55 / 6.13 / 11.65 | 5.4381 / 7.3960 → 5.5772 / 7.4663 |
| turns_over_threshold | 87 · 0.00 / 0.00 / 1.00 | 554 · 0.00 / 0.00 / 1.00 | 0.0000 / 0.0000 → 0.0000 / 0.0000 |
| Tổng điểm | — | — | 2.0000 / 3.0000 → 2.0000 / 3.0000 |

| Card | Easy | Medium | Hard | NC v1 (family) | NC v2 (family) |
| --- | --- | --- | --- | --- | --- |
| BC | 2 → 22 | 0 → 0 | 3 → 20 | 368/1936 (19.01%) | 368/1936 (19.01%) |
| FA | 0 → 7 | 5 → 38 | 0 → 0 | 368/1928 (19.09%) | 368/1928 (19.09%) |
| IN | 6 → 6 | 0 → 0 | 0 → 0 | 100/500 (20.00%) | 100/500 (20.00%) |
| MG | 0 → 0 | 0 → 0 | 1 → 9 | 367/1917 (19.14%) | 367/1917 (19.14%) |
| ND | 7 → 54 | 0 → 1 | 0 → 0 | 367/1909 (19.22%) | 367/1909 (19.22%) |
| OS | 4 → 75 | 23 → 168 | 20 → 92 | 365/1906 (19.15%) | 365/1906 (19.15%) |
| OT | 11 → 38 | 5 → 23 | 0 → 1 | 365/1904 (19.17%) | 365/1904 (19.17%) |
| Toàn bộ | 30 → 202 | 33 → 230 | 24 → 122 | 2300/12000 (19.17%) | 2300/12000 (19.17%) |

Tất cả 553 case đủ điều kiện đều có family trong p1-v4. Cả 539 hình học catalog xuất hiện trong plan. NC chiếm 20% trong các phần có NC. Phần OOD backend gồm 500 family SFM, đưa tỷ lệ toàn plan về 19,17%, trong khoảng mục tiêu 19–21%. Nếu tính mọi record kế hoạch đã xuất, mức lặp bình quân là 44,53 record mỗi hình học.

## Kiểm tra plan và catalog

- Plan `p1-v4` có ID `3a96b78117c8621843f996ff160ed9344db91a548d28501223f35d3c491e7255`. Entry point `scripts.dataset.plan` dựng và xác minh cả 24.000 record. Đọc lại toàn bộ JSONL xác nhận 553 case thuộc đúng một split, không có giao ở mức case hoặc bố cục, và 539 hình học xuất hiện. Ca đối chứng ND có 0 record. IN chỉ có ở OOD card. SFM chỉ có ở OOD backend. Tầng của từng record giữ width/room danh định và mẫu OS.
- E1 kiểm head count. E2 chạy verifier chứng minh lại witness danh định và witness NC đủ điều kiện trên toàn catalog. D13-A được kiểm với geometry và điểm đầu/cuối đã lưu. Kiểm tra riêng áp aperture ND đo được, witness temporal, khoảng bề dày vách và điều kiện hai người. Dedupe kiểm lưới và hai đầu mút trên các case mới.
- Trong lượt test đầu, `test_s03_id_proportions_match_training` phát hiện mất đối tượng thiết kế ID dùng chung giữa ba tập ở phiên bản cũ. Commit `571410a7` khôi phục hợp đồng đó. Lượt đầu có 171 pass và một fail. Chạy lại riêng `tests/dataset/test_d18_splits_unit.py` đạt 12/12.

Các lệnh đã dùng từ gốc repo:

```bash
env -u DISPLAY -u WAYLAND_DISPLAY OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=egl \
  runs/native_runtime/venv/bin/python -B -m scripts.dataset.layout_diversity \
  --work-dir runs/d_layout_release --workers 15 --release-dir data/catalogs/p1/v2
env -u DISPLAY -u WAYLAND_DISPLAY OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=egl \
  runs/native_runtime/venv/bin/python -B -m pytest -q -p no:cacheprovider -rfE \
  --junitxml=runs/d_layout_release/dataset_final.xml tests/dataset
env -u DISPLAY -u WAYLAND_DISPLAY OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=egl \
  runs/native_runtime/venv/bin/python -B -m pytest -q -p no:cacheprovider -rfE \
  --junitxml=runs/d_layout_release/native_final.xml \
  tests/simulation/test_world_geometry.py tests/simulation/test_authored_worlds.py \
  tests/unit/test_d_env_e6_stall.py tests/simulation/test_d_env_e6_stall_native.py
runs/native_runtime/venv/bin/python -B -m scripts.dataset.plan build \
  --catalog data/catalogs/p1/v2/catalog.json --size 24000 \
  --output runs/d_layout_release/plan_p1_v4_24000.jsonl
runs/native_runtime/venv/bin/python -B -m scripts.dataset.plan inspect \
  --catalog data/catalogs/p1/v2/catalog.json --snapshot runs/d_layout_release/plan_p1_v4_24000.jsonl
.venv/bin/ruff check .
git diff --check
```

Lượt dataset cuối đạt 177/177, gồm kiểm split, quota và 2k ⊂ 5k ⊂ 10k. Năm test riêng D-LAYOUT đạt 5/5. Kiểm thử hình học MuJoCo và E6 đạt 83/83. Hai bộ test cuối có 0 lỗi và 0 skip. Ruff và kiểm diff đều đạt. Kết quả `plan inspect`, kiểm split và log kiểm thử nằm dưới `runs/d_layout_release/`.

## Bundle Colab

Dựng bundle từ commit chứa catalog và báo cáo bằng `bash scripts/colab/make_bundle.sh HEAD runs/d_layout_colab_final`. Gói theo quy trình Colab hiện có gồm `DynamuhSim_<sha12>.bundle`, `d_env_inputs_<sha12>.tar.gz` và `SHA256SUMS_<sha12>`. Hai native input D19 đã có trong thư mục `native-inputs/` của Drive. Các cell parity trong notebook hiện tại tiếp tục trỏ catalog v1. Có thể tạo lại kế hoạch p1-v4 từ v2 bằng lệnh `scripts.dataset.plan build` ở trên sau khi checkout commit từ bundle. TASK 09.11 nằm ngoài đợt này.
