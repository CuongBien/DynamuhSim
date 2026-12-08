# TASK 09.11 · Runner, writer và reader native

**Trạng thái** `PASS` cho cổng Local. Runtime thu `full_p22_vga`, MPPI vòng kín ở chế độ record-only, một backend người đã ghim trong mỗi episode và sáu kênh gồm RGB, Depth, LiDAR, IMU, encoder, odometry. Archive nguyên gốc dùng RGB8 VGA, Depth uint16 mm, hiệu chuẩn và timestamp. Ground truth, sự kiện và P5 nằm ở kênh ngoại tuyến.

## Bằng chứng p1/v3 với p1-v5

Family 985 dùng `fa_head_on_w120`, `orca`. Episode tự nhiên kết thúc `goal_reached` với 375 tick, 563 cặp RGB–Depth, hai anchor 2,2 s và 3,2 s, mỗi anchor bốn nhánh. Verify đọc lại từng stream, giữ nhãn sau terminal theo mask và ghép lại prefix từ archive. Nhánh 4a tái lập chỉ số và điều khiển lấy mẫu từ trace đầy đủ của tick anchor. Nhánh can thiệp giữ JSON theo schema D12b, còn ảnh nằm một lần trong episode natural.

Trace full chia thành lô tối đa 64 tick. Checksum, marker và cross-check nhánh chạy trước khi trạng thái được công bố. File Depth uint16 mm đi cùng digest native ghi tại thời điểm lấy mẫu; digest này cùng GT, tracker, backend và trace là đầu vào kiểm prefix. Khóa hồ sơ dùng trace full ở pha smoke theo cấu hình pilot. Lệnh `trace-index` xuất đầu vào của `d11_topk_weight_mass.py --freeze-k`. Ở production, compact train giữ top-K và 16 mẫu, từ chối khi K là null. Eval và mẫu kiểm toán train 5% chọn theo hash family giữ đủ 21 trường. Mọi tick anchor giữ đủ ứng viên. Việc đo K dùng dữ liệu train của pilot, thuộc 09.13.

## Smoke p1/v4 với p1-v6

| Card | Chỉ số dòng plan | Case | Kết thúc | Tick | Cặp RGB–Depth |
| --- | ---: | --- | --- | ---: | ---: |
| BC | 4001 | bc_blind_corner_w210_v4_t030 | goal_reached | 161 | 242 |
| FA | 5759 | fa_head_on_w120_v4_t017 | time_budget | 516 | 775 |
| FP | 4363 | fp_w210_v4_t027 | time_budget | 692 | 1.039 |
| IN | 3001 | in_crossing_w210 | robot_contact | 101 | 152 |
| MG | 4069 | mg_small_group_w360_v3_t004 | time_budget | 763 | 1.145 |
| ND | 5833 | nd_doorway_wait_w170_v4_t041 | goal_reached | 214 | 322 |
| OS | 881 | os_circle_6x8_v4_t040 | time_budget | 458 | 688 |
| OT | 4935 | ot_pedestrian_overtaking_w150_v4_t001 | goal_reached | 140 | 211 |

Tám episode có 4.574 cặp RGB–Depth và 985.706.604 byte trong shard. Kiểm checksum và đọc lại trọn stream đạt cả tám. Ca IN va chạm và các ca timeout có payload hợp lệ nên được giữ. Wave thử trước nghiệm thu đã bắt một record IN 1,50 m ở family 1556 trượt kiểm spawn. Lượt nghiệm thu dùng family 1501 của cùng card. Bằng chứng gốc và yêu cầu kiểm lại nằm ở bàn giao D-WORLD.

## Ngoại hình và nghiệm thu

Seed ngoại hình dùng SHA-256 của family cho mọi split. Adapter thay màu/tỷ lệ texture hiện có và đèn và áp tint khi có skin. So sánh native xác nhận RGB đổi trong khi Depth, LiDAR, trạng thái vật lý, GT, tensor MPPI và bản ghi lệnh khớp bit. Thời gian CPU dùng để báo cáo, nằm ngoài tín hiệu điều khiển. D435i vẫn clean.

Các archive nghiệm thu ghi commit nguồn `f3e831af00cfcd177c529af55cb45bd92b9b97ce` với cây sạch. Gói runtime smoke dùng Python 3.12.3, MuJoCo 4.0.0, EGL, tối đa bốn worker native và BLAS/OpenMP một thread. RSS quan sát ở lần đo tại giây 97 của pha song song là 1.070.240 KiB cho worker lớn nhất. Shard v3 gồm 128.896.992 byte. Dòng lệnh, kết quả pytest và danh sách stdout nằm trong `runs/task_pipe/`. [Bàn giao PIPE](../../handoff/PIPE_TO_WORLD.md) · [Hợp đồng archive](../../schemas/EPISODE_SCHEMA.md#archive-thu-task-0911)

Bộ dataset và native liên quan đạt 240 test. Bộ MPPI trace và D11-STORAGE đạt 31 test. Sau khi loại các lượt lặp trong đợt kiểm mã cuối, tổng cộng đạt 273 kiểm thử, 0 lỗi và 0 skip. Tóm tắt máy đọc nằm tại `runs/task_pipe/test_summary.json`.
