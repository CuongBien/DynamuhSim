# D-WORLD-2 · Catalog p1/v4 và plan p1-v6

Commit gốc `adafdf7a2faef484bd8167d2c0ce6778f6d4938f`. Qualification chạy trong worktree riêng trên nhánh `feat/d-world-2`, với tối đa 10 tiến trình `spawn` và 4 GiB không gian địa chỉ mỗi worker. BLAS và OpenMP dùng một thread, không dùng DISPLAY hoặc WAYLAND_DISPLAY. Venv và journal của D-WORLD được đọc từ checkout gốc. Mọi journal D-WORLD-2 được ghi dưới `runs/d_world2/`.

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
