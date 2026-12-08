# Bàn giao TASK PIPE cho INTEGRATE

Hai snapshot dùng trong TASK PIPE khai báo 12.000 family mỗi snapshot. Kiểm tra toàn bộ các hàng reference cho thấy 12.000/12.000 cấu hình ở từng snapshot dùng collider `fixed_cylinder` và visual `proxy`. Runner kiểm geometry, nguồn MJCF và roster đối chiếu catalog trước khi gắn profile cảm biến. Smoke giữ collider đã ghim trong mỗi hàng. Để khóa dataset v1 theo D13-A đã duyệt, INTEGRATE cần đối chiếu lại profile collider với cấu hình thực thi, qualify và dựng lại các record liên quan trong vùng sở hữu D-WORLD-2. [Sổ quyết định D13-PROD](../research/RESEARCHER_DECISION_REGISTER.md#3-d12b-mix-d13-prod-d11-storage--d18--pilot--production--đợt-23-task-0912--0914)

Ứng viên smoke IN có geometry ngắn nhất, family index 1556 trong p1-v6, case `in_crossing_w150_v4_t019`, không qua reset native vì `human_01.initial_pose is outside collision-free space`. Collector giữ attempt thất bại và seed gốc. Kiểm tra riêng geometry và spawn của case này tại bước qualify/phát hành lại. [Báo cáo TASK 09.11](../reports/dataset/TASK_09_11_REPORT.md)

D13-B chưa có UAL để đo các cổng sidestep. Tập v1 dùng phạm vi 32/48 của D13-A. Số tổ hợp mở mới để qualify trong INTEGRATE là 0. [Báo cáo D13-B](../reports/dataset/D13B_REPORT.md)

## Kết quả INTEGRATE (2026-12-08)

- **Collider.** Mọi hàng plan đến `p1-v6` dùng `fixed_cylinder` vì plan chép nguyên `base_runtime_config` của catalog (proxy, không có collider, không có biên tường, không có khối H1–H3). Qualify thì replay mọi case dưới hồ sơ `d13_articulated` v4. Plan `p1-v7` giải runtime bằng [collection_runtime.py](../../src/narrow_nav/dataset/collection_runtime.py), cho **24.000/24.000 bản ghi `articulated`**. Collector từ chối bản ghi không khớp bản ghim của catalog `p1/v5`.
- **IN family 1556.** `in_crossing_w150_v4_t019` lỗi trên nhánh PIPE vì nhánh đó chưa đọc `worlds.intersection_center_x_m`. Runtime dựng giao lộ tại `x = 0`, trong khi qualify dùng tâm dịch `+0,579 m`. Sau merge, case đạt reset native ở mọi backend và cả hai đầu jitter. Cổng [native_reset](../../src/narrow_nav/dataset/native_reset.py) chạy ở qualify và release. Kết quả: 1.841/1.841 case và 12.000/12.000 family đạt, 0 case loại.
- **D13-B.** Quyết định cuối giữ 32/48. [Báo cáo INTEGRATE](../reports/dataset/INTEGRATE_REPORT.md)
