# Bàn giao TASK PIPE cho INTEGRATE

Hai snapshot dùng trong TASK PIPE khai báo 12.000 family mỗi snapshot. Kiểm tra toàn bộ các hàng reference cho thấy 12.000/12.000 cấu hình ở từng snapshot dùng collider `fixed_cylinder` và visual `proxy`. Runner kiểm geometry, nguồn MJCF và roster đối chiếu catalog trước khi gắn profile cảm biến. Smoke giữ collider đã ghim trong mỗi hàng. Để khóa dataset v1 theo D13-A đã duyệt, INTEGRATE cần đối chiếu lại profile collider với cấu hình thực thi, qualify và dựng lại các record liên quan trong vùng sở hữu D-WORLD-2. [Sổ quyết định D13-PROD](../research/RESEARCHER_DECISION_REGISTER.md#3-d12b-mix-d13-prod-d11-storage--d18--pilot--production--đợt-23-task-0912--0914)

Ứng viên smoke IN có geometry ngắn nhất, family index 1556 trong p1-v6, case `in_crossing_w150_v4_t019`, không qua reset native vì `human_01.initial_pose is outside collision-free space`. Collector giữ attempt thất bại và seed gốc. Kiểm tra riêng geometry và spawn của case này tại bước qualify/phát hành lại. [Báo cáo TASK 09.11](../reports/dataset/TASK_09_11_REPORT.md)

D13-B chưa có UAL để đo các cổng sidestep. Tập v1 dùng phạm vi 32/48 của D13-A. Số tổ hợp mở mới để qualify trong INTEGRATE là 0. [Báo cáo D13-B](../reports/dataset/D13B_REPORT.md)
