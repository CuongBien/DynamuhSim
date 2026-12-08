# TASK 09.12 · Cửa sổ 10 Hz và index gia tăng

**Trạng thái** `PASS` cho cổng Local. Index ghim digest archive, family, anchor, nhánh và spec. Metadata gồm card, width, backend, lớp H/NC, complexity, geometry SHA, IoU với train nếu có, seed ngoại hình và platform. Index SQLite đặt cục bộ và mở lười khi đọc batch. Snapshot lưu membership và checksum, còn episode raw có một bản.

Cửa sổ dựng 21 quan sát, 20 khoảng lệnh lịch sử và 30 bước dự báo. Cảm biến xét cả thời điểm capture và availability trước khi chọn mẫu. RGB–Depth ra ảnh 256 × 256 với mask và nội chuẩn đã đổi; proprio theo D6/D16, điểm đích từ odometry và track từ cảm biến. M1 dùng mốc anchor và công thức D09, M2 BEV bốn lớp ở 120 × 120 và M3 dùng lớp hợp tác đã ghim. Các lệnh thực thi tương lai và GT thuộc kênh nhãn. Mẫu sau terminal mang mask, thời điểm và actor ID giữ theo archive. Bộ lấy mẫu train ghép một cửa sổ quan sát với một bộ can thiệp.

## Nghiệm thu Local

Index v4 có 1.364 cửa sổ và lần chạy lại thêm 0. Batch thật có 21 quan sát RGB–Depth, 20 lệnh lịch sử và 30 lệnh ứng viên. Index v3 có 174 cửa sổ, gồm 6 can thiệp; đã đọc cửa sổ anchor 3,2 s. Cửa sổ cuối v3 có 0 bước future hợp lệ và mọi lệnh future ngoài mask giữ rỗng. Kiểm riêng prefix 2k/5k/10k, danh sách eval bất biến, thêm index lặp không nhân bản và digest của revision. Các lưới terminal và bản mô tả batch nằm tại `runs/task_pipe/`.

Quyết định tạm về ảnh là resize toàn ảnh bằng nearest-neighbor ở đầu đọc để giữ nhất quán Depth và mask. Nội chuẩn được đổi theo phép resize. M2 của hai snapshot thử nghiệm dùng footprint hình trụ ghi trong các record đã ghim. INTEGRATE đối chiếu lại profile D13-A trước khi dùng dataset v1 chính thức. [Bàn giao PIPE](../../handoff/PIPE_TO_WORLD.md)
