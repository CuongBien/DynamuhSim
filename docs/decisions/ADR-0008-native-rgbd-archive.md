# ADR-0008 · Bản ghi RGB–Depth gốc và tiền xử lý chung

**Trạng thái** · Chấp nhận theo quyết định researcher ngày 2026-12-04

MuJoCo render RGB và Depth cùng mốc vật lý, theo hai camera rectified đã hiệu chuẩn. Runtime trả ảnh gốc theo lưới camera và giữ Depth quang học theo mét cho các module đang chạy. Recorder ghi cặp ảnh trong NPZ nén lossless. Phiên bản lưu trữ mới dùng RGB8 và Depth uint16 theo mm, với mask và metadata giải mã rõ ràng. Dữ liệu ghi trước đó vẫn đọc được theo định dạng cũ khi có cặp RGB–Depth.

Archive episode giữ từng stream theo nhịp và frame gốc, snapshot ground truth, lệnh, đích, hình học tĩnh và bằng chứng visibility exteroception riêng. Adapter công bố trạng thái tách khỏi bộ nhớ engine tại mốc capture cho cổng archive đặc quyền. Visibility theo RGB, Depth và LiDAR nằm cùng kênh ground truth. IMU, encoder và odometry có trạng thái mẫu, còn visibility người không áp dụng cho các stream đó.

Training lấy feature, tensor và nhãn từ bản ghi nguồn theo cấu hình ablation. 256×256 là một cấu hình phía training. M1–M3 là mục tiêu trọng tâm, Future Depth và Future Robot Trajectory là mở rộng tùy chọn. Khi triển khai robot thật, dùng phép biến đổi và các nguồn dữ liệu quan sát đã chọn lúc huấn luyện.

Module `dataset.rgbd_preprocessing` gọi các phần độc lập engine về hiệu chuẩn camera, codec NPZ và augmentation từ `simulation`. Camera capture và recorder tiếp tục sở hữu bản ghi nguồn. YAML của pipeline có schema riêng với cấu hình sensor.

[Schema episode](../schemas/EPISODE_SCHEMA.md) · [Cấu hình tiền xử lý](../../configs/dataset/rgbd_preprocessing_v1.yaml)
