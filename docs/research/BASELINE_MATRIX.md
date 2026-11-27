# Ma trận baseline

NarrowNav nghiên cứu Action-Conditioned World Model + MPPI. Các điều kiện có ID và cấu hình riêng.

| Nhóm | Điều kiện | Tín hiệu đầu vào | Trạng thái và biến so sánh |
| --- | --- | --- | --- |
| Hành vi người | ORCA, SFM, AVM, CSM V2 | `HumanContext` theo backend | Backend đã tích hợp và benchmark dưới kích thích robot cố định. Xem giới hạn khoa học ở 08F. |
| Hành vi người | Scripted | `HumanContext` và kịch bản cố định | Fixture runtime lặp lại được. |
| Dự báo | Vận tốc không đổi | Track từ kênh quan sát | Đối chứng quỹ đạo dự kiến. Chỉ báo occupancy/uncertainty nếu baseline định nghĩa đầu ra tương ứng. |
| Dự báo | Mô hình không điều kiện hành động | Lịch sử quan sát hoặc feature | Đối chứng dự kiến cho tác động của điều kiện hành động. |
| Dự báo | Action-Conditioned World Model | Cùng lịch sử, hành động quá khứ và lệnh ứng viên có sẵn tại anchor | Dự kiến trả quỹ đạo M1 và occupancy BEV M2 tới 3 giây, cùng xác suất lớp hợp tác H1–H3 (M3). |
| Điều hướng | MPPI baseline | Quan sát, bản đồ/nhiệm vụ được phép và costmap | TASK 09.07 triển khai controller; 09.08 ghi trace. |
| Điều hướng | MPPI có Risk Map từ World Model | Cùng nguồn quan sát/nhiệm vụ, thêm dự báo đã căn thời gian và frame | Đối chứng dự kiến để đo tác động của dự báo. |

[Đầu vào TASK 09.01](../reports/dataset/TASK_09_00_REPORT.md#đầu-vào-task-0901) · [Kết luận benchmark 08F](../reports/human_models/TASK_08F_REPORT.md)

## Kiểm soát so sánh

- Ghép cặp episode theo scenario/seed, cố định robot, sensor, giới hạn lệnh, quy tắc dừng và thông tin nhiệm vụ. Giữ backend người trong một cặp điều hướng. Báo riêng khi đánh giá backend chưa thấy.
- Giữ chính sách cung cấp bản đồ/định vị và tham số MPPI so sánh được. Công bố khác biệt về tín hiệu và chi phí tính toán.
- Chỉ dùng chuỗi ứng viên có sẵn tại thời điểm suy luận. Nếu ngoại tuyến cấp trước chuỗi cố định, ghi rõ điều kiện đó. Ghi lại chuỗi áp thực tế và chuyển động vật lý để định danh supervision theo nhánh. [Schema episode](../schemas/EPISODE_SCHEMA.md)

## Phương án lịch sử

Bản lộ trình trước TASK 09 đề xuất PPO no-WM và WM-PPO với cùng họ policy, reward, ngân sách huấn luyện và quy trình chọn checkpoint. Nav2/MPPI là đối chứng hệ thống trong phương án đó. [Lộ trình hiện tại](../ROADMAP.md)
