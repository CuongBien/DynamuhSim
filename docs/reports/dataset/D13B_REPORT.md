# D13-B · Sidestep và phạm vi dataset v1

**Trạng thái** `READY_WITH_LIMITATIONS`. Quyết định cuối của TASK PIPE loại `step_slide_rotate` khỏi dataset v1. Hồ sơ D13-A giữ phạm vi 32/48 tổ hợp. D13-B dự kiến mở thêm 8 tổ hợp nếu qua cổng.

| Điều kiện | Kết quả |
| --- | --- |
| Nguồn UAL do researcher cung cấp | 0 thư mục UAL ở đường dẫn yêu cầu, 0 clip có thể retarget |
| Blender 4.2 LTS standalone | 0 binary ở đường dẫn yêu cầu, 0 SHA-256 tarball được xác nhận |
| Clip sidestep | 0 clip retarget, 0 fingerprint clip mới |
| Foot-skate P95 ≤ 0,15 m/s và overhang tối đa ≤ 0,08 m | 0 phép đo do thiếu clip |
| N01b · 0 bước con bị chặn | 0 lượt chạy sidestep. Cổng N01b cũ có giới hạn đã đo trong báo cáo D13-A |
| Các tổ hợp mới gửi INTEGRATE qualify | 0 |

Hai đường dẫn đã kiểm là `/home/haduckien/nav_ws/humans/assets/source/ual/` và `/home/haduckien/tools/blender`. Không có clip hợp lệ để áp hysteresis vận tốc/yaw hoặc chấm N01b. Các số 32/48 lấy từ ma trận D13-A đã kiểm định. Cấu hình thực thi trong snapshot smoke được đối chiếu riêng tại bàn giao INTEGRATE.

[Bằng chứng D13-A](D13_ARTICULATED_READINESS_REPORT.md) · [Bàn giao PIPE](../../handoff/PIPE_TO_WORLD.md)
