# TASK 09.11B · Thu gia tăng, resume và merge

**Trạng thái** `PASS` cho cổng Local. Mỗi family có một archive tự nhiên, mỗi attempt có ID riêng. CLI lấy catalog và snapshot bằng tham số, dùng thứ tự family bên trong plan và kiểm scope, checksum, split, platform và fingerprint runtime. Đăng ký range tổ chức theo coordinator. Reservation trùng nhau bị từ chối.

## Bằng chứng

| Kiểm tra | Kết quả |
| --- | --- |
| Dry-run p1-v5 | 12.000 family có thể lập chỉ mục, prefix train 2.000 ⊂ 5.000 ⊂ 10.000 khớp |
| Resume native | Family 985 dùng lại đúng attempt đã COMPLETED |
| Verify deep | Đọc lại payload, cảm biến, trace và nhánh của family 985 |
| Merge cục bộ hai lần | Một family duy nhất trong snapshot lần đầu và lần hai |
| Marker, corruption, profile drift | Kiểm thử qua tiến trình bị kill, phần ghi dở, checksum sai, duplicate khác nội dung và nền tảng bị khóa |
| Snapshot | Cố định digest và danh sách member. Extension ghim SHA snapshot cha và giữ nguyên toàn bộ member cũ |

Các lệnh đã dùng gồm `collect --range 985:985`, `verify --split test_id --deep`, `merge --source …`, `snapshot --previous …` và `reserve --range 985:986` trên cặp p1/v3 và p1-v5. Artifact nằm tại `runs/task_pipe/v3_verified/`, `runs/task_pipe/persistent_local_probe/` và `runs/task_pipe/v3_snapshot_*.json`. [CLI và lệnh tái lập](../../tasks/dataset/README.md#cli-thu-dữ-liệu)
