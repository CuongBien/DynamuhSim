# Người đi thẳng không hợp tác (`scripted_noncoop`)

Chọn `humans=scripted_noncoop` để dùng `ScriptedNonCooperativeHumanBackend` cho toàn bộ người trong episode. [Cấu hình](../../configs/humans/scripted_noncoop.yaml) · [Mã](../../src/narrow_nav/humans/scripted_noncoop.py)

Backend là bản sao hành vi của `scripted` (point-to-point): mỗi callback đề xuất vận tốc thẳng từ pose hiện tại tới goal với tốc độ `speed_mps`, chỉ giảm tốc khi gần goal theo envelope chung `goal_speed_limit`, và giữ zero khi đã vào dung sai. Backend không đọc pose hay vận tốc robot, nên người không giảm tốc, không né ngang và không dừng khi robot nằm trên đường. Người tiếp tục tiến về phía robot cho đến khi tới goal hoặc episode kết thúc (ví dụ do `experiments.terminate_on_contact`).

| Tham số mặc định | Giá trị |
| --- | --- |
| Tốc độ / dung sai đích | 0,8 m/s / 0,10 m |
| Đọc trạng thái robot | Không |
| Giới hạn tốc độ và gia tốc | Limiter chung theo `scenarios.human_profile` |

## Mục đích

World model dự báo quỹ đạo người có điều kiện theo hành động tương lai của robot. Nếu dữ liệu chỉ có người nhường (ORCA, SFM, AVM, CSM hoặc người phối hợp), model có thể học rằng người luôn tránh robot và rollout trong "giấc mơ" sẽ không bao giờ có người đâm thẳng vào. Backend này cung cấp mẫu ngược lại: người chủ động không tương tác. ID backend được ghi vào metadata episode (`human_backend_id = "scripted_noncoop"`), có thể dùng làm nhãn ground truth offline cho ca không hợp tác. Nhãn này chỉ dành cho nhãn ngoại tuyến, không đưa vào `Observation` của robot policy.

## Trong pipeline sinh dữ liệu

Master plan P1 xếp ca không hợp tác như một điều kiện đối chứng riêng, không phải thêm một engine native vào ma trận H1–H3:

| Thành phần | Quy ước |
| --- | --- |
| Khai báo | Khối `noncooperative` trong [p1_provisional.yaml](../../configs/dataset/p1_provisional.yaml): `backend: scripted_noncoop`, `candidate_class: NC`, `assignment_slots: 3` |
| Tỉ lệ | Researcher chốt 20% ngày 2026-12-04: 3 slot xen đều vào 12 slot (profile, backend) native, 3/15 = 20% số family. Vị trí 4, 9, 14 trong vòng phân bổ nên tập validation/test cố định ở đầu snapshot cũng có ca NC |
| Roster | Danh sách `backends` giữ nguyên 4 engine nghiên cứu. Catalog nạp thêm cấu hình `scripted_noncoop` cho mỗi case, tốc độ ưu tiên đặt qua `speed_mps` |
| Nhãn | `reaction_class_gt = NC` qua `resolve_noncooperative_provenance`, cùng kênh `ground_truth_only` và `inference_feature = false` như H1–H3. NC tách khỏi H1–H3 vì H3 chỉ tắt phần chủ động riêng với robot, còn engine native vẫn tự né |
| Nhãn trong episode | `action_branching` ghi `exogenous_human_schedule.actors.<id>.reaction_class_gt = "NC"` cho mỗi người (không có pause, turn hay delay), lấy từ `ScriptedNonCooperativeHumanBackend.actor_summary()`. `cooperation_active` vẫn là `false` vì không có bộ điều khiển cooperation. Fingerprint anchor không đổi |
| Lọc plan | `filter_plan_combinations` cho `scripted_noncoop` + `NC` + `steady` đi qua với `QUALIFIED_NONCOOPERATIVE_CONTROL`. Mọi tổ hợp khác của backend này bị loại với `noncooperative_control_has_only_nc_steady` |
| Desired velocity | Không có: backend không tách desired khỏi requested, nên provenance ghi `available = false` |

Đổi tỉ lệ bằng `assignment_slots` (ví dụ 2 slot cho khoảng 14%, 6 slot cho khoảng 33%). Đổi giá trị này làm đổi `catalog_sha256` và `plan_id`, nên cần qualify lại catalog và sinh lại snapshot.

## Chạy

```bash
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -B \
  -m narrow_nav.simulation.smoke --ticks 12 --vx 0.35 humans=scripted_noncoop
```

Kiểm thử: `pytest tests/unit/test_scripted_noncoop_human.py`.
