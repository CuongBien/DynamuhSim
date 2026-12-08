# D13-B · Sidestep và phạm vi dataset v1

**Trạng thái** `FINAL — DEFERRED_TO_V1_1` (INTEGRATE, `2026-12-08`). Dataset v1 dùng phạm vi D13-A **32/48** tổ hợp và loại `step_slide_rotate` bằng loại trừ có phiên bản `requires_sidestep_clip_v1_1`. Catalog p1/v5 ghi quyết định này trong khối `dataset_v1_release.d13b`. Quyết định khóa cùng dataset v1 và không đổi giữa các mốc 2k → 5k → 10k.

| Điều kiện | Kết quả kiểm lại lúc INTEGRATE (`2026-12-08T23:57+07:00`) |
| --- | --- |
| Gói UAL ở `humans/assets/source/ual/` | Không có thư mục. Nguồn hiện có chỉ là 2 FBX Quaternius `Smooth_*_Casual.fbx`, không có clip đi ngang |
| Blender 4.2 LTS ở `~/tools/blender` | Không tải, vì spec D13-B chỉ cho bắt đầu khi có UAL. Không ghi SHA-256 tarball |
| Clip sidestep, hysteresis `60°/40°` và `0,10/0,05 m/s` | 0 clip retarget, 0 fingerprint clip mới |
| Foot-skate p95 ≤ `0,15 m/s`, overhang max ≤ `0,08 m`, N01b XPASS | Không đo được. Test N01b vẫn là `xfail` có lý do (lớp (a) bị loại) |
| Tổ hợp mới cần qualify | 0. Ma trận giữ **32/48** |

**Lý do.** Sổ quyết định D13-PROD quy định D13-B chỉ bắt đầu khi researcher đặt gói UAL và không tìm nguồn khác. Khi chưa có gói, quyết định cuối là giữ D13-A. Hồ sơ articulated dùng cho toàn bộ dataset v1 là [d13_articulated_v4.yaml](../../../configs/dataset/d13_articulated_v4.yaml): collider `articulated`, `human_body_twist_mode: none`, luật làn `r + biên + 0,001`, guard theo từng người `25/250` và SHA clip ghim. Physics của hồ sơ này trùng v3, v4 chỉ thêm bán bề rộng theo nhân vật. Mọi dữ liệu `step_slide_rotate` để dành cho release v1.1.

[Bằng chứng D13-A](D13_ARTICULATED_READINESS_REPORT.md) · [Báo cáo INTEGRATE](INTEGRATE_REPORT.md) · [Sổ quyết định](../../research/RESEARCHER_DECISION_REGISTER.md#3f-integrate--đóng-băng-dataset-v1--2026-12-08)
