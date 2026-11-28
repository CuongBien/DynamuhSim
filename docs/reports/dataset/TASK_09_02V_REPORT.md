# TASK 09.02V · Công cụ Quan sát & Kiểm định Trực quan Hình học Người (Visual–Collision Diagnostic Viewer)

## Kết luận

**`PASS` cho cổng Local của TASK 09.02V (`7/7` test T01–T07 PASS, `407 passed / 4 skipped / 0 failed` trên toàn repository native, `verify_release.py` 08F `PASS`).** Đã hoàn thiện công cụ chẩn đoán trực quan không can thiệp vật lý [scripts/diagnostics/view_human_geometry.py](../../../scripts/diagnostics/view_human_geometry.py) (và module dùng chung [human_geometry_diagnostics.py](../../../src/narrow_nav/simulation/mujoco/human_geometry_diagnostics.py)) cùng đầy đủ bộ kiểm định Work Package A–E, bằng chứng CSV/JSON và 32 ảnh chụp offscreen EGL tại [runs/task_09_02v_local/](../../../runs/task_09_02v_local/).

---

## 1. Trả lời trực tiếp 8 câu hỏi kiểm định của TASK 09.02V

1. **Nguyên nhân chính xác của `0,541450 m` (nam) và `0,533886 m` (nữ) trong TASK 09.02 T10 là gì?**
   - **Không có lỗi scale mesh, chuyển đổi đơn vị, root motion hay phép biến đổi hệ tọa độ.** Chiều cao bind-pose khớp tuyệt đối manifest (`casual_male = 1,7500 m`, `casual_female = 1,6500 m`), độ lệch root XY trong mọi clip bằng **`0,000000 m`**, và số đỉnh skin compile trong MuJoCo khớp 100% `character.npz` (`4.208 == 4.208` đỉnh, `6` skin group 0).
   - Giá trị `0,541450 m` (nam) và `0,533886 m` (nữ) là **bán kính XY tức thời tại đúng Keyframe #5** (`t = 0,2083 s`, `phase = 0,200`, 24 fps) của clip `walk`, gây ra bởi **mũi bàn chân trước `Foot.L` duỗi dài dọc theo trục tiến `+X`**:
     - `casual_male` f#5: đỉnh cực đại tại `xyz = (+0,5307; +0,1075; +0,1367) m`, `bone = Foot.L` (`part = Eyes` do giày dùng chung vật liệu tối với mắt trong asset gốc), `r_xy = 0,541450 m`, vượt ngoài hình trụ `r = 0,25 m` là **`+0,291450 m`**.
     - `casual_female` f#5: đỉnh cực đại tại `xyz = (+0,5233; +0,1059; +0,1347) m`, `bone = Foot.L` (`part = Shoes`), `r_xy = 0,533886 m`, vượt ngoài **`+0,283886 m`**.
2. **Đó là bề rộng vai ngang hay sải bước dọc?**
   - Chủ yếu là **sải bước chân dọc trục tiến `+X`** (`x_span = 1,0238 m` trên toàn chu kỳ `walk` nam), **không phải bề rộng vai ngang**.
   - Bề rộng ngang trục `Y` (vai + cánh tay): `idle` chỉ **`0,5092 m`** (nam) / **`0,4905 m`** (nữ) — gần khớp đường kính hình trụ `0,500 m`; khi đi bộ `walk`, biên ngang cực đại đạt **`0,6129 m`** (nam, f#13 do tay vung `LowerArm.L`) / **`0,5361 m`** (nữ, f#0).
3. **Ở tư thế đứng yên (`idle`) và chạy (`run`) mức vượt biên ra sao?**
   - `idle`: `casual_male` max `r_xy = 0,2781 m` (vượt **`+0,0281 m`** tại `Foot.L` f#0), `casual_female` max `r_xy = 0,2725 m` (vượt **`+0,0225 m`**).
   - `run` (không được `HumanVisuals` kích hoạt trong production nhưng có mặt trong asset): `casual_male` đạt **`0,7913 m`** (vượt `+0,5413 m` tại `Foot.R` f#10), `casual_female` đạt **`0,7819 m`** (vượt `+0,5319 m`).
4. **Vì sao Depth Camera, LiDAR 2D và GT BEV cho kết quả lệch nhau trên mô hình hình trụ cố định?**
   - Đo cùng timestamp tại `V01` (`yaw = 180°`, người đối mặt robot ở khoảng cách tâm `3,20 m`, `walk` f#5 — [t05_depth_lidar_bev_consistency.json](../../../runs/task_09_02v_local/evidence/t05_depth_lidar_bev_consistency.json)):
     - **Depth Camera D435i (`geomgroup[3]=0`, `skingroup[0]=1`)**: render skin Quaternius 3D nên thấy bàn chân trước `Foot.L` ở **`2,7080 m`**, gần hơn bề mặt hình trụ (`2,9770 m`) tới **`0,2690 m`**.
     - **LiDAR 2D (`mj_multiRay`, `geomgroup=[1,1,0,1,0,0]`)**: chỉ bắn vào hình trụ `Group 3` và bỏ qua skin, đo tia 0 bằng **`2,8850 m`** (khớp chính xác bề mặt hình trụ `3,135 - 0,25 = 2,885 m`).
     - **GT BEV `80×80` (`0,075 m/ô`)**: raster đĩa tròn `r = 0,25 m` (`32` ô).
5. **Xoay góc thân người (`0°, 30°, 45°, 60°, 90°`) có làm thay đổi collider hiện tại không?**
   - **Không.** Trên `V02` ([scenario_summaries.json](../../../runs/task_09_02v_local/scenario_summaries.json)), visual Quaternius xoay theo đúng góc `yaw`, nhưng hình trụ vật lý `r = 0,25 m` có bề rộng bất biến `0,5000 m` ở cả 5 góc (`0°, 30°, 45°, 60°, 90°`).
6. **Hiện tượng xuyên hình ảnh với tường và với robot trên các hành lang hẹp `2,10 m`, `1,20 m`, `0,90 m` xảy ra thực tế như thế nào?**
   - Kết quả chạy với lệnh robot hằng số (`scripted_constant_twist_not_mppi`, không phải MPPI) và 4 backend native ([scenario_summaries.json](../../../runs/task_09_02v_local/scenario_summaries.json)):
     - **`V03` (`2,10 m`, ORCA):** `min_phys = +0,290 m`, `min_vis = +0,315 m`, `0` contact, `0` `visual_wall_overlap`.
     - **`V04` (`1,20 m`, ORCA):** `min_phys = +0,110 m`, `min_vis = +0,136 m`, `0` contact, `0` `visual_wall_overlap`.
     - **`V05` (`0,90 m`, ORCA):** `min_phys = -0,0254 m`, `7` tick va chạm vật lý, và **`41` tick `visual_wall_overlap` trong khi `physical_wall_overlap = 0`** (tay/chân Quaternius xuyên tường trong khi hình trụ vẫn "sạch").
     - **`V06` (`nd_doorway_wait_w090`, ORCA):** `min_phys = +0,320 m`, `0` contact, `0` wall overlap.
     - **`V07` (`1,20 m`, 4 backend):** `sfm_jupedsim` có **`6` tick `visual_wall_overlap`** (`physical_wall_overlap = 0`); `csm_jupedsim` có **`18` tick `visual_wall_overlap`** (`physical_wall_overlap = 0`); `avm_jupedsim` có `min_phys = -0,0067 m` nhưng `0` contact do khác biệt giữa đĩa bảo vệ `r = 0,18 m` và hộp khung robot `0,12 × 0,10 m`.
7. **Công cụ quan sát có làm thay đổi kết quả vật lý, cảm biến hay GT không?**
   - **Tuyệt đối không.** Kiểm thử `T07` (`test_t07_viewer_non_interference`) chứng minh chuỗi pose robot/người, contact, Depth, LiDAR và GT BEV **khớp từng bit (`bit_exact = True`)** giữa `MuJoCoEngine` thuần và phiên có bật overlay + render View 5.
8. **Kết luận kỹ thuật cho `D13` và hướng xử lý tiếp theo?**
   - Mô hình hiện tại **không có bug transform/scale**, nhưng giới hạn vật lý của hình trụ cố định `r = 0,25 m` là hoàn toàn có thật: (a) gây lệch ~`0,27 m` giữa Depth và LiDAR/BEV khi đi bộ, (b) che khuất `6–41` tick xuyên tường của chi người trong hành lang `0,90–1,20 m`, và (c) bất biến hoàn toàn với xoay vai (`∂width/∂θ ≡ 0`). Giải pháp hình học phụ thuộc tư thế đã được triển khai và kiểm chứng đối chứng A vs B trong [TASK_09_02R_REPORT.md](TASK_09_02R_REPORT.md).

---

## 2. Kết quả kiểm thử T01–T08

| Test | Mô tả | Kết quả | Bằng chứng |
| --- | --- | --- | --- |
| T01 | Kích thước & bitmask collider từ MuJoCo biên dịch (`r=0,25 m, h=1,70 m, group=3, contype=8, conaffinity=2`) | **PASS** | [t01_collider_dimensions.json](../../../runs/task_09_02v_local/evidence/t01_collider_dimensions.json) |
| T02 | Nhất quán transform mesh/skeleton/root XY & chiều cao bind-pose (`1,75 m` / `1,65 m`, `4.208` đỉnh) | **PASS** | [t02_transform_consistency.json](../../../runs/task_09_02v_local/evidence/t02_transform_consistency.json) |
| T03 | Bao animation `idle`/`walk`/`run` và phân tách sải bước dọc vs bề rộng vai ngang | **PASS** | [t03_animation_envelope.json](../../../runs/task_09_02v_local/evidence/t03_animation_envelope.json) |
| T04 | Render tách biệt `visual_only`, `collision_only`, `overlay`, `top_down` & xoay `0° → 90°` | **PASS** | [t04_overlay_rendering.json](../../../runs/task_09_02v_local/evidence/t04_overlay_rendering.json) |
| T05 | Đối chiếu cùng timestamp Depth (`2,7080 m`) vs LiDAR (`2,8850 m`) vs GT BEV (`32` ô) | **PASS** | [t05_depth_lidar_bev_consistency.json](../../../runs/task_09_02v_local/evidence/t05_depth_lidar_bev_consistency.json) |
| T06 | Hành lang `2,10 / 1,20 / 0,90 m`, cửa hẹp `0,90 m` và cả 4 backend native (`orca`, `sfm`, `avm`, `csm`) | **PASS** | [t06_narrow_corridor_interaction.json](../../../runs/task_09_02v_local/evidence/t06_narrow_corridor_interaction.json) |
| T07 | Chứng minh viewer/overlay/View 5 không can thiệp vật lý, cảm biến, GT (`bit_exact = True`) | **PASS** | [t07_non_interference.json](../../../runs/task_09_02v_local/evidence/t07_non_interference.json) |
| T08 | Hồi quy toàn bộ repository native + 08F release | **PASS** | `407 passed, 4 skipped, 0 failed` (`508.77 s`); `verify_release.py` 08F `PASS` |

---

## 3. Lệnh mở Viewer và tái tạo dữ liệu

```bash
# Mở Viewer tương tác trên Ubuntu Desktop (V01..V07)
env -u PYTHONPATH /tmp/narrow_nav_0900/native/bin/python \
  scripts/diagnostics/view_human_geometry.py --case V05 --backend orca --view overlay

# Chạy offscreen exporter xuất toàn bộ 32 ảnh PNG + CSV + JSON vào runs/task_09_02v_local
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
  /tmp/narrow_nav_0900/native/bin/python \
  scripts/diagnostics/view_human_geometry.py --offscreen --export-all --output-dir runs/task_09_02v_local

# Chạy bộ kiểm thử T01..T07
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
  NARROW_NAV_09_02V_EVIDENCE=runs/task_09_02v_local/evidence \
  /tmp/narrow_nav_0900/native/bin/python -m pytest -v tests/simulation/test_human_visual_collision_09_02v.py
```
