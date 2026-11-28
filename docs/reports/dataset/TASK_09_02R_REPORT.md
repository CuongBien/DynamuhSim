# TASK 09.02R · Hình học Va chạm Người Phụ thuộc Tư thế (Pose-dependent Human Collision Geometry)

## Kết luận

**`PASS` cho cổng Local của TASK 09.02R (`6/6` kiểm thử so sánh Baseline A vs Proposed B, `7/7` kiểm thử viewer chẩn đoán `09.02V`, `407 passed / 4 skipped / 0 failed` trên toàn repository native, `ruff check .` và `git diff --check` 0 lỗi, `verify_release.py` 08F `PASS`). Trạng thái quyết định `D13` (`Step–Slide–Rotate`) và việc chốt chế độ mặc định cho production dataset giữ nguyên `PENDING_RESEARCHER_DECISION` — báo cáo cung cấp đầy đủ dữ liệu, công thức, bằng chứng đo và ảnh chụp để researcher quyết định.**

Tóm tắt kết quả cốt lõi:
1. **Mô hình Articulated Multi-Collider 13 đoạn giải phẫu rút trực tiếp từ dữ liệu mesh Quaternius:** Xây dựng bộ fit dữ liệu thuần túy tại [human_colliders.py](../../../src/narrow_nav/visualization/human_colliders.py) phủ **100% số đỉnh mesh** (`4.208/4.208` ở `casual_male`, `3.878/3.878` ở `casual_female`) thành 13 collider cục bộ (`box` cho `torso`, `pelvis`, `foot_l`, `foot_r`; `capsule` căn theo trục chính SVD quanh tâm hình học `p02..p98` cho `head`, `upper_arm_l/r`, `forearm_l/r`, `thigh_l/r`, `shin_l/r`) gắn trực tiếp vào các thân xương mocap `hv/<actor_id>/bone_*` và cập nhật tại **mọi substep vật lý (`2 ms`)**. Hình trụ cố định `r = 0,25 m` được giữ nguyên ở chế độ mặc định `fixed_cylinder` (Baseline A) để tương thích ngược 100%, và bị hạ xuống `group="4" contype="0" conaffinity="0"` (không tham gia va chạm, LiDAR hay Depth) khi bật `simulation.human_collider_mode=articulated` (Proposed B).
2. **Giảm 85–90% sai số vượt biên hình học (`overhang`) và >81% RMSE bề mặt:** Ở clip `walk`, phần thân/chân nhô ngoài collider tối đa giảm từ **`0,2915 m`** (Baseline A) xuống **`0,0346 m`** (Proposed B, **giảm 88,1%**) trên `casual_male` và từ **`0,2839 m`** xuống **`0,0335 m`** (**giảm 88,2%**) trên `casual_female`; ở `run`, giảm từ **`0,5413 m`** xuống **`0,0766 m`** (**giảm 85,8%**); RMSE sai số bề mặt 3D giảm từ **`0,1177 m`** xuống **`0,0215 m`** (**giảm 81,7%**).
3. **Xoay vai thay đổi thực sự bề rộng hành lang và tính khả thi di chuyển trong mô phỏng:** Khi xoay vai `0° → 90°`, Baseline A bất biến `0,5000 m`, còn Proposed B thu hẹp từ **`0,5703 m → 0,3298 m`** (`casual_male`, giảm `24,0 cm`) và **`0,5417 m → 0,3029 m`** (`casual_female`, giảm `23,9 cm`). Với bộ bảo vệ động học phụ thuộc tư thế **`PoseDependentMotionGuard`** (`mj_geomDistance` từng substep) trong hành lang hẹp `0,90 m`, người đứng không xoay vai (`0°`) chỉ để lại **`0,3225 m`** (< đường kính robot `0,36 m` — **không lách qua được**), còn khi xoay vai `90°` áp sát tường, người dịch sát hơn tới `y = +0,2670 m` và mở khe trống lên **`0,5734 m`** (`+25,1 cm` so với `0°` và `+17,4 cm` so với Baseline A `0,3998 m`).
4. **Kiểm chứng trung thực giới hạn `mocap` của MuJoCo và va chạm từng bộ phận:** Xác nhận bằng runtime thật rằng cặp `human–wall` (`mocap–static`) tạo **`0` solver contact** trong `data.contact`, nhưng `adapter.measure_pose_dependent_clearance()` qua `mujoco.mj_geomDistance` đo chính xác độ xuyên **`-0,0832 m`** giữa `hv/human_01/col_forearm_l` và `wall_2`. Với cặp `robot–human` (`dynamic–mocap`), solver `data.contact` sinh va chạm vật lý thật theo từng bộ phận: robot đâm vào người đang sải chân phát hiện va chạm trực tiếp với **`hv/human_01/col_foot_r`** tại `x = -0,5831 m` (tick `13`), sớm hơn **`21,4 cm`** và **`9 tick (0,45 s)`** so với Baseline A (`x = -0,3691 m`, tick `22` — nơi robot chạy xuyên qua bàn chân người trước khi chạm hình trụ).
5. **Đồng bộ cùng timestamp trên Depth, LiDAR, va chạm và GT BEV (bảo toàn schema P1–P5):** Depth khớp từng bit giữa Baseline A và Proposed B (`2,7080 m` trên `Foot.L`, không rò bất kỳ collider nào vào Depth/RGB); LiDAR `Group 3` bắn trực tiếp vào ống chân (`hv/human_01/col_shin_l/r`, rút từ `2,8850 m` xuống `2,7850 m` tại `yaw=180°` và lùi về `3,0273 m` tại `yaw=90°`); GT BEV giữ nguyên `(80, 80)` `uint8` nhưng phản ánh hình chiếu tư thế xoay/sải chân thật (`44` ô có hướng thay vì đĩa tròn `32` ô).
6. **Phát hiện lệch pha thực tế với backend vòng tròn và chi phí tính toán:** Trên `fa_head_on_w120` và `fa_head_on_w090`, ORCA (bộ giải đĩa tròn `r = 0,25 m`) lập kế hoạch sát tường khiến cánh tay vung khi đi bộ chạm tường và bị `PoseDependentMotionGuard` chặn (`195` substep ở `1,20 m`, `707` substep ở `0,90 m`), trong khi `sfm_jupedsim`, `avm_jupedsim`, `csm_jupedsim` (1,20 m), `corridor_210` và `doorway_090` chạy `0` substep bị chặn. Chi phí tính toán không cảm biến tăng từ `~10,2 ms/tick` lên **`~33,1–35,7 ms/tick`** (`~3,3×`, vẫn thấp hơn bước điều khiển `50 ms/tick` của thời gian thực), và tăng lên `67,5 ms/tick` (`5,9×`) khi bị chặn liên tục ở hành lang `0,90 m`.

---

## 1. Phạm vi, môi trường và danh sách tệp mã nguồn đã thay đổi

- **Môi trường xác minh Local native:** `/tmp/narrow_nav_0900/native/bin/python` (CPython 3.12.3, Linux `x86_64`, MuJoCo `4.0.0`, JuPedSim `1.4.2+task04u`, Python-RVO2 `0.0.0`, Shapely `2.1.2`, pytest `9.2.0`, `MUJOCO_GL=egl`).
- **Tương thích ngược & bảo toàn đặc tả:** Không thay đổi schema P1–P5, không sửa `docs/research/PBL6_DATASET_SPECIFICATION.docx`, không sửa asset Quaternius gốc, không sửa `runs/task_08f/`, không tự phê duyệt `D13`. Chế độ mặc định vẫn là `simulation.human_collider_mode=fixed_cylinder`.

| Tệp mã nguồn | Vai trò & thay đổi chính |
| --- | --- |
| [src/narrow_nav/visualization/human_colliders.py](../../../src/narrow_nav/visualization/human_colliders.py) | **(Mới)** Thuật toán fit data-driven `fit_articulated_colliders()` cho 13 đoạn giải phẫu từ đỉnh mesh & trọng số skinning của Quaternius (`casual_male`, `casual_female`), bảo toàn 100% phủ đỉnh. |
| [src/narrow_nav/visualization/human_skin.py](../../../src/narrow_nav/visualization/human_skin.py) | Mở rộng `append_visuals(..., articulated_colliders=False)` để gắn 13 `<geom name="hv/{aid}/col_{seg}" group="3" contype="8" conaffinity="2">` vào các mocap bone `hv/{aid}/bone_{i}` khi bật `articulated`. |
| [src/narrow_nav/simulation/configuration.py](../../../src/narrow_nav/simulation/configuration.py) | Xác thực tùy chọn `simulation.human_collider_mode` ∈ `{fixed_cylinder, articulated}` (mặc định `fixed_cylinder`); cưỡng chế `human_visuals=quaternius` khi chọn `articulated`. |
| [src/narrow_nav/simulation/world_builder.py](../../../src/narrow_nav/simulation/world_builder.py) | Thêm `BuiltWorld.human_collider_mode`; khi `articulated`, hạ hình trụ `{aid}/collision` cũ xuống `group="4" contype="0" conaffinity="0"` (chỉ giữ tham chiếu/hiển thị so sánh A vs B) và bật `articulated_colliders=True`. |
| [src/narrow_nav/simulation/mujoco/human_visuals.py](../../../src/narrow_nav/simulation/mujoco/human_visuals.py) | Thêm `update_actor`, `snapshot_actor_state` / `restore_actor_state` (nhẹ O(1), không `deepcopy(Character)`), hỗ trợ `yaw_offsets_rad` và `clip_overrides`. |
| [src/narrow_nav/simulation/mujoco/depth_camera.py](../../../src/narrow_nav/simulation/mujoco/depth_camera.py) | Cưỡng chế tường minh `option.geomgroup[4] = 0` bên cạnh `geomgroup[3] = 0` để đảm bảo hình trụ tham chiếu (Group 4) và articulated collider (Group 3) tuyệt đối không lọt vào Depth. |
| [src/narrow_nav/simulation/mujoco/adapter.py](../../../src/narrow_nav/simulation/mujoco/adapter.py) | Ánh xạ xương `hv/{aid}/bone_*` về `aid` trong `geom_entities`; ghi `last_contact_details` theo tên geom/bộ phận; triển khai `measure_pose_dependent_clearance()` (`mj_geomDistance` có cắt tỉa bounding-sphere chính xác), `export_human_collider_primitives()`, `measure_human_lateral_widths()`, `set_human_pose_controls()`, và **`PoseDependentMotionGuard`** (`_step_articulated_humans`) cập nhật xương & kiểm va chạm mỗi `2 ms` substep. |
| [src/narrow_nav/simulation/lifecycle.py](../../../src/narrow_nav/simulation/lifecycle.py) | Tại `step()` và `get_clearance()`, khi `human_collider_mode == "articulated"` gọi `adapter.measure_clearance()` (dựa trên `mj_geomDistance` 3D); giữ nguyên nhánh `fixed_cylinder` từng bit. |
| [src/narrow_nav/dataset/ground_truth.py](../../../src/narrow_nav/dataset/ground_truth.py) | Mở rộng `rasterize_gt_bev()` và `extract_gt_tick()` nhận tùy chọn `human_collider_primitives` để raster hình chiếu XY chính xác của hộp xoay 3D (bao lồi 8 đỉnh) và capsule 3D lên lưới `(80, 80)` `uint8` mà không thêm trường P1–P5. |
| [src/narrow_nav/simulation/mujoco/human_geometry_diagnostics.py](../../../src/narrow_nav/simulation/mujoco/human_geometry_diagnostics.py), [scripts/diagnostics/view_human_geometry.py](../../../scripts/diagnostics/view_human_geometry.py) | Nâng cấp Viewer tương tác & bộ xuất offscreen: thêm `--collider-mode`, phím `T` đổi trực tiếp A↔B, phím `1..6` (`visual_only`, `collision_only`, `overlay`, `baseline_cylinder`, `articulated_only`, `compare_a_vs_b`), xoay vai `0/30/45/60/90°`, chế độ `sidestep`, cố định camera trong hành lang hẹp & `top_down` theo hệ tọa độ thế giới, xuất `--export-09-02r`. |
| [tests/simulation/test_articulated_human_09_02r.py](../../../tests/simulation/test_articulated_human_09_02r.py) | **(Mới)** Bộ 6 kiểm thử so sánh Baseline A vs Proposed B (`T01–T06`) và xuất bằng chứng JSON vào `runs/task_09_02r_local/evidence/`. |

---

## 2. Kiểm toán sử dụng bán kính cố định `0,25 m` và kiến trúc thay thế

### 2.1. Rà soát 8 điểm phụ thuộc collider trụ `0,25 m` trong mã nguồn

| Vị trí | Trạng thái trước 09.02R | Xử lý trong TASK 09.02R |
| --- | --- | --- |
| `sim/mujoco/models/humans/pedestrian.xml` | Hình trụ cố định `r=0,25 m, h=1,70 m`, `group=3, contype=8, conaffinity=2`. | Giữ nguyên làm Baseline A; khi `articulated`, `world_builder.py` hạ về `group=4, contype=0, conaffinity=0`. |
| `src/narrow_nav/simulation/world_builder.py` | Chỉ gắn 1 hình trụ theo `spawn.radius_m`. | Thêm nhánh `human_collider_mode=articulated` gắn 13 articulated collider vào xương Quaternius. |
| `src/narrow_nav/simulation/mujoco/adapter.py` | `geom_entities` bỏ qua thân `hv/`; guard dùng `human_paths_clear(..., r=0,25)`. | Ánh xạ `hv/` vào `geom_entities`; thay guard bằng `PoseDependentMotionGuard` (`mj_geomDistance`) cập nhật mỗi `2 ms`. |
| `src/narrow_nav/simulation/collision_monitor.py` | `measure_clearance` tính khoảng cách tâm trừ bán kính tròn. | Giữ nguyên cho Baseline A; nhánh `articulated` gọi `adapter.measure_clearance()` qua `mj_geomDistance`. |
| `src/narrow_nav/simulation/lifecycle.py` | Luôn gọi `collision_monitor.measure_clearance`. | Phân nhánh theo `loaded.world.human_collider_mode` tại `step()` và `get_clearance()`. |
| `src/narrow_nav/dataset/ground_truth.py` | `rasterize_gt_bev` luôn vẽ đĩa tròn `r=0,25 m`. | Hỗ trợ tùy chọn `human_collider_primitives` để raster đúng hình chiếu XY của 13 hình khối xoay/sải chân. |
| `src/narrow_nav/humans/backends/orca.py` | RVO2 C++ bắt buộc đại lý hình tròn `r=0,25 m`. | **Giữ nguyên** để đối chứng khách quan; ghi nhận rõ giới hạn vòng tròn và lệch pha với `PoseDependentMotionGuard` (mục 4.5). |
| `src/narrow_nav/humans/jupedsim_bridge/coupled_backend.py` & `cooperation.py` | JuPedSim C++ (SFM/AVM/CSM V2) và `centre_space.buffer(-r)` dùng đĩa tròn `0,25 m`. | **Giữ nguyên** làm backend đối chứng gốc; tác động tương tác được đo trực tiếp ở `T06`. |

### 2.2. Thiết kế Articulated Multi-Collider 13 đoạn giải phẫu và căn cứ kích thước

Mọi kích thước collider được suy trực tiếp từ tọa độ đỉnh bind-pose trong hệ cục bộ xương neo (`pts_local = rotate(q_bind^{-1}, v_world - p_bind)`) của tài sản Quaternius (không gán bán kính tùy ý bằng tay):
- **Khối thân & bàn chân (`box`):**
  - `torso` (gồm `Torso`, `Shoulder.L/R`) và `pelvis` (gồm `Body`, `Hips`, `Abdomen`): dùng hộp biên `p02..p98` để loại bỏ đỉnh biên bị kéo bởi trọng số skinning của vai/đùi lân cận, giữ nguyên tính dị hướng rõ rệt (vai rộng hơn ngực–lưng `1,75×` ở nam và `1,37×` ở nữ).
  - `foot_l`, `foot_r`: dùng hộp bao chính xác `100%` đỉnh giày (`~0,080 × 0,222 × 0,056 m`) để nắm đúng mũi giày nhô ra phía trước khi sải bước.
- **Đầu & các chi (`capsule`):**
  - Căn trục capsule theo **vector riêng chính thứ nhất (SVD / PCA)** quanh **tâm hình học `0,5*(p02 + p98)`** (tránh lệch tâm do mật độ đỉnh mặt và bàn tay không đều — lỗi từng làm bán kính đầu phình giả lên `0,172 m` ở lần thử đầu), bán kính bằng bách phân vị `p85` khoảng cách vuông góc tới trục chính, và chiều dài khớp chính xác biên dọc trục `[t_min + r, t_max - r]`.
- **Chống tự va chạm & tương tác:** `group="3"`, `contype="8"`, `conaffinity="2"`. Robot có `contype="2", conaffinity="13"` (`1|4|8`) → **sinh solver contact thật với robot**; người–người và nội bộ 13 đoạn của cùng một người có `(8 & 2) == 0` → **tắt tự va chạm**.

| Đoạn giải phẫu | Xương neo | Kiểu | `casual_male` (`size_m`, số đỉnh) | `casual_female` (`size_m`, số đỉnh) | Quy tắc fit |
| --- | --- | --- | --- | --- | --- |
| `head` | `Head` | `capsule` | `r=0,0974, hl=0,0349` (1.856) | `r=0,1139, hl=0,0177` (1.460) | PCA `p85` + tâm `p02..p98` |
| `torso` | `Torso` | `box` | `0,1780 × 0,1607 × 0,1016` (310) | `0,1521 × 0,1620 × 0,1112` (493) | AABB cục bộ `p02..p98` |
| `pelvis` | `Hips` | `box` | `0,1484 × 0,1750 × 0,1246` (278) | `0,1412 × 0,1384 × 0,1200` (197) | AABB cục bộ `p02..p98` |
| `upper_arm_l` / `r` | `UpperArm.L/R` | `capsule` | `r=0,0708/0,0719, hl=0,081/0,067` (178/175) | `r=0,0606/0,0604, hl=0,092/0,070` (174/156) | PCA `p85` + tâm `p02..p98` |
| `forearm_l` / `r` | `LowerArm.L/R` | `capsule` | `r=0,0652/0,0652, hl=0,198/0,198` (315/317) | `r=0,0654/0,0642, hl=0,159/0,177` (281/299) | PCA `p85` + tâm `p02..p98` |
| `thigh_l` / `r` | `UpperLeg.L/R` | `capsule` | `r=0,0773/0,0773, hl=0,138/0,144` (115/117) | `r=0,0811/0,0811, hl=0,111/0,111` (105/105) | PCA `p85` + tâm `p02..p98` |
| `shin_l` / `r` | `LowerLeg.L/R` | `capsule` | `r=0,0486/0,0494, hl=0,178/0,178` (172/165) | `r=0,0513/0,0522, hl=0,187/0,187` (173/176) | PCA `p85` + tâm `p02..p98` |
| `foot_l` / `r` | `Foot.L/R` | `box` | `0,0401 × 0,1108 × 0,0281` (102/108) | `0,0393 × 0,1086 × 0,0321` (131/128) | AABB cục bộ `100%` |
| **Tổng cộng** | **13 đoạn** | **4 box + 9 capsule** | **4.208 / 4.208 đỉnh (100%)** | **3.878 / 3.878 đỉnh (100%)** | Khớp trực tiếp asset gốc |

---

## 3. Công thức và API vật lý: Trước (Baseline A) và Sau (Proposed B)

| Đại lượng / Cơ chế | Baseline A (`fixed_cylinder`) | Proposed B (`articulated`) |
| --- | --- | --- |
| **Khoảng cách `robot–human`** | 2D hình tròn: $\|(x_r,y_r)-(x_h,y_h)\|_2 - r_r - 0,25$ (`collision_monitor.py`) | 3D chính xác: $\min_{g_r \in \mathcal{G}_r,\, g_h \in \mathcal{G}_h} \texttt{mj\_geomDistance}(g_r, g_h)$ kèm tên cặp bộ phận gần nhất và độ xuyên $\max(0, -d)$ |
| **Khoảng cách `human–wall` & `human–human`** | 2D: $\text{sd}_{\text{wall}}(x_h, y_h) - 0,25$ và $\|(x_a,y_a)-(x_b,y_b)\|_2 - 0,50$ | 3D chính xác qua `mujoco.mj_geomDistance` trên toàn bộ `13` geom hoạt động với cắt tỉa cầu bao `model.geom_rbound` theo bất đẳng thức tam giác (chính xác 100%, không xấp xỉ) |
| **Va chạm solver (`data.contact`)** | Robot vs `human_*/collision` (1 hình trụ); `human_wall`/`human_human` = 0 (mocap) | Robot vs từng đoạn `hv/{aid}/col_{seg}` (ghi đủ `geom1`, `geom2`, `dist_m` trong `adapter.last_contact_details`); `human_wall`/`human_human` vẫn = 0 trong solver (giới hạn engine mocap–static) nên bắt buộc đo bằng `mj_geomDistance` |
| **Kiểm tra khả thi chuyển động mỗi substep `2 ms`** | `WorldCollision.human_paths_clear(..., r=0,25)` | **`PoseDependentMotionGuard`**: cập nhật xương mocap từng actor tới tư thế ứng viên `(x', y', yaw', phase')` → `mj_kinematics` → kiểm `mj_geomDistance >= -GEOMETRY_TOLERANCE_M` với mọi tường và người khác; nếu chạm thì giữ nguyên vị trí/tư thế hợp lệ cuối và đếm `blocked` |
| **Bề rộng chiếm dụng ngang theo trục $\hat{n}$** | Hằng số `0,5000 m` ($\partial w / \partial \theta \equiv 0$) | Hàm hỗ trợ chính xác theo hình khối MuJoCo: $\max_g (\hat{n}\cdot p_g + h_g(\hat{n})) - \min_g (\hat{n}\cdot p_g - h_g(\hat{n}))$ với $h_{\text{box}} = \sum |u_i| s_i$, $h_{\text{cap}} = r + |w| l_h$ |
| **LiDAR 2D 360° (`z = 0,20 m`)** | `mj_multiRay` (`geomgroup=[1,1,0,1,0,0]`) bắn trúng hình trụ `Group 3` | `mj_multiRay` tự động bắn trúng các collider chân/ống chân `Group 3` và bỏ qua hình trụ cũ `Group 4` |
| **Depth Camera D435i** | Render skin Quaternius (`geomgroup[3]=0, geomgroup[4]=0`) | Giữ nguyên 100% — khớp từng bit với Baseline A, không rò collider |
| **GT BEV `(80, 80)` `uint8`** | Đĩa tròn cố định `(wx - hx)² + (wy - hy)² <= 0,25²` | Hợp hình chiếu 2D của 13 collider: bao lồi 2D của 8 đỉnh hộp xoay 3D + khoảng cách tới đoạn thẳng trục capsule `<= r` (bảo toàn schema P1–P5) |

---

## 4. Bảng kết quả định lượng đối chứng: Baseline A vs Proposed B

Toàn bộ số liệu bên dưới được đọc trực tiếp từ kết quả chạy native [runs/task_09_02r_local/evidence/](../../../runs/task_09_02r_local/evidence/).

### 4.1. Sai số xấp xỉ hình học (Đỉnh skin Quaternius vs Collider hoạt động, trên toàn bộ keyframe)

Nguồn: [t01_collider_specs_and_error.json](../../../runs/task_09_02r_local/evidence/t01_collider_specs_and_error.json).

| Nhân vật & Clip | Chỉ số sai số | Baseline A (`fixed_cylinder`) | Proposed B (`articulated`) | Mức giảm |
| --- | --- | ---: | ---: | ---: |
| `casual_male` · `idle` | Max overhang / Surface RMSE (`\|sd\|`) | `0,0482 m` / `0,0890 m` | **`0,0348 m` / `0,0213 m`** | `-27,7%` / **`-76,0%`** |
| `casual_male` · `walk` | Max overhang / p95 overhang | `0,2915 m` / `0,1131 m` | **`0,0346 m` / `0,0163 m`** | **`-88,1%` / `-85,6%`** |
| `casual_male` · `walk` | Overhang RMSE / Surface RMSE (`\|sd\|`) | `0,0436 m` / `0,1177 m` | **`0,0059 m` / `0,0215 m`** | **`-86,5%` / `-81,7%`** |
| `casual_male` · `run` | Max overhang / p95 overhang / Surface RMSE | `0,5413 m` / `0,3316 m` / `0,1334 m` | **`0,0766 m` / `0,0175 m` / `0,0227 m`** | **`-85,8%` / `-94,7%` / `-83,0%`** |
| `casual_female` · `walk` | Max overhang / p95 overhang / Surface RMSE | `0,2839 m` / `0,0865 m` / `0,1219 m` | **`0,0335 m` / `0,0132 m` / `0,0200 m`** | **`-88,2%` / `-84,7%` / `-83,6%`** |
| `casual_female` · `run` | Max overhang / p95 overhang / Surface RMSE | `0,5319 m` / `0,3099 m` / `0,1350 m` | **`0,0528 m` / `0,0141 m` / `0,0203 m`** | **`-90,1%` / `-95,4%` / `-84,9%`** |

### 4.2. Đa dạng tư thế & chuyển động (`idle`, `walk`, `run`, `sidestep`)

Nguồn: [t02_pose_animation_diversity.json](../../../runs/task_09_02r_local/evidence/t02_pose_animation_diversity.json) (`casual_male`, khung hình sải bước cực đại).

| Chế độ tư thế | Baseline A (`span_x × span_y`) | Proposed B (`span_x × span_y`) | Nhận xét |
| --- | --- | --- | --- |
| `idle` (đứng yên) | `0,5000 × 0,5000 m` | **`0,3298 × 0,5703 m`** | Dị hướng rõ: dày ngực–lưng `33,0 cm`, rộng vai+tay `57,0 cm`. |
| `walk` (đi bộ, f#5) | `0,5000 × 0,5000 m` | **`0,8998 × 0,6554 m`** | Bắt trọn bước sải chân dọc `+X` (`90,0 cm`) và vung tay. |
| `run` (chạy, f#10) | `0,5000 × 0,5000 m` | **`1,5737 × 0,5519 m`** | Bắt trọn biên độ chạy (`157,4 cm`) thay vì bỏ sót `54 cm`. |
| `sidestep` (đi ngang, yaw `90°`) | `0,5000 × 0,5000 m` | **`0,6554 × 0,8998 m`** | Trục chiếm dụng xoay đúng `90°` theo thân người. |

### 4.3. Xoay vai (`0°, 30°, 45°, 60°, 90°`) và khả năng áp sát tường trong hành lang `0,90 m`

Nguồn: [t03_shoulder_rotation_and_passability.json](../../../runs/task_09_02r_local/evidence/t03_shoulder_rotation_and_passability.json).

| Góc xoay vai (`idle` f#0) | Baseline A (bất biến) | Proposed B (`casual_male`) | Δ vs A (nam) | Proposed B (`casual_female`) | Δ vs A (nữ) |
| --- | ---: | ---: | ---: | ---: | ---: |
| `0°` (vai chắn ngang hành lang) | `0,5000 m` | `0,5703 m` | `+0,0703 m` | `0,5417 m` | `+0,0417 m` |
| `30°` | `0,5000 m` | `0,5316 m` | `+0,0316 m` | `0,5279 m` | `+0,0279 m` |
| `45°` | `0,5000 m` | `0,4897 m` | `-0,0103 m` | `0,4728 m` | `-0,0272 m` |
| `60°` | `0,5000 m` | `0,4456 m` | `-0,0544 m` | `0,4278 m` | `-0,0722 m` |
| `90°` (vai song song tường) | `0,5000 m` | **`0,3298 m`** | **`-0,1702 m`** | **`0,3029 m`** | **`-0,1971 m`** |

**Thí nghiệm áp sát tường bắc (`y = +0,45 m`) trong hành lang hẹp `0,90 m` (`PoseDependentMotionGuard` hoạt động thật ở 500 Hz):**

| Điều kiện thí nghiệm (`0,90 m`) | Tọa độ tâm `y` đạt được | Bề rộng ngang chiếm dụng | Khe trống còn lại cho robot (`d_robot = 0,36 m`) | Đánh giá khả năng robot vượt qua |
| --- | ---: | ---: | ---: | --- |
| Baseline A · Vai chắn ngang (`0°`) | `+0,1998 m` | `0,5000 m` | `0,3998 m` | Giữ nguyên dù có xoay vai hay không |
| Baseline A · Xoay vai `90°` | `+0,1998 m` | `0,5000 m` | `0,3998 m` | **Xoay vai vô tác dụng (`Δ = 0,000 m`)** |
| Proposed B · Vai chắn ngang (`0°`) | `+0,1638 m` | `0,5775 m` | **`0,3225 m`** | **KHÔNG THỂ VƯỢT QUA** (`0,3225 < 0,36 m`) — Baseline A từng đánh giá lạc quan sai |
| Proposed B · **Xoay vai `90°`** | **`+0,2670 m`** | **`0,3261 m`** | **`0,5734 m`** | **VƯỢT QUA THOẢI MÁI** (`+0,213 m` dư cho robot; mở thêm `+25,1 cm` so với `0°`) |

### 4.4. Va chạm tường (`mocap` vs `mj_geomDistance`), va chạm bộ phận cơ thể và đồng bộ đa cảm biến

Nguồn: [t04_mocap_limits_and_body_part_contacts.json](../../../runs/task_09_02r_local/evidence/t04_mocap_limits_and_body_part_contacts.json) và [t05_multimodal_synchronization.json](../../../runs/task_09_02r_local/evidence/t05_multimodal_synchronization.json).

| Thí nghiệm | Baseline A (`fixed_cylinder`) | Proposed B (`articulated`) | Ý nghĩa kỹ thuật |
| --- | --- | --- | --- |
| **Người chạm tường (`y=+0,19 m`, `walk` vung tay)** | `human_wall = +0,010 m` (bỏ sót chạm tường) | Solver `data.contact` = **`0`** (giới hạn `mocap–static`), **`mj_geomDistance = -0,0832 m`** giữa **`hv/human_01/col_forearm_l`** và **`wall_2`** | Chứng minh giới hạn `mocap` của MuJoCo và hiệu lực phát hiện xuyên tường theo từng bộ phận bằng `mj_geomDistance`. |
| **Robot đâm thẳng vào người đang sải chân (`walk` f#5)** | Chạm `human_01/collision` tại tick **`22`**, `robot_x = -0,3691 m` | Chạm trực tiếp **`hv/human_01/col_foot_r`** tại tick **`13`**, `robot_x = -0,5831 m` | Proposed B sinh solver contact thật sớm hơn **`9 tick (0,45 s)`** và **`21,4 cm`**, chặn hiện tượng robot đi xuyên chân người. |
| **Đồng bộ Depth / LiDAR / GT BEV (`yaw = 180°`, f#5)** | Depth `2,7080 m` (`Foot.L`), LiDAR `2,8850 m` (`human_01/collision`, 9 tia), BEV `32` ô tròn | Depth **`2,7080 m`** (khớp từng bit — **0 rò collider**), LiDAR **`2,7850 m`** (`col_shin_l/r`, 3 tia), BEV **`44` ô** hình khối người | Xóa lệch hình học giữa Depth, LiDAR và GT BEV; khi xoay `yaw = 90°`, Depth lùi về `2,9355 m`, LiDAR lùi về `3,0273 m`, và mặt nạ BEV xoay theo đúng `90°`. |

### 4.5. Hành lang `0,90 / 1,20 / 2,10 m`, cửa hẹp `0,90 m`, 4 backend native và chi phí tính toán

Nguồn: [t06_corridors_backends_and_cost.json](../../../runs/task_09_02r_local/evidence/t06_corridors_backends_and_cost.json) (cùng kịch bản, seed `90260`, lệnh robot giống hệt nhau; không bật render cảm biến để đo thuần chi phí vật lý).

| Kịch bản / Backend | Chế độ | Min `robot_human` (m) | Min `human_wall` (m) | Blocked substeps | Thời gian (`ms/tick`) | Tỷ lệ chi phí `B / A` |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| `fa_head_on_w210` (`2,10 m`, ORCA, 100 ticks) | A / B | `0,4038` / `0,4611` | `0,4400` / `0,3585` | `0` / `0` | `10,10` / **`33,62`** | `3,33×` |
| `fa_head_on_w120` (`1,20 m`, ORCA, 100 ticks) | A / B | `0,2797` / `0,5183` | `0,0800` / `0,0000` | `0` / **`195`** | `10,33` / **`35,70`** | `3,46×` |
| `fa_head_on_w090` (`0,90 m`, ORCA, 100 ticks) | A / B | `0,4250` / `1,2494` | `0,0335` / `0,0000` | `0` / **`707`** | `11,51` / **`67,55`** | `5,87×` |
| `nd_doorway_wait_w090` (cửa `0,90 m`, ORCA, 100 ticks) | A / B | `0,3203` / `0,4876` | `0,2000` / `0,1033` | `0` / `0` | `10,14` / **`34,13`** | `3,37×` |
| `fa_head_on_w120` · `sfm_jupedsim` (80 ticks) | A / B | `1,4752` / `1,3140` | `0,0874` / `0,0857` | `0` / `0` | `10,22` / **`33,14`** | `3,24×` |
| `fa_head_on_w120` · `avm_jupedsim` (80 ticks) | A / B | `1,0676` / `0,8781` | `0,0822` / `0,0434` | `0` / `0` | `10,08` / **`33,73`** | `3,35×` |
| `fa_head_on_w120` · `csm_jupedsim` (80 ticks) | A / B | `1,0635` / `0,8911` | `0,0806` / `0,0115` | `0` / `0` | `10,18` / **`33,80`** | `3,32×` |
| `fa_head_on_w120` · `orca` (80 ticks) | A / B | `1,0771` / `1,2888` | `0,0800` / `0,0000` | `0` / **`126`** | `10,54` / **`35,34`** | `3,35×` |

> [!IMPORTANT]
> **Ghi nhận trung thực về lệch pha backend vòng tròn (`ORCA`) ở hành lang `0,90 m` và `1,20 m`:**
> Trong `fa_head_on_w090` và `fa_head_on_w120`, ORCA lập quỹ đạo cho đĩa tròn `r = 0,25 m` đi thẳng dọc biên tường (`y ≈ +0,167 m` ở `0,90 m`; `y ≈ +0,270 m` ở `1,20 m`). Khi đi bộ ở hướng `0°` (không xoay vai), bề rộng cánh tay vung của người nam đạt `~0,31–0,33 m` tính từ tâm thân nên chạm vào tường (`0,45 - 0,167 = 0,283 m < 0,31 m`). `PoseDependentMotionGuard` chặn trung thực các bước chạm tường này (`707` substep ở `0,90 m`, `195` ở `1,20 m`), dẫn tới tốc độ tiến thực tế của người bị chậm lại. Đây **không phải lỗi của collider** mà là bằng chứng trực tiếp rằng backend vòng tròn cần một trong hai nâng cấp ở giai đoạn sau: (i) tăng biên an toàn tường theo bán bề rộng vai khi đi thẳng, hoặc (ii) bổ sung bộ điều khiển xoay vai chủ động (*Step–Slide–Rotate*) khi lách qua hành lang hẹp.

---

## 5. Ảnh chụp trực quan đã kiểm tra từ runtime offscreen EGL

Toàn bộ 32 ảnh PNG đã được sinh trực tiếp từ MuJoCo EGL và lưu tại [runs/task_09_02r_local/screenshots/](../../../runs/task_09_02r_local/screenshots/):

| Mục đích quan sát | Tệp ảnh PNG |
| --- | --- |
| 13 articulated collider độc lập (`casual_male`, `walk` f#5) | [r01_casual_male_walk_f05_articulated_only.png](../../../runs/task_09_02r_local/screenshots/r01_casual_male_walk_f05_articulated_only.png) |
| Chồng lớp đối chứng Baseline A (trụ vàng) vs Proposed B (13 khối xanh) + bao lồi sàn | [r01_casual_male_walk_f05_compare_a_vs_b.png](../../../runs/task_09_02r_local/screenshots/r01_casual_male_walk_f05_compare_a_vs_b.png) · [r01_casual_male_walk_f05_compare_side.png](../../../runs/task_09_02r_local/screenshots/r01_casual_male_walk_f05_compare_side.png) · [r01_casual_female_walk_f05_compare_a_vs_b.png](../../../runs/task_09_02r_local/screenshots/r01_casual_female_walk_f05_compare_a_vs_b.png) |
| Xoay vai `0° → 30° → 45° → 60° → 90°` góc nhìn từ trên xuống cố định trục thế giới | [00°](../../../runs/task_09_02r_local/screenshots/r02_shoulder_yaw_00deg_topdown.png) · [30°](../../../runs/task_09_02r_local/screenshots/r02_shoulder_yaw_30deg_topdown.png) · [45°](../../../runs/task_09_02r_local/screenshots/r02_shoulder_yaw_45deg_topdown.png) · [60°](../../../runs/task_09_02r_local/screenshots/r02_shoulder_yaw_60deg_topdown.png) · [90°](../../../runs/task_09_02r_local/screenshots/r02_shoulder_yaw_90deg_topdown.png) |
| Chế độ đi ngang (`sidestep`) đối chứng A vs B | [r03_sidestep_compare_perspective.png](../../../runs/task_09_02r_local/screenshots/r03_sidestep_compare_perspective.png) |
| Hành lang `1,20 m` đồng bộ View 5 (3D + RGB + Clean/Noisy Depth + Mask + LiDAR + GT BEV tư thế) | [Baseline A](../../../runs/task_09_02r_local/screenshots/r04_corridor_120_baseline_a_view5.png) · [Proposed B](../../../runs/task_09_02r_local/screenshots/r04_corridor_120_proposed_b_view5.png) |
| Hành lang `0,90 m` và cửa hẹp `0,90 m` đồng bộ View 5 (A vs B) | [0,90 m A](../../../runs/task_09_02r_local/screenshots/r04_corridor_090_baseline_a_view5.png) · [0,90 m B](../../../runs/task_09_02r_local/screenshots/r04_corridor_090_proposed_b_view5.png) · [Cửa 0,90 m B](../../../runs/task_09_02r_local/screenshots/r04_doorway_090_proposed_b_view5.png) |

---

## 6. Lệnh chạy kiểm thử và mở MuJoCo Viewer cho Researcher

> [!NOTE]
> Trong môi trường sandbox headless hiện tại, toàn bộ bản dựng và ảnh chụp đã được kiểm chứng bằng chế độ offscreen EGL (`MUJOCO_GL=egl`). Lệnh mở cửa sổ tương tác GLFW bên dưới dành cho máy desktop Ubuntu có `DISPLAY`/`WAYLAND_DISPLAY`.

### 6.1. Mở MuJoCo Diagnostic Viewer tương tác (Desktop Ubuntu)

```bash
# 1) Quan sát nhân vật + đối chứng Baseline A vs Proposed B (chế độ compare_a_vs_b)
env -u PYTHONPATH /tmp/narrow_nav_0900/native/bin/python \
  scripts/diagnostics/view_human_geometry.py \
  --case V01 --collider-mode articulated --view compare_a_vs_b --animation walk --peak-frame

# 2) Quan sát xoay vai 0/30/45/60/90 deg góc nhìn từ trên xuống (nhấn Y xoay góc, T đổi A <-> B)
env -u PYTHONPATH /tmp/narrow_nav_0900/native/bin/python \
  scripts/diagnostics/view_human_geometry.py \
  --case V02 --collider-mode articulated --view compare_a_vs_b --camera top_down --animation idle

# 3) Quan sát tương tác robot - người trong hành lang hẹp 1.20 m hoặc 0.90 m kèm Depth/LiDAR/BEV đồng bộ
env -u PYTHONPATH /tmp/narrow_nav_0900/native/bin/python \
  scripts/diagnostics/view_human_geometry.py \
  --case V04 --backend orca --collider-mode articulated --view compare_a_vs_b
```

Phím tắt trực tiếp trong Viewer: `1..6` chuyển chế độ (`1=Visual`, `2=Active Collider`, `3=Overlay`, `4=Baseline A Cylinder`, `5=Articulated B`, `6=Compare A vs B`), `T` chuyển nóng `fixed_cylinder ↔ articulated`, `C` đổi camera (`Perspective / Side / Top-down`), `A` đổi `idle / walk / run / sidestep`, `Y` xoay vai `0/30/45/60/90°`, `M` đổi `casual_male ↔ casual_female`, `K` nhảy tới khung hình sải bước cực đại, `F1..F7` đổi kịch bản, `Space` dừng/chạy, `.` bước từng tick, `S` lưu PNG + JSON.

### 6.2. Lệnh xuất ảnh offscreen & chạy kiểm định đã thực thi

```bash
# Xuất toàn bộ bộ ảnh đối chứng Baseline A vs Proposed B (09.02R)
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
  /tmp/narrow_nav_0900/native/bin/python \
  scripts/diagnostics/view_human_geometry.py --offscreen --export-09-02r --output-dir runs/task_09_02r_local

# Chạy bộ kiểm thử so sánh TASK 09.02R (6/6 PASS)
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
  NARROW_NAV_09_02R_EVIDENCE=runs/task_09_02r_local/evidence \
  /tmp/narrow_nav_0900/native/bin/python -m pytest -v tests/simulation/test_articulated_human_09_02r.py

# Kiểm tra lint, diff và toàn bộ bộ test native repository
.venv/bin/ruff check .
git diff --check
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
  /tmp/narrow_nav_0900/native/bin/python -m pytest -q
# Kết quả đã xác minh: 407 passed, 4 skipped, 0 failed (508.77 s)

# Kiểm định toàn vẹn release 08F
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY \
  /tmp/narrow_nav_0900/native/bin/python scripts/benchmarks/verify_release.py \
  --root . runs/task_08f/release_manifest.json
# Kết quả đã xác minh: PASS human-nav-benchmark-v1.0.0: 900 unique slots, 9474 checksums, 9 matched replays
```

---

## 7. Đánh giá tác động lên D13, pipeline thu dataset và các câu hỏi chờ Researcher phê duyệt

### 7.1. Tác động lên D13 (`Step–Slide–Rotate`) và các task tiếp theo

- **Gỡ bỏ nút thắt hình học cốt lõi của D13:** Trước TASK 09.02R, `step_slide_rotate` buộc phải gắn nhãn `UNSUPPORTED` vì hình trụ cố định `r = 0,25 m` khiến xoay vai không tạo bất kỳ thay đổi vật lý nào (`∂width/∂θ ≡ 0`). Với Proposed B (`articulated`), xoay vai `90°` **thực sự thu hẹp bề rộng chiếm dụng từ `0,57 m` xuống `0,33 m`**, mở thêm `+25,1 cm` khe vượt trong hành lang `0,90 m`, đồng bộ đầy đủ với Depth, LiDAR, solver va chạm từng bộ phận và GT BEV.
- **Phần còn lại để hoàn thiện toàn chuỗi `Step–Slide–Rotate` (nếu researcher chọn bật trong Dataset v1):**
  1. **Điều khiển xoay vai & né ngang chủ động ở tầng hành vi người (`humans/`):** Hiện ORCA và JuPedSim vẫn là bộ giải vòng tròn 2D chỉ phát lệnh `(vx, vy)` không phát `body_yaw_offset_rad`; như `T06` đã đo, ORCA bám tường với vai `0°` sẽ bị `PoseDependentMotionGuard` chặn ở hành lang `0,90–1,20 m`.
  2. **Animation clip bước ngang / xoay vai riêng:** Asset Quaternius hiện chỉ có 3 clip (`idle`, `walk`, `run`), chưa có clip motion-capture *sidestep + rotate* chuyên biệt (chế độ `sidestep` hiện dùng phối hợp xoay thân + bước `walk`).
  3. **Ngân sách tính toán khi thu quy mô lớn:** Chế độ `articulated` tốn `~33–36 ms/tick` (vs `~10 ms/tick` của `fixed_cylinder`, tăng `~3,3×` thuần physics; khi cộng thêm render Depth `~20 ms/tick`, tổng chi phí ước tính `~53–56 ms/tick` — vẫn nằm gần ngưỡng thời gian thực nhưng tăng thời gian thu production ~`1,7–2,0×` so với `fixed_cylinder`).

### 7.2. Quyết định còn mở cần Researcher phê duyệt (không tự quyết)

1. **Chế độ collider cho Dataset v1 (liên kết `D13`):** Giữ `fixed_cylinder` (Baseline A, nhanh hơn `3,3×`, nhất quán 100% với bộ giải vòng tròn ORCA/JuPedSim, loại trừ `step_slide_rotate` ở v1) hay chuyển sang `articulated` (Proposed B, giảm `88%` overhang, đồng bộ Depth–LiDAR–BEV–va chạm, mở đường cho `step_slide_rotate`)?
2. **Xử lý lệch pha với backend vòng tròn nếu bật `articulated`:** Researcher có phê duyệt bổ sung tầng *pose-aware shoulder rotation / wall-margin adaptation* bọc ngoài ORCA/JuPedSim cho hành lang `w ≤ 1,20 m`, hay giữ nguyên ORCA/JuPedSim thuần và chấp nhận các bước bị chặn khi vung tay gần tường?
3. **Biểu diễn GT BEV (`D10` + `09.02R`):** Nếu bật `articulated`, xác nhận việc dùng hình chiếu đa giác/capsule 13 bộ phận trên lưới `(80, 80)` `uint8` (đã triển khai không đổi schema) cho nhãn M2 Future BEV Occupancy.
4. **Hiệu năng tối ưu (tùy chọn):** Nếu thu hàng nghìn episode trên `articulated`, có yêu cầu hạ tần số cập nhật xương mocap của `PoseDependentMotionGuard` từ `500 Hz` (`2 ms`) xuống `100–250 Hz` (`4–10 ms`) với sai số kiểm định `< 2 mm` để cắt giảm chi phí CPU hay giữ chính xác từng substep `2 ms`?
