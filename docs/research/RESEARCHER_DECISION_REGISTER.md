# Hồ sơ Làm rõ Quyết định Nghiên cứu (Researcher Decision Register Clarification)

Tài liệu tập trung tổng hợp đầy đủ dữ liệu kỹ thuật, đối chiếu nguyên văn đặc tả PBL6, thông số triển khai hiện hành, kết quả kiểm thử thực tế, căn cứ khoa học, các phương án lựa chọn và câu hỏi cụ thể để **researcher tự đưa ra quyết định khoa học** cho các quyết định trọng tâm đã chốt hoặc còn mở (`D13`, `D10`, `D04`, `D05`, `D19`).

> [!IMPORTANT]
> **Nguyên tắc lập hồ sơ:** Tài liệu này chỉ cung cấp bằng chứng, số đo và phân tích khách quan phục vụ quyết định của researcher. Không tự phê duyệt cấu hình provisional, không sửa đổi `docs/research/PBL6_DATASET_SPECIFICATION.docx`, không thay đổi thuật toán/nhãn/tensor shape, và không thay đổi trạng thái nghiệm thu của các TASK đã hoàn thành. Mọi hạng mục chưa có số đo, chưa đặc tả, chưa xác minh hoặc chưa có tài liệu khoa học chuẩn được đánh dấu tường minh bằng `NOT_MEASURED`, `NOT_SPECIFIED`, `NOT_VERIFIED`, hoặc `NO_SCIENTIFIC_REFERENCE`.

- **Nguồn đặc tả gốc:** [PBL6_DATASET_SPECIFICATION.docx](PBL6_DATASET_SPECIFICATION.docx) (SHA-256 `dec704e2b24576c9ec2595fcb1c2d11c90f930896f16977f5f890de2db504bec`).
- **Tài liệu liên kết:** [Sổ quyết định 09.00](../reports/dataset/TASK_09_00_REPORT.md#sổ-quyết-định-closeout) · [Ma trận P1–P5 (147 hàng)](../schemas/EPISODE_IMPLEMENTATION_MATRIX.md) · [Lộ trình](../ROADMAP.md) · [09.00E](../reports/dataset/TASK_09_00E_REPORT.md) · [09.02](../reports/dataset/TASK_09_02_REPORT.md) · [09.02V](../reports/dataset/TASK_09_02V_REPORT.md) · [09.02R](../reports/dataset/TASK_09_02R_REPORT.md) · [09.03](../reports/dataset/TASK_09_03_REPORT.md) · [09.04](../reports/dataset/TASK_09_04_REPORT.md) · [09.05](../reports/dataset/TASK_09_05_REPORT.md) · [09.06](../reports/dataset/TASK_09_06_REPORT.md) · [09.07](../reports/dataset/TASK_09_07_REPORT.md) · [09.08](../reports/dataset/TASK_09_08_REPORT.md) · [09.09](../reports/dataset/TASK_09_09_REPORT.md) · [09.10](../reports/dataset/TASK_09_10_REPORT.md).

---

## Phiếu chốt trước khi thu episode Local 09.11

Đối chiếu ngày 2026-11-29 trên nhánh `mujoco`, commit `6ab9857d` cùng các thay đổi VGA trong working tree. Researcher điền riêng từng thông số ở cột cuối, kèm phạm vi (fixture 09.11, pilot hoặc release v1) và ngày duyệt. Dấu **—** biểu thị ô chờ điền. Agent ghi config đã resolve, fingerprint và bằng chứng đọc lại vào báo cáo task. Các số trong cột giữa là yêu cầu đã ghi hoặc giá trị chạy thử, theo trạng thái của từng dòng.

### Hợp đồng ghi ảnh cho 09.11

| Mục | Yêu cầu hoặc giá trị hiện có | Quyết định của researcher · phạm vi · ngày |
|---|---|---|
| D04-VGA · ảnh nguồn | Intel RealSense D435i, Depth và RGB cùng `640×480` (W×H). Lưu mảng Depth `[480,640]`, mask và RGB `[480,640,3]`. | Đã chốt ngày 2026-11-29 |
| D04-VGA · nhịp chụp | Cặp ảnh mặc định `30 fps`, trễ công bố `40 ms`, chung sample index và mốc capture/available. | Profile mô phỏng VGA |
| D04-MOUNT · góc | Trục Depth hướng lên `5°` so với phương ngang. Pose RGB tính từ pose Depth và ngoại chuẩn D435i. | Đã chốt ngày 2026-11-29 |
| D04-MOUNT · độ cao | `0,50 m` từ sàn đến tâm quang học Depth ở tư thế danh định. | Đã chốt ngày 2026-11-29 |
| D04-RAW · dtype trên đĩa | RGB `uint8`, Depth `uint16` mm và `valid_mask` bool, NPZ lossless, 0 mm cho pixel invalid. | Đã chốt ngày 2026-12-04 |
| D04-CLEAN · ảnh nguồn | Thu toàn bộ RGB–Depth clean, giữ Depth và mask trong kênh quan sát gốc. Tham chiếu QA tiếp tục dùng kênh riêng. | Đã chốt ngày 2026-12-04 |
| D04-CLEAN · nhiễu | Thêm nhiễu trên bản sao sau khi đọc dữ liệu train. Tham số RGB và Depth được chọn khi huấn luyện, dựa trên rig mục tiêu. | Phương án 3 đã chốt ngày 2026-12-04 |
| D04/D13 · phạm vi RGB | Mọi profile D435i lưu cặp Depth và RGB gốc. | Đã chốt ngày 2026-11-29 |
| D04/D13 · kích thước RGB | `640×480` (W×H). | Đã chốt ngày 2026-11-29 |
| D04/D13 · nhịp RGB | Cùng nhịp và trễ với Depth trong profile mô phỏng VGA. | Mặc định 30 fps, 40 ms |
| D04/D13 · định dạng RGB | RGB8 trong cùng NPZ với Depth. | Quy ước recorder hiện tại |
| D04/D13 · ghép RGB–Depth | Cùng sample index và timestamp, hai frame quang học và hai bộ nội chuẩn riêng. Lưu phép biến đổi RGB → Depth để chiếu lại khi cần. | Quy ước recorder hiện tại |

**File áp dụng.** [Depth VGA](../../configs/sensors/d435i_vga.yaml), [tổ hợp 5 cảm biến VGA](../../configs/sensors/full_p22_vga.yaml), [độ cao camera Mecanum](../../configs/robots/mecanum_robot.yaml), [schema episode](../schemas/EPISODE_SCHEMA.md) và [yêu cầu writer/reader 09.11](../tasks/dataset/TASK_09_11.md). Writer 09.11 nối lại cặp Depth–RGB và calibration đã có trong recorder cảm biến. Phép đổi từ ảnh nguồn sang tensor Depth WM `[21,256,256]`, mask và nội chuẩn sau biến đổi thuộc [09.12](../tasks/dataset/TASK_09_12.md). Phần phân tích crop `424×240` bên dưới mô tả profile trước VGA.

### Quyết định kế thừa khi lắp runner

- **D13/D01.** Hướng xoay vai đã duyệt. Fixture cần hành vi này dùng `articulated` + `quaternius` và H1/H2. Profile trụ cố định có ma trận khả năng riêng. Ghi chế độ vào config của episode. Clip chuyên biệt, sai lệch hình ảnh/collider được chấp nhận và chế độ mặc định production chốt theo pilot. LiDAR phục vụ MPPI. Tín hiệu tư thế đưa vào WM phải truy được về quan sát. [Cooperation](../../configs/dataset/cooperation_v1.yaml)
- **D10.** BEV 6×6 m, 120×120 ô, 0,05 m/ô, frame cố định tại anchor. Các lớp là free, wall (gồm ngoài sàn), static obstacle, human. 09.11 giữ GT từng tick và footprint thực. 09.12 đóng gói 30 mốc, phân biệt ID lớp `[30,120,120]` với biểu diễn 4 kênh `[30,4,120,120]`. [Profile GT](../../configs/dataset/gt_primitives_v1.yaml)
- **D14/D15a/D03.** Giữ `C = WC + SC + HC`, `v_ref = 0,35 m/s`, timeout mềm ×2 và cứng ×3. Chỉ 3 trường hợp tính là thất bại/dừng sớm: **va chạm người (`HC`)**, **va chạm tường/vật cản tĩnh (`WC`/`SC`)** và **Timeout**; bỏ hoàn toàn mọi quy định/đánh giá deadlock (mọi tình huống khác tiếp tục thu bình thường). Ngưỡng đến đích dùng đường kính hình tròn ngoại tiếp footprint vật lý $\varepsilon_g = \sqrt{L^2 + W^2} = 0{,}33154018\text{ m}$ (`d ≤ ε_g`). [P5](../../configs/evaluation/p5_protocol_v1.yaml) · [Cấu hình dừng runtime](../../configs/experiments/p5_dataset.yaml)

### Những mục còn mở sau fixture Local

Điền từng giá trị duyệt vào [bảng chi tiết](#bảng-tổng-hợp-researcher-cần-quyết-định) hoặc ghi một dòng cho từng thông số theo mẫu bên dưới. Khung ghi/đọc một episode có thể phát triển với profile thử đã khai báo.

| Mốc | Nội dung cần quyết định hoặc đo | File agent dùng |
|---|---|---|
| 09.12 | D06/D08: track, pointgoal/heading, static map, visibility Depth/LiDAR và nguồn của từng feature WM. D07: D=6/16, giữ raw IMU/encoder/odom. D09: gốc/frame ΔXY của M1. D16: phạm vi các head tùy chọn ngoài M1–M3. | [Tracking](../../configs/perception/sync_tracking_v1.yaml), [proprioception](../../configs/sensors/proprioception_p22.yaml), [loader](../tasks/dataset/TASK_09_12.md) |
| 09.12–09.13 | D12a: mục tiêu requested/applied, dung sai L2 (đang thử 0,05), giữ 100 ms qua hai tick 50 ms. D12b: cách nối 20→30 bước, tỷ lệ dữ liệu tự nhiên/can thiệp, phạm vi stress-test. | [Nhánh hành động](../../configs/dataset/action_branching_v1.yaml) |
| 09.13 | D05: fixture C1M1 clean với 500 tia, 10 Hz, 0,05–8,0 m và vùng mù bốn trụ. D17: đo lại baseline dead-reckoning với sensor clean trên nhóm cự ly, gồm IN/BC/OT/MG. | [Full VGA](../../configs/sensors/full_p22_vga.yaml) · [MPPI](../../configs/navigation/mppi_baseline_v1.yaml) |
| 09.13 | D15c: STL, PLR, jerk. P4.11/P4.12: xác định phạm vi kiểm chứng late_hesitant, PI và đánh giá thoải mái nếu dùng để công bố. (D15a deadlock đã bãi bỏ hoàn toàn; D15b PSC/DH_min & D03 $\varepsilon_g = \sqrt{L^2 + W^2}$ đã chốt và triển khai.) | [P5](../../configs/evaluation/p5_protocol_v1.yaml), [ma trận](../schemas/EPISODE_IMPLEMENTATION_MATRIX.md) |
| 09.12–09.14 | D18: số episode tổng/train, quota val/test ID/OOD, family và điều kiện giữ riêng, tỷ lệ biến thể, cửa sổ bị terminal, ngưỡng QA. Sau pilot mới chốt D11: trace full hoặc gọn cho train, giữ trường nào, K bao nhiêu. Pilot giữ đủ 21 trường. | [Plan P1 thử nghiệm](../../configs/dataset/p1_provisional.yaml), [trace](../../configs/navigation/mppi_trace_v1.yaml), [pilot](../tasks/dataset/TASK_09_13.md) |
| Trước thu Colab | D19: preflight trên runtime Colab thực, ABI/build, checksum đọc lại từ Drive, tiêu chí parity và dung sai từng đại lượng nếu trộn shard. Local có cổng riêng. | [Preflight](../../scripts/diagnostics/preflight_dataset_runtime.py), [09.11C](../tasks/dataset/TASK_09_11C.md) |

Mẫu ghi quyết định: `ID | thông số | giá trị + đơn vị/frame | phạm vi | trạng thái + ngày duyệt | file/profile | bằng chứng nghiệm thu`.

## D13 — Step–Slide–Rotate

1. **Decision ID:** `D13` — Liên quan **TASK 09.00**, **TASK 09.02**, **TASK 09.09** (tương tác nhánh) và **TASK 09.13** (chốt phạm vi phát hành).
2. **Vị trí trong đặc tả:**
   - **Trang 1 (tóm tắt luồng vòng kín, đoạn `[P#18]`):** mục bước 5 mô phỏng tương tác.
   - **Trang 2, Bảng P1, STT 5 (`corridor_geometry`) và STT 8 (`human_init_state`):** dẫn chiếu `w = 0.95 m` (Senft et al., HRI 2020) và kích thước vai người `b_h = 0.6 m (r_h = 0.3 m)`.
   - **Trang 14, Mục P4 (Tương tác vòng kín, đoạn `[P#79]`–`[P#81]`):** mô tả tình huống hành lang hẹp `w = 0.95 m` kích hoạt chuỗi hành vi *Step–Slide–Rotate*.
3. **Yêu cầu ban đầu:**
   - Trích nguyên văn `[P#18]`: *"5. Người phản ứng Closed-Loop (Step-Slide-Rotate, tiếp tục, hoặc dừng)"*.
   - Trích nguyên văn `[P#79]`–`[P#81]`: *"Khi Robot tiến vào hành lang hẹp (`w=0.95m`): Phản ứng con người: Kích hoạt chuỗi hành vi Step - Slide - Rotate (Senft et al., HRI 2020). Người né sát tường, bước trượt và xoay nghiêng vai. Metrics hưởng lợi: Nếu robot cũng chủ động dịch ngang (slide), chỉ số thoải mái Surveyed Human Rating cao; nếu robot đi thẳng thô bạo, chỉ số bất thường quỹ đạo người Path Irregularity (`PI`) tăng vọt."*
   - Trích nguyên văn Bảng P1 STT 8: *"Kích thước vai `bh=0.6m (rh=0.3m)`"*.
4. **Triển khai hiện tại:**
   - Hình học va chạm người được định nghĩa tại [pedestrian.xml](../../sim/mujoco/models/humans/pedestrian.xml#L1-L10) là một thân `mocap="true"` gắn duy nhất 1 geom va chạm hình trụ đứng (`type="cylinder"`).
   - Trong [MuJoCoAdapter.advance](../../src/narrow_nav/simulation/mujoco/adapter.py#L358-L396), hướng góc `yaw` của thân người được cập nhật hoàn toàn theo hướng vector vận tốc dịch chuyển (`heading_from_velocity`), không có biến điều khiển góc xoay vai/thân độc lập với hướng bước.
   - Trong [cooperation_v1.yaml](../../configs/dataset/cooperation_v1.yaml) và [dataset/cooperation.py](../../src/narrow_nav/dataset/cooperation.py) (TASK 09.02), biến thể `step_slide_rotate` tạm thời được gắn nhãn `UNSUPPORTED` (`yaw_invariant_physical_footprint`) ở 12/12 ô `4 engine × 3 profile` của ma trận năng lực kỹ thuật Local để tránh gắn nhãn sai khi vật lý chưa hỗ trợ. Đây là cấu hình ngăn lỗi tạm thời ở mức profile `cooperation_v1`, **chưa phải phê duyệt loại bỏ khỏi đặc tả hoặc release chính thức**.
5. **Thông số trong đặc tả:**
   - Hành lang minh họa: `w = 0,95 m` (và tập bề rộng P1 `w ∈ {0,9; 1,2; 1,5; 1,7; 1,9; 2,1} m`).
   - Kích thước vai người: `b_h = 0,60 m` (`r_h = 0,30 m`). Chiều dày ngực–lưng sau khi xoay nghiêng vai: `NOT_SPECIFIED`.
   - Góc xoay vai mục tiêu, tốc độ xoay vai, điều kiện kích hoạt khoảng cách/bề rộng và tiêu chuẩn xác định hoàn thành *Step–Slide–Rotate*: `NOT_SPECIFIED`.
   - Robot: `b_r = 0,35 m` trong P1.
6. **Thông số trong code:**
   - **Collider vật lý người (`pedestrian.xml` L4–5):** `type="cylinder"`, `size="0.25 0.85"` (bán kính `r = 0,250 m`, nửa chiều cao `0,850 m` → đường kính `0,500 m`, tổng chiều cao `1,700 m`), tâm đặt tại `pos="0 0 0.85"`, `group="3"`, `contype="8"`, `conaffinity="2"`. Footprint chiếm dụng trên mặt phẳng XY là hình tròn đường kính `0,500 m` (`body_x_width_m = 0,500 m`, `body_y_width_m = 0,500 m`).
   - **Proxy visual (`pedestrian.xml` L6–7):** `type="cylinder"`, `size="0.20 0.78"` (bán kính `0,200 m`, đường kính `0,400 m`, chiều cao `1,560 m`), `group="5"`, `contype="0"`, `conaffinity="0"` (không tham gia va chạm).
   - **Quaternius skinned mesh (`assets/humans/casual_male`, `casual_female`):** `collision_enabled = False`, `mocap_visual_only = True`; chỉ có 3 animation clip (`idle`, `walk`, `run`), `has_sidestep_or_shoulder_rotate_clip = False`.
   - **Quan hệ yaw ↔ bề rộng ngang:** Bất biến hoàn toàn (`yaw_invariant = True`). Bề rộng ngang trước khi xoay (`yaw = 0°`): `0,500 m`. Bề rộng ngang sau khi xoay (`yaw = 30°, 45°, 90°`): vẫn bằng `0,500 m` (giảm bề rộng ngang = `0,000 m`).
   - **Mạng va chạm 2D của backend người (`WorldCollision`, ORCA, JuPedSim SFM/AVM/CSM V2):** Toàn bộ các bộ giải đám đông đều mô hình hóa tác nhân người là **đĩa tròn đẳng hướng** bán kính `0,250 m` (`scenarios.human_profile.radius_m = 0.25`).
7. **Thông số provisional:**
   - Gắn nhãn `step_slide_rotate` là `UNSUPPORTED` (`yaw_invariant_physical_footprint`) trong `configs/dataset/cooperation_v1.yaml` và `runs/task_09_02_local/capability_matrix.json`.
   - Giữ cơ chế né ngang *Step/Slide* (không xoay vai) cho hồ sơ `H1` bằng tham số `lateral_m = 0,24 m` vào `centre_space` khi bề rộng cho phép (ở hành lang `w = 0,90 m`, biên dịch ngang không lọt `centre_space` nên H1 lùi về giảm tốc).
8. **Sai khác:**
   - **(a) Hình dạng footprint:** Đặc tả mô tả xoay nghiêng vai làm thay đổi bề rộng chiếm dụng ngang; code dùng hình trụ tròn đối xứng xoay (`0,500 × 0,500 m`) nên xoay góc không tạo bất kỳ khoảng hở vật lý tăng thêm nào.
   - **(b) Kích thước vai vs collider:** Đặc tả ghi `b_h = 0,60 m` (`r_h = 0,30 m`); collider vật lý thực tế là đường kính `0,500 m` (`r = 0,250 m`, đồng thời ghi nhận trong `D01` / `P1.08b CONFLICT`).
   - **(c) Bậc tự do điều khiển:** Đặc tả yêu cầu chuỗi *Step–Slide–Rotate*; runtime hiện chỉ hỗ trợ chuyển động tịnh tiến `(vx, vy)` trong `HumanMotion` với `yaw` tự động gán theo hướng vận tốc.
   - **(d) Animation vs Collision:** Visual Quaternius là `visual-only`, không có clip bước ngang/xoay vai và các chi khi đi bộ vươn ra ngoài hình trụ collider tới `+0,291 m` (có thể xuất hiện trên ảnh depth/RGB nhưng không có lực tiếp xúc tương ứng trong solver).
9. **Nguyên nhân:**
   - Kiến trúc nền từ TASK 04–08F thiết kế người đi bộ theo chuẩn đĩa tròn 2D (`r = 0,25 m`) để tương thích trực tiếp với các thư viện mô phỏng đám đông chuẩn (ORCA / RVO2 và JuPedSim SFM/AVM/CSM V2 chỉ hỗ trợ hình tròn 2D trong bộ giải lực/vận tốc) và mocap cylinder đơn giản trong MuJoCo.
   - Bộ asset nhân vật Quaternius được nhập sẵn chỉ chứa 3 clip cơ bản `idle`, `walk`, `run`.
10. **Kết quả kiểm thử:**
    - **Test ID:** `T10` trong TASK 09.02 (`test_t10_visual_vs_physical_footprint`, tệp [test_cooperation_native.py](../../tests/dataset/test_cooperation_native.py), bằng chứng [t10_visual_vs_physical_footprint.json](../../runs/task_09_02_local/evidence/t10_visual_vs_physical_footprint.json)).
    - **Điều kiện thử nghiệm:** Nạp mô hình MuJoCo native (`MuJoCo 4.0.0`), đo hình chiếu XY của collider vật lý ở 4 góc xoay `yaw ∈ {0°, 30°, 45°, 90°}` và quét toàn bộ khung xương/mesh các clip của `casual_male` và `casual_female`.
    - **Số liệu đo định lượng:**

| Thành phần đo (T10 — TASK 09.02) | Loại hình học / Clip | `body_x` (m) | `body_y` (m) | `max_xy_radius` (m) | Vượt ngoài collider `r=0,25 m` (m) | Tham gia va chạm |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| Physical collider (`yaw = 0°`) | Cylinder `r=0,25 m, h=1,70 m` | `0,500000` | `0,500000` | `0,250000` | `0,000000` | Có (`contype=8, conaffinity=2`) |
| Physical collider (`yaw = 30°`) | Cylinder `r=0,25 m, h=1,70 m` | `0,500000` | `0,500000` | `0,250000` | `0,000000` | Có |
| Physical collider (`yaw = 45°`) | Cylinder `r=0,25 m, h=1,70 m` | `0,500000` | `0,500000` | `0,250000` | `0,000000` | Có |
| Physical collider (`yaw = 90°`) | Cylinder `r=0,25 m, h=1,70 m` | `0,500000` | `0,500000` | `0,250000` | `0,000000` | Có |
| Proxy visual | Cylinder `r=0,20 m, h=1,56 m` | `0,400000` | `0,400000` | `0,200000` | `-0,050000` | Không (`contype=0`) |
| Quaternius `casual_male` | Clip `idle` | `0,295074` | `0,509136` | `0,278082` | `+0,028082` | Không (visual-only) |
| Quaternius `casual_male` | Clip `walk` | `0,991083` | `0,613268` | `0,541450` | `+0,291450` | Không (visual-only) |
| Quaternius `casual_female` | Clip `idle` | `0,282431` | `0,490464` | `0,272522` | `+0,022522` | Không (visual-only) |
| Quaternius `casual_female` | Clip `walk` | `0,979497` | `0,536109` | `0,533886` | `+0,283886` | Không (visual-only) |

    - **Kết quả:** **PASS** (chứng minh vật lý rằng collider hiện hành bất biến yaw và không có clip sidestep/rotate).
    - **Bằng chứng bổ sung từ TASK 09.02V & TASK 09.02R (đã kiểm chứng trên MuJoCo native, chưa tự phê duyệt D13):**
      - [TASK_09_02V_REPORT.md](../reports/dataset/TASK_09_02V_REPORT.md) xác minh bằng Viewer chẩn đoán không can thiệp vật lý (`7/7` test PASS) rằng `0,541450 m` (nam) / `0,533886 m` (nữ) xuất phát từ mũi chân trước `Foot.L` tại `walk` keyframe #5 (không có lỗi scale/transform), gây lệch `0,269 m` giữa Depth và LiDAR/BEV và `6–41` tick xuyên tường hình ảnh ở hành lang `0,90–1,20 m`.
      - [TASK_09_02R_REPORT.md](../reports/dataset/TASK_09_02R_REPORT.md) triển khai tùy chọn `simulation.human_collider_mode=articulated` (13 collider hộp/capsule gắn xương Quaternius + `PoseDependentMotionGuard` qua `mj_geomDistance` mỗi `2 ms`, giữ `fixed_cylinder` mặc định): giảm `88,1%` max overhang khi đi bộ (`0,2915 m → 0,0346 m`), đồng bộ Depth–LiDAR–va chạm từng bộ phận–GT BEV không đổi schema P1–P5, và chứng minh xoay vai `90°` trong hành lang `0,90 m` giảm bề rộng từ `0,5775 m` xuống `0,3261 m`, mở khe trống cho robot từ `0,3225 m` (không vượt qua được) lên `0,5734 m` (`+25,1 cm`), với chi phí physics `~3,3×` (`~33,6 ms/tick` vs `~10,1 ms/tick`). Tuy nhiên bộ giải ORCA/JuPedSim vẫn là đĩa tròn 2D chưa có bộ điều khiển xoay vai chủ động và Quaternius chưa có clip sidestep/rotate riêng.
11. **Căn cứ khoa học:**
    - **Senft, E., Satake, S., & Kanda, T. (HRI 2020)**, *"Would You Mind Me if I Pass by You? Socially-Appropriate Behaviour for an Omnidirectional Social Robot in Narrow Environment"*, DOI `10.1145/3319502.3374812` (đã trích dẫn trong [HUMAN_BEHAVIOR_PROTOCOL.md](../protocols/HUMAN_BEHAVIOR_PROTOCOL.md#L21)): quan sát thực nghiệm trong hành lang hẹp `w = 0,95 m` cho thấy người đi bộ thực hiện chuỗi *Step–Slide–Rotate* (bước sát tường, dịch ngang, xoay nghiêng thân) để giảm bề rộng chiếm dụng từ bề rộng vai sang chiều dày ngực–lưng.
    - **Kiểm chứng vật lý MuJoCo (T10):** Với hình trụ tròn bán kính `r`, chiều rộng chiếu lên trục vuông góc với hướng hành lang luôn bằng `2r` với mọi góc xoay `θ`, tức `∂(width)/∂θ ≡ 0`.
12. **Ảnh hưởng:**
    - **Chất lượng dữ liệu & tính trung thực khoa học:** Nếu gắn nhãn `step_slide_rotate` lên quỹ đạo của collider hình trụ, nhãn sẽ không khớp thực tế vật lý (robot không nhận được thêm khoảng hở khi người xoay), dẫn tới sai lệch nhãn M2 (BEV occupancy không thu hẹp) và nhãn M3.
    - **Tính vật lý trên không gian siêu hẹp (`w = 0,90–0,95 m`):** Không có xoay vai làm giảm bề rộng người, trên hành lang `w = 0,90 m`, tổng bề rộng danh định `b_r + b_h` (`0,240 + 0,500 = 0,740 m` theo collider đo thực tế; `0,350 + 0,600 = 0,950 m` theo số danh định PBL6) để lại khoảng hở rất nhỏ hoặc âm, khiến nhiều tình huống đối đầu bắt buộc phải chờ/lùi thay vì lách qua nhau.
    - **World Model & MPPI:** Nếu loại bỏ *Step–Slide–Rotate* khỏi release v1, World Model và MPPI chỉ học tương tác né ngang/giảm tốc/dừng (*Step/Slide/Stop*) trên thân tròn, không học được tình huống người xoay vai nhường khe hẹp. Ngược lại, nếu giữ *Step–Slide–Rotate* nhưng chỉ làm hình ảnh giả (visual-only), Depth (thấy vai xoay) và LiDAR/BEV GT/va chạm (vẫn là hình trụ tròn) sẽ mâu thuẫn nghiêm trọng.
    - **Sim-to-Real:** Khoảng cách hành vi trong hành lang `< 1,0 m` sẽ lớn hơn nếu robot triển khai thật gặp người xoay nghiêng vai mà mô phỏng v1 chưa có.
13. **Các phương án hiện có:**
    - **Phương án A — Loại trừ chính thức `step_slide_rotate` khỏi Dataset v1 (ghi rõ giới hạn scope):**
      - *Thông số:* Giữ collider trụ tròn `r = 0,25 m`, giữ `step_slide_rotate = UNSUPPORTED` trong `cooperation_v1`, chỉ bao gồm 32 tổ hợp hỗ trợ (`steady`, `stop_go_turn`, `late_hesitant`) với né ngang *Slide* + giảm tốc/dừng.
      - *Ưu điểm:* Bảo toàn 100% tính nhất quán vật lý giữa MuJoCo, ORCA, JuPedSim (SFM/AVM/CSM V2), LiDAR, Depth proxy và GT BEV; không làm gãy 08F/09.01–09.05; không tốn thêm công phát triển hạ tầng collider/backend mới.
      - *Hạn chế:* Không bao phủ chuỗi xoay vai giảm bề rộng của Senft et al. (HRI 2020) ở hành lang `w = 0,95 m`; cần ghi rõ đây là giới hạn khoa học của phiên bản v1 trong bài báo/báo cáo.
      - *Bằng chứng:* Đã kiểm chứng 100% qua T01–T10 TASK 09.02 (`PASS` cổng Local).
    - **Phương án B — Giữ `step_slide_rotate` trong Dataset v1 bằng cách nâng cấp vật lý dị hướng đầy đủ:**
      - *Thông số cần bổ sung:* Thay collider trụ tròn bằng hình học dị hướng (ví dụ hộp bo tròn / ellipsoid / tổ hợp 2–3 hình trụ biểu diễn vai rộng `~0,45–0,60 m` × ngực dày `~0,25–0,30 m`), thêm trường góc thân độc lập vào `HumanMotion`, sửa `MuJoCoAdapter`, `WorldCollision`, `collision_monitor`, `rasterize_gt_bev` (xoay đa giác/ellipse thay vì đĩa tròn), bộ giải tránh va chạm thân quay trong ORCA/JuPedSim, và tạo/nhập animation clip sidestep+shoulder-rotate mới cho Quaternius.
      - *Ưu điểm:* Phản ánh trung thực cơ chế vật lý giảm bề rộng của Senft et al. (HRI 2020) ở hành lang `0,90–0,95 m`, đồng bộ giữa hình ảnh Depth, tia LiDAR, BEV GT và solver va chạm.
      - *Hạn chế:* Tác động dây chuyền lớn ngược lại `core`, `simulation`, `humans` (ORCA và JuPedSim bản chất 2D tròn không có bộ giải định hướng vai gốc), `dataset/geometry` (09.01), `dataset/ground_truth` (09.03) và toàn bộ test/regression; cần mở lại TASK 09.01–09.03 và đo kiểm lại từ đầu. Chưa có triển khai hay số đo kiểm thử (`NOT_MEASURED`).
    - **Phương án C — Hoãn sang phiên bản v2 (`v1` không có `step_slide_rotate`, `v2` mở nhánh nâng cấp collider dị hướng):**
      - *Thông số:* Giữ nguyên v1 như Phương án A với ghi chú giới hạn minh bạch; mở hạng mục thiết kế collider dị hướng riêng cho giai đoạn sau Dataset v1.
      - *Ưu điểm:* Giữ đúng tiến độ và tính nhất quán cho v1 đồng thời bảo toàn mục tiêu nghiên cứu dài hạn.
      - *Hạn chế:* Tập dữ liệu v1 vẫn chưa có phản ứng xoay vai.
14. **Nội dung researcher cần quyết định:**
    1. Chọn một trong ba phương án **A** (loại trừ vĩnh viễn khỏi v1), **B** (triển khai nâng cấp collider dị hướng + animation + solver trước khi thu v1), hoặc **C** (loại trừ ở v1 có tuyên bố giới hạn và lên kế hoạch cho v2).
    2. Nếu chọn **B**, researcher cần chốt bộ thông số hình học dị hướng của người: bề rộng vai `b_shoulder` (m), chiều dày ngực–lưng `d_chest` (m), góc xoay vai tối đa (độ), tốc độ xoay vai tối đa (rad/s), và tiêu chí kích hoạt theo bề rộng hành lang/khoảng cách robot.
15. **Mức độ ảnh hưởng:**
    - Không chặn TASK 09.04, 09.05, 09.06, 09.07, 09.08 (nếu chọn A/C).
    - **Chặn trực tiếp phạm vi production collection (TASK 09.13–09.14)** và **phát biểu khoa học về tương tác hành lang hẹp `w = 0,95 m`** (nếu chọn B thì phải quay lại mở rộng hạ tầng 09.01–09.03 trước TASK 09.09).
16. **Trạng thái:** `APPROVED_DIRECTION_IMPLEMENTED_LOCAL` *(Cập nhật theo quyết định researcher nhóm 1: biến thể World Model tham chiếu dùng Depth + RGB + tín hiệu tư thế/xoay vai người giống thật — LiDAR dành cho MPPI local costmap; đã triển khai vòng kín `step_slide_rotate` trên chế độ `simulation.human_collider_mode=articulated` + `quaternius` (`40/48` tổ hợp hỗ trợ cho `H1`/`H2`, giữ `32/48` tương thích ngược ở `fixed_cylinder`, kiểm chứng T07 09.02R giảm bề rộng ngang `0,5703 → 0,4428 m` trên `fa_head_on_w120` với `28` tick xoay vai và `0` xuyên tường). Ghi chú phạm vi: profile D04-VGA hiện ghi RGB–Depth đồng bộ; asset Quaternius vẫn chưa có clip sidestep/rotate chuyên biệt và lõi ORCA/JuPedSim vẫn là đĩa tròn 2D.)*

---

## D10 — M2 Future BEV Occupancy

1. **Decision ID:** `D10` — Liên quan **TASK 09.00**, **TASK 09.03**, **TASK 09.12** (dựng tensor cửa sổ tương lai 30 bước) và **TASK 09.13** (chốt schema huấn luyện World Model).
2. **Vị trí trong đặc tả:**
   - **Trang 5, Bảng P2.1, STT 10 (`gt_bev_occupancy`)** (`[TBL#43.R10]`).
   - **Trang 13, Mục P3, Bảng 6.2** (`[TBL#62.R12]`): dòng đầu ra *"Lưới chiếm dụng quanh robot"*.
   - **Trang 13, Mục P3 ("Dự báo Chiếm dụng không gian tương lai (M2)"), đoạn XML `body[66]`–`body[68]` (`paraId="000001FE"`, `000001FF`, `00000200`):** nơi chứa biểu thức OMML bị khuyết sau token `∈`.
3. **Yêu cầu ban đầu:**
   - Trích nguyên văn Bảng P2.1 STT 10 (`[TBL#43.R10]`): *"Lưới chiếm dụng `[80×80]` (độ phân giải `0.05m/ô`, phạm vi `4×4m` hoặc `6×6m`). | Làm nhãn đánh giá BEV Occupancy IoU của World Model M2. | Trích xuất từ vị trí vật lý chính xác của tường, vật cản và người."*
   - Trích nguyên văn Bảng 6.2 (`[TBL#62.R12]`): *"Lưới chiếm dụng quanh robot | `[30, 80, 80]`"*.
   - Trích nguyên văn đoạn `body[67]` (`paraId="000001FF"`, kiểm trực tiếp từ `word/document.xml`):
     > *"Giải nén lưới chiếm dụng dự báo $\hat{M}_2 \in$."*
     - Trong XML OMML gốc, thẻ `<m:oMath>` chứa `<m:sSub>` (`M̂` với chỉ số dưới `2`), theo sau bởi `<m:r><m:t>∈</m:t></m:r>`, rồi đóng ngay `</m:oMath>` và kết thúc câu bằng dấu chấm `.` — **khuyết hoàn toàn vế phải sau ký hiệu `∈`**.
   - Trích nguyên văn `body[68]` (`paraId="00000200"`): *"Phục vụ Metrics: BEV Occupancy IoU, đánh giá nguy cơ va chạm quỹ đạo MPPI theo thời gian. Khắc phục hạn chế current-only của SOAR-RL."*
4. **Triển khai hiện tại:**
   - Triển khai tại [rasterize_gt_bev](../../src/narrow_nav/dataset/ground_truth.py#L114-L175) với cấu hình khóa phiên bản [configs/dataset/gt_primitives_v1.yaml](../../configs/dataset/gt_primitives_v1.yaml).
   - Ở mỗi tick, `rasterize_gt_bev` dựng lưới 2D tọa độ cục bộ `(80, 80)` quanh `anchor_pose` (mặc định là pose hiện tại của robot hoặc pose neo cố định tại anchor `t_k`), biến đổi tâm từng ô sang frame `world`, đánh dấu chiếm dụng tĩnh (`static_wall_occupancy | out_of_floor_mask`) và chiếm dụng động (`dynamic_human_occupancy` theo đĩa tròn `r = human_radius_m`), sau đó hợp nhất thành lưới nhị phân `uint8` (`{0, 1}`). Các lớp tách rời lưu trong `qa_bev_layers` phục vụ kiểm định. Tensor chuỗi tương lai `[30, 80, 80]` chưa dựng ở 09.03 (dành cho TASK 09.12).
5. **Thông số trong đặc tả:** Lưới `[80×80]` (P2.1 STT 10), cửa sổ tương lai `[30, 80, 80]` ở `10 Hz` / chân trời `3,0 s` (Bảng 6.2), độ phân giải ghi `0,05 m/ô`, phạm vi ghi *"4×4m hoặc 6×6m"*, đối tượng chiếm dụng gồm tường, vật cản và người, bán kính người P1 `r_h = 0,30 m`; gốc lưới, hệ quy chiếu neo, thứ tự trục, lớp chiếm dụng, `unknown`, `valid_mask` ô, phương pháp raster, xử lý ngoài lưới là `NOT_SPECIFIED`; miền giá trị dự báo sau `∈` ở `body[67]` **bị khuyết trong DOCX gốc**.
6. **Thông số trong code:** [ground_truth.py](../../src/narrow_nav/dataset/ground_truth.py#L114-L175) thực thi lưới `(80, 80)` kiểu `uint8` nhị phân `{0, 1}` trong frame `anchor_robot_base`, gốc `[-3,0; -3,0] m`, `resolution_m = 0,075 m/ô`, `extent_m = 6,0 m`, `indexing="ij"` (`ix = +X` tiến, `iy = +Y` trái), `cell_center_inside_collider`, vùng ngoài sàn `out_of_floor = 1`, đĩa người `r = 0,25 m` (không raster robot), tách `static_wall_occupancy`/`out_of_floor_mask`/`static_total_occupancy`/`dynamic_human_occupancy` riêng ở `qa_bev_layers`.
7. **Thông số provisional:** Toàn bộ tổ hợp `6,0 × 6,0 m`, `0,075 m/ô`, `origin_local_m = [-3,0; -3,0] m`, `anchor_robot_base`, `axes = [x_forward_m, y_left_m]`, `binary_uint8 {0, 1}`, `cell_center_inside_collider`, `r = 0,25 m` trong [gt_primitives_v1.yaml](../../configs/dataset/gt_primitives_v1.yaml) và giả định miền dự báo `[0, 1]^{30 × 80 × 80}` (D10).

### Bảng đối chiếu đầy đủ 19 thông số M2 Future BEV Occupancy

| # | Thông số | Giá trị đặc tả (DOCX PBL6) | Giá trị triển khai trong code (`ground_truth.py`) | Giá trị provisional (`gt_primitives_v1.yaml` / D10) |
| --- | --- | --- | --- | --- |
| 1 | Grid height & width | `80 × 80` (P2.1 STT 10, Bảng 6.2) | `grid_height = 80`, `grid_width = 80` (cưỡng chế khớp chính xác trong `load_gt_primitives_config`) | Khớp đặc tả (`80 × 80`, không thay đổi) |
| 2 | Spatial extent theo từng trục | Ghi *"4×4m hoặc 6×6m"* (chưa chốt một giá trị) | `extent_m = 6,0 m` cho cả hai trục X và Y (`[-3,0; +3,0] m` × `[-3,0; +3,0] m`) | **`6,0 × 6,0 m`** (provisional theo D10) |
| 3 | Resolution (m/cell) | Ghi `0,05 m/ô` (mâu thuẫn toán học với phương án `6×6 m` khi giữ `80×80` ô vì `80 × 0,05 = 4,0 m`) | `resolution_m = 0,075 m/ô` (cưỡng chế `80 × 0,075 = 6,0 m`) | **`0,075 m/ô`** (provisional theo D10) |
| 4 | Grid origin | `NOT_SPECIFIED` | `origin_local_m = [-3,0; -3,0] m` (góc nhỏ nhất của lưới; tâm ô `(ix, iy)` tại `origin + (idx + 0,5) × res`) | **`[-3,0; -3,0] m`**, quy ước `origin_plus_half_cell` |
| 5 | Coordinate frame | Ghi *"quanh robot"* (chưa chốt khóa tại anchor `t_k` hay trượt theo pose robot tại từng bước `t_k + Δt`) | `anchor_robot_base` (cố định tại pose robot ở mốc anchor `t_k`, hỗ trợ truyền `anchor_pose` tùy ý) | **`anchor_robot_base`** (khóa theo anchor) |
| 6 | Axis orientation & indexing convention | `NOT_SPECIFIED` | `indexing="ij"`: trục 0 (`ix`) là `+X` tiến `[-3,0; +3,0] m`, trục 1 (`iy`) là `+Y` trái `[-3,0; +3,0] m` | **`axes: [x_forward_m, y_left_m]`**, `ij` |
| 7 | Prediction horizon | `30` bước (`3,0 s` ở `10 Hz`, Bảng 6.2) | Chưa dựng cửa sổ 30 bước trong 09.03 (trả `future_tensors.gt_bev_occupancy_future = None`, `status = "offline_constructed_in_task_09_12"`) | Khớp đặc tả (`30` bước, thực hiện ở TASK 09.12) |
| 8 | Ground-truth tensor shape | `[80, 80]` theo bước (P2.1 STT 10); `[30, 80, 80]` cho cửa sổ (Bảng 6.2) | `[80, 80]` per tick (`np.uint8`); `[30, 80, 80]` chờ TASK 09.12 | Khớp đặc tả (`[80, 80]` / `[30, 80, 80]`) |
| 9 | Prediction tensor shape | `[30, 80, 80]` (Bảng 6.2); công thức `M̂₂ ∈` bị khuyết vế phải | Chưa có mô hình WM (thuộc giai đoạn sau TASK 09) | Dự kiến `[30, 80, 80]` (chờ chốt số kênh `C=1` hay đa lớp) |
| 10 | Ground-truth value domain | `NOT_SPECIFIED` (ngầm định chiếm dụng tường/vật cản/người; không ghi rõ nhị phân `{0,1}` hay nhiều lớp `{0,1,2}`) | Nhị phân `{0, 1}` kiểu `uint8` (`0 = free`, `1 = occupied`) | **`binary_uint8` `{0, 1}`** |
| 11 | Prediction value domain | **BỊ KHUYẾT SAU TOKEN `∈`** ở trang 13 (`M̂₂ ∈ .`); đoạn `[P#72]` có nhắc *"xác suất chiếm dụng"* | Chưa có decoder; D10 giả định xác suất liên tục `[0, 1]` | **`[0, 1]^{30 × 80 × 80}`** (chờ researcher xác nhận) |
| 12 | Occupancy semantics | *"vị trí vật lý chính xác của tường, vật cản và người"* | Hợp nhất vật lý: ô có tâm nằm trong tường tĩnh, ngoài mặt sàn navigable (`out_of_floor`), hoặc trong đĩa người thì gán `1` | Hợp nhất `static_total \| dynamic_human` |
| 13 | Occupancy classes | `NOT_SPECIFIED` (chưa chốt 1 kênh nhị phân hay đa lớp tách tĩnh/động/không rõ) | Nhãn chính 1 kênh nhị phân `{0=free, 1=occupied}`; tách lớp chỉ ở `qa_bev_layers` | **1 kênh nhị phân** cho M2; đa lớp chỉ cho QA |
| 14 | Unknown/invalid region semantics | `NOT_SPECIFIED` (không nêu vùng bị che khuất khỏi cảm biến hay vùng ngoài biên sàn đánh nhãn thế nào) | Vùng ngoài biên sàn (`~in_floor`) gán là tĩnh chiếm dụng (`1`); vùng bị khuất camera nhưng vẫn có vật thể trong GT vẫn gán `1` theo vật lý thật (không gắn nhãn `unknown`) | Không có lớp `unknown` trong GT BEV; vùng ngoài sàn = `1` |
| 15 | Valid mask | `NOT_SPECIFIED` cho từng ô BEV (chỉ có mask horizon sau terminal ở tầng cửa sổ) | Không có mask theo ô `[80, 80]`; mask cắt horizon sau kết thúc episode dành cho TASK 09.12 | Không có cell-level valid mask; horizon valid mask tại 09.12 |
| 16 | Rasterization method | `NOT_SPECIFIED` | `cell_center_inside_collider`: kiểm tra tọa độ tâm từng ô nằm trong `Rectangle`/`RotatedRectangle`/`Circle` (tường) hoặc đĩa tròn người | **`cell_center_inside_collider`** (không supersampling) |
| 17 | Out-of-grid handling | `NOT_SPECIFIED` | Cắt cứng theo cửa sổ `[-3,0; +3,0] m`; vật thể ngoài lưới bị bỏ qua không chiếu vào biên | Cắt cứng theo biên lưới `6×6 m` |
| 18 | Static & dynamic occupancy representation | P2.1 STT 10 liệt kê gộp tường, vật cản và người | Gộp vào `gt_bev_occupancy`; lưu riêng `static_wall_occupancy`, `out_of_floor_mask`, `static_total_occupancy`, `dynamic_human_occupancy` trong `qa_bev_layers` | Gộp cho nhãn M2, tách lớp cho QA |
| 19 | Actor footprint representation | P1 STT 8 ghi `b_h = 0,60 m` (`r_h = 0,30 m`), P1 STT 7 ghi `b_r = 0,35 m` | Người biểu diễn bằng đĩa tròn `r = human_radius_m` (`0,25 m` theo runtime MuJoCo); robot KHÔNG được raster vào BEV vì lưới là occupancy của môi trường/người quanh robot | Đĩa tròn người `r = 0,25 m`; không raster thân robot |

8. **Sai khác:**
   - **(a) Mâu thuẫn nội bộ đặc tả (`80×80` vs `0,05 m/ô` vs `6×6 m`):** Giữ `80×80` ô và `0,05 m/ô` chỉ phủ được `4,0 × 4,0 m` (`±2,0 m` quanh robot). Để phủ `6,0 × 6,0 m` (`±3,0 m`) trên `80×80` ô bắt buộc phải dùng `0,075 m/ô` (hoặc tăng lưới lên `120×120` ô, phá vỡ shape `[30, 80, 80]` ở Bảng 6.2).
   - **(b) Công thức bị khuyết trong DOCX:** Token `∈` ở `body[67]` trang 13 không có vế phải, khiến miền giá trị và số chiều kênh của $\hat{M}_2$ không được khóa chính thức trong đặc tả.
   - **(c) Thiếu quy ước hệ tọa độ & chi tiết raster:** DOCX chưa quy định frame neo (`anchor_robot_base` vs `future_robot_base`), gốc lưới, thứ tự trục (`ix/iy`), phương pháp raster (tâm ô vs phủ diện tích/conservative footprint inflation), xử lý vùng ngoài sàn và kích thước đĩa người (`0,25 m` runtime vs `0,30 m` DOCX).
9. **Nguyên nhân:**
   - Lỗi soạn thảo/dán công thức OMML trong bản Word gốc khiến vế phải của $\hat{M}_2 \in$ bị mất trước khi đóng băng DOCX.
   - Bản đặc tả liệt kê hai lựa chọn phạm vi (`4×4 m` hoặc `6×6 m`) mà chưa cập nhật lại bước phân giải tương ứng `0,075 m/ô` cho phương án `6×6 m`.
   - Trong TASK 09.00 và 09.03, `6×6 m @ 0,075 m/ô` được chọn làm provisional vì robot (`0,6 m/s × 3 s = 1,8 m`) và người (`1,4 m/s × 3 s = 4,2 m`) trong chân trời 3 giây di chuyển vượt xa bán kính `2,0 m` của lưới `4×4 m`.
10. **Kết quả kiểm thử:**
    - **Unit test (TASK 09.03):** `test_bev_wall_human_and_anchor_rotation_invariance` ([test_gt_primitives_unit.py](../../tests/dataset/test_gt_primitives_unit.py#L46-L88)) — **PASS**: xác nhận shape `(80, 80)`, dtype `uint8`, giá trị `{0, 1}`, người ở `(+1,5; 0,0)` chiếu đúng vào ô `(ix=60, iy=40)`, tường bắc `y=+1,1 m` chiếu đúng vào `(40, 55)`, xoay `anchor_pose` `+90°` chuyển đúng người về `(ix=40, iy=20)` với chênh diện tích raster `≤ 2` ô.
    - **Native test `T05` (TASK 09.03):** `test_t05_bev_walls_humans_and_anchor_rotation` ([test_gt_primitives_native.py](../../tests/dataset/test_gt_primitives_native.py), bằng chứng [t05_bev_raster.json](../../runs/task_09_03_local/evidence/t05_bev_raster.json)) — **PASS**: trên `fa_head_on_w210`, khi khóa `anchor_pose` qua các tick khác nhau, lớp tường tĩnh `4.160` ô khớp từng bit (`anchor_static_identical = true`), đĩa người (`r = 0,25 m`, diện tích lý thuyết $\pi \cdot 0,25^2 / 0,075^2 \approx 34,9$ ô) raster đúng `35` ô (`t1`), `34` ô (`t2`) và `36` ô khi xoay anchor `45°`.
    - **Giới hạn kiểm thử:** Chưa kiểm thử chuỗi tương lai 30 bước `[30, 80, 80]` (TASK 09.12), chưa so sánh thực nghiệm độ chính xác tránh va chạm MPPI giữa `0,05 m/ô (4×4 m)` và `0,075 m/ô (6×6 m)` (`NOT_MEASURED`), chưa đánh giá tỷ lệ người đi ra ngoài biên lưới `6×6 m` trên toàn bộ 6 Scenario Card (`NOT_MEASURED`).
11. **Căn cứ khoa học:**
    - Phân tích động học tầm nhìn 3 giây: vận tốc robot Mecanum tối đa `0,6 m/s` (đi được `1,8 m` trong `3 s`), người đi bộ `1,0 ± 0,3 m/s` (tới `1,4 m/s`, đi được `4,2 m` trong `3 s`); tốc độ tiếp cận tương đối cực đại `2,0 m/s` → khoảng cách đóng khép `6,0 m` trong `3 s` (`±3,0 m` quanh anchor vượt qua nửa lưới `2,0 m` của phương án `4×4 m`).
    - Sai số lượng tử hóa raster: với `res = 0,075 m/ô`, nửa ô là `±0,0375 m` (so với `±0,025 m` ở `0,05 m/ô`). Ở cửa hẹp `w = 0,90 m`, khe hở tường chiếm `12` ô ở `0,075 m/ô` (so với `18` ô ở `0,05 m/ô`).
    - Phân tích độ khớp với Depth `6,0 m`: ở góc lưới `6×6 m`, khoảng cách tâm tới góc là `3√2 ≈ 4,24 m`, nằm trong tầm đo tối đa `6,0 m` của D435i (tuy nhiên phía sau và bên hông nằm ngoài HFOV camera, cần LiDAR 360° bổ trợ).
12. **Ảnh hưởng:**
    - **Chất lượng dữ liệu & nhãn M2:** Quyết định `4×4 m` vs `6×6 m` và `binary` vs `multi-class` thay đổi trực tiếp toàn bộ tensor lưu trữ `[30, 80, 80]` của tập dữ liệu.
    - **World Model:** Lưới quá nhỏ (`4×4 m`) khiến người đối đầu ở khoảng cách `2,5–3,5 m` biến mất khỏi lưới ở các bước sớm hoặc ra khỏi lưới ở chân trời `3 s`; lưới thô hơn (`0,075 m/ô`) làm tăng sai số biên tường/cửa hẹp lên `±3,75 cm`, ảnh hưởng nhẹ đến độ sắc nét của cửa `0,90 m`.
    - **MPPI:** Đánh giá rủi ro va chạm trên chuỗi rollout `3 s` phụ thuộc chặt vào việc lưới M2 khóa tại `anchor_robot_base` (để rollout MPPI chiếu tọa độ `(x(t), y(t))` vào cùng một hệ trục cố định tại thời điểm lập kế hoạch `t_k`) và phụ thuộc vào miền giá trị đầu ra (xác suất `[0, 1]` cho cost rủi ro liên tục).
    - **Sim-to-Real:** Khác biệt `r_h = 0,25 m` (MuJoCo) so với `0,30 m` (DOCX) thay đổi diện tích chiếm dụng của mỗi người trong BEV từ `~35` ô sang `~50` ô ở `0,075 m/ô`.
13. **Các phương án hiện có:**
    - **Phương án A — Giữ baseline provisional `6×6 m`, `0,075 m/ô`, `[30, 80, 80]`, GT `{0, 1}`, Prediction `[0, 1]`, frame `anchor_robot_base`:**
      - *Ưu điểm:* Giữ nguyên shape `[30, 80, 80]` của Bảng 6.2; phủ đủ khoảng di chuyển robot `1,8 m` và vùng tương tác chính 3 s; đã kiểm chứng T05 09.03.
      - *Hạn chế:* Khác chữ `0.05m/ô` ở P2.1 STT 10; độ phân giải `7,5 cm/ô` thô hơn `5 cm/ô` ở khe cửa hẹp `0,90 m`.
    - **Phương án B — Giữ `0,05 m/ô` và `[30, 80, 80]` → thu hẹp phạm vi còn `4×4 m` (`[-2,0; +2,0] m`):**
      - *Ưu điểm:* Khớp đúng `80×80` và `0,05 m/ô` ở P2.1 STT 10; sắc nét hơn ở cửa hẹp `0,90 m` (`18` ô ngang thay vì `12` ô).
      - *Hạn chế:* Bán kính chỉ `2,0 m` quanh anchor — một người đi `1,2 m/s` tiến gần trong `3 s` đi `3,6 m`, rơi ngoài lưới phần lớn chân trời 3 s; tác động lên MPPI 3 s `NOT_MEASURED`.
    - **Phương án C — Giữ `0,05 m/ô` và mở rộng phạm vi `6×6 m` → đổi shape sang `[30, 120, 120]`:**
      - *Ưu điểm:* Vừa giữ độ phân giải mịn `5 cm/ô` vừa phủ `6×6 m`.
      - *Hạn chế:* Phá vỡ shape khóa `[30, 80, 80]` trong Bảng 6.2; tăng `2,25×` số ô/dung lượng/chi phí giải mã WM; chưa kiểm thử (`NOT_MEASURED`).
    - **Về số lớp & rasterization (độc lập với kích thước):** (1) Nhãn M2 1 kênh nhị phân `{0,1}` (hiện hành) vs 2–3 kênh tách `static`/`dynamic`/`unknown`; (2) Raster `cell_center_inside_collider` (hiện hành) vs `conservative_overlap` (mọi ô giao với collider đều bằng 1 để không bao giờ đánh giá thấp chướng ngại vật ở cửa hẹp, `NOT_MEASURED`).
14. **Nội dung researcher cần quyết định:**
    1. **Hoàn chỉnh công thức bị khuyết sau `∈` ở trang 13:** Xác nhận chính xác biểu thức vế phải của $\hat{M}_2 \in \text{?}$ (ví dụ `[0, 1]^{30 × 80 × 80}`, `{0, 1}^{30 × 80 × 80}`, hay `[0, 1]^{30 × C × 80 × 80}`).
    2. **Chốt cặp `(extent, resolution, grid_size)`:** Chọn **Phương án A** (`6×6 m`, `0,075 m/ô`, `80×80`), **Phương án B** (`4×4 m`, `0,05 m/ô`, `80×80`), hay **Phương án C** (`6×6 m`, `0,05 m/ô`, `120×120`).
    3. **Chốt hệ quy chiếu & ngữ nghĩa nhãn:** Xác nhận (i) `anchor_robot_base` cố định tại anchor `t_k` vs trượt theo pose tương lai, (ii) nhãn GT nhị phân `{0, 1}` gộp tường+người vs đa lớp tách static/dynamic, (iii) quy ước `out_of_floor = occupied (1)` và không có nhãn `unknown`, (iv) phương pháp raster `cell_center_inside_collider` vs `conservative_overlap`, và (v) bán kính đĩa người trong BEV dùng `0,25 m` (khớp collider MuJoCo thực) hay `0,30 m` (khớp số danh định DOCX).
15. **Mức độ ảnh hưởng:**
    - Không chặn TASK 09.04, 09.05, 09.06, 09.07, 09.08, 09.09, 09.10.
    - **Chặn trực tiếp TASK 09.12** (dựng tensor cửa sổ `[30, 80, 80]`) và **TASK 09.13–09.14** (thu tập dữ liệu production & huấn luyện đầu ra M2 của World Model).
16. **Trạng thái:** `APPROVED_AND_IMPLEMENTED` *(Cập nhật theo quyết định researcher: chốt phương án `6,0 × 6,0 m`, lưới `120 × 120`, độ phân giải `0,05 m/ô` (`5 cm/ô`), và occupancy đa lớp `multiclass_uint8`: `free (0) / wall (1) / static_obstacle (2) / human (3)` + `gt_bev_class_channels [4, 120, 120]`. Đã triển khai trong `configs/dataset/gt_primitives_v1.yaml`, `src/narrow_nav/dataset/ground_truth.py`, `src/narrow_nav/simulation/world_geometry.py` và `human_geometry_diagnostics.py`; kiểm chứng unit + native `T05` (`78/77/79` ô/người, khớp `static` từng bit khi khóa anchor) + `arena_dataset` lớp `2` vật cản tĩnh + `09.02V`/`09.02R`. Cửa sổ tương lai `[30, 120, 120]` và miền xác suất `[0, 1]^{30 × 4 × 120 × 120}` sẽ chốt đóng gói ở TASK 09.12.)*

---

## D04 — Depth Camera Profile

### D04-MOUNT — Góc và độ cao camera

| Thông số | Yêu cầu researcher ngày 2026-11-29 | Hiện trạng và phần cần xác nhận |
| --- | --- | --- |
| Độ cao | `0,50 m` tính từ mặt sàn | Diễn giải là độ cao tâm quang học tại tư thế danh định. Cấu hình Mecanum đang đặt giá trị này. Nếu số đo rig dùng mốc trên vỏ hoặc giá đỡ, cần ghi độ lệch tới tâm quang học. |
| Góc ngẩng | Trục Depth chếch lên khoảng `5°` so với mặt phẳng ngang | Profile VGA resolve `5°`. Khi có rig thật, ghi pose đo được và phiên bản hiệu chuẩn. |

- Quy ước trong `robot_base` là `+X` tiến, `+Y` trái, `+Z` lên. Góc ngẩng `α > 0` chỉ trục `+Z` của `depth_optical` hướng theo `(cos α, 0, sin α)` khi yaw/roll bằng `0`. Lưu chiều cao theo mét và ghi đơn vị rõ cho góc. Khi khóa profile, ghi pose đầy đủ gồm hướng và tịnh tiến.
- [Cấu hình Mecanum](../../configs/robots/mecanum_robot.yaml) là nơi resolve pose lắp đặt khi triển khai. [MJCF](../../sim/mujoco/models/robots/mecanum_robot/robot.xml) và [calibration bundle](../../src/narrow_nav/perception/calibration.py) phải dùng cùng pose đã resolve. [Cấu hình đồng bộ](../../configs/perception/sync_tracking_v1.yaml) mô tả phép chiếu tương ứng. `SensorCalibrationBundle.summary_dict()` và manifest của recorder Depth VGA hiện xuất cả tịnh tiến và rotation. Writer 09.11 cần lưu và kiểm đọc lại cùng phép biến đổi. Ghi provenance theo profile/episode để truy được extrinsics đã dùng.
- 09.04/09.06 kiểm tâm quang học, hướng tia trung tâm và phép chiếu điểm chuẩn bằng camera MuJoCo đã biên dịch. Đo phần vật cản thấp và thân/vai người còn trong ảnh ở cự ly gần. 09.07/09.09 kiểm lại costmap và nhánh vòng kín theo pose mới. Báo cáo kết quả pilot theo profile camera thực tế để khóa 09.13–09.14.
- Đo cấu hình cũ `full_p22` trên MuJoCo `4.0.0` với fixture `corridor/head_on` cho tâm quang học `(-0,027; 0; 0,50) m` và trục nhìn `(1, 0, 0)` trong `robot_base`. Profile thu VGA dùng góc mặc định `5°`. Kiểm thử native xác nhận hướng trục nhìn, intrinsics và tịnh tiến khớp calibration bundle.
- Với VFOV khoảng `59°` của profile cũ, ước tính pinhole và sàn phẳng cho điểm giao của tia thấp nhất ở mặt cắt dọc giữa ảnh khoảng `0,88 m` khi đặt ngang, `1,41 m` khi ngẩng `10°` và `1,93 m` khi ngẩng `15°`. Dùng intrinsics VGA và góc thực để bố trí fixture của đợt thu mới.

### D04-VGA — Độ phân giải và nhịp thu Depth–RGB

Researcher chọn Intel RealSense D435i, thu cả Depth và RGB ở `640×480` (W×H). Profile `d435i_vga` và `full_p22_vga` chụp cặp ảnh ở `30 fps` mặc định, chung mốc capture và trễ công bố `40 ms`. Nội chuẩn riêng của Depth/Z16 và RGB8 cùng phép biến đổi từ RGB sang Depth lấy từ [bản xuất SDK của D435i tham chiếu](https://github.com/realsenseai/realsense-ros/issues/2788). Phần thân D04 bên dưới lưu số liệu của profile cũ. D04-RAW chuyển phép biến đổi và nội chuẩn của đầu vào WM sang pipeline. [Lệnh thu](../MUJOCO_D435I_DEPTH.md#thu-ảnh-nguồn-640480)

### D04-CLEAN — Thu ảnh clean và thêm nhiễu khi huấn luyện

Ngày 2026-12-04, researcher chọn phương án 3. Toàn bộ frame RGB và Depth D435i được thu clean. Capture công bố Depth `d435i_ideal` với mask dải đo và RGB8 từ renderer trong mọi profile D435i. Runtime giữ giá trị Depth hợp lệ từ renderer. Recorder đổi Depth sang mm khi mã hóa. Camera không dùng RNG và cặp ảnh dùng chung sample index và thời gian. Các profile từ chối bật nhiễu trong capture.

Chỉ pipeline train thêm nhiễu trên bản sao của ảnh nguồn. Quyết định này dời bước nhiễu mô tả trong P2.2 của đặc tả gốc sang thời điểm huấn luyện. Giữ mẫu đánh giá cố định và ghi cấu hình/seed augmentation cùng manifest huấn luyện. Mô hình disparity hiện có là lựa chọn ngoại tuyến cho Depth. Loại và mức nhiễu RGB/Depth sẽ được chọn trong quá trình hiệu chỉnh với rig mục tiêu. [Mô hình ngoại tuyến](../MUJOCO_D435I_DEPTH.md#thêm-nhiễu-khi-huấn-luyện)

### D04-RAW — Bản ghi gốc và tiền xử lý

Ngày 2026-12-04, researcher chốt thu đồng thời RGB và Depth clean gốc `640×480`. Recorder dùng RGB `uint8`, Depth `uint16` mm và mask trong một NPZ lossless. Mỗi cặp giữ timestamp capture/available và manifest ghi đầy đủ hiệu chuẩn camera. Capture giữ nguyên lưới và không áp augmentation. YAML phía training khai báo đầu vào ảnh `256×256` và giữ `geometry: null` mặc định. Researcher chọn cách chuyển ảnh gốc khi huấn luyện. Robot và validation/test dùng lại tiền xử lý đã chọn. Tham chiếu renderer tiếp tục nằm ở kênh QA. [ADR-0008](../decisions/ADR-0008-native-rgbd-archive.md) · [Lệnh thu và API](../MUJOCO_D435I_DEPTH.md)

### D04-RAW — Archive đa cảm biến và ablation

Simulation lưu đủ RGB, Depth, LiDAR, IMU, encoder, odometry ở nhịp gốc cùng GT robot/người, đích, bản đồ tĩnh, lịch sử hành động và visibility tại capture theo từng cảm biến ngoại cảnh. Training chọn D6/D16, Human Tracks, Pointgoal, Static Map, Visibility Mask và hợp đồng tensor bằng ablation. M1–M3 là trọng tâm. Future Depth và Future Robot Trajectory là mở rộng tùy chọn. Quyền dùng feature khi suy luận tuân theo dữ liệu khả dụng ở mốc quyết định. [Schema archive](../schemas/EPISODE_SCHEMA.md#archive-raw-đa-cảm-biến)

### Profile Depth và các quyết định liên quan

Bảng so sánh nhiễu và số đo dưới đây ghi lịch sử trước D04-CLEAN cho hai profile dùng lưới gốc `424×240`. D04-RAW áp dụng ảnh nguồn `640×480` cho mọi profile đang dùng. Các mục triển khai, phương án và câu hỏi bên dưới là hồ sơ lịch sử. Xem [bảng profile hiện tại](../MUJOCO_D435I_DEPTH.md#chọn-profile-cảm-biến).

1. **Decision ID:** `D04` — Liên quan **TASK 09.00**, **TASK 09.04**, **TASK 09.06** (visibility/tracking đa cảm biến), **TASK 09.11** (dung lượng lưu trữ shard), **TASK 09.12** (lịch sử `[21, 128, 160]`) và **TASK 09.13** (chốt profile production).
2. **Vị trí trong đặc tả:**
   - **Trang 7, Bảng P2.2, STT 1 (`obs_depth`)** (`[TBL#51.R3]`).
   - **Trang 13, Bảng 6.2** (`[TBL#62.R2]`): đầu vào *"Lịch sử depth | `[21, 128, 160]`"*.
   - **Trang 6, Bảng P2.1, STT 12 (`sensor_clean_reference.depth`)** (`[TBL#43.R12]`).
3. **Yêu cầu ban đầu:**
   - Trích nguyên văn Bảng P2.2 STT 1 (`[TBL#51.R3]`): *"Gồm: `depth_raw`, `valid_mask`. Kích thước `[128,160]`, tầm `0.3 - 6m`, trễ `40ms`, nhiễu Gaussian tăng theo khoảng cách (`σ = k·z²`), kèm `valid_mask`. MuJoCo camera renderer + nhiễu D435i. | Mô phỏng camera RealSense D435i; kế thừa cách xử lý của NavThinker (ViT patch)."*
4. **Triển khai trước D04-CLEAN:**
   - Giữ profile legacy [configs/sensors/d435i.yaml](../../configs/sensors/d435i.yaml) (`424×240`, `0,105–6,0 m`, trễ `0 ms`) để bảo toàn tương thích ngược.
   - Bổ sung profile provisional P2.2 tại [configs/sensors/d435i_lidar_p22.yaml](../../configs/sensors/d435i_lidar_p22.yaml) (và tái sử dụng trong [configs/sensors/full_p22.yaml](../../configs/sensors/full_p22.yaml)):
     1. MuJoCo render ảnh depth chuẩn quang học Z ở phân giải native `424×240` bằng intrinsics rectified đo từ 1 thiết bị D435i thật (`rs-enumerate-devices -c`, firmware `5.12.14.50`).
     2. Áp mô hình nhiễu stereo disparity [D435iNoiseModel](../../src/narrow_nav/simulation/d435i_noise.py) (`d435i_disparity_v1`) ngay trên lưới `424×240` (chiếu che khuất hai mắt trái–phải, edge dropout/mismatch kiểu SRU, random hole tiles, Gaussian disparity `σ_d = 0,08 px` dẫn đến `σ_Z ≈ Z² σ_d / (f_x B)`, nhiễu thời gian AR(1), lượng tử hóa disparity `1/32 px` và lượng tử hóa độ sâu `1 mm`, cắt ngưỡng `[0,30; 6,0] m`).
     3. Áp hàm `preprocess_depth_output` của cấu hình cũ với chế độ `center_crop_nearest` chuyển cả ảnh measured và ảnh clean từ `424×240` về `128×160` và biến đổi chính xác intrinsics bằng `transform_calibration`.
     4. Đưa mẫu vào hàng đợi nhân quả tại `SimulationLifecycle._make_observation` với `latency_ns = 40_000_000` (`40 ms`) và `stale_after_ns = 200_000_000` (`200 ms`).
5. **Thông số trong đặc tả:** Camera RealSense D435i, kích thước `[128, 160]` (`[21, 128, 160]` ở Bảng 6.2 `10 Hz`), tầm đo `0,3–6,0 m`, trễ `40 ms`, nhiễu Gaussian tăng theo khoảng cách `σ = k·z²` (`k` và các thành phần cạnh/lỗ/thời gian `NOT_SPECIFIED`), có `valid_mask`; không chỉ định phương pháp crop/resize, HFOV/VFOV sau crop, intrinsics/extrinsics, dtype lưu trữ hay RGB.
6. **Thông số của lượt đo trước D04-CLEAN:**
   - Profile native `d435i.yaml`: `424×240`, `fx = fy = 212,1145 px`, `cx = 211,7132 px`, `cy = 117,9301 px`, `B = 0,050105 m`, HFOV `89,969°`, VFOV `58,996°`, tâm quang học hiện tại `(0; 0; +0,500) m` từ `base_footprint`, ngẩng `5°`, tầm `0,105–6,0 m`, trễ `0 ms`, `20 Hz`, `float32 (m)` + `valid_mask bool`, `d435i_disparity_v1` (`σ_d = 0,08 px`, bước disparity `1/32 px`, bước độ sâu `1 mm`, `edge_dropout = 0,30`, `edge_mismatch = 0,15`, `hole_tile = 8 px`, `hole_prob = 0,01`, `temporal_σ = 0,02 px`, `ρ = 0,75`).
   - Profile P2.2 `d435i_lidar_p22.yaml` / `full_p22.yaml`: render & nhiễu ở `424×240` với tầm `[0,30; 6,0] m`, sau đó `center_crop_nearest` `300×240 → 160×128`, `fx' = fy' = 113,1278 px`, `cx' = 79,6137 px`, `cy' = 62,6627 px`, HFOV `70,533°`, VFOV `58,996°`, `latency_ns = 40 ms`, `stale_after_ns = 200 ms`.
7. **Thông số provisional:** Cơ chế `center_crop_nearest` (tổn thất `19,436°` HFOV), bộ hằng số nhiễu khởi tạo chưa hiệu chuẩn rig thật trong `d435i_disparity_v1`, `stale_after_ns = 200 ms`, nhịp capture native `20 Hz`, lưu `float32 + bool` và không gồm RGB.

### Bảng đối chiếu đầy đủ 22 thông số Depth Camera (Thiết bị thật · Native · Đặc tả · Provisional)

| # | Thông số | Thiết bị thực tế (Intel RealSense D435i) | Mô phỏng native (`d435i.yaml`) | Đặc tả PBL6 (DOCX) | Cấu hình provisional (`d435i_lidar_p22.yaml`) |
| --- | --- | --- | --- | --- | --- |
| 1 | Camera model | Intel RealSense D435i (active IR stereo, baseline danh định `50 mm`) | `d435i` (calibration từ bản xuất SDK firmware `5.12.14.50`) | RealSense D435i | `d435i_p22` (dùng cùng calibration D435i native) |
| 2 | Native resolution | Hỗ trợ `424×240`, `640×480`, `848×480`, `1280×720` (datasheet D400) | `424 × 240` (`W × H`, tensor `[240, 424]`) | `NOT_SPECIFIED` (chỉ ghi kích thước đầu ra) | `424 × 240` (render & áp nhiễu ở native trước khi crop) |
| 3 | Dataset resolution | Không áp dụng (tùy xử lý hạ nguồn) | `424 × 240` (`[240, 424]`) | `[128, 160]` (`H × W`, tức `160 × 128`) | `[128, 160]` (`H × W`, tức `160 × 128`) |
| 4 | Resize / crop method | Không áp dụng | Không crop/resize (`output: None`) | `NOT_SPECIFIED` (chỉ nêu *kế thừa NavThinker ViT patch*) | **`center_crop_nearest`** (cắt tâm `300×240` → lấy mẫu nearest `160×128`) |
| 5 | HFOV | Danh định `~87° ± 3°` (mode 16:9); mẫu rectified `424×240` đo được `89,97°` | **`89,969°`** (`2·atan(424 / (2·212,115))`) | `NOT_SPECIFIED` | **`70,533°`** (sau center crop `300×240`) |
| 6 | VFOV | Danh định `~58° ± 1°`; mẫu rectified `424×240` đo được `59,00°` | **`58,996°`** (`2·atan(240 / (2·212,115))`) | `NOT_SPECIFIED` | **`58,996°`** (bảo toàn 100% VFOV) |
| 7 | Camera intrinsics (`fx, fy, cx, cy`) | Rectified `424×240`: `fx=fy=212,1145 px`, `cx=211,7132 px`, `cy=117,9301 px`, `B=0,050105 m` ([issue #2788](https://github.com/realsenseai/realsense-ros/issues/2788)) | `fx=212,1145`, `fy=212,1145`, `cx=211,7132`, `cy=117,9301 px`, `B=0,050105 m` | `NOT_SPECIFIED` | **`fx=113,1278`**, **`fy=113,1278`**, **`cx=79,6137`**, **`cy=62,6627 px`**, `B=0,050105 m` |
| 8 | Camera extrinsics (từ `base_footprint` / `robot_base`) | Phụ thuộc giá lắp robot thật (`NOT_VERIFIED` trên rig thật) | `robot.xml`: cổng giá đỡ 2 trụ ống tròn `Ø4 mm` hai bên (`x=0, y=±0,085 m`) + thanh ngang `camera_crossbar` giữ `camera_link` chính giữa xe tại `(0; 0; +0,460) m` từ tâm trục bánh (`z=+0,040 m`), `depth_camera` tại `(0; 0; 0)` → tâm quang học tại **`x=0,000 m, y=0,000 m, z=+0,500 m`** so với mặt sàn (`base_footprint`), chếch lên **`+5°`** (`upward_pitch_deg=5.0`), `depth_optical` (+X phải, +Y xuống, +Z tiến) | `NOT_SPECIFIED` (đã chốt D04-MOUNT: cao `0,50 m`, ngẩng `+5°`) | Đồng bộ extrinsics MJCF `(0,000; 0,000; 0,500) m`, pitch `+5°`, roll `0°`, yaw `0°` trên toàn bộ profile |
| 9 | Minimum & maximum depth range | Min-Z `0,105 m` ở `424×240` (datasheet bảng 4-11); tầm khuyến nghị lý tưởng `0,3–3 m` (tối đa phụ thuộc cảnh, thường cắt `6–10 m`) | `0,105 – 6,0 m` | `0,3 – 6,0 m` | **`0,30 – 6,0 m`** |
| 10 | Depth unit & representation | Z16 `uint16`, đơn vị mặc định `0,001 m` (`1 mm`), độ sâu trục quang học Z | `float32` (m) đã làm tròn về lưới `0,001 m` (`depth_unit_m`), kèm `valid_mask` `bool` | `depth_raw` + `valid_mask` (không ghi cụ thể `float32` vs `uint16`) | `float32` (m) đã làm tròn `0,001 m` + `valid_mask` `bool` |
| 11 | Sampling frequency | Hỗ trợ `6, 15, 30, 60, 90 Hz` (không có mốc phần cứng gốc 20 Hz; 30/60 Hz phổ biến) | Mặc định theo `observation_dt_ns = 50 ms` (`20 Hz`) | `10 Hz` ở lưới dataset Bảng 6.2; không chốt nhịp capture native | **`20 Hz`** (`period_ns = 50_000_000 ns`) ở runtime native; lấy mẫu/đồng bộ `10 Hz` ở 09.06/09.12 |
| 12 | Capture latency | Phơi sáng + đọc cảm biến + ASIC stereo (~16–33 ms tùy FPS/preset, `NOT_VERIFIED` cho rig cụ thể) | `0 ms` (`capture_time_ns` lấy tức thời tại substep) | Không tách capture vs availability (ghi chung *"trễ 40ms"*) | `0 ms` cho render tức thời tại `capture_time_ns` |
| 13 | Availability latency | Truyền USB + pipeline xử lý tới thời điểm policy nhận được (thường ~30–60 ms, `NOT_VERIFIED` trên rig thật) | `0 ms` (`available_time_ns = capture_time_ns`) | **`40 ms`** | **`40 ms`** (`latency_ns = 40_000_000 ns`, `stale_after_ns = 200_000_000 ns`) |
| 14 | Noise distribution | Hỗn hợp sai số lượng tử subpixel + nhiễu disparity gần Gaussian + che khuất stereo + lỗ vùng + nhiễu thời gian (datasheet mục 4) | `d435i_disparity_v1`: Gaussian trên disparity + AR(1) thời gian + chiếu stereo che khuất + cạnh SRU + lỗ khối | Gaussian tăng theo khoảng cách (`σ = k·z²`) | Giữ nguyên `d435i_disparity_v1` (cho $\sigma_Z \approx \frac{\sigma_d}{f_x B} Z^2 \approx 0,00753 \cdot Z^2\text{ m}$ chưa tính thành phần thời gian; đo thực nghiệm `0,00772 m @ 1 m`, `0,03123 m @ 2 m`, `0,12565 m @ 4 m`) |
| 15 | Noise parameters | Phụ thuộc preset firmware, ánh sáng, IR projector và vật liệu (`NOT_VERIFIED` cho rig thật) | `disparity_sigma_px=0,08`, `edge_threshold_px=1,0`, `edge_dropout_probability=0,30`, `edge_mismatch_probability=0,15`, `hole_tile_px=8`, `hole_probability=0,01` | Chỉ ghi dạng `σ = k·z²` (`k` = `NOT_SPECIFIED`) | Giữ nguyên toàn bộ tham số của `d435i.yaml` (chưa fit với rig thật — `NO_SCIENTIFIC_REFERENCE` cho từng hằng số cụ thể) |
| 16 | Dropout rate | Phụ thuộc cảnh, độ tương phản, góc chiếu, bóng stereo (`NOT_VERIFIED` cho rig thật) | Tổ hợp tất định che khuất stereo + `30%` cạnh + `1%` ô lỗ `8×8` + cắt ngưỡng `[0,105; 6,0] m` | `NOT_SPECIFIED` | Giống native nhưng cắt ngưỡng `[0,30; 6,0] m` (đo thực tế T03 trên `corridor_090`: `valid_fraction = 97,52%`, dropout tổng hợp `2,48%`) |
| 17 | Invalid-depth semantics | Quy ước Z16 SDK: `0` là không có phép đo hợp lệ | Giá trị `0.0` (float32) kèm `valid_mask = False` | Kèm `valid_mask` (không ghi giá trị sentinel cụ thể) | Giá trị `0.0` (float32) kèm `valid_mask = False` (không trộn biên khi resample) |
| 18 | Quantization | Subpixel disparity `1/32 px` (chế độ mặc định) + xuất Z16 bước `1 mm` | `disparity_step_px = 0,03125 px` (`1/32`), `depth_unit_m = 0,001 m` | `NOT_SPECIFIED` | Giữ nguyên `1/32 px` và `0,001 m` |
| 19 | Temporal correlation | Datasheet bảng 4-12 định nghĩa temporal noise nhưng không cố định hệ số AR(1) | AR(1) từng pixel: `temporal_sigma_px = 0,02 px`, `temporal_correlation = 0,75` mỗi frame | `NOT_SPECIFIED` | Giữ nguyên `0,02 px` và `ρ = 0,75` (lưu ý: ở `20 Hz` hằng số thời gian khác khi đổi FPS; giả định tổng hợp chưa hiệu chuẩn) |
| 20 | Field-of-view loss sau crop | `0°` (ở ảnh gốc `424×240`) | `0°` (`0%`) | `NOT_SPECIFIED` | **Mất `19,436°` HFOV (`21,60%`, mỗi bên `9,718°`)**, mất `124/424 = 29,25%` bề rộng pixel; mất `0°` VFOV |
| 21 | Rendering latency & throughput | Phụ thuộc phần cứng camera/USB (`NOT_VERIFIED`) | Local 09.04 (20 tick): EGL `54,53 ms/tick` (`18,34 tick/s`); OSMesa `51,25 ms/tick` (`19,51 tick/s`) | `NOT_SPECIFIED` | Local 09.04 (`d435i_lidar_p22` + ORCA, 20 tick): EGL **`30,49 ms/tick`** (`32,80 tick/s`); OSMesa **`29,93 ms/tick`** (`33,41 tick/s`). **Colab: `NOT_MEASURED`** |
| 22 | Dung lượng dữ liệu (mỗi frame & mỗi episode) | Z16 raw `424×240`: `203,52 KB/frame` (`uint16` không mask) | Raw chưa nén (`float32` + `bool`): **`508.800 B` (`496,88 KiB`)/frame**; 1 episode `20 s @ 20 Hz` (`401` frame): `204,03 MB` (1 stream) / `408,06 MB` (measured+clean) | `NOT_SPECIFIED` (ngân sách Drive kế hoạch `5 TB` cho tối đa `10.000` episode ≈ `500 MB`/episode tổng mọi kênh) | Raw chưa nén (`float32` + `bool`): **`102.400 B` (`100,00 KiB`)/frame** (nhỏ hơn `4,97×`). Giả định `20 s`: `@20 Hz` (`401` frame) = `41,06 MB` (1 stream) / `82,12 MB` (2 stream); `@10 Hz` (`201` frame) = `20,58 MB` (1 stream `float32+bool`) hoặc `12,35 MB` (1 stream `uint16+bool`). **Dung lượng sau nén NPZ/Zarr thực tế: `NOT_MEASURED`** |

### Phân tích chi tiết cơ chế `center_crop_nearest`

- **Cách crop và resize được thực hiện ([depth_config.py](../../src/narrow_nav/simulation/depth_config.py#L55-L117)):**
  1. Từ ảnh native `424 × 240` (tỷ lệ `424/240 = 1,7667`), tính tỷ lệ khung hình đích `160/128 = 1,2500`.
  2. Giữ trọn chiều cao `crop_h = 240`, tính chiều rộng cắt tâm bảo toàn tỷ lệ vuông: `crop_w = round(240 × 1,25) = 300 px`.
  3. Cắt đối xứng hai rìa trái/phải: `crop_x0 = (424 - 300) // 2 = 62` (bỏ cột `0..61` bên trái và cột `362..423` bên phải), giữ `crop_y0 = 0`.
  4. Tỷ lệ thu nhỏ đồng đều theo cả hai trục: `scale_x = 160 / 300 = 8/15 ≈ 0,533333`, `scale_y = 128 / 240 = 8/15 ≈ 0,533333`.
  5. Lấy mẫu pixel gần nhất tại tâm từng pixel đích (`floor((idx + 0,5) / scale)`), sao chép đồng bộ cả `depth_m` và `valid_mask`, tuyệt đối không nội suy song tuyến (tránh tạo *flying pixels* giữa người tiền cảnh và tường hậu cảnh hoặc trộn giá trị `0.0` invalid vào pixel hợp lệ).
- **Cách cập nhật camera intrinsics (`transform_calibration`):**
  - $f_x' = f_x \cdot s_x = 212,114548 \times \frac{8}{15} = 113,127759\text{ px}$
  - $f_y' = f_y \cdot s_y = 212,114548 \times \frac{8}{15} = 113,127759\text{ px}$ (bảo toàn pixel vuông $f_x' = f_y'$)
  - $c_x' = (c_x - \text{crop\_x0} + 0,5) \cdot s_x - 0,5 = (211,713150 - 62 + 0,5) \times \frac{8}{15} - 0,5 = 79,613680\text{ px}$
  - $c_y' = (c_y - \text{crop\_y0} + 0,5) \cdot s_y - 0,5 = (117,930092 + 0,5) \times \frac{8}{15} - 0,5 = 62,662716\text{ px}$
  - Baseline stereo $B = 0,0501048\text{ m}$ giữ nguyên.
- **Vùng quan sát bị mất và nguyên nhân HFOV còn ~70,53°:**
  - Nguyên nhân duy nhất là chênh lệch tỷ lệ khung hình giữa nguồn D435i (`16:9`, tỷ lệ `1,767`) và tensor mục tiêu Bảng 6.2 (`160×128`, tỷ lệ `5:4 = 1,250`) khi buộc giữ pixel vuông (`fx' = fy'`) và giữ nguyên VFOV (`59,00°`).
  - Mất `124 / 424 = 29,25%` chiều ngang ảnh gốc → HFOV giảm từ `89,97°` xuống `70,53°` (mất `19,44°`, tương đương `9,72°` mỗi rìa trái/phải):
    - Tại khoảng cách `Z = 1,0 m`: nửa bề rộng quan sát giảm từ `0,999 m` xuống `0,707 m` (mất `0,292 m` mỗi bên; tổng bề rộng quét giảm từ `1,999 m` xuống `1,414 m`).
    - Tại khoảng cách `Z = 2,0 m`: nửa bề rộng quan sát giảm từ `1,999 m` xuống `1,414 m` (mất `0,585 m` mỗi bên; tổng bề rộng giảm từ `3,998 m` xuống `2,829 m`).
    - Tại khoảng cách `Z = 3,0 m`: nửa bề rộng quan sát giảm từ `2,998 m` xuống `2,121 m` (mất `0,877 m` mỗi bên; tổng bề rộng giảm từ `5,997 m` xuống `4,243 m`).
- **Ảnh hưởng tới quan sát người ở rìa ảnh, visibility và trajectory prediction:**
  - Trong các kịch bản **góc khuất (`bc_blind_corner`)** và **giao lộ (`in_intersection`)**, người đi bộ xuất hiện từ góc `±35°` đến `±45°` sẽ rơi vào vùng mù của Depth `70,53°` sớm hơn/muộn hơn so với D435i gốc `~90°` (ví dụ ở `Z = 1,5 m`, một người ở lệch ngang `1,15 m` vẫn nằm trong ảnh `424×240` nhưng đã ra ngoài ảnh `128×160`).
  - Depth vẫn luôn đi cùng LiDAR 360° (P2.2), nên người ngoài HFOV `70,53°` vẫn được LiDAR phát hiện, nhưng **thiếu tín hiệu chiều cao/hình khối từ Depth** ở rìa `35°–45°`.
  - Mức độ ảnh hưởng định lượng lên độ chính xác tracker (09.06), ADE/FDE (M1) và BEV IoU (M2): **`NOT_MEASURED`**.

8. **Sai khác:**
   - **(a)** Mâu thuẫn tỷ lệ khung hình giữa nguồn D435i (`424×240`, 16:9) và đặc tả tensor (`128×160`, 5:4) không được nêu phương pháp chuyển đổi trong DOCX.
   - **(b)** Đặc tả ghi nhiễu Gaussian `σ = k·z²` không chốt hằng số `k` hay các thành phần che khuất/lỗ/nhiễu thời gian; code dùng mô hình `d435i_disparity_v1` có thêm cạnh/lỗ/AR(1) chưa fit trên rig thật.
   - **(c)** Nhịp capture native `20 Hz` (do `control_dt = 50 ms`) khác mốc phần cứng thật D435i (`15/30/60 Hz`) và khác lưới dataset `10 Hz`.
   - **(d)** Chưa quyết định có bổ sung RGB hay không (DOCX ghi *"RealSense D435i / Depth Anything V2"* nhưng P2.2 STT 1 chỉ yêu cầu `depth_raw` và `valid_mask`).
9. **Nguyên nhân:**
   - Chọn `center_crop_nearest` ở TASK 09.04 nhằm thỏa mãn đồng thời 3 điều kiện kỹ thuật: khớp chặt shape `[128, 160]` của Bảng 6.2, bảo toàn hình học pinhole pixel vuông (`fx' = fy'`) phục vụ chiếu điểm 3D/BEV ở TASK 09.06, và tránh *flying pixels* do nội suy biên độ sâu.
10. **Kết quả kiểm thử:**
    - **TASK 09.04 (`T01`–`T04`, `T07`–`T09`)** trên `center_crop_nearest` — **PASS**:
      - `T01` ([t01_depth_shape_intrinsics.json](../../runs/task_09_04_local/evidence/t01_depth_shape_intrinsics.json)): shape `[128, 160]`, `fx'=fy'=113,1278 px`, `cx'=79,6137 px`, `cy'=62,6627 px`, trễ `40 ms`, bảo toàn legacy `[240, 424]`.
      - `T02` ([t02_known_plane_z.json](../../runs/task_09_04_local/evidence/t02_known_plane_z.json)): tường phẳng tại `Z = 2,000 m` đo `2,00000024 m` (sai số `2,38e-7 m`); cắt `< 0,30 m` về `0.0` / `False`.
      - `T03` ([t03_occlusion_mask.json](../../runs/task_09_04_local/evidence/t03_occlusion_mask.json)): người tiền cảnh `min_clean_z = 1,827 m`, `valid_fraction = 97,52%`, toàn bộ invalid bằng `0.0`.
      - `T04` ([t04_noise_statistics.json](../../runs/task_09_04_local/evidence/t04_noise_statistics.json)): RMS tăng đúng quy luật `z²`: `0,00772 m` (`1 m`) → `0,03123 m` (`2 m`, `4,04×`) → `0,12565 m` (`4 m`, `16,27×`).
      - `T08` ([t08_latency_stale_contract.json](../../runs/task_09_04_local/evidence/t08_latency_stale_contract.json)): xác nhận hàng đợi nhân quả `40 ms` (`t=0` → `missing`, `t=50 ms` → `valid` mẫu `index=0`).
      - `T09` ([throughput_benchmark.json](../../runs/task_09_04_local/throughput_benchmark.json)): Local EGL `32,80 tick/s` (`30,49 ms/tick`), OSMesa `33,41 tick/s` (`29,93 ms/tick`).
    - **Các phương án thay thế khác (`stretch`, `letterbox`, `save native 424×240`):** **`NOT_MEASURED`** (chưa cài đặt hoặc benchmark).
11. **Căn cứ khoa học:**
    - **Intel RealSense D400 Series Datasheet (April 2022)** (mục 4, bảng 4-11, 4-12): cấu trúc active IR stereo, Min-Z `0,105 m` tại `424×240`, cơ chế lượng tử disparity `1/32 px`, sai số tỷ lệ `Z²`.
    - **Bản xuất hiệu chuẩn D435i thật** (`rs-enumerate-devices -c`, firmware `5.12.14.50`, [realsense-ros #2788](https://github.com/realsenseai/realsense-ros/issues/2788)).
    - **SRU Depth Pretraining (Phụ lục B)** ([doi:10.1177/02783649251401926](https://journals.sagepub.com/doi/10.1177/02783649251401926)): nguồn cảm hứng cho nhiễu cạnh/lỗ tổng hợp; tuy nhiên các hằng số cụ thể (`edge_dropout=0,30`, `hole_probability=0,01`, `disparity_sigma=0,08 px`, `temporal_rho=0,75`) là tham số giả định khởi tạo, chưa hiệu chuẩn trên rig thực (`NO_SCIENTIFIC_REFERENCE` cho mức fit với phần cứng dự án).
12. **Ảnh hưởng:**
    - **Chất lượng dữ liệu & lưu trữ:** Giảm `4,97×` dung lượng raw so với `424×240` (`41 MB` vs `204 MB` mỗi episode 20 s @ 20 Hz cho 1 stream `float32+bool`).
    - **World Model & Tracker (09.06):** Nếu mất `19,4°` HFOV, tracker kết hợp Depth+LiDAR ở rìa `±35°..45°` sẽ chỉ có LiDAR; ngược lại nếu dùng ảnh méo tỷ lệ (anisotropic stretch), phép chiếu 3D hoặc CNN/ViT không cân bằng hình học phải đọc riêng `fx' ≠ fy'`.
    - **Sim-to-Real:** Robot thật phải áp dụng **cùng chính xác phép crop/resize** như dataset để tránh domain shift hình học.
13. **Các phương án hiện có:**
    - **Phương án A — `center_crop_nearest` (`300×240 → 160×128`, HFOV `70,53°`, pixel vuông `fx'=fy'=113,13 px`) [provisional của lượt đo cũ]:**
      - *Ưu điểm:* Khớp `[128, 160]`, pixel vuông chuẩn pinhole, không *flying pixels*, không pixel đệm chết, đã có đầy đủ test T01–T04/T08–T09.
      - *Hạn chế:* Mất `19,44°` HFOV (`29,25%` cột biên).
    - **Phương án B — Anisotropic nearest resize (`424×240 → 160×128`, giữ trọn HFOV `89,97°`, `fx'=80,04 px`, `fy'=113,13 px`):**
      - *Ưu điểm:* Giữ 100% HFOV `~90°` ở rìa góc khuất/giao lộ; khớp `[128, 160]`; không có pixel đệm chết.
      - *Hạn chế:* Méo tỷ lệ hình học `1,413×` (vật thể và người bị nén ngang); mọi lớp chiếu 3D/BEV và backbone phải hỗ trợ `fx' ≠ fy'`. **Chưa kiểm thử (`NOT_MEASURED`)**.
    - **Phương án C — Letterbox nearest (`424×240 → 160×91` + đệm 37 hàng `0.0`/`valid_mask=False` lên `160×128`, giữ trọn HFOV `89,97°` và pixel vuông `fx'=fy'=80,04 px`):**
      - *Ưu điểm:* Vừa giữ 100% HFOV `~90°` vừa giữ pixel vuông `fx' = fy'`.
      - *Hạn chế:* Lãng phí `37/128 = 28,91%` hàng ảnh là pixel đệm chết (`invalid`); giảm phân giải góc dọc từ `113,13 px` xuống `80,04 px`. **Chưa kiểm thử (`NOT_MEASURED`)**.
    - **Phương án D — Render trực tiếp ở tỷ lệ 5:4 hoặc lưu `424×240` (`uint16` nén) trên đĩa và áp `crop/stretch/letterbox` ở tầng DataLoader:**
      - *Ưu điểm:* Không mất dữ liệu rìa vĩnh viễn trong raw dataset; cho phép thử ablation Phương án A/B/C ở TASK 09.12 mà không phải chạy lại MuJoCo.
      - *Hạn chế:* Tăng dung lượng lưu trữ đĩa (ước tính raw `uint16+bool` `424×240` tại `10 Hz` 20 s là `61,36 MB`/episode cho 1 stream trước nén, lớn hơn `4,97×` so với `128×160`; dung lượng nén thực tế `NOT_MEASURED`).
14. **Nội dung researcher cần quyết định:**
    1. Chốt phương án chuyển đổi phân giải sang `[128, 160]`: **Phương án A (`center_crop_nearest`, HFOV `70,53°`)**, **Phương án B (`anisotropic_nearest`, HFOV `89,97°`, méo `1,41×`)**, **Phương án C (`letterbox_nearest`, HFOV `89,97°`, `28,9%` hàng đệm)**, hay **Phương án D (lưu raw `424×240` và chuyển đổi ở loader)**.
    2. Xác nhận liệu mức nhiễu `d435i_disparity_v1` hiện tại (`disparity_sigma_px=0,08`, `edge_dropout=0,30`, `hole=0,01`, `temporal_sigma=0,02`, `ρ=0,75`) đã chấp nhận cho production simulation hay yêu cầu hiệu chuẩn theo dữ liệu đo từ camera D435i thực tế trước khi thu.
    3. Xác nhận định dạng lưu trữ shard ưu tiên (`float32` vs `uint16` mm) và có giữ hay không giữ stream `clean_depth` trên tập production (tác động `2×` dung lượng).
    4. D04-VGA đã chốt RGB và Depth cùng `640×480`. Profile VGA ghi cặp ảnh cùng mốc chụp với hai bộ nội chuẩn và ngoại chuẩn RGB → Depth.
15. **Mức độ ảnh hưởng:**
    - Không chặn TASK 09.05 và triển khai khung cơ bản của 09.06–09.10 (có thể chạy trên profile provisional hiện hành).
    - **Chặn trực tiếp hiệu chuẩn visibility đa cảm biến cuối cùng (TASK 09.06)**, **đóng gói shard/dung lượng (TASK 09.11)** và **production collection (TASK 09.13–09.14)**.
16. **Trạng thái:** `PENDING_RESEARCHER_DECISION`

---

## Cảm biến clean và dead-reckoning

**Quyết định researcher ngày 2026-12-04.** Toàn bộ cảm biến trong MuJoCo thu clean. RGB–Depth nối tiếp D04-CLEAN. LiDAR C1M1 giữ dải đo và che khuất cơ khí nhưng bỏ nhiễu Gaussian và dropout tổng hợp. IMU đọc specific force và gyro native, encoder đọc trực tiếp vận tốc joint và bỏ hệ số báo dư `2–5%`, jitter và nhiễu trắng. Mô hình nhiễu chỉ dùng ngoại tuyến trên bản sao nếu pipeline train yêu cầu. Phân bố nhiễu khi train phải ghi trong manifest huấn luyện.

**Baseline D17.** Giữ dead-reckoning từ encoder và gyro native. LiDAR tiếp tục cấp local costmap, tracker và kiểm tra an toàn. Scan-matching/AMCL sẽ là biến thể định vị riêng nếu nghiên cứu cần. EKF giữ covariance của estimator và không dùng pose GT để hiệu chỉnh. Sai khác động học và tiếp xúc thật của MuJoCo vẫn có thể làm odometry lệch dần.

Số liệu cũ của 09.07 về đoạn `7,5–10 m` (IN/BC/OT/MG) và khoảng dư `0,33–0,44 m` thuộc cấu hình có hệ số báo dư encoder tổng hợp. Ngưỡng `0,30 m` cũng thuộc lượt đánh giá đó. D03 hiện quy định ngưỡng P5 theo đường kính footprint `0,33154018 m`. Cần đo lại kết quả đến đích MPPI trên các fixture tương ứng với dữ liệu clean. [Kết quả lịch sử TASK 09.07](../reports/dataset/TASK_09_07_REPORT.md) · [Cấu hình D03/P5](../../configs/evaluation/p5_protocol_v1.yaml)

## D05 — LiDAR Simulation Profile

**Hiện trạng.** D05 dùng SLAMTEC RPLIDAR C1M1 với `500` tia ở `10 Hz`, bước `0,72°`, dải `0,05–8,0 m` và bốn vùng mù cơ khí. Runtime chụp cùng một pose mỗi scan, trễ `0 ms` và tuổi tối đa `250 ms`. Tham số Gaussian `σ = 0,015 m` và Bernoulli `1,5%` thuộc cấu hình lịch sử hoặc augmentation ngoại tuyến, theo [quyết định clean](#cảm-biến-clean-và-dead-reckoning). [Thiết kế runtime](../architecture/05_MUJOCO_RUNTIME.md#lidar-2d-rplidar-c1m1)

1. **Decision ID:** `D05` — Liên quan **TASK 09.00**, **TASK 09.04**, **TASK 09.06** (tracking/visibility/costmap), **TASK 09.07** (MPPI baseline) và **TASK 09.13** (chốt profile production).
2. **Vị trí trong đặc tả:**
   - **Trang 7, Bảng P2.2, STT 2 (`obs_lidar`)** (`[TBL#51.R4]`).
   - **Trang 6, Bảng P2.1, STT 12 (`sensor_clean_reference.lidar`)** (`[TBL#43.R12]`).
   - **Trang 13, Bảng 6.2** (`[TBL#62.R3]`): đầu vào *"Lịch sử LiDAR | `[21, 360]`"*.
3. **Yêu cầu ban đầu:**
   - Trích nguyên văn Bảng P2.2 STT 2 (`[TBL#51.R4]`): *"Gồm: `lidar_ranges`, `valid_mask`. Mảng khoảng cách `[360]` (quét `360°`, `1°/tia`), tầm `0.15-12m`, nhiễu `±2cm`, ngẫu nhiên mất `1-2%` tia. MuJoCo 2D raycasting + nhiễu X3 | Đầu vào Encoder không gian; tính Khoảng cách vật cản (`CDmin`) và tìm quạt không gian mở (Sector Open-Space). LiDAR Valid Ratio, Noise QA, WM input | Mô phỏng RPLiDAR A2; kế thừa cơ chế trích xuất quạt mở của SOAR-RL."*
4. **Triển khai hiện tại:**
   - Triển khai tại [lidar_config.py](../../src/narrow_nav/simulation/lidar_config.py), [lidar_noise.py](../../src/narrow_nav/simulation/lidar_noise.py) và [lidar_sensor.py](../../src/narrow_nav/simulation/mujoco/lidar_sensor.py) với cấu hình [configs/sensors/d435i_lidar_p22.yaml](../../configs/sensors/d435i_lidar_p22.yaml).
   - `Lidar2DCapture` thực hiện raycasting phẳng đồng thời 500 tia (`0,72°/tia`) bằng `mujoco.mj_multiRay` đặt tại site `robot/base_scan_origin` (`x = +0,070 m` — cách đầu xe `5,0 cm`, `y = 0`, `z = +0,200 m` so với sàn `base_footprint`), luôn loại trừ thân vỏ `base_scan` của chính scanner (`bodyexclude = base_scan`), bật Group 2 (`exclude_robot_self_geoms = false`) để 4 trụ đỡ camera Ø4 mm (`x = ±0,010 m, y = ±0,085 m`) chắn tia thật, và mask các tia bị chắn thành vùng mù (`range = 0.0, valid_mask = False`) khi `mask_robot_self_hits = true`.
   - Mô hình ngoại tuyến `LidarNoiseModel` (`PCG64`) kiểm dải `[0,05; 8,0] m` trước và sau khi cộng nhiễu Gaussian độc lập `N(0; 0,015²)` m, đánh rớt tia độc lập Bernoulli xác suất `0,015`, và đặt toàn bộ tia không hợp lệ về `0.0` kèm `valid_mask = False`.
5. **Thông số trong đặc tả:** Mảng `[360]` (`[21, 360]` ở Bảng 6.2 `10 Hz`), quét `360°`, `1°/tia`, tầm `0,15–12 m`, nhiễu `±2 cm`, mất tia ngẫu nhiên `1–2%`, có `valid_mask`; cột 3 ghi *"nhiễu X3"*, cột 5 ghi *"Mô phỏng RPLiDAR A2"*; quy ước góc 0°, thứ tự tia, frame, độ cao gắn, phân bố/độ lệch chuẩn nhiễu, scan timing và độ trễ là `NOT_SPECIFIED`.
6. **Thông số hiện hành trong YAML:** `angle_min_rad = 0`, `angle_increment_rad = 0,012566370614359173`, thứ tự góc ngược chiều kim đồng hồ. Các tia chính có chỉ số `0/125/250/375`. `range_resolution_m = 0,015` là thông số tham chiếu. Mô hình giữ khoảng cách dạng số thực. [Cấu hình P2.2](../../configs/sensors/d435i_lidar_p22.yaml)
7. **Profile thử nghiệm trước D05:** `pbl6_p2_2_provisional_2d_lidar_sim_profile` dùng `360` tia, `0,15–12,0 m`, `σ = 0,01 m` và loại geom robot bằng `exclude_robot_self_geoms = true`.

### Bảng đối chiếu đầy đủ 20 thông số LiDAR (Đặc tả · YDLIDAR X3 · RPLIDAR A2 · Provisional)

Bảng đối chiếu, số đo và các phương án dưới đây ghi lại giai đoạn trước quyết định C1M1. Xem phần hiện trạng D05 ở trên cho cấu hình đang dùng.

| # | Thông số | Đặc tả PBL6 (DOCX) | YDLIDAR X3 (thiết bị nêu ở cột 3 DOCX) | RPLIDAR A2 (thiết bị nêu ở cột 5 DOCX) | Cấu hình mô phỏng provisional (`lidar_2d_p22`) |
| --- | --- | --- | --- | --- | --- |
| 1 | Sensor model | Mâu thuẫn nội bộ: cột 3 ghi *"nhiễu X3"*, cột 5 ghi *"Mô phỏng RPLiDAR A2"* | YDLIDAR X3 (triangulation 2D) — được dẫn trong tài liệu runtime ở thời điểm audit | RPLIDAR A2 (triangulation 2D) — không có datasheet lưu trong repo | `pbl6_p2_2_provisional_2d_lidar_sim_profile` (`lidar_2d_raycast_v1`) |
| 2 | Minimum range | `0,15 m` | `NOT_VERIFIED` (không có bản datasheet kiểm chứng cục bộ trong repo) | `NOT_VERIFIED` (không có bản datasheet kiểm chứng cục bộ trong repo) | **`0,15 m`** (theo PBL6) |
| 3 | Maximum range | `12 m` | Tài liệu repo ghi chú tầm danh định `~8 m` (`NOT_VERIFIED` theo độ phản xạ bề mặt) | Tài liệu repo ghi chú tầm danh định `~12 m` (`NOT_VERIFIED` theo biến thể A2M8/A2M12 & độ phản xạ) | **`12,0 m`** (theo PBL6) |
| 4 | Number of rays | `360` | `NOT_VERIFIED` (thay đổi theo tốc độ quay motor & sample rate) | `NOT_VERIFIED` (thay đổi theo tốc độ quay motor & sample rate) | **`360`** tia cố định |
| 5 | Angular resolution | `1°/tia` | `NOT_VERIFIED` | `NOT_VERIFIED` | **`1,0°/tia`** (`0,017453292519943295 rad`) |
| 6 | Scan angle | `360°` | `360°`, chịu che khuất theo cấu hình gá lắp | `360°`, chịu che khuất theo cấu hình gá lắp | `360°` với 360 tia và loại geom robot |
| 7 | Scan frequency | `NOT_SPECIFIED` ở P2.2 STT 2 (`10 Hz` ở lưới dataset Bảng 6.2) | `NOT_VERIFIED` (thường dải 5–8 Hz) | `NOT_VERIFIED` (thường dải 5–15 Hz, mặc định 10 Hz) | **`10 Hz`** (`period_ns = 100_000_000 ns`) |
| 8 | Zero-angle convention | `NOT_SPECIFIED` | Phụ thuộc hướng lắp cơ khí & ROS driver (`NOT_VERIFIED`) | Phụ thuộc hướng lắp cơ khí & ROS driver (`NOT_VERIFIED`) | **`0 rad` = trục `+X` tiến** của `base_scan` (`angle_min_rad = 0,0`) |
| 9 | Ray ordering | `NOT_SPECIFIED` | Phụ thuộc driver (`NOT_VERIFIED`) | Phụ thuộc driver (`NOT_VERIFIED`) | **Ngược chiều kim đồng hồ (CCW)** theo quy tắc tay phải (`+Z` lên): tia `0` = `+X` (`0°`), tia `90` = `+Y` trái (`90°`), tia `180` = `-X` sau (`180°`), tia `270` = `-Y` phải (`270°`) |
| 10 | Sensor frame | `NOT_SPECIFIED` | `base_scan` / `laser_frame` theo URDF robot | `base_scan` / `laser_frame` theo URDF robot | `base_scan` tại `robot/base_scan_origin` (`x = +0,065 m`, `y = 0`) |
| 11 | Mounting height | `NOT_SPECIFIED` | Cấu hình MJCF repo `0,20 m` (chiều cao chân người) | Cấu hình MJCF repo `0,20 m` | **`0,20 m`** so với mặt sàn (`robots.lidar_height_m = 0.20`) |
| 12 | Range accuracy | Ghi chung *"nhiễu ±2cm"* (không tách accuracy hệ thống vs precision ngẫu nhiên) | `NOT_VERIFIED` (datasheet triangulation thường quy định sai số tương đối theo % khoảng cách ở tầm xa, ví dụ 1–2% hoặc 2–3 cm) | `NOT_VERIFIED` (datasheet thường quy định sai số tăng theo khoảng cách) | **Không mô hình hóa bias hệ thống** (chỉ cộng nhiễu ngẫu nhiên không chệch; khoảng cách thực ở `0,45 m` đo `0,450000 m`) |
| 13 | Range precision | `NOT_SPECIFIED` (gộp chung trong cụm *"±2cm"*) | `NOT_VERIFIED` | `NOT_VERIFIED` | **`σ = 0,01 m`** không đổi theo khoảng cách (`provisional`, `NO_SCIENTIFIC_REFERENCE`) |
| 14 | Noise distribution | `NOT_SPECIFIED` | `NOT_VERIFIED` (thực tế triangulation có phương sai tăng theo `r²` và lệch theo góc tới/vật liệu) | `NOT_VERIFIED` | **Gaussian cộng tính độc lập theo tia** `N(0, σ²)` (giả định mô phỏng) |
| 15 | Noise mean | `NOT_SPECIFIED` | `NOT_VERIFIED` | `NOT_VERIFIED` | **`0,0 m`** (không có sai số hệ thống) |
| 16 | Noise standard deviation | `NOT_SPECIFIED` (DOCX chỉ ghi *"±2cm"*, không nêu `σ`) | `NOT_VERIFIED` | `NOT_VERIFIED` | **`0,01 m`** (giả định mô phỏng provisional — **xem cảnh báo căn cứ bên dưới**) |
| 17 | Dropout probability | `1–2%` ngẫu nhiên | `NOT_VERIFIED` (thực tế phụ thuộc màu tối, bề mặt gương/kính, góc tới nông và tầm xa) | `NOT_VERIFIED` | **`0,015` (`1,5%`)** Bernoulli độc lập theo tia (điểm giữa khoảng `1–2%`, giả định mô phỏng) |
| 18 | Invalid range representation | Kèm `valid_mask` (không ghi giá trị sentinel cụ thể; ROS `LaserScan` thường dùng `inf`/`nan`) | Driver ROS thường xuất `inf` hoặc `0.0` (`NOT_VERIFIED`) | Driver ROS thường xuất `inf` hoặc `0.0` (`NOT_VERIFIED`) | **`0.0` (`float32`) kèm `valid_mask = False`** (thống nhất quy ước với Depth) |
| 19 | Scan timing model | `NOT_SPECIFIED` | Quét xoay cơ khí liên tục (mỗi tia có timestamp lệch trong chu kỳ `100 ms`, gây motion skew khi robot quay/chạy nhanh) | Quét xoay cơ khí liên tục (có motion skew trong 1 vòng quét) | **Tức thời đồng loạt (instantaneous snapshot)** cho cả 360 tia tại `capture_time_ns` (không mô phỏng motion skew) |
| 20 | Measurement latency | `NOT_SPECIFIED` | Thời gian 1 vòng quét + truyền serial/USB (`NOT_VERIFIED`) | Thời gian 1 vòng quét + truyền serial/USB (`NOT_VERIFIED`) | **`0 ms`** (`latency_ns = 0`, `stale_after_ns = 250_000_000 ns`) |

### Phân tách minh bạch nguồn gốc các giá trị provisional (Datasheet vs Thực nghiệm vs Paper vs Giả định mô phỏng)

- **`Range: 0,15–12,0 m`:**
  - *Nguồn:* Lấy trực tiếp từ yêu cầu văn bản PBL6 P2.2 STT 2 (`0.15-12m`).
  - *Lưu ý đối chiếu thiết bị:* `12 m` gần với dải thường nêu của RPLIDAR A2 nhưng vượt quá tầm danh định thường nêu `8 m` của YDLIDAR X3 (trong khi vỏ LiDAR ở `robot.xml` được mô tả theo X3). **Đo thực nghiệm trên phần cứng dự án: `NOT_MEASURED`; datasheet kiểm chứng cục bộ trong repo: `NOT_VERIFIED`.**
- **`Gaussian noise σ = 0,01 m`:**
  - *Nguồn:* **Giả định mô phỏng provisional thuần túy (`NO_SCIENTIFIC_REFERENCE`)**.
  - *Lưu ý khoa học bắt buộc:* Đặc tả PBL6 chỉ ghi *"nhiễu ±2cm"* mà không định nghĩa phân bố xác suất, mức tin cậy (1σ, 2σ, 3σ hay sai số cực đại), hay sự phụ thuộc vào khoảng cách. Việc TASK 09.04 chọn `σ = 0,01 m` chỉ là quy ước thuận tiện kỹ thuật theo dạng `2σ = 2 cm` (~95,4% mẫu rơi vào `±2 cm`), **KHÔNG phải suy diễn khoa học được chứng minh từ datasheet hay đo thực nghiệm**. Với cảm biến LiDAR triangulation (như X3/A2), nhiễu thực tế không hằng số mà thường tăng theo bình phương khoảng cách (`σ(r) ∝ r²`) và kèm bias theo bề mặt.
- **`Dropout = 1,5%`:**
  - *Nguồn:* **Giả định mô phỏng provisional** lấy điểm giữa của dải `1–2%` ghi trong PBL6 P2.2 STT 2, mô hình hóa bằng phân bố Bernoulli độc lập giữa các tia (`NO_SCIENTIFIC_REFERENCE` cho mô hình mất tia vật lý theo vật liệu hay góc tới).
- **Trích dẫn paper trong DOCX:** SOAR-RL được dẫn trong cột 5 để tham khảo cơ chế trích xuất quạt không gian mở (*Sector Open-Space*), **không phải** nguồn định nghĩa mô hình nhiễu `σ = 0,01 m` hay dropout `1,5%`.

8. **Sai khác:**
   - **(a) Mâu thuẫn tên thiết bị trong chính DOCX:** Cột 3 ghi *"nhiễu X3"* (YDLIDAR X3), cột 5 ghi *"Mô phỏng RPLiDAR A2"*.
   - **(b) Không rõ định nghĩa thống kê của *"±2cm"*:** Code tạm ánh xạ sang Gaussian bất biến khoảng cách `σ = 0,01 m` không có bằng chứng datasheet/thực nghiệm.
   - **(c) Thiếu hiệu ứng vật lý thiết bị thật:** Không mô phỏng (i) motion skew do quét xoay cơ khí, (ii) độ trễ truyền gói `> 0 ms`, (iii) sai số tăng theo khoảng cách của LiDAR triangulation, và (iv) góc mù `±4,4°` phía sau `180°` do trụ camera.
9. **Nguyên nhân:**
   - Bản thảo PBL6 kế thừa văn bản từ hai thiết bị tham khảo khác nhau (X3 gắn trên robot mô phỏng hiện có và A2 trong văn bản mô tả).
   - Trong TASK 09.04, mô hình Gaussian đẳng hướng + Bernoulli độc lập + snapshot tức thời được triển khai nhằm tạo đường ống chuẩn hóa, tái lập theo seed và nhanh cho vòng điều khiển, đồng thời tách rõ `hardware_reference = "pbl6_p2_2_provisional_2d_lidar_sim_profile"` để tránh ngộ nhận với phần cứng thật.
10. **Kết quả kiểm thử:**
    - **TASK 09.04 (`T04`–`T09`)** — **PASS**:
      - `T04` ([t04_noise_statistics.json](../../runs/task_09_04_local/evidence/t04_noise_statistics.json)): 500 lượt (180.000 tia) cho `σ_empirical = 0,00999 m` (cấu hình `0,010 m`) và `dropout_empirical = 1,497%` (cấu hình `1,5%`).
      - `T05` ([t05_lidar_angle_range.json](../../runs/task_09_04_local/evidence/t05_lidar_angle_range.json)): ở `yaw=0°`, tia 90°/270° đo đúng `0,450 m`, tia 180° đo `2,065 m`, tia 0° (`> 12 m`) trả `0.0`/`False`; ở `yaw=+90°`, tia 0° = `0,385 m`, tia 90° = `2,000 m`, tia 180° = `0,515 m` (khớp chính xác offset `x=+0,065 m` của `base_scan_origin`).
      - `T06` ([t06_dynamic_person_ray_hit.json](../../runs/task_09_04_local/evidence/t06_dynamic_person_ray_hit.json)): tia 0° bắn trúng hình trụ người ORCA đang tiến gần, giảm từ `3,685 m` xuống `3,460002 m` (lý thuyết `3,459997 m`, sai số `5 µm`).
      - `T08` ([t08_latency_stale_contract.json](../../runs/task_09_04_local/evidence/t08_latency_stale_contract.json)): kiểm chứng chuyển trạng thái `stale` (`sample_expired`) và phục hồi `valid`.
    - **Giới hạn kiểm thử:** Chưa đối chiếu với bản ghi quét LiDAR thật từ X3 hoặc A2 (`NOT_MEASURED`); chưa đánh giá tác động của motion skew hoặc vùng mù trụ camera lên tracking/MPPI (`NOT_MEASURED`).
11. **Căn cứ khoa học:**
    - Tài liệu runtime tại thời điểm audit dẫn liên kết datasheet YDLIDAR X3 nhưng tệp PDF ngoài không được lưu/trích bảng thông số trong repo (`NOT_VERIFIED`).
    - Mô hình `σ = 0,01 m` và `dropout = 1,5%` hiện tại: **`NO_SCIENTIFIC_REFERENCE`** (chỉ là tham số mô phỏng provisional bám khoảng số trong PBL6).
12. **Ảnh hưởng:**
    - **Chất lượng dữ liệu & Sim-to-Real:** Nếu robot thật dùng YDLIDAR X3 (tầm 8 m, sai số tăng ở tầm xa, có vùng mù trụ camera `180°`, có motion skew) mà dataset huấn luyện với LiDAR 12 m không vùng mù và nhiễu hằng `1 cm`, chính sách/WM có thể đánh giá sai khoảng trống ở `8–12 m` hoặc phản ứng kém với chướng ngại phía sau/nhiễu tầm xa.
    - **World Model & MPPI:** LiDAR là nguồn chính phát hiện người ngoài HFOV Depth (`±35°..180°`); độ trễ (0 ms vs 50–100 ms thật) và vùng mù trụ camera ảnh hưởng trực tiếp tới local costmap và tracker ở TASK 09.06–09.07.
13. **Các phương án hiện có:**
    - **Phương án A — Giữ profile mô phỏng PBL6 chuẩn hóa (`0,15–12 m`, `360` tia, `10 Hz`, `σ=0,01 m`, dropout `1,5%`, `latency=0 ms`, không vùng mù trụ camera) [profile thử nghiệm trước D05]:**
      - *Ưu điểm:* Khớp trực tiếp các con số ghi trong bảng P2.2 PBL6; nhanh, sạch, đã kiểm định T04–T09; dễ tái lập.
      - *Hạn chế:* Không phản ánh đúng giới hạn tầm `8 m` của X3, góc mù trụ camera `180°`, trễ truyền hay nhiễu phụ thuộc khoảng cách của thiết bị thật.
    - **Phương án B — Khóa theo phần cứng mục tiêu cụ thể (ví dụ YDLIDAR X3 `0,12–8 m` hoặc RPLIDAR A2 `0,15–12 m`) sau khi kiểm chứng datasheet gốc + đo thực nghiệm:**
      - *Ưu điểm:* Giảm khoảng cách Sim-to-Real; thông số có nguồn gốc truy xuất được.
      - *Hạn chế:* Cần researcher chọn rõ 1 thiết bị mục tiêu (X3 hay A2), cung cấp datasheet chuẩn/số đo thực nghiệm và xác nhận có bật mô phỏng góc mù trụ camera (`~±4,4°` quanh `180°`) và `latency_ns > 0` hay không. **Chưa đo kiểm (`NOT_MEASURED`)**.
    - **Phương án C — Giữ profile A làm tập baseline mô phỏng sạch và bật Domain Randomization (phạm vi `σ`, dropout, range max, góc mù) khi huấn luyện WM:**
      - *Ưu điểm:* Tận dụng tốt tốc độ mô phỏng đồng thời tăng sức bền Sim-to-Real.
      - *Hạn chế:* Cần researcher phê duyệt dải randomization và quy ước đánh giá trên tập cố định.
14. **Nội dung researcher cần quyết định:**
    1. Chốt thiết bị tham chiếu chính thức cho dự án: **YDLIDAR X3**, **RPLIDAR A2**, hay **profile mô phỏng chuẩn hóa PBL6** (tách biệt phần cứng cụ thể).
    2. Xác nhận các thông số khóa cho production profile: (i) tầm đo `[min, max]` (`0,15–8,0 m` vs `0,15–12,0 m`), (ii) mô hình nhiễu (giữ Gaussian hằng `σ = 0,01 m` hay đổi sang mô hình sai số phụ thuộc khoảng cách có căn cứ datasheet/thực nghiệm — nêu rõ giá trị/công thức), (iii) xác suất dropout (`1,5%` hay giá trị khác), (iv) độ trễ công bố `latency_ns` (`0 ms` hay `> 0 ms`), (v) có bật che khuất cơ khí trụ camera phía sau `180°` hay không, và (vi) có yêu cầu mô phỏng motion skew hay giữ snapshot tức thời.
15. **Mức độ ảnh hưởng:**
    - Không chặn TASK 09.05 và xây dựng khung pipeline TASK 09.06–09.10 trên profile provisional.
    - **Chặn trực tiếp việc khóa calibration cảm biến cho production collection (TASK 09.13–09.14)** và **đánh giá Sim-to-Real (TASK 09.15)**.
16. **Trạng thái tại thời điểm audit:** `PENDING_RESEARCHER_DECISION`. Sau đó D05 đã chốt mẫu C1M1, dải đo, mức nhiễu và vùng mù cơ khí như nêu ở đầu mục.

---

## D19 — Local–Colab Runtime Compatibility

1. **Decision ID:** `D19` — Liên quan **TASK 09.00**, **TASK 09.00E**, **TASK 09.11C** (triển khai collector trên Colab) và **TASK 09.13–09.14** (thu dataset quy mô lớn trên Colab Pro + Google Drive).
2. **Vị trí trong đặc tả:**
   - Không nằm trong nội dung bảng P1–P5 của DOCX PBL6 (hạ tầng thu dữ liệu do researcher chỉ đạo trong luồng closeout TASK 09.00, [COMMON_CONTRACT.md](../tasks/dataset/COMMON_CONTRACT.md) và [TASK_09_00E.md](../tasks/dataset/TASK_09_00E.md)).
   - Ghi nhận tại [TASK_09_00_REPORT.md](../reports/dataset/TASK_09_00_REPORT.md#ngân-sách-thu-và-hạ-tầng) và [TASK_09_00E_REPORT.md](../reports/dataset/TASK_09_00E_REPORT.md).
3. **Yêu cầu ban đầu:**
   - Xác minh môi trường chạy native (`MuJoCo`, `JuPedSim 1.4.2+task04u`, `Python-RVO2`, `Shapely`, headless EGL/OSMesa), tính tương thích ABI và đối chiếu parity giữa máy Local và **Google Colab Pro** (có mount **Google Drive** ngân sách kế hoạch `5 TB`) trước khi phân công thu dữ liệu production trên Colab.
   - Không được báo cáo Colab `PASS` khi chưa thực thi thực tế trên Colab và chưa đọc lại bằng chứng đối chiếu.
4. **Triển khai hiện tại:**
   - Công cụ kiểm định tự động [scripts/diagnostics/preflight_dataset_runtime.py](../../scripts/diagnostics/preflight_dataset_runtime.py) đã chạy và đạt **`PASS_LOCAL`** trên Local (09.00E), kiểm soát đầy đủ: kiểm tra hệ điều hành/ABI/commit, khóa danh sách package & SHA-256 hai thư viện native `.so`, kiểm tra `EGL` và fallback `OSMesa`, chạy 5 smoke Mecanum+D435i trên 5 backend, chạy fixture chuẩn hóa xuất `parity_traces.json`, kiểm chứng đối chiếu `--local-reference`, đóng gói `.tar.gz`, ghi `fsync` và đọc lại kiểm SHA-256.
   - **Trên Google Colab:** **`NOT_EXECUTED_ON_COLAB`** (môi trường thực thi hiện tại không có phiên Colab hay Google Drive đã mount).
5. **Thông số trong đặc tả (hợp đồng vận hành 09.00E / 08F):**
   - Nền tảng: `Linux x86_64`, `CPython 3.12 (cp312)`.
   - Phiên bản khóa: `mujoco == 4.0.0`, `mujoco-core == 4.0.0`, `jupedsim == 1.4.2+task04u`, `pyrvo2 == 0.0.0`, `numpy == 2.5.4`, `shapely == 2.1.2`, `Deprecated == 1.2.18`, `wrapt == 1.17.3`, `hydra-core == 1.3.8`, `omegaconf == 2.3.1`, `PyOpenGL == 3.1.10`, `glfw == 2.11.0`, `pytest == 9.2.0`, `uv == 0.13.7`.
   - Native binary hashes (khóa từ 08F — [REPRODUCIBILITY_PACKAGE.md](../benchmarks/REPRODUCIBILITY_PACKAGE.md)):
     - Wheel `jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl`: SHA-256 `76997cc89c2cbfd44fb7279925cfa2ac884a06802b14bd2c3f1bed8d8eebd94c`.
     - Extension `py_jupedsim*.so`: SHA-256 `5ebdd4593786734392fefa0c3748f4431d3de53fb857614f6a36a8919b23ec65`; yêu cầu ABI tối đa **`GLIBC_2.35`** và **`GLIBCXX_3.4.32`** (kiểm bằng `readelf --version-info`).
     - Archive `pyrvo2-cp312-installed.tar.gz`: SHA-256 `9a14d2c641249502e056ddee80494acd77e63cdb9ac0443a4e0af6ab800f9617`.
     - Extension `rvo2*.so`: SHA-256 `af2aac265a6fee5bd01fdb1dbeb14df557b3f9c36a43aff0ee0deb9b9012ccf3`; yêu cầu ABI tối đa **`GLIBCXX_3.4.29`**.
   - Rendering backend hỗ trợ: `MUJOCO_GL=egl` (ưu tiên), tự động fallback sang `MUJOCO_GL=osmesa` nếu EGL không khởi tạo được; yêu cầu ghi nhận chính xác `GL_VENDOR`, `GL_RENDERER`, `GL_VERSION` qua `GL_PROBE`.
6. **Thông số trong code (đã kiểm chứng trên Local):**
   - Hệ điều hành Local: `Ubuntu 24.04.5 LTS x86_64`, `glibc 2.39`, `CPython 3.12.3 (cpython-312-x86_64-linux-gnu)`.
   - Tiêu chí đối chiếu trong `preflight_dataset_runtime.py` L334–352: kiểm tra khớp chính xác `git_commit`, `assets`, `native_sha256`, `packages`, `diagnostic_sha256` và **so sánh bằng chính xác (`traces == expected`)** trên 10 fixture trace chuẩn hóa (`sfm_jupedsim`, `avm_jupedsim`, `csm_jupedsim` × `{advance, stop, advance_replay}` + `csm_jupedsim/csm_contact`) gồm `model_sha256`, `config_sha256`, `episode_seed`, `rows`, `contacts` và `gt_10hz` (chỉ loại bỏ `episode_id`).
   - Kiểm thử lưu trữ bền vững trong `publish()` L357–373: nén `.tar.gz` tại scratch, copy sang `--publish-dir` với `flush()` + `os.fsync()`, đọc lại toàn bộ file từ đích tính SHA-256 đối chiếu byte-by-byte và ghi marker `.tar.gz.sha256`.
7. **Thông số provisional:**
   - Tiêu chí parity hiện dùng phép sàng **exact match (`traces == expected`)** từ fixture 08F; **ngưỡng dung sai số học chấp nhận được giữa hai CPU/GPU khác kiến trúc** (nếu dấu phẩy động hoặc OpenGL driver trên Colab lệch bit ở mức `1e-12`..`1e-6` trên pose/depth/LiDAR) hiện là **`NOT_SPECIFIED`**.
   - Chưa có bài kiểm tra parity mở rộng cho các sensor mới của TASK 09.04–09.05 (Depth `128×160` EGL vs OSMesa giữa hai GPU/CPU, LiDAR 360°, IMU/Encoder/Odometry) trong `preflight_dataset_runtime.py`.
8. **Sai khác:**
   - **(a) Trạng thái thực thi:** Local đã xác minh đầy đủ (`PASS_LOCAL` 09.00E + 394 test native của 09.01–09.05); Colab hoàn toàn **`NOT_EXECUTED_ON_COLAB`**.
   - **(b) Rủi ro ABI & Python mặc định trên Colab:** Phiên Colab Pro có thể cài sẵn phiên bản Python khác `3.12.3` hoặc phiên bản `libstdc++` khác `GLIBCXX_3.4.32` tùy thời điểm cập nhật image của Google (`NOT_VERIFIED`).
   - **(c) Khác biệt phần cứng đồ họa:** Local 09.04 đo trên `Mesa Intel(R) Iris(R) Xe` (EGL) và `llvmpipe` (OSMesa); Colab CPU dùng `llvmpipe`/OSMesa còn Colab GPU (T4/L4/A100) dùng driver NVIDIA EGL — có thể tạo sai khác nhỏ ở buffer depth float32 trước khi áp nhiễu (`NOT_MEASURED`).
   - **(d) Hạn mức & tốc độ Google Drive:** `5 TB` là con số kế hoạch do researcher cung cấp; tốc độ ghi/đọc lại, quota thực và giới hạn API/IOPS của Google Drive FUSE mount trên Colab đều **`NOT_MEASURED`**.
9. **Nguyên nhân:**
   - Tác nhân phát triển chạy trong sandbox cục bộ không có mạng và không có quyền truy cập vào runtime Google Colab hay Google Drive của researcher.
10. **Kết quả kiểm thử:**
    - **Các kiểm thử đã PASS trên Local:**
      - **TASK 09.00E (`PASS_LOCAL`):** `T01` (checkout, assets, ABI, `pip check`), `T02` (5/5 smoke Mecanum+D435i trên scripted/ORCA/SFM/AVM/CSM V2), `T04` (25 test EGL + 19 test OSMesa + 5 smoke), `T05` (exact parity 10 fixture trace giữa Local EGL và Local OSMesa), `T06` (fallback `MUJOCO_EGL_DEVICE_ID=9999 → OSMesa`, publish/read-back SHA cục bộ), negative gate (sai SHA → exit 1; Colab thiếu mount Drive → exit 2).
      - **Các cổng Local tiếp theo (09.01–09.05):** Tổng cộng **394 passed, 4 skipped, 0 failed** (`383,29 s`, 4 skip baseline stock/04R/04S) và `verify_release.py` 08F **PASS** (`900` slot, `9.474` checksum, `9` replay khớp).
    - **Các kiểm thử CHƯA thực thi trên Colab (`NOT_EXECUTED_ON_COLAB`):**
      - `T03` (09.00E): cài đặt venv `cp312` từ `uv.lock` + 2 archive 08F và chạy `preflight_dataset_runtime.py --platform colab` trên Colab CPU và/hoặc GPU.
      - `T05` (Colab vs Local): đối chiếu 10 fixture trace `parity_traces.json` giữa Colab và bundle tham chiếu Local.
      - Kiểm tra lưu trữ bền vững trên Google Drive thật (`/content/drive/MyDrive/...`): ghi, `fsync`, đọc lại kiểm SHA-256, kiểm tra dung lượng khả dụng thực và throughput.
      - Kiểm tra parity ảnh Depth `128×160` (NVIDIA EGL trên Colab GPU vs Mesa EGL/OSMesa trên Local) và đo throughput 5 cảm biến `full_p22` trên Colab (`NOT_MEASURED`).
11. **Căn cứ khoa học & kỹ thuật:**
    - [TASK_09_00E_REPORT.md](../reports/dataset/TASK_09_00E_REPORT.md) và [REPRODUCIBILITY_PACKAGE.md](../benchmarks/REPRODUCIBILITY_PACKAGE.md) ghi đầy đủ SHA-256 binary, `readelf --version-info` (`GLIBC_2.35`, `GLIBCXX_3.4.32`, `GLIBCXX_3.4.29`) và quy trình đóng gói 08F.
    - [MuJoCo Rendering Documentation](https://mujoco.readthedocs.io/en/latest/programming/rendering.html): khác biệt rasterization mức sub-ULP giữa các driver OpenGL/GPU có thể ảnh hưởng nhỏ tới giá trị depth thô.
    - [Google Colab Runtime Version FAQ](https://research.google.com/colaboratory/runtime-version-faq.html): phiên bản OS/Python/GPU thay đổi theo phiên và cần ghi nhận trực tiếp vào manifest thay vì giả định.
12. **Ảnh hưởng:**
    - **Chất lượng dữ liệu & tính tái lập:** Nếu ABI không khớp hoặc driver GPU trên Colab tạo sai lệch vật lý/depth không được kiểm soát, dữ liệu thu trên Colab và kiểm định trên Local sẽ mất tính tương đương (*cross-platform drift*).
    - **Thu dữ liệu quy mô lớn (09.11C, 09.13–09.14):** Không thể kích hoạt thu production trên Colab trước khi xác nhận chạy ổn định, không mất shard trên Google Drive và biết throughput thực để lập lịch batch.
13. **Các phương án hiện có & Quy trình thực thi researcher cần chạy trên Colab:**
    - **Điều kiện thử nghiệm CPU/GPU khuyến nghị:** Chạy tối thiểu **1 lần trên Colab Pro CPU runtime** (kiểm tra ABI, OSMesa, 10 fixture trace, ghi/đọc Drive) và **1 lần trên Colab Pro GPU runtime (T4 hoặc L4)** (kiểm tra NVIDIA EGL, đo tốc độ render Depth `128×160` và so sai khác ảnh depth với OSMesa/Local).
    - **Các bước kiểm tra lưu trữ bền vững trên Google Drive:**
      1. Mount Google Drive thật tại `/content/drive` (`drive.mount("/content/drive")`) và xác minh `mountpoint -q /content/drive`.
      2. Giữ toàn bộ quá trình cài venv, chạy pytest và tạo scratch tại ổ đĩa cục bộ nhanh `/content/...` (tránh ghi file nhỏ trực tiếp qua FUSE Drive).
      3. Script tự nén `.tar.gz`, sao chép vào `/content/drive/MyDrive/DynamuhSim/preflight-results/`, gọi `flush()` + `os.fsync()`, đọc ngược toàn bộ tarball từ Drive để tính lại SHA-256 đối chiếu và xuất marker `.tar.gz.sha256`.
      4. Ghi thêm số liệu `df -h /content /content/drive` và thời gian ghi/đọc thực tế của 1 shard thử nghiệm `~100 MB` (để đánh giá năng lực thu production — bước bổ sung chưa nằm trong `preflight_dataset_runtime.py`).
    - **Lệnh chính xác researcher cần thực thi trên Colab:**
      - *Cell 1 (Python):*
        ```python
        from google.colab import drive
        drive.mount("/content/drive")
        ```
      - *Cell 2 (`%%bash` — kiểm tra nhanh hệ điều hành, ABI, GPU/CPU và Drive trước khi cài):*
        ```bash
        set -euo pipefail
        uname -a
        ldd --version | head -n 1
        strings /usr/lib/x86_64-linux-gnu/libstdc++.so.6 | grep -E 'GLIBCXX_3\.4\.(29|32)' || true
        nvidia-smi || echo "CPU_ONLY_VM"
        df -h /content /content/drive
        ```
      - *Cell 3 (`%%bash` — dựng venv `cp312` cách ly, xác minh SHA-256 08F và chạy preflight + parity):*
        *(Lưu ý: đặt `expected` đúng bằng SHA commit `HEAD` của nhánh `mujoco` đã push lên remote và dùng đúng bundle Local được tạo trên cùng commit đó!)*
        ```bash
        set -euo pipefail
        unset PYTHONPATH DISPLAY WAYLAND_DISPLAY
        cd /content/DynamuhSim
        expected="<COMMIT_SHA_DA_PUSH_TREN_MUJOCO>"
        storage="/content/drive/MyDrive/DynamuhSim"
        local_bundle="<TEN_FILE_BUNDLE_LOCAL>.tar.gz"
        inputs="$storage/native-inputs"
        work=$(mktemp -d /content/dynamuhsim_preflight.XXXXXX)
        venv="$work/venv"

        test "$(git rev-parse HEAD)" = "$expected"
        test -f scripts/diagnostics/preflight_dataset_runtime.py
        mountpoint -q /content/drive
        mkdir -p "$storage/preflight-results"

        cp "$inputs/jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl" "$work/"
        cp "$inputs/pyrvo2-cp312-installed.tar.gz" "$work/"
        cp "$inputs/$local_bundle" "$inputs/$local_bundle.sha256" "$work/"
        cd "$work"
        sha256sum --check <<'SUMS'
        76997cc89c2cbfd44fb7279925cfa2ac884a06802b14bd2c3f1bed8d8eebd94c  jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl
        9a14d2c641249502e056ddee80494acd77e63cdb9ac0443a4e0af6ab800f9617  pyrvo2-cp312-installed.tar.gz
        SUMS
        sha256sum --check "$local_bundle.sha256"
        mkdir local-reference
        tar -xzf "$local_bundle" -C local-reference manifest.json parity_traces.json

        python3 -m venv "$work/tools"
        "$work/tools/bin/python" -m pip install 'uv==0.13.7'
        uv="$work/tools/bin/uv"
        "$uv" venv --seed --python 3.12.3 "$venv"
        cd /content/DynamuhSim
        UV_PROJECT_ENVIRONMENT="$venv" "$uv" sync --locked --inexact --extra dev --extra sim --python "$venv/bin/python"
        "$venv/bin/python" -m pip install 'shapely==2.1.2' 'Deprecated==1.2.18' 'wrapt==1.17.3'
        "$venv/bin/python" -m pip install --no-deps --no-index "$work/jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl"
        site=$("$venv/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
        tar -xzf "$work/pyrvo2-cp312-installed.tar.gz" -C "$site"
        "$venv/bin/python" -m pip check

        "$venv/bin/python" scripts/diagnostics/preflight_dataset_runtime.py \
          --platform colab --expected-commit "$expected" --scratch-dir "$work" \
          --publish-dir "$storage/preflight-results" --local-reference "$work/local-reference"
        ```
    - **Các phương án khi xử lý kết quả parity:**
      - *Phương án 1 (Exact match):* Dùng ngay binary 08F nếu Colab khớp `EXACT_FIXTURE_MATCH` trên cả 10 trace.
      - *Phương án 2 (Sai khác số học nhỏ hoặc lệch ABI):* Giữ nguyên hai bộ `parity_traces.json` (Local & Colab) để chốt ngưỡng dung sai định lượng (pose/velocity/contact/depth) hoặc xây dựng profile build Colab độc lập (`build_jupedsim_04u.sh` + rebuild RVO2 trên Colab) và khóa riêng provenance profile Colab.
    - **Danh sách artifact researcher cần gửi lại để nghiệm thu cổng Colab:**
      1. `task_09_00e_*.tar.gz` và file marker `task_09_00e_*.tar.gz.sha256` đã ghi và đọc lại từ `/content/drive/MyDrive/DynamuhSim/preflight-results/`.
      2. Các tệp cốt lõi bên trong tarball: `manifest.json` (gồm `status`, `parity`, `renderers`, `native_smoke`, `fixture_counts`, `packages`, `native_sha256`, `commands`, `scratch_free_bytes`, `persistent_reported_free_bytes`), `parity_traces.json`, `pytest.xml`, và toàn bộ `*.stdout` / `*.stderr` (đặc biệt `gl_egl.*`, `gl_osmesa.*`, `fixtures.*`).
      3. Output của Cell 2 (`uname -a`, `ldd --version`, danh sách `GLIBCXX`, `nvidia-smi`, `df -h /content /content/drive`).
      4. Nếu muốn nghiệm thu luôn sensor P2.2 trên Colab: kết quả chạy bổ sung `tests/simulation/test_exteroception_09_04.py` và `tests/simulation/test_proprioception_09_05.py` (kèm JUnit XML và `throughput_benchmark.json`).
14. **Nội dung researcher cần quyết định:**
    1. Thực thi quy trình Colab ở trên (ít nhất trên 1 CPU VM và 1 GPU VM nếu dự định thu Depth trên GPU) và gửi lại bộ artifact để nghiệm thu cổng `09.00E` trên Colab.
    2. Chốt chính sách đối chiếu Local–Colab nếu xảy ra sai lệch dấu phẩy động/OpenGL giữa hai nền tảng: yêu cầu **bit-exact** (chỉ thu trên một nền tảng duy nhất) hay cho phép **dung sai số học có ngưỡng cụ thể** (cần chốt ngưỡng cho pose `m`, yaw `rad`, contact timing `ms`, và depth `m` trước khi trộn shard từ hai nền tảng).
    3. Nếu image Colab thiếu `GLIBCXX_3.4.32` hoặc đổi Python, xác nhận có cho phép tạo **profile build native riêng cho Colab** (hash `.so` riêng, tách biệt run lock với Local) hay không.
15. **Mức độ ảnh hưởng:**
    - Không chặn các TASK phát triển và kiểm thử cục bộ trên Local (09.01–09.10, 09.11 Local).
    - **Chặn trực tiếp TASK 09.11C** (thu trên Colab) và **bất kỳ lượt thu production nào phân công cho Colab Pro (TASK 09.13–09.14)**.
16. **Trạng thái:** `PENDING_RESEARCHER_DECISION`

---

## Bảng tổng hợp researcher cần quyết định

Mỗi thông số hoặc vấn đề độc lập được tách thành một hàng riêng biệt. Không gộp nhiều thông số vào cùng một hàng.

| Decision ID | Thông số hoặc vấn đề | Giá trị đặc tả | Giá trị hiện tại | Giá trị provisional | Bằng chứng | Phương án lựa chọn | Researcher cần xác nhận | Mức độ blocking |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| D13 | Bao hàm hành vi *Step–Slide–Rotate* & định hướng biến thể WM tham chiếu (Depth+RGB+tư thế) | Có mô tả ở P4 trang 14 (`w = 0,95 m`, Senft et al., HRI 2020) | Đã mở `step_slide_rotate` vòng kín cho `H1`/`H2` khi `human_collider_mode=articulated` + `quaternius` (`40/48` tổ hợp); giữ `fixed_cylinder` (`32/48`) tương thích ngược | **`APPROVED_DIRECTION_IMPLEMENTED_LOCAL`** (profile RGB–Depth VGA đã có theo D04-VGA) | T01–T07 TASK 09.02R ([t07_closed_loop_step_slide_rotate.json](../../runs/task_09_02r_local/evidence/t07_closed_loop_step_slide_rotate.json)): `28` tick xoay vai `±90°` trên `fa_head_on_w120`, giảm bề rộng ngang `0,5703 → 0,4428 m`, `min_hw >= 0` | Đã chốt hướng articulated + tư thế/xoay vai cho WM; còn giới hạn clip Quaternius & lõi ORCA/JuPedSim 2D | Xác nhận phạm vi bổ sung asset clip xoay vai | Phạm vi asset chốt khi lập pilot 09.13 |
| D13 | Hình dạng & kích thước collider vật lý người (`b_h`, `r_h`, dị hướng) | `b_h = 0,60 m` (`r_h = 0,30 m`), xoay nghiêng vai giảm bề rộng | Hỗ trợ song song `articulated` (13 collider gắn xương dị hướng, giảm `88,1%` overhang) và `fixed_cylinder` (`r = 0,250 m`) | **`APPROVED_DIRECTION_IMPLEMENTED_LOCAL`** (`articulated` dùng cho xoay vai & dữ liệu tư thế) | T01–T07 09.02R ([t03_shoulder_rotation_and_passability.json](../../runs/task_09_02r_local/evidence/t03_shoulder_rotation_and_passability.json)) | Dùng `articulated` cho dữ liệu tư thế/xoay vai; giữ `fixed_cylinder` cho tương thích ngược 08F | Chốt chế độ mặc định cuối cho production collection ở 09.13 | Không chặn 09.11; chốt trước production (09.13) |
| D13 | Sai lệch visual Quaternius vượt ngoài collider khi đi bộ | `NOT_SPECIFIED` | Ở chế độ `articulated`, overhang tối đa khi đi bộ giảm từ `0,2915 m → 0,0346 m` (`-88,1%`) và đồng bộ Depth–LiDAR–BEV `120×120` | **`APPROVED_DIRECTION_IMPLEMENTED_LOCAL`** | T01 & T05 09.02R + T05 09.02V (BEV `120×120` khớp `80` ô đĩa `r=0,25 m`) | Dùng `articulated` + `quaternius` khi thu dữ liệu trực quan Depth/RGB | Xác nhận trong gói `D04` khi bật RGB | Chặn gói `D04` & production (09.13) |
| D10 | Miền giá trị dự báo M2 (biểu thức khuyết sau token `∈` trang 13) | **Khuyết sau `∈`** (`M̂₂ ∈ .` trong `word/document.xml` `body[67]`) | GT đã chuyển sang 4 lớp `uint8` `{0,1,2,3}` + `gt_bev_class_channels [4, 120, 120]`; dự báo WM tương ứng `[0, 1]^{30 × 4 × 120 × 120}` | **`APPROVED_AND_IMPLEMENTED`** (GT `120×120` 4 lớp đã chạy; đóng gói 30 bước ở 09.12) | Unit + Native T05 09.03 ([t05_bev_raster.json](../../runs/task_09_03_local/evidence/t05_bev_raster.json)) | Xác suất phân lớp đa kênh `[0, 1]^{30 × 4 × 120 × 120}` | Xác nhận khi khóa tensor windowing 09.12 | Đã thông cho 09.11–09.12 |
| D10 | Phạm vi không gian BEV & độ phân giải ô (`extent_m` vs `resolution_m`) | Mâu thuẫn: `[80×80]`, `0,05 m/ô`, *"4×4m hoặc 6×6m"* | **`120×120`, `6,0 × 6,0 m`, `0,05 m/ô`** (`5 cm/ô`) đã triển khai và kiểm chứng | **`APPROVED_AND_IMPLEMENTED`** (`gt_primitives_v1.yaml`) | Unit + Native T05 09.03 ([t05_bev_raster.json](../../runs/task_09_03_local/evidence/t05_bev_raster.json): `120×120`, `0,05 m/ô`, `78/77/79` ô/người) + T05 09.02R/09.02V | Đã chốt Phương án C (`6×6 m`, `0,05 m/ô`, `120×120`) | Đã phê duyệt & triển khai | Đã giải quyết |
| D10 | Hệ quy chiếu BEV, gốc lưới và thứ tự trục | Ghi *"quanh robot"*; gốc và trục: `NOT_SPECIFIED` | `anchor_robot_base` cố định tại anchor `t_k`, gốc `[-3,0; -3,0] m`, `ij` (`ix=+X` tiến, `iy=+Y` trái) | `anchor_robot_base`, `origin_plus_half_cell` (`APPROVED_AND_IMPLEMENTED` cùng lưới `120×120`) | Unit & T05 09.03 (tường tĩnh khóa anchor khớp 100%, xoay 45°/90° PASS) | Giữ `anchor_robot_base` cố định suốt 30 bước | Đã đồng bộ cùng quyết định D10 | Đã giải quyết |
| D10 | Phân lớp chiếm dụng GT BEV & vùng ngoài sàn / vùng khuất | Gộp tường, vật cản, người; lớp `unknown` & `valid_mask` ô: `NOT_SPECIFIED` | **Đa lớp `multiclass_uint8`**: `0=free`, `1=wall` (tường + ngoài sàn), `2=static_obstacle`, `3=human` + `gt_bev_class_channels [4,120,120]` | **`APPROVED_AND_IMPLEMENTED`** (`gt_primitives_v1.yaml`, `ground_truth.py`, `world_geometry.py`) | Unit + Native T05 09.03 (`arena_dataset` tách lớp `2` vật cản tĩnh `static_cylinder_b` khỏi lớp `1` tường) | Đã chốt đa lớp tường / vật cản tĩnh / người | Đã phê duyệt & triển khai | Đã giải quyết |
| D10 | Phương pháp raster hóa ô BEV & bán kính đĩa người trong BEV | `NOT_SPECIFIED` (P1 ghi `r_h = 0,30 m`) | `cell_center_inside_collider`; hỗ trợ cả 13 collider articulated (khi `articulated`) và đĩa `r = 0,25 m` (khi `fixed_cylinder`) | `cell_center_inside_collider`, khớp hình học collider thực | T05 09.03 (`78` ô @ `0,05 m/ô`) + T05 & T07 09.02R | Raster khớp collider vật lý đang chạy | Đã đồng bộ cùng D10 & D13 | Đã giải quyết |
| D04-RAW | Hình học đầu vào mô hình | RGB và Depth [256,256] trong cấu hình training tham chiếu | YAML khai báo kích thước đích với `geometry: null` | Ảnh nguồn [480,640] | Kiểm archive giữ lưới gốc | Researcher chọn phép biến đổi khi train | Dùng lại hình học khi triển khai robot | Dựng cửa sổ train 09.12 |
| D04-CLEAN | Giai đoạn áp nhiễu D435i | P2.2 mô tả Depth có nhiễu | RGB và Depth thu clean. Mô hình disparity có sẵn cho augmentation Depth ngoại tuyến | Đã chốt phương án 3 ngày 2026-12-04 | Native recorder kiểm pixel hợp lệ khớp renderer và metadata camera không có RNG | Chọn nhiễu RGB/Depth theo dữ liệu rig thực | Chốt mức nhiễu khi build pipeline train | 09.12 / 09.15 |
| D04-RAW | Định dạng lưu camera và tham chiếu QA | Depth và mask | RGB uint8 và Depth uint16 mm nén lossless, kèm mask và timestamp | Đã chốt ngày 2026-12-04 | Kiểm round-trip NPZ và sai số lượng tử ≤ 0,5 mm | QA nằm ở kênh riêng | Đã áp dụng ở recorder | Tích hợp collection 09.11 và dự toán 09.13 |
| D04 / D13 | Profile RGB | Intel RealSense D435i VGA | RGB8 `[480,640,3]`, cùng sample index và timestamp với Depth | Kích thước đã duyệt ngày 2026-11-29 | Kiểm native và round-trip NPZ | Giữ ảnh nguồn của mỗi camera | Áp dụng cùng D04-VGA | Tích hợp recorder 09.11 và loader 09.12 |
| D04-MOUNT | Pose lắp camera | Tâm quang học Depth cao `0,50 m`, ngẩng `5°` | Profile VGA resolve đúng pose này | Đã duyệt ngày 2026-11-29 | [Kiểm định pose](#d04-mount--góc-và-độ-cao-camera) | Ghi cả tịnh tiến và phép quay | Bổ sung số đo khi có rig thật | Hiệu chuẩn 09.04/09.06 và metadata episode 09.11 |
| D05 | Thiết bị LiDAR tham chiếu & dải đo `[min_range, max_range]` | Mâu thuẫn tên thiết bị cũ (X3 vs A2) — đã chốt chuyển sang **SLAMTEC RPLIDAR C1 (C1M1)**, giới hạn tầm `8,0 m` tránh trôi dạt bản đồ | `rplidar_c1m1` (`slamtec_rplidar_c1m1_dtof_8m`): `500` tia @ `10 Hz` (`5 kHz`, `0,72°/tia`), vùng mù `0,05 m`, tầm giới hạn `8,0 m` (phần cứng 12 m trắng / 6 m đen), vỏ `55,6×55,6×41,3 mm`, `110 g` | **`APPROVED_AND_IMPLEMENTED`** (`d435i_lidar_p22.yaml`, `full_p22.yaml`, `full_p22_vga.yaml`, `robot.xml`) | T04–T05 09.04, T04 09.06, `test_robot_control.py`, D15b-01: xác minh `500` tia, vùng mù `0,05 m`, cắt trần `8,0 m`, vỏ C1M1 nằm kín trong footprint Mecanum | Đã chốt **SLAMTEC RPLIDAR C1M1** với tầm tối đa `8,0 m` | Đã phê duyệt & triển khai | Đã giải quyết |
| D05 | Nhiễu khoảng cách LiDAR | Thiết bị tham chiếu có độ chính xác ±30 mm | C1M1 clean trong MuJoCo. Gaussian `σ = 0,015 m` chỉ là mô hình ngoại tuyến | Đã chốt thu clean | T04 09.04 kiểm mô hình ngoại tuyến, T05/T07 kiểm dữ liệu native | Chọn mức augmentation theo phép đo khi train | Capture đã triển khai clean | Hiệu chỉnh rig thật ở 09.15 |
| D05 | Mất tia LiDAR | DOCX mô tả ngẫu nhiên mất 1–2% tia | Raycast clean giữ tia hụt và mask hình học. Bernoulli 1,5% thuộc augmentation ngoại tuyến | Đã chốt thu clean | T04 09.04 kiểm dropout ngoại tuyến, T05 kiểm che khuất thật | Đo theo góc tới và vật liệu nếu dùng khi train | Capture đã triển khai clean | Hiệu chỉnh rig thật ở 09.15 |
| D05 | Vùng mù 4 trụ camera Ø4 mm, độ trễ đo & motion skew LiDAR | Đã chốt bật che khuất thật theo hình học 4 trụ Ø4 mm (mỗi bên 2 trụ cách nhau 2 cm) và mask vùng mù như `laser_filters` | `exclude_robot_self_geoms = false`, `mask_robot_self_hits = true`: 4 vùng mù đối xứng tại `[124,12°; 126,32°]`, `[132,28°; 134,25°]`, `[225,75°; 227,72°]`, `[233,68°; 235,88°]` (tổng `8,33°`, `12/500` tia = `2,40%` → `0.0 / valid=False`); `latency_ns = 0 ms`, snapshot tức thời | **`APPROVED_AND_IMPLEMENTED`** cho vùng mù trụ (`lidar_sensor.py`, `d435i_lidar_p22.yaml`, `full_p22.yaml`); giữ `latency = 0 ms`, snapshot tức thời | `robot.xml` L31–42 & T05 09.04 (xác minh chính xác `12/500` tia bị mask và khoảng cách vật lý `0,102 m` / `0,115 m` khi tắt mask) | Vùng mù trụ đã bật mặc định; motion skew / latency > 0 ms vẫn mở cho đánh giá Sim-to-Real | Đã triển khai vùng mù 4 trụ; mở tùy chọn motion skew nếu cần | Đã giải quyết cho vùng mù cơ khí |
| D19 | Xác minh thực thi native, ABI & Drive bền vững trên Colab Pro | Yêu cầu cổng Colab độc lập trước khi phân công thu Colab (09.00E / 09.11C) | Local `PASS_LOCAL` (09.00E + 394 test 09.01–09.05); Colab **`NOT_EXECUTED_ON_COLAB`** | Chưa có profile Colab được nghiệm thu | [TASK_09_00E_REPORT.md](../reports/dataset/TASK_09_00E_REPORT.md); kết quả Colab CPU/GPU & Drive I/O: `NOT_MEASURED` / `NOT_VERIFIED` | (1) Chạy preflight trên Colab CPU + GPU với binary 08F và nộp artifact; (2) Nếu lệch ABI, build profile Colab riêng có lock/hash tách biệt | Thực thi lệnh preflight trên Colab, gửi lại bundle artifact & log GPU/Drive | Chặn trực tiếp TASK 09.11C và thu production trên Colab (09.13–09.14) |
| D19 | Tiêu chí đối chiếu & dung sai parity giữa Local và Colab | `NOT_SPECIFIED` (ngoài tiêu chí exact 08F) | `preflight_dataset_runtime.py` cưỡng chế **exact match** trên 10 fixture trace (chưa có parity Depth/LiDAR/Proprio) | Sàng exact trên 10 trace GT/contact | Local EGL vs Local OSMesa đạt exact 10/10 (09.00E); sai khác Local vs Colab GPU/CPU: `NOT_MEASURED` | (1) Yêu cầu bit-exact tuyệt đối (chỉ thu trên 1 môi trường duy nhất); (2) Đặt ngưỡng dung sai định lượng cho pose/contact/depth khi kết hợp Local & Colab | Chốt chính sách bit-exact vs ngưỡng dung sai cụ thể nếu chạy song song Local & Colab | Chặn TASK 09.11C (trộn shard cross-platform) và 09.13 |
| D06/D08 (09.06) | Bật/tắt `obs_human_tracks`, `pointgoal_gps_compass` và quy ước `combined_visibility` (`depth_or_lidar`) | Bảng 6.2 ghi track người & đích là tùy chọn; P2.2 nêu sai số track `5–15 cm` và `pointgoal [rho, phi]` còn mở | `SensorHumanTracker` thuần LiDAR+Depth+Odometry (`sensor_lidar_depth_kf_v1`), `compute_pointgoal_and_heading` thuần `goal_odom + obs_odometry`, và `compute_calibrated_gt_visibility` (`depth_or_lidar`) | `sync_tracking_v1.yaml` bật cả `human_tracker` + `pointgoal`/`heading`, tắt `static_map` | T04–T08 TASK 09.06 ([TASK_09_06_REPORT.md](../reports/dataset/TASK_09_06_REPORT.md)): RMSE `4,2–5,1 cm`, recall `95–100%`, `0` ID switch, `0` track ảo trong góc khuất | (1) Giữ kênh `obs_human_tracks` + `pointgoal_gps_compass` trong tập dữ liệu và cho phép policy/WM chọn lọc khi huấn luyện; (2) Tắt `obs_human_tracks` ở tập chính (công bố `disabled_in_profile`); (3) Chốt `human_visibility_mask` là `depth_or_lidar` hay tách riêng hai cột `depth`/`lidar` | Xác nhận các kênh tùy chọn (`obs_human_tracks`, `pointgoal_gps_compass`, `static_map`) và quy ước gộp `human_visibility_mask` cho production | Không chặn TASK 09.07–09.10; chặn khóa schema cửa sổ (09.12) và production (09.13) |
| D17 / MPPI (09.07) | Dead-reckoning đường dài và baseline MPPI | P5 cũ dùng ngưỡng 0,30 m. D03 hiện dùng 0,33154018 m | Odometry clean từ encoder/IMU native, local costmap quan sát, safety shield | Giữ dead-reckoning cho baseline | Số dư 0,33–0,44 m thuộc lượt 09.07 có trượt tổng hợp | Scan-matching/AMCL là biến thể định vị riêng nếu có đánh giá | Đo lại IN/BC/OT/MG với cấu hình clean | Pilot 09.13 |
| D11 / P2.3 (09.08) | Chính sách lưu trữ MPPI planning trace P2.3 cho tập huấn luyện production (`pilot_full_p23` vs `compact_training_candidate_provisional`) | P2.3 yêu cầu đủ 21 trường (không cho phép bỏ âm thầm); exit gate 09.08 yêu cầu lưu đủ 21 trường cho pilot và chỉ chốt storage profile production sau pilot | `mppi_trace_v1.yaml` mặc định `pilot_full_p23` (21/21 trường lossless `float32` nén `.npz` + SHA-256 manifest); bổ sung profile dự kiến `compact_training_candidate_provisional` (top-16 ứng viên, công bố tường minh `unavailable_fields: ["mppi.sampled_trajectories"]`, `researcher_approved_for_production=false`) | Giữ mặc định `pilot_full_p23` cho toàn bộ giai đoạn pilot (`09.08–09.13`); chưa bật profile gọn cho production | T07 TASK 09.08 ([t07_storage_ram_io_benchmark.json](../../runs/task_09_08_local/evidence/t07_storage_ram_io_benchmark.json), 60 tick MuJoCo `full_p22`): `pilot_full_p23` chiếm `62,28 KiB/tick` (`~23,76 MiB`/ep 400 tick, `~23,20 GiB`/1.000 ep, RAM `19,61 MiB`, ghi `0,51 ms/tick`); `compact_training_candidate_provisional` chiếm `7,71 KiB/tick` (`~2,94 MiB`/ep, `~2,87 GiB`/1.000 ep — giảm `87,62%`, RAM `4,47 MiB`) | (1) Giữ `pilot_full_p23` (21/21 trường) cho cả pilot lẫn production (tốn `~23,2 GiB`/1.000 ep); (2) Dùng `pilot_full_p23` cho pilot + tập eval/audit, và duyệt `compact_training_candidate_provisional` (hoặc giá trị `K` tùy chọn) cho shard huấn luyện lớn sau khi đo trên pilot; (3) Lưu thêm `sampled_trajectories` chỉ trên tập con đánh giá lại | Phê duyệt storage profile chính thức cho training shard sau khi đánh giá pilot (09.13) | Không chặn TASK 09.09–09.13; chặn đóng băng ngân sách lưu trữ production (09.13–09.14) |
| D15a & D03 (09.10) | Bãi bỏ toàn bộ quy định/đánh giá deadlock; chỉ thất bại khi va chạm (`HC`, `WC`/`SC`) hoặc `TIMEOUT`; ngưỡng đến đích $\varepsilon_g = \sqrt{L^2 + W^2}$ | P5 gốc ghi `v < 0,05 m/s > 5 s → FP = 1` và `d < 0,30 m` (đã được researcher thay thế) | Gỡ bỏ hoàn toàn `_update_deadlock_monitor` trong `lifecycle.py`, `analyze_wait_and_deadlock` / `deadlock_fp_effective` / `POLICY_DEADLOCK_FAILURE` trong `p5_protocol.py` (`schema_version=4`), `FP` trong `metrics.py` và `is_deadlock` trong `ground_truth.py`. Chỉ va chạm người (`HC`), va chạm tường/vật cản tĩnh (`WC`/`SC`) và `TIMEOUT` tính là thất bại; các tình huống khác tiếp tục thu không dừng sớm. Ngưỡng chạm đích đặt theo đường kính hình tròn ngoại tiếp footprint Mecanum: $\varepsilon_g = \sqrt{0{,}24164^2 + 0{,}22700^2} = 0{,}33154018\text{ m}$ (`d ≤ ε_g`) | **`APPROVED_AND_IMPLEMENTED`** (`p5_protocol_v1.yaml` & `p5_dataset.yaml`, `schema_version=4`) | T01–T04, T06, T09–T10 TASK 09.10 ([test_p5_termination_evaluation_09_10.py](../../tests/simulation/test_p5_termination_evaluation_09_10.py)) & D15b-01..04: xác minh `d ≤ 0,33154018 m`, ưu tiên va chạm đồng tick, đứng yên/standoff/dao động >8 s không dừng sớm và không đánh dấu deadlock | Đã chốt & triển khai toàn bộ repo | Đã phê duyệt & triển khai | Đã giải quyết |
| D15b (09.10) | Chuẩn hóa `PSC` (hiệu chỉnh từ SocNavGym cho footprint đa giác Mecanum `≥ 0,45 m`, không phải PASS/FAIL) & `DH_min` (tâm–tâm Euclidean, tách riêng `min_human_edge_clearance_m`) | Mâu thuẫn nội tại DOCX (`PSC≈0%` vs `PSC=0,98`); đã được researcher thống nhất 1 định nghĩa `PSC` và 1 định nghĩa `DH_min` chính thức | `p5_protocol_v1.yaml` (`schema_version=3`) & `p5_protocol.py`: (1) **PSC** hiệu chỉnh từ SocNavGym (IEEE RO-MAN 2023) cho footprint đa giác Mecanum kiểm chứng từ MuJoCo (`[-0,12082,+0,12082] × [-0,11350,+0,11350] m`, gồm chassis + 4 bánh/48 con lăn mọi pha quay + LiDAR + camera), ngưỡng cố định `0,45 m` (`≥ 0,45 m`, `[0,1]`, càng cao càng tốt, `20 Hz`, không phải PASS/FAIL, không dừng/quarantine, không ràng buộc cứng MPPI, phân tầng theo bề rộng hành lang/cửa/mật độ theo Francis et al. P8 & M3); (2) **`DH_min`** = Euclidean tâm–tâm nhỏ nhất (SocNavGym + Francis et al. ACM THRI 2025 Table I), giữ riêng `min_human_edge_clearance_m` không dùng chung ngưỡng `0,45 m`; lưu đủ dữ liệu khoảng cách thô từng tick | **`APPROVED_AND_IMPLEMENTED`** (`p5_protocol_v1.yaml` `schema_version=3`; giữ nguyên file Word đóng băng theo quy tắc repo, ghi rõ nội dung đồng bộ DOCX trong báo cáo 09.10) | `D15b-01..04` ([test_d15b_psc_dh_min_09_10.py](../../tests/simulation/test_d15b_psc_dh_min_09_10.py)): quét 48 con lăn bánh xác minh footprint (`+13,5 mm` ngang, `+0,816 mm` dọc vượt chassis, góc `0,1658 m < 0,18 m`); kiểm cạnh trước/bên/góc/xoay yaw/đa người/biên `<0,45 / ==0,45 / >0,45`; kiểm tương đương SocNavGym tròn trên `360` điểm (`max_err = 1,31e-6 m`); kiểm hành lang hẹp `0,90 m` native (`PSC = 0,333 < 0,98` vẫn `TASK_SUCCESS` & `VALID_KEEP_FOR_DATASET`) và cảnh 0 người (`None`, `no_humans_in_scene`) | Đã chốt 1 định nghĩa `PSC` và 1 định nghĩa `DH_min` duy nhất, dùng chung cho MPPI baseline và WM+MPPI | Đã phê duyệt & triển khai (đồng bộ văn bản vào DOCX master do researcher cập nhật) | Đã giải quyết |
| D14 / P5.02c (09.10) | Thay `AC` bằng `SC` (Static Obstacle Collision: `C = WC + SC + HC`), giữ `v_ref = 0,35 m/s` cố định và Soft (`α = 2,0`) / Hard (`α = 3,0`) Timeout | `[B#104]` ghi `AC` không định nghĩa; `[B#95]` ghi `{1,5; 2,0}` | `evaluate_p5_episode` & `extract_gt_tick` tách tường kiến trúc (`WC`), vật cản tĩnh (`SC`) và người (`HC`) sao cho `C = WC + SC + HC`; `compute_p5_timeout_budgets_ns` tính Soft `α = 2,0` và Hard `α = 3,0` theo `v_ref = 0,35 m/s` cố định, phân biệt `SUCCESS` (`t ≤ T_soft`), `DELAYED_SUCCESS` (`T_soft < t ≤ T_hard`) và `TIMEOUT` (`t ≥ T_hard`) | **`APPROVED_AND_IMPLEMENTED`** (config `p5_protocol_v1.yaml` schema v1, kết quả đánh giá P5 schema v2) | T02 & T04 TASK 09.10 ([t02_substep_wall_human_collisions.json](../../runs/task_09_10_local/evidence/t02_substep_wall_human_collisions.json), [t04_timeout_budget.json](../../runs/task_09_10_local/evidence/t04_timeout_budget.json)): kiểm chứng cả 3 loại va chạm `WC` (`1266 ms`), `SC` trên `arena_dataset`/`static_cylinder_b` (`1508 ms`, 22 substeps), `HC` (`1148 ms`) và 3 mức timeout `SUCCESS` (`1,85 s`), `DELAYED_SUCCESS` (`7,0 s`), `TIMEOUT` (`3,0 s`) | Đã phê duyệt `SC`, `v_ref` cố định, Soft `α=2,0` / Hard `α=3,0` | Đã phê duyệt & triển khai | Đã giải quyết |
| D15c / P5.06–09–14 (09.10) | Định nghĩa `STL`, công thức `PLR` và quy ước `jerk` (`vector` vs `speed`) | `[B#91]` nhắc `STL` không định nghĩa; `[B#107]` ghi `PLR ≈ 1,0` không nêu tử/mẫu; `[B#120]` ghi `average_jerk (m/s³)` | Xuất `stl_value: null` (`undefined_in_pbl6_spec_separate_from_st`), `PLR = PL / L_ref` khi `S = 1` (`null` khi fail), và xuất song song `jerk_vector_mps3` lẫn `jerk_speed_mps3` | `STL = null`, `PLR = PL / L_ref` trên `S = 1`, báo cả hai loại jerk | T08 & T11 TASK 09.10 ([t08_spl_plr_known_path.json](../../runs/task_09_10_local/evidence/t08_spl_plr_known_path.json), [t11_mppi_closed_loop_p5_integration.json](../../runs/task_09_10_local/evidence/t11_mppi_closed_loop_p5_integration.json)): trên đường thẳng `jerk_vector = jerk_speed = 3,90 m/s³`, nhưng trên quỹ đạo MPPI né người `jerk_vector = 18,51 m/s³` cao hơn `2,3×` so với `jerk_speed = 8,03 m/s³` (vì speed jerk bỏ sót đổi hướng ngang) | (1) Xác nhận `STL` trùng `ST` (`stalled_time`) hay có công thức riêng; (2) Chốt `PLR = PL / L_ref` (khi `S=1`) hay nghịch đảo; (3) Chốt `jerk_vector_mps3` làm chuẩn P5 chính (giữ `jerk_speed_mps3` đối chiếu 08F) | Xác nhận riêng từng đại lượng `STL`, `PLR` và `average_jerk` | Chặn chốt báo cáo grading cuối cùng (09.13) |
| D12a (09.09) | Quy ước conditioning (`requested_intervention` vs `applied_sequence`), dung sai `applied_match_tolerance_l2` (`0,05`) và quy ước giữ lệnh `hold_100ms_two_50ms_subticks` | P3 yêu cầu `[30, 3]` candidate future actions biết tại anchor; P4 yêu cầu phân biệt plan dự kiến với thực thi có safety/limiter; dung sai khớp `L2` và mục tiêu huấn luyện chính: `NOT_SPECIFIED` | `action_branching_v1.yaml` lưu tách cả hai mục tiêu (`requested_intervention_conditioning` trên `valid_horizon_mask` và `applied_sequence_conditioning` trên `valid_horizon_mask & applied_matches_candidate_mask`), giữ mỗi khoảng `100 ms` qua 2 tick `50 ms` và tổng hợp bằng `aggregate_action_interval` | `command_hold_convention = hold_100ms_two_50ms_subticks`, `applied_match_tolerance_l2 = 0,05` (`m/s` hoặc `rad/s`), giữ bật safety shield mặc định | T03 & T05 TASK 09.09 ([t03_executed_vs_proposed_safety_masks.json](../../runs/task_09_09_local/evidence/t03_executed_vs_proposed_safety_masks.json), [t05_action_conditioned_label_join.json](../../runs/task_09_09_local/evidence/t05_action_conditioned_label_join.json)): trên `fa_head_on_w120`, `scripted_lateral_left` có `14/30` bước bị `lidar_proximity_shield` can thiệp và `4/30` bước cắt biên gia tốc được loại sạch khỏi `applied_matches_candidate_mask` (`12/30` khớp, `0` va chạm) | (1) Dùng `requested_intervention_conditioning` (học hệ quả dưới safety/limiter chuẩn) làm mục tiêu chính; (2) Dùng `applied_sequence_conditioning` (chỉ tính loss trên bước khớp dung sai `applied_matches_candidate_mask`); (3) Chốt ngưỡng `applied_match_tolerance_l2` khác `0,05` | Chốt mục tiêu conditioning chính cho WM, dung sai `L2` và xác nhận quy ước `hold_100ms_two_50ms_subticks` | Không chặn TASK 09.11; chặn khóa target loss trong TASK 09.12 và huấn luyện WM (sau 09.13) |
| D12b (09.09) | Chính sách nối dài ứng viên MPPI (`H=20 → 30` bước), tỷ lệ trộn `natural_closed_loop` vs `interventional` và ngoại lệ stress-test safety | MPPI baseline có chân trời `H=20 @ 0,10 s` (`2,0 s`) trong khi P3 future dài `30` khoảng (`3,0 s`); tỷ lệ trộn dữ liệu observational/interventional: `NOT_SPECIFIED` | `make_mppi_selected_candidate_plan` hỗ trợ 2 chính sách khai báo tường minh (`hold_zero_beyond_mppi_horizon` mặc định và `hold_last_beyond_mppi_horizon`); cấm biến `B-1 = 127` ứng viên chưa thực thi thành nhãn người; `stress_test_safety_disabled = false` mặc định | `mppi_candidate_extension_policy = hold_zero_beyond_mppi_horizon`, chỉ chạy nhánh `interventional` có safety shield bật | T06 & T07 TASK 09.09 ([t06_no_fake_unexecuted_candidates.json](../../runs/task_09_09_local/evidence/t06_no_fake_unexecuted_candidates.json), [t07_different_human_response.json](../../runs/task_09_09_local/evidence/t07_different_human_response.json)): `1` ứng viên MPPI thực thi, `127` ứng viên loại bỏ khỏi nhãn; phân kỳ phản ứng người trên `FA-H1` (`1,18–1,84 m`), `FA-H3` (`0,09 m`), `ND 0,90 m` (`0,91 m`) và `SFM` (`1,30 m`) | (1) Giữ `hold_zero_beyond_mppi_horizon` (giảm về dừng sau `2,0 s`); (2) Dùng `hold_last_beyond_mppi_horizon` hoặc nâng `H=30` cho MPPI; (3) Chốt tỷ lệ mẫu observational vs interventional và có/không cho phép nhánh stress-test riêng cho pilot/production | Xác nhận chính sách mở rộng `H=20 → 30`, tỷ lệ trộn nhánh cho pilot (09.13) và chính sách stress-test | Không chặn TASK 09.11; cần chốt trước thu pilot/production (09.12–09.13) |
