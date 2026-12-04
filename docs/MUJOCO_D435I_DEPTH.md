# Thu RGB và Depth D435i trong MuJoCo

## Chọn profile cảm biến

Các profile dưới đây dùng `robots=mecanum_robot`. Kích thước ảnh trong bảng là W×H. Payload Depth và mặt nạ có shape `[H,W]`.

| `sensors=` | RGB và Depth nguồn | Lịch thu mặc định | Dải Depth (m) | Trễ / tuổi tối đa | Kênh bổ sung |
| --- | --- | --- | --- | --- | --- |
| [`d435i`](../configs/sensors/d435i.yaml) | `640×480` | `20 Hz` theo `simulation.observation_dt_ns` | `0,105–6,0` | `0 ms` / không đặt ngưỡng | — |
| [`d435i_lidar_p22`](../configs/sensors/d435i_lidar_p22.yaml) | `640×480` | `20 Hz` | `0,30–6,0` | `40 / 200 ms` | LiDAR |
| [`full_p22`](../configs/sensors/full_p22.yaml) | `640×480` | `20 Hz` | `0,30–6,0` | `40 / 200 ms` | LiDAR, IMU, encoder bánh, odometry |
| [`d435i_vga`](../configs/sensors/d435i_vga.yaml) | `640×480` | `30 fps` | `0,30–6,0` | `40 / 200 ms` | — |
| [`full_p22_vga`](../configs/sensors/full_p22_vga.yaml) | `640×480` | `30 fps` | `0,30–6,0` | `40 / 200 ms` | LiDAR, IMU, encoder bánh, odometry |

Cả năm profile thu cặp RGB–Depth clean trên lưới gốc 640×480, cùng trạng thái MuJoCo, mốc chụp và lịch công bố. Capture giữ nguyên lưới và giá trị màu. Dải đo của profile quyết định mask hợp lệ của Depth. Trường `noise` của profile capture giữ tương thích cấu hình cũ. Capture chỉ dùng hai ngưỡng dải đo trong đó và từ chối `noise.enabled=true`. Crop và resize được cấu hình trong pipeline. Mẫu Depth mang `source=d435i_ideal` và `model_version=d435i_native_rgbd_clean_v1`. [Quyết định lưu RGB–Depth gốc](decisions/ADR-0008-native-rgbd-archive.md)

## Thu ảnh nguồn 640×480

Camera Depth đặt cao `0,50 m` tính từ sàn và ngẩng `5°`. Profile `d435i_vga` thu RGB và Depth ở `30 fps` và công bố sau `40 ms`. Recorder lưu cặp ảnh nguồn trong cùng NPZ nén lossless. Mảng `rgb` có kiểu `uint8` và shape `[480,640,3]`. Mảng `depth_mm` có kiểu `uint16`, đơn vị mm, shape `[480,640]` và đi kèm mask bool. Đổi nhịp chụp bằng `sensors.capture_fps` và góc ngẩng bằng `sensors.upward_pitch_deg`. Cả hai ảnh nguồn đều clean. [Profile VGA](../configs/sensors/d435i_vga.yaml) · [Quyết định pose camera](research/RESEARCHER_DECISION_REGISTER.md#d04-mount--góc-và-độ-cao-camera)

```bash
env -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl .venv/bin/python \
  -m narrow_nav.simulation.record_depth --report \
  robots=mecanum_robot sensors=d435i_vga worlds=corridor_120 scenarios=corridor_120 \
  experiments.duration_ns=1000000000
```

Khi chạy runtime với cả LiDAR và proprioception, dùng `sensors=full_p22_vga` cùng `'simulation.observation_sensors=[depth,lidar,imu,wheel_encoder,odometry]'`. Đổi FPS/góc bằng `sensors.depth.capture_fps` và `sensors.depth.upward_pitch_deg` ở profile này. `record_depth` ghi payload native của toàn bộ cảm biến trong profile, cùng chỉ số capture và công bố. Ảnh tham chiếu và visibility theo cảm biến nằm trong kênh kiểm định. [Profile đầy đủ](../configs/sensors/full_p22_vga.yaml) · [Thiết kế LiDAR](architecture/05_MUJOCO_RUNTIME.md#lidar-2d-rplidar-c1m1) · [Recorder](../src/narrow_nav/simulation/record_depth.py)

Simulator chụp ở substep đầu tiên tại hoặc sau mốc `sample_index / capture_fps`. Với bước vật lý `2 ms` và `30 fps`, các mốc đầu là `0`, `34`, `68`, `100 ms`, rồi tiếp tục theo lịch gốc. Manifest lưu FPS, intrinsics và cả tịnh tiến lẫn phép quay từ `depth_optical` sang `robot_base`. Nội chuẩn VGA của Depth/Z16 và RGB8, cùng phép biến đổi từ `rgb_optical` sang `depth_optical`, lấy từ bản xuất SDK của Intel RealSense D435i tham chiếu và được ghi trong `depth_stream.profile`. Hai ảnh có cùng sample index và timestamp mô phỏng, mỗi ảnh giữ lưới pixel của chính nó. Nếu cần ghép theo pixel, dùng phép chiếu qua hai bộ nội chuẩn và phép biến đổi đã lưu. Khi đối chiếu với rig thật, dùng hiệu chuẩn cùng mode của rig. [Bản xuất SDK](https://github.com/realsenseai/realsense-ros/issues/2788)

## So sánh góc camera với người đứng trước robot

Chạy lệnh sau từ thư mục gốc để tạo HTML độc lập, mặc định tại `runs/depth_camera_comparison.html`. Mở file bằng trình duyệt. Thêm `--open` để mở tự động trong phiên desktop.

```bash
MUJOCO_GL=egl .venv/bin/python -m narrow_nav.simulation.mujoco.depth_camera_comparison
```

Camera cao `50 cm`. Chọn góc ngẩng `0°`, `5°`, `10°`, `15°` và khoảng cách tâm robot đến tâm người `3`, `2`, `1`, `0,5 m`. Nút **So sánh 4 góc** hiển thị cùng một khoảng cách trên bốn góc. **Phát các mốc** lần lượt chuyển giữa bốn vị trí. Mỗi cặp có RGB render và Depth clean cùng pose camera, cả hai ở `640×480`. Đây là kiểm tra khung hình với người Quaternius đứng đối diện robot. RGB dùng pose và nội chuẩn màu VGA của D435i. Màn hình mở ở góc `5°`, với các góc khác để đối chiếu.

## Lái robot và xem phép đo trực tiếp

Chạy trong phiên desktop từ thư mục gốc.

```bash
.venv/bin/python -m narrow_nav.simulation.mujoco.teleop_depth sensors=d435i
```

Ô trên hiện mẫu D435i mới nhất trong `Observation`. Ô dưới mặc định hiện depth sạch cùng mốc. Nhấn **V** để đổi giữa ảnh sạch, mask và bản đồ sai số, **P** để giữ frame, **W/A/S/D** để lái và **Q/E** để quay. Để xem lại dữ liệu trên đĩa, chạy recorder với `--report` theo lệnh dưới. [Lệnh teleop theo môi trường](MUJOCO_TELEOP_DEPTH.md#chọn-môi-trường) · [Phím và bố cục](MUJOCO_TELEOP_DEPTH.md#điều-khiển)

## Chạy một episode

Để thu đầy đủ sáu stream với người di chuyển theo backend đã chọn, chạy từ thư mục gốc.

```bash
env -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl .venv/bin/python \
  -m narrow_nav.simulation.record_depth --active-humans --vx 0.20 \
  robots=mecanum_robot sensors=full_p22_vga worlds=corridor_120 scenarios=corridor_120 \
  'simulation.observation_sensors=[depth,lidar,imu,wheel_encoder,odometry]' \
  experiments.duration_ns=1000000000
```

Các kênh số giữ nhịp và payload native. Trường `rgb` được ghi trong mẫu Depth ghép cặp. Bỏ `--active-humans` để chạy fixture người đứng yên. Lệnh trên dùng twist cố định, với snapshot ground truth người và robot, lệnh và thông tin đích/bản đồ lưu cùng episode.

Chạy từ thư mục gốc với môi trường đã cài `'.[dev,sim]'`. Trên Linux headless, chọn EGL. Với máy có màn hình và GLFW, có thể bỏ `MUJOCO_GL=egl`. Các lệnh dùng renderer và các phụ thuộc đã có của MuJoCo.

```bash
env -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl .venv/bin/python \
  -m narrow_nav.simulation.record_depth --report \
  robots=mecanum_robot sensors=d435i worlds=corridor_120 scenarios=corridor_120 \
  simulation.observation_dt_ns=20000000 experiments.duration_ns=1000000000 seed=42
```

Lệnh in đường dẫn run. Mặc định lệnh gửi vận tốc zero qua `RobotAction`. Dùng `--vx 0.20` để thu khi tiến hoặc dùng `--vy` và `--wz` để đặt vận tốc ngang (m/s) và vận tốc góc (rad/s). Điều kiện kết thúc episode vẫn do runtime quyết định. Dùng `--output-root` để chọn thư mục lưu run.

`simulation.observation_dt_ns` dùng đồng hồ hiện có và phải chia hết cho bước vật lý. Ví dụ trên thu ở 50 Hz và robot nhận lệnh ở 20 Hz. Adapter thu frame 0 sau reset rồi thu sau từng substep đến hạn, sau khi cập nhật pose, camera và skin ở đúng thời điểm đó. `capture_time_ns = available_time_ns = sample_index × period_ns` vì profile mô phỏng thu đồng bộ với độ trễ bằng 0. Một tick có thể công bố nhiều frame hoặc dùng lại frame gần nhất nếu chưa đến mốc thu tiếp.

MuJoCo render Z theo trục quang học. Adapter đổi buffer sang mét, đảo thứ tự hàng và đặt pixel hụt hoặc ngoài dải đo thành `0.0` với `valid_mask=False`. Mọi pixel hợp lệ giữ nguyên độ sâu render. `get_clean_depth()` trả ảnh đối chiếu QA với mask hit của renderer, kể cả hit ngoài dải cảm biến. Teleop hiển thị hai mẫu cùng mốc. [Luồng dữ liệu](architecture/02_DATA_FLOW.md) · [Schema state/action](schemas/STATE_AND_ACTION_SCHEMA.md) · [Teleop](MUJOCO_TELEOP_DEPTH.md)

## Hình học và cơ sở nghiên cứu

Hình học mặc định lấy từ bản xuất `rs-enumerate-devices -c` của một D435i thật, firmware 5.12.14.50. Depth VGA rectified Z16 có `fx = fy ≈ 384,207 px`, `cx ≈ 319,480 px`, `cy ≈ 236,352 px`. RGB VGA có `fx ≈ 607,349 px`, `fy ≈ 607,887 px`, `cx ≈ 322,093 px`, `cy ≈ 250,261 px`. Mô phỏng dùng mô hình pinhole rectified cho hai camera. Trị tuyệt đối của tịnh tiến X giữa IR1 và IR2 là 50.105 mm, gần baseline danh định 50 mm. MuJoCo dùng các intrinsics đó cho frustum và coi tâm quang học đã có trên robot là tâm của camera trái. Frame `depth_optical` có +X sang phải, +Y xuống và +Z hướng ra trước. Với thiết bị khác, xuất lại intrinsics cho đúng độ phân giải và lấy baseline từ extrinsics của cặp IR rectified. [Bản xuất SDK của D435i](https://github.com/realsenseai/realsense-ros/issues/2788) · [Datasheet D400, mục 4](https://www.intelrealsense.com/wp-content/uploads/2022/04/Intel-RealSense-D400-Series-Datasheet-April-2022.pdf) · [Quy ước SDK](https://github.com/realsenseai/librealsense/wiki/Projection-in-RealSense-SDK-2.0) · [MJCF camera](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-camera)

## Thêm nhiễu khi huấn luyện

**256×256** là kích thước ảnh của cấu hình nghiên cứu hiện tại ở phía training. [YAML cho training](../configs/dataset/rgbd_preprocessing_v1.yaml) khai báo `model_image_shape: [256, 256]` theo H×W, với `geometry: null`. Hai ảnh nguồn trong archive vẫn ở `640×480`. Researcher tự chọn crop, resize hoặc cách tiền xử lý khác ở giai đoạn huấn luyện.

Ví dụ đọc cặp ảnh gốc từ recorder để chuẩn bị dữ liệu training.

```python
from narrow_nav.simulation.rgbd_archive import read_recorded_rgbd

frame = read_recorded_rgbd(run / "observations/depth_00000000.npz")
rgb, depth_m, valid_mask = frame.rgb, frame.depth_m, frame.valid_mask
```

Khi triển khai robot, dùng phép biến đổi hình học đã chọn ở training cùng nội chuẩn và ngoại chuẩn của rig thật. Nếu cần đăng ký theo pixel, dùng nội chuẩn sau biến đổi của từng ảnh và ngoại chuẩn RGB → Depth. Helper tiền xử lý ngoại tuyến vẫn có sẵn để dùng khi cần, với tùy chọn nhiễu mặc định tắt. [Mã tiền xử lý tùy chọn](../src/narrow_nav/dataset/rgbd_preprocessing.py)

Bảng sau mô tả mô hình tham khảo để thử nghiệm khi huấn luyện. Các tham số lịch sử là điểm khởi đầu cho hiệu chỉnh với rig thật.

| Thành phần | Cách triển khai và nguồn |
| --- | --- |
| Disparity và lượng tử hóa | Dùng `d = fx × B / Z`, lượng tử `d` theo bước 1/32 px rồi đổi về Z và làm tròn theo đơn vị Z16 1 mm. Bước disparity lấy theo độ phân giải subpixel được RealSense mô tả. Mô hình không giả lập A-factor của firmware. [RealSense Subpixel Linearity](https://dev.realsenseai.com/docs/white-paper-subpixel-linearity-improvement-for-intel-realsense-depth-cameras/) · [Định dạng Z16](https://github.com/realsenseai/librealsense/wiki/Projection-in-RealSense-SDK-2.0#depth-image-formats) |
| Nhiễu phụ thuộc khoảng cách | Cộng Gaussian với RMS mặc định 0,08 px trong disparity. Tuyến tính hóa phép đổi cho `σ_Z ≈ Z² σ_d / (fx × B)`. Cơ chế tăng sai số theo khoảng cách đến từ hình học stereo. Độ lệch chuẩn Gaussian là tham số khởi tạo, chưa fit với preset, ánh sáng hay vật liệu của rig thực. [RealSense Tuning](https://dev.realsenseai.com/docs/tuning-depth-cameras-for-best-performance/) · [Projectors for D4xx](https://www.intelrealsense.com/wp-content/uploads/2019/03/WhitePaper_on_Projectors_for_RealSense_D4xx_1.0.pdf) |
| Che khuất và vùng không đo | Chiếu từng pixel sang scanline phải ở `x - d`, giữ disparity gần nhất ở pixel phải và loại những điểm ở ngoài ảnh phải hoặc bị che. Phép chiếu có cơ sở hình học, còn raster gần nhất và ngưỡng tranh chấp là xấp xỉ. Loại pixel không hit hoặc ngoài dải đo của profile. Cấu hình training mặc định chọn dải 0,30–6,0 m cho đầu vào mô hình và mô hình nhiễu Depth. [Datasheet, mục 4.5–4.7](https://www.intelrealsense.com/wp-content/uploads/2022/04/Intel-RealSense-D400-Series-Datasheet-April-2022.pdf) |
| Artifact cạnh và lỗ vùng | Lấy ý tưởng so disparity cục bộ và pseudo-match từ SRU. Tại bước nhảy disparity ngang, model có thể bỏ điểm hoặc lấy disparity của pixel kế bên. Các ô lỗ ngẫu nhiên lấy ý tưởng vùng thiếu liên tục từ baseline. Đây là các xấp xỉ tổng hợp. Các ngưỡng, xác suất và kích thước ô chưa hiệu chuẩn. Pixel không hợp lệ có giá trị `0.0` với `valid_mask=false`. [SRU, phụ lục B](https://journals.sagepub.com/doi/10.1177/02783649251401926) · [Baseline SRU](https://github.com/leggedrobotics/sru-depth-pretraining/blob/main/network/noise_utils/depth_noise_baseline.py) · [Quy ước Z16](https://github.com/realsenseai/librealsense/wiki/Projection-in-RealSense-SDK-2.0#depth-image-formats) |
| Nhiễu thời gian | Cộng thành phần disparity AR(1) theo từng pixel ảnh. Mặc định RMS 0,02 px và tương quan 0,75 mỗi frame. Đặt `temporal_sigma_px=0` để bỏ thành phần này. RealSense đo nhiễu theo thời gian như một đặc tính chất lượng. Dạng AR(1), hệ số và biên độ ở đây là giả định tổng hợp chưa fit. Đổi nhịp capture sẽ đổi thời gian tương quan tính bằng giây. [Datasheet, bảng 4-12](https://www.intelrealsense.com/wp-content/uploads/2022/04/Intel-RealSense-D400-Series-Datasheet-April-2022.pdf) · [RealSense high-speed capture](https://dev.realsenseai.com/docs/high-speed-capture-mode-of-intel-realsense-depth-camera-d435/) |

Mã parametric của SRU dùng lọc lân cận, pseudo-match, điền điểm và lượng tử hóa disparity. Baseline dùng nhiễu Gaussian theo mét, mặt nạ lỗ giãn rộng, salt-and-pepper, dịch ảnh và làm mờ. Profile huấn luyện RealSense của SRU dùng ảnh đã resize 53×30, focal 28 px, baseline 0,12 m và xác suất augmentation 0,9. Mô hình ngoại tuyến trong repo dùng NumPy và giữ mask cho các lỗ tạo trong quá trình augmentation. [SRU parametric](https://github.com/leggedrobotics/sru-depth-pretraining/blob/main/network/noise_utils/depth_noise.py) · [SRU baseline](https://github.com/leggedrobotics/sru-depth-pretraining/blob/main/network/noise_utils/depth_noise_baseline.py) · [YAML huấn luyện SRU](https://github.com/leggedrobotics/sru-depth-pretraining/blob/main/config/pretrain_realsense.yaml)

Đây là mô hình disparity gần đúng. Các thành phần IR/projector, vật liệu trong suốt/phản xạ, exposure, confidence của ASIC và preset firmware cần dữ liệu đo riêng nếu đưa vào nghiên cứu. Cần đo sai số mặt phẳng ở nhiều khoảng cách, fill rate theo cảnh và tương quan qua chuỗi tĩnh để hiệu chỉnh profile cho một rig cụ thể. [Mô phỏng active stereo của Zhang và cộng sự](https://arxiv.org/abs/2201.11924) · [Giao thức kiểm định](protocols/SIMULATION_VALIDATION_PROTOCOL.md)

## Dataset, tái lập và báo cáo

| Tệp trong `runs/<run_id>/` | Nội dung |
| --- | --- |
| `manifest.json`, `resolved.yaml` | ID, trạng thái kết thúc, commit, cờ dirty, fingerprint cấu hình/MJCF/asset, phiên bản Python, NumPy, MuJoCo, backend GL, profile hiệu chuẩn, model version, quy ước pixel invalid và engine seed. Các trường `depth_stream.seed`, `seed_scope` và `rng` của camera clean là `null`. |
| `observations.jsonl`, `observations/depth_*.npz` | Slot robot-visible và các frame nguồn. Mỗi NPZ v2 nén Deflate chứa `rgb` uint8, `depth_mm` uint16, `depth_unit_m=0.001`, `valid_mask` bool, ID frame và timestamp capture/available tính bằng ns. `captured_depth_indices` liệt kê khung ghi ở biên đó. `new_depth_indices` liệt kê khung mới sẵn sàng cho robot. |
| `observations/{lidar,imu,wheel_encoder,odometry}.jsonl` | Payload native và metadata mỗi mẫu của các stream đã bật. Reader trả kiểu `SensorObservation` để căn nhân quả và dựng feature downstream. |
| `scene.json` | Đích robot và hình học tĩnh 2D theo frame `world`, đơn vị mét. |
| `ground_truth/capture_visibility.jsonl` | Snapshot vật lý và visibility riêng RGB, Depth và LiDAR tại timestamp capture của từng stream. |
| `actions.jsonl` | Lệnh requested và limited tại mỗi tick. |
| `ground_truth.jsonl`, `ground_truth/depth_*.npz` | Pose, executed, contact, trạng thái kết thúc và clean depth cho kiểm định. Frame sạch ghép với frame đo theo episode ID, sample index và thời điểm capture. Mặt nạ lưu giữ các hit của renderer biểu diễn được bằng uint16 mm, kể cả hit ngoài dải đo camera. |
| `ground_truth/diagnostics.svg` | Khi bật `--report`, mở SVG để xem cặp ảnh cuối, hai mask, bản đồ sai khác giữa bản ghi và tham chiếu renderer, fill rate và RMS biến thiên của sai khác theo thời gian. Vùng sai số chỉ tính trên pixel hợp lệ ở các frame liên quan. |

Định dạng mới là `narrow_nav_rgbd_npz_v2`. Depth theo mét trong runtime được làm tròn đến mm khi ghi, với sai số lượng tử tối đa 0,5 mm cho điểm biểu diễn được. Giá trị 0 đi cùng mask false. Deflate bảo toàn byte của các mảng đã mã hóa. Reader Depth và công cụ báo cáo vẫn đọc được NPZ v1 lưu `depth_m` kiểu float32. Reader cặp RGB–Depth yêu cầu bản ghi có RGB.

Camera clean không rút số ngẫu nhiên. Cùng scene, trạng thái vật lý và stack render tái tạo cùng ảnh. Manifest ghi provenance để kiểm tra môi trường khi replay. Driver hoặc phiên bản phần mềm khác nhau có thể làm kết quả render thay đổi.

Kênh ground truth dành cho công cụ đánh giá và chẩn đoán. Khi đọc dữ liệu cho policy hoặc perception, đọc `observations.jsonl` và `observations/` cùng metadata hiệu chuẩn. Báo cáo dùng các frame đã thu để chẩn đoán, không tham gia vòng capture. [Schema episode và quy tắc công bố](schemas/EPISODE_SCHEMA.md) · [Reader stream số](../src/narrow_nav/dataset/raw_episode.py)

```bash
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/pytest -q tests/simulation/test_d435i_depth.py
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/pytest -q
.venv/bin/ruff check .
```
