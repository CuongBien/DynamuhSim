# NarrowNav Research

Dự án nghiên cứu dự đoán quỹ đạo di chuyển của người để cải thiện lập kế hoạch đường đi cho robot tự hành trong không gian hẹp. Nghiên cứu bắt đầu từ các tình huống như hành lang, cửa hẹp và giao cắt khuất tầm nhìn. MuJoCo là engine duy nhất để mô phỏng chuyển động và cảm biến.

Hướng hiện tại là Action-Conditioned World Model + MPPI trên robot Mecanum. Đặc tả P1–P5 bao gồm dự báo quỹ đạo người (M1), occupancy BEV tương lai (M2) và mức hợp tác H1–H3 (M3). [Lộ trình](docs/ROADMAP.md) · [Audit TASK 09.00](docs/reports/dataset/TASK_09_00_REPORT.md)

## Trạng thái

**Hiện tại.** Runtime MuJoCo headless hỗ trợ robot vi sai hoặc mecanum. Smoke chọn một backend người cho episode qua `humans=`, với các lựa chọn scripted, ORCA, SFM, AVM và CSM V2. Ba model sau dùng bridge JuPedSim. Python caller inject backend khi tạo engine để chạy profile active. `MuJoCoEngine()` giữ người tại pose spawn. Các profile cảm biến của Mecanum dùng được ở cả hai chế độ. [Runtime](docs/architecture/05_MUJOCO_RUNTIME.md) · [Môi trường backend](docs/setup/HUMAN_MODELS_ENV.md)

Thu dataset hành vi nghiên cứu sau khi kiểm định profile cảm biến và luồng ghi/đọc episode trên kịch bản dự kiến. [Tiến độ mô hình người](docs/reports/human_models/PROGRESS.md) · [Giao thức hành vi](docs/protocols/HUMAN_BEHAVIOR_PROTOCOL.md)

## Cài đặt và kiểm tra

> **Thành viên thu dữ liệu: bắt đầu tại [Hướng dẫn thu dữ liệu (notebook)](docs/setup/DATA_COLLECTION_GUIDE.ipynb).** Thu trên Colab: [Hướng dẫn Colab từng bước](docs/setup/COLAB_COLLECTION_GUIDE.md). Notebook đi từng bước: lấy mã nguồn, cài môi trường, kiểm tra, dry-run, thu theo lô 400 family, upload tar và `confirm-uploaded`, xử lý sự cố. Thành viên dùng Colab có thêm phần riêng.

Cài mọi môi trường của repository bằng một lệnh trên Ubuntu 24.04 x86_64. Phiên bản được ghim theo `uv.lock`, gồm CPython 3.12.3, MuJoCo 4.0.0, numpy 2.5.4, shapely 2.2.0, JuPedSim `1.4.2+task04u` và RVO2 đã khóa SHA-256, nên không phải tự xử lý xung đột thư viện. Hai tệp native lấy từ `MyDrive/DynamuhSim/native-inputs/`. [Script cài đặt](scripts/setup/install_environments.sh)

```bash
bash scripts/setup/install_environments.sh --native-inputs <thư mục native-inputs> \
     --dataset-inputs --jupyter --preflight
```

Script dựng `.venv` (pytest, ruff, công cụ) và `runs/native_runtime/venv` (thu dataset, pytest native, preflight), kiểm hash và phiên bản, thử render EGL. `--dataset-inputs` dựng plan `p1-v8` đã đóng băng; `--jupyter` tạo kernel cho notebook hướng dẫn; `--preflight` lưu bằng chứng `PASS_LOCAL`. Chạy pytest đầy đủ bằng interpreter native:

```bash
env -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl runs/native_runtime/venv/bin/python -B -m pytest -q
.venv/bin/ruff check .
```

Cài thủ công cho phát triển core (không gồm backend JuPedSim 04U native) chạy từ thư mục gốc của repository với Python 3.11 trở lên. Extra `sim` cài MuJoCo 4.0 trở lên. Extra `navigation` cài Shapely 2.2.0 để dựng đường tham chiếu hình học cho MPPI.

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -e '.[dev,sim,navigation]'
env -u DISPLAY -u WAYLAND_DISPLAY pytest -q
ruff check .
```

Nếu nâng cấp một `.venv` đang dùng MuJoCo 3.x, kích hoạt môi trường đó và chạy `python -m pip uninstall -y mujoco` trước khi cài lại `'.[dev,sim]'`. MuJoCo 4.0 tách binding và Studio thành các gói riêng. [Ghi chú nâng cấp MuJoCo 4.0](https://mujoco.readthedocs.io/en/latest/changelog.html#version-4-0-0-november-6-2026)

Để compose, kiểm tra và in cấu hình đã resolve, truyền override nhóm hoặc trường theo cú pháp Hydra.

```bash
narrow-nav-config worlds=corridor_120 scenarios=corridor_120 humans=scripted \
  seed=123 simulation.control_dt_ns=40000000
```

Lệnh trên resolve YAML cho hành lang rộng 1,20 m, bước điều khiển 40 ms, bước vật lý 2 ms và ngân sách episode 20 s. Dùng `--config-dir` khi gọi từ ngoài repository. Chuyển stdout vào `runs/<run_id>/resolved.yaml` để giữ bản YAML đã resolve. Tính SHA-256 trên chính các byte đã lưu để gắn vào metadata.

Trong cấu hình mẫu, `initial_pose` là `[x, y, yaw]`, `goal` là `[x, y]` và cả hai dùng frame `world`. Chiều dài theo X và chiều rộng thông thủy theo Y được đo từ tâm hành lang, với tọa độ tính bằng mét và yaw bằng radian.

`blind_corner` có một hốc nhường đường trước góc khuất. `passing_bay` là bài toán hành lang thẳng có hốc tránh. `build_world()` dựng MJCF từ cấu hình đã resolve. `inspect_world()` kiểm tra hình học đã biên dịch. [Báo cáo mô hình MuJoCo](docs/architecture/04_MUJOCO_MODELING.md)

Để xem scene trong cửa sổ MuJoCo, chạy lệnh sau trong phiên desktop có màn hình.

```bash
python -m narrow_nav.simulation.mujoco.view_world \
  worlds=corridor_120 scenarios=corridor_120 robots=mecanum_robot
```

Thêm cặp override world/scenario ở trên để đổi môi trường. Viewer mở từ trên xuống tại trạng thái ban đầu, tự căn theo kích thước world và ẩn hai bảng điều khiển. Cuộn chuột để zoom, kéo để đổi góc nhìn. Dùng Tab hoặc Shift+Tab để hiện lại các bảng.

Dùng `--focus-robot` để xem cận LiDAR SLAMTEC RPLIDAR C1M1 và trụ lắp camera RealSense D435i trên mecanum.

```bash
.venv/bin/python -m narrow_nav.simulation.mujoco.view_world --focus-robot robots=mecanum_robot
```

Để lái robot bằng bàn phím và xem trực tiếp camera depth D435i, chạy `teleop_depth` với cặp world/scenario cần thử. Bỏ override sẽ mở `corridor_120` với `mecanum_robot` và ngân sách 600 s. Với `sensors=d435i`, cửa sổ hiển thị scene bên trái, depth đã xử lý và ảnh sạch cùng mốc bên phải. Nhấn V để chuyển ô dưới sang mask hoặc sai số. Lệnh đi qua `step(RobotAction)` nên dùng limiter, timing và điều kiện kết thúc của runtime. Để lưu episode và báo cáo xem lại, dùng [recorder D435i](docs/MUJOCO_D435I_DEPTH.md).

```bash
.venv/bin/python -m narrow_nav.simulation.mujoco.teleop_depth \
  sensors=d435i worlds=hospital_easy scenarios=hospital_easy robots=mecanum_robot
```

W/S hoặc ↑/↓ để tiến/lùi, A/D đi ngang, Q/E hoặc ←/→ để quay, giữ Space để dừng, `-`/`=` để chỉnh tốc độ, R để reset, C để đổi chế độ camera, P để tạm dừng, H để xem trợ giúp, Esc để thoát. Episode dừng khi chạm tường nếu `experiments.terminate_on_contact=true`.

[Lệnh teleop D435i cho toàn bộ môi trường và các biến thể bề rộng](docs/MUJOCO_TELEOP_DEPTH.md#chọn-môi-trường)

### World chuyển từ DynamuhSim

Các world đang hoạt động gồm `corridor_120`, các mức `hospital_*` và `arena_*` dùng chung `MuJoCoEngine` với các world tham số (`corridor`, `corridor_i`, `corridor_l`, `intersection`, `blind_corner`, `passing_bay`). Các hành lang hẹp hơn ngưỡng đi song song $W_{\min} = 0{,}36 + 0{,}50 + 0{,}30 = 1{,}16\text{ m}$ (`corridor_070`, `corridor_090`, nhóm `school_*` 1,08 m và preset `w070`, `w090`) được lưu trữ nguyên vẹn trong [`restore/`](restore/README.md) để phục vụ nghiên cứu đi lùi tìm điểm nấp về sau. Chọn cặp world/scenario cùng tên.

```bash
.venv/bin/python -m narrow_nav.simulation.mujoco.view_world \
  worlds=corridor_120 scenarios=corridor_120 robots=mecanum_robot
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m narrow_nav.simulation.smoke \
  --ticks 40 --vx 0.35 worlds=corridor_120 scenarios=corridor_120 robots=mecanum_robot
```

Lệnh đầu mở trạng thái ban đầu để kiểm tra bố cục. Lệnh thứ hai điều khiển bánh robot qua runtime và chạy 1.000 bước vật lý. Với vòng điều khiển riêng, nạp cùng cấu hình vào `MuJoCoEngine.load()`, gọi `reset()` rồi truyền `RobotAction` có timestamp hiện tại vào `step()`. Dùng `experiments.duration_ns=90000000000` nếu cần ngân sách 90 s cho các hành trình dài. [Nguồn hình học, bảng world và giới hạn](docs/architecture/04_MUJOCO_MODELING.md#world-chuyển-từ-dynamuhsim)

### Ngữ cảnh bề rộng hành lang

Mọi môi trường hành lang đang hoạt động đều thỏa bề rộng thông thủy tối thiểu $W_{\min} = 2 r_{\text{robot}} + 2 r_{\text{human}} + 0{,}30 = 1{,}16\text{ m}$ để robot Mecanum (`0,36 m`) và người (`0,50 m`) đi song song qua nhau. Dùng `corridor_120` cho hành lang thẳng 30 m rộng 1,20 m. Ba mức hospital dùng cùng mặt bằng hành lang 3 m, 12 ghế chờ ngoài phòng và 10 hốc nhường đường xen kẽ hai bên.

Với `blind_corner` và `passing_bay`, thêm `corridor_width=w120` để chọn thông thủy 1,20 m. Bỏ override để dùng kích thước gốc (`1,60 m` và `1,40 m`). Các preset `w070`, `w090` và các world trường học (`school_*`, 1,08 m) nằm trong [`restore/`](restore/README.md).

```bash
.venv/bin/python -m narrow_nav.simulation.mujoco.view_world \
  worlds=blind_corner scenarios=blind_corner robots=mecanum_robot corridor_width=w120
```

[Lệnh mở và kiểm tra từng world](docs/MUJOCO_WORLD_COMMANDS.md) · [Ma trận và cách đo](docs/architecture/04_MUJOCO_MODELING.md#ngữ-cảnh-bề-rộng-hành-lang)

### Mẫu người Quaternius

Runtime và viewer dùng mặc định mesh nam/nữ Quaternius đã đóng gói trong checkout. Animation người theo pose XY/yaw của body vật lý và chuyển động thực thi. Profile stationary dùng animation đứng chờ. Hình trụ collision nằm trong nhóm hiển thị ẩn. Dùng `simulation.human_visuals=proxy` để xem lại hình trụ minh họa hoặc chạy cấu hình gọn hơn khi chỉ đo vật lý.

```bash
.venv/bin/python -m narrow_nav.simulation.mujoco.view_world --focus-human human_01 \
  worlds=corridor_120 scenarios=corridor_120 robots=mecanum_robot
```

Dùng chuột để xoay và zoom quanh người. Hãy bỏ `--focus-human` để mở toàn cảnh. `arena_rvo2` có cả hai mẫu nam/nữ. Trong hospital, dùng `--focus-human hospital_waiting_n_01_1` để xem một người ngồi chờ. [Mô hình render, collision và nguồn tài nguyên](docs/architecture/04_MUJOCO_MODELING.md#hình-ảnh-người-quaternius)

Chạy smoke test headless 1.000 bước cho từng drivetrain.

```bash
env -u DISPLAY -u WAYLAND_DISPLAY python -m narrow_nav.simulation.smoke --ticks 40 --vx 0.35
env -u DISPLAY -u WAYLAND_DISPLAY python -m narrow_nav.simulation.smoke --ticks 40 --vy 0.25 robots=mecanum_robot
```

Chạy cả mecanum, người scripted và D435i trong một runtime headless với EGL.

```bash
env -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl python -m narrow_nav.simulation.smoke \
  --ticks 4 --vx 0.3 robots=mecanum_robot humans=scripted sensors=d435i
```

`MuJoCoEngine` hỗ trợ `load`, `reset`, `step`, `stop`, đọc observation/ground truth/metadata và `close`. Cảm biến được bật theo profile Hydra trên `robots=mecanum_robot`. Mọi luồng mô phỏng thu clean, còn baseline dùng dead-reckoning từ encoder và IMU native. [Chính sách cảm biến clean](docs/architecture/05_MUJOCO_RUNTIME.md#cảm-biến-clean-và-odometry) [API runtime](docs/architecture/05_MUJOCO_RUNTIME.md)

- Các profile D435i thu đồng thời RGB và Depth clean gốc `640×480` (W×H). Recorder lưu RGB `uint8` và Depth `uint16` mm cùng mask, hiệu chuẩn và timestamp, nén NPZ lossless. Profile `d435i_vga` mặc định thu `30 fps`, trễ công bố `40 ms`. Phép biến đổi từ ảnh nguồn do researcher chọn khi huấn luyện. [Profile D435i](docs/MUJOCO_D435I_DEPTH.md#chọn-profile-cảm-biến) · [Cấu hình tiền xử lý](configs/dataset/rgbd_preprocessing_v1.yaml)
- Dùng `sensors=full_p22_vga` để thu RGB, Depth, LiDAR, IMU, encoder và odometry cùng GT, lệnh, đích, bản đồ tĩnh và visibility theo cảm biến. Chọn feature, tensor và đầu ra World Model trong ablation training. [Lệnh thu episode đầy đủ](docs/MUJOCO_D435I_DEPTH.md#chạy-một-episode)
- `sensors=d435i_lidar_p22` ghép cặp RGB–Depth gốc ở `20 Hz` với LiDAR SLAMTEC RPLIDAR C1M1 2D `360°`, `500` tia/vòng, `10 Hz`, `0,05–8,0 m`. [Thiết kế LiDAR](docs/architecture/05_MUJOCO_RUNTIME.md#lidar-2d-rplidar-c1m1)
- `sensors=full_p22` hoặc `sensors=full_p22_vga` bổ sung IMU, encoder bánh và odometry. Dùng `'simulation.observation_sensors=[depth,lidar,imu,wheel_encoder,odometry]'` để bật đủ năm kênh. [Bảng profile](docs/MUJOCO_D435I_DEPTH.md#chọn-profile-cảm-biến)

## Tài liệu

| Nội dung | Tài liệu |
| --- | --- |
| Trạng thái triển khai và thứ tự công việc | [Lộ trình](docs/ROADMAP.md), [Cấu trúc checkout](Architect.md) |
| Phạm vi hệ thống, quyền sở hữu và luồng dữ liệu | [Tổng quan](docs/architecture/00_SYSTEM_OVERVIEW.md), [Ranh giới module](docs/architecture/01_MODULE_BOUNDARIES.md), [Luồng dữ liệu](docs/architecture/02_DATA_FLOW.md), [Quy tắc phụ thuộc](docs/architecture/03_DEPENDENCY_RULES.md) |
| Dữ liệu giữa các module | [State và action](docs/schemas/STATE_AND_ACTION_SCHEMA.md), [Episode](docs/schemas/EPISODE_SCHEMA.md) |
| Giả thuyết và đối chứng | [Mục tiêu](docs/research/RESEARCH_OBJECTIVES.md), [Câu hỏi](docs/research/RESEARCH_QUESTIONS.md), [Ma trận baseline](docs/research/BASELINE_MATRIX.md) |
| Thiết kế thí nghiệm và điều kiện nghiệm thu | [Hành vi người](docs/protocols/HUMAN_BEHAVIOR_PROTOCOL.md), [Kiểm định mô phỏng](docs/protocols/SIMULATION_VALIDATION_PROTOCOL.md) |
| Quyết định và thứ tự triển khai | [ADR MuJoCo](docs/decisions/ADR-0001-mujoco-only.md), [Lộ trình](docs/ROADMAP.md) |
| Làm việc trong repository | [Quy tắc cho Codex](AGENTS.md), [Hướng dẫn đóng góp](CONTRIBUTING.md) |
| Thu dữ liệu nhóm và cài môi trường | [Hướng dẫn thu dữ liệu (notebook)](docs/setup/DATA_COLLECTION_GUIDE.ipynb), [Hướng dẫn Colab](docs/setup/COLAB_COLLECTION_GUIDE.md), [Script cài đặt](scripts/setup/install_environments.sh), [Báo cáo đóng băng p1-v8](docs/reports/dataset/FREEZE_P1V8_REPORT.md) |
