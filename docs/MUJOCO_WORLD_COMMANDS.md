# Lệnh mở từng môi trường trong MuJoCo

Chạy từ thư mục gốc dự án trong phiên desktop có màn hình. Mỗi dòng lệnh mở một cửa sổ MuJoCo với robot mecanum. Viewer hiển thị vị trí xuất phát của robot và người. Cuộn chuột để zoom, kéo chuột để đổi góc nhìn. Đóng cửa sổ trước khi chạy lệnh tiếp theo.

Để lái robot và xem ảnh D435i đã xử lý, dùng danh sách teleop có đủ các world, kể cả nhóm arena. [Lệnh teleop D435i](MUJOCO_TELEOP_DEPTH.md#chọn-môi-trường)

```bash
cd ~/nav_ws
```

Danh sách gồm hành lang cố định `corridor_120`, ba mức bệnh viện, `blind_corner`, `passing_bay` (gốc và `corridor_width=w120`) và ba môi trường tham số chuẩn (`corridor_i`, `corridor_l`, `intersection`). Mọi môi trường hành lang đang hoạt động đều thỏa ngưỡng đi song song tối thiểu $W_{\min} = 2(0{,}18) + 2(0{,}25) + 0{,}30 = 1{,}16\text{ m}$. Các môi trường hẹp hơn (`corridor_070`, `corridor_090`, nhóm `school_*` 1,08 m và preset `w070`, `w090`) được lưu trữ trong [`restore/`](../restore/README.md). Các world `arena_obstacle`, `arena_dataset` và `arena_rvo2` nằm trong danh sách teleop. Bề rộng hành lang đo giữa hai mặt tường ở đoạn trống. Chỉ các mục có `corridor_width` mới dùng preset. [Chi tiết về hình học và các bố cục dùng chung](architecture/04_MUJOCO_MODELING.md#ngữ-cảnh-bề-rộng-hành-lang)

## Góc khuất và hốc tránh

### `blind_corner`

Hành lang chữ L với hai nhánh cùng bề rộng (gốc 1,60 m). Hốc nhường đường có miệng rộng 1,20 m và sâu 1,10 m, mở về phía +Y trước góc rẽ. Tâm miệng hốc ở X = 1,20 m.

```bash
# Gốc 1,60 m
.venv/bin/python -m narrow_nav.simulation.mujoco.view_world worlds=blind_corner scenarios=blind_corner robots=mecanum_robot
# 1,20 m
.venv/bin/python -m narrow_nav.simulation.mujoco.view_world worlds=blind_corner scenarios=blind_corner robots=mecanum_robot corridor_width=w120
```

### `passing_bay`

Hành lang có hốc tránh rộng thêm 1,00 m (gốc 1,40 m).

```bash
# Gốc 1,40 m
.venv/bin/python -m narrow_nav.simulation.mujoco.view_world worlds=passing_bay scenarios=passing_bay robots=mecanum_robot
# 1,20 m
.venv/bin/python -m narrow_nav.simulation.mujoco.view_world worlds=passing_bay scenarios=passing_bay robots=mecanum_robot corridor_width=w120
```

## Hành lang thẳng 30 m

Hai tường dọc và hai tường đầu tạo một hành lang có bề rộng cố định theo ID. (`corridor_070` và `corridor_090` đã chuyển vào [`restore/`](../restore/README.md).)

### `corridor_120` · 1,20 m

```bash
.venv/bin/python -m narrow_nav.simulation.mujoco.view_world worlds=corridor_120 scenarios=corridor_120 robots=mecanum_robot
```

## Bệnh viện · hành lang 3,00 m

Ba mức mật độ dùng cùng mặt bằng với 20 cửa phòng, 12 ghế chờ đặt ngoài cửa và 10 hốc nhường đường riêng. Mỗi hốc rộng 1,30 m, sâu 1,20 m. Ghế và người ngồi làm giảm khoảng trống cục bộ. Chọn mật độ qua cặp world/scenario, với 10 người ngồi cố định ở cả ba mức.

### `hospital_easy` · 6 người trong scenario

```bash
.venv/bin/python -m narrow_nav.simulation.mujoco.view_world worlds=hospital_easy scenarios=hospital_easy robots=mecanum_robot
```

### `hospital_medium` · 12 người trong scenario

```bash
.venv/bin/python -m narrow_nav.simulation.mujoco.view_world worlds=hospital_medium scenarios=hospital_medium robots=mecanum_robot
```

### `hospital_hard` · 20 người trong scenario

```bash
.venv/bin/python -m narrow_nav.simulation.mujoco.view_world worlds=hospital_hard scenarios=hospital_hard robots=mecanum_robot
```

Mở cận hốc đầu tiên phía bắc, gần X = −23,50 m.

```bash
.venv/bin/python -m narrow_nav.simulation.mujoco.view_world --focus-bay n_01 worlds=hospital_hard scenarios=hospital_hard robots=mecanum_robot
```

Mở cận một người ngồi chờ trên ghế phía hành lang.

```bash
.venv/bin/python -m narrow_nav.simulation.mujoco.view_world --focus-human hospital_waiting_n_01_1 worlds=hospital_hard scenarios=hospital_hard robots=mecanum_robot
```

## Ba môi trường tham số chuẩn (Ngã 4, Chữ L, Chữ I)

Ba cặp `worlds`/`scenarios` chuẩn dùng tham số `worlds.width_m` (`1.2`, `1.5`, `2.1` m — thỏa ngưỡng đi song song $\ge 1{,}16\text{ m}$) và `worlds.length_m` (`5`, `10`, `15`, `20` m), tổng cộng 36 tổ hợp:

- `corridor_i`: hành lang thẳng chữ I, dài `worlds.length_m`, rộng `worlds.width_m` (mặc định `1,5 m`).
- `corridor_l`: hành lang chữ L (hai nhánh Tây và Bắc vuông góc tại `(0, 0)`), mỗi nhánh dài `worlds.length_m`, rộng `worlds.width_m` (mặc định `1,5 m`).
- `intersection`: giao lộ ngã 4 đối xứng tại `(0, 0)`, mỗi nhánh dài `worlds.length_m`, rộng `worlds.width_m` (mặc định `1,5 m`).

Ví dụ mở một cấu hình cụ thể trong viewer, lái bằng teleop D435i, hoặc kiểm tra headless với `smoke`:

```bash
# Giao lộ ngã 4 · rộng 1,2 m · mỗi nhánh dài 5 m
.venv/bin/python -m narrow_nav.simulation.mujoco.view_world \
  worlds=intersection scenarios=intersection robots=mecanum_robot \
  worlds.width_m=1.2 worlds.length_m=5.0

# Hành lang chữ L · teleop + D435i · rộng 1,5 m · mỗi nhánh dài 15 m
.venv/bin/python -m narrow_nav.simulation.mujoco.teleop_depth sensors=d435i \
  worlds=corridor_l scenarios=corridor_l worlds.width_m=1.5 worlds.length_m=15.0

# Hành lang thẳng chữ I · headless smoke · rộng 2,1 m · dài 20 m
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m narrow_nav.simulation.smoke \
  --ticks 40 --vx 0.35 worlds=corridor_i scenarios=corridor_i \
  robots=mecanum_robot worlds.width_m=2.1 worlds.length_m=20.0
```

Chạy lần lượt toàn bộ 36 tổ hợp (mở viewer từng môi trường, đóng cửa sổ để chuyển sang môi trường kế tiếp):

```bash
for env_name in intersection corridor_l corridor_i; do
  for w in 1.2 1.5 2.1; do
    for l in 5 10 15 20; do
      echo "=== $env_name | width=${w}m | length=${l}m ==="
      .venv/bin/python -m narrow_nav.simulation.mujoco.view_world \
        "worlds=$env_name" "scenarios=$env_name" robots=mecanum_robot \
        "worlds.width_m=$w" "worlds.length_m=$l"
    done
  done
done
```

Chạy kiểm tra headless toàn bộ 36 tổ hợp qua `smoke`:

```bash
for env_name in intersection corridor_l corridor_i; do
  for w in 1.2 1.5 2.1; do
    for l in 5 10 15 20; do
      echo "=== $env_name | width=${w}m | length=${l}m ==="
      env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m narrow_nav.simulation.smoke \
        --ticks 20 --vx 0.35 "worlds=$env_name" "scenarios=$env_name" \
        robots=mecanum_robot "worlds.width_m=$w" "worlds.length_m=$l"
    done
  done
done
```

## Kiểm tra cấu hình trước khi triển khai hành vi

Ví dụ xuất cấu hình đã resolve và chạy smoke headless cho `hospital_hard` với cùng seed. Chạy từ thư mục gốc dự án. `smoke.json` chứa thống kê kiểm tra runtime. Pilot dataset có điều kiện nghiệm thu riêng ở TASK 04C. [Lộ trình](ROADMAP.md)

```bash
mkdir -p runs/hospital_hard_seed42
.venv/bin/narrow-nav-config worlds=hospital_hard scenarios=hospital_hard robots=mecanum_robot seed=42 > runs/hospital_hard_seed42/resolved.yaml
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m narrow_nav.simulation.smoke --ticks 40 --vx 0.35 worlds=hospital_hard scenarios=hospital_hard robots=mecanum_robot seed=42 > runs/hospital_hard_seed42/smoke.json
```

- Trong mã chạy thí nghiệm, dùng `compose_config(overrides=...)`, `MuJoCoEngine.load(config)`, `reset()` và `step(RobotAction)`. Controller robot nhận `Observation`. Dùng `GroundTruthState` qua kênh riêng cho nhãn và đánh giá.
- Người trong `scenarios.humans` có ID, spawn và goal theo hệ tọa độ `world`. Runtime hiện tại giữ họ tại spawn. Chuyển động theo goal cần backend được kết nối qua hợp đồng của dự án. Người ngồi chờ hospital thuộc `worlds.human_props`, là hình học collision tĩnh và không nằm trong `GroundTruthState.humans`.
- Các ID hospital vẫn được dùng sau khi đổi bố cục và mật độ. Dùng fingerprint model/MJCF từ `engine.get_metadata()` để phân biệt các phiên bản bố cục. Khi triển khai bộ ghi, lưu fingerprint, seed, cấu hình đã resolve và phiên bản MuJoCo theo manifest. [Schema episode](schemas/EPISODE_SCHEMA.md) · [Giao thức đối chứng](protocols/HUMAN_BEHAVIOR_PROTOCOL.md)
