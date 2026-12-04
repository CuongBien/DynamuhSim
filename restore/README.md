# Thư mục lưu trữ môi trường hành lang hẹp (`restore/`)

Thư mục này lưu giữ nguyên trạng các cấu hình Hydra (`configs/`) và mô hình MuJoCo (`sim/mujoco/worlds/`) của các môi trường hành lang **chưa thỏa điều kiện người và robot đi qua nhau song song** ở giai đoạn nghiên cứu hiện tại, phục vụ mở rộng nghiên cứu sau này (robot đi lùi tìm hốc nhường đường / điểm nấp trên hành lang).

## Tiêu chí lọc hiện hành

Ngưỡng bề rộng thông thủy tối thiểu để robot `mecanum_robot` và người đi qua nhau song song có dự phòng `0,30 m`:

$$W_{\min} = d_{\text{robot}} + d_{\text{human}} + 0{,}30 = 2 \times 0{,}18 + 2 \times 0{,}25 + 0{,}30 = 1{,}16\text{ m}$$

- `mecanum_robot`: bán kính guard `0,18 m` (`configs/robots/mecanum_robot.yaml`, đường kính `0,36 m`).
- `human_profile`: bán kính trụ va chạm `0,25 m` (`configs/scenarios/head_on.yaml` và `sim/mujoco/models/humans/pedestrian.xml`, đường kính `0,50 m`).

Mọi môi trường hành lang hoặc preset bề rộng có thông thủy `< 1,16 m` đều được chuyển vào đây, giữ nguyên cấu trúc thư mục tương đối so với gốc repository.

## Danh mục tệp đã lưu trữ

| Nhóm | ID | Bề rộng thông thủy gốc | Tệp trong `restore/` |
| --- | --- | ---: | --- |
| Hành lang thẳng 30 m | `corridor_070` | `0,70 m` | `configs/worlds/corridor_070.yaml`, `configs/scenarios/corridor_070.yaml`, `sim/mujoco/worlds/corridor_070/main.xml` |
| Hành lang thẳng 30 m | `corridor_090` | `0,90 m` | `configs/worlds/corridor_090.yaml`, `configs/scenarios/corridor_090.yaml`, `sim/mujoco/worlds/corridor_090/main.xml` |
| Preset `corridor_width` | `w070`, `w090` | `0,70 m`, `0,90 m` | `configs/corridor_width/w070.yaml`, `configs/corridor_width/w090.yaml` |
| Trường học có hốc nhường | `school_arena` | `1,08 m` | `configs/worlds/school_arena.yaml`, `configs/scenarios/school_arena.yaml`, `sim/mujoco/worlds/school_arena/main.xml` |
| Trường học có hốc nhường | `school_arena_1` | `1,08 m` | `configs/worlds/school_arena_1.yaml`, `configs/scenarios/school_arena_1.yaml`, `sim/mujoco/worlds/school_arena_1/main.xml` |
| Trường học có hốc nhường | `school_arena_hunav` | `1,08 m` | `configs/worlds/school_arena_hunav.yaml`, `configs/scenarios/school_arena_hunav.yaml`, `sim/mujoco/worlds/school_arena_hunav/main.xml` |
| Trường học có hốc nhường | `school_floor`, `school_floor_baseline` | `1,08 m` | `configs/worlds/school_floor.yaml`, `configs/scenarios/school_floor.yaml`, `configs/scenarios/school_floor_baseline.yaml`, `sim/mujoco/worlds/school_floor/main.xml` |

## Cách khôi phục khi mở rộng nghiên cứu đi lùi / tìm điểm nấp

Chạy từ thư mục gốc repository để chép toàn bộ cấu hình và MJCF trở lại đúng vị trí ban đầu:

```bash
cp -a restore/configs/. configs/
cp -a restore/sim/. sim/
```

Hoặc khôi phục từng môi trường riêng lẻ theo đúng đường dẫn tương ứng (ví dụ `school_floor` cần cả `school_arena.yaml` vì kế thừa `defaults: [school_arena, _self_]`, và `school_arena_hunav/main.xml` có `<include file="../school_arena/main.xml" />`).
