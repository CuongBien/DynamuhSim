# Cấu trúc NarrowNav

## Có trong checkout

| Vị trí | Nội dung |
| --- | --- |
| `configs/` | Cấu hình Hydra cho mô phỏng, world, bề rộng hành lang, scenario, profile người, robot, sensor và smoke test. Các profile D435i, LiDAR và proprioception nằm trong `configs/sensors/`. Chỉ giữ các môi trường hành lang có bề rộng thông thủy $\ge 1{,}16\text{ m}$ (đủ cho robot Mecanum và người đi song song cộng $0{,}30\text{ m}$). |
| `sim/mujoco/` | World, MJCF actor, template và asset đang hoạt động. |
| `restore/` | Kho lưu trữ các môi trường hành lang hẹp hơn $1{,}16\text{ m}$ (`corridor_070`, `corridor_090`, `w070`, `w090`, nhóm `school_*`) cùng nguyên cấu trúc `configs/` và `sim/mujoco/worlds/` để khôi phục khi mở rộng sang nghiên cứu đi lùi tìm điểm nấp. |
| `src/narrow_nav/core/` | Kiểu dữ liệu và cổng v1, gồm `HumanControllerBackend`. |
| `src/narrow_nav/simulation/` | Runtime episode, bộ dựng world, mô hình nhiễu D435i và LiDAR, recorder depth và báo cáo kiểm định. Renderer và capture native nằm trong `simulation/mujoco/`. |
| `src/narrow_nav/visualization/`, `humans/` | Mã skin và animation dùng chung cùng demo Quaternius. |
| `experiments/social_navigation/vendor/` | Gitlink Python-RVO2 và SocNavGym để tham khảo khi tích hợp backend. |
| `tests/` | Kiểm thử đơn vị, tích hợp và mô phỏng. |

## Đang lên kế hoạch

Backend điều hướng người đặt ở `src/narrow_nav/humans/` theo hợp đồng của `core`. Mốc đầu là thực thi `scripted` qua runtime MuJoCo. Module dataset, dự báo, điều hướng và tích hợp ROS 2 thuộc các mốc sau. Khi ghi kết quả thực nghiệm, đặt cấu hình đã resolve, manifest và output dưới `runs/<run_id>/`. [Lộ trình](docs/ROADMAP.md) · [Ranh giới module](docs/architecture/01_MODULE_BOUNDARIES.md)
