# D-WORLD · Họ world và độ đa dạng hình học P1

D-WORLD mở rộng catalog `p1/v2` bằng các hành lang rộng, giao lộ và các mẫu phòng OS lấy cảm hứng từ nghiên cứu điều hướng người. Đơn vị đếm hình học là `geometry_sha256` của không gian đi lại biên dịch từ MuJoCo. Chỉ số lượt lặp và tỷ lệ NC dùng family của kế hoạch. [Quyết định D-WORLD](../../research/RESEARCHER_DECISION_REGISTER.md#3d-d-world--2026-12-08)

## Điều kiện hình học và sàng lọc

| Họ world | Phạm vi lấy mẫu | Điều kiện |
| --- | --- | --- |
| FA_WIDE | Hành lang danh định 2,4 / 3,0 / 3,6 m, dài 10–18 m, 2–4 người | Hai luồng ngược chiều. Làn và roster theo D13-A và E1. [Thí nghiệm dòng người](https://arxiv.org/abs/1710.10263), [HuNavSim](https://arxiv.org/abs/2305.01303) |
| OT_WIDE | Cùng ba lớp hành lang rộng, 1–3 người | Giữ ba subtype OT, vị trí dọc làn cấp theo hash. [HuNavSim](https://arxiv.org/abs/2305.01303) |
| MG_WIDE | Cùng ba lớp hành lang rộng, 2–4 người | Nhóm cùng chiều hoặc hai luồng. Mỗi làn giữ thứ tự dọc giữa điểm đầu và điểm đích. [Thí nghiệm dòng người](https://arxiv.org/abs/1710.10263) |
| IN_JUNCTION | Sáu width cũ, nhánh dài 3,9–5,0 m, tối đa tám bố cục mới mỗi width | Góc giữa hai quỹ đạo đến giao lộ thay đổi theo vị trí đầu/cuối trên nhánh. Sàn và khối góc đơn giản hóa biên va chạm để JuPedSim lập lưới được. Chỉ thuộc `test_ood` trục card. [HuNavSim](https://arxiv.org/abs/2305.01303) |
| OS_CIRCLE | 3–8 người, bán kính 3–5 m và không vượt `(min(room) − 2)/2` | Start/goal robot đối xứng tâm trên vòng. Dịch hai đầu đoạn người theo tiếp tuyến, tổng độ lệch mỗi đầu tối đa 0,50 m, kể cả jitter spawn. Ô 6 × 8 m thiếu bề rộng để đặt vòng. [CrowdNav](https://arxiv.org/abs/1809.08835) |
| OS_SQUARE | 3–8 người, điểm trong phòng theo hash | Ít nhất hai đoạn đi cắt đường robot trong 1,50 m kể từ trung điểm đường robot. Dùng khoảng cách giữa các quỹ đạo thẳng để tránh dồn người vào cùng điểm cùng lúc. [CrowdNav](https://arxiv.org/abs/1809.08835) |
| OS_STATIC | 1–4 người đứng và 1–3 người cắt ngang | Người đứng là proxy trụ bán kính 0,25 m ở vùng chờ, với skin cố định ở clip idle. Robot phải duy trì clearance E2.4. [CrowdNav](https://arxiv.org/abs/1809.08835), [Arena 4.0](https://arxiv.org/abs/2409.12471) |
| OS_CLUTTER | 3–12 hộp có cạnh 0,4–0,8 m, phủ 5–25% diện tích phòng, 0–3 người cắt ngang | Đặt bằng lấy mẫu Poisson disk theo hash. Hai witness qua cùng cổng tĩnh và động. Ngưỡng thông thủy tĩnh dọc witness là đường kính robot cộng hai lần biên an toàn. [BARN](https://arxiv.org/abs/2008.13315), [Arena 4.0](https://arxiv.org/abs/2409.12471) |

Ứng viên được compile bằng P1 hiện có, xác minh E1, kiểm chứng witness E2 và replay native. Cổng giữ giới hạn tìm witness 60 s CPU. NC phải tới đích, giữ biên guard và đạt kiểm tra tĩnh. Các backend hợp tác được ghi riêng theo luật B4, với ngưỡng guard 250 bước con mỗi người. Phép chọn không dùng kết quả MPPI. FA và BC danh định 0,90 m vẫn trống do cổng lời giải. Ta giữ ca đối chứng ND trong catalog và cấp 0 family.

**Quyết định tạm.** Với OS_CIRCLE, hai đầu đoạn người dùng cùng offset tiếp tuyến quanh hai điểm đối xứng danh định. Cách này giữ giới hạn perturbation và giảm việc các walker NC đi qua cùng tâm ở cùng một nhịp. Hash của lần rút phụ thuộc mẫu, phòng, trial và tên trường. Thứ tự lô và số worker có thể đổi mà thứ tự quyết định vẫn theo hash trong từng ô.

**Quyết định tạm.** P1 lưu vùng lối vào ở hai cạnh ngắn, vùng chờ sát hai cạnh dài và vùng cắt ở giữa phòng. Các case mới của P1 lấy điểm trực tiếp từ vùng hoặc dùng lấy mẫu loại bỏ theo vùng để giữ cấu trúc tương tác sẵn có. Bảng vùng của mọi case OS nằm ngoài payload case để giữ nguyên các bản ghi kế thừa. OS_CLUTTER dùng hộp trục song song XYZ, dạng đã được biểu diễn bằng đa giác tĩnh khi chuyển sang JuPedSim. [Arena 4.0](https://arxiv.org/abs/2409.12471), [BARN](https://arxiv.org/abs/2008.13315)

## Môi trường và cách tái lập

Lượt đo local dùng MuJoCo 4.0.0, Shapely 2.2.0, JuPedSim 1.4.2+task04u được kiểm SHA-256 và venv cô lập. MuJoCo giới hạn môi trường mô phỏng headless. Phép qualify chạy tiến trình `spawn`, trần không gian địa chỉ 4 GiB mỗi worker. Từ lượt D-LAYOUT và chi phí replay mẫu, ước lượng ban đầu cho P0 là 2–3 giờ với 15 worker. Lưu witness và replay theo từng khóa job tại `runs/d_world/` để tiếp tục. Các lô chọn năm rank hash mỗi lần, ghi số thử, số replay, số chấp nhận và RSS đỉnh.

```bash
env -u DISPLAY -u WAYLAND_DISPLAY OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  runs/d_world_venv/bin/python -m scripts.dataset.world_diversity \
  --work-dir runs/d_world --workers 15 --batch-rounds 5
```

Nếu cần chuyển qualification sang Colab, notebook dùng đúng bundle và kiểm lại phiên bản native trước khi resume journal khớp fingerprint. Lượt dry-run chẩn đoán của notebook lấy một episode tự nhiên mỗi ô có quota trong plan cùng 60 case theo hash. D19-PARITY so 12 trial giữa hai nền tảng để chẩn đoán. Dataset của từng split dùng nền tảng duy nhất và ghi dấu nền tảng khi thu. [Notebook](../../../scripts/colab/d_env_colab.ipynb)

Lượt P0 hoàn tất sau 22 lô với 332 case mới đạt và 499 ứng viên bị loại. Bản kiểm tra nội bộ gồm 886 case và 871 hình học. Hai lần dựng từ cùng journal với `PYTHONHASHSEED=17` và `84` trùng từng byte. `pytest -q tests/dataset/test_world_diversity.py` với bản kiểm tra nội bộ đạt 9 pass. Bộ dataset ban đầu đạt 184 pass và 2 skip dành cho catalog chưa phát hành. Kiểm thử hồi quy E6 đạt 11 pass. Witness và các replay NC/hợp tác của sáu họ P0 đều khớp từng byte trên mẫu chạy lạnh.

P1 đọc journal hoàn chỉnh của P0 để loại trùng cùng các case đã qua cổng. Ước lượng trước P1 là 1–2 giờ local với 15 worker, dựa trên 0–3 người di động mỗi cảnh và nhật ký chi phí P0.

## Việc cần chốt cho v1.1

- Bottleneck xếp hàng đơn chờ quyết định thay đổi E1. Approaching và Accompanying chờ hành vi backend. OS_MIRROR và nhiễu tham số hành vi kiểu HuNavSim 2.0 chờ chốt nghiên cứu.
- P2 floorplan và randomization ngoại hình được xem xét sau P0–P1 theo ngân sách. P2-B cần bằng chứng LiDAR và Depth giống từng bit và chỉ RGB thay đổi. [ProcTHOR](https://arxiv.org/abs/2206.06994), [HSSD](https://arxiv.org/abs/2306.11290)
