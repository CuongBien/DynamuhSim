# TASK 09.00E — Local & Colab runtime preflight

**Entry:** 09.00 (phần liên quan runtime)

**Objective:** Xác minh khả năng chạy native trên cả hai nền tảng trước khi đầu tư pipeline.

## Hợp đồng thực thi chung (bắt buộc)

Bạn là Senior Robotics Research/Software Engineer. Thực thi TASK này trên workspace hiện tại của CuongBien/DynamuhSim, nhánh phát triển dựa trên `mujoco`, không chỉ lập kế hoạch. Đọc `AGENTS.md`, báo cáo/gate của task phụ thuộc và mã nguồn liên quan trước khi sửa. Ghi Git SHA, dirty status, môi trường, resolved config và lệnh thực tế; bảo toàn thay đổi của người dùng, không reset/stash/xóa dữ liệu, không commit/push tự động. Nếu dependency chưa đạt, ghi BLOCKED và chỉ hoàn thành phần độc lập an toàn. Không chạy production dataset hoặc huấn luyện WM nếu task không yêu cầu.

Nguồn chuẩn: `/home/haduckien/nav_ws/docs/research/PBL6_DATASET_SPECIFICATION.docx` (P1, P2.1, P2.2, P2.3, P3, P4, P5); đọc file gốc và matrix triển khai khi có. Không tự thiết kế lại schema, không thêm modality/head/scenario taxonomy vô căn cứ. H1–H3 là mức hợp tác được cấu hình, không phải nhãn phản ứng thực tế mỗi tick. M1 dự báo người, M2 future BEV, M3 cooperation. Các đề xuất chưa chốt phải ghi decision register, không coi như phê duyệt. Nếu thiếu tài liệu hoặc công thức cần thiết, nêu rõ và chặn đúng phần phụ thuộc. Định hướng MPPI không WM trước; không tìm hốc nhường đường, không triển khai recovery lùi chủ động trong baseline hiện tại; không xóa fixture cũ. Quy ước giới hạn tiến/lùi, yaw, lateral motion và geometry có hốc tự nhiên cần được ghi rõ trong config đã duyệt; không suy diễn cấm mọi vx âm ở mọi frame. Không làm yếu baseline để tạo lợi thế cho WM.

Giữ MuJoCo là engine; kế thừa core, adapter, runtime, human backend, seed/provenance, benchmark và test cũ. Tách observation, action biết tại thời điểm quyết định, GT và QA. GT chỉ tạo nhãn/đánh giá (và nội bộ simulator/human backend đã khai báo), không rò vào robot policy/WM inference. Bản ghi gốc giữ nhịp native, dataset 10 Hz, history 21 observation/20 interval, future 30 interval/30 state. Giữ timestamp capture/available/apply, frame, actor ID, mask. Không dùng plan chưa thực thi làm nhãn; candidate phải có trước anchor, nhãn action-conditioned phải khớp can thiệp thực thi và convention command đã khóa. Không giả lập future sau terminal. Phân biệt mission outcome với data quality và infrastructure failure.

Mỗi logical episode có định danh/seed/config/split ổn định, attempt riêng; không phụ thuộc worker, nền tảng hay batch size. Không ghi đè episode đã nghiệm thu. Local và Colab dùng cùng release/plan; khác biệt môi trường phải được kiểm định hoặc cách ly. Ghi dữ liệu bền vững trước khi công bố COMPLETED. Các batch/size/checkpoint do researcher cấu hình, không hard-code 100/2000/10000. Các tập đánh giá cố định khi so sánh data scaling.

Thực hiện test theo đúng cấp: unit, MuJoCo simulation, integration, regression tùy task. Dùng môi trường repo và lệnh README (ví dụ `env -u DISPLAY -u WAYLAND_DISPLAY pytest -q`, `ruff check .`); ghi actual commands, số pass/fail/skip, nguyên nhân, log/fixture. Không sửa test để che lỗi, không báo PASS cho test chưa chạy hoặc chỉ mock thay native. Test lớn logic được dùng fixture nhẹ nhưng native gate phải chạy thật. Chốt các tolerance/threshold có căn cứ trước khi nghiệm thu; không bịa số hoặc tự chọn ngưỡng khoa học chưa duyệt. Mọi thiếu sót ghi rõ.

Đầu ra mỗi task: code/config/test tối thiểu cần thiết, cập nhật tài liệu hiện có khi cần, báo cáo `docs/reports/dataset/TASK_<ID với dấu chấm thay bằng dấu gạch dưới>_REPORT.md` (hoặc vị trí tương đương đang dùng) gồm scope, entry checks, thay đổi file/symbol, provenance, test results, artifact paths, limitations, quyết định cần xác nhận, exit status `PASS`, `READY_WITH_LIMITATIONS` hoặc `BLOCKED`. PASS chỉ khi mọi gate bắt buộc đạt; limitation không được che blocker. Kết thúc bằng tóm tắt tiếng Việt. Không tự chạy task kế tiếp.

## Work packages

- Kiểm Python/MuJoCo/JuPedSim/RVO2, lock/dependency, patch native JuPedSim 04S/04U theo hướng dẫn repo, asset/hash, headless renderer. Không tự đổi phiên bản để chạy được rồi trộn dataset.
- Xây script preflight dùng chung và notebook Colab tối thiểu (setup, checkout SHA, dependencies, asset, CPU/GPU renderer, native smoke, log và lưu log). Không yêu cầu GPU nếu không cần; probe EGL/OSMesa/renderer có thật, không gắn nhãn GPU chỉ vì CUDA có sẵn.
- Smoke robot mecanum + depth + từng backend dự kiến; xác minh actor chuyển động, contact, seed, frame; đo wall-time, CPU/RAM, render throughput, disk quota. Giữ local scratch `/content` và persistent path cấu hình; không đưa token/credential vào log.
- Tạo compatibility profile/manifest cho mỗi platform, dung sai số đã duyệt và các ca parity chung. Nếu backend nào không chạy được trên Colab, ghi capability matrix, giới hạn phân công hoặc sửa dependency có kiểm định; không thay bằng scripted rồi gọi tương đương.
- Notebook hiện chỉ preflight; runner production được nối ở 09.11C.

## Required tests

T01 checkout/asset hash; T02 native runtime headless trên Local; T03 thực thi notebook trên Colab (nếu không truy cập được ghi BLOCKED cho Colab, không giả PASS); T04 depth render và native backends; T05 parity cùng seed về pose/contact/GT trong dung sai; T06 resource log và fallback renderer có provenance.

## Exit gate

Local verified; Colab verified riêng trước khi thu chính thức. Không có quyền chạy Colab từ workspace thì xuất notebook và checklist để researcher chạy, ghi rõ chưa nghiệm thu Colab.

## Workflow và bằng chứng

Dùng [script chẩn đoán](../../../scripts/diagnostics/preflight_dataset_runtime.py) với profile native 08F đã xác minh SHA. [Báo cáo 09.00E](../../reports/dataset/TASK_09_00E_REPORT.md) có lệnh Local và cell tái lập trên Colab, policy chọn EGL/OSMesa, kiểm parity và publish log lên Drive. Local dùng cho fixture 09.01. Colab có cổng riêng và chỉ được công nhận từ runtime Colab thực.

Thực hiện TASK này ngay; không tự chuyển task tiếp theo.
