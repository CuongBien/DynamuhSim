## Hợp đồng thực thi chung (bắt buộc)

Bạn là Senior Robotics Research/Software Engineer. Thực thi TASK này trên workspace hiện tại của CuongBien/DynamuhSim, nhánh phát triển dựa trên `mujoco`, không chỉ lập kế hoạch. Đọc `AGENTS.md`, báo cáo/gate của task phụ thuộc và mã nguồn liên quan trước khi sửa. Ghi Git SHA, dirty status, môi trường, resolved config và lệnh thực tế; bảo toàn thay đổi của người dùng, không reset/stash/xóa dữ liệu, không commit/push tự động. Nếu dependency chưa đạt, ghi BLOCKED và chỉ hoàn thành phần độc lập an toàn. Không chạy production dataset hoặc huấn luyện WM nếu task không yêu cầu.

Nguồn chuẩn: `PBL6 - Robot di chuyển trong môi trường hẹp; có khả năng tránh người hoặc vật thể di động (2).docx` (P1, P2.1, P2.2, P2.3, P3, P4, P5); đọc file gốc và matrix triển khai khi có. Không tự thiết kế lại schema, không thêm modality/head/scenario taxonomy vô căn cứ. H1–H3 là mức hợp tác được cấu hình, không phải nhãn phản ứng thực tế mỗi tick. M1 dự báo người, M2 future BEV, M3 cooperation. Các đề xuất chưa chốt phải ghi decision register, không coi như phê duyệt. Nếu thiếu tài liệu hoặc công thức cần thiết, nêu rõ và chặn đúng phần phụ thuộc. Định hướng MPPI không WM trước; không tìm hốc nhường đường, không triển khai recovery lùi chủ động trong baseline hiện tại; không xóa fixture cũ. Quy ước giới hạn tiến/lùi, yaw, lateral motion và geometry có hốc tự nhiên cần được ghi rõ trong config đã duyệt; không suy diễn cấm mọi vx âm ở mọi frame. Không làm yếu baseline để tạo lợi thế cho WM.

Giữ MuJoCo là engine; kế thừa core, adapter, runtime, human backend, seed/provenance, benchmark và test cũ. Tách observation, action biết tại thời điểm quyết định, GT và QA. GT chỉ tạo nhãn/đánh giá (và nội bộ simulator/human backend đã khai báo), không rò vào robot policy/WM inference. Bản ghi gốc giữ nhịp native, dataset 10 Hz, history 21 observation/20 interval, future 30 interval/30 state. Giữ timestamp capture/available/apply, frame, actor ID, mask. Không dùng plan chưa thực thi làm nhãn; candidate phải có trước anchor, nhãn action-conditioned phải khớp can thiệp thực thi và convention command đã khóa. Không giả lập future sau terminal. Phân biệt mission outcome với data quality và infrastructure failure.

Mỗi logical episode có định danh/seed/config/split ổn định, attempt riêng; không phụ thuộc worker, nền tảng hay batch size. Không ghi đè episode đã nghiệm thu. Local và Colab dùng cùng release/plan; khác biệt môi trường phải được kiểm định hoặc cách ly. Ghi dữ liệu bền vững trước khi công bố COMPLETED. Các batch/size/checkpoint do researcher cấu hình, không hard-code 100/2000/10000. Các tập đánh giá cố định khi so sánh data scaling.

Thực hiện test theo đúng cấp: unit, MuJoCo simulation, integration, regression tùy task. Dùng môi trường repo và lệnh README (ví dụ `env -u DISPLAY -u WAYLAND_DISPLAY pytest -q`, `ruff check .`); ghi actual commands, số pass/fail/skip, nguyên nhân, log/fixture. Không sửa test để che lỗi, không báo PASS cho test chưa chạy hoặc chỉ mock thay native. Test lớn logic được dùng fixture nhẹ nhưng native gate phải chạy thật. Chốt các tolerance/threshold có căn cứ trước khi nghiệm thu; không bịa số hoặc tự chọn ngưỡng khoa học chưa duyệt. Mọi thiếu sót ghi rõ.

Đầu ra mỗi task: code/config/test tối thiểu cần thiết, cập nhật tài liệu hiện có khi cần, báo cáo `docs/reports/dataset/TASK_<ID với dấu chấm thay bằng dấu gạch dưới>_REPORT.md` (hoặc vị trí tương đương đang dùng) gồm scope, entry checks, thay đổi file/symbol, provenance, test results, artifact paths, limitations, quyết định cần xác nhận, exit status `PASS`, `READY_WITH_LIMITATIONS` hoặc `BLOCKED`. PASS chỉ khi mọi gate bắt buộc đạt; limitation không được che blocker. Kết thúc bằng tóm tắt tiếng Việt. Không tự chạy task kế tiếp.

## Quyết định áp dụng cho đợt thu

Đọc [DOCX trong checkout](../../research/PBL6_DATASET_SPECIFICATION.docx) cùng [sổ quyết định](../../research/RESEARCHER_DECISION_REGISTER.md) trước khi dùng prompt TASK. Quyết định researcher đã duyệt được dùng cho phần triển khai tương ứng, gồm D10 cho M2, D14/D15a cho P5 và [D04-MOUNT](../../research/RESEARCHER_DECISION_REGISTER.md#d04-mount--góc-và-độ-cao-camera) cho camera. Áp dụng [D04-CLEAN](../../research/RESEARCHER_DECISION_REGISTER.md#d04-clean--thu-ảnh-clean-và-thêm-nhiễu-khi-huấn-luyện) cho dữ liệu D435i. Mọi cảm biến mô phỏng thu clean theo quyết định hiện hành. Augmentation chỉ chạy trên bản sao trong pipeline train. Baseline dùng dead-reckoning từ encoder/IMU native, với GT dành cho QA. Với D04-MOUNT, dùng pose đã resolve đồng nhất từ renderer đến metadata episode và phép chiếu downstream. [Ảnh hưởng theo TASK](README.md#kiểm-tra-profile-camera-theo-task)

Bản ghi RGB–Depth D435i giữ cả hai ảnh clean gốc, `uint8` RGB, `uint16` mm Depth, mask, hiệu chuẩn và timestamp đồng bộ, nén lossless. Archive giữ cả các stream số native, GT người/robot, đích, bản đồ tĩnh, lệnh và visibility exteroception theo cảm biến. Cấu hình ablation training quyết định `model_features`, tensor và đầu ra. Cấu hình 256×256 thuộc training. Augmentation chỉ áp ở tập train. [ADR RGB–Depth](../../decisions/ADR-0008-native-rgbd-archive.md)

## Researcher Decision Reporting Protocol

Khi phát hiện một vấn đề cần researcher phê duyệt, Codex phải cung cấp đầy đủ:

- Yêu cầu nghiên cứu ban đầu.
- Thông số và đơn vị trong đặc tả.
- Thông số thực tế trong source code.
- Thông số provisional.
- Sai khác và nguyên nhân.
- Kết quả kiểm thử định lượng.
- Căn cứ khoa học và kỹ thuật.
- Các phương án có thể lựa chọn.
- Ảnh hưởng của từng phương án.
- Câu hỏi cụ thể researcher cần giải quyết.
- TASK và cổng nghiệm thu bị ảnh hưởng.

Mỗi thông số cần phê duyệt phải được trình bày riêng biệt, không gộp chung thành một yêu cầu phê duyệt toàn bộ module.

Codex chịu trách nhiệm nghiên cứu, triển khai, đo lường và cung cấp bằng chứng kỹ thuật.

Researcher chịu trách nhiệm quyết định cuối cùng đối với đặc tả khoa học, thông số nghiên cứu và protocol thực nghiệm.

Không tự động xem cấu hình provisional là cấu hình production đã được phê duyệt.

Tất cả quyết định chưa được xác nhận phải được tập trung trong RESEARCHER_DECISION_REGISTER.md và liên kết từ các TASK report liên quan.
