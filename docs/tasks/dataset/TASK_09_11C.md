# TASK 09.11C — Colab production adapter & notebook

**Entry:** 09.00E, 09.11B

**Objective:** Dùng cùng collector trên local và Colab; lưu bền vững từng batch/shard.

## Hợp đồng thực thi chung (bắt buộc)

Bạn là Senior Robotics Research/Software Engineer. Thực thi TASK này trên workspace hiện tại của CuongBien/DynamuhSim, nhánh phát triển dựa trên `mujoco`, không chỉ lập kế hoạch. Đọc `AGENTS.md`, báo cáo/gate của task phụ thuộc và mã nguồn liên quan trước khi sửa. Ghi Git SHA, dirty status, môi trường, resolved config và lệnh thực tế; bảo toàn thay đổi của người dùng, không reset/stash/xóa dữ liệu, không commit/push tự động. Nếu dependency chưa đạt, ghi BLOCKED và chỉ hoàn thành phần độc lập an toàn. Không chạy production dataset hoặc huấn luyện WM nếu task không yêu cầu.

Nguồn chuẩn: `PBL6 - Robot di chuyển trong môi trường hẹp; có khả năng tránh người hoặc vật thể di động (2).docx` (P1, P2.1, P2.2, P2.3, P3, P4, P5); đọc file gốc và matrix triển khai khi có. Không tự thiết kế lại schema, không thêm modality/head/scenario taxonomy vô căn cứ. H1–H3 là mức hợp tác được cấu hình, không phải nhãn phản ứng thực tế mỗi tick. M1 dự báo người, M2 future BEV, M3 cooperation. Các đề xuất chưa chốt phải ghi decision register, không coi như phê duyệt. Nếu thiếu tài liệu hoặc công thức cần thiết, nêu rõ và chặn đúng phần phụ thuộc. Định hướng MPPI không WM trước; không tìm hốc nhường đường, không triển khai recovery lùi chủ động trong baseline hiện tại; không xóa fixture cũ. Quy ước giới hạn tiến/lùi, yaw, lateral motion và geometry có hốc tự nhiên cần được ghi rõ trong config đã duyệt; không suy diễn cấm mọi vx âm ở mọi frame. Không làm yếu baseline để tạo lợi thế cho WM.

Giữ MuJoCo là engine; kế thừa core, adapter, runtime, human backend, seed/provenance, benchmark và test cũ. Tách observation, action biết tại thời điểm quyết định, GT và QA. GT chỉ tạo nhãn/đánh giá (và nội bộ simulator/human backend đã khai báo), không rò vào robot policy/WM inference. Bản ghi gốc giữ nhịp native, dataset 10 Hz, history 21 observation/20 interval, future 30 interval/30 state. Giữ timestamp capture/available/apply, frame, actor ID, mask. Không dùng plan chưa thực thi làm nhãn; candidate phải có trước anchor, nhãn action-conditioned phải khớp can thiệp thực thi và convention command đã khóa. Không giả lập future sau terminal. Phân biệt mission outcome với data quality và infrastructure failure.

Mỗi logical episode có định danh/seed/config/split ổn định, attempt riêng; không phụ thuộc worker, nền tảng hay batch size. Không ghi đè episode đã nghiệm thu. Local và Colab dùng cùng release/plan; khác biệt môi trường phải được kiểm định hoặc cách ly. Ghi dữ liệu bền vững trước khi công bố COMPLETED. Các batch/size/checkpoint do researcher cấu hình, không hard-code 100/2000/10000. Các tập đánh giá cố định khi so sánh data scaling.

Thực hiện test theo đúng cấp: unit, MuJoCo simulation, integration, regression tùy task. Dùng môi trường repo và lệnh README (ví dụ `env -u DISPLAY -u WAYLAND_DISPLAY pytest -q`, `ruff check .`); ghi actual commands, số pass/fail/skip, nguyên nhân, log/fixture. Không sửa test để che lỗi, không báo PASS cho test chưa chạy hoặc chỉ mock thay native. Test lớn logic được dùng fixture nhẹ nhưng native gate phải chạy thật. Chốt các tolerance/threshold có căn cứ trước khi nghiệm thu; không bịa số hoặc tự chọn ngưỡng khoa học chưa duyệt. Mọi thiếu sót ghi rõ.

Đầu ra mỗi task: code/config/test tối thiểu cần thiết, cập nhật tài liệu hiện có khi cần, báo cáo `docs/reports/dataset/TASK_<ID với dấu chấm thay bằng dấu gạch dưới>_REPORT.md` (hoặc vị trí tương đương đang dùng) gồm scope, entry checks, thay đổi file/symbol, provenance, test results, artifact paths, limitations, quyết định cần xác nhận, exit status `PASS`, `READY_WITH_LIMITATIONS` hoặc `BLOCKED`. PASS chỉ khi mọi gate bắt buộc đạt; limitation không được che blocker. Kết thúc bằng tóm tắt tiếng Việt. Không tự chạy task kế tiếp.

## Work packages

- Hoàn thiện notebook `.ipynb` và local runbook gọi CLI giống nhau, chỉ thay path/runtime profile. Cell: mount Drive theo thao tác user; checkout release SHA; install/preflight; fetch plan and catalog; select assigned range or single-writer resume; dry-run; run collector local scratch; validate; pack shard/checksum; publish persistent storage; read-back verify; merge/status; cleanup chỉ scratch đã verify. Không hardcode secrets hoặc tự xóa Drive.
- Configurable checkpoint_every (gợi ý 10, hoặc 1 khi cần durability), batch 100 là mặc định minh họa, lưu shard nhỏ hơn batch. Nếu runtime mất trước durable checkpoint, chỉ retry chưa commit. Không claim toàn bộ 100 an toàn nếu chưa upload.
- Benchmark CPU physics vs rendering GPU, MPPI if GPU implementation, storage/I/O; chọn worker bằng profiling, không assume Colab Pro GPU hay session duration cố định. Theo dõi disk quota, RAM, runtime version/driver.
- Verify cross-platform parity với native fixture và versioned compatibility whitelist; nếu backend không đạt, limit platform to approved planned assignments without changing record config. Retry on supported platform; không merge incompatible releases. Không bypass Colab policies. Tách notebook local dry-run from actual cloud execution evidence.
- Collector, shard và publish trên Colab dùng cùng quy tắc [Lưu trữ theo loại nhánh (D12b-MIX, 2026-12-06)](TASK_09_11.md#lưu-trữ-theo-loại-nhánh-d12b-mix-2026-12-06) của 09.11 như local; không đổi cách lưu theo nền tảng.

## Required tests

T01 notebook restart resume; T02 local 1–N + Colab N+1–M then merge; T03 overlap assigned range detection; T04 interruption before/after checkpoint; T05 read-back checksum on Drive; T06 partial shard not committed; T07 version drift; T08 CPU/GPU profiling; T09 no secret and safe cleanup; T10 verify same CLI semantics.

## Exit gate

Notebook usable, Local tested, real Colab gate cần log thực thi từ phiên của researcher nếu không có quyền chạy cloud. Chỉ công bố COLAB_READY sau test thực tế.

Thực hiện TASK này ngay; không tự chuyển task tiếp theo.
