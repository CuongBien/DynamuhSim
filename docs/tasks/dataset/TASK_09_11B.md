# TASK 09.11B — Incremental collection manager, resume & cross-machine merge

**Entry:** 09.01, 09.11

**Objective:** Thu theo range/count/target, không recollect completed episode.

## Hợp đồng thực thi chung (bắt buộc)

Bạn là Senior Robotics Research/Software Engineer. Thực thi TASK này trên workspace hiện tại của CuongBien/DynamuhSim, nhánh phát triển dựa trên `mujoco`, không chỉ lập kế hoạch. Đọc `AGENTS.md`, báo cáo/gate của task phụ thuộc và mã nguồn liên quan trước khi sửa. Ghi Git SHA, dirty status, môi trường, resolved config và lệnh thực tế; bảo toàn thay đổi của người dùng, không reset/stash/xóa dữ liệu, không commit/push tự động. Nếu dependency chưa đạt, ghi BLOCKED và chỉ hoàn thành phần độc lập an toàn. Không chạy production dataset hoặc huấn luyện WM nếu task không yêu cầu.

Nguồn chuẩn: `PBL6 - Robot di chuyển trong môi trường hẹp; có khả năng tránh người hoặc vật thể di động (2).docx` (P1, P2.1, P2.2, P2.3, P3, P4, P5); đọc file gốc và matrix triển khai khi có. Không tự thiết kế lại schema, không thêm modality/head/scenario taxonomy vô căn cứ. H1–H3 là mức hợp tác được cấu hình, không phải nhãn phản ứng thực tế mỗi tick. M1 dự báo người, M2 future BEV, M3 cooperation. Các đề xuất chưa chốt phải ghi decision register, không coi như phê duyệt. Nếu thiếu tài liệu hoặc công thức cần thiết, nêu rõ và chặn đúng phần phụ thuộc. Định hướng MPPI không WM trước; không tìm hốc nhường đường, không triển khai recovery lùi chủ động trong baseline hiện tại; không xóa fixture cũ. Quy ước giới hạn tiến/lùi, yaw, lateral motion và geometry có hốc tự nhiên cần được ghi rõ trong config đã duyệt; không suy diễn cấm mọi vx âm ở mọi frame. Không làm yếu baseline để tạo lợi thế cho WM.

Giữ MuJoCo là engine; kế thừa core, adapter, runtime, human backend, seed/provenance, benchmark và test cũ. Tách observation, action biết tại thời điểm quyết định, GT và QA. GT chỉ tạo nhãn/đánh giá (và nội bộ simulator/human backend đã khai báo), không rò vào robot policy/WM inference. Bản ghi gốc giữ nhịp native, dataset 10 Hz, history 21 observation/20 interval, future 30 interval/30 state. Giữ timestamp capture/available/apply, frame, actor ID, mask. Không dùng plan chưa thực thi làm nhãn; candidate phải có trước anchor, nhãn action-conditioned phải khớp can thiệp thực thi và convention command đã khóa. Không giả lập future sau terminal. Phân biệt mission outcome với data quality và infrastructure failure.

Mỗi logical episode có định danh/seed/config/split ổn định, attempt riêng; không phụ thuộc worker, nền tảng hay batch size. Không ghi đè episode đã nghiệm thu. Local và Colab dùng cùng release/plan; khác biệt môi trường phải được kiểm định hoặc cách ly. Ghi dữ liệu bền vững trước khi công bố COMPLETED. Các batch/size/checkpoint do researcher cấu hình, không hard-code 100/2000/10000. Các tập đánh giá cố định khi so sánh data scaling.

Thực hiện test theo đúng cấp: unit, MuJoCo simulation, integration, regression tùy task. Dùng môi trường repo và lệnh README (ví dụ `env -u DISPLAY -u WAYLAND_DISPLAY pytest -q`, `ruff check .`); ghi actual commands, số pass/fail/skip, nguyên nhân, log/fixture. Không sửa test để che lỗi, không báo PASS cho test chưa chạy hoặc chỉ mock thay native. Test lớn logic được dùng fixture nhẹ nhưng native gate phải chạy thật. Chốt các tolerance/threshold có căn cứ trước khi nghiệm thu; không bịa số hoặc tự chọn ngưỡng khoa học chưa duyệt. Mọi thiếu sót ghi rõ.

Đầu ra mỗi task: code/config/test tối thiểu cần thiết, cập nhật tài liệu hiện có khi cần, báo cáo `docs/reports/dataset/TASK_<ID với dấu chấm thay bằng dấu gạch dưới>_REPORT.md` (hoặc vị trí tương đương đang dùng) gồm scope, entry checks, thay đổi file/symbol, provenance, test results, artifact paths, limitations, quyết định cần xác nhận, exit status `PASS`, `READY_WITH_LIMITATIONS` hoặc `BLOCKED`. PASS chỉ khi mọi gate bắt buộc đạt; limitation không được che blocker. Kết thúc bằng tóm tắt tiếng Việt. Không tự chạy task kế tiếp.

## Work packages

- Implement CLI `collect`, `status`, `verify`, `merge` hoặc tương đương. Explicit inclusive range 1–100, count thêm N (ưu tiên missing theo rule), target-total = số logical episode valid trong plan scope; target-index nếu cần tên riêng. Reject conflicting options. Batch/checkpoint/worker/output configurable. `dry-run` chỉ in ranges/plan/hash, không simulation.
- Stable logical IDs, attempt IDs; trạng thái PENDING/RUNNING/RECORDED/VALIDATING/COMPLETED/FAILED/INTERRUPTED/CORRUPTED. Data quality độc lập mission outcome. Reconcile manifest/checksum với state, stale running recovery; chỉ retry missing/invalid/incomplete từ deterministic reset, bounded retries, log nguyên nhân, không thay seed vì outcome xấu.
- Local workers dùng reservation/locking atomic và private scratch; persistent shards immutable, completion marker commit cuối sau verify bytes/hash, partial uploads không được reader nhìn như complete. Không dựa vào rename atomic remote. Có thể dùng SQLite local index có thể rebuild, không dùng shared live SQLite trên Drive.
- Cross-machine: same plan/release, assign explicit non-overlapping ranges/families qua plan reservation export; mỗi máy ghi shard manifest riêng. Coordinator merge một writer, detect identity/config/checksum conflicts, identical duplicate no-op, conflicting duplicate quarantine; không silently choose winner. Có thể chạy sequential resume với catalog đã reconcile; không chạy auto-resume đồng thời trên 2 máy thiếu coordinator. Verify read-back trước COMPLETED.
- Immutable snapshots tham chiếu exact episode membership/hash/split/derived spec; extension append-only, no copying raw. Report actual completed IDs/gaps, counts, storage. Không delete old snapshots; nếu corruption phát hiện, flag affected snapshot và tạo repair/release có provenance, không tự đổi membership.
- Shard, merge và snapshot giữ nguyên quy tắc [Lưu trữ theo loại nhánh (D12b-MIX, 2026-12-06)](TASK_09_11.md#lưu-trữ-theo-loại-nhánh-d12b-mix-2026-12-06) của 09.11: episode tự nhiên mang đủ luồng cảm biến, nhánh can thiệp chỉ mang bản ghi nhánh và tham chiếu episode tự nhiên qua `branch_family_id`.

## Required tests

T01 1–100 +101–200; T02 repeat range no-op; T03 overlap 50–150; T04 gap 157 recovered; T05 interruption after committed episode; T06 disk/upload partial; T07 checksum corruption; T08 stale RUNNING; T09 parallel local workers; T10 cross-machine independent shard merge; T11 conflicting checksum reject; T12 plan extension 2k→10k prefix unchanged; T13 snapshot unchanged; T14 config drift reject; T15 valid collision retained; T16 invalid args/target/count; T17 dry-run; T18 real native few episodes + lightweight 10k logical fixtures.

## Exit gate

Manager idempotent/recoverable; manifests are source of truth, no duplicate canonical episodes. Remote semantics verified riêng ở 09.11C.

Thực hiện TASK này ngay; không tự chuyển task tiếp theo.
