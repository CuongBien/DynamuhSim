# TASK 09.01 · Sinh kịch bản tương tác và Master Episode Plan

## Kết luận

**PASS cho cổng Local của TASK 09.01.** Catalog P1 có **49 biến thể đã biên dịch trong MuJoCo, 36 layout và đủ sáu mức bề rộng cho từng Card FA, ND, BC, IN, OT, MG**. Các fixture phân biệt đi đồng thời, đi có thứ tự, vô nghiệm dưới ràng buộc khai báo và chưa đủ bằng chứng. Master Episode Plan đã được sinh, mở rộng và xác minh ở 100, 2.000 và 10.000 record. Cấu hình mang trạng thái `PROVISIONAL_LOCAL`. H1–H3 là ứng viên cho 09.02. Colab vẫn `NOT_EXECUTED_ON_COLAB`. [Task](../../tasks/dataset/TASK_09_01.md) · [Hợp đồng](../../tasks/dataset/COMMON_CONTRACT.md) · [Roadmap](../../ROADMAP.md)

## Đầu vào và provenance

- Kế thừa closeout 09.00 `PASS` và preflight 09.00E `PASS_LOCAL`. Nhánh `mujoco`, HEAD `219a1a5b241f835cc92c16c4666fc5925c6066fb`. Index lúc bắt đầu trống. Working tree đã có thay đổi tài liệu và công cụ từ 09.00/09.00E. Catalog ghi `git_dirty=true`, hash profile, nguồn generator/validator, manifest benchmark, cấu hình đã resolve và SHA-256 MJCF/asset theo case. [Closeout 09.00](TASK_09_00_REPORT.md#quyết-định-nghiệm-thu) · [Preflight 09.00E](TASK_09_00E_REPORT.md)
- DOCX PBL6 gốc được đọc trực tiếp từ OOXML và đối chiếu phần P1 với bản render của audit. SHA-256 `d998beb2dab042ba4acaa20962d550f82cb525d8f3c23ec602375caa31c44d64`. Mỗi Card kế thừa tên và world/binding từ benchmark 08F. Aperture 0,6/1,6/1,8 m, biến thể mật độ 7 người, lịch reverse và hạn chế ghi nhãn ND của 08F thuộc fixture lịch sử. [DOCX](../../research/PBL6_DATASET_SPECIFICATION.docx) · [Binding 08F](../../../configs/benchmarks/bindings.yaml) · [Kết luận 08F](../human_models/TASK_08F_REPORT.md)
- Runtime Local CPython 3.12.3, Linux x86_64/glibc 2.39, MuJoCo và mujoco-core 4.0.0, JuPedSim `1.4.2+task04u`, Python-RVO2 0.0.0, Shapely 2.1.2, pytest 9.2.0. SHA-256 đo lại của binary JuPedSim `5ebdd4593786734392fefa0c3748f4431d3de53fb857614f6a36a8919b23ec65` và RVO2 `af2aac265a6fee5bd01fdb1dbeb14df557b3f9c36a43aff0ee0deb9b9012ccf3` khớp 09.00E. Fixture P1 giữ 2 ms physics, 50 ms control và 100 ms human, chạy headless với proxy và danh sách sensor rỗng. Pytest chạy từ gốc repo với ROS `PYTHONPATH` được gỡ khỏi tiến trình. [Runtime identity](../../../runs/task_09_01_local/runtime_identity.txt)

## Triển khai

| Thành phần | Nội dung |
| --- | --- |
| Catalog và cấu hình | `compile_catalog` dùng registry Card/binding, Hydra, world builder và geometry inspector. Bộ sinh dựng hành lang, cửa hai phòng, góc L có bay sẵn và giao lộ. Catalog khóa pose, goal, vận tốc, ID/nhóm người, world/layout, hình học, route, timeout và QA. `prepare_episode` kiểm fingerprint, seed, tài nguyên, polygon biên dịch và pose/goal đã khóa. [Catalog](../../../src/narrow_nav/dataset/scenarios.py) · [Profile provisional](../../../configs/dataset/p1_provisional.yaml) |
| Geometry | Adapter MuJoCo đo hình chiếu collider gốc và các body con ở reset qua 64 hướng hỗ trợ. Validator kiểm spawn và goal riêng, khoảng hở giữa actor tại spawn, quét bao lồi theo từng đoạn cố định yaw và tính khoảng hở đến biên gốc. [Adapter](../../../src/narrow_nav/simulation/mujoco/geometry.py) · [Geometry QA](../../../src/narrow_nav/dataset/geometry.py) |
| Master Episode Plan | Chỉ số bắt đầu từ 1. Family reference/hold chung cấu hình reset, seed và split. SHA-256 khóa danh tính schedule và configuration. Runtime cấp ID riêng khi reset. `attempt_key` nối attempt với planned ID và kiểm seed/config. CLI hỗ trợ `qualify`, `dry-run`, `build`, `extend`, `inspect`. Snapshot giữ trọn family và được ghi vào tệp mới trên scratch. [Master plan](../../../src/narrow_nav/dataset/master_plan.py) · [CLI](../../../scripts/dataset/plan.py) |
| Hợp đồng và test | Thêm test unit hình học và plan, tích hợp CLI và fixture native theo T01–T08. T09 chạy verifier 08F và hồi quy repo. Ma trận giữ 147 hàng, cập nhật P1 và bằng chứng khai báo group ID. P2.3 vẫn có 21 trường MISSING. [Tests](../../../tests/dataset) · [Ma trận](../../schemas/EPISODE_IMPLEMENTATION_MATRIX.md) · [Schema vận hành](../../schemas/EPISODE_SCHEMA.md#catalog-và-plan-p1-của-task-0901) |

### Hình học, đường đi và witness

Diện tích khả dụng là hợp polygon sàn trừ collider tĩnh chiếu XY. Layout ID dựa trên world ID và hash geometry. Catalog giữ riêng diện tích miền tâm robot theo bao đĩa. `min_effective_width_m` là cực tiểu của các tiết diện liên thông trên đoạn tuyến trực giao đã khảo sát. Validator đặt một probe trong mỗi khoảng giữa các tọa độ đỉnh biên. Cách đo phù hợp với các world trục thẳng trong catalog.

Robot có bề ngang **0,227 m** và bề dài **0,240 m** ở hệ body tại reset. Người có đường kính collider **0,500 m**. Guard runtime lần lượt là **0,18 m** và **0,25 m**. Bề rộng PBL6 0,35/0,60 m được lưu riêng để tính độ nhạy. Ở 0,90 m, phép sàng với `d_safe=0,05 m` cho dư **−0,060 m** theo profile guard và **−0,150 m** theo bề rộng PBL6. Ở 1,20 m, lane cụ thể của FA còn thiếu **0,030 m** theo witness đã thử và được xếp `UNKNOWN`. Ở 2,10 m, lane FA có dư **0,150 m** sau biên và jitter. Personal space để trống, dành cho protocol đánh giá sau. [Catalog hình học](../../../runs/task_09_01_local/catalog.json) · [T02 số đo](../../../runs/task_09_01_local/evidence/t02_geometry.json)

Đường tham chiếu tĩnh dùng A* trên visibility graph của miền tâm đã co theo footprint. Dùng đĩa bao collider hoặc guard runtime nếu lớn hơn, với 1 mm bảo thủ ở biên polygon xấp xỉ. Bản thử chỉ dùng hiệu chỉnh cung phát hiện sai số khoảng 0,168 mm gần một góc hợp phần. Sau sửa, từng đoạn có khoảng hở dương tới biên gốc và swept hull lọt theo yaw. Chiều dài chứng nhận là đường ngắn nhất trong miền polygon đã co, với khoảng cách thẳng làm cận dưới. FA 0,90 m có walkable 10,80 m² và path 6,000 m. BC 0,90 m có path vòng góc 5,831 m. ND 0,90 m có walkable 44,10 m², path 5,359 m và timeout 30,65 s. Path thuộc QA/SPL offline. [LaValle, Planning Algorithms](https://msl.cs.uiuc.edu/planning/book.html) · [Shapely 2.1.2 buffer](https://shapely.readthedocs.io/en/2.1.2/reference/shapely.buffer.html)

Trên mỗi khoảng giữa waypoint, validator tính cực tiểu liên tục của khoảng cách tương đối và trừ bán kính bao, planning margin và jitter tối đa. Actor đã đến đích vẫn chiếm chỗ. Robot đứng ngoài vùng jamb trước khi khởi hành trong witness cửa. Ở ca đối chứng, hiệu hoành độ robot–người đổi dấu từ −4,50 m sang +6,40 m. Nếu cả hai tâm giữ trên `y=0` đến đích đối diện, tính liên tục buộc hai tâm trùng tại một thời điểm. Native ORCA được dịch ngang đã rời ràng buộc này tối đa 0,429 m. Robot đến đích trong khi người chưa hoàn tất qua cửa. Chứng minh áp dụng trong phạm vi tuyến đã khai báo. [Witness cửa](../../../runs/task_09_01_local/evidence/t03_doorway.json) · [Đối chứng native](../../../runs/task_09_01_local/evidence/t03_counterexample_native.json)

## Kiểm định các kiểu tương tác

| Tình huống | Catalog và bằng chứng vật lý |
| --- | --- |
| FA · Đối đầu | 4 spatial, 2 unknown. Ở 2,10 m, native ORCA và Mecanum đổi thứ tự dọc hành lang tại 4,70 s khi cả hai đang đi. Khoảng hở lấy mẫu nhỏ nhất 0,290 m. |
| ND · Cửa hẹp | 6 temporal, 1 counterexample vô nghiệm có điều kiện. Jamb ở `x∈[-0,125;0,125] m`. Ca 0,90 m chờ tại `(-2,65;-0,75) m`. ORCA qua tâm cửa tại 2,50 s, robot rời vị trí chờ sau 8,50 s, qua tâm tại 17,90 s và tới đích ở 24,35 s. Clearance native lấy mẫu thấp nhất 0,200 m, 0 contact substep và 0 lượt guard giữ người. |
| BC · Góc khuất | 4 spatial, 2 unknown. Ở 1,50 m, tầm nhìn hình học bị collider che tại reset và mở ở 4,85 s. Robot đến đích sau khi rẽ. Bay có sẵn vẫn thuộc map. Route fixture đi về phía góc và bỏ qua bay. |
| IN · Giao lộ | 6 temporal. Lịch đi đồng thời danh nghĩa tạo xung đột. Trong MuJoCo ở 1,20 m, người qua trục giao tại 4,10 s và robot qua sau tại 12,90 s. |
| OT · Cùng chiều | Theo người 6 spatial. Robot vượt và người vượt mỗi loại 4 spatial, 2 unknown. ORCA vượt robot khi hai bên đang di chuyển ở 2,10 s. Ca theo người giữ thứ tự đến đích. Fixture vật lý robot vượt ở 7,55 s dùng riêng tốc độ người 0,40 m/s của OT 08F. Record P1 giữ 0,70 m/s. |
| MG · Nhiều người | 2 spatial, 4 unknown. Catalog có 3–5 người. Ca 2,10 m có witness năm người với khoảng hở 0,069 m sau biên. Bốn backend native giữ đủ năm ID, hai thành viên cùng group và trace sau reset lặp khớp chính xác. |

Tổng **24 `SPATIALLY_FEASIBLE`, 12 `TEMPORALLY_FEASIBLE`, 1 `INFEASIBLE_UNDER_DECLARED_CONSTRAINTS` và 12 `UNKNOWN`**. Fixture phát lệnh thử theo đồng hồ, còn GT và contact phục vụ đo. Cùng record ND temporal cho ba kết quả vật lý theo lệnh thực thi. Robot tới đích ở tick 487, chạm jamb ở tick 101 hoặc hết ngân sách ở tick 613. Đánh giá deadlock theo P5 cần phân biệt chờ chủ đích và mất tiến triển ở 09.10. [Bằng chứng T01 và T03](../../../runs/task_09_01_local/evidence)

## Tính ổn định khi mở rộng

SHA-256 catalog `7fa108199490c999deeb1ae6de8167e2cff520b0d113f95dc63495ad799c00de`. Plan ID `37c4150e9132b5627788318179f42f040d07c75a04408fc44ee8814ce4ed7218`. Seed theo family dùng các stream từ `core/seed.py`. Jitter theo ID người tối đa 0,04 m dọc chặng đầu đã kiểm. Các phép so batch, worker, thứ tự ngược, hash seed tiến trình và metadata nền tảng mô phỏng cho cùng record. Hai CLI subprocess tạo cùng byte trên Local. Bước qualify dùng native, còn sinh và inspect dùng catalog đóng băng với Python của repo. [Kiểm toàn vẹn prefix](../../../runs/task_09_01_local/prefix_integrity.json)

| Record | Family | Validation | Test | Train | Execution key duy nhất |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 100 | 50 | 12 | 12 | 76 | 100 |
| 2.000 | 1.000 | 12 | 12 | 1.976 | 2.000 |
| 10.000 | 5.000 | 12 | 12 | 9.976 | 10.000 |

So từng byte record sau header. Prefix 24 record evaluation, 100 record và 2.000 record giữ nguyên, các tập train lồng nhau. Prefix 12 phủ 6 Card, 6 mức rộng, 4 backend và 3 ứng viên H. Prefix 100 phủ 9 kiểu tương tác, bốn mức khả thi và **50/588** tổ hợp case–backend–H ứng viên. Snapshot 2.000 và 10.000 đạt **588/588** tổ hợp trong catalog. CLI báo riêng tổ hợp thiếu và năm bề rộng ngoài catalog của ca đối chứng đường tâm. Yêu cầu tùy chỉnh 1.373 sinh 1.374 record để giữ cặp family. API đọc được từng chỉ số hoặc range. [Coverage 100](../../../runs/task_09_01_local/dry_run_100.json) · [Inspect 10.000](../../../runs/task_09_01_local/inspect_10000.json) · [Dry-run 1.373](../../../runs/task_09_01_local/dry_run_custom.json)

## Kết quả T01–T09

| Test | Kết quả | Bằng chứng |
| --- | --- | --- |
| T01 | PASS · 15 test | Catalog đủ sáu Card và bốn nhóm khả thi, 8 biến thể reset và di chuyển native, 6 lần chạy native có sự kiện tương tác đo trực tiếp. |
| T02 | PASS · 4 test | Geometry compile trong 49 case, footprint theo hướng, path quanh vật cản và qua cửa, mất liên thông khi cửa quá hẹp, goal ngoài tường, spawn trùng và config bị sửa. |
| T03 | PASS · 5 test | Xung đột giữa waypoint, witness cửa và đối chứng, replay ORCA rời đường tâm, contact và timeout thật tách khỏi feasibility. |
| T04 | PASS · 4 test | Hai reset mỗi backend ORCA/SFM/AVM/CSM V2 trong roster năm người. ID/scope/group ổn định, trace giống nhau và attempt khác nhau. |
| T05 | PASS · 2 test | Range, worker, batch và thứ tự khác nhau, hai môi trường subprocess vẫn giữ đúng record. |
| T06 | PASS · 1 test và CLI | Prefix theo byte với fixture nhẹ và snapshot catalog thật ở 100 → 2.000 → 10.000. Check eval cố định, train lồng nhau và yêu cầu lẻ làm tròn trọn family. |
| T07 | PASS · 1 test và CLI | Phát hiện execution key lặp, sửa split, hash catalog sai và schedule alias. Inspect kiểm 10.000/10.000 record. |
| T08 | PASS · 1 test | Coverage, thiếu tổ hợp và các tổ hợp ngoài catalog ở các prefix 12, 100, 2.000. |
| T09 | PASS | Verifier 08F xác minh 900 slot, 9.474 checksum và 9 replay lưu trữ. SHA manifest `fab6357035d3f7dfe4848921c1e124102b73e98395a63638e681871fa1aee1eb`. Suite native và số skip có trong log. |

Toàn bộ suite native có **351 PASS, 4 SKIP, 0 lỗi** trong 164,88 s, gồm **33/33 test mới**. Bốn skip thuộc fixture stock/04R/04S từ baseline, vì runtime dùng 04U. Ruff và `git diff --check` đạt. Git index trống.

[Bằng chứng pytest và lý do skip](../../../runs/task_09_01_local/full_native_pytest.log) · [JUnit](../../../runs/task_09_01_local/full_native_junit.xml) · [Verifier 08F](../../../runs/task_09_01_local/t09_verify_release.log)

### Lệnh tái lập từ gốc repository

```bash
out="$PWD/runs/task_09_01_local"
native=/tmp/narrow_nav_0900/native/bin/python
plan_python="$PWD/.venv/bin/python"
mkdir -p "$out/evidence"

env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY "$native" -m scripts.dataset.plan qualify \
  --output "$out/catalog.json"
env -u PYTHONPATH "$plan_python" -m scripts.dataset.plan dry-run \
  --catalog "$out/catalog.json" --size 100
env -u PYTHONPATH "$plan_python" -m scripts.dataset.plan build \
  --catalog "$out/catalog.json" --size 100 --output "$out/plan_100.jsonl"
env -u PYTHONPATH "$plan_python" -m scripts.dataset.plan extend \
  --catalog "$out/catalog.json" --snapshot "$out/plan_100.jsonl" \
  --size 2000 --output "$out/plan_2000.jsonl"
env -u PYTHONPATH "$plan_python" -m scripts.dataset.plan extend \
  --catalog "$out/catalog.json" --snapshot "$out/plan_2000.jsonl" \
  --size 10000 --output "$out/plan_10000.jsonl"
env -u PYTHONPATH "$plan_python" -m scripts.dataset.plan inspect \
  --catalog "$out/catalog.json" --snapshot "$out/plan_10000.jsonl"
cmp <(tail -n +2 "$out/plan_100.jsonl") <(sed -n '2,101p' "$out/plan_10000.jsonl")
cmp <(tail -n +2 "$out/plan_2000.jsonl") <(sed -n '2,2001p' "$out/plan_10000.jsonl")

env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY \
  NARROW_NAV_P1_TEST_EVIDENCE="$out/evidence" "$native" -m pytest -q -ra \
  --junitxml="$out/full_native_junit.xml"
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY "$native" -B scripts/benchmarks/verify_release.py \
  runs/task_08f/release_manifest.json --root "$PWD"
.venv/bin/ruff check .
git diff --check
```

Dùng thư mục output mới nếu tái lập. CLI từ chối ghi đè artifact có sẵn. Lượt hiện tại giữ [catalog](../../../runs/task_09_01_local/catalog.json), [snapshot 100](../../../runs/task_09_01_local/plan_100.jsonl), [snapshot 2.000](../../../runs/task_09_01_local/plan_2000.jsonl), [snapshot 10.000](../../../runs/task_09_01_local/plan_10000.jsonl) và [số đo native](../../../runs/task_09_01_local/evidence). Các snapshot chỉ chứa metadata kế hoạch.

## Quyết định provisional và bàn giao 09.02

| Quyết định | Bằng chứng, giới hạn và owner |
| --- | --- |
| D01/D02 · Envelope và thông đường | Giữ kích thước collider đo thực tế. Biên 0,05 m/actor, đĩa bao, jitter 0,04 m và tuyến đề xuất là profile kỹ thuật. Ca `UNKNOWN` giữ lại khi witness hữu hạn chưa đủ. Đường thời gian là mô hình động học từng đoạn. Các probe MuJoCo xác minh các ca đại diện với cảm biến rỗng và lệnh fixture. 09.13 đánh giá độ nhạy khoa học. |
| D03/D14/D15 · Outcome và timeout | Công thức `2 × path / 0,35` và tick 50 ms dùng cho kiểm định P1. Mục tiêu runtime fixture 0,10 m theo profile hiện có. 09.10 phụ trách tiêu chí P5, timeout chính thức, phân biệt chờ/deadlock và luật ưu tiên. 09.13 phụ trách duyệt ngữ nghĩa evaluation cuối. |
| D13/D17 · Motion và can thiệp | Dùng bốn backend native đã kiểm. Vận tốc ưu tiên trong plan 0,70–1,10 m/s. Ca robot vượt người đang đi cần người chậm lại đủ. Fixture ORCA 08F với 0,40 m/s xác minh khả năng vật lý, 09.02 kiểm cách thực hiện trong profile hành vi. Cặp reference/hold khóa anchor ứng viên 2 s và hold 1 s. 09.09 kiểm prefix/anchor thực thi. Baseline cho phép tiến, chờ, dịch ngang và quay, giữ vận tốc thực có dấu. |
| D18/D19 · Split và nền tảng | Validation/test demo mỗi tập sáu family. Case P1 cơ sở có thể xuất hiện ở nhiều split với seed và snapshot khác nhau trong kiểm kỹ thuật. 09.12 và 09.13 khóa split nghiên cứu, OOD và quota trước release. Colab/Drive/parity native theo cổng 09.00E/09.11C. |

Bàn giao Local cho 09.02 dùng catalog và checksum trên, `prepare_episode`, bốn bộ tham số native và fixture FA/ND/BC/IN/OT/MG. 09.02 xác minh tác động hành vi H1–H3 theo engine, độ đa dạng tốc độ/đáp ứng và tổ hợp đủ điều kiện phát hành. Các quyết định làm thay đổi protocol, chia tập nghiên cứu hoặc release cần researcher phê duyệt ở gate tương ứng. Kết quả 09.01 kết thúc ở cổng Local. [TASK 09.02](../../tasks/dataset/TASK_09_02.md)
