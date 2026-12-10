# Đóng băng lại dataset v1 · plan `p1-v8` · 2026-12-09

**Trạng thái:** dataset v1 đã được đóng băng lại theo các quyết định researcher sau [pilot 09.13](TASK_09_13_REPORT.md) ([sổ quyết định, mục 3h](../../research/RESEARCHER_DECISION_REGISTER.md#3h-đóng-băng-lại-dataset-v1-plan-p1-v8--2026-12-09)). Chưa chạy production. Colab vẫn chờ D19-EXEC (preflight Colab chưa chạy).

| Thành phần | Giá trị |
| --- | --- |
| Catalog | `p1/v5`, không đổi (`catalog.json` `9375f1d3…204a`, MANIFEST `beb2e6bb…b58`) |
| Plan | `p1-v8`, `plan_id` `7b2350e62454ac86c0ca784130225dab61872aaa64ebad7b9d914012731dbad1`, snapshot sha256 `a6b0855bfef680829b1c50dbdd129b307e980ce881d9016ff1f23c6efb986203`, 24.000 bản ghi / 12.000 family |
| Phân bổ | Giữ nguyên của `p1-v7` (`allocation_id` = `plan_id` cũ `ddad8312…441`): cùng family, split, seed và thứ tự |
| Ngưỡng đích | `experiments.goal_tolerance_m = 0,33154018`, `goal_strict_inequality = false`. Nguồn duy nhất là [p5_protocol_v1.yaml](../../../configs/evaluation/p5_protocol_v1.yaml), sha256 `7d2590c7…7e1` |
| Trace compact | K = 48, M = 16, `sampling_policy_version` `top_k_lowest_cost_plus_uniform_random_v2` |
| Kho lô (sửa 2026-12-10) | [collection_assignment_v2.json](../../../configs/dataset/collection_assignment_v2.json), 18 lô chung (`eval_b01`…`eval_b05`, `train_b01`…`train_b13`), `assignment_sha256` `435eba85a21b1c8e84060b7eb9184062f75a2ec4397c21afceff4832857912fd`. Bản v1 (gán máy cố định) bị thay |
| Bản ghi đóng băng | [dataset_v1_freeze.json](../../../configs/dataset/dataset_v1_freeze.json) |

## 1 · Thay đổi

**Q1, ngưỡng đích.**
- [goal_termination.py](../../../src/narrow_nav/dataset/goal_termination.py) đọc ε_g và phép so sánh từ cấu hình P5. Bộ sinh plan ([master_plan.py](../../../src/narrow_nav/dataset/master_plan.py)) ghi hai giá trị này vào runtime của mọi bản ghi `p1-v8`. Header ghim tệp P5 cùng SHA-256 của nó.
- Collector ([collection_runner.py](../../../src/narrow_nav/dataset/collection_runner.py)) chỉ nhận bản ghi `p1-v8`. Nó so runtime với đúng đối tượng P5 dùng để chấm episode, và từ chối khi hai bên lệch nhau.
- Không sửa `collection_runtime.py` và `native_reset.py`: MANIFEST của catalog `p1/v5` ghim SHA của hai tệp này, nên sửa vào thì catalog không còn nạp được.
- `plan build --generator p1-v7` vẫn dựng lại được plan cũ để kiểm toán.

**Thu nhiều nơi, không trùng (sửa 2026-12-10, thay bản gán máy của 2026-12-09).**
- Ai thu lô nào không quan trọng. [collection_assignment.py](../../../src/narrow_nav/dataset/collection_assignment.py) và [collection_assignment_v2.yaml](../../../configs/dataset/collection_assignment_v2.yaml) chia mốc 5k train + 2.000 eval thành 18 lô chung ≤ 400 family, phủ mỗi family đúng một lần, rồi niêm phong bằng fingerprint.
- Mỗi episode ghi tên người thu (`machine_id`, đặt bằng `--machine`) cùng runtime của nó.
- **Không trùng episode:** store ([collection_store.py](../../../src/narrow_nav/dataset/collection_store.py)) ghim một `assigned.json`, chỉ nhận family thuộc mốc, và giữ đúng một bản COMPLETED cho mỗi family. Bản thứ hai có nội dung khác bị từ chối và ghi vào `conflicts/`. `merge` và `import-batch` bỏ qua family bị từ chối và ghép tiếp phần còn lại (`refused_duplicates`).
- **Không thu trùng công:** `claim_batch` ([collection_batches.py](../../../src/narrow_nav/dataset/collection_batches.py), lệnh `collect claim`) ghi `collection/claims/<lô>.json` kèm người giữ và hạn.
  - Colab tự nhận lô trống, gia hạn mỗi 5 phút (hạn 1 giờ) và đọc lại sau 20 giây để phát hiện tranh chấp.
  - Laptop đặt claim hạn 72 giờ và upload tệp claim lên Drive.
  - Claim hết hạn thì người khác được nhận lại; claim `DONE` không bao giờ bị nhận lại.
- Bỏ khóa runtime theo máy và bỏ ràng buộc eval chỉ thu ở laptop TV1. Episode không có `machine_id` (pilot cũ) giữ quy tắc cũ.

**CLI** ([collect.py](../../../scripts/dataset/collect.py)):
- `--workers` tối đa 12 (Local) / 11 (Colab).
- Production bắt buộc có `--machine` (tên người thu) và `--assignment` (mốc).
- `verify`, `status` và `merge` nhận `--range`, nên mỗi checkpoint chỉ đọc lô vừa thu.
- Lệnh mới: `assign`, `pack`, `confirm-uploaded`, `import-batch`, `drop-merged`, `claim`, cùng tùy chọn `--min-free-gb`. `drop-merged` (bổ sung 2026-12-10) chỉ xóa bản local của family đã COMPLETED trên store Drive với cùng nội dung, sau khi băm lại bản trên Drive.

**Lưu trữ laptop** ([collection_batches.py](../../../src/narrow_nav/dataset/collection_batches.py), [run_machine.py](../../../scripts/dataset/run_machine.py)):
- Thu từng lô 400 family. Mỗi lô xong được verify đúng các chỉ số của lô, đóng gói thành `runs/collection/outbox/<lô>.tar` kèm `.tar.sha256`, đọc lại để kiểm, rồi thu tiếp lô sau ngay.
- Khi ổ còn dưới 20 GB trống, family mới chờ và in thông báo chờ upload.
- `confirm-uploaded <lô> --sha256 <sha>` chỉ xóa store local của lô và tệp tar khi SHA bạn nhập khớp tệp đã đóng gói. Với `--drive-copy`, lệnh còn kiểm luôn bản trên Drive. Mỗi family để lại marker `OFFLOADED` và không bao giờ bị thu lại.
- Colab ghép tar vào `MyDrive/DynamuhSim/collection/` bằng `import-batch`, qua cùng phép kiểm publish nên family trùng bị từ chối.
- Không dùng rclone.

**Q6, shapely.** Pin 2.2.0 thống nhất ở preflight D19, notebook và bootstrap Colab, theo `pyproject.toml`/`uv.lock`.

**Colab.** [production_collection.ipynb](../../../scripts/colab/production_collection.ipynb), sửa lại 2026-12-10 để thu bằng nhiều tài khoản:
- Biến `collector` (tên duy nhất mỗi tài khoản) và `only_batches` (mặc định `[]`: tự nhận lô trống qua claim).
- Ô phần cứng in vCPU, RAM, GPU và số worker gợi ý (tối đa 11).
- Mỗi lô do một tiến trình nền thu bằng đủ worker. Cứ 5 phút, notebook merge các family đã xong lên Drive, chạy `drop-merged` để dọn đĩa local, và in tốc độ (family/giờ) cùng thời gian còn lại của lô. Hết lô thì verify toàn lô một lần.
- Ô `import-batch` cho tar của laptop.
- Đã diễn tập trên Local bằng chính mã ô thu với family #1550: thu, merge, dọn local (`OFFLOADED`), verify đạt; chạy lại thì báo "đã xong trên Drive".

Bundle ([make_bundle.sh](../../../scripts/colab/make_bundle.sh), [setup_runtime.sh](../../../scripts/colab/setup_runtime.sh)) đóng `plan_p1_v8.jsonl` và `assigned.json`, kiểm cả hai theo bản ghi đóng băng.

## 2 · Kiểm chứng

| Kiểm tra | Kết quả |
| --- | --- |
| Dựng plan hai lần | `p1-v8` (`PYTHONHASHSEED` 31/98): hai tệp khớp từng byte, sha256 `a6b0855b…6203` |
| Mã mới dựng lại `p1-v7` | Khớp từng byte với snapshot đóng băng cũ `074033e9…b6`, tức refactor không đổi gì khác |
| `p1-v8` so với `p1-v7`, cả 24.000 bản ghi | Chỉ đổi `experiments.goal_tolerance_m`, `experiments.goal_strict_inequality` (trường mới), `generator_version`, cùng `config_sha256` và `execution_key` (băm của runtime) |
| Catalog | Không dựng lại vì `p1/v5` giữ nguyên. `verify_catalog_release` và test `test_earlier_releases_unchanged` đạt: SHA của v1–v5 không đổi |
| Reset native, family `p1-v8` | 12.000/12.000 đạt, collider `articulated`, 17,6 phút (10 worker), `records_sha256` `1a85b87e…c261` |
| Reset native, case | 1.841/1.841 case, 17.024 lần reset, 0 lỗi, 22,6 phút. `sources_key` `609f6de5…a8ac` trùng cổng family |
| K sau khi bỏ tick từ lần đầu d ≤ ε_g | K_rule 37 → K = 40 (bootstrap 200/200). Researcher giữ K = 48: ở K = 48, 99,8% số tick giữ ≥ 99% trọng số (`runs/p1v8/k_recheck/k_recheck.json`) |
| Kho lô (v2, 2026-12-10) | 18 lô: `eval_b01`…`eval_b05` = chỉ số 1–2000; `train_b01`…`train_b13` = 2001–7000 (train vị trí 1–5.000, liên tục). 7.000 family, mỗi family đúng một lô. v1 (gán máy, 2026-12-09) bị thay |
| Smoke `p1-v8`, 8 family, pha pilot | Bảng dưới. `verify --deep` 8/8 COMPLETED, 0 lỗi |
| pytest toàn bộ + ruff | Mục 3 |

**Smoke**, so với pilot `p1-v7` cùng family và cùng seed:

| Chỉ số | Card | Backend/H | Pilot `p1-v7` | `p1-v8` | Tick dừng = tick pilot đầu tiên d ≤ ε_g | GT trùng bit tới tick dừng |
| ---: | --- | --- | --- | --- | --- | --- |
| 627 | OT | ORCA/H2 | TIMEOUT 42,1 s, d 0,128 | **goal_reached 16,55 s, d 0,325** | 331 = 331 | có |
| 904 | MG | CSM/H1 | TIMEOUT 41,55 s, d 0,113 | **goal_reached 13,25 s, d 0,328** | 265 = 265 | có |
| 4272 | OS | CSM/H3 | TIMEOUT 44,5 s, d 0,139 | **goal_reached 15,1 s, d 0,331** | 302 = 302 | có |
| 5561 | FA | AVM/H2 | TIMEOUT 43,55 s, d 0,146 | **goal_reached 14,3 s, d 0,321** | 286 = 286 | có |
| 8276 | ND | CSM/H2 | TIMEOUT 40,7 s, d 0,118 | **goal_reached 15,25 s, d 0,321** | 305 = 305 | có |
| 8939 | BC | CSM/H2 | TIMEOUT 31,05 s, d 0,119 | **goal_reached 15,4 s, d 0,324** | 308 = 308 | có |
| 1550 | IN | AVM/H1 | goal_reached 10,25 s, d 0,098 | goal_reached 8,6 s, d 0,327 | 172 = 172 | có |
| 91 | FP | ORCA/H3 | TIMEOUT 55,5 s, d 1,019 | TIMEOUT 55,5 s, d 1,019 (robot chưa tới ε_g) | không vào ε_g | có, cả 1.111 tick |

Các ca từng TIMEOUT sát đích giờ kết thúc `goal_reached` đúng tại tick đầu tiên vào ε_g, trước đó trùng bit với pilot. Thất bại hợp lệ (FP) không đổi.

## 3 · Test

- **Test mới:**
  - `tests/unit/test_goal_termination.py`: engine và P5 cho cùng kết quả ngay dưới, đúng bằng và ngay trên ε_g; runtime 0,1 m bị từ chối.
  - `tests/dataset/test_collection_machines.py` (sửa 2026-12-10 theo kho lô chung, không chạy lại theo yêu cầu): kho lô phủ đủ, có niêm phong; mọi người thu; từ chối family trùng hoặc ngoài mốc; vòng `pack` → `import-batch` → `confirm-uploaded` (SHA sai thì không xóa, sau khi xác nhận thì family thành OFFLOADED và không bị thu lại); `verify --range`; giới hạn 12/11 worker; tạm dừng khi ổ thấp; pin shapely thống nhất.
- **Test cập nhật:**
  - `tests/dataset/test_dataset_v1_release.py`: `p1-v8`; ngưỡng P5 ở mọi bản ghi; `p1-v8` giữ phân bổ của `p1-v7`; `assigned.json` khớp quyết định và bản đóng băng; cổng reset `p1-v8`. Kết quả: 11 passed.
  - `tests/dataset/test_collection_pipeline.py`: store giả thêm `offloaded`.
- **Toàn bộ** (`runs/task_09_13/tools/pytest_shards.sh runs/p1v8/pytest 6`, native 04U): **903 test, 898 passed, 0 failed**, 4 skipped (test chỉ cho JuPedSim stock, chạy lại trên `.venv` stock: 4/4 passed), 1 xfailed (`test_n01b…`, D13-B). `.venv/bin/ruff check --no-cache .` báo All checks passed.

## 4 · Giới hạn

- **36 case nhãn `feasibility_class: UNKNOWN` cũ (Q5).** Catalog v1 không đổi. 399 family mang nhãn này dù `solvability = WITNESS`, và nhãn đi vào `scene_feasibility_status` của P5 ([TASK 09.13, giới hạn](TASK_09_13_REPORT.md#13-giới-hạn)).
- **Colab chưa nghiệm thu D19-EXEC.** Mỗi loại runtime Colab phải chạy preflight Colab (`run_preflight = True`) và có bằng chứng `PASS_COLAB_FIXTURES` trước khi thu: CLI từ chối Colab khi không có bằng chứng này.
- **Dung lượng một lô.**
  - 400 family ≈ 57 GiB với eval (trace full) hoặc ≈ 47 GiB với train compact, theo số đo pilot trước khi sửa ngưỡng; số thật sẽ nhỏ hơn vì episode sát đích ngắn lại.
  - Lúc đóng gói, store và tar cùng tồn tại, nên cần ~2 lần dung lượng lô. Với ~134 GB trống, sau lô đầu ổ còn khoảng 15–25 GB và việc thu sẽ chờ upload.
  - Kích thước lô nằm trong `assigned.json` đã đóng băng; đổi kích thước cần bản phân công mới.
- **Lỗi tất định.** Lô có family lỗi tất định (P5 quarantine) sẽ không được đóng gói; `run_machine` dừng để xử lý theo D18. Pilot có 0 lỗi kiểu này.
- **Loại render ảnh hưởng tới episode (đo 2026-12-10).** Thu family #1550 bằng EGL (GPU Intel) và bằng OSMesa (llvmpipe trên CPU):
  - OSMesa chậm hơn 4–10%.
  - Depth lệch tối đa 1 mm do làm tròn.
  - Sai lệch đó đổi quyết định MPPI từ tick 55. Episode vẫn đến đích ở cùng tick 172, vị trí cuối lệch ~2 mm.
  - Vì vậy một episode chỉ tái lập được từng bit trên cùng loại render. `runtime_sha256` ghi loại render cho từng episode; các runtime khác nhau trộn được (không khóa runtime theo máy từ 2026-12-10).
  - Dữ liệu train sẽ gồm episode render bằng Intel Iris (laptop), NVIDIA EGL (L4/T4) và llvmpipe (TPU/CPU).
- **Phần chưa kiểm được trên máy này.** `import-batch` trên Drive mount và `confirm-uploaded --drive-copy` mới được test trên đĩa local, chưa chạy với Google Drive thật.

## 5 · Tệp và lệnh

Dựng lại plan: `python -m scripts.dataset.plan build --catalog data/catalogs/p1/v5/catalog.json --size 24000 --generator p1-v8 --output <path>`. Phân công: `python -m scripts.dataset.collect assign --catalog … --plan <p1-v8> --output <bất kỳ> --config configs/dataset/collection_assignment_v2.yaml --assignment <assigned.json>`. Bằng chứng trong `runs/p1v8/`: các lần dựng plan, `reset/` (cổng family và case), `k_recheck/`, `smoke/` (store, `compare.json`, `verify_deep.json`), `pytest/`.
