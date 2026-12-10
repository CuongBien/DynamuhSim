# Hướng dẫn thu dữ liệu trên Google Colab

Tài liệu này dành cho thành viên thu dữ liệu bằng Colab. Làm lần lượt các phần, từ chuẩn bị cho tới thu tiếp sau khi bị ngắt kết nối. Thu trên laptop thì xem [notebook hướng dẫn chung](DATA_COLLECTION_GUIDE.ipynb).

Notebook dùng để thu: [`scripts/colab/production_collection.ipynb`](../../scripts/colab/production_collection.ipynb).

## 0 · Ai thu gì: không quan trọng, chỉ cần không trùng

Mốc 5.000 train + 2.000 eval được chia thành **18 lô chung**, mỗi lô ≤ 400 family. Danh sách nằm trong `configs/dataset/collection_assignment_v2.json`.

| Lô | Chỉ số plan |
| --- | --- |
| `eval_b01` … `eval_b05` | 1–2000 (400 mỗi lô) |
| `train_b01` … `train_b12` | 2001–6800 (400 mỗi lô) |
| `train_b13` | 6801–7000 (200) |

Lô không thuộc riêng tài khoản hay laptop nào. Hai cơ chế ngăn trùng:

1. **Claim.** Trước khi thu một lô, người thu ghi tệp `DynamuhSim/collection/claims/<lô>.json` chứa tên mình và thời hạn.
   - Colab tự làm việc này: notebook tự nhận lô còn trống và gia hạn claim mỗi 5 phút.
   - Notebook bỏ qua lô đã xong hoặc lô người khác đang giữ.
   - Phiên bị ngắt quá 1 giờ thì claim hết hạn và người khác được nhận lại lô đó.
   - Laptop tạo claim hạn 72 giờ trong `outbox/claims/`; người dùng laptop phải upload tệp đó lên Drive.
2. **Store.** Kho chung trên Drive chỉ giữ **một** bản cho mỗi family. Bản thứ hai, kể cả do quên claim, bị từ chối (`refused_duplicates`) và không bao giờ tạo episode trùng.

Mỗi tài khoản Colab chỉ cần một **tên người thu duy nhất** (`collector`, ví dụ `colab_an_1`, `colab_binh_1`). Tên này được ghi vào mọi episode.

**Chọn runtime.** Việc thu chạy trên CPU, nên runtime nhiều nhân vật lý nhất là nhanh nhất:

| Runtime | Worker | Render | Một lô 400 family |
| --- | --- | --- | --- |
| **TPU** (24 vCPU AMD EPYC, 47 GB) | 11 | `osmesa` (CPU) | ~14–20 giờ |
| L4 High-RAM | 11 | `egl` (GPU) | ~17–36 giờ |
| T4 High-RAM | 7 | `egl` (GPU) | ~27–57 giờ |
| CPU High-RAM | 7 | `osmesa` (CPU) | ~27–57 giờ |

Các con số trên là ước lượng. Sau 15–30 phút, notebook tự in tốc độ thật.

Các runtime khác nhau (TPU, L4, T4, CPU) dùng song song được. Mỗi episode ghi người thu và runtime của nó, gồm cả loại render.

## 1 · Người điều phối chuẩn bị (một lần cho mỗi commit)

1. **Dựng bundle** trên laptop TV1, ở cây git sạch: `bash scripts/colab/make_bundle.sh`. Lệnh tạo trong `runs/colab_bundles/` ba tệp có đuôi `<sha12>` (12 ký tự đầu của commit).
2. **Tạo bằng chứng Local:** `bash scripts/setup/install_environments.sh --preflight` (hoặc chạy preflight như trong notebook hướng dẫn chung). Bằng chứng nằm ở `runs/runtime_proof/local_<sha12>/publish/`.
3. **Tạo thư mục `DynamuhSim`** trên Drive và upload đúng cấu trúc sau:

   ```text
   DynamuhSim/
   ├── bundles/              DynamuhSim_<sha12>.bundle, dataset_v1_inputs_<sha12>.tar.gz, SHA256SUMS_<sha12>
   ├── native-inputs/        jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl, pyrvo2-cp312-installed.tar.gz
   ├── inputs/               setup_runtime.sh            (chép từ scripts/colab/setup_runtime.sh)
   ├── notebooks/            production_collection.ipynb (chép từ scripts/colab/)
   ├── preflight-results/
   │   └── local/            task_09_00e_*.tar.gz và .tar.gz.sha256 (bằng chứng Local của <sha12>)
   ├── collection/           (để trống; store chung, notebook tự ghi)
   ├── logs/                 (notebook tự tạo)
   └── uploads/              (tar của laptop, để người điều phối ghép)
   ```

4. **Chia sẻ** thư mục `DynamuhSim` cho từng tài khoản Colab với quyền **Người chỉnh sửa (Editor)**.
5. **Thông báo** cho thành viên: commit đầy đủ 40 ký tự (`git rev-parse HEAD`). Mỗi tài khoản tự đặt tên `collector` duy nhất.

**Dung lượng Drive.** Tệp do tài khoản nào tạo thì tính vào dung lượng của tài khoản đó, kể cả khi nằm trong thư mục được chia sẻ. Mỗi lô 400 family chiếm khoảng 47–57 GB trên Drive. Mỗi tài khoản cần gói Drive đủ chỗ (ví dụ 200 GB); nếu nhóm có Google Workspace thì dùng một Shared Drive.

## 2 · Mỗi tài khoản Colab chuẩn bị (một lần)

1. Mở link chia sẻ thư mục `DynamuhSim`, rồi chọn **Sắp xếp → Thêm lối tắt vào Drive → Drive của tôi**. Lối tắt phải nằm ngay trong "Drive của tôi" và tên đúng là `DynamuhSim`. Notebook đọc đường dẫn `/content/drive/MyDrive/DynamuhSim`.
2. Kiểm dung lượng Drive còn trống (mục 1).
3. Mở `DynamuhSim/notebooks/production_collection.ipynb` bằng **Google Colaboratory**, rồi chọn **Tệp → Lưu bản sao trong Drive**. Từ đây chỉ làm việc trên bản sao của mình, để giữ các biến riêng của tài khoản.
4. Chọn **Thời gian chạy (Runtime) → Thay đổi loại thời gian chạy**: chọn TPU, L4 hoặc T4, và bật **High-RAM** nếu có.

## 3 · Phiên đầu tiên: từ lúc kết nối tới lúc thu

1. Nhấn **Kết nối (Connect)** ở góc phải.
2. Sửa **ô tham số** (ô thứ tư, bắt đầu bằng `import json`):

   ```python
   expected_commit = "<commit 40 ký tự người điều phối thông báo>"
   collector = "colab_an_1"                           # tên DUY NHẤT của tài khoản này
   only_batches = []                                  # [] = tự nhận lô còn trống
   lease_hours = 1.0                                  # claim hết hạn sau 1 giờ không gia hạn
   setup = True                                       # mọi phiên mới
   run_preflight = True                               # chỉ phiên đầu của mỗi loại runtime
   workers = None                                     # tự chọn theo phần cứng
   mujoco_gl = None                                   # tự chọn egl/osmesa
   ```

3. Chọn **Thời gian chạy → Chạy tất cả (Run all)**. Kết quả từng ô:

   | Ô | Việc | Kết quả đúng | Thời gian |
   | --- | --- | --- | --- |
   | Mount Drive | Cấp quyền cho Colab đọc Drive | `Mounted at /content/drive` | < 1 phút |
   | Phần cứng | In vCPU, RAM, GPU, worker gợi ý, render | Ví dụ TPU: `vCPU 24 … worker gợi ý 11 \| render osmesa` | tức thì |
   | Tham số | Đặt biến | Không in gì | tức thì |
   | Cài đặt + preflight | Clone bundle, dựng môi trường, chạy preflight D19 | `dataset v1 inputs match the freeze record`, `runtime mujoco 4.0.0 …`, rồi `PASS_COLAB_FIXTURES` (hoặc `COLAB_FIXTURES_PASS_PARITY_PENDING`) | Cài 5–10 phút, preflight 5–10 phút |
   | Kiểm tra | Commit, cây git sạch, SHA catalog/plan/assigned.json, bằng chứng preflight | In tên người thu, worker, render, số lô có thể nhận | < 1 phút |
   | Tình trạng lô | Claim hiện tại của từng lô | `train_b01  400 family \| CLAIMED bởi colab_binh_1 …` hoặc `trống` | < 1 phút |
   | **Thu** | Thu từng lô đã chọn | Mỗi 5 phút một dòng tiến độ (mục 4) | nhiều giờ |

4. Preflight lưu bằng chứng lên `DynamuhSim/preflight-results/`. Các phiên sau dùng lại bằng chứng này, không cần chạy lại preflight.

## 4 · Trong lúc thu

Mỗi 5 phút notebook in một dòng như sau:

```text
14:05 train_b03: 37/400 trên Drive | 21.3 family/giờ | còn ~17.0 giờ | đĩa trống 180 GB
```

- **`37/400 trên Drive`**: số family đã lưu an toàn trên Drive. Bản trên máy Colab của các family này đã được xóa để đĩa không đầy.
- **`family/giờ`, `còn ~… giờ`**: tốc độ đo thật và thời gian còn lại của lô. Gửi các số này cho người điều phối.
- **Log chi tiết:** `DynamuhSim/logs/<máy>_<tài khoản>_<lô>.log`.

Giữ cho phiên sống:

- Để tab Colab mở; máy tính không được ngủ (tắt chế độ sleep, cắm sạc).
- Không chạy ô khác trong lúc ô thu đang chạy.
- Theo dõi số đơn vị tính toán (compute units) còn lại trong mục **Tài nguyên**.

Hết một lô, notebook verify toàn lô trên Drive, in `… COMPLETED trên Drive sau X giờ; lỗi: không` đánh dấu claim `DONE`, rồi tự nhận lô kế tiếp còn trống.

## 5 · Khi bị ngắt kết nối

Phiên có thể bị ngắt vì giới hạn thời gian (thường dưới 24 giờ), mất mạng, đóng tab quá lâu hoặc hết compute units.

**Dữ liệu nào an toàn, dữ liệu nào mất:**

- Mọi family đã báo "trên Drive": **an toàn**, không bao giờ thu lại.
- Các family đang thu dở (tối đa bằng số worker) và các family đã thu xong nhưng chưa tới lượt merge 5 phút: **mất**, và sẽ được thu lại khi chạy tiếp. Đây là điều bình thường.
- Không có gì bị ghi đè hay trùng. Store chung từ chối family trùng.

**Phân biệt hai trường hợp:**

| Trường hợp | Dấu hiệu | `/content` còn không | Đặt `setup` |
| --- | --- | --- | --- |
| Máy Colab mới (bị ngắt, hết hạn, hoặc chọn "Ngắt kết nối và xóa thời gian chạy") | Notebook báo kết nối lại; `/content/DynamuhSim` không còn | Mất hết | `True` |
| Chỉ khởi động lại phiên (Runtime → Khởi động lại phiên) | Biến bị mất nhưng file còn | Còn | Có thể `False` |

Khi không chắc thì cứ đặt `setup = True`; script cài sẽ bỏ qua phần đã có.

## 6 · Thu tiếp sau khi bị ngắt

1. Mở lại **bản sao notebook của bạn** và nhấn **Kết nối**. Có thể chọn runtime khác nếu runtime cũ hết.
2. Ở ô tham số, giữ nguyên `expected_commit` và **cùng `collector`** (để giữ claim của bạn), rồi đặt:

   ```python
   setup = True
   run_preflight = False     # dùng lại bằng chứng preflight đã lưu trên Drive
   ```

3. Chọn **Chạy tất cả**. Ô cài đặt in `dùng bằng chứng task_09_00e_….tar.gz PASS_…`.
4. Ô thu bỏ qua lô đã xong (`… đã xong trên Drive`) và thu tiếp lô đang dở. Trước khi bắt đầu, nó kiểm checksum các family đã có trên Drive trong lô, nên lần chạy lại có thể mất vài phút trước dòng tiến độ đầu tiên.

**Vắng quá `lease_hours` (1 giờ):** người khác có thể đã nhận lại lô bạn đang thu. Khi đó notebook báo `bỏ qua: held` cho lô đó và tự nhận lô khác. Các family bạn đã đẩy lên Drive vẫn được giữ.

## 7 · Xử lý sự cố

| Thông báo | Nguyên nhân | Cách xử lý |
| --- | --- | --- |
| `assert ... os.path.ismount("/content/drive")` | Chưa mount Drive | Chạy lại ô mount và cấp quyền |
| `FileNotFoundError … DynamuhSim/inputs/setup_runtime.sh` | Thiếu lối tắt `DynamuhSim` trong "Drive của tôi", hoặc thiếu tệp | Làm lại mục 2.1; báo người điều phối nếu thiếu tệp |
| `sha256sum: WARNING … FAILED` khi cài | Bundle tải lên bị hỏng hoặc sai commit | Báo người điều phối upload lại |
| `Thiếu bằng chứng Local …` | Chưa có tar trong `preflight-results/local/` | Báo người điều phối (mục 1.2) |
| Preflight in `BLOCKED` kèm `exact parity … failed` | Khác biệt Local–Colab trên fixture (chỉ dùng để chẩn đoán) | Đặt `local_reference = ""` rồi chạy lại preflight để được `COLAB_FIXTURES_PASS_PARITY_PENDING`; gửi cả hai kết quả cho người điều phối |
| `Chưa có preflight Colab đạt cho commit này` | Phiên đầu của commit hoặc runtime này | Đặt `run_preflight = True` rồi chạy lại |
| `lô không tồn tại` | Gõ sai tên trong `only_batches` | Sửa `only_batches` hoặc để `[]` |
| `collector: chữ thường, số, _` | Tên người thu không hợp lệ | Đặt tên như `colab_an_1` |
| `bỏ qua: held bởi …` | Lô đang có người khác giữ | Bình thường; notebook tự sang lô khác |
| `family đã có trên Drive (bản khác) nên bị từ chối` | Lô bị thu ở hai nơi (ví dụ laptop quên upload claim) | Không tạo trùng: store giữ bản đến trước. Báo người điều phối |
| `collect lỗi (exit …)` hoặc `lô chưa đủ` | Một family lỗi | Không sửa gì; gửi đường dẫn log cho người điều phối |
| Tốc độ thấp hơn nhiều so với bảng ở mục 0 | Runtime chậm hoặc bị chia tài nguyên | Gửi dòng tiến độ cho người điều phối |

## 8 · Người điều phối: ghép tar của laptop

Laptop gửi `<lô>.tar` và `.tar.sha256` vào `DynamuhSim/uploads/`, cùng tệp claim vào `DynamuhSim/collection/claims/`. Trong một phiên Colab bất kỳ đã qua bước kiểm tra, chạy ô **import-batch** cuối notebook. Ô này kiểm SHA-256 rồi ghép vào `DynamuhSim/collection/`; family đã có trên Drive với nội dung khác bị từ chối (`refused_duplicates`), phần còn lại vẫn được ghép. Sau khi ghép xong, báo laptop chạy `confirm-uploaded <lô>` để xóa bản local.
