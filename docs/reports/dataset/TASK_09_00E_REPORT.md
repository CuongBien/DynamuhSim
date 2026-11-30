# TASK 09.00E · Preflight native Local và Colab

> **Profile thu hiện hành (2026-11-29).** Intel RealSense D435i VGA thu Depth và RGB ở `640×480`, chung lịch mặc định `30 fps` và trễ công bố `40 ms`. Tâm quang học Depth cao `0,50 m` và trục nhìn hướng lên `5°`. Hai camera dùng nội chuẩn riêng và ngoại chuẩn theo D435i tham chiếu. Các kết quả bên dưới giữ cấu hình của lượt kiểm thử đã ghi. [Quyết định D04](../../research/RESEARCHER_DECISION_REGISTER.md#d04-vga--độ-phân-giải-và-nhịp-thu-depthrgb) · [Profile và lệnh thu](../../MUJOCO_D435I_DEPTH.md#thu-ảnh-nguồn-640480)

## Kết luận và phạm vi

**`READY_WITH_LIMITATIONS`**. **Local `PASS_LOCAL`** cho profile kiểm thử kỹ thuật đầu vào TASK 09.01. **Colab `NOT_EXECUTED_ON_COLAB`**. Cần chạy workflow bên dưới trên Colab thực và xác minh parity và Drive trước khi đưa Colab vào phân công thu. Phạm vi gồm probe ABI, dependency, render headless, MuJoCo–D435i với backend native, fixture GT/contact/replay và đóng gói log. Không có lượt thu dataset production. [Yêu cầu 09.00E](../../tasks/dataset/TASK_09_00E.md) · [Closeout 09.00](TASK_09_00_REPORT.md) · [Hồ sơ quyết định D19](../../research/RESEARCHER_DECISION_REGISTER.md#d19--localcolab-runtime-compatibility)

## Checkout và profile đã kiểm

- Repository DynamuhSim, nhánh `mujoco`, HEAD `219a1a5b241f835cc92c16c4666fc5925c6066fb`. Working tree dirty với các chỉnh sửa tài liệu có từ đầu lượt, cùng tài liệu closeout và công cụ chẩn đoán. Kiểm thử là fixture kỹ thuật. `AGENTS.md`, `COMMON_CONTRACT.md`, DOCX, 147 hàng ma trận, task 09.01, code/config runtime và artifact 08F được bảo toàn.
- Local dùng CPython 3.12.3 cp312, Linux x86_64/glibc 2.39, MuJoCo và mujoco-core 4.0.0, JuPedSim 1.4.2+task04u, Python-RVO2 0.0.0, NumPy 2.5.4, Shapely 2.1.2, Deprecated 1.2.18 và wrapt 1.17.3. Hai binary khớp SHA-256 đã khóa trong 08F. Probe giữ phiên bản 04U và kiểm các API bằng backend chạy thật. `check_human_env.py --strict` ở repo so chuỗi 1.4.2 stock; workflow dùng smoke API và kiểm distribution/ABI/hash 04U riêng. [Runtime archive 08F](../../benchmarks/REPRODUCIBILITY_PACKAGE.md)
- Mỗi smoke dùng seed 42, `worlds=corridor`, `scenarios=head_on`, Mecanum, D435i và một backend. Robot nhận `vx=0.3` m/s trong 4 tick, 100 substep và 0,2 s mô phỏng. YAML đã resolve và SHA-256 lưu cho từng backend trong manifest/log. Đo motion khác zero của robot và tất cả actor, depth có nguồn. Fixture kiểm frame, sensor mask/availability, seed, contact substep và replay.

## Kết quả kiểm thử

| Gate | Trạng thái | Bằng chứng |
| --- | --- | --- |
| T01 · Checkout, assets, ABI | PASS Local | SHA HEAD, dirty status, các asset tracked dưới `sim/mujoco`, lockfile, diagnostic hash và SHA binary ghi trong manifest. `pip check` exit 0. |
| T02 · Native headless | PASS Local | 5/5 smoke với Mecanum + D435i, gồm scripted, ORCA, SFM, AVM, CSM V2. Tất cả actor và robot tiến trạng thái. |
| T03 · Chạy Colab | NOT_EXECUTED_ON_COLAB | Workspace hiện tại không có Colab runtime/Drive đã mount. Workflow tái lập nằm bên dưới. Cổng chạy Colab chưa đạt. |
| T04 · Depth và backend native | PASS Local | EGL suite chọn lọc 25 đạt, 0 lỗi/skip. OSMesa fallback 19 đạt, 0 lỗi/skip cộng 5/5 smoke depth native. Sáu test depth bổ sung dùng fixture EGL ở chế độ EGL. |
| T05 · Parity pose/contact/GT | PASS Local, Colab chờ | So chính xác 10 fixture trace chuẩn hóa giữa lần chạy Local EGL và lần chạy Local OSMesa. Ba backend 04U có advance/stop/replay mỗi backend; fixture CSM có contact solver thực. Mỗi trace giữ seed, hash config/model, pose, GT 10 Hz và contact. ORCA còn chạy suite replay/contact native của repo. |
| T06 · Tài nguyên, fallback, publish | PASS Local | EGL và OSMesa đều báo Mesa llvmpipe. Cố ý dùng EGL device ID ngoài danh sách khiến EGL exit 1; OSMesa được chọn và chạy đủ 5 backend. Manifest ghi CPU/wall time, max RSS của tiến trình con và free bytes. Local filesystem kiểm publish/read-back SHA. Drive chưa được đo. |
| Hồi quy native trước/sau | PASS | 318 đạt, 4 bỏ qua mỗi lượt. Skip dành cho các biến thể stock/04R/04S. |
| Chẩn đoán pytest console | FAIL tái hiện | Hai lỗi import namespace `scripts` và `experiments` trong collection. Dùng module entry point. |
| Chốt SHA và yêu cầu Drive | PASS | Cố ý truyền SHA sai nhận BLOCKED (exit 1); gọi chế độ Colab khi Drive chưa mount dừng ở kiểm đối số (exit 2). `negative_gate.log`. |

Ở lần Local EGL đạt, renderer báo llvmpipe (LLVM 20.1.2), throughput vòng điều khiển có depth khoảng 15,2–16,8 tick/s theo backend, max RSS con khoảng 520 MiB, scratch free khoảng 161,2 GB. Đây là số đo smoke ngắn, có cạnh tranh tiến trình trên máy và chưa dùng để ước lượng Colab. Colab Pro cung cấp tài nguyên theo phiên, profile phải lưu kết quả đo thay vì suy ra thiết bị từ tên gói hoặc CUDA. [MuJoCo Rendering](https://mujoco.readthedocs.io/en/latest/programming/rendering.html) · [Google Colab FAQ](https://research.google.com/colaboratory/faq.html)

### Hai nguyên nhân môi trường tách biệt

Shell Local kế thừa entry `/opt/ros/` qua `PYTHONPATH`; `env -u PYTHONPATH` loại chúng khỏi import path tiến trình con. Với shell đã bỏ `PYTHONPATH`, cả hai phép thu thập test được chạy lại. `.venv/bin/pytest` vẫn fail import `scripts` và `experiments` (exit 2). `.venv/bin/python -m pytest` từ repo root thêm thư mục hiện hành vào `sys.path`, tìm được cả hai namespace và collect đủ 21 test (exit 0). Workflow dùng phương án này cùng interpreter đã kiểm, giữ nguyên hệ thống ROS và cấu hình test. [Tài liệu pytest về python -m pytest](https://docs.pytest.org/en/stable/how-to/usage.html#calling-pytest-through-python-m-pytest)

### Lệnh và artifact Local

Chạy từ repo root. Scratch của lượt hiện tại là `/tmp/narrow_nav_0900e.92mpjO`.

```bash
audit=/tmp/narrow_nav_0900e.92mpjO
native=/tmp/narrow_nav_0900/native/bin/python
ref="$audit/task_09_00e_8muiid4_"

env -u PYTHONPATH "$native" scripts/diagnostics/preflight_dataset_runtime.py \
  --platform local --expected-commit "$(git rev-parse HEAD)" \
  --scratch-dir "$audit" --publish-dir "$audit/persistent_probe"

env -u PYTHONPATH MUJOCO_EGL_DEVICE_ID=9999 "$native" scripts/diagnostics/preflight_dataset_runtime.py \
  --platform local --expected-commit "$(git rev-parse HEAD)" \
  --scratch-dir "$audit" --local-reference "$ref"

env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY "$native" -m pytest -q -ra
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m pytest --collect-only -q \
  tests/unit/test_benchmark_08a.py tests/unit/test_sfm_research_metrics.py
env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/pytest --collect-only -q \
  tests/unit/test_benchmark_08a.py tests/unit/test_sfm_research_metrics.py
env PYTHONPATH="$PWD/src" "$native" "$audit/p1_geometry.py" > "$audit/p1_geometry.json"
.venv/bin/ruff check .
git diff --check
```

`preflight_release.log` dẫn tới `task_09_00e_8muiid4_/`. `fallback.log` dẫn tới `task_09_00e_40gh83eb/`. Hai manifest ghi argv, renderer, exit codes, toolchain và timing. `parity_traces.json` chứa trường so sánh; raw fixture test lưu riêng trong scratch. `persistent_probe/` chứa tarball và marker checksum được ghi sau khi đọc lại. Kết quả hồi quy ở `baseline_native.log` và `final_native.log`. Phép tái hiện import nằm trong `import_diagnosis.log`. Probe ban đầu phát hiện symlink `*current` của pytest gây trùng khi gom trace; workflow đã bỏ qua bản alias và chạy lại qua cả hai renderer.

Kết quả closeout P1 trong `p1_geometry.json` kiểm sáu aperture 0,9–2,1 m. Ở fixture hành lang 10 × 0,9 m, floor walkable là 9,0 m², miền tâm robot theo đĩa bán kính 0,18 m là 5,2056 m², đường thẳng ngắn nhất trên centerline là 6,0 m. Ở pose reset này, bao chiếu XY của collider robot rộng 0,227 m theo Y và dài 0,240 m theo X; actor có đường kính collider 0,500 m. Đây là projection ở một pose, chưa đánh giá swept footprint. Sàng ngang theo đĩa bán kính config cho dư 0,040 m ở 0,90 m, trong khi b_r + b_h trong PBL6 cho thiếu 0,050 m trước planning margin. Do vậy fixture sàng theo đĩa chưa đủ làm witness tương tác. Phép kiểm XML cùng script xác nhận token cuối của công thức M2 là ∈.

## Quy trình tái lập trên Colab

Workflow chẩn đoán chạy trực tiếp trong Colab mà không cần notebook riêng. Mở Colab Pro, chọn Linux x86_64 với CPU là đủ để bắt đầu. Xác minh thư viện C++ của image trước khi dùng binary 08F. Google công bố danh sách phiên bản hệ điều hành/Python và thời hạn của runtime images. Python mặc định của phiên có thể khác cp312; dùng interpreter cách ly bên dưới. Binary JuPedSim 04U yêu cầu tối đa `GLIBC_2.35` và `GLIBCXX_3.4.32` theo `readelf --version-info` trên archive đã xác minh. RVO2 yêu cầu tới `GLIBCXX_3.4.29`. Nếu image thiếu ABI, ghi BLOCKED và chọn image tương thích hoặc build profile tách biệt rồi xác minh. [Colab Runtime Versions](https://research.google.com/colaboratory/runtime-version-faq.html)

### 1. Mount và chuẩn bị input

Trong một cell Python, mount Drive bằng tài khoản có quyền với thư mục dự án.

```python
from google.colab import drive

drive.mount("/content/drive")
```

Đặt checkout `mujoco` tại `/content/DynamuhSim`. Kiểm SHA đã pin của source và đảm bảo script chẩn đoán giống bản Local. Khi script còn trong working tree, chuyển đúng file đã duyệt sang checkout Colab bằng kênh chia sẻ đã có. Trong thư mục Drive dự án, đặt hai artifact native đã khóa của 08F và bundle preflight Local đã đạt. Bundle Local cung cấp `manifest.json` và `parity_traces.json`. Tên artifact và checksum nằm trong [gói tái lập 08F](../../benchmarks/REPRODUCIBILITY_PACKAGE.md). Drive cần mount thật. Output ở Drive, cài đặt và scratch ở `/content`.

### 2. Chuẩn bị venv đã khóa

Chạy trong một cell `%%bash`. Đổi `expected`, `storage` và `local_bundle` theo file đã được cung cấp. Chỉ cài thư viện hệ điều hành nếu thiếu trong Colab VM. Ubuntu dùng `libegl1`, `libgl1`, `libosmesa6` cho đường thử này.

```bash
set -euo pipefail
unset PYTHONPATH DISPLAY WAYLAND_DISPLAY
cd /content/DynamuhSim
expected=219a1a5b241f835cc92c16c4666fc5925c6066fb
storage=/content/drive/MyDrive/DynamuhSim
local_bundle=task_09_00e_8muiid4_.tar.gz
inputs="$storage/native-inputs"
work=$(mktemp -d /content/dynamuhsim_preflight.XXXXXX)
venv="$work/venv"

test "$(git rev-parse HEAD)" = "$expected"
test -f scripts/diagnostics/preflight_dataset_runtime.py
mountpoint -q /content/drive
mkdir -p "$storage/preflight-results"

cp "$inputs/jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl" "$work/"
cp "$inputs/pyrvo2-cp312-installed.tar.gz" "$work/"
cp "$inputs/$local_bundle" "$inputs/$local_bundle.sha256" "$work/"
cd "$work"
sha256sum --check <<'SUMS'
76997cc89c2cbfd44fb7279925cfa2ac884a06802b14bd2c3f1bed8d8eebd94c  jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl
9a14d2c641249502e056ddee80494acd77e63cdb9ac0443a4e0af6ab800f9617  pyrvo2-cp312-installed.tar.gz
SUMS
sha256sum --check "$local_bundle.sha256"
mkdir local-reference
tar -xzf "$local_bundle" -C local-reference manifest.json parity_traces.json

python -m venv "$work/tools"
"$work/tools/bin/python" -m pip install 'uv==0.13.7'
uv="$work/tools/bin/uv"
"$uv" venv --seed --python 3.12.3 "$venv"
cd /content/DynamuhSim
UV_PROJECT_ENVIRONMENT="$venv" "$uv" sync --locked --inexact --extra dev --extra sim --python "$venv/bin/python"
"$venv/bin/python" -m pip install 'shapely==2.1.2' 'Deprecated==1.2.18' 'wrapt==1.17.3'
"$venv/bin/python" -m pip install --no-deps --no-index "$work/jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl"
site=$("$venv/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
tar -xzf "$work/pyrvo2-cp312-installed.tar.gz" -C "$site"
"$venv/bin/python" -m pip check

"$venv/bin/python" scripts/diagnostics/preflight_dataset_runtime.py \
  --platform colab --expected-commit "$expected" --scratch-dir "$work" \
  --publish-dir "$storage/preflight-results" --local-reference "$work/local-reference"
```

### 3. Đọc kết quả Colab

Kiểm `manifest.json`, `pytest.xml`, renderer thực, config hashes và log. `PASS_COLAB_FIXTURES` cần lần chạy Colab thực, trace pose/GT/contact khớp theo tiêu chí exact của fixture 08F và tarball đọc lại có marker SHA-256 hợp lệ. Nếu sai số số học cho kết quả khác, giữ cả hai manifest/traces để đánh giá riêng theo tolerance có căn cứ. Exact là phép sàng đang dùng từ fixture, chưa phải dung sai nghiên cứu mới cho mọi máy. `COLAB_FIXTURES_PASS_PARITY_PENDING` chỉ xác nhận chạy fixture Colab khi thiếu reference. `BLOCKED` giữ lỗi để khoanh collider/backend/renderer/ABI hoặc lưu trữ. Các công việc Local tiếp tục theo cổng Local đã đạt.

Dung lượng 5 TB là ngân sách Drive do researcher cung cấp. `disk_usage` chỉ báo số byte filesystem nhìn thấy; quota thật, thời gian upload/đọc lại và throughput pilot cần xác minh trên Colab. Preflight lưu bundle log nhỏ; collector, shards production và merge theo plan thuộc 09.11B/09.11C. Dữ liệu có thể ở Drive và được sử dụng trực tiếp từ Colab.
