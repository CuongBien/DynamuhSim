#!/usr/bin/env bash
# Install every Python environment this repository uses, pinned, on Ubuntu 24.04 x86_64.
#
#   1. .venv                      CPython 3.12.3 + uv.lock (extras dev, sim, navigation,
#                                 human-jupedsim) with stock JuPedSim 1.4.2 and the pinned RVO2
#                                 binary: tests, ruff, tools that use the stock backends.
#   2. runs/native_runtime/venv   the dataset runtime: JuPedSim 1.4.2+task04u wheel and the pinned
#                                 RVO2 binary on top of .venv (a .pth file adds .venv and src/).
#                                 Every collection, pytest run and preflight uses this interpreter.
#   3. (optional) runs/dataset_v1/inputs/   plan p1-v8 rebuilt from the catalog and checked
#                                 against configs/dataset/dataset_v1_freeze.json, plus assigned.json.
#
# Usage (from anywhere inside the checkout):
#   bash scripts/setup/install_environments.sh [--native-inputs DIR] [--dataset-inputs] [--preflight]
#        [--jupyter] [--apt] [--force] [--venv PATH] [--native-venv PATH]
#
#   --native-inputs DIR  directory holding jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl and
#                        pyrvo2-cp312-installed.tar.gz (Drive: MyDrive/DynamuhSim/native-inputs/).
#                        Default: runs/colab_bundles/native-inputs, then the original build paths.
#   --dataset-inputs     also rebuild plan p1-v8 and copy assigned.json into runs/dataset_v1/inputs/
#   --preflight          also run the D19 preflight (PASS_LOCAL evidence in runs/runtime_proof/)
#   --jupyter            also create a separate kernel "NarrowNav (hướng dẫn thu dữ liệu)" for
#                        docs/setup/DATA_COLLECTION_GUIDE.ipynb (its own venv; runtimes untouched)
#   --apt                install missing system packages with sudo apt-get (otherwise print the command)
#   --force              delete and recreate both environments
#   --venv/--native-venv install somewhere else (e.g. to test without touching the working ones)
#
# The script never changes tracked files. It refuses a different Python version, a wheel or
# binary whose SHA-256 differs from the pin, and a stack that differs from the preflight pins.
set -euo pipefail
unset PYTHONPATH VIRTUAL_ENV UV_PROJECT_ENVIRONMENT

UV_VERSION=0.13.7
PY_VERSION=3.12.3
WHEEL=jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl
WHEEL_SHA=76997cc89c2cbfd44fb7279925cfa2ac884a06802b14bd2c3f1bed8d8eebd94c
RVO2=pyrvo2-cp312-installed.tar.gz
RVO2_SHA=9a14d2c641249502e056ddee80494acd77e63cdb9ac0443a4e0af6ab800f9617
APT_PACKAGES=(python3-venv git time libegl1 libgl1 libosmesa6)

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
venv=$repo/.venv
native=$repo/runs/native_runtime/venv
native_inputs=""
dataset_inputs=0
preflight=0
jupyter=0
apt=0
force=0
while [ $# -gt 0 ]; do
  case $1 in
    --native-inputs) native_inputs=$(realpath "$2"); shift 2 ;;
    --dataset-inputs) dataset_inputs=1; shift ;;
    --preflight) preflight=1; shift ;;
    --jupyter) jupyter=1; shift ;;
    --apt) apt=1; shift ;;
    --force) force=1; shift ;;
    --venv) venv=$(realpath -m "$2"); shift 2 ;;
    --native-venv) native=$(realpath -m "$2"); shift 2 ;;
    -h|--help) sed -n '2,32p' "${BASH_SOURCE[0]}"; exit 0 ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
done
cd "$repo"
step() { printf '\n==> %s\n' "$*"; }
die() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

step "0/6 Nền tảng và gói hệ thống"
[ "$(uname -s)/$(uname -m)" = "Linux/x86_64" ] || die "cần Linux x86_64 (wheel native là cp312 linux_x86_64)"
missing=()
for pkg in "${APT_PACKAGES[@]}"; do
  dpkg -s "$pkg" >/dev/null 2>&1 || missing+=("$pkg")
done
if [ ${#missing[@]} -gt 0 ]; then
  if [ $apt = 1 ]; then
    sudo apt-get update -qq && sudo apt-get install -y "${missing[@]}"
  else
    die "thiếu gói hệ thống: ${missing[*]}. Chạy: sudo apt-get install -y ${missing[*]}  (hoặc thêm --apt)"
  fi
fi
echo "OK: $(. /etc/os-release && echo "$PRETTY_NAME"), glibc $(ldd --version | head -1 | awk '{print $NF}')"

step "1/6 uv $UV_VERSION"
uv=""
if command -v uv >/dev/null && [ "$(uv --version | awk '{print $2}')" = "$UV_VERSION" ]; then
  uv=$(command -v uv)
else
  tools=$repo/runs/env_tools/uv
  if [ ! -x "$tools/bin/uv" ] || [ "$("$tools/bin/uv" --version | awk '{print $2}')" != "$UV_VERSION" ]; then
    rm -rf "$tools" && python3 -m venv "$tools"
    "$tools/bin/python" -m pip install -q "uv==$UV_VERSION"
  fi
  uv=$tools/bin/uv
fi
echo "OK: $uv ($("$uv" --version))"

step "2/6 CPython $PY_VERSION"
python=""
for candidate in /usr/bin/python3.12 "$(command -v python3.12 || true)"; do
  if [ -x "$candidate" ] && [ "$("$candidate" -c 'import platform; print(platform.python_version())')" = "$PY_VERSION" ]; then
    python=$candidate; break
  fi
done
if [ -z "$python" ]; then
  "$uv" python install "$PY_VERSION"
  python=$("$uv" python find "$PY_VERSION")
fi
echo "OK: $python"

step "3/6 Tệp native đã khóa (JuPedSim 04U, RVO2)"
find_input() {
  for dir in "$native_inputs" "$repo/runs/colab_bundles/native-inputs" "$repo/runs/task_08b/jupedsim_04u" "$repo/runs/task_08f/native"; do
    [ -n "$dir" ] && [ -f "$dir/$1" ] && { echo "$dir/$1"; return; }
  done
}
wheel_path=$(find_input "$WHEEL"); rvo2_path=$(find_input "$RVO2")
[ -n "$wheel_path" ] && [ -n "$rvo2_path" ] || die "thiếu $WHEEL hoặc $RVO2. Tải từ Drive MyDrive/DynamuhSim/native-inputs/ rồi chạy lại với --native-inputs <thư mục>"
echo "$WHEEL_SHA  $wheel_path" | sha256sum --check --quiet || die "SHA-256 của $WHEEL sai"
echo "$RVO2_SHA  $rvo2_path" | sha256sum --check --quiet || die "SHA-256 của $RVO2 sai"
echo "OK: $wheel_path"; echo "OK: $rvo2_path"

step "4/6 .venv theo uv.lock ($venv)"
if [ $force = 1 ]; then rm -rf "$venv" "$native"; fi
if [ -x "$venv/bin/python" ]; then
  have=$("$venv/bin/python" -c 'import platform; print(platform.python_version())')
  [ "$have" = "$PY_VERSION" ] || die "$venv dùng Python $have; chạy lại với --force để dựng lại bằng $PY_VERSION"
else
  "$uv" venv --seed --python "$python" "$venv"
fi
# --inexact keeps unrelated packages of an existing .venv; a new .venv holds exactly the lockfile.
UV_PROJECT_ENVIRONMENT=$venv "$uv" sync --locked --inexact --python "$venv/bin/python" \
  --extra dev --extra sim --extra navigation --extra human-jupedsim
venv_site=$("$venv/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
if ! "$venv/bin/python" -c 'import rvo2' 2>/dev/null; then
  tar -xzf "$rvo2_path" -C "$venv_site"
fi
"$venv/bin/python" -c 'import pip' 2>/dev/null || "$venv/bin/python" -m ensurepip -q

step "5/6 Runtime native ($native)"
if [ ! -x "$native/bin/python" ]; then
  "$venv/bin/python" -m venv --without-pip "$native"
fi
native_site=$("$native/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
printf '%s\n%s\n' "$venv_site" "$repo/src" > "$native_site/locked-repo-deps.pth"
[ -f "$native_site/rvo2.cpython-312-x86_64-linux-gnu.so" ] || tar -xzf "$rvo2_path" -C "$native_site"
if ! "$native/bin/python" -c 'import importlib.metadata as m, sys; sys.exit(m.version("jupedsim") != "1.4.2+task04u")' 2>/dev/null; then
  "$venv/bin/python" -m pip --python "$native/bin/python" install -q --no-index --no-deps --ignore-installed \
    --no-compile "$wheel_path"
fi

step "6/6 Kiểm tra"
env -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl "$native/bin/python" -B - "$venv/bin/python" <<'PY'
import hashlib, importlib.metadata as md, os, pathlib, subprocess, sys

want = {"mujoco": "4.0.0", "mujoco-core": "4.0.0", "numpy": "2.5.4", "shapely": "2.2.0",
        "jupedsim": "1.4.2+task04u", "pyrvo2": "0.0.0", "hydra-core": "1.3.8", "omegaconf": "2.3.1"}
have = {name: md.version(name) for name in want}
bad = {k: (have[k], v) for k, v in want.items() if have[k] != v}
if bad:
    sys.exit(f"native runtime package versions differ (have, want): {bad}")
import jupedsim, mujoco, rvo2  # noqa: E401
native = {"jupedsim": "5ebdd4593786734392fefa0c3748f4431d3de53fb857614f6a36a8919b23ec65",
          "rvo2": "af2aac265a6fee5bd01fdb1dbeb14df557b3f9c36a43aff0ee0deb9b9012ccf3"}
ext = {"jupedsim": next(pathlib.Path(jupedsim.__file__).parent.glob("py_jupedsim*.so")),
       "rvo2": pathlib.Path(rvo2.__file__)}
for name, path in ext.items():
    if hashlib.sha256(path.read_bytes()).hexdigest() != native[name]:
        sys.exit(f"{name} native extension hash differs: {path}")
from narrow_nav.humans.jupedsim_bridge.coupled_backend import _native_runtime
_native_runtime("sfm_jupedsim", allow_legacy=False)
ctx = mujoco.GLContext(64, 64); ctx.make_current(); ctx.free()
stock = subprocess.run([sys.argv[1], "-c", "import importlib.metadata as m; print(m.version('jupedsim'))"],
                       capture_output=True, text=True, check=True).stdout.strip()
print("OK: native", sys.executable, {k: have[k] for k in ("mujoco", "numpy", "shapely", "jupedsim")},
      "EGL ok; .venv jupedsim", stock)
PY

if [ $dataset_inputs = 1 ]; then
  step "Đầu vào dataset v1 đã đóng băng (plan p1-v8, assigned.json)"
  inputs=$repo/runs/dataset_v1/inputs
  mkdir -p "$inputs"
  read -r plan_sha assign_path < <("$native/bin/python" -c "import json; f=json.load(open('configs/dataset/dataset_v1_freeze.json')); print(f['plan']['snapshot_sha256'], f['assignment']['path'])")
  if [ ! -f "$inputs/plan_p1_v8.jsonl" ] || [ "$(sha256sum "$inputs/plan_p1_v8.jsonl" | cut -d' ' -f1)" != "$plan_sha" ]; then
    rm -f "$inputs/plan_p1_v8.jsonl"
    env -u DISPLAY -u WAYLAND_DISPLAY "$native/bin/python" -B -m scripts.dataset.plan build \
      --catalog data/catalogs/p1/v5/catalog.json --size 24000 --generator p1-v8 \
      --output "$inputs/plan_p1_v8.jsonl" > /dev/null
  fi
  [ "$(sha256sum "$inputs/plan_p1_v8.jsonl" | cut -d' ' -f1)" = "$plan_sha" ] || die "plan p1-v8 differs from the freeze record"
  cp "$assign_path" "$inputs/assigned.json"
  echo "OK: $inputs/plan_p1_v8.jsonl ($plan_sha), $inputs/assigned.json"
fi

if [ $preflight = 1 ]; then
  step "Preflight D19 (PASS_LOCAL)"
  commit=$(git rev-parse HEAD)
  [ -z "$(git status --porcelain --untracked-files=no)" ] || die "preflight cần cây git sạch (git status)"
  proof=$repo/runs/runtime_proof/local_${commit:0:12}
  mkdir -p "$proof/scratch" "$proof/publish"
  env -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl "$native/bin/python" -B scripts/diagnostics/preflight_dataset_runtime.py \
    --platform local --expected-commit "$commit" --scratch-dir "$proof/scratch" --publish-dir "$proof/publish" | tail -1
fi

if [ $jupyter = 1 ]; then
  step "Kernel Jupyter cho notebook hướng dẫn"
  kernel=$repo/runs/env_tools/jupyter
  [ -x "$kernel/bin/python" ] || "$uv" venv --seed --python "$python" "$kernel"
  "$uv" pip install -q --python "$kernel/bin/python" ipykernel
  "$kernel/bin/python" -m ipykernel install --user --name narrownav-guide --display-name "NarrowNav (hướng dẫn thu dữ liệu)"
fi

cat <<EOF

Xong. Hai interpreter:
  $venv/bin/python             (pytest stock, ruff, công cụ)
  $native/bin/python  (thu dataset, pytest native, preflight)
Kiểm tra nhanh:
  env -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl $native/bin/python -B -m pytest -q tests/unit/test_goal_termination.py
EOF
