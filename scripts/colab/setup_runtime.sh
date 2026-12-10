#!/usr/bin/env bash
# Colab side: clone the bundle at COMMIT and build the pinned native runtime (D19 recipe).
#   scripts/colab/setup_runtime.sh COMMIT   (run from anywhere; uses $STORAGE, $REPO, $VENV)
set -euo pipefail
unset PYTHONPATH DISPLAY WAYLAND_DISPLAY
commit=$1
# GNU time measures the peak RSS of every debug step.
[ -x /usr/bin/time ] || { apt-get -qq update && apt-get -qq install -y time > /dev/null; }
# Runtimes without an NVIDIA GPU (TPU, CPU) render with OSMesa (llvmpipe).
dpkg -s libosmesa6 > /dev/null 2>&1 || { apt-get -qq update && apt-get -qq install -y libosmesa6 > /dev/null; }
storage=${STORAGE:-/content/drive/MyDrive/DynamuhSim}
repo=${REPO:-/content/DynamuhSim}
venv=${VENV:-/content/nav_venv}
short=${commit:0:12}
shapely_version=${NARROW_NAV_SHAPELY_VERSION:-2.2.0}
bundles="$storage/bundles"
inputs="$storage/native-inputs"

cd "$bundles"
sha256sum --check "SHA256SUMS_${short}"
if [ ! -d "$repo/.git" ]; then
  git clone --no-checkout "$bundles/DynamuhSim_${short}.bundle" "$repo"
fi
cd "$repo"
git fetch -q "$bundles/DynamuhSim_${short}.bundle" "+refs/heads/*:refs/remotes/bundle/*" || true
git checkout -q --detach "$commit"
test "$(git rev-parse HEAD)" = "$commit"
# Dataset v1 inputs: plan p1-v8 snapshot, the machine assignment and the freeze record, checked
# against git (refrozen 2026-12-09).
mkdir -p "$repo/runs/dataset_v1"
tar -xzf "$bundles/dataset_v1_inputs_${short}.tar.gz" -C "$repo/runs/dataset_v1"
cmp "$repo/runs/dataset_v1/inputs/dataset_v1_freeze.json" "$repo/configs/dataset/dataset_v1_freeze.json"
python3 - "$repo" <<'PY'
import hashlib, json, sys
from pathlib import Path
repo = Path(sys.argv[1])
freeze = json.loads((repo / "configs/dataset/dataset_v1_freeze.json").read_text())
def sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()
assert sha(repo / freeze["catalog"]["path"]) == freeze["catalog"]["file_sha256"], "catalog"
assert sha(repo / freeze["catalog"]["manifest_path"]) == freeze["catalog"]["manifest_sha256"], "MANIFEST"
assert sha(repo / "runs/dataset_v1/inputs/plan_p1_v8.jsonl") == freeze["plan"]["snapshot_sha256"], "plan"
assert sha(repo / "runs/dataset_v1/inputs/assigned.json") == freeze["assignment"]["file_sha256"], "assignment"
print("dataset v1 inputs match the freeze record")
PY

if [ ! -x "$venv/bin/python" ]; then
  work=$(mktemp -d /content/nav_setup.XXXXXX)
  cp "$inputs/jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl" "$inputs/pyrvo2-cp312-installed.tar.gz" "$work/"
  (cd "$work" && sha256sum --check <<'SUMS'
76997cc89c2cbfd44fb7279925cfa2ac884a06802b14bd2c3f1bed8d8eebd94c  jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl
9a14d2c641249502e056ddee80494acd77e63cdb9ac0443a4e0af6ab800f9617  pyrvo2-cp312-installed.tar.gz
SUMS
  )
  python3 -m venv "$work/tools"
  "$work/tools/bin/python" -m pip install -q 'uv==0.13.7'
  uv="$work/tools/bin/uv"
  "$uv" venv --seed --python 3.12.3 "$venv"
  UV_PROJECT_ENVIRONMENT="$venv" "$uv" sync --locked --inexact --extra dev --extra sim --python "$venv/bin/python"
  "$venv/bin/python" -m pip install -q "shapely==$shapely_version" 'Deprecated==1.2.18' 'wrapt==1.17.3'
  "$venv/bin/python" -m pip install -q --no-deps --no-index "$work/jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl"
  site=$("$venv/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
  tar -xzf "$work/pyrvo2-cp312-installed.tar.gz" -C "$site"
  "$venv/bin/python" -m pip check
fi
NARROW_NAV_SHAPELY_VERSION="$shapely_version" "$venv/bin/python" - <<'PY'
import os
import jupedsim, mujoco, numpy, rvo2, shapely

from narrow_nav.humans.jupedsim_bridge.coupled_backend import _native_runtime

_native_runtime("sfm_jupedsim", allow_legacy=False)
if shapely.__version__ != os.environ["NARROW_NAV_SHAPELY_VERSION"]:
    raise SystemExit("Shapely profile differs. Set VENV to a new directory and rerun setup.")
print("runtime", "mujoco", mujoco.__version__, "numpy", numpy.__version__, "shapely", shapely.__version__,
      "jupedsim", jupedsim.__version__)
PY
