#!/usr/bin/env bash
# Local side: package the frozen dataset v1 for Colab without pushing (INTEGRATE, 2026-12-08).
#   scripts/colab/make_bundle.sh [COMMIT] [OUT_DIR]
# Reads configs/dataset/dataset_v1_freeze.json (catalog p1/v5, plan p1-v8, machine assignment) and
# refuses any catalog, plan or assignment whose SHA-256 differs from the freeze record. Writes:
#   DynamuhSim_<sha>.bundle                 git bundle of the branch holding COMMIT (catalog p1/v5 inside)
#   dataset_v1_inputs_<sha>.tar.gz          plan snapshot p1-v8 (not in git), assigned.json + the freeze record
#   SHA256SUMS_<sha>                        checksums of the two files above
#   native-inputs/                          pinned JuPedSim 04U wheel and RVO2 tarball (D19), once
# Upload the first three to MyDrive/DynamuhSim/bundles/ and native-inputs/* to
# MyDrive/DynamuhSim/native-inputs/; then copy scripts/colab/setup_runtime.sh to
# MyDrive/DynamuhSim/inputs/setup_runtime.sh.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
commit=$(git rev-parse "${1:-HEAD}")
out=${2:-runs/colab_bundles}
freeze=configs/dataset/dataset_v1_freeze.json
mkdir -p "$out"
if [ -n "$(git status --porcelain --untracked-files=no)" ]; then
  echo "note: the working tree has uncommitted changes; the bundle holds $commit only" >&2
fi
branch=${BRANCH:-$(git rev-parse --abbrev-ref HEAD)}
[ "$branch" != HEAD ] || { echo "detached HEAD: set BRANCH=<branch holding the commit>" >&2; exit 1; }
git merge-base --is-ancestor "$commit" "refs/heads/$branch" || { echo "$commit is not on $branch" >&2; exit 1; }

# The freeze record and the catalog must be the committed ones.
git show "$commit:$freeze" > "$out/.freeze.json"
read -r catalog catalog_sha manifest manifest_sha plan plan_sha plan_id assigned assigned_sha < <(python3 - "$out/.freeze.json" <<'PY'
import json, sys
f = json.load(open(sys.argv[1]))
c, p, a = f["catalog"], f["plan"], f["assignment"]
print(c["path"], c["file_sha256"], c["manifest_path"], c["manifest_sha256"], p["local_snapshot"], p["snapshot_sha256"], p["plan_id"], a["path"], a["file_sha256"])
PY
)
[ "$(git show "$commit:$catalog" | sha256sum | cut -d' ' -f1)" = "$catalog_sha" ] || { echo "catalog differs from the freeze" >&2; exit 1; }
[ "$(git show "$commit:$manifest" | sha256sum | cut -d' ' -f1)" = "$manifest_sha" ] || { echo "MANIFEST differs from the freeze" >&2; exit 1; }
plan_path=${PLAN:-$plan}
[ -f "$plan_path" ] || { echo "missing plan snapshot $plan_path (rebuild: python -m scripts.dataset.plan build --catalog $catalog --size 24000 --output $plan_path)" >&2; exit 1; }
[ "$(sha256sum "$plan_path" | cut -d' ' -f1)" = "$plan_sha" ] || { echo "plan snapshot differs from the freeze" >&2; exit 1; }
head -n 1 "$plan_path" | python3 -c "import json,sys; h=json.loads(sys.stdin.readline()); assert h['plan_id']=='$plan_id' and h['generator_version']=='p1-v8', h['plan_id']"
[ "$(git show "$commit:$assigned" | sha256sum | cut -d' ' -f1)" = "$assigned_sha" ] || { echo "assigned.json differs from the freeze" >&2; exit 1; }

short=${commit:0:12}
git bundle create "$out/DynamuhSim_${short}.bundle" "refs/heads/$branch"
git bundle verify "$out/DynamuhSim_${short}.bundle" > /dev/null
stage=$(mktemp -d)
mkdir -p "$stage/inputs"
cp "$plan_path" "$stage/inputs/plan_p1_v8.jsonl"
git show "$commit:$assigned" > "$stage/inputs/assigned.json"
cp "$out/.freeze.json" "$stage/inputs/dataset_v1_freeze.json"
tar -czf "$out/dataset_v1_inputs_${short}.tar.gz" -C "$stage" inputs
rm -rf "$stage" "$out/.freeze.json"
(cd "$out" && sha256sum "DynamuhSim_${short}.bundle" "dataset_v1_inputs_${short}.tar.gz" > "SHA256SUMS_${short}")
# The pinned native inputs of D19 (uploaded once to MyDrive/DynamuhSim/native-inputs/).
mkdir -p "$out/native-inputs"
for f in runs/task_08b/jupedsim_04u/jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl \
         runs/task_08f/native/pyrvo2-cp312-installed.tar.gz; do
  [ -f "$f" ] && { [ -f "$out/native-inputs/$(basename "$f")" ] || cp "$f" "$out/native-inputs/"; }
done
(cd "$out/native-inputs" && sha256sum --check <<'SUMS'
76997cc89c2cbfd44fb7279925cfa2ac884a06802b14bd2c3f1bed8d8eebd94c  jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl
9a14d2c641249502e056ddee80494acd77e63cdb9ac0443a4e0af6ab800f9617  pyrvo2-cp312-installed.tar.gz
SUMS
)
echo "commit $commit"
ls -la "$out" | grep "$short"
