#!/usr/bin/env bash
# Local side: package one commit for Colab without pushing (D-ENV, 2026-12-07).
#   scripts/colab/make_bundle.sh [COMMIT] [OUT_DIR]
# Writes DynamuhSim_<sha>.bundle, d_env_inputs_<sha>.tar.gz (local test inputs that are not in
# git: runs/task_09_01_local/catalog.json) and a SHA256SUMS file. Upload the three files to
# MyDrive/DynamuhSim/bundles/ (the JuPedSim wheel and the RVO2 tarball of D19 go to
# MyDrive/DynamuhSim/native-inputs/ once).
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
commit=$(git rev-parse "${1:-HEAD}")
out=${2:-runs/colab_bundles}
mkdir -p "$out"
if [ -n "$(git status --porcelain --untracked-files=no)" ]; then
  echo "note: the working tree has uncommitted changes; the bundle holds $commit only" >&2
fi
branch=${BRANCH:-$(git rev-parse --abbrev-ref HEAD)}
[ "$branch" != HEAD ] || { echo "detached HEAD: set BRANCH=<branch holding the commit>" >&2; exit 1; }
git merge-base --is-ancestor "$commit" "refs/heads/$branch" || { echo "$commit is not on $branch" >&2; exit 1; }
git bundle create "$out/DynamuhSim_${commit:0:12}.bundle" "refs/heads/$branch"
git bundle verify "$out/DynamuhSim_${commit:0:12}.bundle" > /dev/null
# Local test inputs not in git, plus the local side of the C12 parity subset when present.
extra=(); [ -f runs/d_env_c/parity_subset.json ] && extra+=(runs/d_env_c/parity_subset.json)
tar -czf "$out/d_env_inputs_${commit:0:12}.tar.gz" runs/task_09_01_local/catalog.json "${extra[@]}"
(cd "$out" && sha256sum "DynamuhSim_${commit:0:12}.bundle" "d_env_inputs_${commit:0:12}.tar.gz" > "SHA256SUMS_${commit:0:12}")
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
ls -la "$out" | grep "${commit:0:12}"
