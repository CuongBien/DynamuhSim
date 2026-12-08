#!/usr/bin/env bash
# Colab: one-shot full debug of the checked-out commit (D-ENV, 2026-12-07).
#   source scripts/colab/env.sh && bash scripts/colab/debug_all.sh RESULTS_DIR
# Steps (each logged, none stops the others): environment and EGL GPU check, ruff, the full
# pytest suite in parallel shards (by test file, separate temp dirs; pytest-xdist is not a
# dependency, file shards give the same parallelism), a rerun of the failed tests and
# pytest_summary.md, catalog preflight and p1-v5 plan dry-run. The stratified
# natural-run dry-run is in the Colab notebook. Writes summary.json.
set -uo pipefail
cd "$REPO"
res=${1:?results dir}
mkdir -p "$res"
cpus=$(nproc)
shards=$(( cpus / 2 )); [ "$shards" -lt 1 ] && shards=1; [ "$shards" -gt 6 ] && shards=6
declare -A status

step() {  # step NAME CMD...  -> runs with /usr/bin/time -v, records exit code
  local name=$1; shift
  echo "== $name ($(date +%T))"
  /usr/bin/time -v -o "$res/$name.time" "$@" > "$res/$name.log" 2>&1
  status[$name]=$?
  echo "   exit ${status[$name]}, peak $(grep 'Maximum resident' "$res/$name.time" | awk '{printf "%.2f GiB", $6/1048576}')"
}

{
  echo "commit $(git rev-parse HEAD)"; nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader
  echo "vcpu $cpus"; free -g | sed -n 2p; ldd --version | head -n1
} > "$res/environment.txt" 2>&1
cat "$res/environment.txt"

step egl_render "$PY" -B scripts/colab/egl_check.py
step ruff "$PY" -m ruff check .

# Full pytest, sharded by test file (largest suites spread round-robin), $shards in parallel.
mapfile -t files < <(find tests -name "test_*.py" -type f | sort)
pids=()
for ((k = 0; k < shards; k++)); do
  chunk=()
  for ((i = k; i < ${#files[@]}; i += shards)); do chunk+=("${files[$i]}"); done
  ( step "pytest_shard$k" "$PY" -B -m pytest -q -p no:cacheprovider -rfE \
      --junitxml="$res/junit_shard$k.xml" --basetemp="/tmp/pt_shard$k" "${chunk[@]}"
    echo "${status[pytest_shard$k]}" > "$res/pytest_shard$k.exit" ) &
  pids+=($!)
done
wait "${pids[@]}"
for ((k = 0; k < shards; k++)); do status[pytest_shard$k]=$(cat "$res/pytest_shard$k.exit"); done

# C7: failed tests run once more (flaky vs consistent), then ONE Markdown summary.
mapfile -t failed < <("$PY" -B scripts/colab/pytest_summary.py nodes "$res")
if [ "${#failed[@]}" -gt 0 ]; then
  step pytest_rerun "$PY" -B -m pytest -q -p no:cacheprovider -rfE --junitxml="$res/junit_rerun.xml" \
    --basetemp=/tmp/pt_rerun "${failed[@]}"
fi
"$PY" -B scripts/colab/pytest_summary.py report "$res" "$res/pytest_summary.md"

release=data/catalogs/p1/v3/catalog.json
step catalog_preflight "$PY" -B - <<'PYCODE'
import json
from pathlib import Path
from narrow_nav.dataset.catalog_release import verify_catalog_release

meta = verify_catalog_release(Path("data/catalogs/p1/v3/catalog.json").resolve(), repo=Path.cwd())
if not meta:
    raise SystemExit("missing D-WORLD release MANIFEST")
print(json.dumps(meta, sort_keys=True))
PYCODE
step plan_dry_run "$PY" -B -m scripts.dataset.plan dry-run --catalog "$release" \
  --split-config configs/dataset/d18_splits_qa_v4.yaml --size 24000

"$PY" - "$res" <<'PY'
import json, re, sys
from pathlib import Path
res = Path(sys.argv[1])
summary = {}
for log in sorted(res.glob("*.log")):
    text = log.read_text(errors="replace")
    tail = [l for l in text.splitlines() if re.search(r"(passed|failed|error)", l)][-1:]
    peak = re.search(r"Maximum resident set size \(kbytes\): (\d+)", (res / f"{log.stem}.time").read_text()) if (res / f"{log.stem}.time").exists() else None
    summary[log.stem] = {"tail": tail[0] if tail else text.splitlines()[-1:] , "peak_gib": round(int(peak.group(1)) / 2**20, 2) if peak else None}
failed = [l for l in "".join(p.read_text(errors="replace") for p in res.glob("pytest_shard*.log")).splitlines() if l.startswith(("FAILED", "ERROR"))]
summary["pytest_failed"] = failed
(res / "summary.json").write_text(json.dumps(summary, indent=1))
print(json.dumps(summary, indent=1)[:6000])
PY
for k in "${!status[@]}"; do echo "$k=${status[$k]}"; done | sort

for result in "${status[@]}"; do
  [ "$result" -eq 0 ] || exit 1
done
