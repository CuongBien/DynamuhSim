#!/usr/bin/env bash
# Colab: one-shot full debug of the checked-out commit (D-ENV, 2026-12-07).
#   source scripts/colab/env.sh && bash scripts/colab/debug_all.sh RESULTS_DIR
# Steps (each logged, none stops the others): environment and EGL GPU check, ruff, the full
# pytest suite in parallel shards (by test file, separate temp dirs; pytest-xdist is not a
# dependency, file shards give the same parallelism), a rerun of the failed tests and
# pytest_summary.md, catalog compile and
# parity with the committed release, release preflight + plan p1-v3 dry-run, OS screening
# record checks, stall_onset anchor count on every catalog case. Writes summary.json.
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
mapfile -t files < <(ls tests/unit/test_*.py tests/dataset/test_*.py tests/simulation/test_*.py tests/integration/test_*.py 2>/dev/null)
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

release=data/catalogs/p1/v1
step catalog_compile "$PY" -B - <<PY
import json
from pathlib import Path
from narrow_nav.dataset.scenarios import compile_catalog
from narrow_nav.dataset.master_plan import canonical_json
c = compile_catalog(Path("."), Path("configs/dataset/p1_provisional.yaml"))
Path("$res/catalog_colab.json").write_text(canonical_json(c))
out = {"cases": len(c["cases"]), "excluded": len(c.get("excluded_cases", []))}
rel = Path("$release/catalog.json")
if rel.exists():
    r = json.loads(rel.read_text())
    a = {x["case_id"]: canonical_json(x) for x in c["cases"]}
    b = {x["case_id"]: canonical_json(x) for x in r["cases"]}
    out["release_case_ids_equal"] = set(a) == set(b)
    out["cases_differing_from_release"] = sorted(k for k in a.keys() & b.keys() if a[k] != b[k])
print(json.dumps(out))
PY
if [ -f "$release/catalog.json" ]; then
  step plan_dry_run "$PY" -B -m scripts.dataset.plan dry-run --catalog "$release/catalog.json" \
    --split-config configs/dataset/d18_splits_qa_v2.yaml --size 10000
  cat_for_stall="$release/catalog.json"
else
  cat_for_stall="$res/catalog_colab.json"
fi
step stall_dryrun "$PY" -B scripts/diagnostics/d_env_stall_dryrun.py --catalog "$cat_for_stall" \
  --out "$res/stall_dryrun.json" --workers "$cpus"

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
