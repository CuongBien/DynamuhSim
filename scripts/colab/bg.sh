#!/usr/bin/env bash
# Colab (C8): start a long job in the background once, or attach to it when it still runs.
#   bash scripts/colab/bg.sh NAME -- CMD ARGS...
# Log: $WORK/NAME.log, pid: $WORK/NAME.pid. Re-running the cell after a disconnect finds the
# job alive and only attaches; after a runtime reset the job starts again and resumes from its
# journal (the scripts restore the journal from Drive). Then the monitor follows it.
set -uo pipefail
name=${1:?name}; shift
[ "${1:-}" = "--" ] && shift
work=${WORK:-/content/work}
mkdir -p "$work"
pidf="$work/$name.pid"
log="$work/$name.log"
if [ -f "$pidf" ] && kill -0 "$(cat "$pidf")" 2>/dev/null; then
  echo "[$name] already running (pid $(cat "$pidf")), attaching"
else
  echo "[$name] starting: $*"
  setsid nohup /usr/bin/time -v -o "$work/$name.time" "$@" >> "$log" 2>&1 < /dev/null &
  echo $! > "$pidf"
fi
exec "$PY" -B "$REPO/scripts/colab/monitor.py" --name "$name" --work "$work"
