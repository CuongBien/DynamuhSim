"""Colab (C8, C11): follow a background job started by ``bg.sh`` until it ends.

Prints the job's progress lines (JSON lines with ``progress_*``), the process-tree RSS and the
GPU memory every interval, and warns when

* a finished episode / run peaked above 1.5 GiB (``diagnostics.peak_rss_mib`` in its journal),
* the job's total RSS grows steadily by more than 50 MiB per minute (least-squares slope over
  the last 10 minutes; a leak like the synchronizer one of 88a19f9f).

Exit code: the job's own exit code (from GNU time), or 0 while it still runs in the background
when ``--detach-after`` minutes are over.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import time
from pathlib import Path

EPISODE_RSS_WARN_MIB = 1536
GROWTH_WARN_MIB_PER_MIN = 50.0


def _tree_rss_mib(pid: int) -> float:
    total = 0.0
    try:
        out = subprocess.check_output(("ps", "-o", "pid=,ppid=,rss=", "-A"), text=True)
    except (OSError, subprocess.SubprocessError):
        return 0.0
    children: dict[int, list[int]] = {}
    rss: dict[int, int] = {}
    for line in out.splitlines():
        p, pp, r = (int(x) for x in line.split())
        children.setdefault(pp, []).append(p)
        rss[p] = r
    stack = [pid]
    while stack:
        p = stack.pop()
        total += rss.get(p, 0) / 1024
        stack.extend(children.get(p, []))
    return total


def _gpu_used() -> str | None:
    try:
        return subprocess.check_output(
            ("nvidia-smi", "--query-gpu=memory.used,utilization.gpu", "--format=csv,noheader"), text=True, timeout=10
        ).strip()
    except (OSError, subprocess.SubprocessError):
        return None


def _alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except OSError:
        return False
    return True


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--name", required=True)
    parser.add_argument("--work", type=Path, default=Path("/content/work"))
    parser.add_argument("--interval", type=float, default=60.0)
    parser.add_argument("--detach-after", type=float, default=None, help="minutes, then leave it running")
    args = parser.parse_args()
    log = args.work / f"{args.name}.log"
    pid = int((args.work / f"{args.name}.pid").read_text())
    journals = list(args.work.rglob("*.jsonl"))
    seen_lines = 0
    samples: list[tuple[float, float]] = []
    warned: set[str] = set()
    t0 = time.time()
    while True:
        lines = log.read_text(errors="replace").splitlines() if log.exists() else []
        for line in lines[seen_lines:]:
            if line.startswith("{") or "Traceback" in line or "Error" in line:
                print(line[:400], flush=True)
        seen_lines = len(lines)
        alive = _alive(pid)
        rss = _tree_rss_mib(pid) if alive else 0.0
        now = time.time()
        if alive:
            samples.append((now, rss))
            samples = [s for s in samples if now - s[0] <= 600]
            if len(samples) >= 5 and now - samples[0][0] >= 300:
                ts = [s[0] for s in samples]
                ys = [s[1] for s in samples]
                mt, my = sum(ts) / len(ts), sum(ys) / len(ys)
                slope = sum((t - mt) * (y - my) for t, y in zip(ts, ys)) / max(1e-9, sum((t - mt) ** 2 for t in ts)) * 60
                if slope > GROWTH_WARN_MIB_PER_MIN and "growth" not in warned:
                    print(f"WARNING RSS grows {slope:.0f} MiB/min over 10 min (possible leak)", flush=True)
                    warned.add("growth")
        for journal in journals or list(args.work.rglob("*.jsonl")):
            try:
                for line in journal.read_text(errors="replace").splitlines()[-200:]:
                    row = json.loads(line)
                    peak = (row.get("diagnostics") or {}).get("peak_rss_mib")
                    tag = f"{journal.name}:{row.get('case_id')}:{row.get('backend', '')}:{row.get('trial', '')}"
                    if peak and peak > EPISODE_RSS_WARN_MIB and tag not in warned:
                        print(f"WARNING episode peak RSS {peak:.0f} MiB > 1.5 GiB: {tag}", flush=True)
                        warned.add(tag)
            except (OSError, ValueError):
                pass
        print(f"[{time.strftime('%H:%M:%S')}] {args.name}: {'running' if alive else 'finished'}, "
              f"tree RSS {rss:.0f} MiB, GPU {_gpu_used()}", flush=True)
        if not alive:
            timef = args.work / f"{args.name}.time"
            text = timef.read_text() if timef.exists() else ""
            code = re.search(r"Exit status: (\d+)", text)
            peak = re.search(r"Maximum resident set size \(kbytes\): (\d+)", text)
            print(f"[{args.name}] exit {code.group(1) if code else '?'}, parent peak "
                  f"{int(peak.group(1)) / 1024:.0f} MiB" if peak else f"[{args.name}] ended", flush=True)
            return int(code.group(1)) if code else 1
        if args.detach_after is not None and now - t0 > args.detach_after * 60:
            print(f"[{args.name}] still running in the background; run the cell again to follow it", flush=True)
            return 0
        time.sleep(args.interval)


if __name__ == "__main__":
    raise SystemExit(main())
