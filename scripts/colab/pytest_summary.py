"""Colab (C7): one Markdown summary of the sharded pytest run.

    python scripts/colab/pytest_summary.py nodes RESULTS_DIR        # failed node IDs (for the rerun)
    python scripts/colab/pytest_summary.py report RESULTS_DIR OUT.md

``report`` reads ``junit_shard*.xml`` (first run) and ``junit_rerun.xml`` (failed tests run
again once): totals, every failure with a short traceback and whether it failed again on the
rerun (``consistent``) or passed (``flaky``), and the 20 slowest tests.
"""

from __future__ import annotations

import sys
import xml.etree.ElementTree as ET
from pathlib import Path


def _cases(path: Path):
    if not path.exists():
        return []
    root = ET.parse(path).getroot()
    out = []
    for case in root.iter("testcase"):
        classname, name = case.get("classname", ""), case.get("name", "")
        parts = classname.split(".")
        # tests.dataset.test_x[.TestClass] -> tests/dataset/test_x.py[::TestClass]::name
        idx = next((i for i, p in enumerate(parts) if p.startswith("test_")), len(parts) - 1)
        node = "/".join(parts[: idx + 1]) + ".py" + "".join(f"::{p}" for p in parts[idx + 1:]) + f"::{name}"
        problem = case.find("failure") if case.find("failure") is not None else case.find("error")
        skipped = case.find("skipped") is not None
        out.append({
            "node": node,
            "time": float(case.get("time", 0) or 0),
            "status": "failed" if problem is not None else "skipped" if skipped else "passed",
            "message": (problem.get("message", "") if problem is not None else ""),
            "text": (problem.text or "") if problem is not None else "",
        })
    return out


def main() -> int:
    mode, res = sys.argv[1], Path(sys.argv[2])
    first = [c for p in sorted(res.glob("junit_shard*.xml")) for c in _cases(p)]
    failed = [c for c in first if c["status"] == "failed"]
    if mode == "nodes":
        print("\n".join(c["node"] for c in failed))
        return 0
    rerun = {c["node"]: c for c in _cases(res / "junit_rerun.xml")}
    out = Path(sys.argv[3])
    lines = ["# pytest summary (D-ENV, Colab)", ""]
    totals = {s: sum(c["status"] == s for c in first) for s in ("passed", "failed", "skipped")}
    lines.append(f"- passed **{totals['passed']}**, failed **{totals['failed']}**, skipped {totals['skipped']}, "
                 f"total time {sum(c['time'] for c in first) / 60:.1f} min (sum over shards)")
    if failed:
        lines += ["", "## Failed tests", "", "| Test | Rerun | Message |", "| --- | --- | --- |"]
        for c in failed:
            again = rerun.get(c["node"])
            verdict = "not rerun" if again is None else ("consistent" if again["status"] == "failed" else "flaky (passed on rerun)")
            lines.append(f"| `{c['node']}` | {verdict} | {c['message'][:160].replace('|', '/')} |")
        lines += ["", "## Short tracebacks", ""]
        for c in failed:
            tb = [x for x in c["text"].splitlines() if x.strip()][-15:]
            lines += [f"### `{c['node']}`", "", "```", *tb, "```", ""]
    lines += ["", "## Slowest 20 tests", "", "| s | Test |", "| ---: | --- |"]
    for c in sorted(first, key=lambda c: -c["time"])[:20]:
        lines.append(f"| {c['time']:.1f} | `{c['node']}` |")
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines[:12]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
