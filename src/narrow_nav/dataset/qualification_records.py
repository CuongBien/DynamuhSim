"""Versioned qualification records applied to the catalog (researcher feedback 2026-12-07).

* Guard record (B1): the E3.2 width sweep. For every corridor case the width is the smallest
  delta that has a witness (E2); no delta in the sweep kept every backend below 250 blocked
  substeps for the flagged cases, so they keep that delta and get ``guard_limit``.
* Witness replay record (B2, B4, B5): ``scripts/dataset/witness_replay.py`` replays every
  case's witness natively on every backend.

  - ``scripted_noncoop`` (NC witness) must pass where NC is allowed, else the (case, NC) pair is
    excluded (``witness_replay_fail``; NC no longer allowed, the case stays for the
    cooperative backends: provisional decision 2026-12-07);
  - the other backends only record ``witness_replay_ok`` per backend;
  - a human held >= 250 substeps on any backend sets ``guard_limit`` (OS guard dry-run);
  - OS_CONVERGE: a backend whose measured arrival spread exceeds the designed spread + 0.3 s
    is excluded for that case (``backend_exclusions``), the plan skips that pair.

Records carry fingerprints of the inputs that decide their results; a record that no longer
matches the code is refused (reported), never used.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any

GUARD_LIMIT_SUBSTEPS = 250
REPLAY_SOURCES = (
    "src/narrow_nav/dataset/witness_replay.py",
    "src/narrow_nav/dataset/nc_paths.py",
    "src/narrow_nav/humans/scripted_noncoop.py",
    "src/narrow_nav/visualization/human_animation.py",
    "configs/dataset/cooperation_v1.yaml",
    "configs/humans/orca.yaml",
    "configs/humans/avm_jupedsim.yaml",
    "configs/humans/csm_jupedsim.yaml",
    "configs/humans/sfm_jupedsim.yaml",
    "configs/humans/scripted_noncoop.yaml",
)


def _sha(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def source_fingerprints(repo: Path, paths: tuple[str, ...]) -> dict[str, str]:
    return {p: _sha((repo / p).read_bytes()) for p in paths}


def replay_case_fingerprint(case: dict[str, Any]) -> str:
    """Everything a replay of ``case`` depends on inside the catalog."""
    solv = case["solvability"]
    keep = {
        "geometry_sha256": case["geometry_sha256"],
        "mjcf_sources_sha256": case["mjcf_sources_sha256"],
        "actors": case["actors"],
        "timeout_s": case["timeout_s"],
        "backend_configs": case["backend_configs"],
        "base_runtime_config": case["base_runtime_config"],
        "nominal": solv["nominal"].get("witness"),
        "noncooperative": solv["noncooperative"].get("witness") if solv.get("noncooperative") else None,
        "noncooperative_allowed": solv.get("noncooperative_allowed"),
    }
    return _sha(json.dumps(keep, sort_keys=True, default=str).encode())


def load_guard_record(repo: Path, path: str) -> dict[str, Any]:
    raw = (repo / path).read_bytes()
    record = json.loads(raw)
    if record.get("schema_version") != 1:
        raise ValueError(f"guard record {path}: schema_version 1 required")
    return {**record, "sha256": _sha(raw), "path": path}


def load_replay_record(repo: Path, path: str) -> dict[str, Any]:
    raw = (repo / path).read_bytes()
    record = json.loads(raw)
    if record.get("partial", False):
        raise ValueError(f"witness replay record {path} is a partial run")
    current = source_fingerprints(repo, REPLAY_SOURCES)
    stale = sorted(k for k, v in current.items() if record.get("source_sha256", {}).get(k) != v)
    if stale:
        raise ValueError(f"witness replay record {path} is stale ({', '.join(stale)}); replay again")
    return {**record, "sha256": _sha(raw), "path": path}


def apply_records(
    cases: list[dict[str, Any]],
    *,
    guard: dict[str, Any] | None,
    replay: dict[str, Any] | None,
    nc_backend: str,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], list[dict[str, Any]]]:
    """Flag, exclude and annotate ``cases`` in place; returns (kept, excluded case rows,
    excluded (case, backend) pair rows)."""
    kept, excluded, pairs = [], [], []
    flagged = set(guard["flagged_cases"]) if guard else set()
    for case in cases:
        cid = case["case_id"]
        rules = case["env_rules"]
        rules["guard_limit"] = False
        evidence: dict[str, Any] = {}
        if guard is not None and cid in flagged:
            rules["guard_limit"] = True
            evidence["e3_2_width_sweep"] = guard["decisions"][cid]
        if replay is None:
            case["witness_replay"] = {"status": "pending"}
            if evidence:
                rules["guard_limit_evidence"] = evidence
            kept.append(case)
            continue
        result = replay["cases"].get(cid)
        if result is None or result["case_fingerprint"] != replay_case_fingerprint(case):
            raise ValueError(
                f"witness replay record {replay['path']} does not cover the current {cid}; replay again"
            )
        runs = result["backends"]
        nc_ok = runs[nc_backend]["ok"] if nc_backend in runs else None
        case["witness_replay"] = {
            "status": "done",
            "record_sha256": replay["sha256"],
            "noncooperative_ok": nc_ok,
            "ok_by_backend": {b: r["ok"] for b, r in sorted(runs.items())},
            "max_deviation_m_by_backend": {b: r["max_deviation_from_witness_m"] for b, r in sorted(runs.items())},
        }
        blocked = {b: r["guard_blocked_max"] for b, r in sorted(runs.items())}
        if any(v >= GUARD_LIMIT_SUBSTEPS for v in blocked.values()):
            rules["guard_limit"] = True
            evidence["witness_replay_blocked_max"] = blocked
        if evidence:
            rules["guard_limit_evidence"] = evidence
        exclusions = {
            b: "converge_timing"
            for b, r in sorted(runs.items())
            if b != nc_backend and r.get("rendezvous") is not None and not r["rendezvous"]["ok"]
        }
        if exclusions:
            case["backend_exclusions"] = exclusions
            pairs.extend(
                {"case_id": cid, "backend": b, "scenario_card_id": case["scenario_card_id"],
                 "interaction": case["interaction"], "width_nominal_m": case["width_nominal_m"],
                 "reason": reason, "details": runs[b]["rendezvous"]}
                for b, reason in exclusions.items()
            )
        if case["solvability"]["noncooperative_allowed"] and nc_ok is not True:
            # Quyết định tạm (2026-12-07): the NC variant of the case does not replay (several NC
            # humans walking straight into each other in OS groups); the (case, scripted_noncoop)
            # pair is excluded like a B4 pair, the case keeps its nominal witness for the
            # cooperative backends. Alternative: exclude the whole case.
            case["solvability"]["noncooperative_allowed"] = False
            case["solvability"]["noncooperative_disallowed_reason"] = "witness_replay_fail"
            case.setdefault("backend_exclusions", {})[nc_backend] = "witness_replay_fail"
            pairs.append(
                {
                    "case_id": cid,
                    "backend": nc_backend,
                    "scenario_card_id": case["scenario_card_id"],
                    "interaction": case["interaction"],
                    "width_nominal_m": case["width_nominal_m"],
                    "reason": "witness_replay_fail",
                    "details": {k: runs[nc_backend].get(k) for k in (
                        "end_reason", "contacts", "max_deviation_from_witness_m", "guard_blocked_max")}
                    if nc_backend in runs else {"missing": nc_backend},
                }
            )
        usable = [b for b in runs if b not in case.get("backend_exclusions", {})
                  and (b != nc_backend or case["solvability"]["noncooperative_allowed"])]
        if not usable:
            # Every replayed backend is excluded for this case: no episode can run it.
            excluded.append({
                "case_id": cid, "scenario_card_id": case["scenario_card_id"],
                "interaction": case["interaction"], "width_nominal_m": case["width_nominal_m"],
                "reason": "all_backends_excluded",
                "details": {"backend_exclusions": case.get("backend_exclusions", {})},
            })
            pairs[:] = [p for p in pairs if p["case_id"] != cid]
            continue
        kept.append(case)
    return kept, excluded, pairs
