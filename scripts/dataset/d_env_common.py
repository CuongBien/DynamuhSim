"""Shared helpers of the D-ENV tools (catalog candidates, worker pools, platform, Drive sync).

The E5 MPPI screening that used to live here was dropped by the researcher (2026-12-07 PM): OS
cases come straight from the E4 ranges in hash order, and ``mppi_hard`` is a post-collection
report label (``narrow_nav.dataset.outcome_labels``).
"""

from __future__ import annotations

import os
import shutil
import subprocess
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
P1 = ROOT / "configs/dataset/p1_provisional.yaml"
# C2: a natural-run worker (VGA depth) peaks at ~0.8 GiB (measured); keep a margin.
WORKER_RAM_GIB = 1.2
# C2: GPU memory per worker (EGL context + VGA depth/RGB buffers), conservative.
WORKER_GPU_MIB = 400


def _context():
    from omegaconf import OmegaConf

    from narrow_nav.dataset.env_rules import load_env_quantities
    from narrow_nav.dataset.human_articulation_profile import load_profile

    settings = OmegaConf.to_container(OmegaConf.load(P1), resolve=True)
    profile = load_profile(ROOT / settings["human_articulation_profile"], repo_root=ROOT)
    env = load_env_quantities(ROOT, settings, profile)
    return settings, profile, env


def compile_candidate(pattern: str, room: list[float], trial: int, *, with_geometry: bool = False):
    """Generate and compile one OS candidate (witness included); raises ``Rejected``,
    ``ExcludedCase``, ``ValueError`` or ``ConfigurationError`` when it is not a candidate."""
    from omegaconf import OmegaConf

    from narrow_nav.dataset.human_articulation_profile import human_lane_from_wall
    from narrow_nav.dataset.open_space import generate
    from narrow_nav.dataset.scenarios import _compile_open_space_case

    settings, profile, env = _context()
    rules = settings["d_env"]["open_space"]
    human = OmegaConf.load(ROOT / "configs/scenarios/open_space.yaml").human_profile
    lane = human_lane_from_wall(profile, max_speed_mps=float(human.max_speed_mps), human_radius_m=float(human.radius_m))
    ids = [f"human_{k + 1:02d}" for k in range(8)]
    hw = [env.hw_by_human(ids)[i] for i in ids]
    candidate = generate(
        pattern, room, trial, rules, hw, lane_from_wall_m=lane, robot_radius_m=env.limits.radius_m,
        margin_m=env.planning_margin_m, max_human_speed_mps=float(human.max_speed_mps),
        spawn_jitter_m=float(settings["spawn_jitter_m"]),
    )
    case, geometry = _compile_open_space_case(ROOT, settings, env, profile, candidate)
    return (case, geometry, env) if with_geometry else case


def _meminfo_gib(key: str) -> float | None:
    try:
        for line in Path("/proc/meminfo").read_text().splitlines():
            if line.startswith(key + ":"):
                return round(int(line.split()[1]) / 2**20, 2)
    except OSError:
        pass
    return None


def _gpu() -> dict[str, Any] | None:
    try:
        out = subprocess.check_output(
            ("nvidia-smi", "--query-gpu=name,driver_version,memory.total,memory.used,memory.free",
             "--format=csv,noheader,nounits"), text=True, timeout=20,
        ).strip().splitlines()[0]
    except (OSError, subprocess.SubprocessError, IndexError):
        return None
    name, driver, total, used, free = (x.strip() for x in out.split(","))
    return {"name": name, "driver": driver, "memory_total_mib": int(total), "memory_used_mib": int(used),
            "memory_free_mib": int(free)}


def auto_workers() -> dict[str, Any]:
    """C2: min(vCPU - 1, available RAM / 1.2 GiB, free GPU memory / 400 MiB)."""
    cpus = os.cpu_count() or 1
    ram = _meminfo_gib("MemAvailable")
    gpu = _gpu()
    limits = {
        "cpu": max(1, cpus - 1),
        "ram": max(1, int((ram or WORKER_RAM_GIB) // WORKER_RAM_GIB)),
        "gpu": None if gpu is None else max(1, gpu["memory_free_mib"] // WORKER_GPU_MIB),
    }
    workers = min(v for v in limits.values() if v is not None)
    return {"workers": workers, "limits": limits, "vcpu": cpus, "ram_available_gib": ram, "gpu": gpu}


def _platform() -> dict[str, Any]:
    import platform as pf

    import mujoco

    return {
        "node": pf.node(),
        "machine": pf.machine(),
        "python": pf.python_version(),
        "cpu_count": os.cpu_count(),
        "gpu": _gpu(),
        "mujoco": mujoco.__version__,
        "mujoco_gl": os.environ.get("MUJOCO_GL"),
        "bundle": os.environ.get("D_ENV_BUNDLE"),
    }


def map_fresh(fn, items, workers: int):
    """``map`` over spawn worker processes, one fresh process per item (C2).

    A new pool per chunk of ``workers`` items, instead of ``max_tasks_per_child``: in Python
    3.12 a pool whose worker retires after its task budget can hang waiting for a replacement
    (seen on the witness replay smoke). Results come back in item order."""
    items = list(items)
    for start in range(0, len(items), max(1, workers)):
        chunk = items[start: start + max(1, workers)]
        with ProcessPoolExecutor(max_workers=len(chunk), mp_context=get_context("spawn")) as pool:
            yield from pool.map(fn, chunk)


def _copy_atomic(src: Path, dst: Path) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    tmp = dst.with_name(dst.name + ".tmp")
    shutil.copyfile(src, tmp)
    os.replace(tmp, dst)


def _restore_journal(journal: Path, sync_dir: Path | None) -> None:
    """Fresh machine: continue from the journal on Drive when it is longer than the local one."""
    if sync_dir is None:
        return
    remote = sync_dir / journal.name
    if remote.exists() and (not journal.exists() or remote.stat().st_size > journal.stat().st_size):
        _copy_atomic(remote, journal)
