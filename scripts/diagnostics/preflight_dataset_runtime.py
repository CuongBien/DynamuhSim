"""Run native TASK 09.00E fixtures on Local or Colab and retain evidence."""

import argparse
import hashlib
import json
import os
import platform
import resource
import shutil
import subprocess
import sys
import sysconfig
import tarfile
import tempfile
import time
from importlib import metadata
from pathlib import Path
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parents[2]
BACKENDS = ("scripted", "orca", "sfm_jupedsim", "avm_jupedsim", "csm_jupedsim")
FIXTURES = (
    "tests/simulation/test_human_contacts.py",
    "tests/integration/test_orca_runtime.py",
    "tests/integration/test_jupedsim_universal.py::test_mujoco_advance_stop_and_replay",
    "tests/integration/test_jupedsim_universal.py::test_csm_v2_solver_contact_with_zero_desired_speed",
    "tests/integration/test_simulation_contract.py",
)
# Native binary fingerprints from the verified 08F release.
NATIVE_HASHES = {
    "jupedsim": "5ebdd4593786734392fefa0c3748f4431d3de53fb857614f6a36a8919b23ec65",
    "pyrvo2": "af2aac265a6fee5bd01fdb1dbeb14df557b3f9c36a43aff0ee0deb9b9012ccf3",
}
GL_PROBE = """
import json
import mujoco
from OpenGL import GL

context = mujoco.GLContext(32, 32)
try:
    context.make_current()
    print(json.dumps({
        name: GL.glGetString(getattr(GL, "GL_" + name.upper())).decode()
        for name in ("vendor", "renderer", "version")
    }))
finally:
    context.free()
"""


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, sort_keys=True, allow_nan=False) + "\n")


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT, text=True).strip()


def package_fingerprints():
    packages = {}
    for name in (
        "narrow-nav",
        "mujoco",
        "mujoco-core",
        "jupedsim",
        "pyrvo2",
        "numpy",
        "shapely",
        "deprecated",
        "wrapt",
        "hydra-core",
        "omegaconf",
        "pyopengl",
        "glfw",
        "pytest",
        "ruff",
    ):
        packages[name] = metadata.version(name)
    hashes = {}
    for name, prefix in (("jupedsim", "py_jupedsim."), ("pyrvo2", "rvo2.")):
        dist = metadata.distribution(name)
        (binary,) = (
            dist.locate_file(file)
            for file in dist.files or ()
            if file.name.startswith(prefix) and file.suffix == ".so"
        )
        hashes[name] = digest(Path(binary))
    return packages, hashes


class Preflight:
    def __init__(self, output):
        self.output = output
        self.commands = []
        self.env = os.environ.copy()
        for key in (
            "PYTHONPATH",
            "DISPLAY",
            "WAYLAND_DISPLAY",
            "MUJOCO_GL",
            "PYOPENGL_PLATFORM",
        ):
            self.env.pop(key, None)

    def run(self, name, *args, renderer=None, required=True):
        env = self.env.copy()
        if renderer:
            env["MUJOCO_GL"] = renderer
        command = [sys.executable, *args]
        before = resource.getrusage(resource.RUSAGE_CHILDREN)
        started = time.monotonic()
        stdout = self.output / (name + ".stdout")
        with (
            stdout.open("w") as out,
            (self.output / (name + ".stderr")).open("w") as err,
        ):
            try:
                code = subprocess.run(
                    command,
                    cwd=ROOT,
                    env=env,
                    stdout=out,
                    stderr=err,
                    timeout=180,
                    check=False,
                ).returncode
            except subprocess.TimeoutExpired:
                code = 124
        after = resource.getrusage(resource.RUSAGE_CHILDREN)
        self.commands.append(
            {
                "name": name,
                "argv": command,
                "mujoco_gl": renderer,
                "exit": code,
                "wall_s": time.monotonic() - started,
                "cpu_s": after.ru_utime
                + after.ru_stime
                - before.ru_utime
                - before.ru_stime,
                "max_child_rss_kib_so_far": after.ru_maxrss,
            }
        )
        print(f"{name}: exit {code}", flush=True)
        if required and code:
            raise ValueError(f"{name} failed (exit {code}); see stderr and stdout")
        return stdout if code == 0 else None

    def smoke(self, backend, renderer, *, required=True):
        name = f"smoke_{renderer}_{backend}"
        overrides = (
            "worlds=corridor",
            "scenarios=head_on",
            "robots=mecanum_robot",
            f"humans={backend}",
            "sensors=d435i",
            "seed=42",
        )
        cfg = self.run(
            f"config_{renderer}_{backend}",
            "-m",
            "narrow_nav.simulation.configuration",
            *overrides,
        )
        result = self.run(
            name,
            "-m",
            "narrow_nav.simulation.smoke",
            "--ticks",
            "4",
            "--vx",
            "0.3",
            *overrides,
            renderer=renderer,
            required=required,
        )
        if result is None:
            return None
        data = json.loads(result.read_text())
        if (
            data["robot_profile"] != "mecanum_robot"
            or data["human_backend_id"] != backend
            or data["episode_seed"] != 42
            or data["robot_ticks"] != 4
            or data["physics_steps"] != 100
            or "depth" in data["unavailable_sensors"]
            or not any(abs(axis) > 0 for axis in data["displacement_world_m"])
            or not data["human_displacement_world_m"]
            or not all(
                any(abs(axis) > 0 for axis in xy)
                for xy in data["human_displacement_world_m"].values()
            )
        ):
            raise ValueError(f"{name} produced unexpected runtime evidence")
        data["resolved_config_sha256"] = digest(cfg)
        # Reset also captures a frame. This measures control-loop throughput after reset.
        data["depth_control_ticks_per_s"] = (
            data["robot_ticks"] / data["step_wall_seconds"]
        )
        return data


def fixture_payload(directory):
    traces = {}
    paths = (
        path for path in directory.glob("*/*.json") if not path.parent.is_symlink()
    )
    for path in sorted(paths):
        trace = json.loads(path.read_text())
        key = f"{trace['metadata']['human_backend_id']}/{path.stem}"
        if key in traces:
            raise ValueError(f"duplicate fixture {key}")
        for sample in trace["gt_10hz"]:
            sample["stamp"].pop("episode_id")
        stamp = trace["metadata"]["episode"]
        traces[key] = {
            "model_sha256": trace["metadata"]["model_sha256"],
            "config_sha256": stamp["config_sha256"],
            "episode_seed": stamp["config"]["episode_seed"],
            "rows": trace["rows"],
            "contacts": trace["contacts"],
            "gt_10hz": trace["gt_10hz"],
        }
    expected = {
        f"{backend}/{case}"
        for backend in ("sfm_jupedsim", "avm_jupedsim", "csm_jupedsim")
        for case in ("advance", "stop", "advance_replay")
    } | {"csm_jupedsim/csm_contact"}
    if traces.keys() != expected or not traces["csm_jupedsim/csm_contact"]["contacts"]:
        raise ValueError("missing same-seed fixture traces or native contact")
    return traces


def probe(args, preflight, manifest):
    if platform.system() != "Linux" or platform.machine() != "x86_64":
        raise ValueError("archived 08F native profile requires Linux x86_64")
    if sys.implementation.name != "cpython" or sys.version_info[:2] != (3, 12):
        raise ValueError("archived 08F wheels require CPython 3.12 (cp312)")
    if manifest["git_commit"] != args.expected_commit:
        raise ValueError("checkout differs from --expected-commit")
    packages, hashes = package_fingerprints()
    manifest.update(packages=packages, native_sha256=hashes)
    if hashes != NATIVE_HASHES or any(
        packages[name] != expected
        for name, expected in {
            "mujoco": "4.0.0",
            "mujoco-core": "4.0.0",
            "jupedsim": "1.4.2+task04u",
            "pyrvo2": "0.0.0",
            "numpy": "2.5.4",
            "shapely": "2.2.0",  # pyproject.toml / uv.lock pin (researcher Q6, 2026-12-09)
            "deprecated": "1.2.18",
            "wrapt": "1.17.3",
        }.items()
    ):
        raise ValueError(
            "stack differs from the archived 08F native compatibility profile"
        )
    paths = git("ls-files", "-z", "--", "sim/mujoco").split("\0")
    manifest["assets"] = {name: digest(ROOT / name) for name in paths if name}
    manifest["assets"]["uv.lock"] = digest(ROOT / "uv.lock")
    preflight.run("pip_check", "-m", "pip", "--disable-pip-version-check", "check")
    preflight.run(
        "native_dependencies", "scripts/diagnostics/check_human_env.py", "--json"
    )

    manifest["renderers"] = {}
    scripted = {}
    for renderer in ("egl", "osmesa"):
        context = preflight.run(
            f"gl_{renderer}", "-c", GL_PROBE, renderer=renderer, required=False
        )
        smoke = (
            preflight.smoke("scripted", renderer, required=False) if context else None
        )
        scripted[renderer] = smoke
        manifest["renderers"][renderer] = {
            "context": json.loads(context.read_text()) if context else None,
            "scripted_depth": smoke is not None,
        }
    selected = next(
        (
            name
            for name in ("egl", "osmesa")
            if manifest["renderers"][name]["scripted_depth"]
        ),
        None,
    )
    if selected is None:
        raise ValueError("both EGL and OSMesa failed the D435i smoke")
    manifest["selected_renderer"] = selected
    manifest["native_smoke"] = {
        backend: preflight.smoke(backend, selected)
        for backend in BACKENDS
        if backend != "scripted"
    }

    manifest["native_smoke"]["scripted"] = scripted[selected]

    fixture_root = preflight.output / "fixtures"
    junit = preflight.output / "pytest.xml"
    depth_tests = ("tests/simulation/test_d435i_depth.py",) if selected == "egl" else ()
    preflight.run(
        "fixtures",
        "-m",
        "pytest",
        "-q",
        "-ra",
        *FIXTURES,
        *depth_tests,
        "--basetemp",
        str(fixture_root),
        "--junitxml",
        str(junit),
        renderer=selected,
    )
    suite = ElementTree.parse(junit).find("testsuite")
    counts = {
        key: int(suite.attrib[key])
        for key in ("tests", "failures", "errors", "skipped")
    }
    manifest["fixture_counts"] = counts
    if counts["tests"] == 0 or any(
        counts[key] for key in ("failures", "errors", "skipped")
    ):
        raise ValueError("native fixtures require executed tests without skips")
    traces = fixture_payload(fixture_root)
    write_json(preflight.output / "parity_traces.json", traces)
    if args.local_reference:
        ref = json.loads((args.local_reference / "manifest.json").read_text())
        fields = (
            "git_commit",
            "assets",
            "native_sha256",
            "packages",
            "diagnostic_sha256",
        )
        if ref["platform_claim"] != "local" or ref["status"] != "PASS_LOCAL":
            raise ValueError("reference must be a passing Local preflight")
        if any(ref[key] != manifest[key] for key in fields):
            raise ValueError("reference release/profile differs")
        expected = json.loads((args.local_reference / "parity_traces.json").read_text())
        if traces != expected:
            raise ValueError(
                "exact parity of pose/GT/contact failed; retain traces for review"
            )
        manifest["parity"] = "EXACT_FIXTURE_MATCH"
    elif args.platform == "colab":
        manifest["parity"] = "PENDING_LOCAL_COMPARISON"


def publish(output, destination):
    archive = output.with_suffix(".tar.gz")
    with tarfile.open(archive, "x:gz") as bundle:
        for path in sorted(output.iterdir()):
            if path.is_file():
                bundle.add(path, arcname=path.name)
    persistent = destination / archive.name
    with archive.open("rb") as source, persistent.open("xb") as target:
        shutil.copyfileobj(source, target)
        target.flush()
        os.fsync(target.fileno())
    checksum = digest(archive)
    if digest(persistent) != checksum:
        raise ValueError(f"persistent read-back differs: {persistent}")
    with persistent.with_suffix(".gz.sha256").open("x") as marker:
        marker.write(f"{checksum}  {persistent.name}\n")
    print(f"Read-back verified: {persistent}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--platform", choices=("local", "colab"), required=True)
    parser.add_argument("--expected-commit", required=True)
    parser.add_argument("--scratch-dir", type=Path, default=Path(tempfile.gettempdir()))
    parser.add_argument("--publish-dir", type=Path)
    parser.add_argument(
        "--local-reference", type=Path, help="Passing Local evidence directory"
    )
    args = parser.parse_args()
    if args.platform == "colab":
        drive = Path("/content/drive")
        if (
            not drive.is_mount()
            or args.publish_dir is None
            or not args.publish_dir.resolve().is_relative_to(drive)
        ):
            parser.error(
                "Colab requires --publish-dir inside /content/drive (mounted Drive)"
            )
    for path in (args.scratch_dir, args.publish_dir):
        if path is not None and not path.is_dir():
            parser.error(f"directory must exist: {path}")
    output = Path(tempfile.mkdtemp(prefix="task_09_00e_", dir=args.scratch_dir))
    preflight = Preflight(output)
    manifest = {
        "platform_claim": args.platform,
        "os": platform.platform(),
        "python": platform.python_version(),
        "python_abi": sysconfig.get_config_var("SOABI"),
        "git_commit": git("rev-parse", "HEAD"),
        "git_dirty": bool(git("--no-optional-locks", "status", "--porcelain")),
        "diagnostic_sha256": digest(Path(__file__)),
        "scratch_free_bytes": shutil.disk_usage(output).free,
        "persistent_reported_free_bytes": (
            shutil.disk_usage(args.publish_dir).free if args.publish_dir else None
        ),
        "commands": preflight.commands,
    }
    print(f"Evidence: {output}", flush=True)
    try:
        probe(args, preflight, manifest)
        if args.platform == "local":
            manifest["status"] = "PASS_LOCAL"
        elif args.local_reference:
            manifest["status"] = "PASS_COLAB_FIXTURES"
        else:
            manifest["status"] = "COLAB_FIXTURES_PASS_PARITY_PENDING"
    except (
        OSError,
        ValueError,
        KeyError,
        RuntimeError,
        metadata.PackageNotFoundError,
    ) as exc:
        manifest.update(status="BLOCKED", error=f"{type(exc).__name__}: {exc}")
    write_json(output / "manifest.json", manifest)
    if args.publish_dir:
        try:
            publish(output, args.publish_dir)
        except (OSError, ValueError) as exc:
            manifest.update(status="BLOCKED", error=f"Evidence publication: {exc}")
            write_json(output / "manifest.json", manifest)
    print(manifest["status"], manifest.get("error", ""), flush=True)
    return int(manifest["status"] == "BLOCKED")


if __name__ == "__main__":
    sys.exit(main())
