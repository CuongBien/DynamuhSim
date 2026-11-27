import json
import os
import subprocess
import sys

from narrow_nav.dataset.master_plan import canonical_json


def test_t05_cli_snapshot_independent_of_process_environment(p1_catalog, tmp_path):
    catalog = tmp_path / "catalog.json"
    catalog.write_text(canonical_json(p1_catalog) + "\n")
    base = [sys.executable, "-m", "scripts.dataset.plan"]
    outputs = []
    for worker, batch, hint in ((1, 7, "local"), (9, 32, "colab-profile-fixture")):
        env = os.environ | {
            "PYTHONHASHSEED": str(worker),
            "WORKER_ID": str(worker),
            "BATCH_SIZE": str(batch),
            "NARROW_NAV_RUNTIME_HINT": hint,
        }
        path = tmp_path / f"plan_{worker}.jsonl"
        subprocess.run(
            [
                *base,
                "build",
                "--catalog",
                str(catalog),
                "--size",
                "13",
                "--output",
                str(path),
            ],
            check=True,
            capture_output=True,
            env=env,
        )
        inspection = subprocess.run(
            [
                *base,
                "inspect",
                "--catalog",
                str(catalog),
                "--snapshot",
                str(path),
                "--index",
                "13",
            ],
            check=True,
            capture_output=True,
            env=env,
            text=True,
        )
        assert json.loads(inspection.stdout)["verified_records"] == 14
        outputs.append(path.read_bytes())
    assert outputs[0] == outputs[1]
