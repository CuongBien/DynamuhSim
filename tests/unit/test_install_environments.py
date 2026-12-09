"""The one-command installer, the team guide and the pins they share stay in step."""

import json
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
INSTALLER = ROOT / "scripts/setup/install_environments.sh"
GUIDE = ROOT / "docs/setup/DATA_COLLECTION_GUIDE.ipynb"


def _locked_versions():
    text = (ROOT / "uv.lock").read_text()
    return dict(re.findall(r'\[\[package\]\]\nname = "([^"]+)"\nversion = "([^"]+)"', text))


def test_installer_is_valid_bash_and_pins_the_native_inputs_of_d19():
    subprocess.run(["bash", "-n", str(INSTALLER)], check=True)
    script = INSTALLER.read_text()
    wheel = re.search(r"^WHEEL_SHA=(\w+)", script, re.MULTILINE).group(1)
    rvo2 = re.search(r"^RVO2_SHA=(\w+)", script, re.MULTILINE).group(1)
    for other in ("scripts/colab/setup_runtime.sh", "scripts/colab/make_bundle.sh"):
        text = (ROOT / other).read_text()
        assert f"{wheel}  jupedsim-1.4.2+task04u-cp312-cp312-linux_x86_64.whl" in text, other
        assert f"{rvo2}  pyrvo2-cp312-installed.tar.gz" in text, other
    assert 'UV_VERSION=0.13.7' in script and 'PY_VERSION=3.12.3' in script
    assert "uv==0.13.7" in (ROOT / "scripts/colab/setup_runtime.sh").read_text()


def test_installer_versions_match_the_lockfile_and_the_preflight():
    script = INSTALLER.read_text()
    want = dict(re.findall(r'"([a-z-]+)": "([0-9][^"]*)"', script.split("want = {", 1)[1].split("}", 1)[0]))
    locked = _locked_versions()
    for name, version in want.items():
        if name not in ("jupedsim", "pyrvo2"):  # native pins come from the D19 wheel and binary
            assert locked[name] == version, name
    preflight = (ROOT / "scripts/diagnostics/preflight_dataset_runtime.py").read_text()
    for name in ("mujoco", "mujoco-core", "numpy", "shapely"):
        assert f'"{name}": "{want[name]}"' in preflight, name
    assert want["jupedsim"] == "1.4.2+task04u" and '"jupedsim": "1.4.2+task04u"' in preflight


def test_guide_notebook_uses_the_installer_kernel_and_the_frozen_inputs():
    notebook = json.loads(GUIDE.read_text())
    assert notebook["metadata"]["kernelspec"]["name"] == "narrownav-guide"
    assert "--name narrownav-guide" in INSTALLER.read_text()
    source = "".join("".join(cell["source"]) for cell in notebook["cells"])
    freeze = json.loads((ROOT / "configs/dataset/dataset_v1_freeze.json").read_text())
    assert f'ASSIGNMENT = "{freeze["assignment"]["path"]}"' in source
    assert 'PLAN = "runs/dataset_v1/inputs/plan_p1_v8.jsonl"' in source and "START = False" in source
    for cell in notebook["cells"]:
        if cell["cell_type"] == "code":
            compile("".join(cell["source"]), "guide", "exec")
    readme = (ROOT / "README.md").read_text()
    for target in ("docs/setup/DATA_COLLECTION_GUIDE.ipynb", "scripts/setup/install_environments.sh"):
        assert f"]({target})" in readme and (ROOT / target).is_file()
