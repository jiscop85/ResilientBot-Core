import json
import os
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
RUNTIME = Path(os.environ.get("RB_RUNTIME", ROOT / "build/runtime-rust/release/resilientbot"))
ENGINE = ROOT / "build/control-cpp/rb_control"


@pytest.fixture(scope="session")
def runtime(tmp_path_factory):
    """Runs one complete trial with all three processes and returns its report and trace."""
    if not RUNTIME.exists() or not ENGINE.exists():
        pytest.fail("build first: scripts/build.sh")

    def run(model, scenario, controller="fault_aware", seed=1000, root=ROOT, **options):
        out = tmp_path_factory.mktemp("trace") / "trace.json"
        extra = [x for k, v in options.items() for x in (f"--{k}", str(v))]
        done = subprocess.run([RUNTIME, "run", model, "--scenario", scenario, "--controller", controller, "--seed", str(seed),
                               "--trace", out, "--root", root, *extra], capture_output=True, text=True, timeout=120)
        assert done.returncode == 0, done.stderr
        return json.loads(out.read_text())

    return run
