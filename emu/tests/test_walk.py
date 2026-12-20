"""walk_2m and turn_360 (task 2.5, emulator half): both pass with --check, the same seed gives the same bytes."""
import json
import pathlib
import subprocess
import sys

import pytest

EMU = pathlib.Path(__file__).resolve().parents[1]
PY = sys.executable
STARTED = "2026-12-20T08:00:00Z"


def run_cli(name, out, *extra):
    p = subprocess.run([PY, str(EMU / "run.py"), "--scenario", name, "--out", str(out), "--started", STARTED, *extra],
                       capture_output=True, text=True)
    return p.returncode, p.stdout, p.stderr


@pytest.fixture(scope="module", params=["walk_2m", "turn_360"])
def scenario_runs(request, tmp_path_factory):
    d = tmp_path_factory.mktemp(request.param)
    return request.param, d / "a", d / "b", run_cli(request.param, d / "a", "--check"), run_cli(request.param, d / "b")


def test_passes_with_check(scenario_runs):
    name, a, _b, (code, stdout, err), _ = scenario_runs
    print(stdout)
    assert code == 0, stdout + err
    checks = json.loads((a / "run.json").read_text(encoding="utf-8"))["checks"]
    assert not [c for c in checks if c["status"] == "fail"]
    assert {"no-tip", "feet-slip", "stability", "ends-at-rest"} <= {c["id"] for c in checks}


def test_same_seed_same_bytes(scenario_runs):
    _name, a, b, *_ = scenario_runs
    for f in ("run.json", "trace.json", "console.log"):
        assert (a / f).read_bytes() == (b / f).read_bytes(), f
