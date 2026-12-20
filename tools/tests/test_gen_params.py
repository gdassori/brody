import json
import re
import subprocess
import sys
import tomllib
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1]
ROOT = TOOLS.parent
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(ROOT / "docs" / "drawing"))
import gen_params  # noqa: E402
import sources  # noqa: E402

PARAMS = ROOT / "params" / "robot.toml"


def run(params, out):
    return subprocess.run([sys.executable, str(TOOLS / "gen_params.py"), "--params", str(params),
                           "--out-dir", str(out)], capture_output=True, text=True)


def with_text(tmp_path, old, new):
    text = PARAMS.read_text()
    assert old in text
    p = tmp_path / "robot.toml"
    p.write_text(text.replace(old, new, 1))
    return p


def test_a_changed_length_shows_in_both_files(tmp_path):
    p = with_text(tmp_path, "tibia = 115.0 ", "tibia = 123.0 ")
    assert run(p, tmp_path).returncode == 0
    assert "BRODY_LEG_TIBIA_MM 123.0f" in (tmp_path / "core/include/brody/params.h").read_text()
    assert json.loads((tmp_path / "emu/model.json").read_text())["leg"]["tibia"] == 123.0


def test_same_input_same_bytes(tmp_path):
    a, b = tmp_path / "a", tmp_path / "b"
    assert run(PARAMS, a).returncode == 0 and run(PARAMS, b).returncode == 0
    for rel in ("core/include/brody/params.h", "emu/model.json"):
        assert (a / rel).read_bytes() == (b / rel).read_bytes()


def test_committed_files_are_current():
    r = subprocess.run([sys.executable, str(TOOLS / "gen_params.py"), "--check"], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_check_names_a_stale_file(tmp_path):
    assert run(PARAMS, tmp_path).returncode == 0
    (tmp_path / "emu/model.json").write_text("{}\n")
    r = subprocess.run([sys.executable, str(TOOLS / "gen_params.py"), "--check", "--out-dir", str(tmp_path)],
                       capture_output=True, text=True)
    assert r.returncode == 1 and "emu/model.json" in r.stderr and "params.h" not in r.stderr


def test_model_content(tmp_path):
    assert run(PARAMS, tmp_path).returncode == 0
    m = json.loads((tmp_path / "emu/model.json").read_text())
    assert m["derived"]["buses"] == {"A": [11, 12, 13, 41, 42, 43, 51, 52, 53, 81, 82, 83],
                                     "B": [21, 22, 23, 31, 32, 33, 61, 62, 63, 71, 72, 73]}
    assert m["legs"][0]["servos"] == [11, 12, 13]
    assert re.fullmatch(r"[0-9a-f]{64}", m["params_sha256"])


BAD = [
    ("negative length", "coxa = 45.0 ", "coxa = -45.0 ", "leg.coxa"),
    ("limit min above max", "femur = [-60.0, 90.0]", "femur = [90.0, -60.0]", "limits.femur"),
    ("duplicate leg number", 'name = "R1"\nnumber = 2', 'name = "R1"\nnumber = 1', "legs[1].number"),
    ("unknown bus", 'angle = 50.0\nbus = "B"', 'angle = 50.0\nbus = "C"', "legs[1].bus"),
    ("missing key", "baud = 1000000", "baudx = 1000000", "bus.baud"),
    ("zero period", "period_ms = 20.0", "period_ms = 0.0", "control.period_ms"),
    ("not a number", "tibia = 115.0 ", 'tibia = "long" ', "leg.tibia"),
]


@pytest.mark.parametrize("why,old,new,key", BAD, ids=[b[0] for b in BAD])
def test_bad_input_is_refused_with_the_key(tmp_path, why, old, new, key):
    p = with_text(tmp_path, old, new)
    r = run(p, tmp_path / "out")
    assert r.returncode == 1
    assert key in r.stderr
    assert not (tmp_path / "out").exists()


def test_masses_sum_to_the_budget_of_the_hardware_page():
    p = tomllib.loads(PARAMS.read_text())
    n = len(p["legs"])
    total = p["mass"]["body"] + p["head"]["mass"] + n * (p["mass"]["coxa"] + p["mass"]["femur"] + p["mass"]["tibia"])
    budget = sources.parse_mass(sources.HARDWARE.read_text(encoding="utf-8"))["total_stated"]
    assert budget == 3460.0
    assert abs(total - budget) <= 1.0
    for k in ("coxa", "femur", "tibia"):
        assert p["mass"][k] > p["servo"]["mass"]


def test_model_loader_error(tmp_path):
    sys.path.insert(0, str(ROOT / "emu"))
    import model
    with pytest.raises(FileNotFoundError, match="make params"):
        model.load(tmp_path / "nope.json")
    assert model.load()["meta"]["schema"] == 1
