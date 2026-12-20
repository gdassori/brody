"""Loader of emu/model.json, the model generated from params/robot.toml (tools/gen_params.py)."""
import json
from pathlib import Path

MODEL_PATH = Path(__file__).resolve().parent / "model.json"


def load(path=MODEL_PATH):
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError("%s not found: generate it with `make params`" % path)
    with open(path, encoding="utf-8") as fh:
        return json.load(fh)
