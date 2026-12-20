import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import brodylib  # noqa: E402


def test_versions():
    assert brodylib.versions() == {"core": "0.0.0", "bus": "0.0.0", "body": "0.0.0"}


def test_missing_library_is_a_clear_error(tmp_path):
    with pytest.raises(FileNotFoundError, match="make -C emu shared"):
        brodylib.load(tmp_path / "nope.so")
