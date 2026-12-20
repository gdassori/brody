"""The C libraries of the robot (core, bus, body) loaded into Python.

The emulator runs the real C code through this module: one shared library
built from the sources of the three libraries (`make -C emu shared`).
"""
import ctypes
import pathlib

ROOT = pathlib.Path(__file__).resolve().parent.parent
LIB_PATH = ROOT / "build" / "libbrody.so"


def load(path=None):
    """Load the shared library; raise a clear error if it is not built."""
    path = pathlib.Path(path) if path else LIB_PATH
    if not path.exists():
        raise FileNotFoundError(
            f"{path} not found: build it with `make -C emu shared` (or `make check`)"
        )
    lib = ctypes.CDLL(str(path))
    for name in ("core", "bus", "body"):
        fn = getattr(lib, f"brody_{name}_version")
        fn.restype = ctypes.c_char_p
        fn.argtypes = []
    return lib


def versions(lib=None):
    """The version strings of core, bus and body."""
    lib = lib or load()
    return {n: getattr(lib, f"brody_{n}_version")().decode() for n in ("core", "bus", "body")}
