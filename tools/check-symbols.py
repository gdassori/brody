#!/usr/bin/env python3
"""Fail if a static library of the robot needs a symbol outside the allow list.

The libraries are cross-built for a microcontroller: no heap, no input/output.
Usage: check-symbols.py [lib.a ...]   (default: the three libraries in build/)
"""
import os
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
# the tool that lists symbols: the ESP32 build (tools/esp32-report.py) points it at the cross compiler's `nm`
NM = os.environ.get("NM", "nm")
DEFAULT_LIBS = [ROOT / "build" / f"libbrody_{n}.a" for n in ("core", "bus", "body")]

ALLOWED = {
    # libm
    "sin", "cos", "tan", "asin", "acos", "atan", "atan2", "sqrt", "pow", "exp",
    "log", "log2", "log10", "fabs", "floor", "ceil", "fmod", "hypot", "round",
    "trunc", "copysign", "fmin", "fmax", "lround", "lrint", "cbrt",
    "sinf", "cosf", "tanf", "asinf", "acosf", "atanf", "atan2f", "sqrtf",
    "powf", "expf", "logf", "fabsf", "floorf", "ceilf", "fmodf", "hypotf",
    "roundf", "truncf", "copysignf", "fminf", "fmaxf", "lroundf", "lrintf",
    "sincos", "sincosf",
    # string and memory
    "memcpy", "memset", "memmove", "memcmp", "strlen",
}
# compiler helpers (stack protector, integer and soft-float routines)
ALLOWED_PREFIXES = ("__stack_chk", "__aeabi_", "__udiv", "__div", "__mod", "__umod",
                    "__mul", "__ashl", "__ashr", "__lshr", "__float", "__fix", "__extend",
                    "__trunc", "__adddf3", "__subdf3", "__muldf3", "__divdf3",
                    "__addsf3", "__subsf3", "__mulsf3", "__divsf3", "__gcc_", "_GLOBAL_OFFSET_TABLE_")


def allowed(sym):
    return sym in ALLOWED or sym.startswith(ALLOWED_PREFIXES)


def defined(lib):
    """Symbols that some member of the archive defines (one member may call another)."""
    out = subprocess.run([NM, "--defined-only", str(lib)], capture_output=True, text=True, check=True).stdout
    for line in out.splitlines():
        m = re.match(r"^[0-9a-fA-F]+\s+[A-Za-z]\s+(\S+)$", line)
        if m:
            yield m.group(1)


def undefined(lib, others=()):
    """Undefined symbols of `lib` that are not defined by it nor by `others` (the other libraries of the
    robot: body/ calls core/ and bus/)."""
    own = set(defined(lib))
    for o in others:
        own |= set(defined(o))
    out = subprocess.run([NM, "-u", str(lib)], capture_output=True, text=True, check=True).stdout
    for line in out.splitlines():
        m = re.match(r"^\s+U\s+(\S+)$", line)
        if m and m.group(1) not in own:
            yield m.group(1)


def main(argv):
    libs = [pathlib.Path(a) for a in argv] or DEFAULT_LIBS
    bad = 0
    for lib in libs:
        if not lib.exists():
            print(f"{lib}: not built")
            bad += 1
            continue
        for sym in sorted(set(undefined(lib, [o for o in libs if o != lib and o.exists()]))):
            if not allowed(sym):
                print(f"{lib.name}: undefined symbol not allowed: {sym}")
                bad += 1
    if not bad:
        print(f"symbols ok: {len(libs)} libraries")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
