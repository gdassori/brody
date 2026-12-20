#!/usr/bin/env python3
"""Report on the ESP32-S3 build of the three libraries (task 2.23) and fail on what the chip cannot take.

Usage: esp32-report.py BUILD_DIR TOOL_PREFIX   (for example build/esp32 .../bin/xtensa-esp32s3-elf-)
Reads BUILD_DIR/libbrody_{core,bus,body}.a and the .su files of the objects (-fstack-usage); writes
BUILD_DIR/report.txt and prints it. Exit 1 when:
  - an object refers to a double-precision helper of libgcc or to the double version of a math function: the chip
    has a hardware unit for single precision only, a double runs in software, tens of times slower;
  - a function has a stack frame above STACK_LIMIT;
  - an object needs a symbol that tools/check-symbols.py does not allow (no allocator, no input/output).
"""
import importlib.util
import pathlib
import re
import subprocess
import sys

LIBS = ("core", "bus", "body")

# Largest stack frame of one function, in bytes. A choice: the control task runs on a stack of a few KB (the SDK's
# default for the main task is 3.5 KB) and calls three or four levels deep (control cycle, gait, kinematics, math);
# 1 KB in one frame keeps one forgotten array from taking the stack. The largest frame today is far below.
STACK_LIMIT = 1024

# The double-precision routines of libgcc: arithmetic (__adddf3), conversions (__floatsidf, __extendsfdf2,
# __fixdfsi, __truncdfsf2), comparisons (__ltdf2), __powidf2, the complex ones (__muldc3). All carry "df" or "dc".
DOUBLE_HELPER = re.compile(r"^__\w*(df|dc)")
# The libm functions of double precision (the single ones end with an f).
DOUBLE_MATH = {
    "sin", "cos", "tan", "asin", "acos", "atan", "atan2", "sinh", "cosh", "tanh", "sqrt", "pow", "exp", "exp2",
    "expm1", "log", "log2", "log10", "log1p", "fabs", "floor", "ceil", "fmod", "hypot", "round", "trunc",
    "copysign", "fmin", "fmax", "fma", "lround", "lrint", "rint", "nearbyint", "cbrt", "ldexp", "frexp", "modf",
    "remainder", "sincos", "scalbn",
}


def run(cmd):
    return subprocess.run(cmd, capture_output=True, text=True, check=True).stdout


def load_check_symbols(nm):
    spec = importlib.util.spec_from_file_location("check_symbols", pathlib.Path(__file__).with_name("check-symbols.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.NM = nm
    return mod


def sizes(prefix, libs):
    """(text, data, bss) of each library and of all of them, from `size -t`."""
    rows = {}
    for lib in libs:
        last = run([prefix + "size", "-t", str(lib)]).strip().splitlines()[-1].split()
        rows[lib.stem.removeprefix("libbrody_")] = tuple(int(x) for x in last[:3])
    rows["total"] = tuple(sum(r[i] for k, r in rows.items() if k != "total") for i in range(3))
    return rows


def double_users(prefix, objs):
    """{symbol: [objects]} for every undefined symbol of an object that is a double helper or a double math function."""
    found = {}
    for o in objs:
        for line in run([prefix + "nm", "-u", str(o)]).splitlines():
            sym = line.split()[-1] if line.strip() else ""
            if DOUBLE_HELPER.match(sym) or sym in DOUBLE_MATH:
                found.setdefault(sym, []).append(f"{o.parent.name}/{o.name}")
    return found


def frames(objs):
    """[(bytes, function, file, kind)] from the .su files, largest first."""
    out = []
    for o in objs:
        su = o.with_suffix(".su")
        for line in su.read_text().splitlines():
            m = re.match(r"^(.*?):(\d+):(\d+):(.*)\t(\d+)\t(\w+)$", line)
            if m:
                out.append((int(m.group(5)), m.group(4), f"{pathlib.Path(m.group(1)).name}:{m.group(2)}", m.group(6)))
    return sorted(out, key=lambda f: (-f[0], f[1]))


def main(argv):
    if len(argv) != 2:
        print(__doc__, file=sys.stderr)
        return 2
    build, prefix = pathlib.Path(argv[0]), argv[1]
    libs = [build / f"libbrody_{n}.a" for n in LIBS]
    objs = sorted((build / "obj").glob("*/*.o"))
    bad = []
    lines = [f"ESP32-S3 build of core, bus and body ({run([prefix + 'gcc', '-dumpfullversion']).strip()}, {len(objs)} objects)", ""]

    lines += ["Size (bytes; text = code + constants, data = initialised data, bss = zeroed data):",
              f"  {'library':<8}{'text':>8}{'data':>8}{'bss':>8}"]
    for name, (t, d, b) in sizes(prefix, libs).items():
        lines.append(f"  {name:<8}{t:>8}{d:>8}{b:>8}")

    dbl = double_users(prefix, objs)
    lines += ["", "Double-precision helpers referred to by an object (must be empty):"]
    if dbl:
        for sym, users in sorted(dbl.items()):
            lines.append(f"  {sym}: {', '.join(sorted(set(users)))}")
            bad.append(f"double arithmetic: {sym} in {', '.join(sorted(set(users)))}")
    else:
        lines.append("  none")

    fr = frames(objs)
    lines += ["", f"Ten largest stack frames (limit {STACK_LIMIT} bytes; kind: static, or dynamic = not known at compile time):"]
    for size, fn, where, kind in fr[:10]:
        lines.append(f"  {size:>6}  {fn}  ({where}, {kind})")
    for size, fn, where, kind in fr:
        if size > STACK_LIMIT:
            bad.append(f"stack frame of {size} bytes above {STACK_LIMIT}: {fn} ({where})")
        elif kind != "static" and kind != "dynamic,bounded":
            bad.append(f"stack frame of unknown size: {fn} ({where}, {kind})")

    cs = load_check_symbols(prefix + "nm")
    sym_bad = []
    for lib in libs:
        for sym in sorted(set(cs.undefined(lib, [o for o in libs if o != lib]))):
            if not cs.allowed(sym):
                sym_bad.append(f"{lib.name}: undefined symbol not allowed: {sym}")
    lines += ["", "Symbols (no allocator, no input/output; the rule of tools/check-symbols.py):"]
    lines += [f"  {s}" for s in sym_bad] or ["  ok"]
    bad += sym_bad

    lines += ["", "Result: " + ("FAILED" if bad else "ok")]
    lines += [f"  {b}" for b in bad]
    text = "\n".join(lines) + "\n"
    (build / "report.txt").write_text(text)
    print(text, end="")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
