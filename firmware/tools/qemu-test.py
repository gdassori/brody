#!/usr/bin/env python3
"""Boot the test application in Espressif's QEMU for the ESP32-S3 and judge its console (task 5.1).

  qemu-test.py BUILD_DIR [--timeout SECONDS] [--log FILE] [--summary FILE]

BUILD_DIR is the build folder of test_app. The script joins bootloader, partition table and application into one
flash image (esptool, from the SDK), starts qemu-system-xtensa on it with the console on the pipe, and reads until the
line `brody tests: N passed, M failed` or the timeout. Exit 0 only if every test named in tests.def printed
`<name>: PASS`, except the ones listed in test_app/known.txt with their finding: one listed as `fails` must fail (if it
passes the script fails, so that the line is removed), one listed as `unstable` may do either. The count of failed
tests in the last line must be the count of the tests without a PASS line. It runs where the SDK and QEMU are (the
Docker image, or a PC with both).
"""
import argparse
import re
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
TESTS_DEF = HERE.parent / "test_app" / "tests.def"
KNOWN = HERE.parent / "test_app" / "known.txt"
FLASH_MB = 4
FINAL = re.compile(r"^brody tests: (\d+) passed, (\d+) failed\s*$")


def expected_names():
    return [m.group(1) for m in re.finditer(r"^T\(\w+, *\w+, *(\w+)\)", TESTS_DEF.read_text(), re.M)]


def known_results():
    """{name: (kind, why)} from known.txt; kind is `fails` or `unstable`."""
    known = {}
    for ln in KNOWN.read_text().splitlines():
        ln = ln.strip()
        if not ln or ln.startswith("#"):
            continue
        name, kind, why = ln.split(None, 2)
        if kind not in ("fails", "unstable"):
            raise SystemExit(f"known.txt: {name}: `{kind}` is neither `fails` nor `unstable`")
        known[name] = (kind, why)
    return known


def make_flash_image(build: Path) -> Path:
    img = build / "flash_image.bin"
    cmd = [sys.executable, "-m", "esptool", "--chip", "esp32s3", "merge-bin", "--pad-to-size", f"{FLASH_MB}MB",
           "-o", str(img), "--flash-mode", "dio", "--flash-freq", "80m", "--flash-size", f"{FLASH_MB}MB",
           "0x0", str(build / "bootloader" / "bootloader.bin"),
           "0x8000", str(build / "partition_table" / "partition-table.bin"),
           "0x10000", str(build / "brody_tests.bin")]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return img


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("build", type=Path)
    ap.add_argument("--timeout", type=int, default=900)
    ap.add_argument("--log", type=Path)
    ap.add_argument("--summary", type=Path, help="write the list of tests and their result (Markdown) here")
    a = ap.parse_args()

    img = make_flash_image(a.build)
    cmd = ["qemu-system-xtensa", "-nographic", "-machine", "esp32s3", "-m", "16M", "-drive", f"file={img},if=mtd,format=raw"]
    print("+", " ".join(cmd), flush=True)
    start = time.monotonic()
    lines, final, timed_out = [], None, False
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, text=True,
                         errors="replace", bufsize=1)
    import threading
    out = []

    def reader():
        for ln in p.stdout:
            out.append(ln.rstrip("\r\n"))
            print(out[-1], flush=True)

    t = threading.Thread(target=reader, daemon=True)
    t.start()
    try:
        while time.monotonic() - start < a.timeout:
            if any(FINAL.match(x) for x in list(out)):
                break
            if p.poll() is not None:
                break
            time.sleep(0.2)
        else:
            timed_out = True
    finally:
        p.kill()
        t.join(timeout=5)
    took = time.monotonic() - start
    lines = list(out)
    if a.log:
        a.log.write_text("\n".join(lines) + "\n")
    for x in lines:
        m = FINAL.match(x)
        if m:
            final = (int(m.group(1)), int(m.group(2)))

    known = known_results()
    names = expected_names()
    for n in known:
        if n not in names:
            raise SystemExit(f"known.txt: {n} is not a test of tests.def")
    results = []
    for name in names:
        ok = any(re.match(rf"^{re.escape(name)}: PASS\b", x) for x in lines)
        results.append((name, ok))
    not_passed = [n for n, ok in results if not ok]
    missing = [n for n in not_passed if n not in known]
    passes_now = [n for n, ok in results if ok and known.get(n, ("", ""))[0] == "fails"]
    problems = []
    if timed_out:
        problems.append(f"timeout after {a.timeout} s")
    if final is None:
        problems.append("no `brody tests: N passed, M failed` line")
    elif final[1] != len(not_passed):
        problems.append(f"the last line says {final[1]} failed, but {len(not_passed)} tests have no PASS line")
    if missing:
        problems.append("no PASS line for: " + ", ".join(missing))
    if passes_now:
        problems.append("listed as failing in known.txt but passing now (remove the line): " + ", ".join(passes_now))

    def verdict(n, ok):
        if n in known:
            kind, why = known[n]
            return f"{'PASS' if ok else 'FAIL'} (known, {kind}: {why})"
        return "PASS" if ok else "FAIL or missing"
    if a.summary:
        rows = ["| test | result |", "|---|---|"] + [f"| {n} | {verdict(n, ok)} |" for n, ok in results]
        tail = f"`{lines[-1] if lines else ''}`" if final is None else f"brody tests: {final[0]} passed, {final[1]} failed"
        a.summary.write_text("\n".join(rows) + f"\n\n{tail} (QEMU, {took:.0f} s)\n")
    if problems:
        print(f"qemu-test: FAILED: {'; '.join(problems)}", file=sys.stderr)
        return 1
    for n in not_passed:
        print(f"qemu-test: {n} failed, as known ({known[n][0]}): {known[n][1]}")
    print(f"qemu-test: ok, {len(results)} tests, {len(not_passed)} of them failed as known, {took:.0f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
