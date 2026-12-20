#!/usr/bin/env python3
"""Fetch the pinned cross compiler for the ESP32-S3 (task 2.23).

One release of Espressif's crosstool-NG (the `xtensa-esp-elf` GCC, which holds `xtensa-esp32s3-elf-gcc`) for Linux
x86-64, from the maker's own release page. The SHA-256 below is checked before anything is unpacked; the archive is
unpacked into build/toolchain/<release>/ (ignored by git). Nothing else is downloaded, nothing is installed system-wide.

Usage: get-esp32-toolchain.py            fetch if missing, print the path of the compiler's bin/ folder
       get-esp32-toolchain.py --release  print the release tag (the key of the cache in CI)
       get-esp32-toolchain.py --where    print the path of the bin/ folder, fetch nothing (exit 1 if missing)
"""
import hashlib
import pathlib
import shutil
import sys
import tarfile
import urllib.request

RELEASE = "esp-14.2.0_20260121"
ARCHIVE = "xtensa-esp-elf-14.2.0_20260121-x86_64-linux-gnu.tar.xz"
SHA256 = "da31f36d79d4e99f24e55a90a71e65d5694714f16199960bf7885724b706a48c"
URL = f"https://github.com/espressif/crosstool-NG/releases/download/{RELEASE}/{ARCHIVE}"

ROOT = pathlib.Path(__file__).resolve().parent.parent
DEST = ROOT / "build" / "toolchain" / RELEASE
BIN = DEST / "xtensa-esp-elf" / "bin"
CC = BIN / "xtensa-esp32s3-elf-gcc"


def fetch():
    DEST.mkdir(parents=True, exist_ok=True)
    part = DEST / (ARCHIVE + ".part")
    h = hashlib.sha256()
    try:
        print(f"downloading {URL}", file=sys.stderr)
        with urllib.request.urlopen(URL, timeout=60) as r, open(part, "wb") as f:
            while chunk := r.read(1 << 20):
                h.update(chunk)
                f.write(chunk)
        if h.hexdigest() != SHA256:
            print(f"SHA-256 mismatch: expected {SHA256}, got {h.hexdigest()}; nothing unpacked", file=sys.stderr)
            return 1
        print("SHA-256 ok, unpacking", file=sys.stderr)
        with tarfile.open(part) as t:
            t.extractall(DEST, filter="data")
    except BaseException:
        shutil.rmtree(DEST / "xtensa-esp-elf", ignore_errors=True)
        raise
    finally:
        part.unlink(missing_ok=True)
    return 0


def main(argv):
    if argv == ["--release"]:
        print(RELEASE)
        return 0
    if argv == ["--where"]:
        if CC.exists():
            print(BIN)
        return 0 if CC.exists() else 1
    if argv:
        print(__doc__, file=sys.stderr)
        return 2
    if not CC.exists():
        if fetch():
            return 1
    print(BIN)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
