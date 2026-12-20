import pathlib
import shutil
import subprocess
import sys

import pytest

TOOL = pathlib.Path(__file__).resolve().parents[1] / "check-symbols.py"


def make_lib(tmp_path, body):
    c = tmp_path / "x.c"
    c.write_text(body)
    o = tmp_path / "x.o"
    subprocess.run(["cc", "-c", "-O0", str(c), "-o", str(o)], check=True)
    lib = tmp_path / "libx.a"
    subprocess.run(["ar", "rcs", str(lib), str(o)], check=True)
    return lib


def run(lib):
    return subprocess.run([sys.executable, str(TOOL), str(lib)], capture_output=True, text=True)


@pytest.mark.skipif(not shutil.which("cc"), reason="no C compiler")
def test_malloc_is_caught(tmp_path):
    lib = make_lib(tmp_path, "#include <stdlib.h>\nvoid *f(void){return malloc(8);}\n")
    r = run(lib)
    assert r.returncode == 1
    assert "malloc" in r.stdout and "libx.a" in r.stdout


@pytest.mark.skipif(not shutil.which("cc"), reason="no C compiler")
def test_allowed_symbols_pass(tmp_path):
    lib = make_lib(tmp_path, "#include <string.h>\n#include <math.h>\n"
                   "double f(double a,char*d,const char*s){memcpy(d,s,strlen(s));return sqrt(a);}\n")
    assert run(lib).returncode == 0
