import pathlib
import subprocess
import sys

TOOL = pathlib.Path(__file__).resolve().parents[1] / "check-links.py"


def run(root):
    return subprocess.run([sys.executable, str(TOOL), str(root)], capture_output=True, text=True)


def test_good_links_pass(tmp_path):
    (tmp_path / "a.md").write_text("# A\n\n## Two words, here!\n\n[b](b.md) [self](#two-words-here) [x](b.md#sec)\n")
    (tmp_path / "b.md").write_text("# B\n\n## Sec\n")
    r = run(tmp_path)
    assert r.returncode == 0, r.stdout


def test_broken_links_fail(tmp_path):
    (tmp_path / "a.md").write_text("# A\n\n[good](b.md) [bad](nope.md) [badanchor](b.md#zzz)\n")
    (tmp_path / "b.md").write_text("# B\n")
    r = run(tmp_path)
    assert r.returncode == 1
    assert "nope.md" in r.stdout and "#zzz" in r.stdout
    assert "good" not in r.stdout.replace("links checked", "")
