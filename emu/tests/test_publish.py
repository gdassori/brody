"""emu/site/publish.py and emu/run-summary.py (task 2.14): the publication against a local bare repository standing in
for the branch gh-pages, and the table of the checks written to the summary of a CI job. No network."""
import importlib.util
import json
import pathlib
import shutil
import subprocess
import sys

import pytest

EMU = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(EMU / "site"))
import publish  # noqa: E402

PY = sys.executable


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


summary = _load("run_summary", EMU / "run-summary.py")


def git(cwd, *args):
    return subprocess.run(["git", "-C", str(cwd), "-c", "user.name=t", "-c", "user.email=t@example.com", *args],
                          check=True, capture_output=True, text=True).stdout.strip()


@pytest.fixture(scope="module")
def base(tmp_path_factory):
    """One real run of the first scenario, made once; the tests copy it under other ids."""
    out = tmp_path_factory.mktemp("base") / "stand_sit"
    p = subprocess.run([PY, str(EMU / "run.py"), "--scenario", "stand_sit", "--out", str(out),
                        "--started", "2026-12-20T08:00:00Z"], capture_output=True, text=True)
    assert p.returncode == 0, p.stdout + p.stderr
    return out


def make_run(base, dest, rid, started="2026-12-20T08:00:00Z", scenario="stand_sit", url=None):
    shutil.copytree(base, dest)
    j = dest / "run.json"
    d = json.loads(j.read_text(encoding="utf-8"))
    d["run"].update(id=rid, started_utc=started, scenario=scenario, url=url)
    j.write_text(json.dumps(d, separators=(",", ":")) + "\n", encoding="utf-8")
    return dest


@pytest.fixture
def bare(tmp_path):
    p = tmp_path / "pages.git"
    subprocess.run(["git", "init", "-q", "--bare", "-b", "main", str(p)], check=True)
    return p


def run_publish(bare, runs, *extra, push=True):
    return publish.main(["--site-repo", str(bare), "--runs", str(runs), "--no-browser", *(["--push"] if push else []), *extra])


def tip(bare, branch="gh-pages"):
    p = subprocess.run(["git", "-C", str(bare), "rev-parse", "--verify", "-q", "refs/heads/" + branch], capture_output=True, text=True)
    return p.stdout.strip() or None


def files(bare, branch="gh-pages"):
    return set(git(bare, "ls-tree", "-r", "--name-only", branch).splitlines())


def runs_in(bare, branch="gh-pages"):
    return {f.split("/")[1] for f in files(bare, branch) if f.startswith("runs/") and f.endswith("/run.json")}


def runs_dir(tmp_path, base, *specs):
    d = tmp_path / "in"
    d.mkdir(exist_ok=True)
    for rid, kw in specs:
        make_run(base, d / rid, rid, **kw)
    return d


def test_first_publication_on_a_missing_branch(tmp_path, base, bare):
    rd = runs_dir(tmp_path, base, ("ci-1-1-stand_sit", {}))
    assert run_publish(bare, rd) == 0
    assert tip(bare)
    assert {".nojekyll", "index.html", "history.html", "runs/index.json", "runs/ci-1-1-stand_sit/run.json",
            "run/ci-1-1-stand_sit.html"} <= files(bare)
    assert "bot" in git(bare, "log", "-1", "--format=%an", "gh-pages")


def test_branch_with_only_nojekyll_is_an_empty_history(tmp_path, base, bare):
    seed = tmp_path / "seed"
    subprocess.run(["git", "init", "-q", "-b", "gh-pages", str(seed)], check=True)
    (seed / ".nojekyll").write_text("")
    git(seed, "add", ".")
    git(seed, "commit", "-q", "-m", "start")
    git(seed, "push", "-q", str(bare), "gh-pages")
    rd = runs_dir(tmp_path, base, ("ci-1-1-stand_sit", {}))
    assert run_publish(bare, rd) == 0
    assert runs_in(bare) == {"ci-1-1-stand_sit"}
    assert ".nojekyll" in files(bare)
    assert git(bare, "rev-list", "--count", "gh-pages") == "2"


def test_second_publication_adds_runs(tmp_path, base, bare):
    assert run_publish(bare, runs_dir(tmp_path, base, ("ci-1-1-stand_sit", {}))) == 0
    first = tip(bare)
    rd2 = tmp_path / "in2"
    rd2.mkdir()
    make_run(base, rd2 / "a", "ci-2-1-stand_sit", started="2026-12-21T08:00:00Z")
    make_run(base, rd2 / "b", "ci-2-1-other", started="2026-12-21T08:00:00Z", scenario="other")
    assert run_publish(bare, rd2) == 0
    assert tip(bare) != first
    assert runs_in(bare) == {"ci-1-1-stand_sit", "ci-2-1-stand_sit", "ci-2-1-other"}
    assert git(bare, "rev-list", "--count", "gh-pages") == "2"
    # the same runs again: nothing new, nothing committed
    second = tip(bare)
    assert run_publish(bare, rd2) == 0
    assert tip(bare) == second


def test_dry_run_changes_nothing(tmp_path, base, bare):
    rd = runs_dir(tmp_path, base, ("ci-1-1-stand_sit", {}))
    assert run_publish(bare, rd, push=False) == 0
    assert tip(bare) is None, "a dry run must not create the branch"
    assert run_publish(bare, rd) == 0
    before = tip(bare)
    rd2 = tmp_path / "in2"
    rd2.mkdir()
    make_run(base, rd2 / "a", "ci-2-1-stand_sit", started="2026-12-21T08:00:00Z")
    assert run_publish(bare, rd2, push=False) == 0
    assert tip(bare) == before
    assert runs_in(bare) == {"ci-1-1-stand_sit"}


def test_branch_moved_between_clone_and_push(tmp_path, base, bare, monkeypatch):
    assert run_publish(bare, runs_dir(tmp_path, base, ("ci-1-1-stand_sit", {}))) == 0
    rd2 = tmp_path / "in2"
    rd2.mkdir()
    make_run(base, rd2 / "a", "ci-2-1-stand_sit", started="2026-12-21T08:00:00Z")
    real = publish.check_site
    moved = []

    def check_then_move(work, a):
        ok = real(work, a)
        if not moved:   # someone else publishes after our clone and before our push
            moved.append(1)
            other = tmp_path / "other-in"
            other.mkdir()
            make_run(base, other / "x", "ci-3-1-stand_sit", started="2026-12-22T08:00:00Z")
            assert run_publish(bare, other) == 0
        return ok
    monkeypatch.setattr(publish, "check_site", check_then_move)
    assert run_publish(bare, rd2) == 0
    assert moved
    assert runs_in(bare) == {"ci-1-1-stand_sit", "ci-2-1-stand_sit", "ci-3-1-stand_sit"}
    assert git(bare, "rev-list", "--count", "gh-pages") == "3", "a normal push on the new tip, no merge and no force"


def test_keep_caps_each_scenario(tmp_path, base, bare):
    specs = [("ci-%d-1-stand_sit" % i, {"started": "2026-12-2%dT08:00:00Z" % i}) for i in range(1, 5)]
    specs.append(("ci-1-1-other", {"scenario": "other"}))
    rd = runs_dir(tmp_path, base, *specs)
    assert run_publish(bare, rd, "--keep", "2") == 0
    assert runs_in(bare) == {"ci-3-1-stand_sit", "ci-4-1-stand_sit", "ci-1-1-other"}
    assert "run/ci-1-1-stand_sit.html" not in files(bare)
    assert "run/ci-4-1-stand_sit.html" in files(bare)
    idx = json.loads(git(bare, "show", "gh-pages:runs/index.json"))
    assert {r["id"] for r in idx} == runs_in(bare)
    # the default is 100: a second small batch removes nothing
    rd2 = tmp_path / "in2"
    rd2.mkdir()
    make_run(base, rd2 / "a", "ci-5-1-stand_sit", started="2026-12-25T08:00:00Z")
    assert run_publish(bare, rd2) == 0
    assert len(runs_in(bare)) == 4


def test_same_id_with_other_content_is_skipped(tmp_path, base, bare, capsys):
    assert run_publish(bare, runs_dir(tmp_path, base, ("ci-1-1-stand_sit", {}))) == 0
    before = tip(bare)
    shown = git(bare, "show", "gh-pages:runs/ci-1-1-stand_sit/run.json")
    rd2 = tmp_path / "in2"
    rd2.mkdir()
    make_run(base, rd2 / "a", "ci-1-1-stand_sit", url="https://example.com/changed")
    assert run_publish(bare, rd2) == 0
    assert "other content" in capsys.readouterr().out
    assert tip(bare) == before
    assert git(bare, "show", "gh-pages:runs/ci-1-1-stand_sit/run.json") == shown


def test_invalid_run_is_not_published(tmp_path, base, bare):
    rd = runs_dir(tmp_path, base, ("ci-1-1-stand_sit", {}))
    (rd / "ci-1-1-stand_sit" / "trace.json").write_text("{}", encoding="utf-8")
    assert run_publish(bare, rd) == 0
    assert tip(bare) is None


# --- the summary table ----------------------------------------------------------------------------------
def test_summary_of_a_passing_run(tmp_path, base, capsys):
    run = make_run(base, tmp_path / "ok", "ci-1-1-stand_sit")
    assert summary.main([str(run)]) == 0
    out = capsys.readouterr().out
    assert out.startswith("### stand_sit: passed")
    assert "| check | part | status | detail |" in out
    assert "| starts-on-belly |" in out and "| pass |" in out and "| fail |" not in out


def test_summary_of_a_failing_run_and_of_a_folder_of_runs(tmp_path, base, capsys):
    d = tmp_path / "runs"
    make_run(base, d / "good", "ci-1-1-good", scenario="good")
    bad = make_run(base, d / "bad", "ci-1-1-bad", scenario="bad")
    j = bad / "run.json"
    doc = json.loads(j.read_text(encoding="utf-8"))
    doc["checks"][0].update(status="fail", detail="fell | over")
    j.write_text(json.dumps(doc, separators=(",", ":")) + "\n", encoding="utf-8")
    assert summary.main([str(d)]) == 0
    out = capsys.readouterr().out
    assert "### bad: failed" in out and "### good: passed" in out
    assert "| fail | fell \\| over |" in out


def test_summary_of_a_damaged_run(tmp_path, base, capsys):
    run = make_run(base, tmp_path / "x", "ci-1-1-x")
    (run / "trace.json").write_text("{}", encoding="utf-8")
    assert summary.main([str(run)]) == 0
    out = capsys.readouterr().out
    assert "invalid" in out and "not valid" in out
    assert summary.main([]) == 2
