#!/usr/bin/env python3
"""Adds run folders to the history kept on a branch and, only with --push, publishes it.

usage: publish.py --site-repo PATH_OR_URL --runs DIR [--push] [--keep 100] [--branch gh-pages]
                  [--chrome PATH | --no-browser] [--sample 2] [--attempts 3] [--commit-suffix TEXT]
                  [--workdir DIR] [--output FILE]

The history is the site itself, committed on BRANCH of the repository SITE_REPO (a path or an address; the
credentials, if the push needs any, are git's business and never an argument). The branch may not exist yet
(an empty history starts), may hold only `.nojekyll` (the same), or may hold runs.
Every run folder found under DIR (a folder with a run.json, at any depth) is:
  - validated (emu/check-run-json.py); an invalid one is named and skipped;
  - skipped silently if the same run id is on the site with the same content;
  - skipped with a warning if the run id is on the site with other content (a run is never changed);
  - otherwise added.
Then, for each scenario, only the newest KEEP runs stay (older run folders and their pages go in the same commit),
the pages are built again with the generator of this checkout, and the result is checked (check-site.py; and, unless
--no-browser, test-replay.py in the browser at --chrome, on a sample of the history: the newest SAMPLE runs of each
scenario and the oldest one, so that the time does not grow with the history). A failing check exits 1.
Without --push this is a dry run: nothing is committed or pushed, and the repository is not touched.
With --push the result is committed as github-actions[bot] and pushed with a normal push (never forced). If the
push is refused (the branch moved), everything starts again from the new tip, at most --attempts times.
--output FILE appends `pushed=true|false` and `ids=a,b` lines (the format of $GITHUB_OUTPUT).

Exit: 0 done (also: nothing to do, or a dry run), 1 a check or the push failed, 2 wrong usage.
"""
import argparse
import filecmp
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import build  # noqa: E402
import runmodel  # noqa: E402

FILES = ("run.json", "trace.json", "console.log")
BOT_NAME = "github-actions[bot]"
BOT_EMAIL = "41898282+github-actions[bot]@users.noreply.github.com"


def say(msg):
    print(msg, flush=True)


def warn(msg):
    # "::warning::" is shown by GitHub Actions as an annotation; elsewhere it is just a line.
    print("::warning::" + msg, flush=True)


def git(work, *args, check=True, capture=False):
    p = subprocess.run(["git", "-C", str(work)] + list(args), text=True, check=check,
                       stdout=subprocess.PIPE if capture else None)
    return p.stdout.strip() if capture else p


def remote_address(s):
    """A folder on this disk becomes a file:// address, so that a clone can be shallow."""
    p = Path(s)
    return "file://" + str(p.resolve()) if p.exists() else s


def branch_exists(url, branch):
    p = subprocess.run(["git", "ls-remote", "--exit-code", "--heads", url, branch], stdout=subprocess.DEVNULL)
    if p.returncode not in (0, 2):
        raise RuntimeError("git ls-remote %s failed (exit %d)" % (url, p.returncode))
    return p.returncode == 0


def clone(url, branch, work):
    """The branch cloned into WORK; if it does not exist, an empty repository on a new branch of that name."""
    if branch_exists(url, branch):
        subprocess.run(["git", "clone", "-q", "--depth", "1", "--branch", branch, "--single-branch", url, str(work)], check=True)
        return True
    say("the branch %s does not exist yet: the history starts empty" % branch)
    subprocess.run(["git", "init", "-q", "-b", branch, str(work)], check=True)
    git(work, "remote", "add", "origin", url)
    return False


def reset_to_tip(work, branch):
    git(work, "fetch", "-q", "--depth", "1", "origin", branch)
    git(work, "reset", "-q", "--hard", "FETCH_HEAD")
    git(work, "clean", "-q", "-fdx")


def run_folders(root):
    return sorted({p.parent for p in Path(root).rglob("run.json")})


def validate(folders):
    ok = []
    for f in folders:
        problems = runmodel.validate(f)
        if problems:
            warn("run folder %s is not valid, skipped: %s" % (f, "; ".join(problems[:3])))
            continue
        ok.append((runmodel.Run(f).id, f))
    return ok


def same_content(a, b):
    return all((a / n).is_file() and (b / n).is_file() and filecmp.cmp(a / n, b / n, shallow=False) for n in FILES)


def add_runs(work, valid):
    added = []
    for rid, folder in valid:
        dest = Path(work) / "runs" / rid
        if dest.exists():
            if same_content(dest, folder):
                say("run %s: already on the site, same content" % rid)
            else:
                warn("run %s: already on the site with other content (a re-run?), skipped: a run is never changed" % rid)
            continue
        dest.mkdir(parents=True)
        for n in FILES:
            shutil.copyfile(folder / n, dest / n)
        added.append(rid)
    return added


def prune(work, keep):
    """Only the newest KEEP runs of each scenario stay. Returns the ids removed."""
    by = {}
    for j in (Path(work) / "runs").glob("*/run.json"):
        r = json.loads(j.read_text(encoding="utf-8"))["run"]
        by.setdefault(r["scenario"], []).append((r["started_utc"], r["id"]))
    removed = []
    for items in by.values():
        items.sort(reverse=True)
        for _, rid in items[keep:]:
            shutil.rmtree(Path(work) / "runs" / rid)
            removed.append(rid)
    return sorted(removed)


def check_site(work, a):
    """check-site.py, and the browser on a sample, on a copy without .git."""
    with tempfile.TemporaryDirectory() as tmp:
        copy = Path(tmp) / "site"
        shutil.copytree(work, copy, ignore=shutil.ignore_patterns(".git"))
        cmds = [[sys.executable, "-I", str(HERE / "check-site.py"), str(copy)]]
        if not a.no_browser:
            cmds.append([sys.executable, "-I", str(HERE / "test-replay.py"), str(copy), "--chrome", a.chrome,
                         "--real-runs", "--browser-sample", str(a.sample)])
        for c in cmds:
            say("check: " + " ".join(c[2:]))
            if subprocess.run(c).returncode != 0:
                say("check FAILED, nothing is pushed")
                return False
    return True


def write_output(a, pushed, ids):
    if a.output:
        with open(a.output, "a", encoding="utf-8") as f:
            f.write("pushed=%s\nids=%s\n" % ("true" if pushed else "false", ",".join(ids)))


def publish(a, work, valid):
    for attempt in range(1, (max(a.attempts, 1) if a.push else 1) + 1):
        if attempt > 1:
            say("the branch moved: starting again from the new tip (attempt %d of %d)" % (attempt, a.attempts))
            reset_to_tip(work, a.branch)
        added = add_runs(work, valid)
        removed = prune(work, a.keep)
        for rid in removed:
            say("run %s: older than the newest %d of its scenario, removed" % (rid, a.keep))
        if not added and not removed:
            say("nothing new: every valid run is already on the site (or was skipped). Nothing to publish.")
            write_output(a, False, [])
            return 0
        build.build(work)
        (Path(work) / ".nojekyll").touch()
        if not check_site(work, a):
            write_output(a, False, [])
            return 1
        if not a.push:
            say("DRY RUN: %d run(s) added (%s), %d removed; the site passes the checks; nothing is committed or pushed."
                % (len(added), ", ".join(added), len(removed)))
            write_output(a, False, added)
            return 0
        msg = "Add runs %s%s" % (", ".join(added) or "(none)", " (%s)" % a.commit_suffix if a.commit_suffix else "")
        if removed:
            msg += "; remove %d older" % len(removed)
        git(work, "add", "-A", "--", ".")
        git(work, "-c", "user.name=" + BOT_NAME, "-c", "user.email=" + BOT_EMAIL, "commit", "-q", "-m", msg)
        if git(work, "push", "-q", "origin", "HEAD:refs/heads/" + a.branch, check=False).returncode == 0:
            say("pushed to %s: %s" % (a.branch, msg))
            write_output(a, True, added)
            return 0
        say("push refused")
    print("publish: the push failed %d times, giving up (nothing was forced)" % a.attempts, file=sys.stderr)
    write_output(a, False, [])
    return 1


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--site-repo", required=True)
    ap.add_argument("--runs", required=True)
    ap.add_argument("--push", action="store_true")
    ap.add_argument("--keep", type=int, default=100)
    ap.add_argument("--branch", default="gh-pages")
    ap.add_argument("--chrome")
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--sample", type=int, default=2)
    ap.add_argument("--attempts", type=int, default=3)
    ap.add_argument("--commit-suffix", default="")
    ap.add_argument("--workdir", help="where to clone (default: a temporary folder, removed at the end)")
    ap.add_argument("--output")
    a = ap.parse_args(argv)
    if a.keep < 1:
        ap.error("--keep must be 1 or more")
    if not a.no_browser and not a.chrome:
        ap.error("give --chrome (the test in the browser is required) or --no-browser")
    if not Path(a.runs).is_dir():
        ap.error("%s is not a folder" % a.runs)
    valid = validate(run_folders(a.runs))
    if not valid:
        say("no valid run folder under %s: nothing to publish" % a.runs)
        write_output(a, False, [])
        return 0
    url = remote_address(a.site_repo)
    tmp = None if a.workdir else tempfile.mkdtemp(prefix="brody-publish-")
    work = Path(a.workdir or tmp) / "site"
    try:
        clone(url, a.branch, work)
        return publish(a, work, valid)
    finally:
        if tmp:
            shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
