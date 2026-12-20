#!/usr/bin/env python3
"""Writes, in Markdown, one table per run folder: python emu/run-summary.py RUN_DIR [RUN_DIR ...]

CI appends the output to $GITHUB_STEP_SUMMARY. A RUN_DIR that holds no run.json is read as a folder of run folders
(build/runs holds one per scenario). For each run: the scenario, the result (passed, failed or invalid), and one
row for each check with its status and detail. A folder that is not a valid run (emu/check-run-json.py) is shown as
invalid with its problems. Exit 0 always: the exit code of the run is the business of the step that makes the runs.
"""
import importlib.util
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent


def _checker():
    spec = importlib.util.spec_from_file_location("check_run_json", HERE / "check-run-json.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def cell(s):
    return " ".join(str(s).split()).replace("|", "\\|")


def folders(args):
    out = []
    for a in args:
        p = Path(a)
        if (p / "run.json").is_file() or not p.is_dir():
            out.append(p)
        else:
            out.extend(sorted(d for d in p.iterdir() if d.is_dir()))
    return out


def section(folder, checker):
    problems = checker.check_run_dir(folder)
    try:
        doc = json.loads((folder / "run.json").read_text(encoding="utf-8"))
        run = doc["run"]
        checks = doc["checks"]
        name, rid = run["scenario"], run["id"]
    except (OSError, ValueError, KeyError, TypeError):
        doc = None
    if doc is None:
        lines = ["### %s: invalid" % cell(folder.name), "", "No readable run.json."]
    else:
        failed = [c for c in checks if c.get("status") == "fail"]
        result = "invalid" if problems else ("failed" if failed else "passed")
        lines = ["### %s: %s" % (cell(name), result), "",
                 "Run `%s`, seed %s, %s s, commit `%s`." % (rid, run.get("seed"), run.get("duration_s"), (run.get("commit") or "none")[:7]),
                 "", "| check | part | status | detail |", "|---|---|---|---|"]
        for c in checks:
            lines.append("| %s | %s | %s | %s |" % (cell(c.get("id")), cell(c.get("part")), cell(c.get("status")), cell(c.get("detail"))))
    if problems:
        lines += ["", "The run folder is not valid:", ""] + ["- " + cell(p) for p in problems]
    return "\n".join(lines) + "\n"


def main(argv):
    if not argv:
        print("usage: run-summary.py RUN_DIR [RUN_DIR ...]", file=sys.stderr)
        return 2
    checker = _checker()
    fs = folders(argv)
    if not fs:
        print("### No run folder\n\nNothing was written by the scenarios.")
        return 0
    print("\n".join(section(f, checker) for f in fs))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
