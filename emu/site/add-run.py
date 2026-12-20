#!/usr/bin/env python3
"""Adds a run to a site and rebuilds it: python emu/site/add-run.py --site DIR --run RUN_DIR

The run is validated first (emu/check-run-json.py); an invalid one is refused and nothing is written. The three files
are copied to DIR/runs/<id>/. An id that already exists with other content is refused: a run is never changed.
"""
import argparse
import filecmp
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import build  # noqa: E402
import runmodel  # noqa: E402

FILES = ("run.json", "trace.json", "console.log")


def main(argv):
    ap = argparse.ArgumentParser(description="Adds a run folder to a report site and rebuilds the pages.")
    ap.add_argument("--site", required=True)
    ap.add_argument("--run", required=True)
    a = ap.parse_args(argv[1:])
    problems = runmodel.validate(a.run)
    if problems:
        print("add-run: %s is not a valid run:" % a.run, file=sys.stderr)
        for p in problems:
            print("  " + p, file=sys.stderr)
        return 1
    rid = runmodel.Run(a.run).id
    dest = Path(a.site) / "runs" / rid
    if dest.exists():
        if not all((dest / f).is_file() and filecmp.cmp(Path(a.run) / f, dest / f, shallow=False) for f in FILES):
            print("add-run: the run %s is already in the site with other content; a run is never changed" % rid, file=sys.stderr)
            return 1
    else:
        dest.mkdir(parents=True)
        for f in FILES:
            shutil.copyfile(Path(a.run) / f, dest / f)
    runs = build.build(a.site)
    print("added %s: the site has %d run(s)" % (rid, len(runs)))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
