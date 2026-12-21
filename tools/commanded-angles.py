#!/usr/bin/env python3
"""The joint angles that the software commands, by femur band, from the recorded runs of the emulator.

Usage: commanded-angles.py [repo] [runs]
    repo   the repository (default: the one this file is in)
    runs   the folder that holds one folder per scenario, each with a trace.json (default: build/runs of the
           repository, as written by `make -C emu runs`)

For every frame of every run and every leg it takes the femur angle (of the line from the femur axis to the knee
against the plane of the body) and the tibia angle (of the tibia from the line of the femur, negative = folded down),
both in the body frame, and prints the range of the tibia in each band of 10 degrees of femur, and the range of
each run. mech/commanded.toml is these ranges, joined into bands and widened by 3 degrees at both ends of the tibia
range; it is not part of `make check` (the runs are not in it).
"""
import collections
import glob
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def unit(a):
    n = math.sqrt(dot(a, a))
    return [x / n for x in a]


def main(argv):
    repo = argv[1] if len(argv) > 1 else ROOT
    runs = argv[2] if len(argv) > 2 else os.path.join(repo, "build", "runs")
    sys.path.insert(0, os.path.join(repo, "emu", "site"))
    import runmodel
    bands = collections.defaultdict(lambda: [0.0, -999.0])
    per_run = {}
    for folder in sorted(glob.glob(os.path.join(runs, "*"))):
        if not os.path.exists(os.path.join(folder, "trace.json")):
            continue
        tmin, tmax, fmin, fmax = 0.0, -999.0, 999.0, -999.0
        for frame in runmodel.Run(folder).frames():
            c = frame["corners"]
            n = unit(cross(sub(c[1], c[0]), sub(c[3], c[0])))     # normal of the body, up
            if n[2] < 0:
                n = [-x for x in n]
            legs = frame["legs"]
            for _, pts in (legs.items() if isinstance(legs, dict) else enumerate(legs)):
                _, femur, tibia, foot = [pts[k] if isinstance(pts, dict) else pts[i]
                                         for i, k in enumerate(("coxa", "femur", "tibia", "foot"))]
                u, v = unit(sub(tibia, femur)), unit(sub(foot, tibia))
                a = -math.degrees(math.acos(max(-1.0, min(1.0, dot(u, v)))))
                fe = math.degrees(math.asin(max(-1.0, min(1.0, dot(u, n)))))
                band = bands[int(math.floor(fe / 10.0)) * 10]
                band[0], band[1] = min(band[0], a), max(band[1], a)
                tmin, tmax, fmin, fmax = min(tmin, a), max(tmax, a), min(fmin, fe), max(fmax, fe)
        per_run[os.path.basename(folder)] = (tmin, tmax, fmin, fmax)
    for name, v in per_run.items():
        print("%-13s tibia %7.1f .. %6.1f  femur %6.1f .. %5.1f" % ((name,) + v))
    for k in sorted(bands):
        print("femur %4d..%4d: tibia %7.1f .. %7.1f" % (k, k + 10, bands[k][0], bands[k][1]))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
