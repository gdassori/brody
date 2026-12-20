#!/usr/bin/env python3
"""Rebuilds a report site from the runs it holds: python emu/site/build.py SITE

SITE/runs/<id>/{run.json,trace.json,console.log} are the runs (add-run.py puts them there and never changes them).
The pages, the assets and runs/index.json are written again every time, with no clock or random number in them: two
builds of the same runs give the same bytes. Standard library only; every link is relative.
"""
import json
import shutil
import sys
from html import escape
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import charts  # noqa: E402
import replay  # noqa: E402
import runmodel  # noqa: E402

DRAWING = HERE.parent.parent / "docs" / "img" / "brody-drawing.svg"
MARKS = {"pass": "\u2713", "fail": "\u2717", "skip": "\u2013"}
WORDS = {"pass": "pass", "fail": "FAIL", "skip": "skip"}
KNOWN = set(replay.SERIES_KEPT) | {"cop_x", "cop_y", "cop_valid", "cop_floor_x", "cop_floor_y", "roll_sensed", "pitch_sensed"}
NAV = (("index.html", "Latest run"), ("history.html", "History"), ("body.html", "The fake body"))


def esc(s):
    return escape(str(s), quote=True)


def page(title, body, root, active, scripts=False):
    nav = "".join('<a href="%s%s"%s>%s</a>' % (root, href, ' aria-current="page"' if href == active else "", label)
                  for href, label in NAV)
    return ('<!doctype html>\n<html lang="en"><head><meta charset="utf-8">'
            '<meta name="viewport" content="width=device-width, initial-scale=1">'
            '<title>%s</title><link rel="stylesheet" href="%sassets/style.css"><link rel="icon" href="%sassets/favicon.svg" type="image/svg+xml"></head><body>'
            '<header class="top"><nav aria-label="Site"><span class="brand">brody emulator</span>%s</nav></header>'
            '<main>%s</main>'
            '<footer>The report site of the brody emulator. Everything on this page is in this folder: nothing is fetched.</footer>'
            '%s</body></html>\n') % (esc(title), root, root, nav, body,
                                     '<script src="%sassets/replay.js"></script>' % root if scripts else "")


def result_badge(r):
    st = "fail" if r.counts["fail"] else "pass"
    return '<span class="badge st-%s"><span class="mark" aria-hidden="true">%s</span>%s</span>' % (
        st, MARKS[st], "FAILED" if st == "fail" else "passed")


def summary(r, link=None):
    run, c = r.run["run"], r.counts
    items = [("Scenario", run["scenario"]), ("Seed", run["seed"]), ("Floor", run["floor"]),
             ("Commit", (run["commit"] or "none")[:12] + (" (%s)" % run["branch"] if run.get("branch") else "")),
             ("Duration", "%.2f s" % r.duration), ("Started (UTC)", run["started_utc"]), ("Run", run["id"]),
             ("Controllers", ", ".join("%s (%s)" % (x["name"], x["kind"]) for x in run["controllers"]) or "none"),
             ("Checks", "%d pass, %d fail, %d skip" % (c["pass"], c["fail"], c["skip"]))]
    dl = "".join("<div><dt>%s</dt><dd>%s</dd></div>" % (k, esc(v)) for k, v in items)
    if run.get("url") and str(run["url"]).startswith("https://github.com/"):
        dl += '<div><dt>CI</dt><dd><a href="%s">the run in CI</a></dd></div>' % esc(run["url"])
    return '<dl class="summary"><div><dt>Result</dt><dd>%s</dd></div>%s</dl>' % (result_badge(r), dl)


def checks_table(r):
    rows = []
    for c in r.run["checks"]:
        rows.append('<tr><td class="st-%s"><span class="mark" aria-hidden="true">%s</span><b>%s</b></td><td>%s</td><td>%s</td><td>%s</td></tr>' % (
            c["status"], MARKS[c["status"]], WORDS[c["status"]], esc(c.get("title") or c["id"]), esc(c["part"]), esc(c["detail"])))
    if not rows:
        return '<p class="muted">The run has no checks.</p>'
    return ('<div class="tw"><table><caption>The checks of the run</caption><thead><tr><th>Status</th><th>Check</th><th>Part</th>'
            '<th>Detail</th></tr></thead><tbody>%s</tbody></table></div>' % "".join(rows))


def derived_max(r, suffix, times):
    out = []
    for t in times:
        vals = [runmodel.series_at(s["points"], s["unit"], t) for k, s in r.run["series"].items()
                if k.startswith("servo_") and k.endswith(suffix)]
        vals = [v for v in vals if v is not None]
        out.append([t, max(vals) if vals else None])
    return out


def charts_html(r):
    s = r.run["series"]
    D = r.duration
    out, i = [], 0

    def add(title, unit, lines, marks=()):
        nonlocal i
        out.append(charts.series_chart(i, title, unit, lines, D, marks))
        i += 1
    if "state" in s:
        add("State (0 rest, 1 standing up, 2 standing, 3 walking, 4 sitting down, 5 fault)", "state", [("state", s["state"]["points"])])
    if "stability_margin" in s:
        add("Stability margin", s["stability_margin"]["unit"], [("margin", s["stability_margin"]["points"])])
    for name, label in (("voltage", "Battery voltage"), ("power", "Power")):
        if name in s:
            add(label, s[name]["unit"], [(name, s[name]["points"])])
    if "bus_a_exchange_ms" in s or "bus_b_exchange_ms" in s:
        add("Time of one exchange on the buses", "ms", [("bus " + n.split("_")[1].upper(), s[n]["points"])
                                                       for n in ("bus_a_exchange_ms", "bus_b_exchange_ms") if n in s])
    if "bus_a_failed" in s or "bus_b_failed" in s:
        add("Failed packets on the buses, since the start", "count", [("bus " + n.split("_")[1].upper(), s[n]["points"])
                                                                    for n in ("bus_a_failed", "bus_b_failed") if n in s])
    loads = [p[0] for k, v in s.items() if k.startswith("servo_") and k.endswith("_load") for p in v["points"]]
    if loads:
        times = sorted(set(loads))
        add("Load of the busiest servo", "%", [("busiest of the servos", derived_max(r, "_load", times))])
    temps = [p[0] for k, v in s.items() if k.startswith("servo_") and k.endswith("_temperature") for p in v["points"]]
    if temps:
        add("Temperature of the hottest servo", "C", [("hottest of the servos", derived_max(r, "_temperature", sorted(set(temps))))])
    if r.has_senses:
        end = r.run["senses"]["feet_range_kpa"]
        for side, word in (("L", "left"), ("R", "right")):
            names = [n for n in r.trace["legs"] if n.startswith(side)]
            add("Pressure of the feet on the %s side, over their zero" % word, "kPa",
                [(n, s["pressure_" + n]["points"]) for n in names], [(end, "end of the scale %g kPa" % end)])
        for ax, word in (("x", "forward"), ("y", "to the left")):
            add("Centre of pressure, %s (body frame)" % word, "mm",
                [("as sensed", s["cop_" + ax]["points"]), ("of the floor", s["cop_floor_" + ax]["points"])])
        add("Roll and pitch as sensed", "deg", [("roll", s["roll_sensed"]["points"]), ("pitch", s["pitch_sensed"]["points"])])
    for k in sorted(s):
        if k not in KNOWN and not k.startswith(("servo_", "pressure_")):
            add(s[k].get("title") or k, s[k]["unit"], [(k, s[k]["points"])])
    return '<div class="charts">%s</div>' % "".join(out) if out else '<p class="muted">The run has no series.</p>'


def run_body(r, root, heading):
    o = ['<h1>%s</h1>' % esc(heading), summary(r), '<section id="checks"><h2>Checks</h2>%s</section>' % checks_table(r)]
    o.append(replay.section(r, root))
    o.append('<section id="series"><h2>Series</h2>%s</section>' % charts_html(r))
    o.append('<section id="console"><h2>Console</h2>%s</section>' % (
        '<pre class="console" tabindex="0">%s</pre>' % esc(r.console) if r.console.strip() else '<p class="muted">The console is empty.</p>'))
    return "".join(o)


def stats(r):
    """Numbers of a run for the charts of the history."""
    s = r.run["series"]

    def vals(pred):
        return [p[1] for k, v in s.items() if pred(k) for p in v["points"] if p[1] is not None]
    m = vals(lambda k: k == "stability_margin")
    pw = vals(lambda k: k == "power")
    tp = vals(lambda k: k.startswith("servo_") and k.endswith("_temperature"))
    bx = vals(lambda k: k.startswith("bus_") and k.endswith("_exchange_ms"))
    return {"duration": r.duration, "passed": r.counts["pass"], "failed": r.counts["fail"],
            "min_margin": min(m) if m else None, "peak_power": max(pw) if pw else None,
            "peak_temp": max(tp) if tp else None, "peak_exchange": max(bx) if bx else None}


def history_body(runs):
    rows = []
    for r in runs:
        run, c = r.run["run"], r.counts
        st = r.result == "failed" and "fail" or "pass"
        rows.append('<tr><td><a href="run/%s.html">%s</a></td><td>%s</td><td>%s</td><td>%s</td><td>%s</td><td>%s</td><td>%.1f s</td>'
                    '<td>%d / %d / %d</td><td class="st-%s"><span class="mark" aria-hidden="true">%s</span><b>%s</b></td></tr>' % (
                        esc(run["id"]), esc(run["started_utc"]), esc(run["scenario"]), run["seed"], esc(run["floor"]),
                        esc((run["commit"] or "none")[:10]), esc(run["branch"] or ""), r.duration, c["pass"], c["fail"], c["skip"],
                        st, MARKS[st], "FAILED" if st == "fail" else "passed"))
    table = ('<div class="tw"><table><caption>All the runs, the newest first</caption><thead><tr><th>Started (UTC)</th><th>Scenario</th>'
             '<th>Seed</th><th>Floor</th><th>Commit</th><th>Branch</th><th>Duration</th><th>Pass / fail / skip</th><th>Result</th></tr></thead>'
             '<tbody>%s</tbody></table></div>' % "".join(rows)) if rows else '<p class="muted">The site holds no run yet.</p>'
    old = list(reversed(runs))
    labels = [r.id for r in old]
    st = [stats(r) for r in old]
    chs = "".join(charts.history_chart(t, u, labels, [x[k] for x in st]) for t, u, k in (
        ("Checks that passed", "count", "passed"), ("Checks that failed", "count", "failed"),
        ("Duration of the run", "s", "duration"), ("Smallest stability margin", "mm", "min_margin"),
        ("Peak power", "W", "peak_power"), ("Hottest servo", "C", "peak_temp"),
        ("Slowest exchange on a bus", "ms", "peak_exchange")))
    return ('<h1>History</h1><p class="lead">Every run the site holds, with its checks. The charts have one point for each run, '
            'the oldest on the left.</p><section id="runs"><h2>Runs</h2>%s</section>'
            '<section id="trends"><h2>Over the runs</h2><div class="charts">%s</div></section>' % (table, chs))


BODY_PAGE = """<h1>The fake body</h1>
<p class="lead">What the emulator stands in for, and what it cannot tell. The code of the robot is real; the robot is fake.
This is a summary of the design page of the emulator; the runs shown on this site come from the
emulator, or, while the emulator is being built, from a synthetic fixture with its own geometry.</p>
<section id="real"><h2>Real code, fake machine</h2>
<div class="tw"><table><caption>The pieces</caption><thead><tr><th>Piece</th><th>Language</th><th>Real or fake</th><th>On the robot it is</th></tr></thead><tbody>
<tr><th scope="row">core: kinematics, gaits, states, safety</th><td>portable C</td><td><b>real</b>, built for the PC</td><td>the same files</td></tr>
<tr><th scope="row">bus: the driver of the servo bus</th><td>portable C</td><td><b>real</b>, built for the PC</td><td>the same file</td></tr>
<tr><th scope="row">body: control loop, protocol, watchdogs</th><td>portable C</td><td><b>real</b>, built for the PC</td><td>the same files, with the serial ports, Wi-Fi and pins behind them</td></tr>
<tr><th scope="row">24 servos</th><td>Python</td><td><b>fake</b></td><td>the real servos</td></tr>
<tr><th scope="row">two servo buses</th><td>Python</td><td><b>fake</b></td><td>two serial lines</td></tr>
<tr><th scope="row">floor, people, server, faults</th><td>Python</td><td><b>fake</b></td><td>the room</td></tr>
<tr><th scope="row">clock</th><td>Python</td><td><b>fake</b></td><td>the timer of the chip</td></tr>
</tbody></table></div></section>
<section id="emulated"><h2>What is emulated</h2>
<ul>
<li><b>One clock.</b> Time advances only when the emulator says so; a run of five minutes takes seconds and the same seed gives the same bytes.</li>
<li><b>The servo.</b> A table of registers at the addresses of the real one and a small motor: packets byte for byte (ping, read, write, the write to many and the read of many, with the checksum), position moving towards the goal inside the limits of speed and acceleration, load and current from the torque the floor asks, a protection that trips, heat that rises with the square of the current, the voltage of the battery minus what the servos draw.</li>
<li><b>The bus.</b> One wire for each bus, half duplex: every byte is heard by everybody, two speakers at once damage the bytes, each byte takes 10 microseconds, a servo answers after its waiting time. The time of every exchange is written in the run.</li>
<li><b>The first floor.</b> Quasi-static: it finds the pose in which the body rests on at least three points, holds the feet that stay on the floor, counts the scrub of the others, shares the weight among the points that touch and turns it into load on the joints. It reports a body that tips, a foot that slips, and a belly that touches.</li>
<li><b>The faults.</b> A servo that stops answering, a fuse that blows (three servos silent), a noisy line, a battery that runs low, a servo that reaches its temperature limit.</li>
</ul></section>
<section id="not"><h2>What is not emulated, and what it cannot tell</h2>
<ul>
<li>Inertia, impacts, friction and the legs pushing against each other through the floor: the first floor does not know them. A second floor with a physics engine is planned.</li>
<li>Whether the plastic bends, how much play the gears have, how hot a real servo gets (the two constants of the heat are estimates until a real leg is measured), how the Wi-Fi behaves in the house, how loud the legs are, whether a real foot slips on a real floor.</li>
<li>The time of the processor: it is measured on a real chip.</li>
<li>The code of the controller itself runs as a build for the PC, not in a machine emulator.</li>
</ul>
<p>Until the real measurements come back, the numbers of a run are good for comparing two gaits, not for saying what a real robot will do.</p></section>
<section id="replay"><h2>What the replay shows</h2>
<p>The trace of a run holds positions (every joint and foot, twenty times a second), not angles: the site only projects the points onto planes and has no kinematics of its own that could disagree with the emulator's. The four views are from above (the floor plane), from the side and from the front (vertical planes that turn with the heading of the body and with nothing else: a body that leans is seen leaning) and oblique (a fixed tilted projection). A foot that touches is a full disc, a foot in the air is a ring; the legs on the far side of a view are thinner.</p></section>
<section id="where" class="drawing"><h2>The robot</h2>
<p>The drawing of the robot with its dimensions, from the parameter file (the legs L1 to L4 on the left, R1 to R4 on the right).</p>
<img src="img/brody-drawing.svg" alt="Drawing of the robot in three views with its dimensions" width="1280" height="860"></section>
"""


def build(site):
    site = Path(site)
    runs = []
    for d in sorted((site / "runs").glob("*/run.json")):
        runs.append(runmodel.Run(d.parent))
    runs.sort(key=lambda r: (r.run["run"]["started_utc"], r.id), reverse=True)

    (site / "assets").mkdir(parents=True, exist_ok=True)
    for f in sorted((HERE / "assets").iterdir()):
        shutil.copyfile(f, site / "assets" / f.name)
    (site / "img").mkdir(exist_ok=True)
    shutil.copyfile(DRAWING, site / "img" / "brody-drawing.svg")
    shutil.rmtree(site / "run", ignore_errors=True)
    (site / "run").mkdir()
    (site / ".nojekyll").write_text("")

    def heading(r):
        return "%s, seed %s: %s" % (r.run["run"]["scenario"], r.run["run"]["seed"], r.result)
    for r in runs:
        (site / "run" / ("%s.html" % r.id)).write_text(
            page("Run %s" % r.id, run_body(r, "../", heading(r)), "../", "", scripts=True), encoding="utf-8")
    if runs:
        idx = '<p class="muted">The latest run. <a href="run/%s.html">Its own page</a> · <a href="history.html">all the runs</a></p>%s' % (
            esc(runs[0].id), run_body(runs[0], "", heading(runs[0])))
        (site / "index.html").write_text(page("Latest run", idx, "", "index.html", scripts=True), encoding="utf-8")
    else:
        (site / "index.html").write_text(page("Latest run", '<h1>Latest run</h1><p class="muted">The site holds no run yet.</p>',
                                              "", "index.html"), encoding="utf-8")
    (site / "history.html").write_text(page("History", history_body(runs), "", "history.html"), encoding="utf-8")
    (site / "body.html").write_text(page("The fake body", BODY_PAGE, "", "body.html"), encoding="utf-8")
    index = [{"id": r.id, "started_utc": r.run["run"]["started_utc"], "scenario": r.run["run"]["scenario"],
              "seed": r.run["run"]["seed"], "floor": r.run["run"]["floor"], "commit": r.run["run"]["commit"],
              "duration_s": r.duration, "counts": r.counts, "result": r.result} for r in runs]
    (site / "runs" / "index.json").write_text(json.dumps(index, indent=1, sort_keys=True) + "\n", encoding="utf-8")
    return runs


def main(argv):
    if len(argv) != 2:
        print("usage: build.py SITE", file=sys.stderr)
        return 2
    runs = build(argv[1])
    print("built %s: %d run(s)" % (argv[1], len(runs)))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
