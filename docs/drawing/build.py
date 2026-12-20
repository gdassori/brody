#!/usr/bin/env python3
"""Build the drawing page and its figures (standard library only, Python 3.11+).

  python3 docs/drawing/build.py           write docs/drawing/index.html, docs/img/brody-drawing.svg,
                                          docs/img/emulator-views.svg
  python3 docs/drawing/build.py --check   build to memory; exit 1 if a committed output differs

Inputs: params/robot.toml, docs/hardware.md (tables), docs/drawing/software.toml.
The date shown is [meta].date of the parameter file; the clock is never read.
"""
import html
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import drawing as D  # noqa: E402
import sources as S  # noqa: E402
import views_sketch  # noqa: E402
from geometry import DEFAULT_PARAMS, ROOT, component_boxes, load_params, servo_number  # noqa: E402

OUT_HTML = ROOT / "docs" / "drawing" / "index.html"
OUT_GA = ROOT / "docs" / "img" / "brody-drawing.svg"
OUT_SKETCH = ROOT / "docs" / "img" / "emulator-views.svg"

esc = html.escape


def eur(v):
    return "{:,.2f}".format(v)


def whole(v):
    return "{:,.0f}".format(v)


# ------------------------------------------------------------------ data for tables and facts
def joint_rows(P):
    rows = []
    for q in P["legs"]:
        for kind in D.KINDS:
            lo, hi = P["limits"][kind]
            rows.append(dict(servo=servo_number(P, q["name"], kind), leg=q["name"], kind=kind, bus=q["bus"],
                             lo=lo, hi=hi))
    rows.sort(key=lambda r: r["servo"])
    assert [r["servo"] for r in rows] == sorted({10 * i + j for i in range(1, 9) for j in (1, 2, 3)}), "servo numbers"
    return rows


def fmtdeg(v):
    return ("%g" % v).replace("-", "\u2212")


def place_text(b):
    x, y = b["at"]
    where = "on the upper plate" if b["level"] == "top" else "between the plates"
    sg = lambda v: ("+%g" % v) if v > 0 else ("%g" % v)
    return "x %s, y %s mm, %s" % (sg(x), sg(y), where)


def size_text(b):
    sx, sy, sz = b["size"]
    if b["shape"] == "cylinder":
        return "diameter %g, height %g mm" % (sx, sz)
    return "%g x %g x %g mm (x, y, z)" % (sx, sy, sz)


def facts(P, joints, comps, servo):
    F = {}
    kind_text = {
        "coxa": "turns about the vertical axis at the mount",
        "femur": "pitch in the vertical plane of the leg, horizontal axis",
        "tibia": "pitch in the vertical plane of the leg, horizontal axis",
    }
    for r in joints:
        F["j%d" % r["servo"]] = dict(t="Servo %d" % r["servo"], r=[
            ["Leg", r["leg"]], ["Joint", r["kind"]], ["Bus", r["bus"]],
            ["Travel", "%s to %s degrees" % (fmtdeg(r["lo"]), fmtdeg(r["hi"]))], ["Axis", kind_text[r["kind"]]]])
    for q in P["legs"]:
        sv = [servo_number(P, q["name"], k) for k in D.KINDS]
        F[q["name"]] = dict(t="Leg %s" % q["name"], r=[
            ["Servos", ", ".join(map(str, sv)) + " (coxa, femur, tibia)"], ["Bus", q["bus"]],
            ["Coxa axis at", "x %g, y %g mm" % tuple(q["mount"])],
            ["Direction", "%g degrees from the sideways axis towards the front" % q["angle"]]])
    for bus in "AB":
        legs = [q["name"] for q in P["legs"] if q["bus"] == bus]
        F["bus" + bus] = dict(t="Bus %s" % bus, r=[["Legs", ", ".join(legs)],
                                                   ["Adapter", "Bus adapter %s" % bus],
                                                   ["Why", "the four legs that stand together in the tetrapod gait share a bus"]])
    for kind in D.KINDS:
        sv = [r["servo"] for r in joints if r["kind"] == kind]
        lo, hi = P["limits"][kind]
        F[kind] = dict(t="%s joints" % kind.capitalize(), r=[
            ["Servos", ", ".join(map(str, sv))], ["Travel", "%s to %s degrees" % (fmtdeg(lo), fmtdeg(hi))],
            ["Axis", kind_text[kind]]])
    F["leg"] = dict(t="One leg, standing", r=[["Links", "coxa %g, femur %g, tibia %g mm" % (
        P["leg"]["coxa"], P["leg"]["femur"], P["leg"]["tibia"])]])
    for i, b in enumerate(comps):
        F[b["key"]] = dict(t="%d  %s" % (i + 1, b["name"]), r=[
            ["Place", place_text(b)], ["Size", size_text(b)],
            ["Size from", b["size_from"]], ["Note", b["note"]]])
    F["battery"]["r"].append(["Also", "or the bench supply while developing"])
    return F


# ------------------------------------------------------------------ page parts
def table(head, rows, classes=None, numcols=(), narrow=False):
    out = ['<div class="tw%s"><table>' % (" narrow" if narrow else ""), "<thead><tr>"]
    for i, h in enumerate(head):
        out.append('<th%s>%s</th>' % (' class="n"' if i in numcols else "", esc(h)))
    out.append("</tr></thead><tbody>")
    out.extend(rows)
    out.append("</tbody></table></div>")
    return "\n".join(out)


def tr(cells, ref=None, cls=None, numcols=(), raw=()):
    a = ""
    if ref:
        a += ' data-ref="%s"' % ref
    if cls:
        a += ' class="%s"' % cls
    cs = []
    for i, c in enumerate(cells):
        v = c if i in raw else esc(str(c))
        cs.append('<td%s>%s</td>' % (' class="n"' if i in numcols else "", v))
    return "<tr%s>%s</tr>" % (a, "".join(cs))


def joints_table(joints):
    rows = [tr([r["servo"], r["leg"], r["kind"], r["bus"], "%s to %s" % (fmtdeg(r["lo"]), fmtdeg(r["hi"]))],
               "j%d %s bus%s %s" % (r["servo"], r["leg"], r["bus"], r["kind"]), numcols=(0,)) for r in joints]
    return table(["Servo", "Leg", "Joint", "Bus", "Travel (degrees)"], rows, numcols=(0,), narrow=True)


def components_table(comps):
    rows = []
    for i, b in enumerate(comps):
        num = '<span class="bal">%d</span>' % (i + 1)
        size_from = ("<span class=\"mark\">placeholder</span> " if b["size_from"].startswith("placeholder") else "") + \
            esc(b["size_from"].replace("placeholder: ", "", 1) if b["size_from"].startswith("placeholder") else b["size_from"])
        rows.append(tr([num, b["name"], place_text(b), size_text(b), size_from, b["note"]], b["key"], raw=(0, 4)))
    return table(["No.", "Name", "Place", "Size", "Where the size comes from", "Note"], rows)


def bom_tables(data):
    out, total = [], 0.0
    est_sum = 0.0
    for p in data["purchases"]:
        rows = []
        for it in p["items"]:
            mark = '<span class="mark">%s</span>' % it["mark"] if it["mark"] else ""
            rows.append(tr([it["item"], eur(it["eur"]), mark], None, None, (1,), raw=(2,)))
            if it["mark"] == "estimate":
                est_sum += it["eur"]
        rows.append(tr(["Subtotal of purchase %d (computed)" % p["n"], eur(p["subtotal"]),
                        "heading of hardware.md: about %s EUR" % whole(p["stated"])], None, "sub", (1,)))
        total += p["subtotal"]
        out.append("<h3>Purchase %d: %s</h3>" % (p["n"], esc(p["title"])))
        out.append(table(["Item", "EUR", "Mark"], rows, numcols=(1,)))
    b = data["budget"]
    out.append("<h3>Total</h3>")
    out.append(table(["", "EUR", "Mark"], [
        tr(["Total of the three purchases (computed)", eur(total), "hardware.md: about %s EUR" % whole(b["total_stated"])],
           None, "tot", (1,)),
        tr(["Rows marked estimate (computed)", eur(est_sum), "hardware.md: %s EUR of the total are estimates" % whole(b["estimates_stated"])],
           None, None, (1,)),
        tr(["Ceiling set by the user", eur(b["ceiling"]), ""], None, None, (1,))], numcols=(1,)))
    out.append('<p class="note">The sums are computed from the rows above; the figures of the headings are those '
               'written in hardware.md. Shipping is counted nowhere. The head is not counted: bro buys it.</p>')
    return "\n".join(out), total, est_sum


def mass_table(mass):
    rows = [tr([r["part"], whole(r["grams"]), r["source"]], None, None, (1,)) for r in mass["rows"]]
    rows.append(tr(["Total, as written in hardware.md", whole(mass["total_stated"]),
                    "the rows add up to %s g" % whole(mass["total_sum"])], None, "tot", (1,)))
    goal = "" if mass["goal_kg"] is None else \
        '<p class="note">Goal: %g kg. Every number is an estimate; none is measured.</p>' % mass["goal_kg"]
    return table(["Part", "Mass (g)", "Where the number comes from"], rows, numcols=(1,)) + goal


def software_table(rows):
    body = [tr([r["name"], r["role"], r["where"], r["license"], r["status"]]) for r in rows]
    return table(["Name", "Role", "Where it runs", "License", "Status"], body)


CSS = """
:root{color-scheme:light dark}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.55 system-ui,sans-serif}
a{color:var(--dim)}
main{max-width:1340px;margin:0 auto;padding:28px 20px 56px}
h1{font-size:2rem;margin:0 0 4px;letter-spacing:-.01em}
h2{font-size:1.25rem;margin:0 0 12px;padding-bottom:8px;border-bottom:1px solid var(--line)}
h2 .k{color:var(--mu);font-variant-numeric:tabular-nums;margin-right:.6em;font-weight:500}
h3{font-size:1rem;margin:22px 0 8px}
section{margin-top:48px}
p{margin:.5em 0}
.lede{color:var(--mu);max-width:60ch;margin:0 0 14px}
.status{border-left:4px solid var(--dim);background:var(--panel);padding:10px 14px;font-weight:600;max-width:80ch}
.links{margin:14px 0 0;padding:0;list-style:none;display:flex;flex-wrap:wrap;gap:6px 18px}
.toc{margin:10px 0 0;color:var(--mu);font-size:.9rem}
.stage{display:grid;grid-template-columns:minmax(0,1fr);gap:10px}
.fig svg{display:block;width:100%;height:auto;border:1px solid var(--line);border-radius:8px}
.readout{order:-1;position:sticky;top:8px;z-index:5;min-height:3.4em;border:1px solid var(--line);background:var(--panel);border-radius:8px;padding:8px 14px;font-size:.92rem}
.readout h3{margin:0 0 2px;font-size:1rem}
.readout dl{margin:0;display:flex;flex-wrap:wrap;gap:2px 6px}
.readout dt{color:var(--mu)}.readout dd{margin:0 16px 0 0;overflow-wrap:anywhere}
.readout .hint{color:var(--mu);margin:0}
.tw{overflow-x:auto;border:1px solid var(--line);border-radius:8px}
table{border-collapse:collapse;width:100%;font-size:.9rem;font-variant-numeric:tabular-nums}
th,td{padding:6px 10px;text-align:left;border-bottom:1px solid var(--line);vertical-align:top}
th{background:var(--panel);font-weight:600;white-space:nowrap}
tr:last-child td{border-bottom:0}
td.n,th.n{text-align:right}
tr.sub td,tr.tot td{font-weight:600;background:var(--panel)}
.mark{font-size:.72rem;border:1px solid var(--mu);border-radius:3px;padding:0 4px;color:var(--mu);white-space:nowrap}
.bal{display:inline-block;min-width:1.6em;text-align:center;border:1.2px solid var(--ink);border-radius:50%;font-weight:600}
.tw.narrow{max-width:760px}
.note{color:var(--mu);font-size:.9rem}
.caption{color:var(--mu);font-size:.92rem;max-width:80ch}
footer{margin-top:56px;padding-top:14px;border-top:1px solid var(--line);color:var(--mu);font-size:.9rem}
code{font-family:ui-monospace,monospace;font-size:.9em}
[data-ref]{cursor:pointer}
tr[data-ref]:focus,svg [data-ref]:focus{outline:2px solid var(--dim);outline-offset:1px}
.has-hl svg [data-ref]:not(.hl){opacity:.22}
.has-hl svg .hl .d-leg{stroke-width:4}
.has-hl svg .hl .mk{stroke-width:3.2}
.has-hl svg .hl .halo{opacity:1}
.has-hl svg .hl.d-comp,.has-hl svg .hl .d-comp{stroke-width:2.4}
.has-hl svg .hl .d-bal,.has-hl svg .hl .d-node,.has-hl svg .hl.d-node{stroke-width:2.6}
.has-hl svg .hl .d-wd,.has-hl svg .hl.d-wd{stroke-width:3.4}
tr.hl td{background:var(--hl)}
@media (max-width:1000px){.readout{position:static}}
@media (max-width:560px){main{padding:18px 12px 40px}h1{font-size:1.6rem}th,td{padding:5px 8px}}
"""

JS = """
(function () {
  var root = document.documentElement;
  var m = /[?&]theme=(dark|light)/.exec(location.search);
  if (m) { root.classList.add(m[1]); }
  var facts = JSON.parse(document.getElementById('facts').textContent);
  var out = document.getElementById('readout');
  var pinned = null;
  function tokens(el) { return el.getAttribute('data-ref').split(' '); }
  function show(ref) {
    out.textContent = '';
    var f = facts[ref];
    var h = document.createElement('h3');
    if (!f) { h.textContent = ref; out.appendChild(h); return; }
    h.textContent = f.t;
    out.appendChild(h);
    var dl = document.createElement('dl');
    f.r.forEach(function (kv) {
      var dt = document.createElement('dt'); dt.textContent = kv[0];
      var dd = document.createElement('dd'); dd.textContent = kv[1];
      dl.appendChild(dt); dl.appendChild(dd);
    });
    out.appendChild(dl);
  }
  function hint() {
    out.textContent = '';
    var p = document.createElement('p');
    p.className = 'hint';
    p.textContent = pinned ? '' : 'Point at a part of the drawing or a row of a table. Click to keep the highlight, Escape to clear it.';
    out.appendChild(p);
  }
  function select(ref) {
    var all = document.querySelectorAll('[data-ref]');
    for (var i = 0; i < all.length; i++) {
      var on = ref !== null && tokens(all[i]).indexOf(ref) >= 0;
      all[i].classList.toggle('hl', on);
    }
    root.classList.toggle('has-hl', ref !== null);
    if (ref === null) { hint(); } else { show(ref); }
  }
  function refOf(t) {
    var el = t && t.closest ? t.closest('[data-ref]') : null;
    return el ? tokens(el)[0] : null;
  }
  document.addEventListener('mouseover', function (e) { if (!pinned) { var r = refOf(e.target); if (r) { select(r); } } });
  document.addEventListener('mouseout', function (e) { if (!pinned && !refOf(e.relatedTarget)) { select(null); } });
  document.addEventListener('focusin', function (e) { if (!pinned) { var r = refOf(e.target); if (r) { select(r); } } });
  document.addEventListener('focusout', function () { if (!pinned) { select(null); } });
  document.addEventListener('click', function (e) {
    var r = refOf(e.target);
    if (r === null) { pinned = null; select(null); return; }
    pinned = pinned === r ? null : r;
    select(pinned === null ? r : pinned);
    if (pinned === null) { select(null); }
  });
  document.addEventListener('keydown', function (e) {
    if (e.key === 'Escape') { pinned = null; select(null); }
    if ((e.key === 'Enter' || e.key === ' ') && e.target.hasAttribute && e.target.hasAttribute('data-ref')) {
      e.preventDefault(); e.target.dispatchEvent(new MouseEvent('click', {bubbles: true}));
    }
  });
  var tabs = document.querySelectorAll('tr[data-ref], svg [data-tab]');
  for (var i = 0; i < tabs.length; i++) { tabs[i].setAttribute('tabindex', '0'); }
  hint();
})();
"""


def svg_inline(w, h, body, label, extra=""):
    return ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %d %d" role="img" aria-label="%s"%s>\n%s\n</svg>'
            % (w, h, esc(label), extra, body))


def build_ga_svg(P, w, h, body):
    css = D.palette_css("svg", "svg") + "svg{font-family:system-ui,sans-serif}" + D.DRAWING_CSS
    return ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %d %d" width="%d" height="%d" role="img" '
            'aria-labelledby="t d">\n<title id="t">brody: general arrangement</title>\n'
            '<desc id="d">Three orthographic views of the robot standing, with dimensions in millimetres, the 24 joints, '
            'the components and the two buses. Design drawing of %s, starting values.</desc>\n<style>%s</style>\n%s\n</svg>\n'
            % (w, h, w, h, P["meta"]["date"], css, body))


def build_page(P, data):
    date = P["meta"]["date"]
    joints = joint_rows(P)
    comps_cfg = P["components"]
    boxes = component_boxes(P)
    F = facts(P, joints, comps_cfg, data["servo"])
    gw, gh, gbody, spans = D.general_arrangement(P)
    lw, lh, lbody, linfo = D.leg_detail(P)
    pw, ph, pbody = D.power_data(P)
    bom_html, total, est_sum = bom_tables(data)
    servo = data["servo"]
    sx, sy, sz = P["servo"]["size"]
    assert servo["Size"].replace(" mm", "").replace(" ", "") == "%gx%gx%g" % (sx, sy, sz), \
        "servo size in hardware.md (%s) differs from robot.toml" % servo["Size"]
    L = P["leg"]
    facts_json = json.dumps(F, ensure_ascii=False, sort_keys=True).replace("</", "<\\/")

    h = []
    a = h.append
    a("<!DOCTYPE html>")
    a('<html lang="en">\n<head>\n<meta charset="utf-8">')
    a('<meta name="viewport" content="width=device-width, initial-scale=1">')
    a("<title>brody: the body, drawn</title>")
    a("<style>\n%s%s%s</style>" % (D.palette_css(":root", ":root:not(.light)", ":root.dark"), CSS, D.DRAWING_CSS))
    a("</head>\n<body>\n<main>")
    # A
    a("<header>\n<h1>brody: the body, drawn</h1>")
    a('<p class="lede">The walking robot with eight legs, drawn from its parameter file: the dimensions, the 24 joints, '
      "the components, what it is made of and what it costs.</p>")
    a('<p class="status">Design drawing of %s. Starting values: nothing is measured, nothing is bought.</p>' % esc(date))
    a('<ul class="links"><li><a href="../campaign/design.md">The design</a></li><li><a href="../hardware.md">Hardware</a></li>'
      '<li><a href="../emulation.md">Emulation</a></li><li><a href="../campaign/tasks.md">The plan</a></li>'
      '<li><a href="../img/brody-drawing.svg">The general arrangement as a picture</a></li>'
      '<li><a href="README.md">About this page</a></li></ul>')
    a('<p class="toc">On this page: <a href="#b">B general arrangement</a>, <a href="#c">C one leg</a>, '
      '<a href="#d">D joints</a>, <a href="#e">E power and data</a>, <a href="#f">F components</a>, '
      '<a href="#g">G bill of materials</a>, <a href="#h">H software</a>.</p>\n</header>')
    # B
    a('<section id="b">\n<h2><span class="k">B</span>General arrangement</h2>')
    a('<p class="caption">Three views of the robot standing, all in millimetres. The 24 joints are marked: a circle with a dot '
      "for a coxa (vertical axis, seen end-on), a square for a femur, a diamond for a tibia; the number beside each is its "
      "servo. Point at a part, or tab to it, and everything with the same name lights up.</p>")
    a('<div class="stage"><div class="fig">')
    a(svg_inline(gw, gh, gbody, "General arrangement of the robot: plan, side and front views with dimensions"))
    a('</div>\n<aside class="readout" id="readout" aria-live="polite"></aside></div>\n</section>')
    # C
    a('<section id="c">\n<h2><span class="k">C</span>One leg, larger</h2>')
    a('<p class="caption">A leg in its own vertical plane, standing (solid) and in the rest posture with the belly on the '
      "floor (dashed). The coxa turns about the vertical axis by %s to +%s degrees; that travel is drawn in the plan above. "
      "The grey outlines are a servo (Feetech STS3215 12 V, %g x %g x %g mm, stall torque %s, budgeted at %g g); the femur "
      "and tibia arcs show their travel from the parameter file.</p>" % (
          fmtdeg(P["limits"]["coxa"][0]), "%g" % P["limits"]["coxa"][1], sx, sy, sz,
          esc(servo["Stall torque"]), P["servo"]["mass"]))
    a('<div class="fig">')
    a(svg_inline(lw, lh, lbody, "One leg in its vertical plane with servo outlines, dimensions and joint travel"))
    a("</div>")
    if linfo["rest_outside"]:
        a('<p class="note">Note: with the rest posture of the parameter file '
          "the two-link solution needs femur %.1f and tibia %.1f degrees, which is outside the travel "
          "of the parameter file. The rest posture and the limits cannot both stand as they are.</p>" % linfo["rest"])
    a("</section>")
    # D
    a('<section id="d">\n<h2><span class="k">D</span>Joints</h2>')
    a('<p class="caption">Servo number = 10 x leg number + joint (1 coxa, 2 femur, 3 tibia). Travel is the range of the '
      "parameter file: the coxa from the mount direction, the femur from the horizontal (up is positive), the tibia from "
      "the line of the femur (folded down is negative).</p>")
    a(joints_table(joints))
    a("</section>")
    # E
    a('<section id="e">\n<h2><span class="k">E</span>Power and data</h2>')
    a('<p class="caption">After the section &ldquo;The leg hub&rdquo; of hardware.md: all values are design choices not yet tested.</p>')
    a('<div class="fig">')
    a(svg_inline(pw, ph, pbody, "Block diagram of the power and the data of the robot"))
    a("</div>\n</section>")
    # F
    a('<section id="f">\n<h2><span class="k">F</span>Components</h2>')
    a('<p class="caption">From <code>[[components]]</code> in the parameter file. A starting layout: a component whose size is '
      "a placeholder is drawn with a dashed outline.</p>")
    a(components_table(comps_cfg))
    a("</section>")
    # G
    a('<section id="g">\n<h2><span class="k">G</span>Bill of materials</h2>')
    a('<p class="caption">Parsed from the tables of hardware.md, the only place of prices and masses. Nothing is bought.</p>')
    a(bom_html)
    a("<h3>Mass budget</h3>")
    a(mass_table(data["mass"]))
    a("</section>")
    # H
    a('<section id="h">\n<h2><span class="k">H</span>Software bill of materials</h2>')
    a('<p class="caption">Planned. Nothing is installed yet.</p>')
    a(software_table(data["software"]))
    a("</section>")
    a("<footer>\n<p>This page is generated from <code>params/robot.toml</code>, the tables of <code>docs/hardware.md</code> "
      "and <code>docs/drawing/software.toml</code>, as of %s. Do not edit it by hand.</p>" % esc(date))
    a("<p>Regenerate: <code>python3 docs/drawing/build.py</code></p>\n</footer>")
    a("</main>")
    a('<script type="application/json" id="facts">%s</script>' % facts_json)
    a("<script>%s</script>" % JS)
    a("</body>\n</html>")
    figures = dict(ga=build_ga_svg(P, gw, gh, gbody))
    info = dict(total=total, est_sum=est_sum, spans=spans, linfo=linfo)
    return "\n".join(h) + "\n", figures, info


def build_all():
    P = load_params(DEFAULT_PARAMS)
    data = S.load_all()
    page, figs, info = build_page(P, data)
    sketch = views_sketch.render(P)
    return {OUT_HTML: page, OUT_GA: figs["ga"], OUT_SKETCH: sketch}, data, info


def main(argv):
    check = "--check" in argv
    outputs, data, info = build_all()
    for p in data["purchases"]:
        print("purchase %d: computed %s EUR, heading says about %s EUR" % (p["n"], eur(p["subtotal"]), whole(p["stated"])))
    print("total: computed %s EUR, hardware.md says about %s EUR" % (eur(info["total"]), whole(data["budget"]["total_stated"])))
    print("rows marked estimate: %s EUR, hardware.md says %s EUR" % (eur(info["est_sum"]), whole(data["budget"]["estimates_stated"])))
    m = data["mass"]
    print("mass: rows add up to %s g, hardware.md says %s g" % (whole(m["total_sum"]), whole(m["total_stated"])))
    if check:
        bad = []
        for path, text in outputs.items():
            new = text.encode("utf-8")
            if not path.exists() or path.read_bytes() != new:
                bad.append(path)
        for path in bad:
            print("differs from the committed file: %s" % path.relative_to(ROOT))
        if bad:
            print("run: python3 docs/drawing/build.py")
            return 1
        print("all outputs are up to date")
        return 0
    for path, text in outputs.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", encoding="utf-8", newline="\n") as f:
            f.write(text)
        print("wrote %s" % path.relative_to(ROOT))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
