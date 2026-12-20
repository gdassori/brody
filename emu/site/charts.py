"""Charts as SVG written by the generator (standard library only). Lines differ by dash as well as by colour."""
import math
from html import escape

W, H = 420, 170
PL, PR, PT, PB = 46, 12, 12, 26
DASHES = ("", "6 3", "2 3", "9 3 2 3")
CLASSES = ("c0", "c1", "c2", "c3")


def n(v):
    s = "%.1f" % v
    if s.endswith(".0"):
        s = s[:-2]
    return "0" if s == "-0" else s


def nice_ticks(lo, hi, count=4):
    if hi - lo < 1e-9:
        hi = lo + 1.0
    raw = (hi - lo) / count
    mag = 10 ** math.floor(math.log10(raw))
    step = min((m * mag for m in (1, 2, 2.5, 5, 10) if m * mag >= raw), default=raw)
    first = math.floor(lo / step) * step
    ticks, v = [], first
    while v <= hi + step * 0.999:
        ticks.append(round(v, 10))
        v += step
        if len(ticks) > 12:
            break
    return ticks


def tick_text(v):
    return ("%g" % v) if abs(v) < 1e4 else "%.0e" % v


def series_chart(idx, title, unit, lines, duration, marks=()):
    """lines: [(label, points)]. Time on x, value on y; a vertical cursor line follows the replay clock."""
    vals = [p[1] for _, pts in lines for p in pts if p[1] is not None]
    if not vals:
        return '<figure class="chart"><figcaption><b>%s</b> <span class="mu">(%s)</span>: no data in this run</figcaption></figure>' % (
            escape(title), escape(unit))
    lo, hi = min(vals + [v for v, _ in marks]), max(vals + [v for v, _ in marks])
    ticks = nice_ticks(lo, hi)
    lo, hi = min(lo, ticks[0]), max(hi, ticks[-1])
    if hi - lo < 1e-9:
        hi = lo + 1.0
    D = duration if duration > 0 else 1.0
    x = lambda t: PL + (W - PL - PR) * t / D
    y = lambda v: PT + (H - PT - PB) * (1 - (v - lo) / (hi - lo))
    o = ['<figure class="chart"><svg class="chartsvg" viewBox="0 0 %d %d" role="img" aria-label="%s, in %s, against time in seconds">' % (
        W, H, escape(title, True), escape(unit, True))]
    o.append('<rect class="panel" width="%d" height="%d" rx="6"/>' % (W, H))
    for tv in ticks:
        o.append('<line class="grid" x1="%d" x2="%d" y1="%s" y2="%s"/><text class="mu" x="%d" y="%s" text-anchor="end">%s</text>' % (
            PL, W - PR, n(y(tv)), n(y(tv)), PL - 5, n(y(tv) + 4), tick_text(tv)))
    step = nice_ticks(0, D, 5)
    for tv in step:
        if 0 <= tv <= D + 1e-9:
            o.append('<line class="grid" x1="%s" x2="%s" y1="%d" y2="%d"/><text class="mu" x="%s" y="%d" text-anchor="middle">%s</text>' % (
                n(x(tv)), n(x(tv)), PT, H - PB, n(x(tv)), H - 9, tick_text(tv)))
    o.append('<text class="mu" x="%d" y="%d" text-anchor="end">s</text>' % (W - PR, H - 9))
    for v, text in marks:     # a level to mark, such as the end of the scale of a sensor
        o.append('<line class="mark" x1="%d" x2="%d" y1="%s" y2="%s"/><text class="marktxt" x="%d" y="%s" text-anchor="end">%s</text>' % (
            PL, W - PR, n(y(v)), n(y(v)), W - PR - 2, n(y(v) - 3), escape(text)))
    for k, (label, pts) in enumerate(lines):
        seg, runs = [], []
        for t, v in pts:
            if v is None:
                if seg:
                    runs.append(seg)
                seg = []
            else:
                seg.append("%s,%s" % (n(x(t)), n(y(v))))
        if seg:
            runs.append(seg)
        for sg in runs:
            if len(sg) == 1:
                cx, cy = sg[0].split(",")
                o.append('<circle class="pt %s" cx="%s" cy="%s" r="2"/>' % (CLASSES[k % 4], cx, cy))
            else:
                o.append('<polyline class="ln %s" points="%s"%s/>' % (
                    CLASSES[k % 4], " ".join(sg), ' stroke-dasharray="%s"' % DASHES[k % 4] if DASHES[k % 4] else ""))
    o.append('<line class="cursor" data-cursor data-i="%d" data-x0="%s" data-x1="%s" x1="%s" x2="%s" y1="%d" y2="%d"/>' % (
        idx, n(x(0)), n(x(D)), n(x(0)), n(x(0)), PT, H - PB))
    o.append("</svg>")
    leg = "".join('<span class="lg"><svg width="26" height="8" aria-hidden="true"><line class="ln %s" x1="0" y1="4" x2="26" y2="4"%s/></svg> %s</span>' % (
        CLASSES[k % 4], ' stroke-dasharray="%s"' % DASHES[k % 4] if DASHES[k % 4] else "", escape(label)) for k, (label, _) in enumerate(lines))
    o.append('<figcaption><b>%s</b> <span class="mu">(%s)</span> %s</figcaption></figure>' % (escape(title), escape(unit), leg))
    return "".join(o)


def history_chart(title, unit, labels, values):
    """One point for each run, oldest on the left; labels are the run ids (for the title of each point)."""
    pts = [(i, v) for i, v in enumerate(values)]
    vs = [v for _, v in pts if v is not None]
    if not vs:
        return ""
    lo, hi = min(vs), max(vs)
    ticks = nice_ticks(lo, hi, 3)
    lo, hi = min(lo, ticks[0]), max(hi, ticks[-1])
    if hi - lo < 1e-9:
        hi = lo + 1.0
    w, h = 280, 120
    cnt = max(1, len(values) - 1)
    x = lambda i: PL + (w - PL - PR) * (i / cnt if len(values) > 1 else 0.5)
    y = lambda v: PT + (h - PT - 12) * (1 - (v - lo) / (hi - lo))
    o = ['<figure class="chart"><svg class="chartsvg" viewBox="0 0 %d %d" role="img" aria-label="%s, in %s, over the runs">' % (
        w, h, escape(title, True), escape(unit, True)), '<rect class="panel" width="%d" height="%d" rx="6"/>' % (w, h)]
    for tv in ticks:
        o.append('<line class="grid" x1="%d" x2="%d" y1="%s" y2="%s"/><text class="mu" x="%d" y="%s" text-anchor="end">%s</text>' % (
            PL, w - PR, n(y(tv)), n(y(tv)), PL - 5, n(y(tv) + 4), tick_text(tv)))
    line = ["%s,%s" % (n(x(i)), n(y(v))) for i, v in pts if v is not None]
    if len(line) > 1:
        o.append('<polyline class="ln c0" points="%s"/>' % " ".join(line))
    for i, v in pts:
        if v is not None:
            o.append('<circle class="pt c0" cx="%s" cy="%s" r="3"><title>%s: %s %s</title></circle>' % (
                n(x(i)), n(y(v)), escape(labels[i]), tick_text(round(v, 2)), escape(unit)))
    o.append("</svg><figcaption><b>%s</b> <span class=\"mu\">(%s)</span></figcaption></figure>" % (escape(title), escape(unit)))
    return "".join(o)
