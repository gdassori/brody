#!/usr/bin/env python3
"""Checks a built site: python emu/site/check-site.py SITE [--same OTHER_SITE]

Exits 0 if all is well, 1 with one line for each problem otherwise:
- every link, script, stylesheet and image resolves to a file of the site, and every #anchor to an id of its page;
- no address of the outside anywhere in a page, a script or a stylesheet (the only exception: a link `a href` to
  github.com; the text of a console and the data embedded in a page are not addresses and are not read);
- every run of runs/index.json has its folder, its page and its data in the page, and the data agree with the run;
- every page is well formed (tags opened and closed in order);
- with --same: the two folders hold the same files with the same bytes.
Standard library only.
"""
import argparse
import json
import re
import sys
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import unquote, urlsplit

VOID = {"area", "base", "br", "col", "embed", "hr", "img", "input", "link", "meta", "source", "track", "wbr"}
NAMESPACES = ("http://www.w3.org/2000/svg", "http://www.w3.org/1999/xlink")
OUTSIDE = re.compile(r"(?:https?:)?//[A-Za-z0-9][A-Za-z0-9.-]*\.[A-Za-z]{2,}|https?://", re.I)
SCRIPT_CALLS = re.compile(r"\b(fetch\s*\(|XMLHttpRequest|WebSocket|EventSource|importScripts|sendBeacon|@import)")
LINK_ATTRS = {"a": "href", "link": "href", "script": "src", "img": "src", "source": "src", "iframe": "src", "form": "action",
              "image": "href", "use": "href"}
PAGES = ("index.html", "history.html", "body.html", "assets/style.css", "assets/replay.js", "img/brody-drawing.svg")


class Page(HTMLParser):
    def __init__(self):
        super().__init__(convert_charrefs=True)
        self.stack, self.errors, self.ids, self.links, self.attr_values = [], [], set(), [], []
        self.data_script = None
        self._in_data = False
        self._pre_console = 0
        self.text = []

    def handle_starttag(self, tag, attrs):
        a = dict(attrs)
        if "id" in a:
            if a["id"] in self.ids:
                self.errors.append("duplicate id %r" % a["id"])
            self.ids.add(a["id"])
        for k, v in attrs:
            if v is not None and k not in ("id", "class") and not (k == "xmlns" and v in NAMESPACES):
                self.attr_values.append((tag, k, v))
        attr = LINK_ATTRS.get(tag)
        if attr and a.get(attr) is not None:
            self.links.append((tag, a[attr]))
        if tag == "script" and a.get("type") == "application/json":
            self._in_data = True
            self.data_script = ""
        if tag == "pre":
            self._pre_console += 1 if "console" in (a.get("class") or "") else 0
        if tag not in VOID:
            self.stack.append(tag)

    def handle_startendtag(self, tag, attrs):
        self.handle_starttag(tag, attrs)
        if tag not in VOID:
            self.stack.pop()

    def handle_endtag(self, tag):
        if tag in VOID:
            return
        if not self.stack or self.stack[-1] != tag:
            self.errors.append("</%s> closes %s" % (tag, "<%s>" % self.stack[-1] if self.stack else "nothing"))
            if tag in self.stack:
                while self.stack and self.stack.pop() != tag:
                    pass
            return
        self.stack.pop()
        if tag == "script":
            self._in_data = False
        if tag == "pre" and self._pre_console:
            self._pre_console -= 1

    def handle_data(self, data):
        if self._in_data and self.data_script is not None:
            self.data_script += data
        elif not self._pre_console and (not self.stack or self.stack[-1] != "script"):
            self.text.append(data)

    def close(self):
        super().close()
        if self.stack:
            self.errors.append("never closed: %s" % ", ".join("<%s>" % t for t in self.stack))


def parse(path):
    p = Page()
    p.feed(path.read_text(encoding="utf-8"))
    p.close()
    return p


def check(site):
    site = Path(site)
    errs = []
    if not site.is_dir():
        return ["%s is not a folder" % site]
    for rel in PAGES:
        if not (site / rel).is_file():
            errs.append("missing file: %s" % rel)
    htmls = sorted(site.rglob("*.html"))
    parsed = {}
    for f in htmls:
        rel = f.relative_to(site).as_posix()
        try:
            p = parse(f)
        except Exception as e:  # noqa: BLE001
            errs.append("%s: cannot be parsed: %s" % (rel, e))
            continue
        parsed[f] = p
        for e in p.errors:
            errs.append("%s: not well formed: %s" % (rel, e))
        for tag, k, v in p.attr_values:
            if v.startswith(("data:", "javascript:")) and k in ("href", "src"):
                errs.append("%s: %s %s=%r is not a file of the site" % (rel, tag, k, v[:30]))
            if OUTSIDE.search(v) and not (tag == "a" and k == "href" and urlsplit(v).hostname == "github.com"):
                errs.append("%s: address of the outside in <%s %s=%r>" % (rel, tag, k, v[:80]))
        for t in p.text:
            if OUTSIDE.search(t):
                errs.append("%s: address of the outside in the text: %r" % (rel, OUTSIDE.search(t).group(0)))
                break
        for tag, href in p.links:
            u = urlsplit(href)
            if u.scheme or href.startswith("//"):
                continue                      # reported above as an address of the outside
            if href == "":
                continue
            target = f if not u.path else (f.parent / unquote(u.path)).resolve()
            if u.path and not str(target).startswith(str(site.resolve())):
                errs.append("%s: link %r leaves the site" % (rel, href))
                continue
            if u.path and not target.is_file():
                errs.append("%s: link to a file that does not exist: %s" % (rel, href))
                continue
            if u.fragment:
                tp = parsed.get(target) if target != f else p
                if tp is None and target.suffix == ".html" and target.is_file():
                    tp = parse(target)
                if tp is not None and unquote(u.fragment) not in tp.ids:
                    errs.append("%s: anchor not found: %s" % (rel, href))
    for f in sorted(list(site.rglob("*.js")) + list(site.rglob("*.css")) + list(site.rglob("*.svg"))):
        text = f.read_text(encoding="utf-8")
        for ns in NAMESPACES:
            text = text.replace(ns, "")
        m = OUTSIDE.search(text) or SCRIPT_CALLS.search(text)
        if m:
            errs.append("%s: address of the outside or a request: %r" % (f.relative_to(site).as_posix(), m.group(0)))
    for f, p in parsed.items():
        for m in re.finditer(r"<script[^>]*>(.*?)</script>", f.read_text(encoding="utf-8"), re.S):
            if m.group(1).strip() and "application/json" not in m.group(0)[:m.start(1) - m.start(0)]:
                if OUTSIDE.search(m.group(1)) or SCRIPT_CALLS.search(m.group(1)):
                    errs.append("%s: a script makes a request or holds an address" % f.relative_to(site).as_posix())
    errs += check_runs(site, parsed)
    return errs


def check_runs(site, parsed):
    errs = []
    idx = site / "runs" / "index.json"
    if not idx.is_file():
        return ["missing file: runs/index.json"]
    try:
        runs = json.loads(idx.read_text(encoding="utf-8"))
    except ValueError as e:
        return ["runs/index.json is not valid JSON: %s" % e]
    pages = [("index.html", runs[0]["id"])] if runs else []
    pages += [("run/%s.html" % r["id"], r["id"]) for r in runs]
    for rel, rid in pages:
        d = site / "runs" / rid
        for name in ("run.json", "trace.json", "console.log"):
            if not (d / name).is_file():
                errs.append("runs/%s/%s is missing" % (rid, name))
        f = site / rel
        if not f.is_file():
            errs.append("the run %s has no page %s" % (rid, rel))
            continue
        p = parsed.get(f)
        if p is None or not p.data_script:
            errs.append("%s: no data of the run in the page (script id rp-data)" % rel)
            continue
        try:
            data = json.loads(p.data_script)
            trace = json.loads((d / "trace.json").read_text(encoding="utf-8"))
            run = json.loads((d / "run.json").read_text(encoding="utf-8"))
        except (ValueError, OSError) as e:
            errs.append("%s: data of the run unreadable: %s" % (rel, e))
            continue
        if len(data.get("frames", [])) != len(trace["frames"]) or not data.get("layout"):
            errs.append("%s: the frames in the page are not those of runs/%s/trace.json" % (rel, rid))
        if data.get("duration") != run["run"]["duration_s"]:
            errs.append("%s: the duration in the page is not that of the run" % rel)
        if len(data.get("events", [])) != len(run["timeline"]):
            errs.append("%s: the events in the page are not those of the run" % rel)
        if "data-replay" not in f.read_text(encoding="utf-8"):
            errs.append("%s: no replay in the page" % rel)
        if p.ids and not {"checks", "replay", "series", "console"} <= p.ids:
            errs.append("%s: a section is missing (checks, replay, series, console)" % rel)
    on_disk = {p.parent.name for p in (site / "runs").glob("*/run.json")}
    for rid in sorted(on_disk - {r["id"] for r in runs}):
        errs.append("runs/%s is not in runs/index.json" % rid)
    return errs


def same(a, b):
    a, b = Path(a), Path(b)
    fa = {p.relative_to(a).as_posix() for p in a.rglob("*") if p.is_file()}
    fb = {p.relative_to(b).as_posix() for p in b.rglob("*") if p.is_file()}
    errs = ["only in %s: %s" % (a, f) for f in sorted(fa - fb)] + ["only in %s: %s" % (b, f) for f in sorted(fb - fa)]
    for f in sorted(fa & fb):
        if (a / f).read_bytes() != (b / f).read_bytes():
            errs.append("different bytes: %s" % f)
    return errs


def main(argv):
    ap = argparse.ArgumentParser(description="Checks a built report site.")
    ap.add_argument("site")
    ap.add_argument("--same", metavar="OTHER", help="also check that OTHER holds the same files with the same bytes")
    a = ap.parse_args(argv[1:])
    errs = same(a.site, a.same) if a.same else check(a.site)
    if errs:
        for e in errs[:60]:
            print(e, file=sys.stderr)
        if len(errs) > 60:
            print("... and %d more" % (len(errs) - 60), file=sys.stderr)
        return 1
    print("check-site: %s: %s" % (a.site, "same bytes as %s" % a.same if a.same else "ok"))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
