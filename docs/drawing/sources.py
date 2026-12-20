"""Readers of the inputs of the drawing page (standard library only).

hardware.md is the only source of prices and masses: its tables are parsed here and a table that
cannot be found stops the build.
"""
import re
import tomllib
from pathlib import Path

from geometry import ROOT

HARDWARE = ROOT / "docs" / "hardware.md"
SOFTWARE = ROOT / "docs" / "drawing" / "software.toml"


class SourceError(Exception):
    pass


def clean(text):
    """Markdown cell to plain text: links reduced to their text, emphasis removed."""
    text = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", text)
    return text.replace("**", "").replace("`", "").strip()


def section(md, heading):
    m = re.search(r"^## %s\s*$(.*?)(?=^## |\Z)" % re.escape(heading), md, re.M | re.S)
    if not m:
        raise SourceError("section not found in hardware.md: %s" % heading)
    return m.group(1)


def tables(text):
    """List of tables in a block of text; a table is (start offset, header cells, rows of cells)."""
    out, cur = [], None
    offset = 0
    for line in text.split("\n"):
        if line.startswith("|"):
            cells = [clean(c) for c in line.strip().strip("|").split("|")]
            if cur is None:
                cur = [offset, cells, []]
            elif all(re.fullmatch(r":?-+:?", c) for c in cells):
                pass
            else:
                cur[2].append(cells)
        elif cur is not None:
            out.append(tuple(cur))
            cur = None
        offset += len(line) + 1
    if cur is not None:
        out.append(tuple(cur))
    return out


def number(cell):
    m = re.search(r"-?\d[\d,]*(?:\.\d+)?", cell)
    if not m:
        raise SourceError("no number in cell: %r" % cell)
    return float(m.group(0).replace(",", ""))


def parse_purchases(md):
    sec = section(md, "The three purchases")
    heads = list(re.finditer(r"\*\*Purchase (\d): (.*?), about ([\d,]+) EUR\.\*\*", sec))
    if len(heads) != 3:
        raise SourceError("expected three purchase headings, found %d" % len(heads))
    tabs = tables(sec)
    if len(tabs) != 3:
        raise SourceError("expected three purchase tables, found %d" % len(tabs))
    out = []
    for h, (start, header, rows) in zip(heads, tabs):
        if header[:2] != ["Item", "EUR"] or not rows:
            raise SourceError("purchase %s: unexpected table header %r" % (h.group(1), header))
        items = []
        for item, eur in rows:
            low = eur.lower()
            mark = "estimate" if "estimate" in low else "budget" if "budget" in low else \
                "about" if low.startswith("about") else ""
            items.append(dict(item=item, eur=number(eur), cell=eur, mark=mark))
        out.append(dict(n=int(h.group(1)), title=h.group(2), stated=float(h.group(3).replace(",", "")),
                        items=items, subtotal=round(sum(i["eur"] for i in items), 2)))
    return out


def parse_budget(md):
    sec = section(md, "Budget")
    m = re.search(r"come to about ([\d,]+) EUR", sec)
    e = re.search(r"([\d,]+) EUR of the total are estimates", sec)
    c = re.search(r"ceiling set by the user is ([\d,]+) EUR", sec)
    if not (m and e and c):
        raise SourceError("the sentences of the heading of the budget were not found")
    f = lambda x: float(x.group(1).replace(",", ""))
    return dict(total_stated=f(m), estimates_stated=f(e), ceiling=f(c))


def parse_mass(md):
    sec = section(md, "Mass budget")
    tabs = tables(sec)
    if len(tabs) != 1 or tabs[0][1][:2] != ["Part", "Mass"]:
        raise SourceError("mass budget table not found")
    rows, total = [], None
    for part, mass, src in tabs[0][2]:
        g = number(mass)
        if part.lower() == "total":
            total = g
        else:
            rows.append(dict(part=part, grams=g, source=src))
    if total is None:
        raise SourceError("mass budget has no total row")
    goal = re.search(r"The budget is \*\*([\d.]+) kg\*\*", sec)
    return dict(rows=rows, total_stated=total, total_sum=sum(r["grams"] for r in rows),
                goal_kg=float(goal.group(1)) if goal else None)


def parse_servo(md):
    sec = section(md, "The servo")
    tabs = tables(sec)
    if not tabs or tabs[0][1][:2] != ["Fact", "Value"]:
        raise SourceError("servo facts table not found")
    facts = {r[0]: r[1] for r in tabs[0][2]}
    for k in ("Stall torque", "Rated torque", "Weight", "Size", "Gear ratio", "Price"):
        if k not in facts:
            raise SourceError("servo fact not found: %s" % k)
    return facts


def parse_software(path=SOFTWARE):
    with open(path, "rb") as f:
        rows = tomllib.load(f).get("software", [])
    if not rows:
        raise SourceError("no [[software]] in %s" % path)
    return rows


def load_all():
    md = HARDWARE.read_text(encoding="utf-8")
    return dict(purchases=parse_purchases(md), budget=parse_budget(md), mass=parse_mass(md),
                servo=parse_servo(md), software=parse_software())


if __name__ == "__main__":
    d = load_all()
    for p in d["purchases"]:
        print(p["n"], p["subtotal"], p["stated"])
    print(sum(p["subtotal"] for p in d["purchases"]), d["budget"])
    print(d["mass"]["total_sum"], d["mass"]["total_stated"], d["servo"]["Size"])
