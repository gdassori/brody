#!/usr/bin/env python3
"""Check the relative links and the #anchors of the Markdown files of a folder.

Usage: check-links.py [root]   (default: the repository). Exit 1 and the list if any is broken.
Heading anchors follow GitHub: lower case, punctuation removed, spaces to hyphens,
repeated headings get -1, -2, ...
"""
import pathlib
import re
import sys
from urllib.parse import unquote

SKIP_DIRS = {".git", ".venv", "build", "node_modules", ".pytest_cache"}


def strip_code(text):
    return re.sub(r"^(```|~~~).*?^\1.*?$", "", text, flags=re.S | re.M)


def anchors(path):
    out, seen = set(), {}
    for line in strip_code(path.read_text(encoding="utf-8")).splitlines():
        m = re.match(r"^ {0,3}#{1,6}\s+(.*?)(?:\s+#+)?\s*$", line)
        if not m:
            continue
        t = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", m.group(1)).strip().lower()
        t = re.sub(r"[^\w\- ]", "", t).replace(" ", "-")
        n = seen.get(t, 0)
        seen[t] = n + 1
        out.add(t if n == 0 else f"{t}-{n}")
    return out


def check(root):
    root = pathlib.Path(root).resolve()
    bad, n = [], 0
    cache = {}
    for md in sorted(root.rglob("*.md")):
        if SKIP_DIRS & set(md.relative_to(root).parts):
            continue
        text = strip_code(md.read_text(encoding="utf-8"))
        text = re.sub(r"`[^`\n]*`", "", text)
        for m in re.finditer(r"\[[^\]]*\]\(<?([^)\s>]+)>?(?:\s+\"[^\"]*\")?\)", text):
            link = m.group(1)
            if re.match(r"^[a-zA-Z][a-zA-Z0-9+.-]*:", link):
                continue
            n += 1
            path, _, frag = link.partition("#")
            target = (md.parent / unquote(path)).resolve() if path else md
            rel = md.relative_to(root)
            if not target.exists():
                bad.append(f"{rel}: missing file {link}")
            elif frag and target.suffix == ".md" and target.is_file():
                if target not in cache:
                    cache[target] = anchors(target)
                if unquote(frag).lower() not in cache[target]:
                    bad.append(f"{rel}: missing anchor {link}")
    return n, bad


def main(argv):
    n, bad = check(argv[0] if argv else pathlib.Path(__file__).resolve().parent.parent)
    for b in bad:
        print(b)
    print(f"links checked: {n}, broken: {len(bad)}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
