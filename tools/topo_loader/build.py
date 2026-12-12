#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
"""The contour map loader as one HTML file (docs/spec/navigate.md 9.5): page.html with page.js and the site's modules
it imports (the fast codeplug protocol's client, the serial port, the ID database's header) put into it as one script,
and with --map a height map file too, so the page needs nothing beside it. Open the file it writes in Chrome or Edge:
Web Serial works from a file on the computer, where ES modules loaded by path don't.

  build.py --out topo-loader.html [--map north-island.topo --label "North Island"]

The modules are joined without a bundler (the site has no npm dependencies): each becomes a function of its own scope
returning its exports, called in the order of its imports. Only the forms the site's modules use are taken: a named
import list, import * as, export of a declaration, an export list. Anything else is refused, never guessed at.
"""
import argparse
import base64
import datetime
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
ENTRY = os.path.join(HERE, "page.js")

IMPORT = re.compile(r'^import\s*\{([^}]*)\}\s*from\s*"([^"]+)";?[ \t]*$', re.M)
IMPORT_NS = re.compile(r'^import\s*\*\s*as\s+([A-Za-z_$][\w$]*)\s+from\s*"([^"]+)";?[ \t]*$', re.M)
EXPORT_LIST = re.compile(r'^export\s*\{([^}]*)\};?[ \t]*$', re.M)
EXPORT_DECL = re.compile(r'^export\s+(async\s+function\*?|function\*?|class|const|let|var)\s+([A-Za-z_$][\w$]*)', re.M)
NAME = re.compile(r'^[A-Za-z_$][\w$]*$')


class BuildError(Exception):
    pass


def rel(path):
    return os.path.relpath(path, ROOT).replace(os.sep, "/")


def names(listing, where):
    """[(imported or local name, name it goes by)] of 'a, b as c'"""
    out = []
    for part in listing.replace("\n", " ").split(","):
        part = part.strip()
        if not part:
            continue
        bits = part.split()
        if len(bits) == 1 and NAME.match(bits[0]):
            out.append((bits[0], bits[0]))
        elif len(bits) == 3 and bits[1] == "as" and NAME.match(bits[0]) and NAME.match(bits[2]):
            out.append((bits[0], bits[2]))
        else:
            raise BuildError(f"{where}: can't read the name list '{part}'")
    return out


def module(path, mods, order, stack):
    """Read path and what it imports into mods (path -> (deps, body, exports)); order gets each after its imports"""
    if path in mods:
        return
    if path in stack:
        raise BuildError("circular imports: " + " -> ".join(rel(p) for p in stack + [path]))
    with open(path, encoding="utf-8") as f:
        src = f.read()
    where = rel(path)
    deps, exports = [], []

    def target(spec):
        if not spec.startswith("."):
            raise BuildError(f"{where}: import of '{spec}': only relative paths are taken")
        return os.path.normpath(os.path.join(os.path.dirname(path), spec))

    def imp(m):
        dep = target(m.group(2))
        deps.append(dep)
        pairs = ", ".join(a if a == b else f"{a}: {b}" for a, b in names(m.group(1), where))
        return f'const {{ {pairs} }} = __m["{rel(dep)}"];'

    def imp_ns(m):
        dep = target(m.group(2))
        deps.append(dep)
        return f'const {m.group(1)} = __m["{rel(dep)}"];'

    def exp_list(m):
        exports.extend((local, name) for local, name in names(m.group(1), where))
        return ""

    def exp_decl(m):
        exports.append((m.group(2), m.group(2)))
        return f"{m.group(1)} {m.group(2)}"

    body = IMPORT.sub(imp, src)
    body = IMPORT_NS.sub(imp_ns, body)
    body = EXPORT_LIST.sub(exp_list, body)
    body = EXPORT_DECL.sub(exp_decl, body)
    left = re.findall(r'^(?:import|export)\b.*$', body, re.M)
    if left:
        raise BuildError(f"{where}: a form of import or export this build doesn't take: {left[0]}")
    if re.search(r'\bimport\s*\(', body) or "import.meta" in body:
        raise BuildError(f"{where}: dynamic import or import.meta: not taken")
    stack = stack + [path]
    for dep in deps:
        module(dep, mods, order, stack)
    mods[path] = (deps, body, exports)
    order.append(path)


def script():
    mods, order = {}, []
    module(ENTRY, mods, order, [])
    parts = ['(() => {\n"use strict";\nconst __m = {};\n']
    for path in order:
        _, body, exports = mods[path]
        ret = ", ".join(local if local == name else f"{name}: {local}" for local, name in exports)
        parts.append(f'// ---- {rel(path)}\n__m["{rel(path)}"] = (() => {{\n{body.rstrip()}\n'
                     f'return {{ {ret} }};\n}})();\n')
    parts.append("})();\n")
    js = "".join(parts)
    # nothing in a script may end it or open the comment state the HTML parser keeps in one
    if re.search(r"</script|<!--", js, re.I):
        raise BuildError("a module holds </script or <!--: it can't go into the page as it is")
    return js, [rel(p) for p in order]


def git_rev():
    try:
        r = subprocess.run(["git", "-C", ROOT, "describe", "--always", "--dirty"], capture_output=True, text=True,
                           timeout=10)
        return r.stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        return None


def build(out, map_path=None, label=""):
    js, order = script()
    with open(os.path.join(HERE, "page.html"), encoding="utf-8") as f:
        page = f.read()
    for marker in ("<!-- SCRIPT -->", "<!-- MAP -->", "<!-- BUILD -->"):
        if page.count(marker) != 1:
            raise BuildError(f"page.html: {marker} must be there once")
    rev = git_rev()
    stamp = datetime.date.today().isoformat()
    page = page.replace("<!-- BUILD -->", f" Built {stamp}{f' from {rev}' if rev else ''}.")
    embed = ""
    if map_path:
        with open(map_path, "rb") as f:
            data = f.read()
        if data[:4] != b"TNTP":
            raise BuildError(f"{map_path}: not a height map file")
        b64 = base64.b64encode(data).decode("ascii")
        lines = "\n".join(b64[i:i + 1024] for i in range(0, len(b64), 1024))
        quote = lambda s: s.replace("&", "&amp;").replace('"', "&quot;").replace("<", "&lt;")  # noqa: E731
        name = quote(os.path.basename(map_path))
        embed = (f'<script type="application/octet-stream" id="topo-map" data-name="{name}"'
                 f' data-label="{quote(label)}">\n{lines}\n</script>')
    page = page.replace("<!-- MAP -->", embed).replace("<!-- SCRIPT -->", f"<script>\n{js}</script>")
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write(page)
    return {"bytes": len(page.encode("utf-8")), "modules": order}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True, help="the HTML file to write")
    ap.add_argument("--map", help="a height map file (tools/gen_topo.py makes it) to put into the page")
    ap.add_argument("--label", default="", help="what the page calls that map, such as 'North Island'")
    a = ap.parse_args(argv)
    try:
        r = build(a.out, a.map, a.label)
    except (BuildError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    print(f"{a.out}: {r['bytes']} bytes, {len(r['modules'])} modules")
    return 0


if __name__ == "__main__":
    sys.exit(main())
