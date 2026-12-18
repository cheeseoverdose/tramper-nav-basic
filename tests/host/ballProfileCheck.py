#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
# ballProfileCheck.py - the calculator's profile as ballProfile describes it (docs/spec/ballistics.md 4.1), checked as
# the Pi's settings page reads it: JSON; every value once, in index order, with a key and a label; numbers with a range
# that holds their default; choices that cover their range; the pages' rows real values; each calibre's loads where it
# says, of that calibre, their figures inside the rows' ranges; the firearms' calibres there, a rifle's and a pistol's
# one list.
#
#   python3 ballProfileCheck.py out/ballistics-profile.json
import json
import sys


def main(path):
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    problems = []

    def need(ok, what):
        if not ok:
            problems.append(what)

    rec, values = d["record"], d["values"]
    need(rec["key"] == 10 and rec["version"] >= 3, "the record's key and version")
    need(len(values) == rec["count"], "a value for each in the record")
    keys = set()
    by = {}
    for i, v in enumerate(values):
        need(v["index"] == i, "value %d in its place" % i)
        need(v["key"] and v["key"] not in keys, "value %d's key once" % i)
        keys.add(v["key"])
        by[v["key"]] = v
        need(v["label"].strip() != "", "value %s's label" % v["key"])
        if v["kind"] == "pick":
            need(v["picker"] in ("cal", "load", "gun", "scope", "ret", "target"), "%s's picker" % v["key"])
            continue
        need(v["lo"] <= v["def"] <= v["hi"], "%s's default in its range" % v["key"])
        for name in ("choices", "choices_moa"):
            if name in v:
                need([c["value"] for c in v[name]] == list(range(v["lo"], v["hi"] + 1)),
                     "%s's %s cover its range" % (v["key"], name))
                need(all(c["text"].strip() for c in v[name]), "%s's %s named" % (v["key"], name))
        if v["kind"] == "enum":
            need("choices" in v, "%s's choices" % v["key"])
    for p in d["pages"]:
        need(p["rows"] and all(0 <= r < len(values) for r in p["rows"]), "page %s's rows" % p["key"])
    need({"shot", "rifle", "weather", "wind", "scope", "dope", "coriolis"} <= {p["key"] for p in d["pages"]},
         "the pages")
    # A rifle and a pistol are one firearm (its page has no Type row unless the shotgun is the other), every calibre
    # theirs
    need("pistol" not in {p["key"] for p in d["pages"]}, "no page of a pistol's own")
    rifle = next(p for p in d["pages"] if p["key"] == "rifle")
    need((by["gun"]["index"] in rifle["rows"]) == d["builds"]["shotgun"], "the Type row only with the shotgun")
    need(all(c["guns"] == [0] for c in d["calibres"]), "every calibre a rifle's or a pistol's")
    loads = d["loads"]
    for c in d["calibres"]:
        mine = loads[c["first_load"]:c["first_load"] + c["loads"]]
        need(len(mine) == c["loads"] and all(lo["cal"] == c["value"] for lo in mine),
             "calibre %s's loads" % c["text"])
        need(by["bdia"]["lo"] <= c["bdia"] <= by["bdia"]["hi"], "calibre %s's diameter" % c["text"])
    for lo in loads:
        need(by["bc"]["lo"] <= lo["bc"] <= by["bc"]["hi"], "load %s's BC" % lo["text"])
        need(lo["drag"] in (0, 1), "load %s's drag model" % lo["text"])
        need(by["weight"]["lo"] <= lo["weight"] <= by["weight"]["hi"], "load %s's weight" % lo["text"])
        need(lo["mv"] is None or by["mv"]["lo"] <= lo["mv"] <= by["mv"]["hi"], "load %s's velocity" % lo["text"])
    guns = [g["value"] for g in d["guns"]]
    need(all(any(g in c["guns"] for c in d["calibres"]) for g in guns if g != 1), "each firearm's calibres")
    need(d["own_load"].strip() != "", "the own load's name")
    if problems:
        for p in problems:
            print("FAIL", p)
        return 1
    print("ballProfileCheck: %d values, %d pages, %d calibres, %d loads: ok" % (
        len(values), len(d["pages"]), len(d["calibres"]), len(loads)))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
