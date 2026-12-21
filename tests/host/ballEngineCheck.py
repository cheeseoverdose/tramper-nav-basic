#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
# ballEngineCheck.py - the calculator on a computer of its own (ballEngine, docs/spec/ballistics.md 7.6) against what
# the calculator's flows have the radio do: a new radio's profile (the description's defaults, worked out, nothing
# saved); a setting taken and stored, one the picker hasn't refused; the saved profiles' operations, their toasts and
# their records (a new one in the first free slot, its changes saved, renamed, loaded, deleted, 8 at most, none where
# there is none); an aim from the rangefinder and from the phone, a magnetic bearing left out; the weather sensor's
# reading in the solution while the profile takes it (a new radio's does), the typed weather otherwise; a sentence that
# comes again or doesn't check out dropped; its records read back in give the same state, saving nothing; input it
# can't read refused.
#
#   python3 ballEngineCheck.py ./ballEngine ./ballProfile
#   python3 ballEngineCheck.py "qemu-arm-static -cpu arm1176 out/ball-engine-armhf" ./ballProfile   (a build for the Pi)
import functools
import json
import shlex
import struct
import subprocess
import sys

problems = []


def need(ok, what):
    if not ok:
        problems.append(what)


def nmea(body):
    return "$%s*%02X" % (body, functools.reduce(lambda a, c: a ^ ord(c), body, 0))


class Engine:
    def __init__(self, exe):
        self.cmd = shlex.split(exe)
        self.seq = 0

    def run(self, lines, code=0):
        r = subprocess.run(self.cmd, input=("\n".join(lines) + "\n").encode(), capture_output=True, timeout=60)
        need(r.returncode == code, "ballEngine's exit %d, not %d: %s" % (r.returncode, code, r.stderr[-200:]))
        return json.loads(r.stdout) if code == 0 and r.returncode == 0 else None

    def sets(self, index, value):
        self.seq += 1
        return nmea("PTNBS,%d,%d,%d" % (self.seq, index, value))

    def op(self, op, slot, name=""):
        self.seq += 1
        return nmea("PTNBP,%d,%s,%d,%s" % (self.seq, op, slot, name))

    def aim(self, src, bearing, ref, incline, range_m):
        self.seq += 1
        return nmea("PTNBA,%d,%s,%s,%s,%s,%s" % (self.seq, src, bearing, ref, incline, range_m))


def record_values(hexrec):
    rec = bytes.fromhex(hexrec)
    if len(rec) < 2:
        return None
    return list(struct.unpack_from("<%dh" % rec[1], rec, 2))


def book_name(hexrec):
    rec = bytes.fromhex(hexrec)
    return rec[2:2 + rec[1]].decode("latin-1") if len(rec) >= 3 and rec[0] == 1 else None


def main(exe, profile_exe):
    desc = json.loads(subprocess.run([profile_exe], capture_output=True, check=True).stdout)
    key = {v["key"]: v["index"] for v in desc["values"]}
    defs = [v["def"] for v in desc["values"]]
    e = Engine(exe)
    every = 0x0F    # loaded, solved, the effect, the chart

    # A new radio: the defaults, worked out; nothing saved
    d = e.run([])
    st = d["state"]
    need(st["flags"] & every == every, "a new radio's state worked out: flags %d" % st["flags"])
    need(st["count"] == len(defs) and st["values"] == defs, "a new radio's values are the description's defaults")
    need(st["main"].count("\n") == 2 and len(d["rows"]) > 3, "a new radio's solution and chart")
    need(d["record"] == "" and d["book"] == [""] * 8 and d["said"] == [], "a new radio stores nothing: %r" %
         ((d["record"][:20], d["book"], d["said"]),))

    # A setting: taken, said and stored; one the picker hasn't, refused
    rng, cal = key["range"], key["cal"]
    d = e.run([e.sets(rng, 450), e.sets(cal, 999)])
    need(d["said"] == ["From the Pi: Range 450 m", "From the Pi: 1 not taken"], "the settings' toasts: %r" % d["said"])
    vals = record_values(d["record"])
    need(vals is not None and vals[rng] == 450 and vals[cal] == defs[cal], "the setting stored, the refused one not")
    need(d["state"]["values"][rng] == 450 and d["state"]["flags"] & every == every, "the state at the new range")

    # The saved profiles: a new one in the first free slot, its changes saved, renamed, loaded, deleted
    zero = key["zero"]
    d = e.run([e.op("S", 0, "Tikka 308"), e.sets(zero, 200), e.op("S", 1), e.op("R", 1, "Tikka T3x"),
               e.op("S", 0, "Ruger 223"), e.sets(zero, 50), e.op("L", 1), e.op("D", 2), e.op("D", 5), e.op("L", 6)])
    need(d["said"] == ["From the Pi: Saved Tikka 308", "From the Pi: Zero range 200 m", "From the Pi: Saved Tikka 308",
                       "From the Pi: Renamed Tikka T3x", "From the Pi: Saved Ruger 223", "From the Pi: Zero range 50 m",
                       "From the Pi: Loaded Tikka T3x", "From the Pi: Deleted Ruger 223", "From the Pi: No such profile",
                       "From the Pi: No such profile"], "the operations' toasts: %r" % d["said"])
    need([book_name(b) for b in d["book"]] == ["Tikka T3x"] + [None] * 7, "the records: %r" % d["book"])
    need(d["state"]["values"][key["profile"]] == 1 and d["state"]["values"][zero] == 200,
         "loaded: the profile in use and its zero range")
    book = d["book"]
    # ... 8 at most
    d = e.run(["book %d %s" % (i + 1, book[0]) for i in range(8)] + [e.op("S", 0, "Ninth")])
    need(d["said"] == ["From the Pi: 8 profiles at most: delete one first"], "the ninth: %r" % d["said"])

    # Aims: the rangefinder's range and angle; the phone's bearing and angle; a magnetic bearing left out (the
    # radio's navigation shows true north)
    d = e.run([e.aim("R", "", "T", "4.0", "63.2"), e.aim("P", "123.4", "T", "-2.5", ""),
               e.aim("P", "40.0", "M", "", "")])
    need(d["said"] == ["From the rangefinder: 63 m, +4\u00b0", "From the phone: 123\u00b0, -3\u00b0",
                       "From the phone: ; magnetic bearing left out"], "the aims' toasts: %r" % d["said"])
    v = d["state"]["values"]
    need((v[key["range"]], v[key["incl"]], v[key["bear"]]) == (63, -3, 123), "the aims' values")

    # The weather sensor's reading: shown, and in the solution while the profile takes it (a new radio's does); typed,
    # the profile's own figures
    wx = "weather 123 810 10090"
    d = e.run([wx])
    need(d["state"]["sensor"] == "12.3\u00b0 81% 1009hPa", "the sensor's reading: %r" % d["state"]["sensor"])
    far = e.sets(rng, 800)
    typed = e.run([far])["state"]["main"]
    need(e.run([wx, far])["state"]["main"] != e.run(["weather -100 300 7000", far])["state"]["main"],
         "the reading in the solution")
    d = e.run(["weather -100 300 7000", far, e.sets(key["wsrc"], 0)])
    need(d["said"][-1] == "From the Pi: Weather from Typed" and d["state"]["main"] == typed,
         "typed weather: the reading left out: %r" % d["said"])

    # Dropped: a sentence that comes again (the same sequence number), one that doesn't check out
    s = e.sets(rng, 300)
    d = e.run([s, s, "$PTNBS,99,%d,500*00" % rng])
    need(d["said"] == ["From the Pi: Range 300 m", "", ""], "dropped sentences: %r" % d["said"])

    # Its records read back in: the same state, nothing saved again
    d = e.run([wx, e.sets(rng, 375), e.op("S", 0, "Back in")])
    again = e.run([wx, "record " + d["record"]] + ["book %d %s" % (i + 1, b) for i, b in enumerate(d["book"]) if b])
    for s in (d, again):
        del s["state"]["serial"]        # (it counts the changes)
    need(again["record"] == d["record"] and again["book"] == d["book"] and again["state"] == d["state"] and
         again["rows"] == d["rows"], "its records read back in give the same state")

    # Input it can't read
    for bad in (["record 0g"], ["book 9 00"], ["weather 1"], ["fix 1 2"], ["hello"]):
        e.run(bad, code=2)

    for p in problems:
        print("ballEngineCheck:", p)
    if problems:
        sys.exit(1)
    print("ballEngineCheck: ok")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
