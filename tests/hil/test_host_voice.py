# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
"""A computer's recording sent on FM (docs/spec/host-voice.md, debuglink.md 3.34): the VOICE command on the radio
alone. Nothing transmits: STATUS, BEGIN's argument checks, and DATA, GO and CANCEL with no recording begun. A BEGIN
that the radio takes is cancelled before any GO, so the radio never keys.

Pass criteria: STATUS answers version 1, the 2 KB ring, 6000 samples a second and 110 s at most, and the channel's
state; BEGIN with no length or more than 110 s is BAD_ARG; DATA and GO with none begun are UNAVAILABLE; CANCEL is OK
whatever the state; a BEGIN taken (an FM amateur channel and a callsign) is cancelled, and STATUS then says stopped,
cancelled, with nothing played and the radio idle."""
import struct
import time

import pytest

from rfoundry_debug import DebugLinkError
import rfoundry_hil

VOICE = 0x2C
OP_STATUS, OP_BEGIN, OP_DATA, OP_GO, OP_CANCEL = range(5)
STOPPED, CANCELLED, WHY_NONE, WHY_BUSY = 5, 1, 0, 6


def voice(radio, op, payload=b""):
    try:
        _, reply = radio.link.request(VOICE, bytes([op]) + payload, busy_wait=0)
        return 0, reply
    except DebugLinkError as e:
        if e.status in (1, None):
            rfoundry_hil.skip("not_built", "firmware without the VOICE command (older than CONFIG_HOST_VOICE)")
        return e.status, e.data


def status(radio):
    st, d = voice(radio, OP_STATUS)
    if st == 4:
        rfoundry_hil.skip("not_built", "firmware without CONFIG_HOST_VOICE")
    assert st == 0 and len(d) >= 42, (st, d)
    (version, flags, state, why, deny, serial, wr, rd, total, played, silence, ring, rate, max_s, cwhy, cdeny, chz,
     tot, n) = struct.unpack_from("<BBBBBHIIIIIHHHBBIHB", d, 0)
    return {"version": version, "flags": flags, "state": state, "why": why, "serial": serial, "played": played,
            "ring": ring, "rate": rate, "max_s": max_s, "channel_why": cwhy, "channel_hz": chz, "call": d[42:42 + n]}


@pytest.mark.feature("host_voice")
def test_voice_status_and_checks(radio):
    s = status(radio)
    assert (s["version"], s["ring"], s["rate"], s["max_s"]) == (1, 2048, 6000, 110), s
    assert s["flags"] & 0x03 == 0, s            # nothing begun, nothing on the air
    assert voice(radio, OP_BEGIN, struct.pack("<I", 0))[0] == 2
    assert voice(radio, OP_BEGIN, struct.pack("<I", 110 * 3000 + 3))[0] == 2
    assert voice(radio, OP_BEGIN, b"\x01")[0] == 2
    assert voice(radio, OP_DATA, struct.pack("<I", 0) + b"\x00" * 8)[0] == 4
    assert voice(radio, OP_GO)[0] == 4
    assert voice(radio, OP_CANCEL)[0] == 0


@pytest.mark.feature("host_voice", optional=True,
                     owner="put the radio on an FM channel in an amateur band, with a callsign in Tools > APRS")
def test_voice_begin_cancelled_before_go(radio):
    s = status(radio)
    if s["channel_why"] not in (WHY_NONE, WHY_BUSY) or not s["call"]:
        rfoundry_hil.skip("state", "an FM amateur channel and a callsign (channel why %d)" % s["channel_why"])
    st, d = voice(radio, OP_BEGIN, struct.pack("<I", 3000))
    assert st == 0 and len(d) == 12, (st, d)
    ring, rate, rec_ms, air_ms = struct.unpack("<HHII", d)
    assert (ring, rate, rec_ms) == (2048, 6000, 1000) and air_ms > 1650, d
    assert voice(radio, OP_BEGIN, struct.pack("<I", 3000))[0] == 3      # one at a time
    assert voice(radio, OP_DATA, struct.pack("<I", 0) + bytes(59)) == (0, struct.pack("<II", 59, 0))
    assert voice(radio, OP_CANCEL)[0] == 0
    time.sleep(0.3)                             # the radio core's next polls end it
    s2 = status(radio)
    assert s2["serial"] == (s["serial"] + 1) & 0xFFFF, (s, s2)
    assert (s2["state"], s2["why"], s2["played"]) == (STOPPED, CANCELLED, 0), s2
    assert s2["flags"] & 0x03 == 0, s2
