# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
"""A time span of the track deleted over the debug link (docs/spec/debuglink.md 3.31 FORGET, docs/spec/navigate.md
4.1), on the radio alone. Nothing transmits, and nothing of the track is deleted: the span asked for is the first
minute of the year 2000, before any point a GPS receiver logs.

- test_nav_forget_nothing: how the deletes stand answers; the delete is taken, the housekeeping task goes through the
  track and counts it done within a minute, and the track's points and ends are as they were.
"""
import pytest

from rfoundry_debug import NAV_EPOCH
from rfoundry_hil import skip


@pytest.mark.feature("nav_forget")
def test_nav_forget_nothing(radio):
    if "NAV_FORGET" not in radio.features():
        skip("not_built", "firmware without CONFIG_NAV_FORGET")
    before = radio.link.nav_info()
    if "ready" not in before["flags"]:
        skip("not_built", "no navigation area in the radio's flash map")
    waiting, done = radio.link.nav_forget()
    assert waiting == 0, (waiting, done)
    assert radio.link.nav_forget_wait(NAV_EPOCH + 1, NAV_EPOCH + 61), "the delete wasn't done within a minute"
    waiting, after = radio.link.nav_forget()
    assert waiting == 0 and (after - done) & 0xFFFF == 1, (done, after)
    info = radio.link.nav_info()
    # The track may have grown by the points logged meanwhile: nothing went
    assert info["oldest"] == before["oldest"] and info["points"] >= before["points"], (before, info)
