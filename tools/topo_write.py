#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
"""Loading the map's height grids into a radio (docs/spec/navigate.md 9.5): the file tools/gen_topo.py makes, written
as the 4 KB blocks of the codeplug image it takes, over the fast codeplug protocol (tools/cps_fast.py,
docs/spec/cps-fast.md). The radio draws its contour lines from it (CONFIG_NAV_TOPO).

  topo_write.py north-island.topo [--port PORT]           write the file: only the blocks the radio doesn't hold already
  topo_write.py north-island.topo --check [--port PORT]   compare the radio's blocks with the file's, by CRC-32
  topo_write.py --erase [--port PORT]                     take a file off the radio (its header's block is erased)

The file goes at 0x90000 in the open-firmware flash image and may reach the image's end. That is where the layout has
its voice prompts and, from 0xB8000, the second area of its DMR ID database: a radio with the file keeps a database
that fits the first area (256 KB), and one that needs more is gone when the file is written. --erase gives the room
back.

One direct session, in the order a DMR ID database is written in: the block with the header first, its header erased
(from here the radio has no file), then the others, the header's block last. A session cut short leaves no file, never
part of one: run it again. The file stays through firmware updates.

Transport as cps_fast.py: --port (the radio's USB serial port), $RFOUNDRY_PORT, or the only 1FC9:0094 device.
"""
import argparse
import os
import struct
import sys
import time
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

BLOCK = 4096
BLANK = b"\xff" * BLOCK
MAGIC = b"TNTP"
VERSION = 1
HEADER = 64
IMAGE_AT = 0x90000              # the file's place in the flash image (TOPO_IMAGE_AT, core/navigate/topo.h)
MARK = b"TNTP still here."      # between two of the file's blocks, where the header says (TOPO_MARK)


class TopoError(Exception):
    pass


def crc32(b):
    return zlib.crc32(b) & 0xFFFFFFFF


def check_file(data):
    """The header's fields of a file that is whole: its length and both its sums. Raises TopoError"""
    if len(data) < HEADER or data[:4] != MAGIC:
        raise TopoError("not a height grid file (no TNTP header)")
    if data[4] != VERSION:
        raise TopoError(f"version {data[4]}: this tool writes version {VERSION}")
    length, total, mark, tables, head = struct.unpack_from("<IIIII", data, 24)
    if length != len(data):
        raise TopoError(f"the header says {length} bytes, the file has {len(data)}: cut short?")
    zeroed = bytearray(data)
    zeroed[28:32] = bytes(4)
    if crc32(zeroed) != total:
        raise TopoError("the file's CRC-32 doesn't match: damaged")
    sheets = data[20] * data[21]
    zeroed[40:44] = bytes(4)
    if crc32(zeroed[:HEADER + 4 * sheets]) != head:
        raise TopoError("the header's CRC-32 doesn't match: damaged")
    if mark and data[mark:mark + len(MARK)] != MARK:
        raise TopoError("the mark isn't where the header says")
    return {"length": length, "mark": mark, "cell_m": struct.unpack_from("<H", data, 6)[0], "step_m": data[5],
            "sheets": sheets}


def blocks_of(data, start):
    """{block address: 4096 bytes} for a file at image address start, the last block filled with 0xFF"""
    if start % BLOCK:
        raise TopoError(f"the file's place {start:#x} is not on a block")
    out = {}
    for off in range(0, len(data), BLOCK):
        b = data[off:off + BLOCK]
        out[start + off] = bytes(b) + b"\xff" * (BLOCK - len(b))
    return out


def place(link):
    """Where the file goes on this radio and how much room it has there: (image address, bytes)"""
    info = link.info()
    start = info["flash_start"] + IMAGE_AT
    if info["end"] <= start:
        raise TopoError("this radio's flash image has no room for height grids")
    return start, info["end"] - start


def differ(link, blocks):
    """Addresses of the blocks whose CRC-32 on the radio isn't the block's"""
    sums = link.sums(sorted(blocks))
    return [a for a in sorted(blocks) if crc32(blocks[a]) != sums[a][0]]


def _begin(link):
    import cps_fast
    try:
        link.begin(cps_fast.MODE_DIRECT)
    except cps_fast.FastError as e:
        if e.reason != 6:
            raise
        link.abort()                    # a session left open (a run stopped mid-write): end it, then begin
        link.begin(cps_fast.MODE_DIRECT)


def put(link, blocks, start, progress=None):
    """Write the blocks that differ from the radio's, the header's block first with its header erased and last as it
    is. Returns how many were written (0: the radio held the file already)"""
    import cps_fast
    changed = differ(link, blocks)
    if not changed:
        return 0
    erased = b"\xff" * HEADER + blocks[start][HEADER:]
    rest = [a for a in changed if a != start]
    _begin(link)
    try:
        link.write_block(start, erased)
        for k, a in enumerate(rest):
            link.write_block(a, blocks[a])
            if progress:
                progress(k + 1, len(rest) + 1)
        link.write_block(start, blocks[start])
        if progress:
            progress(len(rest) + 1, len(rest) + 1)
    except cps_fast.FastError:
        link.abort()
        raise
    link.commit()
    return len(rest) + 1


def erase(link, start):
    """Take a file off the radio: the header's block blank, so the radio finds no file (the rest is only bytes then).
    Returns True when there was a header to erase"""
    import cps_fast
    if link.read_block(start)[:4] != MAGIC:
        return False
    _begin(link)
    try:
        link.write_block(start, BLANK)
    except cps_fast.FastError:
        link.abort()
        raise
    link.commit()
    return True


def iddb_line(link):
    """What the radio's DMR ID database is now, as a sentence's end; None where the radio can't say"""
    import cps_fast
    try:
        v = link.iddb()
    except (cps_fast.FastError, KeyError, IndexError, struct.error):
        return None
    return f"format {v['format']}, {v['records']} records" if v.get("format") and v.get("records") else "none"


def bar(done, total):
    w = 40
    k = done * w // total
    print(f"\r  [{'#' * k}{'.' * (w - k)}] {done}/{total} blocks", end="" if done < total else "\n", flush=True)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file", nargs="?", help="the height grid file (tools/gen_topo.py makes it)")
    ap.add_argument("--port")
    ap.add_argument("--exec", dest="exec_cmd", help="command speaking the protocol on stdin / stdout (tests)")
    ap.add_argument("--check", action="store_true", help="compare only: write nothing")
    ap.add_argument("--erase", action="store_true", help="take a file off the radio")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args(argv)
    if a.erase == bool(a.file) or (a.erase and a.check):
        ap.error("give a file to write (or to --check), or --erase")
    import cps_client
    import cps_fast
    data = None
    if a.file:
        try:
            with open(a.file, "rb") as f:
                data = f.read()
            check_file(data)
        except (OSError, TopoError) as e:
            print(f"error: {a.file}: {e}", file=sys.stderr)
            return 2
    try:
        link = cps_fast.open_link(a.port, a.exec_cmd)
    except (cps_fast.FastError, cps_client.CpsError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    try:
        start, room = place(link)
        if a.erase:
            was = iddb_line(link)
            if not erase(link, start):
                print("the radio holds no height grids: nothing erased")
                return 0
            now = iddb_line(link)
            print("erased the height grids' header: the radio holds none now" +
                  (f"; its DMR ID database: {now}" if now is not None and now != was else ""))
            return 0
        if len(data) > room:
            raise TopoError(f"{len(data)} bytes, and the radio has room for {room}")
        blocks = blocks_of(data, start)
        if a.check:
            bad = differ(link, blocks)
            print(f"{a.file}: the radio holds it, all {len(blocks)} blocks" if not bad else
                  f"{a.file}: {len(bad)} of {len(blocks)} blocks differ on the radio")
            return 0 if not bad else 1
        before = iddb_line(link)
        t0 = time.monotonic()
        if not a.quiet:
            print(f"{a.file}: {len(data)} bytes, {len(blocks)} blocks, to image {start:#x} (room for {room} bytes)")
        n = put(link, blocks, start, None if a.quiet else bar)
        bad = differ(link, blocks)
        if bad:
            raise TopoError(f"{len(bad)} block(s) differ on the radio after the write: run it again")
        print(f"wrote {n} block(s) in {time.monotonic() - t0:.0f} s; the radio holds the file, read back by CRC-32"
              if n else "the radio held the file already: nothing written")
        after = iddb_line(link)
        if before is not None and after is not None and before != after:
            print(f"note: the radio's DMR ID database was {before}, and is now {after}: the height grids are where its "
                  "second area was. One that fits 256 KB (about 17,000 callsigns) can be written beside them")
    except (cps_fast.FastError, TopoError) as e:
        print(f"\nerror: {e}", file=sys.stderr)
        return 1
    finally:
        link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
