#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
"""tools/topo_write.py against cpsSimTopo (the fast codeplug protocol on a simulated flash, in a build that draws
contour lines): a height grid file written where the radio's reader looks for it, block for block; only the changed
blocks the second time; a session cut short leaves no header; --check, --erase; files that aren't whole refused; and
the DMR ID database beside the file, as the radio then counts it. Run by `make -C tests/host`."""
import os
import shlex
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools"))
import cps_fast  # noqa: E402
import iddb_write  # noqa: E402
import topo_write  # noqa: E402

FILE = os.path.join(HERE, "..", "data", "topo", "whakapapa.topo")
FLASH_START = 0x20000           # cpsSim's flash image in its flash (and on the wire)
JOURNAL = (0x19000, 0x1B000)    # ... and its journal: every direct write goes through it
AT = FLASH_START + topo_write.IMAGE_AT
failures = 0


def check(cond, what):
    global failures
    if not cond:
        print(f"FAIL {what}")
        failures += 1


class Cut(Exception):
    pass


def main():
    sim = os.path.join(HERE, "cpsSimTopo")
    tool = os.path.join(HERE, "topoTool")
    with open(FILE, "rb") as f:
        data = f.read()
    head = topo_write.check_file(data)
    check(head["length"] == len(data) and head["cell_m"] == 160 and head["step_m"] == 1 and head["sheets"] == 2,
          f"the test file's header {head}")
    n_blocks = (len(data) + 4095) // 4096
    with tempfile.TemporaryDirectory(prefix="rfoundry topo ") as d:
        dump = os.path.join(d, "flash.bin")
        subprocess.run([sim, "--populate", "--dump", dump], stdin=subprocess.DEVNULL, check=True)
        cmd = f"{shlex.quote(sim)} --image {shlex.quote(dump)} --dump {shlex.quote(dump)}"

        def flash():
            with open(dump, "rb") as f:
                return f.read()

        def run(*args):
            return subprocess.run([sys.executable, "-B", os.path.join(HERE, "..", "..", "tools", "topo_write.py"),
                                   "--exec", cmd, *args], capture_output=True, text=True)

        # Nothing there yet: --check says so, --erase has nothing to do
        r = run(FILE, "--check")
        check(r.returncode == 1 and f"{n_blocks} of {n_blocks} blocks differ" in r.stdout, f"check before: {r.stdout}{r.stderr}")
        r = run("--erase")
        check(r.returncode == 0 and "nothing erased" in r.stdout, f"erase with none: {r.stdout}{r.stderr}")

        # The write: every block, the file where the radio's reader looks for it, the bytes after it untouched
        before = flash()
        r = run(FILE, "--quiet")
        check(r.returncode == 0 and f"wrote {n_blocks} block(s)" in r.stdout, f"write: {r.stdout}{r.stderr}")
        fl = flash()
        check(fl[AT:AT + len(data)] == data, "the file is at the flash image + 0x90000")
        end = AT + n_blocks * 4096
        check(fl[AT + len(data):end] == b"\xff" * (end - AT - len(data)), "its last block is filled with 0xFF")
        check(fl[:JOURNAL[0]] == before[:JOURNAL[0]] and fl[JOURNAL[1]:AT] == before[JOURNAL[1]:AT] and fl[end:] == before[end:],
              "nothing else in the flash changed (but the journal)")
        # ... and the radio's own reader reads every tile of what the flash holds there
        out = os.path.join(d, "back.bin")
        with open(out, "wb") as f:
            f.write(fl[AT:AT + len(data)])
        r = subprocess.run([tool, "check", out], capture_output=True, text=True)
        check(r.returncode == 0 and "300 base tiles and 32 fine tiles" in r.stdout, f"topoTool check: {r.stdout}{r.stderr}")
        r = run(FILE, "--check")
        check(r.returncode == 0 and "the radio holds it" in r.stdout, f"check after: {r.stdout}{r.stderr}")

        # Again: nothing to write. One block changed in the file: the header's block and that one
        r = run(FILE)
        check(r.returncode == 0 and "nothing written" in r.stdout, f"second write: {r.stdout}{r.stderr}")
        link = cps_fast.open_link(exec_cmd=cmd)
        blocks = topo_write.blocks_of(data, AT)
        other = dict(blocks)
        other[AT + 3 * 4096] = bytes(4096)
        check(topo_write.put(link, other, AT) == 2, "one changed block: it and the header's are written")
        check(topo_write.differ(link, blocks) == [AT + 3 * 4096], "the changed block differs from the file's")
        check(topo_write.put(link, blocks, AT) == 2 and not topo_write.differ(link, blocks), "the file put back")

        # A session cut short after the first blocks: no header on the radio, so no file; the next run finishes it
        real = link.write_block
        count = [0]

        def cut_after_three(addr, block, tries=3):
            count[0] += 1
            if count[0] > 3:
                raise Cut()
            return real(addr, block, tries)

        link.write_block = cut_after_three
        blank = {a: topo_write.BLANK for a in blocks}
        link.write_block = real
        check(topo_write.put(link, blank, AT) == n_blocks, "the file's blocks blanked")
        link.write_block = cut_after_three
        try:
            topo_write.put(link, blocks, AT)
            check(False, "the cut write should not finish")
        except Cut:
            pass
        link.write_block = real
        link.abort()
        check(link.read_block(AT)[:topo_write.HEADER] == b"\xff" * topo_write.HEADER, "cut short: the header is still erased")
        check(link.read_block(AT)[topo_write.HEADER:] == blocks[AT][topo_write.HEADER:], "... its block's other bytes written")
        check(topo_write.put(link, blocks, AT) == n_blocks - 2 and not topo_write.differ(link, blocks),
              "the next run writes what was left and the header")

        # The DMR ID database beside the file. One that needs its second area is none while the file is there (the
        # radio gives that area to the file), and whole again once the file is erased; one that fits the first
        # area stays beside the file
        small = iddb_write.encode_n(iddb_write.synthetic_records(600))
        large = iddb_write.encode_n(iddb_write.synthetic_records(20000))
        check(max(large) >= FLASH_START + 0xB8000 and max(small) < FLASH_START + 0x70000, "the databases' areas")
        iddb_write.put(link, large)
        check(link.iddb()["records"] == 0, f"a large database beside the file is none: {link.iddb()}")
        check(not topo_write.differ(link, blocks), "(this small file ends before the database's second area)")
        link.close()
        r = run("--erase")
        fl2 = flash()
        check(r.returncode == 0 and "erased" in r.stdout and "its DMR ID database: format N, 20000 records" in r.stdout,
              f"erase: {r.stdout}{r.stderr}")
        check(fl2[AT:AT + 4096] == b"\xff" * 4096 and fl2[AT + 4096:AT + len(data)] == data[4096:],
              "erase blanks the header's block alone")
        r = run(FILE, "--quiet")
        check(r.returncode == 0 and "wrote 1 block(s)" in r.stdout and
              "note: the radio's DMR ID database was format N, 20000 records, and is now none" in r.stdout,
              f"the file back beside a large database: {r.stdout}{r.stderr}")
        link = cps_fast.open_link(exec_cmd=cmd)
        iddb_write.put(link, small)
        check(link.iddb()["records"] == 600 and not topo_write.differ(link, blocks), "a small database beside the file")
        link.close()
        fl2 = flash()

        # Files that aren't whole are refused before anything is sent
        for name, bad in (("cut", data[:-100]), ("flipped", data[:5000] + bytes([data[5000] ^ 1]) + data[5001:]),
                          ("other", b"IdN" + data[3:]), ("header", data[:9] + bytes([data[9] ^ 1]) + data[10:])):
            p = os.path.join(d, name + ".bin")
            with open(p, "wb") as f:
                f.write(bad)
            r = run(p)
            check(r.returncode == 2 and "error" in r.stderr, f"a {name} file is refused: {r.stdout}{r.stderr}")
        check(flash() == fl2, "a refused file writes nothing")
    print(f"# {'FAILED' if failures else 'PASSED'} topoWriteClientTest: {failures} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
