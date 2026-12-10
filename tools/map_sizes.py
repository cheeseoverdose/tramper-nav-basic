#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
"""What each source file puts in the image, from a GNU ld map (the build's -Wl,-Map=<target>.map).

Sums the input sections the link kept, per object file, in the output sections the image carries: those whose
address or load address is in a memory region without write access (the map's Memory Configuration: the program
flash), so code, read-only data and the initial values of initialized data, not RAM's buffers. Prints "bytes path" a
line, largest first, then the same summed per directory. Paths are as the map gives them, less a leading build
directory (--strip).

    tools/map_sizes.py build/dm32/rfoundry_dm32.map
    tools/map_sizes.py --strip build/ci/dm32-default/ build/ci/dm32-default/rfoundry_dm32.map
"""
import argparse
import collections
import os
import re
import sys

REGION = re.compile(r'^(\S+)\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)\s*(\S*)\s*$')
OUT_SEC = re.compile(r'^(\S+)(?:\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)(?:\s+load address 0x([0-9a-fA-F]+))?)?')
OUT_REST = re.compile(r'^\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)(?:\s+load address 0x([0-9a-fA-F]+))?\s*$')
IN_SEC = re.compile(r'^ (\S+)\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)\s+(\S.*)$')
IN_NAME = re.compile(r'^ (\S+)$')
IN_REST = re.compile(r'^\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)\s+(\S.*)$')


def sizes(path, strip):
	per = collections.Counter()
	rom = []		# the read-only regions: (start, end)
	keep = False		# the output section is in the image
	out_name = None		# an output section whose address is on the next line
	pending = None
	stage = 0		# 0 before the memory configuration, 1 in it, 2 in the memory map
	with open(path, errors='replace') as f:
		for line in f:
			line = line.rstrip('\n')
			if stage < 2:
				if line.startswith('Memory Configuration'):
					stage = 1
				elif line.startswith('Linker script and memory map'):
					stage = 2
				elif stage == 1:
					m = REGION.match(line)
					if m and m.group(1) != 'Name' and 'w' not in m.group(4).lower():
						o, n = int(m.group(2), 16), int(m.group(3), 16)
						if m.group(1) != '*default*':
							rom.append((o, o + n))
				continue
			in_rom = lambda a: a is not None and any(lo <= a < hi for lo, hi in rom)
			if not line.strip():
				pending = None
				continue
			if line[0] not in ' \t':
				m = OUT_SEC.match(line)
				pending = None
				out_name = None
				if m is None:
					keep = False
				elif m.group(2) is None:
					out_name = m.group(1)	# its address on the next line
					keep = False
				else:
					vma = int(m.group(2), 16)
					lma = int(m.group(4), 16) if m.group(4) else None
					keep = in_rom(vma) or in_rom(lma)
				continue
			if out_name is not None:
				m = OUT_REST.match(line)
				if m:
					vma = int(m.group(1), 16)
					lma = int(m.group(3), 16) if m.group(3) else None
					keep = in_rom(vma) or in_rom(lma)
					out_name = None
					continue
				out_name = None
			name = size = obj = None
			m = IN_SEC.match(line)
			if m:
				name, size, obj = m.group(1), int(m.group(3), 16), m.group(4)
			elif pending is not None:
				m = IN_REST.match(line)
				if m:
					name, size, obj = pending, int(m.group(2), 16), m.group(3)
				pending = None
			else:
				m = IN_NAME.match(line)
				if m and not m.group(1).startswith('*'):
					pending = m.group(1)
				continue
			if name is None or size == 0 or name.startswith('*') or not keep:
				continue
			obj = obj.strip()
			if strip and obj.startswith(strip):
				obj = obj[len(strip):]
			per[obj] += size
	return per


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument('map')
	ap.add_argument('--strip', default='', help='a build directory to take off the front of the paths')
	ap.add_argument('--top', type=int, default=0, help='only the largest N files (0: all)')
	a = ap.parse_args()
	per = sizes(a.map, a.strip)
	if not per:
		sys.exit('map_sizes: no input sections in a read-only region in %s' % a.map)
	total = sum(per.values())
	print('# %d bytes in %d files' % (total, len(per)))
	for obj, n in per.most_common(a.top or None):
		print('%7d %s' % (n, obj))
	dirs = collections.Counter()
	for obj, n in per.items():
		d = os.path.dirname(obj.split('(')[0]) or '.'
		dirs[d] += n
	print('# by directory')
	for d, n in dirs.most_common():
		print('%7d %s/' % (n, d))


if __name__ == '__main__':
	main()
