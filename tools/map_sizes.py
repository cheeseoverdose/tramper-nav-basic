#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
"""What each source file puts in the image, from a GNU ld map (the build's -Wl,-Map=<target>.map).

Sums the input sections the link kept, per object file: code, read-only data and initialized data (which the image
carries too), not .bss or the debug sections. Prints "bytes path" a line, largest first, then the same summed per
directory. Paths are as the map gives them, less a leading build directory (--strip).

    tools/map_sizes.py build/dm32/rfoundry_dm32.map
    tools/map_sizes.py --strip build/ci/dm32-default/ build/ci/dm32-default/rfoundry_dm32.map
"""
import argparse
import collections
import os
import re
import sys

NOBITS = re.compile(r'^\.(bss|tbss|noinit|stack|heap)|^COMMON$')
NOT_IMAGE = re.compile(r'^\.(debug|comment|note|stab|gnu_debug|csky\.attributes|ARM\.attributes)|^/DISCARD/$')
OUT_SEC = re.compile(r'^(\S+)(?:\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+))?')
IN_SEC = re.compile(r'^ (\S+)\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)\s+(\S.*)$')
IN_NAME = re.compile(r'^ (\S+)$')
IN_REST = re.compile(r'^\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)\s+(\S.*)$')


def sizes(path, strip):
	per = collections.Counter()
	out = None
	pending = None
	started = False
	with open(path, errors='replace') as f:
		for line in f:
			line = line.rstrip('\n')
			if not started:
				started = line.startswith('Linker script and memory map')
				continue
			if not line.strip():
				pending = None
				continue
			if line[0] not in ' \t':
				m = OUT_SEC.match(line)
				out = m.group(1) if m else None
				pending = None
				continue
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
			if name is None or size == 0 or name.startswith('*') or out is None:
				continue
			if NOBITS.search(out) or NOT_IMAGE.search(out):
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
		sys.exit('map_sizes: no input sections found in %s' % a.map)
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
