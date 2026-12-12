#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
"""Builds the height grids the navigation map draws its contour lines from (docs/spec/navigate.md 9): the North
Island of New Zealand on the NZTM2000 grid as the file the radio keeps in its data flash (tools/topo_write.py puts it
there). Two grids, heights in whole meters:

  base   a height every 160 m, everywhere
  fine   a height every 32 m, in tiles of 800 m, kept where a tile comes within --radius of a point of --near (the
         map's tracks and huts): the detail where people walk

The file's code keeps a height exactly on gentle ground and to within 4 m on the steepest (navigate.md 9.3).

The heights are LINZ's New Zealand Contour-Interpolated 8 m DEM (Toitu Te Whenua Land Information New Zealand, CC BY
4.0), which LINZ made from the Topo50 maps' 20 m contours. It is published as one GeoTIFF a Topo50 sheet (24 km by
36 km, 3000 by 4500 heights), with reduced copies inside each file. The fine grid is each sheet's 32 m copy; a base
height is the mean of 5 by 5 of those, so a sheet is 10 by 15 blocks of 2.4 km and both grids' lines fall on the
sheets' edges. Sea, and a sheet LINZ has none for, is height 0.

  gen_topo.py --out north-island.topo [--near near.csv] [--radius 2000] [--work DIR] [--tool tests/host/topoTool]
              [--sheets BJ34,BH34,...]

The fine grid is kept near the built-in basemap's tracks and huts ("topoTool near" lists them: a point every 100 m
along each track, and each hut), or near the points of --near, a text file of "latitude,longitude" lines (degrees;
lines that start with # are notes). --work keeps each sheet's heights between runs (a fetch is about a second a
sheet, 192 sheets).
--sheets makes a file of a few sheets (tests/data/topo); their edges are then filled from the sheets beside them.
The packing itself is tests/host/topoTool (make -C tests/host topoTool), the same encoder topoTest checks against the
radio's decoder; its "check" then reads every tile of the file back with that decoder.

Needs rasterio and numpy, and the network (LINZ's public bucket, no account).
"""
import argparse
import json
import os
import subprocess
import sys
import urllib.request

BUCKET = 'https://nz-elevation.s3.ap-southeast-2.amazonaws.com/new-zealand/new-zealand-contour/dem_8m/2193/'
ROWS = 'ABCDEFGHJKLMNPQRSTUVWXYZ'	# the Topo50 sheets' row letters (no I, no O)
SHEET_E, SHEET_N = 24000, 36000		# a sheet, meters
FINE, RATIO, STEP = 32, 5, 1		# a fine square's side, fine squares in a base one, a height step: meters
BASE = FINE * RATIO
BLOCK_SQ, SUB = 15, 3			# base squares along a block, fine tiles along it (core/navigate/topo_code.h)
TILE_SQ = BLOCK_SQ * RATIO // SUB	# fine squares along a fine tile
BX, BY = SHEET_E // (BASE * BLOCK_SQ), SHEET_N // (BASE * BLOCK_SQ)	# a sheet in blocks
FW, FH = SHEET_E // FINE, SHEET_N // FINE	# ... and in fine cells
HEIGHT_MAX = 4095			# the file's samples (TOPO_MAX)
GRID_NZTM2000 = 1			# the file's grid (TOPO_GRID_NZTM2000): the sheets are on it
# The first base sample is the middle of the sheet's first 5 by 5 fine cells: fine cell 2, 2
FIRST = RATIO // 2


def row_index(code):
	return ROWS.index(code[0]) * 24 + ROWS.index(code[1])


def sheet_bounds(name):
	"""a Topo50 sheet's west and north edges on the NZTM2000 grid: BJ34's are 1,804,000 E and 5,658,000 N"""
	west = 1804000 + (int(name[2:]) - 34) * SHEET_E
	north = 5658000 - (row_index(name[:2]) - row_index('BJ')) * SHEET_N
	return west, north


def sheet_name(west, north):
	"""the sheet with those edges (sheet_bounds the other way)"""
	i = row_index('BJ') + (5658000 - north) // SHEET_N
	return '%s%s%02d' % (ROWS[i // 24], ROWS[i % 24], 34 + (west - 1804000) // SHEET_E)


def north_island(name):
	"""the North Island's sheets: east of 1,660,000 E, and north of 5,514,000 N or east of 1,732,000 E (the rest of
	that band is the top of the South Island)"""
	west, north = sheet_bounds(name)
	return west >= 1660000 and (north - SHEET_N >= 5514000 or west >= 1732000)


def sheet_names():
	with urllib.request.urlopen(BUCKET + 'collection.json', timeout=60) as r:
		coll = json.load(r)
	return sorted(l['href'][2:-5] for l in coll['links'] if l.get('rel') == 'item')


def fetch(name, work):
	"""a sheet's FH by FW heights in meters (float32; sea 0), from its file in the work folder or from LINZ"""
	import numpy as np
	path = os.path.join(work, name + '.npy')
	if os.path.exists(path):
		return np.load(path)
	import rasterio
	from rasterio.enums import Resampling
	with rasterio.Env(GDAL_DISABLE_READDIR_ON_OPEN='EMPTY_DIR', CPL_VSIL_CURL_ALLOWED_EXTENSIONS='.tif,.tiff',
			  GDAL_HTTP_MAX_RETRY='6', GDAL_HTTP_RETRY_DELAY='3', AWS_NO_SIGN_REQUEST='YES'):
		with rasterio.open(BUCKET + name + '.tiff') as src:
			if (src.width, src.height) != (3000, 4500) or tuple(round(v) for v in src.bounds[:2]) != (
					sheet_bounds(name)[0], sheet_bounds(name)[1] - SHEET_N):
				raise SystemExit('%s: not the sheet its name says (%s, %d x %d)' % (name, src.bounds, src.width, src.height))
			a = src.read(1, out_shape=(FH, FW), resampling=Resampling.average)
	a = np.where((a < -100) | ~np.isfinite(a), 0.0, a).astype(np.float32)
	np.save(path, a)
	return a


def steps(a):
	import numpy as np
	return np.clip(np.floor(a / STEP), 0, HEIGHT_MAX).astype('<u2')


def near_mask(text, radius, west, north, across, down):
	"""which fine tiles to keep: a byte a tile over the whole grid, 1 where the tile comes within radius of a point
	of text ("latitude,longitude" lines)"""
	import numpy as np
	from rasterio.warp import transform
	pts = [l.split(',') for l in (l.strip() for l in text.splitlines()) if l and not l.startswith('#')]
	if not pts:
		raise SystemExit('no points to keep the fine grid near')
	x, y = transform('EPSG:4326', 'EPSG:2193', [float(p[1]) for p in pts], [float(p[0]) for p in pts])
	tile = FINE * TILE_SQ
	# the tiles start at the first base sample, FIRST fine cells and half a cell in from the grid's corner
	x0, y0 = west + FINE * FIRST + FINE / 2, north - FINE * FIRST - FINE / 2
	w, h = across * BX * SUB, down * BY * SUB
	keep = np.zeros((h, w), dtype=np.uint8)
	reach = int(radius // tile) + 1
	x, y = np.array(x), np.array(y)
	col, row = np.floor((x - x0) / tile).astype(int), np.floor((y0 - y) / tile).astype(int)
	for dr in range(-reach, reach + 1):
		for dc in range(-reach, reach + 1):
			r, c = row + dr, col + dc
			# the nearest point of that tile to each point
			nx = np.clip(x, x0 + c * tile, x0 + (c + 1) * tile)
			ny = np.clip(y, y0 - (r + 1) * tile, y0 - r * tile)
			ok = ((nx - x) ** 2 + (ny - y) ** 2 <= radius * radius) & (r >= 0) & (r < h) & (c >= 0) & (c < w)
			keep[r[ok], c[ok]] = 1
	return keep


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument('--out', required=True, help='the file to write')
	ap.add_argument('--near', help='"latitude,longitude" lines: the fine grid is kept near these points (default: the '
			'built-in basemap\'s tracks and huts, which topoTool lists)')
	ap.add_argument('--radius', type=float, default=2000, help='... within this many meters of one (default 2000)')
	ap.add_argument('--work', default='build/topo', help='a folder for the sheets\' heights (default build/topo)')
	ap.add_argument('--tool', default=os.path.join(os.path.dirname(__file__), '..', 'tests', 'host', 'topoTool'),
			help='topoTool (default tests/host/topoTool)')
	ap.add_argument('--sheets', help='only these sheets, comma separated (default: the North Island\'s)')
	args = ap.parse_args()
	import numpy as np
	os.makedirs(args.work, exist_ok=True)
	names = args.sheets.split(',') if args.sheets else [n for n in sheet_names() if north_island(n)]
	if not names:
		raise SystemExit('no sheets')
	west = min(sheet_bounds(n)[0] for n in names)
	north = max(sheet_bounds(n)[1] for n in names)
	across = (max(sheet_bounds(n)[0] for n in names) - west) // SHEET_E + 1
	down = (north - min(sheet_bounds(n)[1] for n in names)) // SHEET_N + 1
	at = {((sheet_bounds(n)[0] - west) // SHEET_E, (north - sheet_bounds(n)[1]) // SHEET_N): n for n in names}
	if args.near:
		with open(args.near) as f:
			near = f.read()
	else:
		near = subprocess.run([args.tool, 'near'], capture_output=True, text=True, check=True).stdout
	keep = near_mask(near, args.radius, west, north, across, down)

	def heights(col, row):
		"""a sheet's heights: one of the file's, or a neighbor's for its edge (where --sheets left it out, LINZ's if
		it has one; with all the island's sheets, what isn't one is sea)"""
		n = at.get((col, row))
		if n is None and args.sheets:
			n = sheet_name(west + col * SHEET_E, north - row * SHEET_N)
			try:
				return fetch(n, args.work)
			except Exception:	# no such sheet: sea
				return None
		return fetch(n, args.work) if n is not None else None

	lines, made, land_m2, fine_m2 = [], [], 0, 0
	for i, ((col, row), n) in enumerate(sorted(at.items())):
		# The sheet's fine cells from FIRST on, with those of the sheets east and south of it as far as the last
		# tiles reach: FIRST cells and the row and column the next sheet's tiles start with (sea where no sheet is)
		a = np.zeros((FH + FIRST + 1, FW + FIRST + 1), dtype=np.float32)
		for dr, dc in ((0, 0), (0, 1), (1, 0), (1, 1)):
			h = heights(col + dc, row + dr)
			if h is not None:
				part = h[:FIRST + 1 if dr else FH, :FIRST + 1 if dc else FW]
				a[dr * FH:dr * FH + part.shape[0], dc * FW:dc * FW + part.shape[1]] = part
		fine = steps(a[FIRST:, FIRST:])
		# A base sample: the mean of the 5 by 5 fine cells round it, which start FIRST cells before it
		b = np.zeros((BY * BLOCK_SQ + 1, BX * BLOCK_SQ + 1), dtype=np.float32)
		whole = a[:FH, :FW].reshape(FH // RATIO, RATIO, FW // RATIO, RATIO).mean(axis=(1, 3))
		b[:-1, :-1] = whole
		for dr, dc in ((0, 1), (1, 0), (1, 1)):
			h = heights(col + dc, row + dr)
			if h is not None:
				m = h[:RATIO if dr else FH, :RATIO if dc else FW]
				m = m.reshape(m.shape[0] // RATIO, RATIO, m.shape[1] // RATIO, RATIO).mean(axis=(1, 3))
				b[-1 if dr else slice(0, -1), -1 if dc else slice(0, -1)] = m[0, 0] if dr and dc else m[0] if dr else m[:, 0]
		k = keep[row * BY * SUB:(row + 1) * BY * SUB, col * BX * SUB:(col + 1) * BX * SUB]
		paths = [os.path.join(args.work, n + ext) for ext in ('.base', '.fine', '.keep')]
		steps(b).tofile(paths[0])
		fine.tofile(paths[1])
		np.ascontiguousarray(k).tofile(paths[2])
		made += paths
		lines.append('%d %d %s %s %s' % (col, row, *paths))
		land_m2 += int((a[:FH, :FW] > 0).sum()) * FINE * FINE
		tiles_land = (a[:FH, :FW] > 0).reshape(BY * SUB, TILE_SQ, BX * SUB, TILE_SQ).any(axis=(1, 3))
		fine_m2 += int((tiles_land & (k != 0)).sum()) * (FINE * TILE_SQ) ** 2
		if i % 20 == 19 or i + 1 == len(at):
			print('%d of %d sheets' % (i + 1, len(at)), flush=True)
	# The first base sample: FIRST fine cells and half a cell in from the grid's north-west corner
	cmd = [args.tool, 'pack', args.out, str(GRID_NZTM2000), str(west + FINE * FIRST + FINE // 2), str(north - FINE * FIRST - FINE // 2),
	       str(BASE), str(STEP), str(BX), str(BY), str(across), str(down)]
	r = subprocess.run(cmd, input='\n'.join(lines) + '\n', text=True)
	for p in made:
		os.remove(p)
	if r.returncode != 0:
		raise SystemExit('topoTool failed')
	size = os.path.getsize(args.out)
	print('%d sheets, %d x %d; %.0f km2 of land, the fine grid over %.0f km2 of tiles (within %.0f m); %d bytes' % (
		len(names), across, down, land_m2 / 1e6, fine_m2 / 1e6, args.radius, size))
	subprocess.run([args.tool, 'info', args.out])
	# ... and every tile read back with the radio's own reader
	return subprocess.run([args.tool, 'check', args.out]).returncode


if __name__ == '__main__':
	sys.exit(main())
