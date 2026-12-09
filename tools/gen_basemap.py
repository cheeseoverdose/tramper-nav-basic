#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
"""Builds the navigation map's built-in basemap (docs/spec/navigate.md 7): a small overview map of one region
(the North Island of New Zealand) that the firmware carries in its program flash.

Layers, each from public data:

  coast, lakes, rivers, roads, towns    Natural Earth 10 m (public domain): ne_10m_land, ne_10m_lakes,
                                        ne_10m_rivers_lake_centerlines, ne_10m_roads, ne_10m_populated_places_simple
  height bands                          a digital elevation model (LINZ's national DEM, CC BY 4.0) as a GeoTIFF in
                                        degrees (EPSG:4326)
  the coast, closer                     that DEM's land as a mask (1 land, 0 sea) in degrees: when given, the coast is
                                        drawn round it rather than taken from Natural Earth
  peaks, more towns                     the New Zealand Gazetteer (LINZ, CC BY 4.0) as CSV: name, feat_type,
                                        crd_latitude, crd_longitude and, if there, height (else the DEM's)
  huts                                  DOC Huts (Department of Conservation, CC BY 4.0) as GeoJSON
  tracks                                DOC's walking and tramping tracks (Department of Conservation, CC BY 4.0) as
                                        GeoJSON lines

tools/fetch_basemap_data.py fetches them all (the Map data workflow, .github/workflows/map-data.yml, runs both).

Every layer but the coast is optional. The output is the blob (--bin) and the C source the firmware builds from it
(--c, core/navigate/basemap_data.c); --c-from turns a blob made elsewhere (the Map data workflow) into the C source.

  gen_basemap.py --ne DIR [--dem DEM.tif] [--gaz peaks.csv --gaz towns.csv] [--huts huts.geojson] --bin out.bin [--c out.c]
  gen_basemap.py --c-from out.bin --c core/navigate/basemap_data.c
"""
import argparse
import csv
import json
import math
import os
import re
import struct
import sys
import unicodedata

MAGIC = 0x4D424E54	# "TNBM"
VERSION = 1
HEADER = 64
UNIT_E7 = 2000		# a coordinate step: 0.0002 degree (22 m north-south, 17 m east-west at 38 S)

# The region: the North Island and its islands. A box, less the corner of it that holds the top of the South Island
# (Nelson, Marlborough, D'Urville and Arapawa islands) across Cook Strait
REGION_BOX = (172.55, -41.70, 178.70, -34.35)	# west, south, east, north
SOUTH_CORNER = [(172.0, -40.25), (174.47, -40.60), (174.47, -42.0), (172.0, -42.0)]

# Kinds of line and point (docs/spec/navigate.md 7.2): their numbers are the format's
L_COAST, L_LAKE, L_RIVER, L_ROAD_MAJOR, L_ROAD, L_TRACK = 0, 1, 2, 3, 4, 5
P_TOWN, P_PEAK, P_HUT = 0, 1, 2
# Classes: the closest zoom a feature needs. 0 always; 1 at 20 km and closer (the scale bar); 2 at 5 km; 3 at 1 km
BAND_EDGES = [300, 700, 1200]	# meters: bands 1 (below 300) to 4 (1200 and up); 0 sea
CHUNK = 255			# vertices a chunk at most
BAND_CLASS_MAX = 3		# the closest class


def die(msg):
	print('gen_basemap: ' + msg, file=sys.stderr)
	sys.exit(1)


def ascii_name(s, maxlen=24):
	"""The radio's fonts are Latin-1: macrons and the like go, the letters stay (Taupō -> Taupo)"""
	s = unicodedata.normalize('NFKD', s)
	s = ''.join(c for c in s if not unicodedata.combining(c))
	s = s.encode('ascii', 'ignore').decode('ascii').strip()
	s = ' '.join(s.split())
	return s[:maxlen]


def region():
	from shapely.geometry import box, Polygon
	return box(*REGION_BOX).difference(Polygon(SOUTH_CORNER))


def load_geojson(path):
	from shapely.geometry import shape
	with open(path, encoding='utf-8') as f:
		data = json.load(f)
	out = []
	for feat in data.get('features', []):
		if feat.get('geometry') is None:
			continue
		out.append((feat.get('properties') or {}, shape(feat['geometry'])))
	return out


def lines_of(geom):
	"""Every line of a geometry: a polygon's rings, a line's parts"""
	t = geom.geom_type
	if t == 'Polygon':
		return [list(geom.exterior.coords)] + [list(r.coords) for r in geom.interiors]
	if t == 'LineString' or t == 'LinearRing':
		return [list(geom.coords)]
	if t in ('MultiPolygon', 'MultiLineString', 'GeometryCollection'):
		out = []
		for g in geom.geoms:
			out += lines_of(g)
		return out
	return []


class Map:
	def __init__(self, origin_lat, origin_lon):
		self.olat = origin_lat	# degrees
		self.olon = origin_lon
		self.lines = []		# (kind, cls, [(lat, lon) steps])
		self.points = []	# (kind, cls, lat, lon, height, name, priority)
		self.grid = None	# (cols, rows, cell_lat, cell_lon, [[band]])

	def steps(self, lon, lat):
		return (int(round((lat - self.olat) * 1e7 / UNIT_E7)), int(round((lon - self.olon) * 1e7 / UNIT_E7)))

	def add_line(self, kind, cls, coords):
		pts = []
		for lon, lat in coords:
			p = self.steps(lon, lat)
			if not pts or p != pts[-1]:
				pts.append(p)
		if len(pts) >= 2:
			self.lines.append((kind, cls, pts))

	def add_point(self, kind, cls, lon, lat, name, height=None, prio=0):
		la, lo = self.steps(lon, lat)
		self.points.append((kind, cls, la, lo, height, ascii_name(name), prio))


def zigzag(v):
	return (v << 1) ^ (v >> 31) if v >= 0 else ((-v) << 1) - 1


def varint(v):
	out = bytearray()
	while True:
		b = v & 0x7F
		v >>= 7
		if v:
			out.append(b | 0x80)
		else:
			out.append(b)
			return bytes(out)


# Kinds with many short lines: packed several to a chunk, by tile, the pen lifted between them (a 0, 0 delta pair, then
# a pair that moves to the next line's start), so a short line costs a few bytes rather than a chunk's header
PACKED = (L_RIVER, L_ROAD, L_TRACK)
TILE_STEPS = 1250	# 0.25 degree


def split(pts):
	"""A line in parts of up to CHUNK vertices, each from the last vertex of the one before"""
	out, i = [], 0
	while i < len(pts) - 1:
		out.append(pts[i:i + CHUNK])
		i += CHUNK - 1
	return out


def pack(lines):
	"""Lines (parts of up to CHUNK vertices) into chunks of up to CHUNK vertices, tile by tile, each line's next the
	nearest start to where the last one ended"""
	tiles = {}
	for pts in lines:
		for part in split(pts):
			tiles.setdefault((part[0][0] // TILE_STEPS, part[0][1] // TILE_STEPS), []).append(part)
	chunks = []
	for key in sorted(tiles):
		left = sorted(tiles[key])
		cur, n, at = [], 0, left[0][0]
		while left:
			i = min(range(len(left)), key=lambda k: abs(left[k][0][0] - at[0]) + abs(left[k][0][1] - at[1]))
			part = left.pop(i)
			if cur and n + len(part) > CHUNK:
				chunks.append(cur)
				cur, n = [], 0
			cur.append(part)
			n += len(part)
			at = part[-1]
		if cur:
			chunks.append(cur)
	return chunks


def encode_chunk(kind, cls, parts):
	deltas = bytearray()
	prev = parts[0][0]
	for j, part in enumerate(parts):
		if j and part[0] == prev:
			part = part[1:]	# goes on from where the last part ended (a long line's next part)
		elif j:
			deltas += varint(zigzag(0)) + varint(zigzag(0))	# the pen up: the next pair moves to the part's start
		for b in (part if j else part[1:]):
			deltas += varint(zigzag(b[0] - prev[0])) + varint(zigzag(b[1] - prev[1]))
			prev = b
	pts = [p for part in parts for p in part]
	lats = [p[0] for p in pts]
	lons = [p[1] for p in pts]
	for v in lats + lons:
		if not 0 <= v <= 0xFFFF:
			die('a line runs off the coordinate range')
	return struct.pack('<BBHHHHHHH', kind | (cls << 4), len(pts), len(deltas), min(lats), min(lons), max(lats),
			   max(lons), parts[0][0][0], parts[0][0][1]) + deltas


def encode_lines(m):
	out = bytearray()
	n = 0
	groups = {}
	for kind, cls, pts in m.lines:
		groups.setdefault((cls, kind), []).append(pts)
	for cls, kind in sorted(groups):
		lines = sorted(groups[(cls, kind)], key=lambda pts: pts[0])
		chunks = pack(lines) if kind in PACKED else [[part] for pts in lines for part in split(pts)]
		for parts in chunks:
			out += encode_chunk(kind, cls, parts)
			n += 1
	return bytes(out), n


def encode_points(m):
	out = bytearray()
	# towns first, then peaks, then huts; within a kind the more important (lower class) first, so a label that
	# claims its room on the screen first is the one that matters more
	for kind, cls, la, lo, h, name, _ in sorted(m.points, key=lambda p: (p[1], p[0], -(p[4] or 0), p[5])):
		out += struct.pack('<BHH', kind | (cls << 4), la, lo)
		if kind == P_PEAK:
			out += struct.pack('<H', max(0, min(0xFFFF, int(h or 0))))
		out += name.encode('ascii') + b'\0'
	return bytes(out)


# A run's byte: the band in the top 3 bits and the cells less 1 in the low 5 (1 to 32); 5, 6 and 7 in the top bits are
# bands 0, 1 and 2 for 32 times that (32 to 1024 cells): the sea on either side of the land, the plains
LONG_RUN = {0: 5, 1: 6, 2: 7}


def encode_grid(m):
	cols, rows, cell_lat, cell_lon, bands = m.grid
	data = bytearray()
	offs = []
	for r in range(rows):
		offs.append(len(data))
		row = bands[r]
		c = 0
		while c < cols:
			b = row[c]
			n = 1
			while c + n < cols and row[c + n] == b:
				n += 1
			c += n
			if b in LONG_RUN:
				while n >= 32:
					k = min(n // 32, 32)
					data.append((LONG_RUN[b] << 5) | (k - 1))
					n -= k * 32
			while n > 0:
				k = min(n, 32)
				data.append((b << 5) | (k - 1))
				n -= k
	if len(data) > 0xFFFF:
		die('the grid needs more than 64 KB: a larger cell')
	return b''.join(struct.pack('<H', o) for o in offs) + bytes(data)


def blob(m):
	lines, nchunks = encode_lines(m)
	points = encode_points(m)
	grid = encode_grid(m) if m.grid else b''
	cols, rows, cell_lat, cell_lon = (m.grid[0], m.grid[1], m.grid[2], m.grid[3]) if m.grid else (0, 0, 0, 0)
	lines_off = HEADER
	points_off = lines_off + len(lines)
	grid_off = points_off + len(points)
	edges = BAND_EDGES + [0xFFFF] * (6 - len(BAND_EDGES))
	head = struct.pack('<IBBHiiHHHHHHIIIII6HI', MAGIC, VERSION, 1 if m.grid else 0, HEADER,
			   int(round(m.olat * 1e7)), int(round(m.olon * 1e7)), UNIT_E7, cols, rows, cell_lat, cell_lon, 0,
			   lines_off, len(lines), points_off, len(points), grid_off, *edges, 0)
	assert len(head) == HEADER, len(head)
	return head + lines + points + grid, {'lines': len(lines), 'chunks': nchunks, 'points': len(points),
					      'grid': len(grid)}


# --- The layers ---

def add_coast(m, polys, reg, tol):
	"""The coast: the land's outer rings (a lake is Natural Earth's); islands under 1 km2 left out, under 50 km2 shown
	from 20 km in"""
	from shapely.geometry import Polygon
	for g in polys:
		g = g.intersection(reg)
		for poly in getattr(g, 'geoms', [g]):
			if poly.geom_type != 'Polygon' or poly.is_empty:
				continue
			poly = Polygon(poly.exterior)
			area_km2 = poly.area * 111.2 * 87.0
			if area_km2 < 1.0:
				continue
			cls = 0 if area_km2 >= 50.0 else 1
			simple = poly.simplify(tol['coast'], preserve_topology=True)
			if simple.is_empty or simple.geom_type != 'Polygon':
				continue
			m.add_line(L_COAST, cls, list(simple.exterior.coords))


def land_polygons(path):
	"""The land of a mask GeoTIFF (1 land, 0 sea, in degrees) as polygons"""
	import rasterio
	from rasterio.features import shapes
	from shapely.geometry import shape
	with rasterio.open(path) as ds:
		if ds.crs is not None and ds.crs.to_epsg() not in (4326, None):
			die('the land mask must be in degrees (EPSG:4326)')
		a = ds.read(1)
		t = ds.transform
	return [shape(g) for g, v in shapes(a, mask=(a == 1), transform=t, connectivity=8) if v == 1]


def add_natural_earth(m, ne, reg, tol, coast=True):
	from shapely.geometry import Point
	from shapely.ops import linemerge
	path = lambda n: os.path.join(ne, n + '.geojson')
	if coast:
		add_coast(m, [g for props, g in load_geojson(path('ne_10m_land'))], reg, tol)
	for props, g in load_geojson(path('ne_10m_lakes')):
		if not g.intersects(reg):
			continue
		g = g.intersection(reg)
		cls = 0 if g.area * 111.2 * 87.0 >= 300.0 else 1
		for ring in lines_of(g.simplify(tol['lake'])):
			m.add_line(L_LAKE, cls, ring)
	for props, g in load_geojson(path('ne_10m_rivers_lake_centerlines')):
		if props.get('featurecla') == 'Lake Centerline' or not g.intersects(reg):
			continue
		g = g.intersection(reg)
		cls = 1 if (props.get('scalerank') or 10) <= 6 else 2
		for line in lines_of(linemerge(g) if g.geom_type == 'MultiLineString' else g):
			if len(line) >= 2:
				from shapely.geometry import LineString
				for part in lines_of(LineString(line).simplify(tol['river'])):
					m.add_line(L_RIVER, cls, part)
	roads = {}
	for props, g in load_geojson(path('ne_10m_roads')):
		if not g.intersects(reg):
			continue
		major = props.get('type') == 'Major Highway' or (props.get('scalerank') or 10) <= 3
		roads.setdefault(major, []).append(g.intersection(reg))
	from shapely.ops import unary_union
	for major, gs in roads.items():
		merged = linemerge(unary_union(gs))
		for line in lines_of(merged.simplify(tol['road'])):
			m.add_line(L_ROAD_MAJOR if major else L_ROAD, 1 if major else 2, line)
	for props, g in load_geojson(path('ne_10m_populated_places_simple')):
		if g.geom_type != 'Point' or not reg.contains(g):
			continue
		rank = props.get('scalerank') or 10
		pop = props.get('pop_max') or 0
		cls = 0 if rank <= 4 or pop >= 100000 else 1 if rank <= 7 else 2
		m.add_point(P_TOWN, cls, g.x, g.y, props.get('name') or '', prio=1e9 + pop)
	if not os.path.exists(path('ne_10m_geography_regions_elevation_points')):
		return
	for props, g in load_geojson(path('ne_10m_geography_regions_elevation_points')):
		if g.geom_type == 'Point' and reg.contains(g) and props.get('elevation'):
			name = (props.get('name') or '').replace('Mount ', '')
			m.add_point(P_PEAK, 1, g.x, g.y, name, props.get('elevation'), prio=props.get('elevation'))


class Dem:
	"""Heights from a GeoTIFF in degrees: the cells' means and a point's height"""
	def __init__(self, path):
		import rasterio
		import numpy as np
		with rasterio.open(path) as ds:
			if ds.crs is not None and ds.crs.to_epsg() not in (4326, None):
				die('the DEM must be in degrees (EPSG:4326): gdalwarp -t_srs EPSG:4326 first')
			self.a = ds.read(1).astype('float32')
			nod = ds.nodata
			self.t = ds.transform
		if nod is not None:
			self.a[self.a == nod] = np.nan
		self.a[self.a < -100] = np.nan
		self.np = np

	def at(self, lon, lat, radius_px=2):
		"""The highest height within radius pixels of a point (a summit's point is rarely a pixel's center)"""
		col = int((lon - self.t.c) / self.t.a)
		row = int((lat - self.t.f) / self.t.e)
		r0, r1 = max(0, row - radius_px), min(self.a.shape[0], row + radius_px + 1)
		c0, c1 = max(0, col - radius_px), min(self.a.shape[1], col + radius_px + 1)
		if r0 >= r1 or c0 >= c1:
			return None
		w = self.a[r0:r1, c0:c1]
		if self.np.all(self.np.isnan(w)):
			return None
		return float(self.np.nanmax(w))

	def cell_heights(self, m, reg, cell_m):
		"""A grid of about cell_m meters over the region, row 0 the southernmost: each cell's land's mean height,
		or -1 where under half its pixels are land (the sea) or it is outside the region"""
		np = self.np
		w, s, e, n = reg.bounds
		mid = math.radians((s + n) / 2)
		cell_lat = max(1, int(round(cell_m / 111195.0 * 1e7 / UNIT_E7)))
		cell_lon = max(1, int(round(cell_m / (111195.0 * math.cos(mid)) * 1e7 / UNIT_E7)))
		s0, w0 = m.steps(w, s)
		s1, w1 = m.steps(e, n)
		if s0 != 0 or w0 != 0:
			die('the grid starts at the origin')
		rows = (s1 + cell_lat - 1) // cell_lat
		cols = (w1 + cell_lon - 1) // cell_lon
		heights = []
		from shapely.geometry import box
		from shapely.prepared import prep
		preg = prep(reg)
		dlat = cell_lat * UNIT_E7 / 1e7
		dlon = cell_lon * UNIT_E7 / 1e7
		for r in range(rows):
			row = []
			lat0 = m.olat + r * dlat
			for c in range(cols):
				lon0 = m.olon + c * dlon
				h = -1.0
				if preg.intersects(box(lon0, lat0, lon0 + dlon, lat0 + dlat)):
					c0 = int((lon0 - self.t.c) / self.t.a)
					c1 = int((lon0 + dlon - self.t.c) / self.t.a)
					r0 = int((lat0 + dlat - self.t.f) / self.t.e)
					r1 = int((lat0 - self.t.f) / self.t.e)
					c0, c1 = max(0, c0), min(self.a.shape[1], max(c1, c0 + 1))
					r0, r1 = max(0, r0), min(self.a.shape[0], max(r1, r0 + 1))
					win = self.a[r0:r1, c0:c1]
					if win.size:
						land = win[~np.isnan(win) & (win > 0)]
						if land.size * 2 >= win.size:
							h = float(land.mean())
				row.append(h)
			heights.append(row)
		return cols, rows, cell_lat, cell_lon, heights

	def grid(self, m, reg, cell_m):
		"""Height bands on a grid of about cell_m meters over the region: a cell is sea when under half its
		pixels are land, else its band is the band of its land's mean height"""
		cols, rows, cell_lat, cell_lon, heights = self.cell_heights(m, reg, cell_m)
		edges = self.np.array(BAND_EDGES, dtype='float32')
		bands = [[0 if h < 0 else 1 + int(self.np.searchsorted(edges, h, side='right')) for h in row] for row in heights]
		m.grid = (cols, rows, cell_lat, cell_lon, bands)


def add_gazetteer(m, paths, reg, dem, peaks_max):
	"""Peaks (with their height column's height, else the DEM's) and towns from the Gazetteer's CSV files"""
	from shapely.geometry import Point
	rows = []
	for path in paths:
		with open(path, encoding='utf-8-sig', newline='') as f:
			part = list(csv.DictReader(f))
		if part and rows and set(part[0].keys()) != set(rows[0].keys()):
			for r in part:	# the columns of the first file: the others' extra columns go, the missing are empty
				rows.append({k: r.get(k, '') for k in rows[0].keys()})
		else:
			rows += part
	if not rows:
		return
	keys = rows[0].keys()
	def col(*names):
		for n in names:
			for k in keys:
				if k.lower() == n:
					return k
		die('gazetteer: none of %s in %s' % (names, list(keys)))
	k_name, k_type = col('name'), col('feat_type', 'feature_type')
	k_lat, k_lon = col('crd_latitude', 'latitude', 'lat'), col('crd_longitude', 'longitude', 'lon')
	k_status = next((k for k in keys if k.lower() == 'status'), None)
	k_height = next((k for k in keys if k.lower() == 'height'), None)
	peaks, towns = {}, {}
	for row in rows:
		try:
			lat, lon = float(row[k_lat]), float(row[k_lon])
		except (TypeError, ValueError):
			continue
		if not reg.contains(Point(lon, lat)):
			continue
		if k_status and 'discontinued' in (row[k_status] or '').lower():
			continue
		t = (row[k_type] or '').strip().lower()
		name = row[k_name] or ''
		h = None
		if k_height and (row.get(k_height) or '').strip():
			try:
				h = float(row[k_height])
			except ValueError:
				h = None
		if t in ('peak', 'mountain', 'volcano', 'hill'):
			key = ascii_name(name)
			# one point a name: the highest (two hills of one name are rarely both worth a label)
			if key not in peaks or (h or 0) > (peaks[key][4] or 0):
				peaks[key] = (lon, lat, name, t, h)
		elif t in ('town', 'city', 'village'):
			towns[ascii_name(name)] = (lon, lat, name, t)
	have = {p[5] for p in m.points}
	# Natural Earth's peaks stand for the Gazetteer's summits within 1.5 km of them (Ruapehu's Tahurangi and the rest)
	ne_peaks = [(p[2], p[3]) for p in m.points if p[0] == P_PEAK]
	def near_ne(lon, lat):
		la, lo = m.steps(lon, lat)
		cos = math.cos(math.radians(lat))
		return any(((a - la) * 22.24 * UNIT_E7 / 2000) ** 2 + ((b - lo) * 22.24 * cos * UNIT_E7 / 2000) ** 2 < 1500 ** 2
			   for a, b in ne_peaks)
	# peaks from 400 m by height (the 8 m DEM's, else this DEM's): class 1 from 1500 m, 2 from 900 m, else 3, and the
	# spacing (generalize) moves the ones too near a higher peak to a closer zoom
	for key, (lon, lat, name, t, h) in peaks.items():
		if h is None and dem:
			h = dem.at(lon, lat)
		name = name.replace('Mount ', '').replace('Mt ', '').replace('Maunga ', '')
		if h is None or h < 400 or ascii_name(name) in have or near_ne(lon, lat):
			continue
		m.add_point(P_PEAK, 1 if h >= 1500 else 2 if h >= 900 else 3, lon, lat, name, h, prio=h)
	# towns and cities from 5 km in, villages from 1 km; Natural Earth's first
	for key, (lon, lat, name, t) in sorted(towns.items()):
		if key not in have:
			m.add_point(P_TOWN, 3 if t == 'village' else 2, lon, lat, name,
				    prio={'city': 5e8, 'town': 4e8}.get(t, 3e8))
			have.add(key)


# The least distance between two points of a kind shown at a class, meters: a point nearer one more important is
# shown from a closer zoom (or not at all)
SPACING = {
	P_TOWN: [30000, 12000, 3000, 800],
	P_PEAK: [30000, 8000, 2000, 400],
	P_HUT: [30000, 8000, 800, 150],
}


def generalize(m, peaks_max):
	"""Spaces each kind's points by class, the more important first (priority: a town's size, a peak's height)"""
	out, dropped = [], 0
	for kind in (P_TOWN, P_PEAK, P_HUT):
		placed = []	# (cls, la, lo)
		pts = sorted((p for p in m.points if p[0] == kind), key=lambda p: (-(p[6] or 0), p[5]))
		for p in pts:
			kind_, cls, la, lo = p[0], p[1], p[2], p[3]
			cos = math.cos(math.radians(m.olat + la * UNIT_E7 / 1e7))
			c = cls
			while c <= BAND_CLASS_MAX:
				r = SPACING[kind][c]
				if all(q[0] > c or ((q[1] - la) * 22.24 * UNIT_E7 / 2000) ** 2 + ((q[2] - lo) * 22.24 * cos * UNIT_E7 / 2000) ** 2
				       >= r * r for q in placed):
					break
				c += 1
			if c > BAND_CLASS_MAX:
				dropped += 1
				continue
			placed.append((c, la, lo))
			out.append((kind_, c) + p[2:])
	peaks = sorted((p for p in out if p[0] == P_PEAK), key=lambda p: -(p[6] or 0))
	if len(peaks) > peaks_max:
		cut = set(id(p) for p in peaks[peaks_max:])
		dropped += len(cut)
		out = [p for p in out if id(p) not in cut]
	m.points = out
	return dropped


def add_huts(m, path, reg):
	from shapely.geometry import Point
	seen = set()
	for props, g in load_geojson(path):
		if g.geom_type != 'Point':
			g = g.centroid
		lon, lat = g.x, g.y
		if abs(lon) > 180 or abs(lat) > 90:
			die('huts: the GeoJSON must be in degrees')
		if not reg.contains(Point(lon, lat)):
			continue
		name = next((props[k] for k in ('name', 'Name', 'NAME', 'hutName', 'facilityName') if props.get(k)), '')
		status = str(next((props[k] for k in ('status', 'Status', 'STATUS') if props.get(k)), '')).lower()
		if 'closed' in status or 'removed' in status or name.lower().startswith('history'):
			continue
		# the bigger huts from 5 km in, the bivs and basic huts from 1 km
		cat = str(next((props[k] for k in ('category', 'Category', 'hutCategory') if props.get(k)), '')).lower()
		cls = 3 if 'biv' in cat or 'basic' in cat or 'biv' in name.lower() else 2
		# the symbol says hut: the word goes, and what's in brackets, to save room on the screen
		name = re.sub(r'\s*\(.*$', '', ' '.join(name.split()))
		name = re.sub(r'\s+[Hh]ut$', '', name)
		name = re.sub(r'\b(Bivouac|Bivvy)\b', 'Biv', name)
		key = ascii_name(name).lower()
		if key in seen:
			continue	# the data has many huts twice
		seen.add(key)
		m.add_point(P_HUT, cls, lon, lat, name)


# DOC's track grades: the walks shown from 2 km in (class 3), the tramping tracks and routes from 10 km (class 2)
WALK_GRADES = ('easiest', 'easy')


def add_tracks(m, path, reg, tol, short_km, grades):
	"""Walking and tramping tracks of the grades given (DOC's difficulty: Easiest, Easy, Intermediate, Advanced,
	Expert; all when None), joined where they meet. A track only of walk grades (or, with no grade, a network shorter
	than short_km in all) from 2 km in, the rest from 10 km"""
	from shapely.ops import linemerge, unary_union
	from shapely.geometry import LineString
	want = None if grades is None else {g.strip().lower() for g in grades.split(',')}
	gs = {2: [], 3: []}
	graded = False
	for props, g in load_geojson(path):
		if not g.intersects(reg):
			continue
		d = [x.strip().lower() for x in str(props.get('difficulty') or '').split(',') if x.strip()]
		graded |= bool(d)
		if want is not None and d and not any(x in want for x in d):
			continue
		gs[3 if d and all(x in WALK_GRADES for x in d) else 2].append(g.intersection(reg))
	for cls in (2, 3):
		if not gs[cls]:
			continue
		segs = [l for l in lines_of(unary_union(gs[cls])) if len(l) >= 2]	# noded where tracks meet
		if cls == 2 and not graded:
			# no grades: a network shorter than short_km in all is a short walk
			parent = list(range(len(segs)))
			def root(i):
				while parent[i] != i:
					parent[i] = parent[parent[i]]
					i = parent[i]
				return i
			ends = {}
			for i, l in enumerate(segs):
				for p in (l[0], l[-1]):
					k = (round(p[0], 6), round(p[1], 6))
					if k in ends:
						parent[root(i)] = root(ends[k])
					else:
						ends[k] = i
			km = {}
			for i, l in enumerate(segs):
				km[root(i)] = km.get(root(i), 0.0) + LineString(l).length * 100.0	# near enough here
			short = [l for i, l in enumerate(segs) if km[root(i)] < short_km]
			segs = [l for i, l in enumerate(segs) if km[root(i)] >= short_km]
			gs[3] += [LineString(l) for l in short]
		for line in lines_of(linemerge([LineString(l) for l in segs])):
			if len(line) < 2:
				continue
			for part in lines_of(LineString(line).simplify(tol)):
				m.add_line(L_TRACK, cls, part)


def write_c(data, path, sources):
	lines = []
	lines.append('// SPDX-License-Identifier: CC-BY-4.0')
	lines.append('// Copyright (c) Toitu Te Whenua Land Information New Zealand; Crown Copyright: Department of '
		     'Conservation Te Papa Atawhai')
	lines.append('// Generated by tools/gen_basemap.py (docs/spec/navigate.md 7): do not edit. The built-in basemap, %d '
		     'bytes, built from:' % len(data))
	for s in sources:
		lines.append('//   ' + s)
	lines.append('#include "config.h"')
	lines.append('#if CONFIG_NAV_BASEMAP')
	lines.append('#include <stdint.h>')
	lines.append('#include "navigate/basemap.h"')
	lines.append('')
	lines.append('const uint32_t nav_basemap_size = %du;' % len(data))
	lines.append('const uint8_t nav_basemap[%d] __attribute__((aligned(4))) = {' % len(data))
	for i in range(0, len(data), 24):
		lines.append('\t' + ', '.join('0x%02X' % b for b in data[i:i + 24]) + ',')
	lines.append('};')
	lines.append('#endif')
	with open(path, 'w', encoding='ascii') as f:
		f.write('\n'.join(lines) + '\n')


SOURCES = [
	'Natural Earth 10 m (public domain): coast, lakes, rivers, roads, towns',
	'LINZ elevation, New Zealand DEM (Toitu Te Whenua LINZ, CC BY 4.0): height bands, peak heights',
	'New Zealand Gazetteer (Toitu Te Whenua LINZ, CC BY 4.0): peaks, towns',
	'DOC Huts (Department of Conservation, CC BY 4.0): huts',
	'DOC Walking Experiences (Department of Conservation, CC BY 4.0): tramping tracks and routes',
]


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument('--ne', help='a folder of Natural Earth 10 m GeoJSON files')
	ap.add_argument('--dem', help='heights: a GeoTIFF in degrees (EPSG:4326)')
	ap.add_argument('--land', help='the coast from a land mask GeoTIFF in degrees (1 land, 0 sea), not Natural Earth')
	ap.add_argument('--gaz', action='append', default=[], help='the New Zealand Gazetteer as CSV (again for more files)')
	ap.add_argument('--peaks-max', type=int, default=400, help='the most peaks (the highest; default 400)')
	ap.add_argument('--huts', help='DOC Huts as GeoJSON')
	ap.add_argument('--tracks', help='walking and tramping tracks as GeoJSON lines')
	ap.add_argument('--track-tol', type=float, default=0.0004, help='degrees a track may move (default 0.0004)')
	ap.add_argument('--track-short', type=float, default=1.0, help='km: with no grades, shorter tracks only from 2 km in '
			'(default 1)')
	ap.add_argument('--track-grades', help='the grades to keep, comma separated (default: all)')
	ap.add_argument('--cell-m', type=float, default=1500.0, help='the height grid\'s cell, meters (default 1500)')
	ap.add_argument('--coast-tol', type=float, default=0.002, help='degrees the coast may move to save points (default 0.002)')
	ap.add_argument('--line-tol', type=float, default=0.0025, help='degrees the lakes (0.8 of it), rivers and roads may '
			'move')
	ap.add_argument('--bin', help='write the blob here')
	ap.add_argument('--c', help='write the C source here')
	ap.add_argument('--c-from', help='a blob to write as the C source (no layers built)')
	ap.add_argument('--list', action='store_true', help='print every point')
	ap.add_argument('--dump-cells', help='write the grid\'s cells\' mean heights (meters, -1 the sea; row 0 the '
			'southernmost) here as a NumPy int16 array and stop: for tuning the bands and the grid')
	ap.add_argument('--source', action='append', default=[], help='a source for the C source\'s header (again for '
			'more; default: the usual four)')
	a = ap.parse_args()
	if a.c_from:
		data = open(a.c_from, 'rb').read()
		if len(data) < HEADER or struct.unpack_from('<I', data)[0] != MAGIC:
			die('%s is not a basemap' % a.c_from)
		write_c(data, a.c, a.source or SOURCES)
		return
	reg = region()
	w, s, e, n = reg.bounds
	m = Map(s, w)
	if a.dump_cells:
		if not a.dem:
			die('--dump-cells needs --dem')
		dem = Dem(a.dem)
		cols, rows, cell_lat, cell_lon, heights = dem.cell_heights(m, reg, a.cell_m)
		dem.np.save(a.dump_cells, dem.np.rint(dem.np.array(heights)).astype('int16'))
		print('basemap: %d x %d cells of %d x %d steps written to %s' % (cols, rows, cell_lat, cell_lon, a.dump_cells))
		return
	if not a.ne:
		die('--ne is needed')
	tol = {'coast': a.coast_tol, 'lake': a.line_tol * 0.8, 'river': a.line_tol * 1.2, 'road': a.line_tol * 1.2}
	add_natural_earth(m, a.ne, reg, tol, coast=not a.land)
	if a.land:
		add_coast(m, land_polygons(a.land), reg, tol)
	dem = Dem(a.dem) if a.dem else None
	if dem:
		dem.grid(m, reg, a.cell_m)
	if a.gaz:
		add_gazetteer(m, a.gaz, reg, dem, a.peaks_max)
	if a.huts:
		add_huts(m, a.huts, reg)
	if a.tracks:
		add_tracks(m, a.tracks, reg, a.track_tol, a.track_short, a.track_grades)
	print('basemap: %d points too near a more important one left out' % generalize(m, a.peaks_max))
	data, sizes = blob(m)
	kinds = {}
	for kind, cls, pts in m.lines:
		kinds.setdefault(('line', kind), [0, 0])
		kinds[('line', kind)][0] += 1
		kinds[('line', kind)][1] += len(pts)
	for p in m.points:
		kinds.setdefault(('point', p[0]), [0, 0])
		kinds[('point', p[0])][0] += 1
	print('basemap: %d bytes: lines %d (%d chunks), points %d, grid %d' % (len(data), sizes['lines'], sizes['chunks'],
	      sizes['points'], sizes['grid']))
	for k in sorted(kinds):
		print('  %s %d: %d, %d vertices' % (k[0], k[1], kinds[k][0], kinds[k][1]))
	if m.grid:
		land = sum(1 for row in m.grid[4] for b in row if b)
		print('  grid %d x %d cells, %d land' % (m.grid[0], m.grid[1], land))
	if a.list:
		for kind, cls, la, lo, h, name, _ in sorted(m.points, key=lambda p: (p[0], p[1], p[5])):
			print('  %s cls %d %9.4f %9.4f %5s %s' % ('town peak hut'.split()[kind], cls, m.olat + la * UNIT_E7 / 1e7,
			      m.olon + lo * UNIT_E7 / 1e7, '' if h is None else int(h), name))
	if a.bin:
		with open(a.bin, 'wb') as f:
			f.write(data)
	if a.c:
		write_c(data, a.c, a.source or SOURCES)


if __name__ == '__main__':
	main()
