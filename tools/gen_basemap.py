#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
"""Builds the navigation map's built-in basemap (docs/spec/navigate.md 7): a small overview map of one region
(the North Island of New Zealand) that the firmware carries in its program flash.

Layers, each from public data:

  coast, lakes, rivers, roads, towns    Natural Earth 10 m (public domain): ne_10m_land, ne_10m_lakes,
                                        ne_10m_rivers_lake_centerlines, ne_10m_roads, ne_10m_populated_places_simple
  lakes, closer                         LINZ's NZ Lake Polygons (Topo, 1:50k; CC BY 4.0) as GeoJSON
                                        (tools/fetch_lakes.py): when given, the lakes from them, the smaller ones too
  peak heights                          a digital elevation model (LINZ's national DEM, CC BY 4.0) as a GeoTIFF in
                                        degrees (EPSG:4326)
  the coast, closer                     that DEM's land as a mask (1 land, 0 sea) in degrees: when given, the coast is
                                        drawn round it rather than taken from Natural Earth, and the lakes are cut to it
  peaks, more towns                     the New Zealand Gazetteer (LINZ, CC BY 4.0) as CSV: name, feat_type,
                                        crd_latitude, crd_longitude and, if there, height (else the DEM's)
  spot heights                          the DEM's high points with their prominence (tools/fetch_basemap_data.py
                                        summits.csv): the unnamed ones as heights only, and the named peaks' rank
  huts                                  DOC Huts (Department of Conservation, CC BY 4.0) as GeoJSON
  tracks                                DOC's walking and tramping tracks (Department of Conservation, CC BY 4.0) as
                                        GeoJSON lines
  streams near the tracks               LINZ's NZ River Name Lines (Pilot) (Topo50's streams, with their names; CC BY
                                        4.0) as GeoJSON lines (tools/fetch_streams.py)
  lakes, ponds and wide rivers near     NZ Lake Polygons under the lakes' smallest and LINZ's NZ River Name Polygons
  the tracks                            (Pilot) (Topo50's rivers drawn as areas; CC BY 4.0) as GeoJSON polygons
                                        (tools/fetch_lakes.py water.geojson)
  hunting areas                         DOC Recreational Hunting Areas (Department of Conservation, CC BY 4.0) as
                                        GeoJSON polygons (tools/fetch_backcountry.py hunting.geojson)
  bridges and walkwires on the tracks   NZ Bridge and Walkwire Centrelines (Topo, 1:50k) (Toitu Te Whenua LINZ, CC BY
                                        4.0) as GeoJSON lines (tools/fetch_backcountry.py bridges.geojson)

tools/fetch_basemap_data.py fetches them all but the lakes, the streams and the backcountry layers
(tools/fetch_lakes.py, tools/fetch_streams.py, tools/fetch_backcountry.py); the Map data workflow
(.github/workflows/map-data.yml) runs them and this.

Every layer but the coast is optional. The output is the blob (--bin) and the C source the firmware builds from it
(--c, core/navigate/basemap_data.c); --c-from turns a blob made elsewhere (the Map data workflow) into the C source.

  gen_basemap.py --ne DIR [--dem DEM.tif] [--gaz peaks.csv --gaz towns.csv] [--summits summits.csv]
                 [--huts huts.geojson] [--tracks tracks.geojson [--streams streams.geojson] [--water water.geojson]
                 [--bridges bridges.geojson]] [--hunting hunting.geojson] --bin out.bin [--c out.c]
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
VERSION = 3
HEADER = 64
UNIT_E7 = 2000		# a coordinate step: 0.0002 degree (22 m north-south, 17 m east-west at 38 S)

# The region: the North Island and its islands. A box, less the corner of it that holds the top of the South Island
# (Nelson, Marlborough, D'Urville and Arapawa islands) across Cook Strait. The box is the sources' (tools/
# fetch_basemap_data.py BOX) with 30 to 40 km of sea round the capes, so the map's water reaches past them: its edge
# goes in the blob as a line (L_EDGE), which the water fill stops at
REGION_BOX = (172.30, -41.95, 178.95, -34.10)	# west, south, east, north
SOUTH_CORNER = [(172.0, -40.25), (174.47, -40.60), (174.47, -42.0), (172.0, -42.0)]

# Kinds of line and point (docs/spec/navigate.md 7.2): their numbers are the format's
L_COAST, L_LAKE, L_RIVER, L_ROAD_MAJOR, L_ROAD, L_TRACK, L_EDGE, L_HUNT = 0, 1, 2, 3, 4, 5, 6, 7
P_TOWN, P_PEAK, P_HUT, P_SPOT, P_BRIDGE, P_WALKWIRE = 0, 1, 2, 3, 4, 5	# P_SPOT: the reader's, for a spot height
# Classes: the scale a feature is drawn from (docs/spec/navigate.md 7.3). A line's: 0 always; 1 from 50 km (the scale
# bar); 2 from 10 km; 3 from 2 km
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
		self.spots = []		# (cls, lat, lon, height): heights with no name
		self.ne_rivers = []	# (name, cls, [(lon, lat)]): Natural Earth's rivers, added last (add_ne_rivers)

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


# A line's deltas, zig-zag, as Exp-Golomb codes of the chunk's order k (docs/spec/navigate.md 7.2): v + 2^k in binary
# after as many 0 bits as it has bits past k + 1, high bits first, the last byte padded with 0 bits (no code ends in
# them: the reader stops there). The order is each chunk's that codes it shortest: about a fifth smaller than varints
EG_ORDERS = range(8)


def eg_bits(v, k):
	return 2 * (v + (1 << k)).bit_length() - 1 - k


def eg_encode(vals, k):
	acc, n, out = 0, 0, bytearray()
	for v in vals:
		w = v + (1 << k)
		nb = w.bit_length()
		acc = (acc << (2 * nb - 1 - k)) | w	# the zeros, then w
		n += 2 * nb - 1 - k
		while n >= 8:
			n -= 8
			out.append((acc >> n) & 0xFF)
		acc &= (1 << n) - 1
	if n:
		out.append((acc << (8 - n)) & 0xFF)
	return bytes(out)


def eg_decode(data, k):
	"""The codes back, to the padding (a check of eg_encode)"""
	bits = ''.join('{:08b}'.format(b) for b in data)
	vals, i = [], 0
	while True:
		z = 0
		while i < len(bits) and bits[i] == '0':
			z += 1
			i += 1
		if i >= len(bits):
			return vals
		if i + z + k + 1 > len(bits):
			die('an Exp-Golomb code cut short')
		vals.append(int(bits[i:i + z + k + 1], 2) - (1 << k))
		i += z + k + 1


# Kinds with many short lines: packed several to a chunk, by tile, the pen lifted between them (a 0, 0 delta pair, then
# a pair that moves to the next line's start), so a short line costs a few bytes rather than a chunk's header
PACKED = (L_LAKE, L_RIVER, L_ROAD, L_TRACK, L_EDGE, L_HUNT)	# several lines to a chunk: a ring stays whole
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
	vals = []
	prev = parts[0][0]
	for j, part in enumerate(parts):
		if j and part[0] == prev:
			part = part[1:]	# goes on from where the last part ended (a long line's next part)
		elif j:
			vals += [0, 0]	# the pen up: the next pair moves to the part's start
		for b in (part if j else part[1:]):
			vals += [zigzag(b[0] - prev[0]), zigzag(b[1] - prev[1])]
			prev = b
	k = min(EG_ORDERS, key=lambda o: (sum(eg_bits(v, o) for v in vals), o))
	deltas = eg_encode(vals, k)
	if eg_decode(deltas, k) != vals:
		die('a chunk that does not decode')
	if len(deltas) > 0xFFFF:
		die('a chunk too long')
	pts = [p for part in parts for p in part]
	lats = [p[0] for p in pts]
	lons = [p[1] for p in pts]
	for v in lats + lons:
		if not 0 <= v <= 0xFFFF:
			die('a line runs off the coordinate range')
	return struct.pack('<BBHHHHHHH', kind | (cls << 4), k, len(deltas), min(lats), min(lons), max(lats),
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


# The spot heights: the class 2 count and the class 3 count, then each class's spots by latitude, each a varint of
# the steps north of the one before (the first from the origin) and 3 bytes: its steps east (15 bits) and its height
# in tens of meters (9 bits)
def encode_spots(m):
	lists = {c: sorted((s[1], s[2], s[3]) for s in m.spots if s[0] == c) for c in (2, 3)}
	out = bytearray(struct.pack('<HH', len(lists[2]), len(lists[3])))
	for c in (2, 3):
		prev = 0
		for la, lo, h in lists[c]:
			if not 0 <= lo < 0x8000:
				die('a spot height off the coordinate range')
			out += varint(la - prev)
			prev = la
			out += struct.pack('<I', lo | (max(0, min(511, int(round(h / 10.0)))) << 15))[:3]
	return bytes(out)


def blob(m):
	"""The header, then the lines, the points and the spot heights, each section to the next one's start"""
	lines, nchunks = encode_lines(m)
	points = encode_points(m)
	spots = encode_spots(m)
	lines_off = HEADER
	points_off = lines_off + len(lines)
	spots_off = points_off + len(points)
	spots_end = spots_off + len(spots)
	flags = 2 | (4 if any(kind == L_HUNT for kind, _, _ in m.lines) else 0)	# spot heights; hunting areas
	head = struct.pack('<IBBHiiH10xIIIII12xI', MAGIC, VERSION, flags, HEADER, int(round(m.olat * 1e7)),
			   int(round(m.olon * 1e7)), UNIT_E7, lines_off, len(lines), points_off, len(points), spots_end,
			   spots_off)
	assert len(head) == HEADER, len(head)
	return head + lines + points + spots, {'lines': len(lines), 'chunks': nchunks, 'points': len(points),
					       'spots': len(spots)}


# --- The layers ---

def add_coast(m, polys, reg, tol):
	"""The coast: the land's outer rings (a lake is Natural Earth's); islands under 1 km2 left out, under 50 km2 shown
	from 20 km in. Returns the land as drawn (each ring as simplified)"""
	from shapely.geometry import Polygon
	land = []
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
			land.append(simple)
	return land


# Topo50's lakes (--lakes): each from --lake-min-ha in the class its size gives (docs/spec/navigate.md 7.3), its shore
# kept within a sixth of its size, from --lake-tol-m to 6 times that (as close as the coast's), its islands from 5 ha
LAKE_CLASSES = ((300.0, 0), (5.0, 1), (0.3, 2), (0.0, 3))	# km2 from, class
LAKE_ISLAND_HA = 5.0


def add_lakes(m, path, reg, land, min_ha, tol_m):
	from shapely.geometry import MultiPolygon, Polygon
	from shapely.prepared import prep
	preg = prep(reg)
	n = 0
	for props, g in load_geojson(path):
		if not g.is_valid:
			g = g.buffer(0)	# a shore the service thinned that crosses itself
		if not preg.intersects(g):
			continue
		g = g.intersection(reg)
		if land is not None:
			g = g.intersection(land)
		if g.is_empty or g.area <= 0:
			continue
		km2 = g.area * 111.2 * 87.0
		if km2 * 100.0 < min_ha:
			continue
		cls = next(c for a, c in LAKE_CLASSES if km2 >= a)
		tol = min(6.0 * tol_m, max(tol_m, math.sqrt(km2) * 1000.0 / 6.0)) / 111195.0
		polys = [Polygon(p.exterior, [h for h in p.interiors if Polygon(h).area * 111.2 * 87.0 * 100.0 >= LAKE_ISLAND_HA])
			 for p in getattr(g, 'geoms', [g]) if p.geom_type == 'Polygon']
		if not polys:
			continue
		g = MultiPolygon(polys) if len(polys) > 1 else polys[0]
		for ring in lines_of(g.simplify(tol)):
			if len(ring) >= 4:
				m.add_line(L_LAKE, cls, ring)
		n += 1
	print('basemap: %d lakes from %g ha' % (n, min_ha))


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


def add_natural_earth(m, ne, reg, tol, coast=True, land=None, lakes=True):
	"""Natural Earth's layers (its lakes unless they come from elsewhere); with land (the coast's polygons, from the
	DEM), each lake cut to it: the map's water is the region less the land plus the lakes, by the rings' crossings
	(docs/spec/navigate.md 7.4), so a lake must lie within the land. Returns the land, one shape"""
	from shapely.ops import linemerge, unary_union
	path = lambda n: os.path.join(ne, n + '.geojson')
	if coast:
		land = add_coast(m, [g for props, g in load_geojson(path('ne_10m_land'))], reg, tol)
	land = unary_union(land) if land else None
	for props, g in load_geojson(path('ne_10m_lakes')) if lakes else ():
		if not g.intersects(reg):
			continue
		g = g.intersection(reg)
		if land is not None:
			g = g.intersection(land)
		if g.is_empty or g.area <= 0:
			continue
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
					m.ne_rivers.append((props.get('name') or '', cls, part))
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

def load_summits(path):
	"""The DEM's high points (tools/fetch_basemap_data.py summits.csv): [(lat, lon, height, prominence)]"""
	out = []
	with open(path, encoding='utf-8', newline='') as f:
		for r in csv.DictReader(f):
			try:
				out.append((float(r['latitude']), float(r['longitude']), float(r['height']), float(r['prominence'])))
			except (KeyError, TypeError, ValueError):
				continue
	return out


class Near:
	"""Points by place: those within r meters of a point"""
	CELL = 0.02

	def __init__(self):
		self.b = {}

	def add(self, lat, lon, item):
		self.b.setdefault((int(math.floor(lat / self.CELL)), int(math.floor(lon / self.CELL))), []).append((lat, lon, item))

	def within(self, lat, lon, r):
		k = int(r / (111195.0 * self.CELL * 0.75)) + 1
		cy, cx = int(math.floor(lat / self.CELL)), int(math.floor(lon / self.CELL))
		cos = math.cos(math.radians(lat))
		for y in range(cy - k, cy + k + 1):
			for x in range(cx - k, cx + k + 1):
				for la, lo, item in self.b.get((y, x), ()):
					if ((la - lat) * 111195.0) ** 2 + ((lo - lon) * 111195.0 * cos) ** 2 <= r * r:
						yield item


def add_gazetteer(m, paths, reg, dem, peaks_max, summits=(), peak_min=200):
	"""Peaks (with their height column's height, else the DEM's) and towns from the Gazetteer's CSV files. A peak's
	prominence is the nearest high point's within 400 m (summits): the more prominent rank higher"""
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
	# peaks from peak_min (their heights the 8 m DEM's, else this DEM's), ranked by height and twice the prominence:
	# class 1 from 1500 m or 600 m of prominence, 2 from 900 m or 250 m, else 3, and the spacing (generalize) moves the
	# ones too near a higher ranked peak to a closer zoom
	near = Near()
	for la, lo, sh, sp in summits:
		near.add(la, lo, sp)
	# Natural Earth's peaks rank the same way, their prominence the highest within 1.5 km (their places are rough): a
	# lesser summit's on the same mountain would outrank them and push them a class in
	for i, p in enumerate(m.points):
		if p[0] == P_PEAK:
			lat, lon = m.olat + p[2] * UNIT_E7 / 1e7, m.olon + p[3] * UNIT_E7 / 1e7
			m.points[i] = p[:6] + ((p[4] or 0) + 2 * max(near.within(lat, lon, 1500), default=0),)
	for key, (lon, lat, name, t, h) in peaks.items():
		if h is None and dem:
			h = dem.at(lon, lat)
		name = name.replace('Mount ', '').replace('Mt ', '').replace('Maunga ', '')
		if h is None or h < peak_min or ascii_name(name) in have or near_ne(lon, lat):
			continue
		pr = max(near.within(lat, lon, 400), default=0)
		cls = 1 if h >= 1500 or pr >= 600 else 2 if h >= 900 or pr >= 250 else 3
		m.add_point(P_PEAK, cls, lon, lat, name, h, prio=h + 2 * pr)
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


# Spot heights: a high point at least this far from any other height mark (a named peak or a spot) of its class or
# coarser, meters; class 2 from SPOT_PROM_2 of prominence, the rest class 3. None within SPOT_NAMED_M of a named peak.
# Those within SPOT_TRAMP_M of a walking track or a hut come first, then the rest by prominence: the spot heights go
# where people walk, not over the farmland
SPOT_SPACING = {2: 3000, 3: 900}
SPOT_PROM_2 = 200
SPOT_NAMED_M = 500
SPOT_TRAMP_M = 4000


def add_spots(m, summits, reg, spots_max):
	"""The most prominent high points, as heights with no name, spaced from the named peaks and each other, those
	near the walking tracks and huts first"""
	from shapely.geometry import Point
	from shapely.prepared import prep
	preg = prep(reg)
	marks = Near()
	for p in m.points:
		if p[0] == P_PEAK:
			lat, lon = m.olat + p[2] * UNIT_E7 / 1e7, m.olon + p[3] * UNIT_E7 / 1e7
			marks.add(lat, lon, (p[1], True))
	walked = Near()
	for kind, cls, pts in m.lines:
		if kind == L_TRACK:
			for i in range(0, len(pts), 4):	# every few vertices: they are close together
				walked.add(m.olat + pts[i][0] * UNIT_E7 / 1e7, m.olon + pts[i][1] * UNIT_E7 / 1e7, True)
	for p in m.points:
		if p[0] == P_HUT:
			walked.add(m.olat + p[2] * UNIT_E7 / 1e7, m.olon + p[3] * UNIT_E7 / 1e7, True)
	def score(sm):
		return sm[3] + (1e6 if any(True for _ in walked.within(sm[0], sm[1], SPOT_TRAMP_M)) else 0)
	m.spots = []
	for lat, lon, h, pr in sorted(summits, key=lambda sm: -score(sm)):
		if len(m.spots) >= spots_max:
			break
		if not preg.contains(Point(lon, lat)) or any(named for c, named in marks.within(lat, lon, SPOT_NAMED_M)):
			continue
		c = 2 if pr >= SPOT_PROM_2 else 3
		while c <= 3 and any(mc <= c for mc, named in marks.within(lat, lon, SPOT_SPACING[c])):
			c += 1
		if c > 3:
			continue
		marks.add(lat, lon, (c, False))
		la, lo = m.steps(lon, lat)
		m.spots.append((c, la, lo, h))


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


# Meters a degree of latitude, and of longitude in the middle of the region: near enough for how near a stream is
M_PER_DEG = 111195.0
STREAM_LAT = -39.0
# A run of LINZ's stretches named for a Natural Earth river ("Patea River" for "Patea") is that river when it goes along
# its line: this near it on average, its ends falling on the line at least half the run's length apart
RIVER_ALONG_M = 1500.0


def track_index(tracks_path, reg, sx, sy):
	"""The tracks as they are in the source, in local meters (x sx, y sy), in pieces of up to 32 vertices: an index of
	short lines finds the near ones faster than one of whole tracks. Returns the index and the pieces"""
	import shapely
	from shapely.geometry import LineString
	segs = []
	for props, g in load_geojson(tracks_path):
		if not g.intersects(reg):
			continue
		for line in lines_of(g.intersection(reg)):
			for i in range(0, len(line) - 1, 31):
				piece = line[i:i + 32]
				if len(piece) >= 2:
					segs.append(LineString([(x * sx, y * sy) for x, y in piece]))
	return shapely.STRtree(segs), segs


def add_streams(m, path, reg, tracks_path, tol, near_m, named_m):
	"""LINZ's 1:50k streams near the walking tracks: each stream's stretches within near_m of a track, a named
	stream's within named_m, from 2 km in (class 3). Each stream's vertices are tested against the tracks as they
	are in the source (an index of their lines), a stretch reaching a vertex past the first and the last near one.
	A stretch of a Natural Earth river takes the place of that part of its line (reroute_rivers), at its class.
	Returns what the log says of them"""
	import numpy as np
	import shapely
	from shapely.geometry import LineString
	sx, sy = math.cos(math.radians(STREAM_LAT)) * M_PER_DEG, M_PER_DEG
	tree, _ = track_index(tracks_path, reg, sx, sy)
	feats = [((props.get('name') or '').strip(), lines_of(g)) for props, g in load_geojson(path) if g.intersects(reg)]
	stats = {'km': 0.0, 'kept_km': 0.0, 'named_km': 0.0, 'stretches': 0, 'rerouted': 0, 'rerouted_km': 0.0}
	batch, kept = [], []

	def run(batch):
		pts = np.array([c for _, line in batch for c in line], dtype=float)
		pm = shapely.points(pts[:, 0] * sx, pts[:, 1] * sy)
		near = np.zeros(len(pts), bool)
		far = np.zeros(len(pts), bool)
		hit = tree.query(pm, predicate='dwithin', distance=near_m)
		near[np.unique(hit[0])] = True
		if named_m > near_m:
			hit = tree.query(pm, predicate='dwithin', distance=named_m)
			far[np.unique(hit[0])] = True
		else:
			far = near
		at = 0
		for name, line in batch:
			ok = (far if name else near)[at:at + len(line)]
			at += len(line)
			i = 0
			while i < len(line):
				if not ok[i]:
					i += 1
					continue
				j = i
				while j + 1 < len(line) and ok[j + 1]:
					j += 1
				part = line[max(0, i - 1):min(len(line), j + 2)]
				if len(part) >= 2:
					kept.append((name, part))
				i = j + 1

	for name, lines in feats:
		for line in lines:
			if len(line) < 2:
				continue
			k = LineString(line).length * M_PER_DEG * 0.9	# near enough for the log
			stats['km'] += k / 1000.0
			batch.append((name, line))
			if len(batch) >= 20000:
				run(batch)
				batch = []
	if batch:
		run(batch)
	rerouted = reroute_rivers(m, kept, sx, sy)
	for k, (name, part) in enumerate(kept):
		g = LineString(part)
		km = g.length * M_PER_DEG * 0.9 / 1000.0
		stats['kept_km'] += km
		if name:
			stats['named_km'] += km
		if k in rerouted:
			stats['rerouted'] += 1
			stats['rerouted_km'] += km
		for line in lines_of(g.simplify(tol)):
			m.add_line(L_RIVER, rerouted.get(k, 3), line)
			stats['stretches'] += 1
	return stats


def reroute_rivers(m, kept, sx, sy):
	"""Natural Earth's rivers (m.ne_rivers) through LINZ's stretches of the same rivers near the tracks (kept: (name,
	[(lon, lat)])): its line, a few hundred meters out, would draw the river twice. LINZ splits a river where another
	joins it, so its stretches named for a Natural Earth river are joined end to end first. Each run of them along the
	river's line (RIVER_ALONG_M) takes the place of the part of the line between where the run's ends fall on it, and
	as far again on each side as the end is from the line: the line runs to the run's ends on a slant, not straight
	across, so it bends into the run rather than jutting out to it. Between two runs nearer than that, a straight
	line joins them. Returns the stretches that did, by index into kept: each at its river's class"""
	from shapely.geometry import LineString, Point
	from shapely.ops import linemerge
	rivers = {}
	for i, (name, cls, coords) in enumerate(m.ne_rivers):
		if name:
			rivers.setdefault(ascii_name(name, 64).lower() + ' river', []).append(i)
	meters = lambda coords: LineString([(x * sx, y * sy) for x, y in coords])
	named = {}
	for k, (name, part) in enumerate(kept):
		key = ascii_name(name, 64).lower() if name else ''
		if key in rivers:
			named.setdefault(key, []).append(k)
	lines = {}
	spans = {}	# a river's line by index: (from, to, the run's stretches, the run the line's way)
	for key, ks in sorted(named.items()):
		for run in lines_of(linemerge([LineString(kept[k][1]) for k in ks])):
			on = LineString(run)
			members = [k for k in ks if on.distance(Point(kept[k][1][len(kept[k][1]) // 2])) < 1e-9]
			g = meters(run)
			best = None
			for i in rivers[key]:
				if i not in lines:
					lines[i] = meters(m.ne_rivers[i][2])
				line = lines[i]
				d0, d1 = line.project(Point(g.coords[0])), line.project(Point(g.coords[-1]))
				off = sum(line.distance(Point(c)) for c in g.coords) / len(g.coords)
				if off <= RIVER_ALONG_M and abs(d1 - d0) >= 0.5 * g.length and (best is None or off < best[0]):
					best = (off, i, d0, d1)
			if best:
				_, i, d0, d1 = best
				if d0 > d1:
					d0, d1, run, g = d1, d0, run[::-1], LineString(g.coords[::-1])
				line = lines[i]
				spans.setdefault(i, []).append((d0, d1, members, run, line.distance(Point(g.coords[0])),
								line.distance(Point(g.coords[-1]))))
	return cut_ne_rivers(m, lines, spans, sx, sy)


def cut_ne_rivers(m, lines, spans, sx, sy):
	"""Natural Earth's rivers (m.ne_rivers) cut where something drawn in their place runs along them (spans: by a river's
	index, (from, to, its stretches by index into the caller's list, its first and last points (lon, lat), how far each is
	from the line); lines: the rivers' lines in local meters), as reroute_rivers says. Returns the stretches, each at its
	river's class"""
	from shapely.ops import substring
	back = lambda g: [(x / sx, y / sy) for x, y in g.coords] if g is not None and g.geom_type == 'LineString' else []
	done = {}
	pieces = {}
	for i, sp in spans.items():
		line = lines[i]
		cls = m.ne_rivers[i][1]
		out, lead, taken, resume = [], None, 0.0, 0.0
		for d0, d1, members, run, off0, off1 in sorted(sp, key=lambda t: (t[0], t[1])):
			for k in members:
				done[k] = cls
			if d1 <= taken:
				continue	# within a part already taken
			cut = max(0.0, d0 - off0)
			if lead is None or cut > resume:
				# the line from where the last run left it (or its start) to where it slants to this run's start
				pts = ([lead] if lead else []) + back(substring(line, resume, cut)) + [run[0]]
			elif d0 >= taken:
				pts = [lead, run[0]]	# the last run is nearer than the slants: straight to this one
			else:
				pts = []	# the run reaches past the part taken from inside it (a bend's way back)
			if len(pts) >= 2:
				out.append(pts)
			lead, taken, resume = run[-1], d1, min(line.length, d1 + off1)
		pts = ([lead] if lead else []) + (back(substring(line, resume, line.length)) if resume < line.length else [])
		if len(pts) >= 2:
			out.append(pts)
		pieces[i] = out
	rivers_now = []
	for i, (name, cls, coords) in enumerate(m.ne_rivers):
		rivers_now += [(name, cls, p) for p in pieces[i]] if i in pieces else [(name, cls, coords)]
	m.ne_rivers = rivers_now
	return done


def add_water(m, path, reg, tracks_path, land, near_m, river_m, tol, lakes_path=None, lake_min_ha=0.0):
	"""The inland water the lakes leave out, near the walking tracks, from 2 km in (class 3): each lake or pond under
	the lakes' smallest (lake_min_ha: lakes_path's, and water.geojson's lakes, tools/fetch_lakes.py) within near_m of
	a track, whole; and the rivers Topo50 draws as areas (water.geojson's rivers), within river_m of a track, their
	sections joined and cut to that reach. Cut to the coast's land as the lakes are: the water fill counts the rings
	(docs/spec/navigate.md 7.4). A river area's shore is drawn as a lake's; where the reach cuts it, its ring goes on
	as an edge (L_EDGE), which the fill counts and nothing draws. tol: degrees a shore may move, a lake's at most a
	sixth of its size. Returns what the log says of them"""
	import shapely
	from shapely.geometry import LineString
	from shapely.ops import transform, unary_union
	sx, sy = math.cos(math.radians(STREAM_LAT)) * M_PER_DEG, M_PER_DEG
	tree, segs = track_index(tracks_path, reg, sx, sy)
	to_m = lambda g: transform(lambda x, y: (x * sx, y * sy), g)
	stats = {'lakes': 0, 'lake_ha': 0.0, 'rivers': 0, 'river_ha': 0.0, 'shore_km': 0.0, 'cut_km': 0.0}
	polys = lambda g: [g] if g.geom_type == 'Polygon' else [p for p in getattr(g, 'geoms', [])
								 if p.geom_type == 'Polygon']

	def cut_to_land(g):
		if not g.is_valid:
			g = g.buffer(0)	# a shore the service thinned that crosses itself
		if not g.intersects(reg):
			return None
		g = g.intersection(reg)
		if land is not None:
			g = g.intersection(land)
		return None if g.is_empty or g.area <= 0 else g

	def ring_ok(ring):
		pts = []
		for lon, lat in ring:
			p = m.steps(lon, lat)
			if not pts or p != pts[-1]:
				pts.append(p)
		return len(pts) >= 4

	small, rivers = [], []
	for props, g in load_geojson(lakes_path) if lakes_path else ():
		g = cut_to_land(g)
		if g is not None and g.area * 111.2 * 87.0 * 100.0 < lake_min_ha:
			small.append(g)
	for props, g in load_geojson(path):
		if g.geom_type not in ('Polygon', 'MultiPolygon'):
			continue
		g = cut_to_land(g)
		if g is None:
			continue
		if props.get('kind') == 'river':
			rivers.append(((props.get('name') or '').strip(), g))
		else:
			small.append(g)
	for g in small:
		if not len(tree.query(to_m(g), predicate='dwithin', distance=near_m)):
			continue
		for p in polys(g):
			ha = to_m(p).area / 1e4
			rings = [r for r in lines_of(p.simplify(min(tol, math.sqrt(ha * 1e4) / 6.0 / M_PER_DEG))) if ring_ok(r)]
			for ring in rings:
				m.add_line(L_LAKE, 3, ring)
			if rings:
				stats['lakes'] += 1
				stats['lake_ha'] += ha
	rivers = [(name, gm) for name, gm in ((name, to_m(g)) for name, g in rivers)
		  if len(tree.query(gm, predicate='dwithin', distance=river_m))]
	if not rivers:
		return stats
	back = lambda c: (c[0] / sx, c[1] / sy)
	tol_m = tol * M_PER_DEG
	near = sorted(set(int(j) for _, gm in rivers for j in tree.query(gm, predicate='dwithin', distance=river_m)))
	reach = unary_union([segs[j].buffer(river_m, quad_segs=4) for j in near])
	matched = reroute_areas(m, rivers, reach, sx, sy)
	stats['rerouted'] = len(matched)
	whole = unary_union([gm for _, gm in rivers])
	shore = whole.boundary.intersection(reach.buffer(1.0))
	shapely.prepare(shore)
	for part in polys(whole.intersection(reach)):
		# the finest class of a Natural Earth river it stands for, all its rings at it (a coarser scale has the
		# whole ring, its edges too, or none of it)
		cls = min([c for g, c in matched if g.intersects(part)], default=3)
		stats['rivers'] += 1
		stats['river_ha'] += part.area / 1e4
		for ring in [part.exterior] + list(part.interiors):
			pts = list(ring.coords)[:-1]
			if len(pts) < 3:
				continue
			# each side of the ring the river's shore or the reach's cut, by its middle; the ring split into
			# runs of one or the other, from a change, each run's ends the vertices it shares with the next
			mids = shapely.points([((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0)
					       for a, b in zip(pts, pts[1:] + pts[:1])])
			cut = [not near_shore for near_shore in shapely.dwithin(shore, mids, 0.5)]
			n = len(pts)
			start = next((i for i in range(n) if cut[i] != cut[i - 1]), None)
			runs = []
			if start is None:
				runs.append((cut[0], pts + pts[:1]))
			else:
				i = start
				while True:
					j = i
					run = [pts[i]]
					while True:
						run.append(pts[(j + 1) % n])
						j = (j + 1) % n
						if j == start or cut[j] != cut[i]:
							break
					runs.append((cut[i], run))
					if j == start:
						break
					i = j
			for is_cut, run in runs:
				g = LineString(run).simplify(tol_m)
				coords = [back(c) for c in g.coords]
				stats['cut_km' if is_cut else 'shore_km'] += g.length / 1000.0
				m.add_line(L_EDGE if is_cut else L_LAKE, cls, coords)
	return stats


def reroute_areas(m, rivers, reach, sx, sy):
	"""Natural Earth's rivers (m.ne_rivers) through Topo50's areas of the same rivers near the tracks (rivers: (name,
	polygon in local meters); reach: where they are drawn), as reroute_rivers does through LINZ's lines: each part of a
	river's area in the reach that lies along the river's line (its shore within RIVER_ALONG_M of it, over 100 m of
	it) takes the place of the line from where its first shore point falls on it to where its last does. The line
	runs to those two points. Returns each part that did, with the class of its river, for the area to be drawn at"""
	from shapely.geometry import LineString, Point
	from shapely.ops import unary_union
	by_key = {}
	for i, (name, cls, coords) in enumerate(m.ne_rivers):
		if name:
			by_key.setdefault(ascii_name(name, 64).lower() + ' river', []).append(i)
	named = {}
	for name, gm in rivers:
		key = ascii_name(name, 64).lower() if name else ''
		if key in by_key:
			named.setdefault(key, []).append(gm)
	lines, spans, matched = {}, {}, []
	for key, gms in sorted(named.items()):
		area = unary_union(gms).intersection(reach)
		for part in [area] if area.geom_type == 'Polygon' else [g for g in getattr(area, 'geoms', [])
									  if g.geom_type == 'Polygon']:
			best = None
			for i in by_key[key]:
				if i not in lines:
					lines[i] = LineString([(x * sx, y * sy) for x, y in m.ne_rivers[i][2]])
				line = lines[i]
				near = [(line.project(Point(c)), line.distance(Point(c)), c) for c in part.exterior.coords]
				near = [t for t in near if t[1] <= RIVER_ALONG_M]
				if len(near) < 2:
					continue
				lo, hi = min(near), max(near)
				if hi[0] - lo[0] < 100.0:
					continue
				off = sum(t[1] for t in near) / len(near)
				if best is None or off < best[0]:
					best = (off, i, lo, hi)
			if best:
				_, i, lo, hi = best
				ends = [(lo[2][0] / sx, lo[2][1] / sy), (hi[2][0] / sx, hi[2][1] / sy)]
				spans.setdefault(i, []).append((lo[0], hi[0], [], ends, lo[1], hi[1]))
				matched.append((part, m.ne_rivers[i][1]))
	cut_ne_rivers(m, lines, spans, sx, sy)
	return matched


# The hunting areas' class: from the 50 km scale, all their rings at it (the fill counts them, as the water's)
HUNT_CLASS = 1


def add_hunting(m, path, reg, tol, min_ha, close_m=0.0, status=('permitted',), skip=()):
	"""DOC's recreational hunting areas, those of a status asked for (HuntStatus: Permitted, Restricted, Prohibited;
	without the field, all): joined into one shape (blocks that touch or overlap, the fill counting their rings by
	parity), cut to the region, the gaps and inlets narrower than twice close_m closed (they follow land parcels: a
	road's width between two blocks costs a ring), the parts and holes under min_ha left out, within tol degrees.
	skip: values of any field that leave an area out (a BlockType: Gamebird, Roar, RHA, Ordinary). Both without case.
	Returns what the log says of them"""
	from shapely.geometry import MultiPolygon, Polygon
	from shapely.ops import unary_union
	skip = set(v.strip().lower() for v in skip if v.strip())
	status = set(v.strip().lower() for v in status if v.strip())
	keep = []
	for props, g in load_geojson(path):
		if g.geom_type not in ('Polygon', 'MultiPolygon'):
			continue
		st = next((v for k, v in props.items() if k.lower() == 'huntstatus' and isinstance(v, str)), None)
		if st is not None and status and st.strip().lower() not in status:
			continue
		if skip and any(isinstance(v, str) and v.strip().lower() in skip for v in props.values()):
			continue
		if not g.is_valid:
			g = g.buffer(0)
		keep.append(g)
	if not keep:
		return {'areas': 0}
	shape_ = unary_union(keep).intersection(reg)
	if close_m > 0:
		from shapely.ops import transform
		sx, sy = math.cos(math.radians(STREAM_LAT)) * M_PER_DEG, M_PER_DEG
		gm = transform(lambda x, y: (x * sx, y * sy), shape_).buffer(close_m, quad_segs=2).buffer(-close_m, quad_segs=2)
		shape_ = transform(lambda x, y: (x / sx, y / sy), gm).intersection(reg)
	ha = lambda g: g.area * 111.2 * 87.0 * 100.0
	parts = [p for p in (getattr(shape_, 'geoms', [shape_])) if p.geom_type == 'Polygon' and ha(p) >= min_ha]
	parts = [Polygon(p.exterior, [h for h in p.interiors if ha(Polygon(h)) >= min_ha]) for p in parts]
	stats = {'areas': len(parts), 'km2': sum(ha(p) for p in parts) / 100.0}
	whole = MultiPolygon(parts)
	for t in sorted(set([tol, 0.0015, 0.003])):
		trial = Map(m.olat, m.olon)
		for ring in lines_of(whole.simplify(t)):	# as one: the parts' edges kept from crossing each other
			trial.add_line(L_HUNT, HUNT_CLASS, ring)
		stats['bytes %g' % t] = len(encode_lines(trial)[0])
		stats['vertices %g' % t] = sum(len(pts) for _, _, pts in trial.lines)
		if t == tol:
			m.lines += [line for line in trial.lines if len(line[2]) >= 4]
	return stats


# A bridge or walkwire is a track's when it comes this near one; two of a kind nearer than BRIDGE_APART_M are one
BRIDGE_APART_M = 20.0


def add_bridges(m, path, reg, tracks_path, near_m):
	"""Topo50's bridges and walkwires on the walking tracks: each within near_m of a track as DOC draws it, a mark at
	its middle, from 2 km in (class 3). After generalize, which keeps towns, peaks and huts alone. Returns what the
	log says of them"""
	from shapely.geometry import Point
	from shapely.ops import transform
	sx, sy = math.cos(math.radians(STREAM_LAT)) * M_PER_DEG, M_PER_DEG
	tree, _ = track_index(tracks_path, reg, sx, sy)
	to_m = lambda g: transform(lambda x, y: (x * sx, y * sy), g)
	placed = {P_BRIDGE: [], P_WALKWIRE: []}
	stats = {'bridge': 0, 'walkwire': 0, 'far': 0}
	for props, g in load_geojson(path):
		kind = P_WALKWIRE if props.get('kind') == 'walkwire' else P_BRIDGE
		if g.is_empty or not g.intersects(reg):
			continue
		gm = to_m(g)
		if not len(tree.query(gm, predicate='dwithin', distance=near_m)):
			stats['far'] += 1
			continue
		mid = gm.interpolate(0.5, normalized=True) if gm.geom_type == 'LineString' else gm.centroid
		if any(mid.distance(q) < BRIDGE_APART_M for q in placed[kind]):
			continue
		placed[kind].append(mid)
		m.add_point(kind, 3, mid.x / sx, mid.y / sy, '')
		stats['walkwire' if kind == P_WALKWIRE else 'bridge'] += 1
	return stats


def add_ne_rivers(m):
	"""Natural Earth's rivers, last: the streams near the tracks may run through them (reroute_rivers)"""
	for name, cls, coords in m.ne_rivers:
		m.add_line(L_RIVER, cls, coords)
	m.ne_rivers = []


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
	'Natural Earth 10 m (public domain): rivers, roads, towns',
	'NZ Lake Polygons (Topo, 1:50k) (Toitu Te Whenua LINZ, CC BY 4.0): lakes',
	'LINZ elevation, New Zealand DEM (Toitu Te Whenua LINZ, CC BY 4.0): the coast, peak heights, spot heights',
	'New Zealand Gazetteer (Toitu Te Whenua LINZ, CC BY 4.0): peaks, towns',
	'DOC Huts (Department of Conservation, CC BY 4.0): huts',
	'DOC Walking Experiences (Department of Conservation, CC BY 4.0): tramping tracks and routes',
	'NZ River Name Lines (Pilot) (Toitu Te Whenua LINZ, CC BY 4.0): streams near the tracks',
	'NZ River Name Polygons (Pilot) (Toitu Te Whenua LINZ, CC BY 4.0): wide rivers near the tracks',
	'DOC Recreational Hunting Areas (Department of Conservation, CC BY 4.0): hunting areas',
	'NZ Bridge and Walkwire Centrelines (Topo, 1:50k) (Toitu Te Whenua LINZ, CC BY 4.0): bridges and walkwires',
]


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument('--ne', help='a folder of Natural Earth 10 m GeoJSON files')
	ap.add_argument('--dem', help='heights: a GeoTIFF in degrees (EPSG:4326)')
	ap.add_argument('--land', help='the coast from a land mask GeoTIFF in degrees (1 land, 0 sea), not Natural Earth')
	ap.add_argument('--gaz', action='append', default=[], help='the New Zealand Gazetteer as CSV (again for more files)')
	ap.add_argument('--peaks-max', type=int, default=1200, help='the most named peaks (the highest ranked; default '
			'1200)')
	ap.add_argument('--peak-min', type=float, default=200, help='named peaks from this height, meters (default 200)')
	ap.add_argument('--summits', help='the DEM\'s high points with their prominence as CSV (summits.csv): the named '
			'peaks\' rank and the spot heights')
	ap.add_argument('--spots-max', type=int, default=3200, help='the most spot heights (near the tracks and huts first, '
			'then the most prominent; default 3200)')
	ap.add_argument('--lakes', help='lakes as GeoJSON polygons (tools/fetch_lakes.py lakes.geojson): in Natural '
			'Earth\'s place')
	ap.add_argument('--lake-min-ha', type=float, default=5.0, help='the smallest lake kept, hectares (default 5)')
	ap.add_argument('--lake-tol-m', type=float, default=30.0, help='meters the smallest lakes\' shores may move, 6 '
			'times that the largest\'s (default 30)')
	ap.add_argument('--huts', help='DOC Huts as GeoJSON')
	ap.add_argument('--tracks', help='walking and tramping tracks as GeoJSON lines')
	ap.add_argument('--track-tol', type=float, default=0.0001, help='degrees a track may move (default 0.0001)')
	ap.add_argument('--track-short', type=float, default=1.0, help='km: with no grades, shorter tracks only from 2 km in '
			'(default 1)')
	ap.add_argument('--track-grades', help='the grades to keep, comma separated (default: all)')
	ap.add_argument('--streams', help='streams as GeoJSON lines (tools/fetch_streams.py streams.geojson): those near '
			'the tracks (needs --tracks)')
	ap.add_argument('--stream-near-m', type=float, default=250.0, help='meters from a track a stream is drawn '
			'(default 250)')
	ap.add_argument('--stream-named-m', type=float, default=1000.0, help='meters from a track a named stream is drawn '
			'(default 1000)')
	ap.add_argument('--stream-tol', type=float, default=0.0002, help='degrees a stream may move (default 0.0002, the '
			'blob\'s step)')
	ap.add_argument('--water', help='the inland water near the tracks as GeoJSON polygons (tools/fetch_lakes.py '
			'water.geojson): its small lakes and ponds and its river areas, and --lakes\' lakes under --lake-min-ha '
			'(needs --tracks)')
	ap.add_argument('--water-near-m', type=float, default=250.0, help='meters from a track a lake or pond under '
			'--lake-min-ha is drawn (default 250)')
	ap.add_argument('--river-near-m', type=float, default=1000.0, help='meters from a track a river area is drawn '
			'(default 1000)')
	ap.add_argument('--hunting', help='DOC\'s recreational hunting permit areas as GeoJSON polygons '
			'(tools/fetch_backcountry.py hunting.geojson)')
	ap.add_argument('--hunt-tol', type=float, default=0.002, help='degrees a hunting area\'s edge may move (default '
			'0.002)')
	ap.add_argument('--hunt-min-ha', type=float, default=50.0, help='the smallest hunting area or hole in one kept, '
			'hectares (default 50)')
	ap.add_argument('--hunt-close-m', type=float, default=50.0, help='meters: the gaps and inlets in the hunting '
			'areas narrower than twice this closed (default 50)')
	ap.add_argument('--hunt-status', default='Permitted', help='the hunting areas\' statuses kept, comma separated '
			'(default Permitted; the others Restricted, Prohibited)')
	ap.add_argument('--hunt-skip', default='Gamebird', help='values of any field that leave a hunting area out, comma '
			'separated (default Gamebird: the game bird blocks)')
	ap.add_argument('--bridges', help='bridges and walkwires as GeoJSON lines (tools/fetch_backcountry.py '
			'bridges.geojson): those on the tracks (needs --tracks)')
	ap.add_argument('--bridge-near-m', type=float, default=40.0, help='meters from a track a bridge or walkwire is '
			'its (default 40)')
	ap.add_argument('--cell-m', type=float, default=1000.0, help='--dump-cells\' cell, meters (default 1000)')
	ap.add_argument('--coast-tol', type=float, default=0.002, help='degrees the coast may move to save points (default 0.002)')
	ap.add_argument('--line-tol', type=float, default=0.0025, help='degrees the lakes (0.8 of it), rivers and roads may '
			'move')
	ap.add_argument('--bin', help='write the blob here')
	ap.add_argument('--c', help='write the C source here')
	ap.add_argument('--c-from', help='a blob to write as the C source (no layers built)')
	ap.add_argument('--list', action='store_true', help='print every point')
	ap.add_argument('--dump-cells', help='write the mean heights of --cell-m cells over the region (meters, -1 the sea; '
			'row 0 the southernmost) here as a NumPy int16 array and stop: for tuning')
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
	land = add_coast(m, land_polygons(a.land), reg, tol) if a.land else None
	land = add_natural_earth(m, a.ne, reg, tol, coast=not a.land, land=land, lakes=not a.lakes)
	if a.lakes:
		add_lakes(m, a.lakes, reg, land, a.lake_min_ha, a.lake_tol_m)
	# the region's edge: the water fill's outer ring (no line is drawn along it)
	m.add_line(L_EDGE, 0, list(reg.exterior.coords))
	dem = Dem(a.dem) if a.dem else None
	summits = load_summits(a.summits) if a.summits else []
	if a.gaz:
		add_gazetteer(m, a.gaz, reg, dem, a.peaks_max, summits, a.peak_min)
	if a.huts:
		add_huts(m, a.huts, reg)
	if a.tracks:
		add_tracks(m, a.tracks, reg, a.track_tol, a.track_short, a.track_grades)
	if a.water:
		if not a.tracks:
			die('--water needs --tracks')
		before = len(m.lines)
		st = add_water(m, a.water, reg, a.tracks, land, a.water_near_m, a.river_near_m, a.stream_tol, a.lakes,
			       a.lake_min_ha)
		only = Map(m.olat, m.olon)
		only.lines = m.lines[before:]
		print('basemap: water: %d small lakes and ponds, %.1f ha; %d river areas, %.0f ha, %.0f km of shore, %.0f km '
		      'cut, %d in Natural Earth\'s rivers\' place; %d vertices, %d bytes' % (
			      st['lakes'], st['lake_ha'], st['rivers'], st['river_ha'], st['shore_km'], st['cut_km'],
			      st.get('rerouted', 0), sum(len(pts) for _, _, pts in only.lines), len(encode_lines(only)[0])))
	if a.streams:
		if not a.tracks:
			die('--streams needs --tracks')
		before = len(m.lines)
		st = add_streams(m, a.streams, reg, a.tracks, a.stream_tol, a.stream_near_m, a.stream_named_m)
		only = Map(m.olat, m.olon)
		only.lines = m.lines[before:]
		print('basemap: streams %.0f km in the region; %.0f km kept (%.0f km named) in %d stretches, %d vertices, '
		      '%d bytes; %d stretches, %.0f km, in Natural Earth\'s rivers\' place' % (
			      st['km'], st['kept_km'], st['named_km'], st['stretches'],
			      sum(len(pts) for _, _, pts in only.lines), len(encode_lines(only)[0]), st['rerouted'],
			      st['rerouted_km']))
	add_ne_rivers(m)
	print('basemap: %d points too near a more important one left out' % generalize(m, a.peaks_max))
	if a.bridges:
		if not a.tracks:
			die('--bridges needs --tracks')
		st = add_bridges(m, a.bridges, reg, a.tracks, a.bridge_near_m)
		print('basemap: %d bridges and %d walkwires on the tracks (%d farther off left out)' % (
			st['bridge'], st['walkwire'], st['far']))
	if a.hunting:
		st = add_hunting(m, a.hunting, reg, a.hunt_tol, a.hunt_min_ha, a.hunt_close_m, a.hunt_status.split(','),
				 a.hunt_skip.split(','))
		print('basemap: hunting areas: %d parts, %.0f km2; %s' % (st['areas'], st.get('km2', 0.0), ', '.join(
			'%s %d' % (k, v) for k, v in sorted(st.items()) if k.startswith(('bytes', 'vertices')))))
	if summits:
		add_spots(m, summits, reg, a.spots_max)
	data, sizes = blob(m)
	kinds = {}
	for kind, cls, pts in m.lines:
		kinds.setdefault(('line', kind), [0, 0])
		kinds[('line', kind)][0] += 1
		kinds[('line', kind)][1] += len(pts)
	for p in m.points:
		kinds.setdefault(('point', p[0]), [0, 0])
		kinds[('point', p[0])][0] += 1
	print('basemap: %d bytes: lines %d (%d chunks), points %d, spots %d' % (len(data), sizes['lines'],
	      sizes['chunks'], sizes['points'], sizes['spots']))
	print('  spot heights: %d (class 2: %d)' % (len(m.spots), sum(1 for sp in m.spots if sp[0] == 2)))
	for k in sorted(kinds):
		print('  %s %d: %d, %d vertices' % (k[0], k[1], kinds[k][0], kinds[k][1]))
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
