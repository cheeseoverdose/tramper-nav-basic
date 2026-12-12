#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
"""Fetches the streams tools/gen_basemap.py draws near the tracks (docs/spec/navigate.md 7.1) into a folder:

  streams.geojson  the named rivers and streams in tools/fetch_basemap_data.py's box: Toitu Te Whenua LINZ's NZ River
                   Name Lines (Pilot) from its own feature service (CC BY 4.0), in degrees, each kept within 10 m, with
                   its name. LINZ's service has no layer of every stream (NZ River Centrelines (Topo, 1:50k), LDS layer
                   50327, is in the LINZ Data Service alone, behind a key): the layer is taken when it is there

A tool of its own, beside fetch_basemap_data.py and fetch_lakes.py: the layer is large (the North Island has a few
hundred thousand of them), so the Map data workflow keeps it in a cache of its own, keyed by this file.

  fetch_streams.py OUT_DIR
"""
import json
import math
import os
import re
import sys
import urllib.parse

from fetch_basemap_data import BOX, get, log

ORG = 'https://services.arcgis.com/xdsHIIxuCWByZiCB/ArcGIS/rest/services'
# The layers taken, the first there: every stream (as the lakes' layer's name runs), else the named ones
WANT = [re.compile(r'river.*centre?line.*50', re.I), re.compile(r'river_name_lines', re.I)]
LDS = 'https://data.linz.govt.nz/layer/50327-nz-river-centrelines-topo-150k/'
PAGE = 2000
LAYER_NAME = ['']	# the service taken, for the sources


def layer():
	"""The layer's URL, its id field and its name field (None without one)"""
	services = json.loads(get(ORG + '?f=json')).get('services', [])
	rivers = [s['name'] for s in services if re.search(r'river|stream', s.get('name', ''), re.I)]
	log('streams: LINZ services about rivers: %s' % ', '.join(rivers))
	names = []
	for want in WANT:
		names = [s['name'] for s in services if want.search(s.get('name', '')) and s.get('type') == 'FeatureServer']
		if names:
			break
	if not names:
		raise RuntimeError('no river line layer among LINZ\'s services')
	LAYER_NAME[0] = sorted(names, key=len)[0]
	url = '%s/%s/FeatureServer/0' % (ORG, LAYER_NAME[0])
	info = json.loads(get(url + '?f=json'))
	fields = [f['name'] for f in info.get('fields', [])]
	log('streams: %s, fields %s, %s a page' % (url, ', '.join(fields), info.get('maxRecordCount')))
	oid = info.get('objectIdField') or next((f for f in fields if f.lower() in ('objectid', 'fid')), 'OBJECTID')
	name = next((f for f in fields if f.lower() == 'name'), None) or next((f for f in fields if 'name' in f.lower()), None)
	return url, oid, name, min(PAGE, info.get('maxRecordCount') or PAGE)


def km(coords):
	return sum(math.hypot((b[0] - a[0]) * math.cos(math.radians(a[1])), b[1] - a[1]) * 111.195
		   for a, b in zip(coords, coords[1:]))


def streams(out):
	url, oid, name, page_len = layer()
	path = os.path.join(out, 'streams.geojson')
	n = named = 0
	total = named_km = 0.0
	offset = 0
	with open(path, 'w', encoding='utf-8') as f:
		f.write('{"type": "FeatureCollection", "features": [\n')
		while True:
			q = url + '/query?' + urllib.parse.urlencode({
				'where': '1=1', 'geometry': '%f,%f,%f,%f' % BOX, 'geometryType': 'esriGeometryEnvelope',
				'inSR': '4326', 'spatialRel': 'esriSpatialRelIntersects', 'outFields': name or '',
				'outSR': '4326', 'maxAllowableOffset': '0.0001', 'f': 'geojson', 'orderByFields': oid,
				'resultOffset': offset, 'resultRecordCount': page_len})
			pg = json.loads(get(q))
			if 'error' in pg:
				raise RuntimeError(json.dumps(pg['error'])[:300])
			got = pg.get('features', [])
			for ft in got:
				g = ft.get('geometry') or {}
				if g.get('type') not in ('LineString', 'MultiLineString'):
					continue
				nm = (ft.get('properties') or {}).get(name) if name else None
				nm = nm.strip() if isinstance(nm, str) else ''
				parts = [g['coordinates']] if g['type'] == 'LineString' else g['coordinates']
				k = sum(km(p) for p in parts)
				f.write((',\n' if n else '') + json.dumps({'type': 'Feature', 'properties': {'name': nm},
									   'geometry': g}, separators=(',', ':')))
				n += 1
				total += k
				if nm:
					named += 1
					named_km += k
			more = pg.get('exceededTransferLimit') or pg.get('properties', {}).get('exceededTransferLimit')
			if not got or (len(got) < page_len and not more):
				break
			offset += len(got)
			if offset % 50000 < page_len:
				log('streams: %d so far' % offset)
		f.write('\n]}\n')
	log('streams: %d lines, %.0f km; %d named, %.0f km' % (n, total, named, named_km))
	return 'streams.geojson: %s (Toitu Te Whenua LINZ, CC BY 4.0), %s' % (LAYER_NAME[0], url.split('/FeatureServer')[0])


def main():
	if len(sys.argv) != 2:
		print(__doc__)
		sys.exit(2)
	out = sys.argv[1]
	os.makedirs(out, exist_ok=True)
	src = streams(out)
	with open(os.path.join(out, 'sources.txt'), 'a', encoding='utf-8') as f:
		f.write(src + '\n')
	log(src)


if __name__ == '__main__':
	main()
