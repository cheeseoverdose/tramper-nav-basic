#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
"""Fetches the backcountry layers tools/gen_basemap.py draws (docs/spec/navigate.md 7.1) into the folder of the other
sources:

  hunting.geojson  DOC Recreational Hunting Permit Areas in tools/fetch_basemap_data.py's box: the parts of public
                   conservation land where recreational hunting may take place with a DOC permit (Crown Copyright:
                   Department of Conservation Te Papa Atawhai, CC BY 4.0), from DOC's open data feature service, else
                   its map server, else the item of that title in DOC's ArcGIS organization; in degrees, each kept
                   within 10 m, with its block's name, type and status
  bridges.geojson  NZ Bridge Centrelines and NZ Walkwire Centrelines (Topo, 1:50k) there (Toitu Te Whenua LINZ, CC BY
                   4.0), from LINZ's own feature services: kind "bridge" or "walkwire", with the bridge's use

A tool of its own, beside fetch_basemap_data.py and fetch_lakes.py: these are quick, so the Map data workflow fetches
them every run, outside the sources' cache. Each file is written when its layer answers; the log lists their fields
and how their features divide by them.

  fetch_backcountry.py OUT_DIR
"""
import json
import os
import re
import sys
import urllib.parse

from fetch_basemap_data import ARCGIS, BOX, DOC_HUTS_ITEM, get, log

HUNTING_LAYERS = [
	'https://services1.arcgis.com/3JjYDyG3oajxU6HO/ArcGIS/rest/services/DOC_Recreational_Hunting_Permit_Areas/'
	'FeatureServer/0',
	'https://mapserver.doc.govt.nz/arcgis/rest/services/DTO/RecHunting/MapServer/0',
]
HUNTING_TITLE = 'DOC Recreational Hunting Permit Areas'
LINZ = 'https://services.arcgis.com/xdsHIIxuCWByZiCB/ArcGIS/rest/services'
# Topo50's bridges and walkwires among LINZ's services (NZ_Bridge_Centrelines_Topo_1_50k and the like): the shortest
# name that matches
BRIDGES = [('bridge', re.compile(r'bridge.*centre?line', re.I)), ('walkwire', re.compile(r'walk.?wire', re.I))]
PAGE = 1000


def query(url, offset_deg=None):
	"""Every feature of a layer meeting the box, as GeoJSON in degrees, a page at a time"""
	feats, offset = [], 0
	while True:
		args = {'where': '1=1', 'geometry': '%f,%f,%f,%f' % BOX, 'geometryType': 'esriGeometryEnvelope',
			'inSR': '4326', 'spatialRel': 'esriSpatialRelIntersects', 'outFields': '*', 'outSR': '4326',
			'f': 'geojson', 'resultOffset': offset, 'resultRecordCount': PAGE}
		if offset_deg:
			args['maxAllowableOffset'] = offset_deg
		page = json.loads(get(url.rstrip('/') + '/query?' + urllib.parse.urlencode(args)))
		if 'error' in page:
			raise RuntimeError(json.dumps(page['error'])[:300])
		got = page.get('features', [])
		feats += got
		more = page.get('exceededTransferLimit') or page.get('properties', {}).get('exceededTransferLimit')
		if not got or (len(got) < PAGE and not more):
			return feats
		offset += len(got)


def tally(what, feats, measure=None):
	"""The log: the fields, and the features by each field of few values"""
	if not feats:
		return
	log('%s: fields %s' % (what, sorted(feats[0].get('properties') or {})))
	for k in sorted(feats[0].get('properties') or {}):
		vals = {}
		for f in feats:
			v = (f.get('properties') or {}).get(k)
			vals[v] = vals.get(v, 0) + (measure(f) if measure else 1)
		if 1 < len(vals) <= 25:
			log('%s: by %s: %s' % (what, k, sorted(((str(v), round(n)) for v, n in vals.items()),
								key=lambda x: -x[1])))


def area_km2(f):
	from shapely.geometry import shape
	try:
		return shape(f['geometry']).area * 111.2 * 87.0
	except Exception:	# noqa: BLE001
		return 0.0


def hunting_layers():
	yield from HUNTING_LAYERS
	try:
		org = json.loads(get(ARCGIS + 'content/items/%s?f=json' % DOC_HUTS_ITEM)).get('orgId')
		q = 'title:"%s"' % HUNTING_TITLE + (' AND orgid:%s' % org if org else '')
		res = json.loads(get(ARCGIS + 'search?' + urllib.parse.urlencode({'q': q, 'f': 'json', 'num': 20})))
		for r in res.get('results', []):
			if r.get('url') and r.get('title', '').strip().lower() == HUNTING_TITLE.lower():
				svc = r['url'].rstrip('/')
				yield svc if svc.split('/')[-1].isdigit() else svc + '/0'
	except Exception as e:	# noqa: BLE001
		log('hunting: search: %s' % e)


def hunting(out):
	for url in hunting_layers():
		try:
			feats = [f for f in query(url, 0.0001) if f.get('geometry') and
				 f['geometry'].get('type') in ('Polygon', 'MultiPolygon')]
		except Exception as e:	# noqa: BLE001
			log('hunting: %s: %s' % (url, e))
			continue
		if not feats:
			log('hunting: %s: none in the box' % url)
			continue
		log('hunting: %d areas, %.0f km2, from %s' % (len(feats), sum(area_km2(f) for f in feats), url))
		tally('hunting (km2)', feats, area_km2)
		with open(os.path.join(out, 'hunting.geojson'), 'w', encoding='utf-8') as f:
			json.dump({'type': 'FeatureCollection', 'features': feats}, f)
		return 'hunting.geojson: %s (Department of Conservation, CC BY 4.0), %s' % (HUNTING_TITLE, url)
	raise RuntimeError('no layer of hunting areas answered')


def bridges(out):
	services = json.loads(get(LINZ + '?f=json')).get('services', [])
	log('bridges: %d LINZ services; those of Topo50 or bridges: %s' % (len(services), ', '.join(
		s.get('name', '') for s in services if re.search(r'topo|bridge|wire', s.get('name', ''), re.I))))
	feats, used = [], []
	for kind, want in BRIDGES:
		names = sorted((s['name'] for s in services if want.search(s.get('name', '')) and
				s.get('type') == 'FeatureServer'), key=len)
		if not names:
			log('bridges: no %s layer among LINZ\'s services' % kind)
			continue
		url = '%s/%s/FeatureServer/0' % (LINZ, names[0])
		got = [f for f in query(url) if f.get('geometry') and
		       f['geometry'].get('type') in ('LineString', 'MultiLineString')]
		log('bridges: %d %ss from %s' % (len(got), kind, url))
		tally('bridges (%s)' % kind, got)
		for f in got:
			p = f.get('properties') or {}
			use = next((p[k] for k in p if k.lower() in ('bridge_use', 'bridge_use1', 'use')), None)
			f['properties'] = {'kind': kind, 'use': (use or '').strip() if isinstance(use, str) else '',
					   'name': (p.get('name') or '').strip() if isinstance(p.get('name'), str) else ''}
			feats.append(f)
		used.append(names[0])
	if not feats:
		raise RuntimeError('no bridges')
	with open(os.path.join(out, 'bridges.geojson'), 'w', encoding='utf-8') as f:
		json.dump({'type': 'FeatureCollection', 'features': feats}, f)
	return 'bridges.geojson: %s (Toitu Te Whenua LINZ, CC BY 4.0), %s' % (', '.join(used), LINZ)


def main():
	if len(sys.argv) != 2:
		print(__doc__)
		sys.exit(2)
	out = sys.argv[1]
	os.makedirs(out, exist_ok=True)
	srcs = []
	for what, fetch in (('hunting', hunting), ('bridges', bridges)):
		try:
			srcs.append(fetch(out))
		except Exception as e:	# noqa: BLE001
			log('%s: none (%s)' % (what, str(e)[:200]))
	with open(os.path.join(out, 'sources.txt'), 'a', encoding='utf-8') as f:
		f.write(''.join(s + '\n' for s in srcs))
	for s in srcs:
		log(s)


if __name__ == '__main__':
	main()
