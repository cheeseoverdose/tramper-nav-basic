#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
"""Fetches the lakes and the other inland water tools/gen_basemap.py draws (docs/spec/navigate.md 7.1) into the folder
of the other sources:

  lakes.geojson  NZ Lake Polygons (Topo, 1:50k) in tools/fetch_basemap_data.py's box, from 2 ha: Toitu Te Whenua
                 LINZ's own feature service of the LINZ Data Service layer 50293 (CC BY 4.0), in degrees, each kept
                 within 10 m
  water.geojson  the rest of the inland water there, for near the tracks: the same layer's lakes and ponds under 2 ha
                 (kind "lake") and NZ River Name Polygons (Pilot), LDS layer 103631 (Topo50's rivers wide enough to
                 draw as areas, named where the map names them; CC BY 4.0) (kind "river"), each with its name. When
                 it can't be fetched, the lakes still are

A tool of its own, beside fetch_basemap_data.py: the Map data workflow keeps that one's slow sources (the DEM) in a
cache that its hash keys, and fetches these every run (about a minute).

  fetch_lakes.py OUT_DIR
"""
import json
import os
import sys
import urllib.parse

from fetch_basemap_data import BOX, get, log

ORG = 'https://services.arcgis.com/xdsHIIxuCWByZiCB/ArcGIS/rest/services'
LAYER = ORG + '/NZ_Lake_Polygons_Topo_1_50k/FeatureServer/0'
LDS = 'https://data.linz.govt.nz/layer/50293-nz-lake-polygons-topo-150k/'
RIVERS = ORG + '/LINZ_NZ_River_Name_Polygons_Pilot/FeatureServer/0'
RIVERS_LDS = 'https://data.linz.govt.nz/layer/103631-nz-river-name-polygons-pilot/'
MIN_M2 = 20000		# 2 ha: tools/gen_basemap.py keeps the larger ones from these
PAGE = 1000


def polygons(layer, where, fields):
	"""The layer's polygons in the box that the where clause takes, by OBJECTID"""
	feats, offset = [], 0
	while True:
		q = layer + '/query?' + urllib.parse.urlencode({
			'where': where, 'geometry': '%f,%f,%f,%f' % BOX,
			'geometryType': 'esriGeometryEnvelope', 'inSR': '4326', 'spatialRel': 'esriSpatialRelIntersects',
			'outFields': fields, 'outSR': '4326', 'maxAllowableOffset': '0.0001',
			'f': 'geojson', 'orderByFields': 'OBJECTID', 'resultOffset': offset, 'resultRecordCount': PAGE})
		page = json.loads(get(q))
		if 'error' in page:
			raise RuntimeError(json.dumps(page['error'])[:300])
		got = page.get('features', [])
		feats += got
		more = page.get('exceededTransferLimit') or page.get('properties', {}).get('exceededTransferLimit')
		if not got or (len(got) < PAGE and not more):
			break
		offset += len(got)
	return [f for f in feats if f.get('geometry') and f['geometry'].get('type') in ('Polygon', 'MultiPolygon')]


def lakes(out):
	feats = polygons(LAYER, 'Shape__Area >= %d' % MIN_M2, 'name,Shape__Area,perennial,lake_use')
	with open(os.path.join(out, 'lakes.geojson'), 'w', encoding='utf-8') as f:
		json.dump({'type': 'FeatureCollection', 'features': feats}, f)
	big = sum(1 for f in feats if (f['properties'].get('Shape__Area') or 0) >= 1e6)
	log('lakes: %d from 2 ha, %d from 1 km2' % (len(feats), big))
	return 'lakes.geojson: NZ Lake Polygons (Topo, 1:50k) (Toitu Te Whenua LINZ, CC BY 4.0), ' + LDS


def water(out):
	feats = []
	for f in polygons(LAYER, 'Shape__Area < %d' % MIN_M2, 'name,Shape__Area'):
		f['properties'] = {'kind': 'lake', 'name': (f['properties'].get('name') or '').strip()}
		feats.append(f)
	small = len(feats)
	for f in polygons(RIVERS, '1=1', '*'):
		f['properties'] = {'kind': 'river', 'name': (f['properties'].get('name') or '').strip()}
		feats.append(f)
	with open(os.path.join(out, 'water.geojson'), 'w', encoding='utf-8') as f:
		json.dump({'type': 'FeatureCollection', 'features': feats}, f)
	log('water: %d lakes and ponds under 2 ha, %d river areas (%d named)' % (
		small, len(feats) - small, sum(1 for f in feats[small:] if f['properties']['name'])))
	return 'water.geojson: NZ River Name Polygons (Pilot) (Toitu Te Whenua LINZ, CC BY 4.0), ' + RIVERS_LDS


def main():
	if len(sys.argv) != 2:
		print(__doc__)
		sys.exit(2)
	out = sys.argv[1]
	os.makedirs(out, exist_ok=True)
	srcs = [lakes(out)]
	try:
		srcs.append(water(out))
	except Exception as e:	# the lakes stand alone: the water near the tracks is for gen_basemap.py --water
		log('water: none (%s)' % str(e)[:200])
	with open(os.path.join(out, 'sources.txt'), 'a', encoding='utf-8') as f:
		f.write(''.join(src + '\n' for src in srcs))
	for src in srcs:
		log(src)


if __name__ == '__main__':
	main()
