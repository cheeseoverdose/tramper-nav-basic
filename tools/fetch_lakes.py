#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
"""Fetches the lakes tools/gen_basemap.py draws (docs/spec/navigate.md 7.1) into the folder of the other sources:

  lakes.geojson  NZ Lake Polygons (Topo, 1:50k) in tools/fetch_basemap_data.py's box, from 2 ha: Toitu Te Whenua
                 LINZ's own feature service of the LINZ Data Service layer 50293 (CC BY 4.0), in degrees, each kept
                 within 10 m

A tool of its own, beside fetch_basemap_data.py: the Map data workflow keeps that one's slow sources (the DEM) in a
cache that its hash keys, and fetches these few lakes every run (about half a minute).

  fetch_lakes.py OUT_DIR
"""
import json
import os
import sys
import urllib.parse

from fetch_basemap_data import BOX, get, log

LAYER = 'https://services.arcgis.com/xdsHIIxuCWByZiCB/ArcGIS/rest/services/NZ_Lake_Polygons_Topo_1_50k/FeatureServer/0'
LDS = 'https://data.linz.govt.nz/layer/50293-nz-lake-polygons-topo-150k/'
MIN_M2 = 20000		# 2 ha: tools/gen_basemap.py keeps the larger ones from these
PAGE = 1000


def lakes(out):
	feats, offset = [], 0
	while True:
		q = LAYER + '/query?' + urllib.parse.urlencode({
			'where': 'Shape__Area >= %d' % MIN_M2, 'geometry': '%f,%f,%f,%f' % BOX,
			'geometryType': 'esriGeometryEnvelope', 'inSR': '4326', 'spatialRel': 'esriSpatialRelIntersects',
			'outFields': 'name,Shape__Area,perennial,lake_use', 'outSR': '4326', 'maxAllowableOffset': '0.0001',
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
	feats = [f for f in feats if f.get('geometry') and f['geometry'].get('type') in ('Polygon', 'MultiPolygon')]
	with open(os.path.join(out, 'lakes.geojson'), 'w', encoding='utf-8') as f:
		json.dump({'type': 'FeatureCollection', 'features': feats}, f)
	big = sum(1 for f in feats if (f['properties'].get('Shape__Area') or 0) >= 1e6)
	log('lakes: %d from 2 ha, %d from 1 km2' % (len(feats), big))
	return 'lakes.geojson: NZ Lake Polygons (Topo, 1:50k) (Toitu Te Whenua LINZ, CC BY 4.0), ' + LDS


def main():
	if len(sys.argv) != 2:
		print(__doc__)
		sys.exit(2)
	out = sys.argv[1]
	os.makedirs(out, exist_ok=True)
	src = lakes(out)
	with open(os.path.join(out, 'sources.txt'), 'a', encoding='utf-8') as f:
		f.write(src + '\n')
	log(src)


if __name__ == '__main__':
	main()
