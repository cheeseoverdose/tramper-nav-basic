#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Tramper Nav Basic Authors
"""Fetches what tools/gen_basemap.py builds the North Island basemap from (docs/spec/navigate.md 7), into a folder:

  ne/*.geojson   Natural Earth 10 m layers (public domain), from its GitHub repository
  dem.tif        heights over the region in degrees (EPSG:4326, 0.0025 degree), from LINZ's New Zealand
                 Contour-Interpolated 8m DEM on the nz-elevation bucket (Registry of Open Data on AWS; Toitu Te Whenua
                 LINZ, CC BY 4.0), each tile read at a 32nd of its resolution
  peaks.csv      the Gazetteer's peaks, hills, mountains and volcanoes in the region with heights read from the 8 m
                 tiles (the highest within 150 m)
  towns.csv      the Gazetteer's towns and cities in the region (New Zealand Gazetteer, Toitu Te Whenua LINZ, CC BY 4.0)
  huts.geojson   DOC Huts (Department of Conservation, CC BY 4.0), from DOC's open data services
  sources.txt    which sources each file came from

Needs the network, rasterio, shapely and numpy: the Map data workflow (.github/workflows/map-data.yml) runs it.

  fetch_basemap_data.py OUT_DIR
"""
import csv
import io
import json
import math
import os
import sys
import urllib.parse
import urllib.request

NE = 'https://raw.githubusercontent.com/nvkelso/natural-earth-vector/master/geojson/'
NE_LAYERS = ['ne_10m_land', 'ne_10m_lakes', 'ne_10m_rivers_lake_centerlines', 'ne_10m_roads',
	     'ne_10m_populated_places_simple', 'ne_10m_geography_regions_elevation_points']
ELEV = 'https://nz-elevation.s3.ap-southeast-2.amazonaws.com/'
DEM_8M = ELEV + 'new-zealand/new-zealand-contour/dem_8m/2193/collection.json'
GAZ = 'https://gazetteer.linz.govt.nz/gaz.csv'
DOC_HUTS_ITEM = '7f7321caf77b4101b9573db4575dd794'
DOC_HUTS = [
	# the ArcGIS item's feature service, then the open data hub's API, then DOC's own map server
	('item', 'https://www.arcgis.com/sharing/rest/content/items/%s?f=json' % DOC_HUTS_ITEM),
	('hub', 'https://doc-deptconservation.opendata.arcgis.com/api/v3/datasets/%s_0' % DOC_HUTS_ITEM),
	('layer', 'https://mapserver.doc.govt.nz/arcgis/rest/services/DTO/Huts/MapServer/0'),
	('file', 'https://doc-deptconservation.opendata.arcgis.com/datasets/%s_0.geojson' % DOC_HUTS_ITEM),
]
BOX = (172.55, -41.70, 178.70, -34.35)	# west, south, east, north: tools/gen_basemap.py's REGION_BOX
RES = 0.0025				# the DEM's degrees a pixel
DECIMATE = 32				# 8 m tiles read at 256 m
PEAK_TYPES = ('peak', 'mountain', 'volcano', 'hill')
TOWN_TYPES = ('town', 'city')
PEAK_MIN_M = 300			# peaks lower than this on the coarse DEM aren't read again at 8 m

sources = []


def get(url, binary=False, tries=3):
	last = None
	for _ in range(tries):
		try:
			req = urllib.request.Request(url, headers={'User-Agent': 'tramper-nav-basic map data'})
			with urllib.request.urlopen(req, timeout=180) as r:
				data = r.read()
				return data if binary else data.decode('utf-8-sig')
		except Exception as e:	# noqa: BLE001 (any failure: try again, then say which)
			last = e
	raise RuntimeError('%s: %s' % (url, last))


def log(*a):
	print(*a, flush=True)


def inside(lon, lat):
	w, s, e, n = BOX
	return w <= lon <= e and s <= lat <= n


def natural_earth(out):
	os.makedirs(os.path.join(out, 'ne'), exist_ok=True)
	for n in NE_LAYERS:
		data = get(NE + n + '.geojson', binary=True)
		with open(os.path.join(out, 'ne', n + '.geojson'), 'wb') as f:
			f.write(data)
		log('natural earth: %s %d bytes' % (n, len(data)))
	sources.append('ne/: Natural Earth 10 m (public domain), ' + NE)


def stac(url):
	return json.loads(get(url))


def dem_collection():
	"""The 8 m DEM's STAC collection: its known place, else the first 8 m DEM in the bucket's catalog"""
	try:
		return DEM_8M, stac(DEM_8M)
	except Exception as e:	# noqa: BLE001
		log('elevation: %s: %s; looking in the catalog' % (DEM_8M, e))
	cat = stac(ELEV + 'catalog.json')
	for l in cat.get('links', []):
		href = l.get('href', '')
		if l.get('rel') == 'child' and 'dem_8m' in href:
			url = urllib.parse.urljoin(ELEV + 'catalog.json', href)
			return url, stac(url)
	raise RuntimeError('no 8 m DEM collection in the catalog')


def env():
	import rasterio
	return rasterio.Env(GDAL_DISABLE_READDIR_ON_OPEN='EMPTY_DIR', CPL_VSIL_CURL_ALLOWED_EXTENSIONS='.tif,.tiff',
			    GDAL_HTTP_MAX_RETRY='4', GDAL_HTTP_RETRY_DELAY='2', AWS_NO_SIGN_REQUEST='YES')


def dem(out):
	import numpy as np
	import rasterio
	from rasterio.enums import Resampling
	from rasterio.transform import from_origin
	from rasterio.warp import reproject
	coll_url, coll = dem_collection()
	items = [urllib.parse.urljoin(coll_url, l['href']) for l in coll.get('links', []) if l.get('rel') == 'item']
	log('elevation: %s (%s), %d tiles' % (coll.get('title'), coll.get('license'), len(items)))
	w, s, e, n = BOX
	cols, rows = int(math.ceil((e - w) / RES)), int(math.ceil((n - s) / RES))
	mosaic = np.full((rows, cols), np.nan, dtype='float32')
	dst_t = from_origin(w, n, RES, RES)
	tiles = []
	with env():
		for k, item_url in enumerate(items):
			item = stac(item_url)
			bb = item.get('bbox')
			if bb and (bb[2] < w or bb[0] > e or bb[3] < s or bb[1] > n):
				continue
			asset = next((a for a in item.get('assets', {}).values()
				      if a.get('href', '').endswith(('.tiff', '.tif'))), None)
			if asset is None:
				continue
			href = urllib.parse.urljoin(item_url, asset['href'])
			with rasterio.open(href) as src:
				h, wd = max(1, src.height // DECIMATE), max(1, src.width // DECIMATE)
				a = src.read(1, out_shape=(h, wd), resampling=Resampling.average, masked=True)
				a = a.astype('float32').filled(np.nan)
				t = src.transform * src.transform.scale(src.width / wd, src.height / h)
				part = np.full((rows, cols), np.nan, dtype='float32')
				reproject(a, part, src_transform=t, src_crs=src.crs, dst_transform=dst_t, dst_crs='EPSG:4326',
					  src_nodata=np.nan, dst_nodata=np.nan, resampling=Resampling.average)
				fill = np.isnan(mosaic) & ~np.isnan(part)
				mosaic[fill] = part[fill]
				tiles.append((href, src.crs.to_string(), tuple(src.bounds)))
			if len(tiles) % 20 == 1:
				log('elevation: %d tiles read (item %d of %d)' % (len(tiles), k + 1, len(items)))
	log('elevation: %d tiles in the region, %d of %d pixels with a height, highest %.0f m' %
	    (len(tiles), int((~np.isnan(mosaic)).sum()), mosaic.size, float(np.nanmax(mosaic))))
	with rasterio.open(os.path.join(out, 'dem.tif'), 'w', driver='GTiff', width=cols, height=rows, count=1,
			   dtype='float32', crs='EPSG:4326', transform=dst_t, nodata=float('nan'), compress='deflate') as d:
		d.write(mosaic, 1)
	sources.append('dem.tif: %s (Toitu Te Whenua LINZ, %s), %s' % (coll.get('title'), coll.get('license'), coll_url))
	return tiles, mosaic, dst_t


def coarse_height(mosaic, t, lon, lat):
	import numpy as np
	c, r = int((lon - t.c) / t.a), int((lat - t.f) / t.e)
	win = mosaic[max(0, r - 1):r + 2, max(0, c - 1):c + 2]
	return None if win.size == 0 or np.all(np.isnan(win)) else float(np.nanmax(win))


def fine_heights(peaks, tiles):
	"""The highest 8 m pixel within 150 m of each peak: [(peak, height)]"""
	import rasterio
	from rasterio.warp import transform as wtransform
	from rasterio.windows import Window
	out = []
	by_crs = {}
	for href, crs, b in tiles:
		by_crs.setdefault(crs, []).append((href, b))
	with env():
		srcs = {}
		for crs, ts in by_crs.items():
			xs, ys = wtransform('EPSG:4326', crs, [p[3] for p in peaks], [p[2] for p in peaks])
			for p, x, y in zip(peaks, xs, ys):
				for href, b in ts:
					if not (b[0] <= x <= b[2] and b[1] <= y <= b[3]):
						continue
					src = srcs.get(href)
					if src is None:
						src = srcs[href] = rasterio.open(href)
					r, c = src.index(x, y)
					win = Window(c - 19, r - 19, 39, 39).intersection(Window(0, 0, src.width, src.height))
					a = src.read(1, window=win, masked=True)
					if a.count() > 0:
						out.append((p, int(round(float(a.max())))))
					break
		for src in srcs.values():
			src.close()
	return out


def place_names():
	"""(name, type, lat, lon) of every peak and town in the region: the Gazetteer, else GeoNames"""
	try:
		text = get(GAZ)
		rows = list(csv.DictReader(io.StringIO(text)))
		if not rows:
			raise RuntimeError('empty')
		keys = list(rows[0].keys())
		low = {k.lower(): k for k in keys}
		k_lat, k_lon = low.get('crd_latitude'), low.get('crd_longitude')
		k_type, k_name, k_status = low.get('feat_type'), low.get('name'), low.get('status')
		if not (k_lat and k_lon and k_type and k_name):
			raise RuntimeError('columns %s' % keys)
		log('gazetteer: %d names, columns %s' % (len(rows), keys))
		types, out = {}, []
		for r in rows:
			try:
				lat, lon = float(r[k_lat]), float(r[k_lon])
			except (TypeError, ValueError):
				continue
			if not inside(lon, lat):
				continue
			t = (r[k_type] or '').strip()
			types[t] = types.get(t, 0) + 1
			status = (r.get(k_status) or '') if k_status else ''
			if 'discontinued' in status.lower() or 'replaced' in status.lower():
				continue
			out.append((r[k_name], t, lat, lon))
		log('gazetteer: feature types in the region: %s' % sorted(types.items(), key=lambda x: -x[1])[:60])
		sources.append('peaks.csv, towns.csv: New Zealand Gazetteer (Toitu Te Whenua LINZ, CC BY 4.0), ' + GAZ)
		return out
	except Exception as e:	# noqa: BLE001
		log('gazetteer: FAILED: %s; GeoNames instead' % e)
	import zipfile
	data = get('https://download.geonames.org/export/dump/NZ.zip', binary=True)
	z = zipfile.ZipFile(io.BytesIO(data))
	codes = {'PK': 'Peak', 'PKS': 'Peak', 'MT': 'Mountain', 'MTS': 'Mountain', 'HLL': 'Hill', 'HLLS': 'Hill',
		 'VLC': 'Volcano', 'PPLC': 'City', 'PPLA': 'City', 'PPLA2': 'Town', 'PPL': 'Town'}
	out = []
	for line in z.read('NZ.txt').decode('utf-8').splitlines():
		f = line.split('\t')
		if len(f) < 15 or f[7] not in codes:
			continue
		lat, lon = float(f[4]), float(f[5])
		if inside(lon, lat) and (f[7] not in ('PPL', 'PPLA2') or int(f[14] or 0) >= 1000):
			out.append((f[1], codes[f[7]], lat, lon))
	sources.append('peaks.csv, towns.csv: GeoNames (CC BY 4.0), https://download.geonames.org/export/dump/NZ.zip')
	return out


def peaks_and_towns(out, tiles, mosaic, t):
	names = place_names()
	peaks, towns = [], []
	for name, typ, lat, lon in names:
		if typ.lower() in PEAK_TYPES:
			h = coarse_height(mosaic, t, lon, lat)
			if h is not None and h >= PEAK_MIN_M:
				peaks.append((name, typ, lat, lon))
		elif typ.lower() in TOWN_TYPES:
			towns.append((name, typ, lat, lon))
	log('names: %d peaks from %d m on the coarse DEM, %d towns' % (len(peaks), PEAK_MIN_M, len(towns)))
	heights = fine_heights(peaks, tiles)
	with open(os.path.join(out, 'peaks.csv'), 'w', newline='', encoding='utf-8') as f:
		wr = csv.writer(f)
		wr.writerow(['name', 'feat_type', 'crd_latitude', 'crd_longitude', 'height'])
		for (name, typ, lat, lon), h in heights:
			wr.writerow([name, typ, '%.6f' % lat, '%.6f' % lon, h])
	with open(os.path.join(out, 'towns.csv'), 'w', newline='', encoding='utf-8') as f:
		wr = csv.writer(f)
		wr.writerow(['name', 'feat_type', 'crd_latitude', 'crd_longitude'])
		for name, typ, lat, lon in towns:
			wr.writerow([name, typ, '%.6f' % lat, '%.6f' % lon])
	top = sorted(heights, key=lambda x: -x[1])[:20]
	log('names: %d peaks with 8 m heights; highest %s' % (len(heights), ', '.join('%s %d' % (p[0], h) for p, h in top)))


def query_layer(url):
	"""Every feature of an ArcGIS layer as GeoJSON in degrees, a page at a time"""
	feats, offset = [], 0
	while True:
		q = url.rstrip('/') + '/query?' + urllib.parse.urlencode({'where': '1=1', 'outFields': '*', 'outSR': '4326',
			'f': 'geojson', 'resultOffset': offset, 'resultRecordCount': 1000})
		page = json.loads(get(q))
		if 'error' in page:
			raise RuntimeError(json.dumps(page['error'])[:300])
		got = page.get('features', [])
		feats += got
		more = page.get('exceededTransferLimit') or page.get('properties', {}).get('exceededTransferLimit')
		if not got or (len(got) < 1000 and not more):
			return feats
		offset += len(got)


def huts(out):
	feats, used = None, None
	for how, url in DOC_HUTS:
		try:
			if how == 'item':
				svc = json.loads(get(url)).get('url')
				if not svc:
					raise RuntimeError('no service URL')
				svc = svc.rstrip('/')
				feats = query_layer(svc if svc[-1].isdigit() else svc + '/0')
			elif how == 'hub':
				svc = json.loads(get(url)).get('data', {}).get('attributes', {}).get('url')
				if not svc:
					raise RuntimeError('no service URL')
				feats = query_layer(svc)
			elif how == 'layer':
				feats = query_layer(url)
			else:
				feats = json.loads(get(url)).get('features', [])
			used = url
			break
		except Exception as e:	# noqa: BLE001
			log('huts: %s: %s' % (url, e))
	if not feats:
		raise RuntimeError('no source answered')
	keep = [f for f in feats if f.get('geometry') and f['geometry'].get('type') == 'Point' and
		inside(*f['geometry']['coordinates'][:2])]
	log('huts: %d from %s, %d in the box; fields %s' % (len(feats), used, len(keep), sorted(feats[0]['properties'])))
	cats = {}
	for f in keep:
		p = f['properties']
		k = (p.get('status') or p.get('Status'), p.get('category') or p.get('Category'))
		cats[k] = cats.get(k, 0) + 1
	log('huts: (status, category): %s' % sorted(cats.items(), key=lambda x: -x[1]))
	with open(os.path.join(out, 'huts.geojson'), 'w', encoding='utf-8') as f:
		json.dump({'type': 'FeatureCollection', 'features': keep}, f)
	sources.append('huts.geojson: DOC Huts (Department of Conservation, CC BY 4.0), ' + used)


def main():
	if len(sys.argv) != 2:
		print(__doc__)
		sys.exit(2)
	out = sys.argv[1]
	os.makedirs(out, exist_ok=True)
	natural_earth(out)
	try:
		huts(out)
	except Exception as e:	# noqa: BLE001
		log('huts: FAILED: %s' % e)
	tiles, mosaic, t = dem(out)
	try:
		peaks_and_towns(out, tiles, mosaic, t)
	except Exception as e:	# noqa: BLE001
		log('names: FAILED: %s' % e)
	with open(os.path.join(out, 'sources.txt'), 'w', encoding='utf-8') as f:
		f.write('\n'.join(sources) + '\n')
	log('sources:\n  ' + '\n  '.join(sources))


if __name__ == '__main__':
	main()
