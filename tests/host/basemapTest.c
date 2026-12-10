// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The navigation map's built-in basemap (core/navigate/basemap.c, docs/spec/navigate.md 7) against its data
// (basemap_data.c, tools/gen_basemap.py): the header, every line and point decoded inside the region, the coast where
// the capes are, a tramping track past its hut, the culling by box and by class, the towns, peaks, huts and spot
// heights, and the height grid looked up in any order.
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "navigate/basemap.h"
#include "navigate/nav_geo.h"

static int failures, checks;

#define CHECK(cond)                                                                                                \
	do {                                                                                                       \
		checks++;                                                                                          \
		if (!(cond)) {                                                                                     \
			failures++;                                                                                \
			printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                     \
		}                                                                                                  \
	} while (0)

#define E7(d)	((int32_t)((d) * 1e7))

// The region (tools/gen_basemap.py REGION_BOX) with a little room: a vertex rounds to the step
static const bm_box_t region = { E7(-41.71), E7(172.54), E7(-34.34), E7(178.71) };

// Places a line passes near: the capes on the coast, Lake Taupo's shore
typedef struct {
	const char *name;
	uint8_t kind;
	int32_t lat, lon;
	uint32_t best_m;
} near_t;

static near_t nears[] = {
	{ "Cape Reinga", BM_COAST, E7(-34.4275), E7(172.6800), UINT32_MAX },
	{ "East Cape", BM_COAST, E7(-37.6890), E7(178.5480), UINT32_MAX },
	{ "Cape Palliser", BM_COAST, E7(-41.6120), E7(175.2900), UINT32_MAX },
	{ "Cape Egmont", BM_COAST, E7(-39.2770), E7(173.7550), UINT32_MAX },
	{ "Lake Taupo, Taupo", BM_LAKE, E7(-38.6940), E7(176.0700), UINT32_MAX },
};
#define NEARS	(sizeof nears / sizeof nears[0])

typedef struct {
	uint32_t vertices[8], lines, outside, bad_first;
	bool started;
} walk_t;

static bool walk(uint8_t kind, bool first, int32_t lat, int32_t lon, void *ctx)
{
	walk_t *w = ctx;
	if (kind < 8)
		w->vertices[kind]++;
	if (first)
		w->lines++;
	else if (!w->started)
		w->bad_first++;	// a line's first vertex comes first
	w->started = true;
	if (lat < region.lat0 || lat > region.lat1 || lon < region.lon0 || lon > region.lon1)
		w->outside++;
	for (unsigned i = 0; i < NEARS; i++) {
		if (nears[i].kind != kind)
			continue;
		uint32_t d = nav_distance_m(lat, lon, nears[i].lat, nears[i].lon);
		if (d < nears[i].best_m)
			nears[i].best_m = d;
	}
	return true;
}

static uint32_t total(const walk_t *w)
{
	uint32_t n = 0;
	for (unsigned k = 0; k < 8; k++)
		n += w->vertices[k];
	return n;
}

static bm_box_t around(double lat, double lon, double half_deg)
{
	bm_box_t b = { E7(lat - half_deg), E7(lon - half_deg), E7(lat + half_deg), E7(lon + half_deg) };
	return b;
}

static void test_lines(void)
{
	walk_t all, coarse, taupo, sea;
	memset(&all, 0, sizeof all);
	basemap_lines(&region, BM_CLASS_MAX, walk, &all);
	printf("lines: %u coast, %u lake, %u river, %u highway, %u road, %u track vertices in %u lines\n",
	       all.vertices[BM_COAST], all.vertices[BM_LAKE], all.vertices[BM_RIVER], all.vertices[BM_ROAD_MAJOR],
	       all.vertices[BM_ROAD], all.vertices[BM_TRACK], all.lines);
	CHECK(all.vertices[BM_COAST] > 500);
	CHECK(all.vertices[BM_LAKE] > 20);
	CHECK(all.vertices[BM_RIVER] > 20);
	CHECK(all.vertices[BM_ROAD_MAJOR] > 20);
	CHECK(all.vertices[BM_TRACK] > 2000);
	CHECK(all.outside == 0);
	CHECK(all.bad_first == 0);
	CHECK(all.vertices[6] + all.vertices[7] == 0);
	for (unsigned i = 0; i < NEARS; i++) {
		printf("  %s: %u m from the nearest vertex\n", nears[i].name, nears[i].best_m);
		CHECK(nears[i].best_m < 3000u);	// the deltas add up: a decoding slip would carry the line far off
	}
	// the overview class alone: less, the coast still there
	memset(&coarse, 0, sizeof coarse);
	basemap_lines(&region, 0, walk, &coarse);
	CHECK(total(&coarse) < total(&all));
	CHECK(coarse.vertices[BM_COAST] > 300);
	CHECK(coarse.vertices[BM_ROAD] == 0);
	// a box on Lake Taupo meets its shore; one out in the Pacific meets nothing
	memset(&taupo, 0, sizeof taupo);
	bm_box_t b = around(-38.80, 175.90, 0.15);
	basemap_lines(&b, 0, walk, &taupo);
	CHECK(taupo.vertices[BM_LAKE] > 0);
	memset(&sea, 0, sizeof sea);
	b = around(-36.20, 177.90, 0.15);
	basemap_lines(&b, BM_CLASS_MAX, walk, &sea);
	CHECK(total(&sea) == 0);
}

// Every point, and the ones a test looks for
typedef struct {
	uint32_t n[4], outside, bad_name, out_of_order, bad_spot;
	uint8_t last_cls;
	int32_t last_lat;
	bool spots, wellington, ruapehu, taupo_hut_near;
	uint16_t ruapehu_m, spot_max_m;
} pts_t;

static bool pts(const bm_point_t *p, void *ctx)
{
	pts_t *t = ctx;
	if (p->kind < 4)
		t->n[p->kind]++;
	if (p->kind == BM_SPOT && !t->spots) {
		t->spots = true;	// the spot heights after the named points, their classes from 2 again
		t->last_cls = 0;
		t->last_lat = INT32_MIN;
	}
	if (p->cls < t->last_cls || (p->kind != BM_SPOT && t->spots))
		t->out_of_order++;	// by class, so a query stops at the first finer one
	if (p->kind == BM_SPOT) {
		// by class, and in a class by latitude; classes 2 and 3 only, a height but no name
		if (p->cls == t->last_cls && p->lat < t->last_lat)
			t->out_of_order++;
		if (p->cls < 2 || p->height == 0 || p->height > 2800 || p->name[0] != '\0')
			t->bad_spot++;
		t->last_lat = p->lat;
		if (p->height > t->spot_max_m)
			t->spot_max_m = p->height;
	}
	t->last_cls = p->cls;
	if (p->lat < region.lat0 || p->lat > region.lat1 || p->lon < region.lon0 || p->lon > region.lon1)
		t->outside++;
	size_t len = strlen(p->name);
	bool ok = p->kind == BM_SPOT || (len >= 1 && len <= 24);
	for (size_t i = 0; i < len; i++)
		ok = ok && p->name[i] >= 0x20 && p->name[i] < 0x7F;
	if (!ok)
		t->bad_name++;
	if (p->kind == BM_TOWN && strcmp(p->name, "Wellington") == 0 && p->cls == 0 &&
	    nav_distance_m(p->lat, p->lon, E7(-41.2865), E7(174.7762)) < 5000u)
		t->wellington = true;
	if (p->kind == BM_PEAK && strstr(p->name, "Ruapehu") != NULL &&
	    nav_distance_m(p->lat, p->lon, E7(-39.2830), E7(175.5680)) < 3000u) {
		t->ruapehu = true;
		t->ruapehu_m = p->height;
	}
	if (p->kind == BM_HUT && nav_distance_m(p->lat, p->lon, E7(-39.20), E7(175.60)) < 15000u)
		t->taupo_hut_near = true;	// a hut on the Tongariro or Ruapehu circuits
	return true;
}

static bool count_pts(const bm_point_t *p, void *ctx)
{
	(void)p;
	(*(uint32_t *)ctx)++;
	return true;
}

static bool count_spots(const bm_point_t *p, void *ctx)
{
	if (p->kind == BM_SPOT)
		(*(uint32_t *)ctx)++;
	return true;
}

static void test_points(void)
{
	pts_t t;
	memset(&t, 0, sizeof t);
	basemap_points(&region, BM_CLASS_MAX, pts, &t);
	printf("points: %u towns, %u peaks, %u huts, %u spot heights (the highest %u m); Ruapehu %u m\n", t.n[BM_TOWN],
	       t.n[BM_PEAK], t.n[BM_HUT], t.n[BM_SPOT], t.spot_max_m, t.ruapehu_m);
	CHECK(t.n[BM_TOWN] >= 30);
	CHECK(t.n[BM_PEAK] >= 800);
	CHECK(t.n[BM_HUT] >= 50);
	CHECK(t.n[BM_SPOT] >= 2000 && t.bad_spot == 0 && t.spot_max_m >= 1500u);
	CHECK(t.outside == 0);
	CHECK(t.bad_name == 0);
	CHECK(t.out_of_order == 0);
	// the spot heights by class: none at class 1, more at 3 than at 2
	uint32_t c1 = 0, c2 = 0, c3 = 0;
	basemap_points(&region, 1, count_spots, &c1);
	basemap_points(&region, 2, count_spots, &c2);
	basemap_points(&region, 3, count_spots, &c3);
	CHECK(c1 == 0 && c2 > 0 && c3 > 2 * c2);
	CHECK(t.wellington);
	CHECK(t.ruapehu && t.ruapehu_m >= 2700u && t.ruapehu_m <= 2800u);
	CHECK(t.taupo_hut_near);
	// a box: Wellington's towns, none of Auckland's; finer classes add to it
	uint32_t wgtn0 = 0, wgtn3 = 0, far = 0;
	bm_box_t b = around(-41.29, 174.78, 0.05);
	basemap_points(&b, 0, count_pts, &wgtn0);
	basemap_points(&b, BM_CLASS_MAX, count_pts, &wgtn3);
	CHECK(wgtn0 >= 1 && wgtn3 >= wgtn0);
	b = around(-38.00, 178.62, 0.05);	// at sea off Tolaga Bay
	basemap_points(&b, BM_CLASS_MAX, count_pts, &far);
	CHECK(far == 0);
	// the spot heights go where people walk first: the Tararua Range has a few in every 10 km
	uint32_t tararua = 0;
	b = around(-40.85, 175.45, 0.1);
	basemap_points(&b, BM_CLASS_MAX, count_spots, &tararua);
	printf("points: %u spot heights in the Tararua Range by Mitre (22 x 17 km)\n", tararua);
	CHECK(tararua >= 10);
}

// A tramping track passes its hut: the nearest of the tracks' segments to a point, meters
typedef struct {
	int32_t lat, lon;
	bool have;
	double x, y;	// the vertex before, meters east and north of the point
	double best;
} seg_near_t;

static bool near_seg(uint8_t kind, bool first, int32_t lat, int32_t lon, void *ctx)
{
	seg_near_t *s = ctx;
	if (kind != BM_TRACK) {
		s->have = false;
		return true;
	}
	int32_t e, n;
	nav_offset_dm(s->lat, s->lon, lat, lon, &e, &n);
	double x = e / 10.0, y = n / 10.0;
	if (!first && s->have) {
		double dx = x - s->x, dy = y - s->y, l2 = dx * dx + dy * dy;
		double t = l2 > 0 ? -(s->x * dx + s->y * dy) / l2 : 0;
		t = t < 0 ? 0 : t > 1 ? 1 : t;
		double d = hypot(s->x + t * dx, s->y + t * dy);
		if (d < s->best)
			s->best = d;
	}
	s->have = true;
	s->x = x;
	s->y = y;
	return true;
}

static bool find_hut(const bm_point_t *p, void *ctx)
{
	seg_near_t *s = ctx;
	if (p->kind != BM_HUT || strcmp(p->name, "Mangatepopo") != 0)
		return true;
	s->lat = p->lat;
	s->lon = p->lon;
	return false;
}

static void test_tracks(void)
{
	seg_near_t s;
	memset(&s, 0, sizeof s);
	s.best = 1e9;
	basemap_points(&region, BM_CLASS_MAX, find_hut, &s);
	CHECK(s.lat != 0);
	bm_box_t b = { s.lat - 100000, s.lon - 100000, s.lat + 100000, s.lon + 100000 };
	basemap_lines(&b, BM_CLASS_MAX, near_seg, &s);
	printf("tracks: Mangatepopo Hut %.0f m from the nearest track\n", s.best);
	CHECK(s.best < 250.0);	// the Tongariro Northern Circuit and the Alpine Crossing start there
}

// The cell a point is in
static uint8_t band_at(const bm_grid_t *g, double lat, double lon)
{
	int32_t col = (E7(lon) - g->lon0) / g->cell_lon, row = (E7(lat) - g->lat0) / g->cell_lat;
	return basemap_band(col, row);
}

static void test_grid(void)
{
	bm_grid_t g;
	CHECK(basemap_grid(&g));
	printf("grid: %u x %u cells of %d x %d (1e-7 degree), %u bands\n", g.cols, g.rows, (int)g.cell_lat, (int)g.cell_lon,
	       g.bands);
	CHECK(g.cols > 100 && g.rows > 100);
	CHECK(g.bands == 8);
	CHECK(basemap_band_floor(1) == 0 && basemap_band_floor(2) == 200 && basemap_band_floor(4) == 600 &&
	      basemap_band_floor(7) == 1200);
	CHECK(band_at(&g, -39.2830, 175.5680) == 7);	// Ruapehu
	CHECK(band_at(&g, -40.8370, 175.4410) >= 4);	// the Tararua Range by Mitre: 600 m and up
	CHECK(band_at(&g, -37.7870, 175.2790) == 1);	// Hamilton
	CHECK(band_at(&g, -39.5000, 173.2000) == 0);	// the Tasman Sea off Taranaki
	CHECK(band_at(&g, -36.2000, 177.9000) == 0);	// the Pacific
	CHECK(basemap_band(-1, 0) == 0 && basemap_band(0, -1) == 0);
	CHECK(basemap_band(g.cols, 0) == 0 && basemap_band(0, g.rows) == 0);
	// Each row read forwards, backwards and two rows at a time (the cursors) gives the same bands
	static uint8_t fwd[4096];
	uint32_t land = 0, bad = 0;
	for (int32_t r = 0; r < g.rows; r++) {
		for (int32_t c = 0; c < g.cols && c < 4096; c++) {
			fwd[c] = basemap_band(c, r);
			if (fwd[c] != 0)
				land++;
			if (fwd[c] >= g.bands)
				bad++;
		}
		for (int32_t c = g.cols - 1; c >= 0; c--) {
			if (c < 4096 && basemap_band(c, r) != fwd[c])
				bad++;
			if (r + 1 < g.rows)
				(void)basemap_band(c, r + 1);	// the other cursor between
		}
	}
	printf("grid: %u land cells\n", land);
	CHECK(bad == 0);
	CHECK(land > (uint32_t)g.cols * g.rows / 8u);
}

int main(void)
{
	CHECK(basemap_ok());
	CHECK(nav_basemap_size > 1000u);
	test_lines();
	test_points();
	test_tracks();
	test_grid();
	printf("basemapTest: %d checks, %d failures\n", checks, failures);
	return failures != 0;
}
