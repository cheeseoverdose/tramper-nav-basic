// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The navigation map's built-in basemap (core/navigate/basemap.c, docs/spec/navigate.md 7) against its data
// (basemap_data.c, tools/gen_basemap.py): the header, every line and point decoded inside the region, the coast where
// the capes are, a tramping track past its hut, the culling by box, by class and by kind, the towns, peaks, huts and
// spot heights, and the water the rings make (the region's edge, the coast, the lakes) where it is known.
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
static const bm_box_t region = { E7(-41.96), E7(172.29), E7(-34.09), E7(178.96) };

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
	basemap_lines(&region, BM_CLASS_MAX, BM_KINDS_ALL, walk, &all);
	printf("lines: %u coast, %u lake, %u river, %u highway, %u road, %u track, %u edge vertices in %u lines\n",
	       all.vertices[BM_COAST], all.vertices[BM_LAKE], all.vertices[BM_RIVER], all.vertices[BM_ROAD_MAJOR],
	       all.vertices[BM_ROAD], all.vertices[BM_TRACK], all.vertices[BM_EDGE], all.lines);
	CHECK(all.vertices[BM_COAST] > 500);
	CHECK(all.vertices[BM_LAKE] > 20);
	CHECK(all.vertices[BM_RIVER] > 20);
	CHECK(all.vertices[BM_ROAD_MAJOR] > 20);
	CHECK(all.vertices[BM_TRACK] > 2000);
	CHECK(all.outside == 0);
	CHECK(all.bad_first == 0);
	// the region's outline, the one edge of the overview class (the finer ones go on round a river's area where the
	// tracks' reach cuts it)
	walk_t outline;
	memset(&outline, 0, sizeof outline);
	basemap_lines(&region, 0, BM_KIND(BM_EDGE), walk, &outline);
	CHECK(outline.vertices[BM_EDGE] >= 5 && outline.vertices[BM_EDGE] < 20);
	for (unsigned i = 0; i < NEARS; i++) {
		printf("  %s: %u m from the nearest vertex\n", nears[i].name, nears[i].best_m);
		CHECK(nears[i].best_m < 3000u);	// the deltas add up: a decoding slip would carry the line far off
	}
	// the overview class alone: less, the coast still there
	memset(&coarse, 0, sizeof coarse);
	basemap_lines(&region, 0, BM_KINDS_ALL, walk, &coarse);
	CHECK(total(&coarse) < total(&all));
	CHECK(coarse.vertices[BM_COAST] > 300);
	CHECK(coarse.vertices[BM_ROAD] == 0);
	// a box on Lake Taupo meets its shore; one out in the Pacific meets nothing
	memset(&taupo, 0, sizeof taupo);
	bm_box_t b = around(-38.80, 175.90, 0.15);
	basemap_lines(&b, 0, BM_KINDS_ALL, walk, &taupo);
	CHECK(taupo.vertices[BM_LAKE] > 0);
	memset(&sea, 0, sizeof sea);
	b = around(-36.20, 177.90, 0.15);
	basemap_lines(&b, BM_CLASS_MAX, BM_KINDS_ALL & ~BM_KIND(BM_EDGE), walk, &sea);
	CHECK(total(&sea) == 0);	// the region's edge alone, round everything
	// the kinds asked for alone
	walk_t water;
	memset(&water, 0, sizeof water);
	basemap_lines(&region, BM_CLASS_MAX, BM_KIND(BM_COAST) | BM_KIND(BM_LAKE) | BM_KIND(BM_EDGE), walk, &water);
	CHECK(water.vertices[BM_COAST] == all.vertices[BM_COAST] && water.vertices[BM_LAKE] == all.vertices[BM_LAKE] &&
	      water.vertices[BM_EDGE] == all.vertices[BM_EDGE] && total(&water) == water.vertices[BM_COAST] +
	      water.vertices[BM_LAKE] + water.vertices[BM_EDGE]);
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
	// a spot height, a bridge and a walkwire have no name; the others have one
	bool ok = p->kind == BM_SPOT || p->kind == BM_BRIDGE || p->kind == BM_WALKWIRE ? len == 0 : len >= 1 && len <= 24;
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
	basemap_lines(&b, BM_CLASS_MAX, BM_KINDS_ALL, near_seg, &s);
	printf("tracks: Mangatepopo Hut %.0f m from the nearest track\n", s.best);
	CHECK(s.best < 250.0);	// the Tongariro Northern Circuit and the Alpine Crossing start there
}

// Water at a point: the rings (the region's edge, the coast, the lakes) a ray west from it crosses, an odd number
typedef struct {
	double lat, lon;	// the point
	double plat, plon;	// the vertex before
	bool have;
	unsigned crossings;
} ray_t;

static bool ray_vertex(uint8_t kind, bool first, int32_t lat, int32_t lon, void *ctx)
{
	(void)kind;
	ray_t *r = ctx;
	double la = lat / 1e7, lo = lon / 1e7;
	if (!first && r->have && (r->plat > r->lat) != (la > r->lat)) {
		double x = r->plon + (lo - r->plon) * (r->lat - r->plat) / (la - r->plat);
		if (x < r->lon)
			r->crossings++;
	}
	r->have = true;
	r->plat = la;
	r->plon = lo;
	return true;
}

static const bm_box_t everywhere = { E7(-60.0), E7(160.0), E7(-20.0), E7(190.0) };
#define WATER_KINDS	(BM_KIND(BM_COAST) | BM_KIND(BM_LAKE) | BM_KIND(BM_EDGE))

static bool water_at(double lat, double lon, uint8_t cls)
{
	ray_t r;
	memset(&r, 0, sizeof r);
	r.lat = lat;
	r.lon = lon;
	basemap_lines(&everywhere, cls, WATER_KINDS, ray_vertex, &r);
	return (r.crossings & 1u) != 0;
}

// The rings close, however their lines are split or packed: every vertex is the end of an even number of edges. At
// every class: a scale draws the classes up to its own, and a ring whose lines were in two classes would be open at
// the coarser one, its water spilling along the rows
#define ENDS_SLOTS	65536u
static struct {
	int32_t lat[ENDS_SLOTS], lon[ENDS_SLOTS];
	uint16_t n[ENDS_SLOTS];
	bool used[ENDS_SLOTS];
} ends;
static struct {
	bool have;
	int32_t lat, lon;
	unsigned full;
} ends_walk;

static void end_add(int32_t lat, int32_t lon)
{
	uint32_t h = ((uint32_t)lat * 2654435761u ^ (uint32_t)lon * 40503u) & (ENDS_SLOTS - 1u);
	for (uint32_t k = 0; k < ENDS_SLOTS; k++, h = (h + 1u) & (ENDS_SLOTS - 1u)) {
		if (!ends.used[h]) {
			ends.used[h] = true;
			ends.lat[h] = lat;
			ends.lon[h] = lon;
		}
		if (ends.lat[h] == lat && ends.lon[h] == lon) {
			ends.n[h]++;
			return;
		}
	}
	ends_walk.full++;
}

static bool ends_vertex(uint8_t kind, bool first, int32_t lat, int32_t lon, void *ctx)
{
	(void)kind;
	(void)ctx;
	if (!first && ends_walk.have && !(lat == ends_walk.lat && lon == ends_walk.lon)) {
		end_add(ends_walk.lat, ends_walk.lon);
		end_add(lat, lon);
	}
	ends_walk.have = true;
	ends_walk.lat = lat;
	ends_walk.lon = lon;
	return true;
}

static void test_rings_close(void)
{
	for (uint8_t cls = 0; cls <= BM_CLASS_MAX; cls++) {
		memset(&ends, 0, sizeof ends);
		memset(&ends_walk, 0, sizeof ends_walk);
		basemap_lines(&everywhere, cls, WATER_KINDS, ends_vertex, NULL);
		unsigned odd = 0, vertices = 0;
		for (uint32_t i = 0; i < ENDS_SLOTS; i++) {
			vertices += ends.used[i] ? 1u : 0u;
			odd += ends.used[i] && (ends.n[i] & 1u) ? 1u : 0u;
		}
		printf("rings to class %u: %u vertices, %u at an odd number of edges\n", cls, vertices, odd);
		CHECK(ends_walk.full == 0 && vertices > 1000 && odd == 0);
	}
}

// The hunting areas (BM_HUNT), apart from the water: their rings close at every class, all of them at one (a coarser
// scale has every ring or none), and the header's flag says they are there
static void test_areas(void)
{
	walk_t at[BM_CLASS_MAX + 1];
	for (uint8_t cls = 0; cls <= BM_CLASS_MAX; cls++) {
		memset(&at[cls], 0, sizeof at[cls]);
		basemap_lines(&everywhere, cls, BM_KIND(BM_HUNT), walk, &at[cls]);
		memset(&ends, 0, sizeof ends);
		memset(&ends_walk, 0, sizeof ends_walk);
		basemap_lines(&everywhere, cls, BM_KIND(BM_HUNT), ends_vertex, NULL);
		unsigned odd = 0;
		for (uint32_t i = 0; i < ENDS_SLOTS; i++)
			odd += ends.used[i] && (ends.n[i] & 1u) ? 1u : 0u;
		CHECK(ends_walk.full == 0 && odd == 0);
	}
	uint32_t n = at[BM_CLASS_MAX].vertices[BM_HUNT];
	printf("hunting areas: %u vertices in %u lines\n", n, at[BM_CLASS_MAX].lines);
	CHECK(basemap_has_areas() == (n != 0));
	for (uint8_t cls = 0; cls < BM_CLASS_MAX; cls++)
		CHECK(at[cls].vertices[BM_HUNT] == 0 || at[cls].vertices[BM_HUNT] == n);
}

static void test_water(void)
{
	static const struct {
		const char *name;
		double lat, lon;
		bool water;
	} at[] = {
		{ "the Tasman Sea off Taranaki", -39.50, 173.20, true },
		{ "the Pacific off East Cape", -36.20, 177.90, true },
		{ "the Hauraki Gulf", -36.55, 175.10, true },
		{ "Cook Strait east of the cut", -41.50, 174.75, true },
		{ "the sea past Cape Reinga, in the region", -34.25, 172.70, true },
		{ "Lake Taupo", -38.80, 175.90, true },
		{ "Lake Rotoaira", -39.04941, 175.71032, true },
		{ "Lake Rotopounamu, 85 ha", -39.02664, 175.73829, true },
		{ "Upper Tama Lake, 32 ha", -39.18556, 175.62099, true },
		{ "Blue Lake on the Tongariro Crossing, 18 ha", -39.12425, 175.66067, true },
		{ "Hamilton", -37.787, 175.279, false },
		{ "Ruapehu", -39.283, 175.568, false },
		{ "Taihape", -39.68, 175.80, false },
		{ "Tokoroa", -38.22, 175.87, false },
		{ "Nelson, cut from the region", -41.27, 173.28, false },
		{ "the sea north of the region", -33.80, 173.00, false },
		{ "Boston", 42.36, -71.06, false },
	};
	for (unsigned i = 0; i < sizeof at / sizeof at[0]; i++) {
		bool w = water_at(at[i].lat, at[i].lon, BM_CLASS_MAX);
		if (w != at[i].water)
			printf("water: %s is %s\n", at[i].name, w ? "water" : "not water");
		CHECK(w == at[i].water);
	}
	// the overview class has the coast and the larger lakes: Taupo still water, Hamilton land; a tarn is water from
	// 2 km in (class 3), not at 10 km (class 2)
	CHECK(water_at(-38.80, 175.90, 0) && !water_at(-37.787, 175.279, 0));
	CHECK(water_at(-39.12425, 175.66067, 3) && !water_at(-39.12425, 175.66067, 2));	// Blue Lake, 18 ha
}

int main(void)
{
	CHECK(basemap_ok());
	CHECK(nav_basemap_size > 1000u);
	test_lines();
	test_points();
	test_tracks();
	test_rings_close();
	test_areas();
	test_water();
	printf("basemapTest: %d checks, %d failures\n", checks, failures);
	return failures != 0;
}
