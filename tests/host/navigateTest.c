// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The navigation core (core/navigate, docs/spec/navigate.md) on simulated NOR: the geometry, the track log (segments,
// the ring coming round, a clear, a restart), the trip computer, waypoints (marks, renames, deletes, the slots
// compacted when full) and power cuts in the middle of a write.
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "board.h"
#include "navigate/navigate.h"
#include "navigate/nav_geo.h"
#include "storage/storage.h"
#include "sim/sim_flash.h"

static int failures, checks;

#define CHECK(cond)                                                                                                \
	do {                                                                                                       \
		checks++;                                                                                          \
		if (!(cond)) {                                                                                     \
			failures++;                                                                                \
			printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                     \
		}                                                                                                  \
	} while (0)

void storage_lock(void) { }
void storage_unlock(void) { }
void storage_quick_lock(void) { }
void storage_quick_unlock(void) { }

// The settings ring and journal the storage layer needs, then the navigation area: 8 sectors of its own and 4 of
// track (3 x 255 points held)
#define NAV_ADDR	0x10000u
#define NAV_SECTORS	12u
#define FLASH_SIZE	(NAV_ADDR + NAV_SECTORS * 4096u)
static const hal_flash_map_t map = {
	.settings_addr = 0x01000u, .settings_size = 0x02000u, .journal_addr = 0x03000u,
	.openfw_eeprom = 0, .openfw_flash = 0x08000u, .openfw_end = 0x10000u,
	.navigate_addr = NAV_ADDR, .navigate_size = NAV_SECTORS * 4096u,
};
static band_t test_band = { .lo_hz = 10000000u, .hi_hz = 999999999u, .tx = true };
const board_t board = { .name = "navigate-test", .bands = &test_band, .band_count = 1u, .flash = &sim_flash };

// Christchurch, New Zealand, and how far 1e-7 degree goes there
#define LAT0	-435321000
#define LON0	1726362000

static uint32_t now = 1000;

static nav_fix_t fix_at(int32_t east_m, int32_t north_m, uint16_t kmh, uint16_t course)
{
	nav_fix_t f;
	nav_move(LAT0, LON0, east_m * 10, north_m * 10, &f.lat, &f.lon);
	f.alt_m = 20;
	f.speed_kmh = kmh;
	f.course = kmh == 0 ? NAV_COURSE_NONE : course;
	f.time = 850000000u + now / 1000u;
	return f;
}

// A fix a second (and the poll), as the housekeeping task gives them
static void feed(const nav_fix_t *f)
{
	now += 1000u;
	navigate_fix(f, now);
	navigate_poll(now);
}

static void quiet(uint32_t seconds)
{
	for (uint32_t i = 0; i < seconds; i++) {
		now += 1000u;
		navigate_fix(NULL, now);
		navigate_poll(now);
	}
}

static nav_view_t view(void)
{
	nav_view_t v;
	navigate_view(&v);
	return v;
}

static bool count_pt(const nav_point_t *p, void *ctx)
{
	(void)p;
	(*(uint32_t *)ctx)++;
	return true;
}

static uint32_t points(void)
{
	uint32_t n = 0;
	(void)navigate_track_each(100000u, count_pt, &n);
	return n;
}

typedef struct {
	nav_point_t pts[1024];
	uint32_t n;
} pts_t;

static bool keep_pt(const nav_point_t *p, void *ctx)
{
	pts_t *k = ctx;
	if (k->n < 1024u)
		k->pts[k->n++] = *p;
	return true;
}

static void test_geo(void)
{
	int32_t lat, lon;
	// a degree of latitude is 111.195 km on the sphere
	CHECK(nav_distance_m(LAT0, LON0, LAT0 + 10000000, LON0) >= 111190u &&
	      nav_distance_m(LAT0, LON0, LAT0 + 10000000, LON0) <= 111200u);
	CHECK(nav_bearing(LAT0, LON0, LAT0 + 1000000, LON0) == 0);
	CHECK(nav_bearing(LAT0, LON0, LAT0 - 1000000, LON0) == 180);
	CHECK(nav_bearing(LAT0, LON0, LAT0, LON0 + 1000000) == 90);
	CHECK(nav_bearing(LAT0, LON0, LAT0, LON0 - 1000000) == 270);
	// a degree of longitude at 43.5 S is cos(43.5) of that: 80.65 km
	uint32_t d = nav_distance_m(LAT0, LON0, LAT0, LON0 + 10000000);
	CHECK(d >= 80500u && d <= 80800u);
	// a step there and back
	nav_move(LAT0, LON0, 12340, -5670, &lat, &lon);
	int32_t e, n;
	nav_offset_dm(LAT0, LON0, lat, lon, &e, &n);
	CHECK(abs(e - 12340) <= 2 && abs(n + 5670) <= 2);
	CHECK(nav_distance_m(LAT0, LON0, lat, lon) == 1358u);	// sqrt(1234^2 + 567^2)
	// north-east at 45 degrees, and across the 180th meridian the short way
	nav_move(LAT0, LON0, 10000, 10000, &lat, &lon);
	CHECK(nav_bearing(LAT0, LON0, lat, lon) == 45);
	CHECK(nav_distance_m(0, 1799990000, 0, -1799990000) < 2300u);
	CHECK(nav_bearing(0, 1799990000, 0, -1799990000) == 90);
	CHECK(nav_isqrt64(1000000000000ull) == 1000000u);
	CHECK(nav_cos_q14(60) == 8192 && nav_sin_q14(30) == 8192 && nav_cos_q14(180) == -16384);
}

static void fresh(void)
{
	sim_flash_create(FLASH_SIZE, &map);
	CHECK(storage_init());
	CHECK(navigate_init(now));
}

static void test_track(void)
{
	fresh();
	nav_view_t v = view();
	CHECK(v.ready && v.points == 0 && v.wpt_count == 0 && v.log_on && !v.fix);
	CHECK(v.capacity == 3u * 255u);
	// Walking east at 1 m/s (4 km/h) for 300 s: a point every 15 m or so, the first one a segment start
	for (int32_t s = 0; s < 300; s++) {
		nav_fix_t f = fix_at(s, 0, 4, 90);
		feed(&f);
	}
	v = view();
	CHECK(v.fix && v.moving);
	CHECK(v.points >= 18 && v.points <= 21);
	CHECK(points() == v.points);
	CHECK(v.trip.odo_m >= 290 && v.trip.odo_m <= 300);
	CHECK(v.trip.moving_s >= 297 && v.trip.moving_s <= 300 && v.trip.stopped_s == 0);
	CHECK(v.trip.max_kmh == 4 && v.trip.alt_max == 20 && v.trip.alt_min == 20);
	pts_t *k = calloc(1, sizeof *k);
	(void)navigate_track_each(1024u, keep_pt, k);
	CHECK(k->n == v.points && k->pts[k->n - 1].seg_start && !k->pts[0].seg_start);
	int32_t e, n;
	nav_offset_dm(LAT0, LON0, k->pts[0].lat, k->pts[0].lon, &e, &n);
	CHECK(e > 2700 && e < 3000);	// the newest first: near 285-299 m east
	nav_point_t first;
	CHECK(navigate_track_oldest(&first) && first.seg_start && first.lat == k->pts[k->n - 1].lat);
	// Standing still with the GPS wandering a few meters: after the point where the walk ended, nothing more is
	// logged, and the odometer doesn't move
	for (int32_t s = 0; s < 10; s++) {
		nav_fix_t f = fix_at(300 + (s % 7) - 3, (s % 5) - 2, 0, 0);
		feed(&f);
	}
	uint32_t before = view().points, odo = view().trip.odo_m;
	for (int32_t s = 10; s < 600; s++) {
		nav_fix_t f = fix_at(300 + (s % 7) - 3, (s % 5) - 2, 0, 0);
		feed(&f);
	}
	v = view();
	CHECK(v.points == before && v.trip.odo_m == odo && !v.moving);
	CHECK(v.trip.stopped_s >= 598);
	// No fix for over a minute: the next point starts a new segment
	quiet(61);
	CHECK(!view().fix);
	nav_fix_t f = fix_at(400, 0, 4, 90);
	feed(&f);
	memset(k, 0, sizeof *k);
	(void)navigate_track_each(1u, keep_pt, k);
	CHECK(k->n == 1 && k->pts[0].seg_start);
	// A restart finds the same track
	uint32_t total = view().points;
	CHECK(navigate_init(now));
	CHECK(view().points == total && points() == total);
	// Clear: nothing shown, and a restart doesn't bring it back; the next point is the new track's first
	navigate_track_clear();
	navigate_poll(now);
	CHECK(view().points == 0 && points() == 0);
	CHECK(!navigate_track_oldest(&first));
	navigate_flush(now);
	CHECK(navigate_init(now));
	CHECK(view().points == 0 && points() == 0);
	for (int32_t s = 0; s < 60; s++) {
		f = fix_at(500 + s, 0, 4, 90);
		feed(&f);
	}
	CHECK(view().points >= 3 && points() == view().points);
	CHECK(navigate_track_oldest(&first) && first.seg_start);
	// The ring comes round: 3000 points through 4 sectors; the newest stay, in order, the count stays honest
	navigate_track_clear();
	navigate_poll(now);
	for (int32_t s = 0; s < 3000; s++) {
		f = fix_at(1000 + s * 20, 0, 72, 90);	// 20 m a second
		now += 1000u;
		navigate_fix(&f, now);
	}
	v = view();
	CHECK(v.points > v.capacity && v.points <= v.capacity + 255u);	// the full sectors and the one filling
	CHECK(points() == v.points);
	memset(k, 0, sizeof *k);
	(void)navigate_track_each(1024u, keep_pt, k);
	bool ordered = true;
	for (uint32_t i = 1; i < k->n; i++) {
		nav_offset_dm(k->pts[i].lat, k->pts[i].lon, k->pts[i - 1].lat, k->pts[i - 1].lon, &e, &n);
		ordered = ordered && e > 0;	// each newer one further east
	}
	CHECK(ordered);
	CHECK(navigate_track_oldest(&first) && first.lon == k->pts[k->n - 1].lon);
	CHECK(navigate_init(now) && view().points == v.points);
	CHECK(sim_flash_violations() == 0);
	free(k);
}

typedef struct {
	uint16_t numbers[600];
	uint16_t n;
} nums_t;

static bool keep_num(const nav_wpt_t *w, void *ctx)
{
	nums_t *k = ctx;
	if (k->n < 600)
		k->numbers[k->n++] = w->number;
	return true;
}

static void test_waypoints(void)
{
	fresh();
	CHECK(navigate_mark(NULL) == 0 && view().last_error == NAV_ERR_NO_FIX);
	nav_fix_t f = fix_at(0, 0, 0, 0);
	feed(&f);
	CHECK(navigate_mark(NULL) == 1);
	CHECK(navigate_mark(NULL) == 0 && view().last_error == NAV_ERR_BUSY);	// one at a time: the poll writes it
	navigate_poll(now);
	nav_view_t v = view();
	CHECK(v.wpt_count == 1 && v.marked == 1);
	nav_wpt_t w;
	CHECK(navigate_wpt_find(1, &w) && strcmp(w.name, "001") == 0 && w.lat == f.lat && w.alt_m == 20);
	CHECK(navigate_wpt_at(w.slot, &w) && w.number == 1);
	f = fix_at(100, 0, 0, 0);
	feed(&f);
	CHECK(navigate_mark("HUT") == 2);
	navigate_poll(now);
	CHECK(navigate_mark(NULL) == 3);
	navigate_poll(now);
	CHECK(view().wpt_count == 3 && navigate_wpt_find(2, &w) && strcmp(w.name, "HUT") == 0);
	// Go to, rename it there, delete it: the target follows
	CHECK(navigate_goto_wpt(2));
	v = view();
	CHECK(v.target.kind == NAV_TARGET_WPT && v.target.number == 2 && strcmp(v.target.name, "HUT") == 0);
	CHECK(navigate_wpt_rename(2, "Hut East"));
	navigate_poll(now);
	CHECK(navigate_wpt_find(2, &w) && strcmp(w.name, "Hut East") == 0 && view().wpt_count == 3);
	CHECK(strcmp(view().target.name, "Hut East") == 0);
	CHECK(navigate_wpt_delete(2));
	navigate_poll(now);
	v = view();
	CHECK(v.wpt_count == 2 && !navigate_wpt_find(2, &w) && v.target.kind == NAV_TARGET_NONE);
	CHECK(!navigate_goto_wpt(2) && view().last_error == NAV_ERR_NOT_FOUND);
	// The target and the settings survive a restart
	CHECK(navigate_goto_wpt(3));
	navigate_set_zoom(7);
	navigate_set_log(false);
	navigate_poll(now);
	now += 3000u;
	navigate_poll(now);	// saved SAVE_SOON_MS after the change
	CHECK(navigate_init(now));
	v = view();
	CHECK(v.target.kind == NAV_TARGET_WPT && v.target.number == 3 && v.zoom == 7 && !v.log_on && v.wpt_count == 2);
	navigate_set_log(true);
	// Up to the limit: 500, then Full; delete 100 and mark 100 more, which needs the deleted slots back (compaction
	// through the journal)
	feed(&f);
	while (view().wpt_count < NAV_WPT_MAX) {
		CHECK(navigate_mark(NULL) != 0);
		navigate_poll(now);
	}
	CHECK(navigate_mark(NULL) == 0 && view().last_error == NAV_ERR_FULL);
	nums_t *k = calloc(1, sizeof *k);
	CHECK(navigate_wpt_each(keep_num, k) == NAV_WPT_MAX && k->n == NAV_WPT_MAX);
	for (int i = 0; i < 100; i++) {
		CHECK(navigate_wpt_delete(k->numbers[i * 3]));
		navigate_poll(now);
	}
	CHECK(view().wpt_count == NAV_WPT_MAX - 100);
	uint32_t errors = view().error_serial;
	for (int i = 0; i < 100; i++) {
		CHECK(navigate_mark(NULL) != 0);
		navigate_poll(now);
	}
	CHECK(view().wpt_count == NAV_WPT_MAX && view().error_serial == errors);
	memset(k, 0, sizeof *k);
	CHECK(navigate_wpt_each(keep_num, k) == NAV_WPT_MAX);
	bool unique = true;
	for (int i = 0; i < k->n; i++)
		for (int j = i + 1; j < k->n; j++)
			unique = unique && k->numbers[i] != k->numbers[j];
	CHECK(unique);
	CHECK(navigate_init(now) && view().wpt_count == NAV_WPT_MAX);
	CHECK(sim_flash_violations() == 0);
	free(k);
}

// A cut at every unit of a waypoint write and a track sector opening: after the power comes back, the store is as it
// was or as it would be, never broken
static void test_cuts(void)
{
	for (uint32_t cut = 1; cut < 80; cut++) {
		fresh();
		nav_fix_t f = fix_at(0, 0, 0, 0);
		feed(&f);
		CHECK(navigate_mark(NULL) == 1);
		navigate_poll(now);
		CHECK(navigate_mark(NULL) == 2);
		sim_flash_cut_after(cut);
		navigate_poll(now);
		sim_flash_power_on();
		CHECK(storage_init());
		CHECK(navigate_init(now));
		uint16_t n = view().wpt_count;
		nav_wpt_t w;
		CHECK((n == 1 || n == 2) && navigate_wpt_find(1, &w) && strcmp(w.name, "001") == 0);
		// and the store carries on
		feed(&f);
		uint16_t m = navigate_mark(NULL);
		navigate_poll(now);
		CHECK(m != 0 && view().wpt_count == n + 1u && navigate_wpt_find(m, &w));
	}
	// The track: a cut while the ring opens its next sector
	for (uint32_t cut = 1; cut < 40; cut += 3) {
		fresh();
		for (int32_t s = 0; s < 300; s++) {	// fills the first sector (255 points at 20 m)
			nav_fix_t f = fix_at(s * 20, 0, 72, 90);
			now += 1000u;
			navigate_fix(&f, now);
		}
		uint32_t before = view().points;
		sim_flash_cut_after(cut);
		for (int32_t s = 300; s < 320; s++) {
			nav_fix_t f = fix_at(s * 20, 0, 72, 90);
			now += 1000u;
			navigate_fix(&f, now);
		}
		sim_flash_power_on();
		CHECK(storage_init());
		CHECK(navigate_init(now));
		// a point torn by the cut takes its slot but doesn't read: the count may be one over
		uint32_t after = view().points, readable = points();
		CHECK(after + 255u >= before && after <= before + 20u);
		if (!(readable == after || readable + 1u == after))
			printf("cut %u: count %u, readable %u\n", cut, after, readable);
		CHECK(readable == after || readable + 1u == after);
		nav_fix_t f = fix_at(9000, 0, 72, 90);
		feed(&f);
		CHECK(view().points == after + 1u);
	}
}

int main(void)
{
	test_geo();
	test_track();
	test_waypoints();
	test_cuts();
	sim_flash_free();
	printf("navigateTest: %d checks, %d failures\n", checks, failures);
	return failures ? 1 : 0;
}
