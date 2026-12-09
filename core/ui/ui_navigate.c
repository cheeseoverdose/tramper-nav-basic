// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// Navigation, eTrex style (docs/spec/navigate.md 6). SCR_NAV has three pages: Map, Pointer and Trip, turned with Left /
// Right or the knob (the digits 1-3 go to one). OK marks a waypoint where the radio is (a long OK names it first), #
// opens the navigation menu.
//
// Map: a blank plot, north up, centered on the radio: the track log as a line, waypoints as squares with their names,
// a dashed line to the go-to target, the radio as an arrow when it moves (a dot when it doesn't), a scale bar; Up /
// Down zoom. Pointer: an arrow to the target relative to the way the radio moves (it has no compass, so the arrow
// needs movement; standing still the page gives the bearing in degrees), the distance, the bearing, the speed and the
// time to go. Trip: the trip computer.
//
// Nothing here keeps the track or the waypoints: every draw reads them from the flash (ui_svc_nav_*), the newest
// MAP_POINTS points of the track. The waypoint list keeps LIST_MAX slots, nearest first.
#include "config.h"
#if CONFIG_NAVIGATE
#include <string.h>
#include "ui_nav.h"
#include "fmt.h"
#include "i18n.h"
#include "navigate/nav_geo.h"

enum { PG_MAP, PG_POINTER, PG_TRIP, PG_COUNT };
static const tr_id_t page_names[PG_COUNT] = { TRN(NAV_TITLE_MAP, "Map"), TRN(NAV_TITLE_POINTER, "Pointer"),
	TRN(NAV_TITLE_TRIP, "Trip") };
static uint8_t page;

// The map's scales: the scale bar's meters at each zoom; the bar is BAR_PX long
static const uint32_t zoom_m[NAV_ZOOM_COUNT] = { 20u, 50u, 100u, 200u, 500u, 1000u, 2000u, 5000u, 10000u, 20000u,
	50000u, 100000u };
#define BAR_PX		64
#define MAP_POINTS	2048u	// the newest track points the map draws (8 sectors of the log)
#define JOIN_M		200u	// the radio's marker joins the track's newest point when this close
#define ARRIVE_M	20u	// the pointer says "Arrived" this close
#define VMG_MIN_KMH10	5	// slower than 0.5 km/h toward the target: no time to go
#define LIST_MAX	50	// the waypoint list: this many, nearest first (newest first without a fix)

enum { CONFIRM_CLEAR, CONFIRM_TRIP, CONFIRM_DELETE };

static uint32_t err_seen;		// the failures already told (nav_view_t.error_serial)
static char name_buf[NAV_NAME_LEN + 1];	// the name editor's text (a new waypoint's, a rename's)
static uint16_t name_number;		// ... the waypoint a rename is for
static uint16_t confirm_number;		// the waypoint Delete asks about

// --- Text ---

static void sb_dist(sbuf_t *b, uint32_t m)
{
	if (m < 1000u) {
		sb_u32(b, m, 1);
		sb_str(b, " m");
	} else if (m < 10000u) {
		uint32_t c = (m + 5u) / 10u;
		sb_u32(b, c / 100u, 1);
		sb_chr(b, '.');
		sb_u32(b, c % 100u, 2);
		sb_str(b, " km");
	} else if (m < 100000u) {
		uint32_t d = (m + 50u) / 100u;
		sb_u32(b, d / 10u, 1);
		sb_chr(b, '.');
		sb_u32(b, d % 10u, 1);
		sb_str(b, " km");
	} else {
		sb_u32(b, (m + 500u) / 1000u, 1);
		sb_str(b, " km");
	}
}

// h:mm:ss, or m:ss under an hour
static void sb_hms(sbuf_t *b, uint32_t s)
{
	if (s >= 3600u) {
		sb_u32(b, s / 3600u, 1);
		sb_chr(b, ':');
		sb_u32(b, s / 60u % 60u, 2);
	} else {
		sb_u32(b, s / 60u, 1);
	}
	sb_chr(b, ':');
	sb_u32(b, s % 60u, 2);
}

// 313 degrees and the compass point: "313\xb0 NW"
static void sb_deg(sbuf_t *b, uint16_t deg)
{
	sb_u32(b, deg % 360u, 1);
	sb_chr(b, '\xb0');
	sb_chr(b, ' ');
	sb_compass(b, deg);
}

static void sb_kmh(sbuf_t *b, uint32_t kmh)
{
	sb_u32(b, kmh, 1);
	sb_str(b, " km/h");
}

// A speed in tenths of a km/h: "3.8 km/h"
static void sb_kmh10(sbuf_t *b, uint32_t kmh10)
{
	sb_u32(b, kmh10 / 10u, 1);
	sb_chr(b, '.');
	sb_u32(b, kmh10 % 10u, 1);
	sb_str(b, " km/h");
}

static void sb_alt(sbuf_t *b, int16_t alt)
{
	if (alt == NAV_ALT_NONE) {
		sb_str(b, "--");
		return;
	}
	sb_i32(b, alt);
	sb_str(b, " m");
}

static const char *error_text(uint8_t e)
{
	switch (e) {
	case NAV_ERR_NO_FIX: return TR(NAV_WHY_NO_FIX, "No GPS fix yet");
	case NAV_ERR_FULL: return TR(NAV_WHY_FULL, "Waypoints full");
	case NAV_ERR_BUSY: return TR(NAV_WHY_BUSY, "Busy, try again");
	case NAV_ERR_NOT_FOUND: return TR(NAV_WHY_NOT_FOUND, "Waypoint not found");
	case NAV_ERR_OFF: return TR(NAV_WHY_NO_STORAGE, "No navigation storage");
	default: return TR(NAV_WHY_STORAGE_FAILED, "Navigation storage failed");
	}
}

static void toast_error(uint8_t e)
{
	ui_toast(error_text(e));
}

// --- Marking ---

static void mark(const char *name)
{
	uint16_t n = ui_svc_nav_mark(name);
	nav_view_t v;
	ui_svc_nav_view(&v);
	err_seen = v.error_serial;	// told here, not again by the tick
	if (n == 0) {
		toast_error(v.last_error);
		return;
	}
	static char t[12 + NAV_NAME_LEN];
	sbuf_t b;
	sb_init(&b, t, sizeof t);
	sb_str(&b, TR(NAV_TOAST_MARKED, "Marked "));
	if (name != NULL && name[0] != '\0') {
		sb_str(&b, name);
	} else {
		sb_u32(&b, n, 3);
	}
	ui_toast(t);
}

#if CONFIG_CHANNEL_EDIT
static void named(void)
{
	if (name_buf[0] != '\0')
		mark(name_buf);
}
#endif

// A long OK: the name first (the name editor), then the mark
static void mark_named(void)
{
#if CONFIG_CHANNEL_EDIT
	nav_view_t v;
	ui_svc_nav_view(&v);
	if (!v.fix) {
		toast_error(v.ready ? NAV_ERR_NO_FIX : NAV_ERR_OFF);
		return;
	}
	name_buf[0] = '\0';
	ui_menus_name_text(name_buf, NAV_NAME_LEN, named);
#else
	mark(NULL);
#endif
}

void ui_navigate_mark_key(void)
{
	mark(NULL);
}

// Back to the navigation pages on page pg: down the stack to them, or onto it when they aren't there
static void open_page(uint8_t pg)
{
	while (ui_depth() > 0 && ui_frame()->scr != SCR_NAV)
		ui_pop();
	page = pg;
	if (ui_frame()->scr != SCR_NAV)
		ui_push(SCR_NAV, 1);	// arg 1: keep the page set here
	ui_dirty();
}

// A screen in place of the one on top. The menu's choices and a waypoint's actions open this way, so they are
// never more than two levels over the pages (the UI keeps five: ui_app.c UI_STACK_MAX)
static void replace(uint8_t scr, uint16_t arg)
{
	ui_pop();
	ui_push(scr, arg);
}

// The Map key: the next page on the navigation pages, back down to them from their menus, else the map on top
void ui_navigate_map_key(void)
{
	uint8_t s = ui_frame()->scr;
	if (s == SCR_NAV) {
		page = (uint8_t)((page + 1u) % PG_COUNT);
		ui_dirty();
	} else if (s > SCR_NAV && s <= SCR_NAV_CONFIRM) {
		open_page(PG_MAP);
	} else {
		page = PG_MAP;
		ui_push(SCR_NAV, 1);
	}
}

bool ui_navigate_tick(void)
{
	static uint32_t serial_seen;
	nav_view_t v;
	ui_svc_nav_view(&v);
	if (v.error_serial != err_seen) {
		err_seen = v.error_serial;
		if (v.last_error != NAV_OK)
			toast_error(v.last_error);
	}
	if (v.serial == serial_seen)
		return false;
	serial_seen = v.serial;
	uint8_t s = ui_frame()->scr;
	return s >= SCR_NAV && s <= SCR_NAV_CONFIRM;
}

// --- Drawing ---

static bool light_bg(void)
{
	return ((ui_col.bg >> 5) & 0x3Fu) > 0x20u;
}

static bool plain(void)
{
	return !CONFIG_UI_COLOR || gfx_bpp() == 1 || ui_theme_get() == UI_THEME_NIGHT;
}

// The track and the waypoints in colors of their own; each is also its own shape (a line, a square: P5)
static color_t track_color(void)
{
	return plain() ? ui_col.fg : light_bg() ? RGB565(0x00, 0x80, 0x60) : RGB565(0x30, 0xC8, 0xA0);
}

static color_t wpt_color(void)
{
	return plain() ? ui_col.fg : light_bg() ? RGB565(0xC0, 0x40, 0x18) : RGB565(0xF0, 0x80, 0x50);
}

// The plot (inclusive), for the line clipping; gfx_clip holds the pixels to it too
static int32_t clip_x0, clip_y0, clip_x1, clip_y1;

static int outcode(int32_t x, int32_t y)
{
	return (x < clip_x0 ? 1 : x > clip_x1 ? 2 : 0) | (y < clip_y0 ? 4 : y > clip_y1 ? 8 : 0);
}

// The part of a segment inside the plot (Cohen-Sutherland); false when none. Far ends cost nothing
static bool clip_seg(int32_t *x0, int32_t *y0, int32_t *x1, int32_t *y1)
{
	int c0 = outcode(*x0, *y0), c1 = outcode(*x1, *y1);
	for (int guard = 0; guard < 8; guard++) {
		if ((c0 | c1) == 0)
			return true;
		if ((c0 & c1) != 0)
			return false;
		int c = c0 != 0 ? c0 : c1;
		int64_t dx = (int64_t)*x1 - *x0, dy = (int64_t)*y1 - *y0, x, y;
		if (c & 8) {
			y = clip_y1;
			x = *x0 + dx * (y - *y0) / dy;
		} else if (c & 4) {
			y = clip_y0;
			x = *x0 + dx * (y - *y0) / dy;
		} else if (c & 2) {
			x = clip_x1;
			y = *y0 + dy * (x - *x0) / dx;
		} else {
			x = clip_x0;
			y = *y0 + dy * (x - *x0) / dx;
		}
		if (c == c0) {
			*x0 = (int32_t)x;
			*y0 = (int32_t)y;
			c0 = outcode(*x0, *y0);
		} else {
			*x1 = (int32_t)x;
			*y1 = (int32_t)y;
			c1 = outcode(*x1, *y1);
		}
	}
	return false;
}

static void seg(int32_t x0, int32_t y0, int32_t x1, int32_t y1, color_t c, bool dashed)
{
	if (!clip_seg(&x0, &y0, &x1, &y1))
		return;
	int32_t dx = x1 > x0 ? x1 - x0 : x0 - x1, sx = x0 < x1 ? 1 : -1;
	int32_t dy = y1 > y0 ? y0 - y1 : y1 - y0, sy = y0 < y1 ? 1 : -1;
	int32_t err = dx + dy;
	for (uint32_t n = 0;; n++) {
		if (!dashed || (n & 4u) == 0)
			gfx_pixel((int)x0, (int)y0, c);
		if (x0 == x1 && y0 == y1)
			break;
		int32_t e2 = 2 * err;
		if (e2 >= dy) {
			err += dy;
			x0 += sx;
		}
		if (e2 <= dx) {
			err += dx;
			y0 += sy;
		}
	}
}

static int edge_x(int xa, int ya, int xb, int yb, int y)
{
	return yb == ya ? xa : xa + (xb - xa) * (y - ya) / (yb - ya);
}

static void tri(int x0, int y0, int x1, int y1, int x2, int y2, color_t c)
{
	int t;
#define SWAP(a, b) do { t = a; a = b; b = t; } while (0)
	if (y1 < y0) { SWAP(x0, x1); SWAP(y0, y1); }
	if (y2 < y0) { SWAP(x0, x2); SWAP(y0, y2); }
	if (y2 < y1) { SWAP(x1, x2); SWAP(y1, y2); }
#undef SWAP
	for (int y = y0; y <= y2; y++) {
		int xa = edge_x(x0, y0, x2, y2, y);
		int xb = y < y1 ? edge_x(x0, y0, x1, y1, y) : edge_x(x1, y1, x2, y2, y);
		if (xa > xb) {
			int s = xa;
			xa = xb;
			xb = s;
		}
		gfx_hline(xa, y, xb - xa + 1, c);
	}
}

// (dx, dy) turned deg clockwise about (cx, cy), on the screen (y down)
static void turn(int cx, int cy, int dx, int dy, int deg, int *x, int *y)
{
	int32_t c = nav_cos_q14(deg), s = nav_sin_q14(deg);
	*x = cx + (int)((dx * c - dy * s) / 16384);
	*y = cy + (int)((dx * s + dy * c) / 16384);
}

// A filled arrow of length 2 r through (cx, cy), pointing deg clockwise from up
static void arrow(int cx, int cy, int r, int deg, color_t c)
{
	int hw = r / 2, hl = r * 2 / 3, sw = r / 6 > 1 ? r / 6 : 1;
	int tx, ty, lx, ly, rx, ry, a, b, d, e;
	turn(cx, cy, 0, -r, deg, &tx, &ty);			// the tip
	turn(cx, cy, -hw, -r + hl, deg, &lx, &ly);		// the head's corners
	turn(cx, cy, hw, -r + hl, deg, &rx, &ry);
	tri(tx, ty, lx, ly, rx, ry, c);
	turn(cx, cy, -sw, -r + hl, deg, &a, &b);		// the shaft
	turn(cx, cy, sw, -r + hl, deg, &d, &e);
	int fx, fy, gx, gy;
	turn(cx, cy, -sw, r, deg, &fx, &fy);
	turn(cx, cy, sw, r, deg, &gx, &gy);
	tri(a, b, d, e, fx, fy, c);
	tri(d, e, gx, gy, fx, fy, c);
}

static void circle(int cx, int cy, int r, color_t c)
{
	int x = r, y = 0, err = 1 - r;
	while (x >= y) {
		gfx_pixel(cx + x, cy + y, c); gfx_pixel(cx - x, cy + y, c);
		gfx_pixel(cx + x, cy - y, c); gfx_pixel(cx - x, cy - y, c);
		gfx_pixel(cx + y, cy + x, c); gfx_pixel(cx - y, cy + x, c);
		gfx_pixel(cx + y, cy - x, c); gfx_pixel(cx - y, cy - x, c);
		y++;
		if (err < 0) {
			err += 2 * y + 1;
		} else {
			x--;
			err += 2 * (y - x) + 1;
		}
	}
}

static void disc(int cx, int cy, int r, color_t c)
{
	int dx = r;
	for (int dy = 0; dy <= r; dy++) {
		while (dx * dx + dy * dy > r * r + r)
			dx--;
		gfx_hline(cx - dx, cy + dy, 2 * dx + 1, c);
		gfx_hline(cx - dx, cy - dy, 2 * dx + 1, c);
	}
}

typedef struct {
	int32_t lat, lon;	// the plot's center
	int32_t cx, cy;		// ... on the screen
	uint32_t bar_m;		// the scale: BAR_PX is this many meters
} proj_t;

static int32_t px_of(int32_t dm, uint32_t bar_m)
{
	int64_t den = (int64_t)bar_m * 10;
	int64_t v = (int64_t)dm * BAR_PX;
	v = (v >= 0 ? v + den / 2 : v - den / 2) / den;
	return v > 100000 ? 100000 : v < -100000 ? -100000 : (int32_t)v;
}

static void project(const proj_t *pj, int32_t lat, int32_t lon, int32_t *x, int32_t *y)
{
	int32_t e, n;
	nav_offset_dm(pj->lat, pj->lon, lat, lon, &e, &n);
	*x = pj->cx + px_of(e, pj->bar_m);
	*y = pj->cy - px_of(n, pj->bar_m);
}

typedef struct {
	const proj_t *pj;
	color_t c;
	bool have, seg_start;	// the point before (newer) and whether it starts a segment
	int32_t x, y;
	bool newest_ok;		// the newest point, for the line to the radio
	nav_point_t newest;
} trk_draw_t;

static bool trk_draw(const nav_point_t *p, void *ctx)
{
	trk_draw_t *t = ctx;
	int32_t x, y;
	project(t->pj, p->lat, p->lon, &x, &y);
	if (!t->newest_ok) {
		t->newest_ok = true;
		t->newest = *p;
	}
	if (t->have && !t->seg_start) {
		seg(t->x, t->y, x, y, t->c, false);
		seg(t->x + 1, t->y, x + 1, y, t->c, false);	// two pixels wide: it shows in sunlight
	}
	t->have = true;
	t->seg_start = p->seg_start;
	t->x = x;
	t->y = y;
	return true;
}

// The map's texts, so a waypoint's name never lands on another text: what is taken, a name only where it is free
#define TAKEN_MAX	24
static struct {
	int16_t x, y, w, h;
} taken[TAKEN_MAX];
static uint8_t n_taken;

static bool take(int x, int y, int w, int h)
{
	if (x < clip_x0 || y < clip_y0 || x + w > clip_x1 + 1 || y + h > clip_y1 + 1 || n_taken == TAKEN_MAX)
		return false;
	for (uint8_t i = 0; i < n_taken; i++) {
		if (x < taken[i].x + taken[i].w && taken[i].x < x + w && y < taken[i].y + taken[i].h && taken[i].y < y + h)
			return false;
	}
	taken[n_taken].x = (int16_t)x;
	taken[n_taken].y = (int16_t)y;
	taken[n_taken].w = (int16_t)w;
	taken[n_taken].h = (int16_t)h;
	n_taken++;
	return true;
}

typedef struct {
	const proj_t *pj;
	uint16_t target;
	color_t c;
} wpt_draw_t;

static bool wpt_draw(const nav_wpt_t *w, void *ctx)
{
	const wpt_draw_t *d = ctx;
	int32_t x, y;
	project(d->pj, w->lat, w->lon, &x, &y);
	if (x < clip_x0 - 4 || x > clip_x1 + 4 || y < clip_y0 - 4 || y > clip_y1 + 4)
		return true;
	int s = w->number == d->target ? 4 : 3;
	gfx_fill((int)x - s, (int)y - s, 2 * s + 1, 2 * s + 1, d->c);
	if (w->number == d->target)
		gfx_rect((int)x - s - 2, (int)y - s - 2, 2 * s + 5, 2 * s + 5, d->c);
	// The name to the right, else to the left, where no other text is
	const font_t *f = ui_layout.tiny;
	int tw = gfx_text_width(f, w->name), ty = (int)y - f->h / 2;
	int right = (int)x + s + 3, left = (int)x - s - 3 - tw;
	if (take(right, ty, tw, f->h))
		gfx_text(f, right, ty, w->name, ui_col.fg);
	else if (take(left, ty, tw, f->h))
		gfx_text(f, left, ty, w->name, ui_col.fg);
	return true;
}

static bool first_point(const nav_point_t *p, void *ctx)
{
	*(nav_point_t *)ctx = *p;
	return false;
}

// The radio's marker: an arrow along the course while it moves, else a dot in a ring
static void marker(int x, int y, const nav_view_t *v)
{
	if (v->fix && v->moving && v->pos.course != NAV_COURSE_NONE) {
		int tx, ty, lx, ly, rx, ry;
		turn(x, y, 0, -9, v->pos.course, &tx, &ty);
		turn(x, y, -6, 7, v->pos.course, &lx, &ly);
		turn(x, y, 6, 7, v->pos.course, &rx, &ry);
		tri(tx, ty, lx, ly, rx, ry, ui_col.fg);
	} else {
		disc(x, y, 3, v->fix ? ui_col.fg : ui_col.dim);
		circle(x, y, 6, v->fix ? ui_col.fg : ui_col.dim);
	}
}

#define MAP_MIN_PLOT	48	// the plot's least height under a two-line header (half that under one line)

// The header: the target (its name, distance and bearing) or the track, then the speed. One line where two would leave
// the plot too small: the target, else the speed (or why there's none); none on the smallest displays
static int map_header(const nav_view_t *v, int y, int bottom)
{
	const font_t *f = ui_layout.small;
	char a[40], c[40], fit[40];
	sbuf_t b;
	sb_init(&b, a, sizeof a);
	bool target = v->target.kind != NAV_TARGET_NONE;
	if (target) {
		sb_str(&b, v->target.name);
		if (v->fix) {
			sb_str(&b, "  ");
			sb_dist(&b, nav_distance_m(v->pos.lat, v->pos.lon, v->target.lat, v->target.lon));
		}
	} else {
		sb_str(&b, v->log_on ? TR(NAV_BODY_TRACK, "Track ") : TR(NAV_BODY_TRACK_OFF, "Track off "));
		sb_u32(&b, v->points, 1);
		sb_str(&b, TR(NAV_VALUE_POINTS, " points"));
	}
	sb_init(&b, c, sizeof c);
	if (!v->fix) {
		sb_str(&b, TR(NAV_WHY_NO_FIX, "No GPS fix yet"));
	} else {
		if (target) {
			sb_deg(&b, nav_bearing(v->pos.lat, v->pos.lon, v->target.lat, v->target.lon));
			sb_str(&b, "  ");
		}
		if (v->pos.speed_kmh != NAV_SPEED_NONE)
			sb_kmh(&b, v->pos.speed_kmh);
	}
	color_t ca = target ? ui_col.fg : ui_col.dim, cc = v->fix ? ui_col.fg : ui_col.warn;
	int w = gfx_width();
	if (bottom - (y + 2 * f->h + 2) >= MAP_MIN_PLOT) {
		gfx_text_fit(f, a, w, fit, sizeof fit);
		gfx_text(f, 0, y, fit, ca);
		gfx_text_fit(f, c, w, fit, sizeof fit);
		gfx_text(f, 0, y + f->h, fit, cc);
		y += 2 * f->h + 2;
	} else if (bottom - (y + f->h + 2) >= MAP_MIN_PLOT / 2) {
		gfx_text_fit(f, target ? a : c, w, fit, sizeof fit);
		gfx_text(f, 0, y, fit, target ? ca : cc);
		y += f->h + 2;
	} else {
		return y;
	}
	gfx_hline(0, y - 1, w, ui_col.line);
	return y;
}

static void draw_map(const nav_view_t *v, int y)
{
	int w = gfx_width(), bottom = ui_layout.hint_y - 1;
	y = map_header(v, y, bottom);
	if (bottom - y < 20)
		return;
	// The center: the radio, else where the track ends, else the target
	proj_t pj = { 0, 0, w / 2, y + (bottom - y) / 2, zoom_m[v->zoom < NAV_ZOOM_COUNT ? v->zoom : NAV_ZOOM_DEFAULT] };
	nav_point_t last;
	bool have = true;
	if (v->fix) {
		pj.lat = v->pos.lat;
		pj.lon = v->pos.lon;
	} else if (ui_svc_nav_track_each(1, first_point, &last) == 1) {
		pj.lat = last.lat;
		pj.lon = last.lon;
	} else if (v->target.kind != NAV_TARGET_NONE) {
		pj.lat = v->target.lat;
		pj.lon = v->target.lon;
	} else {
		have = false;
	}
	if (!have) {
		const char *why = TR(NAV_EMPTY_MAP, "Nothing to show yet");
		const font_t *f = gfx_text_width(ui_layout.small, why) <= w ? ui_layout.small : ui_layout.tiny;
		gfx_text(f, 0, y + 2, why, ui_col.dim);
		return;
	}
	clip_x0 = 0;
	clip_y0 = y;
	clip_x1 = w - 1;
	clip_y1 = bottom;
	gfx_clip(0, y, w, bottom - y + 1);
	// North (up) and the scale bar's places first: the waypoints' names keep off them
	const font_t *f = ui_layout.tiny;
	char scale[12];
	sbuf_t b;
	sb_init(&b, scale, sizeof scale);
	sb_dist(&b, pj.bar_m);
	int bar = BAR_PX < w / 2 ? BAR_PX : w / 2;
	uint32_t bar_m = pj.bar_m;
	if (bar != BAR_PX)
		pj.bar_m = pj.bar_m * BAR_PX / (uint32_t)bar;	// the same meters over a shorter bar
	int nx = w - 8, ny = y + 3, nh = bottom - y >= 60 ? 12 : 7;
	int sy = bottom - 3, sx = 3, sw = gfx_text_width(f, scale);
	n_taken = 0;
	(void)take(nx - 6, ny, 13, nh + 2 + f->h);
	(void)take(sx, sy - f->h, bar + 4 + sw, f->h + 3);
	// The track, newest first
	trk_draw_t t;
	memset(&t, 0, sizeof t);
	t.pj = &pj;
	t.c = track_color();
	(void)ui_svc_nav_track_each(MAP_POINTS, trk_draw, &t);
	if (v->fix && t.newest_ok && nav_distance_m(v->pos.lat, v->pos.lon, t.newest.lat, t.newest.lon) <= JOIN_M) {
		int32_t x, y2;
		project(&pj, t.newest.lat, t.newest.lon, &x, &y2);
		seg(pj.cx, pj.cy, x, y2, t.c, false);
	}
	// The target's line, then the waypoints over everything
	if (v->target.kind != NAV_TARGET_NONE && v->fix) {
		int32_t x, y2;
		project(&pj, v->target.lat, v->target.lon, &x, &y2);
		seg(pj.cx, pj.cy, x, y2, ui_col.dim, true);
		if (v->target.kind == NAV_TARGET_POINT)
			circle((int)x, (int)y2, 5, wpt_color());
	}
	wpt_draw_t wd = { &pj, v->target.kind == NAV_TARGET_WPT ? v->target.number : 0, wpt_color() };
	(void)ui_svc_nav_wpt_each(wpt_draw, &wd);
	if (v->fix)
		marker(pj.cx, pj.cy, v);
	tri(nx, ny, nx - (nh > 7 ? 5 : 3), ny + nh, nx + (nh > 7 ? 5 : 3), ny + nh, ui_col.dim);
	gfx_text(f, nx - gfx_text_width(f, "N") / 2, ny + nh + 2, "N", ui_col.dim);
	gfx_hline(sx, sy, bar, ui_col.fg);
	gfx_vline(sx, sy - 3, 4, ui_col.fg);
	gfx_vline(sx + bar - 1, sy - 3, 4, ui_col.fg);
	gfx_text(f, sx + bar + 4, sy - f->h + 2, scale, ui_col.fg);
	(void)bar_m;
	gfx_clip_off();
}

// The largest of the fonts that fits text in w (the smallest when none does)
static const font_t *font_for(const char *text, int w, const font_t *big, const font_t *small)
{
	return gfx_text_width(big, text) <= w ? big : small;
}

// A label over a value, the value as large as fits
static void cell(int x, int y, int w, const char *label, const char *value)
{
	const font_t *s = ui_layout.small, *m = ui_layout.medium;
	char fit[32];
	const font_t *lf = font_for(label, w - 2, s, ui_layout.tiny);
	gfx_text_fit(lf, label, w - 2, fit, sizeof fit);
	gfx_text(lf, x, y + s->h - lf->h, fit, ui_col.dim);
	const font_t *vf = font_for(value, w - 2, m, s);
	gfx_text_fit(vf, value, w - 2, fit, sizeof fit);
	gfx_text(vf, x, y + s->h, fit, ui_col.fg);
}

static int cell_h(void)
{
	return ui_layout.small->h + ui_layout.medium->h + 4;
}

// A label and its value on one line, the value at the right
static void row(int y, int w, const char *label, const char *value)
{
	const font_t *s = ui_layout.small;
	char fit[32];
	int vw = gfx_text_width(s, value);
	const font_t *lf = font_for(label, w - vw - 4, s, ui_layout.tiny);
	gfx_text_fit(lf, label, w - vw - 4, fit, sizeof fit);
	gfx_text(lf, 0, y + s->h - lf->h, fit, ui_col.dim);
	gfx_text(s, w - vw, y, value, ui_col.fg);
}

// What the pointer page shows
typedef struct {
	bool target, moving, arrived;
	uint32_t dist;
	uint16_t brg;
	char val[4][24];	// distance, bearing, speed, time to go (or the heading, without a target)
	const char *label[4];
} ptr_t;

static void pointer_values(const nav_view_t *v, ptr_t *p)
{
	memset(p, 0, sizeof *p);
	p->target = v->target.kind != NAV_TARGET_NONE;
	p->moving = v->fix && v->moving && v->pos.course != NAV_COURSE_NONE;
	if (p->target && v->fix) {
		p->dist = nav_distance_m(v->pos.lat, v->pos.lon, v->target.lat, v->target.lon);
		p->brg = nav_bearing(v->pos.lat, v->pos.lon, v->target.lat, v->target.lon);
		p->arrived = p->dist < ARRIVE_M;
	}
	sbuf_t b;
	for (int i = 0; i < 4; i++)
		sb_init(&b, p->val[i], sizeof p->val[i]);
	if (p->target && v->fix) {
		sb_init(&b, p->val[0], sizeof p->val[0]);
		sb_dist(&b, p->dist);
		sb_init(&b, p->val[1], sizeof p->val[1]);
		sb_deg(&b, p->brg);
	} else {
		str_copy(p->val[0], sizeof p->val[0], "--");
		str_copy(p->val[1], sizeof p->val[1], "--");
	}
	sb_init(&b, p->val[2], sizeof p->val[2]);
	if (v->fix && v->pos.speed_kmh != NAV_SPEED_NONE)
		sb_kmh(&b, v->pos.speed_kmh);
	else
		sb_str(&b, "--");
	sb_init(&b, p->val[3], sizeof p->val[3]);
	if (p->target) {
		p->label[3] = TR(NAV_LABEL_TIME_TO_GO, "Time to go");
		// at the speed made good toward the target (the speed times the cosine of the angle off it)
		int32_t vmg10 = 0;
		if (p->moving && v->pos.speed_kmh != NAV_SPEED_NONE)
			vmg10 = (int32_t)v->pos.speed_kmh * 10 * nav_cos_q14((int)p->brg - (int)v->pos.course) / 16384;
		if (v->fix && !p->arrived && vmg10 >= VMG_MIN_KMH10)
			sb_hms(&b, (uint32_t)((uint64_t)p->dist * 36u / (uint32_t)vmg10));
		else
			sb_str(&b, "--");
	} else {
		p->label[3] = TR(NAV_LABEL_HEADING, "Heading");
		if (p->moving)
			sb_deg(&b, v->pos.course);
		else
			sb_str(&b, "--");
	}
	p->label[0] = TR(NAV_LABEL_DISTANCE, "Distance");
	p->label[1] = TR(NAV_LABEL_BEARING, "Bearing");
	p->label[2] = TR(NAV_LABEL_SPEED, "Speed");
}

// A hint under the ring's center, centered in w: on two lines (at a space) when one is too long
static void ring_hint(const char *text, int cx, int y, int w)
{
	const font_t *f = font_for(text, w, ui_layout.small, ui_layout.tiny);
	char a[48], c[48];
	if (gfx_text_width(f, text) > w) {
		// the last space where the first line still fits
		str_copy(a, sizeof a, text);
		int cut = -1;
		for (int i = 0; a[i] != '\0'; i++) {
			if (a[i] != ' ')
				continue;
			a[i] = '\0';
			if (gfx_text_width(f, a) <= w)
				cut = i;
			a[i] = ' ';
		}
		if (cut > 0) {
			a[cut] = '\0';
			gfx_text_fit(f, &a[cut + 1], w, c, sizeof c);
			gfx_text(f, cx - gfx_text_width(f, a) / 2, y, a, ui_col.dim);
			gfx_text(f, cx - gfx_text_width(f, c) / 2, y + f->h, c, ui_col.dim);
			return;
		}
	}
	gfx_text_fit(f, text, w, c, sizeof c);
	gfx_text(f, cx - gfx_text_width(f, c) / 2, y, c, ui_col.dim);
}

// The ring and what is in it: the arrow to the target as seen from the way the radio goes (it has no compass), or
// "Arrived", the bearing in degrees standing still, "No fix"; north on the ring and a hint where there is room
static void pointer_ring(const nav_view_t *v, const ptr_t *p, int cx, int cy, int r)
{
	const font_t *s = ui_layout.small, *m = ui_layout.medium, *l = ui_layout.large, *t = ui_layout.tiny;
	bool roomy = r >= 40;
	circle(cx, cy, r, ui_col.line);
	if (roomy)
		circle(cx, cy, r - 1, ui_col.line);
	if (p->moving && roomy) {
		int nx, ny;
		turn(cx, cy, 0, -(r - s->h / 2 - 4), 360 - v->pos.course, &nx, &ny);
		gfx_text(s, nx - gfx_text_width(s, "N") / 2, ny - s->h / 2, "N", ui_col.dim);
	}
	const char *center = NULL;
	color_t cc = ui_col.fg;
	char deg[12];
	if (!v->fix) {
		center = TR(NAV_WHY_NO_FIX_SHORT, "No fix");
		cc = ui_col.warn;
	} else if (p->arrived) {
		center = TR(NAV_STATE_ARRIVED, "Arrived");
		cc = ui_col.rx;
	} else if (p->moving) {
		// to the target, or straight ahead (the way the radio goes) without one
		int ar = roomy ? r - s->h - 6 : r - 3;	// inside the ring and its N
		arrow(cx, cy, ar, p->target ? (int)p->brg - (int)v->pos.course : 0, p->target ? wpt_color() : ui_col.dim);
	} else if (p->target) {
		sbuf_t b;
		sb_init(&b, deg, sizeof deg);
		sb_u32(&b, p->brg, 1);
		sb_chr(&b, '\xb0');
		center = deg;
	}
	if (center != NULL) {
		int room = 2 * r - 6;
		const font_t *cf = font_for(center, room, l, font_for(center, room, m, font_for(center, room, s, t)));
		int x = cx - gfx_text_width(cf, center) / 2, x_max = gfx_width() - gfx_text_width(cf, center);
		gfx_text(cf, x < x_max ? x : x_max, cy - cf->h / 2, center, cc);
	}
	if (roomy && v->fix && !p->moving && !p->arrived)
		ring_hint(TR(NAV_BODY_MOVE_FOR_ARROW, "Walk for the arrow"), cx, cy + l->h / 2 + 2, 2 * r - 8);
}

static void draw_pointer(const nav_view_t *v, int y)
{
	int w = gfx_width(), bottom = ui_layout.hint_y;
	const font_t *s = ui_layout.small, *m = ui_layout.medium;
	ptr_t p;
	pointer_values(v, &p);
	const char *name = p.target ? v->target.name : TR(NAV_BODY_NO_TARGET, "No target");
	char fit[32];
	// Roomy: the name, the ring, the four fields under it in two rows
	int fields_y = bottom - 2 * cell_h();
	int avail = fields_y - (y + m->h + 2) - 4;
	if (avail >= 2 * 28) {
		gfx_text_fit(m, name, w, fit, sizeof fit);
		gfx_text(m, 0, y, fit, p.target ? ui_col.fg : ui_col.dim);
		y += m->h + 2;
		int r = avail / 2 < w / 2 - 8 ? avail / 2 : w / 2 - 8;
		pointer_ring(v, &p, w / 2, y + avail / 2 + 2, r);
		int half = w / 2;
		cell(0, fields_y, half, p.label[0], p.val[0]);
		cell(half, fields_y, half, p.label[1], p.val[1]);
		cell(0, fields_y + cell_h(), half, p.label[2], p.val[2]);
		cell(half, fields_y + cell_h(), half, p.label[3], p.val[3]);
		return;
	}
	// Small displays: the name, the ring at the right, the fields down the left (their labels where there is room)
	gfx_text_fit(s, name, w, fit, sizeof fit);
	gfx_text(s, 0, y, fit, p.target ? ui_col.fg : ui_col.dim);
	y += s->h + 1;
	int h = bottom - y, d = h < w * 2 / 5 ? h : w * 2 / 5;
	if (d >= 16)
		pointer_ring(v, &p, w - d / 2 - 1, y + h / 2, d / 2 - 1);
	int lw = w - d - 4, rows = h / s->h;
	bool labels = rows >= 8;
	for (int i = 0; i < 4 && rows > 0; i++) {
		if (labels) {
			const font_t *lf = font_for(p.label[i], lw, s, ui_layout.tiny);
			gfx_text_fit(lf, p.label[i], lw, fit, sizeof fit);
			gfx_text(lf, 0, y + s->h - lf->h, fit, ui_col.dim);
			y += s->h;
			rows--;
		}
		if (rows <= 0)
			break;
		gfx_text_fit(s, p.val[i], lw, fit, sizeof fit);
		gfx_text(s, 0, y, fit, ui_col.fg);
		y += s->h;
		rows--;
	}
}

enum { TF_SPEED, TF_HEADING, TF_ODO, TF_MAX_SPEED, TF_MOVING, TF_STOPPED, TF_MOVING_AVG, TF_AVG, TF_ELEV, TF_MAX_ELEV,
	TF_COUNT };

static void draw_trip(const nav_view_t *v, int y)
{
	int w = gfx_width(), half = w / 2, bottom = ui_layout.hint_y;
	const nav_trip_t *t = &v->trip;
	char val[TF_COUNT][24];
	sbuf_t b;
	for (int i = 0; i < TF_COUNT; i++)
		sb_init(&b, val[i], sizeof val[i]);
	sb_init(&b, val[TF_SPEED], sizeof val[0]);
	if (v->fix && v->pos.speed_kmh != NAV_SPEED_NONE)
		sb_kmh(&b, v->pos.speed_kmh);
	else
		sb_str(&b, "--");
	sb_init(&b, val[TF_HEADING], sizeof val[0]);
	if (v->fix && v->moving && v->pos.course != NAV_COURSE_NONE)
		sb_deg(&b, v->pos.course);
	else
		sb_str(&b, "--");
	sb_init(&b, val[TF_ODO], sizeof val[0]);
	sb_dist(&b, t->odo_m);
	sb_init(&b, val[TF_MAX_SPEED], sizeof val[0]);
	sb_kmh(&b, t->max_kmh);
	sb_init(&b, val[TF_MOVING], sizeof val[0]);
	sb_hms(&b, t->moving_s);
	sb_init(&b, val[TF_STOPPED], sizeof val[0]);
	sb_hms(&b, t->stopped_s);
	sb_init(&b, val[TF_MOVING_AVG], sizeof val[0]);
	sb_kmh10(&b, t->moving_s != 0 ? (uint32_t)((uint64_t)t->odo_m * 36u / t->moving_s) : 0u);
	sb_init(&b, val[TF_AVG], sizeof val[0]);
	uint32_t all = t->moving_s + t->stopped_s;
	sb_kmh10(&b, all != 0 ? (uint32_t)((uint64_t)t->odo_m * 36u / all) : 0u);
	sb_init(&b, val[TF_ELEV], sizeof val[0]);
	sb_alt(&b, v->fix ? v->pos.alt_m : NAV_ALT_NONE);
	sb_init(&b, val[TF_MAX_ELEV], sizeof val[0]);
	sb_alt(&b, t->alt_max);
	static const tr_id_t labels[TF_COUNT] = {
		TRN(NAV_LABEL_SPEED, "Speed"), TRN(NAV_LABEL_HEADING, "Heading"), TRN(NAV_LABEL_TRIP_ODO, "Trip odometer"),
		TRN(NAV_LABEL_MAX_SPEED, "Max speed"), TRN(NAV_LABEL_MOVING_TIME, "Moving time"),
		TRN(NAV_LABEL_STOPPED, "Stopped"), TRN(NAV_LABEL_MOVING_AVG, "Moving avg"),
		TRN(NAV_LABEL_OVERALL_AVG, "Overall avg"), TRN(NAV_LABEL_ELEVATION, "Elevation"),
		TRN(NAV_LABEL_MAX_ELEVATION, "Max elevation"),
	};
	// Roomy: two fields a row, label over value, in the order above
	if ((bottom - y) / cell_h() >= TF_COUNT / 2) {
		for (int i = 0; i < TF_COUNT; i += 2) {
			cell(0, y, half, tr(labels[i]), val[i]);
			cell(half, y, half, tr(labels[i + 1]), val[i + 1]);
			y += cell_h();
		}
		return;
	}
	// Smaller: a field a line, the ones a walk needs most first
	static const uint8_t order[TF_COUNT] = { TF_ODO, TF_MOVING, TF_MOVING_AVG, TF_SPEED, TF_ELEV, TF_MAX_SPEED,
		TF_STOPPED, TF_AVG, TF_HEADING, TF_MAX_ELEV };
	int pitch = ui_layout.small->h + (bottom - y >= 10 * (ui_layout.small->h + 1) ? 1 : 0);
	for (int i = 0; i < TF_COUNT && y + ui_layout.small->h <= bottom; i++) {
		row(y, w, tr(labels[order[i]]), val[order[i]]);
		y += pitch;
	}
}

static void nav_draw(void)
{
	nav_view_t v;
	ui_svc_nav_view(&v);
	gfx_clear(ui_col.bg);
	int y = ui_draw_top(ui_view(), &ui_st, TR(NAV_TITLE_PREFIX, "Nav"), tr(page_names[page])) + 2;
	if (!v.ready) {
		gfx_text(ui_layout.small, 0, y, TR(NAV_WHY_NO_STORAGE, "No navigation storage"), ui_col.warn);
	} else {
		switch (page) {
		case PG_POINTER: draw_pointer(&v, y); break;
		case PG_TRIP: draw_trip(&v, y); break;
		default: draw_map(&v, y); break;
		}
	}
	ui_draw_bottom(&ui_st, page == PG_MAP ? TR(NAV_HINT_MAP, "Up Dn zoom  OK mark  # menu") :
		TR(NAV_HINT_PAGE, "< > page  OK mark  # menu"));
	ui_draw_banner(&ui_st);
}

static bool nav_key(const input_event_t *ev)
{
	bool press = ev->gesture == GESTURE_PRESS || ev->gesture == GESTURE_REPEAT;
	int dir = 0;
	if (ev->action == ACT_ENC_STEP) {
		dir = ev->value > 0 ? 1 : ev->value < 0 ? -1 : 0;
	} else if (press && ev->action == ACT_NAV_RIGHT) {
		dir = 1;
	} else if (press && ev->action == ACT_NAV_LEFT) {
		dir = -1;
	} else if (press && (ev->action == ACT_NAV_UP || ev->action == ACT_NAV_DOWN)) {
		if (page != PG_MAP) {
			dir = ev->action == ACT_NAV_DOWN ? 1 : -1;
		} else {
			nav_view_t v;
			ui_svc_nav_view(&v);
			int z = v.zoom + (ev->action == ACT_NAV_UP ? -1 : 1);	// up: closer
			if (z >= 0 && z < NAV_ZOOM_COUNT)
				ui_svc_nav_set_zoom((uint8_t)z);
			ui_dirty();
			return true;
		}
	} else if (ev->gesture == GESTURE_PRESS && ev->action >= ACT_DIGIT_1 && ev->action < ACT_DIGIT_1 + PG_COUNT) {
		page = (uint8_t)(ev->action - ACT_DIGIT_1);
		ui_dirty();
		return true;
	} else if (ev->action == ACT_SELECT && ev->gesture == GESTURE_PRESS) {
		mark(NULL);
		return true;
	} else if (ev->action == ACT_SELECT && ev->gesture == GESTURE_LONG) {
		mark_named();
		return true;
	} else if (ev->action == ACT_CONTEXT && ev->gesture == GESTURE_PRESS) {
		ui_push(SCR_NAV_MENU, 0);
		return true;
	}
	if (dir == 0)
		return false;
	page = (uint8_t)((page + PG_COUNT + dir) % PG_COUNT);
	ui_dirty();
	return true;
}

static void nav_enter(void)
{
	if (ui_frame()->arg == 0)
		page = PG_MAP;	// from the GPS screen: the map (a side key or the menu set the page first, arg 1)
}

const ui_scr_def_t ui_nav_screen = {
	.name = "nav", .flags = SF_FIELD, .key = nav_key, .draw = nav_draw, .enter = nav_enter,
};

// --- The menu (#) ---

enum { M_WPTS, M_MARK, M_START, M_STOP, M_LOG, M_CLEAR, M_TRIP, M_SATS, M_COUNT };

static uint16_t menu_count(void)
{
	return CONFIG_GPS_SKY ? M_COUNT : M_COUNT - 1;
}

static void menu_item(uint16_t i, ui_item_t *it)
{
	static const tr_id_t names[M_COUNT] = {
		TRN(NAV_ROW_WAYPOINTS, "Waypoints"), TRN(NAV_ROW_MARK, "Mark waypoint"),
		TRN(NAV_ROW_BACK_TO_START, "Back to start"), TRN(NAV_ROW_STOP, "Stop navigation"),
		TRN(NAV_ROW_TRACK_LOG, "Track log"), TRN(NAV_ROW_CLEAR_TRACK, "Clear track"),
		TRN(NAV_ROW_RESET_TRIP, "Reset trip"), TRN(NAV_ROW_SATELLITES, "Satellites"),
	};
	if (i >= M_COUNT)
		return;
	nav_view_t v;
	ui_svc_nav_view(&v);
	str_copy(it->label, sizeof it->label, tr(names[i]));
	item_num_set(it, (uint16_t)(i + 1u));
	sbuf_t b;
	sb_init(&b, it->value, sizeof it->value);
	switch (i) {
	case M_WPTS:
		sb_u32(&b, v.wpt_count, 1);
		break;
	case M_MARK:
		if (!v.fix)
			it->flags |= UI_ITEM_DIM;
		break;
	case M_START:
		if (v.points == 0)
			it->flags |= UI_ITEM_DIM;
		break;
	case M_STOP:
		if (v.target.kind == NAV_TARGET_NONE)
			it->flags |= UI_ITEM_DIM;
		else
			sb_str(&b, v.target.name);
		break;
	case M_LOG:
		sb_str(&b, v.log_on ? TR(VALUE_ON, "On") : TR(VALUE_OFF, "Off"));
		break;
	case M_CLEAR:
		sb_u32(&b, v.points, 1);
		sb_str(&b, TR(NAV_VALUE_POINTS, " points"));
		break;
	default:
		break;
	}
	if (!v.ready && i != M_SATS)
		it->flags |= UI_ITEM_DIM;
}

static void menu_select(uint16_t i, bool hold)
{
	(void)hold;
	nav_view_t v;
	ui_svc_nav_view(&v);
	if (!v.ready && i != M_SATS) {
		toast_error(NAV_ERR_OFF);
		return;
	}
	switch (i) {
	case M_WPTS:
		replace(SCR_NAV_WPTS, 0);
		break;
	case M_MARK:
		mark(NULL);
		break;
	case M_START: {
		nav_point_t p;
		if (!ui_svc_nav_track_oldest(&p)) {
			ui_toast(TR(NAV_TOAST_NO_TRACK, "No track yet"));
			break;
		}
		ui_svc_nav_goto_point(p.lat, p.lon, TR(NAV_NAME_START, "Start"));
		open_page(PG_POINTER);
		ui_toast(TR(NAV_TOAST_GOING_START, "Going back to the start"));
		break;
	}
	case M_STOP:
		if (v.target.kind != NAV_TARGET_NONE) {
			ui_svc_nav_stop();
			ui_toast(TR(NAV_TOAST_STOPPED, "Navigation stopped"));
		}
		break;
	case M_LOG:
		ui_svc_nav_set_log(!v.log_on);
		ui_toast(!v.log_on ? TR(NAV_TOAST_LOG_ON, "Track log on") : TR(NAV_TOAST_LOG_OFF, "Track log off"));
		break;
	case M_CLEAR:
		replace(SCR_NAV_CONFIRM, CONFIRM_CLEAR);
		break;
	case M_TRIP:
		replace(SCR_NAV_CONFIRM, CONFIRM_TRIP);
		break;
#if CONFIG_GPS_SKY
	case M_SATS:
		// The GPS pages in place of these (OK there comes back): they are one level, not one on the other
		ui_pop();
		if (ui_frame()->scr == SCR_NAV)
			replace(SCR_GPS, 0);
		else
			ui_push(SCR_GPS, 0);
		break;
#endif
	default:
		break;
	}
}

const ui_scr_def_t ui_nav_menu_screen = {
	.name = "nav-menu", .flags = SF_LIST | SF_NUMBERED, .prefix = TRN(NAV_TITLE_NAVIGATION, "Navigation"),
	.hint = TRN(HINT_OK_CHOOSE_BACK_CANCELS, "OK choose  Back cancel"),
	.count = menu_count, .item = menu_item, .select = menu_select,
};

// --- Waypoints, nearest first ---

static uint16_t wl_slot[LIST_MAX];
static uint32_t wl_key[LIST_MAX];	// the distance (with a fix) or 0xFFFF minus the number (newest first)
static uint8_t wl_n;
static bool wl_by_dist;
static int32_t wl_lat, wl_lon;
static uint16_t wl_count_seen;
static uint32_t wl_built_ms;

static bool wl_add(const nav_wpt_t *w, void *ctx)
{
	(void)ctx;
	uint32_t key = wl_by_dist ? nav_distance_m(wl_lat, wl_lon, w->lat, w->lon) : 0xFFFFu - w->number;
	if (wl_n == LIST_MAX && key >= wl_key[LIST_MAX - 1])
		return true;
	uint8_t i = wl_n < LIST_MAX ? wl_n : (uint8_t)(LIST_MAX - 1);
	while (i > 0 && wl_key[i - 1] > key) {
		wl_key[i] = wl_key[i - 1];
		wl_slot[i] = wl_slot[i - 1];
		i--;
	}
	wl_key[i] = key;
	wl_slot[i] = w->slot;
	if (wl_n < LIST_MAX)
		wl_n++;
	return true;
}

static void wl_build(bool force)
{
	nav_view_t v;
	ui_svc_nav_view(&v);
	if (!force && v.wpt_count == wl_count_seen && ui_st.now_ms - wl_built_ms < 3000u)
		return;
	wl_n = 0;
	wl_by_dist = v.fix;
	wl_lat = v.pos.lat;
	wl_lon = v.pos.lon;
	(void)ui_svc_nav_wpt_each(wl_add, NULL);
	wl_count_seen = v.wpt_count;
	wl_built_ms = ui_st.now_ms;
}

static uint16_t wpts_count(void)
{
	wl_build(false);
	return wl_n;
}

static void wpts_item(uint16_t i, ui_item_t *it)
{
	nav_wpt_t w;
	if (i >= wl_n)
		return;
	if (!ui_svc_nav_wpt_at(wl_slot[i], &w)) {
		wl_build(true);	// it moved (a rename, a compaction): read where they are now
		if (i >= wl_n || !ui_svc_nav_wpt_at(wl_slot[i], &w))
			return;
	}
	str_copy(it->label, sizeof it->label, w.name);
	sbuf_t b;
	sb_init(&b, it->value, sizeof it->value);
	if (wl_by_dist)
		sb_range(&b, wl_key[i], nav_bearing(wl_lat, wl_lon, w.lat, w.lon));
	nav_view_t v;
	ui_svc_nav_view(&v);
	if (v.target.kind == NAV_TARGET_WPT && v.target.number == w.number)
		it->flags |= UI_ITEM_TEMP;	// the one gone to: its dot
}

static void go_to(uint16_t number, const char *name)
{
	if (!ui_svc_nav_goto_wpt(number))
		return;	// the tick tells why
	open_page(PG_POINTER);
	static char t[12 + NAV_NAME_LEN];
	sbuf_t b;
	sb_init(&b, t, sizeof t);
	sb_str(&b, TR(NAV_TOAST_GOING_TO, "Going to "));
	sb_str(&b, name);
	ui_toast(t);
}

static void wpts_select(uint16_t i, bool hold)
{
	(void)hold;
	nav_wpt_t w;
	if (i < wl_n && ui_svc_nav_wpt_at(wl_slot[i], &w))
		go_to(w.number, w.name);
}

static void wpts_context(uint16_t i)
{
	nav_wpt_t w;
	if (i < wl_n && ui_svc_nav_wpt_at(wl_slot[i], &w))
		ui_push(SCR_NAV_WPT, w.number);
}

static void wpts_enter(void)
{
	wl_build(true);
}

const ui_scr_def_t ui_nav_wpts_screen = {
	.name = "nav-wpts", .flags = SF_LIST, .prefix = TRN(NAV_ROW_WAYPOINTS, "Waypoints"),
	.hint = TRN(NAV_HINT_WAYPOINTS, "OK go to  # more  Back"),
	.empty = TRN(NAV_EMPTY_WAYPOINTS, "No waypoints yet. OK on the map marks one."),
	.count = wpts_count, .item = wpts_item, .select = wpts_select, .context = wpts_context, .enter = wpts_enter,
};

// --- One waypoint ---

enum { WA_GOTO, WA_RENAME, WA_DELETE, WA_DIST, WA_LAT, WA_LON, WA_ALT, WA_COUNT };
static nav_wpt_t wa;
static bool wa_ok;
static uint32_t wa_serial;

static void wa_read(void)
{
	nav_view_t v;
	ui_svc_nav_view(&v);
	if (wa_ok && v.serial == wa_serial && wa.number == ui_frame()->arg)
		return;
	wa_serial = v.serial;
	wa_ok = ui_svc_nav_wpt_find(ui_frame()->arg, &wa);
}

// The rows this build has: Rename needs the name editor
static uint16_t wa_row(uint16_t i)
{
	return !CONFIG_CHANNEL_EDIT && i >= WA_RENAME ? (uint16_t)(i + 1u) : i;
}

static uint16_t wa_count(void)
{
	wa_read();
	return wa_ok ? (uint16_t)(CONFIG_CHANNEL_EDIT ? WA_COUNT : WA_COUNT - 1) : 0;
}

static void wa_item(uint16_t i, ui_item_t *it)
{
	static const tr_id_t names[WA_COUNT] = {
		TRN(NAV_ROW_GO_TO, "Go to"), TRN(NAV_ROW_RENAME, "Rename"), TRN(NAV_ROW_DELETE, "Delete"),
		TRN(NAV_LABEL_DISTANCE, "Distance"), TRN(NAV_LABEL_LATITUDE, "Latitude"),
		TRN(NAV_LABEL_LONGITUDE, "Longitude"), TRN(NAV_LABEL_ELEVATION, "Elevation"),
	};
	uint16_t r = wa_row(i);
	if (r >= WA_COUNT || !wa_ok)
		return;
	str_copy(it->label, sizeof it->label, tr(names[r]));
	sbuf_t b;
	sb_init(&b, it->value, sizeof it->value);
	if (r <= WA_DELETE) {
		item_num_set(it, (uint16_t)(i + 1u));
		if (r == WA_DELETE)
			it->flags |= UI_ITEM_WARN;
		return;
	}
	it->flags |= UI_ITEM_INFO;
	nav_view_t v;
	ui_svc_nav_view(&v);
	switch (r) {
	case WA_DIST:
		if (v.fix)
			sb_range(&b, nav_distance_m(v.pos.lat, v.pos.lon, wa.lat, wa.lon),
				 nav_bearing(v.pos.lat, v.pos.lon, wa.lat, wa.lon));
		else
			sb_str(&b, "--");
		break;
	case WA_LAT:
		sb_coord(&b, wa.lat, 'N', 'S');
		break;
	case WA_LON:
		sb_coord(&b, wa.lon, 'E', 'W');
		break;
	default:
		sb_alt(&b, wa.alt_m);
		break;
	}
}

#if CONFIG_CHANNEL_EDIT
static void renamed(void)
{
	if (name_buf[0] != '\0' && ui_svc_nav_wpt_rename(name_number, name_buf))
		ui_toast(TR(NAV_TOAST_RENAMED, "Renamed"));
}
#endif

static void wa_select(uint16_t i, bool hold)
{
	(void)hold;
	if (!wa_ok)
		return;
	switch (wa_row(i)) {
	case WA_GOTO:
		go_to(wa.number, wa.name);
		break;
#if CONFIG_CHANNEL_EDIT
	case WA_RENAME:
		str_copy(name_buf, sizeof name_buf, wa.name);
		name_number = wa.number;
		ui_pop();	// the name editor in place of this page: done, the list
		ui_menus_name_text(name_buf, NAV_NAME_LEN, renamed);
		break;
#endif
	case WA_DELETE:
		confirm_number = wa.number;
		replace(SCR_NAV_CONFIRM, CONFIRM_DELETE);
		break;
	default:
		break;
	}
}

static const char *wa_title(void)
{
	return wa_ok ? wa.name : "";
}

static void wa_enter(void)
{
	wa_ok = false;
	wa_read();
}

const ui_scr_def_t ui_nav_wpt_screen = {
	.name = "nav-wpt", .flags = SF_LIST | SF_NUMBERED, .prefix = TRN(NAV_TITLE_WAYPOINT, "Waypoint"),
	.hint = TRN(HINT_OK_CHOOSE_BACK_CANCELS, "OK choose  Back cancel"),
	.empty = TRN(NAV_WHY_NOT_FOUND, "Waypoint not found"),
	.count = wa_count, .item = wa_item, .select = wa_select, .title = wa_title, .enter = wa_enter,
};

// --- Yes / no for what can't be undone (P7: No first). It stands in place of the menu or the waypoint's page, so an
// answer goes back to the pages or the list ---

static uint16_t confirm_count(void) { return 2; }

static void confirm_item(uint16_t i, ui_item_t *it)
{
	static const tr_id_t yes[] = { TRN(NAV_ROW_YES_CLEAR, "Yes, clear"), TRN(NAV_ROW_YES_RESET, "Yes, reset"),
		TRN(NAV_ROW_YES_DELETE, "Yes, delete") };
	uint16_t kind = ui_frame()->arg;
	if (i == 0) {
		str_copy(it->label, sizeof it->label, TR(NAV_ROW_NO_KEEP, "No, keep it"));
	} else {
		str_copy(it->label, sizeof it->label, tr(yes[kind <= CONFIRM_DELETE ? kind : CONFIRM_CLEAR]));
		it->flags |= UI_ITEM_WARN;
	}
}

static void confirm_select(uint16_t i, bool hold)
{
	(void)hold;
	uint16_t kind = ui_frame()->arg;
	ui_pop();
	if (i == 0)
		return;
	switch (kind) {
	case CONFIRM_CLEAR:
		ui_svc_nav_track_clear();
		ui_toast(TR(NAV_TOAST_TRACK_CLEARED, "Track cleared"));
		break;
	case CONFIRM_TRIP:
		ui_svc_nav_trip_reset();
		ui_toast(TR(NAV_TOAST_TRIP_RESET, "Trip reset"));
		break;
	default:
		if (ui_svc_nav_wpt_delete(confirm_number))
			ui_toast(TR(NAV_TOAST_DELETED, "Waypoint deleted"));
		break;
	}
}

static const char *confirm_body(void)
{
	static char t[80];
	switch (ui_frame()->arg) {
	case CONFIRM_CLEAR:
		return TR(NAV_ASK_CLEAR_TRACK, "Clear the track log? The waypoints stay.");
	case CONFIRM_TRIP:
		return TR(NAV_ASK_RESET_TRIP, "Reset the trip computer to zero?");
	default: {
		nav_wpt_t w;
		sbuf_t b;
		sb_init(&b, t, sizeof t);
		sb_str(&b, TR(NAV_ASK_DELETE, "Delete waypoint "));
		if (ui_svc_nav_wpt_find(confirm_number, &w))
			sb_str(&b, w.name);
		else
			sb_u32(&b, confirm_number, 3);
		sb_chr(&b, '?');
		return t;
	}
	}
}

const ui_scr_def_t ui_nav_confirm_screen = {
	.name = "nav-confirm", .flags = SF_LIST, .prefix = TRN(NAV_TITLE_NAVIGATION, "Navigation"),
	.hint = TRN(HINT_OK_CHOOSE_BACK_CANCELS, "OK choose  Back cancel"),
	.count = confirm_count, .item = confirm_item, .select = confirm_select, .body = confirm_body,
};
#endif
