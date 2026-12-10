// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The scope simulator (docs/spec/ballistics.md 8): the calculator's rifle, load, air and wind shot through one of its
// scopes at a target at the calculator's range. The view is drawn from angles: everything at its true angle from the
// line of sight and the field of view the scope has at its power, so zooming shows less of the range; the reticle's
// marks at their spacings, growing with the power in the first focal plane and true only at one power in the second.
// The turrets move the shot against the reticle a click at a time, the flight is the solver's, the group the rifle's;
// steel swings on its chains (steel.c) and rings back after the bullet's flight and the sound's. Keys: arrows the
// turrets, 2 4 6 8 the aim (finer the higher the power), 5 back on the target, 1 3 the power, OK fire, * dial the
// solution, 0 the turrets to zero, 7 the target camera, 9 repaint or stand the target up, # the menu
#include "config.h"
#if CONFIG_BALLISTICS
#include <string.h>
#include "ui_nav.h"
#include "ui_ballistics.h"
#include "ballistics/ammo.h"
#include "ballistics/shot.h"
#include "ballistics/steel.h"
#include "navigate/nav_geo.h"
#include "gfx.h"

#define HITS_MAX	24
#define EYE_MM		600		// the eye over the ground at the bench
#define URAD_DEG	17453		// microradians a degree
#define PEK_ROWS	40		// the Veracity PH display's table

typedef struct {
	int cx, cy;		// where the view's center is on the screen
	int32_t kq;		// pixels a microradian, Q16
	int32_t ax, ay;		// the view's center: microradians right of and up from the target's center
	int32_t d;		// the target's distance, m
	int32_t base;		// the target's ground line, microradians (from the line of sight)
	int32_t los;		// (target center height - eye height) / distance: the line of sight over the slope, urad
} view_t;

static struct {
	uint32_t seen;			// the profile the turrets were set for (0: set them up on entry)
	int32_t aim_x, aim_y;		// the aim off the target's center, urad
	int32_t el, wd;			// the turrets: m-units up and right
	int32_t el_show, wd_show;	// the drums as drawn (they turn toward el and wd)
	int32_t mag_show;		// the power as drawn, x 10 (the lever turns)
	bool fire;			// OK pressed: the tick shoots
	uint32_t shot_ms;		// the last shot (recoil); its strike at impact_ms
	uint32_t impact_ms;
	bool impact_due;
	int32_t ix, iy;			// the strike on the target's plane, mm (right, up of its center)
	uint32_t p_gms;			// the bullet's momentum there, g m/s
	uint32_t e_ftlb;		// its energy there
	uint32_t muzzle_j;		// the shot's energy at the muzzle (recoil)
	uint8_t n;			// hits on the target
	struct {
		int16_t x, y;		// mm
		uint8_t d;		// a hole's or a splash's size, mm (a splash: 2 mm a unit)
	} hit[HITS_MAX];
	steel_t steel;
	uint32_t step_ms;
	uint8_t fallen;			// a knocked down animal: 0 up, 1 falling
	uint32_t fall_ms;
	uint32_t flash_ms;		// the flasher's HIT started
	uint32_t spray_ms;		// the spray can's run started
	bool cam;			// the target camera
	uint16_t chrono_fps;
	uint16_t v_fps;			// the bullet's speed at the target
	uint32_t p_fine;		// its momentum there, g m/s (fine enough for a pellet)
	struct {			// the shotgun's last pattern: drawn again from its seed, not kept pellet by pellet
		uint32_t seed;		// from the clock at the shot: every pattern new
		uint32_t ms;		// the shot string got there (0: none on show)
		uint16_t n, hits, vitals;
		int32_t sigma_mm;	// its spread there
		int32_t cx, cy;		// its center on the target's plane, mm
	} pat;
	uint8_t dust_kind;		// the puff: 0 dust, 1 blood, 2 alien blood (green), 3 sparks off alien skin
	struct {
		uint32_t ms;		// the hit (0: none on show)
		int16_t x, y;		// where, mm on the creature (its on_target frame)
		uint16_t pen, body;	// the bullet's path in it and the body's depth there, mm
		uint8_t bore10, exp10;	// the bullet's diameter (0.1 mm) and its expansion (x10)
		uint8_t tc;		// the temporary cavity's diameter, cm
		uint8_t flags;		// W_EXIT, W_SHOCK, W_PING
		uint16_t organs;	// the organs the channel passed through (bits, the creature's table order)
	} wound;
	uint32_t dust_ms;		// a miss's dust
	int32_t dust_az, dust_el;	// where (urad)
	int32_t dust_r_mm, dust_s;	// the cloud's size (mm) and distance (m)
	uint32_t rng;
	char msg[40];
	// the Eliminator: its last reading and the holdover it lights
	struct {
		uint8_t state;		// LRF_*
		bool due;		// the button: the tick ranges
		uint16_t m;		// the reading, m
		int16_t hold;		// the holdover there: the lit point's angle under the center, urad
		int16_t wind10;		// a 10 mph wind's hold there, straight across, urad
		uint16_t ftlb, fps;	// the bullet's energy and speed there
		int16_t bdc[9];		// no reading: the holds for 100 to 900 m (INT16_MAX: not reached)
	} lrf;
	// the Veracity PH: the come-ups from the zero out, a row every step, for its display
	struct {
		uint16_t from, step;
		uint8_t n;
		int16_t up[PEK_ROWS];	// 0.01 MOA
		int16_t wind[PEK_ROWS];	// the wind's hold there, 0.01 MOA (+ right)
	} pek;
} sim;

enum { LRF_NONE, LRF_OK, LRF_ERROR, LRF_TOOFAR };

// --- Colors: the range's and the instrument's ---
enum { C_SKY, C_SKY2, C_MTN, C_MTN2, C_FAR, C_NEAR, C_TUFT, C_PLANT, C_WHITE, C_BLACK, C_WOOD, C_STEEL, C_RED, C_DUST,
	C_SKIN, C_BELLY, C_COUNT };
static color_t col[C_COUNT];

static void colors(uint8_t theme, uint8_t dim)
{
	// sky, the far range (hazy), the near range lit and shaded, the far and near ground, tufts or stones, plants
	static const uint32_t alpine[] = { 0x8cc3ea, 0x9db4cc, 0x7e8b99, 0x5f6b78, 0x8fbd5e, 0x6fa344, 0x4f7f2e,
		0x2f5a35 };
	static const uint32_t desert[] = { 0x9ccbea, 0xb9a8a6, 0x9b6f52, 0x7a5340, 0xe8cf9c, 0xdcbd86, 0xb89462,
		0x3f7d3b };
	// the snowfield: an overcast sky, the far forest (and firs past 800 m), firs past 300 m, bark, the snow far and
	// near, its drifts' shade, the near firs
	static const uint32_t snow[] = { 0xd3dbe2, 0x9aa8b4, 0x5e7268, 0x4a4640, 0xe4eaef, 0xf2f5f7, 0xc6d0da,
		0x2f4a3b };
	// Area 51: the Nevada sky and haze, rugged brown ranges, the dry lake's pale bed, sand, scrub, the Humvees' tan
	static const uint32_t a51[] = { 0x9fcbe8, 0xb7a99f, 0x8f7563, 0x5a4a3c, 0xe4d9c4, 0xd2bf97, 0x9a8a6c,
		0x7d6b45 };
	const uint32_t *t = theme == TH_ALPINE ? alpine : theme == TH_SNOW ? snow : theme == TH_A51 ? a51 : desert;
	for (int i = 0; i <= C_PLANT; i++)
		col[i] = RGB565(t[i] >> 16, t[i] >> 8 & 0xFF, t[i] & 0xFF);
	col[C_WHITE] = RGB565(0xFF, 0xFF, 0xFF);	// the screen's own white and black: two fewer of the frame's 16
	col[C_BLACK] = RGB565(0, 0, 0);
	col[C_WOOD] = RGB565(0x7a, 0x4e, 0x2e);
	col[C_STEEL] = RGB565(0x8d, 0x93, 0x9a);
	col[C_RED] = RGB565(0xff, 0x3b, 0x30);
	col[C_SKIN] = RGB565(0x4f, 0x8a, 0x3c);		// the reptilian: wet green, a paler belly
	col[C_BELLY] = RGB565(0x9b, 0xb3, 0x5a);
	col[C_DUST] = theme == TH_SNOW ? RGB565(0xdd, 0xe5, 0xec) : theme != TH_ALPINE ? RGB565(0xd9, 0xc2, 0x96) :
		RGB565(0xa8, 0x93, 0x74);
	if (theme == TH_NIGHT) {
		// night vision: each color's lightness in the tube's green, the night's sky darker than the land; the
		// reticle's own light (red) stays
		for (int i = 0; i < C_COUNT; i++) {
			if (i == C_RED)
				continue;
			color_t c = col[i];
			uint32_t r = (uint32_t)(c >> 11) << 3, g = (uint32_t)(c >> 5 & 63u) << 2, b = (uint32_t)(c & 31u) << 3;
			uint32_t l = (r * 77u + g * 150u + b * 29u) >> 8;
			l = i <= C_SKY2 ? l * 30u / 100u : l * 75u / 100u + 20u;
			l = l > 255u ? 255u : l;
			col[i] = RGB565(l / 4u, l, l / 5u);
		}
	}
	// A small exit pupil (high power, a small objective) darkens the picture
	if (dim > 0)
		for (int i = 0; i < C_COUNT; i++)
			if (i != C_RED)
				col[i] = gfx_mix(RGB565(0, 0, 0), col[i], dim);
}

// --- Numbers ---

static uint32_t rnd(void)
{
	sim.rng = sim.rng * 1664525u + 1013904223u;
	return sim.rng >> 8;
}

// Roughly normal, mean 0, standard deviation 1024
static int32_t gauss(void)
{
	int32_t s = 0;
	for (int i = 0; i < 4; i++)
		s += (int32_t)(rnd() & 0xFFF);
	return (s - 4 * 2048) * 1024 / 2365;
}

static uint32_t hash(uint32_t x)
{
	x ^= x >> 16;
	x *= 0x7feb352du;
	x ^= x >> 15;
	x *= 0x846ca68bu;
	return x ^ (x >> 16);
}

static int32_t isqrt(int64_t v)
{
	return v <= 0 ? 0 : (int32_t)nav_isqrt64((uint64_t)v);
}

// --- The view: angles to the screen ---

static int px_x(const view_t *v, int32_t az)
{
	return v->cx + (int)(((int64_t)(az - v->ax) * v->kq) >> 16);
}

static int px_y(const view_t *v, int32_t el)
{
	return v->cy - (int)(((int64_t)(el - v->ay) * v->kq) >> 16);
}

static int px_len(const view_t *v, int32_t urad)
{
	return (int)(((int64_t)urad * v->kq) >> 16);
}

// A length on the target's plane (mm) as an angle
static int32_t ur(const view_t *v, int32_t mm)
{
	return (int32_t)((int64_t)mm * 1000 / v->d);
}

// A live target turned: its shapes drawn narrower across (Q16), its hits read back to its own frame
static int32_t xs_q16 = 65536;

static int32_t ux(const view_t *v, int32_t mm)
{
	return ur(v, (int32_t)((int64_t)mm * xs_q16 >> 16));
}

// Shapes on the target's plane, mm from its center (y up)
static void t_fill(const view_t *v, int32_t x0, int32_t y0, int32_t x1, int32_t y1, color_t c)
{
	int a = px_x(v, ux(v, x0)), b = px_x(v, ux(v, x1)), t = px_y(v, ur(v, y1)), u = px_y(v, ur(v, y0));
	gfx_fill(a, t, b - a > 0 ? b - a : 1, u - t > 0 ? u - t : 1, c);
}

static void t_ell(const view_t *v, int32_t x, int32_t y, int32_t rx, int32_t ry, color_t c)
{
	gfx_ellipse(px_x(v, ux(v, x)), px_y(v, ur(v, y)), px_len(v, ux(v, rx)), px_len(v, ur(v, ry)), c);
}

static void t_line(const view_t *v, int32_t x0, int32_t y0, int32_t x1, int32_t y1, int32_t w_mm, color_t c)
{
	int t = px_len(v, ur(v, w_mm));
	gfx_line(px_x(v, ux(v, x0)), px_y(v, ur(v, y0)), px_x(v, ux(v, x1)), px_y(v, ur(v, y1)), t < 1 ? 1 : t, c);
}

static void t_quad(const view_t *v, const int16_t *p, color_t c)
{
	gfx_quad(px_x(v, ux(v, p[0])), px_y(v, ur(v, p[1])), px_x(v, ux(v, p[2])), px_y(v, ur(v, p[3])),
		 px_x(v, ux(v, p[4])), px_y(v, ur(v, p[5])), px_x(v, ux(v, p[6])), px_y(v, ur(v, p[7])), c);
}

// A thing on the ground of the range at s meters out and x meters across, h meters up: its angles from the line of
// sight (on a steady slope the near ground looks the same uphill and down: what the slope changes is beyond the target)
static int32_t g_az(int32_t x_mm, int32_t s_m)
{
	return (int32_t)((int64_t)x_mm * 1000 / s_m);
}

static int32_t g_el(const view_t *v, int32_t h_mm, int32_t s_m)
{
	return (int32_t)((int64_t)(h_mm - EYE_MM) * 1000 / s_m) - v->los;
}

// --- The range: sky, mountains or a crest, the far ground, the near ground and what stands on it ---

// The mountains: two ranges, each a ridge of triangle waves of many sizes (sharp peaks at every scale) over the
// horizon, in microradians; the far one hazier. Light from the left: a face turned away from it is dark, found by
// looking up-left along the slope (60 degrees) to the ridge above the point, so the shade's edges run down the
// mountain, never straight down. Snow above a ragged snowline near the tops (alpine); bare rock with loose stones
// (desert)
typedef struct {
	int32_t per, amp, ph;
} wave_t;
static const wave_t front_alpine[] = { { 32000, 7000, 7400 }, { 16500, 3300, 1300 }, { 8700, 1700, 3900 },
	{ 4300, 740, 560 }, { 2000, 370, 930 } };
static const wave_t front_desert[] = { { 28000, 4100, 7400 }, { 13000, 2200, 1300 }, { 6900, 1500, 3900 },
	{ 3100, 930, 560 }, { 1300, 560, 930 }, { 740, 280, 190 } };
static const wave_t back_range[] = { { 39000, 4400, 16700 }, { 19000, 2200, 5700 }, { 7600, 1100, 1700 },
	{ 3500, 560, 370 } };

static int32_t waves(const wave_t *w, int n, int32_t az)
{
	int32_t h = 0;
	for (int i = 0; i < n; i++) {
		int32_t p = ((az + w[i].ph) % w[i].per + w[i].per) % w[i].per, half = w[i].per / 2;
		h += (int32_t)((int64_t)w[i].amp * (p < half ? p : w[i].per - p) / half);
	}
	return h;
}

// The target's center over its ground (mm): where the line of sight ends
static int32_t target_height(uint8_t tg)
{
	switch (tg) {
	case TG_MAGPIE: return 1300;
	case TG_RABBIT: return 110;
	case TG_IPSC: return 1150;
	case TG_BIGFOOT: return 1600;	// the chest of a 2.3 m (7 ft 6 in) one
	case TG_ALIEN: return 600;	// ... of a 1.07 m (3 ft 6 in) one
	case TG_REPTILE: return 1500;	// ... of a 2.13 m (7 ft) one
	default: return 1000;
	}
}

#define TOPS	380			// the front ridge's top a column, from MARGIN left of the view
#define MARGIN	130
static int16_t topf[TOPS];

static int32_t col_az(const view_t *v, int x)
{
	return v->ax + (int32_t)(((int64_t)(x - v->cx) << 16) / v->kq);
}

static void mountains(const view_t *v, int x0, int x1, int sky_y, int32_t horizon, uint8_t theme)
{
	bool alpine = theme == TH_ALPINE;
	const wave_t *fw = alpine ? front_alpine : front_desert;
	int fn = alpine ? 5 : 6;
	int32_t upx = (int32_t)(65536 / (v->kq > 0 ? v->kq : 1));	// microradians a pixel
	if (upx < 1)
		upx = 1;
	int n = x1 - x0 + MARGIN;
	if (n > TOPS)
		n = TOPS;
	for (int i = 0; i < n; i++)
		topf[i] = (int16_t)px_y(v, horizon + 1100 + waves(fw, fn, col_az(v, x0 - MARGIN + i)));
	for (int x = x0; x < x1; x++) {
		int32_t az = col_az(v, x);
		// the far range, its tops white where they are high (alpine)
		int32_t hb = 2600 + waves(back_range, 4, az);
		int tb = px_y(v, horizon + hb);
		if (tb < sky_y) {
			gfx_vline(x, tb, sky_y - tb, col[C_SKY2]);
			if (alpine && hb > 5900) {
				int sn = px_y(v, horizon + 5900 + (int32_t)(hash((uint32_t)(az + 900000) / 700u) % 740u));
				if (sn > tb)
					gfx_vline(x, tb, sn - tb, col[C_WHITE]);
			}
		}
		// the near range, a run of one color at a time down the column
		int i = x - x0 + MARGIN;
		if (i >= TOPS)
			i = TOPS - 1;
		int tf = topf[i];
		if (tf >= sky_y)
			continue;
		int run_y = tf;
		color_t run_c = 0;
		bool run = false;
		for (int y = tf; y < sky_y; y++) {
			int t = y - tf;
			int xs = i - t * 37 / 64;		// up-left along the slope to the ridge
			if (xs < 2)
				xs = 2;
			if (xs > TOPS - 3)
				xs = TOPS - 3;
			bool shaded = (topf[xs + 2] - topf[xs - 2]) * 5 > 4;
			color_t c = col[shaded ? C_MTN2 : C_MTN];
			if (alpine) {
				int32_t el = v->ay + (int32_t)(((int64_t)(v->cy - y) << 16) / v->kq) - horizon;
				uint32_t az_s = (uint32_t)(col_az(v, x0 - MARGIN + xs) + 900000);
				int32_t noise = (int32_t)(hash(az_s / 500u) % 1100u);
				if (el > 6800 + noise && t * upx < 3000)
					c = col[shaded ? C_SKY : C_WHITE];
			} else if (!shaded && hash((uint32_t)(xs * 7 + y * 131)) % 23u == 0) {
				c = col[C_MTN2];			// loose rock on the lit faces
			}
			if (!run || c != run_c) {
				if (run)
					gfx_vline(x, run_y, y - run_y, run_c);
				run = true;
				run_y = y;
				run_c = c;
			}
		}
		if (run)
			gfx_vline(x, run_y, sky_y - run_y, run_c);
	}
}

// The snowfield's far edge: a forest kilometers off, a hazy band of fir tops
static const wave_t firs[] = { { 700, 420, 0 }, { 260, 170, 90 }, { 1900, 230, 400 } };

static void treeline(const view_t *v, int x0, int x1, int sky_y, int32_t horizon)
{
	for (int x = x0; x < x1; x++) {
		int top = px_y(v, horizon + 120 + waves(firs, 3, col_az(v, x)));
		if (top < sky_y)
			gfx_vline(x, top, sky_y - top, col[C_SKY2]);
	}
}

static void draw_land(const view_t *v, int x0, int y0, int x1, int y1, uint8_t theme, int32_t incl_d)
{
	int32_t horizon = -v->los - (int32_t)((int64_t)EYE_MM * 1000 / (v->d * 40));	// far ground's edge
	int32_t crest = horizon;
	bool uphill = incl_d >= 2, downhill = incl_d <= -2;
	if (uphill)
		crest = g_el(v, 0, v->d + (v->d / 6 > 30 ? v->d / 6 : 30));	// the slope's top, just behind
	if (downhill)
		horizon = -incl_d * URAD_DEG;					// the valley's far side
	int sky_y = px_y(v, uphill ? crest : horizon), base_y = px_y(v, v->base);
	int sky_end = sky_y < y1 ? sky_y : y1;
	if (sky_end > y0)
		gfx_fill(x0, y0, x1 - x0, sky_end - y0, col[C_SKY]);
	if (!uphill && sky_end > y0) {
		if (theme == TH_SNOW)
			treeline(v, x0, x1, sky_end, horizon);
		else
			mountains(v, x0, x1, sky_end, horizon, theme);
	}
	// the far ground: from the horizon (or the crest) to the target's ground line
	if (base_y > sky_y)
		gfx_fill(x0, sky_y, x1 - x0, base_y - sky_y, col[C_FAR]);
	// furrows across it, finer farther
	for (int k = 1; k < 6; k++) {
		int32_t s = v->d + k * k * v->d / 8;
		int y = px_y(v, g_el(v, 0, s));
		if (y > sky_y && y < base_y)
			gfx_hline(x0, y, x1 - x0, col[k & 1 ? C_NEAR : C_FAR]);
	}
	// the near ground
	if (base_y < y1)
		gfx_fill(x0, base_y, x1 - x0, y1 - base_y, col[C_NEAR]);
}

// Tufts of grass (alpine) or stones and shrubs (desert) scattered over the near ground, each where a hash puts it;
// those far from the target's distance blur at high power
static void draw_tufts(const view_t *v, uint8_t theme, uint16_t mag10)
{
	for (uint32_t i = 0; i < 120; i++) {
		uint32_t hsh = hash(i * 2654435761u + 7u);
		int32_t s = 8 + (int32_t)(hsh % (uint32_t)(v->d * 11 / 10));
		int32_t x = ((int32_t)(hsh >> 12 & 0x3FF) - 512) * s * 60 / 512;	// within 60 mrad either side
		int px = px_x(v, g_az(x, s)), py = px_y(v, g_el(v, 0, s));
		int hp = px_len(v, (int32_t)((int64_t)(theme == TH_DESERT ? 180 : 260) * 1000 / s));
		if (hp < 1 || hp > 60 || px < -20 || px > gfx_width() + 20)
			continue;
		bool blur = mag10 > 100 && (s < v->d * 6 / 10 || s > v->d * 14 / 10);
		if (theme == TH_A51) {
			if (i % 3 == 0)		// sparse sagebrush on the lake's edge
				gfx_ellipse(px, py - hp / 4, hp / 3 + 1, hp / 4 + 1, col[C_TUFT]);
		} else if (theme == TH_SNOW) {
			gfx_ellipse(px, py - hp / 6, hp + 1, hp / 5 + 1, col[C_TUFT]);	// a drift's shaded lee
		} else if (theme != TH_ALPINE) {
			if (hsh & 1)
				gfx_ellipse(px, py - hp / 3, hp / 2 + 1, hp / 3 + 1, col[C_TUFT]);	// a stone
			else
				gfx_ellipse(px, py - hp / 2, hp / 2 + 1, hp / 2, col[blur ? C_FAR : C_MTN2]);	// a shrub
		} else if (blur || hp < 3) {
			gfx_ellipse(px, py - hp / 2, hp / 2 + 1, hp / 2, col[C_TUFT]);
		} else {
			gfx_line(px, py, px - hp / 3, py - hp, 1, col[C_TUFT]);
			gfx_line(px, py, px, py - hp, 1, col[C_TUFT]);
			gfx_line(px, py, px + hp / 3, py - hp * 4 / 5, 1, col[C_TUFT]);
		}
	}
}

// The crosswind at s meters (m/s x 10, right positive) and the wind along the line of fire (toward the target)
static void wind_at(int32_t s, int32_t *cross, int32_t *along)
{
	uint8_t z = 0;
	if (ball_p[BP_ZONES] > 1 && s > ball_p[BP_W1U])
		z = ball_p[BP_ZONES] > 2 && s > ball_p[BP_W2U] ? 2 : 1;
	static const uint8_t sp[3] = { BP_W1S, BP_W2S, BP_W3S }, fr[3] = { BP_W1D, BP_W2D, BP_W3D };
	int32_t spd = ball_p[sp[z]], deg = ball_p[fr[z]] % 12 * 30;	// from that clock
	*cross = -spd * nav_sin_q14(deg) / 16384;		// from the left (9 o'clock) blows right
	*along = -spd * nav_cos_q14(deg) / 16384;		// from 12 blows back at the shooter
}

// The wind flag halfway, 1.5 m right of the line: it streams downwind, higher the stronger, and flutters
static void draw_flag(const view_t *v, uint32_t now)
{
	int32_t s = v->d / 2 > 5 ? v->d / 2 : 5, cross, along;
	wind_at(s, &cross, &along);
	int32_t spd = isqrt((int64_t)cross * cross + (int64_t)along * along);	// 0.1 m/s
	int bx = px_x(v, g_az(1500, s)), by = px_y(v, g_el(v, 0, s)), ty = px_y(v, g_el(v, 3000, s));
	if (bx < -40 || bx > gfx_width() + 40)
		return;
	gfx_line(bx, by, bx, ty, 1, col[C_STEEL]);
	int len = px_len(v, (int32_t)(1200LL * 1000 / s));
	if (len < 2)
		len = 2;
	// up from hanging: 12 degrees a m/s, level from 7.5 m/s
	int32_t lift = spd * 12 / 10;
	if (lift > 90)
		lift = 90;
	int32_t flut = spd > 5 ? nav_sin_q14((int32_t)(now / 4u % 360u)) * (int32_t)(spd > 40 ? 6 : 3) / 16384 : 0;
	int32_t ang = lift + flut;
	int32_t dx = spd > 0 ? (int32_t)len * nav_sin_q14(ang) / 16384 * cross / spd : 0;
	int32_t dy = (int32_t)len * nav_cos_q14(ang) / 16384;
	int w = len / 3 > 1 ? len / 3 : 1;
	gfx_tri(bx, ty, bx, ty + w, bx + (int)dx, ty + (int)dy + w / 2, col[C_RED]);
	gfx_line(bx, ty + w / 2, bx + (int)dx / 2, ty + (int)dy / 2 + w / 2, 1, col[C_WHITE]);
}

// --- The snowfield's firs: where they stand (out from the bench, across from the line of fire), how tall ---

typedef struct {
	uint16_t s;		// m
	int16_t x_dm;		// across, 0.1 m, right +
	uint8_t h_dm;		// height, 0.1 m
} fir_t;
// 44 placed at random (a fixed seed: the same field every time), 70 m to 2 km out, anywhere within 70 mrad of the
// line of fire but a lane along it
static const fir_t fir[] = { { 71, -37, 135 }, { 76, -36, 99 }, { 82, 40, 109 }, { 88, -61, 101 },
	{ 95, -62, 121 }, { 104, -40, 68 }, { 110, -36, 81 }, { 120, 63, 51 }, { 131, -56, 52 }, { 142, -80, 60 },
	{ 152, 97, 55 }, { 167, -68, 100 }, { 180, 101, 125 }, { 191, -72, 113 }, { 208, -104, 106 },
	{ 225, 68, 68 }, { 242, 66, 135 }, { 261, -48, 86 }, { 284, 197, 77 }, { 307, -141, 65 },
	{ 328, 191, 137 }, { 363, -54, 124 }, { 388, -80, 104 }, { 418, -110, 73 }, { 458, 195, 60 },
	{ 489, 181, 57 }, { 531, 236, 84 }, { 582, -80, 118 }, { 627, 180, 57 }, { 671, 68, 77 },
	{ 717, -378, 63 }, { 779, -60, 92 }, { 856, -581, 127 }, { 911, 272, 94 }, { 980, -580, 103 },
	{ 1086, -563, 106 }, { 1143, 284, 101 }, { 1267, -614, 133 }, { 1369, 480, 96 }, { 1456, -459, 74 },
	{ 1604, 381, 110 }, { 1729, 1060, 109 }, { 1841, 1051, 74 }, { 1977, -724, 126 } };
#define FIRS	(sizeof fir / sizeof fir[0])

// A fir from the side: a short trunk, three tiers of branches, snow along each tier's lower edge and on the top.
// Hazier the farther (dark green near, grey-green past 300 m, the far forest's blue-grey past 800 m); at high power
// one well short of or past the target's range (where the scope is focused) loses its detail
static void draw_fir(const view_t *v, const fir_t *f, uint16_t mag10)
{
	int32_t h = f->h_dm * 100, x = f->x_dm * 100;
	int base = px_y(v, g_el(v, 0, f->s)), top = px_y(v, g_el(v, h, f->s)), cx = px_x(v, g_az(x, f->s));
	int ht = base - top;
	if (ht < 3)
		return;
	int hw = px_len(v, g_az(h * 22 / 100, f->s));
	color_t green = col[f->s < 300 ? C_PLANT : f->s < 800 ? C_MTN : C_SKY2];
	bool soft = ht < 6 || (mag10 > 80 && (f->s * 2 < v->d || f->s > v->d * 2));
	gfx_fill(cx - hw / 10, base - ht * 15 / 100, hw / 5 + 1, ht * 15 / 100 + 1, f->s < 300 ? col[C_MTN2] : green);
	for (int k = 0; k < 3; k++) {
		int yb = base - ht * (12 + 28 * k) / 100, yt = k == 2 ? top : base - ht * (52 + 24 * k) / 100;
		int w = hw * (100 - 24 * k) / 100;
		gfx_tri(cx, yt, cx - w, yb, cx + w, yb, green);
		if (soft)
			continue;
		gfx_hline(cx - w * 8 / 10, yb, w * 16 / 10 + 1, col[C_WHITE]);
		gfx_line(cx - w * 3 / 10, yt + (yb - yt) * 3 / 10, cx - w * 7 / 10, yb - (yb - yt) / 6, 1, col[C_WHITE]);
	}
	if (!soft)
		gfx_disc(cx, top + 1, ht / 40 + 1, col[C_WHITE]);
}

// The firs past the target (far) or short of it (near), far to near
static void draw_firs(const view_t *v, bool near, uint16_t mag10)
{
	for (int i = (int)FIRS - 1; i >= 0; i--)
		if ((fir[i].s < v->d) == near)
			draw_fir(v, &fir[i], mag10);
}

// Where the beam meets a fir: the nearest one it passes through (its spot half a milliradian across), m; 0 none
static uint32_t lrf_firs(int32_t climb)
{
	for (unsigned i = 0; i < FIRS; i++) {
		const fir_t *f = &fir[i];
		int32_t h = f->h_dm * 100, spot = f->s / 2;
		int32_t bx = (int32_t)((int64_t)sim.aim_x * f->s / 1000) - f->x_dm * 100;	// the beam across, mm
		int32_t by = EYE_MM + (int32_t)((int64_t)climb * f->s / 1000);		// over the snow, mm
		if (bx < 0)
			bx = -bx;
		if (by < -spot || by > h + spot)
			continue;
		int32_t half = by < h * 12 / 100 ? h * 2 / 100 : h * 22 / 100 * (h - by) / (h * 88 / 100);
		if (bx <= half + spot)
			return f->s;
	}
	return 0;
}

// Snow falling between the scope and the target, drifting with the wind
static void snowfall(int cx, int cy, int R, uint32_t now)
{
	int32_t cross, along;
	wind_at(ball_p[BP_RANGE] / 4, &cross, &along);
	for (uint32_t i = 0; i < 70; i++) {
		uint32_t hs = hash(i * 7919u + 3u);
		int32_t fall = 18 + (int32_t)(hs >> 24 & 31u), drift = 6 + cross / 4;
		int32_t x = (int32_t)(hs % (uint32_t)(2 * R)) + drift * (int32_t)(now % 100000u) / 1000;
		int32_t y = (int32_t)((hs >> 12) % (uint32_t)(2 * R)) + fall * (int32_t)(now % 100000u) / 1000;
		x = ((x % (2 * R)) + 2 * R) % (2 * R);
		y %= 2 * R;
		if (hs & 0x100u)
			gfx_pixel(cx - R + x, cy - R + y, col[C_WHITE]);
		else
			gfx_fill(cx - R + x, cy - R + y, 2, 2, col[C_WHITE]);
	}
}

// --- Area 51: an air base far off across the dry lake, a razor wire fence, Humvees on patrol, now and then a UFO ---

// A box at s meters out, mm across and up (on the ground there)
static void box_at(const view_t *v, int32_t s, int32_t x0, int32_t y0, int32_t x1, int32_t y1, color_t c)
{
	int a = px_x(v, g_az(x0, s)), b = px_x(v, g_az(x1, s)), t = px_y(v, g_el(v, y1, s)), u = px_y(v, g_el(v, y0, s));
	gfx_fill(a, t, b - a > 0 ? b - a : 1, u - t > 0 ? u - t : 1, c);
}

#define FENCE_M	800
static const struct {
	int16_t s, speed_dm;	// m out; m/s x 10 across (+ right)
	int16_t x0;		// m across at the start
} hv[] = { { 260, 90, -20 }, { 620, -140, 60 }, { 1450, 110, -150 } };

// Where a Humvee is across, mm: driving across and back into view, 70 mrad either side of the line of fire
static int32_t hv_x(unsigned i, uint32_t now)
{
	int32_t w = hv[i].s * 70;	// mm, half the run: 70 mrad either side
	int64_t x = (int64_t)hv[i].x0 * 1000 + (int64_t)hv[i].speed_dm * (int64_t)(now % 3600000u) / 10;
	return (int32_t)(((x + w) % (2 * w) + 2 * w) % (2 * w)) - w;
}

static void humvee(const view_t *v, unsigned i, uint32_t now)
{
	int32_t s = hv[i].s, x = hv_x(i, now), dir = hv[i].speed_dm > 0 ? 1 : -1;
	color_t tan = col[C_PLANT], dark = col[C_MTN2];
	// its dust behind it
	for (int k = 1; k <= 3; k++) {
		int32_t dx = x - dir * (2400 + k * 700);
		int px = px_x(v, g_az(dx, s)), py = px_y(v, g_el(v, 300 + k * 150, s)), r = px_len(v, g_az(250 + k * 200, s));
		gfx_ellipse(px, py, r + 1, r * 2 / 3 + 1, col[C_DUST]);
	}
	box_at(v, s, x - 2400, 500, x + 2400, 1500, tan);			// the body
	box_at(v, s, x - 1100 * dir - 200, 1500, x + 1400 * dir, 1900, tan);	// the cab
	box_at(v, s, x - 900, 1560, x + 1100, 1800, dark);			// its windows
	box_at(v, s, x - 300, 1900, x + 400, 2300, dark);			// the gunner's ring
	for (int k = -1; k <= 1; k += 2) {
		int px = px_x(v, g_az(x + k * 1600, s)), py = px_y(v, g_el(v, 450, s)), r = px_len(v, g_az(450, s));
		gfx_disc(px, py, r > 0 ? r : 1, col[C_BLACK]);
	}
}

static void draw_area51(const view_t *v, uint32_t now, bool near)
{
	if (!near) {
		// the base, 6 km off on the lake bed: hangars, the tower, the runway along the horizon
		static const int16_t hang[][3] = { { -95, 14, 4 }, { -76, 16, 5 }, { -55, 12, 4 }, { 40, 18, 5 } };	// mrad
		int32_t s = 6000;
		for (unsigned k = 0; k < sizeof hang / sizeof hang[0]; k++) {
			int32_t xm = hang[k][0] * s, w = hang[k][1] * s / 2, h = hang[k][2] * s;
			box_at(v, s, xm - w, 0, xm + w, h, col[C_SKY2]);
			box_at(v, s, xm - w, h - h / 6, xm + w, h, col[C_WHITE]);
		}
		box_at(v, s, -25 * s - 600, 0, -25 * s + 600, 7 * s, col[C_SKY2]);	// the tower
		box_at(v, s, -25 * s - 1500, 7 * s - 1800, -25 * s + 1500, 7 * s, col[C_MTN]);
		box_at(v, s, -200 * s, 0, 160 * s, 200, col[C_MTN2]);			// the runway
		// a UFO across the sky every 23 s, lights blinking: 6 s from 120 mrad left to 120 right, 15 mrad up
		uint32_t ph = now % 23000u;
		if (ph < 6000u) {
			int32_t az = -120000 + (int32_t)ph * 40, el = 15000 + (int32_t)(nav_sin_q14((int32_t)(ph / 20u)) / 8);
			int ux = px_x(v, az), uy = px_y(v, el - v->los), rx = px_len(v, 4500), ry = px_len(v, 1200);
			gfx_ellipse(ux, uy, rx > 2 ? rx : 2, ry > 1 ? ry : 1, col[C_STEEL]);
			gfx_ellipse(ux, uy - ry, rx / 3 + 1, ry + 1, col[C_WHITE]);
			for (int k = -2; k <= 2; k++)
				if (((ph / 150u) + (uint32_t)k) & 1u)
					gfx_disc(ux + k * rx / 3, uy + ry / 3, rx / 14 + 1, k & 1 ? col[C_RED] : col[C_WHITE]);
		}
	}
	// the fence: posts every 3 m, three wires, the razor wire coiled along the top, a sign or two
	if ((FENCE_M < v->d) == near) {
		int32_t s = FENCE_M, top = 2400;
		box_at(v, s, -120000, 600, 120000, 620, col[C_MTN2]);
		box_at(v, s, -120000, 1200, 120000, 1220, col[C_MTN2]);
		box_at(v, s, -120000, 1800, 120000, 1820, col[C_MTN2]);
		for (int32_t x = -120000; x <= 120000; x += 3000)
			box_at(v, s, x - 40, 0, x + 40, top, col[C_MTN2]);
		int r = px_len(v, g_az(260, s));
		for (int32_t x = -120000; x <= 120000; x += 1000)
			gfx_circle(px_x(v, g_az(x, s)), px_y(v, g_el(v, top + 260, s)), r > 1 ? r : 1, col[C_STEEL]);
		for (int32_t x = -12000; x <= 12000; x += 24000) {
			box_at(v, s, x - 300, 1000, x + 300, 1450, col[C_WHITE]);
			box_at(v, s, x - 300, 1330, x + 300, 1450, col[C_RED]);
		}
	}
	for (unsigned i = 0; i < sizeof hv / sizeof hv[0]; i++)
		if ((hv[i].s < v->d) == near)
			humvee(v, i, now);
}

// What the laser meets of it: a Humvee, the fence (the nearest), m; 0 none
static uint32_t lrf_area51(int32_t climb, uint32_t now)
{
	uint32_t best = 0;
	for (unsigned i = 0; i < sizeof hv / sizeof hv[0]; i++) {
		int32_t s = hv[i].s, bx = (int32_t)((int64_t)sim.aim_x * s / 1000) - hv_x(i, now);
		int32_t by = EYE_MM + (int32_t)((int64_t)climb * s / 1000), spot = s / 2;
		if (by >= -spot && by <= 2300 + spot && bx >= -2400 - spot && bx <= 2400 + spot && (best == 0 || (uint32_t)s < best))
			best = (uint32_t)s;
	}
	int32_t by = EYE_MM + (int32_t)((int64_t)climb * FENCE_M / 1000);
	if (by >= 0 && by <= 2700 && (best == 0 || FENCE_M < best))
		best = FENCE_M;
	return best;
}

// The desert's saguaro, tumbleweed and rattlesnake
static void draw_desert(const view_t *v, uint32_t now)
{
	// A saguaro 7 m tall, 5 m left of the line three quarters of the way
	int32_t s = v->d * 3 / 4 > 20 ? v->d * 3 / 4 : 20;
	int x = px_x(v, g_az(-5000, s)), gy = px_y(v, g_el(v, 0, s));
	int k = px_len(v, (int32_t)(1000000LL / s));	// pixels a meter there
	if (k > 0 && x > -10 * k && x < gfx_width() + 10 * k) {
		int tw = k * 6 / 10 > 1 ? k * 6 / 10 : 1, top = gy - 7 * k;
		gfx_fill(x - tw / 2, top + tw / 2, tw, gy - top - tw / 2, col[C_PLANT]);
		gfx_ellipse(x, top + tw / 2, tw / 2, tw / 2, col[C_PLANT]);
		// the arms: out, then up
		int aw = tw * 3 / 4 > 1 ? tw * 3 / 4 : 1;
		gfx_fill(x - tw / 2 - 2 * k / 2 - aw, gy - 3 * k - aw, k + aw, aw, col[C_PLANT]);
		gfx_fill(x - tw / 2 - k - aw, gy - 5 * k, aw, 2 * k, col[C_PLANT]);
		gfx_ellipse(x - tw / 2 - k - aw / 2, gy - 5 * k, aw / 2, aw / 2, col[C_PLANT]);
		gfx_fill(x + tw / 2, gy - 4 * k - aw, k, aw, col[C_PLANT]);
		gfx_fill(x + tw / 2 + k - aw, gy - 6 * k, aw, 2 * k, col[C_PLANT]);
		gfx_ellipse(x + tw / 2 + k - aw / 2, gy - 6 * k, aw / 2, aw / 2, col[C_PLANT]);
		if (tw >= 4)
			for (int r = -tw / 4; r <= tw / 4; r += tw / 4 > 0 ? tw / 4 : 1)
				gfx_vline(x + r, top + tw, gy - top - tw, col[C_TUFT]);
	}
	// A tumbleweed 0.7 m across rolling with the crosswind, a little short of halfway
	int32_t ts = v->d * 45 / 100 > 15 ? v->d * 45 / 100 : 15, cross, along;
	wind_at(ts, &cross, &along);
	int32_t t_s = (int32_t)(now / 100u);					// tenths of a second
	int32_t xm = (int32_t)(((int64_t)cross * t_s / 10 * 7 / 10) % 50000);	// mm: a little slower than the wind
	xm = (xm + 75000) % 50000 - 25000;
	int tx = px_x(v, g_az(xm, ts)), kt = px_len(v, (int32_t)(1000000LL / ts));
	int r = kt * 35 / 100 > 1 ? kt * 35 / 100 : 1;
	int hop = cross != 0 ? (int)(r / 3 * (nav_sin_q14((int32_t)(now / 3u % 180u)) / 16384)) : 0;
	int ty = px_y(v, g_el(v, 0, ts)) - r - hop;
	gfx_circle(tx, ty, r, col[C_WOOD]);
	if (r >= 3) {
		int32_t a = (int32_t)(xm / (r > 0 ? 35 : 1) % 360);	// turns as it rolls
		for (int sp = 0; sp < 3; sp++) {
			int32_t c = nav_cos_q14(a + sp * 60), sn = nav_sin_q14(a + sp * 60);
			gfx_line(tx - r * c / 16384, ty - r * sn / 16384, tx + r * c / 16384, ty + r * sn / 16384, 1,
				 col[C_WOOD]);
		}
		gfx_circle(tx, ty, r * 2 / 3, col[C_MTN2]);
	}
	// A rattlesnake coiled on the ground a third of the way, a meter right of the line
	int32_t ss = v->d / 3 > 12 ? v->d / 3 : 12;
	int sx = px_x(v, g_az(900, ss)), sy = px_y(v, g_el(v, 0, ss)), ks = px_len(v, (int32_t)(1000000LL / ss));
	int cr = ks / 5;		// the coil: 0.2 m
	if (cr >= 2 && sx > -40 && sx < gfx_width() + 40) {
		gfx_ellipse(sx, sy - cr / 2, cr, cr / 2, col[C_FAR]);
		gfx_ellipse(sx, sy - cr / 2, cr * 2 / 3, cr / 3, col[C_MTN2]);
		gfx_ellipse(sx, sy - cr / 2, cr / 3, cr / 6 > 0 ? cr / 6 : 1, col[C_FAR]);
		// the neck up and the head, the rattle up behind
		gfx_line(sx - cr / 2, sy - cr / 2, sx - cr, sy - cr * 3 / 2, cr / 4 > 0 ? cr / 4 : 1, col[C_FAR]);
		gfx_ellipse(sx - cr - cr / 4, sy - cr * 3 / 2, cr / 3 > 0 ? cr / 3 : 1, cr / 5 > 0 ? cr / 5 : 1,
			    col[C_MTN2]);
		gfx_line(sx + cr, sy - cr / 3, sx + cr + cr / 3, sy - cr, 1, col[C_TUFT]);
		for (int dd = -cr / 2; dd <= cr / 2; dd += cr / 3 > 0 ? cr / 3 : 1)
			gfx_pixel(sx + dd, sy - cr / 2, col[C_BLACK]);	// the diamonds
	}
}

// --- The targets, drawn on their plane (mm from the center, y up) ---

// Rebar: a rusty bar with its ribs where it is wide enough to show them
static void rebar(const view_t *v, int32_t x0, int32_t y0, int32_t x1, int32_t y1)
{
	t_line(v, x0, y0, x1, y1, 16, col[C_WOOD]);
	if (px_len(v, ur(v, 16)) >= 3)
		for (int32_t k = 1; k < 12; k++) {
			int32_t x = x0 + (x1 - x0) * k / 12, y = y0 + (y1 - y0) * k / 12;
			t_line(v, x - 8, y - 4, x + 8, y + 4, 3, col[C_MTN2]);
		}
}

// A hit flasher on the stand's left leg: its LED blinks HIT in Morse (.... .. -) twice after a hit
static void flasher(const view_t *v, int32_t x, int32_t y, uint32_t now)
{
	t_fill(v, x - 30, y - 25, x + 30, y + 25, col[C_BLACK]);
	static const uint32_t hit_morse = 0x5D47u;	// 1010101 000 101 000 111, read from bit 18 down
	bool on = false;
	if (sim.flash_ms != 0 && now >= sim.flash_ms) {
		uint32_t u = (now - sim.flash_ms) / 120u, cyc = u / 26u, k = u % 26u;
		on = cyc < 2u && k < 19u && (0x55451u >> (18u - k) & 1u);
		(void)hit_morse;
	}
	int px = px_x(v, ur(v, x)), py = px_y(v, ur(v, y));
	int r = px_len(v, ur(v, 12));
	if (r < 1)
		r = 1;
	if (on) {
		gfx_disc(px, py, r * 3 + 1, gfx_mix(col[C_RED], col[C_WHITE], 120));
		gfx_disc(px, py, r + 1, col[C_RED]);
	} else {
		gfx_disc(px, py, r, gfx_mix(col[C_RED], col[C_BLACK], 90));
	}
}

// A bullet's mark: on paper a hole the bullet's size; on painted steel a splash of bare metal, wider the harder it
// hit, with a lead smear at its heart
static void marks(const view_t *v, int32_t ox, int32_t oy, int32_t cx_q, int32_t cy_q, bool steel)
{
	for (uint8_t i = 0; i < sim.n; i++) {
		int32_t x = ox + (int32_t)(((int64_t)sim.hit[i].x * cx_q) >> 16);
		int32_t y = oy + (int32_t)(((int64_t)sim.hit[i].y * cy_q) >> 16);
		int px = px_x(v, ur(v, x)), py = px_y(v, ur(v, y));
		bool last = i + 1u == sim.n;
		if (steel) {
			int32_t r_mm = sim.hit[i].d;	// half the splash, mm (stored as its radius)
			int r = px_len(v, ur(v, r_mm));
			gfx_ellipse(px, py, (int)(((int64_t)r * cx_q) >> 16), r, col[C_STEEL]);
			if (r >= 3) {
				uint32_t hs = hash(i + 99u);
				for (int ray = 0; ray < 6; ray++) {
					int32_t a = ray * 60 + (int32_t)(hs >> (ray * 4) & 31u);
					int rl = r + (int)(hs >> (ray * 3) & 3u) * r / 3;
					gfx_line(px, py, px + rl * nav_cos_q14(a) / 16384, py + rl * nav_sin_q14(a) / 16384, 1,
						 col[C_STEEL]);
				}
				gfx_disc(px, py, r / 4 > 0 ? r / 4 : 1, gfx_mix(col[C_STEEL], col[C_BLACK], 128));
			}
		} else {
			int r = px_len(v, ur(v, sim.hit[i].d / 2));
			gfx_disc(px, py, r, col[C_BLACK]);
			if (last && v->kq > 0)
				gfx_circle(px, py, r + 2, col[C_RED]);
		}
	}
}

static void paper(const view_t *v, uint8_t tg)
{
	// a frame on two posts: the posts to the ground
	int32_t ground = -target_height(tg), half = tg == TG_RINGS ? 300 : 230;
	t_fill(v, -half - 40, ground, -half - 10, half, col[C_WOOD]);
	t_fill(v, half + 10, ground, half + 40, half, col[C_WOOD]);
	t_fill(v, -half, -half, half, half, col[C_WHITE]);
	if (tg == TG_RINGS) {
		// rings every 25 mm, the inner two filled black (the bull) with their lines white
		for (int32_t r = 150; r >= 25; r -= 25) {
			int pr = px_len(v, ur(v, r));
			if (r <= 50)
				t_ell(v, 0, 0, r, r, col[C_BLACK]);
			else if (pr >= 2)
				gfx_circle(px_x(v, 0), px_y(v, 0), pr, col[C_BLACK]);
		}
		if (px_len(v, ur(v, 25)) >= 2)
			gfx_circle(px_x(v, 0), px_y(v, 0), px_len(v, ur(v, 25)), col[C_WHITE]);
	} else {
		int32_t step = tg == TG_GRID_CM ? 10 : 254 / 10, n = half / step;
		bool fine = px_len(v, ur(v, step)) >= 3;
		for (int32_t k = -n; k <= n; k++) {
			bool bold = tg == TG_GRID_CM ? k % 5 == 0 : true;
			if (!fine && !bold)
				continue;
			color_t c = k == 0 ? col[C_RED] : bold && tg == TG_GRID_CM ? col[C_BLACK] : col[C_STEEL];
			int x = px_x(v, ur(v, k * step)), y = px_y(v, ur(v, k * step));
			gfx_vline(x, px_y(v, ur(v, half)), px_len(v, ur(v, 2 * half)), c);
			gfx_hline(px_x(v, ur(v, -half)), y, px_len(v, ur(v, 2 * half)), c);
		}
	}
	marks(v, 0, 0, 65536, 65536, false);
}

// A plate on chains from a rebar stand, swung and twisted as steel.c has it, its paint knocked off where it was hit
static void plate(const view_t *v, uint8_t tg, uint32_t now)
{
	const steel_def_t *d = &steel_defs[tg == TG_IPSC ? STEEL_IPSC : STEEL_GONG];
	int32_t ct, cp, rise;
	steel_pose(&sim.steel, &ct, &cp, &rise);
	int32_t ground = -target_height(tg), top = d->pivot_mm, legx = d->w_mm / 2 + 150;
	// the stand: two legs splayed a little, a bar across
	rebar(v, -legx - 60, ground, -legx, top + 20);
	rebar(v, legx + 60, ground, legx, top + 20);
	rebar(v, -legx - 40, top, legx + 40, top);
	if (ball_p[BP_FLASHER])
		flasher(v, -legx - 20, top / 3, now);
	// the chains to the plate's top corners
	int32_t hx = d->w_mm / 3, hy = tg == TG_IPSC ? 220 : d->h_mm / 2 - 10;
	int32_t ax = (int32_t)(((int64_t)hx * cp) >> 16), ay = rise + (int32_t)(((int64_t)hy * ct) >> 16);
	t_line(v, -hx, top, -ax, ay, 6, col[C_STEEL]);
	t_line(v, hx, top, ax, ay, 6, col[C_STEEL]);
	color_t paint = sim.spray_ms ? gfx_mix(col[C_WHITE], col[C_STEEL], 200) : col[C_WHITE];
	if (tg == TG_GONG) {
		t_ell(v, 0, rise, (int32_t)(((int64_t)d->w_mm / 2 * cp) >> 16), (int32_t)(((int64_t)d->h_mm / 2 * ct) >> 16),
		      paint);
	} else {
		// an IPSC silhouette: the torso with its shoulders cut, the head
		int32_t w2 = d->w_mm / 2;
		int16_t q[8];
		int32_t sx = cp, sy = ct;
#define PX(x) ((int16_t)(((int64_t)(x) * sx) >> 16))
#define PY(y) ((int16_t)(rise + (((int64_t)(y) * sy) >> 16)))
		t_fill(v, PX(-w2), PY(-290), PX(w2), PY(140), paint);
		int16_t sh[8] = { PX(-w2), PY(140), PX(w2), PY(140), PX(80), PY(290), PX(-80), PY(290) };
		memcpy(q, sh, sizeof q);
		t_quad(v, q, paint);
		t_fill(v, PX(-75), PY(290), PX(75), PY(440), paint);
#undef PX
#undef PY
	}
	marks(v, 0, rise, cp, ct, true);
	// the spray can's run across the plate: a can and its mist, then the paint is fresh
	if (sim.spray_ms != 0) {
		uint32_t t = now - sim.spray_ms;
		int32_t x = -d->w_mm / 2 + (int32_t)((int64_t)d->w_mm * (int32_t)(t > 800u ? 800u : t) / 800);
		t_fill(v, x - 30, rise + d->h_mm / 2 + 20, x + 30, rise + d->h_mm / 2 + 140, col[C_RED]);
		t_fill(v, x - 30, rise + d->h_mm / 2 + 140, x + 30, rise + d->h_mm / 2 + 160, col[C_STEEL]);
		t_ell(v, x, rise + d->h_mm / 2 - 30, 70, 50, gfx_mix(col[C_WHITE], col[C_SKY], 150));
	}
}

// The animals: an original deer, a magpie on a fence post, a sitting rabbit; one hit in the vitals and it goes over
static int32_t fall_q(uint32_t now)
{
	if (!sim.fallen)
		return 65536;
	uint32_t t = now - sim.fall_ms;
	if (t >= 400u)
		return 6000;
	return 65536 - (int32_t)((int64_t)(65536 - 6000) * t * t / 160000);
}

static void deer(const view_t *v, int32_t q)
{
	int32_t g = -target_height(TG_DEER);
#define Y(y) (g + (int32_t)(((int64_t)((y) - g) * q) >> 16))
	color_t c = col[C_WOOD], dark = gfx_mix(col[C_WOOD], col[C_BLACK], 90);
	static const int32_t legs[4] = { -560, -410, 330, 480 };
	for (int i = 0; i < 4; i++)
		t_fill(v, legs[i] - 35, Y(g), legs[i] + 35, Y(-150), dark);
	t_ell(v, 0, Y(0), 760, (300 * q) >> 16, c);
	int16_t neck[8] = { 420, (int16_t)Y(120), 640, (int16_t)Y(-20), 860, (int16_t)Y(620), 700, (int16_t)Y(700) };
	t_quad(v, neck, c);
	t_ell(v, 870, Y(700), 190, (110 * q) >> 16, c);
	t_ell(v, 760, Y(800), 40, (70 * q) >> 16, dark);
	// antlers: a beam up and back with tines
	t_line(v, 820, Y(780), 700, Y(1250), 30, dark);
	t_line(v, 760, Y(980), 900, Y(1080), 20, dark);
	t_line(v, 730, Y(1150), 860, Y(1300), 20, dark);
	t_line(v, 700, Y(1250), 600, Y(1380), 20, dark);
	t_ell(v, -760, Y(120), 50, (80 * q) >> 16, dark);	// the tail
#undef Y
}

static void magpie(const view_t *v, int32_t q)
{
	int32_t g = -target_height(TG_MAGPIE);
	t_fill(v, -45, g, 45, -120, col[C_WOOD]);	// the fence post
#define Y(y) (-120 + (int32_t)(((int64_t)((y) + 120) * q) >> 16))
	int16_t tail[8] = { 110, (int16_t)Y(-10), 120, (int16_t)Y(30), 300, (int16_t)Y(-60), 290, (int16_t)Y(-100) };
	t_quad(v, tail, col[C_BLACK]);
	t_ell(v, 0, Y(0), 140, (80 * q) >> 16, col[C_BLACK]);
	t_ell(v, -60, Y(55), 70, (28 * q) >> 16, col[C_WHITE]);	// the white nape
	t_ell(v, 30, Y(10), 70, (25 * q) >> 16, col[C_WHITE]);		// the shoulder patch
	t_ell(v, 120, Y(-25), 30, (20 * q) >> 16, col[C_WHITE]);	// the tail's base
	t_ell(v, -140, Y(60), 55, (55 * q) >> 16, col[C_BLACK]);	// the head
	int16_t beak[8] = { -190, (int16_t)Y(70), -190, (int16_t)Y(50), -260, (int16_t)Y(55), -260, (int16_t)Y(58) };
	t_quad(v, beak, col[C_STEEL]);
	t_line(v, -20, Y(-70), -20, -120, 8, col[C_BLACK]);
	t_line(v, 20, Y(-70), 20, -120, 8, col[C_BLACK]);
#undef Y
}

static void rabbit(const view_t *v, int32_t q)
{
	int32_t g = -target_height(TG_RABBIT);
#define Y(y) (g + (int32_t)(((int64_t)((y) - g) * q) >> 16))
	color_t fur = gfx_mix(col[C_WOOD], col[C_STEEL], 110), dark = gfx_mix(fur, col[C_BLACK], 70);
	t_ell(v, 40, Y(0), 150, (95 * q) >> 16, fur);
	t_ell(v, 100, Y(-20), 95, (85 * q) >> 16, fur);
	t_ell(v, -60, Y(-95), 45, (18 * q) >> 16, dark);	// the forelegs
	t_ell(v, -110, Y(60), 70, (55 * q) >> 16, fur);
	int16_t e1[8] = { -120, (int16_t)Y(100), -95, (int16_t)Y(105), -60, (int16_t)Y(250), -90, (int16_t)Y(255) };
	int16_t e2[8] = { -100, (int16_t)Y(100), -75, (int16_t)Y(100), -10, (int16_t)Y(230), -40, (int16_t)Y(240) };
	t_quad(v, e1, dark);
	t_quad(v, e2, fur);
	t_ell(v, -135, Y(75), 12, (12 * q) >> 16, col[C_BLACK]);	// the eye
	t_ell(v, 190, Y(15), 30, (28 * q) >> 16, col[C_WHITE]);	// the tail
#undef Y
}

// Bigfoot as witnesses tell it: about 2.3 m (7 ft 6 in, the middle of the 7 to 8 ft most give), broad as a door at
// the chest, dark brown hair, a crested head on no neck to speak of, arms to its knees
static void bigfoot(const view_t *v, int32_t q)
{
	int32_t g = -target_height(TG_BIGFOOT);
#define Y(y) (g + (int32_t)(((int64_t)((y) - g) * q) >> 16))
	color_t hair = gfx_mix(col[C_WOOD], col[C_BLACK], 120), dark = gfx_mix(hair, col[C_BLACK], 110);
	int16_t l1[8] = { -230, (int16_t)Y(-560), -40, (int16_t)Y(-560), -70, (int16_t)Y(g), -260, (int16_t)Y(g) };
	int16_t l2[8] = { 40, (int16_t)Y(-560), 230, (int16_t)Y(-560), 260, (int16_t)Y(g), 70, (int16_t)Y(g) };
	t_quad(v, l1, hair);
	t_quad(v, l2, hair);
	t_ell(v, -165, Y(g + 30), 120, (40 * q) >> 16, dark);	// the feet
	t_ell(v, 165, Y(g + 30), 120, (40 * q) >> 16, dark);
	t_ell(v, 0, Y(-200), 400, (480 * q) >> 16, hair);
	t_ell(v, 0, Y(160), 470, (300 * q) >> 16, hair);
	t_line(v, -430, Y(260), -540, Y(-880), 170, hair);	// the arms hang to the knees
	t_line(v, 430, Y(260), 540, Y(-880), 170, hair);
	t_ell(v, -545, Y(-920), 80, (100 * q) >> 16, dark);
	t_ell(v, 545, Y(-920), 80, (100 * q) >> 16, dark);
	t_ell(v, 0, Y(500), 170, (190 * q) >> 16, hair);
	int16_t crest[8] = { -90, (int16_t)Y(640), 90, (int16_t)Y(640), 30, (int16_t)Y(730), -30, (int16_t)Y(730) };
	t_quad(v, crest, hair);
	t_ell(v, 0, Y(470), 100, (110 * q) >> 16, dark);		// the face
	t_ell(v, -40, Y(500), 14, (12 * q) >> 16, col[C_BLACK]);
	t_ell(v, 40, Y(500), 14, (12 * q) >> 16, col[C_BLACK]);
#undef Y
}

// A little green man as the 1955 Kelly-Hopkinsville witnesses had it (the green came later, in the papers): about
// 1.07 m (3 ft 6 in), an oversized round head, big glowing eyes, pointed ears, thin arms reaching almost to the
// ground with talons for fingers
static void alien(const view_t *v, int32_t q)
{
	int32_t g = -target_height(TG_ALIEN);
#define Y(y) (g + (int32_t)(((int64_t)((y) - g) * q) >> 16))
	color_t skin = gfx_mix(col[C_PLANT], col[C_WHITE], 70), eye = RGB565(0xf0, 0xe0, 0x60);
	t_line(v, -40, Y(-250), -60, Y(g + 20), 45, skin);		// the legs
	t_line(v, 40, Y(-250), 60, Y(g + 20), 45, skin);
	t_ell(v, 0, Y(-110), 115, (175 * q) >> 16, skin);
	t_line(v, -95, Y(20), -230, Y(-480), 35, skin);		// the long arms
	t_line(v, 95, Y(20), 230, Y(-480), 35, skin);
	for (int s = -1; s <= 1; s += 2)
		for (int f = -1; f <= 1; f++)
			t_line(v, s * 230, Y(-480), s * 230 + f * 40, Y(-540), 12, skin);	// talons
	int16_t e1[8] = { -170, (int16_t)Y(260), -190, (int16_t)Y(330), -330, (int16_t)Y(400), -250, (int16_t)Y(300) };
	int16_t e2[8] = { 170, (int16_t)Y(260), 190, (int16_t)Y(330), 330, (int16_t)Y(400), 250, (int16_t)Y(300) };
	t_quad(v, e1, skin);
	t_quad(v, e2, skin);
	t_ell(v, 0, Y(230), 215, (225 * q) >> 16, skin);
	t_ell(v, -85, Y(240), 60, (85 * q) >> 16, eye);
	t_ell(v, 85, Y(240), 60, (85 * q) >> 16, eye);
	t_ell(v, 0, Y(110), 40, (10 * q) >> 16, gfx_mix(skin, col[C_BLACK], 120));	// the mouth
#undef Y
}

// A bipedal reptile as the 1988 Scape Ore Swamp witness had it: about 2.13 m (7 ft), green and wet-looking with
// rough, snakelike scales, glowing red eyes, three fingers on each hand with long black nails, three toes on each foot
static void reptile(const view_t *v, int32_t q)
{
	int32_t g = -target_height(TG_REPTILE);
#define Y(y) (g + (int32_t)(((int64_t)((y) - g) * q) >> 16))
	color_t skin = col[C_SKIN], belly = col[C_BELLY], scale = col[C_PLANT], claw = col[C_BLACK];
	// the legs, thick at the thigh, and the feet with their three toes
	int16_t l1[8] = { -280, (int16_t)Y(-520), -60, (int16_t)Y(-520), -90, (int16_t)Y(g + 60), -230, (int16_t)Y(g + 60) };
	int16_t l2[8] = { 60, (int16_t)Y(-520), 280, (int16_t)Y(-520), 230, (int16_t)Y(g + 60), 90, (int16_t)Y(g + 60) };
	t_quad(v, l1, skin);
	t_quad(v, l2, skin);
	for (int s = -1; s <= 1; s += 2) {
		t_ell(v, s * 165, Y(g + 40), 110, (45 * q) >> 16, skin);
		for (int k = -1; k <= 1; k++)
			t_line(v, s * 165 + k * 60, Y(g + 30), s * 165 + k * 95, Y(g), 26, claw);
	}
	// the body, the paler belly, the arms down past the hips, three long black claws on each hand
	t_ell(v, 0, Y(-150), 310, (440 * q) >> 16, skin);
	t_ell(v, 0, Y(-170), 170, (330 * q) >> 16, belly);
	for (int s = -1; s <= 1; s += 2) {
		t_line(v, s * 300, Y(230), s * 420, Y(-180), 130, skin);
		t_line(v, s * 420, Y(-180), s * 440, Y(-600), 110, skin);
		t_ell(v, s * 440, Y(-640), 60, (70 * q) >> 16, skin);
		for (int k = -1; k <= 1; k++)
			t_line(v, s * 440 + k * 35, Y(-680), s * 440 + k * 55, Y(-800), 18, claw);
	}
	// scales: rows of dark flecks over the chest and the legs
	for (int32_t yy = 200; yy > -1400; yy -= 110)
		for (int32_t xx = -240; xx <= 240; xx += 80) {
			int32_t ox = (yy / 110) & 1 ? 40 : 0;
			bool on_body = yy > -560 ? (int64_t)(xx + ox) * (xx + ox) * 440 * 440 + (int64_t)(yy + 150) * (yy + 150) *
				310 * 310 <= (int64_t)300 * 300 * 430 * 430 && ((xx + ox) < -170 || (xx + ox) > 170 || yy > 150) :
				((xx + ox) <= -90 || (xx + ox) >= 90) && (xx + ox) >= -260 && (xx + ox) <= 260;
			if (on_body)
				t_ell(v, xx + ox, Y(yy), 22, (14 * q) >> 16, scale);
		}
	// the neck and the head: a heavy brow, a short snout, the eyes glowing red
	t_ell(v, 0, Y(300), 130, (110 * q) >> 16, skin);
	t_ell(v, 0, Y(470), 150, (160 * q) >> 16, skin);
	t_ell(v, 0, Y(390), 110, (80 * q) >> 16, belly);
	t_line(v, -120, Y(540), 120, Y(540), 40, scale);
	t_ell(v, -62, Y(505), 30, (22 * q) >> 16, col[C_RED]);
	t_ell(v, 62, Y(505), 30, (22 * q) >> 16, col[C_RED]);
	t_line(v, -70, Y(390), 70, Y(390), 14, claw);
#undef Y
}

static int32_t turned_q16(uint8_t tg);

static void target(const view_t *v, uint32_t now)
{
	uint8_t tg = (uint8_t)ball_p[BP_TARGET];
	switch (tg) {
	case TG_RINGS:
	case TG_GRID_CM:
	case TG_GRID_IN:
		paper(v, tg);
		break;
	case TG_GONG:
	case TG_IPSC:
		plate(v, tg, now);
		break;
	default: {
		int32_t q = fall_q(now);
		xs_q16 = turned_q16(tg);
		if (tg == TG_DEER)
			deer(v, q);
		else if (tg == TG_MAGPIE)
			magpie(v, q);
		else if (tg == TG_BIGFOOT)
			bigfoot(v, q);
		else if (tg == TG_ALIEN)
			alien(v, q);
		else if (tg == TG_REPTILE)
			reptile(v, q);
		else
			rabbit(v, q);
		marks(v, 0, 0, 65536, q, false);
		xs_q16 = 65536;
		break;
	}
	}
}

// A live target turned: animals drawn from the side are narrowest facing or away; the upright ones (Bigfoot, the
// alien, the reptilian) from the front are narrowest broadside. Its width across (Q16) and a shot's path through it
// against broadside's (or the front's), x 256
static bool upright(uint8_t tg)
{
	return tg == TG_BIGFOOT || tg == TG_ALIEN || tg == TG_REPTILE;
}

static bool live(uint8_t tg)
{
	return tg == TG_DEER || tg == TG_MAGPIE || tg == TG_RABBIT || upright(tg);
}

static int32_t turned_q16(uint8_t tg)
{
	static const int32_t side[FC_COUNT] = { 65536, 46341, 46341, 22000, 22000 };
	static const int32_t front[FC_COUNT] = { 26000, 46341, 46341, 65536, 65536 };
	uint8_t f = (uint8_t)ball_p[BP_FACING] % FC_COUNT;
	return !live(tg) ? 65536 : upright(tg) ? front[f] : side[f];
}

static int32_t path_q8(uint8_t tg)
{
	static const int16_t side[FC_COUNT] = { 256, 362, 362, 800, 800 };
	static const int16_t front[FC_COUNT] = { 330, 300, 300, 256, 256 };
	uint8_t f = (uint8_t)ball_p[BP_FACING] % FC_COUNT;
	return !live(tg) ? 256 : upright(tg) ? front[f] : side[f];
}

// A strike's place across, back in the target's own (unturned) frame
static int32_t unturn(uint8_t tg, int32_t x)
{
	return (int32_t)((int64_t)x * 65536 / turned_q16(tg));
}

// Where a strike counts on each target: true on it, and the zone (animals: 2 vitals, 1 elsewhere on it)
static bool on_target(uint8_t tg, int32_t x, int32_t y, uint8_t *zone)
{
	*zone = 1;
	switch (tg) {
	case TG_RINGS:
		return x >= -300 && x <= 300 && y >= -300 && y <= 300;
	case TG_GRID_CM:
	case TG_GRID_IN:
		return x >= -230 && x <= 230 && y >= -230 && y <= 230;
	case TG_GONG:
		return (int64_t)x * x + (int64_t)y * y <= 152 * 152;
	case TG_IPSC:
		return (x >= -225 && x <= 225 && y >= -290 && y <= 140) || (y > 140 && y <= 290 && x * 150 >= -(225 * 150) +
			(y - 140) * 145 && x * 150 <= 225 * 150 - (y - 140) * 145) || (x >= -75 && x <= 75 && y > 290 &&
			y <= 440);
	case TG_DEER: {
		int64_t ex = (int64_t)x * x * 300 * 300 + (int64_t)y * y * 760 * 760;
		bool body = ex <= (int64_t)760 * 760 * 300 * 300;
		int64_t vx = x - 330, vy = y + 40;
		int64_t hx = x - 870, hy = y - 700;
		if (vx * vx + vy * vy <= 170 * 170 || hx * hx * 110 * 110 + hy * hy * 190 * 190 <= (int64_t)190 * 190 * 110 *
		    110)
			*zone = 2;
		return body || *zone == 2 || (x > 420 && x < 860 && y > -20 && y < 700);
	}
	case TG_BIGFOOT: {
		int64_t hx = x, hy = y - 500, cx = x, cy = y - 100;
		if (hx * hx * 190 * 190 + hy * hy * 170 * 170 <= (int64_t)170 * 170 * 190 * 190 || cx * cx + cy * cy <= 230 * 230)
			*zone = 2;
		return *zone == 2 || ((int64_t)x * x * 480 * 480 + (int64_t)(y + 200) * (y + 200) * 400 * 400 <=
				      (int64_t)400 * 400 * 480 * 480) || (y < -560 && y > -1600 && x > -260 && x < 260);
	}
	case TG_ALIEN: {
		int64_t hx = x, hy = y - 230, cx = x, cy = y + 60;
		if (hx * hx * 225 * 225 + hy * hy * 215 * 215 <= (int64_t)215 * 215 * 225 * 225 || cx * cx + cy * cy <= 90 * 90)
			*zone = 2;
		return *zone == 2 || ((int64_t)x * x * 175 * 175 + (int64_t)(y + 110) * (y + 110) * 115 * 115 <=
				      (int64_t)115 * 115 * 175 * 175);
	}
	case TG_REPTILE: {
		int64_t hx = x, hy = y - 470, cx = x, cy = y - 50;
		if (hx * hx * 170 * 170 + hy * hy * 150 * 150 <= (int64_t)150 * 150 * 170 * 170 || cx * cx + cy * cy <= 200 * 200)
			*zone = 2;
		int32_t ax = x < 0 ? -x : x;
		return *zone == 2 || ((int64_t)x * x * 440 * 440 + (int64_t)(y + 150) * (y + 150) * 310 * 310 <=
				      (int64_t)310 * 310 * 440 * 440) || (y >= -1500 && y < -520 && ax >= 40 && ax <= 300) ||
		       (y >= -700 && y <= 260 && ax >= 280 && ax <= 500);
	}
	case TG_MAGPIE: {
		int64_t hx = x + 140, hy = y - 60, cx = x + 50, cy = y;
		if (hx * hx + hy * hy <= 55 * 55 || cx * cx + cy * cy <= 50 * 50)
			*zone = 2;
		return *zone == 2 || (int64_t)x * x * 80 * 80 + (int64_t)y * y * 140 * 140 <= (int64_t)140 * 140 * 80 * 80;
	}
	default: {	// the rabbit
		int64_t hx = x + 110, hy = y - 60, cx = x + 20, cy = y + 10;
		if (hx * hx + hy * hy <= 55 * 55 || cx * cx + cy * cy <= 60 * 60)
			*zone = 2;
		return *zone == 2 || ((int64_t)(x - 40) * (x - 40) * 95 * 95 + (int64_t)y * y * 150 * 150 <=
				      (int64_t)150 * 150 * 95 * 95);
	}
	}
}

// --- The reticle: its marks in its unit, as the scope's plane and power make them look ---

static void reticle(int cx, int cy, int R, int32_t mq, color_t k)
{
	// mq: pixels a thousandth of the reticle's unit (an m-unit), Q16
	const opt_reticle_t *r = ball_reticle();
#define M(m) ((int)(((int64_t)(m) * mq) >> 16))
	int reach = r->reach ? M(r->reach) : R;
	if (reach > R)
		reach = R;
	int bar = M(r->bar) / 2;
	if (r->style == RS_DOT) {
		int dr = M(r->dot) / 2;
		gfx_disc(cx, cy, dr < 1 ? 1 : dr, col[C_RED]);		// lit, day and night
		return;
	}
	if (r->style == RS_PTC || r->style == RS_LED) {
		// fine lines out to the taper (PTC: a wedge to the post's width at the edge) or the posts (LED)
		int b = bar < 1 ? 1 : bar;
		gfx_hline(cx - reach, cy, 2 * reach + 1, k);
		gfx_vline(cx, cy - reach, 2 * reach + 1, k);
		if (reach < R) {
			for (int sg = -1; sg <= 1; sg += 2) {
				if (r->style == RS_PTC) {
					gfx_tri(cx + sg * reach, cy, cx + sg * R, cy - b, cx + sg * R, cy + b, k);
					gfx_tri(cx, cy + sg * reach, cx - b, cy + sg * R, cx + b, cy + sg * R, k);
				} else {
					gfx_fill(sg < 0 ? cx - R : cx + reach, cy - b, R - reach + 1, 2 * b + 1, k);
					gfx_fill(cx - b, sg < 0 ? cy - R : cy + reach, 2 * b + 1, R - reach + 1, k);
				}
			}
		}
		// hash marks across (wind) and, PTC, down (holdovers), numbered every major where there is room
		static char t[4];
		sbuf_t sb;
		const font_t *nf = &font_5x8;
		if (r->minor && M(r->minor) >= 3) {
			for (int32_t m = r->minor; m <= r->fine_to && M(m) <= reach; m += r->minor) {
				bool maj = r->major && m % r->major == 0;
				int p = M(m), len = maj ? 3 : 2;
				gfx_vline(cx + p, cy - len, 2 * len + 1, k);
				gfx_vline(cx - p, cy - len, 2 * len + 1, k);
				if (maj && M(r->major) >= 12) {
					sb_init(&sb, t, sizeof t);
					sb_u32(&sb, (uint32_t)m / 1000u, 1);
					int tw = gfx_text_width(nf, t);
					gfx_text(nf, cx + p - tw / 2, cy - len - nf->h - 1, t, k);
					gfx_text(nf, cx - p - tw / 2, cy - len - nf->h - 1, t, k);
				}
			}
			if (r->style == RS_PTC)
				for (int32_t m = r->minor; m <= r->tree_to && M(m) <= reach; m += r->minor) {
					bool maj = r->major && m % r->major == 0;
					int p = M(m), len = maj ? 3 : 2;
					gfx_hline(cx - len, cy + p, 2 * len + 1, k);
					if (maj && M(r->major) >= 10) {
						sb_init(&sb, t, sizeof t);
						sb_u32(&sb, (uint32_t)m / 1000u, 1);
						gfx_text(nf, cx + len + 2, cy + p - nf->h / 2, t, k);
					}
				}
		}
		// the tree of small crosses under the center (LED)
		if (r->style == RS_LED && r->tree_row && M(r->tree_row) >= 6)
			for (int32_t row = r->tree_row; row <= r->tree_to; row += r->tree_row) {
				int py = cy + M(row);
				if (py > cy + reach)
					break;
				for (int32_t dx = r->tree_dot; dx <= row / 2 + r->tree_dot; dx += r->tree_dot)
					for (int sg = -1; sg <= 1; sg += 2) {
						gfx_hline(cx + sg * M(dx) - 1, py, 3, k);
						gfx_vline(cx + sg * M(dx), py - 1, 3, k);
					}
				gfx_hline(cx - 1, py, 3, k);
			}
		return;
	}
	if (r->style == RS_DUPLEX || r->style == RS_FOUR) {
		int b = bar < 1 ? 1 : bar;
		gfx_fill(cx - R, cy - b, R - reach, 2 * b + 1, k);
		gfx_fill(cx + reach, cy - b, R - reach + 1, 2 * b + 1, k);
		gfx_fill(cx - b, cy + reach, 2 * b + 1, R - reach + 1, k);
		if (r->style == RS_DUPLEX)
			gfx_fill(cx - b, cy - R, 2 * b + 1, R - reach, k);
		else
			gfx_vline(cx, cy - reach, reach, k);
		gfx_hline(cx - reach, cy, 2 * reach + 1, k);
		gfx_vline(cx, cy - (r->style == RS_DUPLEX ? reach : 0), reach + (r->style == RS_DUPLEX ? reach : 0), k);
	} else {
		gfx_hline(cx - R, cy, 2 * R + 1, k);
		gfx_vline(cx, cy - R, 2 * R + 1, k);
		if (r->bar && reach < R) {
			int b = bar < 1 ? 1 : bar;
			gfx_fill(cx - R, cy - b, R - reach, 2 * b + 1, k);
			gfx_fill(cx + reach, cy - b, R - reach + 1, 2 * b + 1, k);
			gfx_fill(cx - b, cy + reach, 2 * b + 1, R - reach + 1, k);
			if (r->style != RS_TREE && r->style != RS_BDC)
				gfx_fill(cx - b, cy - R, 2 * b + 1, R - reach, k);
		}
	}
	// the hash marks, the long ones longer; the fine scale near the center
	if (r->minor && M(r->minor) >= 3) {
		for (int32_t m = r->minor; m < r->reach; m += r->minor) {
			int p = M(m), len = m % r->major == 0 ? 4 : 2;
			if (p > reach)
				break;
			gfx_vline(cx + p, cy - len, 2 * len + 1, k);
			gfx_vline(cx - p, cy - len, 2 * len + 1, k);
			gfx_hline(cx - len, cy + p, 2 * len + 1, k);
			if (r->style != RS_TREE)
				gfx_hline(cx - len, cy - p, 2 * len + 1, k);
		}
	}
	if (r->fine && M(r->fine) >= 3)
		for (int32_t m = r->fine; m <= r->fine_to; m += r->fine) {
			int p = M(m);
			gfx_vline(cx + p, cy - 1, 3, k);
			gfx_vline(cx - p, cy - 1, 3, k);
		}
	// the tree: rows of dots under the center
	if (r->style == RS_TREE && r->tree_row && M(r->tree_row) >= 4)
		for (int32_t row = r->tree_row; row <= r->tree_to; row += r->tree_row) {
			int py = cy + M(row);
			if (py > cy + reach)
				break;
			int32_t half = row / 2 + r->tree_dot;
			for (int32_t dx = r->tree_dot; dx <= half; dx += r->tree_dot) {
				gfx_pixel(cx + M(dx), py, k);
				gfx_pixel(cx - M(dx), py, k);
			}
		}
	// holds: a mark down the post and its wind dots
	if (r->bdc)
		for (const uint16_t *h = r->bdc; h[0] != 0; h += 2) {
			int py = cy + M(h[0]);
			if (r->style == RS_P4) {
				gfx_hline(cx - M(h[1]), py, M(h[1]) + 1, k);
			} else {
				gfx_hline(cx - 2, py, 5, k);
				if (h[1])
					for (int s = -1; s <= 1; s += 2)
						gfx_disc(cx + s * M(h[1]), py, 1, k);
			}
		}
	if (r->dot)
		gfx_disc(cx, cy, M(r->dot) / 2 > 1 ? M(r->dot) / 2 : 1, ball_p[BP_THEME] != TH_ALPINE ? col[C_RED] : k);
#undef M
}

// --- The instrument: the turrets' drums and the power ring with its throw lever ---

// The maker's look: Element's silver ring, Schmidt & Bender's red zero, Leupold's gold
static color_t accent(void)
{
	const char *n = ball_scope()->name;
	if (n[0] == 'S')
		return col[C_RED];
	if (n[0] == 'L')
		return RGB565(0xc8, 0xa0, 0x40);
	return col[C_STEEL];
}

// A turret's knob seen from the side as it turns: a click a tick, the whole units numbered within the turn, the
// band sliding past the index line; under it what is dialed. The elevation knob shows its turn as its maker does:
// RevTrak's flag window (1, 2) and its upper row of numbers, Helix Gen 2's second row, the ZL2's button sinking into
// the cap, a double turn's colored band, or nothing but the numbers
static void drum(int x, int y, int w, int h, int32_t m_show, bool elev)
{
	const opt_scope_t *s = ball_scope();
	const font_t *num = &font_6x12, *small = &font_5x8, *f = ui_layout.small;
	color_t body = col[C_BLACK], face = gfx_mix(col[C_BLACK], col[C_STEEL], 200), ink = col[C_WHITE];
	int32_t rev = s->rev_m ? (int32_t)s->rev_m * 10 : 10000;
	int32_t turn = m_show >= 0 ? m_show / rev : -1;
	uint8_t tu = elev ? s->turret : TU_PLAIN;
	bool rows = tu == TU_REVTRAK;
	// Helix Gen 2: the knob climbs as it turns (9 pixels a turn here), uncovering the scale on its base
	int rise = tu == TU_RISE && m_show > 0 ? (int)((int64_t)m_show * 9 / rev) : 0;
	rise = rise > 24 ? 24 : rise;
	int base_y = y + 10 + (h - 10 - ui_layout.small->h - 2);	// where the knob's skirt sits at zero
	y -= rise;
	gfx_round_fill(x, y, w, h + rise, body);
	// the knurled cap, the maker's ring under it; ZL2: the zero lock's button stands up in the first turn
	for (int kx = x + 3; kx < x + w - 3; kx += 3)
		gfx_vline(kx, y + 2, 5, face);
	if (tu == TU_ZL2) {
		if (turn <= 0)
			gfx_round_fill(x + w / 2 - 5, y - 3, 10, 5, col[C_STEEL]);	// up: on the first turn
		else
			gfx_fill(x + w / 2 - 5, y + 2, 10, 3, col[C_STEEL]);	// sunk into the cap
	}
	gfx_hline(x + 2, y + 8, w - 4, accent());
	if (tu == TU_RISE)		// the fluted grip ring under the knurling
		for (int fx = x + 4; fx < x + w - 6; fx += 7)
			gfx_round_fill(fx, y + 6, 5, 4, face);
	// the band: ticks along its top, a row of numbers (two on a two-row scale: the second turn's above the first's)
	int wy = y + 10, wh = h - 10 - f->h - 2;
	gfx_fill(x + 3, wy, w - 6, wh, gfx_mix(col[C_BLACK], col[C_STEEL], 230));
	gfx_clip(x + 3, wy, w - 6, wh);
	int32_t click = tu == TU_PEK ? 250 : s->click_m;	// PEK: its lasered quarter-minute marks
	if (!elev && s->turret == TU_PEK)
		click = 250;
	int step = 4;		// pixels a click on the band
	int dir = elev ? -1 : 1;	// elevation: up anticlockwise, so its numbers count up to the left
	int32_t first = m_show / click - (w / 2) / step - 2;
	for (int32_t c = first; c < first + w / step + 4; c++) {
		int px = x + w / 2 + dir * (int)((c * click - m_show) * step / click);
		int32_t m = c * click;
		bool whole = m % 1000 == 0, half = m % 500 == 0;
		gfx_vline(px, wy, whole ? 5 : half ? 4 : 3, ink);
		if (!whole && half && tu == TU_RISE) {
			// Helix Gen 2: the halves numbered small between the whole numbers
			static char hs[8];
			sbuf_t hb;
			int32_t wi = ((m % rev) + rev) % rev;
			sb_init(&hb, hs, sizeof hs);
			sb_u32(&hb, (uint32_t)(wi / 1000), 1);
			sb_str(&hb, ".5");
			gfx_text(small, px - gfx_text_width(small, hs) / 2, wy + 8, hs, ink);
		}
		if (!whole)
			continue;
		static char t[8];
		sbuf_t b;
		// elevation: the number within the turn (the upper row: the second turn's); windage: from zero either way
		int32_t within = elev ? ((m % rev) + rev) % rev : (m < 0 ? -m : m);
		sb_init(&b, t, sizeof t);
		sb_u32(&b, (uint32_t)(within / 1000), 1);
		if (!elev && m != 0)
			sb_chr(&b, m > 0 ? 'R' : 'L');	// windage: 1R, 2R; 1L
		if (elev && within == 0 && tu == TU_RISE) {
			// the zero between two small diamonds
			gfx_tri(px - 7, wy + 11, px - 4, wy + 8, px - 4, wy + 14, ink);
			gfx_tri(px + 7, wy + 11, px + 4, wy + 8, px + 4, wy + 14, ink);
		}
		if (rows) {
			bool second = turn >= 1;
			gfx_text(small, px - gfx_text_width(small, t) / 2, wy + 6 + 9, t, second ? face : ink);
			sb_init(&b, t, sizeof t);
			sb_u32(&b, (uint32_t)((within + rev) / 1000), 1);
			gfx_text(small, px - gfx_text_width(small, t) / 2, wy + 6, t, second ? ink : face);
		} else {
			gfx_text(num, px - gfx_text_width(num, t) / 2, wy + 6, t, ink);
		}
	}
	// RevTrak's engraved steps, climbing from the first turn's numbers to the second's over its last tenth
	if (tu == TU_REVTRAK) {
		int32_t base = (m_show >= 0 ? m_show / rev : -1) * rev;
		for (int32_t k0 = base - rev; k0 <= base + rev; k0 += rev) {
			int32_t a = k0 + rev - rev / 10, mid = k0 + rev - rev / 20, z = k0 + rev;
			int xa = x + w / 2 + dir * (int)((a - m_show) * step / click);
			int xm = x + w / 2 + dir * (int)((mid - m_show) * step / click);
			int xz = x + w / 2 + dir * (int)((z - m_show) * step / click);
			int ylo = wy + 6 + 9 + 8, yup = wy + 6 + 8, ymid = (ylo + yup) / 2;
			gfx_hline(xa, ylo, xm - xa + 1, face);
			gfx_vline(xm, ymid, ylo - ymid + 1, face);
			gfx_hline(xm, ymid, xz - xm + 1, face);
			gfx_vline(xz, yup, ymid - yup + 1, face);
		}
	}
	gfx_clip_off();
	gfx_vline(x + w / 2, wy - 1, wh + 1, tu == TU_RISE ? ink : col[C_RED]);	// the index line (Helix: white)
	if (rise > 0) {
		// the scale under the knob: a line and the turn's first value for each turn uncovered
		gfx_fill(x + 3, base_y - rise, w - 6, rise, col[C_STEEL]);
		for (int k = 1; 9 * k <= rise; k++) {
			int ly = base_y - 9 * k;
			gfx_hline(x + 3, ly, w - 6, col[C_BLACK]);
			static char sc[6];
			sbuf_t sb;
			sb_init(&sb, sc, sizeof sc);
			sb_u32(&sb, (uint32_t)(k * rev / 1000), 1);
			gfx_text(small, x + 5, ly + 1, sc, col[C_BLACK]);
		}
	}
	// under the knob: a double turn's band in the second turn
	if (tu == TU_DT && turn >= 1)
		gfx_fill(x + 3, wy + wh, w - 6, 2, col[C_RED]);
	// the total dialed: "U2.4" ("L0.3" on the windage), and RevTrak's flag window
	static char t[16];
	sbuf_t b;
	sb_init(&b, t, sizeof t);
	int32_t mv = m_show;
	if (mv != 0)
		sb_chr(&b, elev ? (mv > 0 ? 'U' : 'D') : (mv > 0 ? 'R' : 'L'));
	mv = mv < 0 ? -mv : mv;
	sb_u32(&b, (uint32_t)(mv + 50) / 1000u, 1);
	sb_chr(&b, '.');
	sb_u32(&b, (uint32_t)(mv + 50) / 100u % 10u, 1);
	int ty = y + rise + h - f->h - 1;
	if (tu == TU_REVTRAK) {
		// the flag: 1 in the first turn, sliding over to 2 in its last tenth (between 11 and 12 mil on a Theos)
		int fx = x + w - 13, fy = ty + 2, fh = f->h - 4;
		gfx_fill(fx, fy, 10, fh, col[C_STEEL]);
		int32_t into = m_show < 0 ? 0 : m_show > rev ? rev : m_show;
		int slide = into > rev - rev / 10 ? (int)((into - (rev - rev / 10)) * fh / (rev / 10)) : 0;
		int fty = fy + (fh - num->h) / 2 - slide;
		gfx_clip(fx, fy, 10, fh);
		gfx_text(num, fx + 5 - gfx_text_width(num, "1") / 2, fty, "1", col[C_BLACK]);
		gfx_text(num, fx + 5 - gfx_text_width(num, "2") / 2, fty + fh, "2", col[C_BLACK]);
		gfx_clip_off();
		gfx_text(f, x + (w - 14 - gfx_text_width(f, t)) / 2, ty, t, ink);
	} else {
		gfx_text(f, x + (w - gfx_text_width(f, t)) / 2, ty, t, ink);
	}
}

static void mag_ring(int cx, int cy, int r, int32_t mag10)
{
	const opt_scope_t *s = ball_scope();
	const font_t *f = ui_layout.small;
	gfx_disc(cx, cy, r, col[C_BLACK]);
	gfx_circle(cx, cy, r, accent());
	for (int k = 0; k < 24; k++)		// the ring's grip
		gfx_pixel(cx + (r - 2) * nav_cos_q14(k * 15) / 16384, cy + (r - 2) * nav_sin_q14(k * 15) / 16384,
			  col[C_STEEL]);
	// the lever: from straight left at the lowest power round to straight right at the highest
	int32_t span = s->mag_hi10 > s->mag_lo10 ? s->mag_hi10 - s->mag_lo10 : 1;
	int32_t a = -150 + (int32_t)((int64_t)(mag10 - s->mag_lo10) * 120 / span);	// degrees from 3 o'clock
	int lx = cx + (r + 5) * nav_cos_q14(a) / 16384, ly = cy + (r + 5) * nav_sin_q14(a) / 16384;
	int bx = cx + (r - 2) * nav_cos_q14(a) / 16384, by = cy + (r - 2) * nav_sin_q14(a) / 16384;
	gfx_line(bx, by, lx, ly, 3, col[C_STEEL]);
	gfx_disc(lx, ly, 2, col[C_STEEL]);
	static char t[8];
	sbuf_t b;
	sb_init(&b, t, sizeof t);
	sb_u32(&b, (uint32_t)(mag10 + 5) / 10u, 1);
	if (mag10 % 10 != 0 && mag10 < 100) {
		sb_chr(&b, '.');
		sb_u32(&b, (uint32_t)mag10 % 10u, 1);
	}
	sb_chr(&b, 'x');
	gfx_text(f, cx - gfx_text_width(f, t) / 2, cy - f->h / 2, t, col[C_WHITE]);
}

// --- The chronograph: a long low box on a tripod, rods in two Vs up to the arched shades, the speed on its LCD ---

static void chrono(int x, int y, int w, int h)
{
	gfx_fill(x, y, w, h / 2, col[C_SKY]);
	gfx_fill(x, y + h / 2, w, h - h / 2, col[C_FAR]);
	gfx_rect(x, y, w, h, ui_col.fg);
	int cx = x + w / 2, by = y + h * 62 / 100;	// the body's top
	// the tripod
	gfx_line(cx, by + 8, cx - w / 4, y + h - 2, 1, col[C_BLACK]);
	gfx_line(cx, by + 8, cx + w / 4, y + h - 2, 1, col[C_BLACK]);
	gfx_line(cx, by + 8, cx + 1, y + h - 1, 1, col[C_BLACK]);
	// the rods (orange marks a third of the way) and the shades: the near pair wider and higher
	int nx = w * 34 / 100, fx = w * 20 / 100;
	color_t rod = col[C_STEEL], mark = RGB565(0xe3, 0x9b, 0x2d);
	gfx_line(cx - 8, by, cx - nx, y + 6, 1, rod);
	gfx_line(cx + 8, by, cx + nx, y + 6, 1, rod);
	gfx_line(cx - 5, by - 3, cx - fx, y + h * 30 / 100, 1, rod);
	gfx_line(cx + 5, by - 3, cx + fx, y + h * 30 / 100, 1, rod);
	gfx_pixel(cx - 8 - (nx - 8) / 3, by - (by - y - 6) / 3, mark);
	gfx_pixel(cx + 8 + (nx - 8) / 3, by - (by - y - 6) / 3, mark);
	gfx_fill(cx - nx - 2, y + 4, 2 * nx + 5, 3, col[C_WHITE]);
	gfx_fill(cx - fx - 2, y + h * 30 / 100 - 1, 2 * fx + 5, 2, col[C_WHITE]);
	// the body seen from behind, the LCD facing the bench
	gfx_quad(cx - 14, by, cx + 14, by, cx + 9, by - 4, cx - 9, by - 4, gfx_mix(col[C_BLACK], col[C_STEEL], 70));
	gfx_fill(cx - 16, by, 32, 10, col[C_BLACK]);
	static char t[8];
	sbuf_t b;
	sb_init(&b, t, sizeof t);
	if (sim.chrono_fps)
		sb_u32(&b, sim.chrono_fps, 1);
	else
		sb_str(&b, "----");
	const font_t *f = ui_layout.small;
	int tw = gfx_text_width(f, t);
	int lw = tw + 4 > 26 ? tw + 4 : 26;
	gfx_fill(cx - lw / 2, by + 10 - 1 - f->h, lw, f->h + 1, RGB565(0xb9, 0xc5, 0xa3));
	gfx_text(f, cx - tw / 2, by + 10 - f->h, t, col[C_BLACK]);
	gfx_text(f, x + w - gfx_text_width(f, "fps") - 2, y + h - f->h - 1, "fps", col[C_BLACK]);
}

// --- Setting up, the profile's changes ---

static void turrets_to_solution(void)
{
	ball_point_t p;
	const opt_scope_t *s = ball_scope();
	sim.el = sim.wd = 0;
	if (s->flags & (OPT_LRF | OPT_DOT))
		return;		// a hold scope or a red dot: no turrets dialed
	if (ball_p[BP_AUTODIAL] && ball_main(&p)) {
		uint16_t m = (uint16_t)ball_p[BP_RANGE];
		sim.el = ball_clicks(ball_urad(p.drop_mm, m)) * s->click_m;
		sim.wd = ball_clicks(ball_urad(p.drift_mm, m)) * s->click_m;
	}
}

void ui_scope_changed(void)
{
	sim.seen = 0;	// set the turrets again once the solution is worked out
}

static void scope_enter(void)
{
	ball_load();
	sim.aim_x = sim.aim_y = 0;
	sim.mag_show = ball_p[BP_MAG];
	sim.rng ^= ui_st.now_ms | 1u;
	sim.seen = 0;
	sim.n = 0;
	sim.fallen = 0;
	steel_init(&sim.steel, ball_p[BP_TARGET] == TG_IPSC ? STEEL_IPSC : STEEL_GONG);
	sim.step_ms = ui_st.now_ms;
}

// --- The Eliminator: its laser along the reticle's center, the holdover it lights ---

static int16_t clamp16(int32_t v)
{
	return (int16_t)(v > INT16_MAX ? INT16_MAX : v < INT16_MIN ? INT16_MIN : v);
}

// What the beam meets first along the reticle's center: the target or its stand, else the ground (the slope's plane
// through the bench's feet, out to the far ground's edge forty ranges away, or uphill the crest just past the
// target), m; 0 for nothing it can read (the sky, or mountains far past its reach). *hard: paper or steel, which
// answer from farther than hide or dirt
static uint32_t lrf_cast(bool *hard)
{
	uint8_t tg = (uint8_t)ball_p[BP_TARGET];
	int32_t d = ball_p[BP_RANGE], th = target_height(tg);
	int32_t climb = sim.aim_y + (int32_t)((int64_t)(th - EYE_MM) * 1000 / d);	// over the slope, urad
	int64_t sg = climb < 0 ? (int64_t)EYE_MM * 1000 / -climb : -1;
	int64_t edge = ball_p[BP_INCL] >= 2 ? d + (d / 6 > 30 ? d / 6 : 30) : (int64_t)d * 40;
	if (sg > edge)
		sg = -1;
	// the target where the beam passes its plane; the spot is about a milliradian across, so a graze answers too
	int32_t x = (int32_t)((int64_t)sim.aim_x * d / 1000), y = (int32_t)((int64_t)sim.aim_y * d / 1000), spot = d / 2;
	static const int8_t probe[5][2] = { { 0, 0 }, { 1, 0 }, { -1, 0 }, { 0, 1 }, { 0, -1 } };
	bool on = false;
	uint8_t zone;
	for (int k = 0; k < 5 && !on; k++)
		on = on_target(tg, unturn(tg, x + probe[k][0] * spot), y + probe[k][1] * spot, &zone);
	if (!on && (tg == TG_GONG || tg == TG_IPSC)) {
		// the stand: its legs and the bar across
		const steel_def_t *sd = &steel_defs[tg == TG_IPSC ? STEEL_IPSC : STEEL_GONG];
		int32_t legx = sd->w_mm / 2 + 150, top = sd->pivot_mm, ax = x < 0 ? -x : x;
		on = (y >= -th && y <= top + 20 + spot && ax >= legx - 10 - spot && ax <= legx + 70 + spot) ||
		     (ax <= legx + 40 + spot && y >= top - 10 - spot && y <= top + 10 + spot);
	}
	*hard = false;
	uint32_t tree = ball_p[BP_THEME] == TH_SNOW ? lrf_firs(climb) : ball_p[BP_THEME] == TH_A51 ?
		lrf_area51(climb, ui_st.now_ms) : 0;
	if (tree != 0 && (!on || tree < (uint32_t)d) && (sg < 0 || tree < sg))
		return tree;
	if (on && (sg < 0 || sg >= d)) {
		*hard = tg == TG_RINGS || tg == TG_GRID_CM || tg == TG_GRID_IN || tg == TG_GONG || tg == TG_IPSC;
		return (uint32_t)d;
	}
	return sg < 0 ? 0 : (uint32_t)sg;
}

// The button: a reading, then the holdover for it from the profile (the scope's own inclinometer, thermometer and
// barometer give it the angle and the air; here the weather page's) in still air, and the hold for a 10 mph wind
// straight across. No reading (under 37 yd, past 2000 yd on paper or steel or 1800 yd on hide or dirt, or nothing
// there): RANGE ERROR and the default holds every 100 m to 900 m
static void lrf_range(void)
{
	bool hard;
	uint32_t m = lrf_cast(&hard);
	ball_rifle_t r;
	ball_env_t e;
	ball_inputs(&r, &e);
	e.zones = 0;
	uint16_t *rs;
	ball_point_t *pt = ball_points(&rs);
	if (m < 34 || m > (hard ? 1829u : 1646u)) {
		sim.lrf.state = LRF_ERROR;
		for (int i = 0; i < 9; i++)
			rs[i] = (uint16_t)(100 * (i + 1));
		bool ok = ball_solve(&r, &e, rs, 9, pt);
		for (int i = 0; i < 9; i++)
			sim.lrf.bdc[i] = ok && pt[i].ok ? clamp16(ball_urad(pt[i].drop_mm, rs[i])) : INT16_MAX;
		return;
	}
	sim.lrf.m = (uint16_t)m;
	rs[0] = (uint16_t)m;
	if (!ball_solve(&r, &e, rs, 1, pt) || !pt[0].ok) {
		sim.lrf.state = LRF_TOOFAR;
		return;
	}
	sim.lrf.hold = clamp16(ball_urad(pt[0].drop_mm, m));
	sim.lrf.ftlb = (uint16_t)ball_ftlb(pt[0].energy_j);
	sim.lrf.fps = (uint16_t)ball_fps(pt[0].vel_mms);
	int32_t drift0 = ball_urad(pt[0].drift_mm, m);
	e.zones = 1;
	e.wind[0].until_m = 0;
	e.wind[0].speed_dms = 45;	// 10 mph
	e.wind[0].from_deg = 90;
	sim.lrf.wind10 = ball_solve(&r, &e, rs, 1, pt) && pt[0].ok ? clamp16(ball_urad(pt[0].drift_mm, m) - drift0) : 0;
	sim.lrf.state = LRF_OK;
}

// The lit point for a holdover at this power: the nearest of the column's lights (177 of them 1/5 MOA apart at 20x,
// farther apart at lower powers; the highest it shows is 63 MOA), urad under the center; -1 past the column
static int32_t lrf_light(int32_t hold, int32_t mag10)
{
	int32_t pitch_q8 = 11636 * 256 / (mag10 > 0 ? mag10 : 10);	// 0.2 MOA (58.18 urad) at 20x
	int32_t lim = 10240 * 200 / (mag10 > 0 ? mag10 : 10);		// 176 of them: 35.2 MOA
	if (lim > 18326)
		lim = 18326;
	if (hold > lim)
		return -1;
	int32_t n = hold <= 0 ? 0 : (hold * 256 + pitch_q8 / 2) / pitch_q8;
	return n * pitch_q8 / 256;
}

static void hud_text(const font_t *f, int x, int y, const char *t, color_t c)
{
	gfx_text(f, x, y, t, c);
}

static void hud_battery(int x, int y, color_t c)
{
	gfx_rect(x, y, 10, 5, c);
	gfx_fill(x + 10, y + 1, 1, 3, c);
	gfx_fill(x + 2, y + 2, 6, 1, c);
}

static void hud_level(int cx, int y, color_t c)
{
	gfx_hline(cx - 12, y, 25, c);	// level: the line at the middle
	gfx_vline(cx - 13, y - 2, 5, c);
	gfx_vline(cx + 13, y - 2, 5, c);
}

// The Eliminator's display, in the rear focal plane (the same size at every power), lit red: the reading over the
// center and the ShotCall X beside it, the wind's dots under it with the battery and the air's density altitude
// on the left and the temperature on the right; the energy and the speed there under the center, the level under
// those; the lit holdover on the column, or ZOOM OUT, TOO FAR, RANGE ERROR and its default holds
static void lrf_hud(int cx, int cy, int R, int32_t kq, int32_t mag10)
{
	color_t c = col[C_RED];
	const font_t *big = ui_layout.small, *sm = &font_5x8, *mid = &font_6x12;
	static char t[20];
	sbuf_t b;
	int y = cy - R + 8;
	const char *msg = NULL;
	sb_init(&b, t, sizeof t);
	if (sim.lrf.state == LRF_ERROR)
		sb_str(&b, tr(TRX(BALL_HUD_RANGE_ERROR, "RANGE ERROR")));
	else if (sim.lrf.state == LRF_NONE)
		sb_str(&b, "---");
	else
		sb_u32(&b, sim.lrf.m, 1);
	const font_t *zf = sim.lrf.state == LRF_ERROR ? mid : big;
	int tw = gfx_text_width(zf, t);
	hud_text(zf, cx - tw / 2, y, t, c);
	if (sim.lrf.state == LRF_OK || sim.lrf.state == LRF_TOOFAR)
		hud_text(sm, cx + tw / 2 + 2, y + zf->h - sm->h - 2, "m", c);
	if (sim.lrf.state == LRF_OK && ball_p[BP_SHOTCALL] > 0 && sim.lrf.ftlb < (uint16_t)ball_p[BP_SHOTCALL]) {
		int xx = cx + tw / 2 + 12;	// the ShotCall X: too little left to take the shot
		gfx_line(xx, y + 3, xx + 9, y + 13, 2, c);
		gfx_line(xx + 9, y + 3, xx, y + 13, 2, c);
	}
	int y2 = y + big->h + 2;
	hud_battery(cx - 60, y2 + 1, c);
	hud_text(sm, cx - 46, y2, tr(TRX(BALL_HUD_DA_AUTO, "DA AUTO")), c);
	sb_init(&b, t, sizeof t);
	if (ball_p[BP_TEMP] < 0)
		sb_chr(&b, '-');
	sb_u32(&b, (uint32_t)(ball_p[BP_TEMP] < 0 ? -ball_p[BP_TEMP] : ball_p[BP_TEMP]), 1);
	sb_chr(&b, 'C');
	hud_text(sm, cx + 34, y2, t, c);
	if (sim.lrf.state == LRF_OK) {
		// the wind: how many of the reticle's wind marks to hold for 10 mph across, at this power
		const opt_reticle_t *rt = ball_reticle();
		const opt_scope_t *s = ball_scope();
		int32_t mark = opt_m_to_urad(rt->minor ? rt->minor : 1000, rt->unit) * s->cal10 / (mag10 > 0 ? mag10 : 10);
		int32_t w10 = sim.lrf.wind10 < 0 ? -sim.lrf.wind10 : sim.lrf.wind10;
		int32_t dots = mark > 0 ? (w10 * 10 + mark / 2) / mark : 0;
		sb_init(&b, t, sizeof t);
		sb_u32(&b, (uint32_t)dots / 10u, 1);
		sb_chr(&b, '.');
		sb_u32(&b, (uint32_t)dots % 10u, 1);
		int ww = gfx_text_width(sm, t), wy = y2 + sm->h + 2;
		gfx_fill(cx - ww / 2 - 5, wy + sm->h / 2 - 1, 3, 3, c);	// a wind dot
		hud_text(sm, cx - ww / 2, wy, t, c);
		// the energy and the speed there
		int y3 = cy + R - 30;
		sb_init(&b, t, sizeof t);
		sb_u32(&b, sim.lrf.ftlb, 1);
		sb_str(&b, " ft-lb");
		hud_text(sm, cx - 6 - gfx_text_width(sm, t), y3, t, c);
		sb_init(&b, t, sizeof t);
		sb_u32(&b, sim.lrf.fps, 1);
		sb_str(&b, " fps");
		hud_text(sm, cx + 8, y3, t, c);
		// the lit point
		int32_t at = sim.lrf.hold > 18326 ? -2 : lrf_light(sim.lrf.hold, mag10);
		if (at == -2)
			msg = tr(TRX(BALL_HUD_TOO_FAR, "TOO FAR"));
		else if (at < 0)
			msg = tr(TRX(BALL_HUD_ZOOM_OUT, "ZOOM OUT"));
		else
			gfx_disc(cx, cy + (int)(((int64_t)at * kq) >> 16), 2, c);
	} else if (sim.lrf.state == LRF_TOOFAR) {
		msg = tr(TRX(BALL_HUD_TOO_FAR, "TOO FAR"));
	} else if (sim.lrf.state == LRF_ERROR) {
		for (int i = 0; i < 9; i++) {
			int32_t at = sim.lrf.bdc[i] == INT16_MAX ? -1 : lrf_light(sim.lrf.bdc[i], mag10);
			if (at >= 0)
				gfx_disc(cx, cy + (int)(((int64_t)at * kq) >> 16), 1, c);
		}
	}
	if (msg != NULL)
		hud_text(mid, cx - gfx_text_width(mid, msg) / 2, cy - R / 2, msg, c);
	hud_level(cx, cy + R - 14, c);
}

int32_t ui_scope_lrf(void)
{
	return sim.lrf.state == LRF_ERROR ? -1 : sim.lrf.state == LRF_TOOFAR ? -2 : sim.lrf.state == LRF_OK ? sim.lrf.m : 0;
}

// --- The Veracity PH: what its dial is set for ---

// The come-ups from the zero out, a row every step (a quarter of the zero range, 5 m at least), with the profile's
// wind and angle (the scope's inclinometer): worked out when the profile changes
static void pek_table(void)
{
	ball_rifle_t r;
	ball_env_t e;
	ball_inputs(&r, &e);
	uint16_t *rs;
	ball_point_t *pt = ball_points(&rs);
	uint16_t step = (uint16_t)((r.zero_m / 4 + 4) / 5 * 5);
	if (step < 5)
		step = 5;
	uint8_t n = 0;
	for (uint32_t m = r.zero_m; n < PEK_ROWS && n < BALL_POINTS && m < 3900u; m += step)
		rs[n++] = (uint16_t)m;
	sim.pek.from = r.zero_m;
	sim.pek.step = step;
	sim.pek.n = 0;
	if (n < 2 || !ball_solve(&r, &e, rs, n, pt))
		return;
	for (uint8_t i = 0; i < n; i++) {
		bool ok = pt[i].ok && (i == 0 || sim.pek.up[i - 1] != INT16_MAX);
		sim.pek.up[i] = ok ? clamp16(opt_urad_to_m(ball_urad(pt[i].drop_mm, rs[i]), OPT_MOA) / 10) : INT16_MAX;
		sim.pek.wind[i] = ok ? clamp16(opt_urad_to_m(ball_urad(pt[i].drift_mm, rs[i]), OPT_MOA) / 10) : 0;
	}
	sim.pek.n = n;
}

// The distance the dial is set for, m, and the wind's hold there (0.01 MOA): 0 under the zero, UINT16_MAX past the
// table
static uint32_t pek_dist(int32_t el_m, int32_t *wind)
{
	int32_t e = el_m / 10;
	*wind = sim.pek.n ? sim.pek.wind[0] : 0;
	if (sim.pek.n == 0 || e < 0)
		return 0;
	for (uint8_t i = 1; i < sim.pek.n; i++) {
		int32_t a = sim.pek.up[i - 1], z = sim.pek.up[i];
		if (z == INT16_MAX)
			break;
		if (e <= z) {
			int32_t f = z > a ? (e - a) * 1000 / (z - a) : 0;
			if (f < 0)
				f = 0;
			*wind = sim.pek.wind[i - 1] + (sim.pek.wind[i] - sim.pek.wind[i - 1]) * f / 1000;
			return sim.pek.from + (uint32_t)sim.pek.step * (i - 1u) + (uint32_t)(sim.pek.step * f / 1000);
		}
	}
	return UINT16_MAX;
}

// Its display, in the rear focal plane, lit red: the distance the dial is set for over the center, the wind's hold
// there under it, the battery; the inclinometer's mark on the left when the rifle points up or down (the
// distance is along the line of sight then, the angle allowed for); the level's line under the center
static void pek_hud(int cx, int cy, int R)
{
	color_t c = col[C_RED];
	const font_t *big = ui_layout.small, *sm = &font_5x8;
	static char t[20];
	sbuf_t b;
	int32_t wind;
	uint32_t m = pek_dist(sim.el_show, &wind);
	int y = cy - R + 8;
	sb_init(&b, t, sizeof t);
	if (sim.pek.n == 0) {
		sb_str(&b, "---");
	} else if (m == 0) {
		sb_chr(&b, '<');
		sb_u32(&b, sim.pek.from, 1);
	} else if (m == UINT16_MAX) {
		sb_chr(&b, '>');
		sb_u32(&b, sim.pek.from + (uint32_t)sim.pek.step * (sim.pek.n - 1u), 1);
	} else {
		sb_u32(&b, m, 1);
	}
	int tw = gfx_text_width(big, t);
	hud_text(big, cx - tw / 2, y, t, c);
	hud_text(sm, cx + tw / 2 + 2, y + big->h - sm->h - 2, "m", c);
	int y2 = y + big->h + 2;
	hud_battery(cx - 40, y2 + 1, c);
	sb_init(&b, t, sizeof t);
	sb_str(&b, wind < 0 ? "L" : wind > 0 ? "R" : "");
	int32_t aw = wind < 0 ? -wind : wind;
	sb_u32(&b, (uint32_t)aw / 100u, 1);
	sb_chr(&b, '.');
	sb_u32(&b, (uint32_t)aw % 100u / 10u, 1);
	hud_text(sm, cx - gfx_text_width(sm, t) / 2, y2, t, c);
	if (ball_p[BP_INCL] != 0) {
		// the inclinometer's mark: an angle
		int ix = cx - R + 10, iy = cy - 4;
		gfx_hline(ix, iy + 6, 9, c);
		gfx_line(ix, iy + 6, ix + 8, iy, 1, c);
	}
	hud_level(cx, cy + R - 14, c);
}

// --- Terminal ballistics on the creatures: a schematic of the bullet's path through the body ---

#define W_EXIT	0x01u
#define W_SHOCK	0x02u
#define W_PING	0x04u

// The bullet's build from its load's name: how fast it must be going to open, how far it opens, how deep it goes
enum { BT_SOFT, BT_BONDED, BT_TIPPED, BT_MONO, BT_FMJ, BT_MATCH, BT_PELLET, BT_SLUG, BT_SHOT };
static const struct {
	uint16_t v_open;	// fps: under it the bullet opens less, not at all 600 fps under
	uint8_t exp10;		// fully open: its diameter over the bore's, x10
	uint8_t pen10;		// penetration against a soft point's, x10
} bt[] = { [BT_SOFT] = { 1800, 20, 10 }, [BT_BONDED] = { 1800, 18, 12 }, [BT_TIPPED] = { 1600, 22, 8 },
	[BT_MONO] = { 1900, 20, 13 }, [BT_FMJ] = { 9999, 10, 16 }, [BT_MATCH] = { 2400, 14, 13 },
	[BT_PELLET] = { 9999, 11, 5 }, [BT_SLUG] = { 800, 13, 8 }, [BT_SHOT] = { 9999, 10, 14 } };

static uint8_t bullet_type(void)
{
	if (ball_p[BP_GUN])
		return ball_p[BP_SHOT] == SHOT_SLUG ? BT_SLUG : BT_SHOT;
	if (ball_p[BP_LOAD] < 0)
		return BT_SOFT;		// one's own load: taken as a soft point
	const char *n = ammo_loads[ball_p[BP_LOAD]].name;
	static const struct { const char *k; uint8_t t; } keys[] = { { "Slug", BT_SLUG }, { "H&N", BT_PELLET },
		{ "FMJ", BT_FMJ }, { "Match", BT_MATCH }, { "Scenar", BT_MATCH }, { "A-MAX", BT_MATCH },
		{ "CX", BT_MONO }, { "TTSX", BT_MONO }, { "Barnes", BT_MONO }, { "Powerhead", BT_MONO },
		{ "Partition", BT_BONDED }, { "AccuBond", BT_BONDED }, { "Accubond", BT_BONDED }, { "Bonded", BT_BONDED },
		{ "Ascent", BT_BONDED }, { "Fusion", BT_BONDED }, { "Interbond", BT_BONDED }, { "ELD", BT_TIPPED },
		{ "V-Max", BT_TIPPED }, { "Tip", BT_TIPPED }, { "SST", BT_TIPPED } };
	for (unsigned i = 0; i < sizeof keys / sizeof keys[0]; i++)
		if (strstr(n, keys[i].k) != NULL)
			return keys[i].t;
	return BT_SOFT;
}

// The bullet's diameter, 0.1 mm: its caliber's, or one's own load's
static uint8_t bore10(void)
{
	static const uint8_t d[AMMO_CALS] = { [AMMO_CAL_65CM] = 67, [AMMO_CAL_65PRC] = 67, [AMMO_CAL_7PRC] = 72,
		[AMMO_CAL_243] = 62, [AMMO_CAL_270] = 70, [AMMO_CAL_308] = 78, [AMMO_CAL_223] = 57, [AMMO_CAL_338LM] = 86,
		[AMMO_CAL_300BLK] = 78, [AMMO_CAL_22AIR] = 55, [AMMO_CAL_50BMG] = 130 };
	if (ball_p[BP_GUN])
		return (uint8_t)(shot_diam_um((uint8_t)ball_p[BP_SHOT]) / 100u > 255u ? 255u :
				 shot_diam_um((uint8_t)ball_p[BP_SHOT]) / 100u);
	if (ball_p[BP_LOAD] < 0)
		return (uint8_t)(ball_p[BP_BDIA] * 254 / 1000);
	return d[ammo_loads[ball_p[BP_LOAD]].cal];
}

// Each creature's organs, as ellipses on its on_target frame (mm) with the depth along a shot's path they span,
// and the body's depth through. What is known of game animals; for the cryptids what their witnesses describe; for
// the little green men, their witnesses' shots that rang off them "like a bucket" (the 1955 Kelly-Hopkinsville
// account) and the lore of a large brain over a small body
typedef struct {
	tr_id_t name;
	int16_t x, y, rx, ry, d0, d1;
	uint8_t c;	// C_*
} organ_t;
static const organ_t o_deer[] = { { TRN(BALL_ORGAN_HEART, "Heart"), 330, -90, 70, 70, 120, 230, C_RED },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 290, 40, 190, 150, 30, 320, C_DUST },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 110, -40, 110, 120, 60, 300, C_WOOD },
	{ TRN(BALL_ORGAN_GUT, "Gut"), -230, -70, 320, 210, 20, 330, C_TUFT },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), -100, 250, 650, 35, 100, 250, C_WHITE },
	{ TRN(BALL_ORGAN_SHOULDER, "Shoulder"), 430, 140, 90, 170, 0, 60, C_WHITE } };
static const organ_t o_rabbit[] = { { TRN(BALL_ORGAN_HEART, "Heart"), -40, -20, 18, 18, 40, 70, C_RED },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -25, 5, 45, 35, 10, 100, C_DUST },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 25, -15, 35, 35, 20, 90, C_WOOD },
	{ TRN(BALL_ORGAN_GUT, "Gut"), 100, -20, 70, 55, 10, 100, C_TUFT },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 40, 80, 140, 10, 45, 65, C_WHITE } };
static const organ_t o_magpie[] = { { TRN(BALL_ORGAN_HEART, "Heart"), -40, -10, 14, 14, 20, 40, C_RED },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -20, 10, 30, 20, 10, 50, C_DUST },
	{ TRN(BALL_ORGAN_GUT, "Gut"), 40, -10, 40, 30, 10, 50, C_TUFT } };
static const organ_t o_ape[] = { { TRN(BALL_ORGAN_HEART, "Heart"), -50, 90, 75, 75, 150, 280, C_RED },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -150, 150, 120, 180, 60, 380, C_DUST },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 150, 150, 120, 180, 60, 380, C_DUST },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 110, -60, 150, 90, 80, 350, C_WOOD },
	{ TRN(BALL_ORGAN_GUT, "Gut"), 0, -320, 280, 200, 40, 420, C_TUFT },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 520, 110, 100, 40, 200, C_WHITE } };
static const organ_t o_alien[] = { { TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 240, 170, 150, 30, 300, C_WHITE },
	{ TRN(BALL_ORGAN_CORE, "Core"), 0, -60, 60, 60, 60, 140, C_SKIN } };
static const organ_t o_reptile[] = { { TRN(BALL_ORGAN_HEART, "Heart"), 0, 60, 70, 70, 160, 270, C_RED },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -120, 150, 110, 170, 70, 380, C_DUST },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 120, 150, 110, 170, 70, 380, C_DUST },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 60, -100, 140, 90, 90, 340, C_WOOD },
	{ TRN(BALL_ORGAN_GUT, "Gut"), 0, -320, 240, 190, 50, 400, C_TUFT },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 480, 55, 45, 60, 130, C_WHITE } };
static const struct {
	const organ_t *o;
	uint8_t n;
	uint16_t body;		// mm through
	int16_t cx, cy, span;	// the panel's view: its center and width, mm
} creature[TG_COUNT] = {
	[TG_DEER] = { o_deer, 6, 350, 100, 150, 2000 }, [TG_RABBIT] = { o_rabbit, 5, 110, 20, 10, 460 },
	[TG_MAGPIE] = { o_magpie, 3, 60, 0, 0, 400 }, [TG_BIGFOOT] = { o_ape, 6, 480, 0, 50, 1300 },
	[TG_ALIEN] = { o_alien, 2, 220, 0, 60, 640 }, [TG_REPTILE] = { o_reptile, 6, 450, 0, 50, 1200 },
};

// The hit: how far the bullet opened at its speed there, how deep it went (its momentum over its frontal area, by
// its build; the reptilian's scaled hide takes some, the little green men's skin turns all but the heaviest), the
// stretch around its channel (the temporary cavity) and whether it came out; hydrostatic shock past 2200 fps with an
// opened bullet and the energy for the animal's size
static void wound(uint32_t now, uint8_t tg, int32_t wx)
{
	if (creature[tg].o == NULL)
		return;
	uint8_t t = bullet_type(), b10 = bore10();
	int32_t v = sim.v_fps, e = (int32_t)sim.e_ftlb;
	int32_t full = bt[t].exp10, ex = full;
	if (v < bt[t].v_open)
		ex = v + 600 <= bt[t].v_open ? 10 : 10 + (full - 10) * (v + 600 - bt[t].v_open) / 600;
	int32_t de = b10 * ex / 10;		// 0.1 mm
	int64_t pen = (int64_t)sim.p_fine * 1554 / ((int64_t)de * de) * bt[t].pen10 / 10;	// mm
	uint8_t f = 0;
	if (tg == TG_ALIEN && e < 3000) {
		pen = 0;		// it rang off
		f |= W_PING;
	}
	if (tg == TG_REPTILE)
		pen = pen * 85 / 100 - 60;
	if (tg == TG_BIGFOOT)
		pen = pen * 85 / 100;
	if (pen < 0)
		pen = 0;
	uint16_t body = (uint16_t)(creature[tg].body * path_q8(tg) / 256);
	if (pen > body)
		f |= W_EXIT;
	int32_t small = tg == TG_RABBIT || tg == TG_MAGPIE;
	if (ex >= 15 && v >= 2200 && e >= (small ? 100 : 1000) && !(f & W_PING))
		f |= W_SHOCK;
	int32_t tc = de * (20 + (v > 1000 ? (v - 1000) * 6 / 200 : 0)) / 100 / 10;	// mm
	if (t == BT_FMJ || t == BT_PELLET)
		tc /= 2;
	sim.wound.ms = now ? now : 1;
	sim.wound.x = (int16_t)wx;
	sim.wound.y = (int16_t)sim.iy;
	sim.wound.pen = (uint16_t)(pen > 60000 ? 60000 : pen);
	sim.wound.body = body;
	sim.wound.bore10 = b10;
	sim.wound.exp10 = (uint8_t)ex;
	sim.wound.tc = (uint8_t)(tc / 10 > 255 ? 255 : tc / 10);
	sim.wound.flags = f;
	sim.wound.organs = 0;
	const organ_t *o = creature[tg].o;
	int32_t r = de / 20 + 1;		// the channel's radius, mm
	for (uint8_t i = 0; i < creature[tg].n; i++) {
		int64_t dx = wx - o[i].x, dy = sim.iy - o[i].y, ax = o[i].rx + r, ay = o[i].ry + r;
		if (dx * dx * ay * ay + dy * dy * ax * ax <= ax * ax * ay * ay && pen >= o[i].d0)
			sim.wound.organs |= (uint16_t)(1u << i);
	}
	// the puff where it went in (and out): blood, the green kind, or sparks off the hide
	sim.dust_ms = now;
	sim.dust_az = (int32_t)((int64_t)sim.ix * 1000 / ball_p[BP_RANGE]);
	sim.dust_el = (int32_t)((int64_t)sim.iy * 1000 / ball_p[BP_RANGE]);
	sim.dust_s = ball_p[BP_RANGE];
	sim.dust_r_mm = small ? 40 : 90;
	sim.dust_kind = (f & W_PING) ? 3 : tg == TG_ALIEN ? 2 : 1;
	if (f & W_PING)
		ui_svc_beep_gain(UI_BEEP_GONG, 30, 0);
}

// The cutaway for four seconds after a hit: the organs and where the bullet went in, its channel and the stretch
// around it (and the pressure wave's ring for hydrostatic shock); under it the path through the body's depth,
// widening as the bullet opened, out the far side or stopping; what it passed through
static void wound_panel(int x, int y, int w, int h, uint32_t now)
{
	uint8_t tg = (uint8_t)ball_p[BP_TARGET];
	const organ_t *o = creature[tg].o;
	const font_t *f = &font_5x8;
	int ph = h - 3 * f->h - 12;
	gfx_fill(x, y, w, h, col[C_BLACK]);
	gfx_rect(x, y, w, h, col[C_STEEL]);
	int32_t span = creature[tg].span, cx = creature[tg].cx, cy = creature[tg].cy;
#define PXX(mm) (x + w / 2 + (int)(((int32_t)(mm) - cx) * (w - 4) / span))
#define PXY(mm) (y + 2 + ph / 2 - (int)(((int32_t)(mm) - cy) * (w - 4) / span))
#define PXL(mm) ((int)((int32_t)(mm) * (w - 4) / span))
	gfx_clip(x + 1, y + 1, w - 2, ph);
	for (uint8_t i = 0; i < creature[tg].n; i++)
		gfx_ellipse(PXX(o[i].x), PXY(o[i].y), PXL(o[i].rx) + 1, PXL(o[i].ry) + 1, col[o[i].c]);
	int ex = PXX(sim.wound.x), ey = PXY(sim.wound.y);
	int tcr = PXL(sim.wound.tc * 5) + 1, chr = PXL(sim.wound.bore10 * sim.wound.exp10 / 200) + 1;
	if (!(sim.wound.flags & W_PING)) {
		gfx_circle(ex, ey, tcr, col[C_WHITE]);
		gfx_disc(ex, ey, chr, col[C_BLACK]);
		if (sim.wound.flags & W_SHOCK)
			gfx_circle(ex, ey, tcr + 2 + (int)((now - sim.wound.ms) / 150u % 4u), col[C_RED]);
	} else {
		gfx_circle(ex, ey, 2, col[C_WHITE]);
	}
	gfx_clip_off();
	// the path through the body: in on the left, the channel opening out, out on the right or stopping
	int sy = y + 4 + ph, sx0 = x + 6, sx1 = x + w - 6;
	gfx_rect(sx0, sy, sx1 - sx0, 9, col[C_STEEL]);
	int32_t pen = sim.wound.pen < sim.wound.body ? sim.wound.pen : sim.wound.body;
	int pe = sx0 + (int)(pen * (sx1 - sx0) / (sim.wound.body ? sim.wound.body : 1));
	for (int px = sx0; px < pe; px++) {
		int open = px - sx0 < 4 ? 1 : (int)(sim.wound.exp10 / 5);
		gfx_vline(px, sy + 4 - open / 2, open + 1, col[C_RED]);
	}
	if (!(sim.wound.flags & W_EXIT) && pe > sx0)
		gfx_disc(pe, sy + 4, 1, col[C_WHITE]);	// where it stopped
	// what it did
	static char t[40];
	sbuf_t b;
	sb_init(&b, t, sizeof t);
	if (sim.wound.flags & W_PING) {
		sb_str(&b, tr(TRX(BALL_WOUND_PING, "Rang off the skin")));
	} else {
		for (uint8_t i = 0; i < creature[tg].n; i++)
			if ((sim.wound.organs >> i & 1u) && (i == 0 || o[i].name != o[i - 1].name ||
							      !(sim.wound.organs >> (i - 1) & 1u))) {
				if (b.p != t)
					sb_chr(&b, ' ');
				sb_str(&b, tr(o[i].name));
			}
		if (b.p == t)
			sb_str(&b, tr(TRX(BALL_WOUND_NO_ORGANS, "No vitals")));
	}
	int ty = sy + 12;
	gfx_text(f, x + 3, ty, t, col[C_WHITE]);
	sb_init(&b, t, sizeof t);
	if (sim.wound.flags & W_EXIT) {
		sb_str(&b, tr(TRX(BALL_WOUND_EXIT, "Exit")));
		sb_chr(&b, ' ');
		sb_u32(&b, (uint32_t)sim.wound.bore10 * sim.wound.exp10 * 13u / 1000u, 1);
		sb_str(&b, " mm");
	} else {
		sb_str(&b, tr(TRX(BALL_WOUND_STOPPED, "Stopped at")));
		sb_chr(&b, ' ');
		sb_u32(&b, sim.wound.pen / 10u, 1);
		sb_str(&b, " cm");
	}
	sb_str(&b, "  x");
	sb_u32(&b, sim.wound.exp10 / 10u, 1);
	sb_chr(&b, '.');
	sb_u32(&b, sim.wound.exp10 % 10u, 1);
	gfx_text(f, x + 3, ty + f->h + 1, t, col[C_WHITE]);
	if (sim.wound.flags & W_SHOCK)
		gfx_text(f, x + 3, ty + 2 * f->h + 2, tr(TRX(BALL_WOUND_SHOCK, "Hydrostatic shock")), col[C_RED]);
#undef PXX
#undef PXY
#undef PXL
}

// --- The shotgun's pattern ---

static void pellet(uint32_t seed, uint32_t i, int32_t sigma, int32_t *dx, int32_t *dy)
{
	uint32_t a = hash(seed ^ (i * 2654435761u)), b = hash(a + 0x9e3779b9u);
	int32_t gx = (int32_t)(a & 0xFFu) + (int32_t)(a >> 8 & 0xFFu) + (int32_t)(a >> 16 & 0xFFu) + (int32_t)(a >> 24) - 510;
	int32_t gy = (int32_t)(b & 0xFFu) + (int32_t)(b >> 8 & 0xFFu) + (int32_t)(b >> 16 & 0xFFu) + (int32_t)(b >> 24) - 510;
	*dx = gx * sigma / 147;		// four U(0, 255): mean 510, deviation 147
	*dy = gy * sigma / 147;
}

static bool shotgun_shot(void)
{
	return ball_p[BP_GUN] && ball_p[BP_SHOT] != SHOT_SLUG;
}

// The string gets there: each pellet on the target or not; the plate takes the ones that hit together, a live target
// the wound of each (the organs any of them reached); for a while after, every pellet shown where it crossed
static void pattern_strike(uint32_t now, uint8_t tg)
{
	uint16_t hits = 0, vitals = 0;
	uint16_t organs = 0;
	bool wounded = false;
	for (uint32_t i = 0; i < sim.pat.n; i++) {
		int32_t dx, dy;
		uint8_t zone;
		pellet(sim.pat.seed, i, sim.pat.sigma_mm, &dx, &dy);
		int32_t x = unturn(tg, sim.pat.cx + dx), y = sim.pat.cy + dy;
		if (!on_target(tg, x, y, &zone))
			continue;
		hits++;
		if (zone == 2)
			vitals++;
		if (live(tg)) {
			sim.ix = sim.pat.cx + dx;
			sim.iy = y;
			wound(now, tg, x);
			organs |= sim.wound.organs;
			wounded = true;
		}
	}
	if (wounded)
		sim.wound.organs = organs;
	if ((tg == TG_GONG || tg == TG_IPSC) && hits)
		steel_hit(&sim.steel, sim.p_fine * hits / 101u, sim.pat.cx, sim.pat.cy);	// p_gms's units
	sim.pat.hits = hits;
	sim.pat.vitals = vitals;
	sim.pat.ms = now ? now : 1;
	if (live(tg) && (vitals >= 3 || (tg == TG_ALIEN && hits))) {
		sim.fallen = 1;
		sim.fall_ms = now;
	}
	sbuf_t b;
	sb_init(&b, sim.msg, sizeof sim.msg);
	sb_u32(&b, hits, 1);
	sb_str(&b, tr(TRX(BALL_TOAST_PELLETS_OF, " of ")));
	sb_u32(&b, sim.pat.n, 1);
	sb_str(&b, tr(TRX(BALL_TOAST_PELLETS_HIT, " hit")));
	if (live(tg)) {
		sb_str(&b, ", ");
		sb_u32(&b, vitals, 1);
		sb_str(&b, tr(TRX(BALL_TOAST_PELLETS_VITALS, " vitals")));
	}
	ui_toast(sim.msg);
}

// Every pellet where it crossed the target's plane, for four seconds: red on the target, grey past it
static void draw_pattern(const view_t *v, uint8_t tg, uint32_t now)
{
	if (!sim.pat.ms || now - sim.pat.ms > 4000u)
		return;
	int dot = v->kq > 1500 ? 1 : 0;
	for (uint32_t i = 0; i < sim.pat.n; i++) {
		int32_t dx, dy;
		uint8_t zone;
		pellet(sim.pat.seed, i, sim.pat.sigma_mm, &dx, &dy);
		int32_t x = sim.pat.cx + dx, y = sim.pat.cy + dy;
		bool hit = on_target(tg, unturn(tg, x), y, &zone);
		int px = px_x(v, ur(v, x)), py = px_y(v, ur(v, y));
		gfx_fill(px - dot, py - dot, 1 + 2 * dot, 1 + 2 * dot, hit ? col[C_RED] : col[C_STEEL]);
	}
}

// --- The tick: the shot, its strike when the bullet gets there, the plate's swing, the drums and the lever ---

static void say(const char *s1, int32_t a, const char *s2, int32_t b2, const char *s3)
{
	sbuf_t b;
	sb_init(&b, sim.msg, sizeof sim.msg);
	sb_str(&b, s1);
	if (s2 != NULL) {
		sb_u32(&b, (uint32_t)(a < 0 ? -a : a) / 10u, 1);
		sb_chr(&b, '.');
		sb_u32(&b, (uint32_t)(a < 0 ? -a : a) % 10u, 1);
		sb_str(&b, s2);
		if (s3 != NULL) {
			sb_u32(&b, (uint32_t)(b2 < 0 ? -b2 : b2) / 10u, 1);
			sb_chr(&b, '.');
			sb_u32(&b, (uint32_t)(b2 < 0 ? -b2 : b2) % 10u, 1);
			sb_str(&b, s3);
		}
	}
	ui_toast(sim.msg);
}

static void fire(uint32_t now)
{
	ball_point_t at, ch;
	uint16_t d = (uint16_t)ball_p[BP_RANGE];
	uint16_t cm = ball_p[BP_CHRONO] ? (uint16_t)ball_p[BP_CHRONO_M] : 0;
	ui_svc_beep(UI_BEEP_SHOT);
	sim.shot_ms = now;
	ball_rifle_t r;
	ball_env_t e;
	ball_inputs(&r, &e);
	uint64_t v = (uint64_t)r.mv_dms * 100;	// mm/s
	sim.muzzle_j = (uint32_t)((uint64_t)r.weight_dgr * 6479891u / 100000000u * v / 1000 * v / 2000000);
	if (!ball_shot(d, &at, cm, &ch)) {
		ui_toast(tr(TRX(BALL_TOAST_NO_REACH, "The bullet doesn't get there")));
		return;
	}
	if (cm != 0)
		sim.chrono_fps = (uint16_t)ball_fps(ch.vel_mms);
	const opt_scope_t *s = ball_scope();
	// the strike against the reticle's center: the flight, the turrets, the rifle's group
	int32_t el = (int32_t)((int64_t)at.drop_mm * 1000 / d) + opt_m_to_urad(sim.el, s->unit);
	int32_t az = (int32_t)((int64_t)at.drift_mm * 1000 / d) + opt_m_to_urad(sim.wd, s->unit);
	int32_t sigma = ball_p[BP_GROUP] * 2909 / 100 / 3;	// a group's spread is about three deviations: urad
	el += gauss() * sigma / 1024;
	az += gauss() * sigma / 1024;
	sim.ix = (int32_t)((int64_t)(sim.aim_x + az) * d / 1000);
	sim.iy = (int32_t)((int64_t)(sim.aim_y + el) * d / 1000);
	sim.impact_ms = now + at.tof_us / 1000u;
	sim.impact_due = true;
	sim.p_gms = (uint32_t)((uint64_t)r.weight_dgr * 6479891u / 100000000u * at.vel_mms / 1000000u);
	sim.e_ftlb = ball_ftlb(at.energy_j);
	sim.v_fps = (uint16_t)ball_fps(at.vel_mms);
	sim.p_fine = (uint32_t)((uint64_t)r.weight_dgr * 6479891u / 1000u * at.vel_mms / 1000000000u);
	if (shotgun_shot()) {
		uint8_t sh = (uint8_t)ball_p[BP_SHOT];
		bool st = ball_p[BP_SHOTMAT] != 0;
		sim.pat.seed = hash(now ^ 0x5bd1e995u ^ (sim.pat.seed << 7));	// the clock: a new pattern every shot
		sim.pat.n = shot_count(sh, st, (uint16_t)ball_p[BP_PAYLOAD]);
		sim.pat.sigma_mm = (int32_t)((int64_t)shot_sigma_urad(sh, (uint8_t)ball_p[BP_CHOKE], st) * d / 1000);
		sim.pat.cx = sim.ix;
		sim.pat.cy = sim.iy;
		sim.pat.ms = 0;
	}
	// the plate's sound comes back after the flight and its own way: quieter the farther (1/r from 100 m), louder
	// the harder it was hit
	uint8_t tg = (uint8_t)ball_p[BP_TARGET], zone;
	if ((tg == TG_GONG || tg == TG_IPSC) && on_target(tg, sim.ix, sim.iy, &zone)) {
		uint32_t rho, c_mms;
		ball_air(&e, &rho, &c_mms);
		uint32_t delay = at.tof_us / 1000u + (uint32_t)((uint64_t)d * 1000000u / c_mms);
		int32_t gain = 100 * 100 / (d > 100 ? d : 100);
		int32_t hard = isqrt((int64_t)sim.e_ftlb * 65536 / 1500);	// sqrt(E / 1500 ft-lb), Q8
		gain = gain * (hard > 256 ? 256 : hard < 40 ? 40 : hard) / 256;
		ui_svc_beep_gain(tg == TG_IPSC ? UI_BEEP_GONG_BIG : UI_BEEP_GONG, (uint8_t)(gain < 8 ? 8 : gain), delay);
	}
}

// The bullet gets there: a hole, a splash, a swing, a fall, dust, and what it did
static void strike(uint32_t now)
{
	uint8_t tg = (uint8_t)ball_p[BP_TARGET], zone;
	if (shotgun_shot()) {
		pattern_strike(now, tg);
		return;
	}
	int32_t x = unturn(tg, sim.ix), y = sim.iy;
	if (on_target(tg, x, y, &zone))
		wound(now, tg, x);
	bool steel = tg == TG_GONG || tg == TG_IPSC;
	if (steel) {
		// on the plate as it hangs now: its swing and twist moved it
		int32_t ct, cp, rise;
		steel_pose(&sim.steel, &ct, &cp, &rise);
		y = ct > 4000 ? (int32_t)((int64_t)(y - rise) * 65536 / ct) : 9999;
		x = cp > 4000 ? (int32_t)((int64_t)x * 65536 / cp) : 9999;
	}
	if (sim.fallen && tg >= TG_DEER && tg != TG_GONG && tg != TG_IPSC) {
		x = 9999;	// already down: the shot goes over
	}
	if (on_target(tg, x, y, &zone)) {
		if (sim.n == HITS_MAX)
			memmove(&sim.hit[0], &sim.hit[1], sizeof sim.hit[0] * (HITS_MAX - 1u));
		else
			sim.n++;
		sim.hit[sim.n - 1u].x = (int16_t)x;
		sim.hit[sim.n - 1u].y = (int16_t)y;
		if (steel) {
			// bare steel where the bullet splashed: about 4 mm + 2.5 mm a root ft-lb across (a .308 close: 10 cm, a
			// pellet: 1.5 cm)
			int32_t dia = 4 + 25 * isqrt((int64_t)sim.e_ftlb * 100) / 100;
			sim.hit[sim.n - 1u].d = (uint8_t)(dia / 2 > 255 ? 255 : dia / 2);
			steel_hit(&sim.steel, sim.p_gms, x, y);
			sim.step_ms = now;
			if (ball_p[BP_FLASHER])
				sim.flash_ms = now;
			sbuf_t b;
			sb_init(&b, sim.msg, sizeof sim.msg);
			sb_str(&b, tg == TG_GONG ? tr(TRX(BALL_TOAST_GONG, "DONG! ")) : tr(TRX(BALL_TOAST_STEEL, "Hit! ")));
			sb_u32(&b, sim.e_ftlb, 1);
			sb_str(&b, " ft-lb");
			ui_toast(sim.msg);
			return;
		}
		// a hole the bullet's size (paper closes a little behind it)
		int32_t dia = (int32_t)ball_p[BP_BDIA] * 254 / 10000 * 9 / 10;
		sim.hit[sim.n - 1u].d = (uint8_t)(dia < 2 ? 2 : dia > 255 ? 255 : dia);
		if (tg >= TG_DEER) {
			if (zone == 2) {
				sim.fallen = 1;
				sim.fall_ms = now;
			}
			ui_toast(zone == 2 ? tr(TRX(BALL_TOAST_VITALS, "Vitals: down!")) :
				 tr(TRX(BALL_TOAST_HIT_BODY, "Hit, not the vitals")));
			return;
		}
		say(y >= 0 ? tr(TRX(BALL_TOAST_HIGH, "Hit ")) : tr(TRX(BALL_TOAST_LOW, "Hit ")), y / 1,
		    y >= 0 ? tr(TRX(BALL_TOAST_CM_HIGH, " cm high, ")) : tr(TRX(BALL_TOAST_CM_LOW, " cm low, ")), x,
		    x >= 0 ? tr(TRX(BALL_TOAST_CM_RIGHT, " right")) : tr(TRX(BALL_TOAST_CM_LEFT, " left")));
		return;
	}
	// A miss: low or beside it the bullet throws up dust, more the harder it hits; high it goes on unseen
	int32_t h = target_height(tg);
	bool low = y < -h + 150, beside = y < 600;
	if (low || beside) {
		int32_t s = low && y < -h ? (int32_t)((int64_t)EYE_MM * ball_p[BP_RANGE] / (EYE_MM + (-h - y) * 2 + 1)) :
			ball_p[BP_RANGE] + ball_p[BP_RANGE] / 8 + 10;
		if (s < 5)
			s = 5;
		sim.dust_s = s;
		sim.dust_az = (int32_t)((int64_t)x * 1000 / ball_p[BP_RANGE]);
		sim.dust_el = low && y < -h ? (int32_t)((int64_t)y * 1000 / ball_p[BP_RANGE]) :
			(int32_t)((int64_t)(-h) * 1000 / ball_p[BP_RANGE]) + 300;
		// a cloud's half width: 5 cm + 0.5 m x sqrt(E / 1500 ft-lb); loose sand throws half as much again
		int32_t r = 50 + 500 * isqrt((int64_t)sim.e_ftlb * 65536 / 1500) / 256;
		sim.dust_r_mm = ball_p[BP_THEME] != TH_ALPINE ? r * 3 / 2 : r * 4 / 5;
		sim.dust_ms = now;
	}
	say(tr(TRX(BALL_TOAST_MISS, "Miss: ")), (y > 0 ? y : -y) / 1, y >= 0 ? tr(TRX(BALL_TOAST_CM_HIGH_M, " cm high")) :
	    tr(TRX(BALL_TOAST_CM_LOW_M, " cm low")), 0, NULL);
}

bool ui_scope_tick(uint32_t now)
{
	bool redraw = true;	// the scene lives: the flag flutters, the tumbleweed rolls
	if (sim.seen == 0) {
		ball_point_t p;
		if (ball_main(&p) || ball_p[BP_AUTODIAL] == 0) {
			turrets_to_solution();
			sim.seen = 1;
			sim.lrf.state = LRF_NONE;
			sim.pek.n = 0;
			if (ball_scope()->flags & OPT_PEK)
				pek_table();
		}
	}
	if (sim.lrf.due) {
		sim.lrf.due = false;
		lrf_range();
	}
	if (sim.fire) {
		sim.fire = false;
		fire(now);
	}
	if (sim.impact_due && (int32_t)(now - sim.impact_ms) >= 0) {
		sim.impact_due = false;
		strike(now);
	}
	uint32_t dt = now - sim.step_ms;
	sim.step_ms = now;
	steel_step(&sim.steel, dt > 200u ? 200u : dt);
	if (sim.fallen && now - sim.fall_ms > (ball_p[BP_TARGET] == TG_ALIEN ? 1500u : 4000u))
		sim.fallen = 0;		// it stands back up (the little green men flip over and are up again at once)
	if (sim.spray_ms && now - sim.spray_ms > 900u) {
		sim.spray_ms = 0;
		sim.n = 0;		// fresh paint
	}
	// the drums and the lever turn toward their settings
	int32_t click = ball_scope()->click_m;
	sim.el_show += (sim.el - sim.el_show) / 2 + (sim.el > sim.el_show ? 1 : sim.el < sim.el_show ? -1 : 0) *
		(click / 8 > 0 ? click / 8 : 1);
	if ((sim.el - sim.el_show) * (sim.el > sim.el_show ? 1 : -1) < click / 8)
		sim.el_show = sim.el;
	sim.wd_show += (sim.wd - sim.wd_show) / 2;
	if ((sim.wd - sim.wd_show) * (sim.wd > sim.wd_show ? 1 : -1) < click / 4)
		sim.wd_show = sim.wd;
	sim.mag_show += (ball_p[BP_MAG] - sim.mag_show) / 2;
	if (sim.mag_show - ball_p[BP_MAG] < 2 && ball_p[BP_MAG] - sim.mag_show < 2)
		sim.mag_show = ball_p[BP_MAG];
	return redraw;
}

// --- The screen ---

static void scope_draw(void)
{
	const ui_layout_t *L = &ui_layout;
	uint32_t now = ui_st.now_ms;
	const opt_scope_t *s = ball_scope();
	int w = gfx_width();
	gfx_clear(RGB565(0, 0, 0));
	static char title[24];
	sbuf_t b;
	sb_init(&b, title, sizeof title);
	sb_u32(&b, (uint32_t)ball_p[BP_RANGE], 1);
	sb_str(&b, " m ");
	sb_str(&b, tr(ball_target_names[ball_p[BP_TARGET] % TG_COUNT]));
	int top = ui_draw_top(ui_view(), &ui_st, tr(TRX(BALL_TITLE_SCOPE_SIM, "Scope")), title);
	int panel_h = L->small->h + 36, panel_y = L->hint_y - panel_h;
	int R = (panel_y - top) / 2 - 2;
	if (R > w / 2 - 4)
		R = w / 2 - 4;
	int cx = w / 2, cy = top + 2 + R;

	// the exit pupil: the objective over the power; under 2.5 mm the picture darkens
	int32_t mag = sim.mag_show;
	int32_t ep10 = (int32_t)s->objective_mm * 100 / (mag > 0 ? mag : 10);
	uint8_t dim = ep10 >= 25 ? 0 : (uint8_t)((25 - ep10) * 5);
	colors((uint8_t)ball_p[BP_THEME], dim);
	// the scene's colors before the instrument's: past 16 a color takes the nearest one there, so the reticle's, the
	// target's and the sky's are kept first
	static const uint8_t keep[] = { C_BLACK, C_WHITE, C_RED, C_SKY, C_NEAR, C_FAR, C_WOOD, C_MTN, C_MTN2, C_TUFT,
		C_PLANT, C_SKY2, C_STEEL, C_DUST };
	for (unsigned k = 0; k < sizeof keep; k++)
		gfx_reserve(col[keep[k]]);
	if (ball_p[BP_TARGET] == TG_REPTILE || ball_p[BP_TARGET] == TG_ALIEN) {
		gfx_reserve(col[C_SKIN]);
		gfx_reserve(col[C_BELLY]);
	}

	// the recoil: the rifle comes up and back, the scope's shadow closes in, then it settles
	int32_t rec = 0, shrink = 0;
	if (sim.shot_ms && now - sim.shot_ms < 600u) {
		int32_t t = (int32_t)(now - sim.shot_ms), amp = (int32_t)(sim.muzzle_j / 150u);
		amp = amp < 2 ? 2 : amp > 26 ? 26 : amp;
		// A (t / tau) e^(1 - t / tau), tau 60 ms: e^x from its first terms is enough for a picture
		int32_t u = t * 256 / 60;	// t / tau, Q8
		int32_t ex = 256 - (u - 256) + (u - 256) * (u - 256) / 512;	// e^(1 - t/tau), rough, Q8
		if (u > 768)
			ex = 256 * 256 / (u * u / 256 + 256);
		rec = amp * u / 256 * (ex > 0 ? ex : 0) / 256;
		shrink = rec / 2;
	}

	view_t v = { .cx = cx, .cy = cy + (int)rec, .ax = sim.aim_x, .ay = sim.aim_y, .d = ball_p[BP_RANGE] };
	uint32_t fov = opt_fov_cm(s, (uint16_t)mag);
	v.kq = (int32_t)(((int64_t)2 * R * 65536 * 10) / ((int64_t)fov * 1000 / 1));
	v.kq = (int32_t)((int64_t)2 * R * 65536 / ((int64_t)fov * 100));
	int32_t th = target_height((uint8_t)ball_p[BP_TARGET]);
	v.los = (int32_t)((int64_t)(th - EYE_MM) * 1000 / v.d);
	v.base = (int32_t)((int64_t)(-th) * 1000 / v.d);

	gfx_clip(cx - R, cy - R, 2 * R + 1, 2 * R + 1);
	draw_land(&v, cx - R, cy - R, cx + R + 1, cy + R + 1, (uint8_t)ball_p[BP_THEME], ball_p[BP_INCL]);
	bool night = ball_p[BP_THEME] == TH_NIGHT;
	if (ball_p[BP_THEME] == TH_DESERT || ball_p[BP_THEME] == TH_NIGHT)
		draw_desert(&v, now);
	if (night) {
		// stars over the land, fixed to the sky, a few twinkling
		for (uint32_t i = 0; i < 40; i++) {
			uint32_t hs = hash(i + 501u);
			int32_t az = (int32_t)(hs & 0x1FFFF) - 65536, el = 8000 + (int32_t)(hs >> 17 & 0x7FFF) * 2;
			int sx = px_x(&v, az), sy = px_y(&v, el - v.los);
			if ((hs >> 9 & 7u) != (now / 150u & 7u))
				gfx_pixel(sx, sy, col[C_WHITE]);
		}
	}
	bool snow = ball_p[BP_THEME] == TH_SNOW;
	if (snow)
		draw_firs(&v, false, (uint16_t)mag);
	if (ball_p[BP_THEME] == TH_A51)
		draw_area51(&v, now, false);
	draw_tufts(&v, (uint8_t)ball_p[BP_THEME], (uint16_t)mag);
	draw_flag(&v, now);
	target(&v, now);
	draw_pattern(&v, (uint8_t)ball_p[BP_TARGET], now);
	if (snow)
		draw_firs(&v, true, (uint16_t)mag);
	if (ball_p[BP_THEME] == TH_A51)
		draw_area51(&v, now, true);
	// a miss's dust: a cloud that grows, rises and thins out over a second or so
	if (sim.dust_ms && now - sim.dust_ms < (sim.dust_kind ? 700u : 1500u)) {
		uint32_t t = now - sim.dust_ms;
		int32_t r = sim.dust_r_mm * (300 + (int32_t)t) / 900;
		int32_t up = sim.dust_r_mm * (int32_t)t / 1500;
		int px = px_x(&v, sim.dust_az), py = px_y(&v, sim.dust_el) - px_len(&v, (int32_t)((int64_t)up * 1000 /
			sim.dust_s));
		int pr = px_len(&v, (int32_t)((int64_t)r * 1000 / sim.dust_s));
		if (pr < 1)
			pr = 1;
		color_t base = sim.dust_kind == 1 ? col[C_RED] : sim.dust_kind == 2 ? col[C_SKIN] : sim.dust_kind == 3 ?
			col[C_WHITE] : col[C_DUST];
		color_t dc = sim.dust_kind ? base : gfx_mix(base, col[C_SKY], (unsigned)(t * 200u / 1500u));
		uint32_t hs = hash(sim.dust_ms);
		for (int k = 0; k < 5; k++) {
			int ox = (int)((int32_t)(hs >> (k * 5) & 31u) - 16) * pr / 16;
			int oy = (int)((int32_t)(hs >> (k * 3) & 15u) - 8) * pr / 16;
			gfx_ellipse(px + ox, py + oy, pr * 2 / 3, pr / 2 > 0 ? pr / 2 : 1, dc);
		}
	}
	if (snow)
		snowfall(cx, cy, R, now);
	if (night) {
		// the tube's grain: a scatter of light and dark specks, new each frame
		for (int k = 0; k < 600; k++) {
			uint32_t q = rnd();
			int gx = cx - R + (int)(q % (uint32_t)(2 * R)), gy = cy - R + (int)((q >> 10) % (uint32_t)(2 * R));
			gfx_pixel(gx, gy, (q >> 20 & 3u) == 0 ? col[C_WHITE] : col[C_SKY2]);
		}
	}
	// the reticle: true to its marks in the first focal plane at every power, in the second only at its own; lit
	// red at night (its illumination), black by day
	int32_t mq = (int32_t)((int64_t)v.kq * (int32_t)opt_unit_prad(ball_reticle()->unit) / 1000000);
	if (!(s->flags & OPT_FFP))
		mq = (int32_t)((int64_t)mq * s->cal10 / (mag > 0 ? mag : 10));
	reticle(cx, cy, R, mq, night ? col[C_RED] : col[C_BLACK]);
	if (s->flags & OPT_LRF)
		lrf_hud(cx, cy, R, v.kq, mag);
	if (s->flags & OPT_PEK)
		pek_hud(cx, cy, R);
	gfx_clip_off();
	// outside the tube: black, closing in as the eye comes off the scope in the recoil
	int Rv = R - (int)shrink;
	for (int y = cy - R; y <= cy + R; y++) {
		int dy = y - cy, half = Rv * Rv - dy * dy > 0 ? isqrt((int64_t)Rv * Rv - (int64_t)dy * dy) : -1;
		if (half < 0) {
			gfx_hline(cx - R - 1, y, 2 * R + 3, RGB565(0, 0, 0));
		} else {
			gfx_hline(cx - R - 1, y, R + 1 - half, RGB565(0, 0, 0));
			gfx_hline(cx + half + 1, y, R + 1 - half, RGB565(0, 0, 0));
		}
	}
	gfx_circle(cx, cy, Rv, gfx_mix(ui_col.bg, ui_col.fg, 50));

	// the target camera, the chronograph
	int iw = R * 7 / 10 > 76 ? 76 : R * 7 / 10, ih = iw * 85 / 100;
	if (sim.cam) {
		int ix = w - iw - 2, iy = top + 2;
		gfx_fill(ix, iy, iw, ih, col[C_FAR]);
		view_t c = { .cx = ix + iw / 2, .cy = iy + ih / 2, .d = ball_p[BP_RANGE] };
		uint8_t tg = (uint8_t)ball_p[BP_TARGET];
		int32_t span = tg == TG_DEER || tg == TG_BIGFOOT || tg == TG_REPTILE ? 2600 : tg == TG_IPSC || tg == TG_ALIEN ? 1300 :
			tg == TG_MAGPIE ? 700 : tg == TG_RABBIT ? 550 : 650;
		c.kq = (int32_t)((int64_t)iw * 65536 * c.d / ((int64_t)span * 1000));
		c.los = v.los;
		c.base = v.base;
		gfx_clip(ix, iy, iw, ih);
		target(&c, now);
		draw_pattern(&c, tg, now);
		gfx_clip_off();
		gfx_rect(ix, iy, iw, ih, ui_col.fg);
		if (tg == TG_RINGS)
			gfx_text(L->small, ix + 2, iy + ih - L->small->h, "25 mm", col[C_BLACK]);
	}
	if (ball_p[BP_CHRONO])
		chrono(2, top + 2, iw, ih);
	if (sim.wound.ms && now - sim.wound.ms < 4000u) {
		int pw = R + 20 > 120 ? 120 : R + 20;
		wound_panel(w - pw - 2, top + 2, pw, pw * 9 / 10, now);
	}

	// the turrets and the power ring
	int dw = (w - 2 * R / 3 - 16) / 2;
	if (dw > 74)
		dw = 74;
	if (s->flags & OPT_DOT) {
		const char *z = tr(TRX(BALL_DOT_ZERO, "50 m zero"));
		gfx_text(L->small, 4, panel_y + panel_h / 2 - L->small->h / 2, z,
			 ui_col.fg);
	} else {
		drum(4, panel_y, dw, panel_h - 2, sim.el_show, true);
		drum(w - dw - 4, panel_y, dw, panel_h - 2, sim.wd_show, false);
	}
	mag_ring(w / 2, panel_y + panel_h / 2 - 1, panel_h / 2 - 6, mag);
	ui_draw_bottom(&ui_st, s->flags & OPT_LRF ? tr(TRX(BALL_HINT_SCOPE_LRF, "OK fire  * range  # menu  2468 aim")) :
		       tr(TRX(BALL_HINT_SCOPE, "OK fire  * dial  # menu  2468 aim")));
}

static bool scope_key(const input_event_t *ev)
{
	bool press = ev->gesture == GESTURE_PRESS || ev->gesture == GESTURE_REPEAT;
	bool longp = ev->gesture == GESTURE_LONG;
	const opt_scope_t *s = ball_scope();
	int32_t click = s->click_m;
	int32_t el_max = (int32_t)(s->dial_t ? s->dial_t : s->elev_t / 2) * 100, wd_max = (int32_t)s->wind_t * 50;
	// the zero stop: so many clicks under zero (Theos and Nexus Gen 2: five), else the travel's end
	int32_t el_min = s->zero_stop >= 0 ? -(int32_t)s->zero_stop * click : -(int32_t)s->elev_t * 50;
	bool pek = s->turret == TU_PEK;
	if (ev->action == ACT_SELECT && ev->gesture == GESTURE_PRESS) {
		sim.fire = true;
		return true;
	}
	if ((s->flags & OPT_DOT) && (press || ev->gesture == GESTURE_PRESS) && (ev->action == ACT_NAV_UP ||
	    ev->action == ACT_NAV_DOWN || ev->action == ACT_NAV_LEFT || ev->action == ACT_NAV_RIGHT ||
	    ev->action == ACT_QUICK)) {
		ui_toast(tr(TRX(BALL_TOAST_DOT, "Red dot: 50 m zero, hold over")));
		return true;
	}
	if (press && (ev->action == ACT_NAV_UP || ev->action == ACT_NAV_DOWN)) {
		// PEK: no clicks, read to a tenth of a minute; held, it turns on faster
		int32_t st = pek && ev->gesture == GESTURE_REPEAT ? 5 * click : click;
		int32_t n = sim.el + (ev->action == ACT_NAV_UP ? st : -st);
		n = n > el_max ? el_max : n < el_min ? el_min : n;
		if (n == sim.el) {
			ui_toast(tr(TRX(BALL_TOAST_TURRET_STOP, "Turret at its stop")));
		} else {
			sim.el = n;
			if (!pek)
				ui_svc_beep(UI_BEEP_KEY);
		}
		ui_dirty();
		return true;
	}
	if (press && (ev->action == ACT_NAV_LEFT || ev->action == ACT_NAV_RIGHT)) {
		int32_t wc = pek ? 250 : click;	// the PH's windage clicks a quarter minute
		int32_t n = sim.wd + (ev->action == ACT_NAV_RIGHT ? wc : -wc);
		if (n > wd_max || n < -wd_max)
			ui_toast(tr(TRX(BALL_TOAST_TURRET_STOP, "Turret at its stop")));
		else
			sim.wd = n;
		ui_dirty();
		return true;
	}
	if (ev->action >= ACT_DIGIT_0 && ev->action <= ACT_DIGIT_9 && (ev->gesture == GESTURE_PRESS || longp)) {
		int dgt = ev->action - ACT_DIGIT_0;
		// the aim moves a few pixels a press whatever the power: a finer angle the higher it is
		uint32_t fov = opt_fov_cm(s, (uint16_t)ball_p[BP_MAG]);
		int32_t step = (int32_t)(fov * 10u * 3u / 190u) * (longp ? 5 : 1);	// about 3 pixels of the view
		switch (dgt) {
		case 2: sim.aim_y += step; break;
		case 8: sim.aim_y -= step; break;
		case 4: sim.aim_x -= step; break;
		case 6: sim.aim_x += step; break;
		case 5:
			sim.aim_x = sim.aim_y = 0;
			if (longp && (s->flags & OPT_LRF) && sim.lrf.state == LRF_OK) {
				// held: the lit point on the target
				int32_t at = lrf_light(sim.lrf.hold, ball_p[BP_MAG]);
				if (at >= 0)
					sim.aim_y = at;
			}
			break;
		case 1:
		case 3: {
			int32_t m = ball_p[BP_MAG];
			int32_t st = m < 40 ? 5 : 10;
			m = longp ? (dgt == 3 ? s->mag_hi10 : s->mag_lo10) : m + (dgt == 3 ? st : -st);
			ball_p[BP_MAG] = (int16_t)(m < s->mag_lo10 ? s->mag_lo10 : m > s->mag_hi10 ? s->mag_hi10 : m);
			break;
		}
		case 7:
			sim.cam = !sim.cam;
			break;
		case 9: {
			uint8_t tg = (uint8_t)ball_p[BP_TARGET];
			if (tg == TG_GONG || tg == TG_IPSC) {
				sim.spray_ms = ui_st.now_ms;
				ui_svc_beep(UI_BEEP_SPRAY);
			} else {
				sim.n = 0;
				sim.fallen = 0;
			}
			break;
		}
		case 0:
			sim.el = sim.wd = 0;
			ui_toast(tr(TRX(BALL_TOAST_TURRETS_ZERO, "Turrets at zero")));
			break;
		}
		ui_dirty();
		return true;
	}
	if (ev->action == ACT_QUICK && ev->gesture == GESTURE_PRESS && (s->flags & OPT_LRF)) {
		sim.lrf.due = true;	// the range button
		ui_dirty();
		return true;
	}
	if (ev->action == ACT_QUICK && ev->gesture == GESTURE_PRESS) {
		uint8_t was = (uint8_t)ball_p[BP_AUTODIAL];
		ball_p[BP_AUTODIAL] = 1;
		turrets_to_solution();
		ball_p[BP_AUTODIAL] = was;
		ui_toast(tr(TRX(BALL_TOAST_DIALED, "Dialed for the target")));
		ui_dirty();
		return true;
	}
	if (ev->action == ACT_CONTEXT && ev->gesture == GESTURE_PRESS) {
		ui_push(SCR_SCOPE_MENU, 0);
		return true;
	}
	return false;
}

const ui_scr_def_t ui_scope_screen = {
	.name = "scope", .flags = SF_OWN_QUICK, .prefix = TRX(BALL_TITLE_SCOPE_SIM, "Scope"),
	.hint = TRX(BALL_HINT_SCOPE, "OK fire  * dial  # menu  2468 aim"), .draw = scope_draw, .key = scope_key,
	.enter = scope_enter,
};

#endif
