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
#if CONFIG_BALLISTICS && CONFIG_BALLISTICS_SIM
#include <string.h>
#include "ui_nav.h"
#include "ui_ballistics.h"
#include "ballistics/ammo.h"
#include "ballistics/shot.h"
#include "ballistics/steel.h"
#include "ballistics/vehicle.h"
#include "navigate/nav_geo.h"
#include "gfx.h"

#define HITS_MAX	24
#define ST_PAINTED	0x80u	// a steel hit's mark under fresh paint (its splash gone)
#define EYE_MM		600		// the eye over the ground at the bench
#define EYE_STAND_MM	1600		// ... standing, a pistol held out at arm's length (its iron sights)
#define URAD_DEG	17453		// microradians a degree
#define PEK_ROWS	40		// the Veracity PH display's table
#define PAT_WOUNDS	40		// a shotgun's pellets in a live target, kept for the cutaway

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
	uint32_t muzzle_p;		// its momentum, g m/s (a pistol's flip)
	uint8_t n;			// hits on the target
	struct {
		int16_t x, y;		// mm
		uint8_t d;		// a hole's or a splash's size, mm (a splash: 2 mm a unit)
		uint8_t k;		// on steel: its mark (STEEL_*), the bullet's radius (mm, bits 2 to 6), ST_PAINTED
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
		uint8_t fly;		// its flyers, % (shot_flyers)
		uint32_t string_mm;	// the shot string's length there
		uint8_t wn;		// the pellets in a live target kept for the cutaway (PAT_WOUNDS at most)
		struct {
			int16_t x, y;	// where it went in, mm on the creature (its on_target frame)
			uint16_t pen;	// how deep it went, mm
			bool vital;	// it reached the lungs, the heart, the brain or the spine
		} w[PAT_WOUNDS];
	} pat;
	uint8_t dust_kind;		// the puff: 0 dust, 1 blood, 2 alien blood (green), 3 sparks off alien skin
	uint8_t tg_was;			// the target the hits are on (another: they go)
	struct {
		uint32_t ms;		// the hit (0: none on show)
		int16_t x, y;		// where, mm on the creature (its on_target frame)
		uint16_t pen, body;	// the bullet's path in it and the body's depth there, mm
		uint8_t bore10, exp10;	// the bullet's diameter (0.1 mm) and its expansion (x10)
		uint8_t tc;		// the temporary cavity's diameter, cm
		uint8_t flags;		// W_EXIT, W_PING
		uint8_t kept;		// what the bullet kept of its weight, %
		uint16_t neck;		// the narrow channel before it opened or turned, mm
		uint16_t organs;	// the organs the channel passed through (bits, the creature's table order)
	} wound;
	uint32_t paper_ms;		// a paper target's hit: its close-up on show (0: none)
	int16_t err_x, err_y;		// the shot's strike off the reticle's center on the target's plane, mm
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
	C_HIDE, C_HIDE2,	// the live target's own two colors (hides())
	C_SKIN, C_SKIN2, C_FRAME, C_GRIP,	// a pistol's sights: the hand and its creases, the frame and its lit top
	C_YELLOW,				// the wind flags' lower half
	C_LIZ,					// the reptilian aboard a vehicle: its wet green
	C_COUNT };
static color_t col[C_COUNT];

// The live targets with colors of their own in C_HIDE and C_HIDE2 (each frame keeps them a place in its 16)
static bool hides(uint8_t tg)
{
	return tg == TG_DEER || tg == TG_RABBIT || tg == TG_BIGFOOT || tg == TG_ALIEN || tg == TG_REPTILE ||
	       tg == TG_MALLARD || tg == TG_GOOSE || tg == TG_GEL || tg == TG_CAR;
}

static void colors(uint8_t theme, uint8_t dim, uint8_t tg)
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
	// each live target's own: the red stag's dark mane and legs and his cream rump; the rabbit's fur and its
	// shade; Bigfoot's hair and its shade; the green blood and the skin of the little green men; the reptilian's
	// wet green and paler belly; the mallard's green head and yellow bill; the goose's brown back and pale breast;
	// ordnance gelatin's pale amber and its cracks; the car's red paint and its dark glass
	static const uint32_t hide[TG_COUNT][2] = { [TG_DEER] = { 0x3d2a1e, 0xd9c7a0 },
		[TG_RABBIT] = { 0x826c5c, 0x5e4e43 }, [TG_BIGFOOT] = { 0x412918, 0x25170d },
		[TG_ALIEN] = { 0x4f8a3c, 0x6f9a72 }, [TG_REPTILE] = { 0x4f8a3c, 0x9bb35a },
		[TG_MALLARD] = { 0x1d5c34, 0xf0b030 }, [TG_GOOSE] = { 0x6b5d4c, 0xcdbfa6 },
		[TG_GEL] = { 0xe2b45a, 0x9c6a24 }, [TG_CAR] = { 0xa3222a, 0x22303a } };
	for (int k = 0; k < 2; k++)
		col[C_HIDE + k] = RGB565(hide[tg % TG_COUNT][k] >> 16, hide[tg % TG_COUNT][k] >> 8 & 0xFF,
					 hide[tg % TG_COUNT][k] & 0xFF);
	col[C_DUST] = theme == TH_SNOW ? RGB565(0xdd, 0xe5, 0xec) : theme != TH_ALPINE ? RGB565(0xd9, 0xc2, 0x96) :
		RGB565(0xa8, 0x93, 0x74);
	col[C_SKIN] = RGB565(0xd6, 0xa4, 0x84);
	col[C_SKIN2] = RGB565(0xb0, 0x7e, 0x62);
	col[C_FRAME] = RGB565(0x1c, 0x1c, 0x1e);	// black polymer, as a black frame looks in daylight
	col[C_GRIP] = RGB565(0x3c, 0x3e, 0x42);
	col[C_YELLOW] = RGB565(0xf2, 0xc4, 0x1f);
	col[C_LIZ] = RGB565(0x4f, 0x8a, 0x3c);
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

// The eye's height over the ground: at the bench behind a scope, standing behind a pistol's sights
static int32_t eye_mm(void)
{
	return ball_scope()->flags & OPT_IRON ? EYE_STAND_MM : EYE_MM;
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
	int prx = px_len(v, ux(v, rx));
	gfx_ellipse(px_x(v, ux(v, x)), px_y(v, ur(v, y)), prx < 0 ? -prx : prx, px_len(v, ur(v, ry)), c);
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
	return (int32_t)((int64_t)(h_mm - eye_mm()) * 1000 / s_m) - v->los;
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
	case TG_MALLARD: return 2500;	// flying over, held still
	case TG_GEL: return 900;	// on its stand
	case TG_CAR: return 725;	// half its height
	case TG_GOOSE: return 3000;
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

// --- Clouds: small and kilometers off, behind the ranges, drifting on the wind; each range its own sky ---

static void wind_at(int32_t s, int32_t *cross, int32_t *along);

#define CLOUD_SPAN	240000		// the band of sky they drift round in, urad (a quarter radian)

// Cloud i of the theme's sky, false past its last: its center (az, el over the horizon) and its half width and
// height, urad. Where a hash puts it, moved on by the crosswind (the wind aloft the same way, a cloud 8 km off: about
// a milliradian a second in a 5 m/s wind) and round again when it leaves the band
static bool cloud_get(uint8_t theme, unsigned i, uint32_t now, int32_t *az, int32_t *el, int32_t *hw, int32_t *hh)
{
	// fair-weather cumulus over the alpine range; a few high streaks of cirrus over the desert; a broken grey deck
	// under the snowfield's overcast; lenticular wave clouds standing over Nevada's ranges; at night a few banks
	// the stars go out behind
	static const uint8_t count[TH_COUNT] = { [TH_ALPINE] = 9, [TH_DESERT] = 5, [TH_NIGHT] = 4, [TH_SNOW] = 7,
		[TH_A51] = 3 };
	if (theme >= TH_COUNT || i >= count[theme])
		return false;
	uint32_t hs = hash(i * 2654435761u + theme * 40503u + 17u), h2 = hash(hs ^ 0x5bd1e995u);
	int32_t cross, along;
	wind_at(ball_p[BP_RANGE], &cross, &along);
	// spread along the band, each in its own stretch of it (a sky with none in view is rare)
	int64_t a = (int64_t)i * CLOUD_SPAN / count[theme] + (int64_t)(hs % (CLOUD_SPAN / count[theme])) +
		(int64_t)now * cross / 80;	// 0.1 m/s: 12.5 urad/s each
	*az = (int32_t)(((a % CLOUD_SPAN) + CLOUD_SPAN) % CLOUD_SPAN) - CLOUD_SPAN / 2;
	switch (theme) {
	case TH_ALPINE:	// cumulus humilis: 5 to 13 mrad across, half as tall
		*hw = 2500 + (int32_t)(h2 & 4095u);
		*hh = *hw * (40 + (int32_t)(h2 >> 12 & 15u)) / 100;
		*el = 8000 + (int32_t)(h2 >> 16 & 16383u) * 7 / 8;
		break;
	case TH_DESERT:	// cirrus: long thin streaks, high
		*hw = 6000 + (int32_t)(h2 & 8191u);
		*hh = 500;
		*el = 14000 + (int32_t)(h2 >> 16 & 32767u) * 3 / 4;
		break;
	case TH_SNOW:	// stratocumulus under the overcast: wide, flat, darker
		*hw = 10000 + (int32_t)(h2 & 16383u) * 3 / 4;
		*hh = 1500 + (int32_t)(h2 >> 14 & 1023u);
		*el = 6000 + (int32_t)(h2 >> 16 & 16383u);
		break;
	case TH_A51:	// lenticulars: smooth lenses stacked two or three high
		*hw = 6000 + (int32_t)(h2 & 8191u) * 5 / 8;
		*hh = 1400 + (int32_t)(h2 >> 13 & 1023u);
		*el = 12000 + (int32_t)(h2 >> 16 & 16383u);
		break;
	default:	// night: thin dark banks across the stars
		*hw = 12000 + (int32_t)(h2 & 16383u);
		*hh = 2000 + (int32_t)(h2 >> 14 & 2047u);
		*el = 14000 + (int32_t)(h2 >> 16 & 32767u) * 3 / 4;
		break;
	}
	return true;
}

// Behind a cloud: a star at az, el (over the horizon) that one hides
static bool in_cloud(uint8_t theme, uint32_t now, int32_t az, int32_t el)
{
	int32_t ca, ce, hw, hh;
	for (unsigned i = 0; cloud_get(theme, i, now, &ca, &ce, &hw, &hh); i++) {
		int64_t dx = (int64_t)(az - ca) * 1024 / hw, dy = (int64_t)(el - ce) * 1024 / hh;
		if (dx * dx + dy * dy < 1024 * 1024)
			return true;
	}
	return false;
}

// A puff: a disc of radius r at (x, y), its rows from the top down to the cloud's flat base by
static void puff(int x, int y, int r, int by, color_t c)
{
	for (int dy = -r; dy <= r && y + dy <= by; dy++) {
		int hw = isqrt((int64_t)r * r + r - (int64_t)dy * dy);	// r^2 + r: round at a few pixels too
		gfx_hline(x - hw, y + dy, 2 * hw + 1, c);
	}
}

// The theme's clouds over the view's columns x0 to x1, behind whatever is drawn after them (the ranges, the land)
static void clouds(const view_t *v, int x0, int x1, uint8_t theme, int32_t horizon)
{
	uint32_t now = ui_st.now_ms;
	int32_t az, el, hw, hh;
	for (unsigned i = 0; cloud_get(theme, i, now, &az, &el, &hw, &hh); i++) {
		int cx = px_x(v, az), cy = px_y(v, horizon + el), w = px_len(v, hw), h = px_len(v, hh);
		if (cx + w < x0 || cx - w > x1 || w < 1)
			continue;
		uint32_t hs = hash(i * 977u + theme * 131u + 5u);
		if (theme == TH_DESERT) {
			// mares' tails: two or three fibers, each lower and further on than the last, bowed, thicker in the
			// middle, broken here and there, its end hooked up
			int fibers = 2 + (int)(hs >> 11 & 1u), gap = h > 1 ? h : 1;
			for (int k = 0; k < fibers; k++) {
				int x0f = cx - w + k * w / 4 + (int)(hs >> (12 + 3 * k) & 7u) * w / 24;
				int x1f = cx + w - (fibers - 1 - k) * w / 5, y0 = cy + k * 3 * gap;
				uint32_t q = hash(hs + (uint32_t)k);
				for (int x = x0f; x < x1f; x++) {
					int t = (x - x0f) * 256 / (x1f - x0f > 0 ? x1f - x0f : 1);
					int y = y0 - t * (256 - t) * 2 / (65536 / (gap + 1)) - (t > 210 ? (t - 210) * (gap + 1) / 12 : 0);
					if ((q >> ((x - x0f) / 5 % 27) & 15u) == 0)
						continue;	// a break
					gfx_pixel(x, y, col[C_WHITE]);
					if (t > 60 && t < 180)
						gfx_pixel(x, y + 1, col[C_WHITE]);
				}
			}
			continue;
		}
		if (theme == TH_A51) {
			// lenses stacked two or three high, each a little shorter and set back on the one under it, lit on top
			// and gray beneath
			int n = 2 + (int)(hs & 1u), th = h > 2 ? h : 2;
			for (int k = 0; k < n; k++) {
				int lw = w * (100 - 22 * k) / 100, ly = cy - k * (th + th / 2 + 1);
				gfx_ellipse(cx + k * w / 10, ly + 1, lw, th, col[C_SKY2]);
				gfx_ellipse(cx + k * w / 10, ly - 1, lw * 9 / 10, th - 1, col[C_WHITE]);
			}
			continue;
		}
		if (theme == TH_NIGHT) {
			// a thin bank: two long low lenses of darker sky, the stars gone behind it (in_cloud)
			gfx_ellipse(cx, cy, w, h / 2 > 1 ? h / 2 : 1, col[C_SKY2]);
			gfx_ellipse(cx + w / 3, cy - h / 3, w * 2 / 3, h / 3 > 1 ? h / 3 : 1, col[C_SKY2]);
			continue;
		}
		// puffs along a flat base: the middle ones the tallest; cumulus white over a gray base, the deck and the
		// banks all their shade
		bool cumulus = theme == TH_ALPINE;
		int n = 3 + (int)(hs % 3u), by = cy + h / 2;
		for (int pass = 0; pass < (cumulus ? 2 : 1); pass++) {
			for (int k = 0; k < n; k++) {
				int px = cx - w + (2 * k + 1) * w / n + (int)(hs >> (k * 3) & 3u) - 1;
				int mid = 2 * k + 1 - n, r = h * (100 - mid * mid * 60 / (n * n)) / 100;
				r = r * (85 + (int)(hs >> (k * 5 + 8) & 15u)) / 100;
				if (r < 1)
					r = 1;
				if (w / n + 1 > r)
					r = w / n + 1;	// the puffs touch: one cloud, not a row of balls
				int py = by - r + (cumulus ? 0 : r / 2);
				if (pass == 0)	// the shade: gray under the alpine sky, the overcast's darker gray
					puff(px, py, r, by, col[cumulus ? C_MTN : C_SKY2]);
				else
					puff(px, py - (r / 3 > 1 ? r / 3 : 1), r, by - (h > 4 ? h / 4 : 1), col[C_WHITE]);
			}
		}
	}
}

static void draw_land(const view_t *v, int x0, int y0, int x1, int y1, uint8_t theme, int32_t incl_d)
{
	int32_t horizon = -v->los - (int32_t)((int64_t)eye_mm() * 1000 / (v->d * 40));	// far ground's edge
	int32_t crest = horizon;
	bool uphill = incl_d >= 2, downhill = incl_d <= -2;
	if (uphill)
		crest = g_el(v, 0, v->d + (v->d / 6 > 30 ? v->d / 6 : 30));	// the slope's top, just behind
	if (downhill)
		horizon = -incl_d * URAD_DEG;					// the valley's far side
	int sky_y = px_y(v, uphill ? crest : horizon), base_y = px_y(v, v->base);
	int sky_end = sky_y < y1 ? sky_y : y1;
	if (sky_end > y0) {
		gfx_fill(x0, y0, x1 - x0, sky_end - y0, col[C_SKY]);
		clouds(v, x0, x1, theme, horizon);
	}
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

// --- The wind flags: the NRA's range flag (rule 6.9.1), at distances along the range ---

// Its pattern: red over yellow, tapered from the hoist to three eighths of it at the fly, three times as long as the
// hoist is deep (48 in by 18 in by 12 ft); here at half that on a 3 m pole, so the scope shows it whole; mm
#define FLAG_POLE	3000
#define FLAG_LONG	1830
#define FLAG_HOIST	610
#define FLAG_FLY	230

// One flag s meters out, x_mm across (right +). It shows the wind there (its zone): up from hanging 4 degrees a mile
// an hour, the Marines' flag method (angle / 4 = mph), straight out from 22 mph (10 m/s); streaming downwind, seen
// side on in a crosswind and end on in a head or tail wind; its fly end fluttering. Calm, it droops off the pole
static void draw_flag(const view_t *v, int32_t s, int32_t x_mm, uint32_t now)
{
	int32_t cross, along;
	wind_at(s, &cross, &along);
	int32_t spd = isqrt((int64_t)cross * cross + (int64_t)along * along);	// 0.1 m/s
	int bx = px_x(v, g_az(x_mm, s)), by = px_y(v, g_el(v, 0, s)), ty = px_y(v, g_el(v, FLAG_POLE, s));
	int L = px_len(v, (int32_t)((int64_t)FLAG_LONG * 1000 / s)), H = px_len(v, (int32_t)((int64_t)FLAG_HOIST * 1000 /
		s)), F = px_len(v, (int32_t)((int64_t)FLAG_FLY * 1000 / s));
	if (bx + L < -10 || bx - L > gfx_width() + 10 || by < ty)
		return;
	gfx_line(bx, by, bx, ty, by - ty > 120 ? 2 : 1, col[C_STEEL]);
	if (H < 2) {
		gfx_pixel(bx, ty, col[C_RED]);
		return;
	}
	// its angle from hanging, a little off the pole in a calm; the fly end's flutter, quicker the stronger
	int32_t a = spd * 895 / 1000;			// 8.95 degrees a m/s
	a = a < 15 ? 15 : a > 90 ? 90 : a;		// limp, the cloth still holds it off the pole a little
	if (spd > 5)
		a += nav_sin_q14((int32_t)(now * (uint32_t)(spd / 10 + 2) / 4u % 360u)) * (spd > 60 ? 5 : 3) / 16384;
	// down the pole and across: the flag's length (u) and its depth (n), Q14, seen from behind the line (the part
	// of it that streams along the line foreshortened away)
	int32_t side = spd > 0 ? cross * 16384 / spd : 16384;
	int32_t ux = nav_sin_q14(a) * side / 16384, uy = nav_cos_q14(a);
	int32_t nx = -nav_cos_q14(a) * side / 16384, ny = nav_sin_q14(a);
	int tx = bx + (int)(L * ux / 16384), ty2 = ty + (int)(L * uy / 16384);		// the fly end's top
	int fx = tx + (int)(F * nx / 16384), fy = ty2 + (int)(F * ny / 16384);	// ... and its bottom
	int mx = (tx + fx) / 2, my = (ty2 + fy) / 2, mh = ty + H / 2;
	gfx_quad(bx, ty, tx, ty2, mx, my, bx, mh, col[C_RED]);
	gfx_quad(bx, mh, mx, my, fx, fy, bx, ty + H, col[C_YELLOW]);
	gfx_disc(bx, ty, H > 12 ? 2 : 1, col[C_WHITE]);	// the pole's cap
}

// The flags BP_FLAGS asks for, one side of the line of fire then the other (2 m out: clear of the bullet)
static void draw_flags(const view_t *v, uint32_t now)
{
	uint8_t f = (uint8_t)ball_p[BP_FLAGS];
	int32_t d = v->d;
	if (f == FL_OFF)
		return;
	if (f == FL_EVERY100) {
		for (int32_t s = 100, k = 0; s < d; s += 100, k++)
			draw_flag(v, s, k & 1 ? -2000 : 2000, now);
		return;
	}
	static const uint8_t pc[FL_COUNT][3] = { [FL_HALF] = { 50 }, [FL_NEAR] = { 25 }, [FL_FAR] = { 75 },
		[FL_THREE] = { 75, 50, 25 } };
	for (int k = 0; k < 3 && pc[f][k]; k++) {
		int32_t s = d * pc[f][k] / 100;
		draw_flag(v, s > 5 ? s : 5, k & 1 ? -2000 : 2000, now);	// the far one first: the near ones over it
	}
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

// The patrols: a Humvee now and then on each of three tracks across the lake bed (m out), never on a timetable.
// Each track's time runs in slots of HV_SLOT_MS (the tracks' slots staggered); a third of the slots have a pass in
// them, at a random time in the slot, either way, at 8 to 14 m/s, from out of sight 70 mrad one side to out of
// sight the other
#define HV_SLOT_MS	80000u
#define HV_DUST_MS	10000u		// how long its dust hangs in the air after it
#define HV_PUFF_MS	300u		// a puff of dust off the wheels this often
static const int16_t hv_lane[] = { 260, 620, 1450 };
#define HV_LANES	(sizeof hv_lane / sizeof hv_lane[0])

typedef struct {
	int32_t from, v;	// where it comes in (mm across) and its speed (mm/s, + right)
	uint32_t t0, dur;	// when it comes in and how long it takes across, ms
} hv_pass_t;

// The pass in track i's slot k, if there is one
static bool hv_pass(unsigned i, uint32_t k, hv_pass_t *p)
{
	uint32_t h = hash(k * 2654435761u ^ (uint32_t)(i + 1u) * 0x9e3779b9u), h2 = hash(h + 0x68e31da4u);
	if ((h & 0xFFu) >= 85u)
		return false;
	int32_t w = hv_lane[i] * 70 + 3000;	// the run: 70 mrad either side and the Humvee's length
	int32_t speed = 8000 + (int32_t)((h >> 8) & 0xFFFu) * 6000 / 4096;
	p->dur = (uint32_t)(2 * w) * 1000u / (uint32_t)speed;
	uint32_t room = HV_SLOT_MS > p->dur ? HV_SLOT_MS - p->dur : 0u;
	p->t0 = k * HV_SLOT_MS + (uint32_t)((uint64_t)room * (h2 & 0xFFFFu) / 65536u) + (uint32_t)i * 27000u;
	bool right = (h2 >> 16) & 1u;
	p->v = right ? speed : -speed;
	p->from = right ? -w : w;
	return true;
}

// The pass on track i that is on now or whose dust still hangs (the slot's, else the slot before's)
static bool hv_now(unsigned i, uint32_t now, hv_pass_t *p)
{
	uint32_t t = now - (uint32_t)i * 27000u, k = t / HV_SLOT_MS;
	if (now < (uint32_t)i * 27000u)
		return false;
	for (int back = 0; back <= 1; back++) {
		if ((uint32_t)back > k)
			break;
		if (hv_pass(i, k - (uint32_t)back, p) && now >= p->t0 && now < p->t0 + p->dur + HV_DUST_MS)
			return true;
	}
	return false;
}

// Where it is across at t (mm); false once it has gone by
static bool hv_x_at(const hv_pass_t *p, uint32_t t, int32_t *x)
{
	if (t < p->t0 || t >= p->t0 + p->dur)
		return false;
	*x = p->from + (int32_t)((int64_t)p->v * (int32_t)(t - p->t0) / 1000);
	return true;
}

// A face of the Humvee's side between four of its points (mm: along it from its middle, forward positive, and up)
static void hv_quad(const view_t *v, int32_t s, int32_t x, int32_t dir, const int16_t q[8], color_t c)
{
	int px[4], py[4];
	for (int k = 0; k < 4; k++) {
		px[k] = px_x(v, g_az(x + dir * q[2 * k] * 10, s));
		py[k] = px_y(v, g_el(v, q[2 * k + 1] * 10, s));
	}
	gfx_quad(px[0], py[0], px[1], py[1], px[2], py[2], px[3], py[3], c);
}

// Its dust: a puff off the rear wheels every HV_PUFF_MS while it drives, each rising, spreading and drifting with the
// crosswind, a few clumps each, thinning out as it ages: sand fresh, the lake bed's pale gray, then the haze's
static void hv_dust(const view_t *v, unsigned i, const hv_pass_t *p, uint32_t now)
{
	int32_t s = hv_lane[i], cross, along;
	wind_at(s, &cross, &along);
	int32_t dir = p->v > 0 ? 1 : -1;
	uint32_t last = now < p->t0 + p->dur ? now : p->t0 + p->dur;
	for (uint32_t te = p->t0; te <= last; te += HV_PUFF_MS) {
		uint32_t age = now - te;
		if (age >= HV_DUST_MS)
			continue;
		int32_t x;
		if (!hv_x_at(p, te, &x))
			continue;
		x -= dir * 2100;	// behind the rear wheels
		int32_t a = (int32_t)age;
		int32_t cx = x + cross * 100 * a / 1000 + p->v * (a < 1000 ? a : 1000) / 5000;	// carried on, then the wind's
		int32_t cy = 400 + 420 * a / 1000;
		int32_t r = 450 + 380 * a / 1000;
		int n = 6 - (int)(5 * a / (int32_t)HV_DUST_MS);
		color_t c = age < HV_DUST_MS / 4u ? col[C_DUST] : age < HV_DUST_MS * 2u / 3u ? col[C_FAR] : col[C_SKY2];
		uint32_t h = hash(te ^ (uint32_t)i * 0x45d9f3bu);
		for (int j = 0; j < n; j++, h = hash(h)) {
			int32_t ox = ((int32_t)(h & 0xFFu) - 128) * r / 128, oy = ((int32_t)(h >> 8 & 0xFFu) - 128) * r / 320;
			int32_t cr = r * (2 + (int32_t)(h >> 16 & 3u)) / 10;
			int px = px_x(v, g_az(cx + ox, s)), py = px_y(v, g_el(v, cy + oy, s)), pr = px_len(v, g_az(cr, s));
			gfx_ellipse(px, py, pr > 0 ? pr : 1, pr * 2 / 3 > 0 ? pr * 2 / 3 : 1, c);
		}
	}
}

// An up-armored Humvee (an M1151 with the gunner's shield, desert tan) from the side, driving: 4.9 m long, the cab's
// roof at 1.83 m, 37 inch tires on a 3.3 m wheelbase, the long hood sloping to the grille, the raked windshield, two
// doors with small thick windows, the short cargo deck behind, the gunner's shield on the roof with the .50's barrel
// over the hood, two whip antennas at the back; lit tan above, shadowed tan below, the wheels turning
static void humvee(const view_t *v, unsigned i, const hv_pass_t *p, uint32_t now)
{
	int32_t x;
	if (!hv_x_at(p, now, &x))
		return;
	int32_t s = hv_lane[i], dir = p->v > 0 ? 1 : -1;
	color_t lit = col[C_TUFT], tan = col[C_PLANT], dark = col[C_MTN2], blk = col[C_BLACK];
	// cm along (+ forward) and up, corners in order round each face
	static const int16_t lower[8] = { -242, 45, 238, 45, 242, 95, -242, 95 };	// the body under the beltline
	static const int16_t hood[8] = { 30, 95, 242, 95, 238, 118, 30, 135 };		// the hood, down to the grille
	static const int16_t deck[8] = { -242, 95, -135, 95, -135, 128, -242, 125 };	// the cargo deck's side
	static const int16_t cab[8] = { -135, 128, 30, 135, 5, 183, -135, 183 };	// the cab, the windshield raked
	static const int16_t wind[8] = { 26, 139, 30, 135, 7, 180, 3, 180 };		// the windshield's edge
	static const int16_t win1[8] = { -40, 142, 18, 142, 2, 172, -40, 172 };		// the front door's window
	static const int16_t win2[8] = { -112, 142, -58, 142, -58, 172, -112, 172 };	// the back door's
	static const int16_t sh1[8] = { -60, 183, 22, 183, 22, 238, -60, 238 };		// the gunner's shield
	static const int16_t sh2[8] = { 22, 183, 34, 183, 34, 230, 22, 236 };		// its front plate, angled
	static const int16_t skirt[8] = { -242, 45, 242, 45, 240, 62, -242, 62 };	// the shadow under the body
	hv_quad(v, s, x, dir, lower, tan);
	hv_quad(v, s, x, dir, skirt, dark);
	hv_quad(v, s, x, dir, hood, lit);
	hv_quad(v, s, x, dir, deck, tan);
	hv_quad(v, s, x, dir, cab, lit);
	hv_quad(v, s, x, dir, wind, blk);
	hv_quad(v, s, x, dir, win1, blk);
	hv_quad(v, s, x, dir, win2, blk);
	hv_quad(v, s, x, dir, sh1, tan);
	hv_quad(v, s, x, dir, sh2, dark);
	// the doors' seams, the grille's slots, the .50's barrel over the hood, the antennas swaying
	int k1 = px_len(v, g_az(1000, s));	// pixels a meter there
	if (k1 >= 6) {
		static const int16_t seams[] = { -125, 30, -50 };
		for (unsigned j = 0; j < sizeof seams / sizeof seams[0]; j++) {
			int sx = px_x(v, g_az(x + dir * seams[j] * 10, s));
			gfx_vline(sx, px_y(v, g_el(v, 1780, s)), px_y(v, g_el(v, 500, s)) - px_y(v, g_el(v, 1780, s)), dark);
		}
		for (int g = 0; g < 4; g++) {
			int gy = px_y(v, g_el(v, 650 + g * 120, s)), gx0 = px_x(v, g_az(x + dir * 2300, s)), gx1 =
				px_x(v, g_az(x + dir * 2400, s));
			gfx_hline(gx0 < gx1 ? gx0 : gx1, gy, (gx1 > gx0 ? gx1 - gx0 : gx0 - gx1) + 1, dark);
		}
	}
	int b0x = px_x(v, g_az(x + dir * 300, s)), b1x = px_x(v, g_az(x + dir * 1350, s)), by = px_y(v, g_el(v, 2120, s));
	gfx_line(b0x, by, b1x, by, k1 >= 20 ? 2 : 1, blk);
	for (int a = 0; a < 2; a++) {
		int32_t ax = x - dir * (2150 + a * 150);
		int32_t sway = (int32_t)nav_sin_q14((int32_t)((now / 7u + (uint32_t)a * 90u) % 360u)) * 150 / 16384 - dir * 250;
		gfx_line(px_x(v, g_az(ax, s)), px_y(v, g_el(v, 1250, s)), px_x(v, g_az(ax + sway, s)),
			 px_y(v, g_el(v, 3300, s)), 1, dark);
	}
	// the wheels: the arch's shadow, the tire, the hub, a lug or two turning with the speed
	for (int k = -1; k <= 1; k += 2) {
		int32_t wx = x + k * 1650;
		int px = px_x(v, g_az(wx, s)), py = px_y(v, g_el(v, 470, s)), r = px_len(v, g_az(470, s));
		if (r < 1)
			r = 1;
		gfx_disc(px, py - r / 6, r + r / 6, dark);
		gfx_disc(px, py, r, blk);
		gfx_disc(px, py, r / 2, tan);
		if (r >= 4) {
			int32_t turn = (int32_t)((int64_t)(p->v > 0 ? p->v : -p->v) * (int32_t)(now - p->t0) / 470 * 180 / 3141 % 360);
			int32_t ang = dir > 0 ? -turn : turn;
			gfx_disc(px + r * 3 / 8 * nav_cos_q14(ang) / 16384, py + r * 3 / 8 * nav_sin_q14(ang) / 16384, r / 8 + 1,
				 dark);
			gfx_disc(px, py, r / 6 + 1, dark);
		}
	}
	// fresh dust churned up at the wheels
	uint32_t h = hash(now / 90u ^ (uint32_t)i);
	for (int k = -1; k <= 1; k += 2) {
		int px = px_x(v, g_az(x + k * 1650 - dir * 500, s)), py = px_y(v, g_el(v, 150, s)), r = px_len(v, g_az(350, s));
		gfx_ellipse(px + (int)(h & 3u) - 1, py, r + 1, r / 2 + 1, col[C_DUST]);
		h = hash(h);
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
	for (unsigned i = 0; i < HV_LANES; i++) {
		hv_pass_t p;
		if ((hv_lane[i] < v->d) == near && hv_now(i, now, &p)) {
			hv_dust(v, i, &p, now);
			humvee(v, i, &p, now);
		}
	}
}

// What the laser meets of it: a Humvee, the fence (the nearest), m; 0 none
static uint32_t lrf_area51(int32_t climb, uint32_t now)
{
	uint32_t best = 0;
	for (unsigned i = 0; i < HV_LANES; i++) {
		hv_pass_t p;
		int32_t x;
		if (!hv_now(i, now, &p) || !hv_x_at(&p, now, &x))
			continue;
		int32_t s = hv_lane[i], bx = (int32_t)((int64_t)sim.aim_x * s / 1000) - x;
		int32_t by = EYE_MM + (int32_t)((int64_t)climb * s / 1000), spot = s / 2;
		if (by >= -spot && by <= 2380 + spot && bx >= -2420 - spot && bx <= 2420 + spot && (best == 0 || (uint32_t)s < best))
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

// A hit flasher on the stand's left leg: its LED blinks HIT in Morse (.... .. -) twice after a hit (steel_flasher), a
// glow round it while lit, bright enough to see at any power
static void flasher(const view_t *v, int32_t x, int32_t y, uint32_t now)
{
	t_fill(v, x - 30, y - 25, x + 30, y + 25, col[C_BLACK]);
	bool on = sim.flash_ms != 0 && now >= sim.flash_ms && steel_flasher(now - sim.flash_ms);
	int px = px_x(v, ur(v, x)), py = px_y(v, ur(v, y));
	int r = px_len(v, ur(v, 12));
	if (r < 1)
		r = 1;
	if (on) {
		gfx_disc(px, py, r * 3 + 2, gfx_mix(col[C_RED], col[C_WHITE], 120));
		gfx_disc(px, py, r + 1, col[C_RED]);
		gfx_disc(px, py, r / 2, col[C_WHITE]);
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
			// the splash (none once painted over), then what the bullet did to the steel under it: a pit, a dent
			// with its rim, or a hole (the far side's dark through it) with its bright rim
			uint8_t k = sim.hit[i].k, mark = k & 3u;
			int32_t r_mm = sim.hit[i].d;	// half the splash, mm (stored as its radius)
			int r = px_len(v, ur(v, r_mm));
			if (!(k & ST_PAINTED)) {
				gfx_ellipse(px, py, (int)(((int64_t)r * cx_q) >> 16), r, col[C_STEEL]);
				if (r >= 3) {
					uint32_t hs = hash(i + 99u);
					for (int ray = 0; ray < 6; ray++) {
						int32_t a = ray * 60 + (int32_t)(hs >> (ray * 4) & 31u);
						int rl = r + (int)(hs >> (ray * 3) & 3u) * r / 3;
						gfx_line(px, py, px + rl * nav_cos_q14(a) / 16384, py + rl * nav_sin_q14(a) / 16384,
							 1, col[C_STEEL]);
					}
					if (mark == STEEL_PAINT)
						gfx_disc(px, py, r / 4 > 0 ? r / 4 : 1, gfx_mix(col[C_STEEL], col[C_BLACK], 128));
				}
			}
			int hr = px_len(v, ur(v, (int32_t)(k >> 2 & 0x1Fu))), cr = hr + (hr + 2) / 2;
			if (mark == STEEL_PIT) {
				gfx_disc(px, py, hr / 2 > 0 ? hr / 2 : 1, col[C_BLACK]);
			} else if (mark == STEEL_DENT) {
				gfx_disc(px, py, cr > 1 ? cr : 1, col[C_WHITE]);	// a polished crater, bare steel in it
				gfx_disc(px, py, hr > 0 ? hr : 1, col[C_STEEL]);
			} else if (mark == STEEL_HOLE) {
				gfx_disc(px, py, cr > 1 ? cr : 1, col[C_WHITE]);
				for (int a = 45; a < 360; a += 90)	// the torn lips round it
					gfx_line(px, py, px + (cr + 2) * nav_cos_q14(a) / 16384, py + (cr + 2) * nav_sin_q14(a) / 16384, 1,
						 col[C_WHITE]);
				gfx_disc(px, py, hr > 0 ? hr : 1, col[C_BLACK]);
			}
		} else {
			// in the rings' black the backing shows light through the hole
			int r = px_len(v, ur(v, sim.hit[i].d / 2));
			bool black = ball_p[BP_TARGET] == TG_RINGS && x * x + y * y <= 50 * 50;
			gfx_disc(px, py, r, col[black ? C_WHITE : C_BLACK]);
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

// --- Shapes: a figure as a list of ellipses, quads, triangles and thick lines on the target's plane (mm from its
// center, y up), drawn in order and hit where its solid parts are ---
enum { SH_ELL, SH_QUAD, SH_TRI, SH_LINE };
#define SH_MIRROR	0x10u	// in k: and again mirrored across the middle (a figure seen from the front)
#define SH_FIXED	0x20u	// in k: stays where it is when the figure falls (a bird's perch)
#define SH_SOFT		0x80u	// in c: drawn, not hit (antlers: a bullet goes by them)
typedef struct {
	uint8_t k, c;	// SH_*, | SH_MIRROR; C_*, | SH_SOFT
	int16_t p[8];	// ELL x y rx ry; QUAD 4 corners in order; TRI 3; LINE x0 y0 x1 y1 width
} shape_t;
#define E_(c, x, y, rx, ry)		{ SH_ELL, c, { x, y, rx, ry } }
#define Q_(c, ...)			{ SH_QUAD, c, { __VA_ARGS__ } }
#define T_(c, ...)			{ SH_TRI, c, { __VA_ARGS__ } }
#define L_(c, x0, y0, x1, y1, w)	{ SH_LINE, c, { x0, y0, x1, y1, w } }
#define E_M(c, x, y, rx, ry)		{ SH_ELL | SH_MIRROR, c, { x, y, rx, ry } }
#define Q_M(c, ...)			{ SH_QUAD | SH_MIRROR, c, { __VA_ARGS__ } }
#define T_M(c, ...)			{ SH_TRI | SH_MIRROR, c, { __VA_ARGS__ } }
#define L_M(c, x0, y0, x1, y1, w)	{ SH_LINE | SH_MIRROR, c, { x0, y0, x1, y1, w } }
#define Q_F(c, ...)			{ SH_QUAD | SH_FIXED, c, { __VA_ARGS__ } }

// What a hit in an organ does: muscle and bone wound; a paunch or liver hit kills slowly; a bird's broken wing brings
// it down alive; the lungs kill within a minute or so, the heart and the big arteries in seconds; the brain or the
// spine at once
enum { OK_MEAT, OK_GUT, OK_LIVER, OK_WING, OK_LUNGS, OK_HEART, OK_CNS };
typedef struct {
	tr_id_t name;
	int16_t x, y, rx, ry, d0, d1;	// an ellipse on the figure (mm) and the depth along a shot's path it spans
	uint8_t c;			// C_*, | OC_LINE
	uint8_t kind;			// OK_*: the lungs and past are the vitals
} organ_t;
#define OC_LINE	0x80u	// in c: the cutaway draws it with the figure's insides (a vessel, the neck's spine), not as its ellipse

// A live target from one side: its figure, what the cutaway shows inside it, its organs, its depth along a shot
// (mm) and the cutaway's window (its center and width, mm)
enum { V_SIDE, V_FRONT, V_REAR, V_COUNT };
typedef struct {
	const shape_t *fig, *in;
	const organ_t *o;
	uint8_t fig_n, in_n, n;
	uint16_t body;
	int16_t cx, cy, span;
} cview_t;
static const cview_t *cv(uint8_t tg);

static void t_tri(const view_t *v, int32_t x0, int32_t y0, int32_t x1, int32_t y1, int32_t x2, int32_t y2, color_t c)
{
	gfx_tri(px_x(v, ux(v, x0)), px_y(v, ur(v, y0)), px_x(v, ux(v, x1)), px_y(v, ur(v, y1)), px_x(v, ux(v, x2)),
		px_y(v, ur(v, y2)), c);
}

// Drawn with its height above the ground g squeezed to q (Q16) as it goes over; a bird (drop) falls instead, whole
// Every shape in this color instead of its own (C_*; -1 its own): the cutaway's far side
static int8_t shape_ink = -1;

// A car settling onto its flat tires: each end down d0 at x0 to d1 at x1 (mm across the figure, a straight line
// between), the body rigid above its tires' tops (650 mm) and the tires squashed under it; none while x0 == x1
static struct { int32_t x0, x1, d0, d1; } tilt;

// A height on a figure squeezed by q about the ground g, and let down by the tilt at x
static int32_t tilt_y(int32_t x, int32_t y, int32_t g, int32_t q)
{
	int32_t h = (int32_t)(((int64_t)(y - g) * q) >> 16);
	if (tilt.x1 != tilt.x0) {
		int32_t d = tilt.d0 + (int32_t)((int64_t)(tilt.d1 - tilt.d0) * (x - tilt.x0) / (tilt.x1 - tilt.x0));
		h = h > 650 ? h - d : h - h * d / 650;
	}
	return g + h;
}

static void shapes_as(const view_t *v, const shape_t *sh, unsigned n, int32_t g, int32_t q, bool drop)
{
#define FY(x, y) (k_fixed ? (y) : drop ? (y) + (int32_t)(((int64_t)g * (65536 - q)) >> 16) : tilt_y(x, y, g, q))
	for (unsigned i = 0; i < n; i++) {
		const int16_t *p = sh[i].p;
		color_t c = col[shape_ink >= 0 ? (uint8_t)shape_ink : sh[i].c & 0x7Fu];
		bool k_fixed = (sh[i].k & SH_FIXED) != 0;
		for (int m = 1; m >= -1; m -= 2) {
			switch (sh[i].k & 0x0Fu) {
			case SH_ELL: {
				int32_t cy = FY(m * p[0], p[1]);
				t_ell(v, m * p[0], cy, p[2], k_fixed || drop ? p[3] : FY(m * p[0], p[1] + p[3]) - cy, c);
				break;
			}
			case SH_QUAD: {
				int16_t a[8];
				for (int k = 0; k < 8; k += 2) {
					a[k] = (int16_t)(m * p[k]);
					a[k + 1] = (int16_t)FY(m * p[k], p[k + 1]);
				}
				t_quad(v, a, c);
				break;
			}
			case SH_TRI:
				t_tri(v, m * p[0], FY(m * p[0], p[1]), m * p[2], FY(m * p[2], p[3]), m * p[4], FY(m * p[4], p[5]),
				      c);
				break;
			default:
				t_line(v, m * p[0], FY(m * p[0], p[1]), m * p[2], FY(m * p[2], p[3]), p[4], c);
				break;
			}
			if (!(sh[i].k & SH_MIRROR))
				break;
		}
	}
#undef FY
}

static void shapes(const view_t *v, const shape_t *sh, unsigned n, int32_t g, int32_t q)
{
	shapes_as(v, sh, n, g, q, false);
}

// On a shape's solid part
static bool shape_hit(const shape_t *sh, int32_t x, int32_t y)
{
	const int16_t *p = sh->p;
	uint8_t k = sh->k & 0x0Fu;
	if (k == SH_ELL) {
		int64_t dx = x - p[0], dy = y - p[1], rx = p[2], ry = p[3];
		return dx * dx * ry * ry + dy * dy * rx * rx <= rx * rx * ry * ry;
	}
	if (k == SH_LINE) {
		int64_t ax = p[2] - p[0], ay = p[3] - p[1], bx = x - p[0], by = y - p[1], l2 = ax * ax + ay * ay;
		int64_t t = l2 ? (ax * bx + ay * by) * 1024 / l2 : 0;
		t = t < 0 ? 0 : t > 1024 ? 1024 : t;
		int64_t dx = bx - ax * t / 1024, dy = by - ay * t / 1024;
		return dx * dx + dy * dy <= (int64_t)p[4] * p[4] / 4;
	}
	int m = k == SH_QUAD ? 4 : 3, pos = 0, neg = 0;	// convex: on the same side of every edge
	for (int i = 0; i < m; i++) {
		int j = (i + 1) % m;
		int64_t cr = (int64_t)(p[2 * j] - p[2 * i]) * (y - p[2 * i + 1]) -
			(int64_t)(p[2 * j + 1] - p[2 * i + 1]) * (x - p[2 * i]);
		pos += cr > 0;
		neg += cr < 0;
	}
	return pos == 0 || neg == 0;
}

static bool shapes_hit(const shape_t *sh, unsigned n, int32_t x, int32_t y)
{
	for (unsigned i = 0; i < n; i++) {
		if (sh[i].c & SH_SOFT)
			continue;
		if (shape_hit(&sh[i], x, y) || ((sh[i].k & SH_MIRROR) && shape_hit(&sh[i], -x, y)))
			return true;
	}
	return false;
}

// The animals: a red stag, a magpie on a fence post, a sitting rabbit; one hit in the vitals and it goes over
// Down now (a hit through the heart or the lungs takes it a few seconds to go over)
static bool down(uint32_t now)
{
	return sim.fallen && (int32_t)(now - sim.fall_ms) >= 0;
}

// It goes over ms after now (sooner than it would already)
static void fall_after(uint32_t now, int32_t ms)
{
	uint32_t when = now + (uint32_t)(ms > 0 ? ms : 0);
	if (ms < 0)
		return;
	if (!sim.fallen || (int32_t)(when - sim.fall_ms) < 0) {
		sim.fallen = 1;
		sim.fall_ms = when;
	}
}

static int32_t fall_q(uint32_t now)
{
	if (!down(now))
		return 65536;
	uint32_t t = now - sim.fall_ms;
	if (t >= 400u)
		return 6000;
	return 65536 - (int32_t)((int64_t)(65536 - 6000) * t * t / 160000);
}

// A red stag in his prime, broadside, head up: 1.26 m at the withers, 2.1 m from his nose to his tail, a royal's
// twelve points (brow, bez and trez tines, a crown of three a side), the dark mane of the roar on his neck, the
// cream patch on his rump. The far legs and antler in shade
#define D_ C_HIDE
#define P_ C_HIDE2
#define S_ SH_SOFT
static const shape_t stag_side[] = {
	// the far antler, a little behind the near one, and the far ear
	L_(D_ | S_, 845, 745, 790, 930, 44), L_(D_ | S_, 790, 930, 730, 1140, 38), L_(D_ | S_, 730, 1140, 680, 1350, 32),
	L_(D_ | S_, 680, 1350, 675, 1470, 28), L_(D_ | S_, 840, 790, 950, 860, 26), L_(D_ | S_, 950, 860, 1055, 910, 20),
	L_(D_ | S_, 825, 860, 930, 935, 22), L_(D_ | S_, 930, 935, 1010, 980, 17), L_(D_ | S_, 750, 1070, 850, 1150, 20),
	L_(D_ | S_, 850, 1150, 900, 1200, 15), L_(D_ | S_, 675, 1470, 740, 1600, 20), L_(D_ | S_, 675, 1470, 680, 1630, 18),
	L_(D_ | S_, 675, 1470, 610, 1600, 18),
	T_(D_, 875, 700, 925, 712, 770, 830),
	// the far legs: the foreleg a step ahead, the hind leg under him
	Q_(D_, 460, -250, 590, -250, 560, -650, 505, -650), E_(D_, 533, -670, 35, 35),
	Q_(D_, 508, -680, 558, -680, 552, -900, 518, -900), E_(D_, 537, -905, 30, 28),
	Q_(D_, 515, -905, 560, -905, 585, -965, 545, -970), Q_(C_BLACK, 535, -960, 590, -960, 610, -1000, 530, -1000),
	Q_(D_, -320, -260, -690, 0, -595, -500, -500, -480), E_(D_, -555, -505, 50, 40),
	Q_(D_, -580, -520, -520, -520, -490, -900, -530, -900), E_(D_, -508, -905, 30, 28),
	Q_(D_, -530, -905, -487, -905, -465, -965, -505, -970), Q_(C_BLACK, -515, -960, -460, -960, -445, -1000, -525, -1000),
	// the body: the barrel, the deep chest and shoulders, the haunch; the neck
	E_(C_WOOD, -60, -40, 560, 270), E_(C_WOOD, 420, -30, 240, 320), E_(C_WOOD, -560, 40, 250, 215),
	Q_(C_WOOD, 300, 250, 900, 700, 985, 470, 640, -60),
	// the near legs: forearm, knee, cannon, fetlock, pastern, hoof; thigh, hock, cannon...
	Q_(C_WOOD, 370, -250, 500, -250, 470, -650, 415, -650), E_(C_WOOD, 443, -670, 35, 35),
	Q_(C_WOOD, 418, -680, 468, -680, 462, -900, 428, -900), E_(C_WOOD, 447, -905, 30, 28),
	Q_(C_WOOD, 425, -905, 470, -905, 495, -965, 455, -970), Q_(C_BLACK, 445, -960, 500, -960, 520, -1000, 440, -1000),
	Q_(C_WOOD, -430, -260, -800, 0, -705, -500, -610, -480), E_(C_WOOD, -665, -505, 50, 40), E_(C_WOOD, -712, -495, 24, 30),
	Q_(C_WOOD, -690, -520, -630, -520, -600, -900, -640, -900), E_(C_WOOD, -618, -905, 30, 28),
	Q_(C_WOOD, -640, -905, -597, -905, -575, -965, -615, -970),
	Q_(C_BLACK, -625, -960, -570, -960, -555, -1000, -635, -1000),
	// the rump patch and the short tail
	E_(P_, -748, 60, 45, 140), T_(P_, -760, 200, -808, 180, -818, 90),
	// the mane: dark and shaggy down the throat
	Q_(D_, 600, 20, 935, 515, 1005, 455, 655, -105), T_(D_, 686, -55, 729, 13, 707, -131),
	T_(D_, 756, 57, 799, 125, 777, -19), T_(D_, 826, 169, 869, 237, 847, 93), T_(D_, 896, 281, 939, 349, 917, 205),
	// the head: the skull, the long face, the muzzle, the nose, the mouth, the eye and the gland before it, the ear
	E_(C_WOOD, 985, 615, 115, 95), Q_(C_WOOD, 1010, 705, 1295, 540, 1300, 455, 990, 510), E_(C_WOOD, 1285, 497, 42, 45),
	E_(C_BLACK, 1318, 505, 16, 20), L_(D_, 1295, 462, 1235, 470, 10), E_(C_BLACK, 1065, 628, 17, 13),
	L_(D_, 1088, 612, 1135, 588, 14), T_(C_WOOD, 905, 690, 975, 705, 815, 835), T_(P_, 922, 702, 955, 708, 850, 812),
	// the near antler: the beam up and back; the brow, bez and trez tines forward, the crown; ivory tips
	E_(D_ | S_, 955, 722, 36, 22), L_(D_ | S_, 955, 715, 900, 900, 48), L_(D_ | S_, 900, 900, 840, 1110, 42),
	L_(D_ | S_, 840, 1110, 790, 1320, 36), L_(D_ | S_, 790, 1320, 785, 1440, 32),
	L_(D_ | S_, 950, 760, 1060, 830, 30), L_(D_ | S_, 1060, 830, 1160, 880, 24), L_(P_ | S_, 1160, 880, 1205, 893, 18),
	L_(D_ | S_, 935, 830, 1040, 905, 26), L_(D_ | S_, 1040, 905, 1120, 950, 20), L_(P_ | S_, 1120, 950, 1155, 966, 15),
	L_(D_ | S_, 860, 1040, 960, 1120, 24), L_(D_ | S_, 960, 1120, 1010, 1170, 18), L_(P_ | S_, 1010, 1170, 1035, 1197, 14),
	L_(D_ | S_, 785, 1440, 850, 1570, 24), L_(P_ | S_, 850, 1570, 868, 1612, 18),
	L_(D_ | S_, 785, 1440, 790, 1600, 22), L_(P_ | S_, 790, 1600, 792, 1648, 16),
	L_(D_ | S_, 785, 1440, 722, 1570, 22), L_(P_ | S_, 722, 1570, 706, 1610, 16),
};
// Inside him for the cutaway: the diaphragm behind the lungs, the windpipe and the carotid up the neck, the aorta up
// from the heart and back under the spine, the neck's spine up to the skull, the heart's point, the shoulder blade and
// the upper arm over the chest
static const shape_t stag_side_in[] = {
	L_(C_STEEL, -20, 150, 170, -60, 14), L_(C_STEEL, 170, -60, 230, -330, 14),
	L_(C_STEEL, 560, 80, 950, 500, 26), L_(C_RED, 600, 0, 970, 450, 22),
	L_(C_RED, 400, -160, 360, 40, 34), L_(C_RED, 360, 40, 280, 115, 30), L_(C_RED, 280, 115, -460, 120, 26),
	L_(C_WHITE, 450, 175, 540, 165, 44), L_(C_WHITE, 540, 165, 650, 265, 44), L_(C_WHITE, 650, 265, 760, 400, 40),
	L_(C_WHITE, 760, 400, 860, 530, 38), L_(C_WHITE, 860, 530, 940, 620, 34),
	T_(C_RED, 330, -230, 450, -230, 370, -310),
	L_(C_WHITE, 330, 250, 430, 262, 14), L_(C_WHITE, 430, 262, 572, -62, 14), L_(C_WHITE, 330, 250, 545, -82, 14),
	L_(C_WHITE, 560, -70, 432, -252, 30),
};

// Head on: the chest and both forelegs, the hind legs behind them, the neck thick with the mane down the throat, the
// face toward us with the ears out, the antlers spread wide (90 cm across the crowns)
static const shape_t stag_front[] = {
	Q_M(D_, 120, -280, 225, -280, 195, -690, 150, -690), Q_M(D_, 152, -690, 192, -690, 188, -950, 156, -950),
	Q_M(C_BLACK, 145, -950, 200, -950, 205, -1000, 140, -1000), E_(C_WOOD, 0, -40, 300, 255),
	E_M(C_WOOD, 165, 40, 125, 245), E_(C_WOOD, 0, -95, 215, 260), Q_M(C_WOOD, 50, -240, 178, -240, 136, -665, 86, -665),
	E_M(C_WOOD, 111, -678, 31, 30), Q_M(C_WOOD, 89, -688, 133, -688, 129, -900, 93, -900),
	E_M(C_WOOD, 111, -905, 27, 26), Q_M(C_WOOD, 92, -905, 130, -905, 140, -955, 82, -955),
	Q_M(C_BLACK, 76, -950, 146, -950, 152, -1000, 70, -1000), L_M(D_, 111, -955, 111, -1000, 8),
	Q_(C_WOOD, -225, 130, 225, 130, 150, 600, -150, 600), Q_(D_, -95, 470, 95, 470, 150, 60, -150, 60),
	E_(D_, 0, 470, 95, 40), T_M(D_, 20, 70, 100, 70, 62, -50), T_M(D_, 85, 70, 160, 75, 128, -20),
	T_(D_, -40, 70, 40, 70, 0, -70), T_M(D_, 60, 200, 150, 160, 120, 90),
	Q_M(C_WOOD, 100, 712, 128, 652, 290, 720, 250, 792), Q_M(P_, 118, 700, 132, 668, 272, 722, 242, 772),
	E_(C_WOOD, 0, 650, 125, 105), Q_(C_WOOD, -108, 640, 108, 640, 66, 450, -66, 450), E_(C_WOOD, 0, 450, 72, 52),
	E_(C_BLACK, 0, 458, 44, 24), L_(D_, -40, 405, 40, 405, 10), E_M(C_BLACK, 104, 645, 17, 15),
	L_M(D_, 86, 615, 72, 572, 12), E_M(D_ | S_, 62, 738, 32, 21), L_M(D_ | S_, 62, 740, 170, 945, 46),
	L_M(D_ | S_, 170, 945, 292, 1172, 40), L_M(D_ | S_, 292, 1172, 362, 1382, 34),
	L_M(D_ | S_, 362, 1382, 352, 1492, 30), L_M(D_ | S_, 80, 780, 152, 832, 28), L_M(P_ | S_, 152, 832, 175, 850, 20),
	L_M(D_ | S_, 108, 852, 178, 898, 24), L_M(P_ | S_, 178, 898, 198, 912, 17), L_M(D_ | S_, 252, 1092, 312, 1142, 22),
	L_M(P_ | S_, 312, 1142, 330, 1162, 16), L_M(D_ | S_, 355, 1440, 440, 1580, 22),
	L_M(P_ | S_, 440, 1580, 458, 1615, 16), L_M(D_ | S_, 355, 1440, 370, 1622, 20),
	L_M(P_ | S_, 370, 1622, 372, 1662, 15), L_M(D_ | S_, 355, 1440, 280, 1580, 20),
	L_M(P_ | S_, 280, 1580, 262, 1612, 15),
};

// Going away: the haunches and the cream rump patch, the hocks toward us, the forelegs between, the back of the neck
// and the head under the antlers
static const shape_t stag_rear[] = {
	L_M(D_ | S_, 62, 740, 170, 945, 46), L_M(D_ | S_, 170, 945, 292, 1172, 40), L_M(D_ | S_, 292, 1172, 362, 1382, 34),
	L_M(D_ | S_, 362, 1382, 352, 1492, 30), L_M(D_ | S_, 80, 780, 152, 832, 28), L_M(P_ | S_, 152, 832, 175, 850, 20),
	L_M(D_ | S_, 108, 852, 178, 898, 24), L_M(P_ | S_, 178, 898, 198, 912, 17), L_M(D_ | S_, 252, 1092, 312, 1142, 22),
	L_M(P_ | S_, 312, 1142, 330, 1162, 16), L_M(D_ | S_, 355, 1440, 440, 1580, 22),
	L_M(P_ | S_, 440, 1580, 458, 1615, 16), L_M(D_ | S_, 355, 1440, 370, 1622, 20),
	L_M(P_ | S_, 370, 1622, 372, 1662, 15), L_M(D_ | S_, 355, 1440, 280, 1580, 20),
	L_M(P_ | S_, 280, 1580, 262, 1612, 15), Q_M(C_WOOD, 100, 712, 128, 652, 290, 720, 250, 792),
	Q_(C_WOOD, -210, 150, 210, 150, 140, 640, -140, 640), E_(C_WOOD, 0, 650, 122, 100),
	Q_M(D_, 60, -260, 160, -260, 130, -690, 90, -690), Q_M(D_, 92, -690, 128, -690, 125, -950, 95, -950),
	Q_M(C_BLACK, 85, -950, 135, -950, 140, -1000, 80, -1000), E_(C_WOOD, 0, -40, 300, 255),
	E_M(C_WOOD, 140, 10, 175, 250), E_(P_, 0, 70, 120, 175), L_(D_, 0, 225, 0, 175, 16),
	Q_M(C_WOOD, 40, -150, 290, -150, 210, -500, 120, -500), E_M(C_WOOD, 165, -515, 52, 40),
	E_M(C_WOOD, 165, -495, 30, 30), Q_M(C_WOOD, 140, -530, 192, -530, 186, -905, 146, -905),
	E_M(C_WOOD, 166, -910, 26, 25), Q_M(C_BLACK, 136, -950, 196, -950, 202, -1000, 130, -1000),
	Q_M(C_WOOD, 146, -910, 186, -910, 194, -955, 140, -955), L_M(D_, 166, -955, 166, -1000, 8),
};
#define N_(a) (uint8_t)(sizeof a / sizeof a[0])

// A European rabbit hunched, head right: 38 cm long, 9 cm ears laid back with black rims; grey-brown agouti, a white
// chin and belly and the white scut
static const shape_t rabbit_side[] = {
	Q_(C_HIDE2, 70, 100, 98, 110, 40, 200, 22, 192), E_(C_BLACK, 31, 197, 9, 6), E_(C_HIDE, -55, -5, 112, 105),
	E_(C_HIDE, 20, 10, 118, 82), E_(C_HIDE, 82, -20, 70, 72), E_(C_HIDE, -20, -95, 80, 16),
	L_(C_HIDE, 100, -60, 108, -102, 18), E_(C_HIDE, 116, -104, 15, 7), L_(C_HIDE, 75, -65, 80, -102, 16),
	E_(C_HIDE, 88, -104, 14, 6), E_(C_WHITE, 92, -60, 30, 14), E_(C_WHITE, -168, 10, 26, 30),
	E_(C_HIDE2, -160, 30, 16, 12), E_(C_HIDE, 138, 58, 58, 50), E_(C_HIDE, 188, 40, 30, 28),
	E_(C_WHITE, 180, 16, 14, 7), Q_(C_HIDE, 100, 98, 130, 108, 62, 205, 42, 198), E_(C_HIDE, 52, 201, 14, 10),
	L_(C_HIDE2, 105, 115, 62, 188, 7), E_(C_BLACK, 46, 205, 7, 5), E_(C_BLACK, 150, 72, 12, 12),
	E_(C_WHITE, 154, 76, 3, 3), E_(C_HIDE2, 214, 46, 7, 6), L_(C_HIDE2, 210, 28, 196, 24, 4),
};
static const shape_t rabbit_front[] = {
	Q_M(C_HIDE, 22, 98, 52, 102, 72, 200, 46, 204), E_M(C_BLACK, 60, 205, 10, 5), L_M(C_HIDE2, 40, 115, 56, 192, 8),
	E_(C_HIDE, 0, -15, 108, 95), E_M(C_HIDE, 58, -98, 32, 13), L_M(C_HIDE, 28, -60, 26, -100, 18),
	E_M(C_HIDE, 26, -104, 14, 7), E_(C_WHITE, 0, -40, 34, 30), E_(C_HIDE, 0, 55, 54, 50), E_(C_HIDE, 0, 26, 32, 26),
	E_(C_WHITE, 0, 12, 18, 10), E_M(C_BLACK, 44, 66, 10, 12), E_(C_HIDE2, 0, 40, 7, 5), L_(C_HIDE2, 0, 34, 0, 24, 4),
};
static const shape_t rabbit_rear[] = {
	Q_M(C_HIDE, 22, 98, 52, 102, 72, 200, 46, 204), E_M(C_BLACK, 60, 205, 10, 5), E_(C_HIDE, 0, 55, 50, 46),
	E_(C_HIDE, 0, -15, 112, 95), E_M(C_HIDE, 62, -98, 42, 14), E_(C_WHITE, 0, -25, 32, 36), E_(C_HIDE2, 0, 4, 24, 8),
};

// An Australian magpie on a fence post, head right: 40 cm bill to tail; black, the white nape, the white shoulder
// patch on the wing, the white base of the tail, a blue-white bill tipped black, red-brown eyes
static const shape_t magpie_side[] = {
	Q_F(C_WOOD | S_, -45, -1300, 45, -1300, 45, -120, -45, -120), L_(C_BLACK, -12, -55, -18, -118, 9),
	L_(C_BLACK, 14, -55, 10, -118, 9), L_(C_BLACK, -30, -118, 8, -118, 7), L_(C_BLACK, -6, -118, 32, -118, 7),
	Q_(C_BLACK, -120, -30, -130, -10, -238, -58, -232, -84), Q_(C_WHITE, -55, -2, -75, 22, -130, -10, -120, -30),
	E_(C_BLACK, 0, -10, 96, 60), E_(C_BLACK, -25, 8, 88, 40), Q_(C_WHITE, 50, 28, 5, 42, -62, 12, -8, -2),
	E_(C_WHITE, 38, 52, 34, 30), E_(C_BLACK, 78, 60, 40, 36), Q_(C_STEEL, 108, 68, 112, 48, 168, 54, 168, 58),
	T_(C_BLACK, 152, 52, 170, 55, 152, 61), E_(C_WOOD, 92, 68, 7, 7),
};
static const shape_t magpie_front[] = {
	Q_F(C_WOOD | S_, -45, -1300, 45, -1300, 45, -120, -45, -120), L_M(C_BLACK, 18, -55, 18, -118, 9),
	L_M(C_BLACK, 6, -118, 32, -118, 7), E_(C_BLACK, 0, -15, 70, 78), E_M(C_WHITE, 52, 12, 22, 38),
	E_M(C_BLACK, 50, -30, 22, 40), E_(C_BLACK, 0, 58, 40, 38), T_(C_STEEL, -14, 48, 14, 48, 0, 20),
	T_(C_BLACK, -5, 28, 5, 28, 0, 18), E_M(C_WOOD, 24, 66, 6, 6), Q_(C_BLACK, -30, -80, 30, -80, 15, -150, -15, -150),
};
static const shape_t magpie_rear[] = {
	Q_F(C_WOOD | S_, -45, -1300, 45, -1300, 45, -120, -45, -120), L_M(C_BLACK, 18, -55, 18, -118, 9),
	E_(C_BLACK, 0, -10, 72, 76), E_M(C_WHITE, 48, 10, 24, 36), E_(C_WHITE, 0, 38, 46, 26), E_(C_BLACK, 0, 62, 40, 32),
	Q_(C_WHITE, -38, -50, 38, -50, 34, -95, -34, -95), Q_(C_BLACK, -34, -95, 34, -95, 30, -170, -30, -170),
};

// Bigfoot as witnesses tell it: 2.3 m (7 ft 6 in, the middle of the 7 to 8 ft most give), shoulders 1.2 m across,
// dark brown hair, a crested head down on the shoulders, heavy brows over a flat face, arms to the knees, big hands,
// 40 cm feet; broadside mid stride
static const shape_t bigfoot_front[] = {
	Q_M(C_HIDE, 30, -470, 255, -470, 232, -1060, 62, -1060), E_M(C_HIDE, 148, -1070, 92, 60),
	Q_M(C_HIDE, 60, -1080, 228, -1080, 200, -1510, 82, -1510), E_M(C_HIDE2, 142, -1560, 118, 44),
	E_(C_HIDE, 0, -390, 300, 200), E_(C_HIDE, 0, -230, 300, 260), E_(C_HIDE, 0, 140, 405, 330),
	Q_(C_HIDE, -470, 300, 470, 300, 185, 575, -185, 575), E_M(C_HIDE, 432, 280, 132, 145),
	L_M(C_HIDE, 455, 250, 525, -250, 195), L_M(C_HIDE, 525, -250, 545, -810, 165),
	T_M(C_HIDE, 600, -230, 640, -330, 560, -330), E_M(C_HIDE2, 548, -890, 92, 125),
	L_M(C_HIDE2, 520, -990, 515, -1060, 30), L_M(C_HIDE2, 560, -1000, 565, -1065, 30), E_(C_HIDE, 0, 515, 175, 185),
	T_(C_HIDE, -110, 600, 110, 600, 0, 715), E_(C_HIDE2, 0, 470, 108, 112), L_(C_HIDE, -100, 538, 100, 538, 46),
	E_M(C_BLACK, 42, 508, 15, 10), E_(C_HIDE2, 0, 462, 34, 26), E_(C_BLACK, 0, 458, 22, 12),
	L_(C_BLACK, -42, 412, 42, 412, 12), T_M(C_HIDE2, 360, -60, 420, -60, 380, -260),
	T_M(C_HIDE2, 250, -330, 300, -300, 280, -520),
};
static const shape_t bigfoot_side[] = {
	L_(C_HIDE2, -40, 290, -210, -160, 175), L_(C_HIDE2, -210, -160, -275, -640, 150), E_(C_HIDE2, -285, -725, 80, 115),
	Q_(C_HIDE2, -150, -430, 70, -430, -130, -1000, -290, -980), E_(C_HIDE2, -215, -1000, 85, 60),
	Q_(C_HIDE2, -295, -1010, -135, -1020, -280, -1470, -380, -1440),
	Q_(C_HIDE2, -440, -1570, -250, -1570, -270, -1470, -400, -1440), E_(C_HIDE, -60, 320, 240, 175),
	E_(C_HIDE, 10, 80, 275, 370), E_(C_HIDE, 30, -250, 235, 260), E_(C_HIDE, -110, -420, 205, 175),
	Q_(C_HIDE, -90, -420, 150, -420, 255, -990, 75, -1030), E_(C_HIDE, 170, -1010, 92, 62),
	Q_(C_HIDE, 85, -1030, 250, -1020, 215, -1480, 110, -1480), E_(C_HIDE2, 230, -1563, 175, 42),
	E_(C_HIDE, 120, 505, 150, 155), Q_(C_HIDE, 10, 560, 110, 655, 165, 640, 90, 545),
	Q_(C_HIDE2, 225, 565, 292, 535, 292, 400, 215, 375), L_(C_HIDE, 205, 568, 302, 550, 50),
	E_(C_BLACK, 268, 512, 13, 9), E_(C_HIDE2, 302, 468, 22, 28), L_(C_BLACK, 292, 422, 255, 416, 10),
	E_(C_HIDE2, 245, 398, 52, 36), L_(C_HIDE, 60, 300, 155, -185, 190), L_(C_HIDE, 155, -185, 215, -720, 160),
	E_(C_HIDE2, 228, -808, 82, 120), T_(C_HIDE2, 90, -140, 175, -180, 100, -330),
};
static const shape_t bigfoot_rear[] = {
	Q_M(C_HIDE, 30, -470, 255, -470, 232, -1060, 62, -1060), E_M(C_HIDE, 148, -1070, 92, 60),
	Q_M(C_HIDE, 60, -1080, 228, -1080, 200, -1510, 82, -1510), E_M(C_HIDE2, 142, -1560, 118, 44),
	E_M(C_HIDE, 140, -420, 175, 190), E_(C_HIDE, 0, -200, 300, 270), E_(C_HIDE, 0, 140, 410, 340),
	Q_(C_HIDE, -470, 300, 470, 300, 185, 575, -185, 575), E_M(C_HIDE, 432, 280, 132, 145),
	L_M(C_HIDE, 455, 250, 525, -250, 195), L_M(C_HIDE, 525, -250, 545, -810, 165), E_M(C_HIDE2, 548, -890, 92, 125),
	E_(C_HIDE, 0, 520, 175, 185), T_(C_HIDE, -110, 600, 110, 600, 0, 720), L_(C_HIDE2, 0, 450, 0, -260, 30),
	T_M(C_HIDE2, 360, -60, 420, -60, 380, -260),
};

// A little green man as the 1955 Kelly-Hopkinsville witnesses had them (the green came later, in the papers): 1.07 m
// (3 ft 6 in), a big round head on a spindly body, huge pointed ears, big glowing eyes, a slit of a mouth, thin legs,
// long thin arms ending in talons; they came on with their hands up
static const shape_t alien_front[] = {
	L_M(C_HIDE2, 45, -260, 58, -560, 46), E_M(C_HIDE2, 72, -584, 46, 18),
	Q_(C_HIDE2, -88, -300, 88, -300, 70, 40, -70, 40), E_(C_HIDE2, 0, -250, 96, 70), L_M(C_HIDE2, 72, 20, 250, 110, 36),
	L_M(C_HIDE2, 250, 110, 318, 320, 32), E_M(C_HIDE2, 322, 345, 36, 32), L_M(C_BLACK, 300, 365, 285, 430, 11),
	L_M(C_BLACK, 322, 372, 325, 440, 11), L_M(C_BLACK, 342, 365, 362, 428, 11),
	Q_M(C_HIDE2, 150, 250, 185, 330, 380, 470, 255, 285), E_(C_HIDE2, 0, 230, 212, 222), E_M(C_WHITE, 88, 240, 62, 76),
	L_(C_BLACK, -55, 105, 55, 105, 12),
};
static const shape_t alien_side[] = {
	L_(C_HIDE, 10, -260, -20, -560, 44), E_(C_HIDE, 15, -584, 50, 18), L_(C_HIDE, 0, 20, -120, 120, 34),
	L_(C_HIDE, -120, 120, -150, 320, 30), E_(C_HIDE, -152, 345, 34, 30), L_(C_HIDE2, -10, -260, 30, -560, 46),
	E_(C_HIDE2, 50, -584, 50, 18), Q_(C_HIDE2, -70, -300, 80, -300, 60, 40, -50, 40), E_(C_HIDE2, 0, -250, 85, 70),
	Q_(C_HIDE2, -60, 300, -10, 330, -215, 480, -175, 385), E_(C_HIDE2, 0, 230, 210, 222), E_(C_WHITE, 150, 245, 48, 74),
	L_(C_BLACK, 140, 105, 196, 110, 12), L_(C_HIDE2, 10, 20, 175, 85, 36), L_(C_HIDE2, 175, 85, 262, 290, 32),
	E_(C_HIDE2, 266, 315, 36, 32), L_(C_BLACK, 252, 335, 240, 400, 11), L_(C_BLACK, 267, 342, 272, 410, 11),
	L_(C_BLACK, 284, 335, 302, 398, 11),
};
static const shape_t alien_rear[] = {
	L_M(C_HIDE2, 45, -260, 58, -560, 46), E_M(C_HIDE2, 72, -584, 46, 18),
	Q_(C_HIDE2, -88, -300, 88, -300, 70, 40, -70, 40), E_(C_HIDE2, 0, -250, 96, 70), L_M(C_HIDE2, 72, 20, 250, 110, 36),
	L_M(C_HIDE2, 250, 110, 318, 320, 32), E_M(C_HIDE2, 322, 345, 36, 32), L_M(C_BLACK, 300, 365, 285, 430, 11),
	L_M(C_BLACK, 322, 372, 325, 440, 11), L_M(C_BLACK, 342, 365, 362, 428, 11),
	Q_M(C_HIDE2, 150, 250, 185, 330, 380, 470, 255, 285), E_(C_HIDE2, 0, 230, 212, 222),
};

// The lizard man as the 1988 Scape Ore Swamp witness had him: 2.13 m (7 ft), green and wet-looking with rough
// snakelike scales, glowing red eyes, three fingers on each hand with long black claws, three toes on each foot
static const shape_t reptile_front[] = {
	Q_M(C_HIDE, 50, -500, 295, -500, 250, -1050, 85, -1050), E_M(C_HIDE, 168, -1058, 88, 58),
	Q_M(C_HIDE, 88, -1068, 245, -1068, 222, -1430, 112, -1430), E_M(C_HIDE, 168, -1460, 112, 42),
	L_M(C_HIDE, 118, -1468, 92, -1495, 30), L_M(C_HIDE, 168, -1470, 168, -1498, 30),
	L_M(C_HIDE, 218, -1468, 244, -1495, 30), L_M(C_BLACK, 92, -1495, 78, -1505, 16),
	L_M(C_BLACK, 168, -1498, 168, -1508, 16), L_M(C_BLACK, 244, -1495, 258, -1505, 16), E_(C_HIDE, 0, -440, 310, 170),
	E_(C_HIDE, 0, -100, 300, 400), E_(C_HIDE, 0, 160, 362, 270), E_(C_HIDE2, 0, -130, 170, 340),
	L_(C_HIDE, -150, -400, 150, -400, 12), L_(C_HIDE, -165, -300, 165, -300, 12), L_(C_HIDE, -170, -200, 170, -200, 12),
	L_(C_HIDE, -170, -100, 170, -100, 12), L_(C_HIDE, -165, 0, 165, 0, 12), L_(C_HIDE, -150, 100, 150, 100, 12),
	L_(C_HIDE, -120, 200, 120, 200, 12), E_M(C_HIDE, 352, 250, 112, 122), L_M(C_HIDE, 382, 230, 442, -200, 140),
	L_M(C_HIDE, 442, -200, 462, -600, 118), E_M(C_HIDE, 466, -652, 66, 76), L_M(C_BLACK, 432, -700, 420, -830, 18),
	L_M(C_BLACK, 466, -712, 470, -845, 18), L_M(C_BLACK, 500, -700, 522, -830, 18), E_M(C_PLANT, 250, 200, 24, 15),
	E_M(C_PLANT, 300, 120, 24, 15), E_M(C_PLANT, 180, 290, 24, 15), E_M(C_PLANT, 290, 30, 24, 15),
	E_M(C_PLANT, 230, -60, 24, 15), E_M(C_PLANT, 130, -460, 24, 15), E_M(C_PLANT, 200, -560, 24, 15),
	E_M(C_PLANT, 150, -700, 24, 15), E_M(C_PLANT, 220, -820, 24, 15), E_M(C_PLANT, 160, -950, 24, 15),
	E_M(C_PLANT, 190, -1150, 24, 15), E_M(C_PLANT, 150, -1300, 24, 15), E_M(C_PLANT, 400, 100, 24, 15),
	E_M(C_PLANT, 420, -60, 24, 15), E_M(C_PLANT, 440, -260, 24, 15), E_M(C_PLANT, 450, -420, 24, 15),
	Q_(C_HIDE, -135, 320, 135, 320, 112, 430, -112, 430), E_(C_HIDE, 0, 485, 152, 148), E_(C_HIDE, 0, 398, 98, 72),
	E_(C_HIDE2, 0, 380, 80, 42), L_(C_PLANT, -125, 540, 125, 540, 40), E_M(C_RED, 62, 506, 32, 22),
	L_M(C_BLACK, 62, 522, 62, 490, 7), E_M(C_BLACK, 25, 425, 9, 6), L_(C_BLACK, -72, 372, 72, 372, 12),
};
static const shape_t reptile_side[] = {
	L_(C_PLANT, -20, 230, -90, -200, 130), L_(C_PLANT, -90, -200, -60, -600, 110), E_(C_PLANT, -55, -650, 62, 72),
	Q_(C_PLANT, -160, -480, 70, -480, 40, -1050, -110, -1050),
	Q_(C_PLANT, -110, -1060, 40, -1060, 30, -1430, -90, -1430), E_(C_PLANT, 0, -1462, 150, 40),
	E_(C_HIDE, -20, 120, 250, 330), E_(C_HIDE, 0, -200, 230, 330), E_(C_HIDE, -60, -430, 200, 160),
	E_(C_HIDE2, 95, -140, 120, 300), Q_(C_HIDE, -130, -470, 120, -470, 110, -1050, -60, -1060),
	E_(C_HIDE, 30, -1060, 85, 58), Q_(C_HIDE, -50, -1070, 110, -1070, 90, -1430, -30, -1430),
	E_(C_HIDE, 50, -1460, 150, 42), L_(C_HIDE, 160, -1468, 230, -1495, 30), L_(C_BLACK, 230, -1495, 262, -1505, 16),
	Q_(C_HIDE, -60, 380, 120, 380, 170, 470, -20, 480), E_(C_HIDE, 70, 500, 145, 135),
	Q_(C_HIDE, 120, 560, 300, 470, 300, 400, 120, 380), E_(C_HIDE2, 200, 395, 95, 30),
	L_(C_PLANT, 90, 560, 230, 540, 40), E_(C_RED, 165, 512, 26, 20), L_(C_BLACK, 165, 525, 165, 500, 6),
	E_(C_BLACK, 285, 455, 8, 6), L_(C_BLACK, 300, 410, 160, 402, 12), L_(C_HIDE, 30, 230, 60, -200, 135),
	L_(C_HIDE, 60, -200, 110, -600, 115), E_(C_HIDE, 118, -650, 64, 74), L_(C_BLACK, 95, -700, 100, -830, 18),
	L_(C_BLACK, 125, -710, 145, -840, 18), L_(C_BLACK, 150, -700, 185, -820, 18), E_(C_PLANT, -150, 200, 24, 15),
	E_(C_PLANT, -180, 60, 24, 15), E_(C_PLANT, -150, -80, 24, 15), E_(C_PLANT, -20, -700, 24, 15),
	E_(C_PLANT, 30, -880, 24, 15), E_(C_PLANT, 0, -1250, 24, 15), E_(C_PLANT, -120, 330, 24, 15),
};
static const shape_t reptile_rear[] = {
	Q_M(C_HIDE, 50, -500, 295, -500, 250, -1050, 85, -1050), E_M(C_HIDE, 168, -1058, 88, 58),
	Q_M(C_HIDE, 88, -1068, 245, -1068, 222, -1430, 112, -1430), E_M(C_HIDE, 168, -1460, 112, 42),
	E_(C_HIDE, 0, -440, 310, 170), E_(C_HIDE, 0, -100, 300, 400), E_(C_HIDE, 0, 160, 362, 270),
	E_M(C_HIDE, 352, 250, 112, 122), L_M(C_HIDE, 382, 230, 442, -200, 140), L_M(C_HIDE, 442, -200, 462, -600, 118),
	E_M(C_HIDE, 466, -652, 66, 76), E_M(C_PLANT, 250, 200, 24, 15), E_M(C_PLANT, 300, 120, 24, 15),
	E_M(C_PLANT, 180, 290, 24, 15), E_M(C_PLANT, 290, 30, 24, 15), E_M(C_PLANT, 230, -60, 24, 15),
	E_M(C_PLANT, 130, -460, 24, 15), E_M(C_PLANT, 200, -560, 24, 15), E_M(C_PLANT, 150, -700, 24, 15),
	E_M(C_PLANT, 220, -820, 24, 15), E_M(C_PLANT, 160, -950, 24, 15), E_M(C_PLANT, 190, -1150, 24, 15),
	E_M(C_PLANT, 150, -1300, 24, 15), E_M(C_PLANT, 400, 100, 24, 15), E_M(C_PLANT, 420, -60, 24, 15),
	E_M(C_PLANT, 440, -260, 24, 15), E_M(C_PLANT, 450, -420, 24, 15),
	Q_(C_HIDE, -135, 320, 135, 320, 112, 430, -112, 430), E_(C_HIDE, 0, 485, 152, 148), E_(C_PLANT, 0, 520, 28, 20),
	E_(C_PLANT, 0, 420, 28, 20), E_(C_PLANT, 0, 320, 28, 20), E_(C_PLANT, 0, 220, 28, 20), E_(C_PLANT, 0, 120, 28, 20),
	E_(C_PLANT, 0, 20, 28, 20), E_(C_PLANT, 0, -80, 28, 20), E_(C_PLANT, 0, -180, 28, 20), E_(C_PLANT, 0, -280, 28, 20),
	E_(C_PLANT, 0, -380, 28, 20),
};

// A mallard drake flying, held still for a pattern, crossing right: 58 cm bill to tail, 90 cm across the wings. The
// bottle-green head, the yellow bill, the white collar, the chestnut breast, pale grey flanks, the grey-brown wing
// with its dark speculum between white bars (the near wing shows its pale underside), the black rump with the curled
// tail feathers, the white tail, orange feet tucked under
static const shape_t mallard_side[] = {
	Q_(C_STEEL, 85, 45, 35, 255, -95, 275, -60, 35), T_(C_STEEL, 35, 255, -140, 385, -95, 275),
	L_(C_WHITE, -48, 50, -75, 255, 7), L_(C_BLACK, -62, 50, -88, 258, 22), L_(C_WHITE, -76, 50, -102, 262, 7),
	T_(C_WHITE, -175, -15, -175, 25, -275, 5), E_(C_BLACK, -160, 8, 45, 36), L_(C_BLACK, -170, 38, -198, 62, 9),
	E_(C_HIDE2, -120, -62, 30, 10), E_(C_WHITE, -10, -12, 170, 68), E_(C_STEEL, -30, 28, 150, 38),
	E_(C_WOOD, 118, -8, 74, 60), Q_(C_HIDE, 140, 30, 172, 62, 232, 52, 200, 8), L_(C_WHITE, 152, 22, 178, 52, 14),
	E_(C_HIDE, 245, 45, 48, 36), Q_(C_HIDE2, 282, 48, 288, 58, 340, 44, 335, 33), E_(C_BLACK, 337, 38, 4, 4),
	E_(C_BLACK, 255, 54, 6, 6), Q_(C_WHITE, 60, 40, -10, 230, -140, 255, -110, 30),
	T_(C_WHITE, -10, 230, -210, 345, -140, 255), L_(C_STEEL, -40, 262, -195, 338, 22),
	L_(C_STEEL, -60, 285, -150, 325, 8), L_(C_STEEL, -30, 250, -175, 330, 8),
};
static const shape_t mallard_front[] = {
	Q_M(C_STEEL, 55, 10, 70, 45, 455, 185, 450, 160), Q_M(C_WHITE, 60, 5, 450, 158, 445, 140, 70, -10),
	E_(C_WHITE, 0, -20, 80, 72), E_(C_WOOD, 0, 0, 72, 62), Q_(C_HIDE, -38, 40, 38, 40, 34, 90, -34, 90),
	L_(C_WHITE, -40, 40, 40, 40, 12), E_(C_HIDE, 0, 112, 42, 40), T_(C_HIDE2, -18, 102, 18, 102, 0, 70),
	E_M(C_BLACK, 30, 120, 5, 5), E_M(C_HIDE2, 30, -85, 14, 10),
};
static const shape_t mallard_rear[] = {
	Q_M(C_STEEL, 55, 10, 70, 45, 455, 185, 450, 160), L_M(C_BLACK, 150, 50, 260, 100, 18),
	L_M(C_WHITE, 150, 38, 260, 88, 6), L_M(C_WHITE, 152, 62, 262, 112, 6), E_(C_HIDE, 0, 100, 40, 40),
	E_(C_STEEL, 0, 0, 80, 70), E_(C_BLACK, 0, -30, 50, 40), E_(C_WHITE, 0, -55, 55, 22), L_(C_BLACK, 0, 5, 0, 40, 9),
	E_M(C_HIDE2, 30, -85, 14, 10),
};

// A Canada goose flying, held still, crossing right: 1 m bill to tail, 1.6 m across the wings. The black head and long
// neck, the white chinstrap, the brown back and wings, the pale breast, the white band over the black tail
static const shape_t goose_side[] = {
	Q_(C_HIDE, 140, 70, 60, 420, -150, 455, -100, 55), T_(C_HIDE, 60, 420, -230, 640, -150, 455),
	L_(C_BLACK, -140, 470, -225, 620, 30), T_(C_BLACK, -300, 0, -300, 50, -420, 20),
	L_(C_WHITE, -290, -10, -290, 55, 24), E_(C_BLACK, -200, -95, 50, 14), E_(C_HIDE2, -20, -20, 280, 105),
	E_(C_HIDE, -40, 40, 250, 60), E_(C_WHITE, -230, -50, 60, 40), Q_(C_BLACK, 220, 20, 250, 70, 520, 140, 500, 90),
	E_(C_BLACK, 545, 125, 60, 42), Q_(C_BLACK, 590, 130, 598, 140, 660, 122, 655, 108),
	Q_(C_WHITE, 520, 110, 560, 150, 575, 120, 545, 92), E_(C_HIDE, 570, 140, 7, 6),
	Q_(C_HIDE, 100, 60, -20, 400, -230, 440, -180, 45), T_(C_HIDE, -20, 400, -350, 580, -230, 440),
	L_(C_BLACK, -60, 430, -340, 572, 34),
};
static const shape_t goose_front[] = {
	Q_M(C_HIDE, 80, 30, 100, 80, 780, 300, 770, 260), Q_M(C_HIDE2, 85, 20, 768, 258, 760, 230, 100, -15),
	E_(C_HIDE2, 0, -20, 140, 125), Q_(C_BLACK, -42, 60, 42, 60, 36, 200, -36, 200), E_(C_BLACK, 0, 230, 52, 50),
	Q_M(C_WHITE, 18, 200, 48, 228, 42, 250, 10, 215), T_(C_BLACK, -14, 214, 14, 214, 0, 180),
	E_M(C_BLACK, 30, -150, 30, 12),
};
static const shape_t goose_rear[] = {
	Q_M(C_HIDE, 80, 30, 100, 80, 780, 300, 770, 260), L_M(C_BLACK, 400, 160, 760, 290, 26), E_(C_BLACK, 0, 220, 50, 48),
	E_(C_HIDE, 0, 0, 140, 120), E_(C_WHITE, 0, -60, 90, 40), E_(C_BLACK, 0, -95, 70, 34),
	E_M(C_BLACK, 30, -150, 30, 12),
};
#undef D_
#undef P_
#undef S_

// A generic sedan (core/ballistics/vehicle.c has its parts): 4.6 m long, 1.8 m wide, 1.45 m tall, its wheels 2.7 m
// apart, red, its steering wheel on the right (New Zealand). Its middle 725 mm up. From the side its right, the
// front to the right: the body in two wedges and the cabin over them, the glass dark with the sky in it, the black
// B-pillar and trim, the doors' shut lines and handles, the mirror, the lights, the wheel arches, 17 in five-spoke
// wheels in 650 mm tires
#define CAR_WHEEL(cx) \
	E_(C_BLACK, cx, -400, 325, 325), E_(C_STEEL, cx, -400, 215, 215), \
	E_(C_BLACK, (cx) + 73, -299, 55, 52), E_(C_BLACK, (cx) - 73, -299, 55, 52), E_(C_BLACK, (cx) - 119, -439, 55, 52), \
	E_(C_BLACK, cx, -525, 55, 52), E_(C_BLACK, (cx) + 119, -439, 55, 52), E_(C_BLACK, cx, -400, 55, 55), \
	E_(C_STEEL, cx, -400, 30, 30)
static const shape_t car_side[] = {
	Q_(C_HIDE, -2250, -525, 2230, -525, 2300, -300, -2300, -300),
	Q_(C_HIDE, -2300, -300, 2300, -300, 2290, 70, -2290, 150),
	Q_(C_HIDE, 2290, 70, 1000, 262, -1600, 300, -2290, 150),
	Q_(C_HIDE, 1000, 260, 330, 690, -880, 715, -1650, 300), E_(C_HIDE, -275, 692, 620, 34),
	Q_(C_HIDE2, 880, 285, 360, 650, -140, 662, -140, 285), Q_(C_HIDE2, -260, 285, -260, 665, -800, 668, -1380, 300),
	Q_(C_BLACK, -140, 285, -140, 664, -260, 664, -260, 285),
	L_(C_SKY | SH_SOFT, 620, 320, 400, 610, 34), L_(C_SKY | SH_SOFT, 520, 320, 440, 430, 18),
	L_(C_SKY | SH_SOFT, -480, 320, -690, 620, 34),
	L_(C_BLACK, 900, 282, -1400, 298, 16), L_(C_BLACK | SH_SOFT, 300, 692, -860, 715, 10),
	E_(C_BLACK, 1350, -380, 372, 346), E_(C_BLACK, -1350, -380, 372, 346),
	CAR_WHEEL(1350), CAR_WHEEL(-1350),
	L_(C_BLACK | SH_SOFT, 950, -425, 950, 275, 10), L_(C_BLACK | SH_SOFT, -200, -425, -200, 285, 10),
	L_(C_BLACK | SH_SOFT, -1050, -300, -1050, 292, 10), L_(C_BLACK | SH_SOFT, -1050, -425, 950, -425, 10),
	Q_(C_BLACK, -1030, -560, 985, -560, 985, -505, -1030, -505),
	Q_(C_BLACK, 620, 160, 790, 160, 790, 198, 620, 198), Q_(C_BLACK, -500, 172, -330, 172, -330, 210, -500, 210),
	Q_(C_HIDE, 860, 292, 1000, 290, 1012, 400, 882, 410), L_(C_BLACK, 878, 292, 990, 290, 16),
	Q_(C_WHITE, 2050, -10, 2290, -25, 2296, 45, 2085, 66), L_(C_BLACK | SH_SOFT, 2050, -300, 2300, -300, 12),
	Q_(C_RED, -2296, 60, -2085, 80, -2085, 196, -2292, 178), L_(C_BLACK | SH_SOFT, -2300, -250, -2050, -250, 12),
	Q_(C_BLACK, 2268, -250, 2300, -250, 2300, -70, 2272, -70), E_(C_STEEL, -2270, -500, 45, 26),
	T_(C_BLACK, -760, 712, -600, 712, -690, 772),
};
// Head on: the nose (bumper, grille, intake, fog lamps, the number plate), the headlights, the hood's top, the cabin
// and the windshield with the dashboard, the steering wheel, the headrests and the mirror inside, the wipers, the
// door mirrors, the front tires
static const shape_t car_front[] = {
	Q_(C_HIDE, -900, -525, 900, -525, 900, 80, -900, 80), Q_(C_HIDE, -890, 80, 890, 80, 800, 255, -800, 255),
	Q_(C_HIDE, -800, 250, 800, 250, 650, 702, -650, 702), E_(C_HIDE, 0, 700, 640, 18),
	Q_(C_HIDE2, -720, 272, 720, 272, 590, 670, -590, 670),
	Q_(C_BLACK, -705, 272, 705, 272, 692, 330, -692, 330),
	E_(C_BLACK, -370, 408, 130, 98), E_(C_HIDE2, -370, 408, 98, 68), E_(C_BLACK, -370, 408, 34, 28),
	Q_M(C_BLACK, 300, 520, 520, 520, 520, 612, 300, 612), Q_(C_BLACK, -70, 592, 70, 592, 70, 640, -70, 640),
	L_(C_SKY | SH_SOFT, 380, 320, 170, 640, 40), L_(C_SKY | SH_SOFT, 470, 330, 330, 540, 20),
	L_(C_BLACK | SH_SOFT, -620, 282, -110, 302, 14), L_(C_BLACK | SH_SOFT, 60, 282, 580, 302, 14),
	Q_M(C_HIDE, 800, 292, 990, 300, 980, 402, 800, 392), L_M(C_BLACK, 815, 296, 985, 302, 14),
	Q_M(C_WHITE, 520, -40, 865, -22, 852, 72, 540, 60), L_M(C_BLACK | SH_SOFT, 530, 10, 850, 22, 8),
	Q_(C_BLACK, -420, -200, 420, -200, 402, 22, -402, 22),
	L_(C_HIDE2 | SH_SOFT, -380, -120, 380, -120, 16), L_(C_HIDE2 | SH_SOFT, -390, -50, 390, -50, 16),
	Q_(C_BLACK, -620, -470, 620, -470, 572, -330, -572, -330), E_M(C_WHITE, 705, -400, 52, 36),
	Q_(C_WHITE, -260, -300, 260, -300, 260, -190, -260, -190),
	L_(C_BLACK | SH_SOFT, -200, -272, -200, -218, 14), L_(C_BLACK | SH_SOFT, -125, -272, -125, -218, 14),
	L_(C_BLACK | SH_SOFT, -50, -272, -50, -218, 14), L_(C_BLACK | SH_SOFT, 50, -272, 50, -218, 14),
	L_(C_BLACK | SH_SOFT, 125, -272, 125, -218, 14), L_(C_BLACK | SH_SOFT, 200, -272, 200, -218, 14),
	Q_M(C_BLACK, 680, -725, 900, -725, 900, -470, 680, -470),
};
// Going away: the bumper and its diffuser, the exhaust, the number plate, the trunk lid, the taillights and their
// reversing lights, the cabin and the rear window with the back seat's headrests and the third brake light
static const shape_t car_rear[] = {
	Q_(C_HIDE, -900, -525, 900, -525, 900, 150, -900, 150), Q_(C_HIDE, -890, 150, 890, 150, 820, 302, -820, 302),
	Q_(C_HIDE, -800, 300, 800, 300, 650, 702, -650, 702), E_(C_HIDE, 0, 700, 640, 18),
	Q_(C_HIDE2, -700, 322, 700, 322, 580, 670, -580, 670),
	Q_M(C_BLACK, 300, 400, 500, 400, 500, 482, 300, 482), Q_(C_RED, -120, 648, 120, 648, 120, 664, -120, 664),
	L_(C_SKY | SH_SOFT, -330, 350, -480, 640, 40), L_(C_BLACK | SH_SOFT, -830, 142, 830, 142, 10),
	Q_M(C_RED, 520, 90, 892, 110, 882, 252, 540, 242), Q_M(C_WHITE, 565, 122, 685, 126, 685, 172, 565, 168),
	Q_(C_WHITE, -260, -130, 260, -130, 260, -20, -260, -20),
	L_(C_BLACK | SH_SOFT, -200, -102, -200, -48, 14), L_(C_BLACK | SH_SOFT, -125, -102, -125, -48, 14),
	L_(C_BLACK | SH_SOFT, -50, -102, -50, -48, 14), L_(C_BLACK | SH_SOFT, 50, -102, 50, -48, 14),
	L_(C_BLACK | SH_SOFT, 125, -102, 125, -48, 14), L_(C_BLACK | SH_SOFT, 200, -102, 200, -48, 14),
	Q_(C_BLACK, -700, -525, 700, -525, 662, -420, -662, -420),
	E_(C_STEEL, 560, -470, 62, 40), E_(C_BLACK, 560, -470, 42, 26),
	Q_M(C_BLACK, 680, -725, 900, -725, 900, -470, 680, -470),
};

// Ordnance gelatin (10 %, the FBI's 6 x 6 x 16 in blocks, two end to end: 15 x 15 x 80 cm), end on on a stand
static const shape_t gel_block[] = {
	{ SH_QUAD, C_WOOD | SH_SOFT, { -150, -80, 150, -80, 150, -102, -150, -102 } },
	{ SH_LINE, C_WOOD | SH_SOFT, { -120, -102, -140, -900, 30 } }, { SH_LINE, C_WOOD | SH_SOFT, { 120, -102, 140, -900, 30 } },
	{ SH_LINE, C_WOOD | SH_SOFT, { -128, -500, 128, -500, 20 } },
	{ SH_QUAD, C_HIDE2, { -76, -78, 76, -78, 76, 78, -76, 78 } }, { SH_QUAD, C_HIDE, { -70, -72, 70, -72, 70, 72, -70, 72 } },
	{ SH_LINE, C_WHITE | SH_SOFT, { -60, 62, 30, 62, 5 } },
};
#define GEL_HALF	76	// the block's face, mm either side of its middle
#define GEL_LONG	800	// its length along the shot

// Through the gel, end on: each shot's cracks spread from its hole as far as the stretch went (the block splits
// where it went past its sides)
static void gel_cracks(const view_t *v)
{
	for (uint8_t i = 0; i < sim.n; i++) {
		int32_t r = sim.hit[i].d * 4, hx = sim.hit[i].x, hy = sim.hit[i].y;	// d: the stretch's radius / 4
		uint32_t hs = hash(i * 977u + 13u);
		for (int k = 0; k < 9; k++) {
			int32_t a = k * 40 + (int32_t)(hs >> (k * 3) % 29 & 31u);
			int32_t l = r * (60 + (int32_t)(hs >> (k * 2) & 63u) * 40 / 63) / 100;
			int32_t ex = hx + l * nav_cos_q14(a) / 16384, ey = hy + l * nav_sin_q14(a) / 16384;
			ex = ex < -GEL_HALF ? -GEL_HALF : ex > GEL_HALF ? GEL_HALF : ex;
			ey = ey < -GEL_HALF ? -GEL_HALF : ey > GEL_HALF ? GEL_HALF : ey;
			t_line(v, hx, hy, ex, ey, 3, col[C_HIDE2]);
		}
	}
}

static int32_t turned_q16(uint8_t tg);

// --- The car: what the shots did to it, kept until a fresh one (9) or another target ---

static uint8_t view_of(uint8_t tg);

static struct {
	uint32_t comp_ms[VC_COUNT];	// when each part that keeps its damage was hit (0: not yet)
	uint16_t flat_s[VC_COUNT];	// a tire's time to flat, s
	uint8_t kind[HITS_MAX];		// each hole's surface: VK_* of what it went in through
	veh_shot_t shot;		// the last shot through it (the cutaway)
	uint8_t view;			// the side it was shot from (VV_*)
	int16_t x;			// across, mm, in that view
	uint32_t ms;			// the shot (0: none on show)
	// the reptilian aboard (BP_RIDER): the seat its state is for (another: it sits up, unhurt); when it slumps (0: it
	// doesn't); the last shot's: where it sat and whether it had slumped, what the bullet did to it (RH_*), what it
	// hit first (VK_RIDER_*) or what stopped it short, the organs it reached (o_rider's bits)
	uint8_t seat_was;
	uint32_t slump_ms;
	uint8_t seat;
	bool down;
	uint8_t rider_how;
	uint8_t rider_k;
	uint16_t organs;
} car;
enum { RH_NONE, RH_COVER, RH_HIT };

static void car_reset(void)
{
	memset(&car, 0, sizeof car);
}

// How far a part has gone since it was hit, Q8 of the way (a tire to flat): 0 not hit
static int32_t car_done_q8(uint8_t c, uint32_t now, uint32_t span_ms)
{
	if (!car.comp_ms[c])
		return 0;
	uint32_t t = now - car.comp_ms[c];
	return t >= span_ms ? 256 : (int32_t)((uint64_t)t * 256u / (span_ms ? span_ms : 1u));
}

// A tempered window that fell out: the dark cabin through its frame, crumbs along its bottom
static void car_hole_window(const view_t *v, const int16_t *q, int32_t g)
{
	int16_t a[8];
	for (int k = 0; k < 8; k += 2) {
		a[k] = q[k];
		a[k + 1] = (int16_t)tilt_y(q[k], q[k + 1], g, 65536);
	}
	t_quad(v, a, col[C_BLACK]);
	int32_t xl = q[0] < q[6] ? q[0] : q[6], xr = q[0] < q[6] ? q[6] : q[0], yb = a[1] < a[7] ? a[1] : a[7];
	for (int32_t x = xl; x < xr; x += 40)
		if (hash((uint32_t)x) & 1u)
			t_ell(v, x, yb + 12 + (int32_t)(hash((uint32_t)x + 7u) % 25u), 14, 10, col[C_WHITE]);
}

// --- The reptilian aboard (BP_RIDER): how it sits, its body in a shot's way, how it shows through the glass ---

// It sits as a 2.13 m reptilian must in a sedan 1.45 m tall: its seat as far back as it goes, its hips at the
// cushion's front, its body leaning back 45 degrees, its neck bent to look ahead (its head 20 degrees forward of
// upright), the top of its head at the roof's lining; shot down, it slumps, its head on its chest. Its figure is the
// standing reptilian's (mm from its chest's middle, y up, facing forward) turned so onto the car: from the side, mm
// along it (+ forward) and up from the ground; across, its middle the seat's (mm in from the car's right)
#define RD_HIP_X	480		// its hips
#define RD_HIP_Y	530
#define RD_LEAN		45		// its body's lean back, degrees
#define RD_HEAD		(-20)		// its head's from upright (+ back)
#define RD_SLUMP	(-70)		// ... slumped
#define RD_NECK		340		// the neck's pivot, mm up its standing figure
#define RD_KNEE_X	960		// its knees under the dashboard, its feet on the floor
#define RD_KNEE_Y	660
#define RD_ANKLE_X	1060
#define RD_ANKLE_Y	300
static const int16_t rd_mid[RD_COUNT] = { 0, 525, 1275 };
// its arms from the side: the elbow, the hand, and the hands this far either side of its middle: at the wheel, or on
// its knees
static const int16_t rd_arm[RD_COUNT][5] = { [RD_DRIVER] = { 360, 880, 650, 1150, 125 },
	[RD_PASSENGER] = { 230, 700, 640, 662, 150 } };

// Slumped by now: its head down on its chest
static bool rd_down(uint32_t now)
{
	return car.slump_ms != 0 && (int32_t)(now - car.slump_ms) >= 0;
}

// A point of its standing figure (mm from its chest's middle) on the car from the side: its body's turned back about
// the hips; its head's (head) about the neck's pivot, forward (down: slumped)
static void rd_pt(int32_t xs, int32_t ys, bool head, bool down, int32_t *x, int32_t *y)
{
	int32_t c = nav_cos_q14(RD_LEAN), s = nav_sin_q14(RD_LEAN), v = ys + 500;
	if (!head) {
		*x = RD_HIP_X + (xs * c - v * s) / 16384;
		*y = RD_HIP_Y + (xs * s + v * c) / 16384;
		return;
	}
	int32_t nx = RD_HIP_X - (RD_NECK + 500) * s / 16384, ny = RD_HIP_Y + (RD_NECK + 500) * c / 16384;
	int32_t a = down ? RD_SLUMP : RD_HEAD, ca = nav_cos_q14(a), sa = nav_sin_q14(a);
	v = ys - RD_NECK;
	*x = nx + (xs * ca - v * sa) / 16384;
	*y = ny + (xs * sa + v * ca) / 16384;
}

// ... and back: a point on the car from the side to its standing figure, in its body's frame or its head's
static void rd_unpt(int32_t x, int32_t y, bool head, bool down, int32_t *xs, int32_t *ys)
{
	int32_t c = nav_cos_q14(RD_LEAN), s = nav_sin_q14(RD_LEAN), u = x - RD_HIP_X, v = y - RD_HIP_Y, o = -500;
	if (head) {
		u = x - (RD_HIP_X - (RD_NECK + 500) * s / 16384);
		v = y - (RD_HIP_Y + (RD_NECK + 500) * c / 16384);
		c = nav_cos_q14(down ? RD_SLUMP : RD_HEAD);
		s = nav_sin_q14(down ? RD_SLUMP : RD_HEAD);
		o = RD_NECK;
	}
	*xs = (u * c + v * s) / 16384;
	*ys = (v * c - u * s) / 16384 + o;
}

// Its figure in pieces, standing: from the side its body (a slab leaning with it, its shoulder) and its head (the
// neck, the head, the snout, the brow, the red eye, the nostril, the mouth); from the front and behind, its body (the
// belly's plates, the chest, the shoulders) and its head, the face's or the back's; head down from the front, its
// crown. Its own green, the plants' darker spots
static const shape_t rd_side_body[] = {
	Q_(C_LIZ, -265, -345, 225, -345, 225, 205, -265, 205), E_(C_LIZ, -20, 205, 245, 245),
	E_(C_LIZ, -20, -345, 245, 245), E_(C_LIZ, 30, 240, 118, 125), E_(C_PLANT, -150, 200, 24, 15),
	E_(C_PLANT, -180, 60, 24, 15), E_(C_PLANT, -120, 330, 24, 15), E_(C_PLANT, -150, -80, 24, 15),
};
static const shape_t rd_side_head[] = {
	Q_(C_LIZ, -90, 290, 110, 290, 170, 470, -20, 480), E_(C_LIZ, 70, 500, 145, 135),
	Q_(C_LIZ, 120, 560, 300, 470, 300, 400, 120, 380), L_(C_PLANT, 90, 560, 230, 540, 40),
	E_(C_RED, 165, 512, 26, 20), L_(C_BLACK, 165, 525, 165, 500, 6), E_(C_BLACK, 285, 455, 8, 6),
	L_(C_BLACK, 300, 410, 160, 402, 12), E_(C_PLANT, 0, 600, 24, 15), E_(C_PLANT, -40, 470, 24, 15),
};
static const shape_t rd_front_body[] = {
	E_(C_LIZ, 0, -100, 300, 400), E_(C_LIZ, 0, 160, 362, 270), E_M(C_LIZ, 352, 250, 112, 122),
	L_(C_PLANT, -150, -300, 150, -300, 12), L_(C_PLANT, -165, -200, 165, -200, 12),
	L_(C_PLANT, -170, -100, 170, -100, 12), L_(C_PLANT, -170, 0, 170, 0, 12), L_(C_PLANT, -165, 100, 165, 100, 12),
	L_(C_PLANT, -150, 200, 150, 200, 12), E_M(C_PLANT, 250, 200, 24, 15), E_M(C_PLANT, 300, 120, 24, 15),
	E_M(C_PLANT, 180, 290, 24, 15),
};
static const shape_t rd_front_head[] = {
	Q_(C_LIZ, -135, 300, 135, 300, 112, 430, -112, 430), E_(C_LIZ, 0, 485, 152, 148), E_(C_LIZ, 0, 398, 98, 72),
	L_(C_PLANT, -125, 540, 125, 540, 40), E_M(C_RED, 62, 506, 32, 22), L_M(C_BLACK, 62, 522, 62, 490, 7),
	E_M(C_BLACK, 25, 425, 9, 6), L_(C_BLACK, -72, 372, 72, 372, 12),
};
static const shape_t rd_crown[] = {
	Q_(C_LIZ, -135, 300, 135, 300, 112, 430, -112, 430), E_(C_LIZ, 0, 470, 152, 125),
	E_(C_PLANT, 0, 520, 28, 20), E_(C_PLANT, 0, 440, 28, 20), L_(C_PLANT, -125, 400, 125, 400, 40),
};
static const shape_t rd_rear_body[] = {
	E_(C_LIZ, 0, -100, 300, 400), E_(C_LIZ, 0, 160, 362, 270), E_M(C_LIZ, 352, 250, 112, 122),
	E_(C_PLANT, 0, 220, 28, 20), E_(C_PLANT, 0, 120, 28, 20), E_(C_PLANT, 0, 20, 28, 20),
	E_(C_PLANT, 0, -80, 28, 20), E_M(C_PLANT, 250, 200, 24, 15), E_M(C_PLANT, 300, 120, 24, 15),
};
static const shape_t rd_rear_head[] = {
	Q_(C_LIZ, -135, 300, 135, 300, 112, 430, -112, 430), E_(C_LIZ, 0, 485, 152, 148),
	E_(C_PLANT, 0, 520, 28, 20), E_(C_PLANT, 0, 420, 28, 20), E_(C_PLANT, 0, 320, 28, 20),
};

// The view's clip (the scope's circle, the target camera's frame): what the reptilian's windows are clipped within
static int vclip[4];

static void view_clip(int x, int y, int w, int h)
{
	vclip[0] = x;
	vclip[1] = y;
	vclip[2] = w;
	vclip[3] = h;
	gfx_clip(x, y, w, h);
}

// Its shapes posed on the car's figure (mm from the car's middle): each point to (ox, oy) + M p (M in Q14: m[0] m[1]
// over m[2] m[3]); an ellipse's center so, its radii as M scales them (turned: as they are); let down with the car on
// a flat tire
static void posed(const view_t *v, const shape_t *sh, unsigned n, const int32_t *m, int32_t ox, int32_t oy)
{
	int32_t g = -target_height(TG_CAR);
#define PX_(x, y) (ox + (int32_t)(((int64_t)m[0] * (x) + (int64_t)m[1] * (y)) >> 14))
#define PY_(x, y) tilt_y(PX_(x, y), oy + (int32_t)(((int64_t)m[2] * (x) + (int64_t)m[3] * (y)) >> 14), g, 65536)
	for (unsigned i = 0; i < n; i++) {
		const int16_t *p = sh[i].p;
		color_t c = col[sh[i].c & 0x7Fu];
		for (int k = 1; k >= -1; k -= 2) {
			switch (sh[i].k & 0x0Fu) {
			case SH_ELL: {
				int32_t rx = m[1] ? p[2] : p[2] * (m[0] < 0 ? -m[0] : m[0]) / 16384;
				int32_t ry = m[1] ? p[3] : p[3] * m[3] / 16384;
				t_ell(v, PX_(k * p[0], p[1]), PY_(k * p[0], p[1]), rx, ry, c);
				break;
			}
			case SH_QUAD: {
				int16_t a[8];
				for (int j = 0; j < 8; j += 2) {
					a[j] = (int16_t)PX_(k * p[j], p[j + 1]);
					a[j + 1] = (int16_t)PY_(k * p[j], p[j + 1]);
				}
				t_quad(v, a, c);
				break;
			}
			case SH_TRI:
				t_tri(v, PX_(k * p[0], p[1]), PY_(k * p[0], p[1]), PX_(k * p[2], p[3]), PY_(k * p[2], p[3]),
				      PX_(k * p[4], p[5]), PY_(k * p[4], p[5]), c);
				break;
			default:
				t_line(v, PX_(k * p[0], p[1]), PY_(k * p[0], p[1]), PX_(k * p[2], p[3]), PY_(k * p[2], p[3]), p[4], c);
				break;
			}
			if (!(sh[i].k & SH_MIRROR))
				break;
		}
	}
#undef PX_
#undef PY_
}

// A limb drawn on the car's figure from (x0, y0) to (x1, y1) (mm up from the ground), its hand or its claws
static void rd_line(const view_t *v, int32_t x0, int32_t y0, int32_t x1, int32_t y1, int32_t w, uint8_t c)
{
	int32_t g = -target_height(TG_CAR);
	t_line(v, x0, tilt_y(x0, y0 + g, g, 65536), x1, tilt_y(x1, y1 + g, g, 65536), w, col[c]);
}

static void rd_hand(const view_t *v, int32_t x, int32_t y)
{
	int32_t g = -target_height(TG_CAR);
	t_ell(v, x, tilt_y(x, y + g, g, 65536), 62, 66, col[C_LIZ]);
	for (int k = -1; k <= 1; k++)
		rd_line(v, x + 40 * k, y - 50, x + 50 * k, y - 120, 18, C_BLACK);
}

// The reptilian in its seat as it shows through the glass, clipped to the windows' band: from the side over the
// door (the wheel's rim edge on before it, its hand on it at the wheel; across the cabin, the driver's seat and
// headrest before it); head on over the dashboard, behind the wheel; going away behind the back seat's headrests.
// The B-pillar, the dashboard, the wipers and the mirror, the third brake light and the glass's shine in front of it
static void draw_rider(const view_t *v, uint8_t vw, uint8_t seat, uint32_t now)
{
	static const int16_t band[V_COUNT][4] = { [V_SIDE] = { -1380, 285, 880, 660 }, [V_FRONT] = { -720, 330, 720, 670 },
		[V_REAR] = { -700, 322, 700, 670 } };
	int32_t g = -target_height(TG_CAR);
	int bx0 = px_x(v, ux(v, band[vw][0])), bx1 = px_x(v, ux(v, band[vw][2]));
	int by0 = px_y(v, ur(v, band[vw][3])), by1 = px_y(v, ur(v, band[vw][1]));
	if (bx1 < bx0) {
		int t = bx0;
		bx0 = bx1;
		bx1 = t;
	}
	bx0 = bx0 > vclip[0] ? bx0 : vclip[0];
	by0 = by0 > vclip[1] ? by0 : vclip[1];
	bx1 = bx1 < vclip[0] + vclip[2] ? bx1 : vclip[0] + vclip[2];
	by1 = by1 < vclip[1] + vclip[3] ? by1 : vclip[1] + vclip[3];
	if (bx1 <= bx0 || by1 <= by0)
		return;
	gfx_clip(bx0, by0, bx1 - bx0, by1 - by0);
	bool down = rd_down(now);
	int32_t c = nav_cos_q14(RD_LEAN), s = nav_sin_q14(RD_LEAN);
	int32_t ha = down ? RD_SLUMP : RD_HEAD, hc = nav_cos_q14(ha), hs = nav_sin_q14(ha);
	int32_t nx = RD_HIP_X - (RD_NECK + 500) * s / 16384, ny = RD_HIP_Y + (RD_NECK + 500) * c / 16384;
	const int16_t *arm = rd_arm[seat];
	int32_t sx, sy;
	rd_pt(30, 230, false, false, &sx, &sy);		// its shoulder
	if (vw == V_SIDE) {
		int32_t mb[4] = { c, -s, s, c }, mh[4] = { hc, -hs, hs, hc };
		if (seat == RD_DRIVER)
			rd_line(v, 650, 1240, 730, 860, 34, C_BLACK);	// the wheel's rim, edge on
		posed(v, rd_side_body, N_(rd_side_body), mb, RD_HIP_X - 500 * s / 16384, RD_HIP_Y + 500 * c / 16384 + g);
		posed(v, rd_side_head, N_(rd_side_head), mh, nx + RD_NECK * hs / 16384, ny - RD_NECK * hc / 16384 + g);
		rd_line(v, sx, sy, arm[0], arm[1], 130, C_LIZ);
		rd_line(v, arm[0], arm[1], arm[2], arm[3], 110, C_LIZ);
		rd_hand(v, arm[2], arm[3]);
		if (seat == RD_PASSENGER) {
			// the driver's seat between: its back's top and its headrest, the wheel
			static const shape_t near_seat[] = { Q_(C_BLACK, -202, 285, -2, 285, -37, 425, -237, 425),
				Q_(C_BLACK, -240, 445, -60, 445, -60, 625, -240, 625), L_(C_BLACK, 650, 515, 730, 135, 34) };
			shapes_as(v, near_seat, N_(near_seat), g, 65536, false);
		}
		static const shape_t pillar[] = { Q_(C_BLACK, -140, 285, -140, 664, -260, 664, -260, 285) };
		shapes_as(v, pillar, 1, g, 65536, false);
		if (!car.comp_ms[VC_WIN_NF]) {
			static const shape_t shine[] = { L_(C_SKY | SH_SOFT, 620, 320, 400, 610, 34),
				L_(C_SKY | SH_SOFT, 520, 320, 440, 430, 18) };
			shapes_as(v, shine, N_(shine), g, 65536, false);
		}
		if (!car.comp_ms[VC_WIN_NR]) {
			static const shape_t shine[] = { L_(C_SKY | SH_SOFT, -480, 320, -690, 620, 34) };
			shapes_as(v, shine, 1, g, 65536, false);
		}
	} else {
		// head on its middle across is the seat's; from behind, the other way round
		int32_t xc = rd_mid[seat] - 900, mb[4] = { 16384, 0, 0, c }, mh[4] = { 16384, 0, 0, hc };
		if (vw == V_REAR)
			xc = -xc;
		posed(v, vw == V_FRONT ? rd_front_body : rd_rear_body, vw == V_FRONT ? N_(rd_front_body) : N_(rd_rear_body),
		      mb, xc, RD_HIP_Y + 500 * c / 16384 + g);
		posed(v, vw == V_REAR ? rd_rear_head : down ? rd_crown : rd_front_head,
		      vw == V_REAR ? N_(rd_rear_head) : down ? N_(rd_crown) : N_(rd_front_head), mh, xc,
		      ny - RD_NECK * hc / 16384 + g);
		// its arms: down from the shoulders to the elbows, the forearms in to the wheel's rim (round its hub,
		// the hands on it) or its knees
		for (int k = -1; k <= 1; k += 2)
			rd_line(v, xc + k * 352, sy, xc + k * 410, arm[1], 130, C_LIZ);
		if (vw == V_FRONT && seat == RD_DRIVER) {
			for (int a = 0; a < 360; a += 30)
				rd_line(v, -370 + 130 * nav_cos_q14(a) / 16384, 1133 + 98 * nav_sin_q14(a) / 16384,
					-370 + 130 * nav_cos_q14(a + 30) / 16384, 1133 + 98 * nav_sin_q14(a + 30) / 16384, 30,
					C_BLACK);
			rd_line(v, -370, 1133, -370, 1035, 26, C_BLACK);
			rd_line(v, -370, 1133, -490, 1110, 26, C_BLACK);
			rd_line(v, -370, 1133, -250, 1110, 26, C_BLACK);
		}
		for (int k = -1; k <= 1; k += 2) {
			rd_line(v, xc + k * 410, arm[1], xc + k * arm[4], arm[3], 110, C_LIZ);
			if (vw == V_FRONT)
				rd_hand(v, xc + k * arm[4], arm[3]);
		}
		if (vw == V_FRONT) {
			static const shape_t front_in[] = { Q_(C_BLACK, -705, 272, 705, 272, 692, 330, -692, 330),
				Q_(C_BLACK, -70, 592, 70, 592, 70, 640, -70, 640),
				L_(C_BLACK | SH_SOFT, -620, 282, -110, 302, 14), L_(C_BLACK | SH_SOFT, 60, 282, 580, 302, 14) };
			shapes_as(v, front_in, N_(front_in), g, 65536, false);
			if (!car.comp_ms[VC_WINDSHIELD]) {
				static const shape_t shine[] = { L_(C_SKY | SH_SOFT, 380, 320, 170, 640, 40),
					L_(C_SKY | SH_SOFT, 470, 330, 330, 540, 20) };
				shapes_as(v, shine, N_(shine), g, 65536, false);
			}
		} else {
			// the back seat's headrests, the third brake light (its own seat's lost in the dark cabin)
			static const shape_t rear_in[] = { Q_M(C_BLACK, 300, 400, 500, 400, 500, 482, 300, 482),
				Q_(C_RED, -120, 648, 120, 648, 120, 664, -120, 664) };
			shapes_as(v, rear_in, N_(rear_in), g, 65536, false);
			if (!car.comp_ms[VC_REAR_WINDOW]) {
				static const shape_t shine[] = { L_(C_SKY | SH_SOFT, -330, 350, -480, 640, 40) };
				shapes_as(v, shine, 1, g, 65536, false);
			}
		}
	}
	gfx_clip(vclip[0], vclip[1], vclip[2], vclip[3]);
}

// The car as it stands after its hits: holes with bare steel round them (none in plastic), a windshield's star of
// cracks, a side or rear window gone, broken lights, a tire going flat (the car settles as it does), steam out of
// a holed radiator after a while, fuel and coolant dripping into puddles
static void draw_car(const view_t *v, const cview_t *c, uint32_t now)
{
	uint8_t vw = view_of(TG_CAR);
	int32_t g = -target_height(TG_CAR);
	// a flat tire lets its corner down 65 mm, its rim most of the way to the ground: the car leans toward it, from the
	// side toward the flat end (the near side's tires the most of it), from the ends toward the flat side (the near
	// end's the most)
	int32_t dn[VC_TIRE_RR - VC_TIRE_LF + 1];
	for (uint8_t t = VC_TIRE_LF; t <= VC_TIRE_RR; t++)
		dn[t - VC_TIRE_LF] = 65 * car_done_q8(t, now, (uint32_t)car.flat_s[t] * 1000u) / 256;
#define DN(t) dn[(t) - VC_TIRE_LF]
	int32_t d0, d1;		// the drop at the figure's left and right axle or wheel, mm
	if (vw == V_SIDE) {
		d0 = (2 * DN(VC_TIRE_RR) + DN(VC_TIRE_LR)) / 3;
		d1 = (2 * DN(VC_TIRE_RF) + DN(VC_TIRE_LF)) / 3;
	} else if (vw == V_FRONT) {
		d0 = (2 * DN(VC_TIRE_RF) + DN(VC_TIRE_RR)) / 3;
		d1 = (2 * DN(VC_TIRE_LF) + DN(VC_TIRE_LR)) / 3;
	} else {
		d0 = (2 * DN(VC_TIRE_LR) + DN(VC_TIRE_LF)) / 3;
		d1 = (2 * DN(VC_TIRE_RR) + DN(VC_TIRE_RF)) / 3;
	}
#undef DN
	tilt.x0 = vw == V_SIDE ? -1350 : -790;
	tilt.x1 = -tilt.x0;
	tilt.d0 = d0;
	tilt.d1 = d1;
#define SY(x, y) tilt_y(x, y, g, 65536)
	shapes_as(v, c->fig, c->fig_n, g, 65536, false);
	static const int16_t win_nf[8] = { 880, 285, 360, 650, -140, 662, -140, 285 };
	static const int16_t win_nr[8] = { -260, 285, -260, 665, -800, 668, -1380, 300 };
	static const int16_t win_back[8] = { -700, 322, 700, 322, 580, 670, -580, 670 };
	if (vw == V_SIDE) {
		if (car.comp_ms[VC_WIN_NF])
			car_hole_window(v, win_nf, g);
		if (car.comp_ms[VC_WIN_NR])
			car_hole_window(v, win_nr, g);
	}
	if (vw == V_REAR && car.comp_ms[VC_REAR_WINDOW])
		car_hole_window(v, win_back, g);
	if (ball_rider() != RD_NONE)
		draw_rider(v, vw, ball_rider(), now);
	// the tires going flat: the tread spreads on the ground
	static const struct { uint8_t c, view; int16_t x, rx; } tire_at[] = {
		{ VC_TIRE_RF, V_SIDE, 1350, 330 }, { VC_TIRE_RR, V_SIDE, -1350, 330 },
		{ VC_TIRE_LF, V_FRONT, 790, 115 }, { VC_TIRE_RF, V_FRONT, -790, 115 },
		{ VC_TIRE_LR, V_REAR, -790, 115 }, { VC_TIRE_RR, V_REAR, 790, 115 },
	};
	for (unsigned k = 0; k < sizeof tire_at / sizeof tire_at[0]; k++) {
		if (tire_at[k].view != vw || !car.comp_ms[tire_at[k].c])
			continue;
		int32_t f = car_done_q8(tire_at[k].c, now, (uint32_t)car.flat_s[tire_at[k].c] * 1000u);
		t_ell(v, tire_at[k].x, g + 18, tire_at[k].rx + (int32_t)(tire_at[k].rx * f / 1500), 8 + 30 * f / 256,
		      col[C_BLACK]);
	}
	// broken lights: a star of cracks on the lens
	static const struct { uint8_t c, view; int16_t x, y; } light_at[] = {
		{ VC_LIGHT_RF, V_SIDE, 2180, 20 }, { VC_LIGHT_RR, V_SIDE, -2190, 130 },
		{ VC_LIGHT_LF, V_FRONT, 700, 15 }, { VC_LIGHT_RF, V_FRONT, -700, 15 },
		{ VC_LIGHT_LR, V_REAR, -710, 170 }, { VC_LIGHT_RR, V_REAR, 710, 170 },
	};
	for (unsigned k = 0; k < sizeof light_at / sizeof light_at[0]; k++) {
		if (light_at[k].view != vw || !car.comp_ms[light_at[k].c])
			continue;
		for (int r = 0; r < 5; r++) {
			int32_t a = r * 72 + 20;
			int32_t ex = light_at[k].x + 90 * nav_cos_q14(a) / 16384;
			t_line(v, light_at[k].x, SY(light_at[k].x, light_at[k].y), ex,
			       SY(ex, light_at[k].y + 60 * nav_sin_q14(a) / 16384), 6, col[C_BLACK]);
		}
	}
	// the holes
	for (uint8_t i = 0; i < sim.n; i++) {
		int32_t hx = sim.hit[i].x, hy = SY(hx, sim.hit[i].y);
		uint8_t k = car.kind[i];
		if (k == VK_WINDSHIELD) {
			// laminated glass holds: a star of cracks and a ring round the hole
			uint32_t hs = hash(i + 501u);
			for (int r = 0; r < 7; r++) {
				int32_t a = r * 51 + (int32_t)(hs >> (r * 3) & 31u), len = 60 + (int32_t)((hs >> (r * 4)) % 110u);
				t_line(v, hx, hy, hx + len * nav_cos_q14(a) / 16384, hy + len * nav_sin_q14(a) / 16384, 3,
				       col[C_WHITE]);
			}
			int pr = px_len(v, ur(v, 35));
			if (pr > 1)
				gfx_circle(px_x(v, ux(v, hx)), px_y(v, ur(v, hy)), pr, col[C_WHITE]);
			continue;
		}
		if (k == VK_WINDOW || k == VK_REAR_WINDOW)
			continue;	// the window fell out
		int px = px_x(v, ux(v, hx)), py = px_y(v, ur(v, hy)), r = px_len(v, ur(v, sim.hit[i].d / 2));
		bool metal = k != VK_BUMPER && k != VK_GRILLE && k != VK_HEADLIGHT && k != VK_TAILLIGHT && k != VK_TIRE &&
			k != VK_TREAD && k != VK_MIRROR;
		if (metal && r >= 1)
			gfx_disc(px, py, r + 1, col[C_STEEL]);	// the paint off round it
		gfx_disc(px, py, r, col[C_BLACK]);
		if (i + 1u == sim.n && v->kq > 0)
			gfx_circle(px, py, r + 3, col[C_RED]);
	}
	// steam from a holed radiator once the coolant is hot (2 s on), rising and spreading; the leaks' puddles
	if (car.comp_ms[VC_RADIATOR] && now - car.comp_ms[VC_RADIATOR] > 2000u && vw != V_REAR) {
		int32_t sx = vw == V_SIDE ? 2120 : 0, sy = vw == V_SIDE ? 120 : 100;
		for (int k = 0; k < 3; k++) {
			int32_t ph = (int32_t)((now - car.comp_ms[VC_RADIATOR] + (uint32_t)k * 500u) % 1500u);
			int32_t px = sx + (int32_t)(hash((uint32_t)k) % 120u) - 60;
			t_ell(v, px, SY(px, sy + ph * 400 / 1500), 60 + ph * 120 / 1500,
			      40 + ph * 80 / 1500, ph < 1000 ? col[C_WHITE] : col[C_SKY]);
		}
	}
	static const struct { uint8_t c; int16_t xs, xf; } leak_at[] = { { VC_FUEL, -850, 0 }, { VC_RADIATOR, 1950, 0 },
		{ VC_OIL, 1650, -50 }, { VC_BRAKE_FLUID, 1370, -450 } };
	for (unsigned k = 0; k < sizeof leak_at / sizeof leak_at[0]; k++) {
		if (!car.comp_ms[leak_at[k].c] || (vw == V_REAR && leak_at[k].c != VC_FUEL))
			continue;
		int32_t lx = vw == V_SIDE ? leak_at[k].xs : leak_at[k].xf, f = car_done_q8(leak_at[k].c, now, 60000u);
		int32_t drop = (int32_t)((now - car.comp_ms[leak_at[k].c]) % 700u) * 160 / 700;
		t_line(v, lx, g + 165 - drop, lx, g + 140 - drop, 8, col[C_HIDE2]);
		t_ell(v, lx, g + 4, 60 + 340 * f / 256, 12 + 30 * f / 256, col[C_HIDE2]);
	}
	tilt.x0 = tilt.x1 = 0;
#undef SY
}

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
	case TG_GEL:
		shapes(v, gel_block, sizeof gel_block / sizeof gel_block[0], -target_height(tg), 65536);
		gel_cracks(v);
		marks(v, 0, 0, 65536, 65536, false);
		break;
	case TG_CAR:
		xs_q16 = turned_q16(tg);
		draw_car(v, cv(tg), now);
		xs_q16 = 65536;
		break;
	default: {
		int32_t q = fall_q(now);
		xs_q16 = turned_q16(tg);
		const cview_t *c = cv(tg);
		if (c->fig != NULL)	// the birds drop (the magpie off its post), the rest go over
			shapes_as(v, c->fig, c->fig_n, -target_height(tg), q,
				  tg == TG_MAGPIE || tg == TG_MALLARD || tg == TG_GOOSE);
		marks(v, 0, 0, 65536, q, false);
		xs_q16 = 65536;
		break;
	}
	}
}

// A live target turned: each is drawn broadside, head on and going away; quartering, the broadside figure (the front
// one for the upright: Bigfoot, the alien, the reptilian) narrowed. Its width across (Q16) and a shot's path through
// it against that figure's, x 256
static bool upright(uint8_t tg)
{
	return tg == TG_BIGFOOT || tg == TG_ALIEN || tg == TG_REPTILE;
}

static bool live(uint8_t tg)
{
	return tg == TG_DEER || tg == TG_MAGPIE || tg == TG_RABBIT || upright(tg) || tg == TG_MALLARD || tg == TG_GOOSE;
}

// Turned as the menu's Live target row says: the live ones and the car
static bool turns(uint8_t tg)
{
	return live(tg) || tg == TG_CAR;
}

static bool quartering(void)
{
	uint8_t f = ball_facing();
	return f == FC_QUARTER_AWAY || f == FC_QUARTER_TO;
}

// The side it shows: V_*
static uint8_t view_of(uint8_t tg)
{
	uint8_t f = ball_facing();
	if (f == FC_AWAY)
		return V_REAR;
	if (upright(tg))
		return f == FC_BROADSIDE ? V_SIDE : V_FRONT;
	return f == FC_FACING ? V_FRONT : V_SIDE;
}

static bool drawn_from(uint8_t tg, uint8_t view);

static int32_t turned_q16(uint8_t tg)
{
	// not drawn from that side yet: its main figure narrowed
	static const int32_t side[FC_COUNT] = { 65536, 46341, 46341, 22000, 22000 };
	static const int32_t front[FC_COUNT] = { 26000, 46341, 46341, 65536, 65536 };
	uint8_t f = ball_facing();
	if (!turns(tg))
		return 65536;
	if (quartering())
		return 46341;
	if (drawn_from(tg, view_of(tg)))
		return 65536;
	return upright(tg) ? front[f] : side[f];
}

static int32_t path_q8(uint8_t tg)
{
	static const int16_t side[FC_COUNT] = { 256, 362, 362, 800, 800 };
	static const int16_t front[FC_COUNT] = { 330, 300, 300, 256, 256 };
	uint8_t f = ball_facing();
	if (!turns(tg))
		return 256;
	if (quartering())
		return upright(tg) ? 300 : 362;
	if (drawn_from(tg, view_of(tg)))
		return 256;
	return upright(tg) ? front[f] : side[f];
}

// A strike's place across, back in the target's own (unturned) frame
static int32_t unturn(uint8_t tg, int32_t x)
{
	return (int32_t)((int64_t)x * 65536 / turned_q16(tg));
}

static bool vital(uint8_t tg, int32_t x, int32_t y);

// Where a strike counts on each target: true on it, and the zone (animals: 2 vitals, 1 elsewhere on it)
static bool on_target(uint8_t tg, int32_t x, int32_t y, uint8_t *zone)
{
	*zone = 1;
	const cview_t *c = cv(tg);
	if (c->fig != NULL) {
		if (!shapes_hit(c->fig, c->fig_n, x, y))
			return false;
		*zone = vital(tg, x, y) ? 2 : 1;
		return true;
	}
	switch (tg) {
	case TG_RINGS:
		return x >= -300 && x <= 300 && y >= -300 && y <= 300;
	case TG_GRID_CM:
	case TG_GRID_IN:
		return x >= -230 && x <= 230 && y >= -230 && y <= 230;
	case TG_GONG:
		return (int64_t)x * x + (int64_t)y * y <= 152 * 152;
	case TG_GEL:
		return x >= -GEL_HALF && x <= GEL_HALF && y >= -GEL_HALF && y <= GEL_HALF;
	case TG_IPSC:
		return (x >= -225 && x <= 225 && y >= -290 && y <= 140) || (y > 140 && y <= 290 && x * 150 >= -(225 * 150) +
			(y - 140) * 145 && x * 150 <= 225 * 150 - (y - 140) * 145) || (x >= -75 && x <= 75 && y > 290 &&
			y <= 440);
	default:
		return false;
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

// --- A pistol's iron sights: a Glock's, seen from behind held out at arm's length ---

#define IRON_EYE_MM	600		// the eye behind the rear sight, arms out
#define IRON_RADIUS_MM	165		// the sight radius: the front sight past the rear (a Glock 17's)
#define IRON_SLIDE	18600		// the slide's length, 0.01 mm (a Glock 17's 186 mm)
// What the pistol turns about in the recoil, between the web of the hand and the wrists: 80 mm under the rear
// sight's top and 40 mm behind it, 0.01 mm (a pistol red dot's window rises about a third of its height as the dot
// leaves it upward)
#define IRON_WRIST_Y	(-8000)
#define IRON_WRIST_Z	(-4000)

// The pistol in the hands as the recoil has it: the muzzle flipped up about the wrists, the slide run back on the frame
typedef struct {
	int ax, ay;		// the mark: the front post's top center at rest, level with the rear sight's top
	int32_t kq;		// the view's scale: pixels a microradian, Q16
	int32_t s14, c14;	// the flip: its sine and cosine, Q14
	int32_t slide;		// the slide back from battery, 0.01 mm
} gun_t;

// A length (0.01 mm) at a distance as pixels, given q: pixels a 0.01 mm there, Q16
static int at_q(int32_t mm100, int32_t q)
{
	return (int)(((int64_t)mm100 * q + 32768) >> 16);
}

// A rectangle with its corners rounded r pixels
static void rrect(int x, int y, int w, int h, int r, color_t c)
{
	if (2 * r > w)
		r = w / 2;
	if (2 * r > h)
		r = h / 2;
	gfx_fill(x + r, y, w - 2 * r, h, c);
	if (r < 1)
		return;
	gfx_fill(x, y + r, r, h - 2 * r, c);
	gfx_fill(x + w - r, y + r, r, h - 2 * r, c);
	gfx_disc(x + r, y + r, r, c);
	gfx_disc(x + w - r - 1, y + r, r, c);
	gfx_disc(x + r, y + h - r - 1, r, c);
	gfx_disc(x + w - r - 1, y + h - r - 1, r, c);
}

// A point on the pistol, 0.01 mm from the rear sight's top (x right, y up, z on along the bore), to the screen as the
// recoil has it, run back with the slide if it is on it. Returns its distance from the eye, 0.01 mm
static int32_t gun_at(const gun_t *g, int32_t x, int32_t y, int32_t z, bool slide, int *sx, int *sy)
{
	if (slide)
		z -= g->slide;
	int32_t py = y - IRON_WRIST_Y, pz = z - IRON_WRIST_Z;
	int32_t ey = IRON_WRIST_Y + (int32_t)(((int64_t)py * g->c14 + (int64_t)pz * g->s14) >> 14);
	int32_t ez = IRON_EYE_MM * 100 + IRON_WRIST_Z + (int32_t)(((int64_t)pz * g->c14 - (int64_t)py * g->s14) >> 14);
	if (ez < 10000)
		ez = 10000;
	*sx = g->ax + (int)(((int64_t)x * 1000000 / ez * g->kq + 32768) >> 16);
	*sy = g->ay - (int)(((int64_t)ey * 1000000 / ez * g->kq + 32768) >> 16);
	return ez;
}

// A flat face of the slide between four of its points, in order round it
static void gun_quad(const gun_t *g, const int32_t p[4][3], color_t c)
{
	int x[4], y[4];
	for (int k = 0; k < 4; k++)
		gun_at(g, p[k][0], p[k][1], p[k][2], true, &x[k], &y[k]);
	gfx_quad(x[0], y[0], x[1], y[1], x[2], y[2], x[3], y[3], c);
}

// A face of the slide's lying flat at height y: x0 to x1 across, z0 to z1 along
static void gun_flat(const gun_t *g, int32_t x0, int32_t x1, int32_t y, int32_t z0, int32_t z1, color_t c)
{
	const int32_t p[4][3] = { { x0, y, z0 }, { x1, y, z0 }, { x1, y, z1 }, { x0, y, z1 } };
	gun_quad(g, p, c);
}

// The slide from above, as the flip shows it: at rest only its top's edges beside the rear sight, the rest hidden
// behind the rear sight and along the sights' line; flipped up its top runs up from the rear sight to its front,
// the front sight standing on it (a Glock's: its top flat, the edges rounded off, the ejection port cut in on the
// right over the barrel's hood). Drawn far to near, so each part covers what it hides
static void slide_top(const gun_t *g)
{
	int32_t z1 = IRON_SLIDE - 600;			// its front, the front sight 165 mm past the rear's notch
	const int32_t lb[4][3] = { { -1275, -780, 0 }, { -975, -480, 0 }, { -975, -480, z1 }, { -1275, -780, z1 } };
	const int32_t rb[4][3] = { { 975, -480, 0 }, { 1275, -780, 0 }, { 1275, -780, z1 }, { 975, -480, z1 } };
	gun_quad(g, lb, col[C_STEEL]);			// the rounded edges, turned from the sky
	gun_quad(g, rb, col[C_STEEL]);
	gun_flat(g, -975, 975, -480, 0, z1, col[C_SKY2]);	// the flat top, lit by the sky
	// the ejection port over the chamber, cut through the top's right side and its rounded edge; the barrel's hood
	// in it
	const int32_t port[4][3] = { { 975, -480, 6300 }, { 1275, -780, 6300 }, { 1275, -780, 10100 }, { 975, -480, 10100 } };
	gun_quad(g, port, col[C_BLACK]);
	gun_flat(g, -100, 975, -480, 6300, 10100, col[C_BLACK]);
	gun_flat(g, 60, 975, -480, 6550, 10000, col[C_GRIP]);
	// the front sight: a post 3.6 mm wide and 6 mm long, black, the white dot on its back face 1.8 mm under its top
	int32_t zf = IRON_RADIUS_MM * 100;
	gun_flat(g, -180, 180, 0, zf, zf + 600, col[C_BLACK]);
	const int32_t post[4][3] = { { -180, 0, zf }, { 180, 0, zf }, { 180, -480, zf }, { -180, -480, zf } };
	gun_quad(g, post, col[C_BLACK]);
	int dx, dy;
	int32_t dz = gun_at(g, 0, -180, zf, true, &dx, &dy);
	int32_t qd = (int32_t)((int64_t)g->kq * 1000000 / dz);
	int rd = at_q(80, qd);
	gfx_ellipse(dx, dy, rd, rd * g->c14 / 16384, col[C_WHITE]);
	// the rear sight's top, either side of its notch, and the notch's floor
	gun_flat(g, -780, -215, 0, 0, 900, col[C_BLACK]);
	gun_flat(g, 215, 780, 0, 0, 900, col[C_BLACK]);
	gun_flat(g, -215, 215, -310, 0, 900, col[C_BLACK]);
}

// The pistol over the bottom of the view, its sights on the mark: at rest the front post's top center at the mark,
// level with the rear sight's top and centered in its notch (a center hold: the pistol's own zero,
// docs/spec/ballistics.md). Sizes are a Glock's in 0.01 mm, measured off the user's own: the slide's back face
// (silver), its black cover plate, the rear sight's white U round the notch, the front post's white dot, the frame's
// beavertail under the slide on the web of the hand. In the recoil the slide and the frame each go where g has them:
// the back face and the rear sight with the slide, the hands with the frame. w, bot: the view's width and bottom
static void pistol(const gun_t *g, int w, int bot)
{
	slide_top(g);
	// the slide's back face where the recoil has it: the rear sight's top on the screen, pixels a 0.01 mm across
	// at its distance and up it (foreshortened as the flip tips it back)
	int ax, st, hx, ht;
	int32_t qr = (int32_t)((int64_t)g->kq * 1000000 / gun_at(g, 0, 0, 0, true, &ax, &st));
	int32_t qv = (int32_t)((int64_t)qr * g->c14 / 16384);
	// ... and the frame's, which the hands hold
	int32_t qh = (int32_t)((int64_t)g->kq * 1000000 / gun_at(g, 0, 0, 0, false, &hx, &ht));
	int32_t qhv = (int32_t)((int64_t)qh * g->c14 / 16384);
	int nh = at_q(215, qr), nd = at_q(310, qv);	// the rear notch: half its width, its depth
	int rh = at_q(480, qv);				// the rear sight's height
	int sy = st + rh, sh = at_q(2650, qv), sb = sy + sh;	// the slide: its top (the rear sight's base), bottom
	int sw = at_q(1275, qr);				// ... half its width
	int hb = ht + at_q(480 + 2650, qhv);			// the frame under the slide's bottom
	// the beavertail: the frame's tang reaching back under the slide, a half ellipse seen from behind and above
	int bw = at_q(1230, qh), bd = at_q(860, qhv), bw2 = bw - at_q(120, qh);
	// the hands, a right-handed shooter's in the thumbs-forward grip: the web of the shooting hand pressed up under
	// the beavertail; its thumb high along the frame's left side, on the support hand's thumb and pointing at the
	// target (it hides the support thumb from here), the support hand's heel filling the grip's left side under them;
	// the back of the shooting hand round the right. At arm's length the view shows only their tops, the frame's dark
	// sides between them and the slide
	int fw = at_q(1500, qh);
	gfx_fill(hx - fw, hb, 2 * fw + 1, at_q(1300, qhv), col[C_FRAME]);
	for (int x = 0; x < w; x++) {
		int dx = x - hx, y;
		if (dx <= -bw)
			y = hb + at_q(1000, qhv);				// the thumb's root, the support hand's heel
		else if (dx < bw)
			y = hb + (int)((int64_t)bd * isqrt((int64_t)bw * bw - (int64_t)dx * dx) / bw) * 85 / 100;	// the web
		else
			y = hb + at_q(650, qhv) + (dx - bw) * 35 / 100;	// the back of the hand, falling away
		if (y < bot)
			gfx_vline(x, y, bot - y, col[C_SKIN]);
	}
	// the thumb: its back toward the eye, about round (20 by 17 mm), its top running forward to its tip, which
	// perspective draws up and in toward where the bore points (the thumb lies along it): the mark at rest, above it
	// in the flip
	int vy = g->ay - (int)(((int64_t)g->s14 * 1000000 / (g->c14 > 0 ? g->c14 : 1) * g->kq + 32768) >> 16);
	int tx = hx - at_q(2400, qh), ty = hb + at_q(870, qhv), trx = at_q(950, qh), try_ = at_q(850, qhv);
	int fx = tx + (g->ax - tx) * 9 / 100, fy = ty + (vy - ty) * 9 / 100;	// its tip, 60 mm on: 9 % nearer
	int frx = trx * 91 / 100, fry = try_ * 91 / 100;
	gfx_ellipse(fx, fy, frx, fry, col[C_SKIN]);
	gfx_quad(tx - trx, ty, fx - frx, fy, fx + frx, fy, tx + trx, ty, col[C_SKIN]);
	gfx_ellipse(tx, ty, trx, try_, col[C_WOOD]);		// the knuckle's edge: its back from its top
	gfx_ellipse(tx, ty + 2, trx, try_ - 1, col[C_SKIN]);
	gfx_vline(tx + trx, ty, bot - ty, col[C_WOOD]);	// its side against the web
	// the web's crease under the tang
	for (int dx = -bw + 2; dx < bw - 1; dx++) {
		int rim = (int)((int64_t)bd * isqrt((int64_t)bw * bw - (int64_t)dx * dx) / bw);
		gfx_vline(hx + dx, hb + rim, 2, col[C_WOOD]);
	}
	for (int dx = -bw + 1; dx < bw; dx++) {
		int rim = (int)((int64_t)bd * isqrt((int64_t)bw * bw - (int64_t)dx * dx) / bw);
		gfx_vline(hx + dx, hb, rim, col[C_FRAME]);
		if (dx > -bw2 && dx < bw2) {
			// its rounded top lit: a band under the slide, its edge catching the light
			int lit = (int)((int64_t)bd * isqrt((int64_t)bw2 * bw2 - (int64_t)dx * dx) / bw2) * 62 / 100;
			gfx_vline(hx + dx, hb, lit, col[C_GRIP]);
			gfx_pixel(hx + dx, hb + lit, col[C_STEEL]);
		}
	}
	// the slide's back face, rounded over the top; the black cover plate with its round tab on the right
	rrect(ax - sw, sy, 2 * sw + 1, sh, at_q(300, qr), col[C_STEEL]);
	gfx_fill(ax - sw, sb - at_q(300, qv), 2 * sw + 1, at_q(300, qv), col[C_STEEL]);
	int cw = at_q(850, qr), cy = sy + at_q(570, qv);
	rrect(ax - cw, cy, 2 * cw + 1, at_q(1460, qv), at_q(240, qr), col[C_BLACK]);
	gfx_disc(ax + cw, sy + at_q(1130, qv), at_q(170, qr), col[C_BLACK]);
	// its open bottom: the frame's rails and the locking block in the dark behind, and the rails' ends either side
	int ow = at_q(835, qr), oh = at_q(420, qv);
	gfx_fill(ax - ow, sb - oh, 2 * ow + 1, oh, col[C_BLACK]);
	gfx_fill(ax - ow + at_q(120, qr), sb - at_q(320, qv), ow - at_q(220, qr), at_q(180, qv), col[C_GRIP]);
	gfx_fill(ax + at_q(160, qr), sb - at_q(300, qv), ow - at_q(280, qr), at_q(160, qv), col[C_GRIP]);
	gfx_fill(ax - sw, sb - at_q(160, qv), at_q(240, qr), at_q(160, qv), col[C_GRIP]);
	gfx_fill(ax + sw - at_q(240, qr) + 1, sb - at_q(160, qv), at_q(240, qr), at_q(160, qv), col[C_GRIP]);
	// the rear sight: a black trapezoid on the slide, open over its notch; a white U round the notch
	int tw = at_q(780, qr), bwr = at_q(910, qr);
	gfx_quad(ax - tw, st, ax - nh - 1, st, ax - nh - 1, sy - 1, ax - bwr, sy - 1, col[C_BLACK]);
	gfx_quad(ax + nh + 1, st, ax + tw, st, ax + bwr, sy - 1, ax + nh + 1, sy - 1, col[C_BLACK]);
	gfx_fill(ax - nh, st + nd, 2 * nh + 1, rh - nd, col[C_BLACK]);
	int uo = at_q(445, qr), arm = at_q(130, qr), ut = st + at_q(100, qv), ub = st + at_q(460, qv);
	gfx_fill(ax - uo, ut, arm, ub - ut, col[C_WHITE]);
	gfx_fill(ax + uo - arm + 1, ut, arm, ub - ut, col[C_WHITE]);
	gfx_fill(ax - uo, st + at_q(350, qv), 2 * uo + 1, ub - st - at_q(350, qv), col[C_WHITE]);
}

// The recoil's pulse: u e^(1 - u), Q8, u = t / tau Q8: a jump up that peaks (256) at u = 1, then a slower fall back,
// all but gone by u = 7 (e^-u from 2^-(u log2 e), 2^-k/16 tabled)
static int32_t pulse_q8(int32_t u)
{
	static const uint32_t pow2[17] = { 65536, 62757, 60097, 57549, 55109, 52773, 50535, 48393, 46341, 44376, 42495,
		40693, 38968, 37316, 35734, 34219, 32768 };
	if (u <= 0)
		return 0;
	int32_t h = (int32_t)((int64_t)u * 23083 / 1000);	// u log2(e): 16ths of a halving, Q8
	int32_t n = h >> 8, f = h & 255, whole = n / 16, k = n % 16;
	if (whole > 15)
		return 0;
	int32_t e2 = (int32_t)((pow2[k] * 256u - (pow2[k] - pow2[k + 1]) * (uint32_t)f) / 256u) >> whole;	// e^-u, Q16
	return (int32_t)((int64_t)u * e2 * 178145 >> 32);	// e: 178145 in Q16
}

// Sine and cosine of an angle in 0.1 degree, Q14, between the whole degrees' as a straight line
static int32_t sin10_q14(int32_t d10)
{
	int32_t a = nav_sin_q14(d10 / 10), b = nav_sin_q14(d10 / 10 + 1);
	return a + (b - a) * (d10 % 10) / 10;
}

static int32_t cos10_q14(int32_t d10)
{
	int32_t a = nav_cos_q14(d10 / 10), b = nav_cos_q14(d10 / 10 + 1);
	return a + (b - a) * (d10 % 10) / 10;
}

// The pistol t ms after a shot. The muzzle flips up about the wrist and the shooter brings it back down: its peak at
// about 60 ms, when the slide has closed again, back on the mark in about 0.4 s (motion sensors on the rail: compact
// 9 mm pistols peak at 20 to 24 degrees in a two-handed grip, recovered in about 0.4 s). A full-size pistol's 9 mm 115
// gr load flips it about 18 degrees, other loads with their bullet's momentum. The slide runs back 34 mm in the first
// 11 ms and is home 20 ms later (a 9 mm pistol's, measured), too quick for more than a frame or two
static void gun_recoil(gun_t *g, uint32_t t)
{
	int32_t pk = (int32_t)(sim.muzzle_p * 180u / 2700u);	// the peak, 0.1 degree
	pk = pk < 10 ? 10 : pk > 450 ? 450 : pk;
	int32_t d10 = pk * pulse_q8((int32_t)(t * 256u / 60u)) / 256;
	g->s14 = sin10_q14(d10);
	g->c14 = cos10_q14(d10);
	if (t < 11u)
		g->slide = 3400 * nav_sin_q14((int32_t)t * 90 / 11) / 16384;
	else if (t < 31u)
		g->slide = 3400 * nav_cos_q14((int32_t)(t - 11u) * 90 / 20) / 16384;
	else
		g->slide = 0;
}

// --- A shotgun's bead and rib, looked down from the comb ---

// 0.01 mm from the eye: x right, y up, z on along the barrel. The rib's flat top 12 mm under the eye's level, 8 mm wide,
// from the barrel's breech (280 mm on) to the muzzle (990 mm: a 28 inch barrel); a 3.2 mm (1/8 in) brass bead at the
// muzzle and a 2 mm steel mid bead at 520 mm; the barrel 6 mm under the rib, 26 mm across at the breech and 20.5 at
// the muzzle; the receiver 32 mm across, its top 4 mm under the rib's, from 120 mm to the breech. Held this way the
// mid bead stands a little under the front one (a gun that shoots a little high), the rib narrowing up to them
#define RIB_E		1200
#define RIB_W		400		// half the rib's width
#define RIB_Z0		28000
#define RIB_Z1		99000
#define BEAD_D		320
#define MID_Z		52000
#define MID_D		200
#define RCV_Z0		12000

typedef struct {
	int ax, ay;		// the front bead's top on the screen: on the mark
	int32_t kq;		// pixels a microradian, Q16
} rib_t;

// A point to the screen: the line of sight runs from the eye over the front bead's top
static void rib_at(const rib_t *r, int32_t x, int32_t y, int32_t z, int *sx, int *sy)
{
	const int32_t los = (int32_t)((int64_t)(RIB_E - BEAD_D) * 1000000 / RIB_Z1);
	int32_t ux = (int32_t)((int64_t)x * 1000000 / z), uy = (int32_t)((int64_t)y * 1000000 / z) + los;
	*sx = r->ax + (int)(((int64_t)ux * r->kq + 32768) >> 16);
	*sy = r->ay - (int)(((int64_t)uy * r->kq + 32768) >> 16);
}

// A face lying flat at height y: x0 to x1 across at z0, x2 to x3 at z1 (a taper)
static void rib_flat(const rib_t *r, int32_t x0, int32_t x1, int32_t x2, int32_t x3, int32_t y, int32_t z0, int32_t z1,
		     color_t c)
{
	int px[4], py[4];
	rib_at(r, x0, y, z0, &px[0], &py[0]);
	rib_at(r, x1, y, z0, &px[1], &py[1]);
	rib_at(r, x3, y, z1, &px[2], &py[2]);
	rib_at(r, x2, y, z1, &px[3], &py[3]);
	gfx_quad(px[0], py[0], px[1], py[1], px[2], py[2], px[3], py[3], c);
}

// A bead of diameter d sitting on the rib at z: lit from above, a glint
static void rib_bead(const rib_t *r, int32_t z, int32_t d, color_t c)
{
	int bx, by;
	rib_at(r, 0, -RIB_E + d / 2, z, &bx, &by);
	int rad = (int)(((int64_t)d / 2 * 1000000 / z * r->kq + 32768) >> 16);
	if (rad < 1)
		rad = 1;
	gfx_disc(bx, by, rad, col[C_FRAME]);
	gfx_disc(bx, by - (rad > 1), rad - (rad > 1), c);
	gfx_pixel(bx - rad / 3, by - rad / 2, col[C_WHITE]);
}

// The gun under the view, the front bead's top on the mark (ax, ay): the receiver's top running off the bottom, the
// blued barrel beside and under the rib, the rib's matte top with its cross grooves and lit edges, the mid bead,
// the brass bead
static void shotgun_rib(int ax, int ay, int32_t kq)
{
	rib_t r = { ax, ay, kq };
	// the palette's own colors only (scope_draw keeps them): a mix would take the nearest, the sky's
	color_t blue = col[C_FRAME], lit = col[C_GRIP], dull = col[C_GRIP], edge = col[C_STEEL];
	// the barrel: its widest at its axis, then the sky caught in a stripe either side of the rib where its top
	// curves away
	rib_flat(&r, -1300, 1300, -1025, 1025, -RIB_E - 600 - 1150, RIB_Z0, RIB_Z1, blue);
	rib_flat(&r, -950, -600, -760, -480, -RIB_E - 600, RIB_Z0, RIB_Z1, lit);
	rib_flat(&r, 600, 950, 480, 760, -RIB_E - 600, RIB_Z0, RIB_Z1, lit);
	// the receiver from below the view up to the breech, its top flat and lit, its front edge
	rib_flat(&r, -1600, 1600, -1600, 1600, -RIB_E - 400, RCV_Z0, RIB_Z0, blue);
	rib_flat(&r, -900, 900, -900, 900, -RIB_E - 400, RCV_Z0, RIB_Z0, dull);
	int fx0, fy0, fx1, fy1;
	rib_at(&r, -1600, -RIB_E - 400, RIB_Z0, &fx0, &fy0);
	rib_at(&r, 1600, -RIB_E - 400, RIB_Z0, &fx1, &fy1);
	gfx_line(fx0, fy0, fx1, fy1, 1, col[C_BLACK]);
	// the rib's top, matte, and its edges catching the light
	rib_flat(&r, -RIB_W, RIB_W, -RIB_W, RIB_W, -RIB_E, RIB_Z0, RIB_Z1, col[C_BLACK]);
	for (int side = -1; side <= 1; side += 2) {
		int x0, y0, x1, y1;
		rib_at(&r, side * RIB_W, -RIB_E, RIB_Z0, &x0, &y0);
		rib_at(&r, side * RIB_W, -RIB_E, RIB_Z1, &x1, &y1);
		gfx_line(x0, y0, x1, y1, 1, edge);
	}
	// cross grooves every 15 mm, where they stand 2 pixels apart or more
	int last = -1000;
	for (int32_t z = RIB_Z0 + 1500; z < RIB_Z1 - 750; z += 1500) {
		int x0, y0, x1, y1;
		rib_at(&r, -RIB_W + 60, -RIB_E, z, &x0, &y0);
		rib_at(&r, RIB_W - 60, -RIB_E, z, &x1, &y1);
		if (last - y0 < 2 && last != -1000)
			continue;
		last = y0;
		gfx_hline(x0, y0, x1 - x0 + 1, blue);
	}
	rib_bead(&r, MID_Z, MID_D, col[C_STEEL]);
	rib_bead(&r, RIB_Z1, BEAD_D, col[C_YELLOW]);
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
	if (s->flags & (OPT_LRF | OPT_DOT | OPT_IRON))
		return;		// a hold scope, a red dot or iron sights: no turrets dialed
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
#define W_PING	0x04u
#define W_SEG	0x08u	// it split in three: three channels, the deepest pen, the others 80 and 60 % of it

// The bullet's build from its load's name: how fast it must be going to open, how far it opens, how deep it goes.
// A pistol's hollow point opens at a pistol's speed, over a narrower span under it (published 10 % gelatin: a 9 mm
// 124 gr JHP at 1150 fps about 38 cm and 1.6 times; its FMJ goes 70 to 85 cm, a .45's 230 gr FMJ about 75). Rimfire:
// a lead hollow point opens from about 1100 fps to half again its width and sheds lead (a Stinger at 1640 fps goes
// 10 to 15 cm, a Velocitor 20 to 25); a lead round nose barely deforms (30 cm or so); CCI's segmented hollow point
// splits in three equal pieces 3 to 4 cm in, each its own channel, the deepest about 16 cm at 1235 fps (published
// 10 % gelatin: 16, 13 and 9.5 cm; 13 to 25 cm in others)
enum { BT_SOFT, BT_BONDED, BT_TIPPED, BT_MONO, BT_FMJ, BT_MATCH, BT_PELLET, BT_SLUG, BT_SHOT, BT_JHP, BT_RHP, BT_LRN,
	BT_SEG, BT_AP };
static const struct {
	uint16_t v_open;	// fps: under it the bullet opens less, not at all ramp fps under
	uint16_t ramp;
	uint8_t exp10;		// fully open: its diameter over the bore's, x10
	uint8_t pen10;		// penetration against a soft point's, x10
} bt[] = { [BT_SOFT] = { 1800, 600, 20, 10 }, [BT_BONDED] = { 1800, 600, 18, 12 },
	[BT_TIPPED] = { 1600, 600, 22, 8 }, [BT_MONO] = { 1900, 600, 20, 13 }, [BT_FMJ] = { 9999, 600, 10, 16 },
	[BT_MATCH] = { 2400, 600, 14, 13 }, [BT_PELLET] = { 9999, 600, 11, 5 }, [BT_SLUG] = { 800, 600, 13, 8 },
	[BT_SHOT] = { 9999, 600, 10, 14 }, [BT_JHP] = { 950, 250, 16, 18 }, [BT_RHP] = { 1250, 300, 15, 8 },
	[BT_LRN] = { 9999, 600, 10, 8 }, [BT_SEG] = { 9999, 600, 10, 11 }, [BT_AP] = { 9999, 600, 10, 18 } };

static uint8_t bullet_type(void)
{
	if (ball_shotgun())
		return ball_p[BP_SHOT] == SHOT_SLUG ? BT_SLUG : BT_SHOT;
	if (ball_p[BP_LOAD] < 0)
		return BT_SOFT;		// one's own load: taken as a soft point
	const char *n = ammo_loads[ball_p[BP_LOAD]].name;
	uint8_t cal = ammo_loads[ball_p[BP_LOAD]].cal;
	bool rim = cal == AMMO_CAL_22LR || cal == AMMO_CAL_22WMR || cal == AMMO_CAL_17HMR;
	if (rim && strstr(n, "Seg") != NULL)
		return BT_SEG;
	if (rim && strstr(n, "LRN") != NULL)
		return BT_LRN;
	if (rim && strstr(n, " HP") != NULL)
		return BT_RHP;		// a rimfire's lead hollow point (not its jacketed ones)
	static const struct { const char *k; uint8_t t; } keys[] = { { "API", BT_AP }, { "Slug", BT_SLUG }, { "H&N", BT_PELLET },
		{ "FMJ", BT_FMJ }, { "Match", BT_MATCH }, { "Scenar", BT_MATCH }, { "A-MAX", BT_MATCH },
		{ "CX", BT_MONO }, { "TTSX", BT_MONO }, { "Barnes", BT_MONO }, { "Powerhead", BT_MONO },
		{ "Partition", BT_BONDED }, { "AccuBond", BT_BONDED }, { "Accubond", BT_BONDED }, { "Bonded", BT_BONDED },
		{ "Ascent", BT_BONDED }, { "Fusion", BT_BONDED }, { "Interbond", BT_BONDED }, { "ELD", BT_TIPPED },
		{ "V-Max", BT_TIPPED }, { "Tip", BT_TIPPED }, { "SST", BT_TIPPED }, { "VNT", BT_TIPPED }, { "JHP", BT_JHP },
		{ "XTP", BT_JHP } };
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
		[AMMO_CAL_300BLK] = 78, [AMMO_CAL_22AIR] = 55, [AMMO_CAL_50BMG] = 130, [AMMO_CAL_9MM] = 90,
		[AMMO_CAL_45ACP] = 115, [AMMO_CAL_22LR] = 57, [AMMO_CAL_22WMR] = 57, [AMMO_CAL_17HMR] = 44 };
	if (ball_shotgun())
		return (uint8_t)(shot_diam_um((uint8_t)ball_p[BP_SHOT]) / 100u > 255u ? 255u :
				 shot_diam_um((uint8_t)ball_p[BP_SHOT]) / 100u);
	if (ball_p[BP_LOAD] < 0)
		return (uint8_t)(ball_p[BP_BDIA] * 254 / 1000);
	return d[ammo_loads[ball_p[BP_LOAD]].cal];
}

// Each creature's organs from each side, as ellipses on its figure (mm) with the depth along a shot's path they span.
// What is known of game animals; for the cryptids what their witnesses describe; for the little green men, their
// witnesses' shots that rang off them "like a bucket" (the 1955 Kelly-Hopkinsville account) and the lore of a large
// brain over a small body

// The red stag broadside: the paunch filling the belly, the liver against the diaphragm, the lungs before it (the
// big lobe reaching back under the spine), the heart low behind the elbow, the aorta up from it and back under the
// spine, the carotids and jugulars down the throat; the spine along the back, dipping before the withers to the base
// of the neck and up through it to the skull; the shoulder blade over the front of the lungs
static const organ_t o_deer_side[] = { { TRN(BALL_ORGAN_GUT, "Gut"), -290, -90, 300, 190, 20, 330, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 90, -150, 120, 110, 60, 300, C_HIDE, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 190, 70, 150, 95, 60, 300, C_HIDE2, OK_LUNGS },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 330, -40, 160, 150, 40, 320, C_HIDE2, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 390, -215, 70, 75, 130, 240, C_RED, OK_HEART },
	{ TRX(BALL_ORGAN_AORTA, "Aorta"), 360, -30, 30, 110, 140, 220, C_RED | OC_LINE, OK_HEART },
	{ TRX(BALL_ORGAN_AORTA, "Aorta"), -80, 120, 380, 20, 150, 210, C_RED | OC_LINE, OK_HEART },
	{ TRX(BALL_ORGAN_ARTERIES, "Arteries"), 720, 155, 45, 50, 60, 200, C_RED | OC_LINE, OK_HEART },
	{ TRX(BALL_ORGAN_ARTERIES, "Arteries"), 860, 335, 40, 50, 50, 180, C_RED | OC_LINE, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), -120, 175, 640, 35, 140, 220, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 530, 165, 55, 45, 120, 240, C_WHITE | OC_LINE, OK_CNS },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 650, 265, 50, 50, 110, 220, C_WHITE | OC_LINE, OK_CNS },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 760, 400, 45, 50, 100, 200, C_WHITE | OC_LINE, OK_CNS },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 860, 530, 40, 45, 90, 190, C_WHITE | OC_LINE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 985, 640, 55, 45, 40, 120, C_HIDE2, OK_CNS },
	{ TRN(BALL_ORGAN_SHOULDER, "Shoulder"), 450, 50, 120, 210, 0, 60, C_WHITE, OK_MEAT } };
// Head on, deep from his chest: the windpipe and the big arteries up the front of the neck with the spine behind
// them, the heart low and a little left behind the brisket, the lungs either side, the liver and the paunch behind
// them; the spine the length of the back; the shoulders either side
static const organ_t o_deer_front[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 0, -110, 250, 190, 600, 1300, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 60, -150, 150, 120, 480, 650, C_HIDE, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -130, -10, 115, 190, 80, 600, C_HIDE2, OK_LUNGS },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 130, -10, 115, 190, 80, 600, C_HIDE2, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), -25, -205, 75, 85, 150, 330, C_RED, OK_HEART },
	{ TRX(BALL_ORGAN_AORTA, "Aorta"), -10, -50, 28, 100, 220, 330, C_RED, OK_HEART },
	{ TRX(BALL_ORGAN_AORTA, "Aorta"), 0, 115, 24, 24, 300, 1300, C_RED, OK_HEART },
	{ TRX(BALL_ORGAN_ARTERIES, "Arteries"), -50, 330, 30, 150, 20, 200, C_RED, OK_HEART },
	{ TRX(BALL_ORGAN_ARTERIES, "Arteries"), 50, 330, 30, 150, 20, 200, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 0, 260, 45, 110, 100, 350, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 0, 175, 45, 38, 300, 1450, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 655, 55, 50, 60, 200, C_HIDE2, OK_CNS },
	{ TRN(BALL_ORGAN_SHOULDER, "Shoulder"), -205, 30, 85, 200, 0, 150, C_WHITE, OK_MEAT },
	{ TRN(BALL_ORGAN_SHOULDER, "Shoulder"), 205, 30, 85, 200, 0, 150, C_WHITE, OK_MEAT } };
// Going away, deep from his rump: the hips, the paunch filling the belly, the liver, the lungs and the heart beyond
// them; the aorta and the spine the length of the back; the neck and the head over it
static const organ_t o_deer_rear[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 0, -110, 250, 190, 250, 950, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), -60, -150, 150, 120, 850, 1000, C_HIDE, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -130, -10, 115, 190, 900, 1400, C_HIDE2, OK_LUNGS },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 130, -10, 115, 190, 900, 1400, C_HIDE2, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 25, -205, 75, 85, 1150, 1330, C_RED, OK_HEART },
	{ TRX(BALL_ORGAN_AORTA, "Aorta"), 0, 115, 24, 24, 150, 1200, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 0, 175, 45, 38, 60, 1450, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 0, 420, 45, 130, 40, 160, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 650, 55, 50, 30, 120, C_HIDE2, OK_CNS },
	{ TRX(BALL_ORGAN_HIP, "Hip"), -150, 40, 110, 120, 0, 220, C_WHITE, OK_MEAT },
	{ TRX(BALL_ORGAN_HIP, "Hip"), 150, 40, 110, 120, 0, 220, C_WHITE, OK_MEAT } };
// The rabbit: the heart low behind the forelegs, the lungs over it, the liver, the gut filling the belly, the spine
// along the arched back, the brain
static const organ_t o_rabbit_side[] = { { TRN(BALL_ORGAN_GUT, "Gut"), -40, -20, 75, 55, 10, 100, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 35, -10, 35, 30, 20, 90, C_HIDE2, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 70, 15, 35, 30, 10, 90, C_WHITE, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 80, -20, 16, 16, 35, 70, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), -10, 75, 130, 10, 40, 60, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 140, 65, 22, 18, 20, 60, C_WHITE, OK_CNS } };
static const organ_t o_rabbit_front[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 0, -30, 60, 50, 150, 280, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 0, -30, 40, 25, 120, 170, C_HIDE2, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -25, 0, 22, 28, 40, 130, C_WHITE, OK_LUNGS },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 25, 0, 22, 28, 40, 130, C_WHITE, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 5, -25, 16, 16, 60, 100, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 0, 70, 12, 12, 60, 300, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 60, 22, 18, 10, 50, C_WHITE, OK_CNS } };
static const organ_t o_rabbit_rear[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 0, -30, 60, 50, 20, 150, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 0, -30, 40, 25, 140, 190, C_HIDE2, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -25, 0, 22, 28, 170, 260, C_WHITE, OK_LUNGS },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 25, 0, 22, 28, 170, 260, C_WHITE, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), -5, -25, 16, 16, 200, 240, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 0, 70, 12, 12, 10, 300, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 60, 22, 18, 280, 320, C_WHITE, OK_CNS } };
// The magpie: the heart under the breast, the lungs against the back, the gut behind, the brain
static const organ_t o_magpie_side[] = { { TRN(BALL_ORGAN_GUT, "Gut"), -30, -15, 35, 25, 10, 50, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 20, 10, 25, 15, 10, 50, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 40, -15, 12, 14, 20, 40, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), -10, 30, 70, 6, 25, 35, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 80, 62, 14, 12, 10, 30, C_WHITE, OK_CNS } };
static const organ_t o_magpie_front[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 0, -30, 30, 25, 60, 120, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -18, 10, 15, 18, 20, 80, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 18, 10, 15, 18, 20, 80, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 0, -15, 12, 14, 30, 60, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 0, 20, 6, 6, 40, 150, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 60, 14, 12, 10, 30, C_WHITE, OK_CNS } };
static const organ_t o_magpie_rear[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 0, -30, 30, 25, 10, 60, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -18, 10, 15, 18, 40, 90, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 18, 10, 15, 18, 40, 90, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 0, -15, 12, 14, 60, 90, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 0, 20, 6, 6, 10, 150, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 62, 14, 12, 100, 130, C_WHITE, OK_CNS } };
// Bigfoot, as an ape: the heart a little left in the chest, the lungs either side, the liver, the gut low; the spine
// at the back; the brain under the crest; the shoulders
static const organ_t o_ape_front[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 0, -330, 280, 200, 40, 420, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), -110, -60, 160, 100, 80, 350, C_WOOD, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -170, 200, 140, 210, 60, 420, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 170, 200, 140, 210, 60, 420, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 60, 140, 80, 85, 150, 300, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 0, 100, 40, 600, 380, 470, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 540, 100, 90, 40, 200, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_SHOULDER, "Shoulder"), -430, 280, 120, 130, 0, 150, C_WHITE, OK_MEAT },
	{ TRN(BALL_ORGAN_SHOULDER, "Shoulder"), 430, 280, 120, 130, 0, 150, C_WHITE, OK_MEAT } };
static const organ_t o_ape_side[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 40, -300, 200, 200, 60, 540, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 40, -60, 160, 100, 100, 450, C_WOOD, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 20, 180, 200, 220, 80, 560, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 80, 140, 80, 85, 220, 380, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), -190, 100, 40, 550, 250, 350, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 120, 520, 100, 90, 40, 220, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_SHOULDER, "Shoulder"), -20, 280, 140, 140, 0, 150, C_WHITE, OK_MEAT } };
static const organ_t o_ape_rear[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 0, -330, 280, 200, 60, 440, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 110, -60, 160, 100, 130, 400, C_WOOD, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -170, 200, 140, 210, 60, 420, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 170, 200, 140, 210, 60, 420, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), -60, 140, 80, 85, 200, 350, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 0, 100, 40, 600, 30, 120, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 540, 100, 90, 40, 200, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_SHOULDER, "Shoulder"), -430, 280, 120, 130, 0, 150, C_WHITE, OK_MEAT },
	{ TRN(BALL_ORGAN_SHOULDER, "Shoulder"), 430, 280, 120, 130, 0, 150, C_WHITE, OK_MEAT } };
// The little green men: the lore's large brain filling the round head, a small core
static const organ_t o_alien[] = { { TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 240, 170, 150, 30, 300, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_CORE, "Core"), 0, -60, 60, 60, 60, 140, C_HIDE, OK_HEART } };
// The reptilian, as a big reptile: the heart in the middle of the chest, the lungs either side, the liver, the gut
// low; the spine at the back; a small brain behind the eyes
static const organ_t o_reptile_front[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 0, -320, 240, 190, 50, 400, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), -60, -100, 140, 90, 90, 340, C_WOOD, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -120, 150, 110, 170, 70, 380, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 120, 150, 110, 170, 70, 380, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 0, 60, 70, 70, 160, 270, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 0, 50, 40, 550, 380, 450, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 480, 55, 45, 60, 130, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_SHOULDER, "Shoulder"), -352, 250, 110, 120, 0, 120, C_WHITE, OK_MEAT },
	{ TRN(BALL_ORGAN_SHOULDER, "Shoulder"), 352, 250, 110, 120, 0, 120, C_WHITE, OK_MEAT } };
static const organ_t o_reptile_side[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 20, -280, 200, 190, 60, 520, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 40, -100, 140, 90, 120, 420, C_WOOD, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 0, 150, 170, 190, 80, 520, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 60, 60, 70, 70, 200, 320, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), -200, 50, 40, 520, 230, 330, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 90, 510, 55, 45, 60, 130, C_WHITE, OK_CNS } };
static const organ_t o_reptile_rear[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 0, -320, 240, 190, 50, 400, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 60, -100, 140, 90, 110, 360, C_WOOD, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -120, 150, 110, 170, 70, 380, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 120, 150, 110, 170, 70, 380, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 0, 60, 70, 70, 200, 300, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 0, 50, 40, 550, 30, 120, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 485, 55, 45, 60, 130, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_SHOULDER, "Shoulder"), -352, 250, 110, 120, 0, 120, C_WHITE, OK_MEAT },
	{ TRN(BALL_ORGAN_SHOULDER, "Shoulder"), 352, 250, 110, 120, 0, 120, C_WHITE, OK_MEAT } };
// The mallard: the heart under the breast muscle, the lungs against the back, the liver, the gut, the spine along
// the back and up the neck, the brain; the wings (a broken one brings it down alive)
static const organ_t o_mallard_side[] = { { TRN(BALL_ORGAN_GUT, "Gut"), -60, -20, 70, 40, 20, 130, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 60, -20, 40, 30, 30, 120, C_WOOD, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 60, 20, 45, 22, 20, 130, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 105, -10, 25, 28, 50, 100, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), -20, 35, 150, 10, 60, 90, C_WHITE, OK_CNS },
	{ TRX(BALL_ORGAN_NECK, "Neck"), 195, 35, 35, 18, 15, 35, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 248, 50, 18, 15, 15, 40, C_WHITE, OK_CNS },
	{ TRX(BALL_ORGAN_WING, "Wing"), -60, 180, 90, 150, 0, 30, C_STEEL, OK_WING },
	{ TRX(BALL_ORGAN_BREAST, "Breast"), 115, -10, 70, 55, 0, 30, C_WOOD, OK_MEAT } };
static const organ_t o_mallard_front[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 0, -20, 50, 40, 160, 300, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 0, -25, 35, 25, 100, 180, C_WOOD, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -30, 10, 25, 25, 60, 160, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 30, 10, 25, 25, 60, 160, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 0, -10, 25, 28, 60, 110, C_RED, OK_HEART },
	{ TRX(BALL_ORGAN_NECK, "Neck"), 0, 65, 18, 25, 20, 120, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 112, 18, 16, 10, 40, C_WHITE, OK_CNS },
	{ TRX(BALL_ORGAN_WING, "Wing"), -250, 90, 200, 50, 0, 30, C_STEEL, OK_WING },
	{ TRX(BALL_ORGAN_WING, "Wing"), 250, 90, 200, 50, 0, 30, C_STEEL, OK_WING },
	{ TRX(BALL_ORGAN_BREAST, "Breast"), 0, -5, 70, 60, 0, 40, C_WOOD, OK_MEAT } };
static const organ_t o_mallard_rear[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 0, -20, 50, 40, 30, 200, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 0, -25, 35, 25, 170, 240, C_WOOD, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -30, 10, 25, 25, 180, 290, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 30, 10, 25, 25, 180, 290, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 0, -10, 25, 28, 230, 280, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 0, 20, 10, 10, 10, 350, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 100, 18, 16, 20, 50, C_WHITE, OK_CNS },
	{ TRX(BALL_ORGAN_WING, "Wing"), -250, 90, 200, 50, 0, 30, C_STEEL, OK_WING },
	{ TRX(BALL_ORGAN_WING, "Wing"), 250, 90, 200, 50, 0, 30, C_STEEL, OK_WING } };
// The Canada goose: the mallard's build at 1.7 times, the long neck
static const organ_t o_goose_side[] = { { TRN(BALL_ORGAN_GUT, "Gut"), -100, -30, 120, 70, 30, 220, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 100, -30, 70, 50, 50, 200, C_WOOD, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 100, 30, 80, 40, 30, 210, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 170, -15, 40, 45, 80, 160, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), -40, 55, 260, 15, 100, 140, C_WHITE, OK_CNS },
	{ TRX(BALL_ORGAN_NECK, "Neck"), 300, 65, 70, 22, 15, 45, C_WHITE, OK_CNS },
	{ TRX(BALL_ORGAN_NECK, "Neck"), 450, 100, 70, 22, 15, 45, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 548, 128, 25, 20, 20, 55, C_WHITE, OK_CNS },
	{ TRX(BALL_ORGAN_WING, "Wing"), -80, 300, 160, 230, 0, 40, C_HIDE, OK_WING },
	{ TRX(BALL_ORGAN_BREAST, "Breast"), 170, -20, 110, 80, 0, 40, C_WOOD, OK_MEAT } };
static const organ_t o_goose_front[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 0, -40, 90, 70, 260, 500, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 0, -40, 60, 40, 160, 280, C_WOOD, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -45, 20, 40, 45, 90, 260, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 45, 20, 40, 45, 90, 260, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 0, -15, 40, 45, 100, 180, C_RED, OK_HEART },
	{ TRX(BALL_ORGAN_NECK, "Neck"), 0, 130, 30, 70, 20, 300, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 232, 25, 22, 15, 50, C_WHITE, OK_CNS },
	{ TRX(BALL_ORGAN_WING, "Wing"), -430, 160, 350, 80, 0, 40, C_HIDE, OK_WING },
	{ TRX(BALL_ORGAN_WING, "Wing"), 430, 160, 350, 80, 0, 40, C_HIDE, OK_WING },
	{ TRX(BALL_ORGAN_BREAST, "Breast"), 0, -10, 120, 100, 0, 60, C_WOOD, OK_MEAT } };
static const organ_t o_goose_rear[] = { { TRN(BALL_ORGAN_GUT, "Gut"), 0, -40, 90, 70, 40, 300, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 0, -40, 60, 40, 280, 380, C_WOOD, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), -45, 20, 40, 45, 300, 450, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 45, 20, 40, 45, 300, 450, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 0, -15, 40, 45, 380, 450, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), 0, 30, 15, 15, 10, 550, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 0, 220, 25, 22, 20, 60, C_WHITE, OK_CNS },
	{ TRX(BALL_ORGAN_WING, "Wing"), -430, 160, 350, 80, 0, 40, C_HIDE, OK_WING },
	{ TRX(BALL_ORGAN_WING, "Wing"), 430, 160, 350, 80, 0, 40, C_HIDE, OK_WING } };

#define CV_(fig, in, o, body, cx, cy, span)	{ fig, in, o, N_(fig), N_(in), N_(o), body, cx, cy, span }
#define CVF_(fig, o, body, cx, cy, span)	{ fig, NULL, o, N_(fig), 0, N_(o), body, cx, cy, span }
static const cview_t creature[TG_COUNT][V_COUNT] = {
	[TG_DEER] = { [V_SIDE] = CV_(stag_side, stag_side_in, o_deer_side, 350, 250, 60, 2200),
		      [V_FRONT] = CVF_(stag_front, o_deer_front, 1450, 0, 0, 1400),
		      [V_REAR] = CVF_(stag_rear, o_deer_rear, 1450, 0, 0, 1400) },
	[TG_RABBIT] = { [V_SIDE] = CVF_(rabbit_side, o_rabbit_side, 100, 20, 20, 460),
			[V_FRONT] = CVF_(rabbit_front, o_rabbit_front, 300, 0, 20, 300),
			[V_REAR] = CVF_(rabbit_rear, o_rabbit_rear, 300, 0, 20, 300) },
	[TG_MAGPIE] = { [V_SIDE] = CVF_(magpie_side, o_magpie_side, 60, 0, 10, 420),
			[V_FRONT] = CVF_(magpie_front, o_magpie_front, 150, 0, 10, 260),
			[V_REAR] = CVF_(magpie_rear, o_magpie_rear, 150, 0, 10, 260) },
	[TG_BIGFOOT] = { [V_SIDE] = CVF_(bigfoot_side, o_ape_side, 600, 0, 50, 1500),
			 [V_FRONT] = CVF_(bigfoot_front, o_ape_front, 480, 0, 50, 1500),
			 [V_REAR] = CVF_(bigfoot_rear, o_ape_rear, 480, 0, 50, 1500) },
	[TG_ALIEN] = { [V_SIDE] = CVF_(alien_side, o_alien, 300, 0, 60, 800),
		       [V_FRONT] = CVF_(alien_front, o_alien, 220, 0, 60, 800),
		       [V_REAR] = CVF_(alien_rear, o_alien, 220, 0, 60, 800) },
	[TG_REPTILE] = { [V_SIDE] = CVF_(reptile_side, o_reptile_side, 560, 0, 50, 1300),
			 [V_FRONT] = CVF_(reptile_front, o_reptile_front, 450, 0, 50, 1300),
			 [V_REAR] = CVF_(reptile_rear, o_reptile_rear, 450, 0, 50, 1300) },
	[TG_MALLARD] = { [V_SIDE] = CVF_(mallard_side, o_mallard_side, 150, 30, 60, 700),
			 [V_FRONT] = CVF_(mallard_front, o_mallard_front, 350, 0, 40, 1000),
			 [V_REAR] = CVF_(mallard_rear, o_mallard_rear, 350, 0, 40, 1000) },
	[TG_GOOSE] = { [V_SIDE] = CVF_(goose_side, o_goose_side, 220, 100, 100, 1300),
		       [V_FRONT] = CVF_(goose_front, o_goose_front, 600, 0, 60, 1700),
		       [V_REAR] = CVF_(goose_rear, o_goose_rear, 600, 0, 60, 1700) },
	// the car: its parts are vehicle.c's (no organs)
	[TG_CAR] = { [V_SIDE] = { car_side, NULL, NULL, N_(car_side), 0, 0, 1800, 0, 0, 5000 },
		     [V_FRONT] = { car_front, NULL, NULL, N_(car_front), 0, 0, 4600, 0, 0, 2000 },
		     [V_REAR] = { car_rear, NULL, NULL, N_(car_rear), 0, 0, 4600, 0, 0, 2000 } },
};

// The side it shows, or (not drawn from there) its main one
static const cview_t *cv(uint8_t tg)
{
	const cview_t *c = &creature[tg % TG_COUNT][view_of(tg)];
	return c->fig != NULL ? c : &creature[tg % TG_COUNT][upright(tg) ? V_FRONT : V_SIDE];
}

static bool drawn_from(uint8_t tg, uint8_t view)
{
	return creature[tg % TG_COUNT][view].fig != NULL;
}

// A place over its vitals (the lungs, the heart and the big arteries, the spine, the brain)
static bool vital(uint8_t tg, int32_t x, int32_t y)
{
	const cview_t *c = cv(tg);
	for (uint8_t i = 0; c->o != NULL && i < c->n; i++) {
		const organ_t *o = &c->o[i];
		int64_t dx = x - o->x, dy = y - o->y, rx = o->rx, ry = o->ry;
		if (o->kind >= OK_LUNGS && dx * dx * ry * ry + dy * dy * rx * rx <= rx * rx * ry * ry)
			return true;
	}
	return false;
}

// The worst of the organs a wound reached: its index in the creature's table, 0xFF none
static uint8_t worst(const cview_t *c, uint16_t organs)
{
	uint8_t w = 0xFFu;
	for (uint8_t i = 0; i < c->n; i++)
		if ((organs >> i & 1u) && (w == 0xFFu || c->o[i].kind > c->o[w].kind))
			w = i;
	return w;
}

// What a wound does: its words (after the organ's name), and when it goes down (ms after the hit; -1 it doesn't)
static bool small_game(uint8_t tg)
{
	return tg == TG_RABBIT || tg == TG_MAGPIE || tg == TG_MALLARD || tg == TG_GOOSE;
}

static tr_id_t outcome(uint8_t tg, uint8_t kind, int32_t *fall_ms)
{
	bool small = small_game(tg);
	*fall_ms = -1;
	if (tg == TG_ALIEN) {
		*fall_ms = 0;
		return TRX(BALL_OUT_KNOCKED, "knocked over");
	}
	switch (kind) {
	case OK_CNS:
		*fall_ms = 0;
		return TRX(BALL_OUT_CNS, "down at once");
	case OK_HEART:
		*fall_ms = small ? 0 : 2500;
		return small ? TRX(BALL_OUT_CNS, "down at once") : TRX(BALL_OUT_HEART, "down in 50 m");
	case OK_LUNGS:
		*fall_ms = small ? 0 : 5000;
		return small ? TRX(BALL_OUT_CNS, "down at once") : TRX(BALL_OUT_LUNGS, "down in 100 m");
	case OK_WING:
		*fall_ms = 0;
		return TRX(BALL_OUT_WING, "down, a runner");
	case OK_LIVER:
		return TRX(BALL_OUT_LIVER, "dies in hours");
	case OK_GUT:
		return TRX(BALL_OUT_GUT, "may go far");
	default:
		return TRX(BALL_OUT_MEAT, "wounded");
	}
}

// The hit: how far the bullet opened at its speed there, how deep it went (its momentum over its frontal area, by
// its build; the reptilian's scaled hide takes some, the little green men's skin turns all but the heaviest), the
// stretch around its channel (the temporary cavity), whether it came out, and the organs it reached
// How deep the bullet goes in bare tissue (ordnance gelatin), mm, and how far it opens (x10 of the bore): momentum
// over the opened area, by its build
static int64_t bare_pen(uint8_t t, uint8_t b10, int32_t v, int32_t *ex_out)
{
	int32_t full = bt[t].exp10, ex = full, ramp = bt[t].ramp;
	if (v < bt[t].v_open)
		ex = v + ramp <= bt[t].v_open ? 10 : 10 + (full - 10) * (v + ramp - bt[t].v_open) / ramp;
	int32_t de = b10 * ex / 10;		// 0.1 mm
	// a hollow point that hits fast opens at once and sheds more: a pistol's deep at its own speed, a magnum
	// rimfire's (1800 fps and over) a soft point's; a segmented one's pieces each carry a third of it
	int32_t p10 = bt[t].pen10;
	if (t == BT_JHP && v > 1200)
		p10 = v >= 1800 ? 10 : 18 - 8 * (v - 1200) / 600;
	*ex_out = ex;
	return (int64_t)sim.p_fine / (t == BT_SEG ? 3 : 1) * 1554 / ((int64_t)de * de) * p10 / 10;
}

static void wound(uint32_t now, uint8_t tg, int32_t wx)
{
	const cview_t *c = cv(tg);
	if (c->o == NULL && tg != TG_GEL)
		return;
	uint8_t t = bullet_type(), b10 = bore10();
	int32_t v = sim.v_fps, e = (int32_t)sim.e_ftlb;
	int32_t full = bt[t].exp10, ex;
	int64_t pen = bare_pen(t, b10, v, &ex);
	int32_t de = b10 * ex / 10;		// 0.1 mm
	uint8_t f = t == BT_SEG ? W_SEG : 0;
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
	uint16_t body = tg == TG_GEL ? GEL_LONG : (uint16_t)(c->body * path_q8(tg) / 256);
	if (pen > body)
		f |= W_EXIT;
	// the neck before it opens (or an FMJ turns), and what it keeps: by its build, longer and more the less it opened;
	// a fast 5.56 mm FMJ breaks up at its cannelure
	static const uint8_t neck_cm[] = { [BT_SOFT] = 3, [BT_BONDED] = 3, [BT_TIPPED] = 2, [BT_MONO] = 4, [BT_FMJ] = 12,
		[BT_MATCH] = 6, [BT_PELLET] = 0, [BT_SLUG] = 2, [BT_SHOT] = 0, [BT_JHP] = 2, [BT_RHP] = 2, [BT_LRN] = 150,
		[BT_SEG] = 3, [BT_AP] = 12 };
	static const uint8_t kept_pc[] = { [BT_SOFT] = 65, [BT_BONDED] = 90, [BT_TIPPED] = 50, [BT_MONO] = 98,
		[BT_FMJ] = 100, [BT_MATCH] = 70, [BT_PELLET] = 100, [BT_SLUG] = 95, [BT_SHOT] = 100, [BT_JHP] = 96,
		[BT_RHP] = 90, [BT_LRN] = 100, [BT_SEG] = 34, [BT_AP] = 100 };
	int32_t open = full > 10 ? (ex - 10) * 100 / (full - 10) : 100;	// how far it opened, %
	int32_t neck = neck_cm[t] * 10, kept = kept_pc[t];
	if (full > 10) {
		neck += (120 - neck) * (100 - open) / 100;
		kept += (100 - kept) * (100 - open) / 100;
	}
	if (t == BT_FMJ && b10 <= 57 && v > 2700) {
		neck = 100;
		kept = 60;
	}
	if (t == BT_FMJ && v < 1400)
		neck = 1500;	// a pistol's round nose: no yaw, straight through to the end
	if (t == BT_RHP && v > 1300)
		kept -= (v > 1700 ? 400 : v - 1300) * 25 / 400;	// a hollow point's lead sheds faster the faster it hits
	int32_t small = small_game(tg);
	int32_t tc = de * (20 + (v > 1000 ? (v - 1000) * 6 / 200 : 0)) / 100;	// mm: 2 to 8 times the opened bullet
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
	sim.wound.neck = (uint16_t)neck;
	sim.wound.kept = (uint8_t)kept;
	sim.wound.organs = 0;
	int32_t r = de / 20 + 1;		// the channel's radius, mm
	for (uint8_t i = 0; c->o != NULL && i < c->n && !(f & W_PING); i++) {
		const organ_t *o = &c->o[i];
		int64_t dx = wx - o->x, dy = sim.iy - o->y, ax = o->rx + r, ay = o->ry + r;
		if (dx * dx * ay * ay + dy * dy * ax * ax <= ax * ax * ay * ay && pen >= o->d0 * path_q8(tg) / 256)
			sim.wound.organs |= (uint16_t)(1u << i);
	}
	// the puff where it went in (and out): blood, the green kind, or sparks off the hide
	sim.dust_ms = now;
	sim.dust_az = (int32_t)((int64_t)sim.ix * 1000 / ball_p[BP_RANGE]);
	sim.dust_el = (int32_t)((int64_t)sim.iy * 1000 / ball_p[BP_RANGE]);
	sim.dust_s = ball_p[BP_RANGE];
	sim.dust_r_mm = small ? 40 : 90;
	sim.dust_kind = (f & W_PING) ? 3 : tg == TG_ALIEN ? 2 : tg == TG_GEL ? 0 : 1;
	if (f & W_PING)
		ui_svc_beep_gain(UI_BEEP_GONG, 30, 0);
}

// --- The car: a shot through it (core/ballistics/vehicle.c), what it says and the cutaway ---

static const tr_id_t car_part_names[VK_COUNT] = {
	[VK_PANEL] = TRX(BALL_CAR_PANEL, "Body panel"), [VK_DOOR] = TRX(BALL_CAR_DOOR, "Door"),
	[VK_DOOR_INNER] = TRX(BALL_CAR_DOOR_INNER, "Inner door"), [VK_TRIM] = TRX(BALL_CAR_TRIM, "Door trim"),
	[VK_BEAM] = TRX(BALL_CAR_BEAM, "Beam"), [VK_REGULATOR] = TRX(BALL_CAR_REGULATOR, "Window winder"),
	[VK_PILLAR] = TRX(BALL_CAR_PILLAR, "Pillar"), [VK_SILL] = TRX(BALL_CAR_SILL, "Sill"),
	[VK_ROOF_RAIL] = TRX(BALL_CAR_ROOF_RAIL, "Roof rail"), [VK_WINDOW] = TRX(BALL_CAR_WINDOW, "Window"),
	[VK_WINDSHIELD] = TRX(BALL_CAR_WINDSHIELD, "Windshield"), [VK_REAR_WINDOW] = TRX(BALL_CAR_REAR_WINDOW, "Rear window"),
	[VK_SEAT] = TRX(BALL_CAR_SEAT, "Seat"), [VK_SEAT_FRAME] = TRX(BALL_CAR_SEAT_FRAME, "Seat frame"),
	[VK_HEADREST] = TRX(BALL_CAR_HEADREST, "Headrest"), [VK_CONSOLE] = TRX(BALL_CAR_CONSOLE, "Console"),
	[VK_DASH] = TRX(BALL_CAR_DASH, "Dashboard"), [VK_STEERING] = TRX(BALL_CAR_STEERING, "Steering wheel"),
	[VK_ENGINE] = TRX(BALL_CAR_ENGINE, "Engine block"), [VK_GEARBOX] = TRX(BALL_CAR_GEARBOX, "Gearbox"),
	[VK_ALTERNATOR] = TRX(BALL_CAR_ALTERNATOR, "Alternator"), [VK_BATTERY] = TRX(BALL_CAR_BATTERY, "Battery"),
	[VK_RADIATOR] = TRX(BALL_CAR_RADIATOR, "Radiator"), [VK_CONDENSER] = TRX(BALL_CAR_CONDENSER, "A/C condenser"),
	[VK_FAN] = TRX(BALL_CAR_FAN, "Fan"), [VK_FIREWALL] = TRX(BALL_CAR_FIREWALL, "Firewall"),
	[VK_TIRE] = TRX(BALL_CAR_TIRE, "Tire"), [VK_TREAD] = TRX(BALL_CAR_TREAD, "Tread"),
	[VK_RIM] = TRX(BALL_CAR_RIM, "Wheel"), [VK_BRAKE] = TRX(BALL_CAR_BRAKE, "Brake disc"),
	[VK_HUB] = TRX(BALL_CAR_HUB, "Hub"), [VK_LINER] = TRX(BALL_CAR_LINER, "Arch liner"),
	[VK_STRUT] = TRX(BALL_CAR_STRUT, "Strut tower"), [VK_FUEL] = TRX(BALL_CAR_FUEL, "Fuel tank"),
	[VK_EXHAUST] = TRX(BALL_CAR_EXHAUST, "Exhaust"), [VK_SPARE] = TRX(BALL_CAR_SPARE, "Spare wheel"),
	[VK_SUBFRAME] = TRX(BALL_CAR_SUBFRAME, "Subframe"), [VK_BUMPER] = TRX(BALL_CAR_BUMPER, "Bumper"),
	[VK_BUMPER_BEAM] = TRX(BALL_CAR_BUMPER_BEAM, "Bumper beam"), [VK_GRILLE] = TRX(BALL_CAR_GRILLE, "Grille"),
	[VK_PLATE] = TRX(BALL_CAR_PLATE, "Number plate"), [VK_HEADLIGHT] = TRX(BALL_CAR_HEADLIGHT, "Headlight"),
	[VK_TAILLIGHT] = TRX(BALL_CAR_TAILLIGHT, "Taillight"), [VK_MIRROR] = TRX(BALL_CAR_MIRROR, "Mirror"),
	[VK_TRUNK] = TRX(BALL_CAR_TRUNK, "Trunk"), [VK_PARCEL] = TRX(BALL_CAR_PARCEL, "Parcel shelf"),
	[VK_SPEAKER] = TRX(BALL_CAR_SPEAKER, "Speaker"), [VK_ROOF] = TRX(BALL_CAR_ROOF, "Roof"),
	[VK_FLOOR] = TRX(BALL_CAR_FLOOR, "Floor"), [VK_TUNNEL] = TRX(BALL_CAR_TUNNEL, "Tunnel"),
	[VK_HEAD] = TRX(BALL_CAR_HEAD, "Cylinder head"), [VK_OIL_PAN] = TRX(BALL_CAR_OIL_PAN, "Oil pan"),
	[VK_CALIPER] = TRX(BALL_CAR_CALIPER, "Brake caliper"), [VK_SHAFT] = TRX(BALL_CAR_SHAFT, "Drive shaft"),
	[VK_SPRING] = TRX(BALL_CAR_SPRING, "Spring"), [VK_RAIL] = TRX(BALL_CAR_RAIL, "Frame rail"),
	[VK_HVAC] = TRX(BALL_CAR_HVAC, "Heater box"), [VK_MANIFOLD] = TRX(BALL_CAR_MANIFOLD, "Exhaust manifold"),
	[VK_INTAKE] = TRX(BALL_CAR_INTAKE, "Intake"), [VK_RACK] = TRX(BALL_CAR_RACK, "Steering rack"),
	[VK_HOOD] = TRX(BALL_CAR_HOOD, "Hood"), [VK_KNUCKLE] = TRX(BALL_CAR_KNUCKLE, "Knuckle"),
	[VK_BOOSTER] = TRX(BALL_CAR_BOOSTER, "Brake booster"), [VK_MASTER] = TRX(BALL_CAR_MASTER, "Master cylinder"),
	[VK_STARTER] = TRX(BALL_CAR_STARTER, "Starter"), [VK_COMPRESSOR] = TRX(BALL_CAR_COMPRESSOR, "A/C compressor"),
	[VK_RESERVOIR] = TRX(BALL_CAR_RESERVOIR, "Coolant tank"), [VK_AIRBOX] = TRX(BALL_CAR_AIRBOX, "Air filter"),
	[VK_CATALYST] = TRX(BALL_CAR_CATALYST, "Catalytic converter"), [VK_PEDALS] = TRX(BALL_CAR_PEDALS, "Pedals"),
	[VK_SHIFTER] = TRX(BALL_CAR_SHIFTER, "Gear lever"), [VK_CLUSTER] = TRX(BALL_CAR_CLUSTER, "Gauges"),
	[VK_SCREEN] = TRX(BALL_CAR_SCREEN, "Screen"), [VK_AIRBAG] = TRX(BALL_CAR_AIRBAG, "Airbag"),
	[VK_RETRACTOR] = TRX(BALL_CAR_RETRACTOR, "Seat belt reel"), [VK_LOCK] = TRX(BALL_CAR_LOCK, "Door lock"),
	[VK_AXLE] = TRX(BALL_CAR_AXLE, "Rear axle"), [VK_FLOOR_BEAM] = TRX(BALL_CAR_FLOOR_BEAM, "Floor beam"),
	[VK_FUEL_PUMP] = TRX(BALL_CAR_FUEL_PUMP, "Fuel pump"), [VK_MOUNT] = TRX(BALL_CAR_MOUNT, "Engine mount"),
	[VK_RIDER_HEAD] = TRX(BALL_RIDER_HEAD, "Head"), [VK_RIDER_BODY] = TRX(BALL_RIDER, "Reptilian"),
	[VK_RIDER_ARM] = TRX(BALL_RIDER_ARM, "Arm"), [VK_RIDER_LEG] = TRX(BALL_RIDER_LEG, "Leg"),
};

// A part's group for the path's words: a door's skin, beam, winder, speaker, lock, inner panel and trim are the
// door; a seat's frame and headrest the seat; the belt's reel in a pillar the pillar; a wheel's tire, spokes, hub
// and knuckle the wheel (its brake its own); the radiator's core, condenser and fan; the engine's manifold and intake
// the engine's head
static uint8_t car_group(uint8_t k)
{
	switch (k) {
	case VK_DOOR_INNER: case VK_TRIM: case VK_BEAM: case VK_REGULATOR: case VK_SPEAKER: case VK_LOCK: return VK_DOOR;
	case VK_RETRACTOR: return VK_PILLAR;
	case VK_SEAT_FRAME: case VK_HEADREST: return VK_SEAT;
	case VK_TIRE: case VK_TREAD: case VK_RIM: case VK_HUB: case VK_KNUCKLE: return VK_RIM;
	case VK_CALIPER: return VK_BRAKE;
	case VK_CONDENSER: case VK_FAN: return VK_RADIATOR;
	case VK_BUMPER_BEAM: return VK_BUMPER;
	case VK_MANIFOLD: case VK_INTAKE: return VK_HEAD;
	case VK_RIDER_HEAD: case VK_RIDER_ARM: case VK_RIDER_LEG: return VK_RIDER_BODY;
	default: return k;
	}
}

// --- The reptilian aboard: its body in the shot's way, what the bullet did to it ---

// Its organs (o_reptile_side's) in its standing figure, each round (an ellipsoid) in its ellipse and d0..d1 across from
// its middle (+ its left): the brain in its head's frame, the rest in its body's
static const organ_t o_rider[] = {
	{ TRN(BALL_ORGAN_GUT, "Gut"), 20, -280, 200, 190, -220, 220, C_TUFT, OK_GUT },
	{ TRN(BALL_ORGAN_LIVER, "Liver"), 40, -100, 140, 90, -200, 40, C_WOOD, OK_LIVER },
	{ TRN(BALL_ORGAN_LUNGS, "Lungs"), 0, 150, 170, 190, -220, 220, C_DUST, OK_LUNGS },
	{ TRN(BALL_ORGAN_HEART, "Heart"), 60, 60, 70, 70, -40, 80, C_RED, OK_HEART },
	{ TRN(BALL_ORGAN_SPINE, "Spine"), -200, -40, 40, 420, -45, 45, C_WHITE, OK_CNS },
	{ TRN(BALL_ORGAN_BRAIN, "Brain"), 90, 510, 55, 45, -45, 45, C_WHITE, OK_CNS },
};
#define RD_BRAIN	5
#define RD_PARTS	12
static veh_part_t rd_p[RD_PARTS];	// its parts as the last shot met them (the UI's task alone shoots and draws)
static uint8_t rd_n;

// The organs at a point in the car (X along it, + forward; Y up; Z across from its right; mm): o_rider's bits
static uint16_t rd_organs_at(uint8_t seat, bool down, int32_t X, int32_t Y, int32_t Z)
{
	int32_t z = Z - rd_mid[seat];
	uint16_t m = 0;
	for (uint8_t i = 0; i < N_(o_rider); i++) {
		const organ_t *o = &o_rider[i];
		if (z < o->d0 || z > o->d1)
			continue;
		int32_t xs, ys;
		rd_unpt(X, Y, i == RD_BRAIN, down, &xs, &ys);
		int64_t dx = xs - o->x, dy = ys - o->y, dz = 2 * z - o->d0 - o->d1, rx = o->rx, ry = o->ry, rz = o->d1 - o->d0;
		if ((dx * dx * 4096 / (rx * rx)) + (dy * dy * 4096 / (ry * ry)) + (dz * dz * 4096 / (rz * rz)) <= 4096)
			m |= (uint16_t)(1u << i);
	}
	return m;
}

// A point of the view (x across, d along the shot) in the car: along it and across from its right
static void rd_car_pt(uint8_t view, int32_t x, int32_t d, int32_t *X, int32_t *Z)
{
	*X = view == VV_SIDE ? x : view == VV_FRONT ? 2300 - d : d - 2300;
	*Z = view == VV_SIDE ? d : view == VV_FRONT ? x + 900 : 900 - x;
}

// A point of its figure (head: its head's frame; mm) on the car: X, Y, Z
static void rd_p3(int32_t *q, int32_t xs, int32_t ys, bool head, bool down, int32_t z)
{
	rd_pt(xs, ys, head, down, &q[0], &q[1]);
	q[2] = z;
}

// A limb from a to b (the car's X, Y, Z), r round, as a part of the view: across and up, its line; along the shot
// (from the side across the car, head on back from the front bumper, from behind forward from the rear one) its depth
// at its first end raked with height, or all its length for one lying along the shot
static void rd_limb(veh_part_t *p, uint8_t view, const int32_t *a, const int32_t *b, int32_t r, uint8_t kind)
{
	int32_t ua, ub, wa, wb;
	if (view == VV_SIDE) {
		ua = a[0], ub = b[0], wa = a[2], wb = b[2];
	} else if (view == VV_FRONT) {
		ua = a[2] - 900, ub = b[2] - 900, wa = 2300 - a[0], wb = 2300 - b[0];
	} else {
		ua = 900 - a[2], ub = 900 - b[2], wa = 2300 + a[0], wb = 2300 + b[0];
	}
	int32_t dy = b[1] - a[1], du = ub - ua, dw = wb - wa, ady = dy < 0 ? -dy : dy, adw = dw < 0 ? -dw : dw;
	memset(p, 0, sizeof *p);
	p->x0 = (int16_t)ua;
	p->y0 = (int16_t)a[1];
	p->x1 = (int16_t)ub;
	p->y1 = (int16_t)b[1];
	p->mat = VM_HIDE;
	p->kind = kind;
	p->plates = 1;
	p->limb4 = (uint8_t)(r / 4);
	if (ady > 0 && adw <= 4 * ady) {
		// across the shot: round in section
		int64_t len = isqrt((int64_t)dy * dy + (int64_t)du * du + (int64_t)dw * dw);
		int64_t perp = isqrt((int64_t)dy * dy + (int64_t)du * du), th = 2 * r * len / (perp > 0 ? perp : 1);
		th = th > len + 2 * r ? len + 2 * r : th;
		p->rake = (int8_t)(dw * 10 / dy);
		p->d0 = (int16_t)(wa - th / 2);
		p->d1 = (int16_t)(wa + th / 2);
		p->flags = VP_ROUND;
	} else if (ady == 0 && adw == 0) {
		p->d0 = (int16_t)(wa - r);	// its head: round every way
		p->d1 = (int16_t)(wa + r);
		p->flags = VP_ROUND;
	} else {
		p->d0 = (int16_t)((wa < wb ? wa : wb) - r);
		p->d1 = (int16_t)((wa < wb ? wb : wa) + r);
	}
}

// Its parts in the view, sitting in seat (down: slumped): its body (from the side a slab leaning back with it, across
// the car as wide as its shoulders' insides; head on or from behind a box raked as it leans), its neck, its head and
// snout, its upper arms and forearms, its thighs and shins
static uint8_t rd_parts(uint8_t view, uint8_t seat, bool down, veh_part_t *p)
{
	int32_t z = rd_mid[seat], a[3], b[3], sh[3], el[3], hip[3], kn[3], an[3];
	const int16_t *arm = rd_arm[seat];
	uint8_t n = 0;
	rd_p3(a, -20, -345, false, false, z);
	rd_p3(b, -20, 150, false, false, z);
	if (view == VV_SIDE) {
		rd_limb(&p[n], view, a, b, 245, VK_RIDER_BODY);
		p[n].d0 = (int16_t)(z - 280);
		p[n++].d1 = (int16_t)(z + 280);
	} else {
		// head on or from behind: as wide as its shoulders' insides, rounded at its hips and shoulders; its near face
		// at 730 mm up (its axis there and half its thickness across the lean), raked back with it
		int32_t half = 245 * 16384 / nav_cos_q14(RD_LEAN), xa = a[0] + (730 - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
		int32_t u = view == VV_FRONT ? z - 900 : 900 - z;
		memset(&p[n], 0, sizeof p[n]);
		p[n].x0 = p[n].x1 = (int16_t)u;
		p[n].y0 = 730;
		p[n].y1 = 870;
		p[n].limb4 = 280 / 4;
		p[n].flags = VP_ROUND;
		p[n].d0 = (int16_t)(view == VV_FRONT ? 2300 - xa - half : 2300 + xa - half);
		p[n].d1 = (int16_t)(p[n].d0 + 2 * half);
		p[n].rake = (int8_t)((view == VV_FRONT ? -10 : 10) * (b[0] - a[0]) / (b[1] - a[1]));
		p[n].mat = VM_HIDE;
		p[n].kind = VK_RIDER_BODY;
		p[n++].plates = 1;
	}
	rd_p3(a, 0, RD_NECK, false, false, z);
	rd_p3(b, 70, 500, true, down, z);
	rd_limb(&p[n++], view, a, b, 85, VK_RIDER_HEAD);
	rd_limb(&p[n++], view, b, b, 145, VK_RIDER_HEAD);
	rd_p3(a, 150, 450, true, down, z);
	rd_p3(b, 300, 435, true, down, z);
	rd_limb(&p[n++], view, a, b, 65, VK_RIDER_HEAD);
	hip[0] = RD_HIP_X;
	hip[1] = RD_HIP_Y;
	for (int k = -1; k <= 1; k += 2) {
		rd_p3(sh, 30, 230, false, false, z + k * 340);
		el[0] = arm[0];
		el[1] = arm[1];
		el[2] = z + k * 340;
		rd_limb(&p[n++], view, sh, el, 65, VK_RIDER_ARM);
		b[0] = arm[2];
		b[1] = arm[3];
		b[2] = z + k * arm[4];
		rd_limb(&p[n++], view, el, b, 55, VK_RIDER_ARM);
		hip[2] = kn[2] = an[2] = z + k * 130;
		kn[0] = RD_KNEE_X;
		kn[1] = RD_KNEE_Y;
		an[0] = RD_ANKLE_X;
		an[1] = RD_ANKLE_Y;
		rd_limb(&p[n++], view, hip, kn, 110, VK_RIDER_LEG);
		rd_limb(&p[n++], view, kn, an, 80, VK_RIDER_LEG);
	}
	return n;
}

// A part the shot met: the car's, or the reptilian's
static void car_part(const veh_hit_t *h, veh_part_t *p)
{
	uint8_t nv = veh_view(car.view)->n;
	if (h->part >= nv && h->part - nv < rd_n)
		*p = rd_p[h->part - nv];
	else
		veh_part(car.view, h->part, (h->how & VH_FAR) != 0, p);
}

// The worst of its organs a wound reached (o_rider's index), 0xFF none
static uint8_t worst_of(uint16_t organs)
{
	uint8_t w = 0xFFu;
	for (uint8_t i = 0; i < N_(o_rider); i++)
		if ((organs >> i & 1u) && (w == 0xFFu || o_rider[i].kind > o_rider[w].kind))
			w = i;
	return w;
}

static uint8_t car_kind(const veh_hit_t *h);

// The shot's height at d along it: in level, turned where a windshield turned it
static int32_t shot_y(const veh_shot_t *sh, int32_t d)
{
	int32_t y0 = sh->n ? sh->hit[0].y_in : sh->stop_y, kd = -160, ky = y0;
	for (uint8_t i = 0; i < sh->n; i++)
		if (sh->hit[i].how & VH_DEFLECT) {
			kd = sh->hit[i].d_in;
			ky = sh->hit[i].y_in;
			break;
		}
	if (d <= kd || sh->stop_d <= kd)
		return d <= kd ? y0 : ky;
	return ky + (sh->stop_y - ky) * (d - kd) / (sh->stop_d - kd);
}

// What the shot did to the reptilian: the organs along its way in its body (from where the bullet went in to where it
// stopped or came out of the last of it); or, its line on it, what stopped the bullet short (cover); it slumps when
// the worst wound says
static void rd_strike(uint32_t now, int32_t x)
{
	const veh_shot_t *sh = &car.shot;
	uint8_t nv = veh_view(car.view)->n;
	car.rider_how = RH_NONE;
	car.organs = 0;
	if (car.seat == RD_NONE)
		return;
	int first = -1;
	int32_t da = 0, db = 0;
	for (uint8_t i = 0; i < sh->n; i++) {
		if (sh->hit[i].part < nv)
			continue;
		if (first < 0) {
			first = i;
			da = sh->hit[i].d_in;
		}
		db = sh->hit[i].how & VH_STOPPED ? sh->stop_d : sh->hit[i].d_out;
	}
	if (first >= 0) {
		car.rider_how = RH_HIT;
		car.rider_k = rd_p[sh->hit[first].part - nv].kind;
		for (int32_t d = da; d <= db; d += 10) {
			int32_t X, Z;
			rd_car_pt(car.view, x, d, &X, &Z);
			car.organs |= rd_organs_at(car.seat, car.down, X, shot_y(sh, d), Z);
		}
		int32_t fall = -1;
		uint8_t w = worst_of(car.organs);
		if (w != 0xFFu)
			fall = o_rider[w].kind == OK_CNS ? 0 : o_rider[w].kind == OK_HEART ? 2500 :
				o_rider[w].kind == OK_LUNGS ? 5000 : -1;
		if (fall >= 0) {
			uint32_t when = now + (uint32_t)fall;
			if (!car.slump_ms || (int32_t)(when - car.slump_ms) < 0)
				car.slump_ms = when ? when : 1;
		}
		return;
	}
	if (sh->exit || !sh->n)
		return;
	for (uint8_t j = 0; j < rd_n; j++) {
		int32_t a, b, y = shot_y(sh, rd_p[j].d0);
		veh_part_span(&rd_p[j], y, &a, &b);
		if (veh_part_at(&rd_p[j], x, y) && b > sh->stop_d) {
			car.rider_how = RH_COVER;
			car.rider_k = car_kind(&sh->hit[sh->n - 1u]);
			return;
		}
	}
}

static uint8_t car_kind(const veh_hit_t *h)
{
	veh_part_t p;
	car_part(h, &p);
	return p.kind;
}

// What the shot did, in words: the outcome (out the far side, or what stopped it) and the most telling effect
static void car_words(sbuf_t *out, sbuf_t *effect)
{
	const veh_shot_t *sh = &car.shot;
	if (sh->exit) {
		sb_str(out, tr(TRX(BALL_CAR_OUT, "Out at ")));
		sb_u32(out, sh->exit_fps, 1);
		sb_str(out, " fps");
	} else if (sh->n) {
		sb_str(out, tr(TRX(BALL_CAR_STOPPED, "Stopped: ")));
		sb_str(out, tr(car_part_names[car_kind(&sh->hit[sh->n - 1u])]));
	}
	// the effect: a leak or a flat tire before glass; glass before what the bullet itself suffered
	static const uint8_t order[] = { VK_FUEL, VK_MASTER, VK_RADIATOR, VK_RESERVOIR, VK_OIL_PAN, VK_ENGINE, VK_BATTERY,
		VK_TIRE, VK_TREAD, VK_WINDSHIELD, VK_WINDOW, VK_REAR_WINDOW, VK_HEADLIGHT, VK_TAILLIGHT };
	for (unsigned o = 0; o < sizeof order; o++)
		for (uint8_t i = 0; i < sh->n; i++) {
			const veh_hit_t *h = &sh->hit[i];
			uint8_t k = car_kind(h);
			if (k != order[o])
				continue;
			switch (k) {
			case VK_FUEL:
				sb_str(effect, tr(TRX(BALL_CAR_FUEL_LEAK, "Fuel leaks, no fire")));
				return;
			case VK_RADIATOR:
				sb_str(effect, tr(TRX(BALL_CAR_RAD_LEAK, "Radiator leaks")));
				return;
			case VK_OIL_PAN:
				sb_str(effect, tr(TRX(BALL_CAR_OIL_LEAK, "Oil leaks")));
				return;
			case VK_MASTER:
				sb_str(effect, tr(TRX(BALL_CAR_BRAKE_LEAK, "Brake fluid leaks")));
				return;
			case VK_RESERVOIR:
				sb_str(effect, tr(TRX(BALL_CAR_COOLANT_LEAK, "Coolant leaks")));
				return;
			case VK_ENGINE:
				sb_str(effect, h->how & VH_STOPPED ? tr(TRX(BALL_CAR_ENGINE_STOP, "Flattened on block")) :
				       tr(TRX(BALL_CAR_ENGINE_THROUGH, "Through the block")));
				return;
			case VK_BATTERY:
				sb_str(effect, tr(TRX(BALL_CAR_BATTERY_LEAK, "Battery leaks acid")));
				return;
			case VK_TIRE:
			case VK_TREAD: {
				veh_part_t p;
				car_part(h, &p);
				sb_str(effect, tr(TRX(BALL_CAR_FLAT, "Tire flat in ")));
				uint16_t fs = car.flat_s[p.comp];
				if (fs >= 120) {
					sb_u32(effect, (fs + 30u) / 60u, 1);
					sb_str(effect, " min");
				} else {
					sb_u32(effect, fs, 1);
					sb_str(effect, " s");
				}
				return;
			}
			case VK_WINDSHIELD:
				if (h->how & VH_DEFLECT) {
					int32_t dg = sh->turn_cdeg < 0 ? -sh->turn_cdeg : sh->turn_cdeg;
					sb_str(effect, tr(TRX(BALL_CAR_TURNED, "Turned ")));
					sb_u32(effect, (uint32_t)(dg + 50) / 100u, 1);
					sb_str(effect, sh->turn_cdeg > 0 ? tr(TRX(BALL_CAR_DEG_DOWN, " deg down")) :
					       tr(TRX(BALL_CAR_DEG_UP, " deg up")));
				} else {
					sb_str(effect, tr(TRX(BALL_CAR_IN_GLASS, "Stuck in the glass")));
				}
				return;
			case VK_WINDOW:
			case VK_REAR_WINDOW:
				sb_str(effect, tr(TRX(BALL_CAR_SHATTERED, "Window shattered")));
				return;
			default:
				sb_str(effect, tr(TRX(BALL_CAR_LIGHT, "Light broken")));
				return;
			}
		}
	for (uint8_t i = 0; i < sh->n; i++)
		if (sh->hit[i].how & VH_YAW) {
			sb_str(effect, tr(TRX(BALL_CAR_TUMBLING, "Tumbling after ")));
			sb_str(effect, tr(car_part_names[car_group(car_kind(&sh->hit[i]))]));
			return;
		}
	if (sh->kept < 100) {
		sb_str(effect, tr(TRX(BALL_CAR_KEPT, "Kept ")));
		sb_u32(effect, sh->kept, 1);
		sb_str(effect, " %");
	}
}

// The bullet's build as the car sees it: how it spreads on hard things, how it comes apart
static void car_bullet(veh_bullet_t *b)
{
	uint8_t t = bullet_type(), b10 = bore10();
	int32_t ex;
	ball_rifle_t r;
	ball_env_t e;
	ball_inputs(&r, &e);
	b->m_mg = (uint32_t)r.weight_dgr * 648u / 100u;
	b->v_mms = (uint32_t)sim.v_fps * 3048u / 10u;
	b->dia10 = b10;
	int64_t pen = bare_pen(t, b10, sim.v_fps, &ex);
	b->gel_mm = (uint16_t)(pen > 60000 ? 60000 : pen);
	static const uint8_t soft[] = { [BT_SOFT] = 12, [BT_BONDED] = 11, [BT_TIPPED] = 11, [BT_MONO] = 9, [BT_FMJ] = 10,
		[BT_MATCH] = 10, [BT_PELLET] = 16, [BT_SLUG] = 13, [BT_SHOT] = 16, [BT_JHP] = 12, [BT_RHP] = 13,
		[BT_LRN] = 15, [BT_SEG] = 14, [BT_AP] = 6 };
	static const uint8_t kind[] = { [BT_SOFT] = VB_EXPANDING, [BT_BONDED] = VB_BONDED, [BT_TIPPED] = VB_EXPANDING,
		[BT_MONO] = VB_MONO, [BT_FMJ] = VB_JACKETED, [BT_MATCH] = VB_JACKETED, [BT_PELLET] = VB_LEAD,
		[BT_SLUG] = VB_LEAD, [BT_SHOT] = VB_LEAD, [BT_JHP] = VB_HOLLOW, [BT_RHP] = VB_EXPANDING, [BT_LRN] = VB_LEAD,
		[BT_SEG] = VB_SEGMENTED, [BT_AP] = VB_MONO };
	b->soft10 = soft[t];
	b->kind = kind[t];
	if (t == BT_TIPPED && b10 <= 60)
		b->kind = VB_FRAGILE;		// a varmint bullet: thin jacket, polymer tip
}

// What happened to the reptilian, in words: "Heart: out in seconds", "Arm: wounded", "Cover: Engine block"; nothing
// when the shot went by it (*fall_ms: when it slumps, -1 it doesn't)
static void rd_words(sbuf_t *b, int32_t *fall_ms)
{
	*fall_ms = -1;
	if (car.rider_how == RH_COVER) {
		sb_str(b, tr(TRX(BALL_RIDER_COVER, "Cover: ")));
		sb_str(b, tr(car_part_names[car.rider_k % VK_COUNT]));
		return;
	}
	if (car.rider_how != RH_HIT)
		return;
	uint8_t w = worst_of(car.organs);
	if (w == 0xFFu) {
		if (car.rider_k == VK_RIDER_BODY) {
			sb_str(b, tr(TRX(BALL_TOAST_HIT_BODY, "Hit, not the vitals")));
			return;
		}
		sb_str(b, tr(car_part_names[car.rider_k % VK_COUNT]));
		sb_str(b, ": ");
		sb_str(b, tr(TRX(BALL_OUT_MEAT, "wounded")));
		return;
	}
	sb_str(b, tr(o_rider[w].name));
	sb_str(b, ": ");
	switch (o_rider[w].kind) {
	case OK_CNS:
		*fall_ms = 0;
		sb_str(b, tr(TRX(BALL_OUT_CNS, "down at once")));
		break;
	case OK_HEART:
		*fall_ms = 2500;
		sb_str(b, tr(TRX(BALL_OUT_RIDER_HEART, "out in seconds")));
		break;
	case OK_LUNGS:
		*fall_ms = 5000;
		sb_str(b, tr(TRX(BALL_OUT_RIDER_LUNGS, "out in a minute")));
		break;
	case OK_LIVER:
		sb_str(b, tr(TRX(BALL_OUT_LIVER, "dies in hours")));
		break;
	case OK_GUT:
		sb_str(b, tr(TRX(BALL_OUT_RIDER_GUT, "still in the fight")));
		break;
	default:
		sb_str(b, tr(TRX(BALL_OUT_MEAT, "wounded")));
		break;
	}
}

static void car_strike(uint32_t now, int32_t x, int32_t y)
{
	veh_bullet_t b;
	car_bullet(&b);
	car.view = (uint8_t)view_of(TG_CAR);
	car.x = (int16_t)x;
	// the reptilian in its seat as it sits now, in the way with the car's parts
	car.seat = ball_rider();
	car.down = rd_down(now);
	rd_n = car.seat != RD_NONE ? rd_parts(car.view, car.seat, car.down, rd_p) : 0;
	veh_shoot(car.view, x, y + target_height(TG_CAR), &b, rd_p, rd_n, &car.shot);
	car.ms = now ? now : 1;
	rd_strike(now, x);
	// each part that keeps what a hit did: a window out, a tire going flat, a leak, a broken light
	for (uint8_t i = 0; i < car.shot.n; i++) {
		veh_part_t p;
		car_part(&car.shot.hit[i], &p);
		if (p.comp == VC_NONE || car.comp_ms[p.comp])
			continue;
		car.comp_ms[p.comp] = car.ms;
		if (p.comp >= VC_TIRE_LF && p.comp <= VC_TIRE_RR)
			car.flat_s[p.comp] = veh_flat_s(p.kind, b.dia10, (uint16_t)sim.v_fps);
	}
	car.kind[sim.n - 1u] = car.shot.n ? car_kind(&car.shot.hit[0]) : VK_PANEL;
	sbuf_t bo, be;
	static char eff[32];
	sb_init(&bo, sim.msg, sizeof sim.msg);
	sb_init(&be, eff, sizeof eff);
	car_words(&bo, &be);
	if (be.p != eff) {
		sb_init(&bo, sim.msg, sizeof sim.msg);
		sb_str(&bo, eff);
	}
	// the reptilian's fate before the car's
	int32_t fall;
	sb_init(&be, eff, sizeof eff);
	rd_words(&be, &fall);
	if (be.p != eff) {
		sb_init(&bo, sim.msg, sizeof sim.msg);
		sb_str(&bo, eff);
	}
	ui_toast(sim.msg);
	sim.dust_ms = now;
	sim.dust_az = (int32_t)((int64_t)sim.ix * 1000 / ball_p[BP_RANGE]);
	sim.dust_el = (int32_t)((int64_t)sim.iy * 1000 / ball_p[BP_RANGE]);
	sim.dust_s = ball_p[BP_RANGE];
	sim.dust_r_mm = 60;
	sim.dust_kind = 3;	// sparks off the metal
}

// The cutaway's slice on the screen: along the shot (d, mm from 160 mm before the car) left to right, up (y, mm from
// the ground to 1.5 m) bottom to top
typedef struct {
	int x, y, w, h;
	int32_t span;	// mm across its width
} cut_t;

static int cut_d(const cut_t *c, int32_t d)
{
	return c->x + (int)((int64_t)(d + 160) * c->w / c->span);
}

static int cut_y(const cut_t *c, int32_t y)
{
	return c->y + c->h - (int)((int64_t)y * c->h / 1500);
}

static int32_t cut_mm(const cut_t *c, int r)
{
	return (int32_t)((int64_t)(c->y + c->h - r) * 1500 / c->h);
}

// A part's look in the cutaway: drawn solid; as a hollow box section (rails, sills, pillars, subframes, pans); as a
// tube (round in section, or a hollow bar along the way); or as what it is (CUT_OWN: the engine, its head, the
// gearbox, a brake, a spring, a seat...)
enum { CUT_FILL, CUT_BOX, CUT_TUBE, CUT_OWN };

static uint8_t cut_style(const veh_part_t *p)
{
	switch (p->kind) {
	case VK_PILLAR: case VK_SILL: case VK_ROOF_RAIL: case VK_SUBFRAME: case VK_RAIL: case VK_BUMPER_BEAM:
	case VK_TUNNEL: case VK_INTAKE: case VK_MANIFOLD: case VK_STRUT: case VK_HVAC: case VK_FLOOR_BEAM:
		return CUT_BOX;
	case VK_RESERVOIR:
		return p->mat == VM_WATER ? CUT_FILL : CUT_BOX;
	case VK_OIL_PAN: case VK_EXHAUST:
		return p->mat == VM_OIL ? CUT_FILL : CUT_BOX;
	case VK_BEAM: case VK_RACK: case VK_AXLE:
		return CUT_TUBE;
	case VK_BOOSTER: case VK_MASTER: case VK_STARTER: case VK_COMPRESSOR: case VK_AIRBOX: case VK_CATALYST:
	case VK_PEDALS: case VK_CLUSTER: case VK_SCREEN: case VK_AIRBAG: case VK_RETRACTOR: case VK_FUEL_PUMP:
	case VK_MOUNT:
		return CUT_OWN;
	case VK_ENGINE: case VK_HEAD: case VK_GEARBOX: case VK_ALTERNATOR: case VK_BATTERY: case VK_RADIATOR:
	case VK_CONDENSER: case VK_FAN: case VK_BRAKE: case VK_HUB: case VK_SPRING: case VK_SEAT: case VK_HEADREST:
	case VK_STEERING: case VK_SPEAKER: case VK_CALIPER:
		return p->mat == VM_WATER || (p->kind == VK_HEAD && p->mat == VM_PLASTIC) ? CUT_FILL : CUT_OWN;
	default:
		return CUT_FILL;
	}
}

// Its color: the paint on the outer skins, a red caliper, the lenses; else its material's (iron and steel gray,
// aluminum pale, glass and coolant blue, plastic and rubber black on the car's dim shape, foam brown, fuel red, oil
// brown)
static color_t cut_color(const veh_part_t *p)
{
	static const uint8_t mat_col[VM_COUNT] = { [VM_STEEL] = C_STEEL, [VM_HSS] = C_WHITE, [VM_IRON] = C_STEEL,
		[VM_ALU] = C_SKY2, [VM_GLASS_LAM] = C_SKY, [VM_GLASS_TMP] = C_SKY, [VM_LEAD] = C_STEEL,
		[VM_PLASTIC] = C_BLACK, [VM_FOAM] = C_WOOD, [VM_RUBBER] = C_BLACK, [VM_FUEL] = C_RED, [VM_WATER] = C_SKY,
		[VM_OIL] = C_WOOD };
	switch (p->kind) {
	case VK_PANEL: case VK_DOOR: case VK_HOOD: case VK_ROOF: case VK_TRUNK: case VK_BUMPER: case VK_MIRROR:
		return p->mat == VM_STEEL || p->mat == VM_PLASTIC ? col[C_HIDE] : col[mat_col[p->mat]];
	case VK_CALIPER: case VK_TAILLIGHT:
		return col[C_RED];
	case VK_HEADLIGHT: case VK_PLATE: case VK_RESERVOIR:
		return p->mat == VM_WATER ? col[C_SKY] : col[C_WHITE];
	default:
		return col[mat_col[p->mat < VM_COUNT ? p->mat : VM_STEEL]];
	}
}

// Where the part lies in the slice at a pixel row: its span along the shot in pixels (false: not on this row). A
// ring round across the way (a tire end on) gives its near side here and its far side in *b0..*b1
static bool cut_row(const cut_t *c, const veh_part_t *p, int r, int *a0, int *a1, int *b0, int *b1)
{
	int32_t ya = cut_mm(c, r), d0, d1;
	*b0 = 1;
	*b1 = 0;
	if (!veh_part_at(p, car.x, ya))
		return false;
	veh_part_span(p, ya, &d0, &d1);
	if (d1 < d0)
		return false;
	*a0 = cut_d(c, d0);
	*a1 = cut_d(c, d1);
	if ((p->flags & VP_DISC) && p->hole_pc) {
		// its middle not of it: the hole's chord out of the span
		int32_t dc = (p->d0 + p->d1) / 2, rd = (p->d1 - p->d0) / 2 * p->hole_pc / 100;
		int32_t cy = (p->y0 + p->y1) / 2, ry = (p->y1 - p->y0) / 2 * p->hole_pc / 100, dy = ya - cy;
		if (ry > 0 && dy * dy < ry * ry) {
			int32_t h = (int32_t)((int64_t)rd * isqrt((int64_t)ry * ry - (int64_t)dy * dy) / ry);
			*b0 = cut_d(c, dc + h);
			*b1 = *a1;
			*a1 = cut_d(c, dc - h);
		}
	}
	return true;
}

// The rows a part is on in the slice and its widest reach along the shot, pixels (false: not in the slice)
static bool cut_box(const cut_t *c, const veh_part_t *p, int *x0, int *y0, int *x1, int *y1)
{
	*x0 = INT16_MAX;
	*x1 = INT16_MIN;
	*y0 = INT16_MAX;
	*y1 = INT16_MIN;
	for (int r = cut_y(c, p->y1); r <= cut_y(c, p->y0); r++) {
		int a0, a1, b0, b1;
		if (!cut_row(c, p, r, &a0, &a1, &b0, &b1))
			continue;
		*x0 = a0 < *x0 ? a0 : *x0;
		*x1 = (b1 >= b0 ? b1 : a1) > *x1 ? (b1 >= b0 ? b1 : a1) : *x1;
		*y0 = r < *y0 ? r : *y0;
		*y1 = r > *y1 ? r : *y1;
	}
	return *x1 >= *x0;
}

static void cut_fill(int x0, int y0, int x1, int y1, color_t k)
{
	if (x1 >= x0 && y1 >= y0)
		gfx_fill(x0, y0, x1 - x0 + 1, y1 - y0 + 1, k);
}

// A part drawn solid, row by row (a part of several walls as its walls, the air between them dark). Rubber, black,
// gets a gray edge either side so a tire's section shows against the dark round it, and its walls 2 pixels at least
static void cut_solid(const cut_t *c, const veh_part_t *p, color_t k)
{
	int32_t walls = p->plates ? p->plates : 1, span = p->d1 - p->d0;
	bool thin = p->thick && (int32_t)p->thick / 10 * 2 < span && walls < 12 && !(p->flags & VP_DISC);
	if (p->mat == VM_RUBBER && !thin)
		for (int r = cut_y(c, p->y1); r <= cut_y(c, p->y0); r++) {
			int a0, a1, b0, b1;
			if (!cut_row(c, p, r, &a0, &a1, &b0, &b1))
				continue;
			gfx_hline(a0 - 1, r, (a1 - a0 > 2 ? a1 - a0 : 2) + 2, col[C_STEEL]);
			if (b1 >= b0)
				gfx_hline(b0 - 1, r, (b1 - b0 > 2 ? b1 - b0 : 2) + 2, col[C_STEEL]);
		}
	for (int r = cut_y(c, p->y1); r <= cut_y(c, p->y0); r++) {
		int a0, a1, b0, b1;
		if (!cut_row(c, p, r, &a0, &a1, &b0, &b1))
			continue;
		if (!thin) {
			int mw = p->mat == VM_RUBBER ? 2 : 1;	// a tire's walls at least 2 pixels: its section reads
			gfx_hline(a0, r, a1 - a0 > mw ? a1 - a0 : mw, k);
			if (b1 >= b0)
				gfx_hline(b0, r, b1 - b0 > mw ? b1 - b0 : mw, k);
			continue;
		}
		int32_t d0 = cut_mm(c, r), dd0, dd1;
		veh_part_span(p, d0, &dd0, &dd1);
		for (int32_t w = 0; w < walls; w++) {
			int32_t dw = walls == 1 ? dd0 : dd0 + span * w / (walls - 1);
			int a = cut_d(c, dw), b = cut_d(c, dw + p->thick / 10 / walls);
			gfx_hline(a, r, b > a ? b - a : 1, k);
		}
	}
}

// A hollow box section (or a tube along the way): its walls round the part's rows, the air inside dark
static void cut_hollow(const cut_t *c, const veh_part_t *p, color_t k)
{
	int top = INT16_MAX, bot = INT16_MIN;
	for (int r = cut_y(c, p->y1); r <= cut_y(c, p->y0); r++) {
		int a0, a1, b0, b1;
		if (!cut_row(c, p, r, &a0, &a1, &b0, &b1))
			continue;
		top = r < top ? r : top;
		bot = r;
	}
	for (int r = top; r <= bot; r++) {
		int a0, a1, b0, b1;
		if (!cut_row(c, p, r, &a0, &a1, &b0, &b1))
			continue;
		if (r == top || r == bot) {
			gfx_hline(a0, r, a1 > a0 ? a1 - a0 + 1 : 1, k);
		} else {
			gfx_pixel(a0, r, k);
			gfx_pixel(a1, r, k);
		}
	}
}

// An inline four's block across its crank (from the side the car is shot through it across): its four bores, the
// pistons in them (an inline four's: the outer two up, the inner two down), the rods to the crank along its foot.
// Along its crank (shot from the front or behind), the one bore the slice cuts, the water jacket either side, the
// piston, the rod and the crank's throw and counterweight
static void cut_engine(int x0, int y0, int x1, int y1, bool across)
{
	int w = x1 - x0 + 1, h = y1 - y0 + 1;
	cut_fill(x0, y0, x1, y1, col[C_STEEL]);
	int deck = y0 + 1, bore_h = h * 55 / 100, crank = y0 + h * 80 / 100, throw = h / 10 > 1 ? h / 10 : 1;
	int n = across ? 4 : 1;
	int pitch = across ? (w - 4) / 4 : w;
	for (int i = 0; i < n; i++) {
		int bx = across ? x0 + 2 + i * pitch + pitch / 8 : x0 + w * 35 / 100;
		int bw = across ? pitch * 3 / 4 : w * 30 / 100;
		if (bw < 1)
			bw = 1;
		if (!across) {
			cut_fill(bx - 2, deck + 1, bx - 2, deck + bore_h - 2, col[C_SKY]);	// the water jacket
			cut_fill(bx + bw + 1, deck + 1, bx + bw + 1, deck + bore_h - 2, col[C_SKY]);
		}
		cut_fill(bx, deck, bx + bw - 1, deck + bore_h - 1, col[C_BLACK]);
		bool up = !across || i == 0 || i == 3;
		int ph = bore_h * 30 / 100 > 1 ? bore_h * 30 / 100 : 1;
		int pt = up ? deck + 1 : deck + bore_h - ph - 1;
		cut_fill(bx, pt, bx + bw - 1, pt + ph - 1, col[C_SKY2]);
		int pin = bx + bw / 2, cy = crank + (up ? -throw : throw);
		gfx_line(pin, pt + ph, pin, cy, 1, col[C_WHITE]);
		gfx_disc(pin, cy, throw > 2 ? 2 : 1, col[C_WHITE]);
	}
	if (across) {
		gfx_hline(x0 + 1, crank, w - 2, col[C_HIDE2]);	// the crank along the block's foot
	} else {
		int cx = x0 + w * 50 / 100;
		gfx_disc(cx, crank, throw + 2, col[C_HIDE2]);	// the crank end on, its counterweight below
		gfx_disc(cx, crank + throw + 1, throw, col[C_HIDE2]);
		gfx_disc(cx, crank - throw, 1, col[C_WHITE]);
	}
}

// The head on the block: aluminum, its cams (across: along the head with a lobe over each bore; along: the two
// cams end on) and the valves down from them
static void cut_head(int x0, int y0, int x1, int y1, bool across)
{
	int w = x1 - x0 + 1, h = y1 - y0 + 1;
	cut_fill(x0, y0, x1, y1, col[C_SKY2]);
	if (across) {
		for (int k = 0; k < 2; k++) {
			int cy = y0 + h * (30 + 35 * k) / 100;
			gfx_hline(x0 + 2, cy, w - 4, col[C_HIDE2]);
			for (int i = 0; i < 4; i++) {
				int vx = x0 + 2 + (w - 4) * (2 * i + 1) / 8 + (k ? 1 : -1);
				gfx_pixel(vx, cy - 1, col[C_HIDE2]);			// the lobe
				gfx_vline(vx, cy + 1, y1 - cy, col[C_WHITE]);	// the valve
			}
		}
	} else {
		int r = h / 5 > 1 ? h / 5 : 1;
		for (int k = 0; k < 2; k++) {
			int cx = x0 + w * (30 + 40 * k) / 100, cy = y0 + h / 3;
			gfx_disc(cx, cy, r, col[C_HIDE2]);
			gfx_line(cx, cy + r, x0 + w / 2 + (k ? 1 : -1), y1, 1, col[C_WHITE]);
		}
	}
}

// A coil spring round its damper
static void cut_spring(int x0, int y0, int x1, int y1)
{
	int w = x1 - x0 + 1, mid = x0 + w / 2;
	cut_fill(mid - w / 6, y0, mid + w / 6, y1, col[C_STEEL]);
	for (int yy = y0; yy + 2 <= y1; yy += 3)
		gfx_line(x0, yy, x1, yy + 2, 1, col[C_WHITE]);
}

// One part in the slice, drawn as what it is
static void cut_part(const cut_t *c, const veh_part_t *p, bool own_pass)
{
	uint8_t st = cut_style(p);
	if ((st == CUT_FILL) == own_pass)
		return;
	color_t k = cut_color(p);
	int x0, y0, x1, y1;
	if (st == CUT_FILL) {
		if (p->flags & VP_SPOKES && p->flags & VP_DISC) {
			// a wheel's spokes on its outer face, end on: five, one straight up, and the middle
			if (!cut_box(c, p, &x0, &y0, &x1, &y1))
				return;
			int cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, rx = (x1 - x0) / 2 > 0 ? (x1 - x0) / 2 : 1;
			int ry = (y1 - y0) / 2 > 0 ? (y1 - y0) / 2 : 1;
			gfx_disc(cx, cy, rx / 5, k);
			for (int i = 0; i < 5; i++) {
				int32_t a = 90 + 72 * i;
				gfx_line(cx, cy, cx + rx * nav_cos_q14(a) / 16384, cy - ry * nav_sin_q14(a) / 16384, 2, k);
			}
			return;
		}
		cut_solid(c, p, k);
		return;
	}
	if (!cut_box(c, p, &x0, &y0, &x1, &y1))
		return;
	int w = x1 - x0 + 1, h = y1 - y0 + 1;
	bool across = car.view == VV_SIDE;
	switch (st) {
	case CUT_BOX:
		cut_hollow(c, p, k);
		return;
	case CUT_TUBE:
		if (w <= 2 * h) {
			int rx = w / 2 > 0 ? w / 2 : 1, ry = h / 2 > 0 ? h / 2 : 1;
			gfx_ellipse(x0 + w / 2, y0 + h / 2, rx, ry, k);
			if (rx > 1 && ry > 1)
				gfx_ellipse(x0 + w / 2, y0 + h / 2, rx - 1, ry - 1, col[C_BLACK]);
		} else {
			cut_hollow(c, p, k);
		}
		return;
	default:
		break;
	}
	switch (p->kind) {
	case VK_ENGINE:
		cut_engine(x0, y0, x1, y1, across);
		break;
	case VK_HEAD:
		cut_head(x0, y0, x1, y1, across);
		break;
	case VK_GEARBOX:
		// the case and its gears
		cut_hollow(c, p, k);
		for (int i = 0; i < 3; i++) {
			int r = (w < h ? w : h) / 5;
			gfx_circle(x0 + w * (25 + 25 * i) / 100, y0 + h * (i == 1 ? 60 : 40) / 100, r > 1 ? r : 1, col[C_WHITE]);
		}
		break;
	case VK_ALTERNATOR:
		cut_fill(x0, y0, x1, y1, k);
		gfx_disc(x0 + w / 2, y0 + h / 2, (w < h ? w : h) / 3, col[C_HIDE2]);
		break;
	case VK_BATTERY:
		// the case, its lead plates, the terminals on top (the positive red)
		cut_fill(x0, y0, x1, y1, col[C_BLACK]);
		for (int xx = x0 + 2; xx < x1 - 1; xx += 2)
			gfx_vline(xx, y0 + h / 4, h / 2, col[C_STEEL]);
		cut_fill(x0 + w / 6, y0 - 1, x0 + w / 6 + 1, y0, col[C_RED]);
		cut_fill(x1 - w / 6 - 1, y0 - 1, x1 - w / 6, y0, col[C_STEEL]);
		break;
	case VK_RADIATOR:
	case VK_CONDENSER:
		// its tubes over the coolant, the tanks at top and bottom
		if (w > 4) {
			for (int xx = x0; xx <= x1; xx += 3)
				gfx_vline(xx, y0, h, k);
			gfx_hline(x0, y0, w, col[C_HIDE2]);
			gfx_hline(x0, y1, w, col[C_HIDE2]);
		} else {
			cut_solid(c, p, k);
			for (int yy = y0; yy <= y1; yy += 2)
				gfx_hline(x0, yy, w, col[C_WHITE]);	// its fins edge on
		}
		break;
	case VK_FAN:
		cut_fill(x0, y0, x1, y1, col[C_BLACK]);
		gfx_disc(x0 + w / 2, y0 + h / 2, (w < h ? w : h) / 4 > 0 ? (w < h ? w : h) / 4 : 1, col[C_STEEL]);
		break;
	case VK_BRAKE:
		// the disc: side on its two faces and the vanes' gap; end on the disc with its hat
		cut_solid(c, p, k);
		if (p->flags & VP_DISC)
			gfx_disc(x0 + w / 2, y0 + h / 2, (w < h ? w : h) * 22 / 100, col[C_HIDE2]);
		break;
	case VK_CALIPER:
		cut_fill(x0, y0, x1, y1, k);
		if (w > 3 && h > 3)
			cut_fill(x0 + 1, y0 + h / 3, x1 - 1, y0 + h / 3, col[C_BLACK]);	// the pads' slot
		break;
	case VK_HUB:
		cut_solid(c, p, k);
		gfx_disc(x0 + w / 2, y0 + h / 2, (w < h ? w : h) / 4, col[C_HIDE2]);	// the bearing
		break;
	case VK_SPRING:
		cut_spring(x0, y0, x1, y1);
		break;
	case VK_SEAT:
		cut_solid(c, p, k);
		break;
	case VK_HEADREST:
		cut_solid(c, p, k);
		gfx_vline(x0 + w / 3, y1, cut_y(c, p->y0) - y1 + 4, col[C_STEEL]);	// its posts into the back
		gfx_vline(x1 - w / 3, y1, cut_y(c, p->y0) - y1 + 4, col[C_STEEL]);
		break;
	case VK_STEERING:
		if (p->plates > 1) {
			gfx_line(x0, y1, x1, y0, 2, col[C_STEEL]);	// the column up to the wheel
		} else if (across) {
			// the wheel side on: its rim's two sections, the hub with the airbag, the spokes between
			int rr = w / 6 > 1 ? w / 6 : 1;
			gfx_line(x0 + w / 2, y0 + rr, x0 + w / 2, y1 - rr, 1, col[C_STEEL]);
			gfx_disc(x0 + w / 2, y0 + rr, rr, col[C_HIDE2]);
			gfx_disc(x0 + w / 2, y1 - rr, rr, col[C_HIDE2]);
			cut_fill(x0 + w / 2 - rr, y0 + h / 2 - rr, x0 + w / 2 + rr, y0 + h / 2 + rr, col[C_HIDE2]);
		} else {
			gfx_line(x0, y0, x1, y1, 2, col[C_HIDE2]);	// the wheel edge on, raked toward the driver
			gfx_disc(x0 + w / 2, y0 + h / 2, 2, col[C_STEEL]);
		}
		break;
	case VK_SPEAKER:
		// its magnet, its cone open to the cabin
		cut_fill(x0, y0 + h / 3, x0 + w / 3, y1 - h / 3, col[C_STEEL]);
		gfx_tri(x0 + w / 3, y0 + h / 2, x1, y0, x1, y1, col[C_HIDE2]);
		break;
	case VK_BOOSTER:
		// the brake booster's drum: across, round with its diaphragm; along, its two shells
		if (across) {
			gfx_ellipse(x0 + w / 2, y0 + h / 2, w / 2, h / 2, k);
			gfx_ellipse(x0 + w / 2, y0 + h / 2, w / 2 - 1 > 0 ? w / 2 - 1 : 0, h / 2 - 1 > 0 ? h / 2 - 1 : 0,
				    col[C_BLACK]);
			gfx_hline(x0 + 1, y0 + h / 2, w - 2, k);
		} else {
			cut_hollow(c, p, k);
			gfx_vline(x0 + w / 2, y0 + 1, h - 2, k);
		}
		break;
	case VK_MASTER:
		// the master cylinder, its fluid's reservoir on top
		cut_fill(x0, y0 + h / 3, x1, y1, k);
		cut_fill(x0 + w / 4, y0, x1 - w / 4, y0 + h / 3, col[C_WHITE]);
		break;
	case VK_STARTER:
		// a drum with its pinion: across, along its length; along, end on
		if (across) {
			cut_fill(x0, y0, x1, y1, k);
			gfx_disc(x1, y0 + h / 2, h / 3 > 0 ? h / 3 : 1, col[C_WHITE]);
		} else {
			gfx_ellipse(x0 + w / 2, y0 + h / 2, w / 2, h / 2, k);
		}
		break;
	case VK_COMPRESSOR:
		cut_fill(x0, y0, x1, y1, k);
		gfx_circle(x0 + w / 2, y0 + h / 2, (w < h ? w : h) / 3 > 0 ? (w < h ? w : h) / 3 : 1, col[C_BLACK]);
		break;
	case VK_AIRBOX:
		// its box and the filter's pleats
		cut_hollow(c, p, col[C_STEEL]);
		for (int xx = x0 + 2; xx < x1 - 1; xx += 2)
			gfx_line(xx, y0 + h / 3, xx + 1, y1 - h / 3, 1, col[C_WHITE]);
		break;
	case VK_CATALYST:
		// its shell round the ceramic honeycomb
		cut_hollow(c, p, k);
		for (int xx = x0 + 2; xx < x1 - 1; xx += 2)
			gfx_vline(xx, y0 + 1, h - 2, col[C_HIDE2]);
		break;
	case VK_PEDALS:
		// the pedal arms down from their box, the pads
		for (int i = 0; i < 2; i++) {
			int px = x0 + w * (30 + 40 * i) / 100;
			gfx_line(px, y0, px - w / 5, y1 - 1, 1, k);
			cut_fill(px - w / 5 - 1, y1 - 2, px - w / 5 + 1, y1, k);
		}
		gfx_hline(x0, y0, w, k);
		break;
	case VK_CLUSTER:
	case VK_SCREEN:
		// the black housing, its glass face toward the driver, the gauges' dials
		cut_fill(x0, y0, x1, y1, col[C_BLACK]);
		gfx_rect(x0, y0, w, h, col[C_HIDE2]);
		if (p->kind == VK_CLUSTER && w > 6 && h > 2) {
			gfx_circle(x0 + w / 3, y0 + h / 2, h / 3 > 0 ? h / 3 : 1, col[C_WHITE]);
			gfx_circle(x1 - w / 3, y0 + h / 2, h / 3 > 0 ? h / 3 : 1, col[C_WHITE]);
		} else {
			cut_fill(x0 + 1, y0 + 1, x1 - 1, y1 - 1, col[C_SKY]);
		}
		break;
	case VK_AIRBAG:
		// the inflator and the folded bag
		cut_fill(x0, y0 + h / 2, x0 + w / 3, y1, col[C_STEEL]);
		for (int yy = y0; yy < y1; yy += 2)
			gfx_hline(x0 + w / 3 + 1, yy, w - w / 3 - 1, col[C_WHITE]);
		break;
	case VK_RETRACTOR:
		// the belt's reel and its webbing up the pillar
		gfx_disc(x0 + w / 2, y1 - w / 2, w / 2 > 1 ? w / 2 : 1, k);
		gfx_vline(x0 + w / 2 + w / 2, y0, h - w / 2, col[C_BLACK]);
		break;
	case VK_FUEL_PUMP:
		gfx_rect(x0, y0, w, h, col[C_WHITE]);
		gfx_disc(x0 + w / 2, y1 - h / 4, (w < h ? w : h) / 4 > 0 ? (w < h ? w : h) / 4 : 1, col[C_WHITE]);
		break;
	case VK_MOUNT:
		// the rubber block in its steel bracket
		cut_fill(x0, y0, x1, y1, col[C_STEEL]);
		cut_fill(x0 + 1, y0 + 1, x1 - 1, y1 - 1, col[C_BLACK]);
		break;
	default:
		cut_solid(c, p, k);
		break;
	}
}

// The cutaway for 8 s after a shot: a slice of the car along the bullet's path, the shooter's side on the left, the car's
// shape behind it dim (from the side its front view, from the ends its side view), on it every part the slice cuts
// drawn as what it is (the engine's bores, pistons and crank, the head's cams, box sections hollow, the brake and
// its red caliper, springs on their dampers, the seats, the shell's sheets), the bullet's line through them (turned
// at a windshield, bits of it where it broke up), where it stopped or its way out; under it the parts in order, how it
// ended, the effect
// The reptilian in the slice: its parts the slice crosses in its green, inside them its organs in theirs, row by
// row, a run of one color at a time
static void rd_cut(const cut_t *c)
{
	for (int r = c->y; r < c->y + c->h; r++) {
		int32_t y = cut_mm(c, r);
		for (uint8_t j = 0; j < rd_n; j++) {
			int32_t a, b;
			if (!veh_part_at(&rd_p[j], car.x, y))
				continue;
			veh_part_span(&rd_p[j], y, &a, &b);
			veh_part_chord(&rd_p[j], car.x, y, &a, &b);
			if (b < a)
				continue;
			int p0 = cut_d(c, a), p1 = cut_d(c, b), run = p0;
			uint8_t k = C_LIZ;
			for (int px = p0; px <= p1; px++) {
				uint8_t kk = C_LIZ;
				if (px < p1) {
					int32_t d = (int32_t)((int64_t)(px - c->x) * c->span / c->w) - 160, X, Z;
					rd_car_pt(car.view, car.x, d, &X, &Z);
					uint16_t m = rd_organs_at(car.seat, car.down, X, y, Z);
					for (uint8_t i = 0; m; i++, m >>= 1)
						if (m & 1u)
							kk = o_rider[i].c;
				}
				if (kk != k || px == p1) {
					gfx_hline(run, r, px - run, col[k]);
					run = px;
					k = kk;
				}
			}
		}
	}
}

static void car_panel(int x, int y, int w, uint32_t now)
{
	(void)now;
	const font_t *f = &font_5x8;
	const veh_view_t *vv = veh_view(car.view);
	// the car's depth and the mirrors' 160 mm either side; a long car shot short of its middle: as far as the shot went
	// (all of it, the reptilian in its seat in the way)
	cut_t cs;
	cs.span = vv->depth + 320;
	if (!car.shot.exit && car.shot.stop_d + 900 < cs.span && cs.span > 2200 && car.rider_how == RH_NONE)
		cs.span = car.shot.stop_d + 900 > 2200 ? car.shot.stop_d + 900 : 2200;
	cs.w = w - 6;
	cs.h = (int)(1500 * cs.w / cs.span);
	// the words: the effect on the car, and under it (or in its place) what it did to the reptilian
	static char t[64], fit[48], eff[32];
	sbuf_t b, be;
	sb_init(&b, t, sizeof t);
	sb_init(&be, eff, sizeof eff);
	car_words(&b, &be);
	int lines = car.rider_how != RH_NONE && be.p != eff ? 4 : 3;
	int h = cs.h + lines * (f->h + 1) + 10;
	gfx_fill(x, y, w, h, col[C_BLACK]);
	gfx_rect(x, y, w, h, col[C_STEEL]);
	cs.x = x + 3;
	cs.y = y + 3;
	const cut_t *c = &cs;
#define DPX(d) cut_d(c, d)
#define YPX(yy) cut_y(c, yy)
	gfx_clip(cs.x, cs.y, cs.w, cs.h);
	// the car's shape behind, dim: its front from the side (across it), its side from the ends (along it)
	view_t pv = { .d = 1000, .kq = (int32_t)(((int64_t)cs.w << 16) / cs.span) };
	pv.cy = YPX(725);
	int32_t xs_was = xs_q16;
	if (car.view == VV_SIDE) {
		pv.cx = DPX(900);
		xs_q16 = 65536;
		shape_ink = C_HIDE2;
		shapes(&pv, car_front, sizeof car_front / sizeof car_front[0], -725, 65536);
	} else {
		pv.cx = DPX(2300);
		xs_q16 = car.view == VV_FRONT ? -65536 : 65536;
		shape_ink = C_HIDE2;
		shapes(&pv, car_side, sizeof car_side / sizeof car_side[0], -725, 65536);
	}
	shape_ink = -1;
	xs_q16 = xs_was;
	gfx_hline(cs.x, YPX(0), cs.w, col[C_WOOD]);	// the ground
	// every part in the slice: the solid ones, then the hollow ones and those drawn as what they are on them
	for (int pass = 0; pass < 2; pass++)
		for (uint8_t i = 0; i < vv->n; i++)
			for (uint8_t far = 0; far < 2; far++) {
				if ((far && !(vv->p[i].flags & (VP_BOTH | VP_PAIR))) || (vv->p[i].flags & VP_HIDDEN))
					continue;
				veh_part_t p;
				veh_part(car.view, i, far != 0, &p);
				if (car.x < p.x0 - 600 || car.x > p.x1 + 600)
					continue;	// nowhere near the slice (a leaning part reaches a little past its box)
				cut_part(c, &p, pass == 1);
			}
	if (car.seat != RD_NONE)
		rd_cut(c);
	// the bullet's line: in from the left at the shot's height, turned where a windshield turned it, to where it
	// stopped (a red dot) or out the far side (an arrow); broken up, its bits on ahead
	const veh_shot_t *shot = &car.shot;
	int32_t y0 = shot->n ? shot->hit[0].y_in : shot->stop_y;
	int32_t kd = -160, ky = y0;
	for (uint8_t i = 0; i < shot->n; i++)
		if (shot->hit[i].how & VH_DEFLECT) {
			kd = shot->hit[i].d_in;
			ky = shot->hit[i].y_in;
			gfx_line(DPX(-160), YPX(y0), DPX(kd), YPX(ky), 1, col[C_WHITE]);
			break;
		}
	gfx_line(DPX(kd), YPX(ky), DPX(shot->stop_d), YPX(shot->stop_y), 1, col[C_WHITE]);
	for (uint8_t i = 0; i < shot->n; i++)
		if (shot->hit[i].how & VH_SPLIT) {
			uint32_t hs = hash(car.ms + i);
			int32_t d = shot->hit[i].d_out;
			for (int k = 0; k < 6; k++) {
				int32_t fd = d + 40 + (int32_t)(hs >> (k * 4) & 15u) * 25, fy = shot->hit[i].y_in +
					(int32_t)(hs >> (k * 3) & 15u) * 12 - 90;
				if (fd < shot->stop_d)
					gfx_pixel(DPX(fd), YPX(fy), col[C_WHITE]);
			}
		}
	if (shot->exit) {
		int ex = DPX(vv->depth + 150), ey = YPX(shot->stop_y);
		gfx_line(ex - 4, ey - 3, ex, ey, 1, col[C_WHITE]);
		gfx_line(ex - 4, ey + 3, ex, ey, 1, col[C_WHITE]);
	} else {
		gfx_disc(DPX(shot->stop_d), YPX(shot->stop_y), 2, col[C_RED]);
	}
	gfx_clip_off();
	// the words: the parts it went through (a door's layers one door), how it ended, the effect
	sb_init(&b, t, sizeof t);
	uint8_t last = 0xFF;
	bool last_far = false;
	for (uint8_t i = 0; i < shot->n; i++) {
		uint8_t g = car_group(car_kind(&shot->hit[i]));
		bool far = (shot->hit[i].how & VH_FAR) != 0;
		if (g == last && far == last_far)
			continue;
		if (b.p != t)
			sb_str(&b, ">");
		sb_str(&b, tr(car_part_names[g]));
		last = g;
		last_far = far;
	}
	int ty = cs.y + cs.h + 4;
	gfx_text_fit(f, t, w - 6, fit, sizeof fit);
	gfx_text(f, x + 3, ty, fit, col[C_WHITE]);
	sb_init(&b, t, sizeof t);
	sb_init(&be, eff, sizeof eff);
	car_words(&b, &be);
	gfx_text_fit(f, t, w - 6, fit, sizeof fit);
	gfx_text(f, x + 3, ty + f->h + 1, fit, col[C_WHITE]);
	gfx_text_fit(f, eff, w - 6, fit, sizeof fit);
	gfx_text(f, x + 3, ty + 2 * (f->h + 1), fit, col[C_RED]);
	if (car.rider_how != RH_NONE) {
		// the reptilian's fate: red for a wound to its vitals
		int ry = ty + (lines - 1) * (f->h + 1);
		int32_t fall;
		sb_init(&be, eff, sizeof eff);
		rd_words(&be, &fall);
		uint8_t wo = worst_of(car.organs);
		gfx_text_fit(f, eff, w - 6, fit, sizeof fit);
		gfx_text(f, x + 3, ry, fit, car.rider_how == RH_HIT && wo != 0xFFu && o_rider[wo].kind >= OK_LUNGS ?
			 col[C_RED] : col[C_WHITE]);
	}
#undef DPX
#undef YPX
}

// --- Paper: the hit close up ---

// A length on paper in words: cm to a tenth (the rings and the 1 cm grid), inches to a hundredth (the 1 in grid)
static void paper_len(sbuf_t *b, int32_t mm, bool inch)
{
	uint32_t a = (uint32_t)(mm < 0 ? -mm : mm);
	if (inch) {
		uint32_t h = (a * 1000u + 127u) / 254u;		// hundredths of an inch
		sb_u32(b, h / 100u, 1);
		sb_chr(b, '.');
		sb_u32(b, h % 100u, 2);
		sb_str(b, " in");
	} else {
		sb_u32(b, a / 10u, 1);				// mm: tenths of a cm
		sb_chr(b, '.');
		sb_u32(b, a % 10u, 1);
		sb_str(b, " cm");
	}
}

// The ring a hole scores on the rings (25 mm apart, the 10 the inner): touching a line, the higher; 0 off them
static int paper_ring(int32_t x, int32_t y, int32_t d)
{
	int32_t r = isqrt((int64_t)x * x + (int64_t)y * y) - d / 2;
	return r <= 150 ? 10 - (r > 0 ? (r - 1) / 25 : 0) : 0;
}

// The close-up: the face round the point of aim and the last hit (as wide as both need with a margin, 6 cm at least,
// the face at most), the holes the bullet's size, the last ringed red, the point of aim a red cross. Under it: on the
// rings the ring it scored; where it went from the point of aim; on a grid what to dial (or hold) to put the next one
// on it; and from two shots on, the rings' score or the grid's group (its widest, center to center, as long and as an
// angle)
static void paper_panel(int x, int y, int w, int hmax)
{
	uint8_t tg = (uint8_t)ball_p[BP_TARGET];
	const font_t *f = &font_5x8;
	bool inch = tg == TG_GRID_IN, rings = tg == TG_RINGS;
	int lines = sim.n >= 2 ? 3 : 2, vw = w - 4;
	if (vw + 6 + lines * (f->h + 1) + 2 > hmax)
		vw = hmax - 6 - lines * (f->h + 1) - 2;		// a short screen: a wide, low window
	int h = vw + 6 + lines * (f->h + 1) + 2;
	gfx_fill(x, y, w, h, col[C_BLACK]);
	gfx_rect(x, y, w, h, col[C_STEEL]);
	int32_t d = ball_p[BP_RANGE] > 0 ? ball_p[BP_RANGE] : 100;
	int32_t hx = sim.hit[sim.n - 1u].x, hy = sim.hit[sim.n - 1u].y, ax = hx - sim.err_x, ay = hy - sim.err_y;
	int32_t dx = hx - ax < 0 ? ax - hx : hx - ax, dy = hy - ay < 0 ? ay - hy : hy - ay;
	int32_t span = 2 * (dx > dy ? dx : dy) + 50, face = rings ? 600 : 460;
	span = span < 60 ? 60 : span > face ? face : span;
	view_t pv = { .cx = x + w / 2, .cy = y + 2 + vw / 2, .d = d,
		      .kq = (int32_t)((int64_t)vw * 65536 * d / ((int64_t)span * 1000)) };
	pv.ax = ur(&pv, (hx + ax) / 2);
	pv.ay = ur(&pv, (hy + ay) / 2);
	gfx_clip(x + 2, y + 2, w - 4, vw);
	paper(&pv, tg);
	int px = px_x(&pv, ur(&pv, ax)), py = px_y(&pv, ur(&pv, ay));
	gfx_hline(px - 4, py, 9, col[C_RED]);
	gfx_vline(px, py - 4, 9, col[C_RED]);
	gfx_clip_off();
	static char t[40], fit[40];
	sbuf_t b;
	int ty = y + vw + 6;
	// the ring, or where it went; then where it went, or what to dial or hold
	for (int line = 0; line < 2; line++) {
		sb_init(&b, t, sizeof t);
		color_t c = col[C_WHITE];
		if (line == 0 && rings) {
			int ring = paper_ring(hx, hy, sim.hit[sim.n - 1u].d);
			if (ring) {
				sb_str(&b, tr(TRX(BALL_PAPER_RING, "Ring ")));
				sb_u32(&b, (uint32_t)ring, 1);
			} else {
				sb_str(&b, tr(TRX(BALL_PAPER_OFF, "Off the rings")));
			}
			c = col[C_RED];
		} else if (line == (rings ? 1 : 0)) {
			if (sim.err_y == 0 && sim.err_x == 0) {
				sb_str(&b, tr(TRX(BALL_PAPER_DEAD_ON, "Dead on")));
			} else {
				if (sim.err_y != 0) {
					paper_len(&b, sim.err_y, inch);
					sb_str(&b, sim.err_y > 0 ? tr(TRX(BALL_PAPER_HIGH, " high")) : tr(TRX(BALL_PAPER_LOW, " low")));
				}
				if (sim.err_x != 0) {
					if (sim.err_y != 0)
						sb_str(&b, ", ");
					paper_len(&b, sim.err_x, inch);
					sb_str(&b, sim.err_x > 0 ? tr(TRX(BALL_PAPER_RIGHT, " right")) :
					       tr(TRX(BALL_PAPER_LEFT, " left")));
				}
			}
		} else {
			// to put the next one on the point of aim: dial the turrets back by the miss, or hold the other way
			const opt_scope_t *sc = ball_scope();
			int32_t ue = (int32_t)((int64_t)sim.err_y * 1000 / d), uw = (int32_t)((int64_t)sim.err_x * 1000 / d);
			if (sc->flags & (OPT_DOT | OPT_IRON)) {
				sb_str(&b, tr(TRX(BALL_PAPER_HOLD, "Hold ")));
				paper_len(&b, sim.err_y, inch);
				sb_str(&b, sim.err_y > 0 ? tr(TRX(BALL_PAPER_LOW, " low")) : tr(TRX(BALL_PAPER_HIGH, " high")));
			} else {
				int32_t ce = ball_clicks(ue), cw = ball_clicks(uw);
				if (ce == 0 && cw == 0) {
					sb_str(&b, tr(TRX(BALL_PAPER_ON, "On: no clicks")));
				} else {
					sb_str(&b, tr(TRX(BALL_PAPER_DIAL, "Dial ")));
					if (ce != 0) {
						sb_u32(&b, (uint32_t)(ce < 0 ? -ce : ce), 1);
						sb_str(&b, ce > 0 ? tr(TRX(BALL_PAPER_DOWN, " down")) : tr(TRX(BALL_PAPER_UP, " up")));
					}
					if (cw != 0) {
						if (ce != 0)
							sb_str(&b, ", ");
						sb_u32(&b, (uint32_t)(cw < 0 ? -cw : cw), 1);
						sb_str(&b, cw > 0 ? tr(TRX(BALL_PAPER_LEFT, " left")) :
						       tr(TRX(BALL_PAPER_RIGHT, " right")));
					}
				}
			}
		}
		gfx_text_fit(f, t, w - 6, fit, sizeof fit);
		gfx_text(f, x + 3, ty + line * (f->h + 1), fit, c);
	}
	if (lines == 3) {
		// the rings' score, or the grid's group: its widest, center to center
		sb_init(&b, t, sizeof t);
		sb_u32(&b, sim.n, 1);
		sb_str(&b, tr(TRX(BALL_PAPER_SHOTS, " shots: ")));
		if (rings) {
			uint32_t score = 0;
			for (uint8_t i = 0; i < sim.n; i++)
				score += (uint32_t)paper_ring(sim.hit[i].x, sim.hit[i].y, sim.hit[i].d);
			sb_u32(&b, score, 1);
			sb_str(&b, tr(TRX(BALL_PAPER_OF, " of ")));
			sb_u32(&b, 10u * sim.n, 1);
		} else {
			int64_t wide2 = 0;
			for (uint8_t i = 0; i < sim.n; i++)
				for (uint8_t j = i + 1u; j < sim.n; j++) {
					int64_t gx = sim.hit[i].x - sim.hit[j].x, gy = sim.hit[i].y - sim.hit[j].y;
					wide2 = gx * gx + gy * gy > wide2 ? gx * gx + gy * gy : wide2;
				}
			int32_t wide = isqrt(wide2);
			paper_len(&b, wide, inch);
			sb_str(&b, ", ");
			ball_sb_angle(&b, (int32_t)((int64_t)wide * 1000 / d), true);
		}
		gfx_text_fit(f, t, w - 6, fit, sizeof fit);
		gfx_text(f, x + 3, ty + 2 * (f->h + 1), fit, col[C_WHITE]);
	}
}

// A steel plate's hit close up (its 1/2" AR500): the plate round it as it hangs now, 15 cm across; under it what the
// bullet did to the steel (red through it), its energy, and what the plate has taken so far
static void steel_panel(int x, int y, int w, int hmax, uint32_t now)
{
	uint8_t tg = (uint8_t)ball_p[BP_TARGET];
	const font_t *f = &font_5x8;
	uint8_t holes = 0, dents = 0, pits = 0;
	for (uint8_t i = 0; i < sim.n; i++) {
		uint8_t m = sim.hit[i].k & 3u;
		holes += m == STEEL_HOLE;
		dents += m == STEEL_DENT;
		pits += m == STEEL_PIT;
	}
	int lines = holes + dents + pits ? 3 : 2, vw = w - 4;
	if (vw + 6 + lines * (f->h + 1) + 2 > hmax)
		vw = hmax - 6 - lines * (f->h + 1) - 2;
	int h = vw + 6 + lines * (f->h + 1) + 2;
	gfx_fill(x, y, w, h, col[C_BLACK]);
	gfx_rect(x, y, w, h, col[C_STEEL]);
	int32_t d = ball_p[BP_RANGE] > 0 ? ball_p[BP_RANGE] : 100, ct, cp, rise;
	steel_pose(&sim.steel, &ct, &cp, &rise);
	int32_t hx = (int32_t)(((int64_t)sim.hit[sim.n - 1u].x * cp) >> 16);
	int32_t hy = rise + (int32_t)(((int64_t)sim.hit[sim.n - 1u].y * ct) >> 16);
	view_t pv = { .cx = x + w / 2, .cy = y + 2 + vw / 2, .d = d,
		      .kq = (int32_t)((int64_t)vw * 65536 * d / (150LL * 1000)) };
	pv.ax = ur(&pv, hx);
	pv.ay = ur(&pv, hy);
	gfx_clip(x + 2, y + 2, w - 4, vw);
	gfx_fill(x + 2, y + 2, w - 4, vw, col[C_FAR]);
	plate(&pv, tg, now);
	gfx_clip_off();
	static char t[40], fit[40];
	sbuf_t b;
	int ty = y + vw + 6;
	uint8_t last = sim.hit[sim.n - 1u].k & 3u;
	sb_init(&b, t, sizeof t);
	sb_str(&b, last == STEEL_HOLE ? tr(TRX(BALL_STEEL_THROUGH, "Through the plate")) :
	       last == STEEL_DENT ? tr(TRX(BALL_STEEL_DENTED, "Dented")) :
	       last == STEEL_PIT ? tr(TRX(BALL_STEEL_PITTED, "Pitted")) : tr(TRX(BALL_STEEL_PAINT, "Paint off")));
	gfx_text_fit(f, t, w - 6, fit, sizeof fit);
	gfx_text(f, x + 3, ty, fit, last == STEEL_HOLE ? col[C_RED] : col[C_WHITE]);
	sb_init(&b, t, sizeof t);
	sb_u32(&b, sim.e_ftlb, 1);
	sb_str(&b, tr(TRX(BALL_STEEL_ON, " ft-lb on 1/2\" AR500")));
	gfx_text_fit(f, t, w - 6, fit, sizeof fit);
	gfx_text(f, x + 3, ty + f->h + 1, fit, col[C_WHITE]);
	if (lines == 3) {
		static const tr_id_t one[3] = { TRX(BALL_STEEL_HOLE, " hole"), TRX(BALL_STEEL_DENT, " dent"),
			TRX(BALL_STEEL_PIT, " pit") };
		static const tr_id_t many[3] = { TRX(BALL_STEEL_HOLES, " holes"), TRX(BALL_STEEL_DENTS, " dents"),
			TRX(BALL_STEEL_PITS, " pits") };
		uint8_t c[3] = { holes, dents, pits };
		sb_init(&b, t, sizeof t);
		for (int k = 0; k < 3; k++) {
			if (!c[k])
				continue;
			if (b.p != t)
				sb_str(&b, ", ");
			sb_u32(&b, c[k], 1);
			sb_str(&b, tr(c[k] == 1 ? one[k] : many[k]));
		}
		gfx_text_fit(f, t, w - 6, fit, sizeof fit);
		gfx_text(f, x + 3, ty + 2 * (f->h + 1), fit, col[C_WHITE]);
	}
}

// What the wound did, in words: "Heart: down in 50 m"; empty for no organ
static void wound_words(uint8_t tg, sbuf_t *b, int32_t *fall_ms)
{
	const cview_t *c = cv(tg);
	uint8_t w = worst(c, sim.wound.organs);
	*fall_ms = tg == TG_ALIEN ? 0 : -1;
	if (w == 0xFFu)
		return;
	sb_str(b, tr(c->o[w].name));
	sb_str(b, ": ");
	sb_str(b, tr(outcome(tg, c->o[w].kind, fall_ms)));
}

// The wound track from the side, in on the left: the narrow neck, the stretch's tears out from the line as far as it
// went (widest a third of the way along it), the channel the opened bullet cut, its fragments in the stretch, and the
// bullet where it stopped or its way out. Body mm across w pixels, the tears vq8/256 as tall, half pixels either side
static void track(int x0, int yc, int w, int half, int32_t body, bool gel, int vq8)
{
	int32_t pen = sim.wound.pen < body ? sim.wound.pen : body;
	int32_t neck = sim.wound.neck < pen ? sim.wound.neck : pen;
	int32_t tc = sim.wound.tc * 10;			// the stretch's widest, mm across
	int32_t c0 = neck, clen = tc * 4;
	if (c0 + clen > pen)
		clen = pen - c0 > 0 ? pen - c0 : 0;
	int32_t cmax = c0 + clen * 3 / 10;
	color_t tear = gel ? col[C_HIDE2] : col[C_RED], chan = gel ? col[C_BLACK] : col[C_WHITE];
#define DX(d) (x0 + (int)((int64_t)(d) * w / body))
#define RY(mm) ((int)((int64_t)(mm) * w * vq8 / body / 256))
	uint32_t hs = hash(sim.wound.ms + 7u);
	if (sim.wound.flags & W_SEG) {
		// one channel to where it splits, then its three pieces fanning out, each tearing its own way, the deepest
		// straight on, the others turned off to either side (about 15 degrees)
		int bw = RY(sim.wound.bore10 / 10);
		bw = bw < 1 ? 1 : bw;
		gfx_fill(DX(0), yc - bw / 2, DX(neck) - DX(0) + 1, bw, chan);
		static const int8_t pc[3] = { 100, 80, 60 }, side[3] = { 0, -1, 1 };
		for (int k = 0; k < 3; k++) {
			int32_t d1 = sim.wound.pen * pc[k] / 100;
			if (d1 > body)
				d1 = body;
			if (d1 <= neck)
				continue;
			int32_t off = side[k] * (d1 - neck) / 4;
			int ex = DX(d1), ey = yc + RY(off);
			for (int px = DX(neck); px <= ex; px += 2) {
				int py = DX(neck) == ex ? ey : yc + (ey - yc) * (px - DX(neck)) / (ex - DX(neck));
				hs = hash(hs + (uint32_t)px);
				int h = RY(sim.wound.tc * 10 / 6) * (40 + (int)(hs & 63u)) / 100;
				h = h > half / 2 ? half / 2 : h;
				gfx_vline(px, py - h, 2 * h + 1, tear);
			}
			gfx_line(DX(neck), yc, ex, ey, 1, chan);
			if (d1 < sim.wound.pen || !(sim.wound.flags & W_EXIT))
				gfx_fill(ex - 1, ey - 1, 2, 2, col[C_STEEL]);	// the piece where it stopped
		}
		if (sim.wound.flags & W_EXIT) {
			gfx_line(DX(body) - 3, yc - 3, DX(body), yc, 1, chan);
			gfx_line(DX(body) - 3, yc + 3, DX(body), yc, 1, chan);
		}
		return;
	}
	for (int px = DX(c0); clen > 0 && px <= DX(c0 + clen); px += 2) {
		int32_t d = (int32_t)((int64_t)(px - x0) * body / w);
		int32_t rr = d <= cmax ? tc / 2 * (d - c0) / (cmax - c0 + 1) : tc / 2 * (c0 + clen - d) / (c0 + clen - cmax + 1);
		int h = RY(rr > 0 ? rr : 0);
		hs = hash(hs + (uint32_t)px);
		int up = h * (55 + (int)(hs & 63u) * 45 / 63) / 100, dn = h * (55 + (int)(hs >> 8 & 63u) * 45 / 63) / 100;
		up = up > half ? half : up;
		dn = dn > half ? half : dn;
		gfx_vline(px, yc - up, up + dn + 1, tear);
	}
	int bw = RY(sim.wound.bore10 / 10), ow = RY(sim.wound.bore10 * sim.wound.exp10 / 100);
	bw = bw < 1 ? 1 : bw;
	ow = ow < 1 ? 1 : ow > half ? half : ow;
	gfx_fill(DX(0), yc - bw / 2, DX(neck) - DX(0) + 1, bw, chan);
	gfx_fill(DX(neck), yc - ow / 2, DX(pen) - DX(neck) + 1, ow, chan);
	for (int i = 0; i < (100 - sim.wound.kept) / 5 && clen > 0; i++) {	// a fragment for every 5 % it lost
		hs = hash(hs + (uint32_t)i);
		int32_t d = c0 + (int32_t)(hs % (uint32_t)clen), off = ((int32_t)(hs >> 16 & 255u) - 128) * tc / 400;
		int fy = yc + RY(off);
		if (fy >= yc - half && fy <= yc + half)
			gfx_fill(DX(d), fy, 1 + (ow > 2), 1 + (ow > 2), col[C_BLACK]);
	}
	if (sim.wound.flags & W_EXIT) {
		gfx_line(DX(body) - 3, yc - 3, DX(body), yc, 1, chan);	// out the far side
		gfx_line(DX(body) - 3, yc + 3, DX(body), yc, 1, chan);
	} else {
		gfx_disc(DX(pen), yc, ow / 2 + 1, col[C_STEEL]);	// the bullet where it stopped
	}
#undef DX
#undef RY
}

// The gel block from the side after a shot, until the next or a fresh block: the two blocks end to end with every
// 10 cm marked, the track at the height it went in; how deep, how wide the stretch and where, what the bullet kept
static void gel_panel(int x, int y, int w, int h)
{
	const font_t *f = &font_5x8;
	gfx_fill(x, y, w, h, col[C_BLACK]);
	gfx_rect(x, y, w, h, col[C_STEEL]);
	int bx = x + 3, bw = w - 6, bh = h - 3 * (f->h + 1) - 14;
	int vq8 = bh * GEL_LONG * 256 / (2 * GEL_HALF * bw);	// the block's height fills its place
	int by = y + 3;
	gfx_fill(bx, by, bw, bh, col[C_HIDE]);
	gfx_rect(bx, by, bw, bh, col[C_HIDE2]);
	gfx_vline(bx + bw / 2, by, bh, col[C_HIDE2]);			// the two blocks' seam
	for (int cm = 10; cm < GEL_LONG / 10; cm += 10)
		gfx_vline(bx + cm * 10 * bw / GEL_LONG, by + bh, cm % 50 ? 2 : 4, col[C_STEEL]);
	int yc = by + bh / 2 - (int)((int64_t)sim.wound.y * bh / (2 * GEL_HALF));
	gfx_clip(bx + 1, by + 1, bw - 2, bh - 2);
	track(bx, yc, bw, bh, GEL_LONG, true, vq8);
	gfx_clip_off();
	static char t[40];
	sbuf_t b;
	int ty = by + bh + 6;
	sb_init(&b, t, sizeof t);
	if (sim.wound.flags & W_EXIT) {
		sb_str(&b, tr(TRX(BALL_GEL_THROUGH, "Through 80 cm")));
	} else {
		sb_str(&b, tr(TRX(BALL_GEL_PEN, "Pen")));
		sb_chr(&b, ' ');
		sb_u32(&b, sim.wound.pen / 10u, 1);
		sb_str(&b, " cm");
	}
	sb_str(&b, "  x");
	sb_u32(&b, sim.wound.exp10 / 10u, 1);
	sb_chr(&b, '.');
	sb_u32(&b, sim.wound.exp10 % 10u, 1);
	gfx_text(f, x + 3, ty, t, col[C_WHITE]);
	sb_init(&b, t, sizeof t);
	sb_str(&b, tr(TRX(BALL_GEL_CAVITY, "Stretch")));
	sb_chr(&b, ' ');
	sb_u32(&b, sim.wound.tc, 1);
	sb_str(&b, tr(TRX(BALL_GEL_CM_AT, " cm at ")));
	sb_u32(&b, (uint32_t)(sim.wound.neck + (uint32_t)sim.wound.tc * 12u) / 10u, 1);
	sb_str(&b, " cm");
	gfx_text(f, x + 3, ty + f->h + 1, t, col[C_WHITE]);
	sb_init(&b, t, sizeof t);
	sb_str(&b, tr(TRX(BALL_GEL_KEPT, "Kept")));
	sb_chr(&b, ' ');
	sb_u32(&b, sim.wound.kept, 1);
	sb_str(&b, tr(TRX(BALL_GEL_NECK, " %  neck ")));
	sb_u32(&b, sim.wound.neck / 10u, 1);
	sb_str(&b, " cm");
	gfx_text(f, x + 3, ty + 2 * (f->h + 1), t, col[C_WHITE]);
}

// The cutaway for four seconds after a hit: the creature and inside it its organs, where the bullet went in, its
// channel and the stretch around it; under it the path through the body's depth, widening as the bullet opened, out
// the far side or stopping; what it passed through and what that does
static void wound_panel(int x, int y, int w, int h, uint32_t now)
{
	uint8_t tg = (uint8_t)ball_p[BP_TARGET];
	const cview_t *c = cv(tg);
	const font_t *f = &font_5x8;
	int ph = h - 3 * (f->h + 1) - 22;
	gfx_fill(x, y, w, h, col[C_BLACK]);
	gfx_rect(x, y, w, h, col[C_STEEL]);
	// the window twice as close as the creature's own, on the hit: the path through its depth long enough to see; a
	// shotgun's pellets: the whole creature, every pellet in it
	bool pellets = sim.pat.ms == sim.wound.ms && sim.pat.wn > 0;
	int32_t span = c->span / 2, cx = (c->cx + sim.wound.x) / 2, cy = (c->cy + sim.wound.y) / 2;
	if (pellets) {
		span = c->span;
		cx = c->cx;
		cy = c->cy;
	}
#define PXY(mm) (y + 2 + ph / 2 - (int)(((int32_t)(mm) - cy) * (w - 4) / span))
#define PXL(mm) ((int)((int32_t)(mm) * (w - 4) / span))
	gfx_clip(x + 1, y + 1, w - 2, ph);
	// In 3D, turning slowly: the creature's body as a slab its depth at the hit thick, turned about the hit's
	// upright line (50 degrees, 20 either way and back every 3 s) and seen x-ray: its far side gray behind, its
	// near side in its colors, inside them each organ at its own depth and the bullet's path from the hole in the
	// near side to where it stopped or out of the far side. Its across squeezed by cos a, its depth shown by sin a
	int32_t tw = (int32_t)(now - sim.wound.ms);
	int32_t a = 50 + 20 * nav_sin_q14(tw * 360 / 3000) / 16384;			// degrees
	int32_t ca = nav_cos_q14(a), sa = nav_sin_q14(a);				// Q14
	int32_t hx = sim.wound.x, D = sim.wound.body > 0 ? sim.wound.body : c->body;
	// a point x across, z deep (both mm) to the panel: turned about x = hx at mid-depth
#define P3X(mm, z) (x + w / 2 + (int)((((int64_t)((mm) - hx) * ca + (int64_t)((z) - D / 2) * sa) / 16384 + hx - cx) * \
	(w - 4) / span))
	view_t pv = { .cx = x + w / 2, .cy = y + 2 + ph / 2, .d = 1000, .kq = (int32_t)(((int64_t)(w - 4) << 16) / span) };
	pv.ax = cx - hx + (int32_t)((int64_t)hx * ca / 16384);	// the figure squeezed about hx, not about its middle
	int32_t xs_was = xs_q16;
	xs_q16 = ca * 4;
	int dz = PXL((int64_t)D / 2 * sa / 16384);
	if (c->fig != NULL) {
		view_t back = pv, front = pv;
		back.cx += dz;
		front.cx -= dz;
		shape_ink = C_STEEL;
		shapes(&back, c->fig, c->fig_n, -target_height(tg), 65536);
		shape_ink = -1;
		shapes(&front, c->fig, c->fig_n, -target_height(tg), 65536);
	}
	// the organs, each at its depth: its ellipse's width across turned with its depth (an ellipsoid)
	for (uint8_t i = 0; i < c->n; i++)	// the bones and the vessels: the figure's insides draw them
		if (!(c->o[i].c & OC_LINE) && (c->o[i].kind != OK_MEAT || c->in == NULL)) {
			const organ_t *o = &c->o[i];
			int32_t rz = (o->d1 - o->d0) / 2, rxq = (int32_t)((int64_t)o->rx * ca / 16384),
				rzq = (int32_t)((int64_t)rz * sa / 16384);
			gfx_ellipse(P3X(o->x, (o->d0 + o->d1) / 2), PXY(o->y), PXL(isqrt((int64_t)rxq * rxq + (int64_t)rzq * rzq)) +
				    1, PXL(o->ry) + 1, col[o->c & 0x7Fu]);
		}
	if (c->in != NULL)
		shapes(&pv, c->in, c->in_n, -target_height(tg), 65536);
	xs_q16 = xs_was;
	// a shotgun's pellets: each one's hole in the near side and its path in as deep as it went, red where it reached
	// the vitals
	for (uint8_t k = 0; pellets && k < sim.pat.wn; k++) {
		int px0 = P3X(sim.pat.w[k].x, 0), py0 = PXY(sim.pat.w[k].y);
		int px1 = P3X(sim.pat.w[k].x, (int32_t)sim.pat.w[k].pen < D ? (int32_t)sim.pat.w[k].pen : D);
		color_t pc = sim.pat.w[k].vital ? col[C_RED] : col[C_WHITE];
		gfx_line(px0, py0, px1, py0, 1, pc);
		gfx_fill(px0 - 1, py0 - 1, 3, 3, col[C_BLACK]);
		gfx_pixel(px0, py0, pc);
		gfx_pixel(px1, py0, col[C_STEEL]);
	}
	// the path: in through the near side, along the depth (turned to run across the panel), the stretch round it
	int ex = P3X(sim.wound.x, 0), ey = PXY(sim.wound.y);
	int tcr = PXL(sim.wound.tc * 5) + 1, chr = PXL(sim.wound.bore10 * sim.wound.exp10 / 200) + 1;
	if (pellets) {
		// the pellets drawn above
	} else if (!(sim.wound.flags & W_PING)) {
		int pw = PXL((int64_t)D * sa / 16384);
		if (pw > 2 && sim.wound.body > 0)
			track(ex, ey, pw, ph / 3, sim.wound.body, false, (int)((int64_t)256 * 16384 / (sa > 2000 ? sa : 2000)));
		gfx_ellipse(ex, ey, (int)((int64_t)tcr * ca / 16384) + 1, tcr, col[C_WHITE]);	// the hole, turned
		gfx_disc(ex, ey, chr, col[C_BLACK]);
	} else {
		gfx_circle(ex, ey, 2, col[C_WHITE]);
	}
	gfx_clip_off();
#undef P3X
	// the track through the body's depth: in on the left, the stretch, the channel, out on the right or stopping
	int sy = y + 4 + ph, sx0 = x + 6, sx1 = x + w - 6;
	gfx_rect(sx0, sy, sx1 - sx0, 13, col[C_STEEL]);
	if (!(sim.wound.flags & W_PING) && sim.wound.body > 0) {
		gfx_clip(sx0 + 1, sy + 1, sx1 - sx0 - 2, 11);
		track(sx0 + 1, sy + 6, sx1 - sx0 - 3, 5, sim.wound.body, false, 256);
		gfx_clip_off();
	}
	// what it passed through, worst first; how it came out or where it stopped; what that does
	static char t[48], fit[48];
	sbuf_t b;
	sb_init(&b, t, sizeof t);
	if (sim.wound.flags & W_PING) {
		sb_str(&b, tr(TRX(BALL_WOUND_PING, "Rang off the skin")));
	} else {
		for (int k = OK_CNS; k >= OK_MEAT; k--)
			for (uint8_t i = 0; i < c->n; i++) {
				if (!(sim.wound.organs >> i & 1u) || c->o[i].kind != k)
					continue;
				bool said = false;	// one name once
				for (uint8_t j = 0; j < c->n; j++)
					said |= (sim.wound.organs >> j & 1u) && c->o[j].name == c->o[i].name &&
						(c->o[j].kind > k || (c->o[j].kind == k && j < i));
				if (said)
					continue;
				if (b.p != t)
					sb_chr(&b, ' ');
				sb_str(&b, tr(c->o[i].name));
			}
		if (b.p == t)
			sb_str(&b, tr(TRX(BALL_WOUND_NO_ORGANS, "No vitals")));
	}
	int ty = sy + 12;
	gfx_text_fit(f, t, w - 6, fit, sizeof fit);
	gfx_text(f, x + 3, ty, fit, col[C_WHITE]);
	sb_init(&b, t, sizeof t);
	if (pellets) {
		// "9 pellets 4-9 cm"
		uint16_t lo = 0xFFFF, hi = 0;
		for (uint8_t k = 0; k < sim.pat.wn; k++) {
			lo = sim.pat.w[k].pen < lo ? sim.pat.w[k].pen : lo;
			hi = sim.pat.w[k].pen > hi ? sim.pat.w[k].pen : hi;
		}
		sb_u32(&b, sim.pat.hits, 1);
		sb_str(&b, tr(TRX(BALL_WOUND_PELLETS, " pellets ")));
		sb_u32(&b, lo / 10u, 1);
		if (hi / 10u != lo / 10u) {
			sb_chr(&b, '-');
			sb_u32(&b, hi / 10u, 1);
		}
		sb_str(&b, " cm");
		gfx_text_fit(f, t, w - 6, fit, sizeof fit);
		gfx_text(f, x + 3, ty + f->h + 1, fit, col[C_WHITE]);
	} else if (sim.wound.flags & W_EXIT) {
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
	if (!pellets) {
		sb_str(&b, "  x");
		sb_u32(&b, sim.wound.exp10 / 10u, 1);
		sb_chr(&b, '.');
		sb_u32(&b, sim.wound.exp10 % 10u, 1);
		gfx_text(f, x + 3, ty + f->h + 1, t, col[C_WHITE]);
	}
	int32_t fall;
	sb_init(&b, t, sizeof t);
	if (!(sim.wound.flags & W_PING))
		wound_words(tg, &b, &fall);
	gfx_text_fit(f, t, w - 6, fit, sizeof fit);
	gfx_text(f, x + 3, ty + 2 * f->h + 2, fit, worst(c, sim.wound.organs) != 0xFFu &&
		 c->o[worst(c, sim.wound.organs)].kind >= OK_LUNGS ? col[C_RED] : col[C_WHITE]);
#undef PXY
#undef PXL
}

// --- The shotgun's pattern ---

// Pellet i of the pattern: off its center by a normal spread each way (sigma, mm), a flyer (sim.pat.fly %) wider
static void pellet(uint32_t seed, uint32_t i, int32_t sigma, int32_t *dx, int32_t *dy)
{
	uint32_t a = hash(seed ^ (i * 2654435761u)), b = hash(a + 0x9e3779b9u);
	int32_t gx = (int32_t)(a & 0xFFu) + (int32_t)(a >> 8 & 0xFFu) + (int32_t)(a >> 16 & 0xFFu) + (int32_t)(a >> 24) - 510;
	int32_t gy = (int32_t)(b & 0xFFu) + (int32_t)(b >> 8 & 0xFFu) + (int32_t)(b >> 16 & 0xFFu) + (int32_t)(b >> 24) - 510;
	if (hash(b ^ 0x632be5abu) % 100u < sim.pat.fly)
		sigma = sigma * SHOT_FLYER_X10 / 10;
	*dx = gx * sigma / 147;		// four U(0, 255): mean 510, deviation 147
	*dy = gy * sigma / 147;
}

static bool shotgun_shot(void)
{
	return ball_shotgun() && ball_p[BP_SHOT] != SHOT_SLUG;
}

// The string gets there: each pellet on the target or not; the plate takes the ones that hit together, a live target
// the wound of each (the organs any of them reached); for a while after, every pellet shown where it crossed
static void pattern_strike(uint32_t now, uint8_t tg)
{
	uint16_t hits = 0, vitals = 0;
	uint16_t organs = 0;
	bool wounded = false;
	const cview_t *c = cv(tg);
	sim.pat.wn = 0;
	for (uint32_t i = 0; i < sim.pat.n; i++) {
		int32_t dx, dy;
		uint8_t zone;
		pellet(sim.pat.seed, i, sim.pat.sigma_mm, &dx, &dy);
		int32_t x = unturn(tg, sim.pat.cx + dx), y = sim.pat.cy + dy;
		if (!on_target(tg, x, y, &zone))
			continue;
		hits++;
		if (live(tg) && !down(now)) {
			sim.ix = sim.pat.cx + dx;
			sim.iy = y;
			wound(now, tg, x);
			organs |= sim.wound.organs;
			uint8_t w = worst(c, sim.wound.organs);
			bool vital = w != 0xFFu && c->o[w].kind >= OK_LUNGS;
			vitals += vital;	// this pellet reached them
			wounded = true;
			if (sim.pat.wn < PAT_WOUNDS) {
				sim.pat.w[sim.pat.wn].x = sim.wound.x;
				sim.pat.w[sim.pat.wn].y = sim.wound.y;
				sim.pat.w[sim.pat.wn].pen = sim.wound.pen;
				sim.pat.w[sim.pat.wn].vital = vital;
				sim.pat.wn++;
			}
		}
	}
	if (wounded)
		sim.wound.organs = organs;
	if ((tg == TG_GONG || tg == TG_IPSC) && hits)
		steel_hit(&sim.steel, sim.p_fine * hits / 101u, sim.pat.cx, sim.pat.cy);	// p_gms's units
	sim.pat.hits = hits;
	sim.pat.vitals = vitals;
	sim.pat.ms = now ? now : 1;
	// down with three pellets in the vitals, one in the brain or the spine (the little green men: any)
	if (wounded) {
		uint8_t w = worst(c, organs);
		uint8_t kind = w == 0xFFu ? OK_MEAT : c->o[w].kind;
		int32_t fall;
		(void)outcome(tg, kind, &fall);
		if (tg == TG_ALIEN || kind == OK_CNS || vitals >= 3)
			fall_after(now, fall);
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

// The shotgun's pattern on the target's plane, close up, for 6 s: the target as it stands, every pellet where it
// crossed (on the target red, past it black), the 30 inch circle a choke's pattern is rated in round its center;
// under it how many hit and how many fell in the circle. v: the scope's view (the target's place in it)
static void pattern_panel(const view_t *v, int x, int y, int w, int hmax, uint32_t now)
{
	uint8_t tg = (uint8_t)ball_p[BP_TARGET];
	const font_t *f = &font_5x8;
	int vw = w - 4;
	if (vw + 6 + 3 * (f->h + 1) + 2 > hmax)
		vw = hmax - 6 - 3 * (f->h + 1) - 2;
	if (vw < 24)
		return;
	int h = vw + 6 + 3 * (f->h + 1) + 2;
	gfx_fill(x, y, w, h, col[C_BLACK]);
	gfx_rect(x, y, w, h, col[C_STEEL]);
	// five spreads across, the circle and a margin at the least
	int32_t span = sim.pat.sigma_mm * 5 > 900 ? sim.pat.sigma_mm * 5 : 900;
	view_t pv = *v;
	pv.cx = x + w / 2;
	pv.cy = y + 2 + vw / 2;
	pv.kq = (int32_t)((int64_t)vw * 65536 * pv.d / ((int64_t)span * 1000));
	pv.ax = ur(&pv, sim.pat.cx);
	pv.ay = ur(&pv, sim.pat.cy);
	bool air = tg == TG_MALLARD || tg == TG_GOOSE;
	view_clip(x + 2, y + 2, w - 4, vw);
	gfx_fill(x + 2, y + 2, w - 4, vw, air ? col[C_SKY] : col[C_FAR]);
	target(&pv, live(tg) ? sim.pat.ms : now);	// a live target where it was when the shot got there
	gfx_circle(pv.cx, pv.cy, px_len(&pv, ur(&pv, 381)), col[C_WHITE]);
	uint16_t in = 0;
	for (uint32_t i = 0; i < sim.pat.n; i++) {
		int32_t dx, dy;
		uint8_t zone;
		pellet(sim.pat.seed, i, sim.pat.sigma_mm, &dx, &dy);
		int32_t px = sim.pat.cx + dx, py = sim.pat.cy + dy;
		bool hit = on_target(tg, unturn(tg, px), py, &zone);
		in += (int64_t)dx * dx + (int64_t)dy * dy <= 381LL * 381;
		int sx = px_x(&pv, ur(&pv, px)), sy = px_y(&pv, ur(&pv, py));
		gfx_fill(sx, sy, 2, 2, hit ? col[C_RED] : col[C_BLACK]);
	}
	gfx_clip_off();
	static char t[40], fit[40];
	sbuf_t b;
	int ty = y + vw + 6;
	sb_init(&b, t, sizeof t);
	sb_u32(&b, sim.pat.hits, 1);
	sb_str(&b, tr(TRX(BALL_PATTERN_OF, " of ")));
	sb_u32(&b, sim.pat.n, 1);
	sb_str(&b, tr(TRX(BALL_PATTERN_HIT, " hit")));
	gfx_text_fit(f, t, w - 6, fit, sizeof fit);
	gfx_text(f, x + 3, ty, fit, sim.pat.hits ? col[C_RED] : col[C_WHITE]);
	sb_init(&b, t, sizeof t);
	sb_u32(&b, in, 1);
	sb_str(&b, tr(TRX(BALL_PATTERN_IN_30, " in 30 in: ")));
	sb_u32(&b, sim.pat.n ? (uint32_t)in * 100u / sim.pat.n : 0u, 1);
	sb_str(&b, " %");
	gfx_text_fit(f, t, w - 6, fit, sizeof fit);
	gfx_text(f, x + 3, ty + f->h + 1, fit, col[C_WHITE]);
	sb_init(&b, t, sizeof t);	// "String 3.5 m long"
	sb_str(&b, tr(TRX(BALL_PATTERN_STRING, "String ")));
	sb_u32(&b, (sim.pat.string_mm + 50u) / 1000u, 1);
	sb_chr(&b, '.');
	sb_u32(&b, (sim.pat.string_mm + 50u) / 100u % 10u, 1);
	sb_str(&b, tr(TRX(BALL_PATTERN_LONG, " m long")));
	gfx_text_fit(f, t, w - 6, fit, sizeof fit);
	gfx_text(f, x + 3, ty + 2 * (f->h + 1), fit, col[C_STEEL]);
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
	sim.muzzle_p = (uint32_t)((uint64_t)r.weight_dgr * r.mv_dms * 6479891u / 10000000000u);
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
	int64_t ex = (int64_t)az * d / 1000, ey = (int64_t)el * d / 1000;
	sim.err_x = (int16_t)(ex > 30000 ? 30000 : ex < -30000 ? -30000 : ex);
	sim.err_y = (int16_t)(ey > 30000 ? 30000 : ey < -30000 ? -30000 : ey);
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
		// no two patterns alike: the spread 12 % either way from shot to shot (the same load and choke patterns
		// 20 points apart and more, docs/spec/ballistics.md 3.1)
		sim.pat.sigma_mm = (int32_t)((int64_t)shot_sigma_urad(sh, (uint8_t)ball_p[BP_CHOKE], st) * d / 1000 *
					     (88 + (int32_t)(hash(sim.pat.seed ^ 0x2545f491u) % 25u)) / 100);
		sim.pat.fly = shot_flyers(sh, st);
		sim.pat.string_mm = shot_string_mm(sh, st, d);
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
	bool gone = live(tg) && down(now);	// already down: the shot goes over
	if (!gone && on_target(tg, x, y, &zone))
		wound(now, tg, x);
	bool steel = tg == TG_GONG || tg == TG_IPSC;
	if (steel) {
		// on the plate as it hangs now: its swing and twist moved it
		int32_t ct, cp, rise;
		steel_pose(&sim.steel, &ct, &cp, &rise);
		y = ct > 4000 ? (int32_t)((int64_t)(y - rise) * 65536 / ct) : 9999;
		x = cp > 4000 ? (int32_t)((int64_t)x * 65536 / cp) : 9999;
	}
	if (gone)
		x = 9999;
	if (on_target(tg, x, y, &zone)) {
		if (sim.n == HITS_MAX) {
			memmove(&sim.hit[0], &sim.hit[1], sizeof sim.hit[0] * (HITS_MAX - 1u));
			memmove(&car.kind[0], &car.kind[1], HITS_MAX - 1u);
		} else {
			sim.n++;
		}
		sim.hit[sim.n - 1u].x = (int16_t)x;
		sim.hit[sim.n - 1u].y = (int16_t)y;
		if (steel) {
			// bare steel where the bullet splashed: about 4 mm + 2.5 mm a root ft-lb across (a .308 close: 10 cm, a
			// pellet: 1.5 cm)
			int32_t dia = 4 + 25 * isqrt((int64_t)sim.e_ftlb * 100) / 100;
			sim.hit[sim.n - 1u].d = (uint8_t)(dia / 2 > 255 ? 255 : dia / 2);
			// what it did to the 1/2" AR500: the paint off, pitted, dented or through it; going through, the plate
			// takes only the momentum the bullet lost
			uint8_t t = bullet_type(), b10 = bore10();
			uint32_t out_fps, p = sim.p_gms;
			uint8_t mark = steel_strike(t == BT_AP ? SB_AP : t == BT_MONO ? SB_COPPER : SB_LEAD, sim.v_fps,
						    sim.e_ftlb * 1356u / 1000u, b10, &out_fps);
			sim.hit[sim.n - 1u].k = (uint8_t)(mark | ((b10 + 10u) / 20u > 31u ? 31u : (b10 + 10u) / 20u) << 2);
			if (mark == STEEL_HOLE && sim.v_fps > 0)
				p -= (uint32_t)((uint64_t)p * out_fps / sim.v_fps);
			steel_hit(&sim.steel, p, x, y);
			sim.step_ms = now;
			sim.paper_ms = now ? now : 1;		// its close-up
			if (ball_p[BP_FLASHER])
				sim.flash_ms = now;
			sbuf_t b;
			sb_init(&b, sim.msg, sizeof sim.msg);
			if (mark == STEEL_HOLE) {
				sb_str(&b, tr(TRX(BALL_TOAST_THROUGH, "Through! Out at ")));
				sb_u32(&b, out_fps, 1);
				sb_str(&b, " fps");
			} else {
				sb_str(&b, tg == TG_GONG ? tr(TRX(BALL_TOAST_GONG, "DONG! ")) : tr(TRX(BALL_TOAST_STEEL, "Hit! ")));
				sb_u32(&b, sim.e_ftlb, 1);
				sb_str(&b, " ft-lb");
				if (mark == STEEL_PIT)
					sb_str(&b, tr(TRX(BALL_TOAST_PITTED, ", pitted")));
				else if (mark == STEEL_DENT)
					sb_str(&b, tr(TRX(BALL_TOAST_DENTED, ", dented")));
			}
			ui_toast(sim.msg);
			return;
		}
		// a hole the bullet's size (paper closes a little behind it)
		int32_t dia = (int32_t)ball_p[BP_BDIA] * 254 / 10000 * 9 / 10;
		sim.hit[sim.n - 1u].d = (uint8_t)(dia < 2 ? 2 : dia > 255 ? 255 : dia);
		if (tg == TG_GEL) {
			// the gel: the stretch's cracks round the hole (d: their reach / 4), and what the block shows
			uint32_t reach = (uint32_t)sim.wound.tc * 5u / 4u;	// cm across to mm out / 4
			sim.hit[sim.n - 1u].d = (uint8_t)(reach < 2 ? 2 : reach > 255 ? 255 : reach);
			sbuf_t b;
			sb_init(&b, sim.msg, sizeof sim.msg);
			if (sim.wound.flags & W_EXIT) {
				sb_str(&b, tr(TRX(BALL_TOAST_GEL_THROUGH, "Through the gel")));
			} else {
				sb_str(&b, tr(TRX(BALL_TOAST_GEL_PEN, "Gel: ")));
				sb_u32(&b, sim.wound.pen / 10u, 1);
				sb_str(&b, " cm");
			}
			sb_str(&b, tr(TRX(BALL_TOAST_GEL_KEPT, ", kept ")));
			sb_u32(&b, sim.wound.kept, 1);
			sb_str(&b, " %");
			ui_toast(sim.msg);
			return;
		}
		if (tg == TG_CAR) {
			car_strike(now, x, y);
			return;
		}
		if (live(tg)) {
			// what it did: "Heart: down in 50 m", and it goes over when that says
			int32_t fall;
			sbuf_t b;
			sb_init(&b, sim.msg, sizeof sim.msg);
			wound_words(tg, &b, &fall);
			if (b.p == sim.msg)
				sb_str(&b, tg == TG_ALIEN ? tr(TRX(BALL_TOAST_KNOCKED, "Knocked over")) :
				       tr(TRX(BALL_TOAST_HIT_BODY, "Hit, not the vitals")));
			fall_after(now, fall);
			ui_toast(sim.msg);
			return;
		}
		sim.paper_ms = now ? now : 1;		// paper: its close-up
		say(y >= 0 ? tr(TRX(BALL_TOAST_HIGH, "Hit ")) : tr(TRX(BALL_TOAST_LOW, "Hit ")), y / 1,
		    y >= 0 ? tr(TRX(BALL_TOAST_CM_HIGH, " cm high, ")) : tr(TRX(BALL_TOAST_CM_LOW, " cm low, ")), x,
		    x >= 0 ? tr(TRX(BALL_TOAST_CM_RIGHT, " right")) : tr(TRX(BALL_TOAST_CM_LEFT, " left")));
		return;
	}
	// A miss: low or beside it the bullet throws up dust, more the harder it hits; high it goes on unseen
	int32_t h = target_height(tg);
	bool low = y < -h + 150, beside = y < 600;
	if (low || beside) {
		int32_t eye = eye_mm();
		int32_t s = low && y < -h ? (int32_t)((int64_t)eye * ball_p[BP_RANGE] / (eye + (-h - y) * 2 + 1)) :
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
	if (sim.tg_was != (uint8_t)ball_p[BP_TARGET]) {
		sim.tg_was = (uint8_t)ball_p[BP_TARGET];	// another target: a clean one, standing
		sim.n = 0;
		sim.fallen = 0;
		sim.wound.ms = 0;
		sim.pat.ms = 0;
		sim.paper_ms = 0;
		car_reset();
	}
	if (car.seat_was != ball_rider()) {
		car.seat_was = ball_rider();			// the reptilian in another seat: sitting up, unhurt
		car.slump_ms = 0;
		car.rider_how = RH_NONE;
	}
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
	if (sim.fallen && (int32_t)(now - sim.fall_ms) > (ball_p[BP_TARGET] == TG_ALIEN ? 1500 : 4000))
		sim.fallen = 0;		// it stands back up (the little green men flip over and are up again at once)
	if (sim.spray_ms && now - sim.spray_ms > 900u) {
		// fresh paint: the splashes gone, the pits, dents and holes still in the steel under it
		sim.spray_ms = 0;
		uint8_t n = 0;
		for (uint8_t i = 0; i < sim.n; i++)
			if ((sim.hit[i].k & 3u) != STEEL_PAINT) {
				sim.hit[n] = sim.hit[i];
				sim.hit[n++].k |= ST_PAINTED;
			}
		sim.n = n;
		sim.paper_ms = 0;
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
	bool iron = (s->flags & OPT_IRON) != 0;	// a pistol's sights: no glass, the range at its own size
	bool bead = (s->flags & OPT_BEAD) != 0;	// ... or a shotgun's bead and rib
	int w = gfx_width();
	gfx_clear(RGB565(0, 0, 0));
	// the exit pupil: the objective over the power; under 2.5 mm the picture darkens
	int32_t mag = sim.mag_show;
	int32_t ep10 = (int32_t)s->objective_mm * 100 / (mag > 0 ? mag : 10);
	uint8_t dim = iron || ep10 >= 25 ? 0 : (uint8_t)((25 - ep10) * 5);
	uint8_t tg = (uint8_t)ball_p[BP_TARGET];
	colors((uint8_t)ball_p[BP_THEME], dim, tg);
	// the scene's colors before anything else's: past 16 a color takes the nearest one there, so the reticle's, the
	// sky's, the land's and the target's are kept first, then the status bar's and the hints' grounds; the dust and
	// the tufts may take a near one. A pistol's sights keep the hand's and the frame's in place of the plants' (the
	// hints' dark ground takes the frame's)
	static const uint8_t keep[] = { C_BLACK, C_WHITE, C_RED, C_SKY, C_NEAR, C_FAR, C_WOOD, C_MTN, C_MTN2, C_PLANT,
		C_SKY2, C_STEEL };
	static const uint8_t keep_iron[] = { C_BLACK, C_WHITE, C_RED, C_SKY, C_NEAR, C_FAR, C_WOOD, C_MTN, C_MTN2,
		C_STEEL, C_SKIN, C_FRAME };
	// the shotgun's: the gun's blued steel, its lit top and the brass bead in place of the hand's
	static const uint8_t keep_bead[] = { C_BLACK, C_WHITE, C_RED, C_SKY, C_NEAR, C_FAR, C_WOOD, C_MTN, C_MTN2,
		C_STEEL, C_FRAME, C_GRIP, C_YELLOW };
	const uint8_t *kp = bead ? keep_bead : iron ? keep_iron : keep;
	unsigned kn = bead ? sizeof keep_bead : iron ? sizeof keep_iron : sizeof keep;
	for (unsigned k = 0; k < kn; k++)
		if (kp[k] != C_PLANT || ball_p[BP_THEME] != TH_ALPINE)	// no plants on the alpine range
			gfx_reserve(col[kp[k]]);
	if (ball_p[BP_FLAGS] != FL_OFF)
		gfx_reserve(col[C_YELLOW]);
	if (hides(tg)) {
		gfx_reserve(col[C_HIDE]);
		gfx_reserve(col[C_HIDE2]);
	}
	if (ball_rider() != RD_NONE)
		gfx_reserve(col[C_LIZ]);
	gfx_reserve(ui_col.strip_bg);
	if (iron && !bead) {
		gfx_reserve(col[C_TUFT]);
		gfx_reserve(col[C_SKY2]);
		gfx_reserve(col[C_GRIP]);
		gfx_reserve(col[C_SKIN2]);
	}
	gfx_reserve(ui_col.hint_bg);
	gfx_reserve(col[C_DUST]);
	gfx_reserve(col[C_TUFT]);
	static char title[24];
	sbuf_t b;
	sb_init(&b, title, sizeof title);
	sb_u32(&b, (uint32_t)ball_p[BP_RANGE], 1);
	sb_str(&b, " m ");
	sb_str(&b, tr(ball_target_names[ball_p[BP_TARGET] % TG_COUNT]));
	int top = ui_draw_top(ui_view(), &ui_st, bead ? tr(TRX(BALL_TITLE_BEAD, "Bead")) :
			      iron ? tr(TRX(BALL_TITLE_IRONS, "Irons")) : tr(TRX(BALL_TITLE_SCOPE_SIM, "Scope")), title);
	int panel_h = L->small->h + 36, panel_y = L->hint_y - panel_h;
	int R = (panel_y - top) / 2 - 2;
	if (R > w / 2 - 4)
		R = w / 2 - 4;
	int cx = w / 2, cy = top + 2 + R;
	if (iron)
		cy = top + (L->hint_y - top) * 35 / 100;	// the sights a third of the way down, the pistol under them

	// the recoil: the rifle comes up and back, the scope's shadow closes in, then it settles (a pistol's: gun_recoil)
	int32_t rec = 0, shrink = 0;
	if ((!iron || bead) && sim.shot_ms && now - sim.shot_ms < 600u) {
		int32_t amp = (int32_t)(sim.muzzle_j / 150u);
		amp = amp < 2 ? 2 : amp > 26 ? 26 : amp;
		rec = amp * pulse_q8((int32_t)((now - sim.shot_ms) * 256u / 60u)) / 256;
		shrink = rec / 2;
	}

	view_t v = { .cx = cx, .cy = cy + (iron && !bead ? 0 : (int)rec), .ax = sim.aim_x, .ay = sim.aim_y,
		     .d = ball_p[BP_RANGE] };
	uint32_t fov = opt_fov_cm(s, (uint16_t)mag);
	// the field across the circle; a pistol's sights: across the screen
	v.kq = (int32_t)((int64_t)(iron ? w : 2 * R) * 65536 / ((int64_t)fov * 100));
	int vx0 = iron ? 0 : cx - R, vy0 = iron ? top : cy - R, vx1 = iron ? w : cx + R + 1, vy1 = iron ? L->hint_y : cy + R + 1;
	int32_t th = target_height((uint8_t)ball_p[BP_TARGET]);
	v.los = (int32_t)((int64_t)(th - eye_mm()) * 1000 / v.d);
	v.base = (int32_t)((int64_t)(-th) * 1000 / v.d);

	view_clip(vx0, vy0, vx1 - vx0, vy1 - vy0);
	draw_land(&v, vx0, vy0, vx1, vy1, (uint8_t)ball_p[BP_THEME], ball_p[BP_INCL]);
	bool night = ball_p[BP_THEME] == TH_NIGHT;
	if (ball_p[BP_THEME] == TH_DESERT || ball_p[BP_THEME] == TH_NIGHT)
		draw_desert(&v, now);
	if (night) {
		// stars over the land, fixed to the sky, a few twinkling
		for (uint32_t i = 0; i < 40; i++) {
			uint32_t hs = hash(i + 501u);
			int32_t az = (int32_t)(hs & 0x1FFFF) - 65536, el = 8000 + (int32_t)(hs >> 17 & 0x7FFF) * 2;
			int sx = px_x(&v, az), sy = px_y(&v, el - v.los);
			if ((hs >> 9 & 7u) != (now / 150u & 7u) && !in_cloud(TH_NIGHT, now, az, el))
				gfx_pixel(sx, sy, col[C_WHITE]);
		}
	}
	bool snow = ball_p[BP_THEME] == TH_SNOW;
	if (snow)
		draw_firs(&v, false, (uint16_t)mag);
	if (ball_p[BP_THEME] == TH_A51)
		draw_area51(&v, now, false);
	draw_tufts(&v, (uint8_t)ball_p[BP_THEME], (uint16_t)mag);
	draw_flags(&v, now);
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
		color_t base = sim.dust_kind == 1 ? col[C_RED] : sim.dust_kind == 2 ? col[C_HIDE] : sim.dust_kind == 3 ?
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
		snowfall((vx0 + vx1) / 2, (vy0 + vy1) / 2, (vx1 - vx0 > vy1 - vy0 ? vx1 - vx0 : vy1 - vy0) / 2 + 1, now);
	if (night) {
		// the tube's grain: a scatter of light and dark specks, new each frame
		for (int k = 0; k < 600; k++) {
			uint32_t q = rnd();
			int gx = cx - R + (int)(q % (uint32_t)(2 * R)), gy = cy - R + (int)((q >> 10) % (uint32_t)(2 * R));
			gfx_pixel(gx, gy, (q >> 20 & 3u) == 0 ? col[C_WHITE] : col[C_SKY2]);
		}
	}
	if (bead) {
		// the shotgun's rib and bead, the bead on the mark; in the recoil the range drops away under it
		shotgun_rib(cx, cy, v.kq);
		gfx_clip_off();
	} else if (iron) {
		// the pistol in the hands, its sights on the mark but in the recoil
		gun_t g = { .ax = cx, .ay = cy, .kq = v.kq, .s14 = 0, .c14 = 16384, .slide = 0 };
		if (sim.shot_ms && now - sim.shot_ms < 600u)
			gun_recoil(&g, now - sim.shot_ms);
		pistol(&g, w, L->hint_y);
		gfx_clip_off();
	} else {
		// the reticle: true to its marks in the first focal plane at every power, in the second only at its own;
		// lit red at night (its illumination), black by day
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
	}

	// the target camera, the chronograph
	int iw = R * 7 / 10 > 76 ? 76 : R * 7 / 10, ih = iw * 85 / 100;
	if (sim.cam) {
		int ix = w - iw - 2, iy = top + 2;
		gfx_fill(ix, iy, iw, ih, col[C_FAR]);
		view_t c = { .cx = ix + iw / 2, .cy = iy + ih / 2, .d = ball_p[BP_RANGE] };
		int32_t span = tg == TG_DEER || tg == TG_BIGFOOT || tg == TG_REPTILE ? 2600 : tg == TG_IPSC || tg == TG_ALIEN ? 1300 :
			tg == TG_GOOSE ? 1800 : tg == TG_MALLARD ? 1000 : tg == TG_MAGPIE ? 700 : tg == TG_RABBIT ? 550 :
			tg == TG_GEL ? 400 : tg == TG_CAR ? 5000 : 650;
		c.kq = (int32_t)((int64_t)iw * 65536 * c.d / ((int64_t)span * 1000));
		c.los = v.los;
		c.base = v.base;
		view_clip(ix, iy, iw, ih);
		target(&c, now);
		draw_pattern(&c, tg, now);
		gfx_clip_off();
		gfx_rect(ix, iy, iw, ih, ui_col.fg);
		if (tg == TG_RINGS)
			gfx_text(L->small, ix + 2, iy + ih - L->small->h, "25 mm", col[C_BLACK]);
	}
	if (ball_p[BP_CHRONO])
		chrono(2, top + 2, iw, ih);
	bool pat_live = sim.pat.ms && now - sim.pat.ms < 6000u && live(tg);
	if (tg == TG_CAR && car.ms && now - car.ms < 8000u) {
		// 8 s, as wide as a tall screen lets it be (the parts' insides want the room); the car's damage after
		int pw = w >= 200 ? (w - 24 > 180 ? 180 : w - 24) : (R + 20 > 120 ? 120 : R + 20);
		car_panel(w - pw - 2, top + 2, pw, now);
	} else if (sim.pat.ms && now - sim.pat.ms < 6000u && !live(tg) && tg != TG_GEL && tg != TG_CAR) {
		int pw = w >= 200 ? 150 : R + 20 > 120 ? 120 : R + 20;
		pattern_panel(&v, w - pw - 2, top + 2, pw, panel_y - top - 4, now);	// a shotgun's on paper or steel
	} else if (sim.paper_ms && sim.n && now - sim.paper_ms < 6000u && (tg == TG_RINGS || tg == TG_GRID_CM ||
		   tg == TG_GRID_IN || tg == TG_GONG || tg == TG_IPSC)) {
		int pw = w >= 200 ? 150 : R + 20 > 120 ? 120 : R + 20;
		if (tg == TG_GONG || tg == TG_IPSC)
			steel_panel(w - pw - 2, top + 2, pw, panel_y - top - 4, now);
		else
			paper_panel(w - pw - 2, top + 2, pw, panel_y - top - 4);	// 6 s, as wide as the words want
	} else if (sim.wound.ms && tg == TG_GEL) {
		int pw = R + 20 > 120 ? 120 : R + 20;
		gel_panel(w - pw - 2, top + 2, pw, pw * 2 / 3);	// till the next shot or a fresh block
	} else if (sim.wound.ms && now - sim.wound.ms < 4000u) {
		int pw = R + 20 > 120 ? 120 : R + 20;
		if (pat_live && pw > w / 2 - 3)
			pw = w / 2 - 3;		// the pattern's panel beside it
		wound_panel(w - pw - 2, top + 2, pw, pw * 9 / 10, now);
	}
	// a shotgun's pattern on a live target: the pellets round it on the left, its wounds on the right
	if (pat_live) {
		int pw = R + 20 > 110 ? 110 : R + 20;
		pattern_panel(&v, 2, top + 2, pw > w / 2 - 3 ? w / 2 - 3 : pw, panel_y - top - 4, now);
	}

	// the turrets and the power ring (none on a pistol)
	int dw = (w - 2 * R / 3 - 16) / 2;
	if (dw > 74)
		dw = 74;
	if (s->flags & OPT_DOT) {
		const char *z = tr(TRX(BALL_DOT_ZERO, "50 m zero"));
		gfx_text(L->small, 4, panel_y + panel_h / 2 - L->small->h / 2, z,
			 ui_col.fg);
	} else if (!iron) {
		drum(4, panel_y, dw, panel_h - 2, sim.el_show, true);
		drum(w - dw - 4, panel_y, dw, panel_h - 2, sim.wd_show, false);
	}
	if (!iron) {
		int rr = panel_h / 2 - 6, ry = panel_y + panel_h / 2 - 1;
		mag_ring(w / 2, ry, rr, mag);
		if (!(s->flags & OPT_FIXED)) {
			// its keys either side: 1 down, 3 up (the knob turns it too)
			const font_t *f = L->small;
			gfx_text(f, w / 2 - rr - 4 - gfx_text_width(f, "1"), ry - f->h / 2, "1", ui_col.dim);
			gfx_text(f, w / 2 + rr + 5, ry - f->h / 2, "3", ui_col.dim);
		}
	}
	ui_draw_bottom(&ui_st, s->flags & OPT_LRF ? tr(TRX(BALL_HINT_SCOPE_LRF, "OK fire  * range  # menu  2468 aim")) :
		       s->flags & (OPT_DOT | OPT_IRON) ? tr(TRX(BALL_HINT_SCOPE_HOLD, "OK fire  # menu  2468 aim")) :
		       tr(TRX(BALL_HINT_SCOPE, "OK fire  * dial  # menu  2468 aim")));
}

// The power ring turned n steps (+ up): half a power a step under 4x, a whole one from there; to_end: all the way
static void zoom(const opt_scope_t *s, int n, bool to_end)
{
	if (s->flags & OPT_IRON) {
		ui_toast(s->flags & OPT_BEAD ? tr(TRX(BALL_TOAST_BEAD_ZOOM, "Bead sight: no zoom")) :
			 tr(TRX(BALL_TOAST_IRONS_ZOOM, "Iron sights: no zoom")));
		return;
	}
	if (s->flags & OPT_FIXED) {
		ui_toast(tr(TRX(BALL_TOAST_FIXED_POWER, "Fixed power: no zoom")));
		return;
	}
	int32_t m = ball_p[BP_MAG];
	if (to_end) {
		m = n > 0 ? s->mag_hi10 : s->mag_lo10;
	} else {
		for (; n > 0; n--)
			m += m < 40 ? 5 : 10;
		for (; n < 0; n++)
			m -= m <= 40 ? 5 : 10;
	}
	ball_p[BP_MAG] = (int16_t)(m < s->mag_lo10 ? s->mag_lo10 : m > s->mag_hi10 ? s->mag_hi10 : m);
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
	if (ev->action == ACT_ENC_STEP && ev->value != 0) {
		zoom(s, ev->value, false);	// the knob turns the power ring, as 1 and 3 do
		ui_dirty();
		return true;
	}
	if ((s->flags & (OPT_DOT | OPT_IRON)) && (press || ev->gesture == GESTURE_PRESS) && (ev->action == ACT_NAV_UP ||
	    ev->action == ACT_NAV_DOWN || ev->action == ACT_NAV_LEFT || ev->action == ACT_NAV_RIGHT ||
	    ev->action == ACT_QUICK)) {
		ui_toast(s->flags & OPT_BEAD ? tr(TRX(BALL_TOAST_BEAD_HOLD, "Bead: centered at 37 m, hold over")) :
			 s->flags & OPT_IRON ? tr(TRX(BALL_TOAST_IRONS_HOLD, "Iron sights: 25 m zero, hold over")) :
			 tr(TRX(BALL_TOAST_DOT, "Red dot: 50 m zero, hold over")));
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
		int32_t step = (int32_t)(fov * 100u * 3u / 190u) * (longp ? 5 : 1);	// about 3 pixels of the view (fov: cm at 100 m, 100 urad a cm)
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
		case 3:
			zoom(s, dgt == 3 ? 1 : -1, longp);
			break;
		case 7:
			sim.cam = !sim.cam;
			break;
		case 9: {
			uint8_t tg = (uint8_t)ball_p[BP_TARGET];
			if ((tg == TG_GONG || tg == TG_IPSC) && longp) {
				// held: a new plate, still, no mark on it
				sim.n = 0;
				sim.spray_ms = 0;
				sim.paper_ms = 0;
				steel_init(&sim.steel, tg == TG_IPSC ? STEEL_IPSC : STEEL_GONG);
				ui_toast(tr(TRX(BALL_TOAST_NEW_PLATE, "New plate")));
			} else if (tg == TG_GONG || tg == TG_IPSC) {
				sim.spray_ms = ui_st.now_ms;
				ui_svc_beep(UI_BEEP_SPRAY);
			} else {
				sim.n = 0;
				sim.fallen = 0;
				sim.wound.ms = 0;	// a fresh block of gel: its panel goes
				sim.paper_ms = 0;	// fresh paper: its close-up goes
				car_reset();		// a fresh car
			}
			break;
		}
		case 0:
			sim.el = sim.wd = 0;
			if (!(s->flags & (OPT_DOT | OPT_IRON)))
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
