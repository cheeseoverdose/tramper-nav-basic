// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The boot splash: a topographic map of a made-up range, north up. The land is tinted by height (bush, beech forest,
// scrub, tussock, scree, snow) with a contour every 100 m, every 500 m in brown as a printed map has them, a tarn in its
// basin, a hut, the map grid and its north arrow, and the trail from the road end past the tarn and the hut to the
// summit. Under it a title block: the name, the owner's two lines (the CPS boot text: as large as fits, never
// dropped), the board and the version. At start-up the trail walks itself up over the splash's second (ui.c:
// ui_splash_walk) and a flag goes up on the summit.
//
// Everything is worked out per pixel from a height function on a 1024 grid, so it scales to every display class with
// no bitmap; fifteen colors fit the 16-entry palette of a 4 bpp panel. A 1 bpp panel gets the 500 m contours, the
// trail and the summit in ink. A display too short for a map (128x64, or the owner's lines on a small one) gets a
// small mountain beside the name.
#include <string.h>
#include "ui_screens.h"
#include "fmt.h"

// The name: "Tramper" in the accent color, "Nav" in the text color, "BASIC" spaced out under them
#define WORD_1		"Tramper"
#define WORD_2		"Nav"
#define WORD		WORD_1 " " WORD_2
#define WORD_SUB	"B A S I C"

static const color_t AMBER = RGB565(255, 179, 71), TRAIL = RGB565(255, 112, 32), ROOF = RGB565(214, 48, 36),
	WATER = RGB565(46, 112, 168), CONTOUR = RGB565(10, 16, 14), INDEX = RGB565(168, 124, 76),
	WHITE = RGB565(255, 255, 255);
// The height bands, low to high, and each band's top in meters
static const color_t TINT[6] = { RGB565(18, 38, 30), RGB565(26, 56, 40), RGB565(52, 70, 44), RGB565(88, 76, 54),
	RGB565(124, 118, 112), RGB565(232, 238, 244) };
static const int16_t TINT_TOP[5] = { 600, 1000, 1400, 1800, 2300 };

// The range on the 1024 grid (x east, y south): hills of height a meters that fall to half at r
static const struct {
	int16_t x, y, r, a;
} hills[] = {
	{ 700, 250, 170, 1700 },	// the summit
	{ 290, 210, 150, 1200 },	// the west peak
	{ 500, 230, 120, 600 },		// the ridge between them
	{ 900, 650, 200, 800 },		// the hills to the east
	{ 180, 620, 120, 500 },		// a bush spur
	{ 500, 610, 70, -300 },		// the tarn's basin
};
#define TARN_X		500
#define TARN_Y		610
#define TARN_RX		64
#define TARN_RY		38
#define HUT_X		652
#define HUT_Y		548
#define SUMMIT_X	700
#define SUMMIT_Y	252

// The trail on the grid, from the road end to the summit
static const int16_t trail[][2] = {
	{ 70, 985 }, { 120, 930 }, { 190, 905 }, { 250, 850 }, { 285, 790 }, { 345, 745 }, { 405, 700 }, { 418, 655 },
	{ 418, 605 }, { 448, 560 }, { 525, 535 }, { 585, 522 }, { 640, 470 }, { 600, 420 }, { 660, 390 }, { 625, 340 },
	{ 690, 305 }, { 700, 268 },
};
#define TRAIL_N		(sizeof trail / sizeof trail[0])

#define SPLASH_MAX_W	320	// the widest panel whose contours look at the row above (wider: the extra columns don't)
#define MAP_MIN_H	40	// a map shorter than this is no map: the small mountain instead

// What the walk needs from the drawing it goes on
static struct {
	int16_t w, h;		// the map: the screen's top w x h (0: none)
	uint8_t tw;		// the trail's width
	bool mono;
	uint16_t dash;		// the trail's pixels so far (the dashes go on where the last stretch ended)
	int32_t done;		// how far along the trail it is drawn (grid units)
	int16_t last_x, last_y;	// the last pixel drawn
} sm;

// The height in meters at a point of the grid
static int32_t terrain(int32_t X, int32_t Y)
{
	int32_t h = 200 + (1024 - Y) * 3 / 10 + X / 10;	// the land rises to the north-east
	for (unsigned i = 0; i < sizeof hills / sizeof hills[0]; i++) {
		int32_t dx = X - hills[i].x, dy = Y - hills[i].y, r2 = (int32_t)hills[i].r * hills[i].r;
		h += hills[i].a * r2 / (r2 + dx * dx + dy * dy);
	}
	return h;
}

static bool in_tarn(int32_t X, int32_t Y)
{
	int32_t dx = X - TARN_X, dy = Y - TARN_Y;
	if (dx < -TARN_RX || dx > TARN_RX || dy < -TARN_RY || dy > TARN_RY)
		return false;
	return dx * dx * (TARN_RY * TARN_RY) + dy * dy * (TARN_RX * TARN_RX) <= TARN_RX * TARN_RX * TARN_RY * TARN_RY;
}

static color_t tint(int32_t e)
{
	unsigned i = 0;
	while (i < 5 && e >= TINT_TOP[i])
		i++;
	return TINT[i];
}

static int to_x(int32_t X)
{
	return (int)(X * sm.w / 1024);
}

static int to_y(int32_t Y)
{
	return (int)(Y * sm.h / 1024);
}

// The land, the tarn and the contours on rows 0 to h - 1, the box (bx, by, bw x bh) left out: it is drawn over them.
// The contours are where a pixel's 100 m level differs from the one left of it or above it (the row above keeps 4
// bits of its levels a column); every fifth is brown, the rest a dark line. On 1 bpp only the brown ones, in ink
static void draw_land(int w, int h, int bx, int by, int bw, int bh)
{
	uint8_t above[SPLASH_MAX_W / 2];
	memset(above, 0, sizeof above);
	color_t paper = ui_col.bg, ink = ui_col.fg;
	for (int y = 0; y < h; y++) {
		bool in_box_rows = y >= by && y < by + bh;
		bool after_box = y == by + bh;		// the row above was skipped where the box is
		int32_t Y = (int32_t)(2 * y + 1) * 512 / sm.h;
		int run_x = 0, left = -1;
		color_t run_c = paper;
		for (int x = 0; x < w; x++) {
			bool boxed = in_box_rows && x >= bx && x < bx + bw;
			color_t c = paper;
			if (boxed) {
				left = -1;
			} else {
				int32_t X = (int32_t)(2 * x + 1) * 512 / sm.w;
				int32_t e = terrain(X, Y);
				int lv = e >= 0 ? (int)(e / 100) : 0;
				int up = lv;
				bool have_up = y > 0 && x < SPLASH_MAX_W && !(after_box && x >= bx && x < bx + bw);
				if (have_up) {
					int d = (((above[x >> 1] >> ((x & 1) * 4)) & 15) - (lv & 15)) & 15;
					up = lv + (d >= 8 ? d - 16 : d);
				}
				int edge = 0;
				if (left >= 0 && left != lv)
					edge = left > lv ? left : lv;
				if (up != lv && (up > lv ? up : lv) > edge)
					edge = up > lv ? up : lv;
				if (x < SPLASH_MAX_W)
					above[x >> 1] = (uint8_t)((above[x >> 1] & ((x & 1) ? 0x0Fu : 0xF0u)) |
						((unsigned)(lv & 15) << ((x & 1) * 4)));
				left = lv;
				if (sm.mono)
					c = edge != 0 && edge % 5 == 0 ? ink : paper;
				else if (in_tarn(X, Y))
					c = WATER;
				else if (edge != 0)
					c = edge % 5 == 0 ? INDEX : CONTOUR;
				else
					c = tint(e);
			}
			if (x == 0) {
				run_c = c;
			} else if (c != run_c) {
				if (!(in_box_rows && run_x >= bx && run_x < bx + bw))
					gfx_hline(run_x, y, x - run_x, run_c);
				run_x = x;
				run_c = c;
			}
		}
		if (!(in_box_rows && run_x >= bx && run_x < bx + bw))
			gfx_hline(run_x, y, w - run_x, run_c);
	}
}

static void fill_tri(int x0, int y0, int x1, int y1, int x2, int y2, color_t c)
{
	int t;
#define SWAP(a, b) do { t = a; a = b; b = t; } while (0)
	if (y1 < y0) { SWAP(x0, x1); SWAP(y0, y1); }
	if (y2 < y0) { SWAP(x0, x2); SWAP(y0, y2); }
	if (y2 < y1) { SWAP(x1, x2); SWAP(y1, y2); }
#undef SWAP
	for (int y = y0; y <= y2; y++) {
		int xa = y2 == y0 ? x0 : x0 + (x2 - x0) * (y - y0) / (y2 - y0);
		int xb = y < y1 ? (y1 == y0 ? x0 : x0 + (x1 - x0) * (y - y0) / (y1 - y0)) :
			(y2 == y1 ? x1 : x1 + (x2 - x1) * (y - y1) / (y2 - y1));
		if (xa > xb) {
			int s = xa;
			xa = xb;
			xb = s;
		}
		gfx_hline(xa, y, xb - xa + 1, c);
	}
}

// A one-pixel line
static void line(int x0, int y0, int x1, int y1, color_t c)
{
	int dx = x1 > x0 ? x1 - x0 : x0 - x1, sx = x0 < x1 ? 1 : -1;
	int dy = y1 > y0 ? y0 - y1 : y1 - y0, sy = y0 < y1 ? 1 : -1;
	int err = dx + dy;
	for (;;) {
		gfx_pixel(x0, y0, c);
		if (x0 == x1 && y0 == y1)
			break;
		int e2 = 2 * err;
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

// The trail from one pixel to the next: dashes of the trail color on a dark casing (it reads on every tint), five on and
// three off, counted on from the stretch before. The casing never covers a dash already drawn
static void trail_line(int x0, int y0, int x1, int y1)
{
	int dx = x1 > x0 ? x1 - x0 : x0 - x1, sx = x0 < x1 ? 1 : -1;
	int dy = y1 > y0 ? y0 - y1 : y1 - y0, sy = y0 < y1 ? 1 : -1;
	int err = dx + dy, tw = sm.tw, half = tw / 2;
	for (;;) {
		if (x0 != sm.last_x || y0 != sm.last_y) {
			if (!sm.mono) {
				for (int py = y0 - half - 1; py <= y0 - half + tw; py++)
					for (int px = x0 - half - 1; px <= x0 - half + tw; px++)
						if (gfx_get_pixel(px, py) != TRAIL)
							gfx_pixel(px, py, CONTOUR);
			}
			if (sm.dash % 8 < 5)
				gfx_fill(x0 - half, y0 - half, tw, tw, sm.mono ? ui_col.fg : TRAIL);
			sm.dash++;
			sm.last_x = (int16_t)x0;
			sm.last_y = (int16_t)y0;
		}
		if (x0 == x1 && y0 == y1)
			break;
		int e2 = 2 * err;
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

// A trail length on the grid: the longer side plus 0.41 of the shorter (close to the straight line, no root)
static int32_t oct(int32_t dx, int32_t dy)
{
	dx = dx < 0 ? -dx : dx;
	dy = dy < 0 ? -dy : dy;
	return dx > dy ? dx + dy * 41 / 100 : dy + dx * 41 / 100;
}

static int32_t trail_len(void)
{
	int32_t s = 0;
	for (unsigned i = 1; i < TRAIL_N; i++)
		s += oct(trail[i][0] - trail[i - 1][0], trail[i][1] - trail[i - 1][1]);
	return s;
}

// The trail from a to b (grid units along it)
static void walk(int32_t a, int32_t b)
{
	int32_t s = 0;
	for (unsigned i = 1; i < TRAIL_N && s < b; i++) {
		int32_t ax = trail[i - 1][0], ay = trail[i - 1][1], ex = trail[i][0], ey = trail[i][1];
		int32_t len = oct(ex - ax, ey - ay);
		if (len > 0 && s + len > a) {
			int32_t t0 = a > s ? a - s : 0, t1 = b < s + len ? b - s : len;
			trail_line(to_x(ax + (ex - ax) * t0 / len), to_y(ay + (ey - ay) * t0 / len),
				   to_x(ax + (ex - ax) * t1 / len), to_y(ay + (ey - ay) * t1 / len));
		}
		s += len;
	}
}

// A hut (s wide): white walls, a red roof, a dark door
static void draw_hut(int cx, int cy, int s)
{
	int wh = s * 2 / 3 > 2 ? s * 2 / 3 : 2, top = cy - wh / 2;
	if (sm.mono) {
		gfx_rect(cx - s / 2, top, s, wh + 1, ui_col.fg);
		line(cx - s / 2 - 1, top, cx, top - s / 2, ui_col.fg);
		line(cx, top - s / 2, cx + s / 2 + 1, top, ui_col.fg);
		return;
	}
	gfx_fill(cx - s / 2 - 1, top - 1, s + 2, wh + 3, CONTOUR);
	gfx_fill(cx - s / 2, top, s, wh + 1, WHITE);
	fill_tri(cx - s / 2 - 2, top, cx, top - s / 2 - 1, cx + s / 2 + 1, top, CONTOUR);
	fill_tri(cx - s / 2 - 1, top, cx, top - s / 2, cx + s / 2, top, ROOF);
	gfx_fill(cx - 1, top + wh / 3 + 1, 2, wh - wh / 3, CONTOUR);
}

// The summit: a trig triangle (s across)
static void draw_summit(int cx, int cy, int s)
{
	if (sm.mono) {
		fill_tri(cx, cy - s / 2, cx - s / 2, cy + s / 2, cx + s / 2, cy + s / 2, ui_col.fg);
		return;
	}
	fill_tri(cx, cy - s / 2 - 2, cx - s / 2 - 2, cy + s / 2 + 1, cx + s / 2 + 2, cy + s / 2 + 1, CONTOUR);
	fill_tri(cx, cy - s / 2, cx - s / 2, cy + s / 2, cx + s / 2, cy + s / 2, WHITE);
}

// The flag on the summit, when the walk gets there
static void draw_flag(void)
{
	int s = sm.w / 26 > 4 ? sm.w / 26 : 4;
	int cx = to_x(SUMMIT_X), top = to_y(SUMMIT_Y) - s / 2, pole = s + s / 2;
	color_t ink = sm.mono ? ui_col.fg : WHITE;
	if (!sm.mono)
		gfx_fill(cx - 1, top - pole - 1, 3, pole + 1, CONTOUR);
	gfx_vline(cx, top - pole, pole, ink);
	if (!sm.mono)
		fill_tri(cx + 1, top - pole - 1, cx + s + 1, top - pole + s / 3, cx + 1, top - pole + s * 2 / 3 + 1, CONTOUR);
	fill_tri(cx + 1, top - pole, cx + s, top - pole + s / 3, cx + 1, top - pole + s * 2 / 3, sm.mono ? ink : TRAIL);
}

// North: an arrow and its N, top right, on dark edges so they read on any tint
static void draw_north(int w)
{
	const font_t *f = ui_layout.tiny;
	int s = w / 18 > 6 ? w / 18 : 6, cx = w - s - 2, top = 3;
	color_t ink = sm.mono ? ui_col.fg : WHITE;
	if (!sm.mono)
		fill_tri(cx, top - 1, cx - s / 2 - 2, top + s + 1, cx + s / 2 + 2, top + s + 1, CONTOUR);
	fill_tri(cx, top, cx - s / 2, top + s, cx + s / 2, top + s, ink);
	int nw = gfx_text_width(f, "N"), nx = cx - nw / 2, ny = top + s + 2;
	if (!sm.mono)
		gfx_round_fill(nx - 2, ny - 1, nw + 4, f->h + 2, CONTOUR);
	gfx_text(f, nx, ny, "N", ink);
}

// The map grid: dotted dark lines, square, a fifth of the width apart
static void draw_grid(int w, int h)
{
	int g = w / 5;
	if (g < 12)
		return;
	for (int x = g; x < w; x += g)
		for (int y = 0; y < h; y += 2)
			gfx_pixel(x, y, CONTOUR);
	for (int y = g; y < h; y += g)
		for (int x = 0; x < w; x += 2)
			gfx_pixel(x, y, CONTOUR);
}

// A small mountain s x s at x, y, for the displays with no room for the map: two peaks, snow on the higher, the trail
// up to it
static void draw_peaks(int x, int y, int s)
{
	int ax = x + s * 3 / 5, bx = x + s * 3 / 10, by = y + s * 3 / 10, base = y + s - 1;
	if (sm.mono) {
		line(x, base, bx, by, ui_col.fg);
		line(bx, by, x + s * 2 / 5, y + s / 2, ui_col.fg);	// behind the big one from there
		line(x + s / 5, base, ax, y, ui_col.fg);
		line(ax, y, x + s - 1, base, ui_col.fg);
		gfx_hline(x, base, s, ui_col.fg);
		return;
	}
	fill_tri(bx, by, x, base, x + s * 3 / 5, base, TINT[2]);
	fill_tri(ax, y, x + s / 5, base, x + s - 1, base, TINT[3]);
	fill_tri(ax, y, ax - s / 8, y + s / 4, ax + s / 8, y + s / 4, TINT[5]);
	line(x + s / 4, base, ax - s / 10, y + s * 3 / 5, TRAIL);
	line(ax - s / 10, y + s * 3 / 5, ax + s / 12, y + s / 3, TRAIL);
}

// The hut, the summit and where the trail starts (a white dot), over the land and the trail
static void draw_marks(void)
{
	int s = sm.w / 26 > 4 ? sm.w / 26 : 4;
	draw_hut(to_x(HUT_X), to_y(HUT_Y), s + 1);
	draw_summit(to_x(SUMMIT_X), to_y(SUMMIT_Y), s + 2);
	int tx = to_x(trail[0][0]), ty = to_y(trail[0][1]);
	gfx_fill(tx - 2, ty - 2, 5, 5, sm.mono ? ui_col.fg : CONTOUR);
	if (!sm.mono)
		gfx_fill(tx - 1, ty - 1, 3, 3, WHITE);
}

static void draw_word(const font_t *f, int x, int y)
{
	gfx_text(f, x, y, WORD_1, sm.mono ? ui_col.fg : AMBER);
	gfx_text(f, x + gfx_text_width(f, WORD_1 " "), y, WORD_2, ui_col.fg);
}

void ui_draw_splash_start(const char *board_name, const char *version, const char *line1, const char *line2)
{
	int w = gfx_width(), h = gfx_height();
	const ui_layout_t *L = &ui_layout;
	memset(&sm, 0, sizeof sm);
	sm.mono = gfx_bpp() == 1;
	sm.last_x = sm.last_y = -1;
	gfx_clear(ui_col.bg);

	int pad = w >= 200 ? 8 : 4, margin = w >= 200 ? 6 : 3, gap = h >= 200 ? 6 : h >= 100 ? 3 : 2;
	const font_t *wf = gfx_text_width(L->large, WORD) <= w - 2 * (pad + margin) ? L->large :
		gfx_text_width(L->medium, WORD) <= w - 2 * (pad + margin) ? L->medium : L->small;
	const font_t *sf = L->tiny;
	// The owner's lines: as large as fits, never dropped
	const char *lines[2] = { line1 != NULL ? line1 : "", line2 != NULL ? line2 : "" };
	int n_lines = (lines[0][0] != '\0') + (lines[1][0] != '\0');
	const font_t *lf = L->medium;
	for (int i = 0; i < 2; i++)
		if (gfx_text_width(lf, lines[i]) > w - 2 * (pad + margin))
			lf = L->small;
	// The footer: board and version, small and dim. Too wide (a beta's name on a 128 px display): one space between
	// them, then the version alone
	const font_t *ff = L->tiny;
	char foot[48];
	static const char *const seps[] = { "  ", " ", NULL };
	for (int i = 0; i < 3; i++) {
		sbuf_t b;
		sb_init(&b, foot, sizeof foot);
		if (seps[i] != NULL) {
			sb_str(&b, board_name);
			sb_str(&b, seps[i]);
		}
		sb_str(&b, version);
		if (gfx_text_width(ff, foot) <= w - 2)
			break;
	}

	// The title block under the map
	int inner = wf->h + 1 + sf->h + gap + 1 + (n_lines > 0 ? gap + n_lines * lf->h : 0) + gap + ff->h;
	int bw = w - 2 * margin, bh = inner + 2 * pad, bx = margin, by = h - bh - margin;
	int map_h = by - gap;
	if (map_h >= MAP_MIN_H && w >= 96) {
		sm.w = (int16_t)w;
		sm.h = (int16_t)map_h;
		sm.tw = w >= 200 ? 2 : 1;
		draw_land(w, h, bx, by, bw, bh);
		if (!sm.mono)
			draw_grid(w, map_h);
		draw_marks();
		draw_north(w);
		gfx_round_fill(bx, by, bw, bh, sm.mono ? ui_col.fg : INDEX);
		gfx_round_fill(bx + 1, by + 1, bw - 2, bh - 2, ui_col.bg);
		int y = by + pad;
		draw_word(wf, (w - gfx_text_width(wf, WORD)) / 2, y);
		y += wf->h + 1;
		gfx_text(sf, (w - gfx_text_width(sf, WORD_SUB)) / 2, y, WORD_SUB, sm.mono ? ui_col.fg : INDEX);
		y += sf->h + gap;
		gfx_hline(w / 2 - w / 6, y, w / 3, sm.mono ? ui_col.fg : TRAIL);
		y += 1;
		if (n_lines > 0) {
			y += gap;
			for (int i = 0; i < 2; i++) {
				if (lines[i][0] == '\0')
					continue;
				gfx_text(lf, (w - gfx_text_width(lf, lines[i])) / 2, y, lines[i], ui_col.fg);
				y += lf->h;
			}
		}
		gfx_text(ff, (w - gfx_text_width(ff, foot)) / 2, by + bh - pad - ff->h, foot, ui_col.dim);
		return;
	}

	// No room for the map: the small mountain beside the name (when both fit), "BASIC", the owner's lines, and the
	// footer along the bottom
	int foot_y = h - ff->h;
	int text_h = wf->h + 1 + sf->h + gap + 1 + (n_lines > 0 ? gap + n_lines * lf->h : 0);
	int y = (foot_y - gap - text_h) / 2;
	if (y < 0)
		y = 0;
	int ww = gfx_text_width(wf, WORD), ps = wf->h > 8 ? wf->h : 8;
	if (ww + ps + 4 <= w - 2) {
		int x0 = (w - ww - ps - 4) / 2;
		draw_peaks(x0, y, ps);
		draw_word(wf, x0 + ps + 4, y + (ps - wf->h) / 2);
	} else {
		draw_word(wf, (w - ww) / 2, y);
	}
	y += (ps > wf->h ? ps : wf->h) + 1;
	gfx_text(sf, (w - gfx_text_width(sf, WORD_SUB)) / 2, y, WORD_SUB, ui_col.fg);
	y += sf->h + gap;
	gfx_hline(w / 2 - w / 6, y, w / 3, sm.mono ? ui_col.fg : TRAIL);
	y += 1;
	if (n_lines > 0) {
		y += gap;
		for (int i = 0; i < 2; i++) {
			if (lines[i][0] == '\0')
				continue;
			gfx_text(lf, (w - gfx_text_width(lf, lines[i])) / 2, y, lines[i], ui_col.fg);
			y += lf->h;
		}
	}
	gfx_text(ff, (w - gfx_text_width(ff, foot)) / 2, foot_y, foot, ui_col.dim);
}

void ui_splash_walk(int step)
{
	if (sm.w == 0 || step <= 0)
		return;
	if (step > UI_SPLASH_STEPS)
		step = UI_SPLASH_STEPS;
	int32_t to = trail_len() * step / UI_SPLASH_STEPS;
	if (to > sm.done) {
		gfx_clip(0, 0, sm.w, sm.h);
		walk(sm.done, to);
		draw_marks();	// over the trail's casing where it passes close
		gfx_clip_off();
		sm.done = to;
	}
	if (step == UI_SPLASH_STEPS)
		draw_flag();
}

void ui_draw_splash(const char *board_name, const char *version, const char *line1, const char *line2)
{
	ui_draw_splash_start(board_name, version, line1, line2);
	for (int i = 1; i <= UI_SPLASH_STEPS; i++)
		ui_splash_walk(i);
}
