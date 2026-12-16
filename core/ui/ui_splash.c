// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The boot splash: an 8-bit gray wolf facing the viewer, snarling, over a dark red disc, and NATE DOG stenciled in yellow
// on a steel plate along the bottom, on an old CRT: a dark raster line every third row, the corners rounded off. At
// start-up only the phone's ring shows, on a black screen that flashes up a red CALL sign with each burst
// (ui_draw_ring), then Home (ui.c); the splash shows while the flashing tools have the radio (the stub entry). Its
// animated form is kept for the simulator: TV static (ui_draw_static), then the splash for two and three quarter
// seconds (ui_splash_frame), whole from its first frame: the plate takes its bullet holes one at a time from left to
// right, each chipping the paint down to bare metal; halfway the picture glitches for a moment, and at the end it
// breaks up. Between those only the new holes are drawn, so the frames cost little. Above the wolf, small: board and
// version, and the owner's two boot text lines when the codeplug has them.
//
// The wolf is an original 64 x 64 picture with its outline, kept as runs of its left half and mirrored; its fur gets
// a grizzle (an ordered mix with the next darker tone) as it is drawn, so the halves don't look alike. It is drawn at
// a whole scale, or at half size on a display too small for it. The letters are polygons on a unit grid scaled to the
// width. Fourteen colors fit the 16-entry palette of a 4 bpp panel; a 1 bpp panel gets the wolf in ink with its gray
// dithered, no disc, and the letters in ink on paper.
#include <string.h>
#include "ui_screens.h"
#include "fmt.h"

#define WOLF_N		66	// the picture with its outline
#define WOLF_HALF	33	// columns kept: the rest mirror them

// The wolf's colors by index: clear, outline, dark, mid and light fur, pale fur, white, gum pink, the mouth, amber,
// dark amber, tan, dark tan
enum { W_CLEAR, W_K, W_D, W_M, W_L, W_P, W_W, W_R, W_MOUTH, W_Y, W_YD, W_T, W_TD, W_COLORS };
static const color_t WOLF_COLOR[W_COLORS] = { 0, RGB565(14, 14, 20), RGB565(52, 56, 72), RGB565(100, 106, 124),
	RGB565(160, 166, 182), RGB565(222, 224, 232), RGB565(255, 255, 255), RGB565(204, 92, 104), RGB565(70, 8, 18),
	RGB565(255, 184, 28), RGB565(196, 104, 8), RGB565(150, 100, 70), RGB565(92, 60, 46) };
static const color_t BG = RGB565(10, 12, 18);
#define PAINT		WOLF_COLOR[W_Y]
#define PLATE		WOLF_COLOR[W_D]
#define METAL		WOLF_COLOR[W_L]
#define SHINE		WOLF_COLOR[W_P]
#define INK		WOLF_COLOR[W_K]

// Each row of the left half as runs: color index << 4 | length - 1
static const uint8_t wolf[] = {
	0x0F, 0x0F, 0x00, 0x0B, 0x10, 0x0F, 0x03, 0x0A, 0x10, 0x30, 0x10, 0x0F, 0x02, 0x0A, 0x10, 0x20,
	0x30, 0x10, 0x0F, 0x01, 0x0A, 0x10, 0x21, 0x10, 0x0F, 0x01, 0x09, 0x10, 0x30, 0x21, 0x30, 0x10,
	0x0F, 0x00, 0x09, 0x10, 0x23, 0x30, 0x10, 0x0F, 0x09, 0x10, 0x20, 0x50, 0x22, 0x10, 0x0F, 0x09,
	0x10, 0x20, 0x51, 0x21, 0x30, 0x10, 0x0E, 0x08, 0x10, 0x30, 0x20, 0x51, 0x22, 0x30, 0x10, 0x0D,
	0x08, 0x10, 0xC0, 0x20, 0x52, 0x21, 0x30, 0x10, 0x0D, 0x08, 0x10, 0xC0, 0x20, 0xB0, 0x51, 0x22,
	0x30, 0x10, 0x0C, 0x08, 0x10, 0xC0, 0x50, 0xB1, 0x51, 0x22, 0x30, 0x10, 0x0B, 0x07, 0x10, 0x30,
	0xC0, 0x50, 0xB1, 0x52, 0x21, 0x30, 0x10, 0x0B, 0x07, 0x10, 0xC0, 0x20, 0x50, 0xB2, 0x51, 0x22,
	0x30, 0x10, 0x0A, 0x07, 0x10, 0xC0, 0x20, 0x50, 0xB2, 0x52, 0x21, 0x31, 0x10, 0x09, 0x07, 0x10,
	0xC0, 0x20, 0x50, 0xB3, 0x50, 0x21, 0x33, 0x10, 0x08, 0x06, 0x10, 0x30, 0xC0, 0x20, 0xB3, 0x51,
	0x21, 0x34, 0x10, 0x07, 0x06, 0x10, 0x30, 0xC0, 0x20, 0xB3, 0x50, 0x21, 0x36, 0x10, 0x06, 0x06,
	0x10, 0x30, 0x21, 0xB2, 0x51, 0x21, 0x37, 0x13, 0x02, 0x06, 0x10, 0x30, 0x20, 0x50, 0xB2, 0x50,
	0x2E, 0x12, 0x06, 0x10, 0x30, 0x20, 0x50, 0xB1, 0x51, 0x2E, 0x12, 0x06, 0x10, 0x30, 0x20, 0x53,
	0x2F, 0x12, 0x06, 0x10, 0x30, 0x20, 0x53, 0x2F, 0x12, 0x06, 0x10, 0x25, 0x55, 0x29, 0x12, 0x05,
	0x10, 0x30, 0x24, 0x31, 0x56, 0x27, 0x12, 0x05, 0x10, 0x30, 0x23, 0x32, 0x57, 0x27, 0x11, 0x05,
	0x10, 0x30, 0x21, 0x32, 0x10, 0x31, 0x58, 0x25, 0x11, 0x05, 0x10, 0x30, 0x20, 0x33, 0x16, 0x32,
	0x50, 0x26, 0x11, 0x05, 0x10, 0x35, 0x18, 0x32, 0x25, 0x11, 0x04, 0x10, 0x39, 0x16, 0x32, 0x24,
	0x11, 0x04, 0x10, 0x36, 0x40, 0x32, 0x90, 0x60, 0x91, 0x13, 0x30, 0x24, 0x11, 0x03, 0x10, 0x35,
	0x43, 0x31, 0x10, 0x91, 0x16, 0x23, 0x11, 0x03, 0x10, 0x32, 0x48, 0x30, 0x10, 0xA0, 0x11, 0x91,
	0x11, 0x30, 0x23, 0x11, 0x02, 0x10, 0x31, 0x4A, 0xB0, 0x12, 0xA1, 0x11, 0x31, 0xB0, 0x23, 0x10,
	0x02, 0x10, 0x31, 0x4B, 0xBB, 0x21, 0x10, 0x03, 0x10, 0x30, 0x47, 0x50, 0x43, 0xBD, 0x03, 0x10,
	0x30, 0x44, 0x54, 0x42, 0xBD, 0x03, 0x10, 0x42, 0x58, 0x41, 0x50, 0xB7, 0xC2, 0xB1, 0x03, 0x10,
	0x42, 0x58, 0x41, 0x52, 0x32, 0xB1, 0xC0, 0xB2, 0xC1, 0x03, 0x10, 0x42, 0x59, 0x40, 0x55, 0xB2,
	0xC2, 0xB1, 0x02, 0x10, 0x30, 0x40, 0x30, 0x40, 0x5F, 0x50, 0xB0, 0xC1, 0xB2, 0xC1, 0x01, 0x10,
	0x32, 0x40, 0x31, 0x5F, 0xB1, 0xC2, 0xB2, 0x00, 0x10, 0x33, 0x42, 0x30, 0x5B, 0x20, 0x51, 0xC1,
	0xB2, 0xC2, 0x01, 0x12, 0x30, 0x42, 0x5A, 0x20, 0x52, 0xB7, 0x10, 0x04, 0x10, 0x42, 0x5E, 0x14,
	0x41, 0x11, 0x03, 0x10, 0x31, 0x42, 0x5B, 0x20, 0x50, 0x12, 0x41, 0x13, 0x03, 0x10, 0x32, 0x41,
	0x59, 0x20, 0x52, 0xB0, 0x12, 0x30, 0x13, 0x02, 0x10, 0x35, 0x40, 0x5C, 0x30, 0x17, 0x01, 0x10,
	0x35, 0x41, 0x5A, 0x10, 0x50, 0x30, 0x17, 0x02, 0x15, 0x30, 0x41, 0x50, 0x43, 0x53, 0x13, 0x31,
	0x15, 0x06, 0x10, 0x32, 0x45, 0x52, 0x1C, 0x06, 0x10, 0x34, 0x45, 0x12, 0x30, 0x70, 0x30, 0x17,
	0x05, 0x10, 0x34, 0x46, 0x30, 0x50, 0x62, 0x71, 0x30, 0x15, 0x04, 0x10, 0x3B, 0x61, 0x50, 0x62,
	0x78, 0x05, 0x15, 0x35, 0x50, 0x30, 0x50, 0x62, 0x80, 0x61, 0x80, 0x61, 0x80, 0x61, 0x0A, 0x10,
	0x37, 0x50, 0x62, 0x80, 0x60, 0x50, 0x80, 0x60, 0x50, 0x80, 0x60, 0x50, 0x09, 0x10, 0x39, 0x50,
	0x62, 0x86, 0x70, 0x09, 0x10, 0x30, 0x13, 0x34, 0x50, 0x60, 0x80, 0x50, 0x60, 0x76, 0x0A, 0x10,
	0x03, 0x10, 0x33, 0x50, 0x60, 0x80, 0x50, 0x60, 0x76, 0x0F, 0x10, 0x32, 0x10, 0x60, 0x80, 0x50,
	0x61, 0x80, 0x60, 0x70, 0x60, 0x70, 0x60, 0x70, 0x0F, 0x10, 0x30, 0x11, 0x00, 0x15, 0x50, 0x70,
	0x50, 0x70, 0x50, 0x70, 0x0F, 0x00, 0x10, 0x03, 0x10, 0x50, 0x32, 0x15, 0x0F, 0x06, 0x10, 0x58,
	0x0F, 0x07, 0x10, 0x57, 0x0F, 0x08, 0x17,
};

// The grizzle: the next darker tone for fur (dark, mid, light, pale, tan), on a 4 x 4 order mixed with a hash
static uint8_t grizzle(int x, int y, uint8_t c)
{
	static const uint8_t darker[W_COLORS] = { 0, W_K, W_K, W_D, W_M, W_L, W_W, W_R, W_MOUTH, W_Y, W_YD, W_TD, W_TD };
	static const uint8_t order[4][4] = { { 0, 8, 2, 10 }, { 12, 4, 14, 6 }, { 3, 11, 1, 9 }, { 15, 7, 13, 5 } };
	if (c != W_D && c != W_M && c != W_L && c != W_P && c != W_T)
		return c;
	unsigned h = (unsigned)(x * 7 + y * 13 + (x * y) % 5) % 16u;
	return (order[y & 3][x & 3] + h) % 16u < 2u ? darker[c] : c;
}

static bool mono;

// A 1 bpp panel: the outline, the dark fur and the mouth in ink, the mid fur half and half, the rest paper
static color_t wolf_color(uint8_t c, int x, int y)
{
	if (!mono)
		return WOLF_COLOR[c];
	bool ink = c == W_K || c == W_D || c == W_MOUTH || c == W_TD || c == W_YD || (c == W_M && ((x + y) & 1));
	return ink ? ui_col.fg : ui_col.bg;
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

static int isqrt(int v)
{
	int r = 0;
	while ((r + 1) * (r + 1) <= v)
		r++;
	return r;
}

static void disc(int cx, int cy, int r, color_t c)
{
	for (int dy = -r; dy <= r; dy++) {
		int dx = isqrt(r * r - dy * dy);
		gfx_hline(cx - dx, cy + dy, 2 * dx + 1, c);
	}
}

// The wolf at x0, y0, s pixels a pixel (0: half size, every other pixel)
static void draw_wolf(int x0, int y0, int s)
{
	const uint8_t *p = wolf;
	uint8_t row[WOLF_HALF];
	int step = s > 0 ? 1 : 2, ps = s > 0 ? s : 1;
	for (int y = 0; y < WOLF_N; y++) {
		for (int x = 0; x < WOLF_HALF;) {
			uint8_t b = *p++;
			for (int n = (b & 15) + 1; n > 0 && x < WOLF_HALF; n--)
				row[x++] = (uint8_t)(b >> 4);
		}
		if (y % step != 0)
			continue;
		int py = y0 + y / step * ps, run_x = 0;
		color_t run_c = 0;
		bool run_on = false;
		for (int x = 0; x <= WOLF_N; x += step) {
			bool on = false;
			color_t c = 0;
			if (x < WOLF_N) {
				uint8_t k = row[x < WOLF_HALF ? x : WOLF_N - 1 - x];
				on = k != W_CLEAR;
				if (on)
					c = wolf_color(mono ? k : grizzle(x, y, k), x, y);
			}
			int px = x0 + x / step * ps;
			if (run_on && (!on || c != run_c)) {
				gfx_fill(run_x, py, px - run_x, ps, run_c);
				run_on = false;
			}
			if (on && !run_on) {
				run_on = true;
				run_x = px;
				run_c = c;
			}
		}
	}
}

// The stencil letters, on a grid of tenths of a unit, 12 units high. A glyph: its width, its count of shapes, then
// each shape: CUT (the plate's color, after the paint) or paint, and its point count (0: a rectangle x0 y0 x1 y1),
// then the points of a convex polygon
#define CUT		0x80u
#define RECT		0u
static const uint8_t g_n[] = { 100, 5, RECT, 0, 0, 30, 120, RECT, 70, 0, 100, 120, 4, 5, 0, 38, 0, 95, 120, 62, 120,
	CUT | RECT, 30, 0, 38, 64, CUT | RECT, 62, 56, 70, 120 };
static const uint8_t g_a[] = { 100, 5, 4, 34, 0, 66, 0, 30, 120, 0, 120, 4, 34, 0, 66, 0, 100, 120, 70, 120, RECT, 20,
	70, 80, 94, CUT | RECT, 46, 0, 54, 46, CUT | 3, 50, 34, 62, 70, 38, 70 };
static const uint8_t g_t[] = { 90, 2, RECT, 0, 0, 90, 30, RECT, 30, 38, 60, 120 };
static const uint8_t g_e[] = { 80, 4, RECT, 0, 0, 30, 120, RECT, 38, 0, 80, 30, RECT, 38, 46, 74, 74, RECT, 38, 90, 80,
	120 };
static const uint8_t g_d[] = { 100, 3, RECT, 0, 0, 30, 120, 6, 38, 0, 70, 0, 100, 30, 100, 90, 70, 120, 38, 120,
	CUT | RECT, 38, 30, 70, 90 };
#define OCTAGON	8, 30, 0, 70, 0, 100, 30, 100, 90, 70, 120, 30, 120, 0, 90, 0, 30
static const uint8_t g_o[] = { 100, 4, OCTAGON, CUT | RECT, 30, 30, 70, 90, CUT | RECT, 46, 0, 54, 30, CUT | RECT, 46, 90,
	54, 120 };
static const uint8_t g_g[] = { 100, 5, OCTAGON, CUT | RECT, 30, 30, 70, 90, CUT | RECT, 46, 0, 54, 30, CUT | RECT, 70,
	30, 100, 56, RECT, 54, 58, 70, 82 };
static const uint8_t *const name[] = { g_n, g_a, g_t, g_e, NULL, g_d, g_o, g_g };	// NATE DOG
#define NAME_N		(sizeof name / sizeof name[0])
#define GAP		12	// between letters, tenths
#define SPACE		40	// the space

// Where the letters and the plate are: a tenth of a unit is k / 256 pixels
static struct {
	int16_t x0, y0, k;	// the name's left and top
	int16_t box[NAME_N][2];	// each letter's left and width (pixels; width 0: the space)
	int16_t plate_y;	// the plate's top
	int16_t raster_y, raster_n;	// a raster line every raster_n rows, the first at raster_y (with the wolf's pixels)
	uint8_t holes;		// bullet holes drawn so far
	bool shown;		// the plate is on the screen
} sp;
// The splash's strings, to draw it again after a glitch, and the glitch on the screen (ui_splash_frame)
static struct {
	const char *board, *version, *line1, *line2;
	int8_t glitch;		// the glitch frame drawn last (GLITCH_NONE: the picture is clean)
} fr;

static int lx(int a) { return a * sp.k / 256; }

static void glyph(const uint8_t *g, int x, int y, color_t paint, color_t plate)
{
	const uint8_t *p = g + 2;
	for (unsigned i = 0; i < g[1]; i++) {
		uint8_t op = *p++, n = op & 0x0Fu;
		color_t c = (op & CUT) ? plate : paint;
		if (n == 0) {
			int ax = x + lx(p[0]), ay = y + lx(p[1]);
			gfx_fill(ax, ay, x + lx(p[2]) - ax, y + lx(p[3]) - ay, c);
			p += 4;
			continue;
		}
		for (unsigned j = 1; j + 1 < n; j++)
			fill_tri(x + lx(p[0]), y + lx(p[1]), x + lx(p[2 * j]), y + lx(p[2 * j + 1]), x + lx(p[2 * j + 2]),
				 y + lx(p[2 * j + 3]), c);
		p += 2 * n;
	}
}

// The name's width in tenths of a unit
static int name_units(void)
{
	int units = 0;
	for (unsigned i = 0; i < NAME_N; i++)
		units += (name[i] != NULL ? name[i][0] : SPACE) + (i + 1 < NAME_N && name[i] != NULL && name[i + 1] != NULL ? GAP : 0);
	return units;
}

// The scale for a display w wide (sp.k) and the plate's padding above and below the letters
static int plate_pad(int w)
{
	sp.k = (int16_t)((w - (w >= 200 ? 12 : 6)) * 256 / name_units());
	return lx(120) / 4 > 3 ? lx(120) / 4 : 3;
}

// The plate w wide from y, the name stenciled on it
static void draw_plate(int w, int y)
{
	int units = name_units(), pad = plate_pad(w), th = lx(120), ph = th + 2 * pad, inset = w >= 200 ? 3 : 1;
	color_t plate = mono ? ui_col.bg : PLATE, paint = mono ? ui_col.fg : PAINT;
	if (mono) {
		gfx_rect(inset, y, w - 2 * inset, ph, ui_col.fg);
	} else {
		gfx_fill(inset, y, w - 2 * inset, ph, INK);
		gfx_fill(inset + 1, y + 1, w - 2 * inset - 2, ph - 2, PLATE);
		gfx_hline(inset + 1, y + 1, w - 2 * inset - 2, WOLF_COLOR[W_M]);
		if (pad >= 6) {		// rivets
			static const int8_t at[4][2] = { { 0, 0 }, { 1, 0 }, { 0, 1 }, { 1, 1 } };
			for (int i = 0; i < 4; i++) {
				int rx = at[i][0] ? w - inset - 5 : inset + 4, ry = at[i][1] ? y + ph - 5 : y + 4;
				gfx_fill(rx - 1, ry - 1, 3, 3, WOLF_COLOR[W_M]);
				gfx_pixel(rx - 1, ry - 1, METAL);
			}
		}
	}
	sp.plate_y = (int16_t)y;
	sp.x0 = (int16_t)((w - lx(units)) / 2);
	sp.y0 = (int16_t)(y + pad);
	int x = sp.x0;
	for (unsigned i = 0; i < NAME_N; i++) {
		if (name[i] == NULL) {
			sp.box[i][0] = (int16_t)x;
			sp.box[i][1] = 0;
			x += lx(SPACE);
			continue;
		}
		glyph(name[i], x, sp.y0, paint, plate);
		sp.box[i][0] = (int16_t)x;
		sp.box[i][1] = (int16_t)lx(name[i][0]);
		x += lx(name[i][0]) + (i + 1 < NAME_N && name[i + 1] != NULL ? lx(GAP) : 0);
	}
	sp.shown = true;
}

// --- Before the static: the ring on a black screen, a red CALL sign flashing up with each burst of it ---

static void splash_tint(void);

// The sign's letters, a heavy sans drawn smooth. On a grid of thousandths of their height (x across from a letter's
// left, y down from its top), each letter gives its spans along a line of samples; a pixel takes 4 x 4 samples and
// blends from the face to the ink by how many fall inside
#define CL_H		1000
#define CL_SV		270	// a stem's width
#define CL_SH		225	// a bar's height
#define CL_C_W		1100	// the C: a ring, a superellipse (cubes: squarer than an ellipse), open to the right
#define CL_C_OPEN	200	// its opening's half-height: the ends cut level
#define CL_A_W		1200	// the A: a flat apex, its legs to the corners, a bar across
#define CL_A_TOP	440	// the legs' start at the top, in from the corners
#define CL_A_LEG	295	// a leg across (a stem's width, square to its slant)
#define CL_A_BAR0	590	// the bar's top and bottom
#define CL_A_BAR1	790
#define CL_L_W		850
#define CALL_SPANS	12	// spans x 2 along a line: the C's 2, the A's 2 and an L's 1 each

// The widest x >= 0 from a superellipse's middle at dy from it (|x/a|^3 + |dy/b|^3 <= 1); -1 above or below it
static int squircle_half(int a, int b, int dy)
{
	int64_t a3 = (int64_t)a * a * a, b3 = (int64_t)b * b * b, d = dy < 0 ? -dy : dy;
	int64_t room = a3 * b3 - d * d * d * a3;
	if (room < 0)
		return -1;
	int lo = 0, hi = a;
	while (lo < hi) {
		int m = (lo + hi + 1) / 2;
		if ((int64_t)m * m * m * b3 <= room)
			lo = m;
		else
			hi = m - 1;
	}
	return lo;
}

// CALL's spans along the line y, from the C's left; gaps between letters fitted to their shapes
#define CALL_GAP_CA	90
#define CALL_GAP_AL	100
#define CALL_GAP_LL	80
#define CALL_UNITS	(CL_C_W + CALL_GAP_CA + CL_A_W + CALL_GAP_AL + 2 * CL_L_W + CALL_GAP_LL)
static int call_spans(int y, int16_t *s)
{
	int n = 0;
	if (y < 0 || y > CL_H)
		return 0;
	// C
	int a = CL_C_W / 2, b = CL_H / 2, dy = y - b;
	int xo = squircle_half(a, b, dy), xi = squircle_half(a - CL_SV, b - CL_SH, dy);
	if (xi < 0) {
		s[n++] = (int16_t)(a - xo);
		s[n++] = (int16_t)(a + xo + 1);
	} else {
		s[n++] = (int16_t)(a - xo);
		s[n++] = (int16_t)(a - xi);
		if (dy <= -CL_C_OPEN || dy >= CL_C_OPEN) {
			s[n++] = (int16_t)(a + xi + 1);
			s[n++] = (int16_t)(a + xo + 1);
		}
	}
	// A
	int ox = CL_C_W + CALL_GAP_CA, xl = CL_A_TOP * (CL_H - y) / CL_H, xr = CL_A_W - xl;
	if ((y >= CL_A_BAR0 && y <= CL_A_BAR1) || xl + CL_A_LEG >= xr - CL_A_LEG) {
		s[n++] = (int16_t)(ox + xl);
		s[n++] = (int16_t)(ox + xr);
	} else {
		s[n++] = (int16_t)(ox + xl);
		s[n++] = (int16_t)(ox + xl + CL_A_LEG);
		s[n++] = (int16_t)(ox + xr - CL_A_LEG);
		s[n++] = (int16_t)(ox + xr);
	}
	// L, L
	ox += CL_A_W + CALL_GAP_AL;
	for (int i = 0; i < 2; i++, ox += CL_L_W + CALL_GAP_LL) {
		s[n++] = (int16_t)ox;
		s[n++] = (int16_t)(ox + (y >= CL_H - CL_SH ? CL_L_W : CL_SV));
	}
	return n;
}

// CALL with its top left at x0, y0, lh pixels high: ink blended over the face by how much of each pixel it covers
static void call_letters(int x0, int y0, int lh, color_t ink, color_t face)
{
	int lw = CALL_UNITS * lh / CL_H;
	int16_t spans[4][CALL_SPANS];
	int ns[4];
	for (int py = 0; py < lh; py++) {
		for (int j = 0; j < 4; j++)
			ns[j] = call_spans((py * 8 + 2 * j + 1) * CL_H / (8 * lh), spans[j]);
		for (int px = 0; px <= lw; px++) {
			int cov = 0;
			for (int i = 0; i < 4; i++) {
				int x = (px * 8 + 2 * i + 1) * CL_H / (8 * lh);
				for (int j = 0; j < 4; j++)
					for (int k = 0; k < ns[j]; k += 2)
						cov += x >= spans[j][k] && x < spans[j][k + 1];
			}
			if (cov != 0)
				gfx_pixel(x0 + px, y0 + py, mono ? (cov >= 8 ? ink : face) : gfx_mix(ink, face, (unsigned)cov * 16u));
		}
	}
}

// The sign's colors: its edge, a lighter band along its top, the face, a darker band along its bottom, the letters
#define CALL_EDGE	RGB565(96, 0, 0)
#define CALL_SHINE	RGB565(255, 96, 80)
#define CALL_FACE	RGB565(214, 24, 20)
#define CALL_SHADE	RGB565(150, 10, 10)
#define CALL_INK	RGB565(12, 0, 0)

// The ring's screen: black, with the sign in its middle when call: a red rectangle 72% of the width, a quarter as high,
// CALL across it in black letters, on the face's flat middle
void ui_draw_ring(bool call_on)
{
	int w = gfx_width(), h = gfx_height();
	splash_tint();
	mono = gfx_bpp() == 1;
	gfx_clear(mono ? ui_col.bg : RGB565(0, 0, 0));
	if (!call_on)
		return;
	int sw = w * 72 / 100, sh = sw / 4, x0 = (w - sw) / 2, y0 = (h - sh) / 2, e = w >= 200 ? 2 : 1;
	int lh = sh * 66 / 100, lw = CALL_UNITS * lh / CL_H;
	int lx0 = (w - lw) / 2, ly0 = (h - lh) / 2;
	color_t face = mono ? ui_col.fg : CALL_FACE, ink = mono ? ui_col.bg : CALL_INK;
	if (mono) {
		gfx_fill(x0, y0, sw, sh, ui_col.fg);
	} else {
		gfx_fill(x0, y0, sw, sh, CALL_EDGE);
		gfx_fill(x0 + e, y0 + e, sw - 2 * e, sh - 2 * e, CALL_FACE);
		int band = (ly0 - y0 - e) * 2 / 3;
		gfx_fill(x0 + e, y0 + e, sw - 2 * e, band, CALL_SHINE);
		gfx_fill(x0 + e, y0 + sh - e - band, sw - 2 * e, band, CALL_SHADE);
	}
	call_letters(lx0, ly0, lh, ink, face);
}

// The ring's bursts, ms from its start (BEEP_RING: 8 strikes from 0 and from 414 ms, the last ringing on to 280 and
// 694), later by the blocks the sound takes to reach the speaker
#define RING_LEAD_MS	40u
bool ui_ring_call(uint32_t t)
{
	return (t >= RING_LEAD_MS && t < RING_LEAD_MS + 280u) || (t >= RING_LEAD_MS + 414u && t < RING_LEAD_MS + 694u);
}

// The damage: seven shots, one a letter from left to right, one or two steps of HOLE_STEP_MS apart. Every hole is the
// same size (one gun); the damage round it differs from hole to hole and from start to start: where in its letter the
// shot lands, how far and in what star the paint chipped off, the cracks, the time between shots. A seed
// (ui_splash_seed) sets all of it, and the same seed draws the same damage, which is how the picture comes back as it
// was after a glitch frame
static uint32_t hole_seed;

void ui_splash_seed(uint32_t seed)
{
	hole_seed = seed;
}

// A hash of the seed, hole n and what the number is for
static uint32_t hole_rand(unsigned n, unsigned what)
{
	uint32_t x = (hole_seed ^ 0x9E3779B9u) + n * 0x85EBCA6Bu + what * 0xC2B2AE35u;
	x ^= x >> 16;
	x *= 0x7FEB352Du;
	x ^= x >> 15;
	x *= 0x846CA68Bu;
	return x ^ (x >> 16);
}

#define HOLES		7
#define HOLE_STEP_MS	125u

// When hole n goes in, ms into the splash
static uint32_t hole_ms(unsigned n)
{
	uint32_t t = HOLE_STEP_MS;
	for (unsigned i = 1; i <= n; i++)
		t += HOLE_STEP_MS << (hole_rand(i, 0) & 1u);
	return t;
}

// A hole's width in pixels, the same for all of them
static int hole_d(void)
{
	return lx(23) > 3 ? lx(23) : 3;
}

// The letter hole n is in: the n-th from the left
static unsigned hole_letter(unsigned n)
{
	unsigned l = 0;
	for (unsigned i = 0; i < NAME_N; i++) {
		if (name[i] == NULL)
			continue;
		l = i;
		if (n == 0)
			break;
		n--;
	}
	return l;
}

// Where hole n is in its letter: clear of the letter's edges (sixteenths of its box across and down)
static void hole_at(unsigned n, int *cx, int *cy)
{
	unsigned l = hole_letter(n), ax = 4 + hole_rand(n, 2) % 9u, ay = 4 + hole_rand(n, 3) % 9u;
	*cx = sp.box[l][0] + sp.box[l][1] * (int)ax / 16;
	*cy = sp.y0 + lx(120) * (int)ay / 16;
}

// Rows j0 and on of a disc d pixels across about cx, cy (an even one's center is between pixels, up and left of it)
static void disc_d(int cx, int cy, int d, int j0, color_t c)
{
	for (int j = j0; j < d; j++) {
		int yy = 2 * j + 1 - d, i = 0;
		while ((2 * i + 1 - d) * (2 * i + 1 - d) + yy * yy > d * d)
			i++;
		gfx_hline(cx - d / 2 + i, cy - d / 2 + j, d - 2 * i, c);
	}
}

// Twelve directions round a circle from 3 o'clock by way of 6, hundredths
static const int8_t dir12[12][2] = { { 100, 0 }, { 87, 50 }, { 50, 87 }, { 0, 100 }, { -50, 87 }, { -87, 50 },
	{ -100, 0 }, { -87, -50 }, { -50, -87 }, { 0, -100 }, { 50, -87 }, { 87, -50 } };

// How far hole n's paint chipped toward direction i, hundredths of the star's size: long and short by turns
static int chip_len(unsigned n, unsigned i)
{
	return (((i + hole_rand(n, 4)) & 1u) ? 45 : 80) + (int)(hole_rand(n, 10 + i) % 36u);
}

// A bullet hole: the paint chipped off in a star showing bare metal, a bright dent, the hole, cracks
static void draw_hole(unsigned n)
{
	int cx, cy, d = hole_d();
	if (n >= HOLES)
		return;
	hole_at(n, &cx, &cy);
	if (mono) {
		disc_d(cx, cy, d + 2, 0, ui_col.bg);
		disc_d(cx, cy, d, 0, ui_col.fg);
		return;
	}
	// the chips: a star of twelve spikes, each its own length, the star bigger or smaller from hole to hole
	int r = lx(25 + (int)(hole_rand(n, 5) % 10u));
	if (r < 2)
		r = 2;
	for (unsigned i = 0; i < 12; i++) {
		unsigned j = (i + 1) % 12u;
		int a = r * chip_len(n, i) / 100, b = r * chip_len(n, j) / 100;
		fill_tri(cx, cy, cx + a * dir12[i][0] / 100, cy + a * dir12[i][1] / 100, cx + b * dir12[j][0] / 100,
			 cy + b * dir12[j][1] / 100, METAL);
	}
	disc_d(cx, cy, d + 2, 0, SHINE);
	disc_d(cx, cy, d, 0, INK);
	// two to four cracks out from the hole, each as long as it likes
	unsigned cracks = 2 + hole_rand(n, 6) % 3u, turn = hole_rand(n, 7) % 12u;
	for (unsigned i = 0; i < cracks; i++) {
		const int8_t *v = dir12[(turn + i * 12u / cracks + hole_rand(n, 30 + i) % 2u) % 12u];
		int from = d / 2 + 1, to = r * (int)(110 + hole_rand(n, 40 + i) % 50u) / 100;
		line(cx + from * v[0] / 100, cy + from * v[1] / 100, cx + to * v[0] / 100, cy + to * v[1] / 100, INK);
	}
}

// The CRT: a dark raster line every raster_n rows from y0 to y1, and with the whole screen the corners rounded off
// (on a color panel)
static void crt(int y0, int y1)
{
	if (mono)
		return;
	int w = gfx_width(), h = gfx_height();
	for (int y = y0 + ((sp.raster_y - y0) % sp.raster_n + sp.raster_n) % sp.raster_n; y < y1; y += sp.raster_n)
		gfx_fill(0, y, w, 1, BG);
	if (y0 != 0 || y1 != h)
		return;
	int r = w / 12 > 4 ? w / 12 : 4;
	for (int dy = 0; dy < r; dy++) {
		int cut = r - 1 - dy, run = 0;
		while (run < r && (r - run) * (r - run) + cut * cut > r * r)
			run++;	// the pixels outside the corner's quarter circle
		gfx_fill(0, dy, run, 1, BG);
		gfx_fill(w - run, dy, run, 1, BG);
		gfx_fill(0, h - 1 - dy, run, 1, BG);
		gfx_fill(w - run, h - 1 - dy, run, 1, BG);
	}
}

// The damage as it is t ms into the splash: the holes that have gone in by then, the raster over them again
static void damage(uint32_t t)
{
	bool drew = false;
	if (!sp.shown)
		return;
	while (sp.holes < HOLES && t >= hole_ms(sp.holes)) {
		draw_hole(sp.holes++);
		drew = true;
	}
	if (drew)
		crt(sp.plate_y, gfx_height());
}

static uint32_t xorshift(uint32_t *x)
{
	*x ^= *x << 13;
	*x ^= *x >> 17;
	*x ^= *x << 5;
	return *x;
}

// Rows y0 to y1 moved sideways by d pixels (right; left when negative), the gap they leave dark
static void tear(int y0, int y1, int d)
{
	int w = gfx_width();
	if (d == 0 || d >= w || d <= -w)
		return;
	color_t gap = mono ? ui_col.bg : BG;
	for (int y = y0; y < y1; y++) {
		if (d > 0) {
			for (int x = w - 1; x >= d; x--)
				gfx_pixel(x, y, gfx_get_pixel(x - d, y));
			gfx_fill(0, y, d, 1, gap);
		} else {
			for (int x = 0; x < w + d; x++)
				gfx_pixel(x, y, gfx_get_pixel(x - d, y));
			gfx_fill(w + d, y, -d, 1, gap);
		}
	}
}

// A band of grains in the splash's grays (ink and paper on a 1 bpp panel), rows y0 to y1
static void grains(int y0, int y1, uint32_t *x)
{
	static const uint8_t gray[4] = { W_K, W_D, W_M, W_L };
	int w = gfx_width();
	for (int y = y0; y < y1; y += 2) {
		uint32_t bits = xorshift(x);
		for (int gx = 0; gx < w; gx += 2, bits = (gx & 31) == 0 ? xorshift(x) : bits >> 2) {
			color_t c = mono ? ((bits & 2u) ? ui_col.fg : ui_col.bg) : WOLF_COLOR[gray[bits & 3u]];
			gfx_fill(gx, y, 2, 2, c);
		}
	}
}

// The glitch halfway, frame g: a few bands torn across the wolf's face (its eyes, its muzzle) and the plate, then one
// the other way and a band of grains; in fractions of the screen (64ths: the band's top, its height, the shift in
// 64ths of the width, signed)
static void glitch_mid(int g)
{
	static const int8_t bands[2][3][3] = { { { 24, 3, 5 }, { 35, 2, -3 }, { 54, 2, 2 } },
					       { { 29, 4, -6 }, { 0, 0, 0 }, { 0, 0, 0 } } };
	int w = gfx_width(), h = gfx_height();
	uint32_t x = 0x7F4A7C15u;
	for (int i = 0; i < 3; i++) {
		const int8_t *b = bands[g][i];
		if (b[1] != 0)
			tear(h * b[0] / 64, h * (b[0] + b[1]) / 64, w * b[2] / 64);
	}
	if (g == 1)
		grains(h * 40 / 64, h * 41 / 64 + 2, &x);
}

// The picture breaking up: n bands of rows torn up to shift pixels sideways, and g bands of grains
static void glitch(uint32_t seed, int n, int shift, int g)
{
	int h = gfx_height();
	uint32_t x = seed * 0x9E3779B9u + 0x7F4A7C15u;
	for (int i = 0; i < n + g; i++) {
		int band = 2 + (int)(xorshift(&x) % (uint32_t)(h / 12 > 3 ? h / 12 : 3));
		int y0 = (int)(xorshift(&x) % (uint32_t)(h - band));
		if (i < n) {
			int d = 2 + (int)(xorshift(&x) % (uint32_t)shift);
			tear(y0, y0 + band, (xorshift(&x) & 1u) ? d : -d);
		} else {
			grains(y0, y0 + band, &x);
		}
	}
}

// The glitches' frames, a frame each 40 ms: a small one halfway (GLITCH_MID_MS, a few bands torn, the picture clean
// again between them) and the picture breaking up for the last GLITCH_END_MS (more bands each frame, on the last)
#define GLITCH_NONE	(-1)
#define GLITCH_FRAME_MS	40u
#define GLITCH_MID_MS	(UI_SPLASH_MS / 2u - GLITCH_FRAME_MS)
#define GLITCH_MID_N	2
#define GLITCH_END_MS	200u
#define GLITCH_END	10	// the end's first frame's number

static int glitch_at(uint32_t t)
{
	if (t >= GLITCH_MID_MS && t < GLITCH_MID_MS + GLITCH_MID_N * GLITCH_FRAME_MS)
		return (int)((t - GLITCH_MID_MS) / GLITCH_FRAME_MS);
	if (t >= UI_SPLASH_MS - GLITCH_END_MS && t < UI_SPLASH_MS)
		return GLITCH_END + (int)((t - (UI_SPLASH_MS - GLITCH_END_MS)) / GLITCH_FRAME_MS);
	return GLITCH_NONE;
}

static void splash_draw(void);
static void splash_tint(void);

void ui_splash_frame(uint32_t t)
{
	if (fr.board == NULL)
		return;
	int g = glitch_at(t);
	if (g != GLITCH_NONE && g == fr.glitch)
		return;	// this glitch frame is on the screen already
	// a clean picture under a glitch frame, but the end's tear on into each other
	if (fr.glitch != GLITCH_NONE && (g == GLITCH_NONE || g < GLITCH_END || fr.glitch < GLITCH_END))
		splash_draw();
	if (g == GLITCH_NONE || g < GLITCH_END)
		damage(t);	// (not under the end's tears: they run on from frame to frame)
	fr.glitch = (int8_t)g;
	if (g == GLITCH_NONE)
		return;
	if (g < GLITCH_END) {
		glitch_mid(g);
	} else {
		int k = g - GLITCH_END + 1;
		glitch((uint32_t)g + 1u, 2 * k, gfx_width() / 10 * k / 2 + 2, k / 2);
	}
}

void ui_draw_splash_start(const char *board_name, const char *version, const char *line1, const char *line2)
{
	fr.board = board_name;
	fr.version = version;
	fr.line1 = line1;
	fr.line2 = line2;
	fr.glitch = GLITCH_NONE;
	splash_draw();
}

// Night2 shows the static and the splash in its green (gfx_tint, a palette panel); ui.c puts the colors back after
static void splash_tint(void)
{
	gfx_tint(ui_theme_get() == UI_THEME_NIGHT2 ? ui_col.fg : 0);
}

static void splash_draw(void)
{
	const char *board_name = fr.board, *version = fr.version, *line1 = fr.line1, *line2 = fr.line2;
	int w = gfx_width(), h = gfx_height();
	const ui_layout_t *L = &ui_layout;
	splash_tint();
	memset(&sp, 0, sizeof sp);
	mono = gfx_bpp() == 1;
	gfx_clear(mono ? ui_col.bg : BG);
	// Board and version, small and dim along the top. Too wide (a beta's name on a 128 px display): one space between
	// them, then the version alone
	const font_t *ff = L->tiny;
	char top[48];
	static const char *const seps[] = { "  ", " ", NULL };
	for (int i = 0; i < 3; i++) {
		sbuf_t b;
		sb_init(&b, top, sizeof top);
		if (seps[i] != NULL) {
			sb_str(&b, board_name);
			sb_str(&b, seps[i]);
		}
		sb_str(&b, version);
		if (gfx_text_width(ff, top) <= w - 2)
			break;
	}
	// The owner's lines under it, small (the stub entry's message too: never dropped, the wolf gives way)
	const char *lines[2] = { line1 != NULL ? line1 : "", line2 != NULL ? line2 : "" };
	int n_lines = (lines[0][0] != '\0') + (lines[1][0] != '\0');
	int y = ff->h + 1 + n_lines * ff->h;
	// The plate's height at the bottom sets the room left for the wolf
	int pad = plate_pad(w), plate_y = h - (lx(120) + 2 * pad) - (h >= 200 ? 6 : 1);
	int room = plate_y - y - (h >= 200 ? 4 : 1);
	int s = room / WOLF_N < (w - 4) / WOLF_N ? room / WOLF_N : (w - 4) / WOLF_N;
	int size = s > 0 ? s * WOLF_N : (room >= WOLF_N / 2 && w >= WOLF_N / 2 ? WOLF_N / 2 : 0);
	sp.raster_n = (int16_t)(s >= 3 ? s : 3);
	sp.raster_y = (int16_t)(y % sp.raster_n);
	if (size > 0) {
		int wx = (w - size) / 2, wy = y + (room - size) / 2;
		sp.raster_y = (int16_t)((wy + s - 1) % sp.raster_n);	// the last row of each of the wolf's pixels
		if (!mono)
			disc(w / 2, wy + 27 * size / 64, 31 * size / 64, WOLF_COLOR[W_MOUTH]);	// the red disc behind the head
		draw_wolf(wx, wy, s);
	}
	gfx_text(ff, (w - gfx_text_width(ff, top)) / 2, 0, top, mono ? ui_col.dim : WOLF_COLOR[W_M]);	// in any theme
	for (int i = 0, ly = ff->h + 1; i < 2 && n_lines > 0; i++) {
		if (lines[i][0] == '\0')
			continue;
		gfx_text(ff, (w - gfx_text_width(ff, lines[i])) / 2, ly, lines[i], mono ? ui_col.fg : SHINE);	// 16 chars fit
		ly += ff->h;
	}
	draw_plate(w, plate_y);
	crt(0, h);
}

// TV static: the screen in 2 x 2 grains of four grays (ink and paper on a 1 bpp panel), a new pattern each frame (a
// 32-bit xorshift from the frame's number): cleared to the darkest, then a row of grains at a time as runs of one of
// the other three
void ui_draw_static(uint32_t frame)
{
	color_t gray[4] = { RGB565(0x18, 0x18, 0x18), RGB565(0x58, 0x58, 0x58), RGB565(0x98, 0x98, 0x98),
			    RGB565(0xE0, 0xE0, 0xE0) };
	splash_tint();
	if (gfx_bpp() == 1) {
		gray[0] = gray[1] = ui_col.bg;
		gray[2] = gray[3] = ui_col.fg;
	}
	uint32_t x = 0x9E3779B9u ^ (frame * 0x85EBCA6Bu);
	if (x == 0)
		x = 1u;	// the one state a xorshift never leaves
	int w = gfx_width(), h = gfx_height();
	gfx_clear(gray[0]);
	for (int y = 0; y < h; y += 2) {
		uint32_t bits = 0;
		int left = 0, run = 0, c = -1;
		for (int gx = 0; gx < w; gx += 2) {
			if (left == 0) {
				x ^= x << 13;
				x ^= x >> 17;
				x ^= x << 5;
				bits = x;
				left = 16;
			}
			int g = (int)(bits & 3u);
			bits >>= 2;
			left--;
			if (g != c) {
				if (c > 0)
					gfx_fill(run, y, gx - run, 2, gray[c]);
				run = gx;
				c = g;
			}
		}
		if (c > 0)
			gfx_fill(run, y, w - run, 2, gray[c]);
	}
}

// The damage as it is when the walk's step begins (1..UI_SPLASH_STEPS; the last: as the splash leaves it)
void ui_splash_walk(int step)
{
	if (step >= UI_SPLASH_STEPS)
		damage(UI_SPLASH_MS);
	else
		damage(step > 0 ? (uint32_t)(step - 1) * (UI_SPLASH_MS / UI_SPLASH_STEPS) : 0u);
}

void ui_draw_splash(const char *board_name, const char *version, const char *line1, const char *line2)
{
	ui_draw_splash_start(board_name, version, line1, line2);
	ui_splash_walk(UI_SPLASH_STEPS);
}
