// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The boot splash: an 8-bit red toy poodle facing the viewer, snarling, about to attack, in front of a big blue
// tennis ball, and NATE DOG stenciled in yellow on a steel plate along the bottom, on an old CRT: a dark raster line
// every third row, the corners rounded off. At start-up TV static comes first (ui_draw_static) while the radio plays
// its noise, then the splash for two and three quarter seconds (ui.c: ui_splash_frame): it comes on as an old CRT
// does, a dot, a line, the picture opening from the line; the ball spins behind the poodle; the plate takes its
// bullet holes one at a time from left to right, each chipping the paint down to bare metal, and the T, hit, leaks
// hydraulic fluid down the plate, while the radio plays a zip and a ding (BEEP_BOOT); halfway the picture glitches
// for a moment, and at the end it breaks up. Above the poodle, small: board and version, and the owner's two boot
// text lines when the codeplug has them.
//
// The poodle is an original 64 x 64 picture with its outline, kept as runs of its left half and mirrored, in a teddy
// bear clip: a short round topknot of curls; long ears set at the eyes, hanging past the chin in wavy locks; the face
// in curls, the brows drawn down hard; glaring yellow eyes; the nose's bridge wrinkled back; the teeth bared as a
// dog's are in a snarl (the lip drawn straight up off the gums, highest over the canines, the corners of the mouth
// short; the small upper incisors set close, the slender canines twice their length outside them; the lower arch
// narrower, its canines rising beside the gaps); a shaggy snout and beard of longer hair. Its fur is kept as tones:
// the curls and the locks go on as it is drawn (texture()), so the halves don't look alike. It is drawn at a whole
// scale, or at half size on a display too small for it. The letters are polygons on a unit grid scaled to the width.
// Fifteen colors and the background fill the 16-entry palette of a 4 bpp panel; a 1 bpp panel gets the poodle in ink
// with its mid fur dithered, no ball, and the letters in ink on paper.
#include <string.h>
#include "ui_screens.h"
#include "fmt.h"

#define PIC_N		66	// the picture with its outline
#define PIC_HALF	33	// columns kept: the rest mirror them

// The colors by index: the picture's (clear, outline, the curls from darkest to lightest, the ears' locks, the snout's
// locks, the gums, the nose's shine and the teeth and glints in gray, the eyes in the paint's yellow), then the
// plate's gray, bare metal (also the teeth's shade), the paint and the tennis ball's two blues. The outline is the
// background's color, so the two take one palette entry and the second blue has its own
enum { P_CLEAR, P_K, P_FUR0, P_FUR1, P_FUR2, P_FUR3, P_FUR4, P_FACE_SH, P_FACE, P_TONGUE, P_GRAY, P_PALE, P_PLATE,
	P_METAL, P_PAINT, P_BALL, P_BALL2, P_COLORS };
static const color_t PIC_COLOR[P_COLORS] = { 0, RGB565(10, 12, 18), RGB565(78, 22, 14), RGB565(128, 38, 22),
	RGB565(178, 62, 32), RGB565(214, 98, 52), RGB565(244, 150, 96), RGB565(150, 52, 30), RGB565(196, 84, 50),
	RGB565(236, 112, 128), RGB565(100, 106, 124), RGB565(222, 224, 232), RGB565(52, 56, 72), RGB565(160, 166, 182),
	RGB565(255, 184, 28), RGB565(60, 134, 232), RGB565(30, 76, 160) };
static const color_t BG = RGB565(10, 12, 18);
#define PAINT		PIC_COLOR[P_PAINT]
#define PLATE		PIC_COLOR[P_PLATE]
#define METAL		PIC_COLOR[P_METAL]
#define SHINE		PIC_COLOR[P_PALE]
#define INK		PIC_COLOR[P_K]

// Each row of the left half as runs: color index << 4 | length - 1
static const uint8_t poodle[] = {
	0x0F, 0x0F, 0x00, 0x0F, 0x0F, 0x00, 0x0F, 0x0F, 0x00, 0x0F, 0x0F, 0x00, 0x0F, 0x0F, 0x00, 0x0F,
	0x0F, 0x00, 0x0F, 0x0F, 0x00, 0x0F, 0x0F, 0x00, 0x0F, 0x0E, 0x11, 0x0F, 0x0C, 0x11, 0x41, 0x0F,
	0x08, 0x13, 0x43, 0x0F, 0x04, 0x13, 0x47, 0x0F, 0x01, 0x12, 0x48, 0x52, 0x0E, 0x12, 0x44, 0x52,
	0x42, 0x53, 0x0D, 0x10, 0x46, 0x54, 0x40, 0x54, 0x0C, 0x10, 0x46, 0x5B, 0x0B, 0x10, 0x43, 0x52,
	0x40, 0x5B, 0x0A, 0x10, 0x43, 0x55, 0x32, 0x52, 0x40, 0x53, 0x0A, 0x10, 0x43, 0x54, 0x34, 0x50,
	0x40, 0x34, 0x09, 0x11, 0x42, 0x70, 0x20, 0x52, 0x3C, 0x08, 0x10, 0x20, 0x74, 0x21, 0x50, 0x3D,
	0x07, 0x10, 0x20, 0x80, 0x75, 0x20, 0x3E, 0x06, 0x10, 0x20, 0x70, 0x83, 0x72, 0x20, 0x3E, 0x06,
	0x10, 0x20, 0x84, 0x73, 0x3E, 0x05, 0x10, 0x20, 0x70, 0x83, 0x74, 0x20, 0x37, 0x40, 0x34, 0x04,
	0x10, 0x20, 0x70, 0x84, 0x74, 0x24, 0x10, 0x31, 0x46, 0x04, 0x10, 0x20, 0x70, 0x84, 0x75, 0x20,
	0x40, 0x11, 0xE0, 0x11, 0x20, 0x45, 0x03, 0x10, 0x20, 0x70, 0x84, 0x76, 0x12, 0xB1, 0x13, 0x24,
	0x03, 0x10, 0x20, 0x70, 0x84, 0x76, 0x10, 0xE1, 0x13, 0xE0, 0x10, 0x20, 0x40, 0x52, 0x03, 0x10,
	0x20, 0x85, 0x76, 0x11, 0xE0, 0x13, 0xE1, 0x24, 0x02, 0x10, 0x20, 0x70, 0x85, 0x76, 0x20, 0xB0,
	0xE1, 0x11, 0xE0, 0x50, 0x20, 0x50, 0x13, 0x02, 0x10, 0x20, 0x85, 0x77, 0x20, 0x10, 0xA0, 0x12,
	0x52, 0x11, 0xA2, 0x02, 0x10, 0x20, 0x85, 0x77, 0x21, 0x42, 0x53, 0x10, 0xA1, 0x11, 0x01, 0x10,
	0x20, 0x70, 0x85, 0x77, 0x21, 0x40, 0x71, 0x53, 0x13, 0xA0, 0x01, 0x10, 0x20, 0x70, 0x84, 0x78,
	0x21, 0x70, 0x51, 0x22, 0x51, 0x13, 0x01, 0x10, 0x20, 0x70, 0x84, 0x78, 0x20, 0x70, 0x51, 0x14,
	0x50, 0x82, 0x10, 0x01, 0x10, 0x20, 0x70, 0x84, 0x78, 0x20, 0x70, 0x51, 0x10, 0x92, 0x15, 0x01,
	0x10, 0x20, 0x85, 0x79, 0x80, 0x51, 0x10, 0x98, 0x01, 0x10, 0x20, 0x84, 0x79, 0x82, 0x50, 0x10,
	0xD0, 0xB0, 0x11, 0xB0, 0x90, 0xB0, 0x90, 0xB0, 0x00, 0x10, 0x20, 0x70, 0x84, 0x79, 0x82, 0x11,
	0xD0, 0xB0, 0x11, 0xB0, 0xD0, 0xB0, 0xD0, 0xB0, 0x00, 0x10, 0x20, 0x70, 0x84, 0x79, 0x82, 0x11,
	0xD0, 0xB0, 0x11, 0xB0, 0x13, 0x00, 0x10, 0x20, 0x70, 0x84, 0x79, 0x82, 0x12, 0xB0, 0x10, 0xB0,
	0x14, 0x00, 0x10, 0x20, 0x70, 0x83, 0x7B, 0x81, 0x12, 0xB0, 0x10, 0xB0, 0xD0, 0x10, 0xB0, 0xD0,
	0xB0, 0x00, 0x10, 0x20, 0x70, 0x83, 0x7B, 0x82, 0x11, 0xD0, 0x10, 0xD1, 0x10, 0xD2, 0x00, 0x10,
	0x20, 0x70, 0x83, 0x7B, 0x83, 0x18, 0x00, 0x10, 0x20, 0x70, 0x83, 0x7B, 0x85, 0x16, 0x00, 0x10,
	0x20, 0x70, 0x83, 0x7B, 0x8C, 0x00, 0x10, 0x21, 0x82, 0x7D, 0x8B, 0x01, 0x10, 0x20, 0x82, 0x79,
	0x21, 0x71, 0x8B, 0x01, 0x10, 0x20, 0x70, 0x81, 0x79, 0x21, 0x71, 0x8B, 0x01, 0x10, 0x20, 0x71,
	0x80, 0x79, 0x21, 0x72, 0x8A, 0x01, 0x10, 0x20, 0x7C, 0x21, 0x30, 0x71, 0x8A, 0x01, 0x10, 0x20,
	0x7B, 0x22, 0x30, 0x75, 0x86, 0x01, 0x10, 0x20, 0x7B, 0x22, 0x31, 0x75, 0x82, 0x70, 0x81, 0x01,
	0x10, 0x21, 0x7A, 0x25, 0x74, 0x82, 0x70, 0x81, 0x02, 0x10, 0x20, 0x79, 0x27, 0x74, 0x80, 0x72,
	0x80, 0x02, 0x10, 0x20, 0x70, 0x21, 0x75, 0x29, 0x70, 0x21, 0x71, 0x20, 0x72, 0x02, 0x10, 0x20,
	0x11, 0x20, 0x72, 0x2F, 0x71, 0x20, 0x72, 0x03, 0x10, 0x01, 0x10, 0x20, 0x70, 0x2F, 0x20, 0x70,
	0x22, 0x70, 0x20, 0x06, 0x10, 0x2F, 0x26, 0x70, 0x20, 0x07, 0x10, 0x2F, 0x27, 0x08, 0x11, 0x2F,
	0x25, 0x0A, 0x11, 0x2F, 0x23, 0x0B, 0x10, 0x2F, 0x23, 0x0C, 0x10, 0x2F, 0x22, 0x0D, 0x1F, 0x12,
};

static uint8_t pic_hash(int a, int b)
{
	uint32_t v = ((uint32_t)a * 73856093u ^ (uint32_t)b * 19349663u) & 0xFFFFu;
	return (uint8_t)((v * 2654435761u >> 7) & 0xFFu);
}

// The curls: a bubble about every 4 pixels, on rows of cells staggered by half a cell, each moved by a hash of its
// cell; a pixel of curly fur takes the nearest bubble's shading, a tone lighter on its upper left, a tone darker on
// its lower right and in the gaps between bubbles
static uint8_t curl(int x, int y, uint8_t c)
{
	int best = 1 << 20, bx = 0, by = 0;
	for (int cy = y / 4 - 1; cy <= y / 4 + 1; cy++) {
		int sh = (cy & 1) ? 2 : 0;
		for (int cx = (x - sh + 4) / 4 - 2; cx <= (x - sh + 4) / 4; cx++) {
			uint8_t v = pic_hash(cx + 101, cy + 7);
			int px = cx * 4 + sh + 1 + (v & 1) + ((v >> 1) & 1);
			int py = cy * 4 + 1 + ((v >> 2) & 1) + ((v >> 3) & 1);
			int d = (x - px) * (x - px) + (y - py) * (y - py);
			if (d < best) {
				best = d;
				bx = x - px;
				by = y - py;
			}
		}
	}
	if (best >= 5 || bx + by >= 2)
		return c == P_FUR0 ? P_FUR0 : (uint8_t)(c - 1);
	return bx + by <= -1 ? (uint8_t)(c + 1) : c;
}

// Locks: long hair hanging in locks three pixels wide, each wavering as it falls and changing every 9 rows or so, lit
// along its left edge and dark along its right, its tone from a hash of it; the snout's a tone lighter than the ears'
static uint8_t lock(int x, int y, uint8_t c)
{
	static const uint8_t tones[7] = { P_FUR0, P_FUR1, P_FACE_SH, P_FUR2, P_FACE, P_FUR3, P_FUR4 };
	static const int8_t wave[6] = { 0, 1, 1, 0, -1, -1 };
	int xs = x + wave[(y / 3) % 6] + 6, l = xs / 3, u = xs % 3;
	int seg = (y + (pic_hash(l + 31, 3) & 7)) / 9;
	uint8_t h = pic_hash(l + 57, seg + 11);
	int t = (h & 3) < 3 ? (h & 3) - 1 : 0;
	t += u == 0 ? 1 : u == 2 ? -1 : 0;
	t += c == P_FACE;
	int i = (c == P_FACE ? 4 : 2) + t;
	return tones[i < 0 ? 0 : i > 6 ? 6 : i];
}

// The fur's texture at x, y: curls or locks by the stored tone
static uint8_t texture(int x, int y, uint8_t c)
{
	if (c == P_FACE_SH || c == P_FACE)
		return lock(x, y, c);
	return c >= P_FUR0 && c <= P_FUR3 ? curl(x, y, c) : c;
}

static bool mono;

// A 1 bpp panel: the outline, the dark fur, the ears' locks and the tongue in ink, the mid fur half and half, the
// rest paper
static color_t pic_color(uint8_t c, int x, int y)
{
	if (!mono)
		return PIC_COLOR[c];
	bool ink = c == P_K || c == P_FUR0 || c == P_FUR1 || c == P_FACE_SH || c == P_TONGUE || c == P_GRAY ||
		   (c == P_FUR2 && ((x + y) & 1));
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

// The integer square root of v (0 or more), rounded down: a bit of the root at a time
static int isqrt(int v)
{
	uint32_t n = (uint32_t)v, r = 0, bit = 1u << 30;
	while (bit > n)
		bit >>= 2;
	while (bit != 0) {
		if (n >= r + bit) {
			n -= r + bit;
			r = (r >> 1) + bit;
		} else {
			r >>= 1;
		}
		bit >>= 2;
	}
	return (int)r;
}

static void disc(int cx, int cy, int r, color_t c)
{
	for (int dy = -r; dy <= r; dy++) {
		int dx = isqrt(r * r - dy * dy);
		gfx_hline(cx - dx, cy + dy, 2 * dx + 1, c);
	}
}

// Where the picture and the ball are, for the frames that redraw some of them (splash_draw sets it), and the rows the
// turn-on's squashed frames take from the picture
static struct {
	int16_t px, py, ps;	// the picture's top left and its scale (0: half size)
	int16_t bx, by, br, bf;	// the ball's center and radius, and how far its fuzz reaches either side of the rim
	int16_t top, end;	// the ball's rows: from under the text to the plate's top
	bool filter;		// draw only the rows in need
	uint8_t need[(GFX_MAX_ROWS + 7u) / 8u];
} pv;

static bool row_wanted(int y)
{
	return !pv.filter || (y >= 0 && y < (int)GFX_MAX_ROWS && (pv.need[y >> 3] & (1u << (y & 7))) != 0);
}

// The poodle at x0, y0, s pixels a pixel (0: half size, every other pixel)
static void draw_poodle(int x0, int y0, int s)
{
	const uint8_t *p = poodle;
	uint8_t row[PIC_HALF];
	int step = s > 0 ? 1 : 2, ps = s > 0 ? s : 1;
	for (int y = 0; y < PIC_N; y++) {
		for (int x = 0; x < PIC_HALF;) {
			uint8_t b = *p++;
			for (int n = (b & 15) + 1; n > 0 && x < PIC_HALF; n--)
				row[x++] = (uint8_t)(b >> 4);
		}
		if (y % step != 0)
			continue;
		int py = y0 + y / step * ps, run_x = 0;
		bool wanted = false;
		for (int i = 0; i < ps; i++)
			wanted = wanted || row_wanted(py + i);
		if (!wanted)
			continue;
		color_t run_c = 0;
		bool run_on = false;
		for (int x = 0; x <= PIC_N; x += step) {
			bool on = false;
			color_t c = 0;
			if (x < PIC_N) {
				uint8_t k = row[x < PIC_HALF ? x : PIC_N - 1 - x];
				on = k != P_CLEAR;
				if (on)
					c = pic_color(mono ? k : texture(x, y, k), x, y);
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
	int16_t plate_y, plate_h;	// the plate's top and height
	int16_t raster_y, raster_n;	// a raster line every raster_n rows, the first at raster_y (with the poodle's pixels)
	uint8_t holes;		// bullet holes drawn so far
	uint32_t leak_t;	// the time the leak drawn is for
	bool shown;		// the plate is on the screen
} sp;
// The splash's strings, to draw it again after a glitch, and the glitch on the screen (ui_splash_frame)
static struct {
	const char *board, *version, *line1, *line2;
	int8_t glitch;		// the glitch frame drawn last (GLITCH_NONE: the picture is clean)
	int8_t on;		// the turn-on's frame drawn last (ON_DONE: the picture is whole)
	uint8_t turn;		// the ball's turn drawn last
	uint32_t t;		// the time the frame drawn is for
} fr;

// The tennis ball behind the head (pv.bx, pv.by, radius pv.br), turned for the time drawn (fr.t): a blue felt ball, as
// a dog's toy can be, lit from the upper left and a little in front. The felt's color is sixteenths of shade, from the
// light blue to the dark one (8) to the background (16), in an ordered 4 x 4 dither: the light (Lambert), a mottle
// and fibers. Its rim is hairy, the felt reaching out a hash's length in each direction around it. The seam is a white
// band along the curve where the felt's two pieces meet, narrower toward the rim, its edges ragged, darker and
// dithered in the shade. The ball spins about its upright axis, leaned toward the viewer, a turn each BALL_TURN_MS;
// the seam, the mottle, the fibers and the hair all turn with it.
#define BALL_SEAM_N	128
#define BALL_TURN_MS	1800u
#define BALL_LEAN	14	// the axis's lean toward the viewer, 256ths of a turn
static const uint8_t bayer4[16] = { 0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5 };
// The seam on the unit sphere, x right, y up, z toward the viewer, in 127ths: the curve x = a cos t + b cos 3t,
// y = a sin t - b sin 3t, z = 2 sqrt(ab) sin 2t (a = 0.73, b = 0.27; the sum of their squares is 1) at
// t = 2 pi i / 128, turned 1.4 radians about x, then 0.3 about y, then -0.5 about z
static const int8_t seam_curve[BALL_SEAM_N][3] = {
	{ 106, -58, -38 }, { 101, -68, -36 }, { 95, -77, -34 }, { 88, -85, -32 }, { 81, -93, -29 }, { 74, -100, -26 },
	{ 66, -106, -22 }, { 58, -112, -18 }, { 50, -116, -13 }, { 42, -120, -7 }, { 34, -122, -1 }, { 27, -124, 6 },
	{ 20, -125, 13 }, { 14, -125, 21 }, { 9, -123, 28 }, { 4, -122, 37 }, { 0, -119, 45 }, { -3, -115, 53 },
	{ -5, -111, 62 }, { -6, -106, 70 }, { -6, -100, 78 }, { -5, -94, 85 }, { -3, -87, 93 }, { -1, -80, 99 },
	{ 2, -72, 105 }, { 6, -63, 110 }, { 11, -55, 114 }, { 16, -46, 117 }, { 21, -37, 120 }, { 26, -27, 121 },
	{ 32, -18, 122 }, { 38, -8, 121 }, { 43, 1, 120 }, { 48, 11, 117 }, { 52, 20, 114 }, { 56, 30, 110 },
	{ 60, 39, 105 }, { 62, 48, 100 }, { 64, 57, 94 }, { 64, 65, 88 }, { 64, 74, 81 }, { 63, 81, 74 },
	{ 61, 89, 68 }, { 58, 95, 61 }, { 53, 101, 55 }, { 48, 107, 48 }, { 42, 112, 43 }, { 35, 116, 37 },
	{ 28, 120, 33 }, { 19, 122, 29 }, { 10, 124, 25 }, { 1, 125, 23 }, { -8, 125, 21 }, { -18, 124, 19 },
	{ -28, 122, 19 }, { -38, 120, 19 }, { -47, 116, 20 }, { -57, 112, 21 }, { -66, 106, 23 }, { -74, 100, 25 },
	{ -82, 93, 27 }, { -89, 85, 30 }, { -96, 77, 33 }, { -101, 68, 35 }, { -106, 58, 38 }, { -111, 48, 40 },
	{ -114, 38, 41 }, { -117, 27, 43 }, { -118, 16, 43 }, { -119, 6, 43 }, { -120, -5, 42 }, { -119, -16, 41 },
	{ -118, -26, 39 }, { -117, -35, 35 }, { -115, -44, 31 }, { -112, -53, 27 }, { -110, -61, 21 }, { -107, -67, 15 },
	{ -104, -73, 7 }, { -100, -78, 0 }, { -97, -82, -8 }, { -93, -84, -17 }, { -90, -86, -26 }, { -87, -86, -35 },
	{ -83, -85, -44 }, { -80, -83, -53 }, { -77, -80, -62 }, { -74, -75, -71 }, { -71, -70, -79 }, { -68, -64, -87 },
	{ -64, -57, -94 }, { -61, -49, -100 }, { -58, -40, -106 }, { -54, -31, -111 }, { -51, -21, -114 }, { -47, -11, -117 },
	{ -43, -1, -120 }, { -38, 9, -121 }, { -33, 19, -121 }, { -28, 28, -121 }, { -23, 38, -119 }, { -17, 46, -117 },
	{ -10, 54, -114 }, { -3, 62, -111 }, { 4, 68, -107 }, { 12, 74, -103 }, { 20, 78, -98 }, { 28, 82, -93 },
	{ 36, 84, -88 }, { 44, 85, -84 }, { 53, 85, -79 }, { 61, 83, -74 }, { 69, 81, -69 }, { 77, 77, -65 },
	{ 84, 73, -61 }, { 91, 67, -58 }, { 98, 60, -55 }, { 103, 53, -52 }, { 108, 44, -49 }, { 112, 35, -47 },
	{ 116, 26, -46 }, { 118, 16, -44 }, { 119, 5, -43 }, { 120, -6, -42 }, { 119, -16, -41 }, { 117, -27, -41 },
	{ 115, -38, -40 }, { 111, -48, -39 },
};
// sin of a quarter turn in 64 steps, x 16384
static const int16_t quarter_sin[65] = {
	0, 402, 804, 1205, 1606, 2006, 2404, 2801, 3196, 3590, 3981, 4370, 4756, 5139, 5520, 5897, 6270, 6639, 7005,
	7366, 7723, 8076, 8423, 8765, 9102, 9434, 9760, 10080, 10394, 10702, 11003, 11297, 11585, 11866, 12140, 12406,
	12665, 12916, 13160, 13395, 13623, 13842, 14053, 14256, 14449, 14635, 14811, 14978, 15137, 15286, 15426,
	15557, 15679, 15791, 15893, 15986, 16069, 16143, 16207, 16261, 16305, 16340, 16364, 16379, 16384

};
static uint16_t pic_row_at[PIC_N];	// where each of the picture's rows starts in poodle[]
static int16_t clear_iv[PIC_HALF + 3][2];	// the stretches of a screen row the picture leaves clear, left to right
static int clear_row = -1, clear_n;	// the picture's row they are for (-1 none, PIC_N a row outside it)
static uint8_t row_run_c[PIC_HALF + 1], row_run_k[PIC_HALF];	// a row's runs: their first columns, colors
static uint8_t pic_lc[PIC_N];		// each row's first covered column (PIC_HALF: none)
static uint8_t pic_holes[(PIC_N + 7) / 8];	// the rows with clear runs past it

// The picture's rows: where each starts in poodle[], its first covered column and whether clear runs follow it
static void pic_rows(void)
{
	if (pic_row_at[PIC_N - 1] != 0)
		return;
	const uint8_t *p = poodle;
	for (int r = 0; r < PIC_N; r++) {
		pic_row_at[r] = (uint16_t)(p - poodle);
		pic_lc[r] = PIC_HALF;
		for (int c = 0; c < PIC_HALF; p++) {
			if ((*p >> 4) != P_CLEAR && pic_lc[r] == PIC_HALF)
				pic_lc[r] = (uint8_t)c;
			else if ((*p >> 4) == P_CLEAR && pic_lc[r] != PIC_HALF)
				pic_holes[r >> 3] |= (uint8_t)(1u << (r & 7));
			c += (*p & 15) + 1;
		}
	}
}

// Whether the picture covers the screen's pixel x, y (its outline too)
static bool pic_covers(int x, int y)
{
	int step = pv.ps > 0 ? 1 : 2, ps = pv.ps > 0 ? pv.ps : 1;
	if (x < pv.px || y < pv.py)
		return false;
	int cx = (x - pv.px) / ps * step, cy = (y - pv.py) / ps * step;
	if (cx >= PIC_N || cy >= PIC_N)
		return false;
	if (cx >= PIC_HALF)
		cx = PIC_N - 1 - cx;
	if (cx < pic_lc[cy])
		return false;
	if ((pic_holes[cy >> 3] & (1u << (cy & 7))) == 0)
		return true;
	const uint8_t *p = poodle + pic_row_at[cy];
	for (int c = 0;; p++) {
		c += (*p & 15) + 1;
		if (cx < c)
			return (*p >> 4) != P_CLEAR;
	}
}

// sin of a, 256ths of a turn, x 16384
static int sin256(int a)
{
	a &= 255;
	int v = quarter_sin[(a & 64) ? 64 - (a & 63) : (a & 63)];
	return (a & 128) ? -v : v;
}

static int ball_turn(uint32_t t)
{
	return (int)(t * 256u / BALL_TURN_MS & 255u);
}

// The picture's columns c0..c1 on the screen, x0..x1 (none: x0 > x1)
static void pic_cols(int c0, int c1, int *x0, int *x1)
{
	if (pv.ps > 0) {
		*x0 = pv.px + c0 * pv.ps;
		*x1 = pv.px + (c1 + 1) * pv.ps - 1;
	} else {		// half size: the even columns
		*x0 = pv.px + (c0 + 1) / 2;
		*x1 = pv.px + c1 / 2;
	}
}

static void clear_add(int x0, int x1)
{
	if (x0 <= x1) {
		clear_iv[clear_n][0] = (int16_t)x0;
		clear_iv[clear_n][1] = (int16_t)x1;
		clear_n++;
	}
}

// The stretches of screen row y the picture leaves clear (clear_iv, clear_n): either side of it and its clear runs,
// the left half's, then the right half's (the left's mirrored, last first)
static int row_clear(int y)
{
	int step = pv.ps > 0 ? 1 : 2, ps = pv.ps > 0 ? pv.ps : 1, h = PIC_N / step * ps;
	int cy = y < pv.py || y >= pv.py + h ? PIC_N : (y - pv.py) / ps * step;
	if (cy == clear_row)
		return clear_n;
	clear_row = cy;
	clear_n = 0;
	if (cy == PIC_N) {
		clear_add(-32768, 32767);
		return clear_n;
	}
	pic_rows();
	int n = 0, from = -32768, x0, x1;
	const uint8_t *p = poodle + pic_row_at[cy];
	row_run_c[0] = 0;
	while (row_run_c[n] < PIC_HALF) {
		row_run_k[n] = (uint8_t)(*p >> 4);
		row_run_c[n + 1] = (uint8_t)(row_run_c[n] + (*p & 15) + 1);
		p++;
		n++;
	}
	for (int i = 0; i < 2 * n; i++) {	// the covered runs, left to right, and the clear between them
		int j = i < n ? i : 2 * n - 1 - i, c0 = row_run_c[j], c1 = row_run_c[j + 1] - 1;
		if (row_run_k[j] == P_CLEAR)
			continue;
		if (i >= n) {
			int t = c0;
			c0 = PIC_N - 1 - c1;
			c1 = PIC_N - 1 - t;
		}
		pic_cols(c0, c1, &x0, &x1);
		if (x0 > x1)
			continue;
		clear_add(from, x0 - 1);
		from = x1 + 1;
	}
	clear_add(from, 32767);
	return clear_n;
}

// The light at dx, dy from the ball's center (y down), 1024ths: (-0.55, 0.62, 0.56) on the surface's normal
static int ball_light(int dx, int dy)
{
	int r = pv.br, r2 = r * r, d2 = dx * dx + dy * dy;
	return (-563 * dx - 635 * dy + 573 * (d2 < r2 ? isqrt(r2 - d2) : 0)) / r;
}

// The ball's turn as a matrix from the view to the felt (x right, y up, z toward the viewer; 16384ths): the spin
// undone, so the felt's mottle, fibers and hair turn with the seam
static int bm[3][3];

static void ball_matrix(void)
{
	int th = ball_turn(fr.t), ct = sin256(th + 64), st = sin256(th), cl = sin256(BALL_LEAN + 64), sl = sin256(BALL_LEAN);
	for (int j = 0; j < 3; j++) {	// each axis: the lean taken back, the turn undone, leaned again
		int vx = j == 0 ? 16384 : 0, vy = j == 1 ? 16384 : 0, vz = j == 2 ? 16384 : 0;
		int b = (vy * cl + vz * sl) / 16384, d = (vz * cl - vy * sl) / 16384;
		int d2 = (vx * st + d * ct) / 16384;
		bm[0][j] = (vx * ct - d * st) / 16384;
		bm[1][j] = (b * cl - d2 * sl) / 16384;
		bm[2][j] = (b * sl + d2 * cl) / 16384;
	}
}

// The felt along a row: what stays the same on it, and the last pixel's height
static struct {
	int y, rr, inv, lit_y;	// rr: r^2 - dy^2; inv: 2^20 / r; lit_y: the light's part from dy
	int b[3];		// the felt's point from dy, 16384ths of a pixel
	int z;			// the root of rr - dx^2, the surface's height over the rim's plane
} fw;

static void felt_row(int y)
{
	int dy = y - pv.by;
	fw.y = y;
	fw.rr = pv.br * pv.br - dy * dy;
	fw.inv = (1 << 20) / pv.br;
	fw.lit_y = -635 * dy;
	for (int i = 0; i < 3; i++)
		fw.b[i] = -dy * bm[i][1];
	fw.z = 0;
}

// A triangle wave of u, period 64: -16..16
static int tri64(int u)
{
	int v = (u & 63) - 32;
	return (v < 0 ? -v : v) - 16;
}

// The felt's color at x on the row felt_row took: the light (none in its brightest, 14 on the far rim), a mottle of
// three triangle waves across the felt (-4..4) and fibers, both at the felt's own point so they turn with it
static color_t felt(int x)
{
	int dx = x - pv.bx, v = fw.rr - dx * dx;
	if (v < 0)
		v = 0;
	while (fw.z * fw.z > v)
		fw.z--;
	while ((fw.z + 1) * (fw.z + 1) <= v)
		fw.z++;
	int lv = (1300 - ((-563 * dx + fw.lit_y + 573 * fw.z) * fw.inv >> 20)) * 410 >> 16;
	int bx = (fw.b[0] + dx * bm[0][0] + fw.z * bm[0][2]) >> 14, by = (fw.b[1] + dx * bm[1][0] + fw.z * bm[1][2]) >> 14;
	int bz = (fw.b[2] + dx * bm[2][0] + fw.z * bm[2][2]) >> 14;
	lv += (tri64(3 * bx + 2 * by) + tri64(3 * by - 2 * bz + 21) + tri64(3 * bz + 2 * bx + 43)) / 16;
	int h = pic_hash(bx + 977 * bz, by);
	lv += h < 14 ? 4 : h < 24 ? -4 : 0;	// fibers
	lv = lv < 0 ? 0 : lv > 15 ? 15 : lv;
	int b = bayer4[(fw.y & 3) * 4 + (x & 3)];
	if (lv <= 8)
		return b < 2 * lv ? PIC_COLOR[P_BALL2] : PIC_COLOR[P_BALL];
	return b < 2 * (lv - 8) ? BG : PIC_COLOR[P_BALL2];
}

// Whether the felt covers dx, dy from the ball's center: inside the fuzz, or within the reach of the hair in that
// direction, a hash of the felt's point on the rim there (on a diamond about the center, two pixels to a cell), so
// the hair turns with the ball
static bool ball_on(int dx, int dy)
{
	int fz = pv.bf, d2 = dx * dx + dy * dy, in = pv.br - fz;
	if (d2 <= in * in)
		return true;
	int ax = dx < 0 ? -dx : dx, ay = dy < 0 ? -dy : dy, s = ax + ay, vx = dx * pv.br / s, vy = -dy * pv.br / s;
	int bx = (vx * bm[0][0] + vy * bm[0][1]) >> 15, by = (vx * bm[1][0] + vy * bm[1][1]) >> 15;
	int bz = (vx * bm[2][0] + vy * bm[2][1]) >> 15;
	int e = in + pic_hash(bx + 1301 + 977 * bz, by + 59) % (2 * fz + 1);
	return d2 <= e * e;
}

// A row of the ball: under the text, above the plate; in a frame of its spin (ring) not a raster line either
static bool ball_row(int y, bool ring)
{
	return y >= pv.top && y < pv.end && row_wanted(y) &&
	       (!ring || ((y - sp.raster_y) % sp.raster_n + sp.raster_n) % sp.raster_n != 0);
}

// The felt, all of it, or for a frame of the spin (ring) only where the picture leaves it to be seen
static void ball_felt(bool ring)
{
	int out = pv.br + pv.bf;
	for (int dy = -out; dy <= out; dy++) {
		int y = pv.by + dy, span = isqrt(out * out - dy * dy), n = ring ? row_clear(y) : 1;
		if (!ball_row(y, ring))
			continue;
		felt_row(y);
		for (int i = 0; i < n; i++) {
			int x0 = ring && clear_iv[i][0] > pv.bx - span ? clear_iv[i][0] : pv.bx - span;
			int x1 = ring && clear_iv[i][1] < pv.bx + span ? clear_iv[i][1] : pv.bx + span, run_x = 0;
			color_t run_c = 0;
			bool run_on = false;
			for (int x = x0; x <= x1 + 1; x++) {
				// in a frame of the spin the hair that turned away leaves the background behind
				bool in = x <= x1, on = in && (ball_on(x - pv.bx, dy) || ring);
				color_t c = !on ? 0 : ring && !ball_on(x - pv.bx, dy) ? BG : felt(x);
				if (run_on && (!on || c != run_c)) {
					gfx_hline(run_x, y, x - run_x, run_c);
					run_on = false;
				}
				if (on && !run_on) {
					run_on = true;
					run_x = x;
					run_c = c;
				}
			}
		}
	}
}

// A disc of the seam at sx, sy, half width w (sixteenths of a pixel): its pixels within w less a hash's ragged part
// (up to a pixel and an eighth), inside the rim; ring: only where the picture leaves it to be seen
static void seam_disc(int sx, int sy, int w, bool ring)
{
	int r1 = pv.br - 1, solid = w > 18 ? (w - 18) * (w - 18) : 0;
	int lv = (450 - ball_light(sx / 16 - pv.bx, sy / 16 - pv.by)) / 99;	// the light at its center
	color_t c = lv <= 4 ? SHINE : lv <= 9 ? METAL : PIC_COLOR[P_GRAY];
	int dark = lv > 10 ? 2 * (lv - 10) : 0;	// sixteenths of the background dithered in
	if (ring)
		pic_rows();
	for (int y = (sy - w) >> 4; y <= (sy + w) >> 4; y++) {
		int ey = y * 16 + 8 - sy, dy = y - pv.by;
		if (ey * ey > w * w || !ball_row(y, ring))
			continue;
		int reach = isqrt(w * w - ey * ey);
		for (int x = (sx - reach) >> 4; x <= (sx + reach) >> 4; x++) {
			int ex = x * 16 + 8 - sx, e2 = ex * ex + ey * ey, dx = x - pv.bx;
			if (e2 > solid) {
				int in = w - (pic_hash(x + 3, y + 11) & 3) * 6;
				if (e2 > in * in)
					continue;
			}
			if (dx * dx + dy * dy > r1 * r1 || (ring && pic_covers(x, y)))
				continue;
			gfx_pixel(x, y, bayer4[(y & 3) * 4 + (x & 3)] < dark ? BG : c);
		}
	}
}

// The seam turned for fr.t: discs two thirds of a half width apart along the curve's front half
static void ball_seam(bool ring)
{
	int r = pv.br, th = ball_turn(fr.t);
	int ct = sin256(th + 64), st = sin256(th), cl = sin256(BALL_LEAN + 64), sl = sin256(BALL_LEAN);
	int px = 0, py = 0, pz = 0, pw = 0;
	bool on = false;
	for (int i = 0; i <= BALL_SEAM_N; i++) {
		const int8_t *q = seam_curve[i % BALL_SEAM_N];
		// the axis leaned back upright, the turn about it, leaned forward again
		int y1 = (q[1] * cl + q[2] * sl) / 16384, z1 = (q[2] * cl - q[1] * sl) / 16384;
		int x2 = (q[0] * ct + z1 * st) / 16384, z2 = (z1 * ct - q[0] * st) / 16384;
		int y3 = (y1 * cl - z2 * sl) / 16384, z3 = (y1 * sl + z2 * cl) / 16384;
		int qx = pv.bx * 16 + x2 * r * 16 / 127, qy = pv.by * 16 - y3 * r * 16 / 127;
		int qw = r * (5715 + 55 * z3) * 16 / 254000;	// the half width, r (0.45 + 0.55 z) / 20
		if (i > 0 && pz > 2 && z3 > 2) {
			int ddx = qx - px, ddy = qy - py, len = ddx < 0 ? -ddx : ddx, step = (pw < qw ? pw : qw) * 2 / 3;
			len = len > (ddy < 0 ? -ddy : ddy) ? len : (ddy < 0 ? -ddy : ddy);
			int n = len / (step > 8 ? step : 8) + 1;
			for (int k = on ? 1 : 0; k <= n; k++)	// a run of the front half: its first disc once
				seam_disc(px + ddx * k / n, py + ddy * k / n, pw + (qw - pw) * k / n, ring);
			on = true;
		} else {
			on = false;
		}
		px = qx;
		py = qy;
		pz = z3;
		pw = qw;
	}
}

static void draw_ball(bool ring)
{
	ball_matrix();
	ball_felt(ring);
	ball_seam(ring);
	fr.turn = (uint8_t)ball_turn(fr.t);
}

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
		gfx_hline(inset + 1, y + 1, w - 2 * inset - 2, PIC_COLOR[P_GRAY]);
		if (pad >= 6) {		// rivets
			static const int8_t at[4][2] = { { 0, 0 }, { 1, 0 }, { 0, 1 }, { 1, 1 } };
			for (int i = 0; i < 4; i++) {
				int rx = at[i][0] ? w - inset - 5 : inset + 4, ry = at[i][1] ? y + ph - 5 : y + 4;
				gfx_fill(rx - 1, ry - 1, 3, 3, PIC_COLOR[P_GRAY]);
				gfx_pixel(rx - 1, ry - 1, METAL);
			}
		}
	}
	sp.plate_y = (int16_t)y;
	sp.plate_h = (int16_t)ph;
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
#define HOLE_T		2	// the T's, the third shot: the one that leaks (draw_leak)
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

// Where hole n is in its letter: clear of the letter's edges (sixteenths of its box across and down). The T's is on
// its crossbar, so the leak has the plate's height to run down
static void hole_at(unsigned n, int *cx, int *cy)
{
	unsigned l = hole_letter(n), ax = 4 + hole_rand(n, 2) % 9u, ay = 4 + hole_rand(n, 3) % 9u;
	if (n == HOLE_T) {
		ax = 3 + hole_rand(n, 2) % 11u;
		ay = 2 + hole_rand(n, 3) % 2u;
	}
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

// The T is a tee in a hydraulic line. Hit, it leaks red fluid: for a moment it squirts out of the hole in streaks,
// leaving drops on the plate round it; then it wells in the hole and runs down the plate in a stream that wanders a
// little, a fat bead at its front, light moving down it as it flows; once the front is down, more beads run down the
// wet path. Two thin drips leave the hole's rim later, slower, and stop part of the way down, each with a bead
// hanging at its end. At the plate's bottom lip the fluid wets the edge, and under it a drop grows, lets go and falls
// to the bottom of the screen, where a puddle takes drop after drop and spreads.
//
// What moves on the plate is kept between the T's neighbors: every frame the plate there is drawn again (the plate,
// the T, the holes that reach it), then the leak as it is at that time, so nothing of an earlier frame is left. Under
// the plate the drop and the puddle are over bare background, cleared each frame. So the leak at a time is the same
// drawn at once as drawn frame after frame up to it
#define FLUID		PIC_COLOR[P_FUR2]
#define FLUID_DARK	PIC_COLOR[P_FUR0]
#define FLUID_LITE	PIC_COLOR[P_TONGUE]
#define LEAK_RUN	220	// how fast the front runs down, tenths of a unit a second
#define LEAK_BEAD	300	// ... the beads after it, on the wet path
#define LEAK_BEAD_MS	420u	// a bead leaves the hole this often
#define LEAK_DRIP	110	// ... the two thin drips
#define LEAK_PUDDLE	34	// how far the puddle under the plate spreads each way, tenths of a unit
#define LEAK_DROP_MS	480u	// a drop grows and falls in this time
#define LEAK_BURST_MS	200u	// the squirt at the shot lasts this long

// lx, but not under least
static int lk(int tenths, int least)
{
	int v = lx(tenths);
	return v > least ? v : least;
}

// The columns what moves of the leak stays in (draw_leak sets them): between the T's neighbors, a bead's half clear
static int16_t leak_lo, leak_hi;

// The left column of the run `what`, w wide and from column x, j rows down: it wanders a step left, none or right
// every few rows, never far
static int leak_col(int x, int w, unsigned what, int j)
{
	int seg = lk(14, 3), off = 0;
	for (int i = 1; i <= j / seg; i++) {
		off += (int)(hole_rand(HOLE_T, what + (unsigned)i) % 3u) - 1;
		off = off < -w - 1 ? -w - 1 : off > w + 1 ? w + 1 : off;
	}
	x += off;
	return x < leak_lo ? leak_lo : x + w > leak_hi ? leak_hi - w : x;
}

// A bead of fluid d pixels across about x, y: lit on its upper left, dark along its lower right
static void leak_bead(int x, int y, int d)
{
	if (mono) {
		disc_d(x, y, d, 0, ui_col.fg);
		return;
	}
	for (int j = 0; j < d; j++) {
		int yy = 2 * j + 1 - d, i = 0;
		while ((2 * i + 1 - d) * (2 * i + 1 - d) + yy * yy > d * d)
			i++;
		int xa = x - d / 2 + i, n = d - 2 * i, ya = y - d / 2 + j;
		gfx_hline(xa, ya, n, FLUID);
		if (j > 0 && n > 1)
			gfx_pixel(xa + n - 1, ya, FLUID_DARK);
		if (j == d - 1 && n > 2)
			gfx_hline(xa + 1, ya, n - 1, FLUID_DARK);
	}
	if (d >= 4) {
		gfx_pixel(x - d / 2, y - d / 2 + 1, FLUID_LITE);
		gfx_pixel(x - d / 2 + 1, y - d / 2 + 1, SHINE);
	} else if (d == 3) {
		gfx_pixel(x - 1, y - 1, FLUID_LITE);
	}
}

// A run of fluid w wide from x, y0 down len rows along the path `what`; lit pixels move down it with flow (pixels).
// Returns its left column at its last row
static int leak_run(int x, int y0, int len, int w, unsigned what, unsigned flow)
{
	int xl = x;
	for (int j = 0; j <= len; j++) {
		xl = leak_col(x, w, what, j);
		gfx_fill(xl, y0 + j, w, 1, mono ? ui_col.fg : FLUID);
		if (mono)
			continue;
		if (w >= 2)
			gfx_pixel(xl + w - 1, y0 + j, FLUID_DARK);
		if (((unsigned)j + 7u - flow % 7u) % 7u < 2u)
			gfx_pixel(xl, y0 + j, FLUID_LITE);
	}
	return xl;
}

static bool raster_row(int y)
{
	return !mono && ((y - sp.raster_y) % sp.raster_n + sp.raster_n) % sp.raster_n == 0;
}

// The leak as it is u ms after the shot
static void draw_leak(uint32_t u)
{
	unsigned lt = hole_letter(HOLE_T);
	int cx, cy, d = hole_d(), w = lk(12, 2), h = gfx_height();
	int lip = sp.plate_y + sp.plate_h - 2;	// the plate's last row above its edge
	color_t body = mono ? ui_col.fg : FLUID, dark = mono ? ui_col.fg : FLUID_DARK;
	color_t plate = mono ? ui_col.bg : PLATE;
	hole_at(HOLE_T, &cx, &cy);
	// the plate between the T's neighbors, from the hole down, as it was before the last frame's leak
	int x0 = sp.box[lt][0] - lx(GAP), x1 = sp.box[lt][0] + sp.box[lt][1] + lx(GAP), fd = lk(23, 4);
	leak_lo = (int16_t)(x0 + fd / 2);
	leak_hi = (int16_t)(x1 - fd / 2);
	gfx_fill(x0, cy - d, x1 - x0, lip - cy + d + 1, plate);
	glyph(name[lt], sp.box[lt][0], sp.y0, mono ? ui_col.fg : PAINT, plate);
	for (unsigned n = HOLE_T - 1; n <= HOLE_T + 1 && n < sp.holes; n++)
		draw_hole(n);
	// the burst: for a moment the fluid squirts out of the hole in streaks, to the sides and down
	if (u < LEAK_BURST_MS) {
		int near = d / 2 + 1, far = near + 1 + (int)(u * (uint32_t)lk(40, 4) / LEAK_BURST_MS);
		for (unsigned i = 0; i < 7; i++) {
			const int8_t *a = dir12[i];
			int reach = far - (int)(hole_rand(HOLE_T, 50 + i) % 3u), x = cx + reach * a[0] / 100;
			x = x < x0 ? x0 : x >= x1 ? x1 - 1 : x;
			if (reach <= near)
				continue;
			line(cx + near * a[0] / 100, cy + near * a[1] / 100, x, cy + reach * a[1] / 100, body);
			gfx_pixel(x, cy + reach * a[1] / 100, mono ? body : FLUID_LITE);
		}
	}
	// the spray: the drops it leaves on the plate
	for (unsigned i = 0; i < 10; i++) {
		uint32_t v = hole_rand(HOLE_T, 60 + i);
		const int8_t *a = dir12[v % 7u];
		int far = d + (int)((v >> 8) % (unsigned)(2 * d));
		int x = cx + far * a[0] / 100, y = cy + far * a[1] / 100 + (int)((v >> 16) & 3u);
		if (y >= lip)
			continue;
		gfx_pixel(x, y, body);
		if (v & 0x100000u)
			gfx_pixel(x, y + 1, dark);
	}
	// the fluid welling in the hole's lower half
	if (!mono)
		disc_d(cx, cy, d, d / 2, dark);
	// the two thin drips from the hole's rim, each stopping where its hash says
	for (unsigned k = 0; k < 2; k++) {
		uint32_t v = hole_rand(HOLE_T, 70 + k), from = 160u + 260u * k + v % 120u;
		if (u < from)
			continue;
		int len = lk(30, 3) + (int)((v >> 8) % (unsigned)lk(40, 3));
		int run = (int)((u - from) * (uint32_t)lk(LEAK_DRIP, 1) / 1000u);
		int bd = lk(12, 2), x = k ? cx + d / 2 - 1 : cx - d / 2, y = cy + 1;
		if (run > len)
			run = len;
		if (y + run > lip - bd)
			run = lip - bd - y;
		leak_bead(leak_run(x, y, run, 1, 100 + 20 * k, 0), y + run, bd);
	}
	// the stream, from the hole's middle: its front a fat bead until that touches the lip, then beads down the wet
	// path
	int ys = cy + d / 2 - 1, way = lip - ys, front = way - (fd - 1 - fd / 2);
	int run = (int)(u * (uint32_t)lk(LEAK_RUN, 1) / 1000u);
	bool down = run >= front;
	int xs = cx - w / 2 - (d % 2 == 0), xe = leak_run(xs, ys, down ? way : run, w, 80, (unsigned)run);
	if (!down) {
		leak_bead(xe + w / 2, ys + run, fd);
		return;
	}
	uint32_t ul = u - (uint32_t)front * 1000u / (uint32_t)lk(LEAK_RUN, 1);	// since the front got to the lip
	for (uint32_t k = ul / LEAK_BEAD_MS, i = 0; i < 2 && k >= i; i++) {
		int at = (int)((ul - (k - i) * LEAK_BEAD_MS) * (uint32_t)lk(LEAK_BEAD, 1) / 1000u), bd = lk(19, 3);
		if (at < way - bd / 2)
			leak_bead(leak_col(xs, w, 80, at) + w / 2, ys + at, bd);
	}
	// at the lip: a wet patch on the lowest row the raster leaves, the plate's edge under it wet too
	int row = lip, yb = lip + 1, room = h - yb - 1, wet = lk(8, 1), xd = xe + (w - 2) / 2;
	while (raster_row(row))
		row--;
	gfx_fill(xe - wet, row, w + 2 * wet, 1, body);
	gfx_fill(xe - wet + 1, yb, w + 2 * wet - 2, 1, dark);
	if (!mono) {
		gfx_pixel(xe + w + wet - 1, row, dark);
		gfx_pixel(xe - wet + 1, row, FLUID_LITE);
	}
	// under it a drop grows, lets go and falls to the bottom of the screen, where a puddle takes it and spreads
	if (room < 3)
		return;
	int floor = h - 1, pmax = lk(LEAK_PUDDLE, 3);
	while (raster_row(floor))
		floor--;
	gfx_fill(xd + 1 - pmax - 1, yb + 1, 2 * pmax + 2, h - yb - 1, mono ? ui_col.bg : BG);
	// a drop's time: the first half growing under the edge, then falling, faster and faster, a frame each 40 ms
	uint32_t f = ul % LEAK_DROP_MS, landed = ul / LEAK_DROP_MS;
	int n = f < LEAK_DROP_MS / 2u ? -1 : (int)((f - LEAK_DROP_MS / 2u) / 40u), y = yb + 2 + n * (n + 1);
	if (n < 0) {
		int len = 1 + (int)(f * 3u / (LEAK_DROP_MS / 2u));
		gfx_fill(xd, yb + 1, 2, len, body);
		if (!mono) {
			gfx_fill(xd + 1, yb + 1, 1, len, dark);
			if (len >= 2)
				gfx_pixel(xd, yb + len, FLUID_LITE);
		}
	} else if (y < floor) {
		gfx_fill(xd, y, 2, 2, body);
		if (!mono)
			gfx_pixel(xd, y, FLUID_LITE);
	} else {
		landed++;	// down: the puddle has it
	}
	if (landed > 0) {
		int half = 1 + (int)landed * 2;
		half = half > pmax ? pmax : half;
		gfx_fill(xd + 1 - half, floor, 2 * half, 1, body);
		if (!mono) {
			gfx_pixel(xd + half, floor, dark);
			for (int x = xd + 2 - half; x < xd + half - 1; x += 5)
				gfx_pixel(x, floor, FLUID_LITE);
		}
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

// The damage as it is t ms into the splash: the holes that have gone in by then, the leak as far as it has run, the
// raster over them again
static void damage(uint32_t t)
{
	bool drew = false;
	if (!sp.shown)
		return;
	while (sp.holes < HOLES && t >= hole_ms(sp.holes)) {
		draw_hole(sp.holes++);
		drew = true;
	}
	if (sp.holes > HOLE_T && (drew || t != sp.leak_t)) {
		draw_leak(t - hole_ms(HOLE_T));
		sp.leak_t = t;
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
	static const uint8_t gray[4] = { P_K, P_PLATE, P_GRAY, P_METAL };
	int w = gfx_width();
	for (int y = y0; y < y1; y += 2) {
		uint32_t bits = xorshift(x);
		for (int gx = 0; gx < w; gx += 2, bits = (gx & 31) == 0 ? xorshift(x) : bits >> 2) {
			color_t c = mono ? ((bits & 2u) ? ui_col.fg : ui_col.bg) : PIC_COLOR[gray[bits & 3u]];
			gfx_fill(gx, y, 2, 2, c);
		}
	}
}

// The glitch halfway, frame g: a few bands torn across the poodle's face (its eyes, its nose) and the plate, then one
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

// The turn-on, as an old CRT comes on (its switching off backward): a dot in the middle, a line growing out from it
// to the sides, then the picture opening up and down from the line, squashed toward it; a frame each ON_FRAME_MS
#define ON_FRAME_MS	40u
#define ON_FRAMES	4
#define ON_DONE		ON_FRAMES
static const uint8_t on_q8[2] = { 48, 140 };	// the squashed frames' heights, 256ths of the screen's

// Row src over row dst (src off the screen: dark)
static void copy_row(int dst, int src)
{
	int w = gfx_width();
	if (src == dst)
		return;
	if (src < 0 || src >= gfx_height()) {
		gfx_fill(0, dst, w, 1, mono ? ui_col.bg : BG);
		return;
	}
	for (int x = 0; x < w; x++)
		gfx_pixel(x, dst, gfx_get_pixel(x, src));
}

static void turn_on(int k)
{
	int w = gfx_width(), h = gfx_height(), cy = h / 2;
	splash_tint();
	mono = gfx_bpp() == 1;
	color_t dark = mono ? ui_col.bg : BG, bright = mono ? ui_col.fg : SHINE;
	if (k < 2) {
		gfx_clear(dark);
		if (k == 0) {
			int r = w / 60 > 1 ? w / 60 : 1;
			if (!mono)
				disc(w / 2, cy, r + 2, PIC_COLOR[P_GRAY]);
			disc(w / 2, cy, r, bright);
		} else {
			if (!mono) {
				gfx_hline(0, cy - 1, w, METAL);
				gfx_hline(0, cy + 2, w, METAL);
			}
			gfx_fill(0, cy, w, 2, bright);
		}
		return;
	}
	// The picture in a band about the middle row: each of its rows takes the picture's row as far again out as the
	// squash. Only those rows are drawn, then moved in from the middle outward (each source is further out than every
	// row moved so far), the rest cleared
	int q = on_q8[k - 2], top = cy - cy * q / 256, bot = cy + (h - cy) * q / 256;
	memset(pv.need, 0, sizeof pv.need);
	for (int y = top; y < bot; y++) {
		int src = cy + (y - cy) * 256 / q;
		if (src >= 0 && src < h && src < (int)GFX_MAX_ROWS)
			pv.need[src >> 3] |= (uint8_t)(1u << (src & 7));
	}
	pv.filter = true;
	splash_draw();
	pv.filter = false;
	for (int y = cy; y >= top; y--)
		copy_row(y, cy + (y - cy) * 256 / q);
	for (int y = cy + 1; y < bot; y++)
		copy_row(y, cy + (y - cy) * 256 / q);
	gfx_fill(0, 0, w, top, dark);
	gfx_fill(0, bot, w, h - bot, dark);
	crt(0, h);
}

void ui_splash_frame(uint32_t t)
{
	if (fr.board == NULL)
		return;
	if (fr.on != ON_DONE) {
		int k = (int)(t / ON_FRAME_MS);
		if (k < ON_FRAMES) {
			if (k != fr.on) {
				fr.t = t;
				turn_on(k);
				fr.on = (int8_t)k;
			}
			return;
		}
		fr.t = t;
		splash_draw();
		fr.on = ON_DONE;
		fr.glitch = GLITCH_NONE;
	}
	int g = glitch_at(t);
	if (g != GLITCH_NONE && g == fr.glitch)
		return;	// this glitch frame is on the screen already
	// a clean picture under a glitch frame, but the end's tear on into each other
	if (fr.glitch != GLITCH_NONE && (g == GLITCH_NONE || g < GLITCH_END || fr.glitch < GLITCH_END)) {
		fr.t = t;
		splash_draw();
	}
	if (g == GLITCH_NONE || g < GLITCH_END)
		damage(t);	// (not under the end's tears: they run on from frame to frame)
	fr.glitch = (int8_t)g;
	if (g == GLITCH_NONE) {
		if (!mono && pv.br > 0 && ball_turn(t) != fr.turn) {	// the ball spins on behind the poodle
			fr.t = t;
			draw_ball(true);
		}
		return;
	}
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
	fr.t = 0;
	memset(&sp, 0, sizeof sp);
	turn_on(0);
	fr.on = 0;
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
	// The owner's lines under it, small (the stub entry's message too: never dropped, the poodle gives way)
	const char *lines[2] = { line1 != NULL ? line1 : "", line2 != NULL ? line2 : "" };
	int n_lines = (lines[0][0] != '\0') + (lines[1][0] != '\0');
	int y = ff->h + 1 + n_lines * ff->h;
	// The plate's height at the bottom sets the room left for the poodle
	int pad = plate_pad(w), plate_y = h - (lx(120) + 2 * pad) - (h >= 200 ? 6 : 1);
	int room = plate_y - y - (h >= 200 ? 4 : 1);
	int s = room / PIC_N < (w - 4) / PIC_N ? room / PIC_N : (w - 4) / PIC_N;
	pv.br = 0;
	clear_row = -1;
	int size = s > 0 ? s * PIC_N : (room >= PIC_N / 2 && w >= PIC_N / 2 ? PIC_N / 2 : 0);
	sp.raster_n = (int16_t)(s >= 3 ? s : 3);
	sp.raster_y = (int16_t)(y % sp.raster_n);
	if (size > 0) {
		int wx = (w - size) / 2, wy = y + (room - size) / 2;
		sp.raster_y = (int16_t)((wy + s - 1) % sp.raster_n);	// the last row of each of the poodle's pixels
		pv.px = (int16_t)wx;
		pv.py = (int16_t)wy;
		pv.ps = (int16_t)s;
		pv.bx = (int16_t)(w / 2);	// the tennis ball behind the head
		pv.by = (int16_t)(wy + 35 * size / 64);
		pv.br = (int16_t)(38 * size / 64);
		pv.bf = (int16_t)(pv.br >= 40 ? pv.br / 48 : pv.br >= 16 ? 1 : 0);
		pv.top = (int16_t)y;
		pv.end = (int16_t)plate_y;
		if (!mono)
			draw_ball(false);
		draw_poodle(wx, wy, s);
	}
	gfx_text(ff, (w - gfx_text_width(ff, top)) / 2, 0, top, mono ? ui_col.dim : PIC_COLOR[P_GRAY]);	// in any theme
	for (int i = 0, ly = ff->h + 1; i < 2 && n_lines > 0; i++) {
		if (lines[i][0] == '\0')
			continue;
		gfx_text(ff, (w - gfx_text_width(ff, lines[i])) / 2, ly, lines[i], mono ? ui_col.fg : SHINE);	// 16 chars fit
		ly += ff->h;
	}
	draw_plate(w, plate_y);
	if (!pv.filter)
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
	if (fr.board != NULL && fr.on != ON_DONE) {	// the turn-on cut short
		splash_draw();
		fr.on = ON_DONE;
	}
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
