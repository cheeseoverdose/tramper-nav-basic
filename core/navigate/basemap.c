// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The built-in basemap's readers (basemap.h, docs/spec/navigate.md 7). The blob is little-endian and read a byte at a
// time (its fields fall on any address): a 64-byte header, then the lines (chunks of up to 255 vertices, each with its
// box, short lines several to a chunk, the deltas in Exp-Golomb codes), the named points, the spot heights and the
// height grid (a row index, then each row's runs in nibbles).
#include "config.h"
#if CONFIG_NAV_BASEMAP
#include "navigate/basemap.h"

#define BM_MAGIC	0x4D424E54u	// "TNBM"
#define BM_VERSION	2u
#define BM_HEADER	64u
#define BM_CHUNK_HDR	16u
#define BM_POINT_HDR	5u
#define BM_EDGES	6u
#define BM_NO_EDGE	0xFFFFu
#define BM_SPOT_REC	3u	// a spot height's bytes after its latitude's varint

static uint16_t g16(const uint8_t *p)
{
	return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t g32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

bool basemap_ok(void)
{
	const uint8_t *h = nav_basemap;
	if (nav_basemap_size < BM_HEADER || g32(h) != BM_MAGIC || h[4] != BM_VERSION || g16(h + 6) != BM_HEADER ||
	    g16(h + 16) == 0)
		return false;
	uint32_t lo = g32(h + 28), ll = g32(h + 32), po = g32(h + 36), pl = g32(h + 40), go = g32(h + 44), so = g32(h + 60);
	if (lo < BM_HEADER || lo + ll > nav_basemap_size || po < BM_HEADER || po + pl > nav_basemap_size)
		return false;
	if ((h[5] & 2u) != 0 && (so < po + pl || so + 4u > go || go > nav_basemap_size))
		return false;
	return (h[5] & 1u) == 0 || go + 2u * g16(h + 20) <= nav_basemap_size;
}

// The origin and the step, and a box in steps from the origin (a step wider all round: a vertex on the edge counts)
typedef struct {
	int32_t lat, lon, unit;
	int32_t la0, lo0, la1, lo1;
} frame_t;

static int32_t floor_div(int32_t a, int32_t b)
{
	return a >= 0 ? a / b : -((-a + b - 1) / b);
}

static void frame(const bm_box_t *box, frame_t *f)
{
	const uint8_t *h = nav_basemap;
	f->lat = (int32_t)g32(h + 8);
	f->lon = (int32_t)g32(h + 12);
	f->unit = g16(h + 16);
	f->la0 = floor_div(box->lat0 - f->lat, f->unit) - 1;
	f->lo0 = floor_div(box->lon0 - f->lon, f->unit) - 1;
	f->la1 = floor_div(box->lat1 - f->lat, f->unit) + 1;
	f->lo1 = floor_div(box->lon1 - f->lon, f->unit) + 1;
}

// A chunk's deltas: Exp-Golomb codes, high bits first
typedef struct {
	const uint8_t *p, *end;
	uint8_t byte, left;	// the byte being read and its bits not yet read
} bits_t;

// The next bit, or -1 past the end
static int bit(bits_t *b)
{
	if (b->left == 0) {
		if (b->p >= b->end)
			return -1;
		b->byte = *b->p++;
		b->left = 8;
	}
	b->left--;
	return (b->byte >> b->left) & 1;
}

// A zig-zag Exp-Golomb code of order k: false at the end, in the last byte's padding (only 0 bits, which no code ends
// in), or on a code cut short
static bool eg(bits_t *b, uint8_t k, int32_t *out)
{
	unsigned z = 0;
	int c;
	while ((c = bit(b)) == 0)
		if (++z > 24u)
			return false;
	uint32_t w = 1;
	for (unsigned i = c < 0 ? 0 : z + k; i != 0; i--) {
		if ((c = bit(b)) < 0)
			return false;
		w = (w << 1) | (uint32_t)c;
	}
	if (c < 0)
		return false;
	uint32_t v = w - (1u << k);
	*out = (int32_t)(v >> 1) ^ -(int32_t)(v & 1u);
	return true;
}

// A plain varint, not past end
static int32_t zz_u(const uint8_t **pp, const uint8_t *end)
{
	const uint8_t *p = *pp;
	uint32_t v = 0;
	for (unsigned sh = 0; p < end && sh <= 28u; sh += 7u) {
		uint8_t b = *p++;
		v |= (uint32_t)(b & 0x7Fu) << sh;
		if ((b & 0x80u) == 0)
			break;
	}
	*pp = p;
	return (int32_t)v;
}

void basemap_lines(const bm_box_t *box, uint8_t max_cls, bm_vertex_fn fn, void *ctx)
{
	if (!basemap_ok())
		return;
	frame_t f;
	frame(box, &f);
	const uint8_t *p = nav_basemap + g32(nav_basemap + 28), *end = p + g32(nav_basemap + 32);
	while ((uint32_t)(end - p) >= BM_CHUNK_HDR) {
		uint8_t kc = p[0];
		const uint8_t *q = p + BM_CHUNK_HDR, *next = q + g16(p + 2);
		if (next > end || (kc >> 4) > max_cls)
			return;	// damaged, or the finer classes from here on
		if (g16(p + 8) >= f.la0 && g16(p + 4) <= f.la1 && g16(p + 10) >= f.lo0 && g16(p + 6) <= f.lo1) {
			uint8_t kind = (uint8_t)(kc & 0x0Fu);
			int32_t la = g16(p + 12), lo = g16(p + 14);
			if (!fn(kind, true, f.lat + la * f.unit, f.lon + lo * f.unit, ctx))
				return;
			// a 0, 0 pair lifts the pen: the pair after it moves to the start of the chunk's next line
			bool up = false;
			bits_t b = { q, next, 0, 0 };
			uint8_t k = (uint8_t)(p[1] & 7u);
			int32_t dla, dlo;
			while (eg(&b, k, &dla) && eg(&b, k, &dlo)) {
				if (!up && dla == 0 && dlo == 0) {
					up = true;
					continue;
				}
				la += dla;
				lo += dlo;
				if (!fn(kind, up, f.lat + la * f.unit, f.lon + lo * f.unit, ctx))
					return;
				up = false;
			}
		}
		p = next;
	}
}

// The spot heights of a class (its list at p, n of them) in the box, by latitude
static bool spots(const uint8_t *p, const uint8_t *end, uint16_t n, uint8_t cls, const frame_t *f, bm_point_fn fn,
		  void *ctx)
{
	int32_t la = 0;
	bm_point_t pt = { BM_SPOT, cls, 0, 0, 0, "" };
	for (uint16_t i = 0; i < n && p < end; i++) {
		la += zz_u(&p, end);
		if ((uint32_t)(end - p) < BM_SPOT_REC)
			return false;
		uint32_t v = p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
		p += BM_SPOT_REC;
		if (la > f->la1)
			return true;	// by latitude: the rest are further north
		int32_t lo = (int32_t)(v & 0x7FFFu);
		if (la < f->la0 || lo < f->lo0 || lo > f->lo1)
			continue;
		pt.lat = f->lat + la * f->unit;
		pt.lon = f->lon + lo * f->unit;
		pt.height = (uint16_t)((v >> 15) * 10u);
		if (!fn(&pt, ctx))
			return false;
	}
	return true;
}

// Where a class's spot heights start: the class 2 list, then the class 3
static const uint8_t *spots_skip(const uint8_t *p, const uint8_t *end, uint16_t n)
{
	for (uint16_t i = 0; i < n && p < end; i++) {
		(void)zz_u(&p, end);
		p += BM_SPOT_REC;
	}
	return p;
}

void basemap_points(const bm_box_t *box, uint8_t max_cls, bm_point_fn fn, void *ctx)
{
	if (!basemap_ok())
		return;
	frame_t f;
	frame(box, &f);
	const uint8_t *p = nav_basemap + g32(nav_basemap + 36), *end = p + g32(nav_basemap + 40);
	while ((uint32_t)(end - p) >= BM_POINT_HDR) {
		bm_point_t pt;
		pt.kind = (uint8_t)(p[0] & 0x0Fu);
		pt.cls = (uint8_t)(p[0] >> 4);
		if (pt.cls > max_cls)
			break;	// by class: the rest are finer
		int32_t la = g16(p + 1), lo = g16(p + 3);
		const uint8_t *q = p + BM_POINT_HDR;
		pt.height = 0;
		if (pt.kind == BM_PEAK) {
			if (end - q < 2)
				return;
			pt.height = g16(q);
			q += 2;
		}
		pt.name = (const char *)q;
		while (q < end && *q != 0)
			q++;
		if (q >= end)
			return;	// no terminator: damaged
		q++;
		if (la >= f.la0 && la <= f.la1 && lo >= f.lo0 && lo <= f.lo1) {
			pt.lat = f.lat + la * f.unit;
			pt.lon = f.lon + lo * f.unit;
			if (!fn(&pt, ctx))
				return;
		}
		p = q;
	}
	// The spot heights after the named points: they take what room is left
	if ((nav_basemap[5] & 2u) == 0 || max_cls < 2)
		return;
	const uint8_t *s = nav_basemap + g32(nav_basemap + 60), *se = nav_basemap + g32(nav_basemap + 44);
	uint16_t n2 = g16(s), n3 = g16(s + 2);
	s += 4;
	if (!spots(s, se, n2, 2, &f, fn, ctx) || max_cls < 3)
		return;
	(void)spots(spots_skip(s, se, n2), se, n3, 3, &f, fn, ctx);
}

bool basemap_grid(bm_grid_t *out)
{
	const uint8_t *h = nav_basemap;
	if (!basemap_ok() || (h[5] & 1u) == 0 || g16(h + 18) == 0 || g16(h + 20) == 0)
		return false;
	int32_t unit = g16(h + 16);
	out->cols = g16(h + 18);
	out->rows = g16(h + 20);
	out->lat0 = (int32_t)g32(h + 8);
	out->lon0 = (int32_t)g32(h + 12);
	out->cell_lat = g16(h + 22) * unit;
	out->cell_lon = g16(h + 24) * unit;
	out->bands = 2;
	for (uint32_t i = 0; i < BM_EDGES && g16(h + 48 + 2 * i) != BM_NO_EDGE; i++)
		out->bands++;
	return out->cell_lat > 0 && out->cell_lon > 0;
}

uint16_t basemap_band_floor(uint8_t band)
{
	return band < 2 || band - 2u >= BM_EDGES ? 0 : g16(nav_basemap + 48 + 2 * (band - 2u));
}

// Where the band lookups are in two rows: the run that starts at cell col of row (-1: none), its band and length, and
// the nibble after it. A screen row reads the grid's rows a pair at a time, mostly left to right, so a lookup moves on
// from the last
typedef struct {
	const uint8_t *p;
	int16_t row, col, len;
	uint8_t half, band;	// half: the low nibble of *p is next
} run_cur_t;
static run_cur_t cur[2] = { { 0, -1, 0, 0, 0, 0 }, { 0, -1, 0, 0, 0, 0 } };
static uint8_t cur_old;	// the slot to take for a row neither has

static unsigned nib(run_cur_t *c)
{
	unsigned v = c->half ? (unsigned)(*c->p & 0x0Fu) : (unsigned)(*c->p >> 4);
	if (c->half)
		c->p++;
	c->half ^= 1u;
	return v;
}

// A run's length (navigate.md 7.2): a nibble from base, else 15 and a byte, else 15, 255 and 12 bits
static int32_t run_len(run_cur_t *c, int32_t base)
{
	unsigned n = nib(c);
	if (n < 15u)
		return base + (int32_t)n;
	unsigned b = nib(c) << 4;
	b |= nib(c);
	if (b < 255u)
		return base + 15 + (int32_t)b;
	unsigned v = nib(c) << 8;
	v |= nib(c) << 4;
	v |= nib(c);
	return base + 15 + 255 + (int32_t)v;
}

// The next run: a band up or down for 1-6 cells (0-11), up or down for a length (12, 13), a band for a length (14)
static bool run_next(run_cur_t *c, const uint8_t *end)
{
	if (c->p >= end)
		return false;
	c->col = (int16_t)(c->col + c->len);
	unsigned k = nib(c);
	if (k < 12u) {
		c->band = (uint8_t)(k < 6u ? c->band + 1u : c->band - 1u);
		c->len = (int16_t)((k < 6u ? k : k - 6u) + 1u);
	} else if (k < 14u) {
		c->band = (uint8_t)(k == 12u ? c->band + 1u : c->band - 1u);
		c->len = (int16_t)run_len(c, 7);
	} else if (k == 14u) {
		c->band = (uint8_t)nib(c);
		c->len = (int16_t)run_len(c, 1);
	} else {
		return false;	// damaged
	}
	return c->len > 0 && c->band < 8u;
}

uint8_t basemap_band(int32_t col, int32_t row)
{
	const uint8_t *h = nav_basemap;
	int32_t cols = g16(h + 18), rows = g16(h + 20);
	if (col < 0 || row < 0 || col >= cols || row >= rows || (h[5] & 1u) == 0)
		return 0;
	unsigned k = cur[0].row == row ? 0u : cur[1].row == row ? 1u : 2u;
	if (k == 2u) {
		k = cur_old;
		cur_old ^= 1u;
	} else {
		cur_old = (uint8_t)(k ^ 1u);
	}
	run_cur_t *c = &cur[k];
	if (c->row != row || c->col > col) {
		const uint8_t *g = nav_basemap + g32(h + 44);
		c->row = (int16_t)row;
		c->col = 0;
		c->len = 0;
		c->band = 0;
		c->half = 0;
		c->p = g + 2u * (uint32_t)rows + g16(g + 2u * (uint32_t)row);
	}
	const uint8_t *end = nav_basemap + nav_basemap_size;
	while (col >= c->col + c->len) {
		if (!run_next(c, end)) {
			c->row = -1;	// damaged: from the start again next time, the sea meanwhile
			return 0;
		}
	}
	return c->band;
}
#endif
