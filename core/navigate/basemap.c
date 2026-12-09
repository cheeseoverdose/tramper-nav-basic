// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The built-in basemap's readers (basemap.h, docs/spec/navigate.md 7). The blob is little-endian and read a byte at a
// time (its fields fall on any address): a 64-byte header, then the lines (chunks of up to 255 vertices, each with its
// box, short lines several to a chunk), the points and the height grid (a row index, then each row's runs).
#include "config.h"
#if CONFIG_NAV_BASEMAP
#include "navigate/basemap.h"

#define BM_MAGIC	0x4D424E54u	// "TNBM"
#define BM_VERSION	1u
#define BM_HEADER	64u
#define BM_CHUNK_HDR	16u
#define BM_POINT_HDR	5u
#define BM_EDGES	6u
#define BM_NO_EDGE	0xFFFFu
#define BM_LONG		5u	// a grid run's band from here: band 0, 1 or 2 for 32 times the count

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
	uint32_t lo = g32(h + 28), ll = g32(h + 32), po = g32(h + 36), pl = g32(h + 40), go = g32(h + 44);
	if (lo < BM_HEADER || lo + ll > nav_basemap_size || po < BM_HEADER || po + pl > nav_basemap_size)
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

// A zig-zag varint (7 bits a byte, the top bit: more), not past end
static int32_t zz(const uint8_t **pp, const uint8_t *end)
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
	return (int32_t)(v >> 1) ^ -(int32_t)(v & 1u);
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
			while (q < next) {
				int32_t dla = zz(&q, next), dlo = zz(&q, next);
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
			return;	// by class: the rest are finer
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

// Where the band lookups are in two rows: the run at p starts at cell col of row (-1: none). A screen row reads the
// grid's rows a pair at a time, mostly left to right, so a lookup moves on from the last
static struct {
	int32_t row, col;
	const uint8_t *p;
} cur[2] = { { -1, 0, 0 }, { -1, 0, 0 } };
static uint8_t cur_old;	// the slot to take for a row neither has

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
	if (cur[k].row != row || cur[k].col > col) {
		const uint8_t *g = nav_basemap + g32(h + 44);
		cur[k].row = row;
		cur[k].col = 0;
		cur[k].p = g + 2u * (uint32_t)rows + g16(g + 2u * (uint32_t)row);
	}
	const uint8_t *end = nav_basemap + nav_basemap_size;
	while (cur[k].p < end) {
		uint8_t r = *cur[k].p, band = (uint8_t)(r >> 5);
		int32_t len = (r & 0x1F) + 1;
		if (band >= BM_LONG) {
			band -= BM_LONG;	// 32 cells a count
			len *= 32;
		}
		if (col < cur[k].col + len)
			return band;
		cur[k].col += len;
		cur[k].p++;
	}
	return 0;
}
#endif
