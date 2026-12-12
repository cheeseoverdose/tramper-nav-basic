// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The height grids' encoder and file writer (topo_enc.h, docs/spec/navigate.md 9): the mirror of core/navigate/topo.c.
#include <stdlib.h>
#include <string.h>
#include "topo_enc.h"
#include "navigate/topo.h"

// --- Bits, most significant first ---

typedef struct {
	uint8_t *out;
	size_t cap, n;
	uint32_t acc;
	int bits;
	bool full;
} bitw_t;

static void put(bitw_t *w, uint32_t v, int count)
{
	for (int i = count - 1; i >= 0; i--) {
		w->acc = (w->acc << 1) | ((v >> i) & 1u);
		if (++w->bits == 8) {
			if (w->n < w->cap)
				w->out[w->n++] = (uint8_t)w->acc;
			else
				w->full = true;
			w->acc = 0;
			w->bits = 0;
		}
	}
}

// A value as a Golomb-Rice code: its high part as that many ones and a zero, its k low bits; a high part of TOPO_ESC
// or more as TOPO_ESC ones and the value itself
static void put_rice(bitw_t *w, uint32_t v, int k)
{
	uint32_t q = v >> k;
	if (q >= TOPO_ESC) {
		put(w, (1u << TOPO_ESC) - 1u, TOPO_ESC);
		put(w, v, TOPO_ESC_BITS);
		return;
	}
	put(w, ((1u << q) - 1u) << 1, (int)q + 1);
	put(w, v & ((1u << k) - 1u), k);
}

size_t topo_enc_tile(const uint16_t *s, int side, uint8_t *out, size_t cap, uint16_t *back)
{
	bitw_t w = { out, cap, 0, 0, 0, false };
	// The samples as the decoder has them, which is what every guess is made from
	uint16_t r[TOPO_N_MAX * TOPO_N_MAX];
	topo_model_t m;
	topo_model_init(&m, side == TOPO_FINE + 1);
	put(&w, s[0], TOPO_RAW_BITS);
	r[0] = s[0];
	for (int y = 0; y < side; y++) {
		uint16_t *cur = r + y * side;
		const uint16_t *up = y >= 1 ? cur - side : cur, *up2 = y >= 2 ? up - side : up;
		for (int x = y == 0 ? 1 : 0; x < side; x++) {
			topo_at_t at;
			int v = s[y * side + x];
			topo_at(cur, up, up2, x, y, side, &at);
			if (at.model != 0) {
				int count = topo_count(v - at.guess, at.unit);
				put_rice(&w, topo_value(count), topo_k(&m, at.model));
				cur[x] = (uint16_t)topo_clamp(at.guess + count * at.unit);
				topo_learn(&m, at.model, topo_abs(count));
				continue;
			}
			// Flat: how many samples from here stay at that height, to the last before the edge at most
			int run = 0, room = side - 1 - x;
			while (run < room && s[y * side + x + run] == at.flat)
				run++;
			int left = run;
			while (left >= (1 << topo_run_bits[m.run])) {
				put(&w, 1, 1);
				left -= 1 << topo_run_bits[m.run];
				if (m.run < 31)
					m.run++;
			}
			for (int i = 0; i < run; i++)
				cur[x + i] = (uint16_t)at.flat;
			x += run;
			if (run == room) {
				if (left > 0)
					put(&w, 1, 1);	// the edge cut the block short: the decoder stops there too
				x--;	// (the loop's step)
				continue;
			}
			put(&w, 0, 1);
			put(&w, (uint32_t)left, topo_run_bits[m.run]);
			if (m.run > 0)
				m.run--;
			// the sample that ended it: not the run's height, so its distance less one, and which way
			int e = s[y * side + x] - at.flat, size = topo_abs(e) - 1;
			put(&w, e < 0 ? 1u : 0u, 1);
			put_rice(&w, (uint32_t)size, topo_k(&m, TOPO_AFTER_RUN));
			cur[x] = s[y * side + x];
			topo_learn(&m, TOPO_AFTER_RUN, size);
		}
	}
	if (w.bits != 0)
		put(&w, 0, 8 - w.bits);
	if (back != NULL)
		memcpy(back, r, (size_t)side * (size_t)side * sizeof r[0]);
	return w.full ? 0 : w.n;
}

// --- The file ---

struct topo_pack {
	topo_pack_info_t info;
	uint8_t **blocks;	// each sheet's blocks, one after another (NULL: no sheet, or all sea)
	uint32_t **lens;	// ... and each block's length (0: sea)
	size_t *bytes;
};

topo_pack_t *topo_pack_new(const topo_pack_info_t *info)
{
	if (info->bx == 0 || info->by == 0 || info->across == 0 || info->down == 0 || info->cell_m % TOPO_RATIO != 0)
		return NULL;
	topo_pack_t *p = calloc(1, sizeof *p);
	if (p == NULL)
		return NULL;
	p->info = *info;
	size_t n = (size_t)info->across * info->down;
	p->blocks = calloc(n, sizeof *p->blocks);
	p->lens = calloc(n, sizeof *p->lens);
	p->bytes = calloc(n, sizeof *p->bytes);
	return p;
}

static void p16(uint8_t *b, uint32_t v) { b[0] = (uint8_t)v; b[1] = (uint8_t)(v >> 8); }
static void p24(uint8_t *b, uint32_t v) { p16(b, v); b[2] = (uint8_t)(v >> 16); }
static void p32(uint8_t *b, uint32_t v) { p16(b, v); p16(b + 2, v >> 16); }

// A tile's samples out of a sheet's: side by side from (x0, y0) of rows stride wide; false when all are sea
static bool cut(const uint16_t *from, size_t stride, int x0, int y0, int side, uint16_t *t)
{
	bool land = false;
	for (int y = 0; y < side; y++) {
		for (int x = 0; x < side; x++) {
			uint16_t v = from[(size_t)(y0 + y) * stride + (size_t)(x0 + x)];
			t[y * side + x] = v > TOPO_MAX ? TOPO_MAX : v;
			land = land || v != 0;
		}
	}
	return land;
}

bool topo_pack_sheet(topo_pack_t *p, int col, int row, const uint16_t *base, const uint16_t *fine, const uint8_t *keep)
{
	if (col < 0 || row < 0 || col >= p->info.across || row >= p->info.down)
		return false;
	const int bx = p->info.bx, by = p->info.by, tiles = TOPO_SUB * TOPO_SUB;
	size_t at = (size_t)row * p->info.across + (size_t)col, blocks = (size_t)bx * (size_t)by;
	size_t bw = (size_t)bx * TOPO_BASE + 1u, fw = (size_t)bx * TOPO_BASE * TOPO_RATIO + 1u;
	uint8_t *buf = malloc(blocks * TOPO_BLOCK_MAX), *code = malloc(TOPO_CODE_MAX);
	uint32_t *lens = calloc(blocks, sizeof *lens);
	if (buf == NULL || lens == NULL || code == NULL) {
		free(buf);
		free(lens);
		free(code);
		return false;
	}
	size_t used = 0;
	for (int j = 0; j < by; j++) {
		for (int i = 0; i < bx; i++) {
			uint16_t t[TOPO_N_MAX * TOPO_N_MAX];
			uint8_t *b = buf + used;
			// The block's lengths first, at their most; its codes after them, then moved up to the lengths kept
			size_t n = 0, head = 4;
			uint16_t mask = 0;
			uint8_t *codes = b + 4 + 2 * tiles;
			size_t base_len = cut(base, bw, i * TOPO_BASE, j * TOPO_BASE, TOPO_BASE + 1, t) ?
					  topo_enc_tile(t, TOPO_BASE + 1, codes, TOPO_CODE_MAX, NULL) : 0;
			n += base_len;
			for (int k = 0; k < tiles; k++) {
				int r = k / TOPO_SUB, c = k % TOPO_SUB;
				if (keep[(size_t)(j * TOPO_SUB + r) * (size_t)(bx * TOPO_SUB) + (size_t)(i * TOPO_SUB + c)] == 0 ||
				    !cut(fine, fw, (i * TOPO_SUB + c) * TOPO_FINE, (j * TOPO_SUB + r) * TOPO_FINE, TOPO_FINE + 1, t))
					continue;	// not wanted, or sea: the base tile's lines do
				size_t len = topo_enc_tile(t, TOPO_FINE + 1, code, TOPO_CODE_MAX, NULL);
				if (len == 0)
					continue;
				memcpy(codes + n, code, len);
				mask = (uint16_t)(mask | (1u << k));
				p16(b + head, (uint32_t)len);
				head += 2;
				n += len;
			}
			if (n == 0)
				continue;	// sea: no block
			p16(b, mask);
			p16(b + 2, (uint32_t)base_len);
			memmove(b + head, codes, n);
			lens[j * bx + i] = (uint32_t)(head + n);
			used += head + n;
		}
	}
	free(code);
	free(p->blocks[at]);
	free(p->lens[at]);
	if (used == 0) {
		free(buf);
		free(lens);
		p->blocks[at] = NULL;
		p->lens[at] = NULL;
		p->bytes[at] = 0;
		return true;
	}
	p->blocks[at] = buf;
	p->lens[at] = lens;
	p->bytes[at] = used;
	return true;
}

static uint32_t crc32(uint32_t crc, const uint8_t *b, size_t n)
{
	crc = ~crc;
	while (n-- > 0) {
		crc ^= *b++;
		for (int k = 0; k < 8; k++)
			crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
	}
	return ~crc;
}

uint8_t *topo_pack_finish(topo_pack_t *p, size_t *len)
{
	size_t sheets = (size_t)p->info.across * p->info.down, blocks = (size_t)p->info.bx * (size_t)p->info.by;
	// The header, the sheet table, each sheet's block table (the blocks' offsets and their end), then the blocks
	size_t tables = TOPO_HEADER + sheets * 4u, data = 0;
	for (size_t s = 0; s < sheets; s++) {
		if (p->blocks[s] != NULL) {
			tables += (blocks + 1u) * 3u;
			data += p->bytes[s];
		}
	}
	// The mark sits whole between two blocks, at TOPO_MARK_AT or the first block boundary after it
	size_t total = tables + data + TOPO_MARK_LEN + TOPO_BLOCK_MAX;
	uint8_t *f = total > 0xFFFFFFu ? NULL : calloc(1, total);	// (offsets are 3 bytes)
	if (f != NULL) {
		memcpy(f, TOPO_MAGIC, 4);
		f[4] = TOPO_VERSION;
		f[5] = p->info.step_m;
		p16(f + 6, p->info.cell_m);
		p32(f + 8, (uint32_t)p->info.west_m);
		p32(f + 12, (uint32_t)p->info.north_m);
		f[16] = p->info.bx;
		f[17] = p->info.by;
		f[18] = TOPO_BASE;
		f[19] = TOPO_SUB;
		f[20] = p->info.across;
		f[21] = p->info.down;
		f[22] = TOPO_FINE;
		f[23] = p->info.grid;
		p32(f + 36, (uint32_t)tables);
		size_t tt = TOPO_HEADER + sheets * 4u, at = tables;
		uint32_t mark = 0;
		for (size_t s = 0; s < sheets; s++) {
			if (p->blocks[s] == NULL)
				continue;
			p32(f + TOPO_HEADER + s * 4u, (uint32_t)tt);
			size_t from = 0;
			for (size_t b = 0; b < blocks; b++) {
				if (mark == 0 && at + p->lens[s][b] > TOPO_MARK_AT) {
					if (at < TOPO_MARK_AT)
						at = TOPO_MARK_AT;
					mark = (uint32_t)at;
					memcpy(f + at, TOPO_MARK, TOPO_MARK_LEN);
					at += TOPO_MARK_LEN;
				}
				p24(f + tt + b * 3u, (uint32_t)at);
				memcpy(f + at, p->blocks[s] + from, p->lens[s][b]);
				at += p->lens[s][b];
				from += p->lens[s][b];
			}
			p24(f + tt + blocks * 3u, (uint32_t)at);
			tt += (blocks + 1u) * 3u;
		}
		p32(f + 24, (uint32_t)at);
		p32(f + 32, mark);
		// The radio's check: the header and the sheet table, its own field and the file's sum as 0. The loader's: the
		// whole file with the file's sum as 0
		p32(f + 40, crc32(0, f, TOPO_HEADER + sheets * 4u));
		p32(f + 28, crc32(0, f, at));
		*len = at;
	}
	for (size_t s = 0; s < sheets; s++) {
		free(p->blocks[s]);
		free(p->lens[s]);
	}
	free(p->blocks);
	free(p->lens);
	free(p->bytes);
	free(p);
	return f;
}
