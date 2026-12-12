// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The height grids' shape and coding (docs/spec/navigate.md 9.2 and 9.3), the part the radio's decoder (topo.c) and
// the host's encoder (tests/host/topo_enc.c) must do alike: how a block is cut into tiles, what a sample is predicted
// from, the class its neighborhood falls in, and the length of the code its class has learned. Integers only; no
// state but the model passed in.
#ifndef TOPO_CODE_H
#define TOPO_CODE_H

#include <stdint.h>
#include <stdbool.h>

// A block is a square of ground with one base tile, its heights on the coarse grid, and TOPO_SUB by TOPO_SUB fine
// tiles on a grid TOPO_RATIO times as close, each there or not. A tile has one more sample a side than squares: its
// last row and column are the next tile's first, so each is drawn by itself. A fine tile's corners are base samples
#define TOPO_BASE	15			// base squares along a block's side
#define TOPO_SUB	3			// fine tiles along it
#define TOPO_FINE	25			// fine squares along a fine tile's side
#define TOPO_RATIO	(TOPO_SUB * TOPO_FINE / TOPO_BASE)	// fine squares in a base square: 5
#define TOPO_N_MAX	(TOPO_FINE + 1)		// the most samples along a tile's side
#define TOPO_MAX	4095			// a sample: a height in steps, 12 bits
#define TOPO_RAW_BITS	12
// A sample's code depends on how rough the ground about it is: TOPO_CLASSES classes with a code of their own (1 ..
// TOPO_CLASSES; 0 is flat, which inside a tile is coded as runs), for the samples inside a tile and again for those on
// its edges, and one more for the sample that ends a run
#define TOPO_CLASSES	7
#define TOPO_EDGE	(TOPO_CLASSES + 1)	// an edge sample's model: this more than its class
#define TOPO_AFTER_RUN	(2 * TOPO_EDGE)		// the sample that ends a run
#define TOPO_MODELS	(TOPO_AFTER_RUN + 1)
#define TOPO_ESC	20			// a quotient this long is followed by the value itself, TOPO_ESC_BITS wide
#define TOPO_ESC_BITS	13
#define TOPO_HALVE	32			// a model's sums are halved at this many samples: the code follows the ground
// No tile's code is longer: 7 bytes a sample, past the longest code a sample can have (a run's end: 50 bits)
#define TOPO_CODE_MAX	(TOPO_N_MAX * TOPO_N_MAX * 7u)

// The ground's roughness about a sample, as a class: 0 flat, then by how many steps its neighbors differ (inside a
// tile the three steps west to north-west, north-west to north and north to north-east together; on an edge three
// times the step before the sample)
static inline int topo_class(int rough)
{
	return rough == 0 ? 0 : rough < 3 ? 1 : rough < 6 ? 2 : rough < 11 ? 3 : rough < 22 ? 4 : rough < 34 ? 5 : rough < 45 ? 6 : 7;
}

// How closely a sample is kept, by its class: its error is coded in units of this many steps (odd), so it comes back
// within half of one less. On gentle ground a sample is exact: there a contour line moves far for a step of height.
// On steep ground the lines stand close whatever a few steps do, and a tile's code is 30% shorter for it. The
// classes' ends are where a unit moves a line a fifth of a square at most; measured over North Island sheets the
// lines drawn are 0.07 of a square from the exact samples' on average, and 99 in 100 within 0.3 (navigate.md 9.3)
static const uint8_t topo_unit[TOPO_CLASSES + 1] = { 1, 1, 1, 1, 3, 5, 7, 9 };
#define TOPO_UNIT_MAX	9

// A model's sum of error sizes and its count: the code's length follows their ratio
typedef struct {
	uint16_t sum[TOPO_MODELS];
	uint8_t count[TOPO_MODELS];
	uint8_t run;		// the run lengths' code: an index into topo_run_bits
} topo_model_t;

// The run lengths' code (block MELCODE, as JPEG-LS has it): a 1 says another 2^bits samples of the run, where bits
// grows as runs keep coming and shrinks when one is cut short
static const uint8_t topo_run_bits[32] = { 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3,
					   4, 4, 5, 5, 6, 6, 7, 7, 8, 9, 10, 11, 12, 13, 14, 15 };

// A tile's models as it starts: fine a fine tile's, else a base tile's (whose errors are the larger)
static inline void topo_model_init(topo_model_t *m, bool fine)
{
	// where each model's sum starts (at a count of 4), about what the North Island's errors come to
	static const uint8_t start[2][TOPO_MODELS] = {
		{ 0, 4, 8, 16, 12, 10, 10, 10, 4, 8, 12, 24, 16, 12, 12, 12, 8 },
		{ 0, 2, 3, 5, 3, 2, 2, 2, 5, 5, 5, 10, 6, 5, 4, 4, 1 },
	};
	for (int c = 0; c < TOPO_MODELS; c++) {
		m->sum[c] = start[fine][c];
		m->count[c] = 4;
	}
	m->run = 0;
}

static inline int topo_abs(int v) { return v < 0 ? -v : v; }
static inline int topo_clamp(int v) { return v < 0 ? 0 : v > TOPO_MAX ? TOPO_MAX : v; }

// What a sample is coded from: a guess at it, the model its error's code follows, and the unit the error is in
typedef struct {
	int16_t guess;
	uint8_t model, unit;
	int16_t flat;		// inside a tile on flat ground (model 0): the height a run keeps
} topo_at_t;

// The sample x, y of a tile of side samples a side (not its first, 0, 0, which is coded as it is), from the samples
// before it: cur its row so far, up the row before (y >= 1), up2 the one before that (y >= 2).
// A sample on the tile's edge is guessed from the two before it along that edge and from nothing else, and the
// corners are exact: the tile beside this one holds the same edge, and both then come to the same samples, so a
// line drawn across from one to the other meets itself. The west edge runs to the south-west corner, the north and
// south edges from west to east.
// A sample inside is guessed from six neighbors (west, north, north-west, north-east, west of west, north of
// north; the nearest stands in for one off the grid of samples): a least-squares fit to North Island country, the
// weights summing to 16, about a tenth fewer bits than the plane through the nearest three
static inline void topo_at(const uint16_t *cur, const uint16_t *up, const uint16_t *up2, int x, int y, int side, topo_at_t *at)
{
	const int last = side - 1;
	if (x == 0 || y == 0 || x == last || y == last) {
		int p1, p2;
		bool corner;
		if (x == 0 || (x == last && y != 0 && y != last)) {
			p1 = up[x];
			p2 = y >= 2 ? up2[x] : p1;
			corner = y == last;
		} else {
			p1 = cur[x - 1];
			p2 = x >= 2 ? cur[x - 2] : p1;
			corner = x == last;
		}
		// the step before it goes on, a little less
		const int c = topo_class(3 * topo_abs(p1 - p2));
		at->guess = (int16_t)topo_clamp(p1 + 7 * (p1 - p2) / 8);
		at->model = (uint8_t)(TOPO_EDGE + c);
		at->unit = corner ? 1 : topo_unit[c];
		at->flat = 0;	// (an edge has no runs)
		return;
	}
	const int w = cur[x - 1], n = up[x], nw = up[x - 1], ne = up[x + 1];
	const int ww = x >= 2 ? cur[x - 2] : w, nn = y >= 2 ? up2[x] : n;
	const int c = topo_class(topo_abs(w - nw) + topo_abs(n - nw) + topo_abs(ne - n));
	const int s = 14 * w + 9 * n - 4 * nw + 4 * ne - 3 * ww - 4 * nn + 8;
	at->guess = (int16_t)(s < 0 ? 0 : topo_clamp(s >> 4));
	at->model = (uint8_t)c;
	at->unit = topo_unit[c];
	at->flat = (int16_t)w;
}

// An error in units: the nearest count of them (the encoder), and a count as a code's value and back (0, -1, 1, -2
// ... as 0, 1, 2, 3 ...)
static inline int topo_count(int error, int unit)
{
	return error >= 0 ? (error + unit / 2) / unit : -((-error + unit / 2) / unit);
}
static inline uint32_t topo_value(int count)
{
	return count >= 0 ? 2u * (uint32_t)count : 2u * (uint32_t)(-count) - 1u;
}
static inline int topo_count_of(uint32_t value)
{
	return (value & 1u) != 0 ? -(int)((value + 1u) / 2u) : (int)(value / 2u);
}

// The Golomb-Rice code's low bits for a model now: the least k with count << k >= sum
static inline int topo_k(const topo_model_t *m, int c)
{
	int k = 0;
	while (((uint32_t)m->count[c] << k) < m->sum[c] && k < 12)
		k++;
	return k;
}

static inline void topo_learn(topo_model_t *m, int c, int size)
{
	m->sum[c] = (uint16_t)(m->sum[c] + (size > 2047 ? 2047 : size));
	if (++m->count[c] >= TOPO_HALVE) {
		m->sum[c] >>= 1;
		m->count[c] >>= 1;
	}
}

#endif
