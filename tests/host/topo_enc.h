// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The host's side of the height grids (docs/spec/navigate.md 9): a tile's samples to its code, and whole sheets to
// the file the radio reads (core/navigate/topo.c). Used by topoTool, which tools/gen_topo.py runs, and by topoTest.
#ifndef TOPO_ENC_H
#define TOPO_ENC_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "navigate/topo_code.h"

// One tile: side rows of side samples (at most TOPO_N_MAX), north to south, each 0 .. TOPO_MAX. Returns the code's
// bytes (0: it didn't fit in cap). back (unless NULL): the samples as the radio reads them back from the code, each
// within TOPO_UNIT_MAX / 2 of its own; the tile's corners and flat ground exactly
size_t topo_enc_tile(const uint16_t *samples, int side, uint8_t *out, size_t cap, uint16_t *back);

// The file: a grid of sheets, each bx by by blocks, the first at the north-west. Sheets are added in any order; one
// never added, or all sea, takes no room
typedef struct topo_pack topo_pack_t;
typedef struct {
	int32_t west_m, north_m;	// the grid's north-west corner: the first sheet's first base sample
	uint16_t cell_m;		// a base square's side
	uint8_t step_m;			// a sample's unit of height
	uint8_t grid;			// TOPO_GRID_*: the projection the places are in
	uint8_t bx, by;			// a sheet in blocks
	uint8_t across, down;		// sheets
} topo_pack_info_t;
topo_pack_t *topo_pack_new(const topo_pack_info_t *info);
// A sheet's samples. base: by * TOPO_BASE + 1 rows of bx * TOPO_BASE + 1. fine: TOPO_RATIO times as many squares
// each way and one more sample, the first at the first base sample's place. Each one's last row and column are the
// next sheets' first (theirs where there is one, the caller's to give). keep: a byte a fine tile, by * TOPO_SUB rows
// of bx * TOPO_SUB: nonzero for the tiles the file is to hold. False: outside the grid, or out of memory
bool topo_pack_sheet(topo_pack_t *p, int col, int row, const uint16_t *base, const uint16_t *fine, const uint8_t *keep);
// The finished file (malloc'd; the caller frees it) and its length; NULL when out of memory. Frees the pack
uint8_t *topo_pack_finish(topo_pack_t *p, size_t *len);

#endif
