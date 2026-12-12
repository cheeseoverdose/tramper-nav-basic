// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The height grids for the map's contour lines (docs/spec/navigate.md 9): heights on square grids of a map
// projection, a coarse one everywhere and a fine one where it is wanted (near the tracks), kept as a file in the data
// flash where the open-firmware layout has its voice prompts and the larger part of its DMR ID database
// (hal_flash_map_t.openfw_flash + TOPO_IMAGE_AT to openfw_end). This is the reader: is a file there, what does it
// cover, which tiles a block has, and a tile's rows. One task reads (the UI's, which draws): topo_there alone is for
// any. Built with CONFIG_NAV_TOPO.
#ifndef TOPO_H
#define TOPO_H

#include <stdint.h>
#include <stdbool.h>
#include "navigate/topo_code.h"

// The file (little-endian): TOPO_HEADER bytes, a 4-byte offset a sheet (0: no data there), each sheet's block
// offsets (3 bytes a block, and 3 for the last one's end), then the blocks. A block: its fine tiles as a mask
// (2 bytes: bit r * TOPO_SUB + c for the tile in row r from the north, column c from the west), the base tile's
// code length (2 bytes, 0: none) and each fine tile's (2 bytes each, in the mask's order), then the codes
//   0  4  "TNTP"                  16  1  blocks across a sheet      24  4  the file's length
//   4  1  version (1)             17  1  ... and down it            28  4  CRC-32 of the file with this field 0
//   5  1  a height step, m        18  1  TOPO_BASE                  32  4  where the mark is (0: none)
//   6  2  a base square, m        19  1  TOPO_SUB                   36  4  where the blocks start
//   8  4  the first base sample's 20  1  sheets across              40  4  CRC-32 of the header and the sheet
//         easting, m              21  1  sheets down                       table, this field and 28 as 0
//  12  4  ... and northing        22  1  TOPO_FINE
//                                 23  1  the grid (TOPO_GRID_*)
// The grid the samples are on: the map projection whose meters the first sample's place is in
#define TOPO_GRID_NZTM2000	1u	// New Zealand Transverse Mercator 2000 (nav_nz.h)
#define TOPO_MAGIC	"TNTP"
#define TOPO_VERSION	1u
#define TOPO_HEADER	64u
// Where the file starts in the open-firmware flash image: the first sector past the voice prompts' header address
// (docs/spec/open-firmware-cps.md 7.6), so a DMR ID database that fits its first area stays usable beside it
#define TOPO_IMAGE_AT	0x90000u
// The mark: 16 bytes between two blocks, where a DMR ID database's second area would start (image 0xB8000). A
// database written over the file leaves the header but not the mark, and the radio then shows no lines
#define TOPO_MARK_AT	(0xB8000u - TOPO_IMAGE_AT)
#define TOPO_MARK	"TNTP still here."
#define TOPO_MARK_LEN	16u
#define TOPO_BLOCK_MAX	(4u + 2u * TOPO_SUB * TOPO_SUB + (1u + TOPO_SUB * TOPO_SUB) * TOPO_CODE_MAX)	// a block's bytes

typedef struct {
	int32_t west_m, north_m;	// the first base sample's place on the grid
	uint16_t cell_m;		// a base square's side (a fine one's is cell_m / TOPO_RATIO)
	uint8_t step_m;			// a height step: a sample s is s * step_m + step_m / 2 meters
	uint8_t grid;			// TOPO_GRID_*
	uint16_t blocks_x, blocks_y;	// the grid in blocks of TOPO_BASE base squares
} topo_info_t;

// A file is there: the header, its sums, the mark. Checked once, and again after a host has written the flash
// (codeplug_serial() moved: a loader's session ended) or after topo_reset. info may be NULL
bool topo_open(topo_info_t *info);
// Look again at the next topo_open
void topo_reset(void);
// A file is there, read from the flash now and with no state kept: for a task other than the one that draws (the
// DMR ID database asks, whose second area the file's room is)
bool topo_there(void);
// Where the file may be and how much room it has there; false without a flash map
bool topo_room(uint32_t *addr, uint32_t *size);

// The block bx, by (0, 0 at the north-west): which fine tiles it has (the file's mask), and whether it has a base
// tile. False: outside the grid, sea (no block), or unreadable. The block stays the one topo_tile reads
bool topo_block(uint16_t bx, uint16_t by, uint16_t *fine, bool *base);
// One tile's rows, north to south: row n samples, up the row before it (NULL at the first). False to stop
typedef bool (*topo_row_fn)(void *ctx, int y, const uint16_t *up, const uint16_t *row);
// A tile of the block topo_block found last: tile -1 its base tile (TOPO_BASE + 1 samples a side), 0 .. TOPO_SUB *
// TOPO_SUB - 1 a fine one (TOPO_FINE + 1). False: no such tile, or its code is damaged (fn has then had the rows
// before the damage)
bool topo_tile(int tile, topo_row_fn fn, void *ctx);

#endif
