// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The height grids (core/navigate/topo.c, docs/spec/navigate.md 9) against their encoder (topo_enc.c): tiles of every
// kind of ground through the code and back on both grids (how near what went in, the corners exact, two tiles alike
// along the edge they share), a block's fine tiles kept or not, the file's tables, the checks that say a file is
// there, what a damaged one does, and the DMR ID database's room beside a file (core/codeplug/dmr_iddb.c).
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "board.h"
#include "navigate/topo.h"
#include "codeplug/dmr_iddb.h"
#include "topo_enc.h"

static int failures, checks;

#define CHECK(cond)                                                                                                \
	do {                                                                                                       \
		checks++;                                                                                          \
		if (!(cond)) {                                                                                     \
			failures++;                                                                                \
			printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                     \
		}                                                                                                  \
	} while (0)

static uint32_t cp_serial;	// a host's write session ended: codeplug_serial() moves on
uint32_t codeplug_serial(void) { return cp_serial; }
void storage_lock(void) { }
void storage_unlock(void) { }
void storage_quick_lock(void) { }
void storage_quick_unlock(void) { }

// A data flash with the open-firmware flash image at 0x20000: the file's room starts TOPO_IMAGE_AT into it
#define FLASH_SIZE	0x400000u
#define IMAGE		0x020000u
static uint8_t *flash;
static uint32_t reads, read_bytes;

static bool fl_read(uint32_t addr, void *buf, uint32_t len)
{
	if (addr > FLASH_SIZE || len > FLASH_SIZE - addr)
		return false;
	memcpy(buf, flash + addr, len);
	reads++;
	read_bytes += len;
	return true;
}

static const hal_flash_map_t map = { .openfw_flash = IMAGE, .openfw_end = FLASH_SIZE };
static const hal_flash_t fl = { .size = FLASH_SIZE, .erase_size = 4096, .read = fl_read, .map = &map };
const board_t board = { .name = "test", .flash = &fl };

static uint32_t seed = 12345;
static uint32_t rnd(void)
{
	seed = seed * 1664525u + 1013904223u;
	return seed >> 8;
}

// Ground of a kind at a fine sample: kind 0 sea, 1 a plain with a river terrace, 2 rolling hills, 3 steep ranges
// with noise, 4 every sample its own (the worst the code can meet), 5 a cliff from 0 to the highest sample
static uint16_t ground(int kind, int x, int y)
{
	double v;
	switch (kind) {
	case 0: return 0;
	case 1: v = 3 + (x > 70 ? 2 : 0) + (y % 97 == 0 ? 1 : 0); break;
	case 2: v = 60 + 40 * sin(x / 23.0) * cos(y / 31.0) + 15 * sin((x + y) / 7.0); break;
	case 3: v = 220 + 180 * sin(x / 9.0) * sin(y / 11.0) + 60 * cos((x - y) / 5.0) + (double)(rnd() % 5); break;
	case 4: return (uint16_t)(rnd() % (TOPO_MAX + 1));
	default: return (uint16_t)(x > 77 ? TOPO_MAX : 0);
	}
	return (uint16_t)(v < 0 ? 0 : v);
}

// A DMR ID database's header (format N, records of 3 + 12 bytes) at area 1's start, with so many records
static void iddb_header(uint32_t count)
{
	uint8_t *h = flash + IMAGE + 0x30000u;
	memset(h, 0xFF, 12);
	h[0] = 'I';
	h[1] = 'd';
	h[2] = 'N';
	h[3] = 0x4A + 15;
	h[4] = 1;
	h[8] = (uint8_t)count;
	h[9] = (uint8_t)(count >> 8);
	h[10] = (uint8_t)(count >> 16);
	h[11] = (uint8_t)(count >> 24);
	cp_serial++;	// (a codeplug write: the database looks again)
}

typedef struct {
	const uint16_t *want;	// the tile's samples
	int side, rows;
	bool same, order;
} seen_t;

static bool see(void *ctx, int y, const uint16_t *up, const uint16_t *row)
{
	seen_t *s = ctx;
	s->order = s->order && y == s->rows && (y == 0) == (up == NULL);
	s->same = s->same && memcmp(row, s->want + y * s->side, (size_t)s->side * sizeof row[0]) == 0;
	if (up != NULL)
		s->same = s->same && memcmp(up, s->want + (y - 1) * s->side, (size_t)s->side * sizeof up[0]) == 0;
	s->rows++;
	return true;
}

static bool stop_at_3(void *ctx, int y, const uint16_t *up, const uint16_t *row)
{
	(void)up;
	(void)row;
	*(int *)ctx = y;
	return y < 3;
}

// Sheets of 4 x 4 blocks, 3 across and 2 down: one of each kind of ground
#define BX	4
#define BY	4
#define ACROSS	3
#define DOWN	2
#define BW	(BX * TOPO_BASE + 1)			// a sheet's base samples a row
#define BH	(BY * TOPO_BASE + 1)
#define FW	(BX * TOPO_BASE * TOPO_RATIO + 1)	// ... and its fine ones
#define FH	(BY * TOPO_BASE * TOPO_RATIO + 1)
#define KW	(BX * TOPO_SUB)				// fine tiles a row
#define KH	(BY * TOPO_SUB)

static uint16_t base[ACROSS * DOWN][BW * BH], fine[ACROSS * DOWN][FW * FH];
static uint16_t base_back[ACROSS * DOWN][BW * BH], fine_back[ACROSS * DOWN][FW * FH];	// as they come back
static uint8_t keep[ACROSS * DOWN][KW * KH];

// The tile of block bx, by: -1 the base tile, else a fine one. False: all sea
static bool tile_of(int bx, int by, int tile, uint16_t *t, int *side)
{
	int s = (by / BY) * ACROSS + bx / BX, i = bx % BX, j = by % BY;
	bool land = false;
	*side = tile < 0 ? TOPO_BASE + 1 : TOPO_FINE + 1;
	for (int y = 0; y < *side; y++) {
		for (int x = 0; x < *side; x++) {
			uint16_t v = tile < 0 ? base[s][(j * TOPO_BASE + y) * BW + i * TOPO_BASE + x] :
				     fine[s][((j * TOPO_SUB + tile / TOPO_SUB) * TOPO_FINE + y) * FW +
					     (i * TOPO_SUB + tile % TOPO_SUB) * TOPO_FINE + x];
			t[y * *side + x] = v;
			land = land || v != 0;
		}
	}
	return land;
}

static bool kept(int bx, int by, int tile)
{
	int s = (by / BY) * ACROSS + bx / BX;
	return keep[s][((by % BY) * TOPO_SUB + tile / TOPO_SUB) * KW + (bx % BX) * TOPO_SUB + tile % TOPO_SUB] != 0;
}

int main(void)
{
	flash = malloc(FLASH_SIZE);
	memset(flash, 0xFF, FLASH_SIZE);
	uint32_t addr, room;
	CHECK(topo_room(&addr, &room) && addr == IMAGE + TOPO_IMAGE_AT && room == FLASH_SIZE - addr);
	// Nothing there: no file
	uint16_t mask;
	bool has_base;
	CHECK(!topo_open(NULL) && !topo_there() && !topo_block(0, 0, &mask, &has_base) && !topo_tile(-1, see, NULL));
	// ... and a DMR ID database has both its areas: 17,000 records fit the first (256 KB), 100,000 need the second
	iddb_header(17000);
	CHECK(dmr_iddb_count() == 17000);
	iddb_header(100000);
	CHECK(dmr_iddb_count() == 100000);

	// Six sheets, one of each kind of ground; sheet 0 is sea and takes no room. The fine tiles kept: every other one
	// (a chequer), but all of them on the hills' sheet and the noise's, and none on the plain's
	const topo_pack_info_t info = { 1660080, 6269920, 160, 5, TOPO_GRID_NZTM2000, BX, BY, ACROSS, DOWN };
	topo_pack_t *p = topo_pack_new(&info);
	CHECK(p != NULL);
	for (int s = 0; s < ACROSS * DOWN; s++) {
		for (int y = 0; y < FH; y++)
			for (int x = 0; x < FW; x++)
				fine[s][y * FW + x] = ground(s, x, y);
		for (int y = 0; y < BH; y++)
			for (int x = 0; x < BW; x++)
				base[s][y * BW + x] = s == 4 ? ground(4, x, y) : fine[s][y * TOPO_RATIO * FW + x * TOPO_RATIO];
		for (int k = 0; k < KW * KH; k++)
			keep[s][k] = s == 2 || s == 4 ? 1 : s == 1 ? 0 : (uint8_t)((k / KW + k % KW) % 2);
		CHECK(topo_pack_sheet(p, s % ACROSS, s / ACROSS, base[s], fine[s], keep[s]));
	}
	CHECK(!topo_pack_sheet(p, ACROSS, 0, base[0], fine[0], keep[0]) && !topo_pack_sheet(p, 0, DOWN, base[0], fine[0], keep[0]));
	size_t len = 0;
	uint8_t *file = topo_pack_finish(p, &len);
	CHECK(file != NULL && len > TOPO_HEADER && len < room);
	memcpy(flash + addr, file, len);
	topo_reset();

	topo_info_t ti;
	CHECK(topo_open(&ti) && topo_there());
	// The file is where the database's second area would be: a database that needs that area is none now (its
	// records there are the file's bytes), one within the first area stays
	cp_serial++;
	CHECK(dmr_iddb_count() == 0);
	iddb_header(17000);
	CHECK(dmr_iddb_count() == 17000 && topo_open(NULL));
	CHECK(ti.west_m == 1660080 && ti.north_m == 6269920 && ti.cell_m == 160 && ti.step_m == 5 && ti.grid == TOPO_GRID_NZTM2000);
	CHECK(ti.blocks_x == ACROSS * BX && ti.blocks_y == DOWN * BY);

	// Every block has the tiles it was given, and each comes back as the encoder says the radio reads it, row after
	// row with the row before it: within half a unit of what went in, the corners and flat ground exactly. Two
	// tiles side by side come back with the same samples along the edge they share
	size_t by_kind[ACROSS * DOWN] = { 0 }, n_kind[ACROSS * DOWN] = { 0 };
	int fine_seen = 0, fine_absent = 0, shared = 0, off_most = 0;
	memset(base_back, 0xFF, sizeof base_back);
	memset(fine_back, 0xFF, sizeof fine_back);
	for (int by = 0; by < ti.blocks_y; by++) {
		for (int bx = 0; bx < ti.blocks_x; bx++) {
			static uint16_t t[TOPO_N_MAX * TOPO_N_MAX], back[TOPO_N_MAX * TOPO_N_MAX];
			static uint8_t code[TOPO_CODE_MAX];
			int kind = (by / BY) * ACROSS + bx / BX, side;
			bool base_land = tile_of(bx, by, -1, t, &side), any = base_land;
			for (int k = 0; k < TOPO_SUB * TOPO_SUB; k++)
				any = any || (kept(bx, by, k) && tile_of(bx, by, k, t, &side));
			bool got = topo_block((uint16_t)bx, (uint16_t)by, &mask, &has_base);
			if (!any) {
				CHECK(!got && !topo_tile(-1, see, NULL));	// sea (all of sheet 0, the cliff's foot): no block
				continue;
			}
			CHECK(got && has_base == base_land);
			for (int k = -1; k < TOPO_SUB * TOPO_SUB; k++) {
				bool land = tile_of(bx, by, k, t, &side), want = land && (k < 0 || kept(bx, by, k));
				seen_t s = { back, side, 0, true, true };
				if (k >= 0)
					CHECK((((mask >> k) & 1u) != 0) == want);
				if (!want) {
					CHECK(!topo_tile(k, see, &s) && s.rows == 0);
					fine_absent += k >= 0;
					continue;
				}
				size_t bytes = topo_enc_tile(t, side, code, sizeof code, back);
				CHECK(bytes != 0 && topo_tile(k, see, &s) && s.rows == side && s.same && s.order);
				fine_seen += k >= 0;
				if (k >= 0) {
					by_kind[kind] += bytes;
					n_kind[kind]++;
				}
				// ... how far from what went in, and the same along a shared edge as the tile before had it
				bool near = true, exact = true, joined = true;
				uint16_t *all = k < 0 ? base_back[kind] : fine_back[kind];
				int w = k < 0 ? BW : FW, x0 = bx % BX * (k < 0 ? TOPO_BASE : TOPO_SUB * TOPO_FINE) + (k < 0 ? 0 : k % TOPO_SUB * TOPO_FINE);
				int y0 = by % BY * (k < 0 ? TOPO_BASE : TOPO_SUB * TOPO_FINE) + (k < 0 ? 0 : k / TOPO_SUB * TOPO_FINE);
				for (int y = 0; y < side; y++) {
					for (int x = 0; x < side; x++) {
						int off = abs(back[y * side + x] - t[y * side + x]);
						bool corner = (x == 0 || x == side - 1) && (y == 0 || y == side - 1);
						off_most = off > off_most ? off : off_most;
						near = near && off <= TOPO_UNIT_MAX / 2;
						exact = exact && (!corner || off == 0);
						uint16_t *was = &all[(y0 + y) * w + x0 + x];
						if (*was != 0xFFFF) {
							joined = joined && *was == back[y * side + x];
							shared++;
						}
						*was = back[y * side + x];
					}
				}
				CHECK(near && exact && joined);
			}
		}
	}
	CHECK(fine_seen > 300 && fine_absent > 200 && shared > 15000 && off_most == TOPO_UNIT_MAX / 2);
	printf("topo: bytes a fine tile: hills %zu, ranges %zu, noise %zu, cliff %zu\n", by_kind[2] / n_kind[2], by_kind[3] / n_kind[3],
	       by_kind[4] / n_kind[4], by_kind[5] / n_kind[5]);
	// Hills cost about two bits a sample. Noise, every sample rough ground and so kept to within 4, costs less than
	// its own 12 bits a sample would (1014 bytes a tile), and never more than a tile's room
	CHECK(by_kind[2] / n_kind[2] < 250 && by_kind[4] / n_kind[4] > 600 && by_kind[4] / n_kind[4] < 1014);
	// Outside the grid
	CHECK(!topo_block(ti.blocks_x, 0, &mask, &has_base) && !topo_block(0, ti.blocks_y, &mask, &has_base));
	// ... and with no block found, no tile
	CHECK(!topo_tile(-1, see, NULL) && !topo_tile(0, see, NULL));
	// A reader that has seen enough stops the tile
	int last = -1;
	CHECK(topo_block(BX, 0, &mask, &has_base) && topo_tile(-1, stop_at_3, &last) && last == 3);
	// A tile is read in pieces of 64 bytes at most, and only its own code
	static uint16_t t3[TOPO_N_MAX * TOPO_N_MAX], in[TOPO_N_MAX * TOPO_N_MAX];
	static uint8_t code3[TOPO_CODE_MAX];
	int side3;
	CHECK(topo_block(2 * BX, 0, &mask, &has_base) && mask == 0x1FFu && tile_of(2 * BX, 0, 0, in, &side3));
	CHECK(topo_enc_tile(in, side3, code3, sizeof code3, t3) != 0);
	reads = read_bytes = 0;
	seen_t s3 = { t3, side3, 0, true, true };
	CHECK(topo_tile(0, see, &s3) && s3.same && s3.rows == side3 && reads >= 1 && read_bytes < 1024u);

	// The file's own sum, as a loader checks what it wrote: CRC-32 of the file with the field as 0
	uint32_t want = (uint32_t)file[28] | ((uint32_t)file[29] << 8) | ((uint32_t)file[30] << 16) | ((uint32_t)file[31] << 24);
	memset(file + 28, 0, 4);
	uint32_t crc = 0xFFFFFFFFu;
	for (size_t i = 0; i < len; i++) {
		crc ^= file[i];
		for (int k = 0; k < 8; k++)
			crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
	}
	CHECK(~crc == want);

	// Damage. A byte of the header or the sheet table changed: no file. The mark gone (what a DMR ID database written
	// over the file's second part does): no file. Each put back: a file again
	static const uint32_t spots[] = { 5, 9, 17, 18, 21, 23, 24, 36, TOPO_HEADER + 4, TOPO_HEADER + 4 * ACROSS * DOWN - 1 };
	for (size_t i = 0; i < sizeof spots / sizeof spots[0]; i++) {
		flash[addr + spots[i]] ^= 0x10;
		topo_reset();
		CHECK(!topo_open(NULL));
		flash[addr + spots[i]] ^= 0x10;
	}
	uint32_t mark = (uint32_t)flash[addr + 32] | ((uint32_t)flash[addr + 33] << 8) | ((uint32_t)flash[addr + 34] << 16);
	CHECK(len > TOPO_MARK_AT && mark >= TOPO_MARK_AT && mark < TOPO_MARK_AT + TOPO_BLOCK_MAX);
	CHECK(memcmp(flash + addr + mark, TOPO_MARK, TOPO_MARK_LEN) == 0);
	// ... which the reader sees once the host's session has ended (codeplug_serial() moved), not before; and the
	// database that was written over the file has its second area again
	topo_reset();
	CHECK(topo_open(NULL));
	flash[addr + mark + 3] = 0;
	CHECK(topo_open(NULL) && !topo_there());
	iddb_header(100000);
	CHECK(!topo_open(NULL) && dmr_iddb_count() == 100000);
	flash[addr + mark + 3] = (uint8_t)TOPO_MARK[3];
	iddb_header(17000);
	CHECK(topo_open(NULL) && topo_there() && dmr_iddb_count() == 17000);
	// A block's bytes replaced by noise, by zeros and by ones: whatever comes back, the reader stays inside the file
	// and its rows (the test runs under ASan and UBSan too), and afterwards the block is as it was
	uint32_t table = (uint32_t)flash[addr + TOPO_HEADER + 4 * 2] | ((uint32_t)flash[addr + TOPO_HEADER + 4 * 2 + 1] << 8) |
			 ((uint32_t)flash[addr + TOPO_HEADER + 4 * 2 + 2] << 16);
	const uint8_t *e = flash + addr + table;
	uint32_t from = (uint32_t)e[0] | ((uint32_t)e[1] << 8) | ((uint32_t)e[2] << 16);
	uint32_t to = (uint32_t)e[3] | ((uint32_t)e[4] << 8) | ((uint32_t)e[5] << 16);
	CHECK(to > from && to - from < TOPO_BLOCK_MAX);
	uint8_t *held = malloc(to - from);
	memcpy(held, flash + addr + from, to - from);
	for (int kind = 0; kind < 6; kind++) {
		// the whole block, or its codes alone under the lengths it had
		for (uint32_t i = from + (kind >= 3 ? 4u + 2u * TOPO_SUB * TOPO_SUB : 0u); i < to; i++)
			flash[addr + i] = kind % 3 == 0 ? (uint8_t)rnd() : kind % 3 == 1 ? 0x00 : 0xFF;
		if (topo_block(2 * BX, 0, &mask, &has_base)) {
			for (int k = -1; k < TOPO_SUB * TOPO_SUB; k++) {
				seen_t s = { t3, k < 0 ? TOPO_BASE + 1 : TOPO_FINE + 1, 0, true, true };
				(void)topo_tile(k, see, &s);
				CHECK(s.rows <= s.side);
			}
		}
		memcpy(flash + addr + from, held, to - from);
	}
	free(held);
	static uint16_t t4[TOPO_N_MAX * TOPO_N_MAX];
	int side4;
	CHECK(tile_of(2 * BX, 0, -1, in, &side4) && topo_enc_tile(in, side4, code3, sizeof code3, t4) != 0);
	seen_t s4 = { t4, side4, 0, true, true };
	CHECK(topo_block(2 * BX, 0, &mask, &has_base) && topo_tile(-1, see, &s4) && s4.same && s4.rows == side4);
	// ... and a table entry that points past the file's end, or backwards: no block
	uint8_t e6[6];
	memcpy(e6, flash + addr + table, 6);
	flash[addr + table + 5] = 0xFF;
	CHECK(!topo_block(2 * BX, 0, &mask, &has_base));
	memcpy(flash + addr + table, e6, 6);
	flash[addr + table + 2] = 0x7F;
	CHECK(!topo_block(2 * BX, 0, &mask, &has_base));
	memcpy(flash + addr + table, e6, 6);
	CHECK(topo_block(2 * BX, 0, &mask, &has_base));
	// A block whose lengths say more than it holds: no block
	uint8_t l2[2];
	memcpy(l2, flash + addr + from + 2, 2);
	flash[addr + from + 2] = 0xFF;
	flash[addr + from + 3] = 0xFF;
	CHECK(!topo_block(2 * BX, 0, &mask, &has_base));
	memcpy(flash + addr + from + 2, l2, 2);
	CHECK(topo_block(2 * BX, 0, &mask, &has_base));

	free(file);
	printf("# %s topoTest: %d checks, %d failures\n", failures ? "FAILED" : "PASSED", checks, failures);
	return failures ? 1 : 0;
}
