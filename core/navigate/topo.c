// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The height grids' reader (topo.h, docs/spec/navigate.md 9): the file's header and tables, a block's tiles, and a
// tile's code back into rows of heights. The code is read from the flash 64 bytes at a time and three rows are kept,
// so a tile costs no more memory than that however large the grid is. Whatever the flash holds, nothing here reads
// outside the file or writes outside a row: a damaged tile gives wrong heights, never a wrong address.
#include "config.h"
#if CONFIG_NAV_TOPO
#include <string.h>
#include "navigate/topo.h"
#include "storage/storage.h"
#include "codeplug/codeplug.h"
#include "board.h"

// A file as its header gives it
typedef struct {
	uint32_t base, room;		// the flash the file may use
	uint32_t length, data;		// the file's length, and where its tables end
	topo_info_t info;
	uint8_t across, down, sx, sy;	// sheets, and blocks a sheet
} topo_file_t;

// The reader's state: the UI task's alone (topo_there, which other tasks call, keeps none)
static struct {
	bool checked, ok;
	uint32_t serial;		// codeplug_serial() when checked: a host's write session (a loader's) looks again
	topo_file_t f;
	uint16_t sheet;			// the sheet whose table was read last (0xFFFF: none)
	uint32_t table;			// ... and where it is (0: no data)
	// The block topo_block found last: where its codes start, and each one's length (the base tile's, then the
	// fine tiles' by place; 0: none)
	uint32_t codes;
	uint16_t len[1 + TOPO_SUB * TOPO_SUB];
} tp;

// One tile's code as it is read
static struct {
	uint32_t at, end;	// file offsets: the next byte to fetch, the code's end
	uint8_t buf[64];
	uint8_t have, pos;	// bytes fetched, and the next of them
	uint8_t cur, left;	// the byte being read and its bits still to give
	bool bad;		// the code ran out or made no sense
} br;

static uint16_t rows[3][TOPO_N_MAX];
static topo_model_t model;	// (not on the caller's stack: the UI task's is small)

static uint32_t g24(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16); }
static uint32_t g32(const uint8_t *p) { return g24(p) | ((uint32_t)p[3] << 24); }

// A read of a file. No storage lock, as the DMR ID database's lookups take none: nothing in the radio writes here
// (a host's loader does, and what is read meanwhile is thrown away when its session ends), and the driver takes its
// reads and writes one at a time
static bool rd_at(const topo_file_t *f, uint32_t off, void *buf, uint32_t len)
{
	if (off > f->room || len > f->room - off)
		return false;
	return board.flash->read(f->base + off, buf, len);
}

static bool rd(uint32_t off, void *buf, uint32_t len)
{
	return rd_at(&tp.f, off, buf, len);
}

bool topo_room(uint32_t *addr, uint32_t *size)
{
	const hal_flash_map_t *m = board.flash != NULL && board.flash->size != 0 ? board.flash->map : NULL;
	if (m == NULL || m->openfw_end <= m->openfw_flash + TOPO_IMAGE_AT || m->openfw_end > board.flash->size)
		return false;
	*addr = m->openfw_flash + TOPO_IMAGE_AT;
	*size = m->openfw_end - *addr;
	return true;
}

void topo_reset(void)
{
	tp.checked = false;
}

// The file the flash holds, into f: false when there is none
static bool check(topo_file_t *f)
{
	uint8_t h[TOPO_HEADER];
	if (!topo_room(&f->base, &f->room) || f->room < TOPO_HEADER || !rd_at(f, 0, h, sizeof h))
		return false;
	// ... a file of this version, cut into tiles as this build reads them
	if (memcmp(h, TOPO_MAGIC, 4) != 0 || h[4] != TOPO_VERSION || h[18] != TOPO_BASE || h[19] != TOPO_SUB ||
	    h[22] != TOPO_FINE || h[5] == 0)
		return false;
	f->sx = h[16];
	f->sy = h[17];
	f->across = h[20];
	f->down = h[21];
	f->length = g32(h + 24);
	f->data = g32(h + 36);
	uint32_t sheets = (uint32_t)f->across * f->down, mark = g32(h + 32), sum = g32(h + 40);
	if (f->sx == 0 || f->sy == 0 || sheets == 0 || f->length > f->room || f->data > f->length ||
	    f->data < TOPO_HEADER + sheets * 4u)
		return false;
	f->info.cell_m = (uint16_t)(h[6] | (h[7] << 8));
	f->info.step_m = h[5];
	f->info.grid = h[23];
	f->info.west_m = (int32_t)g32(h + 8);
	f->info.north_m = (int32_t)g32(h + 12);
	f->info.blocks_x = (uint16_t)(f->across * f->sx);
	f->info.blocks_y = (uint16_t)(f->down * f->sy);
	if (f->info.cell_m == 0 || f->info.cell_m % TOPO_RATIO != 0)
		return false;
	// The header and the sheet table against their sum (the header's two sums count as 0)
	memset(h + 28, 0, 4);
	memset(h + 40, 0, 4);
	uint32_t crc = storage_crc32(0, h, sizeof h);
	for (uint32_t off = TOPO_HEADER, end = TOPO_HEADER + sheets * 4u; off < end; ) {
		uint32_t n = end - off < sizeof h ? end - off : (uint32_t)sizeof h;
		if (!rd_at(f, off, h, n))
			return false;
		crc = storage_crc32(crc, h, n);
		off += n;
	}
	if (crc != sum)
		return false;
	// The mark, where something written over the file would have landed
	if (mark != 0 && (mark > f->length || f->length - mark < TOPO_MARK_LEN || !rd_at(f, mark, h, TOPO_MARK_LEN) ||
			  memcmp(h, TOPO_MARK, TOPO_MARK_LEN) != 0))
		return false;
	return true;
}

bool topo_there(void)
{
	topo_file_t f;
	return check(&f);
}

bool topo_open(topo_info_t *info)
{
	if (!tp.checked || tp.serial != codeplug_serial()) {
		tp.checked = true;
		tp.serial = codeplug_serial();
		tp.sheet = 0xFFFFu;
		tp.codes = 0;
		tp.ok = check(&tp.f);
	}
	if (tp.ok && info != NULL)
		*info = tp.f.info;
	return tp.ok;
}

// --- Bits, most significant first; zeros once the code has run out ---

static uint32_t bit(void)
{
	if (br.left == 0) {
		if (br.pos >= br.have) {
			uint32_t n = br.end - br.at < sizeof br.buf ? br.end - br.at : (uint32_t)sizeof br.buf;
			if (n == 0 || !rd(br.at, br.buf, n)) {
				br.bad = true;
				return 0;
			}
			br.at += n;
			br.have = (uint8_t)n;
			br.pos = 0;
		}
		br.cur = br.buf[br.pos++];
		br.left = 8;
	}
	br.left--;
	return (br.cur >> br.left) & 1u;
}

static uint32_t bits(int count)
{
	uint32_t v = 0;
	while (count-- > 0)
		v = (v << 1) | bit();
	return v;
}

static uint32_t rice(int k)
{
	uint32_t q = 0;
	while (q < TOPO_ESC && bit() != 0)
		q++;
	return q == TOPO_ESC ? bits(TOPO_ESC_BITS) : (q << k) | bits(k);
}

bool topo_block(uint16_t bx, uint16_t by, uint16_t *fine, bool *base)
{
	tp.codes = 0;
	if (!topo_open(NULL) || bx >= tp.f.info.blocks_x || by >= tp.f.info.blocks_y)
		return false;
	uint8_t b[4 + 2 * TOPO_SUB * TOPO_SUB];
	uint16_t sheet = (uint16_t)((by / tp.f.sy) * tp.f.across + bx / tp.f.sx);
	if (sheet != tp.sheet) {
		if (!rd(TOPO_HEADER + (uint32_t)sheet * 4u, b, 4))
			return false;
		tp.sheet = sheet;
		tp.table = g32(b);
	}
	uint32_t block = (uint32_t)(by % tp.f.sy) * tp.f.sx + bx % tp.f.sx, blocks = (uint32_t)tp.f.sx * tp.f.sy;
	if (tp.table == 0 || tp.table > tp.f.data || tp.f.data - tp.table < (blocks + 1u) * 3u || !rd(tp.table + block * 3u, b, 6))
		return false;
	// The same offset twice is sea. The block before the mark runs to the block after it, so it may seem longer
	// than a block can be by another's length and the mark
	uint32_t at = g24(b), end = g24(b + 3);
	if (at < tp.f.data || end > tp.f.length || end <= at || end - at < 4u || end - at > 2u * TOPO_BLOCK_MAX + TOPO_MARK_LEN ||
	    !rd(at, b, 4))
		return false;
	uint16_t mask = (uint16_t)(b[0] | (b[1] << 8));
	memset(tp.len, 0, sizeof tp.len);
	tp.len[0] = (uint16_t)(b[2] | (b[3] << 8));
	uint32_t n = 0, sum = tp.len[0];
	for (int i = 0; i < TOPO_SUB * TOPO_SUB; i++)
		n += (mask >> i) & 1u;
	if ((mask >> (TOPO_SUB * TOPO_SUB)) != 0 || end - at < 4u + 2u * n || (n != 0 && !rd(at + 4u, b, 2u * n)))
		return false;
	for (uint32_t i = 0, k = 0; i < TOPO_SUB * TOPO_SUB; i++) {
		if (((mask >> i) & 1u) != 0) {
			tp.len[1u + i] = (uint16_t)(b[2u * k] | (b[2u * k + 1u] << 8));
			sum += tp.len[1u + i];
			k++;
		}
	}
	if (sum > end - at - 4u - 2u * n)
		return false;	// its codes would run past it
	tp.codes = at + 4u + 2u * n;
	*fine = mask;
	*base = tp.len[0] != 0;
	return true;
}

bool topo_tile(int tile, topo_row_fn fn, void *ctx)
{
	if (tp.codes == 0 || tile < -1 || tile >= TOPO_SUB * TOPO_SUB || tp.len[tile + 1] == 0)
		return false;
	const int side = tile < 0 ? TOPO_BASE + 1 : TOPO_FINE + 1;
	br.at = tp.codes;
	for (int i = 0; i < tile + 1; i++)
		br.at += tp.len[i];
	br.end = br.at + tp.len[tile + 1];
	br.bad = false;
	br.have = br.pos = br.left = 0;
	topo_model_init(&model, tile >= 0);
	for (int y = 0; y < side; y++) {
		uint16_t *cur = rows[y % 3], *up = rows[(y + 2) % 3], *up2 = rows[(y + 1) % 3];
		int x = 0;
		if (y == 0)
			cur[x++] = (uint16_t)topo_clamp((int)bits(TOPO_RAW_BITS));
		while (x < side) {
			topo_at_t at;
			topo_at(cur, up, up2, x, y, side, &at);
			if (at.model != 0) {
				int count = topo_count_of(rice(topo_k(&model, at.model)));
				cur[x++] = (uint16_t)topo_clamp(at.guess + count * at.unit);
				topo_learn(&model, at.model, topo_abs(count));
				continue;
			}
			// Flat ground inside the tile: a run at that height, to the last sample before the edge or to one
			// that isn't
			int room = side - 1 - x, run = 0;
			bool cut = false;
			while (run < room) {
				int block = 1 << topo_run_bits[model.run];
				if (bit() != 0) {
					if (run + block > room) {
						run = room;	// the edge cut the block short
					} else {
						run += block;
						if (model.run < 31)
							model.run++;
					}
					continue;
				}
				run += (int)bits(topo_run_bits[model.run]);
				if (model.run > 0)
					model.run--;
				cut = true;
				break;
			}
			if (run > room || (cut && run == room)) {
				br.bad = true;	// no code says this: the rest of the tile can't be trusted
				run = room;
				cut = false;
			}
			while (run-- > 0)
				cur[x++] = (uint16_t)at.flat;
			if (cut) {
				// the sample that ended it: not the run's height, so its distance less one, and which way
				uint32_t down = bit();
				int size = (int)rice(topo_k(&model, TOPO_AFTER_RUN));
				cur[x++] = (uint16_t)topo_clamp(down != 0 ? at.flat - size - 1 : at.flat + size + 1);
				topo_learn(&model, TOPO_AFTER_RUN, size);
			}
		}
		if (br.bad)
			return false;
		if (!fn(ctx, y, y != 0 ? up : NULL, cur))
			break;
	}
	return true;
}

#endif
