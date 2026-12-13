// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// topoTool: sheets of heights into the file the radio's map reads its contour lines from (topo_enc.h,
// docs/spec/navigate.md 9). tools/gen_topo.py makes the sheets and runs this.
//
//   topoTool pack OUT GRID WEST NORTH CELL STEP BX BY ACROSS DOWN < LIST
//       GRID: the map projection (1: New Zealand Transverse Mercator 2000). WEST, NORTH: the first base sample's
//       easting and northing on it, meters. CELL: a base square's side, meters. STEP: a sample's unit of height,
//       meters. BX, BY: a sheet in blocks. ACROSS, DOWN: sheets.
//       LIST: a line a sheet, "COL ROW BASE FINE KEEP", three files: BASE and FINE hold the sheet's samples on the
//       two grids, 16 bits each, little-endian, rows north to south (BY * 15 + 1 rows of BX * 15 + 1; BY * 75 + 1 rows
//       of BX * 75 + 1; the last row and column are the next sheets' first). KEEP holds a byte a fine tile (BY * 3 rows
//       of BX * 3): nonzero for the tiles to keep
//   topoTool info FILE
//       the header, and how the bytes are spent
//   topoTool near
//       where the fine grid is wanted, as gen_topo.py's --near takes it: the built-in basemap's tracks (a point every
//       100 m or so along each) and huts, a "latitude,longitude" line each
//   topoTool check FILE
//       every tile read back with the radio's own reader (core/navigate/topo.c) from a flash that holds the file:
//       exit status 1 when the reader finds no file there or a tile's code is damaged
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "board.h"
#include "topo_enc.h"
#include "navigate/topo.h"
#include "navigate/basemap.h"

// check: a data flash that holds only the file, the open-firmware flash image at its start (as the radio's reader
// finds it), and what else that reader links to
static uint8_t *flash;
static uint32_t flash_size;
static bool fl_read(uint32_t addr, void *buf, uint32_t len)
{
	if (addr > flash_size || len > flash_size - addr)
		return false;
	memcpy(buf, flash + addr, len);
	return true;
}
static hal_flash_map_t map;
static hal_flash_t fl = { .erase_size = 4096, .read = fl_read, .map = &map };
const board_t board = { .name = "topoTool", .flash = &fl };
uint32_t codeplug_serial(void) { return 0; }
uint32_t storage_crc32(uint32_t crc, const void *buf, uint32_t len)
{
	const uint8_t *b = buf;
	crc = ~crc;
	while (len-- > 0) {
		crc ^= *b++;
		for (int k = 0; k < 8; k++)
			crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
	}
	return ~crc;
}

static uint32_t g16(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8); }
static uint32_t g24(const uint8_t *p) { return g16(p) | ((uint32_t)p[2] << 16); }
static uint32_t g32(const uint8_t *p) { return g24(p) | ((uint32_t)p[3] << 24); }

// A file of n samples (or bytes when wide is 1) into out
static bool load(const char *path, size_t n, int wide, uint16_t *out16, uint8_t *out8)
{
	FILE *f = fopen(path, "rb");
	uint8_t *raw = malloc(n * (size_t)wide);
	bool ok = f != NULL && raw != NULL && fread(raw, (size_t)wide, n, f) == n && fgetc(f) == EOF;
	if (ok) {
		for (size_t i = 0; i < n; i++) {
			if (wide == 2)
				out16[i] = (uint16_t)g16(raw + 2 * i);
			else
				out8[i] = raw[i];
		}
	} else {
		fprintf(stderr, "topoTool: %s: not %zu %s\n", path, n, wide == 2 ? "samples" : "bytes");
	}
	if (f != NULL)
		fclose(f);
	free(raw);
	return ok;
}

static int pack(int argc, char **argv)
{
	if (argc != 12) {
		fprintf(stderr, "usage: topoTool pack OUT GRID WEST NORTH CELL STEP BX BY ACROSS DOWN < LIST\n");
		return 2;
	}
	topo_pack_info_t info = {
		.grid = (uint8_t)atoi(argv[3]), .west_m = atoi(argv[4]), .north_m = atoi(argv[5]), .cell_m = (uint16_t)atoi(argv[6]),
		.step_m = (uint8_t)atoi(argv[7]), .bx = (uint8_t)atoi(argv[8]), .by = (uint8_t)atoi(argv[9]),
		.across = (uint8_t)atoi(argv[10]), .down = (uint8_t)atoi(argv[11]),
	};
	topo_pack_t *p = topo_pack_new(&info);
	if (p == NULL) {
		fprintf(stderr, "topoTool: a base square must be %d fine ones, and a sheet whole blocks\n", TOPO_RATIO);
		return 2;
	}
	size_t nb = (size_t)(info.bx * TOPO_BASE + 1) * (size_t)(info.by * TOPO_BASE + 1);
	size_t nf = (size_t)(info.bx * TOPO_BASE * TOPO_RATIO + 1) * (size_t)(info.by * TOPO_BASE * TOPO_RATIO + 1);
	size_t nk = (size_t)(info.bx * TOPO_SUB) * (size_t)(info.by * TOPO_SUB);
	uint16_t *base = malloc(nb * sizeof *base), *fine = malloc(nf * sizeof *fine);
	uint8_t *keep = malloc(nk);
	char line[3100], pb[1000], pf[1000], pk[1000];
	int col, row, sheets = 0;
	while (base != NULL && fine != NULL && keep != NULL && fgets(line, sizeof line, stdin) != NULL) {
		if (sscanf(line, "%d %d %999s %999s %999s", &col, &row, pb, pf, pk) != 5)
			continue;
		if (!load(pb, nb, 2, base, NULL) || !load(pf, nf, 2, fine, NULL) || !load(pk, nk, 1, NULL, keep))
			return 1;
		if (!topo_pack_sheet(p, col, row, base, fine, keep)) {
			fprintf(stderr, "topoTool: sheet %d, %d is outside the grid\n", col, row);
			return 1;
		}
		sheets++;
	}
	size_t len = 0;
	uint8_t *file = topo_pack_finish(p, &len);
	FILE *o = file != NULL ? fopen(argv[2], "wb") : NULL;
	if (o == NULL || fwrite(file, 1, len, o) != len || fclose(o) != 0) {
		fprintf(stderr, "topoTool: can't write %s (or the file passes 16 MB)\n", argv[2]);
		return 1;
	}
	printf("%s: %zu bytes from %d sheets\n", argv[2], len, sheets);
	free(file);
	free(base);
	free(fine);
	free(keep);
	return 0;
}

static int info(const char *path)
{
	FILE *f = fopen(path, "rb");
	if (f == NULL) {
		fprintf(stderr, "topoTool: can't read %s\n", path);
		return 1;
	}
	fseek(f, 0, SEEK_END);
	long size = ftell(f);
	fseek(f, 0, SEEK_SET);
	uint8_t *b = malloc((size_t)size);
	if (b == NULL || fread(b, 1, (size_t)size, f) != (size_t)size || size < (long)TOPO_HEADER || memcmp(b, TOPO_MAGIC, 4) != 0) {
		fprintf(stderr, "topoTool: %s is not a height grid file\n", path);
		return 1;
	}
	fclose(f);
	uint32_t sheets = (uint32_t)b[20] * b[21], blocks = (uint32_t)b[16] * b[17];
	uint32_t with = 0, land = 0, n_base = 0, n_fine = 0, heads = 0;
	uint64_t bytes_base = 0, bytes_fine = 0;
	for (uint32_t s = 0; s < sheets; s++) {
		uint32_t t = g32(b + TOPO_HEADER + s * 4u);
		if (t == 0)
			continue;
		with++;
		for (uint32_t i = 0; i < blocks; i++) {
			uint32_t at = g24(b + t + i * 3u), to = g24(b + t + (i + 1u) * 3u);
			if (to <= at)
				continue;
			land++;
			uint32_t mask = g16(b + at), k = 0;
			n_base += g16(b + at + 2) != 0;
			bytes_base += g16(b + at + 2);
			for (int j = 0; j < TOPO_SUB * TOPO_SUB; j++) {
				if (((mask >> j) & 1u) != 0) {
					n_fine++;
					bytes_fine += g16(b + at + 4u + 2u * k++);
				}
			}
			heads += 4u + 2u * k;
		}
	}
	printf("version %u, grid %u; base squares of %u m, fine ones of %u m, heights in steps of %u m\n", b[4], b[23], g16(b + 6),
	       g16(b + 6) / TOPO_RATIO, b[5]);
	printf("first base sample at E %d N %d; %u x %u sheets of %u x %u blocks of %u m\n", (int32_t)g32(b + 8), (int32_t)g32(b + 12), b[20],
	       b[21], b[16], b[17], g16(b + 6) * b[18]);
	printf("%u sheets and %u blocks with data\n", with, land);
	printf("base tiles: %u, %llu bytes (%.0f km2)\n", n_base, (unsigned long long)bytes_base,
	       n_base * (double)(g16(b + 6) * b[18]) * (g16(b + 6) * b[18]) / 1e6);
	printf("fine tiles: %u, %llu bytes (%.0f km2)\n", n_fine, (unsigned long long)bytes_fine,
	       n_fine * (double)(g16(b + 6) * b[18] / b[19]) * (g16(b + 6) * b[18] / b[19]) / 1e6);
	printf("%u bytes in all: tables %u, the blocks' lengths %u; the mark at %u\n", g32(b + 24), g32(b + 36), heads, g32(b + 32));
	int whole = g32(b + 24) == (uint32_t)size ? 0 : 1;
	free(b);
	return whole;
}

typedef struct {
	uint32_t rows;
	int side;	// the samples in a row of the tile being read
	uint16_t high;
	uint32_t crc;	// of every sample read, in order: two readers that agree on it read the file alike
} seen_t;

static bool see(void *ctx, int y, const uint16_t *up, const uint16_t *row)
{
	seen_t *s = ctx;
	(void)up;
	(void)y;
	for (int x = 0; x < s->side; x++) {
		uint8_t le[2] = { (uint8_t)row[x], (uint8_t)(row[x] >> 8) };
		s->high = row[x] > s->high ? row[x] : s->high;
		s->crc = storage_crc32(s->crc, le, 2);
	}
	s->rows++;
	return true;
}

static int check(const char *path)
{
	FILE *f = fopen(path, "rb");
	if (f == NULL) {
		fprintf(stderr, "topoTool: can't read %s\n", path);
		return 1;
	}
	fseek(f, 0, SEEK_END);
	long size = ftell(f);
	fseek(f, 0, SEEK_SET);
	flash_size = TOPO_IMAGE_AT + (uint32_t)size;
	flash = malloc(flash_size);
	if (flash == NULL || fread(flash + TOPO_IMAGE_AT, 1, (size_t)size, f) != (size_t)size)
		return 1;
	fclose(f);
	memset(flash, 0xFF, TOPO_IMAGE_AT);
	fl.size = flash_size;
	map.openfw_end = flash_size;
	topo_info_t ti;
	if (!topo_open(&ti) || !topo_there()) {
		fprintf(stderr, "topoTool: %s: the radio's reader finds no height grids in it\n", path);
		return 1;
	}
	uint32_t blocks = 0, base = 0, fine = 0, bad = 0;
	seen_t s = { 0, 0, 0, 0 };
	for (uint16_t by = 0; by < ti.blocks_y; by++) {
		for (uint16_t bx = 0; bx < ti.blocks_x; bx++) {
			uint16_t mask;
			bool has_base;
			if (!topo_block(bx, by, &mask, &has_base))
				continue;
			blocks++;
			for (int k = -1; k < TOPO_SUB * TOPO_SUB; k++) {
				if (k < 0 ? !has_base : ((mask >> k) & 1u) == 0)
					continue;
				uint32_t before = s.rows;
				s.side = k < 0 ? TOPO_BASE + 1 : TOPO_FINE + 1;
				if (!topo_tile(k, see, &s) || s.rows - before != (uint32_t)s.side) {
					if (bad++ < 10)
						fprintf(stderr, "topoTool: block %u, %u: tile %d is damaged\n", bx, by, k);
					continue;
				}
				base += k < 0;
				fine += k >= 0;
			}
		}
	}
	printf("%s: the radio's reader has %u blocks, %u base tiles and %u fine tiles; the highest sample %u m; the samples' "
	       "CRC-32 %08X\n", path, blocks, base, fine, s.high * ti.step_m, (unsigned)s.crc);
	free(flash);
	return bad != 0;
}

// near: a track's vertices as they come, and the way between two of them in pieces of 100 m at most
static int32_t near_lat, near_lon;
static unsigned long near_n;

static void near_put(double lat, double lon)
{
	printf("%.5f,%.5f\n", lat / 1e7, lon / 1e7);
	near_n++;
}

static bool near_vertex(uint8_t kind, bool first, int32_t lat, int32_t lon, void *ctx)
{
	(void)kind;
	(void)ctx;
	if (first) {
		near_put(lat, lon);
	} else {
		double north = (lat - near_lat) / 1e7 * 111195.0, east = (lon - near_lon) / 1e7 * 111195.0 * cos(lat / 1e7 * 3.14159265358979 / 180);
		int pieces = (int)(sqrt(north * north + east * east) / 100.0) + 1;
		for (int k = 1; k <= pieces; k++)
			near_put(near_lat + (double)(lat - near_lat) * k / pieces, near_lon + (double)(lon - near_lon) * k / pieces);
	}
	near_lat = lat;
	near_lon = lon;
	return true;
}

static bool near_hut(const bm_point_t *p, void *ctx)
{
	(void)ctx;
	if (p->kind == BM_HUT)
		near_put(p->lat, p->lon);
	return true;
}

static int near(void)
{
	const bm_box_t all = { -480000000, 1650000000, -330000000, 1800000000 };	// New Zealand, and room to spare
	if (!basemap_ok()) {
		fprintf(stderr, "topoTool: no basemap in this build\n");
		return 1;
	}
	printf("# The built-in basemap's tracks, a point every 100 m or so, and its huts (topoTool near)\n");
	basemap_lines(&all, BM_CLASS_MAX, BM_KIND(BM_TRACK), near_vertex, NULL);
	unsigned long tracks = near_n;
	basemap_points(&all, BM_CLASS_MAX, near_hut, NULL);
	fprintf(stderr, "topoTool: %lu points along the tracks, %lu huts\n", tracks, near_n - tracks);
	return 0;
}

int main(int argc, char **argv)
{
	if (argc >= 2 && strcmp(argv[1], "pack") == 0)
		return pack(argc, argv);
	if (argc == 3 && strcmp(argv[1], "info") == 0)
		return info(argv[2]);
	if (argc == 3 && strcmp(argv[1], "check") == 0)
		return check(argv[2]);
	if (argc == 2 && strcmp(argv[1], "near") == 0)
		return near();
	fprintf(stderr, "usage: topoTool pack OUT GRID WEST NORTH CELL STEP BX BY ACROSS DOWN < LIST\n       topoTool info FILE\n"
		"       topoTool check FILE\n       topoTool near\n");
	return 2;
}
