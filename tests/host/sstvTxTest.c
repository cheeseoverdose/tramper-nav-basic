// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
/*
 * Host tests for SSTV transmit (core/sstv/sstv_tx.c, docs/spec/sstv.md 6): every mode sent from a test pattern and
 * received again by the radio's own decoder (sstv.c), clean and through noise; the VIS header; the length; the
 * preview rows; the FSK ID's bits; a source that falls behind; the stream layout and the 6-bit packing.
 *
 *   make -C tests/host sstvTxTest && tests/host/sstvTxTest [--pgm DIR]   (--pgm: each mode decoded, as PGM pictures)
 *   tests/host/sstvTxTest --wav MODE PATTERN FILE   one transmission as a WAV (sstv_mode_t, sstv_pat_t numbers)
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "sstv/sstv.h"
#include "sstv/sstv_tx.h"


static const char *const pat_names[SSTV_PAT_COUNT] = { "bars", "gray", "grid" };
static int failures, checks;
#define CHECK(cond, ...) do { checks++; if (!(cond)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
	printf(__VA_ARGS__); printf("\n"); } } while (0)

#define OUT_W	240u
static uint8_t got[512][OUT_W];		// the decoder's rows
static uint16_t got_rows;
static uint8_t prev[512][OUT_W];	// the transmitter's preview rows
static uint16_t prev_rows, prev_last;
static const char *pgm_dir;

static void on_row(void *ctx, uint16_t row, const uint8_t *gray, uint16_t w)
{
	(void)ctx;
	if (row < 512) {
		memcpy(got[row], gray, w);
		if (row + 1u > got_rows)
			got_rows = (uint16_t)(row + 1u);
	}
}

static void on_preview(void *ctx, uint16_t line, const uint8_t *gray, uint16_t w)
{
	(void)ctx;
	if (line < 512)
		memcpy(prev[line], gray, w);
	prev_rows++;
	prev_last = line;
}

// The gray the decoder makes of the pattern at output pixel (x, row): the RGB modes' red, green and blue weighted as
// luminance, the others' luminance
static uint8_t expect(const sstv_pat_src_t *p, uint16_t x, uint16_t row, uint16_t rows)
{
	sstv_pat_src_t q = *p;
	uint16_t lines = sstv_tx_lines(p->mode);
	uint16_t line = (uint16_t)((uint32_t)row * lines / rows);
	uint16_t w = sstv_modes[p->mode].width;
	uint16_t px = (uint16_t)(((uint32_t)x * w + w / 2u) / OUT_W);
	if (sstv_modes[p->mode].scans != 3) {
		sstv_pat_source.begin(&q, line, SSTV_TXS_Y, w);
		return sstv_pat_source.value(&q, px);
	}
	uint32_t c[3];
	static const uint8_t what[3] = { SSTV_TXS_R, SSTV_TXS_G, SSTV_TXS_B };
	for (int i = 0; i < 3; i++) {
		sstv_pat_source.begin(&q, line, what[i], w);
		c[i] = sstv_pat_source.value(&q, px);
	}
	// the decoder's parts of each, rounded each (sstv.c put): ITU-R BT.601's weights in 256ths
	uint32_t v3 = ((c[1] * 150u + 128u) >> 8) + ((c[2] * 29u + 128u) >> 8) + ((c[0] * 77u + 128u) >> 8);
	return (uint8_t)(v3 > 255u ? 255u : v3);
}

static uint32_t rng = 12345u;
static double gauss(void)
{
	double u1 = ((rng = rng * 1103515245u + 12345u) >> 8) / 16777216.0 + 1e-9;
	double u2 = ((rng = rng * 1103515245u + 12345u) >> 8) / 16777216.0;
	return sqrt(-2 * log(u1)) * cos(2 * M_PI * u2);
}

static void write_pgm(const char *name, uint16_t rows)
{
	if (pgm_dir == NULL)
		return;
	char path[512];
	snprintf(path, sizeof path, "%s/%s.pgm", pgm_dir, name);
	FILE *f = fopen(path, "wb");
	if (f == NULL)
		return;
	fprintf(f, "P5\n%u %u\n255\n", OUT_W, rows);
	for (uint16_t r = 0; r < rows; r++)
		fwrite(got[r], 1, OUT_W, f);
	fclose(f);
}

// One mode sent from a pattern and decoded; noise_db: the noise under the tone (0: none). The mean error over the
// picture's rows, away from the edges of the pattern's bars and lines
static double send_and_receive(uint8_t mode, uint8_t pattern, double snr_db, const char *call)
{
	static sstv_tx_t tx;
	static sstv_dec_t dec;
	sstv_pat_src_t p = { .pattern = pattern, .mode = mode };
	snprintf(p.call, sizeof p.call, "%s", call);
	memset(got, 0, sizeof got);
	got_rows = prev_rows = 0;
	sstv_tx_init(&tx, mode, &sstv_pat_source, &p, on_preview, NULL, OUT_W, call);
	sstv_dec_init(&dec, OUT_W, on_row, NULL);
	int16_t buf[256];
	double noise = snr_db > 0 ? 16000.0 / sqrt(2.0) / pow(10.0, snr_db / 20.0) : 0;
	size_t total = 0;
	uint8_t seen_mode = SSTV_MODES;
	for (;;) {
		size_t n = sstv_tx_pcm(&tx, buf, 256, 16000);
		for (size_t i = 0; i < n && noise > 0; i++) {
			double v = buf[i] + noise * gauss();
			buf[i] = (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
		}
		total += n;
		sstv_dec_feed(&dec, buf, n);
		if (sstv_dec_state(&dec) == SSTV_PICTURE)
			seen_mode = sstv_dec_mode(&dec);
		if (n < 256)
			break;
	}
	// A second of silence: the decoder finishes the last lines
	memset(buf, 0, sizeof buf);
	for (int i = 0; i < 32; i++)
		sstv_dec_feed(&dec, buf, 256);
	size_t want = (size_t)sstv_tx_ms(mode, (uint8_t)strlen(call)) * 8u;
	CHECK(total + 8u >= want && total <= want + 8u, "%s: %zu samples, %zu wanted", sstv_modes[mode].name, total, want);
	CHECK(seen_mode == mode, "%s: the decoder read the VIS as %u", sstv_modes[mode].name, seen_mode);
	CHECK(tx.misses == 0, "%s: the source never fell behind", sstv_modes[mode].name);
	CHECK(prev_rows == sstv_tx_lines(mode) && prev_last == sstv_tx_lines(mode) - 1u,
	      "%s: a preview row a line: %u (last %u)", sstv_modes[mode].name, prev_rows, prev_last);
	uint16_t rows = sstv_rows(mode, OUT_W);
	CHECK(got_rows >= rows - 1u, "%s: %u of %u rows", sstv_modes[mode].name, got_rows, rows);
	// The error, away from the pattern's edges (a pixel whose neighbours differ is an edge: blurred on any receiver)
	double sum = 0;
	uint32_t n = 0;
	for (uint16_t r = 3; r + 3u < rows && r < got_rows; r++) {
		for (uint16_t x = 4; x + 4u < OUT_W; x++) {
			uint8_t e = expect(&p, x, r, rows);
			bool edge = false;
			for (int k = -4; k <= 4 && !edge; k += 2)
				edge = expect(&p, (uint16_t)(x + k), r, rows) != e;
			for (int k = -3; k <= 3 && !edge; k++)
				edge = expect(&p, x, (uint16_t)(r + k), rows) != e;
			if (edge)
				continue;
			sum += fabs((double)got[r][x] - e);
			n++;
		}
	}
	char name[64];
	snprintf(name, sizeof name, "%s_%u%s", sstv_modes[mode].name, pattern, snr_db > 0 ? "_noise" : "");
	for (char *c = name; *c; c++)
		*c = *c == ' ' ? '_' : *c;
	write_pgm(name, rows);
	return n ? sum / n : 999;
}

static void test_modes(void)
{
	for (uint8_t m = 0; m < SSTV_MODES; m++) {
		for (uint8_t pat = 0; pat < SSTV_PAT_COUNT; pat++) {
			double e = send_and_receive(m, pat, 0, pat == 0 ? "Q1TST" : "");
			printf("# %-10s %-11s clean: mean error %.1f levels\n", sstv_modes[m].name, pat_names[pat], e);
			// The grid's lines are a pixel wide: every receiver blurs them a little, the fast modes most (the
			// decoder's filter). Bars and steps show the levels and the timing to a level
			double most = pat == SSTV_PAT_GRID ? 20.0 : 2.0;
			CHECK(e < most, "%s %s clean: mean error %.1f", sstv_modes[m].name, pat_names[pat], e);
		}
		double e = send_and_receive(m, SSTV_PAT_BARS, 15.0, "Q1TST");
		printf("# %-10s bars 15 dB: mean error %.1f levels\n", sstv_modes[m].name, e);
		CHECK(e < 22.0, "%s through noise: mean error %.1f", sstv_modes[m].name, e);
	}
}

// The FSK ID: 0x20, 0x2A, the callsign less 0x20, 0x01, six bits each LSB first, 22 ms a bit at 1900 (1) / 2100 Hz
static void test_fsk_id(void)
{
	static sstv_tx_t tx;
	sstv_pat_src_t p = { .pattern = SSTV_PAT_BARS, .mode = SSTV_ROBOT36 };
	sstv_tx_init(&tx, SSTV_ROBOT36, &sstv_pat_source, &p, NULL, NULL, 0, "q1tst");
	CHECK(tx.fsk_n == 8 && tx.fsk[0] == 0x20 && tx.fsk[1] == 0x2A && tx.fsk[2] == 'Q' - 0x20 &&
	      tx.fsk[3] == '1' - 0x20 && tx.fsk[6] == 'T' - 0x20 && tx.fsk[7] == 0x01, "the FSK ID's bytes");
	// Skip to the ID, then measure each bit's frequency by zero crossings
	int16_t buf[176];	// 22 ms
	size_t before = (size_t)(sstv_tx_ms(SSTV_ROBOT36, 0) * 8u);
	size_t done = 0;
	static int16_t skip[4096];
	while (done + 4096u <= before) {
		sstv_tx_pcm(&tx, skip, 4096, 16000);
		done += 4096u;
	}
	sstv_tx_pcm(&tx, skip, before - done, 16000);
	CHECK(tx.part == SSTV_TX_FSKID, "the ID after the picture: part %u", tx.part);
	int bad = 0;
	for (uint8_t byte = 0; byte < tx.fsk_n; byte++) {
		for (uint8_t bit = 0; bit < 6u; bit++) {
			sstv_tx_pcm(&tx, buf, 176, 16000);
			int cross = 0;
			for (int i = 1; i < 176; i++)
				cross += (buf[i - 1] < 0) != (buf[i] < 0);
			double hz = cross / 2.0 / 0.022;
			bool one = (tx.fsk[byte] >> bit) & 1u;
			if (fabs(hz - (one ? 1900.0 : 2100.0)) > 60.0)
				bad++;
		}
	}
	CHECK(bad == 0, "every bit at its tone (%d off)", bad);
	CHECK(sstv_tx_pcm(&tx, buf, 176, 16000) < 176 && sstv_tx_done(&tx), "and then the end");
}

// A source with nothing (a computer behind): those scans go gray, counted, and the timing stays
static int calls, ends;
static bool sometimes_begin(void *ctx, uint16_t line, uint8_t what, uint16_t n)
{
	calls++;
	if (line >= 100 && line < 110)
		return false;
	return sstv_pat_source.begin(ctx, line, what, n);
}
static void sometimes_end(void *ctx)
{
	(void)ctx;
	ends++;
}
static const sstv_tx_source_t sometimes = { sometimes_begin, NULL, sometimes_end };

static void test_behind(void)
{
	static sstv_tx_t tx;
	static sstv_dec_t dec;
	sstv_pat_src_t p = { .pattern = SSTV_PAT_BARS, .mode = SSTV_MARTIN1 };
	got_rows = 0;
	static sstv_tx_source_t src;
	src = sometimes;
	src.value = sstv_pat_source.value;
	sstv_tx_init(&tx, SSTV_MARTIN1, &src, &p, NULL, NULL, 0, NULL);
	sstv_dec_init(&dec, OUT_W, on_row, NULL);
	int16_t buf[256];
	size_t n;
	while ((n = sstv_tx_pcm(&tx, buf, 256, 16000)) > 0) {
		sstv_dec_feed(&dec, buf, n);
		if (n < 256)
			break;
	}
	CHECK(tx.misses == 30 && calls == 256 * 3 && ends == 256 * 3 - 30, "10 lines' 3 scans missed: %u of %d, %d ended",
	      tx.misses, calls, ends);
	uint16_t rows = sstv_rows(SSTV_MARTIN1, OUT_W);
	CHECK(got_rows >= rows - 1u, "the picture still whole: %u rows", got_rows);
	// Those lines came out gray, the lines around them as the pattern
	uint16_t r = (uint16_t)(104u * rows / 256u);
	CHECK(abs(got[r][20] - 128) < 20 && abs(got[r][200] - 128) < 20, "a gray line: %u %u", got[r][20], got[r][200]);
	CHECK(got[(uint16_t)(90u * rows / 256u)][15] > 200, "the white bar before them: %u", got[90u * rows / 256u][15]);
}

// The stream a computer hands over: scans in order, their offsets adding up to the whole, 6 bits packed 4 in 3 bytes
static void test_stream(void)
{
	for (uint8_t m = 0; m < SSTV_MODES; m++) {
		uint32_t i = 0, end = 0;
		uint16_t line, last_line = 0;
		uint8_t what;
		uint32_t off;
		bool ordered = true;
		while (sstv_tx_scan_at(m, i, &line, &what, &off)) {
			ordered = ordered && off == end && line >= last_line;
			end = off + (uint32_t)sstv_tx_scan_w(m, what) * 3u / 4u;
			last_line = line;
			i++;
		}
		CHECK(ordered && end == sstv_tx_stream_bytes(m) && last_line == sstv_tx_lines(m) - 1u,
		      "%s: %u scans, %u bytes (%u)", sstv_modes[m].name, i, end, sstv_tx_stream_bytes(m));
		// What a cable must carry: under 2.6 KB/s (docs/spec/sstv.md 6.2)
		uint32_t rate = (uint32_t)((uint64_t)sstv_tx_stream_bytes(m) * 1000u / sstv_tx_ms(m, 0));
		printf("# %-10s %6u bytes, %4u bytes/s\n", sstv_modes[m].name, sstv_tx_stream_bytes(m), rate);
		CHECK(rate < 2600u, "%s: %u bytes/s", sstv_modes[m].name, rate);
	}
	uint8_t in[3] = { 0xFC, 0x0F, 0xC1 }, out[4];	// 63, 0, 63, 1
	sstv_tx_unpack(in, out, 4);
	CHECK(out[0] == 255 && out[1] == 0 && out[2] == 255 && out[3] == 4, "unpack: %u %u %u %u", out[0], out[1], out[2],
	      out[3]);
}

// --wav MODE PATTERN FILE: one transmission as a 16-bit 8 kHz WAV (for another decoder: the Pi's, MMSSTV)
static int write_wav(uint8_t mode, uint8_t pattern, const char *path)
{
	static sstv_tx_t tx;
	sstv_pat_src_t p = { .pattern = pattern, .mode = mode, .call = "Q1TST" };
	sstv_tx_init(&tx, mode, &sstv_pat_source, &p, NULL, NULL, 0, "Q1TST");
	FILE *f = fopen(path, "wb");
	if (f == NULL)
		return 1;
	uint32_t n = sstv_tx_ms(mode, 5) * 8u, bytes = n * 2u;
	uint8_t h[44] = "RIFF....WAVEfmt \x10\0\0\0\1\0\1\0\x40\x1f\0\0\x80\x3e\0\0\2\0\x10\0data....";
	uint32_t riff = bytes + 36u;
	memcpy(h + 4, &riff, 4);
	memcpy(h + 40, &bytes, 4);
	fwrite(h, 1, 44, f);
	int16_t buf[256];
	size_t k;
	while ((k = sstv_tx_pcm(&tx, buf, 256, 16000)) > 0)
		fwrite(buf, 2, k, f);
	fclose(f);
	return 0;
}

int main(int argc, char **argv)
{
	if (argc == 5 && strcmp(argv[1], "--wav") == 0)
		return write_wav((uint8_t)atoi(argv[2]), (uint8_t)atoi(argv[3]), argv[4]);
	if (argc == 3 && strcmp(argv[1], "--pgm") == 0)
		pgm_dir = argv[2];
	test_stream();
	test_fsk_id();
	test_behind();
	test_modes();
	printf("# sstvTxTest: %d checks, %s\n", checks, failures ? "FAILED" : "PASSED");
	return failures ? 1 : 0;
}
