// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// SSTV receive (core/sstv, docs/spec/sstv.md): every mode's header and picture from a transmitter written here from the
// mode specifications on their own (not from the decoder's table), sent through the decoder, the rows checked against
// the picture sent. Also with the sender's clock off, with noise, with a level far from full scale, with a header
// whose parity is wrong, and with nothing but noise. With an argument, a directory: each mode's decoded picture is
// written there as a PGM to look at.
//   ./sstvTest [dir]
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "sstv/sstv.h"

static int fails;
#define CHECK(c, ...)                                                                                                  \
	do {                                                                                                           \
		if (!(c)) {                                                                                            \
			printf("FAIL %s:%d: ", __FILE__, __LINE__);                                                    \
			printf(__VA_ARGS__);                                                                           \
			printf("\n");                                                                                  \
			fails++;                                                                                       \
		}                                                                                                      \
	} while (0)

// --- The transmitter ---

enum { FAM_ROBOT, FAM_MARTIN, FAM_SCOTTIE, FAM_PD };

typedef struct {
	const char *name;
	int vis, fam, w, lines;
	double scan_ms;		// one scan (Robot: luminance)
} tx_mode_t;

// The specifications' numbers, typed again here
static const tx_mode_t tx_modes[SSTV_MODES] = {
	[SSTV_ROBOT36] = { "Robot 36", 8, FAM_ROBOT, 320, 240, 88.0 },
	[SSTV_ROBOT72] = { "Robot 72", 12, FAM_ROBOT, 320, 240, 138.0 },
	[SSTV_MARTIN1] = { "Martin 1", 44, FAM_MARTIN, 320, 256, 146.432 },
	[SSTV_MARTIN2] = { "Martin 2", 40, FAM_MARTIN, 320, 256, 73.216 },
	[SSTV_SCOTTIE1] = { "Scottie 1", 60, FAM_SCOTTIE, 320, 256, 138.240 },
	[SSTV_SCOTTIE2] = { "Scottie 2", 56, FAM_SCOTTIE, 320, 256, 88.064 },
	[SSTV_SCOTTIE_DX] = { "Scottie DX", 76, FAM_SCOTTIE, 320, 256, 345.6 },
	[SSTV_PD50] = { "PD 50", 93, FAM_PD, 320, 256, 91.520 },
	[SSTV_PD90] = { "PD 90", 99, FAM_PD, 320, 256, 170.240 },
	[SSTV_PD120] = { "PD 120", 95, FAM_PD, 640, 496, 121.600 },
	[SSTV_PD180] = { "PD 180", 96, FAM_PD, 640, 496, 183.040 },
};

// The picture: red, green and blue of pixel x, y of a w x h picture. Bands across with hard edges (where a line's
// timing shows), a ramp down, a disc
static void picture(int x, int y, int w, int h, int rgb[3])
{
	int bx = x * 8 / w;
	int base = (bx & 1) ? 220 : 40;
	int ramp = y * 255 / (h - 1);
	int dx = x - w / 2, dy = (y - h / 2) * w / h;
	bool disc = dx * dx + dy * dy < (w / 6) * (w / 6);
	rgb[0] = disc ? 250 : base;
	rgb[1] = disc ? 60 : (base + ramp) / 2;
	rgb[2] = disc ? 30 : 255 - ramp;
}

static int luma(const int rgb[3])
{
	return (77 * rgb[0] + 150 * rgb[1] + 29 * rgb[2] + 128) / 256;
}

static int yuv_y(const int rgb[3])
{
	return luma(rgb);	// sent as gray (0-255 over 1500-2300 Hz), as this transmitter's Y
}

typedef struct {
	double rate;		// the sender's sample rate as the receiver counts it (8000 * (1 + error))
	double t;		// seconds sent
	double phase;
	double amp, noise;
	int16_t *buf;
	size_t n, cap;
	uint32_t rng;
} tx_t;

static double rnd(tx_t *tx)
{
	tx->rng = tx->rng * 1664525u + 1013904223u;
	return (double)(tx->rng >> 8) / (double)(1u << 24);
}

static double gauss(tx_t *tx)
{
	double u = rnd(tx) + 1e-12, v = rnd(tx);
	return sqrt(-2.0 * log(u)) * cos(2.0 * M_PI * v);
}

// A tone of hz for ms, phase continuous; the sample instants are 1 / rate apart in the sender's time
static void tone(tx_t *tx, double hz, double ms)
{
	double end = tx->t + ms / 1000.0;
	for (;;) {
		double ts = (double)tx->n / tx->rate;	// the next sample's instant
		if (ts >= end)
			break;
		if (tx->n == tx->cap) {
			tx->cap = tx->cap ? tx->cap * 2 : 1 << 16;
			tx->buf = realloc(tx->buf, tx->cap * sizeof *tx->buf);
		}
		double v = tx->amp * sin(tx->phase) + tx->noise * gauss(tx);
		tx->buf[tx->n++] = (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
		tx->phase += 2.0 * M_PI * hz / tx->rate;
		if (tx->phase > 2.0 * M_PI)
			tx->phase -= 2.0 * M_PI;
	}
	tx->t = end;
}

static double px_hz(int v)
{
	return 1500.0 + 800.0 * v / 255.0;
}

// One scan of a picture line: w pixels of one channel (0-2), or of gray (3)
static void scan(tx_t *tx, int y, int w, int h, int ch, double ms)
{
	for (int x = 0; x < w; x++) {
		int rgb[3];
		picture(x, y, w, h, rgb);
		tone(tx, px_hz(ch == 3 ? yuv_y(rgb) : rgb[ch]), ms / w);
	}
}

static void header(tx_t *tx, int vis, bool bad_parity)
{
	tone(tx, 1900, 300);
	tone(tx, 1200, 10);
	tone(tx, 1900, 300);
	tone(tx, 1200, 30);
	int ones = 0;
	for (int b = 0; b < 7; b++) {
		int bit = (vis >> b) & 1;
		ones += bit;
		tone(tx, bit ? 1100 : 1300, 30);
	}
	int par = (ones & 1) ^ (bad_parity ? 1 : 0);
	tone(tx, par ? 1100 : 1300, 30);
	tone(tx, 1200, 30);
}

static void send(tx_t *tx, int mode, bool bad_parity)
{
	const tx_mode_t *m = &tx_modes[mode];
	tone(tx, 1500, 200);	// the receiver's squelch opening on nothing much
	header(tx, m->vis, bad_parity);
	int w = m->w, h = m->lines;
	double s = m->scan_ms;
	switch (m->fam) {
	case FAM_ROBOT:
		for (int y = 0; y < h; y++) {
			tone(tx, 1200, 9);
			tone(tx, 1500, 3);
			scan(tx, y, w, h, 3, s);
			if (s < 100) {	// Robot 36: one color difference a line, R-Y then B-Y
				tone(tx, (y & 1) ? 2300 : 1500, 4.5);
				tone(tx, 1900, 1.5);
				tone(tx, 1900, s / 2);	// no color
			} else {	// Robot 72: both
				tone(tx, 1500, 4.5);
				tone(tx, 1900, 1.5);
				tone(tx, 1900, s / 2);
				tone(tx, 2300, 4.5);
				tone(tx, 1900, 1.5);
				tone(tx, 1900, s / 2);
			}
		}
		break;
	case FAM_MARTIN:
		for (int y = 0; y < h; y++) {
			tone(tx, 1200, 4.862);
			tone(tx, 1500, 0.572);
			scan(tx, y, w, h, 1, s);
			tone(tx, 1500, 0.572);
			scan(tx, y, w, h, 2, s);
			tone(tx, 1500, 0.572);
			scan(tx, y, w, h, 0, s);
			tone(tx, 1500, 0.572);
		}
		break;
	case FAM_SCOTTIE:
		tone(tx, 1200, 9);	// the start sync, once
		for (int y = 0; y < h; y++) {
			tone(tx, 1500, 1.5);
			scan(tx, y, w, h, 1, s);
			tone(tx, 1500, 1.5);
			scan(tx, y, w, h, 2, s);
			tone(tx, 1200, 9);
			tone(tx, 1500, 1.5);
			scan(tx, y, w, h, 0, s);
		}
		break;
	case FAM_PD:
		for (int y = 0; y < h; y += 2) {
			tone(tx, 1200, 20);
			tone(tx, 1500, 2.08);
			scan(tx, y, w, h, 3, s);
			tone(tx, 1900, s);	// R-Y and B-Y of the pair: no color
			tone(tx, 1900, s);
			scan(tx, y + 1, w, h, 3, s);
		}
		break;
	}
	tone(tx, 1500, 300);
}

// --- The receiver ---

#define OUT_W	220
#define ROWS	256

typedef struct {
	uint8_t px[ROWS][OUT_W];
	bool got[ROWS];
	int rows_seen, last_row;
	bool order_ok;
} rx_t;

static void on_row(void *ctx, uint16_t row, const uint8_t *gray, uint16_t w)
{
	rx_t *r = ctx;
	if (row >= ROWS || w != OUT_W)
		return;
	if ((int)row <= r->last_row)
		r->order_ok = false;
	r->last_row = row;
	memcpy(r->px[row], gray, w);
	r->got[row] = true;
	r->rows_seen++;
}

// What row `row` should show: the first picture line that falls on it, each pixel the mean of the source pixels under it
static int expect(int mode, int row, int x)
{
	const tx_mode_t *m = &tx_modes[mode];
	int rows = m->lines * OUT_W / m->w;
	int line;
	for (line = 0; line < m->lines && line * rows / m->lines != row; line++) {
	}
	int x0 = x * m->w / OUT_W, x1 = (x + 1) * m->w / OUT_W, sum = 0;
	for (int i = x0; i < x1; i++) {
		int rgb[3];
		picture(i, line, m->w, m->lines, rgb);
		sum += m->fam == FAM_MARTIN || m->fam == FAM_SCOTTIE ? luma(rgb) : yuv_y(rgb);
	}
	return sum / (x1 - x0);
}

static void write_pgm(const char *dir, const char *name, const rx_t *r, int rows)
{
	char path[256];
	snprintf(path, sizeof path, "%s/sstv_%s.pgm", dir, name);
	for (char *p = path + strlen(dir); *p; p++) {
		if (*p == ' ')
			*p = '_';
	}
	FILE *f = fopen(path, "wb");
	if (f == NULL)
		return;
	fprintf(f, "P5\n%d %d\n255\n", OUT_W, rows);
	for (int y = 0; y < rows; y++)
		fwrite(r->px[y], 1, OUT_W, f);
	fclose(f);
}

typedef struct {
	double clock_ppm, amp, noise;
	bool bad_parity;
	int chunk;		// samples a feed call
} opts_t;

// Send mode through the decoder; the mean error (gray levels) of the rows after the first few, -1 when no picture
static double run(int mode, const opts_t *o, rx_t *r, sstv_dec_t *d, const char *dir)
{
	tx_t tx = { .rate = 8000.0 * (1.0 + o->clock_ppm * 1e-6), .amp = o->amp, .noise = o->noise, .rng = 12345u };
	send(&tx, mode, o->bad_parity);
	memset(r, 0, sizeof *r);
	r->last_row = -1;
	r->order_ok = true;
	sstv_dec_init(d, OUT_W, on_row, r);
	bool started = false;
	for (size_t i = 0; i < tx.n; i += (size_t)o->chunk) {
		size_t k = tx.n - i < (size_t)o->chunk ? tx.n - i : (size_t)o->chunk;
		sstv_dec_feed(d, tx.buf + i, k);
		if (sstv_dec_state(d) == SSTV_PICTURE)
			started = true;
	}
	free(tx.buf);
	if (!started)
		return -1;
	int rows = sstv_rows(mode, OUT_W);
	if (dir != NULL)
		write_pgm(dir, tx_modes[mode].name, r, rows);
	// From the fourth row on: the first lines are where the timing settles. Each pixel's error, with the edges'
	// pixels (where a pixel's mean takes in both sides) left out
	double err = 0;
	long cnt = 0;
	for (int y = 4; y < rows; y++) {
		if (!r->got[y])
			return 999;
		for (int x = 2; x < OUT_W - 2; x++) {
			int e = expect(mode, y, x), l = expect(mode, y, x - 2), rr = expect(mode, y, x + 2);
			if (abs(l - e) > 40 || abs(rr - e) > 40)
				continue;	// an edge
			err += abs((int)r->px[y][x] - e);
			cnt++;
		}
	}
	return cnt ? err / (double)cnt : 999;
}

static void test_tables(void)
{
	for (int m = 0; m < SSTV_MODES; m++) {
		CHECK(sstv_mode_by_vis((uint8_t)tx_modes[m].vis) == m, "%s: VIS %d", tx_modes[m].name, tx_modes[m].vis);
		CHECK(sstv_modes[m].width == tx_modes[m].w && sstv_modes[m].lines == tx_modes[m].lines, "%s: size",
		      tx_modes[m].name);
		CHECK(sstv_rows((uint8_t)m, OUT_W) <= ROWS, "%s: rows", tx_modes[m].name);
	}
	CHECK(sstv_mode_by_vis(0) == SSTV_MODES, "VIS 0 names no mode");
	CHECK(sstv_rows(SSTV_ROBOT36, OUT_W) == 165, "Robot 36 at 220: %u rows", sstv_rows(SSTV_ROBOT36, OUT_W));
	CHECK(sstv_rows(SSTV_MARTIN1, OUT_W) == 176, "Martin 1 at 220: %u rows", sstv_rows(SSTV_MARTIN1, OUT_W));
	CHECK(sstv_rows(SSTV_PD120, OUT_W) == 170, "PD 120 at 220: %u rows", sstv_rows(SSTV_PD120, OUT_W));
}

int main(int argc, char **argv)
{
	const char *dir = argc > 1 ? argv[1] : NULL;
	static rx_t r;
	static sstv_dec_t d;
	test_tables();

	// Every mode, clean, at a modest level
	opts_t clean = { 0, 8000, 0, false, 64 };
	for (int m = 0; m < SSTV_MODES; m++) {
		double e = run(m, &clean, &r, &d, dir);
		printf("%-10s clean      mean error %5.1f levels, %d rows\n", tx_modes[m].name, e, r.rows_seen);
		CHECK(e >= 0, "%s: no picture started", tx_modes[m].name);
		CHECK(e < 6, "%s: mean error %.1f", tx_modes[m].name, e);
		CHECK(sstv_dec_end(&d) == SSTV_END_DONE, "%s: ended %d", tx_modes[m].name, sstv_dec_end(&d));
		CHECK(r.rows_seen == sstv_rows((uint8_t)m, OUT_W), "%s: %d rows of %u", tx_modes[m].name, r.rows_seen,
		      sstv_rows((uint8_t)m, OUT_W));
		CHECK(r.order_ok, "%s: rows out of order", tx_modes[m].name);
		CHECK(sstv_dec_state(&d) == SSTV_IDLE, "%s: listening again after the picture", tx_modes[m].name);
	}

	// The sender's clock 300 ppm off either way (a sound card): the syncs keep the lines straight
	for (int m = 0; m < SSTV_MODES; m++) {
		for (int sgn = -1; sgn <= 1; sgn += 2) {
			opts_t o = { 300.0 * sgn, 8000, 0, false, 64 };
			double e = run(m, &o, &r, &d, NULL);
			CHECK(e >= 0 && e < 8, "%s at %+d ppm: mean error %.1f", tx_modes[m].name, 300 * sgn, e);
		}
	}

	// Noise: 10 dB SNR in the 8 kHz band; quiet and loud input; one sample a feed
	opts_t noisy = { 100, 8000, 8000 / sqrt(2.0) / 3.16, false, 64 };
	opts_t quiet = { 0, 300, 0, false, 64 };
	opts_t loud = { 0, 32000, 0, false, 1 };
	int modes[] = { SSTV_ROBOT36, SSTV_MARTIN1, SSTV_SCOTTIE1, SSTV_PD120 };
	for (unsigned i = 0; i < sizeof modes / sizeof modes[0]; i++) {
		int m = modes[i];
		double e = run(m, &noisy, &r, &d, NULL);
		printf("%-10s 10 dB SNR  mean error %5.1f levels\n", tx_modes[m].name, e);
		CHECK(e >= 0 && e < 25, "%s noisy: mean error %.1f", tx_modes[m].name, e);
		e = run(m, &quiet, &r, &d, NULL);
		CHECK(e >= 0 && e < 6, "%s quiet: mean error %.1f", tx_modes[m].name, e);
		e = run(m, &loud, &r, &d, NULL);
		CHECK(e >= 0 && e < 6, "%s loud, a sample a call: mean error %.1f", tx_modes[m].name, e);
	}

	// A header with its parity wrong starts nothing
	opts_t bad = { 0, 8000, 0, true, 64 };
	CHECK(run(SSTV_MARTIN1, &bad, &r, &d, NULL) < 0, "bad parity started a picture");

	// Noise alone, a minute of it: no picture, no rows
	{
		tx_t tx = { .rate = 8000.0, .amp = 0, .noise = 6000, .rng = 777u };
		tone(&tx, 1000, 60000);
		sstv_dec_init(&d, OUT_W, on_row, &r);
		memset(&r, 0, sizeof r);
		bool started = false;
		for (size_t i = 0; i < tx.n; i += 64) {
			sstv_dec_feed(&d, tx.buf + i, tx.n - i < 64 ? tx.n - i : 64);
			started = started || sstv_dec_state(&d) == SSTV_PICTURE;
		}
		free(tx.buf);
		CHECK(!started && r.rows_seen == 0, "noise started a picture");
	}

	// A picture cut off partway (the other station stops): the decoder says it was lost and listens again
	{
		tx_t tx = { .rate = 8000.0, .amp = 8000, .rng = 5u };
		send(&tx, SSTV_MARTIN2, false);
		size_t half = tx.n / 2;
		tx.n = half;
		tx.noise = 4000;
		tx.amp = 0;
		tx.t = (double)tx.n / tx.rate;
		tone(&tx, 1000, 10000);
		sstv_dec_init(&d, OUT_W, on_row, &r);
		memset(&r, 0, sizeof r);
		sstv_dec_feed(&d, tx.buf, tx.n);
		free(tx.buf);
		CHECK(sstv_dec_end(&d) == SSTV_END_LOST, "cut off: ended %d", sstv_dec_end(&d));
		CHECK(sstv_dec_state(&d) == SSTV_IDLE, "cut off: listening again");
		CHECK(r.rows_seen > 40 && r.rows_seen < 176, "cut off: %d rows", r.rows_seen);
	}

	printf("%s: %d failures\n", fails ? "FAIL" : "ok", fails);
	return fails ? 1 : 0;
}
