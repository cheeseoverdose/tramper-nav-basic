// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// SSTV transmit (sstv_tx.h, docs/spec/sstv.md 6).
//
// The timing is the decoder's (sstv.c) with every part of a line period in: the syncs, the porches, the separators
// and the color difference scans the decoder skips. A part's length is in microseconds and the time is kept in
// microseconds too (125 a sample), carried from one part to the next, so a period's length is exact on average and a
// picture never slants. The pixel a sample sends is the one the scan is at, at that sample's time.
#include <string.h>
#include "sstv/sstv_tx.h"
#include "ui/font.h"

#define US_SAMPLE	125u	// 8 kHz
#define SEP_ALT		1u	// Robot 36's separator: 1500 Hz before the red difference (even lines), 2300 Hz before blue

typedef struct {
	uint16_t hz;		// a tone; 0 a scan; SEP_ALT
	uint32_t us;
	uint8_t what;		// a scan: SSTV_TXS_*
	uint8_t line;		// a scan: the period's second picture line (PD)
} seg_t;

typedef struct {
	uint16_t y_w, c_w;	// values in a luminance or color scan, and in a color difference scan
	uint16_t periods;
	uint8_t per_period;
	uint32_t first_us;	// Scottie: the sync before the first period
	uint8_t nseg;
	seg_t seg[9];
} txdef_t;

#define T(hz, us)	{ (hz), (us), 0, 0 }
#define S(what, us)	{ 0, (us), (what), 0 }
#define S2(what, us)	{ 0, (us), (what), 1 }
#define MARTIN(scan)	8, { T(1200, 4862), T(1500, 572), S(SSTV_TXS_G, scan), T(1500, 572), S(SSTV_TXS_B, scan),        \
			     T(1500, 572), S(SSTV_TXS_R, scan), T(1500, 572) }
#define SCOTTIE(scan)	7, { T(1500, 1500), S(SSTV_TXS_G, scan), T(1500, 1500), S(SSTV_TXS_B, scan), T(1200, 9000),     \
			     T(1500, 1500), S(SSTV_TXS_R, scan) }
#define PD(scan)	6, { T(1200, 20000), T(1500, 2080), S(SSTV_TXS_Y, scan), S(SSTV_TXS_RY, scan),                  \
			     S(SSTV_TXS_BY, scan), S2(SSTV_TXS_Y, scan) }

// The color differences at half the width (the eye sees no more of them); Martin 2 and PD 120 narrower still, so a
// computer feeding the radio over its cable keeps up (docs/spec/sstv.md 6.2)
static const txdef_t defs[SSTV_MODES] = {
	[SSTV_ROBOT36] = { 320, 160, 240, 1, 0, 6, { T(1200, 9000), T(1500, 3000), S(SSTV_TXS_Y, 88000),
						    { SEP_ALT, 4500, 0, 0 }, T(1900, 1500), S(SSTV_TXS_C, 44000) } },
	[SSTV_ROBOT72] = { 320, 160, 240, 1, 0, 9, { T(1200, 9000), T(1500, 3000), S(SSTV_TXS_Y, 138000), T(1500, 4500),
						    T(1900, 1500), S(SSTV_TXS_RY, 69000), T(2300, 4500), T(1900, 1500),
						    S(SSTV_TXS_BY, 69000) } },
	[SSTV_MARTIN1] = { 320, 320, 256, 1, 0, MARTIN(146432u) },
	[SSTV_MARTIN2] = { 240, 240, 256, 1, 0, MARTIN(73216u) },
	[SSTV_SCOTTIE1] = { 320, 320, 256, 1, 9000, SCOTTIE(138240u) },
	[SSTV_SCOTTIE2] = { 320, 320, 256, 1, 9000, SCOTTIE(88064u) },
	[SSTV_SCOTTIE_DX] = { 320, 320, 256, 1, 9000, SCOTTIE(345600u) },
	[SSTV_PD50] = { 320, 160, 128, 2, 0, PD(91520u) },
	[SSTV_PD90] = { 320, 160, 128, 2, 0, PD(170240u) },
	[SSTV_PD120] = { 480, 240, 248, 2, 0, PD(121600u) },
	[SSTV_PD180] = { 640, 320, 248, 2, 0, PD(183040u) },
};

// The VIS header: the leader, its break, the leader again, the start bit; then 7 bits of the code (LSB first), even
// parity and the stop bit, 30 ms each (1100 Hz a one, 1300 Hz a zero)
#define VIS_PARTS	13u
#define FSK_BIT_US	22000u	// the FSK ID: 6 bits a byte, LSB first, 1900 Hz a one, 2100 Hz a zero

// A quarter wave and a bit (257 values, 0..32767): the sine of the oscillator's top 10 bits, between two entries on
// the line between them
static const int16_t quarter[257] = {
	0, 201, 402, 603, 804, 1005, 1206, 1407, 1608, 1809, 2009, 2210, 2410, 2611, 2811, 3012, 3212, 3412, 3612, 3811,
	4011, 4210, 4410, 4609, 4808, 5007, 5205, 5404, 5602, 5800, 5998, 6195, 6393, 6590, 6786, 6983, 7179, 7375, 7571,
	7767, 7962, 8157, 8351, 8545, 8739, 8933, 9126, 9319, 9512, 9704, 9896, 10087, 10278, 10469, 10659, 10849, 11039,
	11228, 11417, 11605, 11793, 11980, 12167, 12353, 12539, 12725, 12910, 13094, 13279, 13462, 13645, 13828, 14010,
	14191, 14372, 14553, 14732, 14912, 15090, 15269, 15446, 15623, 15800, 15976, 16151, 16325, 16499, 16673, 16846,
	17018, 17189, 17360, 17530, 17700, 17869, 18037, 18204, 18371, 18537, 18703, 18868, 19032, 19195, 19357, 19519,
	19680, 19841, 20000, 20159, 20317, 20475, 20631, 20787, 20942, 21096, 21250, 21403, 21554, 21705, 21856, 22005,
	22154, 22301, 22448, 22594, 22739, 22884, 23027, 23170, 23311, 23452, 23592, 23731, 23870, 24007, 24143, 24279,
	24413, 24547, 24680, 24811, 24942, 25072, 25201, 25329, 25456, 25582, 25708, 25832, 25955, 26077, 26198, 26319,
	26438, 26556, 26674, 26790, 26905, 27019, 27133, 27245, 27356, 27466, 27575, 27683, 27790, 27896, 28001, 28105,
	28208, 28310, 28411, 28510, 28609, 28706, 28803, 28898, 28992, 29085, 29177, 29268, 29358, 29447, 29534, 29621,
	29706, 29791, 29874, 29956, 30037, 30117, 30195, 30273, 30349, 30424, 30498, 30571, 30643, 30714, 30783, 30852,
	30919, 30985, 31050, 31113, 31176, 31237, 31297, 31356, 31414, 31470, 31526, 31580, 31633, 31685, 31736, 31785,
	31833, 31880, 31926, 31971, 32014, 32057, 32098, 32137, 32176, 32213, 32250, 32285, 32318, 32351, 32382, 32412,
	32441, 32469, 32495, 32521, 32545, 32567, 32589, 32609, 32628, 32646, 32663, 32678, 32692, 32705, 32717, 32728,
	32737, 32745, 32752, 32757, 32761, 32765, 32766, 32767,
};

static int32_t sine(uint32_t phase)
{
	uint32_t q = phase >> 30, i = (phase >> 22) & 0xFFu, f = (phase >> 14) & 0xFFu;	// quadrant, entry, between
	if (q & 1u) {
		i = 255u - i;	// the way back down: from the far end
		f = 255u - f;
	}
	int32_t a = quarter[i], b = quarter[i + 1u];
	int32_t v = a + (((b - a) * (int32_t)f) >> 8);
	return q & 2u ? -v : v;
}

#define A_1700	13926	// 1700 Hz's step in 65536ths of a turn: sstv.h's angle units are steps less this

// The phase step for hz at 8 kHz: hz x 2^32 / 8000 (536870.912 a hertz)
static uint32_t step_hz(uint32_t hz)
{
	return hz * 536870u + hz * 912u / 1000u;
}

// A value 0-255: 1500 Hz + 800 Hz x v / 255 (1684301.7 steps a value over 1500 Hz's 805306368)
static uint32_t step_value(uint8_t v)
{
	return 805306368u + (uint32_t)v * 1684302u;
}

uint16_t sstv_tx_scan_w(uint8_t mode, uint8_t what)
{
	if (mode >= SSTV_MODES)
		return 0;
	return what == SSTV_TXS_RY || what == SSTV_TXS_BY || what == SSTV_TXS_C ? defs[mode].c_w : defs[mode].y_w;
}

uint16_t sstv_tx_lines(uint8_t mode)
{
	return mode < SSTV_MODES ? (uint16_t)(defs[mode].periods * defs[mode].per_period) : 0;
}

static uint32_t period_us(const txdef_t *d)
{
	uint32_t us = 0;
	for (uint8_t i = 0; i < d->nseg; i++)
		us += d->seg[i].us;
	return us;
}

uint32_t sstv_tx_ms(uint8_t mode, uint8_t call_len)
{
	if (mode >= SSTV_MODES)
		return 0;
	const txdef_t *d = &defs[mode];
	uint64_t us = 300000u + 10000u + 300000u + 10u * 30000u + d->first_us + (uint64_t)d->periods * period_us(d);
	if (call_len != 0)
		us += (uint64_t)(call_len + 3u) * 6u * FSK_BIT_US;
	return (uint32_t)((us + 999u) / 1000u);
}

// Bytes of a scan's values in the stream: 6 bits each, four to three bytes
static uint32_t scan_bytes(uint8_t mode, uint8_t what)
{
	return (uint32_t)sstv_tx_scan_w(mode, what) * 3u / 4u;
}

static uint32_t period_bytes(uint8_t mode)
{
	const txdef_t *d = &defs[mode];
	uint32_t n = 0;
	for (uint8_t i = 0; i < d->nseg; i++) {
		if (d->seg[i].hz == 0)
			n += scan_bytes(mode, d->seg[i].what);
	}
	return n;
}

uint32_t sstv_tx_stream_bytes(uint8_t mode)
{
	return mode < SSTV_MODES ? defs[mode].periods * period_bytes(mode) : 0;
}

// A line period's scans
static uint8_t period_scans(const txdef_t *d)
{
	uint8_t n = 0;
	for (uint8_t i = 0; i < d->nseg; i++)
		n += d->seg[i].hz == 0;
	return n;
}

// What a scan carries on a picture line (Robot 36's alternates)
static uint8_t scan_what(uint8_t what, uint16_t line)
{
	return what == SSTV_TXS_C ? (line & 1u ? SSTV_TXS_BY : SSTV_TXS_RY) : what;
}

bool sstv_tx_scan_at(uint8_t mode, uint32_t index, uint16_t *line, uint8_t *what, uint32_t *offset)
{
	if (mode >= SSTV_MODES)
		return false;
	const txdef_t *d = &defs[mode];
	uint8_t per = period_scans(d);
	uint32_t p = index / per, k = index % per;
	if (p >= d->periods)
		return false;
	uint32_t off = p * period_bytes(mode);
	for (uint8_t i = 0, n = 0; i < d->nseg; i++) {
		if (d->seg[i].hz != 0)
			continue;
		if (n++ == k) {
			*line = (uint16_t)(p * d->per_period + d->seg[i].line);
			*what = scan_what(d->seg[i].what, *line);
			*offset = off;
			return true;
		}
		off += scan_bytes(mode, d->seg[i].what);
	}
	return false;
}

uint8_t sstv_tx_layout(uint8_t mode, sstv_tx_scan_t scans[SSTV_TX_SCANS_MAX], uint16_t *periods, uint8_t *per_period)
{
	if (mode >= SSTV_MODES)
		return 0;
	const txdef_t *d = &defs[mode];
	uint8_t n = 0;
	for (uint8_t i = 0; i < d->nseg && n < SSTV_TX_SCANS_MAX; i++) {
		if (d->seg[i].hz != 0)
			continue;
		scans[n].line = d->seg[i].line;
		scans[n].what = d->seg[i].what;
		scans[n].n = sstv_tx_scan_w(mode, d->seg[i].what);
		n++;
	}
	*periods = d->periods;
	*per_period = d->per_period;
	return n;
}

void sstv_tx_unpack(const uint8_t *in, uint8_t *out, uint16_t n)
{
	for (uint16_t i = 0; i + 4u <= n; i += 4u, in += 3) {
		uint32_t w = (uint32_t)in[0] << 16 | (uint32_t)in[1] << 8 | in[2];
		for (uint8_t k = 0; k < 4u; k++) {
			uint8_t v = (uint8_t)((w >> (18u - 6u * k)) & 0x3Fu);
			out[i + k] = (uint8_t)(v << 2 | v >> 4);	// 0-63 to 0-255
		}
	}
}

static void begin(sstv_tx_t *t);

void sstv_tx_init(sstv_tx_t *t, uint8_t mode, const sstv_tx_source_t *src, void *src_ctx, sstv_tx_row_fn row_fn,
		  void *row_ctx, uint16_t out_w, const char *call)
{
	memset(t, 0, sizeof(*t));
	t->mode = mode < SSTV_MODES ? mode : SSTV_ROBOT36;
	t->part = SSTV_TX_HEADER;
	t->pix = -1;
	t->src = src;
	t->src_ctx = src_ctx;
	t->row_fn = row_fn;
	t->row_ctx = row_ctx;
	t->out_w = out_w > SSTV_W_MAX ? SSTV_W_MAX : out_w;
	// The FSK ID, as MMSSTV and PySSTV send it: 0x20, 0x2A, each character less 0x20, 0x01
	size_t k = 0;
	while (call != NULL && call[k] != '\0' && k < SSTV_TX_CALL_MAX)
		k++;
	if (k != 0) {
		t->fsk[t->fsk_n++] = 0x20;
		t->fsk[t->fsk_n++] = 0x2A;
		for (size_t i = 0; i < k; i++) {
			char c = call[i];
			c = c >= 'a' && c <= 'z' ? (char)(c - 'a' + 'A') : c;
			t->fsk[t->fsk_n++] = (uint8_t)((uint8_t)c >= 0x20 && (uint8_t)c < 0x60 ? c - 0x20 : 0);
		}
		t->fsk[t->fsk_n++] = 0x01;
	}
	begin(t);	// the leader's tone
}

// The part now: a tone (hz != 0) or a scan, and how long. False: the part is over (the next starts)
static bool segment(const sstv_tx_t *t, uint16_t *hz, uint32_t *us, uint8_t *what, uint8_t *line)
{
	const txdef_t *d = &defs[t->mode];
	*what = 0;
	*line = 0;
	switch (t->part) {
	case SSTV_TX_HEADER: {
		static const seg_t head[4] = { T(1900, 300000), T(1200, 10000), T(1900, 300000), T(1200, 30000) };
		uint8_t vis = sstv_modes[t->mode].vis;
		if (t->seg < 4u) {
			*hz = head[t->seg].hz;
			*us = head[t->seg].us;
		} else if (t->seg < 12u) {
			uint8_t bit = t->seg - 4u;
			uint8_t ones = (uint8_t)__builtin_popcount(vis & 0x7Fu);
			bool one = bit < 7u ? ((vis >> bit) & 1u) != 0 : (ones & 1u) != 0;	// the 8th: even parity
			*hz = one ? 1100u : 1300u;
			*us = 30000u;
		} else if (t->seg == 12u) {
			*hz = 1200u;	// the stop bit
			*us = 30000u;
		} else if (t->seg == 13u && d->first_us != 0) {
			*hz = 1200u;	// Scottie's sync before the first line
			*us = d->first_us;
		} else {
			return false;
		}
		return true;
	}
	case SSTV_TX_PICTURE: {
		if (t->seg >= d->nseg)
			return false;
		const seg_t *s = &d->seg[t->seg];
		uint16_t pl = (uint16_t)(t->period * d->per_period + s->line);
		*hz = s->hz == SEP_ALT ? (pl & 1u ? 2300u : 1500u) : s->hz;
		*us = s->us;
		*what = scan_what(s->what, pl);
		*line = s->line;
		return true;
	}
	case SSTV_TX_FSKID:
		if (t->seg >= (uint16_t)(t->fsk_n * 6u))
			return false;
		*hz = (t->fsk[t->seg / 6u] >> (t->seg % 6u)) & 1u ? 1900u : 2100u;
		*us = FSK_BIT_US;
		return true;
	default:
		return false;
	}
}

// The scan's value k: the source's, or gray without one
static uint8_t value(const sstv_tx_t *t, uint16_t k)
{
	return t->have ? t->src->value(t->src_ctx, k) : 128u;
}

// A Y scan's values over output pixel x, averaged (out_w is never wider than a luminance scan)
static uint8_t over(const sstv_tx_t *t, uint16_t x)
{
	uint16_t w = t->out_w, n = t->nvals;
	uint16_t a = (uint16_t)((uint32_t)x * n / w), b = (uint16_t)((uint32_t)(x + 1u) * n / w);
	uint32_t sum = 0, cnt = 0;
	do {
		sum += value(t, a);
		cnt++;
	} while (++a < b);
	return (uint8_t)(sum / cnt);
}

// A scan's end: its part of the line's luminance, and the line to the preview when it is done; the source lets go
static void scan_end(sstv_tx_t *t, uint8_t what, uint8_t seg_line)
{
	const txdef_t *d = &defs[t->mode];
	uint16_t line = (uint16_t)(t->period * d->per_period + seg_line);
	bool rgb = what == SSTV_TXS_R || what == SSTV_TXS_G || what == SSTV_TXS_B;
	if (t->row_fn != NULL && t->out_w != 0) {
		if (what == SSTV_TXS_Y) {
			for (uint16_t x = 0; x < t->out_w; x++)
				t->gray[x] = over(t, x);
			t->row_fn(t->row_ctx, line, t->gray, t->out_w);
		} else if (rgb) {
			// R 77, G 150, B 29 of 256 (the luminance's weights), each scan's values put out_w wide
			uint16_t wt = what == SSTV_TXS_R ? 77u : what == SSTV_TXS_G ? 150u : 29u;
			for (uint16_t x = 0; x < t->out_w; x++)
				t->lum[x] = (uint16_t)(t->lum[x] +
						       value(t, (uint16_t)((uint32_t)x * t->nvals / t->out_w)) * wt);
			if (what == SSTV_TXS_R) {	// the line's last scan (Martin and Scottie send red last)
				for (uint16_t x = 0; x < t->out_w; x++)
					t->gray[x] = (uint8_t)(t->lum[x] >> 8);
				t->row_fn(t->row_ctx, line, t->gray, t->out_w);
				memset(t->lum, 0, sizeof(t->lum));
			}
		}
	}
	if (what == SSTV_TXS_Y || what == SSTV_TXS_R)
		t->lines_done = (uint16_t)(line + 1u);
	if (t->have && t->src->end != NULL)
		t->src->end(t->src_ctx);
	t->have = false;
}

// A part begins: its tone, or the scan's source
static void begin(sstv_tx_t *t)
{
	uint16_t hz;
	uint32_t us;
	uint8_t what, line;
	if (!segment(t, &hz, &us, &what, &line))
		return;
	t->pix = -1;
	if (hz != 0) {
		t->inc = step_hz(hz);
		return;
	}
	const txdef_t *d = &defs[t->mode];
	t->nvals = sstv_tx_scan_w(t->mode, what);
	uint16_t pl = (uint16_t)(t->period * d->per_period + line);
	t->have = t->src != NULL && t->src->begin(t->src_ctx, pl, what, t->nvals);
	if (!t->have)
		t->misses++;	// none now: gray
}

// The part now is over: the next, in this part or the one after
static void next(sstv_tx_t *t)
{
	uint16_t hz;
	uint32_t us;
	uint8_t what, line;
	if (segment(t, &hz, &us, &what, &line) && hz == 0)
		scan_end(t, what, line);
	t->seg++;
	for (;;) {
		if (segment(t, &hz, &us, &what, &line))
			break;
		t->seg = 0;
		if (t->part == SSTV_TX_PICTURE && ++t->period < defs[t->mode].periods)
			continue;
		t->part++;
		if (t->part == SSTV_TX_FSKID && t->fsk_n == 0)
			t->part++;
		if (t->part >= SSTV_TX_DONE) {
			t->part = SSTV_TX_DONE;
			return;
		}
	}
	begin(t);
}

size_t sstv_tx_pcm(sstv_tx_t *t, int16_t *out, size_t n, int16_t amp)
{
	size_t i = 0;
	while (i < n && t->part != SSTV_TX_DONE) {
		uint16_t hz;
		uint32_t us;
		uint8_t what, line;
		(void)segment(t, &hz, &us, &what, &line);
		if (hz == 0) {
			// the pixel this sample's time falls in
			int16_t k = (int16_t)((uint32_t)t->t_us * t->nvals / us);
			if (k != t->pix) {
				t->pix = k;
				t->inc = step_value(value(t, (uint16_t)k));
			}
		}
		out[i++] = (int16_t)((sine(t->phase) * amp) >> 15);
		if (t->track != NULL)
			t->track(t->track_ctx, (int32_t)(t->inc >> 16) - A_1700);	// the step, 65536ths of a turn
		t->phase += t->inc;
		t->t_us += US_SAMPLE;
		while (t->t_us >= us && t->part != SSTV_TX_DONE) {
			t->t_us -= us;
			next(t);
			if (t->part != SSTV_TX_DONE)
				(void)segment(t, &hz, &us, &what, &line);
		}
	}
	for (size_t k = i; k < n; k++)
		out[k] = 0;
	return i;
}

// --- Test patterns ---


static const uint8_t bars[8][3] = { { 255, 255, 255 }, { 255, 255, 0 }, { 0, 255, 255 }, { 0, 255, 0 },
				    { 255, 0, 255 }, { 255, 0, 0 }, { 0, 0, 255 }, { 0, 0, 0 } };

// The callsign in the band from row y0 to the picture's foot, white on black: font_5x8 scaled up, centered
static bool call_px(const sstv_pat_src_t *p, uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t y0)
{
	size_t len = strlen(p->call);
	if (len == 0)
		return false;
	uint16_t band = (uint16_t)(h - y0);
	uint16_t sc = (uint16_t)(band * 7u / 10u / font_5x8.h);	// the letters 70 % of the band high
	uint16_t cw = font_5x8.w + 1u;
	while (sc > 1u && (uint32_t)len * cw * sc > (uint32_t)w * 9u / 10u)
		sc--;
	if (sc == 0)
		sc = 1;
	uint16_t tw = (uint16_t)(len * cw * sc), th = (uint16_t)(font_5x8.h * sc);
	uint16_t x0 = (uint16_t)((w - tw) / 2u), ty = (uint16_t)(y0 + (band - th) / 2u);
	if (x < x0 || x >= x0 + tw || y < ty || y >= ty + th)
		return false;
	uint16_t col = (uint16_t)((x - x0) / sc), row = (uint16_t)((y - ty) / sc);
	uint16_t ci = col / cw, cx = col % cw;
	if (cx >= font_5x8.w)
		return false;
	int top, rows;
	const uint8_t *g = font_glyph(&font_5x8, (uint8_t)p->call[ci], &top, &rows);
	if (g == NULL || (int)row < top || (int)row >= top + rows)
		return false;
	uint8_t bits = g[(row - top) * (uint32_t)((font_5x8.w * font_5x8.bpp + 7u) / 8u)];
	return (bits & (0x80u >> (cx * font_5x8.bpp))) != 0;
}

// The pattern's color at (x, y) of a w x h picture
static void pat_rgb(const sstv_pat_src_t *p, uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint8_t rgb[3])
{
	uint16_t foot = (uint16_t)(h * 80u / 100u);
	if (p->pattern == SSTV_PAT_GRID)
		foot = (uint16_t)(h * 86u / 100u);
	if (y >= foot) {
		uint8_t v = call_px(p, x, y, w, h, foot) ? 255u : 0u;
		rgb[0] = rgb[1] = rgb[2] = v;
		return;
	}
	switch (p->pattern) {
	case SSTV_PAT_BARS:
		if (y < h * 64u / 100u) {
			memcpy(rgb, bars[(uint32_t)x * 8u / w], 3);
		} else {
			uint8_t v = (uint8_t)((uint32_t)x * 16u / w * 255u / 15u);	// 16 steps of gray
			rgb[0] = rgb[1] = rgb[2] = v;
		}
		return;
	case SSTV_PAT_GRAY: {
		uint8_t v = y < h * 55u / 100u ? (uint8_t)((uint32_t)x * 16u / w * 255u / 15u) :
			    (uint8_t)((uint32_t)x * 255u / (w - 1u));	// steps, then a smooth ramp
		rgb[0] = rgb[1] = rgb[2] = v;
		return;
	}
	default: {
		// 16 columns and 12 rows of white lines (square on a 4:3 screen), a yellow circle, a red cross in the middle
		// The circle and the cross in the middle of what is above the callsign's band
		uint32_t cx = w / 2u, cy = foot / 2u;
		int32_t dx = (int32_t)x - (int32_t)cx, dy = (int32_t)y - (int32_t)cy;
		// on the 4:3 screen: x in quarters of the width, y in thirds of the height, both in 1/1200
		int64_t ux = (int64_t)dx * 1600 / w, uy = (int64_t)dy * 1200 / h;
		int64_t r0 = (int64_t)foot * 1200 * 42 / 100 / h;	// a radius 0.42 of that height
		int64_t r2 = ux * ux + uy * uy, rr = r0 * r0;
		int32_t lw = w >= 640u ? 2 : 1;	// the lines' width
		if (r2 >= rr - 2 * r0 * 9 * lw && r2 <= rr + 2 * r0 * 9 * lw) {
			rgb[0] = 255; rgb[1] = 255; rgb[2] = 0;
			return;
		}
		if ((dx >= -lw && dx <= lw && uy > -100 && uy < 100) || (dy >= -lw && dy <= lw && ux > -100 && ux < 100)) {
			rgb[0] = 255; rgb[1] = 0; rgb[2] = 0;
			return;
		}
		bool line = (uint32_t)x * 16u % w < 16u * (uint32_t)lw || (uint32_t)y * 12u % h < 12u * (uint32_t)lw;
		rgb[0] = rgb[1] = rgb[2] = line ? 255u : 0u;
		return;
	}
	}
}

static uint8_t clamp8(int32_t v)
{
	return (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
}

static bool pat_begin(void *ctx, uint16_t line, uint8_t what, uint16_t n)
{
	sstv_pat_src_t *p = ctx;
	p->line = line;
	p->what = what;
	p->n = n;
	return true;
}

static uint8_t pat_value(void *ctx, uint16_t k)
{
	const sstv_pat_src_t *p = ctx;
	uint8_t mode = p->mode < SSTV_MODES ? p->mode : 0;
	uint16_t w = sstv_modes[mode].width, h = sstv_tx_lines(mode);
	uint8_t c[3];
	pat_rgb(p, (uint16_t)((uint32_t)k * w / (p->n ? p->n : 1u)), p->line, w, h, c);
	int32_t r = c[0], g = c[1], b = c[2];
	switch (p->what) {
	case SSTV_TXS_R: return c[0];
	case SSTV_TXS_G: return c[1];
	case SSTV_TXS_B: return c[2];
	// The color differences as JPEG and PIL write them (full range, 128 for none)
	case SSTV_TXS_RY: return clamp8(128 + ((128 * r - 107 * g - 21 * b) >> 8));
	case SSTV_TXS_BY: return clamp8(128 + ((-43 * r - 85 * g + 128 * b) >> 8));
	default: return clamp8((77 * r + 150 * g + 29 * b) >> 8);
	}
}

const sstv_tx_source_t sstv_pat_source = { pat_begin, pat_value, NULL };
