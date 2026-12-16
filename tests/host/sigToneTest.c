// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Signaling tones (core/radio/sigtone.c): which outputs sound where, the presets, the length cap and the sample
// generator (length, silence, no samples after the end, the pitch, the power-up's noise, slide and ding)
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "radio/sigtone.h"

static int failures, checks;
#define CHECK(c) do { checks++; if (!(c)) { failures++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static void test_out(void)
{
	CHECK(!sig_out_local(SIG_OUT_DEFAULT) && !sig_out_local(SIG_OUT_OFF) && sig_out_local(SIG_OUT_LOCAL) &&
	      !sig_out_local(SIG_OUT_AIR) && sig_out_local(SIG_OUT_BOTH));
	CHECK(sig_out_air(SIG_OUT_AIR, SIG_EV_BEGIN) && sig_out_air(SIG_OUT_BOTH, SIG_EV_END) &&
	      !sig_out_air(SIG_OUT_LOCAL, SIG_EV_END) && !sig_out_air(SIG_OUT_DEFAULT, SIG_EV_BEGIN));
	// nothing is sent when a reception ends
	CHECK(!sig_out_air(SIG_OUT_AIR, SIG_EV_IDLE) && !sig_out_air(SIG_OUT_BOTH, SIG_EV_IDLE));
	CHECK(sig_out_clean(SIG_OUT_AIR, SIG_EV_IDLE) == SIG_OUT_DEFAULT && sig_out_clean(SIG_OUT_BOTH, SIG_EV_IDLE) == SIG_OUT_DEFAULT);
	CHECK(sig_out_clean(SIG_OUT_BOTH, SIG_EV_END) == SIG_OUT_BOTH && sig_out_clean(SIG_OUT_LOCAL, SIG_EV_IDLE) == SIG_OUT_LOCAL);
	CHECK(sig_out_clean(200, SIG_EV_BEGIN) == SIG_OUT_DEFAULT && sig_out_clean(SIG_OUT_COUNT, SIG_EV_END) == SIG_OUT_DEFAULT);
}

// What the radio core and the audio side take as the steps' count, length and "a chain is set"
static bool chain_set(const uint8_t ms10[SIG_STEPS])
{
	return ms10[0] != 0;
}

static uint32_t total_ms(const beep_seg_t *s, uint8_t n)
{
	uint32_t t = 0;
	for (uint8_t i = 0; i < n; i++) {
		t += s[i].ms;
	}
	return t;
}

static uint32_t gen_samples(const beep_seg_t *s, uint8_t n)
{
	return total_ms(s, n) * 8;
}

static bool gen_done(const beep_gen_t *g)
{
	return g->i >= g->n;
}

static void test_chain(void)
{
	beep_seg_t s[SIG_STEPS];
	uint16_t hz[SIG_STEPS] = { 0 };
	uint8_t ms[SIG_STEPS] = { 0 };

	// no step: the event's standard sound, whatever the frequencies say
	CHECK(!chain_set(ms));
	hz[0] = 1234;
	uint8_t n = sig_chain(hz, ms, SIG_EV_BEGIN, s);
	CHECK(n == 3 && s[0].hz == 1600 && s[1].hz == 0 && s[2].hz == 1600);
	n = sig_chain(hz, ms, SIG_EV_END, s);
	CHECK(n == 3 && s[0].hz == 1200 && s[2].hz == 900);
	n = sig_chain(hz, ms, SIG_EV_IDLE, s);
	CHECK(n == 3 && s[0].hz == 1200);

	// a CPS call tone: a pause, then four tones of 40 ms
	static const uint16_t c5h[SIG_STEPS] = { 0, 1570, 1050, 1570, 1320 };
	static const uint8_t c5m[SIG_STEPS] = { 4, 4, 4, 4, 4 };
	CHECK(chain_set(c5m));
	n = sig_chain(c5h, c5m, SIG_EV_BEGIN, s);
	CHECK(n == 5 && s[0].hz == 0 && s[1].hz == 1570 && s[2].hz == 1050 && s[3].hz == 1570 && s[4].hz == 1320);
	CHECK(s[0].ms == 40 && s[4].ms == 40 && total_ms(s, n) == 200);

	// a step of length 0 ends the chain: what follows it is ignored
	static const uint16_t eh[SIG_STEPS] = { 640, 950, 2000, 0, 0 };
	static const uint8_t em[SIG_STEPS] = { 10, 5, 0, 7, 7 };
	n = sig_chain(eh, em, SIG_EV_END, s);
	CHECK(n == 2 && s[0].hz == 640 && s[0].ms == 100 && s[1].hz == 950 && s[1].ms == 50);

	// a first step of length 0 is no chain at all, even with later steps
	static const uint8_t zm[SIG_STEPS] = { 0, 9, 9, 9, 9 };
	CHECK(!chain_set(zm));
	n = sig_chain(eh, zm, SIG_EV_END, s);
	CHECK(n == 3 && s[0].hz == 1200);

	// a frequency above the band is cut, and so is the total length (10 x 255 x 10 ms would be 25 s)
	static const uint16_t bh[SIG_STEPS] = { 9000, 1000, 1000, 1000, 1000 };
	static const uint8_t bm[SIG_STEPS] = { 255, 255, 255, 255, 255, 255, 255, 255, 255, 255 };
	n = sig_chain(bh, bm, SIG_EV_END, s);
	CHECK(n == 1 && s[0].hz == SIG_HZ_MAX && total_ms(s, n) == SIG_MAX_MS);
	static const uint8_t cm[SIG_STEPS] = { 30, 30, 30, 30, 30 };	// 300 ms each: the third fills the 900 ms
	n = sig_chain(bh, cm, SIG_EV_END, s);
	CHECK(n == 3 && s[0].ms == 300 && s[2].ms == 300 && total_ms(s, n) == SIG_MAX_MS);
	static const uint8_t dm[SIG_STEPS] = { 50, 30, 20, 10, 10 };	// 500, 300, then 100 of the next 200
	n = sig_chain(bh, dm, SIG_EV_END, s);
	CHECK(n == 3 && s[0].ms == 500 && s[1].ms == 300 && s[2].ms == 100);

	// an eight tone ZVEI key at 70 ms each fits, and ten steps of 90 ms are the whole 900
	static const uint16_t zh[SIG_STEPS] = { 1830, 2200, 1830, 1400, 1270, 1670, 1160, 1060, 0, 0 };
	static const uint8_t zm8[SIG_STEPS] = { 7, 7, 7, 7, 7, 7, 7, 7, 0, 0 };
	n = sig_chain(zh, zm8, SIG_EV_BEGIN, s);
	CHECK(n == 8 && s[7].hz == 1060 && total_ms(s, n) == 560);
	static const uint8_t tm[SIG_STEPS] = { 9, 9, 9, 9, 9, 9, 9, 9, 9, 9 };
	n = sig_chain(zh, tm, SIG_EV_BEGIN, s);
	CHECK(n == 10 && total_ms(s, n) == SIG_MAX_MS);
}

// Zero crossings of a block: about 2 * hz * seconds
static int crossings(const int16_t *p, int n)
{
	int c = 0;
	for (int i = 1; i < n; i++) {
		if ((p[i - 1] < 0) != (p[i] < 0)) {
			c++;
		}
	}
	return c;
}

// The settings area's record (docs/spec/codeplug-settings.md 3): outputs first, then the first five frequencies (u16 little endian)
// and five lengths, then the other five of each (the first version's layout is the front of this one). Short reads zero-filled, long from the front, what the setting can't take reads as absent
static void test_rec(void)
{
	sig_rec_t r = { SIG_OUT_BOTH, SIG_OUT_LOCAL, { 1600, 0, 800, 3400, 10, 1060, 0, 0, 0, 2200 }, { 5, 0, 7, 60, 1, 7, 0, 0, 0, 9 } }, d;
	uint8_t b[SIG_REC_LEN + 4] = { 0 };
	CHECK(SIG_REC_LEN == 32);
	sig_rec_encode(&r, b);
	CHECK(b[0] == SIG_OUT_BOTH && b[1] == SIG_OUT_LOCAL && b[2] == (1600 & 0xFF) && b[3] == (1600 >> 8) &&
	      b[2 + 4] == (800 & 0xFF) && b[2 + 10] == 5 && b[2 + 10 + 3] == 60);
	CHECK(sig_rec_decode(b, SIG_REC_LEN, SIG_EV_END, &d) && d.dmr == SIG_OUT_BOTH && d.fm == SIG_OUT_LOCAL &&
	      d.hz[0] == 1600 && d.hz[3] == 3400 && d.ms10[2] == 7 && d.ms10[3] == 60);
	CHECK(sig_rec_decode(b, SIG_REC_LEN + 4, SIG_EV_END, &d) && d.hz[4] == 10 && d.hz[5] == 1060 && d.hz[9] == 2200 &&
	      d.ms10[5] == 7 && d.ms10[9] == 9);	// a later version's longer record, and the steps 6 to 10
	// The first version's record (five steps, 17 bytes) reads as it did, with the other five empty
	CHECK(sig_rec_decode(b, 17, SIG_EV_END, &d) && d.hz[3] == 3400 && d.ms10[3] == 60 && d.hz[5] == 0 && d.ms10[9] == 0);
	CHECK(sig_rec_decode(b, 2, SIG_EV_END, &d) && d.dmr == SIG_OUT_BOTH && d.hz[0] == 0 && d.ms10[0] == 0);	// short
	CHECK(!sig_rec_decode(b, 0, SIG_EV_END, &d));
	uint8_t c[SIG_REC_LEN];
	memcpy(c, b, sizeof c);
	c[0] = SIG_OUT_COUNT;
	CHECK(!sig_rec_decode(c, SIG_REC_LEN, SIG_EV_END, &d));
	memcpy(c, b, sizeof c);
	c[0] = SIG_OUT_AIR;	// the end of a reception has no air copy
	CHECK(!sig_rec_decode(c, SIG_REC_LEN, SIG_EV_IDLE, &d) && sig_rec_decode(c, SIG_REC_LEN, SIG_EV_END, &d));
	memcpy(c, b, sizeof c);
	c[1] = SIG_OUT_BOTH;	// FM's start tone goes on air as its end tone does
	CHECK(sig_rec_decode(c, SIG_REC_LEN, SIG_EV_BEGIN, &d) && sig_rec_decode(c, SIG_REC_LEN, SIG_EV_END, &d));
	CHECK(!sig_rec_decode(c, SIG_REC_LEN, SIG_EV_IDLE, &d));
	memcpy(c, b, sizeof c);
	c[3] = 0x20;	// 8192 Hz
	CHECK(!sig_rec_decode(c, SIG_REC_LEN, SIG_EV_END, &d));
	memcpy(c, b, sizeof c);
	c[2] = 1573 & 0xFF;	// a frequency off the 10 Hz grid
	c[3] = 1573 >> 8;
	CHECK(!sig_rec_decode(c, SIG_REC_LEN, SIG_EV_END, &d));
	memcpy(c, b, sizeof c);
	c[2 + 10 + 1] = 91;	// a length over the limit
	CHECK(!sig_rec_decode(c, SIG_REC_LEN, SIG_EV_END, &d));
}

static void test_gen(void)
{
	static int16_t pcm[8000];
	beep_seg_t one[] = { { 1000, 100 } };
	beep_gen_t g;
	CHECK(gen_samples(one, 1) == 800);
	beep_gen_start(&g, one, 1, 16000);
	memset(pcm, 0x55, sizeof(pcm));
	// 160 samples: the tone's first 100 ms is 800 samples, so the sequence goes on
	CHECK(beep_gen_block(&g, pcm, 160) && !gen_done(&g));
	int c = crossings(pcm + 16, 144);
	CHECK(c >= 2 * 1000 * 144 / 8000 - 2 && c <= 2 * 1000 * 144 / 8000 + 2);
	// the fade in: the first sample is silent, the peak is near the level
	int peak = 0;
	for (int i = 0; i < 160; i++) {
		peak = abs(pcm[i]) > peak ? abs(pcm[i]) : peak;
	}
	CHECK(pcm[0] == 0 && peak > 14000 && peak <= 16000);
	// the rest: 640 samples of the tone end the sequence; the unplayed part of the block is zero
	CHECK(!beep_gen_block(&g, pcm, 800 - 160 + 40));
	CHECK(gen_done(&g));
	for (int i = 800 - 160; i < 800 - 160 + 40; i++) {
		CHECK(pcm[i] == 0);
	}
	CHECK(pcm[800 - 160 - 1] == 0);	// fades out

	// a pause is silent, the next step goes on in phase (no jump to a full level at its first sample)
	beep_seg_t seq[] = { { 0, 40 }, { 1570, 40 }, { 1050, 40 } };
	beep_gen_start(&g, seq, 3, 20000);
	CHECK(gen_samples(seq, 3) == 960);
	CHECK(beep_gen_block(&g, pcm, 320));
	for (int i = 0; i < 320; i++) {
		CHECK(pcm[i] == 0);
	}
	CHECK(!beep_gen_block(&g, pcm, 640));
	c = crossings(pcm + 16, 320 - 32);
	CHECK(c >= 2 * 1570 * 288 / 8000 - 2 && c <= 2 * 1570 * 288 / 8000 + 2);
	c = crossings(pcm + 320 + 16, 320 - 32);
	CHECK(c >= 2 * 1050 * 288 / 8000 - 2 && c <= 2 * 1050 * 288 / 8000 + 2);
	CHECK(gen_done(&g));
	// after the end: zeros, and no longer "more"
	memset(pcm, 0x55, 320);
	CHECK(!beep_gen_block(&g, pcm, 160) && pcm[0] == 0 && pcm[159] == 0);

	// an empty sequence is done at once
	beep_gen_start(&g, one, 0, 1000);
	CHECK(gen_done(&g) && !beep_gen_block(&g, pcm, 160));
	// a level above full scale is held at full scale
	beep_gen_start(&g, one, 1, 99999);
	CHECK(g.amp == 32767);
}

// A frequency's strength in n samples at 8 kHz (a DFT bin), relative to full scale
static double level_at(const int16_t *pcm, int n, double hz)
{
	double re = 0, im = 0;
	for (int i = 0; i < n; i++) {
		re += pcm[i] * cos(2 * M_PI * hz * i / 8000.0);
		im -= pcm[i] * sin(2 * M_PI * hz * i / 8000.0);
	}
	return 2 * sqrt(re * re + im * im) / n / 32767.0;
}

static double rms_of(const int16_t *pcm, int n)
{
	double e = 0;
	for (int i = 0; i < n; i++) {
		e += (double)pcm[i] * pcm[i];
	}
	return sqrt(e / n) / 32767.0;
}

// A tone's pitch over n samples: its rises through zero
static double pitch_of(const int16_t *pcm, int n)
{
	int c = 0;
	for (int i = 0; i + 1 < n; i++) {
		c += pcm[i] < 0 && pcm[i + 1] >= 0;
	}
	return c * 8000.0 / n;
}

// The power-up's voices: white noise (BEEP_HZ_NOISE), a slide (BEEP_HZ_GLIDE) and a ding (BEEP_HZ_DING)
static void test_voices(void)
{
	static int16_t pcm[8000], again[8000];
	beep_gen_t g;

	// noise: under 0.75 of the level, 0.43 of it on average (an even spread), as much low as high, the same each
	// time
	beep_seg_t noise[] = { { BEEP_HZ_NOISE, 500 } };
	beep_gen_start(&g, noise, 1, 32767);
	CHECK(!beep_gen_block(&g, pcm, 4000));
	beep_gen_start(&g, noise, 1, 32767);
	CHECK(!beep_gen_block(&g, again, 4000));
	int peak = 0;
	for (int i = 0; i < 4000; i++) {
		peak = abs(pcm[i]) > peak ? abs(pcm[i]) : peak;
	}
	double r = rms_of(pcm + 100, 3800), lo = 0, hi = 0;
	for (int f = 300; f < 1800; f += 100) {
		lo += level_at(pcm + 100, 3800, f);
	}
	for (int f = 2300; f < 3800; f += 100) {
		hi += level_at(pcm + 100, 3800, f);
	}
	printf("noise: peak %d, rms %.3f, low %.3f high %.3f\n", peak, r, lo, hi);
	CHECK(peak <= 24576 && peak > 23000 && fabs(r - 0.433) < 0.02 && lo / hi > 0.7 && lo / hi < 1.4);
	CHECK(memcmp(pcm, again, sizeof(int16_t) * 4000) == 0 && pcm[0] == 0);

	// a slide from 1 to 3.1 kHz in 150 ms, evenly in pitch: a fifth of the way through, 1.25 kHz; at the end, 3.1
	beep_seg_t zip[] = { { 1000 | BEEP_HZ_GLIDE, 150 }, { 3100, 0 } };
	beep_gen_start(&g, zip, 2, 32767);
	CHECK(g.glide > 0);
	CHECK(beep_gen_block(&g, pcm, 1199));
	double end_hz = (double)g.step * 8000.0 / 4294967296.0;
	CHECK(!beep_gen_block(&g, pcm + 1199, 1));
	double early = pitch_of(pcm + 200, 80), late = pitch_of(pcm + 1100, 80);
	printf("slide: %.0f Hz at 30 ms, %.0f Hz at 140 ms, %.0f Hz at the end\n", early, late, end_hz);
	CHECK(fabs(end_hz - 3100) < 15 && early > 1100 && early < 1400 && late > 2700 && late < 3150);

	// a ding: 1175 Hz with its 2nd and 3rd overtones, the 3rd the strongest; 20 dB down within a fifth of a second
	beep_seg_t ding[] = { { 1175 | BEEP_HZ_DING, 600 } };
	beep_gen_start(&g, ding, 1, 32767);
	CHECK(g.voice != 0);
	CHECK(!beep_gen_block(&g, pcm, 4800));
	double h1 = level_at(pcm + 16, 400, 1175), h2 = level_at(pcm + 16, 400, 2350), h3 = level_at(pcm + 16, 400, 3525);
	double first = rms_of(pcm + 16, 400), later = rms_of(pcm + 1600, 400);
	printf("ding: overtones %.3f %.3f %.3f, %.1f dB down at 200 ms\n", h1, h2, h3, 20 * log10(first / later));
	CHECK(h3 > h1 && h3 > h2 && h1 > 0.1 && h2 > 0.1);
	CHECK(20 * log10(first / later) > 20 && later > 0.001);

	// no flag: a sine
	beep_seg_t plain[] = { { 1000, 100 } };
	beep_gen_start(&g, plain, 1, 32767);
	CHECK(g.voice == 0 && g.glide == 0);
	CHECK(!beep_gen_block(&g, pcm, 800));
	CHECK(level_at(pcm + 80, 640, 2000) < 0.01 && level_at(pcm + 80, 640, 1000) > 0.9);

	// pulses: one a turn, 4 times the level, each a single sample at 8000 / n Hz (31 samples apart at 258 Hz), the
	// first twice as high (past full scale: the rest in the next sample), no fade in, the train's mean nil; at a pitch
	// between whole periods the pulses split between two samples and stay as far apart on average
	beep_seg_t buzz[] = { { 258 | BEEP_HZ_PULSE, 98 } };
	beep_gen_start(&g, buzz, 1, 6000);
	CHECK(!beep_gen_block(&g, pcm, 784));
	int pulses = 0, last = -1, bad_gap = 0;
	long sum = 0;
	for (int i = 0; i < 784; i++) {
		sum += pcm[i];
		if (pcm[i] > 4000 && (i == 0 || pcm[i - 1] < 4000)) {
			if (last >= 0 && i - last != 31)
				bad_gap++;
			last = i;
			pulses++;
		}
	}
	printf("pulses: %d, first %d then %d, mean %ld\n", pulses, pcm[0], pcm[31], sum / 784);
	// level 6000: pulses of 24000, the first 48000, so 32767 and the rest after it
	CHECK(pulses == 26 && bad_gap == 0 && pcm[0] == 32767 && pcm[1] > 13000 && pcm[1] < 14500 && pcm[31] > 23000 &&
	      pcm[31] < 24100);
	CHECK(labs(sum / 784) < 250 && pcm[2] < 0 && pcm[2] > -1000);
	beep_seg_t split[] = { { 262 | BEEP_HZ_PULSE, 500 } };
	beep_gen_start(&g, split, 1, 6000);
	CHECK(!beep_gen_block(&g, pcm, 4000));
	double energy = 0;
	for (int i = 2; i < 4000; i++)
		energy += pcm[i] - pcm[15];	// above the baseline between pulses (the mean taken off)
	CHECK(fabs(energy / (24000.0 * 130.0) - 1.0) < 0.02);	// the 130 pulses after the first, each worth one
	CHECK(level_at(pcm + 100, 3800, 262) > 0.01 && level_at(pcm + 100, 3800, 2620) > 0.01);
	// the key is that buzz
	const beep_seg_t *key;
	CHECK(beep_pattern(BEEP_KEY, &key) == 1 && (key[0].hz & BEEP_HZ_PULSE) != 0 && key[0].ms == 98);

	// the power-up as Home shows after the ring: a slide into a ding; 0.75 s
	const beep_seg_t *boot;
	uint8_t n = beep_pattern(BEEP_BOOT, &boot);
	uint32_t ms = 0;
	bool slide = false, rings = false;
	for (uint8_t i = 0; i < n; i++) {
		ms += boot[i].ms & BEEP_MS_LEN;
		slide = slide || (boot[i].hz & BEEP_HZ_GLIDE) != 0;
		rings = rings || (boot[i].hz & BEEP_HZ_DING) != 0;
	}
	CHECK(n <= BEEP_SEGS_MAX && (boot[0].hz & BEEP_HZ_GLIDE) != 0 && slide && rings && ms == 750);
}

int main(void)
{
	test_out();
	test_chain();
	test_rec();
	test_gen();
	test_voices();
	printf("%d checks, %d failed\n", checks, failures);
	return failures != 0;
}
