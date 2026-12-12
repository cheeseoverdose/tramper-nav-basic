// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Copyright (c) 2026 The Tramper Nav Basic Authors
// D-STAR on air (core/dstar/dstar.c): P_FCS against the HDLC check value, the radio header against a reference encoder
// written here bit by bit from the JARL standard (the register, the matrix filled down its columns and read along its
// rows, the scrambler), decoded clean, through errors and with the code's outputs the other way round; the data
// segment's scrambling against the scrambler's first bits; the slow data's message and header.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dstar/dstar.h"

static int failures, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint32_t rng_state = 0xD57A2;
static uint32_t rng(void)
{
	rng_state ^= rng_state << 13;
	rng_state ^= rng_state >> 17;
	rng_state ^= rng_state << 5;
	return rng_state;
}

// ── the reference: Ap1, Ap2, Ap3 as the standard words them ──
static uint8_t ref_scrambler(uint8_t *reg)	// x^7 + x^4 + 1, the register all ones at the start
{
	uint8_t out = (uint8_t)(((*reg >> 6) & 1u) ^ ((*reg >> 3) & 1u));
	*reg = (uint8_t)(((*reg << 1) | out) & 0x7Fu);
	return out;
}

static void ref_encode(const uint8_t bytes[DSTAR_HEADER_BYTES], bool g2_first, uint8_t air[DSTAR_HEADER_BITS])
{
	uint8_t coded[DSTAR_HEADER_BITS];
	int n = 0, x1 = 0, x2 = 0;	// X1, X2 set to zero before encoding
	for (int i = 0; i < 330; i++) {
		int b = i < 328 ? (bytes[i / 8] >> (i % 8)) & 1 : 0;	// from the LSB, then two zero bits
		int g1 = b ^ x1 ^ x2, g2 = b ^ x2;
		coded[n++] = (uint8_t)(g2_first ? g2 : g1);
		coded[n++] = (uint8_t)(g2_first ? g1 : g2);
		x2 = x1;
		x1 = b;
	}
	// the matrix: 24 rows, written from the left top downward, read from the left top to the right; cell (r, c)
	// holds coded bit r + 24 c, the last column only rows 0..11
	int k = 0;
	for (int r = 0; r < 24; r++)
		for (int c = 0; c < 28; c++)
			if (r + 24 * c < DSTAR_HEADER_BITS)
				air[k++] = coded[r + 24 * c];
	uint8_t reg = 0x7F;
	for (int i = 0; i < DSTAR_HEADER_BITS; i++)
		air[i] ^= ref_scrambler(&reg);
}

static void soft_of(const uint8_t *bits, int n, int8_t *soft)
{
	for (int i = 0; i < n; i++)
		soft[i] = bits[i] ? 96 : -96;
}

static void test_fcs(void)
{
	CHECK(dstar_fcs((const uint8_t *)"123456789", 9) == 0x906E, "the HDLC check value: %04X", dstar_fcs((const uint8_t *)"123456789", 9));
}

static void fill_header(dstar_header_t *h)
{
	h->flag[0] = 0;
	h->flag[1] = 0;
	h->flag[2] = 0;
	memcpy(h->rpt2, "DIRECT  ", DSTAR_CALL);
	memcpy(h->rpt1, "DIRECT  ", DSTAR_CALL);
	memcpy(h->ur, "CQCQCQ  ", DSTAR_CALL);
	memcpy(h->my, "ZL1ABC  ", DSTAR_CALL);
	memcpy(h->sfx, "DM32", DSTAR_SUFFIX);
}

static void test_header(void)
{
	static dstar_header_mem_t m;
	dstar_header_t h, back;
	uint8_t bytes[DSTAR_HEADER_BYTES], out[DSTAR_HEADER_BYTES], air[DSTAR_HEADER_BITS], ref[DSTAR_HEADER_BITS];
	int8_t soft[DSTAR_HEADER_BITS];
	fill_header(&h);
	dstar_header_pack(&h, bytes);
	CHECK(dstar_header_unpack(bytes, &back) && memcmp(&back, &h, sizeof h) == 0, "pack and unpack");
	bytes[30] ^= 4;
	CHECK(!dstar_header_unpack(bytes, &back), "a changed byte fails P_FCS");
	bytes[30] ^= 4;

	dstar_header_encode(bytes, air);
	ref_encode(bytes, false, ref);
	CHECK(memcmp(air, ref, sizeof air) == 0, "the encoder is the standard's, bit for bit");

	int fixed = -1;
	soft_of(air, DSTAR_HEADER_BITS, soft);
	CHECK(dstar_header_decode(soft, out, &fixed, &m) && memcmp(out, bytes, sizeof out) == 0 && fixed == 0,
	      "clean: decoded, nothing fixed (%d)", fixed);

	// a burst on air is spread by the interleave: 24 bits wrong in a row always decode. Bits wrong at random: the
	// rate 1/2, constraint length 3 code corrects most blocks with 1 % of its bits wrong, fewer as it rises
	for (int trial = 0; trial < 50; trial++) {
		soft_of(air, DSTAR_HEADER_BITS, soft);
		int at = (int)(rng() % (DSTAR_HEADER_BITS - 24));
		for (int i = 0; i < 24; i++)
			soft[at + i] = (int8_t)-soft[at + i];
		bool ok = dstar_header_decode(soft, out, &fixed, &m) && memcmp(out, bytes, sizeof out) == 0;
		CHECK(ok && fixed == 24, "trial %d: a burst of 24: decoded (fixed %d)", trial, fixed);
	}
	for (int wrong = 4; wrong <= 24; wrong += 10) {
		int good = 0;
		for (int trial = 0; trial < 200; trial++) {
			soft_of(air, DSTAR_HEADER_BITS, soft);
			for (int i = 0; i < wrong; i++) {
				int j = (int)(rng() % DSTAR_HEADER_BITS);
				soft[j] = (int8_t)-soft[j];
			}
			good += dstar_header_decode(soft, out, NULL, &m) && memcmp(out, bytes, sizeof out) == 0;
		}
		printf("header: %d bits wrong at random: %d of 200 decoded\n", wrong, good);
		CHECK(good >= (wrong <= 4 ? 200 : wrong <= 14 ? 190 : 140), "%d wrong: %d of 200", wrong, good);
	}
	// soft values help: 40 bits barely wrong (small values) among good ones
	soft_of(air, DSTAR_HEADER_BITS, soft);
	for (int i = 0; i < 40; i++) {
		int j = (int)(rng() % DSTAR_HEADER_BITS);
		soft[j] = (int8_t)(soft[j] > 0 ? -8 : 8);
	}
	CHECK(dstar_header_decode(soft, out, &fixed, &m) && memcmp(out, bytes, sizeof out) == 0, "40 weak errors");

	// the code's outputs the other way round: found by the second try
	ref_encode(bytes, true, ref);
	soft_of(ref, DSTAR_HEADER_BITS, soft);
	CHECK(dstar_header_decode(soft, out, &fixed, &m) && memcmp(out, bytes, sizeof out) == 0, "G2 first");

	// noise is no header
	int found = 0;
	for (int trial = 0; trial < 200; trial++) {
		for (int i = 0; i < DSTAR_HEADER_BITS; i++)
			soft[i] = (int8_t)((int)(rng() % 193) - 96);
		found += dstar_header_decode(soft, out, NULL, &m);
	}
	CHECK(found == 0, "noise decoded as a header %d times", found);
}

static void test_data_segment(void)
{
	uint8_t reg = 0x7F, bits[24], mask[3];
	for (int i = 0; i < 24; i++)
		bits[i] = ref_scrambler(&reg);
	dstar_bits_to_bytes(bits, 24, mask);
	CHECK(memcmp(mask, dstar_data_mask, 3) == 0, "the data mask is the scrambler's first 24 bits (%02X %02X %02X)",
	      mask[0], mask[1], mask[2]);
	// the sync: 1010101010, then 1101000 twice, in the order sent
	static const char sync[] = "101010101011010001101000";
	for (int i = 0; i < 24; i++)
		bits[i] = (uint8_t)(sync[i] - '0');
	dstar_bits_to_bytes(bits, 24, mask);
	CHECK(memcmp(mask, dstar_sync_data, 3) == 0, "the sync's data segment");
	// the end: 32 bits of 1010.., 000100110101111, then 0
	static const char end[] = "10101010101010101010101010101010" "000100110101111" "0";
	uint8_t eb[48], e[6];
	for (int i = 0; i < 48; i++)
		eb[i] = (uint8_t)(end[i] - '0');
	dstar_bits_to_bytes(eb, 48, e);
	CHECK(memcmp(e, dstar_end, 6) == 0, "the end pattern");
}

// The slow data a transmitter sends: blocks of a mini header and five bytes over two frames, scrambled
static void send_block(dstar_slow_t *s, int first, const uint8_t b[6], int *blocks)
{
	uint8_t seg[3];
	for (int half = 0; half < 2; half++) {
		for (int i = 0; i < 3; i++)
			seg[i] = (uint8_t)(b[3 * half + i] ^ dstar_data_mask[i]);
		*blocks += dstar_slow_put(s, first + half, seg);
	}
}

static void test_slow_data(void)
{
	dstar_slow_t s;
	dstar_slow_reset(&s);
	static const char msg[] = "HELLO FROM ZL1ABC   ";
	int blocks = 0;
	for (int i = 0; i < 4; i++) {
		uint8_t b[6] = { (uint8_t)(DSTAR_SLOW_MSG | i) };
		memcpy(b + 1, msg + 5 * i, 5);
		send_block(&s, 1 + 2 * i, b, &blocks);
	}
	CHECK(blocks == 4 && s.text_have == 0x0F && memcmp(s.text, msg, DSTAR_SLOW_TEXT) == 0, "the message");
	// a block whose first half was lost is dropped
	dstar_slow_reset(&s);
	uint8_t seg[3] = { 0, 0, 0 }, b[6] = { DSTAR_SLOW_MSG | 2, 'A', 'B', 'C', 'D', 'E' };
	CHECK(!dstar_slow_put(&s, 10, seg) && s.text_have == 0, "a second half alone");
	blocks = 0;
	send_block(&s, 9, b, &blocks);
	CHECK(blocks == 1 && s.text_have == 4 && memcmp(s.text + 10, "ABCDE", 5) == 0, "block 2 alone");
	// the radio header again, five bytes a block
	dstar_header_t h;
	uint8_t bytes[DSTAR_HEADER_BYTES];
	fill_header(&h);
	dstar_header_pack(&h, bytes);
	dstar_slow_reset(&s);
	blocks = 0;
	for (int at = 0, f = 1; at < DSTAR_HEADER_BYTES; at += 5, f = f + 2 > 19 ? 1 : f + 2) {
		int n = DSTAR_HEADER_BYTES - at < 5 ? DSTAR_HEADER_BYTES - at : 5;
		uint8_t hb[6] = { (uint8_t)(DSTAR_SLOW_HEADER | n) };
		memcpy(hb + 1, bytes + at, (size_t)n);
		send_block(&s, f, hb, &blocks);
	}
	CHECK(s.hdr_ok && memcmp(s.hdr, bytes, sizeof bytes) == 0, "the header in the slow data");
}

int main(void)
{
	test_fcs();
	test_header();
	test_data_segment();
	test_slow_data();
	printf(failures ? "# FAILED dstarTest: %d of %d\n" : "# PASSED dstarTest: %d checks\n", failures ? failures : checks,
	       checks);
	return failures != 0;
}
