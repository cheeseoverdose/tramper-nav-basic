// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Copyright (c) 2026 The Tramper Nav Basic Authors
// D-STAR on air (core/dstar/dstar.c): P_FCS against the HDLC check value, the radio header against a reference encoder
// written here bit by bit from the JARL standard (the register, the matrix filled down its columns and read along its
// rows, the scrambler), decoded clean, through errors and with the code's outputs the other way round; the data
// segment's scrambling against the scrambler's first bits; the slow data's message and header. Receive
// (dstar_rx.c): whole transmissions built here bit by bit through the framer: the header, the voice frames in order
// with their places, the message, the end; a transmission entered late, its header from the slow data; two in a row;
// a lost signal; noise.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dstar/dstar_rx.h"
#include "air/air_syms.h"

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
	memcpy(h->sfx, "PORT", DSTAR_SUFFIX);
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
	// entered in the middle of a round: found at the end of the next
	dstar_slow_reset(&s);
	int got_at = -1;
	for (int k = 3, f = 1; k < 27; k++, f = f + 2 > 19 ? 1 : f + 2) {
		int at = 5 * (k % 9), n = DSTAR_HEADER_BYTES - at < 5 ? DSTAR_HEADER_BYTES - at : 5;
		uint8_t hb[6] = { (uint8_t)(DSTAR_SLOW_HEADER | n) };
		memcpy(hb + 1, bytes + at, (size_t)n);
		send_block(&s, f, hb, &blocks);
		if (s.hdr_ok && got_at < 0)
			got_at = k;
	}
	CHECK(got_at == 17 && memcmp(s.hdr, bytes, sizeof bytes) == 0, "the header from the middle of a round: at %d",
	      got_at);
}

// ── whole transmissions, as a transmitter sends them ──
#define TX_MAX	(64 + 15 + DSTAR_HEADER_BITS + 200 * DSTAR_FRAME_BITS + 48 + 200)
static uint8_t tx_bits[TX_MAX];
static uint32_t tx_n;

static void put_bits(const uint8_t *bytes, int n)
{
	for (int a = 0; a < n; a++)
		tx_bits[tx_n++] = (uint8_t)((bytes[a / 8] >> (a % 8)) & 1u);
}

static void put_string(const char *s)
{
	while (*s)
		tx_bits[tx_n++] = (uint8_t)(*s++ - '0');
}

// The voice part of frame k: a pattern made from k, so order shows
static void voice_of(int k, uint8_t v[9])
{
	for (int i = 0; i < 9; i++)
		v[i] = (uint8_t)(k * 7 + i * 13);
}

// A transmission: bit sync, frame sync, the header, frames voice frames (the sync's data segment in each 21st from the
// first, the message and the header again in the slow data between), then the end
static void transmit(const dstar_header_t *h, int frames, const char *msg)
{
	uint8_t bytes[DSTAR_HEADER_BYTES], air[DSTAR_HEADER_BITS];
	dstar_header_pack(h, bytes);
	for (int i = 0; i < 64; i++)
		tx_bits[tx_n++] = (uint8_t)!(i & 1);
	put_string("111011001010000");
	dstar_header_encode(bytes, air);
	for (int i = 0; i < DSTAR_HEADER_BITS; i++)
		tx_bits[tx_n++] = air[i];
	// the slow data's blocks: the message (four), then the header again (nine), round and round
	uint8_t blocks[13][6];
	for (int i = 0; i < 4; i++) {
		blocks[i][0] = (uint8_t)(DSTAR_SLOW_MSG | i);
		memcpy(blocks[i] + 1, msg + 5 * i, 5);
	}
	for (int i = 0; i < 9; i++) {
		int at = 5 * i, n = DSTAR_HEADER_BYTES - at < 5 ? DSTAR_HEADER_BYTES - at : 5;
		memset(blocks[4 + i], 0x66, 6);
		blocks[4 + i][0] = (uint8_t)(DSTAR_SLOW_HEADER | n);
		memcpy(blocks[4 + i] + 1, bytes + at, (size_t)n);
	}
	int blk = 0;
	for (int k = 0; k < frames; k++) {
		uint8_t v[9], seg[3];
		voice_of(k, v);
		put_bits(v, DSTAR_VOICE_BITS);
		int n = k % DSTAR_SUPERFRAME;
		if (n == 0) {
			put_bits(dstar_sync_data, DSTAR_DATA_BITS);
			continue;
		}
		for (int i = 0; i < 3; i++)
			seg[i] = (uint8_t)(blocks[blk][3 * ((n - 1) & 1) + i] ^ dstar_data_mask[i]);
		put_bits(seg, DSTAR_DATA_BITS);
		if (!(n & 1))
			blk = (blk + 1) % 13;
	}
	put_bits(dstar_end, DSTAR_END_BITS);
	for (int i = 0; i < 100; i++)
		tx_bits[tx_n++] = (uint8_t)(rng() & 1);	// the receiver's noise after it
}

static struct {
	int starts, headers, ends, lost, voice, texts;
	bool start_header;
	dstar_header_t h;
	char text[DSTAR_SLOW_TEXT + 1];
	int first_k, last_k, order_bad;
	uint8_t places[400];
} rx_got;

static void on_start(const dstar_header_t *h, void *ctx)
{
	rx_got.starts++;
	rx_got.start_header = h != NULL;
	if (h)
		rx_got.h = *h;
	rx_got.last_k = -1;
}

static void on_header(const dstar_header_t *h, void *ctx)
{
	rx_got.headers++;
	rx_got.h = *h;
}

static void on_voice(const dstar_voice_t *v, void *ctx)
{
	// which frame k it is: the pattern voice_of made
	int k = -1;
	for (int c = 0; c < 256 && k < 0; c++) {
		uint8_t w[9];
		voice_of(c, w);
		if (memcmp(w, v->voice, 9) == 0)
			k = c;
	}
	if (rx_got.last_k >= 0 && k != rx_got.last_k + 1)
		rx_got.order_bad++;
	if (rx_got.voice == 0)
		rx_got.first_k = k;
	if (k >= 0 && k < 400 && v->n != k % DSTAR_SUPERFRAME)
		rx_got.order_bad++;
	rx_got.last_k = k;
	rx_got.voice++;
}

static void on_text(const char *text, void *ctx)
{
	rx_got.texts++;
	memcpy(rx_got.text, text, DSTAR_SLOW_TEXT);
}

static void on_end(bool lost, void *ctx)
{
	if (lost)
		rx_got.lost++;
	else
		rx_got.ends++;
}

static const dstar_rx_hooks_t rx_hooks = { .start = on_start, .header = on_header, .voice = on_voice, .text = on_text,
					   .end = on_end };

// tx_bits[from..to) into a receiver in chunks of 48 symbols, soft values at the nominal level with noise up to noise
static dstar_rx_stats_t receive(uint32_t from, uint32_t to, int noise)
{
	static uint8_t fbuf[(DSTAR_RX_BUF_SYMS + 3) / 4];
	static int8_t fsoft[DSTAR_RX_BUF_SYMS];
	static dstar_rx_t rx;
	static air_framer_t fr;

	memset(&rx_got, 0, sizeof rx_got);
	dstar_rx_init(&rx, &rx_hooks, NULL);
	air_framer_init(&fr, &dstar_air_mode, &rx, fbuf, fsoft, DSTAR_RX_BUF_SYMS);
	for (uint32_t at = from; at < to; at += 48) {
		uint8_t hard[12] = { 0 };
		int8_t sv[48];
		uint16_t n = (uint16_t)(to - at < 48 ? to - at : 48);
		air_chunk_t ch = { .t_us = at * 208u, .nsyms = n, .sync_at = -1, .hard = hard, .soft = sv };
		for (uint16_t i = 0; i < n; i++) {
			uint8_t b = tx_bits[at + i];
			int v = (b ? AIR_SOFT_OUTER : -AIR_SOFT_OUTER) + (noise ? (int)(rng() % (2 * noise + 1)) - noise : 0);
			sv[i] = (int8_t)(v > 127 ? 127 : v < -127 ? -127 : v);
			air_sym_put(hard, i, v >= 0 ? 1 : 3);
		}
		air_framer_rx(&fr, &ch);
	}
	return rx.stats;
}

static void test_receive(void)
{
	dstar_header_t h;
	fill_header(&h);
	static const char msg[] = "QSL VIA BUREAU 73   ";

	tx_n = 0;
	for (int i = 0; i < 300; i++)
		tx_bits[tx_n++] = (uint8_t)(rng() & 1);	// noise before it
	transmit(&h, 63, msg);
	dstar_rx_stats_t st = receive(0, tx_n, 24);
	CHECK(rx_got.starts == 1 && rx_got.start_header && memcmp(&rx_got.h, &h, sizeof h) == 0, "the header");
	CHECK(rx_got.voice == 63 && rx_got.first_k == 0 && rx_got.order_bad == 0, "63 frames in order: %d, from %d, %d out",
	      rx_got.voice, rx_got.first_k, rx_got.order_bad);
	CHECK(rx_got.texts > 0 && memcmp(rx_got.text, msg, DSTAR_SLOW_TEXT) == 0, "the message: %.20s", rx_got.text);
	CHECK(rx_got.ends == 1 && rx_got.lost == 0 && st.headers == 1 && st.late == 0, "the end: %d ends %d lost",
	      rx_got.ends, rx_got.lost);

	// late: from the middle of the 2nd superframe, the header from the slow data a superframe on
	uint32_t late_from = 300 + 64 + 15 + DSTAR_HEADER_BITS + 30 * DSTAR_FRAME_BITS + 40;
	st = receive(late_from, tx_n, 24);
	CHECK(rx_got.starts == 1 && !rx_got.start_header && st.late == 1, "late: a start without a header");
	CHECK(rx_got.first_k == 42 && rx_got.order_bad == 0 && rx_got.voice == 21, "late: from the next sync, frame %d, %d frames",
	      rx_got.first_k, rx_got.voice);
	// late into a long one: its header from the slow data
	tx_n = 0;
	transmit(&h, 150, msg);
	st = receive(64 + 15 + DSTAR_HEADER_BITS + 5 * DSTAR_FRAME_BITS, tx_n, 24);
	CHECK(rx_got.headers == 1 && memcmp(&rx_got.h, &h, sizeof h) == 0 && st.slow_headers == 1, "late: the header again");

	// two in a row: both headers
	tx_n = 0;
	transmit(&h, 25, msg);
	dstar_header_t h2 = h;
	memcpy(h2.my, "ZL2XYZ  ", DSTAR_CALL);
	transmit(&h2, 25, msg);
	st = receive(0, tx_n, 24);
	CHECK(st.headers == 2 && rx_got.starts == 2 && rx_got.ends == 2 && memcmp(rx_got.h.my, "ZL2XYZ  ", 8) == 0,
	      "two in a row: %u headers, %d starts, %d ends", st.headers, rx_got.starts, rx_got.ends);

	// cut off in the middle: lost, after the frames are counted through two superframes
	tx_n = 0;
	transmit(&h, 40, msg);
	uint32_t cut = 64 + 15 + DSTAR_HEADER_BITS + 30 * DSTAR_FRAME_BITS;
	for (uint32_t i = cut; i < cut + 60 * DSTAR_FRAME_BITS && i < TX_MAX; i++)
		tx_bits[i] = (uint8_t)(rng() & 1);
	st = receive(0, cut + 60 * DSTAR_FRAME_BITS, 24);
	CHECK(rx_got.lost == 1 && rx_got.ends == 0, "cut off: lost (%d lost, %d ends)", rx_got.lost, rx_got.ends);

	// noise alone: nothing
	tx_n = 0;
	for (int i = 0; i < 20000; i++)
		tx_bits[tx_n++] = (uint8_t)(rng() & 1);
	st = receive(0, tx_n, 60);
	CHECK(rx_got.starts == 0 && rx_got.voice == 0, "noise: %d starts", rx_got.starts);
}

int main(void)
{
	test_fcs();
	test_header();
	test_data_segment();
	test_slow_data();
	test_receive();
	printf(failures ? "# FAILED dstarTest: %d of %d\n" : "# PASSED dstarTest: %d checks\n", failures ? failures : checks,
	       checks);
	return failures != 0;
}
