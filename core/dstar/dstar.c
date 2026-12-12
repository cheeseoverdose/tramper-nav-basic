// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Copyright (c) 2026 The Tramper Nav Basic Authors
// D-STAR on air (dstar.h, docs/spec/dstar.md 2): the radio header's code, interleave and scrambler, P_FCS, the voice
// frame's data segment and the slow data. Written from the JARL D-STAR standard (Ap1 the scrambler, Ap2 the code, Ap3
// the interleave).
#include <string.h>
#include "config.h"
#include "dstar/dstar.h"
#include "fec/conv.h"

// Ap1: S(x) = x^7 + x^4 + 1, all ones at the start; the radio header is scrambled from its first coded bit, each data
// segment from its first bit. The first 24 bits: dstar_data_mask
static uint8_t scramble_bit(uint8_t *s)
{
	uint8_t b = (uint8_t)(((*s >> 6) ^ (*s >> 3)) & 1u);
	*s = (uint8_t)(((*s << 1) | b) & 0x7Fu);
	return b;
}

const uint8_t dstar_data_mask[3] = { 0x70, 0x4F, 0x93 };
const uint8_t dstar_sync_data[3] = { 0x55, 0x2D, 0x16 };	// 1010101010 1101000 1101000
const uint8_t dstar_end[6] = { 0x55, 0x55, 0x55, 0x55, 0xC8, 0x7A };	// 32 bits 1010..., 000100110101111, 0

// The code: rate 1/2, constraint length 3, G1 = 1 + D + D^2 first, G2 = 1 + D^2 (masks over the register, bit 0 the
// bit going in). The header goes in least significant bit first, then two 0 bits
static const fec_conv_code_t dstar_code = { .g1 = 7, .g2 = 5 };
static const fec_conv_code_t dstar_code_swapped = { .g1 = 5, .g2 = 7 };

// Ap3: the coded bits go down the columns of a matrix 24 high, 27 columns of 24 and a last one of 12, and are sent row
// by row. The coded bit sent k-th
static int interleave_at(int k)
{
	int row = k < 12 * 28 ? k / 28 : 12 + (k - 12 * 28) / 27;
	int col = k < 12 * 28 ? k % 28 : (k - 12 * 28) % 27;
	return row + 24 * col;
}

uint16_t dstar_fcs(const uint8_t *p, size_t n)
{
	uint16_t crc = 0xFFFFu;
	while (n--) {
		crc ^= *p++;
		for (int i = 0; i < 8; i++)
			crc = (crc & 1u) ? (uint16_t)((crc >> 1) ^ 0x8408u) : (uint16_t)(crc >> 1);
	}
	return (uint16_t)~crc;
}

void dstar_header_pack(const dstar_header_t *h, uint8_t out[DSTAR_HEADER_BYTES])
{
	memcpy(out, h->flag, 3);
	memcpy(out + 3, h->rpt2, DSTAR_CALL);
	memcpy(out + 11, h->rpt1, DSTAR_CALL);
	memcpy(out + 19, h->ur, DSTAR_CALL);
	memcpy(out + 27, h->my, DSTAR_CALL);
	memcpy(out + 35, h->sfx, DSTAR_SUFFIX);
	uint16_t fcs = dstar_fcs(out, 39);
	out[39] = (uint8_t)fcs;
	out[40] = (uint8_t)(fcs >> 8);
}

bool dstar_header_unpack(const uint8_t in[DSTAR_HEADER_BYTES], dstar_header_t *h)
{
	memcpy(h->flag, in, 3);
	memcpy(h->rpt2, in + 3, DSTAR_CALL);
	memcpy(h->rpt1, in + 11, DSTAR_CALL);
	memcpy(h->ur, in + 19, DSTAR_CALL);
	memcpy(h->my, in + 27, DSTAR_CALL);
	memcpy(h->sfx, in + 35, DSTAR_SUFFIX);
	return dstar_fcs(in, 39) == (uint16_t)(in[39] | in[40] << 8);
}

void dstar_bits_to_bytes(const uint8_t *bits, size_t n, uint8_t *out)
{
	memset(out, 0, (n + 7) / 8);
	for (size_t a = 0; a < n; a++)
		if (bits[a])
			out[a / 8] |= (uint8_t)(1u << (a % 8));
}

void dstar_bytes_to_bits(const uint8_t *in, size_t n, uint8_t *bits)
{
	for (size_t a = 0; a < n; a++)
		bits[a] = (uint8_t)((in[a / 8] >> (a % 8)) & 1u);
}

// The header's 330 bits into the code (fec_conv's order: most significant bit first)
static void header_in(const uint8_t bytes[DSTAR_HEADER_BYTES], uint8_t *msb)
{
	memset(msb, 0, (DSTAR_HEADER_IN + 7) / 8);
	for (int a = 0; a < 8 * DSTAR_HEADER_BYTES; a++)
		if ((bytes[a / 8] >> (a % 8)) & 1u)
			msb[a / 8] |= (uint8_t)(0x80u >> (a % 8));
}

void dstar_header_encode(const uint8_t bytes[DSTAR_HEADER_BYTES], uint8_t bits[DSTAR_HEADER_BITS])
{
	uint8_t in[(DSTAR_HEADER_IN + 7) / 8], coded[DSTAR_HEADER_BITS / 8 + 1];
	header_in(bytes, in);
	fec_conv_encode(&dstar_code, in, DSTAR_HEADER_BITS / 2, coded);
	uint8_t s = 0x7Fu;
	for (int k = 0; k < DSTAR_HEADER_BITS; k++) {
		int c = interleave_at(k);
		bits[k] = (uint8_t)(((coded[c / 8] >> (7 - c % 8)) & 1u) ^ scramble_bit(&s));
	}
}

void dstar_header_begin(dstar_header_mem_t *m)
{
	m->n = 0;
	m->scr = 0x7Fu;
	memset(m->soft, 0, sizeof m->soft);
}

void dstar_header_put(dstar_header_mem_t *m, int8_t soft)
{
	if (m->n >= DSTAR_HEADER_BITS)
		return;
	if (scramble_bit(&m->scr))
		soft = soft == -128 ? 127 : (int8_t)-soft;
	m->soft[interleave_at(m->n++)] = soft;
}

// Decoded with G1 first or G2 first, two input bits more past the tail with nothing known of them (their soft values
// stay 0): the 16-state decoder ends in state 0 only after four 0 bits, and this code's tail is two
static bool header_try(dstar_header_mem_t *m, const fec_conv_code_t *code, uint8_t out[DSTAR_HEADER_BYTES], int *fixed)
{
	int f = fec_conv_decode(code, m->soft, DSTAR_HEADER_IN, m->dec, m->bits);
	memset(out, 0, DSTAR_HEADER_BYTES);
	for (int a = 0; a < 8 * DSTAR_HEADER_BYTES; a++)
		if ((m->bits[a / 8] >> (7 - a % 8)) & 1u)
			out[a / 8] |= (uint8_t)(1u << (a % 8));
	if (fixed != NULL)
		*fixed = f;
	return dstar_fcs(out, 39) == (uint16_t)(out[39] | out[40] << 8);
}

bool dstar_header_end(dstar_header_mem_t *m, uint8_t out[DSTAR_HEADER_BYTES], int *fixed)
{
	if (m->n < DSTAR_HEADER_BITS)
		return false;
	// G1 first is what the standard's figure suggests; G2 first is tried when P_FCS fails (unconfirmed on air)
	return header_try(m, &dstar_code, out, fixed) || header_try(m, &dstar_code_swapped, out, fixed);
}

bool dstar_header_decode(const int8_t soft[DSTAR_HEADER_BITS], uint8_t out[DSTAR_HEADER_BYTES], int *fixed,
			 dstar_header_mem_t *m)
{
	dstar_header_begin(m);
	for (int k = 0; k < DSTAR_HEADER_BITS; k++)
		dstar_header_put(m, soft[k]);
	return dstar_header_end(m, out, fixed);
}

static uint8_t block_type(const uint8_t *b)
{
	return (uint8_t)(b[0] & 0xF0u);
}

void dstar_slow_reset(dstar_slow_t *s)
{
	memset(s, 0, sizeof *s);
}

bool dstar_slow_put(dstar_slow_t *s, int n, const uint8_t seg[3])
{
	uint8_t d[3];
	for (int i = 0; i < 3; i++)
		d[i] = (uint8_t)(seg[i] ^ dstar_data_mask[i]);
	if (n < 1 || n >= DSTAR_SUPERFRAME)
		return false;
	if (n & 1) {		// a block's first half: frames 1, 3, .., 19
		memcpy(s->block, d, 3);
		s->frame = (uint8_t)n;
		return false;
	}
	if (s->frame != n - 1) {	// its first half was missed
		s->frame = 0;
		return false;
	}
	memcpy(s->block + 3, d, 3);
	s->frame = 0;
	s->blocks++;
	uint8_t t = block_type(s->block), len = (uint8_t)(s->block[0] & 0x0Fu);
	if (t == DSTAR_SLOW_MSG && len < 4) {
		memcpy(s->text + 5 * len, s->block + 1, 5);
		s->text_have |= (uint8_t)(1u << len);
	} else if (t == DSTAR_SLOW_HEADER && len >= 1 && len <= 5) {
		// The last 41 bytes, wherever a round began: P_FCS finds the one that is a header
		if (s->hdr_n + len > DSTAR_HEADER_BYTES) {
			uint8_t drop = (uint8_t)(s->hdr_n + len - DSTAR_HEADER_BYTES);
			memmove(s->hdr, s->hdr + drop, (size_t)(s->hdr_n - drop));
			s->hdr_n = (uint8_t)(s->hdr_n - drop);
		}
		memcpy(s->hdr + s->hdr_n, s->block + 1, len);
		s->hdr_n = (uint8_t)(s->hdr_n + len);
		if (s->hdr_n == DSTAR_HEADER_BYTES && dstar_fcs(s->hdr, 39) == (uint16_t)(s->hdr[39] | s->hdr[40] << 8)) {
			s->hdr_ok = true;
			s->hdr_n = 0;
		}
	} else if (t == DSTAR_SLOW_DATA && len <= 5) {
		s->data_bytes += len;
	}
	return true;
}
