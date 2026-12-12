// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Copyright (c) 2026 The Tramper Nav Basic Authors
// D-STAR receive (dstar_rx.h): the framer's table for the mode and its hooks. Two patterns lock it: the frame sync
// behind the bit sync, which a radio header follows, and the voice frames' sync in the data segment of every 21st
// frame, which a receiver that missed the header enters on. Between syncs the frames are placed by counting; the end
// pattern, in place of a frame, has the framer search again at once.
#include <string.h>
#include "dstar_rx.h"
#include "../air/air_syms.h"
#include "../../hal/hal_radio.h"

#define END_ERRS_MAX	6	// bits of the 48 of the end pattern that may be wrong
#define COAST_FRAMES	42	// frames placed by counting before the signal counts as lost: two superframes
#define HEADER_SYNC	24	// the header's unit starts with its pattern (the framer locks only on a unit's own symbols)

// Bit i of a frame: a 2-level mode's symbol, its sign
static uint8_t bit_at(const air_frame_t *f, uint16_t i)
{
	return (uint8_t)!(air_sym_get(f->hard, i) & 2u);
}

static bool is_end(const air_frame_t *f)
{
	int errs = 0;
	for (uint16_t i = 0; i < DSTAR_END_BITS && i < f->nsyms; i++)
		errs += bit_at(f, i) != ((dstar_end[i / 8] >> (i % 8)) & 1u);
	return errs <= END_ERRS_MAX;
}

static uint16_t rx_head(const air_frame_t *f, void *ctx)
{
	dstar_rx_t *rx = ctx;

	if (rx->ended)
		return 0;
	if (!(f->flags & AIR_FRAME_NO_SYNC) && f->sync_id == DSTAR_SYNC_HEADER) {
		dstar_header_begin(&rx->hm);
		rx->header_at = 1;
		return HEADER_SYNC + DSTAR_HEADER_BITS;
	}
	if (is_end(f)) {
		rx->ended = true;	// rx_lost follows: the framer searches again for the next transmission
		return 0;
	}
	return DSTAR_FRAME_BITS;
}

static void start(dstar_rx_t *rx, bool late)
{
	rx->in_tx = true;
	rx->n = DSTAR_SUPERFRAME - 1;	// the next frame is the sync's, 0, unless it says otherwise
	dstar_slow_reset(&rx->slow);
	if (late)
		rx->stats.late++;
	if (rx->hooks->start)
		rx->hooks->start(rx->have_header ? &rx->header : NULL, rx->ctx);
}

static void header_piece(dstar_rx_t *rx, const air_frame_t *f)
{
	uint8_t bytes[DSTAR_HEADER_BYTES];
	int fixed = 0;

	for (uint16_t i = f->offset < HEADER_SYNC ? (uint16_t)(HEADER_SYNC - f->offset) : 0; i < f->nsyms; i++)
		dstar_header_put(&rx->hm, f->soft ? f->soft[i] : (int8_t)(bit_at(f, i) ? AIR_SOFT_OUTER : -AIR_SOFT_OUTER));
	if (rx->hm.n < DSTAR_HEADER_BITS)
		return;
	rx->header_at = 0;
	rx->have_header = dstar_header_end(&rx->hm, bytes, &fixed) && dstar_header_unpack(bytes, &rx->header);
	if (rx->have_header) {
		rx->stats.headers++;
		rx->stats.header_fixed += (uint32_t)fixed;
	} else {
		rx->stats.header_fails++;
	}
	start(rx, false);
}

static void voice_frame(dstar_rx_t *rx, const air_frame_t *f)
{
	dstar_voice_t v;
	uint8_t bits[DSTAR_FRAME_BITS], seg[DSTAR_DATA_BITS / 8];

	if (!rx->in_tx) {
		rx->have_header = false;
		start(rx, true);
	}
	if (!(f->flags & AIR_FRAME_NO_SYNC) && f->sync_id == DSTAR_SYNC_VOICE)
		rx->n = 0;
	else
		rx->n = (uint8_t)((rx->n + 1) % DSTAR_SUPERFRAME);
	for (uint16_t i = 0; i < DSTAR_FRAME_BITS; i++)
		bits[i] = i < f->nsyms ? bit_at(f, i) : 0;
	dstar_bits_to_bytes(bits, DSTAR_VOICE_BITS, v.voice);
	dstar_bits_to_bytes(bits + DSTAR_VOICE_BITS, DSTAR_DATA_BITS, seg);
	v.n = rx->n;
	v.flags = f->flags;
	v.rssi_dbm = f->rssi_dbm;
	v.t_us = f->t_us;
	rx->stats.frames++;
	if (f->flags & AIR_FRAME_NO_SYNC && rx->n == 0)
		rx->stats.coasted++;
	if (rx->hooks->voice)
		rx->hooks->voice(&v, rx->ctx);
	if (rx->n == 0 || !dstar_slow_put(&rx->slow, rx->n, seg))
		return;
	uint8_t kind = (uint8_t)(rx->slow.block[0] & 0xF0u);
	if (kind == DSTAR_SLOW_MSG && rx->hooks->text)
		rx->hooks->text(rx->slow.text, rx->ctx);
	if (rx->slow.hdr_ok) {
		rx->slow.hdr_ok = false;
		if (!rx->have_header && dstar_header_unpack(rx->slow.hdr, &rx->header)) {
			rx->have_header = true;
			rx->stats.slow_headers++;
			if (rx->hooks->header)
				rx->hooks->header(&rx->header, rx->ctx);
		}
	}
}

static void rx_frame(const air_frame_t *f, void *ctx)
{
	dstar_rx_t *rx = ctx;

	if (rx->header_at)
		header_piece(rx, f);
	else
		voice_frame(rx, f);
}

static void rx_lost(void *ctx)
{
	dstar_rx_t *rx = ctx;
	bool was = rx->in_tx, ended = rx->ended;

	if (ended)
		rx->stats.ends++;
	else if (was)
		rx->stats.lost++;
	rx->in_tx = false;
	rx->ended = false;
	rx->header_at = 0;
	if ((was || ended) && rx->hooks->end)
		rx->hooks->end(!ended, rx->ctx);
}

// The voice frames' sync (in the data segment, 72 symbols into its frame) first: the pattern a provider's own
// correlator takes. The frame sync with the bit sync's last nine bits: only at a transmission's start
const air_mode_t dstar_air_mode = {
	.name = "D-STAR",
	.profile = {
		.sym_rate = 4800,
		.levels = 2,
		.shape = AIR_SHAPE_GAUSS,	// GMSK, BT 0.5
		.shape_param = 50,
		.dev_outer_hz = 1200,		// h = 0.5 at 4800 bit/s
		.timing = AIR_TIMING_CONTINUOUS,
		.bw = RADIO_BW_12K5,
		.sync_every_syms = DSTAR_SUPERFRAME * DSTAR_FRAME_BITS,
		.idle = 0x77,			// the bit sync: + - + -
		.nsyncs = 2,
		.sync = {
			{ .id = DSTAR_SYNC_VOICE, .nsyms = 24, .max_errs = 2, .frame_at = -DSTAR_VOICE_BITS,
			  .syms = { 0x77, 0x77, 0x75, 0xDF, 0xD7, 0x7F } },	// 1010101010 1101000 1101000
			{ .id = DSTAR_SYNC_HEADER, .nsyms = 24, .max_errs = 2, .flags = AIR_SYNC_START_ONLY, .frame_at = 0,
			  .syms = { 0xDD, 0xDD, 0xD5, 0xD7, 0xDD, 0xFF } },	// 010101010 111011001010000
		},
	},
	.frame_syms = DSTAR_FRAME_BITS,
	.head_syms = DSTAR_END_BITS,
	.lost_frames = COAST_FRAMES,
	.head = rx_head,
	.rx_frame = rx_frame,
	.rx_lost = rx_lost,
};

void dstar_rx_init(dstar_rx_t *rx, const dstar_rx_hooks_t *hooks, void *ctx)
{
	memset(rx, 0, sizeof *rx);
	rx->hooks = hooks;
	rx->ctx = ctx;
}
