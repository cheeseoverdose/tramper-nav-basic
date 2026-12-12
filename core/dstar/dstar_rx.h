// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Copyright (c) 2026 The Tramper Nav Basic Authors
// D-STAR receive on the framer (docs/spec/dstar.md 4): a transmission from its radio header, or late from a voice
// frame's sync; the voice frames in order with their place in the superframe, the slow data, the end. The hooks run in
// the framer's caller's task (the provider's). No RTOS or board call.
#ifndef RFOUNDRY_DSTAR_RX_H
#define RFOUNDRY_DSTAR_RX_H

#include "dstar.h"

// A voice frame for the codec
typedef struct {
	uint8_t voice[DSTAR_VOICE_BITS / 8];	// mbe2400.h's bytes
	uint8_t n;				// its place in the superframe, 0..20 (0: the sync's)
	uint8_t flags;				// AIR_FRAME_xxx: AIR_FRAME_NO_SYNC when placed by counting
	int16_t rssi_dbm;
	uint32_t t_us;
} dstar_voice_t;

typedef struct {
	// A transmission: h its radio header, or NULL when it was entered late (from a voice frame) without one
	void (*start)(const dstar_header_t *h, void *ctx);
	// Entered late, the header arrived in the slow data
	void (*header)(const dstar_header_t *h, void *ctx);
	void (*voice)(const dstar_voice_t *v, void *ctx);
	// The message (DSTAR_SLOW_TEXT characters, '\0' where a block is missing) after a block of it came
	void (*text)(const char *text, void *ctx);
	// The end: its pattern (lost false), or the signal gone (true)
	void (*end)(bool lost, void *ctx);
} dstar_rx_hooks_t;

typedef struct {
	uint32_t headers;		// radio headers decoded
	uint32_t header_fails;		// ... their P_FCS failed both ways
	uint32_t header_fixed;		// coded bits corrected in the good ones
	uint32_t late;			// transmissions entered from a voice frame
	uint32_t slow_headers;		// headers from the slow data
	uint32_t frames;		// voice frames
	uint32_t coasted;		// sync frames placed by counting: their sync missed
	uint32_t ends, lost;
} dstar_rx_stats_t;

typedef struct {
	const dstar_rx_hooks_t *hooks;
	void *ctx;
	bool in_tx;			// a transmission is being received
	bool ended;			// its end pattern came: the framer is told to search again
	bool have_header;
	uint8_t n;			// the last frame's place in the superframe
	uint16_t header_at;		// symbols of the radio header in so far; 0 none coming
	dstar_header_mem_t hm;
	dstar_header_t header;
	dstar_slow_t slow;
	dstar_rx_stats_t stats;
} dstar_rx_t;

void dstar_rx_init(dstar_rx_t *rx, const dstar_rx_hooks_t *hooks, void *ctx);

// The framer's buffer for the mode: a voice frame (the radio header comes in pieces of it)
#define DSTAR_RX_BUF_SYMS	DSTAR_FRAME_BITS

#endif
