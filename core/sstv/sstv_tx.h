// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// SSTV transmit (docs/spec/sstv.md 6): a picture as 8 kHz audio for the FM transmitter. The VIS header, then each line
// period's syncs, porches and scans with the mode's timing (sstv_mode_def_t's modes), then the callsign as an FSK ID
// (as MMSSTV sends it). Phase continuous (a 32-bit phase accumulator, a sine table), the time kept in microseconds so
// the timing never drifts. Integer only, no RTOS, no board: the host tests run it.
//
// Where a scan's values come from is the caller's: as a scan begins the synthesizer asks its source for the scan's
// values (a test pattern the radio draws, or a picture a computer hands over). A source that has none (behind) gets a
// gray scan. The values are 0-255 (black to white, 1500 to 2300 Hz). Each scan's values are scan_w of them
// (sstv_tx_scan_w): the mode's width for the luminance and the colors, half of it for the color differences (the eye
// sees no more), and less where a computer feeding the radio over its cable couldn't keep up (Martin 2, PD 120).
//
// As each picture line ends it puts the line's luminance, out_w wide, in the preview (sstv_tx_row_fn), for the screen.
#ifndef RFOUNDRY_SSTV_TX_H
#define RFOUNDRY_SSTV_TX_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "sstv/sstv.h"

#define SSTV_TX_W_MAX		640u	// the widest scan
#define SSTV_TX_CALL_MAX	10u	// the FSK ID's callsign

// What a scan carries
enum {
	SSTV_TXS_Y, SSTV_TXS_R, SSTV_TXS_G, SSTV_TXS_B,
	SSTV_TXS_RY,	// red minus luminance (Cr)
	SSTV_TXS_BY,	// blue minus luminance (Cb)
	SSTV_TXS_C,	// Robot 36: RY on even lines, BY on odd ones
};

// Where the values come from, scan by scan. begin: a scan of n values, of picture line `line`, carrying `what`
// (SSTV_TXS_Y .. SSTV_TXS_BY) starts; false: none now (the scan goes out gray). value: its value k (0..n-1), 0-255, any
// number of times and in any order until end, the scan done with. Called from where the synthesizer runs (an
// interrupt on the radio): quick
typedef struct {
	bool (*begin)(void *ctx, uint16_t line, uint8_t what, uint16_t n);
	uint8_t (*value)(void *ctx, uint16_t k);
	void (*end)(void *ctx);
} sstv_tx_source_t;
// A picture line's luminance as sent, w values 0-255, for the screen. The same caller
typedef void (*sstv_tx_row_fn)(void *ctx, uint16_t line, const uint8_t *gray, uint16_t w);

typedef enum { SSTV_TX_HEADER, SSTV_TX_PICTURE, SSTV_TX_FSKID, SSTV_TX_DONE } sstv_tx_part_t;

typedef struct {
	uint8_t mode;
	uint8_t part;		// sstv_tx_part_t
	uint16_t seg;		// the part's segment now
	uint16_t period;	// the line period now
	uint32_t t_us;		// into the segment
	uint32_t phase;		// the oscillator
	uint32_t inc;		// the phase step now (a tone, or the pixel's)
	int16_t pix;		// the scan's value now (-1: not looked up yet)
	bool have;		// the scan's values are there (else gray)
	const sstv_tx_source_t *src;
	void *src_ctx;
	sstv_tx_row_fn row_fn;
	void *row_ctx;
	uint16_t out_w;
	uint16_t misses;	// scans the source had nothing for
	uint16_t lines_done;	// picture lines sent
	uint8_t fsk[2 + SSTV_TX_CALL_MAX + 1];	// the FSK ID's bytes, 6 bits each
	uint8_t fsk_n;
	uint16_t nvals;		// the scan's values
	uint16_t lum[SSTV_W_MAX];	// the line's luminance being added up, x 256 (RGB modes: three scans)
	uint8_t gray[SSTV_W_MAX];	// a line for the preview
	sstv_track_fn track;	// each sample's frequency (sstv.h's angle units; NULL: none), set after sstv_tx_init
	void *track_ctx;
} sstv_tx_t;

// Values in a scan of this mode carrying `what`
uint16_t sstv_tx_scan_w(uint8_t mode, uint8_t what);
// The picture's lines as sent, and the whole transmission's length in ms (header, picture, an FSK ID of call_len
// characters)
uint16_t sstv_tx_lines(uint8_t mode);
uint32_t sstv_tx_ms(uint8_t mode, uint8_t call_len);
// The bytes a computer hands over for the whole picture: every scan's values, 6 bits each packed four to three bytes
// (sstv_tx_unpack), in the order they are sent
uint32_t sstv_tx_stream_bytes(uint8_t mode);
// Each scan in sending order, for a source that takes a stream: the scan's index in the picture, its line and what it
// carries, the bytes it starts at in the stream. False past the last
bool sstv_tx_scan_at(uint8_t mode, uint32_t index, uint16_t *line, uint8_t *what, uint32_t *offset);
// n values (a multiple of 4) from n * 3 / 4 bytes of 6-bit values, each to 0-255
void sstv_tx_unpack(const uint8_t *in, uint8_t *out, uint16_t n);
// A line period's scans in sending order, for a computer that builds the stream (docs/spec/debuglink.md 3.32): the
// period's picture line each is of (0, or 1 for PD's second line), what it carries (SSTV_TXS_*; SSTV_TXS_C is RY on
// even picture lines, BY on odd ones) and its values. Returns how many (0: no such mode), with the periods and the
// picture lines a period sends
#define SSTV_TX_SCANS_MAX	4u
typedef struct {
	uint8_t line, what;
	uint16_t n;
} sstv_tx_scan_t;
uint8_t sstv_tx_layout(uint8_t mode, sstv_tx_scan_t scans[SSTV_TX_SCANS_MAX], uint16_t *periods, uint8_t *per_period);

// Ready to send `mode`: the source and the preview (out_w at most SSTV_W_MAX wide; row_fn NULL: none), the callsign
// for the FSK ID (NULL or "": none)
void sstv_tx_init(sstv_tx_t *t, uint8_t mode, const sstv_tx_source_t *src, void *src_ctx, sstv_tx_row_fn row_fn,
		  void *row_ctx, uint16_t out_w, const char *call);
// The next n samples at amplitude amp (a sine's peak). Fewer than n: the end (the rest are silence)
size_t sstv_tx_pcm(sstv_tx_t *t, int16_t *out, size_t n, int16_t amp);
static inline bool sstv_tx_done(const sstv_tx_t *t) { return t->part == SSTV_TX_DONE; }

// --- Test patterns the radio draws itself (no computer needed): color bars, eight gray steps, a grid with a circle ---
typedef enum { SSTV_PAT_BARS, SSTV_PAT_GRAY, SSTV_PAT_GRID, SSTV_PAT_COUNT } sstv_pat_t;
typedef struct {
	uint8_t pattern;	// sstv_pat_t
	uint8_t mode;
	char call[SSTV_TX_CALL_MAX + 1];	// drawn at the foot ("" none)
	uint16_t line, n;	// the scan now (the source's)
	uint8_t what;
} sstv_pat_src_t;
// The source for a pattern: its ctx is an sstv_pat_src_t
extern const sstv_tx_source_t sstv_pat_source;

#endif
