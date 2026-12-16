// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// Slow-scan television receive (docs/spec/sstv.md): a picture from received FM audio, as rows of gray.
//
// Input: FM receive audio as signed 16-bit PCM at 8 kHz (a board's hal_afsk_t receive path). A mixer moves the SSTV
// band (1100-2300 Hz) around 1700 Hz down to 0, a low pass keeps it, and the phase step between samples gives the
// frequency at every sample. The decoder waits for a VIS header (the leader, the start bit and the mode's code), then
// times the picture's scans from the mode's table, putting each line's start back on its sync pulse as the pulses
// come. Every mode's picture comes out as luminance: the color modes' red, green and blue are summed as gray, and
// the YUV modes' color difference scans are skipped. Rows come out scaled to the width the caller asks for, keeping
// the picture's shape.
// Integer only (the CK803S has no FPU). No RTOS, no board: the host tests run it.
#ifndef RFOUNDRY_SSTV_H
#define RFOUNDRY_SSTV_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define SSTV_RATE	8000u	// input samples a second
#define SSTV_W_MAX	240u	// widest output row
#define SSTV_TAPS	21u	// the low pass

// The modes, in the order the screen names them
typedef enum {
	SSTV_ROBOT36, SSTV_ROBOT72, SSTV_MARTIN1, SSTV_MARTIN2, SSTV_SCOTTIE1, SSTV_SCOTTIE2, SSTV_SCOTTIE_DX,
	SSTV_PD50, SSTV_PD90, SSTV_PD120, SSTV_PD180, SSTV_MODES
} sstv_mode_t;

// What a scan carries
enum { SSTV_SCAN_Y, SSTV_SCAN_G, SSTV_SCAN_B, SSTV_SCAN_R };

typedef struct {
	uint32_t start_us, len_us;	// from the start of the line period
	uint8_t what;			// SSTV_SCAN_*
	uint8_t line;			// PD: the period's first (0) or second (1) picture line
	bool last;			// the line is complete at this scan's end
} sstv_scan_t;

// A mode's timing (the public mode specifications, docs/spec/sstv.md 2)
typedef struct {
	const char *name;
	uint8_t vis;			// the VIS code
	uint16_t width, lines;		// the picture as sent
	uint8_t per_period;		// picture lines a line period carries (PD: 2)
	uint32_t period_us;		// one line period
	uint32_t sync_us, sync_len_us;	// the sync pulse in the period
	uint32_t first_us;		// the first period starts this long after the VIS stop bit (Scottie's start sync)
	uint8_t scans;
	sstv_scan_t scan[4];		// the scans kept (the YUV modes' color difference scans are not)
} sstv_mode_def_t;

extern const sstv_mode_def_t sstv_modes[SSTV_MODES];

// The mode a VIS code names, SSTV_MODES for none
uint8_t sstv_mode_by_vis(uint8_t vis);
// Rows of a picture in this mode drawn out_w wide (its shape kept)
uint16_t sstv_rows(uint8_t mode, uint16_t out_w);

// A row of the picture, done: out_w gray values (0 black, 255 white) for output row `row`
typedef void (*sstv_row_fn)(void *ctx, uint16_t row, const uint8_t *gray, uint16_t w);
// Each sample's frequency as the decoder (or sstv_tx.h's transmitter) has it, for a computer that decodes the pictures
// itself (sstv_rx.h's forwarded track): angle units, (Hz - 1700) x 8.192
typedef void (*sstv_track_fn)(void *ctx, int32_t a);

typedef enum {
	SSTV_IDLE,	// listening for a VIS header
	SSTV_PICTURE,	// receiving a picture
} sstv_state_t;

typedef struct {
	// The front end: oscillator phase (in 80ths of a turn), the mixed history laid out twice so the filter's window is
	// always in one piece, the last sample's normalized output and the smoothed frequency (angle units, sstv.c)
	int16_t hi[2 * SSTV_TAPS], hq[2 * SSTV_TAPS];
	uint32_t osc, pos;
	int32_t pi, pq;
	int32_t angle;		// the last sample's frequency
	int32_t smooth;		// ... smoothed over a few samples: what the header and the syncs are found by

	sstv_row_fn row_fn;
	void *ctx;
	sstv_track_fn track;	// NULL: none (sstv_dec_track)
	void *track_ctx;
	uint16_t out_w;
	uint8_t state;		// sstv_state_t
	uint8_t end;		// sstv_end_t: how the last picture ended

	// VIS: leader samples seen (with short gaps), the gap, and the header being read
	uint32_t leader, gap;
	bool cand;		// a start bit candidate
	uint32_t cand_n;	// samples since it began
	int32_t bit_sum;
	uint16_t bit_cnt;
	uint16_t bits;		// bit k of the header, 0 the start bit, 9 the stop bit

	// The picture
	uint8_t mode;
	uint16_t period, periods;	// line periods done, of
	int32_t pos_q8;			// where in the period, in 1/256 samples
	int32_t period_q8, sync_end_q8;	// the period, and where its sync ends
	int32_t scan_at_q8[4], scan_len_q8[4];
	uint8_t scan;			// the scan being read or next
	int16_t bin;			// its output pixel being summed (-1: none yet)
	int32_t bin_sum;
	uint16_t bin_cnt;
	uint16_t rows;			// output rows of the picture
	bool synced;			// a sync put this period's timing right
	uint16_t sync_cnt;		// samples of sync so far
	uint16_t sync_min;		// samples of sync to believe it
	uint16_t no_sync;		// periods in a row without a sync, or noise rather than a picture
	uint32_t jitter, jitter_n;	// the period's sample to sample frequency jumps, summed, and how many
	uint16_t peak;			// the loudest sample since the last sstv_dec_peak
	uint8_t gray[SSTV_W_MAX];	// the line being built
} sstv_dec_t;

// Ready for a picture, its rows out_w (at most SSTV_W_MAX) wide to fn
void sstv_dec_init(sstv_dec_t *d, uint16_t out_w, sstv_row_fn fn, void *ctx);
// n samples of 8 kHz received audio
void sstv_dec_feed(sstv_dec_t *d, const int16_t *s, size_t n);
// Each sample's frequency to fn as it is fed (after sstv_dec_init; NULL: none)
static inline void sstv_dec_track(sstv_dec_t *d, sstv_track_fn fn, void *ctx)
{
	d->track = fn;
	d->track_ctx = ctx;
}
// Stop the picture being received and listen for the next (a key, a lost signal)
void sstv_dec_reset(sstv_dec_t *d);

// What it is doing: the state, the mode and how many of the picture's lines are done
static inline uint8_t sstv_dec_state(const sstv_dec_t *d) { return d->state; }
static inline uint8_t sstv_dec_mode(const sstv_dec_t *d) { return d->mode; }
uint16_t sstv_dec_lines_done(const sstv_dec_t *d);
// The loudest sample since the last call (0-32767), and start again
uint16_t sstv_dec_peak(sstv_dec_t *d);

// How a picture ended, for the screen: whole, or the signal lost partway (SSTV_LOST_PERIODS periods in a row without a
// sync, or with noise in place of the picture)
#define SSTV_LOST_PERIODS	12u
typedef enum { SSTV_END_NONE, SSTV_END_DONE, SSTV_END_LOST } sstv_end_t;
// The last picture's end, cleared by the next picture's start
sstv_end_t sstv_dec_end(const sstv_dec_t *d);

#endif
