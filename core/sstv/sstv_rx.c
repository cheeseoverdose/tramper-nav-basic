// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// SSTV receive while its screen is open (sstv_rx.h, docs/spec/sstv.md 4).
//
// Who owns what: the UI task allocates the block, fills it and publishes it (blk, then want); from then on the radio
// task alone feeds the decoder and writes the queue's head, the UI alone reads the queue's tail. Closing clears want,
// and the UI never touches the block again; the radio task lets the receive path go and frees it. A word written by one
// task and read by the other is volatile; on one core that is enough.
#include "config.h"
#if CONFIG_SSTV
#include <string.h>
#include "sstv/sstv.h"
#include "sstv/sstv_rx.h"
#include "board.h"
#include "hal_audio_tap.h"
#include "usbaudio/audio_mux.h"
#include "FreeRTOS.h"

#define RETRY_MS	1000u	// a start the board refused is tried again this much later, as APRS does
#define SPAN		160u	// stream samples decoded before they are released (20 ms)

typedef struct {
	sstv_dec_t dec;
	uint16_t out_w;
	volatile uint8_t head, tail;	// rows queued and taken, free running
	uint16_t row_no[SSTV_RX_QUEUE];
	uint8_t px[SSTV_RX_QUEUE][SSTV_W_MAX / 2u];
	volatile bool restart;		// the UI asks for the next picture
	volatile sstv_rx_status_t st;	// written by the radio task
	uint8_t was;			// the decoder's state at the last poll
} blk_t;

static blk_t *volatile blk;
static volatile bool want;
static bool running, retry_wait;	// the radio task's: the receive path is ours; a refused start waits
static uint32_t retry_ms;

// 4 x 4 ordered dither: 16 levels of gray look like more on the screen
static const uint8_t bayer[4][4] = { { 0, 8, 2, 10 }, { 12, 4, 14, 6 }, { 3, 11, 1, 9 }, { 15, 7, 13, 5 } };

// A finished row from the decoder (the radio task): into the queue as 4-bit gray. A full queue (the UI behind) loses
// the row: the picture keeps its place, with that row black
static void on_row(void *ctx, uint16_t row, const uint8_t *gray, uint16_t w)
{
	blk_t *b = ctx;
	uint8_t h = b->head;
	if ((uint8_t)(h - b->tail) >= SSTV_RX_QUEUE)
		return;
	uint8_t *out = b->px[h % SSTV_RX_QUEUE];
	for (uint16_t x = 0; x < w; x += 2) {
		uint8_t q[2];
		for (uint16_t k = 0; k < 2; k++) {
			uint16_t i = (uint16_t)(x + k);
			uint32_t v = i < w ? gray[i] : 0u;
			q[k] = (uint8_t)((v * 15u + bayer[row & 3u][i & 3u] * 16u + 8u) / 255u);
		}
		out[x / 2u] = (uint8_t)(q[0] << 4 | q[1]);
	}
	b->row_no[h % SSTV_RX_QUEUE] = row;
	b->head = (uint8_t)(h + 1u);
}

// --- The UI task ---

bool sstv_rx_open(uint16_t out_w)
{
	if (blk != NULL)
		return false;	// the last screen's block is still on its way back
	blk_t *b = pvPortMalloc(sizeof *b);
	if (b == NULL)
		return false;
	memset(b, 0, sizeof *b);
	b->out_w = out_w > SSTV_W_MAX ? SSTV_W_MAX : out_w;
	sstv_dec_init(&b->dec, b->out_w, on_row, b);
	b->st.state = SSTV_RX_STARTING;
	b->st.mode = SSTV_MODES;
	blk = b;
	want = true;
	return true;
}

void sstv_rx_close(void)
{
	want = false;
}

void sstv_rx_status(sstv_rx_status_t *s)
{
	blk_t *b = blk;
	if (b == NULL || !want) {
		memset(s, 0, sizeof *s);
		s->state = SSTV_RX_STARTING;
		s->mode = SSTV_MODES;
		return;
	}
	*s = b->st;
}

const uint8_t *sstv_rx_row_peek(uint16_t *row)
{
	blk_t *b = blk;
	if (b == NULL || !want || b->tail == b->head)
		return NULL;
	uint8_t t = b->tail;
	*row = b->row_no[t % SSTV_RX_QUEUE];
	return b->px[t % SSTV_RX_QUEUE];
}

void sstv_rx_row_done(void)
{
	blk_t *b = blk;
	if (b != NULL && want && b->tail != b->head)
		b->tail = (uint8_t)(b->tail + 1u);
}

void sstv_rx_restart(void)
{
	blk_t *b = blk;
	if (b != NULL && want)
		b->restart = true;
}

// --- The radio task ---

bool sstv_rx_wanted(void)
{
	return want;
}

bool sstv_rx_listening(void)
{
	return running;
}

// The receive audio: the board's own receive path (hal_afsk_t), else FM receive audio on the shared PCM stream, as
// APRS takes it (aprs_ax25.c)
static bool by_board(void)
{
	const hal_afsk_t *h = board.afsk;
	return h != NULL && h->rx_start != NULL && h->rx_read != NULL;
}

static bool by_stream(void)
{
	return board.audio != NULL && board.audio_tap != NULL && (board.audio_tap->caps & AUDIO_TAP_FM_RX) != 0;
}

void sstv_rx_release(void)
{
	if (!running)
		return;
	if (by_board()) {
		if (board.afsk->rx_stop != NULL)
			board.afsk->rx_stop();
	} else {
		audio_mux_aprs_rx(false);
	}
	running = false;
}

static bool path_start(void)
{
	if (by_board() && board.afsk->rx_rate_hz == SSTV_RATE)
		return board.afsk->rx_start();
	if (!by_board() && by_stream()) {
		audio_mux_aprs_rx(true);	// the stream's 8 kHz input
		return true;
	}
	return false;
}

static void feed(blk_t *b)
{
	if (by_board()) {
		int16_t buf[64];	// 8 ms
		uint16_t k;
		while ((k = board.afsk->rx_read(buf, (uint16_t)(sizeof buf / sizeof buf[0]))) != 0)
			sstv_dec_feed(&b->dec, buf, k);
	} else {
		const int16_t *pcm;
		uint32_t k;
		while ((k = audio_mux_aprs_peek(&pcm)) != 0) {
			k = k < SPAN ? k : SPAN;
			sstv_dec_feed(&b->dec, pcm, k);
			audio_mux_aprs_consume(k);
		}
	}
}

void sstv_rx_service(bool fm_rx, uint32_t now_ms)
{
	blk_t *b = blk;
	if (b == NULL)
		return;
	if (!want) {
		sstv_rx_release();
		blk = NULL;
		vPortFree(b);
		return;
	}
	bool path = (by_board() && board.afsk->rx_rate_hz == SSTV_RATE) || (!by_board() && by_stream());
	bool can = fm_rx && path;
	if (can && !running && (!retry_wait || (int32_t)(now_ms - retry_ms) >= 0)) {
		running = path_start();
		retry_wait = !running;
		retry_ms = now_ms + RETRY_MS;
	} else if (!can && running) {
		sstv_rx_release();
	}
	if (!can)
		retry_wait = false;
	if (b->restart) {
		b->restart = false;
		sstv_dec_reset(&b->dec);
	}
	if (running)
		feed(b);

	uint8_t state = sstv_dec_state(&b->dec);
	if (state == SSTV_PICTURE && b->was != SSTV_PICTURE)
		b->st.picture++;
	b->was = state;
	b->st.state = !path ? SSTV_RX_NO_PATH : !fm_rx ? SSTV_RX_NOT_FM : !running ? SSTV_RX_STARTING :
		      state == SSTV_PICTURE ? SSTV_RX_PICTURE : SSTV_RX_LISTENING;
	b->st.mode = sstv_dec_mode(&b->dec);
	b->st.end = (uint8_t)sstv_dec_end(&b->dec);
	b->st.lines = sstv_dec_lines_done(&b->dec);
	b->st.lines_total = b->st.mode < SSTV_MODES ? sstv_modes[b->st.mode].lines : 0u;
	b->st.level = (uint8_t)((uint32_t)sstv_dec_peak(&b->dec) * 100u / 32767u);
}
#endif
