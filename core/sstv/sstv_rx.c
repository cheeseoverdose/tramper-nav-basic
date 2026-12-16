// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// SSTV while its screen is open (sstv_rx.h, docs/spec/sstv.md 4, 6): receiving, and sending.
//
// Who owns what: the UI task allocates the block, fills it and publishes it (blk, then want); from then on the radio
// task alone feeds the decoder and writes the queue's head, the UI alone reads the queue's tail. Closing clears want,
// and the UI never touches the block again; the radio task lets the receive path go and frees it. A word written by one
// task and read by the other is volatile; on one core that is enough.
//
// Sending: the UI (a pattern) or the debug link (a computer's picture) asks (ask); the radio core keys and calls
// sstv_tx_begin, which puts the transmitter where the decoder was (u: one or the other) and the board's PCM path then
// pulls the samples from its interrupt (sstv_tx_fill), which also writes the queue's head. A computer's bytes go into a
// ring of their own: the debug link task writes them and moves wr, the interrupt reads them and moves rd. The radio
// core ends it (sstv_tx_end) and the decoder takes over again. The ring goes back to the heap from the radio task.
#include "config.h"
#if CONFIG_SSTV
#include <string.h>
#include "sstv/sstv.h"
#include "sstv/sstv_rx.h"
#include "board.h"
#include "hal_audio_tap.h"
#include "usbaudio/audio_mux.h"
#include "FreeRTOS.h"
#include "task.h"

// The debug link's task reads what the radio task frees (the block, a computer's ring, the forwarded track): it holds
// the scheduler while it does, and the radio task takes a pointer away before it frees what it pointed to, so a free
// never comes in the middle of a read (an interrupt still can: it only runs while sending, and nothing is freed then)
#define HOST_LOCK()	vTaskSuspendAll()
#define HOST_UNLOCK()	((void)xTaskResumeAll())

#define RETRY_MS	1000u	// a start the board refused is tried again this much later, as APRS does
#define SPAN		160u	// stream samples decoded before they are released (20 ms)

typedef struct {
	union {
		sstv_dec_t dec;		// receiving
		sstv_tx_t tx;		// sending
	} u;
	uint16_t out_w;
	volatile uint8_t head, tail;	// rows queued and taken, free running
	uint16_t row_no[SSTV_RX_QUEUE];
	uint8_t px[SSTV_RX_QUEUE][SSTV_W_MAX / 2u];
	volatile bool restart;		// the UI asks for the next picture
	volatile sstv_rx_status_t st;	// written by the radio task
	uint8_t was;			// the decoder's state at the last poll
	// Sending
	volatile uint8_t ask;		// 0, or what to send: SSTV_FROM_PATTERN, SSTV_FROM_HOST
	volatile bool stop;		// the UI or the computer: stop it
	volatile bool sending;		// the transmitter has u (the interrupt runs it)
	bool monitor;
	uint8_t mode;
	char call[SSTV_TX_CALL_MAX + 1];
	sstv_pat_src_t pat;
	uint16_t starved;		// scans in a row with nothing from the computer
} blk_t;

static blk_t *volatile blk;
static volatile bool want;
static bool running, retry_wait;	// the radio task's: the receive path is ours; a refused start waits
static uint32_t retry_ms;

// A computer's picture (sstv_host_*): its bytes, ahead of what is sent
static uint8_t *volatile ring;
static volatile uint32_t wr, rd;	// the stream's bytes written (the debug link), read and freed (the interrupt)
static volatile uint32_t total;
static volatile bool go;
static uint32_t scan_at, next_at;	// the interrupt's: the scan's first byte, the next scan's
static uint32_t idle_wr, idle_ms;	// the radio task's: where a computer's picture was written to, and since when

// The forwarded track: SSTV_TRK_BLOCKS blocks, written by the radio task (heard: the decoder's hook) or the interrupt
// (sent: the transmitter's), never both at once, and taken by the debug link. trk_head counts blocks finished,
// trk_tail blocks taken (free running)
static uint8_t *volatile trk;
static volatile uint8_t trk_head, trk_tail;
static volatile uint16_t trk_lost;
static volatile bool trk_want;
static volatile uint32_t trk_poll_ms;
static struct {
	int32_t acc;		// the first of two samples' angles (8 kHz to 4 kHz)
	bool half;
	bool sent;		// the block being filled is of what the radio sends
	uint16_t k;		// its values so far
	uint32_t seq;		// values forwarded since the forwarding began (a block's first value's number)
} enc;

// A sample's frequency (sstv.h's angle units) into the block being filled, two samples a value; a full block is
// finished, or dropped when the computer is behind
static void trk_put(int32_t a, bool sent)
{
	uint8_t *r = trk;
	if (r == NULL)
		return;
	if (sent != enc.sent && (enc.k != 0 || enc.half)) {
		enc.seq += enc.k;	// the direction turned: the part block goes (32 ms at most, in the key-up)
		enc.k = 0;
		enc.half = false;
	}
	enc.sent = sent;
	if (!enc.half) {
		enc.acc = a;
		enc.half = true;
		return;
	}
	enc.half = false;
	int32_t v = (((enc.acc + a) / 2 + 6554) * 5 + 128) >> 8;	// 900 Hz + 6.25 Hz a step (51.2 angle units)
	uint8_t *blk_p = r + (uint32_t)(trk_head % SSTV_TRK_BLOCKS) * SSTV_TRK_BLOCK;
	if (enc.k == 0) {
		blk_p[0] = (uint8_t)enc.seq;
		blk_p[1] = (uint8_t)(enc.seq >> 8);
		blk_p[2] = (uint8_t)(enc.seq >> 16);
		blk_p[3] = (uint8_t)(enc.seq >> 24);
		blk_p[4] = sent ? SSTV_TRK_SENT : 0u;
		blk_p[5] = blk_p[6] = blk_p[7] = 0;
	}
	blk_p[8u + enc.k] = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
	if (++enc.k == SSTV_TRK_VALUES) {
		enc.k = 0;
		enc.seq += SSTV_TRK_VALUES;
		if ((uint8_t)(trk_head - trk_tail) < SSTV_TRK_BLOCKS - 1u)
			trk_head = (uint8_t)(trk_head + 1u);	// one slot stays free: the one being filled
		else if (trk_lost < 0xFFFFu)
			trk_lost++;
	}
}

static void on_track_heard(void *ctx, int32_t a)
{
	(void)ctx;
	trk_put(a, false);
}

static void on_track_sent(void *ctx, int32_t a)
{
	(void)ctx;
	trk_put(a, true);
}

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
	sstv_dec_init(&b->u.dec, b->out_w, on_row, b);
	sstv_dec_track(&b->u.dec, on_track_heard, NULL);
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

// A line sent: into the queue as the received ones go (the interrupt)
static void on_tx_row(void *ctx, uint16_t line, const uint8_t *gray, uint16_t w)
{
	blk_t *b = ctx;
	uint16_t rows = sstv_rows(b->mode, b->out_w), lines = sstv_tx_lines(b->mode);
	if (lines == 0 || rows == 0)
		return;
	// A row for each output row, as the decoder's come: the last of the lines that fall in it (rows <= lines)
	uint16_t row = (uint16_t)((uint32_t)line * rows / lines);
	uint16_t next = (uint16_t)((uint32_t)(line + 1u) * rows / lines);
	if (next == row && line + 1u < lines)
		return;
	on_row(b, row, gray, w);
}

bool sstv_tx_pattern(uint8_t mode, uint8_t pattern, const char *call, bool monitor)
{
	blk_t *b = blk;
	if (b == NULL || !want || b->ask != 0 || b->sending || mode >= SSTV_MODES || pattern >= SSTV_PAT_COUNT)
		return false;
	b->mode = mode;
	b->monitor = monitor;
	memset(b->call, 0, sizeof b->call);
	for (size_t i = 0; call != NULL && call[i] != '\0' && i < SSTV_TX_CALL_MAX; i++)
		b->call[i] = call[i];
	b->pat.pattern = pattern;
	b->pat.mode = mode;
	memcpy(b->pat.call, b->call, sizeof b->pat.call);
	b->stop = false;
	b->st.tx = SSTV_TX_WAITING;
	b->st.tx_mode = mode;
	b->st.tx_from = SSTV_FROM_PATTERN;
	b->st.tx_lines = 0;
	b->st.tx_lines_total = sstv_tx_lines(mode);
	b->st.tx_misses = 0;
	b->ask = SSTV_FROM_PATTERN;
	return true;
}

void sstv_tx_cancel(void)
{
	HOST_LOCK();	// the debug link calls this too
	blk_t *b = blk;
	if (b != NULL && want && (b->ask != 0 || b->sending))
		b->stop = true;
	HOST_UNLOCK();
}

// --- The debug link ---

static uint8_t host_begin_locked(uint8_t mode, const char *call)
{
	blk_t *b = blk;
	if (b == NULL || !want)
		return SSTV_HOST_CLOSED;
	if (mode >= SSTV_MODES)
		return SSTV_HOST_BAD;
	if (b->ask != 0 || b->sending || ring != NULL)
		return SSTV_HOST_BUSY;	// a ring still on its way back counts too
	if (trk != NULL) {
		trk_want = false;	// the forwarded track's memory first: the radio task gives it back at its next poll
		return SSTV_HOST_BUSY;
	}
	uint8_t *r = pvPortMalloc(SSTV_RING);
	if (r == NULL)
		return SSTV_HOST_NO_MEMORY;
	wr = rd = 0;
	total = sstv_tx_stream_bytes(mode);
	go = false;
	b->mode = mode;
	b->monitor = false;
	memset(b->call, 0, sizeof b->call);
	for (size_t i = 0; call != NULL && call[i] != '\0' && i < SSTV_TX_CALL_MAX; i++)
		b->call[i] = call[i];
	b->stop = false;
	b->st.tx = SSTV_TX_WAITING;
	b->st.tx_mode = mode;
	b->st.tx_from = SSTV_FROM_HOST;
	b->st.tx_lines = 0;
	b->st.tx_lines_total = sstv_tx_lines(mode);
	b->st.tx_misses = 0;
	ring = r;
	b->ask = SSTV_FROM_HOST;
	return SSTV_HOST_OK;
}

uint8_t sstv_host_begin(uint8_t mode, const char *call)
{
	HOST_LOCK();
	uint8_t e = host_begin_locked(mode, call);
	HOST_UNLOCK();
	return e;
}

static uint32_t host_data_locked(uint32_t off, const uint8_t *p, uint16_t n)
{
	uint8_t *r = ring;
	blk_t *b = blk;
	if (r == NULL || b == NULL || b->ask != SSTV_FROM_HOST)
		return wr;
	uint32_t w = wr, done = rd;
	if (w < done)
		wr = w = done;	// skipped while the computer was behind: those bytes are of no use now, it goes on from here
	uint32_t end = off + n;
	if (end > total)
		end = total;
	if (off > w || end <= w)
		return w;	// a gap (resent from wr), or all of it here already
	if (end > done + SSTV_RING)
		end = done + SSTV_RING;	// what fits
	for (uint32_t o = w; o < end; o++)
		r[o % SSTV_RING] = p[o - off];
	wr = end > w ? end : w;
	return wr;
}

uint32_t sstv_host_data(uint32_t off, const uint8_t *p, uint16_t n)
{
	HOST_LOCK();
	uint32_t w = host_data_locked(off, p, n);
	HOST_UNLOCK();
	return w;
}

void sstv_host_go(void)
{
	go = true;
}

bool sstv_host_where(uint32_t *w, uint32_t *r, uint32_t *t)
{
	HOST_LOCK();
	blk_t *b = blk;
	bool have = ring != NULL && b != NULL && b->ask == SSTV_FROM_HOST;
	*w = have ? wr : 0;
	*r = have ? rd : 0;
	*t = have ? total : 0;
	HOST_UNLOCK();
	return have;
}

int sstv_track_read(uint8_t *out, size_t cap, uint16_t *lost, uint32_t now_ms)
{
	int n = 0;
	*lost = 0;
	HOST_LOCK();
	blk_t *b = blk;
	if (b == NULL || !want) {
		HOST_UNLOCK();
		return -1;
	}
	trk_poll_ms = now_ms;
	trk_want = true;
	const uint8_t *r = trk;
	if (r != NULL) {
		while (trk_tail != trk_head && (size_t)(n + 1) * SSTV_TRK_BLOCK <= cap) {
			memcpy(out + (size_t)n * SSTV_TRK_BLOCK, r + (uint32_t)(trk_tail % SSTV_TRK_BLOCKS) * SSTV_TRK_BLOCK,
			       SSTV_TRK_BLOCK);
			trk_tail = (uint8_t)(trk_tail + 1u);
			n++;
		}
		*lost = trk_lost;
		trk_lost = 0;
	}
	HOST_UNLOCK();
	return n;
}

// The stream as the transmitter's source (the interrupt): a scan's bytes are there or the scan goes gray (and its
// bytes are skipped when they come)
static bool host_begin(void *ctx, uint16_t line, uint8_t what, uint16_t n)
{
	blk_t *b = ctx;
	(void)line;
	(void)what;
	uint32_t nb = (uint32_t)n * 3u / 4u;
	scan_at = next_at;
	next_at += nb;
	if (wr >= next_at) {
		b->starved = 0;
		return true;
	}
	if (rd < next_at)
		rd = next_at;	// skipped: the ring has room for what comes after
	if (b->starved < 0xFFFFu)
		b->starved++;
	return false;
}

static uint8_t host_value(void *ctx, uint16_t k)
{
	(void)ctx;
	uint32_t o = scan_at + (uint32_t)(k / 4u) * 3u;
	const uint8_t *r = ring;
	uint32_t w = (uint32_t)r[o % SSTV_RING] << 16 | (uint32_t)r[(o + 1u) % SSTV_RING] << 8 | r[(o + 2u) % SSTV_RING];
	uint8_t v = (uint8_t)((w >> (18u - 6u * (k % 4u))) & 0x3Fu);
	return (uint8_t)(v << 2 | v >> 4);
}

static void host_end(void *ctx)
{
	(void)ctx;
	rd = next_at;	// the scan's bytes are done with: room for the next
}

static const sstv_tx_source_t host_source = { host_begin, host_value, host_end };

// --- Sending, for the radio core ---

bool sstv_tx_asked(void)
{
	blk_t *b = blk;
	return b != NULL && want && b->ask != 0 && !b->sending;
}

bool sstv_tx_ready(void)
{
	blk_t *b = blk;
	if (b == NULL || !want || b->ask == 0 || b->sending)
		return false;
	if (b->ask == SSTV_FROM_PATTERN)
		return true;
	// A computer's picture: once it says go and the ring is full (or holds all of it)
	uint32_t want_bytes = total < SSTV_RING ? total : SSTV_RING;
	return go && wr >= want_bytes;
}

bool sstv_tx_begin(void)
{
	blk_t *b = blk;
	if (b == NULL || !want || b->ask == 0)
		return false;
	sstv_rx_release();	// no receiving while sending
	next_at = scan_at = 0;
	b->starved = 0;
	b->st.picture++;	// the screen starts from black
	b->head = b->tail;	// rows heard and not drawn yet are of no use now
	if (b->ask == SSTV_FROM_HOST)
		sstv_tx_init(&b->u.tx, b->mode, &host_source, b, on_tx_row, b, b->out_w, b->call);
	else
		sstv_tx_init(&b->u.tx, b->mode, &sstv_pat_source, &b->pat, on_tx_row, b, b->out_w, b->call);
	b->u.tx.track = on_track_sent;
	b->st.tx = SSTV_TX_SENDING;
	b->sending = true;
	return true;
}

size_t sstv_tx_fill(void *ctx, int16_t *out, size_t n, int16_t amp)
{
	(void)ctx;
	blk_t *b = blk;
	if (b == NULL || !b->sending)
		return 0;
	return sstv_tx_pcm(&b->u.tx, out, n, amp);
}

bool sstv_tx_monitor(void)
{
	blk_t *b = blk;
	return b != NULL && b->monitor;
}

bool sstv_tx_stop_wanted(void)
{
	blk_t *b = blk;
	return b == NULL || !want || b->stop || (b->sending && b->ask == SSTV_FROM_HOST && b->starved >= SSTV_STARVED);
}

uint32_t sstv_tx_limit_ms(void)
{
	blk_t *b = blk;
	return b == NULL ? 0 : sstv_tx_ms(b->mode, (uint8_t)strlen(b->call)) + 3000u;
}

void sstv_tx_end(uint8_t how)
{
	blk_t *b = blk;
	if (b == NULL)
		return;
	bool was = b->sending;
	b->sending = false;
	if (was) {
		b->st.tx_lines = b->u.tx.lines_done;
		b->st.tx_misses = b->u.tx.misses;
		sstv_dec_init(&b->u.dec, b->out_w, on_row, b);	// receiving again
		sstv_dec_track(&b->u.dec, on_track_heard, NULL);
		b->was = SSTV_IDLE;
	}
	b->st.tx = how;
	b->ask = 0;
	b->stop = false;
	go = false;
}

void sstv_rx_status(sstv_rx_status_t *s)
{
	HOST_LOCK();	// the debug link reads it too
	blk_t *b = blk;
	if (b == NULL || !want) {
		memset(s, 0, sizeof *s);
		s->state = SSTV_RX_STARTING;
		s->mode = SSTV_MODES;
	} else {
		*s = b->st;
		if (b->sending) {
			s->tx_lines = b->u.tx.lines_done;
			s->tx_misses = b->u.tx.misses;
		}
	}
	HOST_UNLOCK();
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
			sstv_dec_feed(&b->u.dec, buf, k);
	} else {
		const int16_t *pcm;
		uint32_t k;
		while ((k = audio_mux_aprs_peek(&pcm)) != 0) {
			k = k < SPAN ? k : SPAN;
			sstv_dec_feed(&b->u.dec, pcm, k);
			audio_mux_aprs_consume(k);
		}
	}
}

void sstv_rx_service(bool fm_rx, uint32_t now_ms)
{
	blk_t *b = blk;
	if (b == NULL)
		return;
	// A computer's ring, done with: back to the heap (the radio task frees, as the block)
	if (ring != NULL && (!want || b->ask != SSTV_FROM_HOST) && !b->sending) {
		uint8_t *r = ring;
		ring = NULL;
		vPortFree(r);
	}
	// The forwarded track: taken when a computer asks (and no computer's picture holds its ring), given back when it
	// stops asking or the screen closes; never while sending (the interrupt writes it)
	bool asked = trk_want && want && (int32_t)(now_ms - trk_poll_ms) <= (int32_t)SSTV_TRK_IDLE_MS;
	if (trk != NULL && !b->sending && !asked) {
		uint8_t *r = trk;
		trk = NULL;	// taken away before it is freed: a read under HOST_LOCK has it whole or not at all
		trk_want = false;
		vPortFree(r);
	} else if (trk == NULL && asked && ring == NULL && !b->sending) {
		uint8_t *r = pvPortMalloc(SSTV_TRK_BLOCKS * SSTV_TRK_BLOCK);
		if (r != NULL) {
			memset(&enc, 0, sizeof enc);
			trk_head = trk_tail = 0;
			trk_lost = 0;
			trk = r;
		}
	}
	if (!want) {
		if (b->sending)
			return;	// the radio core ends the sending first (sstv_tx_stop_wanted), then this lets go
		sstv_rx_release();
		blk = NULL;	// taken away before it is freed, as above
		vPortFree(b);
		return;
	}
	if (b->sending)
		return;	// the decoder's memory is the transmitter's now
	if (b->ask == SSTV_FROM_HOST) {
		// A computer's picture that stopped coming before it went out (the computer gone): the radio core ends it
		uint32_t w = wr;
		if (w != idle_wr || idle_ms == 0) {
			idle_wr = w;
			idle_ms = now_ms | 1u;
		} else if (now_ms - idle_ms >= SSTV_HOST_IDLE_MS) {
			b->stop = true;
		}
	} else {
		idle_ms = 0;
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
		sstv_dec_reset(&b->u.dec);
	}
	if (running)
		feed(b);

	uint8_t state = sstv_dec_state(&b->u.dec);
	if (state == SSTV_PICTURE && b->was != SSTV_PICTURE)
		b->st.picture++;
	b->was = state;
	b->st.state = !path ? SSTV_RX_NO_PATH : !fm_rx ? SSTV_RX_NOT_FM : !running ? SSTV_RX_STARTING :
		      state == SSTV_PICTURE ? SSTV_RX_PICTURE : SSTV_RX_LISTENING;
	b->st.mode = sstv_dec_mode(&b->u.dec);
	b->st.end = (uint8_t)sstv_dec_end(&b->u.dec);
	b->st.lines = sstv_dec_lines_done(&b->u.dec);
	b->st.lines_total = b->st.mode < SSTV_MODES ? sstv_modes[b->st.mode].lines : 0u;
	b->st.level = (uint8_t)((uint32_t)sstv_dec_peak(&b->u.dec) * 100u / 32767u);
}
#endif
