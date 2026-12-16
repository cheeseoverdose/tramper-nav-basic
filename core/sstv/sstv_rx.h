// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// SSTV while its screen is open (docs/spec/sstv.md 4, 6). Receiving: the radio task feeds the decoder (sstv.h) the FM
// receive audio and puts each finished row, as 16 levels of gray, in a short queue the UI takes them from. Sending
// (sstv_tx.h): a test pattern the UI asks for, or a picture a computer hands over on the cable (sstv_host_*); the
// radio core keys the channel, the board's PCM path pulls the audio (sstv_tx_fill, an interrupt on the radio), and
// each line sent goes into the same queue, so the screen shows what goes out.
//
// The memory (the decoder or the transmitter, and the queue, about 1.4 KB) comes from the RTOS heap when the screen
// opens: static RAM is short on these radios. A computer on the cable takes more while it uses it: its picture's ring
// (2 KB), or the forwarded track (1.1 KB), never both. The UI takes it and hands it to the radio task; the radio task gives
// it back to the heap after the screen has closed and the receive path is let go, so neither task frees what the
// other may be using. A computer's picture takes a ring of its own (SSTV_RING bytes) while it sends, from the heap
// too. The receive path is the one APRS listens on (hal_afsk_t receive, or FM receive audio on the PCM stream): while
// the screen is open APRS lets go of it.
#ifndef RFOUNDRY_SSTV_RX_H
#define RFOUNDRY_SSTV_RX_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

#if CONFIG_SSTV
#include "sstv/sstv.h"
#include "sstv/sstv_tx.h"

#define SSTV_RX_QUEUE	4u	// rows waiting for the UI: about 0.6 s of the fastest mode
#define SSTV_RING	2048u	// a computer's picture, ahead of what is sent: 0.8 s of the fastest mode's bytes
#define SSTV_STARVED	12u	// scans in a row the computer had nothing for: it has stopped, so does the sending
#define SSTV_HOST_IDLE_MS 10000u	// a computer's picture not yet sent with no new bytes this long: it has gone

// Sending, for the screen and the computer
typedef enum {
	SSTV_TX_IDLE,		// receiving
	SSTV_TX_WAITING,	// asked for: waiting for the channel, or for the computer's bytes
	SSTV_TX_SENDING,
	SSTV_TX_SENT,		// the last one went out whole
	SSTV_TX_STOPPED,	// cut short: Back, PTT, the computer, a starved stream, the time limit
	SSTV_TX_REFUSED,	// this channel can't send it (not FM, receive only, TX inhibit, the battery)
} sstv_tx_state_t;

// What the screen shows
typedef enum {
	SSTV_RX_NO_PATH,	// this radio can't sample received FM audio
	SSTV_RX_NOT_FM,		// not on an FM channel receiving (DMR, transmitting, a hotspot)
	SSTV_RX_STARTING,	// waiting for the receive path
	SSTV_RX_LISTENING,	// listening for a picture's header
	SSTV_RX_PICTURE,	// receiving a picture
} sstv_rx_state_t;

typedef struct {
	uint8_t state;		// sstv_rx_state_t
	uint8_t mode;		// sstv_mode_t of the picture being received or the last one (SSTV_MODES: none yet)
	uint8_t end;		// sstv_end_t: how the last picture ended
	uint8_t picture;	// counts pictures started: a new one clears the screen's
	uint16_t lines, lines_total;	// picture lines done, of
	uint8_t level;		// the received audio's peak, percent of full scale
	uint8_t tx;		// sstv_tx_state_t
	uint8_t tx_mode;	// what is or was sent
	uint8_t tx_from;	// SSTV_FROM_PATTERN, SSTV_FROM_HOST
	uint16_t tx_lines, tx_lines_total;
	uint16_t tx_misses;	// scans sent gray: the computer was behind
} sstv_rx_status_t;
enum { SSTV_FROM_PATTERN = 1, SSTV_FROM_HOST = 2 };

// --- The UI task ---

// The screen opened: rows out_w wide from now on. False when there is no memory, or the last screen's isn't back yet
bool sstv_rx_open(uint16_t out_w);
// The screen closed: nothing of the receiver is touched after this
void sstv_rx_close(void);
void sstv_rx_status(sstv_rx_status_t *s);
// The oldest row waiting: its output row and out_w / 2 bytes of 4-bit gray (high nibble left), NULL when none. Valid
// until sstv_rx_row_done
const uint8_t *sstv_rx_row_peek(uint16_t *row);
void sstv_rx_row_done(void);
// Drop the picture being received and listen for the next
void sstv_rx_restart(void);
// Send a test pattern on the FM channel (as the radio core can: not while receiving a signal), the callsign for the
// pattern's foot and the FSK ID (NULL: none); monitor: heard on the speaker as it goes. False: the screen isn't open,
// or something is being sent
bool sstv_tx_pattern(uint8_t mode, uint8_t pattern, const char *call, bool monitor);
// Stop sending (or the wait for it)
void sstv_tx_cancel(void);

// --- The debug link (a computer on the cable, docs/spec/debuglink.md 3.32) ---

typedef enum { SSTV_HOST_OK, SSTV_HOST_CLOSED, SSTV_HOST_BUSY, SSTV_HOST_NO_MEMORY, SSTV_HOST_BAD } sstv_host_err_t;
// A picture in mode, its bytes to come (sstv_tx_stream_bytes); the callsign for the FSK ID. Only with the screen open
// (the radio's user put it there) and nothing being sent
uint8_t sstv_host_begin(uint8_t mode, const char *call);
// Bytes of the stream from offset off: what fits in the ring, after what it holds (bytes before that are dropped,
// sent already or skipped). Returns how far the stream is written now
uint32_t sstv_host_data(uint32_t off, const uint8_t *p, uint16_t n);
// Send it once the ring is full (or holds the whole picture)
void sstv_host_go(void);
// How far the stream is written and read (freed), and its length; false: no computer's picture
bool sstv_host_where(uint32_t *wr, uint32_t *rd, uint32_t *total);
// What the screen hears and sends, for a computer that decodes the pictures in color (docs/spec/sstv.md 6.3): the
// frequency track, 4000 values a second, each 900 Hz + 6.25 Hz x value (the decoder's front end while hearing, the
// transmitter's tones while sending), in blocks of SSTV_TRK_VALUES after an 8-byte header: the first value's number u32
// (counted from when the forwarding began), flags u8 (SSTV_TRK_SENT), 3 bytes 0. A read turns the forwarding on (the
// radio task takes the memory at its next poll); SSTV_TRK_IDLE_MS without one turns it off. Copies the blocks waiting,
// at most cap / SSTV_TRK_BLOCK, oldest first; lost: blocks dropped since the last read (the computer behind). -1: the
// screen isn't open
#define SSTV_TRK_RATE		4000u
#define SSTV_TRK_VALUES		128u	// a block: 32 ms
#define SSTV_TRK_BLOCK		(8u + SSTV_TRK_VALUES)
#define SSTV_TRK_BLOCKS		8u	// waiting for the computer: 224 ms, 1088 bytes
#define SSTV_TRK_IDLE_MS	2000u
#define SSTV_TRK_SENT		0x01u	// a block's flags: what the radio sent (else what it heard)
int sstv_track_read(uint8_t *out, size_t cap, uint16_t *lost, uint32_t now_ms);

// --- The radio task ---

// The screen is open: APRS gives up the receive path for it
bool sstv_rx_wanted(void);
// Every poll: fm_rx, the radio receives FM (not transmitting, not a hotspot, no APRS transmission on)
void sstv_rx_service(bool fm_rx, uint32_t now_ms);
// Let go of the receive path now (the radio core is about to leave FM)
void sstv_rx_release(void);
bool sstv_rx_listening(void);

// Sending: something asked to be sent and not going out yet (a pattern, or a computer's picture, ready or not), and
// ready to go (a pattern, or a computer's picture with GO and its ring full)
bool sstv_tx_asked(void);
bool sstv_tx_ready(void);
// The radio core keyed for it: the receiver lets go, the transmitter starts. The board's PCM path then pulls the
// audio with sstv_tx_fill (ctx unused). False: the screen closed meanwhile
bool sstv_tx_begin(void);
size_t sstv_tx_fill(void *ctx, int16_t *out, size_t n, int16_t amp);
// Heard on the speaker as it goes
bool sstv_tx_monitor(void);
// It should stop now: the UI or the computer asked, the stream starved, the screen closed
bool sstv_tx_stop_wanted(void);
// How long it may take, ms (the radio core's limit)
uint32_t sstv_tx_limit_ms(void);
// It ended (sstv_tx_state_t SENT, STOPPED, REFUSED): back to receiving
void sstv_tx_end(uint8_t how);
#else
static inline bool sstv_rx_wanted(void) { return false; }
static inline bool sstv_rx_listening(void) { return false; }
static inline void sstv_rx_release(void) {}
#endif

#endif
