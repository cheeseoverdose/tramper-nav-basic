// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// SSTV receive while its screen is open (docs/spec/sstv.md 4): the radio task feeds the decoder (sstv.h) the FM receive
// audio and puts each finished row, as 16 levels of gray, in a short queue the UI takes them from.
//
// The memory (the decoder and the queue, about 1 KB) comes from the RTOS heap when the screen opens: static RAM is
// short on these radios. The UI takes it and hands it to the radio task; the radio task gives it back to the heap
// after the screen has closed and the receive path is let go, so neither task frees what the other may be using.
// The receive path is the one APRS listens on (hal_afsk_t receive, or FM receive audio on the PCM stream): while the
// screen is open APRS lets go of it.
#ifndef RFOUNDRY_SSTV_RX_H
#define RFOUNDRY_SSTV_RX_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

#if CONFIG_SSTV
#include "sstv/sstv.h"

#define SSTV_RX_QUEUE	4u	// rows waiting for the UI: about 0.6 s of the fastest mode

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
} sstv_rx_status_t;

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

// --- The radio task ---

// The screen is open: APRS gives up the receive path for it
bool sstv_rx_wanted(void);
// Every poll: fm_rx, the radio receives FM (not transmitting, not a hotspot, no APRS transmission on)
void sstv_rx_service(bool fm_rx, uint32_t now_ms);
// Let go of the receive path now (the radio core is about to leave FM)
void sstv_rx_release(void);
bool sstv_rx_listening(void);
#else
static inline bool sstv_rx_wanted(void) { return false; }
static inline bool sstv_rx_listening(void) { return false; }
static inline void sstv_rx_release(void) {}
#endif

#endif
