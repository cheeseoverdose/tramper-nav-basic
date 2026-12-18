// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The calculator as it is now, for a computer on the cable (docs/spec/ballistics.md 7.5; the debug link's BALL,
// debuglink.md 3.36): the profile's values, the solution at the range and Coriolis's effect as the radio shows them,
// the weather sensor's reading, and the dope chart's rows, with the profile's change counter. The UI task publishes it
// whenever a computer is watching (it asked within BALL_LIVE_WATCH_MS) and something changed; the host link task reads
// it. A computer watching keeps the radio working out the solutions on any screen, the chart too when it wants it.
//
// Every call takes the lock set with ball_live_set_lock (short copies only). Built with the calculator where the host
// port's sentences come in
#ifndef BALLISTICS_LIVE_H
#define BALLISTICS_LIVE_H

#include <stdbool.h>
#include <stdint.h>
#include "ballistics/compass.h"

#define BALL_LIVE_VALUES	80	// the profile's values at most (its record: 160 bytes)
#define BALL_LIVE_ROWS		40	// the dope chart's rows at most
#define BALL_LIVE_WATCH_MS	5000u	// a computer's ask keeps the radio working for it this long

// What a computer wants (ball_live_want's flags)
#define BALL_WANT_DOPE		0x01u	// the dope chart's rows
#define BALL_WANT_EFFECT	0x02u	// Coriolis's effect at the range

// The state's flags
#define BALL_LIVE_LOADED	0x01u	// the profile is read (since the radio started); nothing else is without it
#define BALL_LIVE_SOLVED	0x02u	// main is the solution for serial
#define BALL_LIVE_EFFECT	0x04u	// effect is for serial
#define BALL_LIVE_DOPE		0x08u	// the rows are for serial
#define BALL_LIVE_CAPPED	0x10u	// the chart's ranges go past its rows (a bigger step reaches To)

typedef struct {
	uint16_t m;		// the range
	bool ok;		// the bullet got there
	int32_t up_urad;	// the correction up (+) or down, microradians
	int32_t wind_urad;	// the correction right (+) or left
	uint16_t fps, ftlb, tof_ms;
} ball_live_row_t;

typedef struct {
	uint32_t serial;	// the profile's: moves with each change of a value, of the weather or the bearing in use
	uint8_t flags;		// BALL_LIVE_*
	uint8_t unit;		// the scope's unit (OPT_MIL, OPT_MOA): the rows' angles are shown in it
	uint8_t count;		// values
	uint8_t rows;		// the chart's rows
	int16_t values[BALL_LIVE_VALUES];
	char main[144];		// the solution as the calculator's main page shows it, lines split by '\n'
	char effect[120];	// Coriolis's effect as its page shows it
	char sensor[40];	// the weather sensor's reading as the weather page shows it ("" with none)
	ball_live_row_t row[BALL_LIVE_ROWS];
} ball_live_t;

void ball_live_set_lock(void (*lock)(void), void (*unlock)(void));
// A computer asked (the host link task): it watches for BALL_LIVE_WATCH_MS more, wanting flags (BALL_WANT_*)
void ball_live_want(uint32_t now_ms, uint8_t flags);
// What a computer wants while it watches: BALL_WANT_* and 0x80 (watching); 0 when none does (the UI task)
uint8_t ball_live_wanted(uint32_t now_ms);
// The state for the computer, the lock held between the two calls (the UI task: fill it, short copies only)
ball_live_t *ball_live_begin(void);
void ball_live_end(void);
// A copy of the state (the host link task; a static buffer: it is big)
void ball_live_get(ball_live_t *out);
// No computer watching and no state: the UI's start
void ball_live_reset(void);

#endif
