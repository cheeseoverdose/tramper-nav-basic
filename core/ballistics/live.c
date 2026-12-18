// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The calculator as it is now, for a computer on the cable (live.h)
#include "ballistics/live.h"
#if COMPASS_BUILT
#include <string.h>

#define WATCHING	0x80u

static void nolock(void) {}
static void (*lock_fn)(void) = nolock;
static void (*unlock_fn)(void) = nolock;

static ball_live_t state;
static uint32_t until_ms;	// a computer watches until then
static uint8_t wants;		// BALL_WANT_*, of its last ask

void ball_live_set_lock(void (*lock)(void), void (*unlock)(void))
{
	lock_fn = lock != NULL ? lock : nolock;
	unlock_fn = unlock != NULL ? unlock : nolock;
}

void ball_live_want(uint32_t now_ms, uint8_t flags)
{
	lock_fn();
	until_ms = now_ms + BALL_LIVE_WATCH_MS;
	wants = (uint8_t)(flags & (BALL_WANT_DOPE | BALL_WANT_EFFECT)) | WATCHING;
	unlock_fn();
}

uint8_t ball_live_wanted(uint32_t now_ms)
{
	lock_fn();
	uint8_t w = (wants & WATCHING) && (int32_t)(until_ms - now_ms) > 0 ? wants : 0;
	unlock_fn();
	return w;
}

ball_live_t *ball_live_begin(void)
{
	lock_fn();
	return &state;
}

void ball_live_end(void)
{
	unlock_fn();
}

void ball_live_get(ball_live_t *out)
{
	lock_fn();
	memcpy(out, &state, sizeof state);
	unlock_fn();
}

void ball_live_reset(void)
{
	lock_fn();
	memset(&state, 0, sizeof state);
	until_ms = 0;
	wants = 0;
	unlock_fn();
}
#endif
