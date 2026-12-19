// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The calculator's state for a computer (core/ballistics/live.c) and the debug link's BALL that reads it
// (core/debuglink/debuglink_ball.c; docs/spec/debuglink.md 3.36, ballistics.md 7.5): what a computer's ask keeps the
// radio doing and for how long; the state's head alone when the computer has it already, all of it otherwise; the
// chart's rows; nothing before the profile is read; the lock around every copy
#include <stdio.h>
#include <string.h>
#include "ballistics/live.h"
#include "debuglink/debuglink.h"
#include "debuglink/debuglink_proto.h"

static int checks, failures;
#define CHECK(c) do { checks++; if (!(c)) { failures++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static uint32_t clock_ms = 1000;
uint32_t hal_millis(void) { return clock_ms; }

static int locks, unlocks;
static void lock(void) { locks++; }
static void unlock(void) { unlocks++; }

// The codeplug settings' serial, the head's book (the saved profiles' counter): here a number the test moves
static uint8_t kv_serial = 41;
uint8_t codeplug_kv_serial(void);
uint8_t codeplug_kv_serial(void) { return kv_serial; }

static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

static size_t ask(const uint8_t *req, uint16_t n, uint8_t *out)
{
	return debuglink_cmd_ball(req, n, out, 1023);
}

int main(void)
{
	static uint8_t out[1024];
	ball_live_set_lock(lock, unlock);

	// Nothing read yet: the head alone, not loaded; the ask starts the watch
	CHECK(ball_live_wanted(clock_ms) == 0);
	uint8_t st[] = { DL_BALL_OP_STATE, BALL_WANT_EFFECT };
	size_t n = ask(st, sizeof st, out);
	CHECK(n == 10 && out[0] == DL_ST_OK && out[1] == DL_BALL_VERSION && DL_BALL_VERSION == 2u &&
	      (out[6] & BALL_LIVE_LOADED) == 0 && out[9] == 41);
	CHECK(ball_live_wanted(clock_ms) == (0x80 | BALL_WANT_EFFECT));
	clock_ms += BALL_LIVE_WATCH_MS - 1;
	CHECK(ball_live_wanted(clock_ms) != 0);
	clock_ms += 2;
	CHECK(ball_live_wanted(clock_ms) == 0);			// five seconds without an ask: not watching
	clock_ms = 0xFFFFF000u;					// across the clock's wrap
	ask(st, sizeof st, out);
	clock_ms += 0x1000u;					// 4.1 s on, past the wrap
	CHECK(ball_live_wanted(clock_ms) != 0);

	// The UI publishes
	ball_live_t *s = ball_live_begin();
	s->serial = 77;
	s->flags = BALL_LIVE_LOADED | BALL_LIVE_SOLVED | BALL_LIVE_DOPE;
	s->unit = 1;
	s->count = 64;
	for (int i = 0; i < 64; i++)
		s->values[i] = (int16_t)(i * 3 - 20);
	strcpy(s->main, "Up 1.4 mil = 14 clicks\nNo wind to dial\n2210 fps  1620 ft-lb");
	strcpy(s->effect, "");
	strcpy(s->sensor, "22.6\xb0 59% 1012hPa");
	s->rows = 2;
	s->row[0] = (ball_live_row_t){ 100, true, -150, 20, 2600, 2100, 120 };
	s->row[1] = (ball_live_row_t){ 3000, false, 0, 0, 0, 0, 0 };
	ball_live_end();

	n = ask(st, sizeof st, out);
	CHECK(out[0] == DL_ST_OK && get32(&out[2]) == 77 && out[6] == s->flags && out[7] == 1 && out[8] == 64 &&
	      out[9] == 41);
	size_t at = 10;
	CHECK((int16_t)get16(&out[at]) == -20 && (int16_t)get16(&out[at + 2 * 63]) == 63 * 3 - 20);
	at += 128;
	CHECK(out[at] == strlen(s->main) && memcmp(&out[at + 1], s->main, out[at]) == 0);
	at += 1u + out[at];
	CHECK(out[at] == 0);					// no effect worked out
	at += 1;
	CHECK(out[at] == strlen(s->sensor) && memcmp(&out[at + 1], s->sensor, out[at]) == 0);
	at += 1u + out[at];
	CHECK(n == at);
	// The computer has this one: the head alone
	uint8_t have[] = { DL_BALL_OP_STATE, 0, 77, 0, 0, 0, BALL_LIVE_LOADED | BALL_LIVE_SOLVED | BALL_LIVE_DOPE };
	CHECK(ask(have, sizeof have, out) == 10 && get32(&out[2]) == 77 && out[9] == 41);
	kv_serial = 42;						// a profile saved: the head says so, nothing else new
	CHECK(ask(have, sizeof have, out) == 10 && out[9] == 42);
	have[6] = BALL_LIVE_LOADED;				// ... but not with these flags: all of it
	CHECK(ask(have, sizeof have, out) > 9);

	// The rows
	uint8_t rq[] = { DL_BALL_OP_ROWS };
	n = ask(rq, sizeof rq, out);
	CHECK(n == 8 + 2 * 16 && get32(&out[1]) == 77 && out[7] == 2);
	CHECK(get16(&out[8]) == (100 | 0x8000) && (int32_t)get32(&out[10]) == -150 && (int32_t)get32(&out[14]) == 20 &&
	      get16(&out[18]) == 2600 && get16(&out[20]) == 2100 && get16(&out[22]) == 120);
	CHECK(get16(&out[24]) == 3000);				// not reached: bit 15 clear
	CHECK((ball_live_wanted(clock_ms) & BALL_WANT_DOPE) != 0);	// asking for rows wants the chart
	s = ball_live_begin();
	s->flags &= (uint8_t)~BALL_LIVE_DOPE;			// the chart not for this serial: no rows
	ball_live_end();
	CHECK(ask(rq, sizeof rq, out) == 8 && out[7] == 0);

	// Refused
	uint8_t bad[] = { 9 };
	CHECK(ask(bad, sizeof bad, out) == 1 && out[0] == DL_ST_BAD_ARG);
	CHECK(debuglink_cmd_ball(st, 0, out, 1023) == 1 && out[0] == DL_ST_BAD_ARG);

	static ball_live_t copy;
	ball_live_get(&copy);
	CHECK(copy.serial == 77 && copy.rows == 2);
	CHECK(locks == unlocks && locks > 0);
	printf("ballLiveTest: %d checks, %d failed\n", checks, failures);
	return failures != 0;
}
