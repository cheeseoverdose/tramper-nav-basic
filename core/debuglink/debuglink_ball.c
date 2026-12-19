// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// DL_CMD_BALL (docs/spec/debuglink.md 3.36): the hunter's calculator as it is now, for a computer on the cable (the
// Pi's settings page): its profile, the solution and Coriolis's effect as the radio shows them, the weather sensor's
// reading, the dope chart's rows (core/ballistics/live.h). Asking keeps the radio working them out for a few seconds,
// on any screen. Read only (a change comes as a sentence on the host port, ballistics.md 7.4), never over the air.
// Without the calculator's host port sentences (COMPASS_BUILT), unavailable.
#include <string.h>
#include "config.h"
#include "hal_time.h"
#include "debuglink/debuglink.h"
#include "debuglink/debuglink_proto.h"
#include "ballistics/live.h"
#include "codeplug/codeplug_kv.h"

#if COMPASS_BUILT
#define HEAD	9u	// the state's head after the status: version, serial, flags, unit, count, book

static void put16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

// A text, its length first (u8), cut to what fits
static size_t put_text(uint8_t *p, size_t room, const char *s)
{
	size_t n = strnlen(s, 255);
	if (room == 0)
		return 0;
	if (n > room - 1u)
		n = room - 1u;
	p[0] = (uint8_t)n;
	memcpy(p + 1, s, n);
	return 1u + n;
}

// The state: its head (version, serial u32, flags, unit, count, book); unless the computer has this serial and these
// flags already, the values (count x int16), then the solution, the effect and the sensor's reading as texts. The book
// moves whenever the saved profiles may read differently (any write of the codeplug's settings that landed, so a
// computer reading them then reads them as written: ballistics.md 4.2). Serialized with the lock held (no copy on the
// host link task's stack): short work
static size_t state(const uint8_t *req, uint16_t len, uint8_t *out, size_t cap)
{
	uint8_t wants = len >= 2u ? req[1] : 0;
	ball_live_want(hal_millis(), wants);
	uint32_t have = len >= 6u ? (uint32_t)req[2] | (uint32_t)req[3] << 8 | (uint32_t)req[4] << 16 |
		(uint32_t)req[5] << 24 : 0;
	int have_flags = len >= 7u ? req[6] : -1;
	if (cap < 1u + HEAD) {
		out[0] = DL_ST_BAD_ARG;
		return 1u;
	}
	const ball_live_t *s = ball_live_begin();
	out[0] = DL_ST_OK;
	out[1] = DL_BALL_VERSION;
	put32(&out[2], s->serial);
	out[6] = s->flags;
	out[7] = s->unit;
	out[8] = s->count;
	out[9] = codeplug_kv_serial();
	size_t n = 1u + HEAD;
	if (!(s->serial == have && s->flags == have_flags) && (s->flags & BALL_LIVE_LOADED)) {
		size_t k = s->count < BALL_LIVE_VALUES ? s->count : BALL_LIVE_VALUES;
		if (n + 2u * k <= cap) {
			for (size_t i = 0; i < k; i++)
				put16(&out[n + 2u * i], (uint16_t)s->values[i]);
			n += 2u * k;
			n += put_text(&out[n], cap - n, s->main);
			n += put_text(&out[n], cap - n, s->effect);
			n += put_text(&out[n], cap - n, s->sensor);
		}
	}
	ball_live_end();
	return n;
}

// The chart: serial u32, flags, unit, rows, then each row: the range u16 (bit 15: the bullet got there), up and wind
// (int32 microradians), fps, ft-lb, time of flight in ms (u16 each): 16 bytes
static size_t rows(uint8_t *out, size_t cap)
{
	const ball_live_t *s = ball_live_begin();
	out[0] = DL_ST_OK;
	put32(&out[1], s->serial);
	out[5] = s->flags;
	out[6] = s->unit;
	uint8_t k = (s->flags & BALL_LIVE_DOPE) ? s->rows : 0;
	if (k > BALL_LIVE_ROWS)
		k = BALL_LIVE_ROWS;
	while (k > 0 && 8u + 16u * k > cap)
		k--;
	out[7] = k;
	size_t n = 8u;
	for (uint8_t i = 0; i < k; i++, n += 16u) {
		const ball_live_row_t *r = &s->row[i];
		put16(&out[n], (uint16_t)(r->m | (r->ok ? 0x8000u : 0u)));
		put32(&out[n + 2], (uint32_t)r->up_urad);
		put32(&out[n + 6], (uint32_t)r->wind_urad);
		put16(&out[n + 10], r->fps);
		put16(&out[n + 12], r->ftlb);
		put16(&out[n + 14], r->tof_ms);
	}
	ball_live_end();
	return n;
}

size_t debuglink_cmd_ball(const uint8_t *req, uint16_t len, uint8_t *out, size_t cap)
{
	if (len < 1u || cap < 16u) {
		out[0] = DL_ST_BAD_ARG;
		return 1u;
	}
	switch (req[0]) {
	case DL_BALL_OP_STATE:
		return state(req, len, out, cap);
	case DL_BALL_OP_ROWS:
		ball_live_want(hal_millis(), BALL_WANT_DOPE | (len >= 2u ? req[1] : 0));
		return rows(out, cap);
	default:
		out[0] = DL_ST_BAD_ARG;
		return 1u;
	}
}
#else
size_t debuglink_cmd_ball(const uint8_t *req, uint16_t len, uint8_t *out, size_t cap)
{
	(void)req;
	(void)len;
	(void)cap;
	out[0] = DL_ST_UNAVAILABLE;
	return 1u;
}
#endif
