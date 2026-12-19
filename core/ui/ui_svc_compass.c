// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The compass, an aim and the profile's settings on the host port over core/ballistics/compass.c, for the calculator
// (ui_svc.h).
// Without them the weak stand-ins answer "none" (ui_svc_stub.c)
#include "config.h"
#include "ballistics/compass.h"
#if COMPASS_BUILT
#include "ui_svc.h"
#include "hal_time.h"

bool ui_svc_compass(ui_compass_t *out)
{
	compass_t c;
	if (!compass_get(&c, hal_millis())) {
		return false;
	}
	out->deg10 = c.deg10;
	out->true_north = c.true_north;
	out->serial = c.serial;
	return true;
}

bool ui_svc_aim(ui_aim_t *out)
{
	compass_aim_t a;
	if (!compass_aim(&a)) {
		return false;
	}
	out->rangefinder = a.rangefinder;
	out->bearing = a.bearing;
	out->deg10 = a.deg10;
	out->true_north = a.true_north;
	out->incline = a.incline;
	out->incl10 = a.incl10;
	out->range_m = a.range_m;
	out->serial = a.serial;
	return true;
}

_Static_assert(COMPASS_NAME_MAX == UI_BALL_NAME_MAX && COMPASS_SLOTS == UI_BALL_SLOTS, "the saved profiles agree");

bool ui_svc_ball_set(ui_ball_set_t *out)
{
	compass_set_t s;
	if (!compass_set_next(&s, out->name)) {
		return false;
	}
	out->op = s.op;
	out->index = s.index;
	out->value = s.value;
	return true;
}
#endif
