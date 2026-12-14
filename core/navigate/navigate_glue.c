// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The board GPS into the navigation core (navigate.h): once a second, a new fix from the position service becomes a
// nav_fix_t with its UTC time, or a NULL fix when there is none. Separate from navigate.c so the host tests feed fixes
// straight in.
#include "config.h"
#if CONFIG_NAVIGATE
#include "navigate/navigate.h"
#include "position/position.h"

#define POLL_MS		1000u
#define SAME_MAX	3u	// the same UTC this many polls running: the receiver has stopped sending

// Days from 2000-01-01 to the date (2000-2099, as NMEA's two-digit year)
static uint32_t days_since_2000(uint32_t y, uint32_t m, uint32_t d)
{
	static const uint16_t before[12] = { 0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334 };
	uint32_t days = 365u * y + (y + 3u) / 4u + before[(m - 1u) % 12u] + d - 1u;
	if (m > 2u && y % 4u == 0u)
		days++;
	return days;
}

// NMEA's ddmmyy and hhmmss as seconds since 2000-01-01 00:00 UTC; 0 when either is missing or out of range
static uint32_t utc_seconds(uint32_t ddmmyy, uint32_t hhmmss)
{
	uint32_t d = ddmmyy / 10000u, m = ddmmyy / 100u % 100u, y = ddmmyy % 100u;
	uint32_t hh = hhmmss / 10000u, mi = hhmmss / 100u % 100u, ss = hhmmss % 100u;
	if (ddmmyy == 0 || hhmmss == 0xFFFFFFFFu || d < 1u || d > 31u || m < 1u || m > 12u || hh > 23u || mi > 59u ||
	    ss > 60u)
		return 0;
	return days_since_2000(y, m, d) * 86400u + hh * 3600u + mi * 60u + ss;
}

void navigate_glue_poll(uint32_t now_ms)
{
	static uint32_t last_ms, last_hms = 0xFFFFFFFFu, same;
	if (now_ms - last_ms >= POLL_MS) {
		last_ms = now_ms;
		position_gps_t g;
		bool fresh = position_gps(&g, now_ms) && g.fix;
		// A fix keeps counting for a minute in the position service; here only a sentence that moved the clock on
		if (fresh && g.utc_hms != 0xFFFFFFFFu) {
			same = g.utc_hms == last_hms ? same + 1u : 0u;
			last_hms = g.utc_hms;
			fresh = same < SAME_MAX;
		}
		if (fresh) {
			nav_fix_t f;
			f.lat = g.lat;
			f.lon = g.lon;
			f.alt_m = g.alt_m == POSITION_ALT_NONE ? NAV_ALT_NONE :
				  g.alt_m > INT16_MAX ? INT16_MAX : g.alt_m < -INT16_MAX ? -INT16_MAX : (int16_t)g.alt_m;
			f.speed_kmh = g.speed_kmh;
			f.course = g.course;
			f.hdop10 = g.hdop10 == 0xFFFFu ? 0u : g.hdop10;
			f.sats = g.sats;
			f.mode = g.mode;
			f.time = 0;
			uint32_t date, hms;
			if (position_utc_fields(&date, &hms, now_ms))
				f.time = utc_seconds(date, hms);
			navigate_fix(&f, now_ms);
		} else {
			navigate_fix(NULL, now_ms);
		}
	}
	navigate_poll(now_ms);
}
#endif
