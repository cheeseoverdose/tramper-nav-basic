// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// Flat-earth geometry (nav_geo.h): tables and integer math, no floating point
#include "navigate/nav_geo.h"

// cos of 0..90 degrees x 16384
static const uint16_t cos_tab[91] = {
	16384, 16382, 16374, 16362, 16344, 16322, 16294, 16262, 16225, 16182, 16135, 16083, 16026, 15964, 15897, 15826,
	15749, 15668, 15582, 15491, 15396, 15296, 15191, 15082, 14968, 14849, 14726, 14598, 14466, 14330, 14189, 14044,
	13894, 13741, 13583, 13421, 13255, 13085, 12911, 12733, 12551, 12365, 12176, 11982, 11786, 11585, 11381, 11174,
	10963, 10749, 10531, 10311, 10087, 9860, 9630, 9397, 9162, 8923, 8682, 8438, 8192, 7943, 7692, 7438, 7182, 6924,
	6664, 6402, 6138, 5872, 5604, 5334, 5063, 4790, 4516, 4240, 3964, 3686, 3406, 3126, 2845, 2563, 2280, 1997, 1713,
	1428, 1143, 857, 572, 286, 0,
};

// atan(i / 64) for i = 0..64 in hundredths of a degree
static const uint16_t atan_tab[65] = {
	0, 90, 179, 268, 358, 447, 536, 624, 713, 800, 888, 975, 1062, 1148, 1234, 1319, 1404, 1488, 1571, 1653, 1735,
	1817, 1897, 1977, 2056, 2134, 2211, 2287, 2363, 2438, 2511, 2584, 2657, 2728, 2798, 2867, 2936, 3003, 3070, 3136,
	3201, 3264, 3327, 3390, 3451, 3511, 3571, 3629, 3687, 3744, 3800, 3855, 3909, 3963, 4016, 4067, 4119, 4169, 4218,
	4267, 4315, 4363, 4409, 4455, 4500,
};

#define E7		10000000
#define HALF_TURN_E7	1800000000LL

int32_t nav_cos_q14(int32_t deg)
{
	int32_t d = deg % 360;
	if (d < 0)
		d += 360;
	if (d <= 90)
		return cos_tab[d];
	if (d <= 180)
		return -(int32_t)cos_tab[180 - d];
	if (d <= 270)
		return -(int32_t)cos_tab[d - 180];
	return cos_tab[360 - d];
}

int32_t nav_sin_q14(int32_t deg)
{
	return nav_cos_q14(deg - 90);
}

int32_t nav_cos_lat_q14(int32_t lat_e7)
{
	int64_t a = lat_e7 < 0 ? -(int64_t)lat_e7 : lat_e7;
	int32_t deg = (int32_t)(a / E7);
	if (deg >= 90)
		return 0;
	int64_t frac = a % E7;
	return (int32_t)(cos_tab[deg] - ((int64_t)(cos_tab[deg] - cos_tab[deg + 1]) * frac) / E7);
}

static int32_t clamp2e9(int64_t v)
{
	return v > 2000000000LL ? 2000000000 : v < -2000000000LL ? -2000000000 : (int32_t)v;
}

void nav_offset_dm(int32_t lat0, int32_t lon0, int32_t lat, int32_t lon, int32_t *east_dm, int32_t *north_dm)
{
	int64_t dlat = (int64_t)lat - lat0;
	int64_t dlon = (int64_t)lon - lon0;
	if (dlon > HALF_TURN_E7)
		dlon -= 2 * HALF_TURN_E7;
	else if (dlon < -HALF_TURN_E7)
		dlon += 2 * HALF_TURN_E7;
	int64_t mid = ((int64_t)lat0 + lat) / 2;
	// 1e-7 degree is NAV_M_PER_DEG / 1e7 m, so NAV_M_PER_DEG / 1e6 dm
	*north_dm = clamp2e9(dlat * NAV_M_PER_DEG / 1000000);
	*east_dm = clamp2e9(dlon * nav_cos_lat_q14((int32_t)mid) * NAV_M_PER_DEG / (16384LL * 1000000));
}

void nav_move(int32_t lat0, int32_t lon0, int32_t east_dm, int32_t north_dm, int32_t *lat, int32_t *lon)
{
	int64_t la = (int64_t)lat0 + (int64_t)north_dm * 1000000 / NAV_M_PER_DEG;
	if (la > 900000000LL)
		la = 900000000LL;
	if (la < -900000000LL)
		la = -900000000LL;
	int32_t c = nav_cos_lat_q14((int32_t)(((int64_t)lat0 + la) / 2));
	if (c < 16)
		c = 16;	// near a pole: a step east goes nowhere sensible, keep it finite
	int64_t lo = (int64_t)lon0 + (int64_t)east_dm * 16384 * 1000000 / ((int64_t)c * NAV_M_PER_DEG);
	while (lo > HALF_TURN_E7)
		lo -= 2 * HALF_TURN_E7;
	while (lo < -HALF_TURN_E7)
		lo += 2 * HALF_TURN_E7;
	*lat = (int32_t)la;
	*lon = (int32_t)lo;
}

uint32_t nav_isqrt64(uint64_t v)
{
	uint64_t r = 0, bit = 1ULL << 62;
	while (bit > v)
		bit >>= 2;
	while (bit != 0) {
		if (v >= r + bit) {
			v -= r + bit;
			r = (r >> 1) + bit;
		} else {
			r >>= 1;
		}
		bit >>= 2;
	}
	return (uint32_t)r;
}

uint32_t nav_distance_m(int32_t lat1, int32_t lon1, int32_t lat2, int32_t lon2)
{
	int32_t e, n;
	nav_offset_dm(lat1, lon1, lat2, lon2, &e, &n);
	uint64_t s = (uint64_t)((int64_t)e * e) + (uint64_t)((int64_t)n * n);
	return (nav_isqrt64(s) + 5u) / 10u;
}

// atan(num / den) for num <= den, in hundredths of a degree (0..4500)
static uint32_t atan_cd(uint64_t num, uint64_t den)
{
	if (den == 0)
		return 0;
	uint64_t t = num * 64u / den, rem = num * 64u % den;
	if (t >= 64)
		return atan_tab[64];
	return atan_tab[t] + (uint32_t)((uint64_t)(atan_tab[t + 1] - atan_tab[t]) * rem / den);
}

uint16_t nav_bearing_d10(int32_t east, int32_t north)
{
	if (east == 0 && north == 0)
		return 0;
	uint64_t ax = east < 0 ? (uint64_t)(-(int64_t)east) : (uint64_t)east;
	uint64_t ay = north < 0 ? (uint64_t)(-(int64_t)north) : (uint64_t)north;
	uint32_t a = ax <= ay ? atan_cd(ax, ay) : 9000u - atan_cd(ay, ax);	// from the north-south axis, 0..9000
	uint32_t b;
	if (east >= 0)
		b = north >= 0 ? a : 18000u - a;
	else
		b = north < 0 ? 18000u + a : 36000u - a;
	return (uint16_t)(((b + 5u) / 10u) % 3600u);
}

uint16_t nav_bearing(int32_t lat1, int32_t lon1, int32_t lat2, int32_t lon2)
{
	int32_t e, n;
	nav_offset_dm(lat1, lon1, lat2, lon2, &e, &n);
	return (uint16_t)(((uint32_t)nav_bearing_d10(e, n) + 5u) / 10u % 360u);
}
