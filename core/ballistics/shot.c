// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
#include "ballistics/shot.h"
#include "config.h"
#if CONFIG_BALLISTICS_SHOTGUN

const char *const shot_names[SHOT_COUNT] = { "BB", "#1", "#2", "#3", "#4", "#5", "#6", "#7", "00 buck x9",
	"#4 buck x27", "Slug" };

// US shot sizes, um: BB .180 in, #1 .160 ... #7 .100; 00 buck .330, #4 buck .240; a 12 gauge slug about .73
static const uint16_t diam[SHOT_COUNT] = { 4570, 4060, 3810, 3560, 3300, 3050, 2790, 2540, 8380, 6100, 18500 };

uint32_t shot_diam_um(uint8_t shot)
{
	return diam[shot < SHOT_COUNT ? shot : SHOT_4];
}

uint32_t shot_mass_ug(uint8_t shot, bool steel)
{
	if (shot == SHOT_SLUG)
		return 28000000u;
	uint64_t d = diam[shot < SHOT_COUNT ? shot : SHOT_4];	// um
	// pi / 6 d^3 rho: d in um, rho in mg/cm3 (lead 11000, steel 7860); ug = d^3 rho pi / 6 1e-9
	uint64_t rho = steel && shot < SHOT_BUCK00 ? 7860u : 11000u;		// buckshot is lead here
	return (uint32_t)(d * d * d / 1000u * rho * 5236u / 10000u / 1000000u);
}

uint16_t shot_count(uint8_t shot, bool steel, uint16_t payload_g)
{
	if (shot == SHOT_BUCK00)
		return 9;
	if (shot == SHOT_BUCK4)
		return 27;
	if (shot == SHOT_SLUG)
		return 1;
	uint32_t m = shot_mass_ug(shot, steel);
	return (uint16_t)(m ? (uint32_t)payload_g * 1000000u / m : 0);
}

uint16_t shot_bc(uint8_t shot, bool steel)
{
	if (shot == SHOT_SLUG)
		return 800;		// a rifled slug against G1, about 0.08 (not published: assumed)
	// sectional density, lb/in2: mass (lb) over the diameter squared (in): ug x 1.42233 / um^2, x 1e4
	uint64_t m = shot_mass_ug(shot, steel), d = diam[shot];
	return (uint16_t)(m * 14223u / (d * d));
}

uint16_t shot_fps(uint8_t shot, bool steel, bool magnum, uint16_t payload_g)
{
	if (shot == SHOT_BUCK00)
		return 1325;
	if (shot == SHOT_BUCK4)
		return 1345;
	if (shot == SHOT_SLUG)
		return 1560;
	// Rio: lead Game Load 32 g 1280 fps, 36 g 1250; BlueSteel 32 g 1360, 36 g 1350; Royal BlueSteel Magnum (3 in)
	// 36 g 1400. Between and past them: the nearest on a line (28 g lead 1350, steel 1400; 3 in lead 36 g 1300)
	static const uint16_t g[3] = { 28, 32, 36 };
	static const uint16_t v[4][3] = { { 1350, 1280, 1250 }, { 1380, 1330, 1300 }, { 1400, 1360, 1350 },
		{ 1500, 1450, 1400 } };
	const uint16_t *t = v[(steel ? 2 : 0) + (magnum ? 1 : 0)];
	if (payload_g <= g[0])
		return t[0];
	if (payload_g >= g[2])
		return t[2];
	int k = payload_g < g[1] ? 0 : 1;
	return (uint16_t)(t[k] + ((int32_t)t[k + 1] - t[k]) * (payload_g - g[k]) / (g[k + 1] - g[k]));
}

uint32_t shot_sigma_urad(uint8_t shot, uint8_t choke, bool steel)
{
	if (shot == SHOT_SLUG)
		return 0;
	// the core's sigma such that it and the flyers (SHOT_FLYER_X10 times as wide) put the choke's share in R = 15 in
	// at 40 yd (10417 urad): (1 - f)(1 - e^(-R^2 / 2 s^2)) + f (1 - e^(-R^2 / 2 (k s)^2)) = p, solved offline
	static const uint16_t lead[CHOKE_COUNT] = { 9752, 8330, 7194, 6689, 6208, 5738 };
	static const uint16_t st[CHOKE_COUNT] = { 8695, 7548, 6565, 6105, 5649, 5179 };
	uint8_t c = choke < CHOKE_COUNT ? choke : CHOKE_MOD;
	return steel && shot < SHOT_BUCK00 ? st[c] : lead[c];
}

uint8_t shot_flyers(uint8_t shot, bool steel)
{
	if (shot == SHOT_SLUG)
		return 0;
	return steel && shot < SHOT_BUCK00 ? 3u : 10u;
}

uint32_t shot_string_mm(uint8_t shot, bool steel, uint32_t range_m)
{
	if (shot == SHOT_SLUG)
		return 0;
	// #4 lead 11 to 12 ft at 40 yd, #4 steel 8 to 9 (Roster): about 96 and 71 mm a meter of the range
	return range_m * (steel && shot < SHOT_BUCK00 ? 71u : 96u);
}

#endif
