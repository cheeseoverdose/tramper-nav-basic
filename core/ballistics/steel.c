// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// Steel plates on chains (steel.h). The swing: I a = -M g L sin(th) less the damping, with I = I_cm + M L^2 (a
// compound pendulum). The twist: a bifilar hang, I_t a = -M g a^2 / l sin(ph): two chains of length l a apart. A hit
// adds J r / I to the swing's rate (r: the hit's height under the chains' top) and J x / I_t to the twist's (x: right
// of the center), J the bullet's momentum on the face. Steps of 1/512 s, semi-implicit Euler
#include "steel.h"
#include "config.h"
#if CONFIG_BALLISTICS_SIM

#define Q16		65536LL
#define PI_Q16		205887LL
#define HALF_PI_Q16	102944LL
#define STEP_SHIFT	9		// 1/512 s
#define SWING_MAX	144179		// 2.2 rad (126 degrees): past that the chains go slack and it drops back
#define TWIST_MAX	91494		// 1.40 rad (80 degrees): the chains near level, the plate risen
#define STILL		114		// a tenth of a degree
#define C1_Q16		22938		// the swing's damping (the chains' links, the pivot): 0.35 /s
#define C2_Q16		9830		// ... the air's, by the rate's square: 0.15 /rad
#define CT_Q16		163840		// the twist's: 2.5 /s

// 12" AR500 1/2" (7.27 kg) on 150 mm chains 200 mm apart; full size IPSC 1/2" (25.9 kg), chains 120 mm, 300 mm apart.
// w0sq = M g L / I_swing; kt = M g a^2 / (l I_twist): as the 3/8" plates' (the same shapes, a third heavier)
const steel_def_t steel_defs[STEEL_KINDS] = {
	[STEEL_GONG] = { .w_mm = 305, .h_mm = 305, .mass_g = 7275, .pivot_mm = 300, .i_swing_gm2 = 697,
			 .i_twist_gm2 = 43, .w0sq_q8 = 7861, .kt_q8 = 28826 },
	[STEEL_IPSC] = { .w_mm = 450, .h_mm = 760, .mass_g = 25867, .pivot_mm = 500, .i_swing_gm2 = 7405,
			 .i_twist_gm2 = 436, .w0sq_q8 = 4385, .kt_q8 = 27885 },
};

static uint32_t isqrt32(uint64_t v)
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

uint8_t steel_strike(uint8_t build, uint32_t fps, uint32_t energy_j, uint16_t dia10, uint32_t *out_fps)
{
	*out_fps = 0;
	if (build != SB_AP)
		return fps > (build == SB_COPPER ? 2600u : 2800u) ? STEEL_PIT : STEEL_PAINT;
	// a hard core's depth in armor plate, 0.1 mm: 0.242 mm a J/mm^2 of its energy over its diameter squared
	uint32_t d = dia10 > 10u ? dia10 : 10u;
	uint64_t pen = (uint64_t)energy_j * 242u / ((uint64_t)d * d);
	if (pen < STEEL_ARMOR_MM10)
		return pen * 2u >= STEEL_ARMOR_MM10 ? STEEL_DENT : STEEL_PIT;
	// through: what the plate took of its energy (as its depth), its speed out as the root of what's left
	*out_fps = (uint32_t)((uint64_t)fps * isqrt32((uint64_t)(pen - STEEL_ARMOR_MM10) * 65536u * 65536u / pen) >> 16);
	return STEEL_HOLE;
}

bool steel_flasher(uint32_t ms)
{
	// 1010101 000 101 000 111: H, the letters' gap, I, the gap, T, read from bit 18 down; then 7 units dark
	static const uint32_t hit = 0x55147u;
	uint32_t u = ms / STEEL_FLASH_UNIT_MS, k = u % 26u;
	return u / 26u < 2u && k < 19u && ((hit >> (18u - k)) & 1u);
}

int32_t steel_sin(int32_t a)
{
	int64_t x = a % (2 * PI_Q16);
	if (x > PI_Q16)
		x -= 2 * PI_Q16;
	else if (x < -PI_Q16)
		x += 2 * PI_Q16;
	if (x > HALF_PI_Q16)
		x = PI_Q16 - x;
	else if (x < -HALF_PI_Q16)
		x = -PI_Q16 - x;
	// x - x^3/6 + x^5/120 - x^7/5220 by Horner's rule (the last term's 5040 stretched so a right angle gives 1):
	// within 2e-5
	int64_t x2 = (x * x) >> 16;
	int64_t t = Q16 - x2 * 2 / 87;
	t = Q16 - ((x2 * t) >> 16) / 20;
	t = Q16 - ((x2 * t) >> 16) / 6;
	int64_t v = (x * t) >> 16;
	return (int32_t)(v > Q16 ? Q16 : v < -Q16 ? -Q16 : v);
}

int32_t steel_cos(int32_t a)
{
	return steel_sin((int32_t)(a + HALF_PI_Q16));
}

void steel_init(steel_t *s, uint8_t kind)
{
	*s = (steel_t){ .kind = kind < STEEL_KINDS ? kind : STEEL_GONG };
}

void steel_hit(steel_t *s, uint32_t p_gms, int32_t x_mm, int32_t y_mm)
{
	const steel_def_t *d = &steel_defs[s->kind];
	// The momentum on the face as it is turned now
	int64_t j = ((int64_t)p_gms * steel_cos(s->th) >> 16) * steel_cos(s->ph) >> 16;	// g m/s
	int64_t r = (int64_t)d->pivot_mm - y_mm;
	s->om += (int32_t)(j * r * Q16 / (1000LL * d->i_swing_gm2));
	s->ps += (int32_t)(j * x_mm * Q16 / (1000LL * d->i_twist_gm2));
}

bool steel_step(steel_t *s, uint32_t dt_ms)
{
	const steel_def_t *d = &steel_defs[s->kind];
	uint32_t n = (dt_ms << STEP_SHIFT) / 1000u;
	if (n > 512u)
		n = 512u;	// a second at most: a frame held for longer only loses time
	for (uint32_t k = 0; k < n; k++) {
		int64_t om = s->om, ps = s->ps;
		int64_t a = -(((int64_t)d->w0sq_q8 * steel_sin(s->th)) >> 8) - ((C1_Q16 * om) >> 16) -
			    ((((C2_Q16 * om) >> 16) * (om < 0 ? -om : om)) >> 16);
		om += a >> STEP_SHIFT;
		int64_t th = s->th + (om >> STEP_SHIFT);
		if (th > SWING_MAX || th < -SWING_MAX) {
			th = th > 0 ? SWING_MAX : -SWING_MAX;
			om = 0;
		}
		int64_t at = -(((int64_t)d->kt_q8 * steel_sin(s->ph)) >> 8) - ((CT_Q16 * ps) >> 16);
		ps += at >> STEP_SHIFT;
		int64_t ph = s->ph + (ps >> STEP_SHIFT);
		if (ph > TWIST_MAX || ph < -TWIST_MAX) {
			ph = ph > 0 ? TWIST_MAX : -TWIST_MAX;
			ps = -ps / 2;	// back off the wound chains
		}
		s->om = (int32_t)om;
		s->th = (int32_t)th;
		s->ps = (int32_t)ps;
		s->ph = (int32_t)ph;
	}
	// Settled: a still plate draws the same every frame
	bool moving = s->th > STILL || s->th < -STILL || s->ph > STILL || s->ph < -STILL ||
		      s->om > 8 * STILL || s->om < -8 * STILL || s->ps > 8 * STILL || s->ps < -8 * STILL;
	if (!moving)
		s->th = s->om = s->ph = s->ps = 0;
	return moving;
}

void steel_pose(const steel_t *s, int32_t *cos_th, int32_t *cos_ph, int32_t *rise_mm)
{
	*cos_th = steel_cos(s->th);
	*cos_ph = steel_cos(s->ph);
	*rise_mm = (int32_t)(((int64_t)steel_defs[s->kind].pivot_mm * (Q16 - *cos_th)) >> 16);
}

#endif
