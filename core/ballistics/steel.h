// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// Steel plates on chains for the scope simulator (docs/spec/ballistics.md 6): a plate as a rigid pendulum under its
// chains' top (it swings away from the shooter and back) that also twists about its hang (the two chains pull it
// back, a bifilar hang), kicked by the bullet's momentum, slowed by the chains and the air. Integer math: angles in
// radians and rates in radians a second, Q16
#ifndef BALLISTICS_STEEL_H
#define BALLISTICS_STEEL_H

#include <stdint.h>
#include <stdbool.h>

enum { STEEL_GONG, STEEL_IPSC, STEEL_KINDS };

typedef struct {
	uint16_t w_mm, h_mm;	// the plate: a 12" disc, a full size IPSC silhouette (its head included)
	uint16_t mass_g;
	uint16_t pivot_mm;	// the chains' top over the plate's center
	uint16_t i_swing_gm2;	// the moment of inertia about the chains' top (g m^2)
	uint16_t i_twist_gm2;	// ... about the plate's vertical line
	uint16_t w0sq_q8;	// the swing's own frequency squared, (rad/s)^2 x 256: M g L / I
	uint16_t kt_q8;		// the twist's, from the chains' spacing and length
} steel_def_t;

extern const steel_def_t steel_defs[STEEL_KINDS];

typedef struct {
	uint8_t kind;		// STEEL_*
	int32_t th, om;		// swing: the bottom away from the shooter positive
	int32_t ph, ps;		// twist: the right edge away positive
} steel_t;

// What a hit does to the plate's 1/2" AR500 (500 Brinell, docs/spec/ballistics.md 6). A lead-core or copper bullet
// splashes on it, its paint knocked off; fast, it pits it (lead-core over 2800 fps, copper over 2600: the speeds the
// makers' minimum distances keep their plates under). An armor-piercing core goes through while it can perforate the
// plate and dents it short of that: its depth in armor plate as its energy over its area, at the US .50 M8 API's
// 22 mm at 100 yd (the .30-06 M2 AP's 0.7 in the same), the plate's 12.7 mm of AR500 as 16.5 mm of it
enum { STEEL_PAINT, STEEL_PIT, STEEL_DENT, STEEL_HOLE };
enum { SB_LEAD, SB_COPPER, SB_AP };	// the bullet: lead-core, solid copper, a hard core
// The mark (STEEL_*) of a bullet of that build hitting at fps with energy_j over its diameter dia10 (0.1 mm); through
// the plate, its speed out (*out_fps), else 0
uint8_t steel_strike(uint8_t build, uint32_t fps, uint32_t energy_j, uint16_t dia10, uint32_t *out_fps);
#define STEEL_ARMOR_MM10	165	// the plate as armor plate, 0.1 mm

// A hit flasher's LED ms after a hit: HIT in Morse (.... .. -), a unit STEEL_FLASH_UNIT_MS, a word's gap after it,
// twice
bool steel_flasher(uint32_t ms);
#define STEEL_FLASH_UNIT_MS	120u

void steel_init(steel_t *s, uint8_t kind);
// A hit: the bullet's momentum (g m/s: its mass in grams times its speed) at x_mm right of and y_mm above the plate's
// center. The fragments fly off along the face: the plate takes about the bullet's momentum
void steel_hit(steel_t *s, uint32_t p_gms, int32_t x_mm, int32_t y_mm);
// Time passes. True while the plate still moves (more than a tenth of a degree either way)
bool steel_step(steel_t *s, uint32_t dt_ms);
// For drawing: cos of the swing and of the twist (x 65536), how far the center rose (mm, toward the chains' top)
void steel_pose(const steel_t *s, int32_t *cos_th, int32_t *cos_ph, int32_t *rise_mm);
// sin and cos of an angle in radians Q16, x 65536
int32_t steel_sin(int32_t a);
int32_t steel_cos(int32_t a);

#endif
