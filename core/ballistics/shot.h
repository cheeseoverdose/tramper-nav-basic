// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// Shotgun loads for the calculator and the simulator (docs/spec/ballistics.md 3.1): 12 gauge shot from BB to #7 in
// lead or steel, 28 to 36 g, 2 3/4 or 3 inch shells; 9 pellet 00 and 27 pellet #4 buckshot; a slug. A pellet flies
// against the sphere's drag (BALL_SPHERE: its BC is its sectional density); the pattern spreads by the choke
#ifndef BALLISTICS_SHOT_H
#define BALLISTICS_SHOT_H

#include <stdint.h>
#include <stdbool.h>

enum { SHOT_BB, SHOT_1, SHOT_2, SHOT_3, SHOT_4, SHOT_5, SHOT_6, SHOT_7, SHOT_BUCK00, SHOT_BUCK4, SHOT_SLUG, SHOT_COUNT };
enum { CHOKE_CYL, CHOKE_IC, CHOKE_MOD, CHOKE_IM, CHOKE_FULL, CHOKE_XFULL, CHOKE_COUNT };

extern const char *const shot_names[SHOT_COUNT];
// A pellet's diameter (um) and mass (ug): lead (hardened, 11.0 g/cm3) or steel (7.86); the slug: 28 g, 18.5 mm
uint32_t shot_diam_um(uint8_t shot);
uint32_t shot_mass_ug(uint8_t shot, bool steel);
// How many in the load: the payload over a pellet's mass; buckshot 9 or 27; the slug 1
uint16_t shot_count(uint8_t shot, bool steel, uint16_t payload_g);
// A pellet's BC against its drag (BALL_SPHERE: its sectional density; the slug against G1), ten-thousandths
uint16_t shot_bc(uint8_t shot, bool steel);
// The muzzle velocity, fps, from Rio's published loads (docs/spec/ballistics.md 3.1)
uint16_t shot_fps(uint8_t shot, bool steel, bool magnum, uint16_t payload_g);
// The pattern's spread, urad: the Rayleigh sigma of its core that, with its flyers, puts the choke's share of the
// pellets inside a 30 inch circle at 40 yards (lead: cylinder 40 %, improved cylinder 50, modified 60, improved
// modified 65, full 70, extra full 75; steel, which stays round, 10 points tighter); 0 for the slug
uint32_t shot_sigma_urad(uint8_t shot, uint8_t choke, bool steel);
// Flyers: pellets deformed in the barrel and the choke, flying SHOT_FLYER_X10 / 10 times as wide as the core: a
// share of the load, %: lead 10, steel 3
uint8_t shot_flyers(uint8_t shot, bool steel);
#define SHOT_FLYER_X10	25
// The shot string's length at range_m, mm: lead about 96 mm a meter of the range, steel 71 (11-12 and 8-9 ft at 40 yd)
uint32_t shot_string_mm(uint8_t shot, bool steel, uint32_t range_m);

#endif
