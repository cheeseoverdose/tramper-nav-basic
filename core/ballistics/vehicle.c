// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// A shot through a car: its parts along the bullet's path, what each takes from the bullet, what glass does to it.
// The figures are the shooting press's and the testers' (docs/spec/ballistics.md 8.2): car doors and tempered side
// glass let most bullets through, a windshield turns them down and strips jackets, the engine block stops small arms
#include "ballistics/vehicle.h"
#include "navigate/nav_geo.h"

#include <stddef.h>

// What a millimeter of each takes: hard ones the energy a 9 mm bullet spends going through it (J), soft ones the
// gelatin it's worth (mm x 100). Mild steel 60 J a mm (two 0.8 mm door skins about a quarter of a 9 mm's energy,
// a .22 LR's left with a little), high-strength steel and cast iron more, aluminum half, laminated glass 15 (a 9 mm
// keeps about three quarters of its depth after a windshield, as the FBI's auto glass test finds)
static const struct {
	uint8_t hard;
	uint8_t k;
} mats[VM_COUNT] = {
	[VM_STEEL] = { 1, 60 }, [VM_HSS] = { 1, 100 }, [VM_IRON] = { 1, 75 }, [VM_ALU] = { 1, 30 },
	[VM_GLASS_LAM] = { 1, 15 }, [VM_GLASS_TMP] = { 1, 10 }, [VM_LEAD] = { 1, 25 },
	[VM_PLASTIC] = { 0, 200 }, [VM_FOAM] = { 0, 8 }, [VM_RUBBER] = { 0, 130 }, [VM_FUEL] = { 0, 75 },
	[VM_WATER] = { 0, 100 },
};

// A generic sedan, 4.6 m long, 1.8 m wide, 1.45 m tall, its wheels 2.7 m apart (650 mm tires on 17 in wheels), its
// steering wheel on the right (New Zealand). From the side the car's right: its front to the right, d across from
// this side (the far side's parts the mirror, VP_BOTH)
#define P(x0, x1, y0, y1, d0, d1, mat, th, kind, fl, comp) \
	{ x0, x1, y0, y1, d0, d1, 0, 0, 0, 0, mat, kind, fl, comp, th, 1 }
#define PN(x0, x1, y0, y1, d0, d1, mat, th, n, kind, fl, comp) \
	{ x0, x1, y0, y1, d0, d1, 0, 0, 0, 0, mat, kind, fl, comp, th, n }
#define PL(x0, x1, y0, y1, d0, d1, s0, s1, mat, th, n, kind, fl, comp) \
	{ x0, x1, y0, y1, d0, d1, s0, s1, 0, 0, mat, kind, fl, comp, th, n }
#define PR(x0, x1, y0, y1, d0, d1, s0, s1, rake, mat, th, n, kind, fl, comp) \
	{ x0, x1, y0, y1, d0, d1, s0, s1, rake, 0, mat, kind, fl, comp, th, n }
#define TIRE(cx, d0, d1, comp) \
	{ (cx) - 325, (cx) + 325, 0, 650, d0, d1, 0, 0, 0, 66, VM_RUBBER, VK_TIRE, VP_ROUND | VP_BOTH, comp, 100, 1 }
#define WHEEL(cx, comp) \
	TIRE(cx, 0, 10, comp), \
	P((cx) - 215, (cx) + 215, 110, 540, 20, 60, VM_ALU, 80, VK_RIM, VP_ROUND | VP_SPOKES | VP_BOTH, VC_NONE), \
	P((cx) - 160, (cx) + 160, 165, 485, 90, 118, VM_IRON, 280, VK_BRAKE, VP_ROUND | VP_BOTH, VC_NONE), \
	P((cx) - 70, (cx) + 70, 255, 395, 118, 220, VM_STEEL, 300, VK_HUB, VP_ROUND | VP_BOTH, VC_NONE), \
	TIRE(cx, 215, 225, comp)

static const veh_part_t side[] = {
	// the shell: fenders, doors (skin, side-impact beam, window winder, inner panel, trim), pillars, sill, roof rail
	P(950, 2250, 300, 900, 0, 10, VM_STEEL, 8, VK_PANEL, VP_ARCH | VP_BOTH, VC_NONE),
	P(-2250, -1050, 300, 1000, 0, 10, VM_STEEL, 8, VK_PANEL, VP_ARCH | VP_BOTH, VC_NONE),
	P(-150, 950, 300, 1000, 0, 10, VM_STEEL, 8, VK_DOOR, VP_BOTH, VC_NONE),
	P(-1050, -250, 300, 1000, 0, 10, VM_STEEL, 8, VK_DOOR, VP_ARCH | VP_BOTH, VC_NONE),
	PN(-100, 900, 450, 560, 40, 80, VM_HSS, 40, 2, VK_BEAM, VP_BOTH, VC_NONE),
	PN(-1000, -300, 450, 560, 40, 80, VM_HSS, 40, 2, VK_BEAM, VP_BOTH, VC_NONE),
	PN(350, 450, 600, 980, 55, 95, VM_STEEL, 40, 2, VK_REGULATOR, VP_BOTH, VC_NONE),
	PN(180, 330, 640, 780, 50, 100, VM_STEEL, 40, 2, VK_REGULATOR, VP_BOTH, VC_NONE),
	PN(-700, -600, 600, 980, 55, 95, VM_STEEL, 40, 2, VK_REGULATOR, VP_BOTH, VC_NONE),
	P(-150, 950, 300, 1000, 100, 110, VM_STEEL, 7, VK_DOOR_INNER, VP_BOTH, VC_NONE),
	P(-1050, -250, 300, 1000, 100, 110, VM_STEEL, 7, VK_DOOR_INNER, VP_BOTH, VC_NONE),
	P(-150, 950, 330, 1000, 112, 140, VM_PLASTIC, 30, VK_TRIM, VP_BOTH, VC_NONE),
	P(-1050, -250, 330, 1000, 112, 140, VM_PLASTIC, 30, VK_TRIM, VP_BOTH, VC_NONE),
	PN(-250, -150, 300, 1420, 0, 120, VM_HSS, 60, 3, VK_PILLAR, VP_BOTH, VC_NONE),
	PL(880, 980, 1000, 1420, 0, 120, -119, -119, VM_HSS, 60, 3, VK_PILLAR, VP_BOTH, VC_NONE),
	PL(-1250, -1050, 1000, 1420, 0, 120, 60, 60, VM_HSS, 60, 3, VK_PILLAR, VP_BOTH, VC_NONE),
	PN(-1050, 950, 160, 300, 0, 150, VM_HSS, 40, 2, VK_SILL, VP_BOTH, VC_NONE),
	PN(-950, 450, 1380, 1450, 0, 80, VM_HSS, 40, 2, VK_ROOF_RAIL, VP_BOTH, VC_NONE),
	// tempered side windows, up
	PL(-150, 880, 1000, 1400, 30, 34, 0, -119, VM_GLASS_TMP, 40, 1, VK_WINDOW, VP_BOTH, VC_WIN_NF),
	PL(-1050, -250, 1000, 1380, 30, 34, 60, 0, VM_GLASS_TMP, 40, 1, VK_WINDOW, VP_BOTH, VC_WIN_NR),
	// in the cabin: the seats (foam on a steel frame), headrests, the console, the dashboard and the beam in it,
	// the steering wheel on this side
	P(0, 650, 300, 560, 250, 800, VM_FOAM, 0, VK_SEAT, VP_BOTH, VC_NONE),
	P(0, 650, 300, 400, 260, 790, VM_STEEL, 15, VK_SEAT_FRAME, VP_BOTH, VC_NONE),
	PL(-80, 120, 560, 1150, 250, 800, -25, -25, VM_FOAM, 0, 1, VK_SEAT, VP_BOTH, VC_NONE),
	PL(-80, 120, 560, 1150, 260, 790, -25, -25, VM_STEEL, 30, 2, VK_SEAT_FRAME, VP_BOTH, VC_NONE),
	P(-240, -60, 1170, 1350, 360, 690, VM_FOAM, 0, VK_HEADREST, VP_BOTH, VC_NONE),
	P(-1000, -350, 370, 560, 200, 1600, VM_FOAM, 0, VK_SEAT, 0, VC_NONE),
	PN(-1000, -350, 370, 430, 210, 1590, VM_STEEL, 30, 2, VK_SEAT_FRAME, 0, VC_NONE),
	PL(-1150, -950, 560, 1100, 200, 1600, -20, -20, VM_FOAM, 0, 1, VK_SEAT, 0, VC_NONE),
	P(-1220, -1080, 1110, 1290, 250, 650, VM_FOAM, 0, VK_HEADREST, VP_BOTH, VC_NONE),
	P(-350, 800, 300, 650, 820, 980, VM_PLASTIC, 30, VK_CONSOLE, 0, VC_NONE),
	P(700, 1050, 700, 1050, 120, 1680, VM_PLASTIC, 600, VK_DASH, 0, VC_NONE),
	PN(850, 950, 780, 860, 120, 1680, VM_STEEL, 30, 2, VK_BEAM, 0, VC_NONE),
	P(620, 760, 850, 1250, 300, 700, VM_STEEL, 20, VK_STEERING, 0, VC_NONE),
	// under the hood: the engine (a block of iron 120 mm along its crank), its gearbox, the battery, the radiator
	// across the front, the strut towers, the bumper and its beam, the headlights
	PN(1450, 1900, 350, 850, 450, 1300, VM_IRON, 600, 6, VK_ENGINE, 0, VC_NONE),
	PN(1350, 1750, 300, 700, 1300, 1650, VM_ALU, 400, 4, VK_GEARBOX, 0, VC_NONE),
	PN(1900, 2150, 600, 850, 180, 450, VM_LEAD, 200, 10, VK_BATTERY, 0, VC_NONE),
	PN(2030, 2120, 330, 780, 250, 1550, VM_ALU, 150, 10, VK_RADIATOR, 0, VC_RADIATOR),
	P(2030, 2120, 330, 780, 260, 1540, VM_WATER, 200, VK_RADIATOR, 0, VC_RADIATOR),
	PN(1100, 1650, 200, 330, 300, 1500, VM_STEEL, 60, 3, VK_SUBFRAME, 0, VC_NONE),
	PN(1250, 1350, 400, 470, 300, 1500, VM_STEEL, 40, 2, VK_SUBFRAME, 0, VC_NONE),
	P(1250, 1450, 650, 900, 120, 300, VM_STEEL, 30, VK_STRUT, VP_BOTH, VC_NONE),
	P(2050, 2300, 200, 600, 0, 250, VM_PLASTIC, 30, VK_BUMPER, VP_BOTH, VC_NONE),
	PN(2100, 2200, 350, 500, 100, 1700, VM_STEEL, 40, 2, VK_BUMPER_BEAM, 0, VC_NONE),
	P(2050, 2280, 680, 860, 0, 300, VM_PLASTIC, 60, VK_HEADLIGHT, VP_BOTH, VC_LIGHT_RF),
	// behind: the bumper, its beam, the taillights, the spare wheel, the fuel tank under the back seat, the rear
	// subframe, the exhaust
	P(-2300, -2050, 200, 650, 0, 250, VM_PLASTIC, 30, VK_BUMPER, VP_BOTH, VC_NONE),
	PN(-2200, -2100, 380, 520, 100, 1700, VM_STEEL, 40, 2, VK_BUMPER_BEAM, 0, VC_NONE),
	P(-2300, -2100, 780, 960, 0, 250, VM_PLASTIC, 40, VK_TAILLIGHT, VP_BOTH, VC_LIGHT_RR),
	P(-2050, -1500, 200, 420, 500, 1300, VM_RUBBER, 200, VK_SPARE, 0, VC_NONE),
	PN(-2050, -1500, 200, 420, 600, 1200, VM_STEEL, 30, 2, VK_SPARE, 0, VC_NONE),
	P(-1250, -450, 160, 360, 350, 360, VM_STEEL, 8, VK_FUEL, 0, VC_FUEL),
	P(-1250, -450, 160, 360, 360, 1440, VM_FUEL, 0, VK_FUEL, 0, VC_FUEL),
	P(-1250, -450, 160, 360, 1440, 1450, VM_STEEL, 8, VK_FUEL, 0, VC_FUEL),
	PN(-1650, -1050, 250, 450, 300, 1500, VM_STEEL, 60, 3, VK_SUBFRAME, 0, VC_NONE),
	PN(-2100, -1500, 160, 320, 1000, 1450, VM_STEEL, 30, 2, VK_EXHAUST, 0, VC_NONE),
	P(850, 1000, 1000, 1120, -160, 0, VM_PLASTIC, 30, VK_MIRROR, VP_BOTH, VC_NONE),
	// the wheels: the tire's sidewall, the wheel's spokes, the brake disc, the hub, the tire's inner sidewall
	WHEEL(1350, VC_TIRE_RF),
	WHEEL(-1350, VC_TIRE_RR),
};

// From the front, across (+ to the viewer's right: the car's left), d back from the front bumper. The car's left of
// a pair (VP_PAIR) is the one given, its right the mirror
#define FWHEEL(dc, comp) \
	P(670, 900, 0, 650, (dc) - 325, (dc) - 305, VM_RUBBER, 160, VK_TREAD, VP_PAIR, comp), \
	P(670, 900, 110, 540, (dc) - 215, (dc) - 205, VM_ALU, 60, VK_RIM, VP_PAIR, VC_NONE), \
	P(700, 728, 165, 485, (dc) - 160, (dc) + 160, VM_IRON, 0, VK_BRAKE, VP_PAIR, VC_NONE), \
	P(728, 800, 255, 395, (dc) - 70, (dc) + 70, VM_STEEL, 300, VK_HUB, VP_PAIR, VC_NONE), \
	P(670, 900, 110, 540, (dc) + 205, (dc) + 215, VM_ALU, 60, VK_RIM, VP_PAIR, VC_NONE), \
	P(670, 900, 0, 650, (dc) + 305, (dc) + 325, VM_RUBBER, 160, VK_TREAD, VP_PAIR, comp)

static const veh_part_t front[] = {
	// the nose: bumper, plate, grille, the bumper beam, the headlights, the A/C condenser and the radiator, the fan
	P(-900, 900, 180, 560, 0, 15, VM_PLASTIC, 30, VK_BUMPER, 0, VC_NONE),
	P(-260, 260, 330, 440, -10, 0, VM_ALU, 10, VK_PLATE, 0, VC_NONE),
	P(-450, 450, 450, 720, 0, 40, VM_PLASTIC, 30, VK_GRILLE, 0, VC_NONE),
	PN(-750, 750, 350, 500, 80, 180, VM_STEEL, 40, 2, VK_BUMPER_BEAM, 0, VC_NONE),
	P(540, 880, 620, 820, 0, 250, VM_PLASTIC, 60, VK_HEADLIGHT, VP_PAIR, VC_LIGHT_LF),
	PN(-650, 650, 300, 760, 200, 225, VM_ALU, 15, 3, VK_CONDENSER, 0, VC_RADIATOR),
	PN(-650, 650, 300, 760, 235, 290, VM_ALU, 20, 4, VK_RADIATOR, 0, VC_RADIATOR),
	P(-650, 650, 300, 760, 240, 285, VM_WATER, 300, VK_RADIATOR, 0, VC_RADIATOR),
	P(-480, 480, 330, 740, 295, 370, VM_PLASTIC, 30, VK_FAN, 0, VC_NONE),
	// the engine bay: the alternator, the block (150 mm of iron front to back), the gearbox, the battery, the strut
	// towers, the firewall
	PN(280, 460, 620, 780, 380, 460, VM_IRON, 300, 2, VK_ALTERNATOR, 0, VC_NONE),
	PN(-380, 280, 350, 860, 450, 900, VM_IRON, 1000, 8, VK_ENGINE, 0, VC_NONE),
	PN(280, 720, 300, 700, 470, 900, VM_ALU, 600, 4, VK_GEARBOX, 0, VC_NONE),
	PN(-700, -420, 600, 850, 300, 520, VM_LEAD, 200, 10, VK_BATTERY, 0, VC_NONE),
	PN(-650, 650, 220, 380, 600, 1100, VM_STEEL, 60, 3, VK_SUBFRAME, 0, VC_NONE),
	P(600, 760, 650, 900, 750, 950, VM_STEEL, 30, VK_STRUT, VP_PAIR, VC_NONE),
	P(-800, 800, 300, 1000, 1150, 1162, VM_STEEL, 12, VK_FIREWALL, 0, VC_NONE),
	// the windshield (6 mm laminated, raked 58 degrees: 11 mm in the way) and its pillars, the dashboard and its
	// beam, the steering wheel and column on the right (the viewer's left)
	PR(-740, 740, 1000, 1400, 1180, 1200, 0, 0, 16, VM_GLASS_LAM, 113, 1, VK_WINDSHIELD, 0, VC_WINDSHIELD),
	PR(740, 820, 1000, 1400, 1180, 1260, -15, -15, 16, VM_HSS, 80, 3, VK_PILLAR, VP_PAIR, VC_NONE),
	P(-800, 800, 700, 1000, 1170, 1500, VM_PLASTIC, 600, VK_DASH, 0, VC_NONE),
	PN(-800, 800, 800, 880, 1250, 1330, VM_STEEL, 30, 2, VK_BEAM, 0, VC_NONE),
	P(-650, -250, 850, 1230, 1480, 1560, VM_STEEL, 20, VK_STEERING, 0, VC_NONE),
	PN(-500, -400, 850, 1000, 1300, 1480, VM_STEEL, 40, 2, VK_STEERING, 0, VC_NONE),
	// the cabin: the front seats (cushion, frame, back leaning back, headrest), the console, the back seat, the
	// bulkhead behind it, the parcel shelf, the rear window (tempered, raked the other way)
	P(120, 700, 300, 560, 1700, 2250, VM_FOAM, 0, VK_SEAT, VP_PAIR, VC_NONE),
	P(120, 700, 300, 400, 1710, 2240, VM_STEEL, 15, VK_SEAT_FRAME, VP_PAIR, VC_NONE),
	PR(120, 700, 560, 1150, 2200, 2360, 0, 0, 3, VM_FOAM, 0, 1, VK_SEAT, VP_PAIR, VC_NONE),
	PR(120, 700, 560, 1150, 2300, 2340, 0, 0, 3, VM_STEEL, 15, 1, VK_SEAT_FRAME, VP_PAIR, VC_NONE),
	P(270, 550, 1170, 1350, 2400, 2500, VM_FOAM, 0, VK_HEADREST, VP_PAIR, VC_NONE),
	P(-120, 120, 300, 700, 1500, 2400, VM_PLASTIC, 60, VK_CONSOLE, 0, VC_NONE),
	P(-750, 750, 370, 560, 2700, 3250, VM_FOAM, 0, VK_SEAT, 0, VC_NONE),
	P(-750, 750, 370, 430, 2710, 3240, VM_STEEL, 15, VK_SEAT_FRAME, 0, VC_NONE),
	PR(-750, 750, 560, 1100, 3200, 3380, 0, 0, 3, VM_FOAM, 0, 1, VK_SEAT, 0, VC_NONE),
	P(250, 550, 1110, 1290, 3330, 3430, VM_FOAM, 0, VK_HEADREST, VP_PAIR, VC_NONE),
	P(-750, 750, 560, 1080, 3390, 3400, VM_STEEL, 10, VK_PANEL, 0, VC_NONE),
	P(-750, 750, 1080, 1120, 3300, 3800, VM_PLASTIC, 100, VK_PARCEL, 0, VC_NONE),
	PR(-700, 700, 1050, 1400, 3850, 3858, 0, 0, -15, VM_GLASS_TMP, 70, 1, VK_REAR_WINDOW, 0, VC_REAR_WINDOW),
	// under it: the fuel tank (its walls and the fuel), the rear subframe, the exhaust, the spare wheel
	P(-600, 600, 160, 360, 2650, 2660, VM_STEEL, 8, VK_FUEL, 0, VC_FUEL),
	P(-600, 600, 160, 360, 2660, 3240, VM_FUEL, 0, VK_FUEL, 0, VC_FUEL),
	P(-600, 600, 160, 360, 3240, 3250, VM_STEEL, 8, VK_FUEL, 0, VC_FUEL),
	PN(-700, 700, 250, 450, 3300, 3500, VM_STEEL, 60, 3, VK_SUBFRAME, 0, VC_NONE),
	PN(250, 650, 160, 320, 3400, 4500, VM_STEEL, 30, 2, VK_EXHAUST, 0, VC_NONE),
	P(-450, 450, 200, 400, 3900, 4400, VM_RUBBER, 200, VK_SPARE, 0, VC_NONE),
	PN(-450, 450, 200, 400, 4000, 4300, VM_STEEL, 30, 2, VK_SPARE, 0, VC_NONE),
	// the tail: the trunk's rear panel, the bumper beam, the bumper, the taillights
	P(-850, 850, 560, 1000, 4450, 4462, VM_STEEL, 12, VK_TRUNK, 0, VC_NONE),
	PN(-750, 750, 380, 520, 4420, 4520, VM_STEEL, 40, 2, VK_BUMPER_BEAM, 0, VC_NONE),
	P(-900, 900, 200, 560, 4585, 4600, VM_PLASTIC, 30, VK_BUMPER, 0, VC_NONE),
	P(560, 880, 760, 950, 4350, 4600, VM_PLASTIC, 40, VK_TAILLIGHT, VP_PAIR, VC_LIGHT_LR),
	// the wheels end on: the tread, the wheel's barrel, the brake disc edge on, the hub, the barrel, the tread
	FWHEEL(950, VC_TIRE_LF),
	FWHEEL(3650, VC_TIRE_LR),
};

static const veh_view_t views[VV_COUNT] = {
	[VV_SIDE] = { side, (uint8_t)(sizeof side / sizeof side[0]), 1800, false },
	[VV_FRONT] = { front, (uint8_t)(sizeof front / sizeof front[0]), 4600, false },
	[VV_REAR] = { front, (uint8_t)(sizeof front / sizeof front[0]), 4600, true },
};

const veh_view_t *veh_view(uint8_t view)
{
	return &views[view < VV_COUNT ? view : VV_SIDE];
}

// The other side's: a window's near-far, a wheel's or a light's right-left
static uint8_t comp_other(uint8_t c)
{
	switch (c) {
	case VC_WIN_NF: return VC_WIN_FF;
	case VC_WIN_NR: return VC_WIN_FR;
	case VC_TIRE_LF: return VC_TIRE_RF;
	case VC_TIRE_RF: return VC_TIRE_LF;
	case VC_TIRE_LR: return VC_TIRE_RR;
	case VC_TIRE_RR: return VC_TIRE_LR;
	case VC_LIGHT_LF: return VC_LIGHT_RF;
	case VC_LIGHT_RF: return VC_LIGHT_LF;
	case VC_LIGHT_LR: return VC_LIGHT_RR;
	case VC_LIGHT_RR: return VC_LIGHT_LR;
	default: return c;
	}
}

void veh_part(uint8_t view, uint8_t i, bool far, veh_part_t *out)
{
	const veh_view_t *vv = veh_view(view);
	*out = vv->p[i < vv->n ? i : 0];
	if (far && (out->flags & VP_BOTH)) {
		int16_t d0 = out->d0;
		out->d0 = (int16_t)(vv->depth - out->d1);
		out->d1 = (int16_t)(vv->depth - d0);
		out->comp = comp_other(out->comp);
	}
	if (far && (out->flags & VP_PAIR)) {
		int16_t x0 = out->x0;
		int8_t s0 = out->s0;
		out->x0 = (int16_t)-out->x1;
		out->x1 = (int16_t)-x0;
		out->s0 = (int8_t)-out->s1;
		out->s1 = (int8_t)-s0;
		out->comp = comp_other(out->comp);
	}
	if (vv->mirror) {
		// from behind: the front view turned round, the car's left now on the viewer's left
		int16_t x0 = out->x0, d0 = out->d0;
		int8_t s0 = out->s0;
		out->x0 = (int16_t)-out->x1;
		out->x1 = (int16_t)-x0;
		out->s0 = (int8_t)-out->s1;
		out->s1 = (int8_t)-s0;
		out->d0 = (int16_t)(vv->depth - out->d1);
		out->d1 = (int16_t)(vv->depth - d0);
		out->rake = (int8_t)-out->rake;
	}
}

int32_t veh_part_d0(const veh_part_t *p, int32_t y)
{
	return p->d0 + (y - p->y0) * p->rake / 10;
}

bool veh_part_at(const veh_part_t *p, int32_t x, int32_t y)
{
	if (y < p->y0 || y > p->y1)
		return false;
	int32_t up = y - p->y0;
	int32_t x0 = p->x0 + up * p->s0 / 100, x1 = p->x1 + up * p->s1 / 100;
	if (x < x0 || x > x1)
		return false;
	if (p->flags & VP_ARCH) {
		// the wheels' arches: 370 mm round each axle
		for (int k = -1; k <= 1; k += 2) {
			int32_t dx = x - k * 1350, dy = y - 325;
			if (dx * dx + dy * dy < 370 * 370)
				return false;
		}
	}
	if (p->flags & (VP_ROUND | VP_SPOKES)) {
		int32_t cx = (x0 + x1) / 2, cy = (p->y0 + p->y1) / 2, rx = (x1 - x0) / 2, ry = (p->y1 - p->y0) / 2;
		int64_t dx = x - cx, dy = y - cy;
		int64_t q = dx * dx * ry * ry + dy * dy * rx * rx, r2 = (int64_t)rx * rx * ry * ry;
		if (q > r2)
			return false;
		if (p->hole_pc && q * 10000 < r2 * p->hole_pc * p->hole_pc)
			return false;
		if (p->flags & VP_SPOKES) {
			// five spokes 55 mm wide, one straight up, and the middle
			if (dx * dx + dy * dy < 60 * 60)
				return true;
			for (int k = 0; k < 5; k++) {
				int32_t a = 90 + 72 * k, c = nav_cos_q14(a), s = nav_sin_q14(a);
				int64_t along = dx * c + dy * s, off = dx * s - dy * c;
				if (along > 0 && off < 27 * 16384 && off > -27 * 16384)
					return true;
			}
			return false;
		}
	}
	return true;
}

// The parts a shot may meet, nearest first (the far side's and the pairs' mirrors made): one buffer, the UI's task
// alone shoots
#define CAND_MAX	120
static struct {
	int16_t d;
	uint8_t i;
	uint8_t far;
} cand[CAND_MAX];

static uint32_t isqrt_u64(uint64_t v)
{
	return nav_isqrt64(v);
}

void veh_shoot(uint8_t view, int32_t x, int32_t y, const veh_bullet_t *b, veh_shot_t *out)
{
	const veh_view_t *vv = veh_view(view);
	unsigned nc = 0;
	for (uint8_t i = 0; i < vv->n; i++)
		for (uint8_t far = 0; far < 2; far++) {
			veh_part_t p;
			if (far && !(vv->p[i].flags & (VP_BOTH | VP_PAIR)))
				continue;
			veh_part(view, i, far != 0, &p);
			if (nc == CAND_MAX)
				break;
			// sorted by where it lies at the shot's height
			int16_t d = (int16_t)veh_part_d0(&p, y);
			unsigned k = nc++;
			while (k > 0 && cand[k - 1].d > d) {
				cand[k] = cand[k - 1];
				k--;
			}
			cand[k].d = d;
			cand[k].i = i;
			cand[k].far = far;
		}
	out->n = 0;
	out->exit = false;
	out->turn_cdeg = 0;
	out->kept = 100;
	out->exit_fps = 0;
	// the bullet: its weight, speed, energy (mJ), what it has left for soft parts (mm of gelatin), how it spreads
	int64_t m = b->m_mg, v = b->v_mms;
	int64_t e = m * v * v / 2000000000;
	int64_t gel = b->gel_mm;
	uint32_t soft10 = b->soft10;
	bool hard_met = false, stopped = false;
	uint8_t kind = b->kind;
	// its line: straight on at y until glass turns it at depth dg (then yg there), turn 0.01 degree (+ down)
	int32_t dg = 0, yg = y, turn = 0;
	int32_t stop_d = vv->depth;
#define Y_AT(dd) (turn == 0 ? yg : yg - ((dd) - dg) * nav_sin_q14(turn / 100) / \
		(nav_cos_q14(turn / 100) > 1000 ? nav_cos_q14(turn / 100) : 1000))
	for (unsigned k = 0; k < nc && !stopped; k++) {
		veh_part_t p;
		veh_part(view, cand[k].i, cand[k].far != 0, &p);
		int32_t yc = Y_AT(cand[k].d);
		int32_t d_in = veh_part_d0(&p, yc), d_out = d_in + (p.d1 - p.d0);
		if (!veh_part_at(&p, x, yc))
			continue;
		veh_hit_t *h = out->n < VEH_HITS ? &out->hit[out->n++] : NULL;
		if (h) {
			h->part = cand[k].i;
			h->how = (uint8_t)(cand[k].far ? VH_FAR : 0);
			h->d_in = (int16_t)d_in;
			h->d_out = (int16_t)d_out;
			h->y_in = (int16_t)yc;
			h->fps = 0;
		}
		int64_t t10 = p.thick ? p.thick : (int64_t)(p.d1 - p.d0) * 10;	// 0.1 mm of it in the way
		if (mats[p.mat].hard) {
			// the energy it spends, mJ: the material's figure for a 9 mm bullet, as wide as this one, more for one
			// that spreads on it
			// a thin sheet goes cheaply, a thick plate dearly: each wall costs as its thickness and as much again for
			// every 3 mm of it (glass: every 30 mm)
			int64_t plates = p.plates ? p.plates : 1, tw = t10 / plates;
			int64_t grow = 10 + tw * 10 / (p.mat == VM_GLASS_LAM || p.mat == VM_GLASS_TMP ? 300 : 30);
			int64_t cost = (int64_t)mats[p.mat].k * t10 * 10 * grow * b->dia10 / 90 * soft10 / 10;
			if (cost >= e) {
				stop_d = d_in + (int32_t)((int64_t)(d_out - d_in) * e / (cost > 0 ? cost : 1));
				stopped = true;
				if (h)
					h->how |= VH_STOPPED;
				if (p.mat == VM_IRON && (kind == VB_FRAGILE || kind == VB_LEAD) && h)
					h->how |= VH_SPLIT;	// it splashes on the iron
				break;
			}
			int64_t e2 = e - cost;
			// what's left of its speed and so of its depth in soft things
			int64_t v2 = (int64_t)isqrt_u64((uint64_t)(e2 * 2000000000 / (m > 0 ? m : 1)));
			gel = v > 0 ? gel * v2 / v : 0;
			v = v2;
			e = e2;
			if (!hard_met) {
				hard_met = true;
				// a varmint bullet (thin jacket, polymer tip) comes apart on the first hard thing
				if (kind == VB_FRAGILE) {
					m = m * 40 / 100;
					e = e * 40 / 100;
					gel /= 6;
					out->kept = (uint8_t)(out->kept * 40 / 100);
					kind = VB_LEAD;
					if (h)
						h->how |= VH_SPLIT;
				}
				// the first hard thing: a hollow point plugs and won't open now (deeper in soft things), a soft
				// point flattens (spreads more on the next), a segmented one breaks in three (the biggest piece
				// goes on)
				if (kind == VB_HOLLOW || kind == VB_EXPANDING)
					gel = gel * 13 / 10;
				if (kind == VB_EXPANDING || kind == VB_HOLLOW || kind == VB_LEAD)
					soft10 += 3;
				if (kind == VB_SEGMENTED) {
					m /= 3;
					e /= 3;
					gel /= 3;
					out->kept = (uint8_t)(out->kept / 3);
					if (h)
						h->how |= VH_SPLIT;
				}
			}
			if (p.mat == VM_GLASS_LAM) {
				// a windshield turns it toward the glass's face: down from outside (the top raked away), up from
				// inside; the slower the more (2 to 8 degrees at pistol speed, about 3 at a rifle's); it strips a
				// cup-and-core jacket and breaks up a light fast one
				int64_t fps = v * 10 / 3048;
				int32_t dturn = 100 + (int32_t)(400LL * 1100 * 1100 / (fps * fps > 1 ? fps * fps : 1));
				if (dturn > 800)
					dturn = 800;
				yg = Y_AT(d_in);
				dg = d_in;
				turn += p.rake >= 0 ? dturn : -dturn;
				if (h)
					h->how |= VH_DEFLECT;
				uint8_t keep = 100;
				if (kind == VB_FRAGILE || (kind == VB_JACKETED && b->dia10 <= 57 && fps > 2700))
					keep = 40;	// a fast light bullet (a 5.56 mm's) all but comes apart
				else if (kind == VB_JACKETED || kind == VB_EXPANDING || kind == VB_HOLLOW)
					keep = 70;
				if (keep < 100) {
					m = m * keep / 100;
					e = e * keep / 100;
					gel = gel * keep / (keep < 60 ? 300 : 100);	// fragments go a third as deep
					out->kept = (uint8_t)(out->kept * keep / 100);
					if (h)
						h->how |= keep < 60 ? VH_SPLIT : VH_STRIPPED;
				}
			}
			if (p.mat == VM_GLASS_TMP && h)
				h->how |= VH_SHATTER;
		} else {
			// soft: the gelatin it's worth
			int64_t cost = (int64_t)mats[p.mat].k * t10 / 1000;	// mm of gelatin
			if (cost >= gel) {
				stop_d = d_in + (int32_t)((int64_t)(d_out - d_in) * gel / (cost > 0 ? cost : 1));
				stopped = true;
				if (h)
					h->how |= VH_STOPPED;
				break;
			}
			int64_t g2 = gel - cost;
			v = gel > 0 ? v * g2 / gel : 0;
			e = m * v * v / 2000000000;
			gel = g2;
		}
		if (h) {
			h->how |= VH_THROUGH;
			h->fps = (uint16_t)(v * 10 / 3048);
		}
	}
	out->turn_cdeg = (int16_t)turn;
	if (!stopped) {
		out->exit = true;
		out->exit_fps = (uint16_t)(v * 10 / 3048);
		stop_d = vv->depth;
	}
	out->stop_d = (int16_t)stop_d;
	out->stop_y = (int16_t)Y_AT(stop_d);
#undef Y_AT
}

uint16_t veh_flat_s(uint8_t kind, uint16_t dia10, uint16_t fps)
{
	// a 9 mm through the sidewall about 105 s to empty, through the tread about 3 s (it tears); the hole's area
	uint32_t d = dia10 > 20 ? dia10 : 20;
	uint32_t t = (kind == VK_TREAD ? 3u : 105u) * 90u * 90u / (d * d);
	if (fps > 2000)
		t /= 2;		// a rifle bullet tumbles out through a bigger hole
	return (uint16_t)(t < 2 ? 2 : t > 1200 ? 1200 : t);
}
