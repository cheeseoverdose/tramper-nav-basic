// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// A shot through a car: its parts along the bullet's path, what each takes from the bullet, what glass does to it.
// The figures are the shooting press's and the testers' (docs/spec/ballistics.md 8.2): car doors and tempered side
// glass let most bullets through, a windshield turns them down and strips jackets, the engine block stops small arms
#include "ballistics/vehicle.h"
#include "navigate/nav_geo.h"

#include <stddef.h>
#include "config.h"
#if CONFIG_BALLISTICS_SIM

// What a millimeter of each takes: hard ones the energy a 9 mm bullet spends going through it (J), soft ones the
// gelatin it's worth (mm x 100). Mild steel 60 J a mm (two 0.8 mm door skins about a quarter of a 9 mm's energy,
// a .22 LR's left with a little), high-strength steel and cast iron more, aluminum half, laminated glass 15 (a 9 mm
// keeps about three quarters of its depth after a windshield, as the FBI's auto glass test finds)
// Someone aboard (VM_HIDE) is the reptilian's scaled hide over its flesh, as the terminal model has it: getting in
// takes 70 mm of gelatin's worth, each millimeter of it 1.18 mm (tissue a little tougher than gelatin)
static const struct {
	uint8_t hard;
	uint8_t k;
	uint8_t in;	// soft: the gelatin it takes to get into it, mm
} mats[VM_COUNT] = {
	[VM_STEEL] = { 1, 60, 0 }, [VM_HSS] = { 1, 100, 0 }, [VM_IRON] = { 1, 75, 0 }, [VM_ALU] = { 1, 30, 0 },
	[VM_GLASS_LAM] = { 1, 15, 0 }, [VM_GLASS_TMP] = { 1, 10, 0 }, [VM_LEAD] = { 1, 25, 0 },
	[VM_PLASTIC] = { 0, 200, 0 }, [VM_FOAM] = { 0, 8, 0 }, [VM_RUBBER] = { 0, 130, 0 }, [VM_FUEL] = { 0, 75, 0 },
	[VM_WATER] = { 0, 100, 0 }, [VM_OIL] = { 0, 85, 0 }, [VM_HIDE] = { 0, 118, 70 },
};

// A generic sedan, 4.6 m long, 1.8 m wide, 1.45 m tall, its wheels 2.7 m apart (650 mm tires on 17 in wheels), its
// steering wheel on the right (New Zealand). From the side the car's right: its front to the right, d across from
// this side (the far side's parts the mirror, VP_BOTH)
#define P(x0, x1, y0, y1, d0, d1, mat, th, kind, fl, comp) \
	{ x0, x1, y0, y1, d0, d1, 0, 0, 0, 0, mat, kind, fl, comp, th, 1, 0 }
#define PN(x0, x1, y0, y1, d0, d1, mat, th, n, kind, fl, comp) \
	{ x0, x1, y0, y1, d0, d1, 0, 0, 0, 0, mat, kind, fl, comp, th, n, 0 }
#define PL(x0, x1, y0, y1, d0, d1, s0, s1, mat, th, n, kind, fl, comp) \
	{ x0, x1, y0, y1, d0, d1, s0, s1, 0, 0, mat, kind, fl, comp, th, n, 0 }
#define PR(x0, x1, y0, y1, d0, d1, s0, s1, rake, mat, th, n, kind, fl, comp) \
	{ x0, x1, y0, y1, d0, d1, s0, s1, rake, 0, mat, kind, fl, comp, th, n, 0 }
#define RING(x0, x1, y0, y1, d0, d1, hole, mat, th, kind, fl, comp) \
	{ x0, x1, y0, y1, d0, d1, 0, 0, 0, hole, mat, kind, fl, comp, th, 1, 0 }
// drawn only: the shell's horizontal parts (no shot runs along a sheet)
#define D(x0, x1, y0, y1, d0, d1, mat, kind, fl) \
	{ x0, x1, y0, y1, d0, d1, 0, 0, 0, 0, mat, kind, (fl) | VP_DECOR, VC_NONE, 0, 1, 0 }
#define DR(x0, x1, y0, y1, d0, d1, rake, mat, kind, fl) \
	{ x0, x1, y0, y1, d0, d1, 0, 0, rake, 0, mat, kind, (fl) | VP_DECOR, VC_NONE, 0, 1, 0 }
// a wheel from the side: the tire's outer sidewall, the five spokes, the brake disc (vented: two faces), its caliper
// behind it, the hub, the knuckle round the bearing, the tire's inner sidewall; drawn, the tread and the rim's barrel
// round them
#define WHEEL(cx, comp) \
	RING((cx) - 325, (cx) + 325, 0, 650, 0, 10, 66, VM_RUBBER, 100, VK_TIRE, VP_ROUND | VP_BOTH, comp), \
	RING((cx) - 325, (cx) + 325, 0, 650, 0, 225, 94, VM_RUBBER, 0, VK_TREAD, VP_ROUND | VP_BOTH | VP_DECOR, VC_NONE), \
	RING((cx) - 215, (cx) + 215, 110, 540, 20, 215, 95, VM_ALU, 0, VK_RIM, VP_ROUND | VP_BOTH | VP_DECOR, VC_NONE), \
	P((cx) - 215, (cx) + 215, 110, 540, 20, 60, VM_ALU, 80, VK_RIM, VP_ROUND | VP_SPOKES | VP_BOTH, VC_NONE), \
	PN((cx) - 160, (cx) + 160, 165, 485, 90, 118, VM_IRON, 200, 2, VK_BRAKE, VP_ROUND | VP_BOTH, VC_NONE), \
	P((cx) - 215, (cx) - 115, 260, 390, 75, 135, VM_IRON, 350, VK_CALIPER, VP_BOTH, VC_NONE), \
	P((cx) - 70, (cx) + 70, 255, 395, 118, 220, VM_STEEL, 300, VK_HUB, VP_ROUND | VP_BOTH, VC_NONE), \
	P((cx) - 85, (cx) + 85, 190, 460, 220, 285, VM_IRON, 250, VK_KNUCKLE, VP_BOTH, VC_NONE), \
	RING((cx) - 325, (cx) + 325, 0, 650, 215, 225, 66, VM_RUBBER, 100, VK_TIRE, VP_ROUND | VP_BOTH, comp)

static const veh_part_t side[] = {
	// the shell, drawn: the hood, the roof, the floor and the trunk's, the trunk lid, the parcel shelf
	D(1000, 2250, 900, 910, 60, 1740, VM_STEEL, VK_HOOD, 0),
	D(-1300, 1000, 1435, 1450, 60, 1740, VM_STEEL, VK_ROOF, 0),
	D(-1650, 1100, 200, 210, 150, 1650, VM_STEEL, VK_FLOOR, 0),
	D(-2250, -1650, 300, 310, 150, 1650, VM_STEEL, VK_FLOOR, 0),
	D(-2250, -1650, 935, 945, 60, 1740, VM_STEEL, VK_TRUNK, 0),
	D(-1650, -1250, 1050, 1070, 100, 1700, VM_PLASTIC, VK_PARCEL, 0),
	// the fenders and quarter panels; the doors: the skin, the side-impact beam (a tube), the window's lower half down
	// in the door, its winder's rail and motor, the speaker, the inner panel, the trim and its armrest
	P(950, 2250, 300, 900, 0, 10, VM_STEEL, 8, VK_PANEL, VP_ARCH | VP_BOTH, VC_NONE),
	P(-2250, -1050, 300, 1000, 0, 10, VM_STEEL, 8, VK_PANEL, VP_ARCH | VP_BOTH, VC_NONE),
	// the wheelhouses' inner walls (a shot in over a tire goes through one into the engine bay or the trunk)
	P(1000, 1700, 330, 880, 290, 298, VM_STEEL, 8, VK_LINER, VP_BOTH, VC_NONE),
	P(-1700, -1000, 330, 880, 290, 298, VM_STEEL, 8, VK_LINER, VP_BOTH, VC_NONE),
	P(-150, 950, 300, 1000, 0, 10, VM_STEEL, 8, VK_DOOR, VP_BOTH, VC_NONE),
	P(-1050, -250, 300, 1000, 0, 10, VM_STEEL, 8, VK_DOOR, VP_ARCH | VP_BOTH, VC_NONE),
	PN(-100, 900, 470, 530, 40, 80, VM_HSS, 40, 2, VK_BEAM, VP_BOTH, VC_NONE),
	PN(-1000, -300, 470, 530, 40, 80, VM_HSS, 40, 2, VK_BEAM, VP_BOTH, VC_NONE),
	P(-150, 950, 860, 1000, 48, 52, VM_GLASS_TMP, 40, VK_WINDOW, VP_BOTH, VC_WIN_NF),
	P(-1050, -250, 860, 1000, 48, 52, VM_GLASS_TMP, 40, VK_WINDOW, VP_BOTH, VC_WIN_NR),
	PN(350, 450, 600, 980, 55, 95, VM_STEEL, 40, 2, VK_REGULATOR, VP_BOTH, VC_NONE),
	PN(180, 330, 640, 780, 50, 100, VM_STEEL, 40, 2, VK_REGULATOR, VP_BOTH, VC_NONE),
	PN(-700, -600, 600, 980, 55, 95, VM_STEEL, 40, 2, VK_REGULATOR, VP_BOTH, VC_NONE),
	P(650, 820, 340, 460, 45, 100, VM_STEEL, 120, VK_SPEAKER, VP_BOTH, VC_NONE),
	PN(-140, -60, 600, 760, 20, 90, VM_STEEL, 40, 2, VK_LOCK, VP_BOTH, VC_NONE),
	PN(-1040, -960, 600, 760, 20, 90, VM_STEEL, 40, 2, VK_LOCK, VP_BOTH, VC_NONE),
	P(-150, 950, 300, 1000, 100, 110, VM_STEEL, 7, VK_DOOR_INNER, VP_BOTH, VC_NONE),
	P(-1050, -250, 300, 1000, 100, 110, VM_STEEL, 7, VK_DOOR_INNER, VP_BOTH, VC_NONE),
	P(-150, 950, 330, 1000, 112, 140, VM_PLASTIC, 30, VK_TRIM, VP_BOTH, VC_NONE),
	P(-1050, -250, 330, 1000, 112, 140, VM_PLASTIC, 30, VK_TRIM, VP_BOTH, VC_NONE),
	P(-100, 700, 600, 680, 140, 210, VM_PLASTIC, 60, VK_TRIM, VP_BOTH, VC_NONE),
	// the pillars, the sill and the roof rail: boxes of high-strength steel; the windows, up
	PN(-250, -150, 300, 1420, 0, 120, VM_HSS, 60, 3, VK_PILLAR, VP_BOTH, VC_NONE),
	PN(-240, -160, 320, 460, 30, 110, VM_STEEL, 60, 2, VK_RETRACTOR, VP_BOTH, VC_NONE),
	PL(880, 980, 1000, 1420, 0, 120, -119, -119, VM_HSS, 60, 3, VK_PILLAR, VP_BOTH, VC_NONE),
	PL(-1250, -1050, 1000, 1420, 0, 120, 60, 60, VM_HSS, 60, 3, VK_PILLAR, VP_BOTH, VC_NONE),
	PN(-1050, 950, 160, 300, 0, 150, VM_HSS, 40, 2, VK_SILL, VP_BOTH, VC_NONE),
	PN(-950, 450, 1380, 1450, 0, 80, VM_HSS, 40, 2, VK_ROOF_RAIL, VP_BOTH, VC_NONE),
	PL(-150, 880, 1000, 1400, 30, 34, 0, -119, VM_GLASS_TMP, 40, 1, VK_WINDOW, VP_BOTH, VC_WIN_NF),
	PL(-1050, -250, 1000, 1380, 30, 34, 60, 0, VM_GLASS_TMP, 40, 1, VK_WINDOW, VP_BOTH, VC_WIN_NR),
	// the cabin: the front seats on their rails (the pan and frame, the cushion, the back and its frame leaning back,
	// the headrest), the back seat, the console on the tunnel and the exhaust pipe in it, the dashboard, its beam, the
	// heater box behind it, the steering wheel on this side
	PN(0, 650, 220, 250, 270, 300, VM_STEEL, 40, 2, VK_SEAT_FRAME, VP_BOTH, VC_NONE),
	PN(0, 650, 220, 250, 750, 780, VM_STEEL, 40, 2, VK_SEAT_FRAME, VP_BOTH, VC_NONE),
	P(0, 650, 300, 340, 260, 790, VM_STEEL, 15, VK_SEAT_FRAME, VP_BOTH, VC_NONE),
	P(0, 650, 340, 520, 250, 800, VM_FOAM, 0, VK_SEAT, VP_BOTH, VC_NONE),
	PL(-80, 120, 520, 1150, 250, 800, -25, -25, VM_FOAM, 0, 1, VK_SEAT, VP_BOTH, VC_NONE),
	PL(-80, 120, 520, 1150, 260, 790, -25, -25, VM_STEEL, 30, 2, VK_SEAT_FRAME, VP_BOTH, VC_NONE),
	P(-240, -60, 1170, 1350, 360, 690, VM_FOAM, 0, VK_HEADREST, VP_BOTH, VC_NONE),
	P(-1000, -350, 370, 560, 200, 1600, VM_FOAM, 0, VK_SEAT, 0, VC_NONE),
	PN(-1000, -350, 330, 370, 210, 1590, VM_STEEL, 30, 2, VK_SEAT_FRAME, 0, VC_NONE),
	PL(-1150, -950, 560, 1100, 200, 1600, -20, -20, VM_FOAM, 0, 1, VK_SEAT, 0, VC_NONE),
	P(-1220, -1080, 1110, 1290, 250, 650, VM_FOAM, 0, VK_HEADREST, VP_BOTH, VC_NONE),
	PN(-1000, 1100, 210, 380, 820, 980, VM_STEEL, 16, 2, VK_TUNNEL, 0, VC_NONE),
	PN(-1500, 1000, 240, 300, 870, 930, VM_STEEL, 30, 2, VK_EXHAUST, 0, VC_NONE),
	D(640, 700, 200, 260, 150, 1650, VM_STEEL, VK_FLOOR_BEAM, 0),
	D(-10, 50, 200, 260, 150, 1650, VM_STEEL, VK_FLOOR_BEAM, 0),
	P(-350, 800, 380, 650, 820, 980, VM_PLASTIC, 30, VK_CONSOLE, 0, VC_NONE),
	P(470, 485, 650, 820, 893, 907, VM_STEEL, 120, VK_SHIFTER, 0, VC_NONE),
	P(445, 510, 820, 870, 870, 930, VM_PLASTIC, 600, VK_SHIFTER, 0, VC_NONE),
	P(700, 1050, 700, 1050, 120, 1680, VM_PLASTIC, 600, VK_DASH, 0, VC_NONE),
	PN(850, 950, 780, 860, 120, 1680, VM_STEEL, 30, 2, VK_BEAM, 0, VC_NONE),
	PN(800, 1000, 400, 690, 650, 1150, VM_PLASTIC, 60, 2, VK_HVAC, 0, VC_NONE),
	PN(830, 900, 1050, 1120, 350, 650, VM_PLASTIC, 40, 2, VK_CLUSTER, 0, VC_NONE),
	PN(820, 870, 1000, 1150, 750, 1050, VM_GLASS_TMP, 30, 2, VK_SCREEN, 0, VC_NONE),
	P(750, 900, 900, 1000, 1150, 1450, VM_STEEL, 30, VK_AIRBAG, 0, VC_NONE),
	P(620, 760, 850, 1250, 300, 700, VM_STEEL, 20, VK_STEERING, 0, VC_NONE),
	P(660, 740, 1000, 1100, 420, 580, VM_STEEL, 30, VK_AIRBAG, 0, VC_NONE),
	PN(900, 1100, 250, 560, 380, 560, VM_STEEL, 40, 2, VK_PEDALS, 0, VC_NONE),
	// under the hood: an inline four across the bay (its crank across the car): the block (iron, 60 mm of walls
	// across its four bores), the head and cam cover, the oil pan and its oil, the exhaust manifold in front, the
	// intake behind; the gearbox on the left, the alternator, the battery, the fan, the radiator and its water, the
	// A/C condenser in front of it
	PN(1450, 1850, 330, 760, 520, 1000, VM_IRON, 600, 6, VK_ENGINE, 0, VC_NONE),
	PN(1470, 1830, 760, 870, 520, 1000, VM_ALU, 300, 3, VK_HEAD, 0, VC_NONE),
	P(1500, 1800, 870, 905, 540, 980, VM_PLASTIC, 30, VK_HEAD, 0, VC_NONE),
	PN(1480, 1820, 260, 330, 540, 980, VM_STEEL, 15, 2, VK_OIL_PAN, 0, VC_OIL),
	P(1490, 1810, 265, 300, 545, 975, VM_OIL, 0, VK_OIL_PAN, 0, VC_OIL),
	PN(1850, 1960, 450, 720, 560, 960, VM_IRON, 160, 2, VK_MANIFOLD, 0, VC_NONE),
	PN(1330, 1450, 600, 860, 540, 980, VM_PLASTIC, 80, 2, VK_INTAKE, 0, VC_NONE),
	PN(1400, 1800, 300, 700, 1000, 1450, VM_ALU, 400, 4, VK_GEARBOX, 0, VC_NONE),
	PN(1850, 1980, 700, 830, 440, 550, VM_IRON, 300, 2, VK_ALTERNATOR, 0, VC_NONE),
	PN(1850, 1920, 380, 520, 420, 520, VM_IRON, 300, 2, VK_COMPRESSOR, 0, VC_NONE),
	PN(1330, 1400, 350, 450, 1050, 1250, VM_IRON, 300, 2, VK_STARTER, 0, VC_NONE),
	PN(1600, 1700, 640, 720, 420, 520, VM_STEEL, 60, 2, VK_MOUNT, 0, VC_NONE),
	PN(1650, 1770, 820, 900, 180, 320, VM_PLASTIC, 40, 2, VK_RESERVOIR, 0, VC_RADIATOR),
	P(1660, 1760, 825, 870, 190, 310, VM_WATER, 0, VK_RESERVOIR, 0, VC_RADIATOR),
	PN(1850, 2150, 760, 900, 1150, 1420, VM_PLASTIC, 40, 2, VK_AIRBOX, 0, VC_NONE),
	PN(1150, 1320, 660, 880, 330, 560, VM_STEEL, 20, 2, VK_BOOSTER, 0, VC_NONE),
	PN(1320, 1420, 720, 820, 400, 500, VM_ALU, 200, 2, VK_MASTER, 0, VC_BRAKE_FLUID),
	PN(1000, 1250, 220, 320, 860, 940, VM_STEEL, 30, 2, VK_CATALYST, 0, VC_NONE),
	PN(1960, 2160, 600, 850, 160, 420, VM_LEAD, 200, 10, VK_BATTERY, 0, VC_NONE),
	P(1980, 2025, 340, 740, 450, 1350, VM_PLASTIC, 30, VK_FAN, 0, VC_NONE),
	PN(2030, 2120, 330, 780, 250, 1550, VM_ALU, 150, 10, VK_RADIATOR, 0, VC_RADIATOR),
	P(2030, 2120, 330, 780, 260, 1540, VM_WATER, 200, VK_RADIATOR, 0, VC_RADIATOR),
	PN(2125, 2150, 330, 780, 250, 1550, VM_ALU, 15, 3, VK_CONDENSER, 0, VC_RADIATOR),
	// the front's frame: the rails (boxes) from the bumper beam back, the subframe under the engine, the steering
	// rack, the drive shafts to the wheels, the struts (a damper in its spring) and their towers
	PN(1200, 2200, 330, 470, 300, 400, VM_HSS, 40, 2, VK_RAIL, VP_BOTH, VC_NONE),
	PN(1100, 1650, 200, 330, 400, 1400, VM_STEEL, 60, 3, VK_SUBFRAME, 0, VC_NONE),
	PN(1250, 1350, 400, 450, 400, 1400, VM_STEEL, 40, 2, VK_RACK, 0, VC_NONE),
	P(1325, 1375, 305, 345, 285, 1000, VM_STEEL, 250, VK_SHAFT, 0, VC_NONE),
	P(1325, 1375, 305, 345, 1450, 1515, VM_STEEL, 250, VK_SHAFT, 0, VC_NONE),
	PN(1300, 1400, 460, 850, 170, 260, VM_STEEL, 40, 2, VK_SPRING, VP_BOTH, VC_NONE),
	P(1250, 1450, 850, 960, 120, 300, VM_STEEL, 30, VK_STRUT, VP_BOTH, VC_NONE),
	// the nose: the bumper, its beam, the headlights
	P(2050, 2300, 200, 600, 0, 250, VM_PLASTIC, 30, VK_BUMPER, VP_BOTH, VC_NONE),
	PN(2160, 2240, 350, 500, 100, 1700, VM_STEEL, 40, 2, VK_BUMPER_BEAM, 0, VC_NONE),
	P(2050, 2280, 680, 860, 0, 300, VM_PLASTIC, 60, VK_HEADLIGHT, VP_BOTH, VC_LIGHT_RF),
	// behind: the bumper, its beam, the taillights, the spare wheel, the fuel tank under the back seat, the rear
	// subframe and springs, the rails, the muffler
	P(-2300, -2050, 200, 650, 0, 250, VM_PLASTIC, 30, VK_BUMPER, VP_BOTH, VC_NONE),
	PN(-2200, -2100, 380, 520, 100, 1700, VM_STEEL, 40, 2, VK_BUMPER_BEAM, 0, VC_NONE),
	P(-2300, -2100, 780, 960, 0, 250, VM_PLASTIC, 40, VK_TAILLIGHT, VP_BOTH, VC_LIGHT_RR),
	P(-2100, -1600, 180, 360, 450, 1350, VM_RUBBER, 200, VK_SPARE, 0, VC_NONE),
	PN(-2100, -1600, 180, 360, 550, 1250, VM_STEEL, 30, 2, VK_SPARE, 0, VC_NONE),
	P(-1250, -450, 160, 360, 350, 360, VM_STEEL, 8, VK_FUEL, 0, VC_FUEL),
	P(-1250, -450, 160, 360, 360, 1440, VM_FUEL, 0, VK_FUEL, 0, VC_FUEL),
	P(-1250, -450, 160, 360, 1440, 1450, VM_STEEL, 8, VK_FUEL, 0, VC_FUEL),
	D(-900, -750, 170, 350, 600, 750, VM_PLASTIC, VK_FUEL_PUMP, 0),
	PN(-1420, -1300, 260, 380, 260, 1540, VM_STEEL, 60, 2, VK_AXLE, 0, VC_NONE),
	PN(-1400, -1300, 450, 850, 170, 260, VM_STEEL, 40, 2, VK_SPRING, VP_BOTH, VC_NONE),
	PN(-2200, -1700, 320, 440, 300, 400, VM_HSS, 40, 2, VK_RAIL, VP_BOTH, VC_NONE),
	PN(-2100, -1600, 180, 300, 1370, 1620, VM_STEEL, 30, 2, VK_EXHAUST, 0, VC_NONE),
	P(850, 1000, 1000, 1120, -160, 0, VM_PLASTIC, 30, VK_MIRROR, VP_BOTH, VC_NONE),
	WHEEL(1350, VC_TIRE_RF),
	WHEEL(-1350, VC_TIRE_RR),
};

// From the front, across (+ to the viewer's right: the car's left), d back from the front bumper. The car's left of
// a pair (VP_PAIR) is the one given, its right the mirror. A wheel end on: the tread and the rim's barrel drawn as
// rings, in the way as their front and back; the spokes drawn on the outer face; the brake disc and the hub round
// across the way; the caliper behind the disc
#define FWHEEL(dc, comp) \
	RING(670, 900, 0, 650, (dc) - 325, (dc) + 325, 94, VM_RUBBER, 0, VK_TREAD, VP_DISC | VP_PAIR | VP_DECOR, VC_NONE), \
	RING(675, 895, 110, 540, (dc) - 215, (dc) + 215, 95, VM_ALU, 0, VK_RIM, VP_DISC | VP_PAIR | VP_DECOR, VC_NONE), \
	RING(860, 895, 110, 540, (dc) - 215, (dc) + 215, 0, VM_ALU, 0, VK_RIM, VP_DISC | VP_SPOKES | VP_PAIR | VP_DECOR, \
	     VC_NONE), \
	P(670, 900, 0, 650, (dc) - 325, (dc) - 305, VM_RUBBER, 160, VK_TREAD, VP_PAIR | VP_HIDDEN, comp), \
	P(670, 900, 110, 540, (dc) - 215, (dc) - 205, VM_ALU, 60, VK_RIM, VP_PAIR | VP_HIDDEN, VC_NONE), \
	RING(700, 728, 165, 485, (dc) - 160, (dc) + 160, 0, VM_IRON, 0, VK_BRAKE, VP_DISC | VP_PAIR, VC_NONE), \
	P(690, 760, 270, 420, (dc) + 135, (dc) + 205, VM_IRON, 350, VK_CALIPER, VP_PAIR, VC_NONE), \
	RING(728, 800, 255, 395, (dc) - 70, (dc) + 70, 0, VM_STEEL, 300, VK_HUB, VP_DISC | VP_PAIR, VC_NONE), \
	P(670, 900, 110, 540, (dc) + 205, (dc) + 215, VM_ALU, 60, VK_RIM, VP_PAIR | VP_HIDDEN, VC_NONE), \
	P(670, 900, 0, 650, (dc) + 305, (dc) + 325, VM_RUBBER, 160, VK_TREAD, VP_PAIR | VP_HIDDEN, comp)

static const veh_part_t front[] = {
	// the shell: the hood rising to the windshield and the trunk lid falling from the rear window (a shot over the
	// nose or the tail goes in through them); drawn only, the roof, the floor and the tunnel, the trunk's floor
	PR(-800, 800, 800, 1000, 100, 108, 0, 0, 52, VM_STEEL, 8, 1, VK_HOOD, 0, VC_NONE),
	PR(-850, 850, 950, 1050, 4450, 4458, 0, 0, -60, VM_STEEL, 8, 1, VK_TRUNK, 0, VC_NONE),
	D(-700, 700, 1435, 1450, 2000, 3800, VM_STEEL, VK_ROOF, 0),
	D(-800, 800, 200, 210, 1150, 3450, VM_STEEL, VK_FLOOR, 0),
	D(-110, 110, 210, 380, 1160, 3300, VM_STEEL, VK_TUNNEL, 0),
	D(-850, 850, 300, 310, 3850, 4450, VM_STEEL, VK_FLOOR, 0),
	// the nose: bumper, plate, grille, the bumper beam, the headlights, the frame's rails (boxes) back from the beam,
	// the A/C condenser and the radiator, the fan
	P(-900, 900, 180, 560, 0, 15, VM_PLASTIC, 30, VK_BUMPER, 0, VC_NONE),
	P(-260, 260, 330, 440, -10, 0, VM_ALU, 10, VK_PLATE, 0, VC_NONE),
	P(-450, 450, 450, 720, 0, 40, VM_PLASTIC, 30, VK_GRILLE, 0, VC_NONE),
	PN(-750, 750, 350, 500, 80, 180, VM_STEEL, 40, 2, VK_BUMPER_BEAM, 0, VC_NONE),
	P(540, 880, 620, 820, 0, 250, VM_PLASTIC, 60, VK_HEADLIGHT, VP_PAIR, VC_LIGHT_LF),
	PN(500, 600, 330, 470, 180, 1150, VM_HSS, 40, 2, VK_RAIL, VP_PAIR, VC_NONE),
	PN(-650, 650, 300, 760, 200, 225, VM_ALU, 15, 3, VK_CONDENSER, 0, VC_RADIATOR),
	PN(-650, 650, 300, 760, 235, 290, VM_ALU, 20, 4, VK_RADIATOR, 0, VC_RADIATOR),
	P(-650, 650, 300, 760, 240, 285, VM_WATER, 300, VK_RADIATOR, 0, VC_RADIATOR),
	P(-480, 480, 330, 740, 295, 370, VM_PLASTIC, 30, VK_FAN, 0, VC_NONE),
	// the engine bay: the inline four across it, seen end on (one bore along the way): the exhaust manifold in front,
	// the block (iron: its walls, the bore's and the water jacket's, about 45 mm), the head and cam cover, the oil pan
	// and its oil, the intake behind; the alternator, the gearbox, the battery
	PN(-340, 240, 450, 720, 380, 450, VM_IRON, 160, 2, VK_MANIFOLD, 0, VC_NONE),
	PN(-380, 280, 330, 760, 450, 900, VM_IRON, 450, 4, VK_ENGINE, 0, VC_NONE),
	PN(-360, 260, 760, 870, 470, 880, VM_ALU, 400, 3, VK_HEAD, 0, VC_NONE),
	P(-340, 240, 870, 905, 490, 860, VM_PLASTIC, 30, VK_HEAD, 0, VC_NONE),
	PN(-340, 240, 260, 330, 480, 870, VM_STEEL, 15, 2, VK_OIL_PAN, 0, VC_OIL),
	P(-330, 230, 265, 300, 485, 865, VM_OIL, 0, VK_OIL_PAN, 0, VC_OIL),
	PN(-340, 240, 600, 860, 900, 1000, VM_PLASTIC, 80, 2, VK_INTAKE, 0, VC_NONE),
	PN(280, 460, 620, 780, 380, 445, VM_IRON, 300, 2, VK_ALTERNATOR, 0, VC_NONE),
	PN(-480, -380, 380, 520, 380, 450, VM_IRON, 300, 2, VK_COMPRESSOR, 0, VC_NONE),
	PN(150, 350, 350, 450, 900, 970, VM_IRON, 300, 2, VK_STARTER, 0, VC_NONE),
	PN(-480, -380, 640, 720, 600, 700, VM_STEEL, 60, 2, VK_MOUNT, 0, VC_NONE),
	PN(-720, -580, 820, 900, 530, 650, VM_PLASTIC, 40, 2, VK_RESERVOIR, 0, VC_RADIATOR),
	P(-710, -590, 825, 870, 540, 640, VM_WATER, 0, VK_RESERVOIR, 0, VC_RADIATOR),
	PN(250, 520, 760, 900, 150, 450, VM_PLASTIC, 40, 2, VK_AIRBOX, 0, VC_NONE),
	PN(-570, -340, 660, 880, 980, 1150, VM_STEEL, 20, 2, VK_BOOSTER, 0, VC_NONE),
	PN(-500, -400, 720, 820, 880, 980, VM_ALU, 200, 2, VK_MASTER, 0, VC_BRAKE_FLUID),
	PN(-40, 40, 220, 320, 1050, 1300, VM_STEEL, 30, 2, VK_CATALYST, 0, VC_NONE),
	PN(280, 600, 300, 700, 470, 900, VM_ALU, 600, 4, VK_GEARBOX, 0, VC_NONE),
	PN(-700, -420, 600, 850, 300, 520, VM_LEAD, 200, 10, VK_BATTERY, 0, VC_NONE),
	// under it: the front subframe (boxes), the steering rack, the drive shafts, the struts and their springs, the
	// strut towers, the firewall
	PN(-650, 650, 220, 380, 600, 1100, VM_STEEL, 60, 3, VK_SUBFRAME, 0, VC_NONE),
	PN(-650, 650, 400, 450, 1040, 1100, VM_STEEL, 40, 2, VK_RACK, 0, VC_NONE),
	P(-650, 650, 305, 345, 930, 970, VM_STEEL, 250, VK_SHAFT, 0, VC_NONE),
	PN(620, 720, 460, 850, 905, 995, VM_STEEL, 40, 2, VK_SPRING, VP_PAIR, VC_NONE),
	P(600, 760, 850, 960, 880, 1020, VM_STEEL, 30, VK_STRUT, VP_PAIR, VC_NONE),
	P(-800, 800, 300, 1000, 1150, 1162, VM_STEEL, 12, VK_FIREWALL, 0, VC_NONE),
	// the windshield (6 mm laminated, raked 58 degrees: 11 mm in the way) and its pillars, the dashboard, its beam,
	// the heater box under it, the steering wheel and column on the right (the viewer's left)
	PR(-740, 740, 1000, 1400, 1180, 1200, 0, 0, 16, VM_GLASS_LAM, 113, 1, VK_WINDSHIELD, 0, VC_WINDSHIELD),
	PR(740, 820, 1000, 1400, 1180, 1260, -15, -15, 16, VM_HSS, 80, 3, VK_PILLAR, VP_PAIR, VC_NONE),
	P(-800, 800, 700, 1000, 1170, 1500, VM_PLASTIC, 600, VK_DASH, 0, VC_NONE),
	PN(-800, 800, 800, 880, 1250, 1330, VM_STEEL, 30, 2, VK_BEAM, 0, VC_NONE),
	PN(-250, 250, 400, 690, 1180, 1420, VM_PLASTIC, 60, 2, VK_HVAC, 0, VC_NONE),
	PN(-560, -260, 1050, 1120, 1400, 1470, VM_PLASTIC, 40, 2, VK_CLUSTER, 0, VC_NONE),
	PN(-150, 150, 1000, 1150, 1430, 1480, VM_GLASS_TMP, 30, 2, VK_SCREEN, 0, VC_NONE),
	P(250, 550, 900, 1000, 1400, 1550, VM_STEEL, 30, VK_AIRBAG, 0, VC_NONE),
	P(-650, -250, 850, 1230, 1510, 1590, VM_STEEL, 20, VK_STEERING, 0, VC_NONE),
	P(-480, -320, 1000, 1100, 1520, 1580, VM_STEEL, 30, VK_AIRBAG, 0, VC_NONE),
	PN(-500, -400, 850, 1000, 1300, 1510, VM_STEEL, 40, 2, VK_STEERING, 0, VC_NONE),
	PN(-520, -340, 250, 560, 1200, 1400, VM_STEEL, 40, 2, VK_PEDALS, 0, VC_NONE),
	// the cabin: the front seats on their rails (the pan and frame, the cushion, the back leaning back and its frame,
	// the headrest), the console, the exhaust pipe down the tunnel, the back seat and its frame, the bulkhead behind
	// it, the parcel shelf, the rear window (tempered, raked the other way)
	D(150, 670, 220, 250, 1650, 2300, VM_STEEL, VK_SEAT_FRAME, VP_PAIR),
	P(120, 700, 300, 340, 1710, 2240, VM_STEEL, 15, VK_SEAT_FRAME, VP_PAIR, VC_NONE),
	P(120, 700, 340, 520, 1700, 2250, VM_FOAM, 0, VK_SEAT, VP_PAIR, VC_NONE),
	PR(120, 700, 520, 1150, 2200, 2360, 0, 0, 3, VM_FOAM, 0, 1, VK_SEAT, VP_PAIR, VC_NONE),
	PR(120, 700, 520, 1150, 2300, 2340, 0, 0, 3, VM_STEEL, 15, 1, VK_SEAT_FRAME, VP_PAIR, VC_NONE),
	P(270, 550, 1170, 1350, 2400, 2500, VM_FOAM, 0, VK_HEADREST, VP_PAIR, VC_NONE),
	P(-120, 120, 380, 700, 1500, 2400, VM_PLASTIC, 60, VK_CONSOLE, 0, VC_NONE),
	P(-7, 7, 650, 820, 1815, 1830, VM_STEEL, 120, VK_SHIFTER, 0, VC_NONE),
	P(-30, 30, 820, 870, 1790, 1855, VM_PLASTIC, 600, VK_SHIFTER, 0, VC_NONE),
	PN(-40, 40, 230, 290, 1300, 3350, VM_STEEL, 30, 2, VK_EXHAUST, 0, VC_NONE),
	PN(-750, 750, 200, 260, 1600, 1660, VM_STEEL, 30, 2, VK_FLOOR_BEAM, 0, VC_NONE),
	PN(-750, 750, 200, 260, 2250, 2310, VM_STEEL, 30, 2, VK_FLOOR_BEAM, 0, VC_NONE),
	P(-750, 750, 370, 560, 2700, 3250, VM_FOAM, 0, VK_SEAT, 0, VC_NONE),
	P(-750, 750, 330, 370, 2710, 3240, VM_STEEL, 15, VK_SEAT_FRAME, 0, VC_NONE),
	PR(-750, 750, 560, 1100, 3200, 3380, 0, 0, 3, VM_FOAM, 0, 1, VK_SEAT, 0, VC_NONE),
	P(250, 550, 1110, 1290, 3330, 3430, VM_FOAM, 0, VK_HEADREST, VP_PAIR, VC_NONE),
	P(-750, 750, 560, 1080, 3390, 3400, VM_STEEL, 10, VK_PANEL, 0, VC_NONE),
	P(-750, 750, 1080, 1120, 3300, 3800, VM_PLASTIC, 100, VK_PARCEL, 0, VC_NONE),
	PR(-700, 700, 1050, 1400, 3850, 3858, 0, 0, -15, VM_GLASS_TMP, 70, 1, VK_REAR_WINDOW, 0, VC_REAR_WINDOW),
	// under it: the fuel tank (its walls and the fuel), the rear subframe, the springs, the muffler, the spare wheel
	P(-600, 600, 160, 360, 2650, 2660, VM_STEEL, 8, VK_FUEL, 0, VC_FUEL),
	P(-600, 600, 160, 360, 2660, 3240, VM_FUEL, 0, VK_FUEL, 0, VC_FUEL),
	P(-600, 600, 160, 360, 3240, 3250, VM_STEEL, 8, VK_FUEL, 0, VC_FUEL),
	D(-150, 0, 170, 350, 2850, 3000, VM_PLASTIC, VK_FUEL_PUMP, 0),
	PN(-700, 700, 260, 380, 3620, 3740, VM_STEEL, 60, 2, VK_AXLE, 0, VC_NONE),
	PN(560, 660, 450, 850, 3605, 3695, VM_STEEL, 40, 2, VK_SPRING, VP_PAIR, VC_NONE),
	PN(470, 720, 180, 300, 3900, 4400, VM_STEEL, 30, 2, VK_EXHAUST, 0, VC_NONE),
	P(-450, 450, 180, 360, 3900, 4400, VM_RUBBER, 200, VK_SPARE, 0, VC_NONE),
	PN(-350, 350, 180, 360, 4000, 4300, VM_STEEL, 30, 2, VK_SPARE, 0, VC_NONE),
	// the tail: the trunk's rear panel, the bumper beam, the bumper, the taillights
	P(-850, 850, 560, 1000, 4450, 4462, VM_STEEL, 12, VK_TRUNK, 0, VC_NONE),
	PN(-750, 750, 380, 520, 4420, 4520, VM_STEEL, 40, 2, VK_BUMPER_BEAM, 0, VC_NONE),
	P(-900, 900, 200, 560, 4585, 4600, VM_PLASTIC, 30, VK_BUMPER, 0, VC_NONE),
	P(560, 880, 760, 950, 4350, 4600, VM_PLASTIC, 40, VK_TAILLIGHT, VP_PAIR, VC_LIGHT_LR),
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

void veh_part_span(const veh_part_t *p, int32_t y, int32_t *d0, int32_t *d1)
{
	if (p->flags & VP_DISC) {
		// round across the way (an ellipse in its box): its chord at this height
		int32_t dc = (p->d0 + p->d1) / 2, rd = (p->d1 - p->d0) / 2, cy = (p->y0 + p->y1) / 2, ry = (p->y1 - p->y0) / 2;
		int64_t dy = y - cy;
		if (ry <= 0 || dy * dy > (int64_t)ry * ry) {
			*d0 = 1;
			*d1 = 0;
			return;
		}
		int32_t h = (int32_t)((int64_t)rd * nav_isqrt64((uint64_t)((int64_t)ry * ry - dy * dy)) / ry);
		*d0 = dc - h;
		*d1 = dc + h;
		return;
	}
	*d0 = p->d0 + (y - p->y0) * p->rake / 10;
	*d1 = *d0 + (p->d1 - p->d0);
}

// A limb's distance from its line, squared (mm^2)
static int64_t limb_off2(const veh_part_t *p, int32_t x, int32_t y)
{
	int64_t ax = p->x1 - p->x0, ay = p->y1 - p->y0, bx = x - p->x0, by = y - p->y0, l2 = ax * ax + ay * ay;
	int64_t t = l2 ? (ax * bx + ay * by) * 1024 / l2 : 0;
	t = t < 0 ? 0 : t > 1024 ? 1024 : t;
	int64_t dx = bx - ax * t / 1024, dy = by - ay * t / 1024;
	return dx * dx + dy * dy;
}

static uint32_t isqrt_u64(uint64_t v);

void veh_part_chord(const veh_part_t *p, int32_t x, int32_t y, int32_t *d0, int32_t *d1)
{
	if (!p->limb4 || !(p->flags & VP_ROUND))
		return;
	int64_t r2 = (int64_t)p->limb4 * 4 * p->limb4 * 4, q = r2 - limb_off2(p, x, y);
	if (q <= 0) {
		*d1 = *d0 - 1;
		return;
	}
	int32_t mid = (*d0 + *d1) / 2, half = (*d1 - *d0) / 2;
	int32_t h = (int32_t)((int64_t)half * isqrt_u64((uint64_t)(q * 16777216 / r2)) / 4096);
	*d0 = mid - h;
	*d1 = mid + h;
}

bool veh_part_at(const veh_part_t *p, int32_t x, int32_t y)
{
	if (p->limb4)
		return limb_off2(p, x, y) <= (int64_t)p->limb4 * 4 * p->limb4 * 4;	// within its radius of its line
	if (y < p->y0 || y > p->y1)
		return false;
	int32_t up = y - p->y0;
	int32_t x0 = p->x0 + up * p->s0 / 100, x1 = p->x1 + up * p->s1 / 100;
	if (x < x0 || x > x1)
		return false;
	if (p->flags & VP_DISC)
		return true;	// round across the way: veh_part_span has its shape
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
#define CAND_MAX	160
static struct {
	int16_t d;
	uint8_t i;
	uint8_t far;
} cand[CAND_MAX];

static uint32_t isqrt_u64(uint64_t v)
{
	return nav_isqrt64(v);
}

// A part of the view or one of those aboard (from the view's count on)
static void part_of(uint8_t view, const veh_part_t *aboard, uint8_t i, bool far, veh_part_t *out)
{
	const veh_view_t *vv = veh_view(view);
	if (i >= vv->n)
		*out = aboard[i - vv->n];
	else
		veh_part(view, i, far, out);
}

void veh_shoot(uint8_t view, int32_t x, int32_t y, const veh_bullet_t *b, const veh_part_t *aboard, uint8_t n_aboard,
	       veh_shot_t *out)
{
	const veh_view_t *vv = veh_view(view);
	unsigned nc = 0;
	if (aboard == NULL)
		n_aboard = 0;
	for (unsigned i = 0; i < (unsigned)vv->n + n_aboard; i++)
		for (uint8_t far = 0; far < 2; far++) {
			veh_part_t p;
			bool own = i >= vv->n;
			if (own ? far != 0 : (far && !(vv->p[i].flags & (VP_BOTH | VP_PAIR))) || (vv->p[i].flags & VP_DECOR))
				continue;
			part_of(view, aboard, (uint8_t)i, far != 0, &p);
			// only those the line can meet: across within a leaning part's reach, up within a turned line's (a
			// limb's ends either way round, its radius about them)
			int32_t r = p.limb4 * 4, xl = (p.x0 < p.x1 ? p.x0 : p.x1) - r, xh = (p.x0 < p.x1 ? p.x1 : p.x0) + r;
			int32_t yl = (p.y0 < p.y1 ? p.y0 : p.y1) - r, yh = (p.y0 < p.y1 ? p.y1 : p.y0) + r;
			if (x < xl - 200 || x > xh + 200 || y < yl - 300 || y > yh + 300)
				continue;
			if (nc == CAND_MAX)
				break;
			// sorted by where it lies at the shot's height
			int32_t a, z;
			veh_part_span(&p, y, &a, &z);
			veh_part_chord(&p, x, y, &a, &z);
			int16_t d = (int16_t)(z < a ? p.d0 : a);
			unsigned k = nc++;
			while (k > 0 && cand[k - 1].d > d) {
				cand[k] = cand[k - 1];
				k--;
			}
			cand[k].d = d;
			cand[k].i = (uint8_t)i;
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
	bool hard_met = false, stopped = false, yaw = false;
	int32_t body_to = -32768;	// someone aboard: its body paid for to here along the shot (its parts overlap)
	uint8_t kind = b->kind;
	// its line: straight on at y until glass turns it at depth dg (then yg there), turn 0.01 degree (+ down)
	int32_t dg = 0, yg = y, turn = 0;
	int32_t stop_d = vv->depth;
#define Y_AT(dd) (turn == 0 ? yg : yg - ((dd) - dg) * nav_sin_q14(turn / 100) / \
		(nav_cos_q14(turn / 100) > 1000 ? nav_cos_q14(turn / 100) : 1000))
	for (unsigned k = 0; k < nc && !stopped; k++) {
		veh_part_t p;
		part_of(view, aboard, cand[k].i, cand[k].far != 0, &p);
		int32_t yc = Y_AT(cand[k].d);
		int32_t d_in, d_out;
		veh_part_span(&p, yc, &d_in, &d_out);
		veh_part_chord(&p, x, yc, &d_in, &d_out);
		if (d_out < d_in || !veh_part_at(&p, x, yc))
			continue;
		// someone aboard is one body: where its parts overlap the bullet goes through it once, its hide only on the
		// way in from outside
		bool inside = false;
		if (p.mat == VM_HIDE) {
			if (d_out <= body_to)
				continue;
			inside = d_in <= body_to;
			d_in = inside ? body_to : d_in;
			body_to = d_out;
		}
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
			if (yaw)
				cost = cost * 16 / 10;	// tumbling: more of it meets the next plate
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
			// a pointed bullet that doesn't open (a full metal jacket, a solid copper one) leaves a barrier that took
			// a tenth of its energy tumbling, as the FBI's barrier tests see: it meets what's next side on and goes
			// three quarters as deep in soft things
			if (!yaw && cost * 10 >= e && (kind == VB_JACKETED || kind == VB_MONO)) {
				yaw = true;
				gel = gel * 3 / 4;
				if (h)
					h->how |= VH_YAW;
			}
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
			// soft: the gelatin it's worth (and what it takes to get into it: a hide)
			int64_t in = inside ? 0 : mats[p.mat].in;
			if (p.mat == VM_HIDE)
				t10 = (int64_t)(d_out - d_in) * 10;
			int64_t cost = (int64_t)mats[p.mat].k * t10 / 1000 + in;	// mm of gelatin
			if (cost >= gel) {
				int64_t run = gel > in ? gel - in : 0;
				stop_d = d_in + (int32_t)((int64_t)(d_out - d_in) * run / (cost - in > 0 ? cost - in : 1));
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

#endif
