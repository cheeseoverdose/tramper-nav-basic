// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// A shot through a car (docs/spec/ballistics.md 8.2): the parts along the bullet's path, each a material that takes
// the bullet's energy (hard: steel, iron, aluminum, glass, lead) or its penetration (soft: plastic, foam, rubber,
// fuel, coolant), the air between them free. Glass turns the bullet and may strip its jacket; a part it can't get
// through stops it inside. Pure arithmetic: the UI draws the car and says what the hit did
#ifndef VEHICLE_H
#define VEHICLE_H

#include <stdint.h>
#include <stdbool.h>

// Materials (VM_HIDE: someone aboard, a scaled hide over flesh)
enum { VM_STEEL, VM_HSS, VM_IRON, VM_ALU, VM_GLASS_LAM, VM_GLASS_TMP, VM_LEAD, VM_PLASTIC, VM_FOAM, VM_RUBBER,
	VM_FUEL, VM_WATER, VM_OIL, VM_HIDE, VM_COUNT };

// What a part is (its name and what a hit on it does)
enum {
	VK_PANEL, VK_DOOR, VK_DOOR_INNER, VK_TRIM, VK_BEAM, VK_REGULATOR, VK_PILLAR, VK_SILL, VK_ROOF_RAIL,
	VK_WINDOW, VK_WINDSHIELD, VK_REAR_WINDOW, VK_SEAT, VK_SEAT_FRAME, VK_HEADREST, VK_CONSOLE, VK_DASH,
	VK_STEERING, VK_ENGINE, VK_GEARBOX, VK_ALTERNATOR, VK_BATTERY, VK_RADIATOR, VK_CONDENSER, VK_FAN,
	VK_FIREWALL, VK_TIRE, VK_TREAD, VK_RIM, VK_BRAKE, VK_HUB, VK_LINER, VK_STRUT, VK_FUEL, VK_EXHAUST,
	VK_SPARE, VK_SUBFRAME, VK_BUMPER, VK_BUMPER_BEAM, VK_GRILLE, VK_PLATE, VK_HEADLIGHT, VK_TAILLIGHT,
	VK_MIRROR, VK_TRUNK, VK_PARCEL, VK_SPEAKER, VK_ROOF, VK_FLOOR, VK_TUNNEL, VK_HEAD, VK_OIL_PAN, VK_CALIPER,
	VK_SHAFT, VK_SPRING, VK_RAIL, VK_HVAC, VK_MANIFOLD, VK_INTAKE, VK_RACK, VK_HOOD, VK_KNUCKLE, VK_BOOSTER,
	VK_MASTER, VK_STARTER, VK_COMPRESSOR, VK_RESERVOIR, VK_AIRBOX, VK_CATALYST, VK_PEDALS, VK_SHIFTER, VK_CLUSTER,
	VK_SCREEN, VK_AIRBAG, VK_RETRACTOR, VK_LOCK, VK_AXLE, VK_FLOOR_BEAM, VK_FUEL_PUMP, VK_MOUNT,
	VK_RIDER_HEAD, VK_RIDER_BODY, VK_RIDER_ARM, VK_RIDER_LEG,	// someone aboard: the head, the body, an arm, the legs
	VK_COUNT
};

// The car's parts that keep what a hit did to them (a shattered window, a tire going flat): VC_*
enum { VC_NONE, VC_WIN_NF, VC_WIN_NR, VC_WIN_FF, VC_WIN_FR, VC_WINDSHIELD, VC_REAR_WINDOW, VC_TIRE_LF, VC_TIRE_LR,
	VC_TIRE_RF, VC_TIRE_RR, VC_RADIATOR, VC_FUEL, VC_LIGHT_LF, VC_LIGHT_RF, VC_LIGHT_LR, VC_LIGHT_RR, VC_OIL,
	VC_BRAKE_FLUID, VC_COUNT };

#define VP_ROUND	0x01u	// an ellipse in its box
#define VP_SPOKES	0x02u	// a wheel's face: only on its five spokes
#define VP_BOTH		0x04u	// a side view's part: on the far side too, as in a mirror
#define VP_PAIR		0x08u	// an end view's part: on both sides of the middle
#define VP_ARCH		0x10u	// a side panel: not over the wheels' arches
#define VP_DISC		0x20u	// round across the shot's way (a brake disc end on): along it its chord at each height
#define VP_DECOR	0x40u	// drawn in the cutaway, never in the way (the roof and floor, a tire's tread side on)
#define VP_HIDDEN	0x80u	// in the way, not drawn (a ring's two sides end on: the cutaway draws the ring)

typedef struct {
	int16_t x0, x1, y0, y1;	// its extent in the view, mm: across (from the side: along the car, + forward), up
	int16_t d0, d1;		// where it lies along the shot, mm in from where the bullet comes from
	int8_t s0, s1;		// its left and right edges lean this many mm across for 100 mm up (pillars, windows)
	int8_t rake;		// raked glass: its depth grows this many mm a 10 mm up (- toward the shooter)
	uint8_t hole_pc;	// a ring: its middle (this % of its size) not of it (a tire round its wheel)
	uint8_t mat;		// VM_*
	uint8_t kind;		// VK_*
	uint8_t flags;		// VP_*
	uint8_t comp;		// VC_*: what keeps the damage (VC_NONE: holes only)
	uint16_t thick;		// the material in the bullet's way, 0.1 mm (0: all of the depth it spans)
	uint8_t plates;		// in so many walls (a box beam two, an engine block's several): each wall's thickness
				// makes it harder a millimeter
	uint8_t limb4;		// a limb (someone aboard): round, this many 4 mm about the line from (x0, y0) to (x1, y1),
				// its depth from d0 at y0 (VP_ROUND: round in section too, veh_part_chord); 0 a box
} veh_part_t;

// The views: from the side (the car's left, its front to the right), from the front and from behind
enum { VV_SIDE, VV_FRONT, VV_REAR, VV_COUNT };

typedef struct {
	const veh_part_t *p;
	uint8_t n;
	int16_t depth;		// the car through, mm, along the shot
	bool mirror;		// the front view's parts seen from behind: across and depth mirrored
} veh_view_t;

const veh_view_t *veh_view(uint8_t view);

// The bullet as it reaches the car
typedef struct {
	uint32_t m_mg;		// its weight, mg
	uint32_t v_mms;		// its speed, mm/s
	uint16_t dia10;		// its diameter, 0.1 mm
	uint16_t gel_mm;	// how deep it would go into bare gelatin at this speed (the terminal model's)
	uint8_t soft10;		// how it spreads on hard material, x10: 10 a hard jacketed bullet, 15 soft lead
	uint8_t kind;		// VB_*
} veh_bullet_t;

enum { VB_JACKETED, VB_BONDED, VB_EXPANDING, VB_HOLLOW, VB_LEAD, VB_MONO, VB_FRAGILE, VB_SEGMENTED };

// One part it reached
typedef struct {
	uint8_t part;		// in the view's list (far side: VH_FAR set in how)
	uint8_t how;		// VH_*
	int16_t d_in, d_out;	// along the shot, mm: in and out (or where it stopped)
	int16_t y_in;		// its height going in, mm (glass turns it)
	uint16_t fps;		// its speed coming out
} veh_hit_t;

#define VH_THROUGH	0x01u
#define VH_STOPPED	0x02u
#define VH_FAR		0x04u	// the far side's mirror of the part
#define VH_SHATTER	0x08u	// tempered glass: it fell out
#define VH_DEFLECT	0x10u	// laminated glass turned it
#define VH_STRIPPED	0x20u	// ... and stripped its jacket
#define VH_SPLIT	0x40u	// it broke up here (a segmented bullet, a fast light one on glass, a soft one on iron)
#define VH_YAW		0x80u	// it came out of here tumbling (a pointed bullet that lost its stability on a barrier)

#define VEH_HITS	24

typedef struct {
	veh_hit_t hit[VEH_HITS];
	uint8_t n;
	bool exit;		// out the far side
	int16_t stop_d;		// where it stopped, mm along the shot (exit: the car's depth)
	int16_t stop_y;		// its height there
	int16_t turn_cdeg;	// how far glass turned it, 0.01 degree (+ down)
	uint8_t kept;		// of its weight, % (jacket stripped, broken up)
	uint16_t exit_fps;	// its speed out the far side (0: stopped)
} veh_shot_t;

// The shot through the car seen in view, square on to it, at x across and y up (mm, the view's frame). aboard: the
// parts of someone in it (VM_HIDE, VK_RIDER_*: n_aboard of them, in the view's frame; NULL none), a hit on one the
// view's part count on from its index
void veh_shoot(uint8_t view, int32_t x, int32_t y, const veh_bullet_t *b, const veh_part_t *aboard, uint8_t n_aboard,
	       veh_shot_t *out);
// A part of the view as the shot met it (the far side's mirror made), for drawing and naming; not one aboard
void veh_part(uint8_t view, uint8_t i, bool far, veh_part_t *out);
// On the part at (x, y): its edges' lean, its round shape, its ring, its spokes
bool veh_part_at(const veh_part_t *p, int32_t x, int32_t y);
// Where the part lies along the shot at height y, mm (raked: as high as that; a disc: its chord); *d1 < *d0: not
// at that height
void veh_part_span(const veh_part_t *p, int32_t y, int32_t *d0, int32_t *d1);
// A limb round in section (VP_ROUND) at (x, y): its span (veh_part_span's) narrowed to the chord there, the less the
// further off its line; *d1 < *d0 off it. Other parts: as they were
void veh_part_chord(const veh_part_t *p, int32_t x, int32_t y, int32_t *d0, int32_t *d1);

// A tire's time to go flat, s: a hole in the sidewall leaks as its area (a 9 mm bullet's about 105 s, a .22's
// minutes), the tread tears (a few seconds); a fast rifle bullet tumbles out of a bigger hole
uint16_t veh_flat_s(uint8_t kind, uint16_t dia10, uint16_t fps);

#endif
