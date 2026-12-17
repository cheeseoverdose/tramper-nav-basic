// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The hunter's calculator (docs/spec/ballistics.md 7, docs/user/ballistics.md): Tools > Ballistics. One profile (the
// rifle and its load, the air, the wind, the scope, the range), the solution at the range on the first screen and a
// dope chart; the scope simulator (ui_scope.c) shoots with the same profile. Every value is a row that OK changes: a
// number takes digits (typed in from the right, as a till does: 6 2 0 is 0.620), Up and Down step it, * its sign; a
// choice steps on. Velocities in fps, energy in ft-lb, the rest metric. The solver runs in the tick, never while a
// screen draws: the UI task's stack is small
#include "config.h"
#if CONFIG_BALLISTICS
#include <string.h>
#include "ui_nav.h"
#include "ui_ballistics.h"
#include "ballistics/shot.h"
#include "ballistics/ammo.h"
#include "navigate/nav_geo.h"
#include "gfx.h"
#if CONFIG_WEATHER
#include "ui_svc_aprs.h"
#include "weather/weather.h"
#include "board.h"
#endif

int16_t ball_p[BP_COUNT];

// --- The values: name, range, default, step, decimals, kind ---

enum { K_NUM, K_ENUM, K_PICK };		// typed or stepped; a choice that OK steps on; a list to pick from
enum { PK_CAL, PK_LOAD, PK_SCOPE, PK_RET, PK_TARGET, PK_GUN, PK_COUNT };	// the pickers (SCR_BALL_PICK's arg)

typedef struct {
	tr_id_t name;
	int16_t lo, hi, def;
	uint8_t step;
	uint8_t dec;		// decimals of the stored number
	uint8_t kind;		// K_*; K_PICK: lo is the picker (PK_*)
	const char *unit;	// after a number ("" none)
} bp_def_t;

#define DEG	"\xb0"
static const bp_def_t defs[BP_COUNT] = {
	[BP_CAL] = { TRX(BALL_ROW_CALIBRE, "Calibre"), PK_CAL, 0, 0, 1, 0, K_PICK, "" },
	[BP_LOAD] = { TRX(BALL_ROW_LOAD, "Load"), PK_LOAD, 0, 0, 1, 0, K_PICK, "" },
	[BP_BC] = { TRX(BALL_ROW_BC, "BC"), 10, 2000, 620, 5, 3, K_NUM, "" },
	[BP_DRAG] = { TRX(BALL_ROW_DRAG, "Drag model"), 0, 1, 0, 1, 0, K_ENUM, "" },
	[BP_MV] = { TRX(BALL_ROW_VELOCITY, "Velocity"), 300, 4900, 2700, 10, 0, K_NUM, " fps" },
	[BP_WEIGHT] = { TRX(BALL_ROW_WEIGHT, "Bullet weight"), 50, 9000, 1430, 10, 1, K_NUM, " gr" },
	[BP_SIGHT] = { TRX(BALL_ROW_SIGHT, "Sight height"), 10, 150, 45, 1, 0, K_NUM, " mm" },
	[BP_ZERO] = { TRX(BALL_ROW_ZERO, "Zero range"), 10, 1000, 100, 5, 0, K_NUM, " m" },
	[BP_TSENS] = { TRX(BALL_ROW_TEMP_SENS, "Powder temp."), -300, 300, 0, 1, 0, K_NUM, " fps/10" DEG "C" },
	[BP_MVTEMP] = { TRX(BALL_ROW_MV_TEMP, "MV measured at"), -40, 60, 15, 1, 0, K_NUM, DEG "C" },
	[BP_SPIN] = { TRX(BALL_ROW_SPIN, "Spin drift"), 0, 1, 0, 1, 0, K_ENUM, "" },
	[BP_TWIST] = { TRX(BALL_ROW_TWIST, "Twist rate"), 50, 400, 80, 5, 1, K_NUM, " in" },
	[BP_TWHAND] = { TRX(BALL_ROW_TWIST_HAND, "Twist"), 0, 1, 0, 1, 0, K_ENUM, "" },
	[BP_BLEN] = { TRX(BALL_ROW_BULLET_LEN, "Bullet length"), 0, 800, 0, 1, 1, K_NUM, " mm" },
	[BP_BDIA] = { TRX(BALL_ROW_BULLET_DIA, "Bullet diameter"), 170, 510, 264, 1, 3, K_NUM, " in" },
	[BP_RANGE] = { TRX(BALL_ROW_RANGE, "Range"), 10, 3000, 300, 20, 0, K_NUM, " m" },
	[BP_TEMP] = { TRX(BALL_ROW_TEMP, "Temperature"), -40, 60, 15, 1, 0, K_NUM, DEG "C" },
	[BP_PSRC] = { TRX(BALL_ROW_PRESS_FROM, "Pressure from"), 0, 1, 0, 1, 0, K_ENUM, "" },
	[BP_ALT] = { TRX(BALL_ROW_ALT, "Altitude"), -400, 6000, 0, 50, 0, K_NUM, " m" },
	[BP_PRESS] = { TRX(BALL_ROW_PRESS, "Station pressure"), 3000, 11000, 10132, 10, 1, K_NUM, " hPa" },
	[BP_RH] = { TRX(BALL_ROW_RH, "Humidity"), 0, 100, 50, 5, 0, K_NUM, " %" },
	[BP_INCL] = { TRX(BALL_ROW_INCLINE, "Incline"), -75, 75, 0, 1, 0, K_NUM, DEG },
	[BP_CORI] = { TRX(BALL_ROW_CORIOLIS, "Coriolis"), 0, 1, 0, 1, 0, K_ENUM, "" },
	[BP_BEAR] = { TRX(BALL_ROW_BEARING, "Bearing"), 0, 359, 0, 5, 0, K_NUM, DEG },
	[BP_LAT] = { TRX(BALL_ROW_LATITUDE, "Latitude"), -900, 900, 0, 10, 1, K_NUM, DEG },
	[BP_ZONES] = { TRX(BALL_ROW_ZONES, "Wind zones"), 1, 3, 1, 1, 0, K_NUM, "" },
	[BP_W1S] = { TRX(BALL_ROW_WIND1, "Wind"), 0, 300, 0, 5, 1, K_NUM, " m/s" },
	[BP_W1D] = { TRX(BALL_ROW_WIND1_FROM, "From"), 1, 12, 9, 1, 0, K_NUM, "" },
	[BP_W1U] = { TRX(BALL_ROW_WIND1_TO, "To"), 10, 3000, 150, 25, 0, K_NUM, " m" },
	[BP_W2S] = { TRX(BALL_ROW_WIND2, "Zone 2 wind"), 0, 300, 0, 5, 1, K_NUM, " m/s" },
	[BP_W2D] = { TRX(BALL_ROW_WIND2_FROM, "Zone 2 from"), 1, 12, 9, 1, 0, K_NUM, "" },
	[BP_W2U] = { TRX(BALL_ROW_WIND2_TO, "Zone 2 to"), 10, 3000, 400, 25, 0, K_NUM, " m" },
	[BP_W3S] = { TRX(BALL_ROW_WIND3, "Zone 3 wind"), 0, 300, 0, 5, 1, K_NUM, " m/s" },
	[BP_W3D] = { TRX(BALL_ROW_WIND3_FROM, "Zone 3 from"), 1, 12, 9, 1, 0, K_NUM, "" },
	[BP_SCOPE] = { TRX(BALL_ROW_SCOPE, "Scope"), PK_SCOPE, 0, 4, 1, 0, K_PICK, "" },
	[BP_RET] = { TRX(BALL_ROW_RETICLE, "Reticle"), PK_RET, 0, 0, 1, 0, K_PICK, "" },
	[BP_CUNIT] = { TRX(BALL_ROW_UNIT, "Unit"), 0, 1, 0, 1, 0, K_ENUM, "" },
	[BP_CCLICK] = { TRX(BALL_ROW_CLICK, "Click"), 0, 2, 0, 1, 0, K_ENUM, "" },
	[BP_CFFP] = { TRX(BALL_ROW_PLANE, "Focal plane"), 0, 1, 1, 1, 0, K_ENUM, "" },
	[BP_CLO] = { TRX(BALL_ROW_POWER_LOW, "Lowest power"), 10, 400, 40, 5, 1, K_NUM, "x" },
	[BP_CHI] = { TRX(BALL_ROW_POWER_HIGH, "Highest power"), 10, 600, 160, 5, 1, K_NUM, "x" },
	[BP_MAG] = { TRX(BALL_ROW_POWER, "Power"), 10, 600, 120, 5, 1, K_NUM, "x" },
	[BP_DFROM] = { TRX(BALL_ROW_DOPE_FROM, "From"), 10, 2000, 100, 25, 0, K_NUM, " m" },
	[BP_DSTEP] = { TRX(BALL_ROW_DOPE_STEP, "Every"), 5, 500, 50, 5, 0, K_NUM, " m" },
	[BP_DTO] = { TRX(BALL_ROW_DOPE_TO, "To"), 20, 3000, 600, 25, 0, K_NUM, " m" },
	[BP_TARGET] = { TRX(BALL_ROW_TARGET, "Target"), PK_TARGET, 0, TG_RINGS, 1, 0, K_PICK, "" },
	[BP_THEME] = { TRX(BALL_ROW_RANGE_THEME, "Range"), 0, TH_COUNT - 1, TH_ALPINE, 1, 0, K_ENUM, "" },
	[BP_CHRONO] = { TRX(BALL_ROW_CHRONO, "Chronograph"), 0, 1, 0, 1, 0, K_ENUM, "" },
	[BP_CHRONO_M] = { TRX(BALL_ROW_CHRONO_AT, "Chrono at"), 2, 20, 5, 1, 0, K_NUM, " m" },
	[BP_GROUP] = { TRX(BALL_ROW_GROUP, "Rifle's group"), 0, 50, 5, 1, 1, K_NUM, " MOA" },
	[BP_AUTODIAL] = { TRX(BALL_ROW_AUTODIAL, "Turrets"), 0, 1, 1, 1, 0, K_ENUM, "" },
	[BP_FLASHER] = { TRX(BALL_ROW_FLASHER, "Hit flasher"), 0, 1, 0, 1, 0, K_ENUM, "" },
	[BP_GUN] = { TRX(BALL_ROW_FIREARM_TYPE, "Type"), PK_GUN, 0, GUN_RIFLE, 1, 0, K_PICK, "" },
	[BP_SHOT] = { TRX(BALL_ROW_SHOT, "Shot"), 0, SHOT_COUNT - 1, SHOT_4, 1, 0, K_ENUM, "" },
	[BP_PAYLOAD] = { TRX(BALL_ROW_PAYLOAD, "Load"), 28, 36, 32, 1, 0, K_NUM, " g" },
	[BP_SHOTMAT] = { TRX(BALL_ROW_SHOTMAT, "Shot metal"), 0, 1, 0, 1, 0, K_ENUM, "" },
	[BP_SHELL] = { TRX(BALL_ROW_SHELL, "Shell"), 0, 1, 0, 1, 0, K_ENUM, "" },
	[BP_CHOKE] = { TRX(BALL_ROW_CHOKE, "Choke"), 0, CHOKE_COUNT - 1, CHOKE_MOD, 1, 0, K_ENUM, "" },
	[BP_FACING] = { TRX(BALL_ROW_FACING, "Live target"), 0, FC_COUNT - 1, FC_BROADSIDE, 1, 0, K_ENUM, "" },
	[BP_SHOTCALL] = { TRX(BALL_ROW_SHOTCALL, "Eliminator X under"), 0, 5000, 1000, 50, 0, K_NUM, " ft-lb" },
	[BP_FLAGS] = { TRX(BALL_ROW_FLAGS, "Wind flags"), 0, FL_COUNT - 1, FL_HALF, 1, 0, K_ENUM, "" },
	[BP_RIDER] = { TRX(BALL_ROW_RIDER, "Reptilian"), 0, RD_COUNT - 1, RD_NONE, 1, 0, K_ENUM, "" },
	[BP_WSRC] = { TRX(BALL_ROW_WEATHER_FROM, "Weather from"), 0, 1, 1, 1, 0, K_ENUM, "" },
};

static const tr_id_t on_off[2] = { TRN(VALUE_OFF, "Off"), TRN(VALUE_ON, "On") };
static const tr_id_t drag_names[2] = { TRX(BALL_VALUE_G1, "G1"), TRX(BALL_VALUE_G7, "G7") };
static const tr_id_t hand_names[2] = { TRX(BALL_VALUE_RIGHT, "Right"), TRX(BALL_VALUE_LEFT, "Left") };
static const tr_id_t psrc_names[2] = { TRX(BALL_VALUE_ALTITUDE, "Altitude"), TRX(BALL_VALUE_STATION, "Station") };
#if CONFIG_WEATHER
static const tr_id_t wsrc_names[2] = { TRX(BALL_VALUE_TYPED, "Typed"), TRX(BALL_VALUE_SENSOR, "Sensor") };
#endif
static const tr_id_t unit_names[2] = { TRX(BALL_VALUE_MRAD, "MRAD"), TRX(BALL_VALUE_MOA, "MOA") };
static const tr_id_t click_mil[3] = { TRX(BALL_VALUE_CLICK_MIL_TENTH, "0.1 mil"),
	TRX(BALL_VALUE_CLICK_MIL_HALF, "0.05 mil"), TRX(BALL_VALUE_CLICK_MIL_BIG, "0.2 mil") };
static const tr_id_t click_moa[3] = { TRX(BALL_VALUE_CLICK_MOA_QUARTER, "1/4 MOA"),
	TRX(BALL_VALUE_CLICK_MOA_EIGHTH, "1/8 MOA"), TRX(BALL_VALUE_CLICK_MOA_HALF, "1/2 MOA") };
#if CONFIG_BALLISTICS_SIM
static const tr_id_t plane_names[2] = { TRX(BALL_VALUE_SFP, "SFP"), TRX(BALL_VALUE_FFP, "FFP") };
#endif
static const tr_id_t gun_names[GUN_COUNT] = { [GUN_RIFLE] = TRX(BALL_VALUE_RIFLE, "Rifle"),
	[GUN_SHOTGUN] = TRX(BALL_VALUE_SHOTGUN, "Shotgun 12 ga"), [GUN_PISTOL] = TRX(BALL_VALUE_PISTOL, "Pistol") };
static const uint8_t gun_order[GUN_COUNT] = { GUN_PISTOL, GUN_RIFLE, GUN_SHOTGUN };	// the type's menu
#define GUN_TYPES	(CONFIG_BALLISTICS_SHOTGUN ? GUN_COUNT : 2)			// ... the shotgun's in the build
#if CONFIG_BALLISTICS_SHOTGUN
static const tr_id_t metal_names[2] = { TRX(BALL_VALUE_LEAD, "Lead"), TRX(BALL_VALUE_STEEL, "Steel") };
static const tr_id_t shell_names[2] = { TRX(BALL_VALUE_SHELL70, "2 3/4 in"), TRX(BALL_VALUE_SHELL76, "3 in") };
static const tr_id_t choke_names[CHOKE_COUNT] = { TRX(BALL_VALUE_CYL, "Cylinder"), TRX(BALL_VALUE_IC, "Improved cyl."),
	TRX(BALL_VALUE_MOD, "Modified"), TRX(BALL_VALUE_IM, "Improved mod."), TRX(BALL_VALUE_FULL, "Full"),
	TRX(BALL_VALUE_XFULL, "Extra full") };
#endif
#if CONFIG_BALLISTICS_SIM
static const tr_id_t facing_names[FC_COUNT] = { TRX(BALL_VALUE_BROADSIDE, "Broadside"),
	TRX(BALL_VALUE_QUARTER_AWAY, "Quartering away"), TRX(BALL_VALUE_QUARTER_TO, "Quartering to"),
	TRX(BALL_VALUE_FACING, "Facing"), TRX(BALL_VALUE_AWAY, "Facing away") };
static const tr_id_t theme_names[TH_COUNT] = { TRX(BALL_VALUE_ALPINE, "Alpine"), TRX(BALL_VALUE_DESERT, "Desert"),
	TRX(BALL_VALUE_NIGHT, "Desert, night vision"), TRX(BALL_VALUE_SNOW, "Snowfield"), TRX(BALL_VALUE_A51, "Area 51") };
static const tr_id_t flag_names[FL_COUNT] = { TRX(BALL_VALUE_FLAGS_OFF, "None"), TRX(BALL_VALUE_FLAGS_HALF, "Halfway"),
	TRX(BALL_VALUE_FLAGS_NEAR, "A quarter out"), TRX(BALL_VALUE_FLAGS_FAR, "Three quarters out"),
	TRX(BALL_VALUE_FLAGS_THREE, "1/4, 1/2 and 3/4"), TRX(BALL_VALUE_FLAGS_100, "Every 100 m") };
static const tr_id_t rider_names[RD_COUNT] = { TRX(BALL_VALUE_RIDER_NONE, "Not aboard"),
	TRX(BALL_VALUE_RIDER_DRIVER, "Driving"), TRX(BALL_VALUE_RIDER_PASSENGER, "Passenger") };
static const tr_id_t dial_names[2] = { TRX(BALL_VALUE_DIAL_ZERO, "At zero"),
	TRX(BALL_VALUE_DIAL_SOLUTION, "Dialed for target") };
const tr_id_t ball_target_names[TG_COUNT] = {
	TRX(BALL_VALUE_RINGS, "Rings"), TRX(BALL_VALUE_GRID_CM, "1 cm grid"), TRX(BALL_VALUE_GRID_IN, "1 in grid"),
	TRX(BALL_VALUE_DEER, "Red stag"), TRX(BALL_VALUE_GONG, "12\" gong"), TRX(BALL_VALUE_IPSC, "IPSC steel"),
	TRX(BALL_VALUE_MAGPIE, "Magpie"), TRX(BALL_VALUE_RABBIT, "Rabbit"), TRX(BALL_VALUE_BIGFOOT, "Bigfoot"),
	TRX(BALL_VALUE_ALIEN, "Green alien"), TRX(BALL_VALUE_REPTILIAN, "Reptilian"),
	TRX(BALL_VALUE_MALLARD, "Mallard"), TRX(BALL_VALUE_GOOSE, "Canada goose"), TRX(BALL_VALUE_GEL, "Gel block"),
	TRX(BALL_VALUE_CAR, "Car"),
};
#endif

// Each calibre's bullet diameter, 0.001 in (spin drift)
static const uint16_t cal_dia[AMMO_CALS] = {
	[AMMO_CAL_65CM] = 264, [AMMO_CAL_65PRC] = 264, [AMMO_CAL_7PRC] = 284, [AMMO_CAL_243] = 243,
	[AMMO_CAL_270] = 277, [AMMO_CAL_308] = 308, [AMMO_CAL_223] = 224, [AMMO_CAL_338LM] = 338,
	[AMMO_CAL_300BLK] = 308, [AMMO_CAL_22AIR] = 217, [AMMO_CAL_50BMG] = 510, [AMMO_CAL_9MM] = 355,
	[AMMO_CAL_45ACP] = 452, [AMMO_CAL_22LR] = 223, [AMMO_CAL_22WMR] = 224, [AMMO_CAL_17HMR] = 172,
};

// --- The profile: defaults, the stored record (version 1, the count, then each value as int16 little endian) ---

static bool loaded;
static uint32_t serial = 1, solved_serial;	// moves with each change; what the solutions were worked out for
static bool save_due;
static uint32_t changed_ms;

#if CONFIG_BALLISTICS_SIM
// A vehicle: its parts are known square on to it only (from the side, the front, behind), so it never stands
// quartering (docs/spec/ballistics.md 8.2)
static bool vehicle(int16_t tg)
{
	return tg == TG_CAR;
}

static bool quarter(int16_t f)
{
	return f == FC_QUARTER_AWAY || f == FC_QUARTER_TO;
}

uint8_t ball_facing(void)
{
	int16_t f = ball_p[BP_FACING];
	if (f < 0 || f >= FC_COUNT || (vehicle(ball_p[BP_TARGET]) && quarter(f)))
		return FC_BROADSIDE;
	return (uint8_t)f;
}

uint8_t ball_rider(void)
{
	int16_t r = ball_p[BP_RIDER];
	return vehicle(ball_p[BP_TARGET]) && r > RD_NONE && r < RD_COUNT ? (uint8_t)r : RD_NONE;
}
#endif

void ball_changed(void)
{
	serial++;
	save_due = true;
	changed_ms = ui_st.now_ms;
#if CONFIG_BALLISTICS_SIM
	ui_scope_changed();
#endif
}

static int16_t clamp16(int32_t v, int16_t lo, int16_t hi)
{
	return (int16_t)(v < lo ? lo : v > hi ? hi : v);
}

void ui_ballistics_reset(void)
{
	loaded = false;
#if CONFIG_BALLISTICS_SIM
	ui_scope_changed();
#endif
}

void ball_load(void)
{
	if (loaded)
		return;
	loaded = true;
	for (uint8_t i = 0; i < BP_COUNT; i++)
		ball_p[i] = defs[i].def;
	static uint8_t rec[UI_BALL_REC_MAX];
	uint16_t n = ui_svc_ballistics_load(rec, sizeof rec);
	if (n >= 2 && rec[0] >= 1 && rec[0] <= 3) {
		uint8_t count = rec[1] < BP_COUNT ? rec[1] : BP_COUNT;
		for (uint8_t i = 0; i < count && 2u + 2u * i + 1u < n; i++) {
			int16_t v = (int16_t)(rec[2 + 2 * i] | rec[3 + 2 * i] << 8);
			const bp_def_t *d = &defs[i];
			if (d->kind == K_PICK || (v >= d->lo && v <= d->hi))
				ball_p[i] = v;
		}
		// version 1 had 41 scopes, version 2 42: the custom one (41, 42) is after the shotgun's bead now
		if ((rec[0] == 1 && ball_p[BP_SCOPE] == 41) || (rec[0] == 2 && ball_p[BP_SCOPE] == 42))
			ball_p[BP_SCOPE] = OPT_SCOPES;
	}
	if (ball_p[BP_CAL] < 0 || ball_p[BP_CAL] >= AMMO_CALS)
		ball_p[BP_CAL] = 0;
	if (ball_p[BP_GUN] < 0 || ball_p[BP_GUN] >= GUN_COUNT || (!CONFIG_BALLISTICS_SHOTGUN && ball_p[BP_GUN] == GUN_SHOTGUN))
		ball_p[BP_GUN] = GUN_RIFLE;
	if (ball_p[BP_SCOPE] < 0 || ball_p[BP_SCOPE] > OPT_SCOPES)
		ball_p[BP_SCOPE] = defs[BP_SCOPE].def;
	if (ball_p[BP_TARGET] < 0 || ball_p[BP_TARGET] >= TG_COUNT)
		ball_p[BP_TARGET] = 0;
	if (ball_p[BP_LOAD] >= AMMO_COUNT || (ball_p[BP_LOAD] >= 0 && ammo_loads[ball_p[BP_LOAD]].cal != ball_p[BP_CAL]))
		ball_p[BP_LOAD] = -1;
	serial++;
}

_Static_assert(2 + 2 * BP_COUNT <= UI_BALL_REC_MAX, "the profile's record fits its store");

static bool save_now(void)
{
	static uint8_t rec[2 + 2 * BP_COUNT];
	rec[0] = 3;
	rec[1] = BP_COUNT;
	for (uint8_t i = 0; i < BP_COUNT; i++) {
		rec[2 + 2 * i] = (uint8_t)ball_p[i];
		rec[3 + 2 * i] = (uint8_t)((uint16_t)ball_p[i] >> 8);
	}
	return ui_svc_ballistics_save(rec, sizeof rec);
}

// --- The scope, the solver's inputs and the solutions ---

// A value the sight sets for itself, else the profile's: a red dot is zeroed at 50 m for good (no turrets); a
// pistol's sights are regulated for 25 m with the post's top on the mark, about 15 mm over the bore (a Glock's); a
// shotgun's bead centers the pattern at 37 m (40 yd), the bead's top about 20 mm over the bore (the rib on the barrel)
int16_t ball_value(uint8_t id)
{
	uint16_t f = ball_scope()->flags;
	if (id == BP_ZERO && (f & (OPT_DOT | OPT_IRON)))
		return f & OPT_BEAD ? 37 : f & OPT_IRON ? 25 : 50;
	if (id == BP_SIGHT && (f & OPT_IRON))
		return f & OPT_BEAD ? 20 : 15;
	return ball_p[id];
}

static opt_scope_t custom;

const opt_scope_t *ball_scope(void)
{
#if CONFIG_BALLISTICS_SIM
	if (ball_p[BP_SCOPE] >= 0 && ball_p[BP_SCOPE] < OPT_SCOPES)
		return &opt_scopes[ball_p[BP_SCOPE]];
#endif
	static const uint16_t clicks[2][3] = { { 100, 50, 200 }, { 250, 125, 500 } };
	uint8_t u = ball_p[BP_CUNIT] ? OPT_MOA : OPT_MIL;
	opt_custom(&custom, u, clicks[u == OPT_MOA][ball_p[BP_CCLICK] % 3], ball_p[BP_CFFP] != 0,
		   (uint16_t)ball_p[BP_CLO], (uint16_t)ball_p[BP_CHI]);
	return &custom;
}

#if CONFIG_BALLISTICS_SIM
const opt_reticle_t *ball_reticle(void)
{
	const opt_scope_t *s = ball_scope();
	uint8_t n = opt_reticle_count(s), i = (uint8_t)(ball_p[BP_RET] >= 0 && ball_p[BP_RET] < n ? ball_p[BP_RET] : 0);
	return &opt_reticles[s->reticles[i]];
}
#endif

// The standard atmosphere's pressure at an altitude, 0.1 hPa: a table every 250 m from -500 m, on a line between
static int32_t press_at(int32_t alt_m)
{
	static const uint16_t p[] = { 10741, 10437, 10132, 9840, 9546, 9264, 8988, 8722, 8456, 8200, 7950, 7708, 7469,
		7236, 7012, 6792, 6581, 6372, 6166, 5969, 5774, 5585, 5402, 5222, 5047, 4876, 4720 };
	int32_t i = (alt_m + 500) / 250, f = (alt_m + 500) % 250;
	if (alt_m < -500) {
		i = 0;
		f = 0;
	} else if (i >= (int32_t)(sizeof p / sizeof p[0]) - 1) {
		i = (int32_t)(sizeof p / sizeof p[0]) - 2;
		f = 250;
	}
	return p[i] + ((int32_t)p[i + 1] - p[i]) * f / 250;
}

// The weather sensor's reading when the profile takes the weather from it and one is there (docs/spec/weather.md 3)
static bool sensor(ui_weather_t *w)
{
#if CONFIG_WEATHER
	return ball_p[BP_WSRC] != 0 && ui_svc_weather(w);
#else
	(void)w;
	return false;
#endif
}

// The GPS has a fix: Coriolis takes its latitude (lat_from_gps), and the Latitude row says so
static bool gps_fix(void)
{
	ui_position_t pos;
	return ui_svc_position(&pos) && pos.fix;
}

// The latitude follows the GPS (docs/spec/ballistics.md 7): while it has a fix the profile's latitude is its, to a
// tenth of a degree, and without one stays the last. Moved only past 0.06 degree, so a fix wandering over a tenth's
// edge doesn't change it and store the profile again and again. True when the fix came or went since the last look
static bool lat_from_gps(void)
{
	static bool had;
	ui_position_t pos;
	bool fix = ui_svc_position(&pos) && pos.fix, came_or_went = fix != had;
	had = fix;
	int32_t d = fix ? pos.lat_e7 - (int32_t)ball_p[BP_LAT] * 1000000 : 0;
	if (d > 600000 || d < -600000) {
		ball_p[BP_LAT] = (int16_t)((pos.lat_e7 + (pos.lat_e7 < 0 ? -500000 : 500000)) / 1000000);
		ball_changed();
	}
	return came_or_went;
}

// Where a reading comes from: "Cable" (the instrument on the programming port), or the APRS station's call
static void source_text(sbuf_t *b, const ui_weather_t *w)
{
	if (w->from == UI_WX_APRS)
		sb_str(b, w->call);
	else
		sb_str(b, tr(TRX(BALL_VALUE_CABLE, "Cable")));
}

void ball_inputs(ball_rifle_t *r, ball_env_t *e)
{
	memset(r, 0, sizeof *r);
	memset(e, 0, sizeof *e);
	r->drag = (uint8_t)ball_p[BP_DRAG];
	r->bc = (uint16_t)(ball_p[BP_BC] * 10);
	r->mv_dms = (uint16_t)((int32_t)ball_p[BP_MV] * 3048 / 1000);
	r->weight_dgr = (uint16_t)ball_p[BP_WEIGHT];
	r->sight_mm10 = (uint16_t)(ball_value(BP_SIGHT) * 10);
	r->zero_m = (uint16_t)ball_value(BP_ZERO);
	r->mv_per_10c = (int16_t)((int32_t)ball_p[BP_TSENS] * 3048 / 1000);
	r->mv_temp_c10 = (int16_t)(ball_p[BP_MVTEMP] * 10);
#if CONFIG_BALLISTICS_SHOTGUN
	if (ball_shotgun()) {
		uint8_t sh = (uint8_t)ball_p[BP_SHOT];
		bool st = ball_p[BP_SHOTMAT] != 0;
		r->drag = sh == SHOT_SLUG ? BALL_G1 : BALL_SPHERE;
		r->bc = shot_bc(sh, st);
		r->mv_dms = (uint16_t)((uint32_t)shot_fps(sh, st, ball_p[BP_SHELL] != 0, (uint16_t)ball_p[BP_PAYLOAD]) * 3048u /
					1000u);
		r->weight_dgr = (uint16_t)(shot_mass_ug(sh, st) * 10u / 64799u);
		r->mv_per_10c = 0;
	}
#endif
	if (!ball_shotgun() && ball_p[BP_SPIN] && ball_p[BP_BLEN] > 0) {
		r->twist_left = ball_p[BP_TWHAND] != 0;
		r->twist_in100 = (uint16_t)(ball_p[BP_TWIST] * 10);
		r->length_in1000 = (uint16_t)((int32_t)ball_p[BP_BLEN] * 1000 / 254);	// 0.1 mm to 0.001 in
		r->diam_in1000 = (uint16_t)ball_p[BP_BDIA];
	}
	e->temp_c10 = (int16_t)(ball_p[BP_TEMP] * 10);
	e->press_hpa10 = (uint16_t)(ball_p[BP_PSRC] ? ball_p[BP_PRESS] : press_at(ball_p[BP_ALT]));
	e->rh = (uint8_t)ball_p[BP_RH];
	ui_weather_t w;
	if (sensor(&w)) {
		// What the sensor reads in place of the typed values, kept in the solver's range
		if (w.temp_c10 != INT16_MIN)
			e->temp_c10 = clamp16(w.temp_c10, -400, 600);
		if (w.press_hpa10 != 0)
			e->press_hpa10 = (uint16_t)clamp16(w.press_hpa10, 3000, 11000);
		if (w.rh10 != 0xFFFFu)
			e->rh = (uint8_t)((w.rh10 > 1000u ? 1000u : w.rh10 + 5u) / 10u);
	}
	e->incline_d10 = (int16_t)(ball_p[BP_INCL] * 10);
	e->zones = (uint8_t)ball_p[BP_ZONES];
	for (uint8_t z = 0; z < e->zones && z < BALL_ZONES; z++) {
		static const uint8_t base[3] = { BP_W1S, BP_W2S, BP_W3S };
		e->wind[z].speed_dms = (uint16_t)ball_p[base[z]];
		e->wind[z].from_deg = (uint16_t)(ball_p[base[z] + 1] % 12 * 30);
		e->wind[z].until_m = z < 2 ? (uint16_t)ball_p[base[z] + 2] : 0;
	}
	if (ball_p[BP_CORI]) {
		e->coriolis = true;
		e->azimuth_d10 = (uint16_t)(ball_p[BP_BEAR] * 10);
		e->lat_e7 = (int32_t)ball_p[BP_LAT] * 1000000;	// the GPS's while it has a fix (lat_from_gps)
	}
}

static ball_point_t main_pt;
static bool main_ok;
#define DOPE_MAX	40		// the chart's rows
_Static_assert(DOPE_MAX == 40, "the chart's note, BALL_BODY_DOPE_MAX, says 40 rows");
static struct {
	uint16_t m;
	int32_t up_urad, wind_urad;	// the corrections: up, right
	uint16_t fps, ftlb, tof_ms;
	bool ok;
} dope[DOPE_MAX];
static uint8_t dope_n;
static bool dope_capped;		// the ranges asked for go past DOPE_MAX rows: the chart says so at its end
static bool dope_want;			// the chart is on show: solve it too

bool ball_main(ball_point_t *p)
{
	*p = main_pt;
	return main_ok;
}

uint32_t ball_fps(uint32_t mm_s)
{
	return (uint32_t)(((uint64_t)mm_s * 1000 + 152400) / 304800);
}

uint32_t ball_ftlb(uint32_t joule)
{
	return (joule * 7376 + 5000) / 10000;
}

int32_t ball_clicks(int32_t urad)
{
	const opt_scope_t *s = ball_scope();
	int32_t m = opt_urad_to_m(urad, s->unit);
	return m >= 0 ? (m + s->click_m / 2) / s->click_m : -((-m + s->click_m / 2) / s->click_m);
}

void ball_sb_angle(sbuf_t *b, int32_t urad, bool unit)
{
	const opt_scope_t *s = ball_scope();
	int32_t m = opt_urad_to_m(urad < 0 ? -urad : urad, s->unit);
	sb_u32(b, (uint32_t)(m + 50) / 1000u, 1);
	sb_chr(b, '.');
	sb_u32(b, (uint32_t)(m + 50) / 100u % 10u, 1);
	if (unit)
		sb_str(b, s->unit == OPT_MOA ? " MOA" : " mil");
}

static void solve_main(void)
{
	ball_rifle_t r;
	ball_env_t e;
	ball_inputs(&r, &e);
	uint16_t m = (uint16_t)ball_p[BP_RANGE];
	main_ok = ball_solve(&r, &e, &m, 1, &main_pt) && main_pt.ok;
}

// The solved points' room: the dope chart's, lent to the simulator (both solve in the tick, one at a time)
static uint16_t rs_buf[DOPE_MAX];
static ball_point_t pts_buf[DOPE_MAX];

ball_point_t *ball_points(uint16_t **ranges)
{
	*ranges = rs_buf;
	return pts_buf;
}

static void solve_dope(void)
{
	uint16_t *rs = rs_buf;
	ball_point_t *pts = pts_buf;
	ball_rifle_t r;
	ball_env_t e;
	ball_inputs(&r, &e);
	// From and To either way round: the ranges between them, nearest first
	int32_t lo = ball_p[BP_DFROM], hi = ball_p[BP_DTO];
	if (lo > hi) {
		int32_t t = lo;
		lo = hi;
		hi = t;
	}
	uint8_t n = 0;
	int32_t m = lo;
	for (; m <= hi && n < DOPE_MAX; m += ball_p[BP_DSTEP])
		rs[n++] = (uint16_t)m;
	dope_capped = m <= hi;
	dope_n = 0;
	if (n == 0 || !ball_solve(&r, &e, rs, n, pts))
		return;
	for (uint8_t i = 0; i < n; i++) {
		dope[i].m = rs[i];
		dope[i].ok = pts[i].ok;
		dope[i].up_urad = ball_urad(pts[i].drop_mm, rs[i]);
		dope[i].wind_urad = ball_urad(pts[i].drift_mm, rs[i]);
		dope[i].fps = (uint16_t)ball_fps(pts[i].vel_mms);
		dope[i].ftlb = (uint16_t)ball_ftlb(pts[i].energy_j);
		dope[i].tof_ms = (uint16_t)(pts[i].tof_us / 1000u);
	}
	dope_n = n;
}

#if CONFIG_BALLISTICS_SIM
bool ball_shot(uint16_t range_m, ball_point_t *at, uint16_t chrono_m, ball_point_t *at_chrono)
{
	ball_rifle_t r;
	ball_env_t e;
	ball_inputs(&r, &e);
	uint16_t rs[2] = { chrono_m, range_m };
	static ball_point_t pts[2];
	bool two = chrono_m != 0 && chrono_m < range_m;
	if (!ball_solve(&r, &e, two ? rs : &rs[1], two ? 2 : 1, pts))
		return false;
	*at = pts[two ? 1 : 0];
	if (at_chrono != NULL)
		*at_chrono = pts[0];
	return at->ok;
}

// Night vision shows the reticle only where it lights up: on that range only scopes with an illuminated reticle
static bool scope_ok(int16_t i)
{
	return ball_p[BP_THEME] != TH_NIGHT || i >= OPT_SCOPES || (opt_scopes[i].flags & OPT_ILLUM);
}

// The night range with a scope whose reticle doesn't light: the first one that does, said so
static void night_scope(void)
{
	if (scope_ok(ball_p[BP_SCOPE]))
		return;
	for (int16_t i = 0; i < OPT_SCOPES; i++)
		if (opt_scopes[i].flags & OPT_ILLUM) {
			ball_p[BP_SCOPE] = i;
			ball_p[BP_RET] = 0;
			break;
		}
	ui_toast(tr(TRX(BALL_TOAST_NIGHT_SCOPE, "Night vision: scope with a lit reticle")));
}
#endif

// --- Picking a value from a list (SCR_BALL_PICK, arg: PK_*) ---

// A pistol's calibres; a rifle takes the rest but the pistol-only ones
static bool cal_pistol(uint8_t c)
{
	return c == AMMO_CAL_9MM || c == AMMO_CAL_45ACP || c == AMMO_CAL_22LR || c == AMMO_CAL_22WMR;
}

static bool cal_fits(uint8_t c, int16_t gun)
{
	return gun == GUN_PISTOL ? cal_pistol(c) : c != AMMO_CAL_9MM && c != AMMO_CAL_45ACP;
}

// The calibre picker's list: the firearm's calibres in AMMO_CAL_* order (out), how many
static uint8_t cal_list(uint8_t *out)
{
	uint8_t n = 0;
	for (uint8_t c = 0; c < AMMO_CALS; c++)
		if (cal_fits(c, ball_p[BP_GUN]))
			out[n++] = c;
	return n;
}

static uint16_t pick_count(void)
{
	uint8_t n, cals[AMMO_CALS];
	switch (ui_frame()->arg) {
	case PK_CAL:
		return cal_list(cals);
	case PK_GUN:
		return GUN_TYPES;
	case PK_LOAD:
		ammo_first((uint8_t)ball_p[BP_CAL], &n);
		return n;
#if CONFIG_BALLISTICS_SIM
	case PK_SCOPE:
		return OPT_SCOPES + 1u;
	case PK_RET:
		return opt_reticle_count(ball_scope());
	case PK_TARGET:
		return TG_COUNT;
#endif
	default:
		return 0;
	}
}

static const char *pick_name(uint16_t i)
{
	uint8_t n, cals[AMMO_CALS];
	switch (ui_frame()->arg) {
	case PK_CAL:
		n = cal_list(cals);
		return ammo_cal_names[cals[i < n ? i : 0]];
	case PK_GUN:
		return tr(gun_names[gun_order[i % GUN_TYPES]]);
	case PK_LOAD:
		return ammo_loads[ammo_first((uint8_t)ball_p[BP_CAL], &n) + i].name;
#if CONFIG_BALLISTICS_SIM
	case PK_SCOPE:
		return i < OPT_SCOPES ? opt_scopes[i].name : tr(TRX(BALL_VALUE_CUSTOM_SCOPE, "Custom scope"));
	case PK_RET:
		return opt_reticles[ball_scope()->reticles[i]].name;
	case PK_TARGET:
		return tr(ball_target_names[i % TG_COUNT]);
#endif
	default:
		return "";
	}
}

static int16_t pick_now(void)
{
	uint8_t n, cals[AMMO_CALS];
	switch (ui_frame()->arg) {
	case PK_CAL:
		n = cal_list(cals);
		for (uint8_t k = 0; k < n; k++)
			if (cals[k] == ball_p[BP_CAL])
				return k;
		return -1;
	case PK_GUN:
		for (uint8_t k = 0; k < GUN_TYPES; k++)
			if (gun_order[k] == ball_p[BP_GUN])
				return k;
		return -1;
	case PK_LOAD:
		return ball_p[BP_LOAD] < 0 ? -1 : (int16_t)(ball_p[BP_LOAD] - ammo_first((uint8_t)ball_p[BP_CAL], &n));
	case PK_SCOPE:
		return ball_p[BP_SCOPE];
	case PK_RET:
		return ball_p[BP_RET];
	default:
		return ball_p[BP_TARGET];
	}
}

// A factory load: its BC, drag model, weight, and its velocity where the maker gives one (an air rifle's stays)
static void load_apply(int16_t i)
{
	ball_p[BP_LOAD] = i;
	if (i < 0)
		return;
	const ammo_t *a = &ammo_loads[i];
	ball_p[BP_BC] = (int16_t)(a->bc / 10);
	ball_p[BP_DRAG] = a->drag;
	ball_p[BP_WEIGHT] = (int16_t)a->weight_dgr;
	if (a->mv_dms != 0)
		ball_p[BP_MV] = (int16_t)(((uint32_t)a->mv_dms * 1000 + 1524) / 3048);
}

#if CONFIG_BALLISTICS_SIM
// The first scope in the table with these flags (the pistol's sights, the shotgun's bead), else -1
static int16_t scope_with(uint16_t flags, uint16_t not)
{
	for (int16_t k = 0; k < OPT_SCOPES; k++)
		if ((opt_scopes[k].flags & flags) == flags && !(opt_scopes[k].flags & not))
			return k;
	return -1;
}
#endif

// A firearm type set: a calibre it takes (its first load) if the one set isn't; its own sights (a pistol's, the
// shotgun's bead; a rifle's the default scope if it had either: with the simulator's scopes); a zero, a sight height
// and a range to suit (a pistol's 25 m and 15 mm, a rifle's 100 m and 45 mm, when they were the other's)
static void gun_set(uint8_t g)
{
	uint8_t n;
	ball_p[BP_GUN] = g;
	if (g != GUN_SHOTGUN && !cal_fits((uint8_t)ball_p[BP_CAL], g)) {
		uint8_t c = g == GUN_PISTOL ? AMMO_CAL_9MM : 0;
		ball_p[BP_CAL] = c;
		ball_p[BP_BDIA] = (int16_t)cal_dia[c];
		load_apply((int16_t)ammo_first(c, &n));
	}
#if CONFIG_BALLISTICS_SIM
	uint16_t f = ball_scope()->flags;
	int16_t want = ball_p[BP_SCOPE];
	if (g == GUN_PISTOL)
		want = scope_with(OPT_IRON, OPT_BEAD);
	else if (g == GUN_SHOTGUN)
		want = scope_with(OPT_BEAD, 0);
	else if (f & OPT_IRON)
		want = defs[BP_SCOPE].def;		// a rifle off a pistol's sights or the bead: the default scope
	if (want >= 0 && want != ball_p[BP_SCOPE]) {
		ball_p[BP_SCOPE] = want;
		ball_p[BP_RET] = 0;
		const opt_scope_t *s = ball_scope();
		ball_p[BP_MAG] = clamp16(ball_p[BP_MAG], (int16_t)s->mag_lo10, (int16_t)s->mag_hi10);
	}
#endif
	if (g == GUN_PISTOL) {
		if (ball_p[BP_RANGE] > 50)
			ball_p[BP_RANGE] = 25;
		if (ball_p[BP_ZERO] > 50)
			ball_p[BP_ZERO] = 25;
		if (ball_p[BP_SIGHT] > 30)
			ball_p[BP_SIGHT] = 15;
	}
	if (g == GUN_RIFLE) {
		if (ball_p[BP_ZERO] < 50)
			ball_p[BP_ZERO] = 100;
		if (ball_p[BP_SIGHT] < 30)
			ball_p[BP_SIGHT] = 45;
	}
	if (g == GUN_SHOTGUN) {
		if (ball_p[BP_ZERO] > 50)
			ball_p[BP_ZERO] = 35;
		if (ball_p[BP_RANGE] > 80)
			ball_p[BP_RANGE] = 30;
	}
}

static void pick_item(uint16_t i, ui_item_t *it)
{
	str_copy(it->label, sizeof it->label, pick_name(i));
	if ((int16_t)i == pick_now())
		it->flags |= UI_ITEM_TEMP;
#if CONFIG_BALLISTICS_SIM
	if (ui_frame()->arg == PK_SCOPE && !scope_ok((int16_t)i))
		it->flags |= UI_ITEM_DIM;
#endif
	if (ui_frame()->arg == PK_LOAD) {
		uint8_t n;
		const ammo_t *a = &ammo_loads[ammo_first((uint8_t)ball_p[BP_CAL], &n) + i];
		sbuf_t b;
		sb_init(&b, it->value, sizeof it->value);
		sb_str(&b, a->drag == BALL_G7 ? "G7 ." : "G1 .");
		sb_u32(&b, a->bc / 10u, 3);
	}
}

static void pick_select(uint16_t i, bool hold)
{
	(void)hold;
	uint8_t n;
	uint8_t cals[AMMO_CALS];
	switch (ui_frame()->arg) {
	case PK_CAL: {
		n = cal_list(cals);
		uint8_t c = cals[i < n ? i : 0];
		if (ball_p[BP_CAL] != c) {
			ball_p[BP_CAL] = c;
			ball_p[BP_BDIA] = (int16_t)cal_dia[c];
			load_apply((int16_t)ammo_first(c, &n));
		}
		// then its load
		ball_changed();
		ui_pop();
		ui_push(SCR_BALL_PICK, PK_LOAD);
		return;
	}
	case PK_GUN:
		// a type, then its cartridge (a shotgun's shot is on its page)
		gun_set(gun_order[i % GUN_TYPES]);
		ball_changed();
		ui_pop();
		if (ball_p[BP_GUN] != GUN_SHOTGUN)
			ui_push(SCR_BALL_PICK, PK_CAL);
		return;
	case PK_LOAD:
		load_apply((int16_t)(ammo_first((uint8_t)ball_p[BP_CAL], &n) + i));
		break;
#if CONFIG_BALLISTICS_SIM
	case PK_SCOPE: {
		if (!scope_ok((int16_t)i)) {
			ui_toast(tr(TRX(BALL_TOAST_NOT_LIT, "No lit reticle: not for night vision")));
			return;
		}
		ball_p[BP_SCOPE] = (int16_t)i;
		ball_p[BP_RET] = 0;
		const opt_scope_t *s = ball_scope();
		ball_p[BP_MAG] = clamp16(ball_p[BP_MAG], (int16_t)s->mag_lo10, (int16_t)s->mag_hi10);
		if ((s->flags & OPT_BEAD) && ball_p[BP_GUN] != GUN_SHOTGUN) {
			gun_set(GUN_SHOTGUN);		// a shotgun's bead: a shotgun
			ui_toast(tr(TRX(BALL_TOAST_BEAD, "Bead: the pattern centered at 37 m")));
		} else if ((s->flags & (OPT_IRON | OPT_BEAD)) == OPT_IRON && ball_p[BP_GUN] != GUN_PISTOL) {
			gun_set(GUN_PISTOL);		// a pistol's sights: a pistol (9 mm unless it has one)
			ui_toast(tr(TRX(BALL_TOAST_IRONS, "Pistol sights: 25 m zero, top of the post")));
		}
		break;
	}
	case PK_RET:
		ball_p[BP_RET] = (int16_t)i;
		break;
	case PK_TARGET:
		ball_p[BP_TARGET] = (int16_t)i;
		if (vehicle(ball_p[BP_TARGET]) && quarter(ball_p[BP_FACING]))
			ball_p[BP_FACING] = FC_BROADSIDE;
		break;
#endif
	default:
		break;
	}
	ball_changed();
	ui_pop();
}

static void pick_enter(void)
{
	int16_t now = pick_now();
	ui_frame()->focus = now > 0 ? (uint16_t)now : 0;
}

static const char *pick_title(void)
{
	static const tr_id_t t[PK_COUNT] = { TRX(BALL_TITLE_CALIBRE, "Calibre"), TRX(BALL_TITLE_LOAD, "Load"),
		TRX(BALL_TITLE_SCOPE, "Scope"), TRX(BALL_TITLE_RETICLE, "Reticle"), TRX(BALL_TITLE_TARGET, "Target"),
		TRX(BALL_TITLE_FIREARM, "Firearm") };
	return tr(t[ui_frame()->arg % PK_COUNT]);
}

const ui_scr_def_t ui_ball_pick_screen = {
	.name = "ball-pick", .flags = SF_LIST, .hint = TRX(BALL_HINT_PICK, "OK pick  Back"),
	.count = pick_count, .item = pick_item, .select = pick_select, .enter = pick_enter, .title = pick_title,
};

// --- The rows of the calculator's screens: a value (BP_*) or one of these ---

enum {
	RW_RIFLE = 0x80, RW_WEATHER, RW_WIND, RW_SCOPE, RW_DOPE, RW_SIM, RW_MARK, RW_FROM_MAP, RW_GPS_ALT, RW_SHOW,
	RW_CORI, RW_SENSOR, RW_WX_HOST, RW_WX_APRS,
};

// The main page: what changes shot to shot first (the range), the set-up pages, the chart, then the extras
static const uint8_t rows_main[] = { BP_RANGE, RW_RIFLE, RW_WEATHER, RW_WIND, BP_INCL, RW_SCOPE, RW_DOPE,
#if CONFIG_BALLISTICS_SIM
	RW_SIM,
#endif
	RW_CORI,
#if CONFIG_NAVIGATE
	RW_MARK, RW_FROM_MAP,
#endif
};
#if CONFIG_BALLISTICS_SHOTGUN
static const uint8_t rows_shotgun[] = { BP_GUN, BP_SHOT, BP_PAYLOAD, BP_SHOTMAT, BP_SHELL, BP_CHOKE, BP_SIGHT,
	BP_ZERO };
#endif
static const uint8_t rows_rifle[] = { BP_GUN, BP_CAL, BP_LOAD, BP_BC, BP_DRAG, BP_MV, BP_WEIGHT, BP_SIGHT, BP_ZERO, BP_SPIN,
	BP_TWIST, BP_TWHAND, BP_BLEN, BP_BDIA, BP_TSENS, BP_MVTEMP };
static const uint8_t rows_pistol[] = { BP_GUN, BP_CAL, BP_LOAD, BP_BC, BP_DRAG, BP_MV, BP_WEIGHT, BP_SIGHT, BP_ZERO,
	BP_TSENS, BP_MVTEMP };
#if CONFIG_WEATHER
// Where the weather comes from and what the sensor reads first, then which readings the radio takes (the instrument on
// the cable, APRS stations'): the typed values under them are what is used without one. Whether our beacons send it
// is Tools > APRS's Send weather
static const uint8_t rows_weather[] = { BP_WSRC, RW_SENSOR, RW_WX_HOST, RW_WX_APRS, BP_TEMP, BP_PSRC, BP_ALT,
	BP_PRESS, BP_RH, RW_GPS_ALT };
#else
static const uint8_t rows_weather[] = { BP_TEMP, BP_PSRC, BP_ALT, BP_PRESS, BP_RH, RW_GPS_ALT };
#endif
static const uint8_t rows_cori[] = { BP_CORI, BP_BEAR, BP_LAT };
static const uint8_t rows_wind[] = { BP_ZONES, BP_W1S, BP_W1D, BP_W1U, BP_W2S, BP_W2D, BP_W2U, BP_W3S, BP_W3D };
#if CONFIG_BALLISTICS_SIM
static const uint8_t rows_scope[] = { BP_SCOPE, BP_RET, BP_MAG, BP_CUNIT, BP_CCLICK, BP_CFFP, BP_CLO, BP_CHI };
#else
static const uint8_t rows_scope[] = { BP_CUNIT, BP_CCLICK };	// the turrets: the scope's unit and its click
#endif
static const uint8_t rows_dopeset[] = { RW_SHOW, BP_DFROM, BP_DSTEP, BP_DTO };
#if CONFIG_BALLISTICS_SIM
static const uint8_t rows_simmenu[] = { BP_TARGET, BP_FACING, BP_RIDER, BP_THEME, BP_FLAGS, BP_RANGE, BP_AUTODIAL,
	BP_FLASHER, BP_CHRONO, BP_CHRONO_M, BP_GROUP, BP_MAG, BP_RET, BP_SHOTCALL };
#endif

static const uint8_t *rows_of(uint8_t *n)
{
	switch (ui_frame()->scr) {
	case SCR_BALL_RIFLE:
#if CONFIG_BALLISTICS_SHOTGUN
		if (ball_shotgun()) {
			*n = sizeof rows_shotgun;
			return rows_shotgun;
		}
#endif
		if (ball_p[BP_GUN] == GUN_PISTOL) {
			*n = sizeof rows_pistol;
			return rows_pistol;
		}
		*n = sizeof rows_rifle;
		return rows_rifle;
	case SCR_BALL_WEATHER:
		*n = sizeof rows_weather;
		return rows_weather;
	case SCR_BALL_WIND:
		*n = sizeof rows_wind;
		return rows_wind;
	case SCR_BALL_CORI:
		*n = sizeof rows_cori;
		return rows_cori;
	case SCR_BALL_SCOPE:
		*n = sizeof rows_scope;
		return rows_scope;
	case SCR_BALL_DOPESET:
		*n = sizeof rows_dopeset;
		return rows_dopeset;
#if CONFIG_BALLISTICS_SIM
	case SCR_SCOPE_MENU:
		*n = sizeof rows_simmenu;
		return rows_simmenu;
#endif
	default:
		*n = sizeof rows_main;
		return rows_main;
	}
}

static uint16_t rows_count(void)
{
	uint8_t n;
	rows_of(&n);
	return n;
}

// The value being changed: its row's value (BP_*), what it is now, and whether digits have been typed
static uint8_t ed_id = 0xFF;
static int32_t ed_v;
static bool ed_typed;

// A product's name, then shorter where the row has less room: without the maker's first word, then its next two
// words, then nothing (font.h's text alternates)
static void sb_name_alts(sbuf_t *b, const char *name)
{
	const char *rest = strchr(name, ' ');
	sb_str(b, TEXT_ALT_OPEN);
	sb_str(b, name);
	if (rest != NULL) {
		rest++;
		sb_str(b, TEXT_ALT_NEXT);
		sb_str(b, rest);
		const char *two = strchr(rest, ' ');
		two = two != NULL ? strchr(two + 1, ' ') : NULL;
		if (two != NULL) {
			sb_str(b, TEXT_ALT_NEXT);
			for (const char *c = rest; c < two; c++)
				sb_chr(b, *c);
		}
	}
	sb_str(b, TEXT_ALT_NEXT TEXT_ALT_CLOSE);
}

static void value_text(sbuf_t *b, uint8_t id, int32_t v)
{
	const bp_def_t *d = &defs[id];
	switch (id) {
	case BP_CAL:
		sb_str(b, ammo_cal_names[ball_p[BP_CAL]]);
		return;
	case BP_LOAD:
#if CONFIG_BALLISTICS_SHOTGUN
		if (ball_shotgun()) {		// the shotgun's load: "#4 Lead 32 g", "00 buck x9", "Slug"
			uint8_t sh = (uint8_t)ball_p[BP_SHOT] % SHOT_COUNT;
			sb_str(b, shot_names[sh]);
			if (sh < SHOT_BUCK00) {
				sb_chr(b, ' ');
				sb_str(b, tr(metal_names[ball_p[BP_SHOTMAT] & 1]));
				sb_chr(b, ' ');
				sb_u32(b, (uint32_t)ball_p[BP_PAYLOAD], 1);
				sb_str(b, " g");
			}
			return;
		}
#endif
		if (ball_p[BP_LOAD] < 0)
			sb_str(b, tr(TRX(BALL_VALUE_OWN_LOAD, "Own load")));
		else
			sb_name_alts(b, ammo_loads[ball_p[BP_LOAD]].name);
		return;
#if CONFIG_BALLISTICS_SIM
	case BP_SCOPE:
		if (ball_p[BP_SCOPE] < OPT_SCOPES)
			sb_name_alts(b, opt_scopes[ball_p[BP_SCOPE]].name);
		else
			sb_str(b, tr(TRX(BALL_VALUE_CUSTOM_SCOPE, "Custom scope")));
		return;
	case BP_RET:
		sb_str(b, ball_reticle()->name);
		return;
	case BP_TARGET:
		sb_str(b, tr(ball_target_names[ball_p[BP_TARGET] % TG_COUNT]));
		return;
#endif
	case BP_DRAG:
		sb_str(b, tr(drag_names[v & 1]));
		return;
	case BP_TWHAND:
		sb_str(b, tr(hand_names[v & 1]));
		return;
	case BP_PSRC:
		sb_str(b, tr(psrc_names[v & 1]));
		return;
#if CONFIG_WEATHER
	case BP_WSRC: {
		// Sensor with a reading: where it comes from
		ui_weather_t w;
		if ((v & 1) && ui_svc_weather(&w))
			source_text(b, &w);
		else
			sb_str(b, tr(wsrc_names[v & 1]));
		return;
	}
#endif
	case BP_CUNIT:
		sb_str(b, tr(unit_names[v & 1]));
		return;
	case BP_CCLICK:
		// in the turrets' unit: "0.1 mil", "1/4 MOA"
		sb_str(b, ball_p[BP_CUNIT] ? tr(click_moa[v % 3]) : tr(click_mil[v % 3]));
		return;
#if CONFIG_BALLISTICS_SIM
	case BP_CFFP:
		sb_str(b, tr(plane_names[v & 1]));
		return;
	case BP_THEME:
		sb_str(b, tr(theme_names[v % TH_COUNT]));
		return;
	case BP_FACING:
		sb_str(b, tr(facing_names[v % FC_COUNT]));
		return;
	case BP_RIDER:
		sb_str(b, tr(rider_names[v % RD_COUNT]));
		return;
	case BP_FLAGS:
		sb_str(b, tr(flag_names[v % FL_COUNT]));
		return;
	case BP_AUTODIAL:
		sb_str(b, tr(dial_names[v & 1]));
		return;
#endif
	case BP_GUN:
		sb_str(b, tr(gun_names[(uint16_t)v % GUN_COUNT]));
		return;
#if CONFIG_BALLISTICS_SHOTGUN
	case BP_SHOT:
		sb_str(b, shot_names[v % SHOT_COUNT]);
		return;
	case BP_SHOTMAT:
		sb_str(b, tr(metal_names[v & 1]));
		return;
	case BP_SHELL:
		sb_str(b, tr(shell_names[v & 1]));
		return;
	case BP_CHOKE:
		sb_str(b, tr(choke_names[v % CHOKE_COUNT]));
		return;
#endif
	case BP_W1D:
	case BP_W2D:
	case BP_W3D:
		sb_u32(b, (uint32_t)v, 1);
		sb_str(b, tr(TRX(BALL_VALUE_OCLOCK, " o'clock")));
		return;
	case BP_TWIST:
		sb_str(b, "1:");
		break;
	case BP_LAT:
		sb_fixed(b, v < 0 ? -v : v, 1);
		sb_str(b, v < 0 ? DEG " S" : DEG " N");
		return;
	default:
		if (d->kind == K_ENUM) {
			sb_str(b, tr(on_off[v & 1]));
			return;
		}
		break;
	}
	if (id == BP_BLEN && v == 0 && ed_id != id) {
		sb_str(b, TR(VALUE_NOT_SET, "Not set"));
		return;
	}
	if ((id == BP_INCL || id == BP_TSENS) && v > 0)
		sb_chr(b, '+');
	sb_fixed(b, v, d->dec);
	sb_str(b, d->unit);
}

// The scope's power as the simulator shows it, kept in the scope's range
static void mag_clamp(void)
{
	const opt_scope_t *s = ball_scope();
	ball_p[BP_MAG] = clamp16(ball_p[BP_MAG], (int16_t)s->mag_lo10, (int16_t)s->mag_hi10);
}

// A row not in use with the values above it: dimmed (it can still be changed)
static bool row_dim(uint8_t id)
{
	bool custom_scope = !CONFIG_BALLISTICS_SIM || ball_p[BP_SCOPE] >= OPT_SCOPES;	// without models, always
	ui_weather_t w;
	if ((id == BP_TEMP || id == BP_PSRC || id == BP_ALT || id == BP_PRESS || id == BP_RH) && sensor(&w)) {
		// a typed value the sensor's reading replaces now
		if ((id == BP_TEMP && w.temp_c10 != INT16_MIN) || (id == BP_RH && w.rh10 != 0xFFFFu) ||
		    (id != BP_TEMP && id != BP_RH && w.press_hpa10 != 0))
			return true;
	}
	switch (id) {
	case BP_BEAR:
		return !ball_p[BP_CORI];
	case BP_TWIST:
	case BP_TWHAND:
	case BP_BLEN:
	case BP_BDIA:
		return !ball_p[BP_SPIN];
	case BP_MVTEMP:
		return ball_p[BP_TSENS] == 0;
	case BP_ALT:
		return ball_p[BP_PSRC] != 0;
	case BP_PRESS:
		return ball_p[BP_PSRC] == 0;
	case BP_LAT:
		return !ball_p[BP_CORI];
	case BP_W2S:
	case BP_W2D:
	case BP_W1U:
		return ball_p[BP_ZONES] < 2;
	case BP_W2U:
	case BP_W3S:
	case BP_W3D:
		return ball_p[BP_ZONES] < 3;
	case BP_CUNIT:
	case BP_CCLICK:
	case BP_CFFP:
	case BP_CLO:
	case BP_CHI:
		return !custom_scope;
	case BP_MAG:
		return (ball_scope()->flags & OPT_FIXED) != 0;
	case BP_RET:
		return opt_reticle_count(ball_scope()) < 2;
	case BP_ZERO:
	case BP_SIGHT:
		return ball_value(id) != ball_p[id];	// the sight's own
	case BP_AUTODIAL:
		return (ball_scope()->flags & (OPT_LRF | OPT_DOT | OPT_IRON)) != 0;	// no turrets to dial
	case BP_CHRONO_M:
		return !ball_p[BP_CHRONO];
#if CONFIG_BALLISTICS_SIM
	case BP_FLASHER:
		return ball_p[BP_TARGET] != TG_GONG && ball_p[BP_TARGET] != TG_IPSC;
	case BP_RIDER:
		return !vehicle(ball_p[BP_TARGET]);	// someone aboard a vehicle only
#endif
	default:
		return false;
	}
}

static void rows_item(uint16_t i, ui_item_t *it)
{
	uint8_t n;
	const uint8_t *rows = rows_of(&n);
	if (i >= n)
		return;
	uint8_t id = rows[i];
	sbuf_t b, vb;
	sb_init(&b, it->label, sizeof it->label);
	sb_init(&vb, it->value, sizeof it->value);
	if (i < 10)
		item_num_set(it, (uint16_t)(i + 1u));
	if (id < BP_COUNT) {
		sb_str(&b, tr(defs[id].name));
		value_text(&vb, id, id == ed_id ? ed_v : ball_value(id));
		if (id == BP_LAT && id != ed_id && gps_fix()) {
			sb_str(&vb, ", ");
			sb_str(&vb, tr(TRX(WORD_GPS, "GPS")));
		}
		if (id == ed_id) {
			if (ed_typed)
				sb_chr(&vb, '_');
			it->flags |= UI_ITEM_EDIT;
		} else if (row_dim(id)) {
			it->flags |= UI_ITEM_DIM;
		}
		return;
	}
	ball_point_t p;
	switch (id) {
	case RW_RIFLE:
		sb_str(&b, tr(TRX(BALL_ROW_FIREARM, "Firearm")));
		value_text(&vb, BP_LOAD, 0);
		break;
	case RW_WEATHER: {
		sb_str(&b, tr(TRX(BALL_ROW_WEATHER, "Weather")));
		ui_weather_t w;
		if (sensor(&w) && w.temp_c10 != INT16_MIN) {
			// the sensor's, and where it comes from: "Cable, 22.6°C", "ZL1ABC-13, 15.0°C"
			source_text(&vb, &w);
			sb_str(&vb, ", ");
			sb_fixed(&vb, w.temp_c10, 1);
			sb_str(&vb, DEG "C");
			break;
		}
		value_text(&vb, BP_TEMP, ball_p[BP_TEMP]);
		sb_str(&vb, ", ");
		if (ball_p[BP_PSRC]) {
			value_text(&vb, BP_PRESS, ball_p[BP_PRESS]);
		} else {
			value_text(&vb, BP_ALT, ball_p[BP_ALT]);
		}
		break;
	}
#if CONFIG_WEATHER
	case RW_SENSOR: {
		// What the sensor reads, "22.6° 59% 1012hPa", or that it reads nothing, as the row's whole text (under
		// Weather from, it needs no name: with one it doesn't fit a row). OK does nothing
		ui_weather_t w;
		if (!ui_svc_weather(&w)) {
			sb_str(&b, tr(TRX(BALL_VALUE_NO_READING, "No reading")));
			it->flags |= UI_ITEM_DIM;
			break;
		}
		const char *sep = "";
		if (w.temp_c10 != INT16_MIN) {
			sb_fixed(&b, w.temp_c10, 1);
			sb_str(&b, DEG);
			sep = " ";
		}
		if (w.rh10 != 0xFFFFu) {
			sb_str(&b, sep);
			sb_u32(&b, (w.rh10 + 5u) / 10u, 1);
			sb_str(&b, "%");
			sep = " ";
		}
		if (w.press_hpa10 != 0) {
			sb_str(&b, sep);
			sb_u32(&b, (w.press_hpa10 + 5u) / 10u, 1);
			sb_str(&b, "hPa");
		}
		if (!ball_p[BP_WSRC])
			it->flags |= UI_ITEM_DIM;	// read, not used
		break;
	}
	case RW_WX_HOST: {
		// The instrument on the programming cable's readings (a bridge's): taken, and used first while fresh
		aprs_cfg_t c;
		ui_svc_aprs_cfg(&c);
		sb_str(&b, tr(TRX(BALL_ROW_CABLE_WEATHER, "Cable weather")));
		sb_str(&vb, tr(on_off[c.wx_host ? 1 : 0]));
		break;
	}
	case RW_WX_APRS: {
		// APRS stations' weather: any station's, our callsign's (any SSID), none
		aprs_cfg_t c;
		ui_svc_aprs_cfg(&c);
		sb_str(&b, tr(TRX(BALL_ROW_APRS_WEATHER, "APRS weather")));
		if (c.wx_heard == WEATHER_APRS_OFF) {
			sb_str(&vb, tr(on_off[0]));
		} else if (c.wx_heard == WEATHER_APRS_MINE) {
			aprs_view_t v;
			if (ui_svc_aprs_view(&v) && v.call[0] != '\0') {
				char *dash = strchr(v.call, '-');
				if (dash != NULL)
					*dash = '\0';	// the callsign without our SSID: any of ours counts
				sb_str(&vb, v.call);
			} else {
				sb_str(&vb, tr(TRX(BALL_VALUE_MINE, "Mine")));
			}
		} else {
			sb_str(&vb, tr(TRX(BALL_VALUE_ALL, "All")));
		}
		break;
	}
#endif
	case RW_WIND:
		sb_str(&b, tr(TRX(BALL_ROW_WIND, "Wind")));
		if (ball_p[BP_W1S] == 0 && ball_p[BP_ZONES] == 1) {
			sb_str(&vb, tr(TRX(BALL_VALUE_NO_WIND, "None")));
		} else {
			value_text(&vb, BP_W1S, ball_p[BP_W1S]);
			sb_chr(&vb, ' ');
			value_text(&vb, BP_W1D, ball_p[BP_W1D]);
			if (ball_p[BP_ZONES] > 1)
				sb_str(&vb, " +");
		}
		break;
	case RW_SCOPE:
#if CONFIG_BALLISTICS_SIM
		sb_str(&b, tr(TRX(BALL_ROW_SCOPE_MENU, "Scope")));
		value_text(&vb, BP_SCOPE, 0);
#else
		// the turrets: "MRAD 0.1", "MOA 1/4"
		sb_str(&b, tr(TRX(BALL_ROW_TURRETS_MENU, "Turrets")));
		{
			static const char *const click[2][3] = { { "0.1", "0.05", "0.2" }, { "1/4", "1/8", "1/2" } };
			value_text(&vb, BP_CUNIT, ball_p[BP_CUNIT]);
			sb_chr(&vb, ' ');
			sb_str(&vb, click[ball_p[BP_CUNIT] & 1][ball_p[BP_CCLICK] % 3]);
		}
#endif
		break;
	case RW_DOPE:
		sb_str(&b, tr(TRX(BALL_ROW_DOPE, "Dope chart")));
		sb_u32(&vb, (uint32_t)ball_p[BP_DFROM], 1);
		sb_chr(&vb, '-');
		sb_u32(&vb, (uint32_t)ball_p[BP_DTO], 1);
		sb_str(&vb, " m");
		break;
#if CONFIG_BALLISTICS_SIM
	case RW_SIM:
		sb_str(&b, tr(TRX(BALL_ROW_GO_SHOOT, "Go shoot")));
		sb_str(&vb, tr(ball_target_names[ball_p[BP_TARGET] % TG_COUNT]));
		break;
#endif
	case RW_CORI:
		// "Off", or the bearing it's worked out for: "On, 45°"
		sb_str(&b, tr(TRX(BALL_ROW_CORIOLIS_MENU, "Coriolis")));
		if (ball_p[BP_CORI]) {
			sb_str(&vb, tr(on_off[1]));
			sb_str(&vb, ", ");
			value_text(&vb, BP_BEAR, ball_p[BP_BEAR]);
		} else {
			sb_str(&vb, tr(on_off[0]));
		}
		break;
	case RW_MARK:
		sb_str(&b, tr(TRX(BALL_ROW_MARK, "Mark target on map")));
		break;
	case RW_FROM_MAP:
		sb_str(&b, tr(TRX(BALL_ROW_FROM_MAP, "Range from map")));
		break;
	case RW_GPS_ALT:
		sb_str(&b, tr(TRX(BALL_ROW_GPS_ALT, "Altitude from GPS")));
		break;
	case RW_SHOW:
		sb_str(&b, tr(TRX(BALL_ROW_SHOW_CHART, "Show the chart")));
		break;
	}
	(void)p;
}

// A value set: what follows from it, then the solutions again
static void set_value(uint8_t id, int32_t v)
{
	const bp_def_t *d = &defs[id];
	if (id == BP_BEAR)
		v = (v % 360 + 360) % 360;
	ball_p[id] = clamp16(v, d->lo, d->hi);
	switch (id) {
	case BP_BC:
	case BP_DRAG:
	case BP_WEIGHT:
		ball_p[BP_LOAD] = -1;	// the factory load's figures changed: its own now
		break;
	case BP_MV:
		if (ball_p[BP_LOAD] >= 0 && ammo_loads[ball_p[BP_LOAD]].mv_dms != 0)
			ball_p[BP_LOAD] = -1;
		break;
	case BP_CUNIT:
	case BP_CLO:
	case BP_CHI:
		if (ball_p[BP_CHI] < ball_p[BP_CLO])
			ball_p[id == BP_CLO ? BP_CHI : BP_CLO] = ball_p[id];
		mag_clamp();
		break;
	case BP_MAG:
		mag_clamp();
		break;
#if CONFIG_BALLISTICS_SIM
	case BP_THEME:
		night_scope();
		mag_clamp();
		break;
#endif
	}
	ball_changed();
}

#if CONFIG_NAVIGATE
static uint8_t mark_step;	// marking a target: 1 the target asked for, 2 the shot too (it waits for the first)
static int32_t mark_lat, mark_lon;
static uint32_t mark_ms;

// The target where the range and bearing put it from here (the range along the slope: its level part on the map)
static void mark_target(void)
{
	ui_position_t pos;
	if (!ui_svc_position(&pos) || !pos.fix) {
		ui_toast(tr(TRX(BALL_TOAST_NO_FIX, "Needs a GPS fix")));
		return;
	}
	int32_t level_dm = (int32_t)ball_p[BP_RANGE] * 10 * nav_cos_q14(ball_p[BP_INCL]) / 16384;
	int32_t east = level_dm * nav_sin_q14(ball_p[BP_BEAR]) / 16384, north = level_dm * nav_cos_q14(ball_p[BP_BEAR]) /
		16384;
	nav_move(pos.lat_e7, pos.lon_e7, east, north, &mark_lat, &mark_lon);
	static char name[12];
	sbuf_t b;
	sb_init(&b, name, sizeof name);
	sb_str(&b, "Tgt ");
	sb_u32(&b, (uint32_t)ball_p[BP_RANGE], 1);
	sb_chr(&b, 'm');
	if (ui_svc_nav_mark_sym(false, mark_lat, mark_lon, name, NAV_SYM_TARGET) == 0) {
		ui_toast(tr(TRX(BALL_TOAST_MARK_FAILED, "Couldn't mark the target")));
		return;
	}
	mark_step = 2;
	mark_ms = ui_st.now_ms;
	ui_toast(tr(TRX(BALL_TOAST_MARKED, "Target and shot marked on the map")));
}

// The shot's place, once the target's mark is stored (one mark at a time)
static void mark_tick(uint32_t now)
{
	if (mark_step != 2)
		return;
	if (ui_svc_nav_mark_sym(true, 0, 0, "Shot", NAV_SYM_SHOT) != 0 || now - mark_ms > 5000u)
		mark_step = 0;
}

// The newest target on the map: its range (along the slope) and bearing from here
static nav_wpt_t found;
static bool found_any;
static bool find_target(const nav_wpt_t *w, void *ctx)
{
	(void)ctx;
	if (w->symbol == NAV_SYM_TARGET && (!found_any || w->time > found.time || w->number > found.number)) {
		found = *w;
		found_any = true;
	}
	return true;
}

static void range_from_map(void)
{
	ui_position_t pos;
	if (!ui_svc_position(&pos) || !pos.fix) {
		ui_toast(tr(TRX(BALL_TOAST_NO_FIX, "Needs a GPS fix")));
		return;
	}
	found_any = false;
	ui_svc_nav_wpt_each(find_target, NULL);
	if (!found_any) {
		ui_toast(tr(TRX(BALL_TOAST_NO_TARGET, "No target marked on the map")));
		return;
	}
	uint32_t level = nav_distance_m(pos.lat_e7, pos.lon_e7, found.lat, found.lon);
	int32_t c = nav_cos_q14(ball_p[BP_INCL]);
	ball_p[BP_RANGE] = clamp16((int32_t)((int64_t)level * 16384 / (c > 0 ? c : 1)), defs[BP_RANGE].lo,
				   defs[BP_RANGE].hi);
	ball_p[BP_BEAR] = (int16_t)(nav_bearing(pos.lat_e7, pos.lon_e7, found.lat, found.lon) % 360u);
	ball_changed();
	ui_toast(tr(TRX(BALL_TOAST_FROM_MAP, "Range and bearing from the map")));
}
#endif

static void rows_select(uint16_t i, bool hold)
{
	(void)hold;
	uint8_t n;
	const uint8_t *rows = rows_of(&n);
	if (i >= n)
		return;
	uint8_t id = rows[i];
	if (ed_id != 0xFF) {
		set_value(ed_id, ed_v);
		ed_id = 0xFF;
		ui_dirty();
		return;
	}
	if (id < BP_COUNT) {
		const bp_def_t *d = &defs[id];
		if (d->kind == K_PICK) {
			ui_push(SCR_BALL_PICK, (uint16_t)d->lo);
		} else if (d->kind == K_ENUM) {
			int16_t v = ball_p[id] >= d->hi ? d->lo : ball_p[id] + 1;
#if CONFIG_BALLISTICS_SIM
			while (id == BP_FACING && vehicle(ball_p[BP_TARGET]) && quarter(v))
				v++;		// a vehicle from the side, head on or from behind only
#endif
			set_value(id, v);
		} else if (id == BP_LAT && gps_fix()) {
			ui_toast(tr(TRX(BALL_TOAST_LAT_GPS, "Latitude from the GPS")));	// it would take it back at once
			return;
		} else {
			ed_id = id;
			ed_v = ball_p[id];
			ed_typed = false;
		}
		ui_dirty();
		return;
	}
	switch (id) {
	case RW_RIFLE:
		ui_push(SCR_BALL_RIFLE, 0);
		break;
	case RW_WEATHER:
		ui_push(SCR_BALL_WEATHER, 0);
		break;
	case RW_WIND:
		ui_push(SCR_BALL_WIND, 0);
		break;
	case RW_SCOPE:
		ui_push(SCR_BALL_SCOPE, 0);
		break;
	case RW_DOPE:
		ui_push(SCR_BALL_DOPESET, 0);
		break;
#if CONFIG_BALLISTICS_SIM
	case RW_SIM:
		ui_push(SCR_SCOPE, 0);
		break;
#endif
	case RW_CORI:
		ui_push(SCR_BALL_CORI, 0);
		break;
	case RW_SHOW:
		ui_push(SCR_BALL_DOPE, 0);
		break;
#if CONFIG_WEATHER
	case RW_WX_HOST:
	case RW_WX_APRS: {
		// Stored with APRS's settings: Home, Tools > Weather, the beacons and every profile go by them
		aprs_cfg_t c;
		ui_svc_aprs_cfg(&c);
		if (id == RW_WX_HOST) {
			c.wx_host = !c.wx_host;
		} else {
			c.wx_heard = (uint8_t)((c.wx_heard + 1u) % WEATHER_APRS_COUNT);	// all, ours, none
		}
		ui_svc_aprs_set_cfg(&c);
		ui_dirty();
		break;
	}
#endif
	case RW_GPS_ALT: {
		ui_position_t pos;
		if (ui_svc_position(&pos) && pos.fix && pos.alt_ok) {
			set_value(BP_ALT, pos.alt_m);
			set_value(BP_PSRC, 0);
			ui_toast(tr(TRX(BALL_TOAST_ALT_SET, "Altitude set from GPS")));
		} else {
			ui_toast(tr(TRX(BALL_TOAST_NO_ALT, "No GPS altitude yet")));
		}
		break;
	}
#if CONFIG_NAVIGATE
	case RW_MARK:
		mark_target();
		break;
	case RW_FROM_MAP:
		range_from_map();
		break;
#endif
	}
}

// Changing a number: digits type it in from the right, Up and Down step it to the next multiple of its step, * its
// sign, OK keeps it, Back drops it
static bool rows_key(const input_event_t *ev)
{
	if (ed_id == 0xFF)
		return false;
	const bp_def_t *d = &defs[ed_id];
	bool press = ev->gesture == GESTURE_PRESS || ev->gesture == GESTURE_REPEAT;
	if (ev->action == ACT_BACK && ev->gesture == GESTURE_PRESS) {
		ed_id = 0xFF;
		ui_dirty();
		return true;
	}
	if (ev->action >= ACT_DIGIT_0 && ev->action <= ACT_DIGIT_9 && ev->gesture == GESTURE_PRESS) {
		int32_t dgt = ev->action - ACT_DIGIT_0, neg = ed_v < 0;
		int32_t mag = ed_typed ? (neg ? -ed_v : ed_v) * 10 + dgt : dgt;
		if (mag <= 32767 && mag <= (d->hi > -d->lo ? d->hi : -d->lo) * 10)
			ed_v = neg && ed_typed ? -mag : mag;
		ed_typed = true;
		ui_dirty();
		return true;
	}
	if (ev->action == ACT_QUICK && ev->gesture == GESTURE_PRESS) {
		if (d->lo < 0)
			ed_v = -ed_v;
		ui_dirty();
		return true;
	}
	int step = 0;
	if (ev->action == ACT_ENC_STEP)
		step = ev->value > 0 ? 1 : ev->value < 0 ? -1 : 0;
	else if (press && (ev->action == ACT_NAV_UP || ev->action == ACT_NAV_RIGHT))
		step = 1;
	else if (press && (ev->action == ACT_NAV_DOWN || ev->action == ACT_NAV_LEFT))
		step = -1;
	if (step != 0) {
		// to the next multiple of the step that way: a typed 315 m goes up to 320 and down to 300, not 335 and 295
		int32_t s = d->step, q = ed_v / s;
		if (ed_v % s != 0 && ed_v < 0)
			q--;	// floored: the multiple at or under it
		ed_v = step > 0 ? (q + 1) * s : q * s == ed_v ? (q - 1) * s : q * s;
		if (ed_id == BP_BEAR)
			ed_v = (ed_v % 360 + 360) % 360;
		ed_v = clamp16(ed_v, d->lo, d->hi);
		ed_typed = false;
		ui_dirty();
		return true;
	}
	return false;	// OK: rows_select keeps it
}

static const char *rows_hint(void)
{
	if (ed_id != 0xFF)
		return defs[ed_id].lo < 0 ? tr(TRX(BALL_HINT_EDIT_SIGN, "0-9 type  Up Down  * -  OK set")) :
			tr(TRX(BALL_HINT_EDIT, "0-9 type  Up Down  OK set  Back"));
	return tr(TRX(BALL_HINT_ROWS, "OK change  Back"));
}

// Leaving a screen drops a change not kept
static void rows_enter(void)
{
	ed_id = 0xFF;
	ball_load();
}

// The solution at the range, over the rows, as what to dial: "Up 1.4 mil = 14 clicks" (or the hold over, past the
// turret's travel), the wind's the same way ("Left 0.3 mil = 3 clicks", "No wind to dial"), then the bullet there:
// its speed and energy
static void sb_dial(sbuf_t *b, int32_t urad, int32_t clicks, tr_id_t way)
{
	sb_str(b, tr(way));
	ball_sb_angle(b, urad, true);
	sb_str(b, " = ");
	sb_u32(b, (uint32_t)(clicks < 0 ? -clicks : clicks), 1);
	sb_str(b, clicks == 1 || clicks == -1 ? tr(TRX(BALL_BODY_CLICK, " click")) : tr(TRX(BALL_BODY_CLICKS_WORD, " clicks")));
}

static const char *main_body(void)
{
	static char text[140];
	sbuf_t b;
	sb_init(&b, text, sizeof text);
	ball_point_t p;
	if (!ball_main(&p)) {
		sb_str(&b, tr(TRX(BALL_BODY_OUT_OF_REACH, "Out of reach: check the range and the load")));
		return text;
	}
	uint16_t m = (uint16_t)ball_p[BP_RANGE];
	int32_t up = ball_urad(p.drop_mm, m), wind = ball_urad(p.drift_mm, m);
	int32_t cu = ball_clicks(up), cw = ball_clicks(wind);
	const opt_scope_t *s = ball_scope();
	int32_t limit = s->dial_t ? s->dial_t : s->elev_t / 2;	// tenths of the unit above the zero
	if (opt_urad_to_m(up, s->unit) > limit * 100) {
		sb_str(&b, tr(TRX(BALL_BODY_HOLD_OVER, "Hold over ")));	// past the turret's travel
		ball_sb_angle(&b, up, true);
	} else {
		sb_dial(&b, up, cu, up >= 0 ? TRX(BALL_BODY_DIAL_UP, "Up ") : TRX(BALL_BODY_DIAL_DOWN, "Down "));
	}
	sb_chr(&b, '\n');
	if (cw == 0)
		sb_str(&b, tr(TRX(BALL_BODY_NO_WIND_DIAL, "No wind to dial")));
	else
		sb_dial(&b, wind, cw, wind < 0 ? TRX(BALL_BODY_DIAL_LEFT, "Left ") : TRX(BALL_BODY_DIAL_RIGHT, "Right "));
	sb_chr(&b, '\n');
	sb_u32(&b, ball_fps(p.vel_mms), 1);
	sb_str(&b, " fps  ");
	sb_u32(&b, ball_ftlb(p.energy_j), 1);
	sb_str(&b, " ft-lb");
	return text;
}

const ui_scr_def_t ui_ball_screen = {
	.name = "ballistics", .flags = SF_LIST | SF_NUMBERED | SF_HINT_FN, .prefix = TRX(BALL_TITLE, "Ballistics"),
	.hint_fn = rows_hint, .count = rows_count, .item = rows_item, .select = rows_select, .key = rows_key,
	.enter = rows_enter, .body = main_body,
};

const ui_scr_def_t ui_ball_rifle_screen = {
	.name = "ball-rifle", .flags = SF_LIST | SF_NUMBERED | SF_HINT_FN, .prefix = TRX(BALL_TITLE_FIREARM, "Firearm"),
	.hint_fn = rows_hint, .count = rows_count, .item = rows_item, .select = rows_select, .key = rows_key,
	.enter = rows_enter,
};

const ui_scr_def_t ui_ball_weather_screen = {
	.name = "ball-weather", .flags = SF_LIST | SF_NUMBERED | SF_HINT_FN,
	.prefix = TRX(BALL_TITLE_WEATHER, "Weather"), .hint_fn = rows_hint, .count = rows_count, .item = rows_item,
	.select = rows_select, .key = rows_key, .enter = rows_enter,
};

const ui_scr_def_t ui_ball_wind_screen = {
	.name = "ball-wind", .flags = SF_LIST | SF_NUMBERED | SF_HINT_FN, .prefix = TRX(BALL_TITLE_WIND, "Wind"),
	.hint_fn = rows_hint, .count = rows_count, .item = rows_item, .select = rows_select, .key = rows_key,
	.enter = rows_enter,
};

const ui_scr_def_t ui_ball_scope_screen = {
#if CONFIG_BALLISTICS_SIM
	.name = "ball-scope", .flags = SF_LIST | SF_NUMBERED | SF_HINT_FN, .prefix = TRX(BALL_TITLE_SCOPE, "Scope"),
#else
	.name = "ball-scope", .flags = SF_LIST | SF_NUMBERED | SF_HINT_FN, .prefix = TRX(BALL_TITLE_TURRETS, "Turrets"),
#endif
	.hint_fn = rows_hint, .count = rows_count, .item = rows_item, .select = rows_select, .key = rows_key,
	.enter = rows_enter,
};

const ui_scr_def_t ui_ball_dopeset_screen = {
	.name = "ball-dope-set", .flags = SF_LIST | SF_NUMBERED | SF_HINT_FN,
	.prefix = TRX(BALL_TITLE_DOPE, "Dope chart"), .hint_fn = rows_hint, .count = rows_count, .item = rows_item,
	.select = rows_select, .key = rows_key, .enter = rows_enter,
};

#if CONFIG_BALLISTICS_SIM
const ui_scr_def_t ui_scope_menu_screen = {
	.name = "scope-menu", .flags = SF_LIST | SF_NUMBERED | SF_HINT_FN,
	.prefix = TRX(BALL_TITLE_SIM_MENU, "Simulator"), .hint_fn = rows_hint, .count = rows_count, .item = rows_item,
	.select = rows_select, .key = rows_key, .enter = rows_enter,
};
#endif

const ui_scr_def_t ui_ball_cori_screen = {
	.name = "ball-coriolis", .flags = SF_LIST | SF_NUMBERED | SF_HINT_FN,
	.prefix = TRX(BALL_TITLE_CORIOLIS, "Coriolis"), .hint_fn = rows_hint, .count = rows_count, .item = rows_item,
	.select = rows_select, .key = rows_key, .enter = rows_enter,
};

// --- The dope chart: a row a range; the elevation, and with a wind entered its correction, in the scope's unit (the
// clicks are the shooter's sum); the speed and energy there ---

enum { DC_RANGE, DC_UP, DC_WIND, DC_FPS, DC_FTLB, DC_N };
#define DOPE_GAP	4	// pixels at least between two columns
#define DOPE_EDGE	2	// and at each side

static uint16_t dope_top;

static void dope_enter(void)
{
	dope_want = true;
	dope_top = 0;
	solved_serial = 0;	// solve it at the next tick
}

// A wind entered: a zone in use with a speed. With none the chart leaves the wind's column out
static bool wind_entered(void)
{
	static const uint8_t speed[3] = { BP_W1S, BP_W2S, BP_W3S };
	for (int z = 0; z < ball_p[BP_ZONES] && z < 3; z++) {
		if (ball_p[speed[z]] != 0)
			return true;
	}
	return false;
}

// An angle that shows as more than 0.0 in the scope's unit (ball_sb_angle's tenth)
static bool angle_shows(int32_t urad)
{
	return (opt_urad_to_m(urad < 0 ? -urad : urad, ball_scope()->unit) + 50) / 100 != 0;
}

static const char *dope_head(uint8_t c)
{
	switch (c) {
	case DC_RANGE:
		return "m";
	case DC_UP:
		return ball_scope()->unit == OPT_MOA ? "MOA" : "mil";
	case DC_WIND:
		return tr(TRX(BALL_HEAD_WIND, "wind"));
	case DC_FPS:
		return "fps";
	default:
		return "ft-lb";
	}
}

// A cell's text: "-" past where the bullet was followed; the elevation with "-" for down, the wind's with L or R
static void dope_cell(sbuf_t *b, uint8_t row, uint8_t c)
{
	const typeof(dope[0]) *d = &dope[row];
	if (c != DC_RANGE && !d->ok) {
		sb_chr(b, '-');
		return;
	}
	switch (c) {
	case DC_RANGE:
		sb_u32(b, d->m, 1);
		break;
	case DC_UP:
		if (d->up_urad < 0 && angle_shows(d->up_urad))
			sb_chr(b, '-');
		ball_sb_angle(b, d->up_urad, false);
		break;
	case DC_WIND:
		if (angle_shows(d->wind_urad))
			sb_chr(b, d->wind_urad < 0 ? 'L' : 'R');
		ball_sb_angle(b, d->wind_urad, false);
		break;
	case DC_FPS:
		sb_u32(b, d->fps, 1);
		break;
	default:
		sb_u32(b, d->ftlb, 1);
		break;
	}
}

// The columns shown, their right edges and the font: each column as wide as its widest text in the whole chart, its
// heading's too (so scrolling never moves them), right-aligned, the room left over shared out between them. A chart
// too wide for the small font takes the tiny one; too wide for that, it leaves out the energy, then the speed
static uint8_t dope_cols(uint8_t cols[DC_N], int right[DC_N], const font_t **font)
{
	const font_t *fonts[2] = { ui_layout.small, ui_layout.tiny };
	int w = gfx_width();
	uint8_t n = 0;
	cols[n++] = DC_RANGE;
	cols[n++] = DC_UP;
	if (wind_entered())
		cols[n++] = DC_WIND;
	cols[n++] = DC_FPS;
	cols[n++] = DC_FTLB;
	for (;;) {
		for (int fi = 0; fi < 2; fi++) {
			const font_t *f = fonts[fi];
			int need[DC_N], sum = 0;
			for (uint8_t k = 0; k < n; k++) {
				need[k] = gfx_text_width(f, dope_head(cols[k]));
				for (uint8_t r = 0; r < dope_n; r++) {
					static char buf[16];	// static: the UI task's stack is small
					sbuf_t b;
					sb_init(&b, buf, sizeof buf);
					dope_cell(&b, r, cols[k]);
					int tw = gfx_text_width(f, buf);
					if (tw > need[k])
						need[k] = tw;
				}
				sum += need[k];
			}
			int spare = w - 2 * DOPE_EDGE - sum;
			if (spare >= DOPE_GAP * (n - 1) || (fi == 1 && n <= 3)) {
				int gap = spare > 0 ? spare / (n - 1) : 0, x = DOPE_EDGE;
				for (uint8_t k = 0; k < n; k++) {
					x += need[k];
					right[k] = x;
					x += gap;
				}
				*font = f;
				return n;
			}
		}
		n--;
	}
}

// The chart's lines: a row a range, then the cap's note
static uint16_t dope_lines(void)
{
	return (uint16_t)(dope_n + (dope_capped && dope_n ? 1u : 0u));
}

static void dope_draw(void)
{
	const ui_layout_t *L = &ui_layout;
	static char buf[32];
	sbuf_t b;
	gfx_clear(ui_col.bg);
	int y = ui_draw_top(ui_view(), &ui_st, tr(TRX(BALL_TITLE_DOPE, "Dope chart")), NULL) + 2;
	uint8_t cols[DC_N];
	int right[DC_N];
	const font_t *f;
	uint8_t n = dope_cols(cols, right, &f);
	for (uint8_t k = 0; k < n; k++) {
		const char *h = dope_head(cols[k]);
		gfx_text(f, right[k] - gfx_text_width(f, h), y, h, ui_col.dim);
	}
	y += f->h;
	gfx_hline(0, y, gfx_width(), ui_col.line);
	y += 2;
	int rows = (L->hint_y - y) / f->h;
	if (dope_n == 0) {
		gfx_text(f, DOPE_EDGE, y, tr(TRX(BALL_BODY_WORKING, "Working it out...")), ui_col.dim);
	}
	uint16_t lines = dope_lines();
	if (dope_top + rows > lines)
		dope_top = (uint16_t)(lines > rows ? lines - rows : 0);
	for (int r = 0; r < rows && dope_top + r < lines; r++, y += f->h) {
		uint16_t i = (uint16_t)(dope_top + r);
		if (i >= dope_n) {
			// More ranges were asked for than the chart holds: a bigger step reaches To
			gfx_text(f, DOPE_EDGE, y, tr(TRX(BALL_BODY_DOPE_MAX, "40 rows at most")), ui_col.dim);
			continue;
		}
		const typeof(dope[0]) *d = &dope[i];
		color_t c = d->ok ? ui_col.fg : ui_col.dim;
		if (d->m == ball_p[BP_RANGE])
			c = ui_col.focus;
		for (uint8_t k = 0; k < n; k++) {
			sb_init(&b, buf, sizeof buf);
			dope_cell(&b, (uint8_t)i, cols[k]);
			gfx_text(f, right[k] - gfx_text_width(f, buf), y, buf, c);
		}
	}
	ui_draw_bottom(&ui_st, tr(TRX(BALL_HINT_DOPE, "Up Down scroll  Back")));
}

static bool dope_key(const input_event_t *ev)
{
	bool press = ev->gesture == GESTURE_PRESS || ev->gesture == GESTURE_REPEAT;
	if (press && ev->action == ACT_NAV_UP && dope_top > 0) {
		dope_top--;
		ui_dirty();
		return true;
	}
	if (press && ev->action == ACT_NAV_DOWN && dope_top + 1u < dope_lines()) {
		dope_top++;
		ui_dirty();
		return true;
	}
	if (ev->action == ACT_BACK && ev->gesture == GESTURE_PRESS)
		dope_want = false;	// and the list pops
	return false;
}

const ui_scr_def_t ui_ball_dope_screen = {
	.name = "ball-dope", .flags = 0, .prefix = TRX(BALL_TITLE_DOPE, "Dope chart"),
	.hint = TRX(BALL_HINT_DOPE, "Up Down scroll  Back"), .draw = dope_draw, .key = dope_key, .enter = dope_enter,
};

// --- The tick: the solutions after a change, the profile saved once the changes stop for a while ---

bool ui_ballistics_tick(uint32_t now)
{
	if (!loaded)
		return false;
	bool dirty = false;
	uint8_t scr = ui_frame()->scr;
	bool here = scr == SCR_BALL || scr == SCR_BALL_RIFLE || scr == SCR_BALL_WEATHER || scr == SCR_BALL_WIND ||
		    scr == SCR_BALL_SCOPE || scr == SCR_BALL_DOPESET || scr == SCR_BALL_DOPE || scr == SCR_SCOPE ||
		    scr == SCR_SCOPE_MENU || scr == SCR_BALL_PICK || scr == SCR_BALL_CORI;
	if (lat_from_gps() && scr == SCR_BALL_CORI)
		dirty = true;	// the Latitude row says GPS, or no longer
#if CONFIG_WEATHER
	// A new reading from the sensor, or none any more: the solutions again (nothing to save: the profile didn't change)
	static uint32_t wx_serial;
	ui_weather_t w;
	uint32_t ws = sensor(&w) ? w.serial | 0x80000000u : 0;	// 0: typed values
	if (ws != wx_serial) {
		wx_serial = ws;
		serial++;
		dirty = here;
	}
#endif
	if (here && solved_serial != serial) {
		solve_main();
		if (scr == SCR_BALL_DOPE || dope_want)
			solve_dope();
		solved_serial = serial;
		dirty = true;
	}
	if (save_due && (now - changed_ms > 3000u || !here) && save_now())
		save_due = false;
#if CONFIG_NAVIGATE
	mark_tick(now);
#endif
#if CONFIG_BALLISTICS_SIM
	if (scr == SCR_SCOPE && ui_scope_tick(now))
		dirty = true;
#endif
	return dirty;
}

#endif
