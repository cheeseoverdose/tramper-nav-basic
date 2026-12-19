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
#include "ballistics/compass.h"
#include "ballistics/live.h"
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
	[BP_BSRC] = { TRX(BALL_ROW_BEARING_FROM, "Bearing from"), 0, 1, 0, 1, 0, K_ENUM, "" },
	[BP_PROFILE] = { TRX(BALL_ROW_PROFILE, "Profile"), 0, UI_BALL_SLOTS, 0, 1, 0, K_NUM, "" },
};

static const tr_id_t on_off[2] = { TRN(VALUE_OFF, "Off"), TRN(VALUE_ON, "On") };
static const tr_id_t drag_names[2] = { TRX(BALL_VALUE_G1, "G1"), TRX(BALL_VALUE_G7, "G7") };
static const tr_id_t hand_names[2] = { TRX(BALL_VALUE_RIGHT, "Right"), TRX(BALL_VALUE_LEFT, "Left") };
static const tr_id_t psrc_names[2] = { TRX(BALL_VALUE_ALTITUDE, "Altitude"), TRX(BALL_VALUE_STATION, "Station") };
#if CONFIG_WEATHER
static const tr_id_t wsrc_names[2] = { TRX(BALL_VALUE_TYPED, "Typed"), TRX(BALL_VALUE_SENSOR, "Sensor") };
#endif
#if COMPASS_BUILT
static const tr_id_t bsrc_names[2] = { TRX(BALL_VALUE_TYPED, "Typed"), TRX(BALL_VALUE_COMPASS, "Compass") };
#endif
static const tr_id_t unit_names[2] = { TRX(BALL_VALUE_MRAD, "MRAD"), TRX(BALL_VALUE_MOA, "MOA") };
static const tr_id_t click_mil[3] = { TRX(BALL_VALUE_CLICK_MIL_TENTH, "0.1 mil"),
	TRX(BALL_VALUE_CLICK_MIL_HALF, "0.05 mil"), TRX(BALL_VALUE_CLICK_MIL_BIG, "0.2 mil") };
static const tr_id_t click_moa[3] = { TRX(BALL_VALUE_CLICK_MOA_QUARTER, "1/4 MOA"),
	TRX(BALL_VALUE_CLICK_MOA_EIGHTH, "1/8 MOA"), TRX(BALL_VALUE_CLICK_MOA_HALF, "1/2 MOA") };
#if CONFIG_BALLISTICS_SIM
static const tr_id_t plane_names[2] = { TRX(BALL_VALUE_SFP, "SFP"), TRX(BALL_VALUE_FFP, "FFP") };
#endif
// The firearm's type (BP_GUN), in its menu's order: a rifle and a pistol are one, the calibre and the load say which; the
// shotgun is the other where the build has it (only then is there a Type row)
static const tr_id_t gun_names[GUN_COUNT] = { [GUN_RIFLE] = TRX(BALL_VALUE_RIFLE, "Rifle or pistol"),
	[GUN_SHOTGUN] = TRX(BALL_VALUE_SHOTGUN, "Shotgun 12 ga") };
#define GUN_TYPES	(CONFIG_BALLISTICS_SHOTGUN ? GUN_COUNT : 1)	// ... the shotgun's in the build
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
static uint8_t rec_buf[UI_BALL_REC_MAX];	// a record read or made (the profile's, a saved one's): the UI task's alone
static uint32_t serial = 1, solved_serial;	// moves with each change; what the solutions were worked out for
static uint32_t dope_serial;			// what the chart was worked out for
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

#if CONFIG_BALL_PROFILES
static void book_read(void);
static void book_reset(void);
#endif

void ui_ballistics_reset(void)
{
	loaded = false;
#if CONFIG_BALL_PROFILES
	book_reset();
#endif
#if COMPASS_BUILT
	ball_live_reset();	// no computer watching, nothing published, till one asks
#endif
#if CONFIG_BALLISTICS_SIM
	ui_scope_changed();
#endif
}

// The picks made to agree, as a profile read takes them: a calibre the radio has, a firearm the build has, a scope on
// the list, a target, a load of the calibre (else one's own)
static void values_fix(int16_t *p)
{
	if (p[BP_CAL] < 0 || p[BP_CAL] >= AMMO_CALS)
		p[BP_CAL] = 0;
	// (a pistol, 2, from before rifles and pistols were one, is GUN_RIFLE now: its calibre, zero and sight stay)
	if (p[BP_GUN] < 0 || p[BP_GUN] >= GUN_COUNT || (!CONFIG_BALLISTICS_SHOTGUN && p[BP_GUN] == GUN_SHOTGUN))
		p[BP_GUN] = GUN_RIFLE;
	if (p[BP_SCOPE] < 0 || p[BP_SCOPE] > OPT_SCOPES)
		p[BP_SCOPE] = defs[BP_SCOPE].def;
	if (p[BP_TARGET] < 0 || p[BP_TARGET] >= TG_COUNT)
		p[BP_TARGET] = 0;
	if (p[BP_LOAD] >= AMMO_COUNT || (p[BP_LOAD] >= 0 && ammo_loads[p[BP_LOAD]].cal != p[BP_CAL]))
		p[BP_LOAD] = -1;
}

void ball_load(void)
{
	if (loaded)
		return;
	loaded = true;
	for (uint8_t i = 0; i < BP_COUNT; i++)
		ball_p[i] = defs[i].def;
	uint8_t *rec = rec_buf;
	uint16_t n = ui_svc_ballistics_load(rec, sizeof rec_buf);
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
	values_fix(ball_p);
#if CONFIG_BALL_PROFILES
	book_read();
#endif
	serial++;
}

_Static_assert(2 + 2 * BP_COUNT <= UI_BALL_REC_MAX, "the profile's record fits its store");

#define BALL_REC_VERSION	3	// the record's version byte (docs/spec/ballistics.md 4)

static bool save_now(void)
{
	uint8_t *rec = rec_buf;
	rec[0] = BALL_REC_VERSION;
	rec[1] = BP_COUNT;
	for (uint8_t i = 0; i < BP_COUNT; i++) {
		rec[2 + 2 * i] = (uint8_t)ball_p[i];
		rec[3 + 2 * i] = (uint8_t)((uint16_t)ball_p[i] >> 8);
	}
	return ui_svc_ballistics_save(rec, (uint16_t)(2 + 2 * BP_COUNT));
}

// --- Saved profiles (docs/spec/ballistics.md 4.2): the firearm, the scope and the dope chart's ranges under a name ---

#if CONFIG_BALL_PROFILES
#define BOOK_VERSION	1	// a saved profile's record: version, the name's length, the name, the count, then each value
				// as its index and the value, int16 little endian
// What a profile keeps: the firearm (a rifle's or a pistol's, the shotgun's), the scope, the dope chart's ranges, the
// rifle's group. Not the shot (range, incline), the weather, the wind, Coriolis or the simulator's targets
static const uint8_t book_values[] = { BP_GUN, BP_CAL, BP_LOAD, BP_BC, BP_DRAG, BP_MV, BP_WEIGHT, BP_SIGHT, BP_ZERO,
	BP_TSENS, BP_MVTEMP, BP_SPIN, BP_TWIST, BP_TWHAND, BP_BLEN, BP_BDIA, BP_SHOT, BP_PAYLOAD, BP_SHOTMAT, BP_SHELL,
	BP_CHOKE, BP_SCOPE, BP_RET, BP_MAG, BP_CUNIT, BP_CCLICK, BP_CFFP, BP_CLO, BP_CHI, BP_DFROM, BP_DSTEP, BP_DTO,
	BP_GROUP };
_Static_assert(3u + UI_BALL_NAME_MAX + 3u * sizeof book_values <= UI_BALL_REC_MAX, "a saved profile fits the record");

static char book_names[UI_BALL_SLOTS][UI_BALL_NAME_MAX + 1];	// each slot's name ("" free), as read
static uint32_t book_hash;	// the profile in use's values as loading it makes them: book_changed compares
static uint8_t book_serial;	// the codeplug settings' serial they were read at
static bool book_have;		// read once
// A write the store couldn't start (another was running): again each tick. One at a time
static struct {
	uint8_t op;		// 'S' the calculator's values, 'R' the record under its new name, 'D' removed (0: none)
	uint8_t slot;
	char name[UI_BALL_NAME_MAX + 1];
} book_wait;
static char book_edit[UI_BALL_NAME_MAX + 1];	// the name editor's text: a new profile's, a rename's
static uint8_t book_edit_slot;			// ... the slot renamed (0xFF: a new one)

// The values a profile keeps, hashed (FNV-1a over their int16s): what tells a change since it was loaded or saved
static uint32_t book_hash_of(const int16_t *p)
{
	uint32_t h = 2166136261u;
	for (size_t i = 0; i < sizeof book_values; i++) {
		uint16_t v = (uint16_t)p[book_values[i]];
		h = (h ^ (v & 0xFFu)) * 16777619u;
		h = (h ^ (uint32_t)(v >> 8)) * 16777619u;
	}
	return h;
}

static uint16_t book_rec(uint8_t *rec, const char *name, const int16_t *p)
{
	size_t nl = strnlen(name, UI_BALL_NAME_MAX);
	rec[0] = BOOK_VERSION;
	rec[1] = (uint8_t)nl;
	memcpy(&rec[2], name, nl);
	size_t n = 2u + nl;
	rec[n++] = (uint8_t)sizeof book_values;
	for (size_t i = 0; i < sizeof book_values; i++) {
		uint16_t v = (uint16_t)p[book_values[i]];
		rec[n++] = book_values[i];
		rec[n++] = (uint8_t)v;
		rec[n++] = (uint8_t)(v >> 8);
	}
	return (uint16_t)n;
}

// A record's name (false: not a saved profile's record)
static bool book_name_of(const uint8_t *rec, uint16_t n, char *name)
{
	if (n < 3u || rec[0] != BOOK_VERSION || rec[1] == 0 || rec[1] > UI_BALL_NAME_MAX || 2u + rec[1] >= n)
		return false;
	memcpy(name, &rec[2], rec[1]);
	name[rec[1]] = '\0';
	return true;
}

// A record's values onto p, as a profile read takes them (a number out of its range: its default; a value a profile
// doesn't keep: left out), then the picks made to agree. False: not a saved profile's record
static bool book_apply(const uint8_t *rec, uint16_t n, int16_t *p)
{
	char name[UI_BALL_NAME_MAX + 1];
	if (!book_name_of(rec, n, name))
		return false;
	uint16_t at = (uint16_t)(2u + rec[1]);
	uint8_t count = rec[at++];
	for (uint8_t k = 0; k < count && at + 3u <= n; k++, at += 3u) {
		uint8_t id = rec[at];
		int16_t v = (int16_t)(rec[at + 1u] | rec[at + 2u] << 8);
		if (memchr(book_values, id, sizeof book_values) == NULL)
			continue;
		const bp_def_t *d = &defs[id];
		p[id] = d->kind == K_PICK || (v >= d->lo && v <= d->hi) ? v : d->def;
	}
	values_fix(p);
	return true;
}

// The slots' names, and the profile in use's values as loading it makes them (to tell a change); one gone, none in
// use. Again whenever the codeplug's settings may read differently (a write landed, a codeplug written), but not while
// a write waits: the store is older than the screens then, and the write landing reads them again
static void book_read(void)
{
	if (book_wait.op != 0)
		return;
	book_have = true;
	book_serial = ui_svc_ball_book_serial();
	for (uint8_t s = 0; s < UI_BALL_SLOTS; s++) {
		uint16_t n = ui_svc_ball_book_load(s, rec_buf, sizeof rec_buf);
		if (!book_name_of(rec_buf, n, book_names[s]))
			book_names[s][0] = '\0';
	}
	int16_t in = ball_p[BP_PROFILE];
	if (in < 1 || in > UI_BALL_SLOTS)
		return;
	static int16_t p[BP_COUNT];	// (not on the UI task's stack: its deepest path has little to spare)
	memcpy(p, ball_p, sizeof p);
	uint16_t n = ui_svc_ball_book_load((uint8_t)(in - 1), rec_buf, sizeof rec_buf);
	if (!book_apply(rec_buf, n, p)) {
		ball_p[BP_PROFILE] = 0;
		ball_changed();
		return;
	}
	book_hash = book_hash_of(p);
}

static void book_reset(void)
{
	book_have = false;
	book_wait.op = 0;
}

static void book_check(void)
{
	if (!book_have || ui_svc_ball_book_serial() != book_serial)
		book_read();
}

// The profile in use changed since it was loaded or saved (false: none in use)
static bool book_changed(void)
{
	int16_t in = ball_p[BP_PROFILE];
	return in >= 1 && in <= UI_BALL_SLOTS && book_hash_of(ball_p) != book_hash;
}

// The write waiting, started when the store can: the calculator's values under the name, the record under its new
// name (its values as stored, a newer firmware's too), the record removed
static void book_flush(void)
{
	if (book_wait.op == 0)
		return;
	uint8_t s = book_wait.slot;
	uint16_t n = 0;
	if (book_wait.op == 'S') {
		n = book_rec(rec_buf, book_wait.name, ball_p);
	} else if (book_wait.op == 'R') {
		char old[UI_BALL_NAME_MAX + 1];
		n = ui_svc_ball_book_load(s, rec_buf, sizeof rec_buf);
		size_t nl = strnlen(book_wait.name, UI_BALL_NAME_MAX);
		if (!book_name_of(rec_buf, n, old) || n - (2u + rec_buf[1]) + 2u + nl > sizeof rec_buf) {
			book_wait.op = 0;	// gone, or too long to rename whole
			return;
		}
		uint16_t rest = (uint16_t)(n - (2u + rec_buf[1]));
		memmove(&rec_buf[2u + nl], &rec_buf[2u + rec_buf[1]], rest);
		memcpy(&rec_buf[2], book_wait.name, nl);
		rec_buf[1] = (uint8_t)nl;
		n = (uint16_t)(2u + nl + rest);
	}
	if (ui_svc_ball_book_save(s, rec_buf, n))
		book_wait.op = 0;
}

// The first free slot (-1: all 8 in use)
static int book_free(void)
{
	for (uint8_t s = 0; s < UI_BALL_SLOTS; s++)
		if (book_names[s][0] == '\0')
			return s;
	return -1;
}

enum { BOOK_OK, BOOK_EMPTY, BOOK_FULL, BOOK_BUSY };
// An operation, the radio's or the host's (4.2): 'S' the calculator's values saved into slot s (0-7) under name (""
// keeps the slot's), in use from now; 'L' slot s loaded (its values onto the calculator's), in use from now; 'R'
// renamed; 'D' deleted (none in use if it was). The names and the profile in use change at once, the write as the store
// can (book_flush). BOOK_EMPTY: no such profile (a new one's or a rename's name missing); BOOK_BUSY: another write still
// waits (again in a moment)
static uint8_t book_op(char op, uint8_t s, const char *name)
{
	if (s >= UI_BALL_SLOTS)
		return BOOK_EMPTY;
	book_flush();
	if (op != 'L' && book_wait.op != 0)
		return BOOK_BUSY;
	bool there = book_names[s][0] != '\0';
	if ((op != 'S' && !there) || ((op == 'R' || (op == 'S' && !there)) && name[0] == '\0'))
		return BOOK_EMPTY;
	switch (op) {
	case 'L': {
		uint16_t n = ui_svc_ball_book_load(s, rec_buf, sizeof rec_buf);
		if (!book_apply(rec_buf, n, ball_p))
			return BOOK_EMPTY;
		ball_p[BP_PROFILE] = (int16_t)(s + 1);
		book_hash = book_hash_of(ball_p);
		ball_changed();
		return BOOK_OK;
	}
	case 'S':
		if (name[0] != '\0')
			str_copy(book_names[s], sizeof book_names[s], name);
		ball_p[BP_PROFILE] = (int16_t)(s + 1);
		book_hash = book_hash_of(ball_p);
		ball_changed();
		break;
	case 'R':
		str_copy(book_names[s], sizeof book_names[s], name);
		break;
	default:	// 'D'
		book_names[s][0] = '\0';
		if (ball_p[BP_PROFILE] == s + 1) {
			ball_p[BP_PROFILE] = 0;
			ball_changed();
		}
		break;
	}
	book_wait.op = (uint8_t)op;
	book_wait.slot = s;
	str_copy(book_wait.name, sizeof book_wait.name, book_names[s]);
	book_flush();
	return BOOK_OK;
}

// "Saved Tikka 308": what an operation did, after prefix
static void book_said(sbuf_t *b, char op, uint8_t s, const char *gone)
{
	static const tr_id_t done[4] = { TRX(BALL_TOAST_BOOK_SAVED, "Saved "), TRX(BALL_TOAST_BOOK_LOADED, "Loaded "),
		TRX(BALL_TOAST_BOOK_RENAMED, "Renamed "), TRX(BALL_TOAST_BOOK_DELETED, "Deleted ") };
	const char *ops = "SLRD";
	sb_str(b, tr(done[(strchr(ops, op) - ops) & 3]));
	sb_str(b, op == 'D' ? gone : book_names[s]);
}

static tr_id_t book_why(uint8_t got)
{
	return got == BOOK_FULL ? TRX(BALL_TOAST_BOOK_FULL, "8 profiles at most: delete one first") :
	       got == BOOK_BUSY ? TRX(BALL_TOAST_BOOK_BUSY, "Still saving: try again") :
				  TRX(BALL_TOAST_BOOK_NONE, "No such profile");
}
#endif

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

// --- The bearing: typed, or the compass's (docs/spec/ballistics.md 7.1, 7.2) ---

// The navigation's north (Navigate > Settings > North): the calculator shows and takes bearings from it and keeps them
// true. True when it is magnetic; *var its variation, degrees east (what makes a magnetic bearing true; 0 otherwise)
static bool north_magnetic(int16_t *var)
{
#if CONFIG_NAVIGATE
	static nav_view_t v;	// static: the UI task's stack is small
	ui_svc_nav_view(&v);
	*var = v.set.magnetic ? v.set.variation : 0;
	return v.set.magnetic;
#else
	*var = 0;
	return false;
#endif
}

// A true bearing (degrees) as shown, and a shown one made true
static int32_t bear_shown(int32_t deg)
{
	int16_t var;
	north_magnetic(&var);
	return ((deg - var) % 360 + 360) % 360;
}

static int32_t bear_true(int32_t deg)
{
	int16_t var;
	north_magnetic(&var);
	return ((deg + var) % 360 + 360) % 360;
}

#if COMPASS_BUILT
enum { CP_NONE, CP_OK, CP_NO_VARIATION };

// The compass's heading, 0.1 degree in *deg10: CP_OK, true (a magnetic one made true by the navigation's variation,
// which it has only while its North is magnetic); CP_NO_VARIATION, a magnetic one as it came, with none to make it
// true; CP_NONE: no fresh heading
static uint8_t compass_now(uint16_t *deg10)
{
	ui_compass_t c;
	if (!ui_svc_compass(&c))
		return CP_NONE;
	int16_t var;
	*deg10 = c.deg10;
	if (c.true_north)
		return CP_OK;
	if (!north_magnetic(&var))
		return CP_NO_VARIATION;
	*deg10 = (uint16_t)((c.deg10 + 3600 + var * 10) % 3600);
	return CP_OK;
}
#endif

// The bearing in use, true, whole degrees: the compass's while the profile takes it from the compass and it has one,
// else the typed one. *compass (may be NULL): it is the compass's
static int16_t bearing_now(bool *compass)
{
	bool cp = false;
	int16_t deg = ball_p[BP_BEAR];
#if COMPASS_BUILT
	uint16_t d10;
	if (ball_p[BP_BSRC] && compass_now(&d10) == CP_OK) {
		cp = true;
		deg = (int16_t)((d10 + 5u) / 10u % 360u);
	}
#endif
	if (compass != NULL)
		*compass = cp;
	return deg;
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
	// Coriolis: both parts of the earth's turn, its sideways part from the latitude (the GPS's while it has a fix:
	// lat_from_gps), its up and down one (Eötvös's) from the bearing too
	e->coriolis = e->eotvos = ball_p[BP_CORI] != 0;
	e->lat_e7 = (int32_t)ball_p[BP_LAT] * 1000000;
	e->azimuth_d10 = (uint16_t)(bearing_now(NULL) * 10);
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

// What Coriolis does at the range (7.1): the solution with it less the one without (one of them the main solution),
// worked out in the tick for a profile (serial) while its page is open
static struct {
	uint32_t serial;
	bool ok;
	int32_t up_mm, right_mm;
} fx;

static void solve_effect(void)
{
	static ball_point_t p;	// static: the UI task's stack is small
	ball_rifle_t r;
	ball_env_t e;
	ball_inputs(&r, &e);
	bool on = e.coriolis;
	e.coriolis = e.eotvos = !on;
	uint16_t m = (uint16_t)ball_p[BP_RANGE];
	fx.ok = main_ok && ball_solve(&r, &e, &m, 1, &p) && p.ok;
	fx.up_mm = on ? main_pt.drop_mm - p.drop_mm : p.drop_mm - main_pt.drop_mm;
	fx.right_mm = on ? main_pt.drift_mm - p.drift_mm : p.drift_mm - main_pt.drift_mm;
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

#if CONFIG_BALLISTICS_SIM
// The calibres a pistol shoots (the simulator's pistol sights bring one)
static bool cal_pistol(uint8_t c)
{
	return c == AMMO_CAL_9MM || c == AMMO_CAL_45ACP || c == AMMO_CAL_22LR || c == AMMO_CAL_22WMR;
}
#endif

// The calibre picker lists every calibre, a rifle's and a pistol's alike, in AMMO_CAL_* order
static uint16_t pick_count(void)
{
	uint8_t n;
	switch (ui_frame()->arg) {
	case PK_CAL:
		return AMMO_CALS;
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
	uint8_t n;
	switch (ui_frame()->arg) {
	case PK_CAL:
		return ammo_cal_names[i % AMMO_CALS];
	case PK_GUN:
		return tr(gun_names[i % GUN_TYPES]);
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
	uint8_t n;
	switch (ui_frame()->arg) {
	case PK_CAL:
		return ball_p[BP_CAL];
	case PK_GUN:
		return ball_p[BP_GUN] < GUN_TYPES ? ball_p[BP_GUN] : -1;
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

// A firearm type set, the shotgun or a rifle or pistol (the shotgun's build): its own sights (the shotgun's bead; off it,
// the default scope: with the simulator's scopes), a zero, a sight height and a range to suit when they were the
// other's (the shotgun's 35 m; a rifle's 100 m and 45 mm). The same type again changes nothing
static void gun_set(uint8_t g)
{
	if (g == ball_p[BP_GUN])
		return;
	ball_p[BP_GUN] = g;
#if CONFIG_BALLISTICS_SIM
	int16_t want = ball_p[BP_SCOPE];
	if (g == GUN_SHOTGUN)
		want = scope_with(OPT_BEAD, 0);
	else if (ball_scope()->flags & OPT_BEAD)
		want = defs[BP_SCOPE].def;		// off the shotgun's bead: the default scope
	if (want >= 0 && want != ball_p[BP_SCOPE]) {
		ball_p[BP_SCOPE] = want;
		ball_p[BP_RET] = 0;
		const opt_scope_t *s = ball_scope();
		ball_p[BP_MAG] = clamp16(ball_p[BP_MAG], (int16_t)s->mag_lo10, (int16_t)s->mag_hi10);
	}
#endif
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

#if CONFIG_BALLISTICS_SIM
// The simulator's pistol sights picked: a rifle or pistol (off the shotgun), a pistol's cartridge (9 mm unless it has
// one), and a pistol's zero, sight height and range (25 m, 15 mm, under 50 m)
static void irons_set(void)
{
	uint8_t n;
	gun_set(GUN_RIFLE);
	if (!cal_pistol((uint8_t)ball_p[BP_CAL])) {
		ball_p[BP_CAL] = AMMO_CAL_9MM;
		ball_p[BP_BDIA] = (int16_t)cal_dia[AMMO_CAL_9MM];
		load_apply((int16_t)ammo_first(AMMO_CAL_9MM, &n));
	}
	if (ball_p[BP_RANGE] > 50)
		ball_p[BP_RANGE] = 25;
	if (ball_p[BP_ZERO] > 50)
		ball_p[BP_ZERO] = 25;
	if (ball_p[BP_SIGHT] > 30)
		ball_p[BP_SIGHT] = 15;
}
#endif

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

// A picker's choice as the profile stores it (a calibre, a firearm, a load's index or -1 for one's own, a scope, a
// reticle, a target): what the picker's OK does to the profile, for the radio's own picker and a setting from the
// host (7.4). False, the profile left as it is, when v isn't one of the picker's in this build
static bool pick_apply(uint8_t picker, int16_t v)
{
	uint8_t n;
	switch (picker) {
	case PK_CAL:
		if (v < 0 || v >= AMMO_CALS)
			return false;
		if (ball_p[BP_CAL] != v) {
			ball_p[BP_CAL] = v;
			ball_p[BP_BDIA] = (int16_t)cal_dia[v];
			load_apply((int16_t)ammo_first((uint8_t)v, &n));
		}
		return true;
	case PK_GUN:
		if (v < 0 || v >= GUN_TYPES)
			return false;
		gun_set((uint8_t)v);
		return true;
	case PK_LOAD: {
		int16_t first = (int16_t)ammo_first((uint8_t)ball_p[BP_CAL], &n);
		if (v != -1 && (v < first || v >= first + n))
			return false;
		load_apply(v);
		return true;
	}
#if CONFIG_BALLISTICS_SIM
	case PK_SCOPE: {
		if (v < 0 || v > OPT_SCOPES)
			return false;
		if (!scope_ok(v)) {
			ui_toast(tr(TRX(BALL_TOAST_NOT_LIT, "No lit reticle: not for night vision")));
			return false;
		}
		ball_p[BP_SCOPE] = v;
		ball_p[BP_RET] = 0;
		const opt_scope_t *s = ball_scope();
		ball_p[BP_MAG] = clamp16(ball_p[BP_MAG], (int16_t)s->mag_lo10, (int16_t)s->mag_hi10);
		if ((s->flags & OPT_BEAD) && ball_p[BP_GUN] != GUN_SHOTGUN) {
			gun_set(GUN_SHOTGUN);		// a shotgun's bead: a shotgun
			ui_toast(tr(TRX(BALL_TOAST_BEAD, "Bead: the pattern centered at 37 m")));
		} else if ((s->flags & (OPT_IRON | OPT_BEAD)) == OPT_IRON) {
			irons_set();			// a pistol's sights: a pistol's cartridge, zero and sight height
			ui_toast(tr(TRX(BALL_TOAST_IRONS, "Pistol sights: 25 m zero, top of the post")));
		}
		return true;
	}
	case PK_RET:
		if (v < 0 || v >= opt_reticle_count(ball_scope()))
			return false;
		ball_p[BP_RET] = v;
		return true;
	case PK_TARGET:
		if (v < 0 || v >= TG_COUNT)
			return false;
		ball_p[BP_TARGET] = v;
		if (vehicle(ball_p[BP_TARGET]) && quarter(ball_p[BP_FACING]))
			ball_p[BP_FACING] = FC_BROADSIDE;
		return true;
#endif
	default:
		return false;
	}
}

static void pick_select(uint16_t i, bool hold)
{
	(void)hold;
	uint8_t n;
	switch (ui_frame()->arg) {
	case PK_CAL:
		pick_apply(PK_CAL, (int16_t)(i % AMMO_CALS));
		// then its load
		ball_changed();
		ui_pop();
		ui_push(SCR_BALL_PICK, PK_LOAD);
		return;
	case PK_GUN:
		// a type, then its cartridge (a shotgun's shot is on its page)
		pick_apply(PK_GUN, (int16_t)(i % GUN_TYPES));
		ball_changed();
		ui_pop();
		if (ball_p[BP_GUN] != GUN_SHOTGUN)
			ui_push(SCR_BALL_PICK, PK_CAL);
		return;
	case PK_LOAD:
		pick_apply(PK_LOAD, (int16_t)(ammo_first((uint8_t)ball_p[BP_CAL], &n) + i));
		break;
	default:
		if (!pick_apply((uint8_t)ui_frame()->arg, (int16_t)i))
			return;		// a scope it can't take (the toast says why)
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
	RW_CORI, RW_SENSOR, RW_WX_HOST, RW_WX_APRS, RW_COMPASS, RW_BOOK,
};

// The main page: what changes shot to shot first (the range), the saved profile in use (no number: the rows under it
// keep theirs), the set-up pages, the chart, then the extras
static const uint8_t rows_main[] = { BP_RANGE,
#if CONFIG_BALL_PROFILES
	RW_BOOK,
#endif
	RW_RIFLE, RW_WEATHER, RW_WIND, BP_INCL, RW_SCOPE, RW_DOPE,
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
// A rifle's or a pistol's: no type to pick (the calibre says), but the shotgun's where the build has it
static const uint8_t rows_rifle[] = {
#if CONFIG_BALLISTICS_SHOTGUN
	BP_GUN,
#endif
	BP_CAL, BP_LOAD, BP_BC, BP_DRAG, BP_MV, BP_WEIGHT, BP_SIGHT, BP_ZERO, BP_SPIN, BP_TWIST, BP_TWHAND, BP_BLEN, BP_BDIA,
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
// Coriolis: the bearing, typed or the compass's (what it reads, then the typed one, used without it), and the latitude
#if COMPASS_BUILT
static const uint8_t rows_cori[] = { BP_CORI, BP_BSRC, RW_COMPASS, BP_BEAR, BP_LAT };
#else
static const uint8_t rows_cori[] = { BP_CORI, BP_BEAR, BP_LAT };
#endif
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
	case BP_BEAR: {
		// as shown (bear_shown): "87°", from magnetic north "67°M"
		int16_t var;
		sb_u32(b, (uint32_t)v, 1);
		sb_str(b, DEG);
		if (north_magnetic(&var))
			sb_chr(b, 'M');
		return;
	}
#if COMPASS_BUILT
	case BP_BSRC:
		sb_str(b, tr(bsrc_names[v & 1]));
		return;
#endif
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
	case BP_BEAR: {
		bool cp;
		bearing_now(&cp);
		return !ball_p[BP_CORI] || cp;	// the compass's in its place
	}
	case BP_BSRC:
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

#if CONFIG_WEATHER
// What the weather sensor reads, "22.6° 59% 1012hPa": false, nothing written, when it reads nothing
static bool sensor_text(sbuf_t *b)
{
	ui_weather_t w;
	if (!ui_svc_weather(&w))
		return false;
	const char *sep = "";
	if (w.temp_c10 != INT16_MIN) {
		sb_fixed(b, w.temp_c10, 1);
		sb_str(b, DEG);
		sep = " ";
	}
	if (w.rh10 != 0xFFFFu) {
		sb_str(b, sep);
		sb_u32(b, (w.rh10 + 5u) / 10u, 1);
		sb_str(b, "%");
		sep = " ";
	}
	if (w.press_hpa10 != 0) {
		sb_str(b, sep);
		sb_u32(b, (w.press_hpa10 + 5u) / 10u, 1);
		sb_str(b, "hPa");
	}
	return true;
}
#endif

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
	uint16_t num = (uint16_t)(i + 1u);
#if CONFIG_BALL_PROFILES
	for (uint16_t k = 0; k < i; k++)
		if (rows[k] == RW_BOOK)
			num--;	// the profile's row has no number: 2 stays the firearm's
	if (id == RW_BOOK)
		num = 0;
#endif
	if (num >= 1u && num <= 10u)
		item_num_set(it, num);
	if (id < BP_COUNT) {
		sb_str(&b, tr(defs[id].name));
		value_text(&vb, id, id == ed_id ? ed_v : id == BP_BEAR ? bear_shown(ball_p[id]) : ball_value(id));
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
#if CONFIG_BALL_PROFILES
	case RW_BOOK: {
		// the one in use, "*" after it once a value it keeps has changed; or none
		int16_t in = ball_p[BP_PROFILE];
		sb_str(&b, tr(TRX(BALL_ROW_PROFILE, "Profile")));
		if (in >= 1 && in <= UI_BALL_SLOTS && book_names[in - 1][0] != '\0') {
			sb_str(&vb, book_names[in - 1]);
			if (book_changed())
				sb_chr(&vb, '*');
		} else {
			sb_str(&vb, tr(TRX(BALL_VALUE_NO_PROFILE, "None")));
		}
		break;
	}
#endif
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
	case RW_SENSOR:
		// What the sensor reads, or that it reads nothing, as the row's whole text (under Weather from, it needs no
		// name: with one it doesn't fit a row). OK does nothing
		if (!sensor_text(&b)) {
			sb_str(&b, tr(TRX(BALL_VALUE_NO_READING, "No reading")));
			it->flags |= UI_ITEM_DIM;
			break;
		}
		if (!ball_p[BP_WSRC])
			it->flags |= UI_ITEM_DIM;	// read, not used
		break;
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
	case RW_CORI: {
		// "Off", or the bearing it's worked out for: "On, 87°", the compass's "Compass, 87°"
		bool cp;
		int16_t deg = bearing_now(&cp);
		sb_str(&b, tr(TRX(BALL_ROW_CORIOLIS_MENU, "Coriolis")));
		if (ball_p[BP_CORI]) {
			sb_str(&vb, cp ? tr(TRX(BALL_VALUE_COMPASS, "Compass")) : tr(on_off[1]));
			sb_str(&vb, ", ");
			value_text(&vb, BP_BEAR, bear_shown(deg));
		} else {
			sb_str(&vb, tr(on_off[0]));
		}
		break;
	}
#if COMPASS_BUILT
	case RW_COMPASS: {
		// What the compass reads, from the navigation's north as the bearing is shown, "87.5°" ("67.5°M"); a
		// magnetic heading with no variation to make it true (the navigation's North true); or nothing. Dimmed while
		// not in use. OK takes it as the typed bearing
		uint16_t d10;
		uint8_t got = compass_now(&d10);
		sb_str(&b, tr(TRX(BALL_ROW_COMPASS, "Compass")));
		if (got == CP_NONE) {
			sb_str(&vb, tr(TRX(BALL_VALUE_NO_READING, "No reading")));
		} else if (got == CP_OK) {
			int16_t var;
			bool mag = north_magnetic(&var);
			sb_fixed(&vb, (d10 + 3600 - var * 10) % 3600, 1);
			sb_str(&vb, mag ? DEG "M" : DEG);
		} else {
			// "67.5°M, no variation", shorter where the row has less room
			sb_str(&vb, TEXT_ALT_OPEN);
			sb_fixed(&vb, d10, 1);
			sb_str(&vb, DEG "M");
			sb_str(&vb, tr(TRX(BALL_VALUE_NO_VARIATION, ", no variation")));
			sb_str(&vb, TEXT_ALT_NEXT);
			sb_fixed(&vb, d10, 1);
			sb_str(&vb, DEG "M");
			sb_str(&vb, tr(TRX(BALL_VALUE_NO_VAR, ", no var.")));
			sb_str(&vb, TEXT_ALT_NEXT);
			sb_fixed(&vb, d10, 1);
			sb_str(&vb, DEG "M?" TEXT_ALT_CLOSE);
		}
		bool cp;
		bearing_now(&cp);
		if (!cp)
			it->flags |= UI_ITEM_DIM;	// none, or read and not used
		break;
	}
#endif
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

// A value set: what follows from it, then the solutions again. A bearing as shown (from the navigation's north)
static void set_value(uint8_t id, int32_t v)
{
	const bp_def_t *d = &defs[id];
	if (id == BP_BEAR)
		v = bear_true(v);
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
	int16_t brg = bearing_now(NULL);	// the compass's while it is the one in use
	int32_t east = level_dm * nav_sin_q14(brg) / 16384, north = level_dm * nav_cos_q14(brg) / 16384;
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
	bool cp;
	bearing_now(&cp);	// the typed bearing, not in use while the compass's is
	ui_toast(cp ? tr(TRX(BALL_TOAST_FROM_MAP_RANGE, "Range from the map, bearing from the compass")) :
		      tr(TRX(BALL_TOAST_FROM_MAP, "Range and bearing from the map")));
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
			ed_v = id == BP_BEAR ? bear_shown(ball_p[id]) : ball_p[id];
			ed_typed = false;
		}
		ui_dirty();
		return;
	}
	switch (id) {
#if CONFIG_BALL_PROFILES
	case RW_BOOK:
		ui_push(SCR_BALL_BOOK, 0);
		break;
#endif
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
#if COMPASS_BUILT
	case RW_COMPASS: {
		// What the compass reads as the typed bearing: a bearing taken once, the compass pointed at the target
		uint16_t d10;
		uint8_t got = compass_now(&d10);
		if (got == CP_OK) {
			ball_p[BP_BEAR] = (int16_t)((d10 + 5u) / 10u % 360u);
			ball_changed();
			ui_toast(tr(TRX(BALL_TOAST_BEARING_TAKEN, "Bearing taken from the compass")));
		} else if (got == CP_NO_VARIATION) {
			ui_toast(tr(TRX(BALL_TOAST_COMPASS_MAGNETIC, "Magnetic: set North and its variation in Navigate")));
		} else {
			ui_toast(tr(TRX(BALL_TOAST_NO_COMPASS, "No compass reading")));
		}
		ui_dirty();
		break;
	}
#endif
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

// What Coriolis does at the range, over its page's rows: "At 300 m it moves the shot 0.5 cm left, 0.6 cm up (0.0
// mil)", and while it is off what it would ("On, it would move the shot ... at 300 m"). Sideways, then up or down (the
// Eötvös part), a part under a millimeter left out; the angle is the larger part's
static void sb_cm(sbuf_t *b, int32_t mm, tr_id_t plus, tr_id_t minus)
{
	sb_fixed(b, mm < 0 ? -mm : mm, 1);	// mm: tenths of a cm
	sb_str(b, " cm");
	sb_str(b, tr(mm < 0 ? minus : plus));
}

static const char *cori_body(void)
{
	static char text[120];
	sbuf_t b;
	sb_init(&b, text, sizeof text);
	if (fx.serial != serial) {
		sb_str(&b, tr(TRX(BALL_BODY_WORKING, "Working it out...")));
		return text;
	}
	if (!fx.ok) {
		sb_str(&b, tr(TRX(BALL_BODY_OUT_OF_REACH, "Out of reach: check the range and the load")));
		return text;
	}
	bool on = ball_p[BP_CORI] != 0;
	int32_t up = fx.up_mm, right = fx.right_mm;
	bool up_shows = up >= 1 || up <= -1, right_shows = right >= 1 || right <= -1;
	uint16_t m = (uint16_t)ball_p[BP_RANGE];
	if (on) {
		sb_str(&b, tr(TRX(BALL_BODY_FX_AT, "At ")));
		sb_u32(&b, m, 1);
		sb_str(&b, tr(TRX(BALL_BODY_FX_MOVES, " m it moves the shot ")));
	} else {
		sb_str(&b, tr(TRX(BALL_BODY_FX_WOULD, "On, it would move the shot ")));
	}
	if (!up_shows && !right_shows)
		sb_str(&b, tr(TRX(BALL_BODY_FX_UNDER_MM, "under 1 mm")));
	if (right_shows)
		sb_cm(&b, right, TRX(BALL_BODY_FX_RIGHT, " right"), TRX(BALL_BODY_FX_LEFT, " left"));
	if (up_shows && right_shows)
		sb_str(&b, ", ");
	if (up_shows)
		sb_cm(&b, up, TRX(BALL_BODY_FX_UP, " up"), TRX(BALL_BODY_FX_DOWN, " down"));
	if (!on) {
		sb_str(&b, tr(TRX(BALL_BODY_FX_AT_RANGE, " at ")));
		sb_u32(&b, m, 1);
		sb_str(&b, " m");
	}
	if (up_shows || right_shows) {
		int32_t big = (up < 0 ? -up : up) >= (right < 0 ? -right : right) ? up : right;
		sb_str(&b, " (");
		ball_sb_angle(&b, ball_urad(big, m), true);
		sb_chr(&b, ')');
	}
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
	.select = rows_select, .key = rows_key, .enter = rows_enter, .body = cori_body,
};

#if CONFIG_BALL_PROFILES
// --- Saved profiles' screens (4.2): the list (the main page's Profile), a profile's page, yes or no ---

// Back to the calculator's main page, the solution with what changed
static void back_to_main(void)
{
	while (ui_depth() > 1u && ui_frame()->scr != SCR_BALL)
		ui_pop();
}

static void book_toast(char op, uint8_t s, const char *gone)
{
	static char text[48];
	sbuf_t b;
	sb_init(&b, text, sizeof text);
	book_said(&b, op, s, gone);
	ui_toast(text);
}

// The slot of the list's row i: the profiles in their slots' order, then Save as new while one is free (-1)
static int book_slot_at(uint16_t i)
{
	for (uint8_t s = 0; s < UI_BALL_SLOTS; s++)
		if (book_names[s][0] != '\0' && i-- == 0u)
			return s;
	return -1;
}

static uint16_t book_count(void)
{
	uint16_t n = 0;
	for (uint8_t s = 0; s < UI_BALL_SLOTS; s++)
		n = (uint16_t)(n + (book_names[s][0] != '\0'));
	return (uint16_t)(n + (n < UI_BALL_SLOTS));
}

static void book_item(uint16_t i, ui_item_t *it)
{
	int s = book_slot_at(i);
	if (s < 0) {
		str_copy(it->label, sizeof it->label, tr(TRX(BALL_ROW_BOOK_NEW, "Save as new")));
		return;
	}
	str_copy(it->label, sizeof it->label, book_names[s]);
	if (ball_p[BP_PROFILE] == s + 1)
		str_copy(it->value, sizeof it->value, book_changed() ? tr(TRX(BALL_VALUE_BOOK_CHANGED, "In use, changed")) :
			 tr(TRX(BALL_VALUE_BOOK_IN_USE, "In use")));
}

// The name editor's text kept: a new profile saved under it (the calculator's values; then back to the main page), or
// the profile renamed. Spaces at either end go; nothing left, nothing done
static void book_named(void)
{
	size_t n = strlen(book_edit), a = 0;
	while (a < n && book_edit[a] == ' ')
		a++;
	while (n > a && book_edit[n - 1u] == ' ')
		n--;
	memmove(book_edit, &book_edit[a], n - a);
	book_edit[n - a] = '\0';
	if (book_edit[0] == '\0')
		return;
	if (book_edit_slot == 0xFFu) {
		int f = book_free();
		uint8_t got = f < 0 ? (uint8_t)BOOK_FULL : book_op('S', (uint8_t)f, book_edit);
		if (got != BOOK_OK) {
			ui_toast(tr(book_why(got)));
			return;
		}
		back_to_main();
		book_toast('S', (uint8_t)f, "");
		return;
	}
	uint8_t got = book_op('R', book_edit_slot, book_edit);
	if (got != BOOK_OK)
		ui_toast(tr(book_why(got)));
	else
		book_toast('R', book_edit_slot, "");
}

// A new profile's name to start from: the calibre's (the shotgun's)
static void book_suggest(void)
{
	const char *t = ball_shotgun() ? tr(gun_names[GUN_SHOTGUN]) : ammo_cal_names[ball_p[BP_CAL] % AMMO_CALS];
	str_copy(book_edit, sizeof book_edit, t);
}

static void book_select(uint16_t i, bool hold)
{
	(void)hold;
	int s = book_slot_at(i);
	if (s >= 0) {
		ui_push(SCR_BALL_ENTRY, (uint16_t)s);
		return;
	}
	if (book_free() < 0) {
		ui_toast(tr(book_why(BOOK_FULL)));
		return;
	}
	book_suggest();
	book_edit_slot = 0xFFu;
	ui_menus_name_text(book_edit, UI_BALL_NAME_MAX, book_named);
}

static const char *book_body(void)
{
	return book_count() == 1u ?
		tr(TRX(BALL_BODY_BOOK_EMPTY, "Save the firearm, scope and dope chart's ranges under a name.")) : NULL;
}

const ui_scr_def_t ui_ball_book_screen = {
	.name = "ball-profiles", .flags = SF_LIST, .prefix = TRX(BALL_TITLE_PROFILES, "Profiles"),
	.hint = TRX(BALL_HINT_BOOK, "OK open  Back"), .count = book_count, .item = book_item, .select = book_select,
	.body = book_body,
};

// A profile's page (arg: its slot): Save changes (the one in use, once changed: first then), Load, Rename, Delete
enum { BE_SAVE, BE_LOAD, BE_RENAME, BE_DELETE, BE_COUNT };

// The page's rows: what it has, in order (the deleted one's none: deleted from the Pi while it was open)
static uint8_t entry_rows(uint8_t *shown)
{
	uint8_t s = (uint8_t)(ui_frame()->arg % UI_BALL_SLOTS), n = 0;
	if (book_names[s][0] == '\0')
		return 0;
	if (ball_p[BP_PROFILE] == s + 1 && book_changed())
		shown[n++] = BE_SAVE;
	for (uint8_t r = BE_LOAD; r < BE_COUNT; r++)
		shown[n++] = r;
	return n;
}

static uint16_t entry_count(void)
{
	uint8_t shown[BE_COUNT];
	return entry_rows(shown);
}

static void entry_item(uint16_t i, ui_item_t *it)
{
	static const tr_id_t rows[BE_COUNT] = { TRX(BALL_ROW_BOOK_SAVE, "Save changes"), TRX(BALL_ROW_BOOK_LOAD, "Load"),
		TRX(BALL_ROW_BOOK_RENAME, "Rename"), TRX(BALL_ROW_BOOK_DELETE, "Delete") };
	uint8_t shown[BE_COUNT], n = entry_rows(shown);
	uint8_t r = i < n ? shown[i] : BE_LOAD;
	str_copy(it->label, sizeof it->label, tr(rows[r]));
	if (r == BE_DELETE)
		it->flags |= UI_ITEM_WARN;
}

static void entry_select(uint16_t i, bool hold)
{
	(void)hold;
	uint8_t s = (uint8_t)(ui_frame()->arg % UI_BALL_SLOTS), shown[BE_COUNT], n = entry_rows(shown);
	if (i >= n)
		return;
	switch (shown[i]) {
	case BE_SAVE: {
		// what changed in the one in use, saved into it: back to the main page, the star gone
		uint8_t got = book_op('S', s, "");
		if (got != BOOK_OK) {
			ui_toast(tr(book_why(got)));
			return;
		}
		back_to_main();
		book_toast('S', s, "");
		break;
	}
	case BE_LOAD: {
		uint8_t got = book_op('L', s, "");
		if (got != BOOK_OK) {
			ui_toast(tr(book_why(got)));
			return;
		}
		back_to_main();
		book_toast('L', s, "");
		break;
	}
	case BE_RENAME:
		str_copy(book_edit, sizeof book_edit, book_names[s]);
		book_edit_slot = s;
		ui_menus_name_text(book_edit, UI_BALL_NAME_MAX, book_named);
		break;
	default:
		ui_pop();
		ui_push(SCR_BALL_ASK, s);
		break;
	}
}

static const char *entry_title(void)
{
	return book_names[ui_frame()->arg % UI_BALL_SLOTS];
}

static const char *entry_body(void)
{
	uint8_t s = (uint8_t)(ui_frame()->arg % UI_BALL_SLOTS);
	if (book_names[s][0] == '\0')
		return tr(TRX(BALL_BODY_BOOK_GONE, "This profile was deleted."));
	if (ball_p[BP_PROFILE] != s + 1)
		return NULL;
	return book_changed() ? tr(TRX(BALL_BODY_BOOK_CHANGED, "In use, changed since it was saved: Save changes keeps them.")) :
				tr(TRX(BALL_BODY_BOOK_IN_USE, "In use."));
}

const ui_scr_def_t ui_ball_entry_screen = {
	.name = "ball-profile", .flags = SF_LIST, .prefix = TRX(BALL_TITLE_PROFILE, "Profile"),
	.hint = TRX(BALL_HINT_ENTRY, "OK do  Back"), .count = entry_count, .item = entry_item, .select = entry_select,
	.title = entry_title, .body = entry_body,
};

// Yes or no before a profile is deleted (arg: its slot), No first. It stands in place of the profile's page: an answer
// goes back to the list
static uint16_t ask_count(void) { return 2; }

static void ask_item(uint16_t i, ui_item_t *it)
{
	if (i == 0) {
		str_copy(it->label, sizeof it->label, tr(TRX(BALL_ROW_BOOK_NO, "No, keep it")));
		return;
	}
	str_copy(it->label, sizeof it->label, tr(TRX(BALL_ROW_BOOK_YES_DELETE, "Yes, delete")));
	it->flags |= UI_ITEM_WARN;
}

static void ask_select(uint16_t i, bool hold)
{
	(void)hold;
	uint8_t s = (uint8_t)(ui_frame()->arg % UI_BALL_SLOTS);
	ui_pop();
	if (i == 0)
		return;
	char gone[UI_BALL_NAME_MAX + 1];
	str_copy(gone, sizeof gone, book_names[s]);
	uint8_t got = book_op('D', s, "");
	if (got != BOOK_OK)
		ui_toast(tr(book_why(got)));
	else
		book_toast('D', s, gone);
}

static const char *ask_body(void)
{
	static char text[48];
	sbuf_t b;
	sb_init(&b, text, sizeof text);
	sb_str(&b, tr(TRX(BALL_ASK_BOOK_DELETE, "Delete the profile ")));
	sb_str(&b, book_names[ui_frame()->arg % UI_BALL_SLOTS]);
	sb_str(&b, "?");
	return text;
}

const ui_scr_def_t ui_ball_ask_screen = {
	.name = "ball-profile-ask", .flags = SF_LIST, .prefix = TRX(BALL_TITLE_PROFILE, "Profile"),
	.hint = TRX(BALL_HINT_PICK, "OK pick  Back"), .count = ask_count, .item = ask_item, .select = ask_select,
	.body = ask_body,
};
#endif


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

#if COMPASS_BUILT
// An aim (7.3), a phone's or a rangefinder's: its range, its bearing as the typed one (a magnetic one made true by the
// navigation's variation, which it has only while its North is magnetic: else left out) and its incline, to the
// whole degree, said in a toast on any screen: "From the phone: 88°, +12°", "From the rangefinder: 412 m, -8°"
static void aim_apply(const ui_aim_t *a)
{
	static char text[72];
	sbuf_t b;
	sb_init(&b, text, sizeof text);
	ball_load();
	sb_str(&b, a->rangefinder ? tr(TRX(BALL_TOAST_AIM_LRF, "From the rangefinder: ")) :
				    tr(TRX(BALL_TOAST_AIM, "From the phone: ")));
	bool took = false, magnetic = false;
	if (a->range_m != 0) {
		ball_p[BP_RANGE] = clamp16(a->range_m, defs[BP_RANGE].lo, defs[BP_RANGE].hi);
		value_text(&b, BP_RANGE, ball_p[BP_RANGE]);
		took = true;
	}
	if (a->bearing) {
		int16_t var = 0;
		if (a->true_north || north_magnetic(&var)) {
			uint16_t d10 = a->true_north ? a->deg10 : (uint16_t)((a->deg10 + 3600 + var * 10) % 3600);
			ball_p[BP_BEAR] = (int16_t)((d10 + 5u) / 10u % 360u);
			if (took)
				sb_str(&b, ", ");
			value_text(&b, BP_BEAR, bear_shown(ball_p[BP_BEAR]));
			took = true;
		} else {
			magnetic = true;
		}
	}
	if (a->incline) {
		ball_p[BP_INCL] = clamp16((a->incl10 + (a->incl10 < 0 ? -5 : 5)) / 10, defs[BP_INCL].lo, defs[BP_INCL].hi);
		if (took)
			sb_str(&b, ", ");
		value_text(&b, BP_INCL, ball_p[BP_INCL]);
		took = true;
	}
	if (magnetic)
		sb_str(&b, tr(TRX(BALL_TOAST_AIM_MAGNETIC, "; magnetic bearing left out")));
	if (took)
		ball_changed();
	ui_toast(text);
	ui_dirty();
}

// A setting of the profile from the host (7.4, the Pi's settings page): value id as stored, applied as its row or its
// picker applies it (a load's figures with the load, a calibre's first load with the calibre); the bearing as stored,
// from true north. False when it isn't taken: no such value, or a choice the picker doesn't have
static bool remote_set(uint8_t id, int16_t v)
{
	if (id >= BP_COUNT || id == BP_PROFILE)
		return false;	// (the profile in use: loading or saving one sets it, 4.2)
	const bp_def_t *d = &defs[id];
	if (d->kind == K_PICK) {
		if (!pick_apply((uint8_t)d->lo, v))
			return false;
		ball_changed();
	} else if (id == BP_BEAR) {
		ball_p[id] = clamp16(v, d->lo, d->hi);
		ball_changed();
	} else {
		set_value(id, v);
	}
	return true;
}

// The settings queued, all of them, said in one toast ("From the Pi: Zero range 200 m", "From the Pi: 3 settings")
// and saved at once, so the settings page reads them back
static void sets_apply(uint32_t now)
{
	ui_ball_set_t s;
	uint8_t took = 0, refused = 0, last = 0;
#if CONFIG_BALL_PROFILES
	static char op_text[64];	// an operation's toast, the last one's: it says more than the settings' count
	bool op_said = false;
#endif
	while (ui_svc_ball_set(&s)) {
		ball_load();
		if (s.op != 0) {
#if CONFIG_BALL_PROFILES
			// An operation on the saved profiles (4.2): "From the Pi: Saved Tikka 308"
			sbuf_t ob;
			sb_init(&ob, op_text, sizeof op_text);
			sb_str(&ob, tr(TRX(BALL_TOAST_SET, "From the Pi: ")));
			int slot = s.index == 0 ? book_free() : s.index - 1;
			char gone[UI_BALL_NAME_MAX + 1] = "";
			if (slot >= 0 && slot < UI_BALL_SLOTS)
				str_copy(gone, sizeof gone, book_names[slot]);
			uint8_t got = slot < 0 ? (uint8_t)BOOK_FULL : book_op((char)s.op, (uint8_t)slot, s.name);
			if (got == BOOK_OK)
				book_said(&ob, (char)s.op, (uint8_t)slot, gone);
			else
				sb_str(&ob, tr(book_why(got)));
			op_said = true;
			changed_ms = now - 3001u;	// the profile in use saved in this tick too
#else
			refused++;	// (no saved profiles in this build)
#endif
			continue;
		}
		if (remote_set(s.index, s.value)) {
			took++;
			last = s.index;
		} else {
			refused++;
		}
	}
#if CONFIG_BALL_PROFILES
	if (op_said) {
		if (took != 0)
			changed_ms = now - 3001u;
		ui_toast(op_text);
		ui_dirty();
		return;
	}
#endif
	if (took == 0 && refused == 0)
		return;
	static char text[72];
	sbuf_t b;
	sb_init(&b, text, sizeof text);
	sb_str(&b, tr(TRX(BALL_TOAST_SET, "From the Pi: ")));
	if (took == 1) {
		sb_str(&b, tr(defs[last].name));
		sb_chr(&b, ' ');
		value_text(&b, last, last == BP_BEAR ? bear_shown(ball_p[last]) : ball_value(last));
	} else if (took > 1) {
		sb_u32(&b, took, 1);
		sb_str(&b, tr(TRX(BALL_TOAST_SET_N, " settings")));
	}
	if (refused != 0) {
		if (took != 0)
			sb_str(&b, "; ");
		sb_u32(&b, refused, 1);
		sb_str(&b, tr(TRX(BALL_TOAST_SET_REFUSED, " not taken")));
	}
	if (took != 0)
		changed_ms = now - 3001u;	// saved in this tick, not 3 s on
	ui_toast(text);
	ui_dirty();
}
#endif

#if COMPASS_BUILT
// The state for a computer watching (live.h, 7.5): the values, the solution and the effect as the screens show them
// (their texts made outside the lock), the sensor's reading, the chart's rows; again only once something changed
static void live_publish(void)
{
	static uint32_t pub_serial;
	static uint8_t pub_flags;
	uint8_t flags = (uint8_t)(BALL_LIVE_LOADED | (solved_serial == serial ? BALL_LIVE_SOLVED : 0u) |
				  (fx.serial == serial ? BALL_LIVE_EFFECT : 0u) |
				  (dope_serial == serial ? BALL_LIVE_DOPE | (dope_capped ? BALL_LIVE_CAPPED : 0u) : 0u));
	if (pub_serial == serial && pub_flags == flags)
		return;
	const char *main_text = (flags & BALL_LIVE_SOLVED) ? main_body() : "";
	const char *fx_text = (flags & BALL_LIVE_EFFECT) ? cori_body() : "";
	static char sensor[40];
	sensor[0] = '\0';
#if CONFIG_WEATHER
	sbuf_t b;
	sb_init(&b, sensor, sizeof sensor);
	if (!sensor_text(&b))
		sensor[0] = '\0';
#endif
	uint8_t unit = ball_scope()->unit;
	_Static_assert(BP_COUNT <= BALL_LIVE_VALUES, "the profile fits the computer's state");
	ball_live_t *s = ball_live_begin();
	s->serial = serial;
	s->flags = flags;
	s->unit = unit;
	s->count = BP_COUNT;
	memcpy(s->values, ball_p, sizeof ball_p);
	strncpy(s->main, main_text, sizeof s->main - 1u);
	s->main[sizeof s->main - 1u] = '\0';
	strncpy(s->effect, fx_text, sizeof s->effect - 1u);
	s->effect[sizeof s->effect - 1u] = '\0';
	memcpy(s->sensor, sensor, sizeof s->sensor);
	s->rows = 0;
	if (flags & BALL_LIVE_DOPE) {
		for (uint8_t i = 0; i < dope_n && i < BALL_LIVE_ROWS; i++) {
			ball_live_row_t *r = &s->row[i];
			r->m = dope[i].m;
			r->ok = dope[i].ok;
			r->up_urad = dope[i].up_urad;
			r->wind_urad = dope[i].wind_urad;
			r->fps = dope[i].fps;
			r->ftlb = dope[i].ftlb;
			r->tof_ms = dope[i].tof_ms;
		}
		s->rows = dope_n < BALL_LIVE_ROWS ? dope_n : BALL_LIVE_ROWS;
	}
	ball_live_end();
	pub_serial = serial;
	pub_flags = flags;
}
#endif

bool ui_ballistics_tick(uint32_t now)
{
#if COMPASS_BUILT
	// A new aim, a phone's or a rangefinder's, whatever screen is open (the profile read first if it hasn't been yet)
	static uint32_t aim_serial;
	ui_aim_t aim;
	if (ui_svc_aim(&aim) && aim.serial != aim_serial) {
		aim_serial = aim.serial;
		aim_apply(&aim);
	}
	sets_apply(now);	// the settings page's, whatever screen is open
	uint8_t want = ball_live_wanted(now);	// a computer watching: its state worked out on any screen
	if (want != 0)
		ball_load();
#endif
	if (!loaded)
		return false;
	bool dirty = false;
	uint8_t scr = ui_frame()->scr;
	bool here = scr == SCR_BALL || scr == SCR_BALL_RIFLE || scr == SCR_BALL_WEATHER || scr == SCR_BALL_WIND ||
		    scr == SCR_BALL_SCOPE || scr == SCR_BALL_DOPESET || scr == SCR_BALL_DOPE || scr == SCR_SCOPE ||
		    scr == SCR_SCOPE_MENU || scr == SCR_BALL_PICK || scr == SCR_BALL_CORI;
#if CONFIG_BALL_PROFILES
	// the saved profiles read again once the store may read differently (a write landed, a codeplug written), and a
	// write the store couldn't start tried again; their screens show it
	book_flush();
	uint8_t bs = book_serial;
	book_check();
	bool book_here = scr == SCR_BALL_BOOK || scr == SCR_BALL_ENTRY || scr == SCR_BALL_ASK;
	if (bs != book_serial && (book_here || scr == SCR_BALL))
		dirty = true;
	here = here || book_here;
#endif
	if (lat_from_gps() && scr == SCR_BALL_CORI)
		dirty = true;	// the Latitude row says GPS, or no longer
#if COMPASS_BUILT
	// The compass's bearing a whole degree on, or come or gone, while the profile takes it: the solutions again
	// (nothing to save; away from the calculator, once back). Each reading redraws the Coriolis page, which shows it
	// to a tenth
	static int16_t cp_deg = -1;
	static uint32_t cp_serial;
	if (here || want != 0) {
		bool cp;
		int16_t deg = bearing_now(&cp);
		if (!cp)
			deg = -1;
		if (deg != cp_deg) {
			cp_deg = deg;
			serial++;
			dirty = true;
		}
		ui_compass_t c;
		uint32_t cs = ui_svc_compass(&c) ? c.serial | 0x80000000u : 0;
		if (cs != cp_serial) {
			cp_serial = cs;
			dirty = dirty || scr == SCR_BALL_CORI;
		}
	}
#endif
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
	bool solved_now = false;
	if (here && solved_serial != serial) {
		solve_main();
		if (scr == SCR_BALL_DOPE || dope_want) {
			solve_dope();
			dope_serial = serial;
		}
		solved_serial = serial;
		dirty = true;
		solved_now = true;
	}
	if (scr == SCR_BALL_CORI && fx.serial != serial) {
		solve_effect();
		fx.serial = serial;
		dirty = true;
	}
#if COMPASS_BUILT
	// A computer watching (7.5): the solution on any screen, then (a tick on: one solve a tick) the chart and the
	// effect when it wants them; the state published once something changed
	if (want != 0) {
		if (!solved_now && solved_serial != serial) {
			solve_main();
			solved_serial = serial;
			solved_now = true;
		}
		if (!solved_now && (want & BALL_WANT_DOPE) && dope_serial != serial) {
			solve_dope();
			dope_serial = serial;
			solved_now = true;
		}
		if (!solved_now && (want & BALL_WANT_EFFECT) && fx.serial != serial) {
			solve_effect();
			fx.serial = serial;
		}
		live_publish();
	}
#else
	(void)solved_now;
#endif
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

#if BALL_DESCRIBE
// The profile described for the Pi's settings page (docs/spec/ballistics.md 4.1): each value's key, its row's name,
// kind, range, default, step, decimals, unit and choices as the radio shows them; the pages and their rows; the
// calibres with the firearms they fit and their loads with the figures a load sets; the firearms in their menu's
// order. JSON, from the tables the radio itself uses. Host builds only: tests/host/ballProfile.c prints it for the
// release (its pi-tools archive carries it)
#include <stdio.h>
#include "codeplug/codeplug_kv.h"

static const char *const bp_keys[BP_COUNT] = {
	[BP_CAL] = "cal", [BP_LOAD] = "load", [BP_BC] = "bc", [BP_DRAG] = "drag", [BP_MV] = "mv", [BP_WEIGHT] = "weight",
	[BP_SIGHT] = "sight", [BP_ZERO] = "zero", [BP_TSENS] = "tsens", [BP_MVTEMP] = "mvtemp", [BP_SPIN] = "spin",
	[BP_TWIST] = "twist", [BP_TWHAND] = "twhand", [BP_BLEN] = "blen", [BP_BDIA] = "bdia", [BP_RANGE] = "range",
	[BP_TEMP] = "temp", [BP_PSRC] = "psrc", [BP_ALT] = "alt", [BP_PRESS] = "press", [BP_RH] = "rh",
	[BP_INCL] = "incl", [BP_CORI] = "cori", [BP_BEAR] = "bear", [BP_LAT] = "lat", [BP_ZONES] = "zones",
	[BP_W1S] = "w1s", [BP_W1D] = "w1d", [BP_W1U] = "w1u", [BP_W2S] = "w2s", [BP_W2D] = "w2d", [BP_W2U] = "w2u",
	[BP_W3S] = "w3s", [BP_W3D] = "w3d", [BP_SCOPE] = "scope", [BP_RET] = "ret", [BP_CUNIT] = "cunit",
	[BP_CCLICK] = "cclick", [BP_CFFP] = "cffp", [BP_CLO] = "clo", [BP_CHI] = "chi", [BP_MAG] = "mag",
	[BP_DFROM] = "dfrom", [BP_DSTEP] = "dstep", [BP_DTO] = "dto", [BP_TARGET] = "target", [BP_THEME] = "theme",
	[BP_CHRONO] = "chrono", [BP_CHRONO_M] = "chrono_m", [BP_GROUP] = "group", [BP_AUTODIAL] = "autodial",
	[BP_FLASHER] = "flasher", [BP_SHOTCALL] = "shotcall", [BP_FACING] = "facing", [BP_GUN] = "gun",
	[BP_SHOT] = "shot", [BP_PAYLOAD] = "payload", [BP_SHOTMAT] = "shotmat", [BP_SHELL] = "shell",
	[BP_CHOKE] = "choke", [BP_FLAGS] = "flags", [BP_RIDER] = "rider", [BP_WSRC] = "wsrc", [BP_BSRC] = "bsrc",
	[BP_PROFILE] = "profile",
};

// A JSON string from the radio's text: its Latin-1 (the degree sign) and anything not printable as \u escapes
static void js(FILE *f, const char *s)
{
	fputc('"', f);
	for (const unsigned char *p = (const unsigned char *)s; *p; p++) {
		if (*p == '"' || *p == '\\')
			fprintf(f, "\\%c", *p);
		else if (*p < 0x20 || *p >= 0x7f)
			fprintf(f, "\\u%04x", *p);
		else
			fputc(*p, f);
	}
	fputc('"', f);
}

// A value's choices as its row shows them, lo to hi (a choice that steps on, or a short number like the wind's clock)
static void choices(FILE *f, uint8_t id, const char *name)
{
	const bp_def_t *d = &defs[id];
	char text[48];
	fprintf(f, ", ");
	js(f, name);
	fprintf(f, ": [");
	for (int32_t v = d->lo; v <= d->hi; v++) {
		sbuf_t b;
		sb_init(&b, text, sizeof text);
		value_text(&b, id, v);
		fprintf(f, "%s{\"value\": %d, \"text\": ", v == d->lo ? "" : ", ", (int)v);
		js(f, text);
		fputc('}', f);
	}
	fputc(']', f);
}

static void page(FILE *f, bool first, const char *key, tr_id_t title, const uint8_t *rows, size_t n)
{
	fprintf(f, "%s\n    {\"key\": ", first ? "" : ",");
	js(f, key);
	fprintf(f, ", \"title\": ");
	js(f, tr(title));
	fprintf(f, ", \"rows\": [");
	bool any = false;
	for (size_t i = 0; i < n; i++) {
		if (rows[i] < BP_COUNT) {
			fprintf(f, "%s%u", any ? ", " : "", rows[i]);
			any = true;
		}
	}
	fprintf(f, "]}");
}

bool ui_ball_describe(FILE *f)
{
	static const char *const pickers[PK_COUNT] = { "cal", "load", "scope", "ret", "target", "gun" };
	for (uint8_t i = 0; i < BP_COUNT; i++)
		if (bp_keys[i] == NULL)
			return false;	// a value added without its key
	for (uint8_t i = 0; i < BP_COUNT; i++)
		ball_p[i] = defs[i].def;
	fprintf(f, "{\n  \"format\": 1,\n  \"record\": {\"key\": %u, \"version\": %d, \"count\": %d},\n",
		(unsigned)CODEPLUG_KEY_BALLISTICS, BALL_REC_VERSION, BP_COUNT);
	fprintf(f, "  \"builds\": {\"simulator\": %s, \"shotgun\": %s, \"weather\": %s, \"compass\": %s, "
		"\"navigate\": %s, \"profiles\": %s},\n", CONFIG_BALLISTICS_SIM ? "true" : "false",
		CONFIG_BALLISTICS_SHOTGUN ? "true" : "false", CONFIG_WEATHER ? "true" : "false",
		COMPASS_BUILT ? "true" : "false", CONFIG_NAVIGATE ? "true" : "false",
		CONFIG_BALL_PROFILES ? "true" : "false");
	// the saved profiles (4.2): their keys (key + slot - 1), the record's version, the slots, a name's most characters
	// and the values a profile keeps
#if CONFIG_BALL_PROFILES
	fprintf(f, "  \"profiles\": {\"key\": %u, \"version\": %d, \"slots\": %d, \"name_max\": %d, \"values\": [",
		(unsigned)CODEPLUG_KEY_BALL_BOOK, BOOK_VERSION, UI_BALL_SLOTS, UI_BALL_NAME_MAX);
	for (size_t i = 0; i < sizeof book_values; i++)
		fprintf(f, "%s%u", i ? ", " : "", book_values[i]);
	fprintf(f, "]},\n");
#else
	fprintf(f, "  \"profiles\": null,\n");
#endif
	fprintf(f, "  \"values\": [");
	for (uint8_t i = 0; i < BP_COUNT; i++) {
		const bp_def_t *d = &defs[i];
		static const char *const kinds[3] = { "num", "enum", "pick" };
		fprintf(f, "%s\n    {\"index\": %u, \"key\": ", i ? "," : "", i);
		js(f, bp_keys[i]);
		fprintf(f, ", \"label\": ");
		js(f, tr(d->name));
		fprintf(f, ", \"kind\": \"%s\", \"def\": %d", kinds[d->kind % 3], d->def);
		if (d->kind == K_PICK) {
			fprintf(f, ", \"picker\": \"%s\"", pickers[d->lo % PK_COUNT]);
		} else {
			fprintf(f, ", \"lo\": %d, \"hi\": %d, \"step\": %u, \"dec\": %u, \"unit\": ", d->lo, d->hi,
				d->step, d->dec);
			js(f, d->unit);
			if (d->kind == K_ENUM || (d->dec == 0 && d->step == 1 && d->hi - d->lo < 12)) {
				if (i == BP_CCLICK) {
					ball_p[BP_CUNIT] = 0;
					choices(f, i, "choices");
					ball_p[BP_CUNIT] = 1;
					choices(f, i, "choices_moa");	// in MOA turrets
					ball_p[BP_CUNIT] = defs[BP_CUNIT].def;
				} else {
					choices(f, i, "choices");
				}
			}
		}
		fputc('}', f);
	}
	fprintf(f, "\n  ],\n  \"pages\": [");
	static const uint8_t rows_shot[] = { BP_RANGE, BP_INCL };
	page(f, true, "shot", TRX(BALL_TITLE, "Ballistics"), rows_shot, sizeof rows_shot);
	page(f, false, "rifle", TRX(BALL_TITLE_FIREARM, "Firearm"), rows_rifle, sizeof rows_rifle);
#if CONFIG_BALLISTICS_SHOTGUN
	page(f, false, "shotgun", TRX(BALL_TITLE_FIREARM, "Firearm"), rows_shotgun, sizeof rows_shotgun);
#endif
	page(f, false, "weather", TRX(BALL_TITLE_WEATHER, "Weather"), rows_weather, sizeof rows_weather);
	page(f, false, "wind", TRX(BALL_TITLE_WIND, "Wind"), rows_wind, sizeof rows_wind);
#if CONFIG_BALLISTICS_SIM
	page(f, false, "scope", TRX(BALL_TITLE_SCOPE, "Scope"), rows_scope, sizeof rows_scope);
	page(f, false, "simulator", TRX(BALL_TITLE_SIM_MENU, "Simulator"), rows_simmenu, sizeof rows_simmenu);
#else
	page(f, false, "scope", TRX(BALL_TITLE_TURRETS, "Turrets"), rows_scope, sizeof rows_scope);
#endif
	page(f, false, "dope", TRX(BALL_TITLE_DOPE, "Dope chart"), rows_dopeset, sizeof rows_dopeset);
	page(f, false, "coriolis", TRX(BALL_TITLE_CORIOLIS, "Coriolis"), rows_cori, sizeof rows_cori);
	fprintf(f, "\n  ],\n  \"guns\": [");
	for (uint8_t k = 0; k < GUN_TYPES; k++) {
		fprintf(f, "%s{\"value\": %u, \"text\": ", k ? ", " : "", k);
		js(f, tr(gun_names[k]));
		fputc('}', f);
	}
	fprintf(f, "],\n  \"calibres\": [");
	for (uint8_t c = 0; c < AMMO_CALS; c++) {
		uint8_t n, first = ammo_first(c, &n);
		fprintf(f, "%s\n    {\"value\": %u, \"text\": ", c ? "," : "", c);
		js(f, ammo_cal_names[c]);
		fprintf(f, ", \"guns\": [%u], \"bdia\": %u, \"first_load\": %u, \"loads\": %u}", GUN_RIFLE, cal_dia[c],
			first, n);
	}
	fprintf(f, "\n  ],\n  \"own_load\": ");
	js(f, tr(TRX(BALL_VALUE_OWN_LOAD, "Own load")));
	fprintf(f, ",\n  \"loads\": [");
	for (uint16_t i = 0; i < AMMO_COUNT; i++) {
		const ammo_t *a = &ammo_loads[i];
		fprintf(f, "%s\n    {\"value\": %u, \"cal\": %u, \"text\": ", i ? "," : "", i, a->cal);
		js(f, a->name);
		fprintf(f, ", \"bc\": %u, \"drag\": %u, \"weight\": %u, \"mv\": ", a->bc / 10u, a->drag, a->weight_dgr);
		if (a->mv_dms != 0)
			fprintf(f, "%u}", (unsigned)(((uint32_t)a->mv_dms * 1000 + 1524) / 3048));
		else
			fprintf(f, "null}");
	}
	fprintf(f, "\n  ]\n}\n");
	return true;
}
#endif

#endif
