// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The hunter's calculator and its scope simulator inside the UI (ui_ballistics.c, ui_scope.c; docs/spec/ballistics.md
// 7 and 8): the profile both work from, and the solutions the calculator keeps. Not for other packages
#ifndef UI_BALLISTICS_H
#define UI_BALLISTICS_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"
#include "ballistics/ballistics.h"
#include "ballistics/optics.h"
#include "fmt.h"
#include "i18n.h"

// The profile's values, kept as int16 in this order (the stored record's order: new ones go at the end)
enum {
	BP_CAL, BP_LOAD, BP_BC, BP_DRAG, BP_MV, BP_WEIGHT, BP_SIGHT, BP_ZERO, BP_TSENS, BP_MVTEMP, BP_SPIN, BP_TWIST,
	BP_TWHAND, BP_BLEN, BP_BDIA,
	BP_RANGE, BP_TEMP, BP_PSRC, BP_ALT, BP_PRESS, BP_RH, BP_INCL, BP_CORI, BP_BEAR, BP_LAT,
	BP_ZONES, BP_W1S, BP_W1D, BP_W1U, BP_W2S, BP_W2D, BP_W2U, BP_W3S, BP_W3D,
	BP_SCOPE, BP_RET, BP_CUNIT, BP_CCLICK, BP_CFFP, BP_CLO, BP_CHI, BP_MAG,
	BP_DFROM, BP_DSTEP, BP_DTO,
	BP_TARGET, BP_THEME, BP_CHRONO, BP_CHRONO_M, BP_GROUP, BP_AUTODIAL, BP_FLASHER,
	BP_SHOTCALL,	// the Eliminator's ShotCall X: under this energy at the reading (0: never)
	BP_FACING,	// how a live target stands to the shooter: FC_*
	BP_GUN,		// the firearm: GUN_* (a rifle or a pistol alike: the load above; a 12 gauge shotgun: the shot below)
	BP_SHOT, BP_PAYLOAD, BP_SHOTMAT, BP_SHELL, BP_CHOKE,	// SHOT_*, g, lead or steel, 2 3/4 or 3 in, CHOKE_*
	BP_FLAGS,	// the simulator's wind flags: FL_*
	BP_RIDER,	// the reptilian aboard a vehicle: RD_*
	BP_WSRC,	// the weather from: typed (0) or the sensor on the host port while it reads (1; CONFIG_WEATHER)
	BP_BSRC,	// Coriolis's bearing from: typed (0, BP_BEAR) or the compass on the host port while it reads (1;
			// COMPASS_BUILT)
	BP_PROFILE,	// the saved profile in use, 1-8 (0: none; docs/spec/ballistics.md 4.2): loading or saving one sets it
	BP_COUNT
};

// The firearm (BP_GUN), as stored: a rifle or a pistol, one kind (the calibre and the load say which), or the 12 gauge
// shotgun where the build has it. 2 was a pistol of its own: read as GUN_RIFLE
enum { GUN_RIFLE, GUN_SHOTGUN, GUN_COUNT };
// The simulator's targets and ranges (BP_TARGET, BP_THEME)
enum { TG_RINGS, TG_GRID_CM, TG_GRID_IN, TG_DEER, TG_GONG, TG_IPSC, TG_MAGPIE, TG_RABBIT, TG_BIGFOOT, TG_ALIEN, TG_REPTILE,
	TG_MALLARD, TG_GOOSE, TG_GEL, TG_CAR, TG_COUNT };
// A live target turned: broadside, quartering away or toward, facing the shooter, facing away
enum { FC_BROADSIDE, FC_QUARTER_AWAY, FC_QUARTER_TO, FC_FACING, FC_AWAY, FC_COUNT };
enum { TH_ALPINE, TH_DESERT, TH_NIGHT, TH_SNOW, TH_A51, TH_COUNT };	// TH_NIGHT: the desert at night through night vision
// The wind flags along the range: none, one halfway, a quarter or three quarters out, all three, one every 100 m
enum { FL_OFF, FL_HALF, FL_NEAR, FL_FAR, FL_THREE, FL_EVERY100, FL_COUNT };
// The reptilian in a vehicle: not aboard, at the wheel, beside the driver
enum { RD_NONE, RD_DRIVER, RD_PASSENGER, RD_COUNT };

extern int16_t ball_p[BP_COUNT];
extern const tr_id_t ball_target_names[TG_COUNT];
// The shotgun's shot is what the profile shoots (not a rifle's or a pistol's load)
static inline bool ball_shotgun(void) { return CONFIG_BALLISTICS_SHOTGUN && ball_p[BP_GUN] == GUN_SHOTGUN; }

// A value changed: the solutions are worked out again at the next tick, the profile saved a little later
void ball_changed(void);
// How the target stands as shown (FC_*): a vehicle only ever square on, its quartering facings shown broadside
uint8_t ball_facing(void);
// Where the reptilian sits in the vehicle shown (RD_*): RD_NONE for any other target
uint8_t ball_rider(void);
// The profile read from the codeplug once (the first time either screen opens)
void ball_load(void);
// The scope in use (the custom one built from the profile) and its reticle
const opt_scope_t *ball_scope(void);
const opt_reticle_t *ball_reticle(void);
// A profile value as the solver takes it: the sight's own where the sight sets it (a red dot's zero, a pistol's
// sights' zero and height), else the profile's
int16_t ball_value(uint8_t id);
// The solver's inputs from the profile: the GPS's latitude for Coriolis when there is a fix
void ball_inputs(ball_rifle_t *r, ball_env_t *e);
// Room for 40 solved points and their ranges, shared by the screens that solve in the tick (one at a time)
ball_point_t *ball_points(uint16_t **ranges);
#define BALL_POINTS	40
// The solution at the profile's range, worked out at the last tick (false: none, or out of reach)
bool ball_main(ball_point_t *p);
// Whole clicks of the scope's turret for an angle, rounded
int32_t ball_clicks(int32_t urad);
// An angle in the scope's unit, one decimal: "2.4 mil", "8.3 MOA"
void ball_sb_angle(sbuf_t *b, int32_t urad, bool unit);
// Speed and energy in the units shown: fps and ft-lb
uint32_t ball_fps(uint32_t mm_s);
uint32_t ball_ftlb(uint32_t joule);
// Solve now at range_m (and the chronograph's distance when chrono_m isn't 0): for a shot in the simulator
bool ball_shot(uint16_t range_m, ball_point_t *at, uint16_t chrono_m, ball_point_t *at_chrono);

// The simulator (ui_scope.c, CONFIG_BALLISTICS_SIM): its tick (true: draw again) and a reset when its profile changed
bool ui_scope_tick(uint32_t now_ms);
void ui_scope_changed(void);

#endif
