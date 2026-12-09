// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// Basic eTrex-style navigation (docs/spec/navigate.md): a track log, waypoints, a go-to target and a trip computer,
// kept in the board's navigation area of the data flash (hal_flash_map_t.navigate_*).
//
// Two sides. The housekeeping task feeds GPS fixes (navigate_fix) and runs what the UI asked for (navigate_poll):
// every flash write and erase happens there. Other tasks (the UI) read a copy of the state (navigate_view), read
// waypoints and track points from the flash (the storage lock serializes them with the writes) and queue requests,
// which never wait for the flash. Built with CONFIG_NAVIGATE.
#ifndef NAVIGATE_H
#define NAVIGATE_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

#define NAV_NAME_LEN		10	// a waypoint's name, characters
#define NAV_WPT_MAX		500	// waypoints kept
#define NAV_NUMBER_MAX		999	// automatic names run 001 .. 999
#define NAV_ALT_NONE		INT16_MIN
#define NAV_SPEED_NONE		0xFFFFu
#define NAV_COURSE_NONE		0xFFFFu
#define NAV_ZOOM_COUNT		12	// the map's scales (ui_navigate.c has the meters)
#define NAV_ZOOM_DEFAULT	4
#define NAV_FIX_STALE_MS	5000u	// the last fix counts this long

// One GPS fix
typedef struct {
	int32_t lat, lon;	// 1e-7 degree
	int16_t alt_m;		// NAV_ALT_NONE: unknown
	uint16_t speed_kmh;	// NAV_SPEED_NONE: unknown
	uint16_t course;	// 0..359; NAV_COURSE_NONE: unknown or standing still
	uint32_t time;		// seconds since 2000-01-01 00:00 UTC, 0 unknown
} nav_fix_t;

typedef struct {
	uint16_t number;	// 1..NAV_NUMBER_MAX: the waypoint's identity
	char name[NAV_NAME_LEN + 1];
	int32_t lat, lon;
	int16_t alt_m;
	uint32_t time;		// when it was marked, as nav_fix_t.time
	uint16_t slot;		// where it is stored now (navigate_wpt_at), as a read found it
} nav_wpt_t;

typedef struct {
	int32_t lat, lon;
	int16_t alt_m;
	uint32_t time;
	bool seg_start;		// the first point after a gap: no line joins it to the point before
} nav_point_t;

typedef struct {
	uint32_t odo_m;		// distance moved
	uint32_t moving_s, stopped_s;	// with a fix, moving (1 km/h or more) or not
	uint16_t max_kmh;
	int16_t alt_max, alt_min;	// NAV_ALT_NONE until a fix has a height
} nav_trip_t;

enum { NAV_TARGET_NONE, NAV_TARGET_WPT, NAV_TARGET_POINT };
typedef struct {
	uint8_t kind;		// NAV_TARGET_*
	uint16_t number;	// NAV_TARGET_WPT: the waypoint
	char name[NAV_NAME_LEN + 1];
	int32_t lat, lon;
} nav_target_t;

// Why a request failed
enum { NAV_OK, NAV_ERR_NO_FIX, NAV_ERR_FULL, NAV_ERR_BUSY, NAV_ERR_STORE, NAV_ERR_NOT_FOUND, NAV_ERR_OFF };

typedef struct {
	bool ready;		// the flash area is there and usable
	bool log_on;		// the track log records
	bool fix;		// pos is a fix under NAV_FIX_STALE_MS old
	nav_fix_t pos;
	uint32_t fix_ms;	// when pos came (hal_millis)
	bool moving;		// the last fix's speed is 1 km/h or more
	nav_target_t target;
	nav_trip_t trip;
	uint16_t wpt_count;
	uint32_t points;	// track points since the track was last cleared
	uint32_t capacity;	// track points the area holds
	uint8_t zoom;		// the map's scale, 0 .. NAV_ZOOM_COUNT - 1
	uint32_t serial;	// moves when anything a screen shows changes
	uint8_t last_error;	// NAV_ERR_* of the newest request that failed
	uint32_t error_serial;	// moves with each failure
	uint16_t marked;	// the number the newest Mark wrote (0: none yet)
	uint32_t marked_serial;	// moves when a Mark is written
} nav_view_t;

// The short copy lock (another task reads while the housekeeping task writes); NULL for none (host tests)
void navigate_set_lock(void (*lock)(void), void (*unlock)(void));
// Start-up, after storage_init: find the area and what it holds; formats it the first time. False: no area
bool navigate_init(uint32_t now_ms);
// Housekeeping task, about once a second: a new GPS fix (NULL: none now). Logs the track and runs the trip computer
void navigate_fix(const nav_fix_t *f, uint32_t now_ms);
// Housekeeping task, every pass: the requests the UI queued, and the state saves that are due
void navigate_poll(uint32_t now_ms);
// Power off: save the state now
void navigate_flush(uint32_t now_ms);

void navigate_view(nav_view_t *out);

// --- Requests (any task; they run in navigate_poll) ---
// Mark the current position as a new waypoint, named after its number when name is NULL or empty. Returns the number
// it gets, 0 with no fix, no area or the waypoints full (the view's last_error says which)
uint16_t navigate_mark(const char *name);
bool navigate_wpt_delete(uint16_t number);
bool navigate_wpt_rename(uint16_t number, const char *name);
bool navigate_goto_wpt(uint16_t number);
void navigate_goto_point(int32_t lat, int32_t lon, const char *name);
void navigate_stop(void);
void navigate_track_clear(void);
void navigate_trip_reset(void);
void navigate_set_log(bool on);
void navigate_set_zoom(uint8_t zoom);

// --- Reading (any task; reads the flash) ---
bool navigate_wpt_find(uint16_t number, nav_wpt_t *out);
// The waypoint in a slot a read gave (a list keeps slots, not names); false when it isn't one now
bool navigate_wpt_at(uint16_t slot, nav_wpt_t *out);
// Every waypoint, in no particular order, until fn returns false. Returns how many it gave
uint16_t navigate_wpt_each(bool (*fn)(const nav_wpt_t *w, void *ctx), void *ctx);
// Track points, newest first, at most max, until fn returns false. Returns how many it gave
uint32_t navigate_track_each(uint32_t max, bool (*fn)(const nav_point_t *p, void *ctx), void *ctx);
// The oldest point of the track (TracBack's start); false when the track is empty
bool navigate_track_oldest(nav_point_t *out);

// The firmware's glue (navigate_glue.c): the board GPS from the position service into navigate_fix, then
// navigate_poll. The housekeeping loop calls it every pass
void navigate_glue_poll(uint32_t now_ms);

#endif
