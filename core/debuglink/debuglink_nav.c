// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// DL_CMD_NAV (docs/spec/debuglink.md 3.31): what the navigation keeps, read over the cable by a computer that copies
// it (a GPX file, a small computer beside the radio): the state and the fix now, the track's points after a place, the
// waypoints and the courses. It only reads, but for FORGET (CONFIG_NAV_FORGET): the track's points of a time span
// deleted, where the copy's owner deleted that day of it. Never over the air (7.3). Without CONFIG_NAVIGATE,
// unavailable.
#include <string.h>
#include "config.h"
#include "hal_time.h"
#include "debuglink/debuglink.h"
#include "debuglink/debuglink_proto.h"
#if CONFIG_NAVIGATE
#include "navigate/navigate.h"
#endif

static size_t status_only(uint8_t *out, uint8_t value)
{
	out[0] = value;
	return 1u;
}

#if CONFIG_NAVIGATE
#define INFO_LEN	79u	// INFO's reply, the status included
#define TRACK_HDR	9u	// TRACK's reply before the points: status, flags, count, the last place
#define LIST_HDR	4u	// WPTS', COURSES': status, the next slot, count
#define FORGET_LEN	4u	// FORGET's (CONFIG_NAV_FORGET): status, waiting, done

static uint16_t get16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
}

static uint32_t get32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void put16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static void put_at(uint8_t *p, const nav_track_at_t *at)
{
	put32(p, at->seq);
	put16(p + 4, at->idx);
}

// The navigation's state, read once a command: kept off the host link task's stack (one command runs at a time)
static nav_view_t v;

static size_t info(uint8_t *out)
{
	uint8_t flags = (uint8_t)((v.ready ? DL_NAV_READY : 0u) | (v.fix ? DL_NAV_FIX : 0u) |
				  (v.log_on ? DL_NAV_RECORDING : 0u) | (v.gps_lock ? DL_NAV_LOCK : 0u) |
				  (v.moving ? DL_NAV_MOVING : 0u));
	memset(out, 0, INFO_LEN);
	out[0] = DL_ST_OK;
	out[1] = DL_NAV_VERSION;
	out[2] = flags;
	put16(&out[3], v.wpt_count);
	out[5] = v.course_count;
	put32(&out[6], v.points);
	put32(&out[10], v.capacity);
	nav_track_at_t oldest = { DL_NAV_NONE, 0xFFFFu }, newest = oldest;
	if (!navigate_track_ends(&oldest, &newest)) {
		oldest.seq = newest.seq = DL_NAV_NONE;
		oldest.idx = newest.idx = 0xFFFFu;
	}
	put_at(&out[14], &oldest);
	put_at(&out[20], &newest);
	const nav_fix_t *f = &v.pos;
	bool had = f->time != 0 || f->lat != 0 || f->lon != 0;	// a fix since start-up, fresh or not
	put32(&out[26], (uint32_t)f->lat);
	put32(&out[30], (uint32_t)f->lon);
	put16(&out[34], (uint16_t)f->alt_m);
	put32(&out[36], f->time);
	put16(&out[40], f->speed_kmh);
	put16(&out[42], f->course);
	put16(&out[44], f->hdop10);
	out[46] = f->sats;
	out[47] = f->mode;
	put32(&out[48], had ? hal_millis() - v.fix_ms : DL_NAV_NONE);
	out[52] = (uint8_t)(f->time != 0 ? nav_zone_q(v.set.utc_q, f->time) : v.set.utc_q);
	put32(&out[53], v.trip.odo_m);
	put32(&out[57], v.trip.moving_s);
	put32(&out[61], v.trip.stopped_s);
	put16(&out[65], v.trip.max_kmh);
	put16(&out[67], (uint16_t)v.trip.alt_max);
	put16(&out[69], (uint16_t)v.trip.alt_min);
	put32(&out[71], v.trip.ascent_m);
	put32(&out[75], v.trip.descent_m);
	return INFO_LEN;
}

typedef struct {
	uint8_t *out;
	size_t len;
	uint8_t count;
} pts_t;

static bool add_point(const nav_point_t *p, const nav_track_at_t *at, void *ctx)
{
	pts_t *k = ctx;
	uint8_t *o = k->out + k->len;
	(void)at;
	put32(&o[0], (uint32_t)p->lat);
	put32(&o[4], (uint32_t)p->lon);
	put32(&o[8], p->time);
	put16(&o[12], (uint16_t)p->alt_m);
	o[14] = p->seg_start ? 1u : 0u;
	k->len += DL_NAV_PT_SIZE;
	k->count++;
	return true;
}

static size_t track(const uint8_t *req, uint16_t len, uint8_t *out, size_t cap)
{
	if (len != 8u || cap < TRACK_HDR + DL_NAV_PT_SIZE)
		return status_only(out, DL_ST_BAD_ARG);
	nav_track_at_t after = { get32(&req[1]), get16(&req[5]) };
	bool none = after.seq == DL_NAV_NONE;
	uint32_t room = (uint32_t)((cap - TRACK_HDR) / DL_NAV_PT_SIZE);
	if (room > 255u)
		room = 255u;
	uint32_t max = req[7] != 0 && req[7] < room ? req[7] : room;
	pts_t k = { out, TRACK_HDR, 0 };
	bool from_oldest;
	// The place the next ask goes on from: the last slot read, a point or a deleted one (none read: an empty track,
	// and the next ask starts from nothing)
	nav_track_at_t end = { DL_NAV_NONE, 0xFFFFu };
	(void)navigate_track_after(none ? NULL : &after, max, &from_oldest, &end, add_point, &k);
	nav_track_at_t oldest, newest;
	bool more = k.count != 0 && navigate_track_ends(&oldest, &newest) &&
		    (end.seq < newest.seq || (end.seq == newest.seq && end.idx < newest.idx));
	out[0] = DL_ST_OK;
	out[1] = (uint8_t)((from_oldest ? DL_NAV_FROM_OLDEST : 0u) | (more ? DL_NAV_MORE : 0u));
	out[2] = k.count;
	put_at(&out[3], &end);
	return k.len;
}

#if CONFIG_NAV_FORGET
// The track's points of a time span deleted (navigate_track_forget), or with no span only how those stand
static size_t forget(const uint8_t *req, uint16_t len, uint8_t *out, size_t cap)
{
	if (len != 9u || cap < FORGET_LEN)
		return status_only(out, DL_ST_BAD_ARG);
	uint32_t from = get32(&req[1]), to = get32(&req[5]);
	uint8_t waiting;
	uint16_t done;
	if (from != 0 || to != 0) {
		if (to <= from)
			return status_only(out, DL_ST_BAD_ARG);
		if (!navigate_track_forget(from, to)) {
			// As many wait as may: asked again once one is done. Else the store takes no writes (one failed)
			navigate_track_forgets(&waiting, &done);
			return status_only(out, waiting >= NAV_FORGET_MAX ? DL_ST_BUSY : DL_ST_UNAVAILABLE);
		}
	}
	navigate_track_forgets(&waiting, &done);
	out[0] = DL_ST_OK;
	out[1] = waiting;
	put16(&out[2], done);
	return FORGET_LEN;
}
#endif

// The waypoints and the courses come in slot order, a reply's worth from a slot on
typedef struct {
	uint8_t *out;
	size_t len, cap;
	uint16_t from, next;
	uint8_t count;
} list_t;

static size_t name_len(const char *name)
{
	size_t n = 0;
	while (n < NAV_NAME_LEN && name[n] != '\0')
		n++;
	return n;
}

static bool add_wpt(const nav_wpt_t *w, void *ctx)
{
	list_t *l = ctx;
	if (w->slot < l->from)
		return true;
	size_t n = name_len(w->name);
	if (l->len + 18u + n > l->cap || l->count == 255u) {
		l->next = w->slot;	// the next reply starts here
		return false;
	}
	uint8_t *o = l->out + l->len;
	put16(&o[0], w->number);
	o[2] = w->symbol;
	put32(&o[3], (uint32_t)w->lat);
	put32(&o[7], (uint32_t)w->lon);
	put16(&o[11], (uint16_t)w->alt_m);
	put32(&o[13], w->time);
	o[17] = (uint8_t)n;
	memcpy(&o[18], w->name, n);
	l->len += 18u + n;
	l->count++;
	return true;
}

// A course's points are 100 bytes: kept off the stack too
static nav_course_t course;

static bool add_course(const nav_course_brief_t *b, void *ctx)
{
	list_t *l = ctx;
	if (b->slot < l->from || !navigate_course_at(b->slot, &course))
		return true;
	size_t n = name_len(course.name);
	size_t need = 4u + n + 2u * course.count;
	if (l->len + need > l->cap || l->count == 255u) {
		l->next = b->slot;
		return false;
	}
	uint8_t *o = l->out + l->len;
	put16(&o[0], course.number);
	o[2] = (uint8_t)n;
	memcpy(&o[3], course.name, n);
	o[3 + n] = course.count;
	for (uint8_t i = 0; i < course.count; i++)
		put16(&o[4 + n + 2u * i], course.points[i]);
	l->len += need;
	l->count++;
	return true;
}

static size_t list(uint8_t op, const uint8_t *req, uint16_t len, uint8_t *out, size_t cap)
{
	// The longest record must fit: a course of every point with the longest name
	if (len != 3u || cap < LIST_HDR + 4u + NAV_NAME_LEN + 2u * NAV_COURSE_POINTS)
		return status_only(out, DL_ST_BAD_ARG);
	list_t l = { out, LIST_HDR, cap, get16(&req[1]), DL_NAV_SLOT_END, 0 };
	if (op == DL_NAV_OP_WPTS)
		(void)navigate_wpt_each(add_wpt, &l);
	else
		(void)navigate_course_each(add_course, &l);
	out[0] = DL_ST_OK;
	put16(&out[1], l.next);
	out[3] = l.count;
	return l.len;
}
#endif	// CONFIG_NAVIGATE

size_t debuglink_cmd_nav(const uint8_t *req, uint16_t len, uint8_t *out, size_t cap)
{
#if CONFIG_NAVIGATE
	if (len < 1u)
		return status_only(out, DL_ST_BAD_ARG);
	navigate_view(&v);
	if (!v.ready && req[0] != DL_NAV_OP_INFO)
		return status_only(out, DL_ST_UNAVAILABLE);
	switch (req[0]) {
	case DL_NAV_OP_INFO:
		return len == 1u && cap >= INFO_LEN ? info(out) : status_only(out, DL_ST_BAD_ARG);
	case DL_NAV_OP_TRACK:
		return track(req, len, out, cap);
	case DL_NAV_OP_WPTS:
	case DL_NAV_OP_COURSES:
		return list(req[0], req, len, out, cap);
#if CONFIG_NAV_FORGET
	case DL_NAV_OP_FORGET:
		return forget(req, len, out, cap);
#endif
	default:
		return status_only(out, DL_ST_BAD_ARG);
	}
#else
	(void)req;
	(void)len;
	(void)cap;
	return status_only(out, DL_ST_UNAVAILABLE);
#endif
}
