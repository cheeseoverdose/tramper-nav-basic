// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// Basic eTrex-style navigation (navigate.h, docs/spec/navigate.md 2-5).
//
// The area (hal_flash_map_t.navigate_*), in 4 KB sectors:
//   0      the area header: magic, layout version, size, CRC. Missing or wrong: the area is formatted (the first run)
//   1      the state log: 64-byte records appended (settings, target, trip computer, where the track starts); the
//          newest with a good CRC counts. Full: erased and started again
//   2-5    waypoints: 512 slots of 32 bytes. A slot is empty (all 0xFF), used (0xA5) or deleted (0x00): a delete
//          programs one byte, and a sector full of deleted slots is rewritten through the storage journal
//   6-7    spare
//   8-     the track ring: each sector a 16-byte header (magic, sequence number) and 255 points of 16 bytes. The
//          newest sector has the highest sequence; the oldest is erased when the ring comes round to it
//
// A point or a waypoint is programmed with its commit byte last, so a power cut leaves either nothing or a slot that
// reads as not written; readers skip anything whose check doesn't match.
#include <string.h>
#include "board.h"
#include "storage/storage.h"
#include "navigate/navigate.h"
#include "navigate/nav_geo.h"

#if CONFIG_NAVIGATE

#define SECTOR			STORAGE_SECTOR
#define S_HEADER		0u
#define S_STATE			1u
#define S_WPT			2u
#define WPT_SECTORS		4u
#define S_TRACK			8u
#define MIN_TRACK_SECTORS	4u

#define AREA_MAGIC		0x31564E54u	// "TNV1"
#define AREA_VERSION		1u
#define TRK_MAGIC		0x4B525454u	// "TTRK"
#define STATE_MAGIC		0x54534E54u	// "TNST"

#define PT_SIZE			16u
#define PT_HDR			16u
#define PTS_PER_SECTOR		((SECTOR - PT_HDR) / PT_SIZE)
#define PT_WRITTEN		0x7Eu		// a point's flags byte: bit 7 clear (an erased slot reads 0xFF)
#define PT_SEG			0x01u

#define WPT_SIZE		32u
#define WPTS_PER_SECTOR		(SECTOR / WPT_SIZE)
#define WPT_SLOTS		(WPT_SECTORS * WPTS_PER_SECTOR)
#define W_EMPTY			0xFFu
#define W_USED			0xA5u
#define W_DELETED		0x00u

#define STATE_SIZE		64u
#define STATES_PER_SECTOR	(SECTOR / STATE_SIZE)

#define LOG_MIN_M		15u		// a track point once this far from the last one ...
#define LOG_MIN_MS		2000u		// ... and at least this long after it
#define GAP_MS			60000u		// no fix this long: the next point starts a new segment
#define ODO_STEP_M		10u		// standing still, the odometer moves only in steps this long (GPS wander)
#define ODO_STEP_MOVING_M	3u
#define TRIP_DT_MAX_MS		5000u		// longer between fixes counts as this much
#define SAVE_SOON_MS		2000u		// a setting or the target changed: saved this long after
#define SAVE_TRIP_MS		600000u		// the trip computer: saved this often while it changes

static void nolock(void) { }
static void (*lock_fn)(void) = nolock;
static void (*unlock_fn)(void) = nolock;
#define LOCK()		lock_fn()
#define UNLOCK()	unlock_fn()

// The store: written by the housekeeping task only, read by others under LOCK (the track position) or straight from
// the flash
static struct {
	bool ready;
	bool failed;		// a write or erase failed: nothing more is written until a restart
	uint32_t base;		// the area's first byte
	uint32_t trk_sectors;
	bool have_cur;		// a track sector has a header (none since the area was formatted: false)
	uint32_t cur, cur_seq, cur_idx;	// the track sector written now, its sequence, its used slots
	uint32_t start_seq;	// the track starts at the sector with this sequence (a clear moves it on)
	uint32_t points;
	uint32_t state_slot, state_seq;
	uint16_t wpt_count;
	uint16_t next_number;
} st;

// The navigation state (LOCK for any field another task reads)
static struct {
	bool log_on;
	uint8_t zoom;
	nav_target_t target;
	nav_trip_t trip;
	bool have_fix;
	nav_fix_t pos;
	uint32_t fix_ms;
	bool moving;
	// the track logger: the last point it wrote
	bool logged_any, gap;
	int32_t log_lat, log_lon;
	uint32_t log_ms;
	// the trip computer
	bool anchor;
	int32_t a_lat, a_lon;
	uint32_t trip_ms, ms_acc;
	// requests (navigate_poll)
	bool req_mark;
	nav_wpt_t mark;
	uint16_t req_delete;
	uint16_t req_rename;
	char rename[NAV_NAME_LEN + 1];
	bool req_clear, req_trip_reset;
	// saving: a change marks state_dirty; the poll notes when it saw it (dirty_seen) and saves SAVE_SOON_MS later
	bool state_dirty, dirty_seen, trip_dirty;
	uint32_t dirty_ms, trip_saved_ms;
	// for the screens
	uint32_t serial;
	uint8_t last_error;
	uint32_t error_serial;
	uint16_t marked;
	uint32_t marked_serial;
} nv;

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static bool blank(const uint8_t *p, uint32_t n)
{
	for (uint32_t i = 0; i < n; i++) {
		if (p[i] != 0xFFu)
			return false;
	}
	return true;
}

// The flash, one operation at a time under the storage lock (the CPS and the settings share the chip)
static bool f_read(uint32_t a, void *b, uint32_t n)
{
	storage_lock();
	bool ok = board.flash->read(a, b, n);
	storage_unlock();
	return ok;
}

static bool fail_store(void)
{
	st.failed = true;
	return false;
}

static bool f_write(uint32_t a, const void *b, uint32_t n)
{
	storage_lock();
	bool ok = board.flash->write(a, b, n);
	storage_unlock();
	return ok || fail_store();
}

static bool f_erase(uint32_t a)
{
	storage_lock();
	bool ok = board.flash->erase(a);
	storage_unlock();
	return ok || fail_store();
}

static uint32_t sec_addr(uint32_t s) { return st.base + s * SECTOR; }
static uint32_t trk_addr(uint32_t i) { return sec_addr(S_TRACK + i); }
static uint32_t wpt_addr(uint32_t slot) { return sec_addr(S_WPT) + slot * WPT_SIZE; }

static void set_error(uint8_t e)
{
	nv.last_error = e;
	nv.error_serial++;
	nv.serial++;
}

static void name_copy(char *dst, const char *src)
{
	size_t n = 0;
	if (src != NULL) {
		while (n < NAV_NAME_LEN && src[n] != '\0') {
			dst[n] = src[n];
			n++;
		}
	}
	memset(dst + n, 0, NAV_NAME_LEN + 1 - n);
}

static void number_name(char *dst, uint16_t number)
{
	dst[0] = (char)('0' + number / 100u % 10u);
	dst[1] = (char)('0' + number / 10u % 10u);
	dst[2] = (char)('0' + number % 10u);
	memset(dst + 3, 0, NAV_NAME_LEN + 1 - 3);
}

// --- Track points ---

static uint8_t pt_check(const uint8_t *p)
{
	uint8_t s = 0x5Au;
	for (int i = 0; i < 15; i++)
		s = (uint8_t)(s + p[i]);
	return s;
}

static void pt_encode(uint8_t *p, const nav_point_t *pt)
{
	put32(&p[0], (uint32_t)pt->lat);
	put32(&p[4], (uint32_t)pt->lon);
	put32(&p[8], pt->time);
	put16(&p[12], (uint16_t)pt->alt_m);
	p[14] = (uint8_t)(PT_WRITTEN | (pt->seg_start ? PT_SEG : 0u));
	p[15] = pt_check(p);
}

static bool pt_decode(const uint8_t *p, nav_point_t *pt)
{
	if ((p[14] & 0x80u) != 0 || p[15] != pt_check(p))
		return false;
	pt->lat = (int32_t)get32(&p[0]);
	pt->lon = (int32_t)get32(&p[4]);
	pt->time = get32(&p[8]);
	pt->alt_m = (int16_t)get16(&p[12]);
	pt->seg_start = (p[14] & PT_SEG) != 0;
	return true;
}

// A track sector's header: true with its sequence when it is one
static bool trk_header(uint32_t i, uint32_t *seq)
{
	uint8_t h[PT_HDR];
	if (!f_read(trk_addr(i), h, sizeof h) || get32(&h[0]) != TRK_MAGIC || get32(&h[8]) != ~get32(&h[4]))
		return false;
	*seq = get32(&h[4]);
	return true;
}

// The used slots of a track sector: the written ones come first, so the first blank slot ends them
static uint32_t trk_used(uint32_t i)
{
	uint32_t lo = 0, hi = PTS_PER_SECTOR;
	while (lo < hi) {
		uint32_t mid = (lo + hi) / 2;
		uint8_t p[PT_SIZE];
		if (!f_read(trk_addr(i) + PT_HDR + mid * PT_SIZE, p, sizeof p))
			return mid;
		if (blank(p, sizeof p))
			hi = mid;
		else
			lo = mid + 1;
	}
	return lo;
}

static uint32_t trk_prev(uint32_t i)
{
	return i == 0 ? st.trk_sectors - 1 : i - 1;
}

// The points the ring always holds: every sector but the one being filled (just before the ring comes round it holds
// up to a sector more)
static uint32_t capacity(void)
{
	return (st.trk_sectors - 1u) * PTS_PER_SECTOR;
}

// Count the track's points: the current sector's, then each older one in sequence down to start_seq
static void trk_count(void)
{
	st.points = 0;
	if (!st.have_cur || st.cur_seq < st.start_seq)
		return;
	st.points = st.cur_idx;
	uint32_t i = st.cur, seq = st.cur_seq;
	for (uint32_t k = 1; k < st.trk_sectors; k++) {
		uint32_t s;
		i = trk_prev(i);
		if (seq == 0 || seq - 1u < st.start_seq || !trk_header(i, &s) || s != seq - 1u)
			break;
		seq = s;
		st.points += PTS_PER_SECTOR;
	}
}

// Append a point; opens (erases) the next sector of the ring when the current one is full
static bool trk_append(const nav_point_t *pt)
{
	if (!st.have_cur || st.cur_idx >= PTS_PER_SECTOR || st.cur_seq < st.start_seq) {
		uint32_t next = st.have_cur ? (st.cur + 1u) % st.trk_sectors : 0u;
		uint32_t seq = st.have_cur ? st.cur_seq + 1u : (st.start_seq != 0 ? st.start_seq : 1u);
		if (seq < st.start_seq)
			seq = st.start_seq;
		uint8_t h[PT_HDR];
		memset(h, 0xFF, sizeof h);
		put32(&h[0], TRK_MAGIC);
		put32(&h[4], seq);
		put32(&h[8], ~seq);
		if (!f_erase(trk_addr(next)) || !f_write(trk_addr(next), h, sizeof h))
			return false;
		LOCK();
		st.cur = next;
		st.cur_seq = seq;
		st.cur_idx = 0;
		st.have_cur = true;
		if (st.points > capacity())
			st.points = capacity();	// the ring came round onto the track's oldest sector: it went
		UNLOCK();
	}
	uint8_t p[PT_SIZE];
	pt_encode(p, pt);
	if (!f_write(trk_addr(st.cur) + PT_HDR + st.cur_idx * PT_SIZE, p, sizeof p))
		return false;
	LOCK();
	st.cur_idx++;
	st.points++;
	UNLOCK();
	return true;
}

uint32_t navigate_track_each(uint32_t max, bool (*fn)(const nav_point_t *p, void *ctx), void *ctx)
{
	LOCK();
	bool ok = st.ready && st.have_cur;
	uint32_t sec = st.cur, seq = st.cur_seq, used = st.cur_idx, start = st.start_seq;
	UNLOCK();
	if (!ok || seq < start)
		return 0;
	uint32_t n = 0;
	uint8_t buf[16 * PT_SIZE];
	for (uint32_t k = 0; k < st.trk_sectors && n < max; k++) {
		uint32_t hi = used;
		while (hi > 0 && n < max) {
			uint32_t lo = hi > 16u ? hi - 16u : 0u;
			if (!f_read(trk_addr(sec) + PT_HDR + lo * PT_SIZE, buf, (hi - lo) * PT_SIZE))
				return n;
			for (uint32_t i = hi; i-- > lo && n < max;) {
				nav_point_t p;
				if (pt_decode(&buf[(i - lo) * PT_SIZE], &p)) {
					n++;
					if (!fn(&p, ctx))
						return n;
				}
			}
			hi = lo;
		}
		uint32_t s;
		sec = trk_prev(sec);
		if (seq == 0 || seq - 1u < start || !trk_header(sec, &s) || s != seq - 1u)
			break;
		seq = s;
		used = PTS_PER_SECTOR;
	}
	return n;
}

bool navigate_track_oldest(nav_point_t *out)
{
	LOCK();
	bool ok = st.ready && st.have_cur;
	uint32_t sec = st.cur, seq = st.cur_seq, start = st.start_seq;
	UNLOCK();
	if (!ok || seq < start)
		return false;
	// Back through the headers to the oldest sector of the track, then its first good point
	for (uint32_t k = 1; k < st.trk_sectors; k++) {
		uint32_t s, prev = trk_prev(sec);
		if (seq == 0 || seq - 1u < start || !trk_header(prev, &s) || s != seq - 1u)
			break;
		sec = prev;
		seq = s;
	}
	for (uint32_t tries = 0; tries < st.trk_sectors; tries++) {
		uint8_t buf[16 * PT_SIZE];
		for (uint32_t lo = 0; lo < PTS_PER_SECTOR; lo += 16u) {
			uint32_t n = PTS_PER_SECTOR - lo < 16u ? PTS_PER_SECTOR - lo : 16u;
			if (!f_read(trk_addr(sec) + PT_HDR + lo * PT_SIZE, buf, n * PT_SIZE))
				return false;
			for (uint32_t i = 0; i < n; i++) {
				if (pt_decode(&buf[i * PT_SIZE], out))
					return true;
				if (blank(&buf[i * PT_SIZE], PT_SIZE))
					return false;	// the end of the written slots
			}
		}
		// a sector of nothing readable: the next newer one
		if (sec == st.cur)
			return false;
		sec = (sec + 1u) % st.trk_sectors;
	}
	return false;
}

// --- Waypoints ---

static uint16_t wpt_check(const uint8_t *r)
{
	uint16_t s = 0;
	for (int i = 1; i < 32; i++) {
		if (i != 26 && i != 27)
			s = (uint16_t)(s + r[i]);
	}
	return (uint16_t)(s ^ 0xA55Au);
}

static void wpt_encode(uint8_t *r, const nav_wpt_t *w)
{
	memset(r, 0xFF, WPT_SIZE);
	r[0] = W_USED;
	r[1] = 0xFFu;	// the symbol: none yet
	put16(&r[2], w->number);
	memset(&r[4], 0, 12);
	memcpy(&r[4], w->name, strnlen(w->name, NAV_NAME_LEN));
	put32(&r[16], (uint32_t)w->lat);
	put32(&r[20], (uint32_t)w->lon);
	put16(&r[24], (uint16_t)w->alt_m);
	put32(&r[28], w->time);
	put16(&r[26], wpt_check(r));
}

static bool wpt_decode(const uint8_t *r, nav_wpt_t *w)
{
	if (r[0] != W_USED || get16(&r[26]) != wpt_check(r))
		return false;
	w->number = get16(&r[2]);
	memcpy(w->name, &r[4], NAV_NAME_LEN);
	w->name[NAV_NAME_LEN] = '\0';
	w->lat = (int32_t)get32(&r[16]);
	w->lon = (int32_t)get32(&r[20]);
	w->alt_m = (int16_t)get16(&r[24]);
	w->time = get32(&r[28]);
	return w->number != 0;
}

// Every slot, 8 at a time: fn(slot, record) until it returns false. False when the flash can't be read
static bool wpt_slots(bool (*fn)(uint32_t slot, const uint8_t *r, void *ctx), void *ctx)
{
	uint8_t buf[8 * WPT_SIZE];
	for (uint32_t s = 0; s < WPT_SLOTS; s += 8u) {
		if (!f_read(wpt_addr(s), buf, sizeof buf))
			return false;
		for (uint32_t i = 0; i < 8u; i++) {
			if (!fn(s + i, &buf[i * WPT_SIZE], ctx))
				return true;
		}
	}
	return true;
}

typedef struct {
	bool (*fn)(const nav_wpt_t *w, void *ctx);
	void *ctx;
	uint16_t n;
} each_t;

static bool each_slot(uint32_t slot, const uint8_t *r, void *ctx)
{
	(void)slot;
	each_t *e = ctx;
	nav_wpt_t w;
	if (!wpt_decode(r, &w))
		return true;
	w.slot = (uint16_t)slot;
	e->n++;
	return e->fn(&w, e->ctx);
}

uint16_t navigate_wpt_each(bool (*fn)(const nav_wpt_t *w, void *ctx), void *ctx)
{
	if (!st.ready)
		return 0;
	each_t e = { fn, ctx, 0 };
	(void)wpt_slots(each_slot, &e);
	return e.n;
}

typedef struct {
	uint16_t number;
	bool found;
	uint32_t slot;
	nav_wpt_t w;
} find_t;

static bool find_slot(uint32_t slot, const uint8_t *r, void *ctx)
{
	find_t *f = ctx;
	nav_wpt_t w;
	if (wpt_decode(r, &w) && w.number == f->number) {
		f->found = true;
		f->slot = slot;
		w.slot = (uint16_t)slot;
		f->w = w;
		return false;
	}
	return true;
}

static bool wpt_locate(uint16_t number, find_t *f)
{
	memset(f, 0, sizeof *f);
	f->number = number;
	return st.ready && number != 0 && wpt_slots(find_slot, f) && f->found;
}

bool navigate_wpt_at(uint16_t slot, nav_wpt_t *out)
{
	uint8_t r[WPT_SIZE];
	if (!st.ready || slot >= WPT_SLOTS || !f_read(wpt_addr(slot), r, sizeof r) || !wpt_decode(r, out))
		return false;
	out->slot = slot;
	return true;
}

bool navigate_wpt_find(uint16_t number, nav_wpt_t *out)
{
	find_t f;
	if (!wpt_locate(number, &f))
		return false;
	*out = f.w;
	return true;
}

typedef struct {
	uint16_t count, max_number;
	uint32_t free_slot;		// the first blank slot, WPT_SLOTS for none
	uint8_t used[(NAV_NUMBER_MAX + 8) / 8];	// numbers in use (a free one after 999 wraps)
	uint32_t waste[WPT_SECTORS];	// per sector: slots neither blank nor in use (deleted, torn)
} survey_t;

static bool survey_slot(uint32_t slot, const uint8_t *r, void *ctx)
{
	survey_t *s = ctx;
	nav_wpt_t w;
	if (wpt_decode(r, &w)) {
		s->count++;
		if (w.number > s->max_number)
			s->max_number = w.number;
		if (w.number <= NAV_NUMBER_MAX)
			s->used[w.number / 8u] |= (uint8_t)(1u << (w.number % 8u));
	} else if (blank(r, WPT_SIZE)) {
		if (s->free_slot == WPT_SLOTS)
			s->free_slot = slot;
	} else {
		s->waste[slot / WPTS_PER_SECTOR]++;
	}
	return true;
}

static bool wpt_survey(survey_t *s)
{
	memset(s, 0, sizeof *s);
	s->free_slot = WPT_SLOTS;
	return wpt_slots(survey_slot, s);
}

// The lowest number not in use above the newest, wrapping after 999; 0 when all are taken
static uint16_t free_number(const survey_t *s)
{
	for (uint32_t k = 1; k <= NAV_NUMBER_MAX; k++) {
		uint16_t n = (uint16_t)((s->max_number + k - 1u) % NAV_NUMBER_MAX + 1u);
		if ((s->used[n / 8u] & (1u << (n % 8u))) == 0)
			return n;
	}
	return 0;
}

// Make room: rewrite the sector with the most wasted slots with them blank, through the journal (a power cut keeps
// the old sector or the new one). False when there is no waste or the shared buffer is taken
static uint8_t wpt_compact(const survey_t *s)
{
	uint32_t best = WPT_SECTORS, most = 0;
	for (uint32_t i = 0; i < WPT_SECTORS; i++) {
		if (s->waste[i] > most) {
			most = s->waste[i];
			best = i;
		}
	}
	if (best == WPT_SECTORS)
		return NAV_ERR_FULL;
	uint8_t *buf = storage_buffer_acquire();
	if (buf == NULL)
		return NAV_ERR_BUSY;
	uint32_t a = sec_addr(S_WPT + best);
	bool ok = f_read(a, buf, SECTOR);
	if (ok) {
		for (uint32_t i = 0; i < WPTS_PER_SECTOR; i++) {
			nav_wpt_t w;
			if (!wpt_decode(&buf[i * WPT_SIZE], &w))
				memset(&buf[i * WPT_SIZE], 0xFF, WPT_SIZE);
		}
		ok = storage_sector_write(a, buf);
	}
	storage_buffer_release();
	return ok ? NAV_OK : NAV_ERR_STORE;
}

// Write a waypoint into a blank slot (compacting first when there is none). renumber: a number already in use (the
// automatic numbers wrapped) moves on to a free one, and an automatic name with it
static uint8_t wpt_store(nav_wpt_t *w, bool renumber)
{
	survey_t s;
	if (!wpt_survey(&s))
		return NAV_ERR_STORE;
	if (renumber && w->number <= NAV_NUMBER_MAX && (s.used[w->number / 8u] & (1u << (w->number % 8u))) != 0) {
		char auto_name[NAV_NAME_LEN + 1];
		number_name(auto_name, w->number);
		bool was_auto = strcmp(w->name, auto_name) == 0;
		w->number = free_number(&s);
		if (w->number == 0)
			return NAV_ERR_FULL;
		if (was_auto)
			number_name(w->name, w->number);
	}
	if (s.free_slot == WPT_SLOTS) {
		uint8_t e = wpt_compact(&s);
		if (e != NAV_OK)
			return e;
		if (!wpt_survey(&s) || s.free_slot == WPT_SLOTS)
			return NAV_ERR_FULL;
	}
	uint8_t r[WPT_SIZE];
	wpt_encode(r, w);
	uint32_t a = wpt_addr(s.free_slot);
	// the record first, the state byte last: a cut leaves a slot that isn't blank and isn't used (compacted later)
	if (!f_write(a + 1u, &r[1], WPT_SIZE - 1u) || !f_write(a, &r[0], 1u))
		return NAV_ERR_STORE;
	return NAV_OK;
}

static bool wpt_kill(uint32_t slot)
{
	uint8_t z = W_DELETED;
	return f_write(wpt_addr(slot), &z, 1u);
}

// --- The state log ---

static uint32_t crc_of(const uint8_t *p, uint32_t n)
{
	return storage_crc32(0, p, n);
}

static void state_encode(uint8_t *r)
{
	memset(r, 0xFF, STATE_SIZE);
	put32(&r[0], STATE_MAGIC);
	put32(&r[4], st.state_seq);
	LOCK();
	r[8] = (uint8_t)(0xFEu | (nv.log_on ? 1u : 0u));
	r[9] = nv.zoom;
	r[10] = nv.target.kind;
	r[11] = 0;
	put16(&r[12], nv.target.number);
	memset(&r[14], 0, 12);
	memcpy(&r[14], nv.target.name, strnlen(nv.target.name, NAV_NAME_LEN));
	put32(&r[26], (uint32_t)nv.target.lat);
	put32(&r[30], (uint32_t)nv.target.lon);
	put32(&r[34], nv.trip.odo_m);
	put32(&r[38], nv.trip.moving_s);
	put32(&r[42], nv.trip.stopped_s);
	put16(&r[46], nv.trip.max_kmh);
	put16(&r[48], (uint16_t)nv.trip.alt_max);
	put16(&r[50], (uint16_t)nv.trip.alt_min);
	UNLOCK();
	put32(&r[52], st.start_seq);
	put32(&r[60], crc_of(r, 60));
}

static bool state_decode(const uint8_t *r)
{
	if (get32(&r[0]) != STATE_MAGIC || get32(&r[60]) != crc_of(r, 60))
		return false;
	st.state_seq = get32(&r[4]);
	nv.log_on = (r[8] & 1u) != 0;
	nv.zoom = r[9] < NAV_ZOOM_COUNT ? r[9] : NAV_ZOOM_DEFAULT;
	nv.target.kind = r[10] <= NAV_TARGET_POINT ? r[10] : NAV_TARGET_NONE;
	nv.target.number = get16(&r[12]);
	memcpy(nv.target.name, &r[14], NAV_NAME_LEN);
	nv.target.name[NAV_NAME_LEN] = '\0';
	nv.target.lat = (int32_t)get32(&r[26]);
	nv.target.lon = (int32_t)get32(&r[30]);
	nv.trip.odo_m = get32(&r[34]);
	nv.trip.moving_s = get32(&r[38]);
	nv.trip.stopped_s = get32(&r[42]);
	nv.trip.max_kmh = get16(&r[46]);
	nv.trip.alt_max = (int16_t)get16(&r[48]);
	nv.trip.alt_min = (int16_t)get16(&r[50]);
	st.start_seq = get32(&r[52]);
	return true;
}

static bool state_save(uint32_t now_ms)
{
	uint32_t a = sec_addr(S_STATE);
	if (st.state_slot >= STATES_PER_SECTOR) {
		if (!f_erase(a))
			return false;
		st.state_slot = 0;
	}
	st.state_seq++;
	uint8_t r[STATE_SIZE];
	state_encode(r);
	// the CRC last: a cut leaves a record that doesn't count, and the one before it does
	if (!f_write(a + st.state_slot * STATE_SIZE, r, STATE_SIZE - 4u) ||
	    !f_write(a + st.state_slot * STATE_SIZE + STATE_SIZE - 4u, &r[STATE_SIZE - 4u], 4u))
		return false;
	st.state_slot++;
	LOCK();
	nv.state_dirty = nv.dirty_seen = nv.trip_dirty = false;
	nv.trip_saved_ms = now_ms;
	UNLOCK();
	return true;
}

static void state_load(void)
{
	uint8_t r[STATE_SIZE];
	st.state_slot = STATES_PER_SECTOR;
	for (uint32_t i = 0; i < STATES_PER_SECTOR; i++) {
		if (!f_read(sec_addr(S_STATE) + i * STATE_SIZE, r, sizeof r))
			return;
		if (blank(r, sizeof r)) {
			st.state_slot = i;
			return;
		}
		(void)state_decode(r);	// the newest good one wins: they are in order
	}
}

// --- Start-up ---

static bool header_ok(void)
{
	uint8_t h[16];
	return f_read(sec_addr(S_HEADER), h, sizeof h) && get32(&h[0]) == AREA_MAGIC && get32(&h[4]) == AREA_VERSION &&
	       get32(&h[8]) == st.trk_sectors + S_TRACK && get32(&h[12]) == crc_of(h, 12);
}

// The first run (or a broken header): empty the header, state and waypoint sectors and write a header. The track
// sectors are left: they are erased one at a time as the ring reaches them, and the old ones never count again
// because the track starts above the highest sequence there
static bool format(void)
{
	uint32_t top = 0;
	for (uint32_t i = 0; i < st.trk_sectors; i++) {
		uint32_t s;
		if (trk_header(i, &s) && s > top)
			top = s;
	}
	for (uint32_t s = 0; s < S_TRACK; s++) {
		if (!f_erase(sec_addr(s)))
			return false;
	}
	uint8_t h[16];
	put32(&h[0], AREA_MAGIC);
	put32(&h[4], AREA_VERSION);
	put32(&h[8], st.trk_sectors + S_TRACK);
	put32(&h[12], crc_of(h, 12));
	st.start_seq = top + 1u;
	st.state_slot = 0;
	return f_write(sec_addr(S_HEADER), h, sizeof h);
}

void navigate_set_lock(void (*lock)(void), void (*unlock)(void))
{
	lock_fn = lock != NULL ? lock : nolock;
	unlock_fn = unlock != NULL ? unlock : nolock;
}

static void trip_clear(void)
{
	memset(&nv.trip, 0, sizeof nv.trip);
	nv.trip.alt_max = nv.trip.alt_min = NAV_ALT_NONE;
	nv.anchor = false;
	nv.ms_acc = 0;
}

bool navigate_init(uint32_t now_ms)
{
	memset(&st, 0, sizeof st);
	memset(&nv, 0, sizeof nv);
	nv.log_on = true;
	nv.zoom = NAV_ZOOM_DEFAULT;
	trip_clear();
	nv.trip_saved_ms = now_ms;
	const hal_flash_map_t *m = storage_map();
	if (!storage_ready() || m == NULL || board.flash == NULL || board.flash->erase_size != SECTOR ||
	    m->navigate_size < (S_TRACK + MIN_TRACK_SECTORS) * SECTOR || m->navigate_addr % SECTOR != 0 ||
	    m->navigate_size % SECTOR != 0 || m->navigate_addr > board.flash->size ||
	    m->navigate_size > board.flash->size - m->navigate_addr)
		return false;
	st.base = m->navigate_addr;
	st.trk_sectors = m->navigate_size / SECTOR - S_TRACK;
	if (!header_ok()) {
		if (!format())
			return false;
	} else {
		state_load();
	}
	// The newest track sector
	for (uint32_t i = 0; i < st.trk_sectors; i++) {
		uint32_t s;
		if (trk_header(i, &s) && (!st.have_cur || s > st.cur_seq)) {
			st.have_cur = true;
			st.cur = i;
			st.cur_seq = s;
		}
	}
	if (st.have_cur)
		st.cur_idx = trk_used(st.cur);
	trk_count();
	survey_t s;
	if (wpt_survey(&s)) {
		st.wpt_count = s.count;
		st.next_number = free_number(&s);
	}
	st.ready = true;
	nv.serial++;
	return true;
}

// --- Fixes: the trip computer and the track log ---

void navigate_fix(const nav_fix_t *f, uint32_t now_ms)
{
	LOCK();
	if (f == NULL) {
		if (nv.have_fix && now_ms - nv.fix_ms >= NAV_FIX_STALE_MS) {
			nv.have_fix = false;
			nv.moving = false;
			nv.trip_ms = 0;
			nv.serial++;
		}
		if (nv.logged_any && now_ms - nv.log_ms >= GAP_MS)
			nv.gap = true;
		UNLOCK();
		return;
	}
	nv.pos = *f;
	nv.fix_ms = now_ms;
	nv.have_fix = true;
	nv.moving = f->speed_kmh != NAV_SPEED_NONE && f->speed_kmh >= 1u;
	// The trip computer's clocks: the time since the last fix, moving or standing
	if (nv.trip_ms != 0) {
		uint32_t dt = now_ms - nv.trip_ms;
		nv.ms_acc += dt > TRIP_DT_MAX_MS ? TRIP_DT_MAX_MS : dt;
		uint32_t s = nv.ms_acc / 1000u;
		nv.ms_acc %= 1000u;
		if (nv.moving)
			nv.trip.moving_s += s;
		else
			nv.trip.stopped_s += s;
	}
	nv.trip_ms = now_ms;
	// The odometer in steps, so a GPS that wanders while standing adds nothing
	if (!nv.anchor) {
		nv.anchor = true;
		nv.a_lat = f->lat;
		nv.a_lon = f->lon;
	} else {
		uint32_t d = nav_distance_m(nv.a_lat, nv.a_lon, f->lat, f->lon);
		if (d >= (nv.moving ? ODO_STEP_MOVING_M : ODO_STEP_M)) {
			nv.trip.odo_m += d;
			nv.a_lat = f->lat;
			nv.a_lon = f->lon;
		}
	}
	if (f->speed_kmh != NAV_SPEED_NONE && f->speed_kmh > nv.trip.max_kmh)
		nv.trip.max_kmh = f->speed_kmh;
	if (f->alt_m != NAV_ALT_NONE) {
		if (nv.trip.alt_max == NAV_ALT_NONE || f->alt_m > nv.trip.alt_max)
			nv.trip.alt_max = f->alt_m;
		if (nv.trip.alt_min == NAV_ALT_NONE || f->alt_m < nv.trip.alt_min)
			nv.trip.alt_min = f->alt_m;
	}
	nv.trip_dirty = true;
	// The track log: a point once moved far enough, the first one after start-up or a gap starting a segment
	bool log = false, seg = false;
	if (nv.log_on && st.ready && !st.failed) {
		if (!nv.logged_any || nv.gap) {
			log = seg = true;
		} else if (now_ms - nv.log_ms >= LOG_MIN_MS &&
			   nav_distance_m(nv.log_lat, nv.log_lon, f->lat, f->lon) >= LOG_MIN_M) {
			log = true;
		}
	}
	nv.serial++;
	UNLOCK();
	if (!log)
		return;
	nav_point_t p = { f->lat, f->lon, f->alt_m, f->time, seg };
	if (!trk_append(&p)) {
		LOCK();
		set_error(NAV_ERR_STORE);
		UNLOCK();
		return;
	}
	LOCK();
	nv.logged_any = true;
	nv.gap = false;
	nv.log_lat = f->lat;
	nv.log_lon = f->lon;
	nv.log_ms = now_ms;
	nv.serial++;
	UNLOCK();
}

// --- Requests ---

uint16_t navigate_mark(const char *name)
{
	LOCK();
	uint8_t e = !st.ready ? NAV_ERR_OFF : !nv.have_fix ? NAV_ERR_NO_FIX : st.failed ? NAV_ERR_STORE :
		    nv.req_mark ? NAV_ERR_BUSY : st.wpt_count >= NAV_WPT_MAX || st.next_number == 0 ? NAV_ERR_FULL : NAV_OK;
	uint16_t number = 0;
	if (e == NAV_OK) {
		number = st.next_number;
		memset(&nv.mark, 0, sizeof nv.mark);
		nv.mark.number = number;
		if (name != NULL && name[0] != '\0')
			name_copy(nv.mark.name, name);
		else
			number_name(nv.mark.name, number);
		nv.mark.lat = nv.pos.lat;
		nv.mark.lon = nv.pos.lon;
		nv.mark.alt_m = nv.pos.alt_m;
		nv.mark.time = nv.pos.time;
		nv.req_mark = true;
		// the next one's number: the one after, wrapping; navigate_poll finds a free one if that is taken
		st.next_number = (uint16_t)(number % NAV_NUMBER_MAX + 1u);
		nv.serial++;
	} else {
		set_error(e);
	}
	UNLOCK();
	return number;
}

bool navigate_wpt_delete(uint16_t number)
{
	LOCK();
	bool ok = st.ready && nv.req_delete == 0 && number != 0;
	if (ok)
		nv.req_delete = number;
	else
		set_error(st.ready ? NAV_ERR_BUSY : NAV_ERR_OFF);
	UNLOCK();
	return ok;
}

bool navigate_wpt_rename(uint16_t number, const char *name)
{
	LOCK();
	bool ok = st.ready && nv.req_rename == 0 && number != 0 && name != NULL && name[0] != '\0';
	if (ok) {
		nv.req_rename = number;
		name_copy(nv.rename, name);
	} else {
		set_error(st.ready ? NAV_ERR_BUSY : NAV_ERR_OFF);
	}
	UNLOCK();
	return ok;
}

static void target_set(uint8_t kind, uint16_t number, const char *name, int32_t lat, int32_t lon)
{
	LOCK();
	nv.target.kind = kind;
	nv.target.number = number;
	name_copy(nv.target.name, name);
	nv.target.lat = lat;
	nv.target.lon = lon;
	nv.state_dirty = true;
	nv.serial++;
	UNLOCK();
}

bool navigate_goto_wpt(uint16_t number)
{
	nav_wpt_t w;
	if (!navigate_wpt_find(number, &w)) {
		LOCK();
		set_error(NAV_ERR_NOT_FOUND);
		UNLOCK();
		return false;
	}
	target_set(NAV_TARGET_WPT, w.number, w.name, w.lat, w.lon);
	return true;
}

void navigate_goto_point(int32_t lat, int32_t lon, const char *name)
{
	target_set(NAV_TARGET_POINT, 0, name, lat, lon);
}

void navigate_stop(void)
{
	target_set(NAV_TARGET_NONE, 0, NULL, 0, 0);
}

void navigate_track_clear(void)
{
	LOCK();
	nv.req_clear = true;
	UNLOCK();
}

void navigate_trip_reset(void)
{
	LOCK();
	nv.req_trip_reset = true;
	UNLOCK();
}

void navigate_set_log(bool on)
{
	LOCK();
	if (nv.log_on != on) {
		nv.log_on = on;
		nv.gap = true;	// the track goes on as a new segment when it starts again
		nv.state_dirty = true;
		nv.serial++;
	}
	UNLOCK();
}

void navigate_set_zoom(uint8_t zoom)
{
	LOCK();
	if (zoom < NAV_ZOOM_COUNT && zoom != nv.zoom) {
		nv.zoom = zoom;
		nv.state_dirty = true;
		nv.serial++;
	}
	UNLOCK();
}

void navigate_view(nav_view_t *out)
{
	LOCK();
	out->ready = st.ready;
	out->log_on = nv.log_on;
	out->fix = nv.have_fix;
	out->pos = nv.pos;
	out->fix_ms = nv.fix_ms;
	out->moving = nv.moving;
	out->target = nv.target;
	out->trip = nv.trip;
	out->wpt_count = st.wpt_count;
	out->points = st.points;
	out->capacity = st.ready ? capacity() : 0;
	out->zoom = nv.zoom;
	out->serial = nv.serial;
	out->last_error = nv.last_error;
	out->error_serial = nv.error_serial;
	out->marked = nv.marked;
	out->marked_serial = nv.marked_serial;
	UNLOCK();
}

// --- The housekeeping side of the requests ---

static void do_mark(void)
{
	LOCK();
	nav_wpt_t w = nv.mark;
	UNLOCK();
	uint8_t e = wpt_store(&w, true);
	LOCK();
	nv.req_mark = false;
	if (e == NAV_OK) {
		st.wpt_count++;
		nv.marked = w.number;
		nv.marked_serial++;
		if (w.number >= st.next_number)
			st.next_number = (uint16_t)(w.number % NAV_NUMBER_MAX + 1u);
		nv.serial++;
	} else {
		set_error(e);
	}
	UNLOCK();
}

static void do_delete(uint16_t number)
{
	find_t f;
	uint8_t e = wpt_locate(number, &f) ? (wpt_kill(f.slot) ? NAV_OK : NAV_ERR_STORE) : NAV_ERR_NOT_FOUND;
	LOCK();
	if (e == NAV_OK) {
		st.wpt_count--;
		if (nv.target.kind == NAV_TARGET_WPT && nv.target.number == number) {
			memset(&nv.target, 0, sizeof nv.target);
			nv.state_dirty = true;
		}
		nv.serial++;
	} else {
		set_error(e);
	}
	UNLOCK();
}

static void do_rename(uint16_t number, const char *name)
{
	find_t f;
	uint8_t e = NAV_ERR_NOT_FOUND;
	if (wpt_locate(number, &f)) {
		nav_wpt_t w = f.w;
		name_copy(w.name, name);
		// the new record goes into a blank slot first, then the old one goes: a cut in between leaves both, never
		// neither (a compaction keeps every used slot where it is, so f.slot still holds the old one)
		e = wpt_store(&w, false);
		if (e == NAV_OK && !wpt_kill(f.slot))
			e = NAV_ERR_STORE;
	}
	LOCK();
	if (e == NAV_OK) {
		if (nv.target.kind == NAV_TARGET_WPT && nv.target.number == number) {
			name_copy(nv.target.name, name);
			nv.state_dirty = true;
		}
		nv.serial++;
	} else {
		set_error(e);
	}
	UNLOCK();
}

void navigate_poll(uint32_t now_ms)
{
	if (!st.ready)
		return;
	LOCK();
	bool mark = nv.req_mark;
	uint16_t del = nv.req_delete, ren = nv.req_rename;
	char name[NAV_NAME_LEN + 1];
	memcpy(name, nv.rename, sizeof name);
	bool clear = nv.req_clear, reset = nv.req_trip_reset;
	nv.req_delete = nv.req_rename = 0;
	nv.req_clear = nv.req_trip_reset = false;
	UNLOCK();
	if (mark)
		do_mark();
	if (del != 0)
		do_delete(del);
	if (ren != 0)
		do_rename(ren, name);
	if (clear) {
		LOCK();
		if (st.have_cur) {
			st.start_seq = st.cur_seq + 1u;
			st.cur_idx = PTS_PER_SECTOR;	// the next point opens a new sector, the track's first
		}
		st.points = 0;
		nv.logged_any = false;
		nv.state_dirty = true;
		nv.serial++;
		UNLOCK();
	}
	if (reset) {
		LOCK();
		trip_clear();
		nv.trip_ms = 0;
		nv.state_dirty = true;
		nv.serial++;
		UNLOCK();
	}
	if (st.failed)
		return;
	LOCK();
	if (nv.state_dirty && !nv.dirty_seen) {
		nv.dirty_seen = true;
		nv.dirty_ms = now_ms;
	}
	bool due = (nv.state_dirty && now_ms - nv.dirty_ms >= SAVE_SOON_MS) ||
		   (nv.trip_dirty && now_ms - nv.trip_saved_ms >= SAVE_TRIP_MS);
	UNLOCK();
	if (due && !state_save(now_ms)) {
		LOCK();
		set_error(NAV_ERR_STORE);
		UNLOCK();
	}
}

void navigate_flush(uint32_t now_ms)
{
	if (!st.ready || st.failed)
		return;
	navigate_poll(now_ms);
	LOCK();
	bool due = nv.state_dirty || nv.trip_dirty;
	UNLOCK();
	if (due)
		(void)state_save(now_ms);
}

#endif
