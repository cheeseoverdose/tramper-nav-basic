// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The navigation screens' services (ui_svc.h) on core/navigate: straight through. The host simulator has its own
// (tests/host/sim/ui_sim.c), so the screens render without a flash.
#include "config.h"
#if CONFIG_NAVIGATE
#include "ui_svc.h"
#include "navigate/navigate.h"

void ui_svc_nav_view(nav_view_t *out) { navigate_view(out); }
uint16_t ui_svc_nav_mark(const char *name) { return navigate_mark(name); }
bool ui_svc_nav_wpt_delete(uint16_t number) { return navigate_wpt_delete(number); }
bool ui_svc_nav_wpt_rename(uint16_t number, const char *name) { return navigate_wpt_rename(number, name); }
bool ui_svc_nav_goto_wpt(uint16_t number) { return navigate_goto_wpt(number); }
void ui_svc_nav_goto_point(int32_t lat, int32_t lon, const char *name) { navigate_goto_point(lat, lon, name); }
void ui_svc_nav_stop(void) { navigate_stop(); }
void ui_svc_nav_track_clear(void) { navigate_track_clear(); }
bool ui_svc_nav_wpt_clear(void) { return navigate_wpt_clear(); }
bool ui_svc_nav_course_clear(void) { return navigate_course_clear(); }
bool ui_svc_nav_track_trim(void) { return navigate_track_trim(); }
uint32_t ui_svc_nav_aprs_each(uint32_t now_ms, uint32_t back_s, bool (*fn)(const nav_aprs_pt_t *p, void *ctx),
			      void *ctx)
{
	return navigate_aprs_each(now_ms, back_s, fn, ctx);
}
void ui_svc_nav_aprs_clear(void) { navigate_aprs_clear(); }
bool ui_svc_nav_aprs_trim(void) { return navigate_aprs_trim(); }
bool ui_svc_nav_wpt_trim(void) { return navigate_wpt_trim(); }
void ui_svc_nav_trip_reset(void) { navigate_trip_reset(); }
void ui_svc_nav_set_log(bool on) { navigate_set_log(on); }
void ui_svc_nav_set_zoom(uint8_t zoom) { navigate_set_zoom(zoom); }
bool ui_svc_nav_wpt_find(uint16_t number, nav_wpt_t *out) { return navigate_wpt_find(number, out); }
bool ui_svc_nav_wpt_at(uint16_t slot, nav_wpt_t *out) { return navigate_wpt_at(slot, out); }
uint16_t ui_svc_nav_wpt_each(bool (*fn)(const nav_wpt_t *w, void *ctx), void *ctx)
{
	return navigate_wpt_each(fn, ctx);
}
uint32_t ui_svc_nav_track_each(uint32_t max, bool (*fn)(const nav_point_t *p, void *ctx), void *ctx)
{
	return navigate_track_each(max, fn, ctx);
}
bool ui_svc_nav_track_oldest(nav_point_t *out) { return navigate_track_oldest(out); }
uint16_t ui_svc_nav_mark_at(int32_t lat, int32_t lon, const char *name) { return navigate_mark_at(lat, lon, name); }
uint16_t ui_svc_nav_mark_sym(bool here, int32_t lat, int32_t lon, const char *name, uint8_t symbol)
{
	return navigate_mark_sym(here, lat, lon, name, symbol);
}
void ui_svc_nav_set_settings(const nav_settings_t *s) { navigate_set_settings(s); }
bool ui_svc_nav_goto_course(uint16_t number, bool reverse) { return navigate_goto_course(number, reverse); }
bool ui_svc_nav_tracback(void) { return navigate_tracback(); }
uint16_t ui_svc_nav_course_save(const nav_course_t *c) { return navigate_course_save(c); }
bool ui_svc_nav_course_delete(uint16_t number) { return navigate_course_delete(number); }
bool ui_svc_nav_course_find(uint16_t number, nav_course_t *out) { return navigate_course_find(number, out); }
bool ui_svc_nav_course_brief(uint16_t slot, nav_course_brief_t *out) { return navigate_course_brief_at(slot, out); }
uint8_t ui_svc_nav_course_each(bool (*fn)(const nav_course_brief_t *c, void *ctx), void *ctx)
{
	return navigate_course_each(fn, ctx);
}
uint8_t ui_svc_nav_route_each(bool (*fn)(int32_t lat, int32_t lon, int16_t alt, void *ctx), void *ctx)
{
	return navigate_route_each(fn, ctx);
}
#endif
