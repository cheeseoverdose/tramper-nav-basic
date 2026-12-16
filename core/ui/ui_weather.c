// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// Tools > Weather (docs/spec/weather.md 3.3): the air where the radio is and nothing else. The reading Home and the
// calculator use (ui_svc_weather): the instrument's on the programming cable while it is taken and fresh, else the
// nearest APRS station's the settings take. A row for each value the reading has, then where it comes from and how
// old it is. Nothing to change here: the sources are the calculator's Weather page's (Cable weather, APRS weather)
#include "config.h"
#if CONFIG_WEATHER
#include <string.h>
#include "ui_nav.h"
#include "ui_svc.h"
#include "fmt.h"

enum { WR_TEMP, WR_RH, WR_DEW, WR_BARO, WR_PRESS, WR_WIND, WR_FROM, WR_AGE, WR_COUNT };
#define WR_OLD_HOST_S	60u		// as Home: the instrument sends every few seconds, so its link has dropped
#define WR_OLD_APRS_S	(20u * 60u)	// a station reports every 5 to 15 minutes

static ui_weather_t wx;
static uint8_t rows[WR_COUNT], nrows;
static uint32_t seen_serial, seen_age;

// The rows the reading has: read once a pass, by the count before the rows
static uint16_t wx_count(void)
{
	nrows = 0;
	if (!ui_svc_weather(&wx))
		return 0;
	for (uint8_t r = 0; r < WR_COUNT; r++) {
		bool on = true;
		switch (r) {
		case WR_TEMP: on = wx.temp_c10 != INT16_MIN; break;
		case WR_RH: on = wx.rh10 != 0xFFFFu; break;
		case WR_DEW: on = wx.dew_c10 != INT16_MIN; break;
		case WR_BARO: on = wx.baro_hpa10 != 0; break;
		case WR_PRESS: on = wx.press_hpa10 != 0; break;
		case WR_WIND: on = wx.wind_dms != 0xFFFFu; break;
		default: break;
		}
		if (on)
			rows[nrows++] = r;
	}
	return nrows;
}

static void deg_c(sbuf_t *b, int16_t c10)
{
	sb_fixed(b, c10, 1);
	sb_str(b, "\xb0" "C");
}

static void wx_item(uint16_t i, ui_item_t *it)
{
	if (i >= nrows)
		return;
	sbuf_t b, vb;
	sb_init(&b, it->label, sizeof it->label);
	sb_init(&vb, it->value, sizeof it->value);
	switch (rows[i]) {
	case WR_TEMP:
		sb_str(&b, TR(WX_LABEL_TEMPERATURE, TEXT_ALT_OPEN "Temperature" TEXT_ALT_NEXT "Temp" TEXT_ALT_CLOSE));
		deg_c(&vb, wx.temp_c10);
		break;
	case WR_RH:
		sb_str(&b, TR(WX_LABEL_HUMIDITY, "Humidity"));
		sb_u32(&vb, (wx.rh10 + 5u) / 10u, 1);
		sb_chr(&vb, '%');
		break;
	case WR_DEW:
		sb_str(&b, TR(WX_LABEL_DEW_POINT, "Dew point"));
		deg_c(&vb, wx.dew_c10);
		break;
	case WR_BARO:
		// reduced to sea level, as weather maps give it
		sb_str(&b, TR(WX_LABEL_BARO, "Baro"));
		sb_fixed(&vb, wx.baro_hpa10, 1);
		sb_str(&vb, " hPa");
		break;
	case WR_PRESS:
		// where the radio is: what the calculator solves with
		sb_str(&b, TR(WX_LABEL_STATION, TEXT_ALT_OPEN "Station pressure" TEXT_ALT_NEXT "Pressure" TEXT_ALT_CLOSE));
		sb_fixed(&vb, wx.press_hpa10, 1);
		sb_str(&vb, " hPa");
		break;
	case WR_WIND:
		// "SW 1.8 m/s": where it comes from, when known
		sb_str(&b, TR(WX_LABEL_WIND, "Wind"));
		if (wx.wind_from != 0xFFFFu) {
			sb_compass(&vb, wx.wind_from);
			sb_chr(&vb, ' ');
		}
		sb_fixed(&vb, wx.wind_dms, 1);
		sb_str(&vb, " m/s");
		break;
	case WR_FROM:
		// "Cable", or the station: "ZL1ABC-13 4.2 km NE", its call alone where that doesn't fit
		sb_str(&b, TR(WX_LABEL_FROM, "From"));
		if (wx.from == UI_WX_APRS) {
			if (wx.dist_m != UINT32_MAX) {
				sb_str(&vb, TEXT_ALT_OPEN);
				sb_str(&vb, wx.call);
				sb_chr(&vb, ' ');
				sb_range(&vb, wx.dist_m, wx.bearing);
				sb_str(&vb, TEXT_ALT_NEXT);
			}
			sb_str(&vb, wx.call);
			if (wx.dist_m != UINT32_MAX)
				sb_str(&vb, TEXT_ALT_CLOSE);
		} else {
			sb_str(&vb, TR(WX_VALUE_CABLE, "Cable"));
		}
		break;
	default:
		sb_str(&b, TR(WX_LABEL_UPDATED, "Updated"));
		sb_age(&vb, wx.age_s * 1000u);
		if (wx.age_s >= (wx.from == UI_WX_APRS ? WR_OLD_APRS_S : WR_OLD_HOST_S))
			it->flags |= UI_ITEM_WARN;
		break;
	}
}

// Once a pass: draw again for a new reading, the settings, or the age's next second
bool ui_weather_tick(void)
{
	if (ui_frame()->scr != SCR_WEATHER)
		return false;
	ui_weather_t w;
	bool have = ui_svc_weather(&w);
	uint32_t serial = have ? w.serial | 0x80000000u : 0, age = have ? w.age_s : 0;
	if (serial == seen_serial && age == seen_age)
		return false;
	seen_serial = serial;
	seen_age = age;
	return true;
}

const ui_scr_def_t ui_weather_screen = {
	.name = "weather", .flags = SF_LIST | SF_FIELD, .prefix = TRN(TOOLS_ROW_WEATHER, "Weather"),
	.hint = TRN(HINT_BACK, "Back"), .empty = TRN(WX_EMPTY, "No weather reading"),
	.count = wx_count, .item = wx_item,
};
#endif
