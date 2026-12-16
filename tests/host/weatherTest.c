// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
/*
 * Host tests for the weather service (core/weather, docs/spec/weather.md): the instrument on the host port's NMEA MDA
 * sentences (their checksum, units, signs and ranges), the reading's freshness and serial, the sea level reduction
 * against the standard atmosphere's formula and back, and the APRS stations' reports: which source wins, the settings,
 * the nearest station, the station table, and the pressure at the radio's height.
 *
 *   make -C tests/host weatherTest && tests/host/weatherTest
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "weather/weather.h"

static int failures, checks;

#define CHECK(cond, ...) do { checks++; if (!(cond)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
	printf(__VA_ARGS__); printf("\n"); } } while (0)

// "$" body "*hh" with the checksum worked out here, so a test can't get it wrong
static const char *sentence(const char *body)
{
	static char s[128];
	unsigned sum = 0;
	for (const char *c = body; *c; c++) {
		sum ^= (unsigned char)*c;
	}
	snprintf(s, sizeof s, "$%s*%02X\r\n", body, sum);
	return s;
}

static bool feed(const char *body, uint32_t now)
{
	const char *s = sentence(body);
	return weather_nmea(s, strlen(s), now);
}

// What a Kestrel DROP D3 read through the bridge sends: station pressure in bars and inches, temperature, humidity,
// dew point, no wind
static void test_mda(void)
{
	weather_init();
	weather_t w;
	CHECK(!weather_get(&w, 1000, NULL), "no reading at start");
	uint32_t s0 = weather_serial();
	CHECK(feed("WIMDA,29.887,I,1.0121,B,22.57,C,,C,59.39,,14.26,C,,T,,M,,N,,M", 1000), "an MDA is the weather's");
	CHECK(weather_serial() == s0 + 1u, "the serial moves");
	CHECK(weather_get(&w, 2000, NULL), "fresh");
	CHECK(w.press_hpa10 == 10121, "pressure from bars: %u", w.press_hpa10);
	CHECK(w.temp_c10 == 226, "22.57 C rounds to 22.6: %d", w.temp_c10);
	CHECK(w.rh10 == 594, "59.39 %% rounds to 59.4: %u", w.rh10);
	CHECK(w.dew_c10 == 143, "dew point: %d", w.dew_c10);
	CHECK(w.wind_from == WEATHER_U16_NONE && w.wind_dms == WEATHER_U16_NONE, "no wind");
	CHECK(w.ms == 1000, "when");

	// Any talker; the inches when there are no bars; a frost
	CHECK(feed("IIMDA,29.887,I,,B,-3.45,C,,C,,,,C,,T,,M,,N,,M", 3000), "another talker");
	CHECK(weather_get(&w, 3000, NULL) && w.press_hpa10 == 10121, "inches: %u", w.press_hpa10);
	CHECK(w.temp_c10 == -35, "-3.45 C rounds away from zero to -3.5: %d", w.temp_c10);
	CHECK(w.rh10 == WEATHER_U16_NONE && w.dew_c10 == WEATHER_TEMP_NONE, "unknown stays unknown");

	// Wind in m/s, else in knots
	CHECK(feed("WIMDA,,I,1.0000,B,10.0,C,,C,50,,,C,270,T,,M,8.0,N,4.1,M", 4000), "wind");
	CHECK(weather_get(&w, 4000, NULL) && w.wind_from == 270 && w.wind_dms == 41, "m/s: %u %u", w.wind_from, w.wind_dms);
	CHECK(feed("WIMDA,,I,1.0000,B,10.0,C,,C,50,,,C,360,T,,M,8.0,N,,M", 4100), "wind in knots");
	CHECK(weather_get(&w, 4100, NULL) && w.wind_from == 0 && w.wind_dms == 41, "8 kn is 4.1 m/s, 360 is 0: %u %u",
	      w.wind_from, w.wind_dms);
}

static void test_refused(void)
{
	weather_init();
	weather_t w;
	uint32_t s0 = weather_serial();
	// Not the weather's: the caller hands them on
	const char *rmc = "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n";
	CHECK(!weather_nmea(rmc, strlen(rmc), 10), "a position sentence");
	const char *bad = "$WIMDA,29.887,I,1.0121,B,22.57,C,,C,59.39,,14.26,C,,T,,M,,N,,M*00\r\n";
	CHECK(!weather_nmea(bad, strlen(bad), 10), "a bad checksum");
	CHECK(!weather_nmea("$WIMDA", 6, 10), "too short");
	CHECK(!feed("MDA,,I,1.0121,B,20.0,C,,C,,,,C,,T,,M,,N,,M", 10), "no talker");
	CHECK(!feed("WIMDAX,,I,1.0121,B,20.0,C,,C,,,,C,,T,,M,,N,,M", 10), "another sentence");
	CHECK(weather_serial() == s0 && !weather_get(&w, 10, NULL), "nothing taken");
	// The weather's, with nothing usable: out of range, wrong units, malformed
	CHECK(feed("WIMDA,,I,2.5000,B,,C,,C,,,,C,,T,,M,,N,,M", 10), "a pressure out of range");
	CHECK(feed("WIMDA,,I,1.0121,X,99.0,C,,C,,,,C,,T,,M,,N,,M", 10), "bars with the wrong unit, too hot");
	CHECK(feed("WIMDA,,I,1.01.21,B,abc,C,,C,,,,C,,T,,M,,N,,M", 10), "malformed numbers");
	CHECK(weather_serial() == s0 && !weather_get(&w, 10, NULL), "still nothing taken");
	// Humidity alone isn't a reading
	CHECK(feed("WIMDA,,I,,B,,C,,C,40,,,C,,T,,M,,N,,M", 10) && !weather_get(&w, 10, NULL), "humidity alone");
	// A temperature alone is
	CHECK(feed("WIMDA,,I,,B,5.0,C,,C,,,,C,,T,,M,,N,,M", 10) && weather_get(&w, 10, NULL) && w.temp_c10 == 50 &&
	      w.press_hpa10 == 0, "temperature alone");
}

static void test_fresh(void)
{
	weather_init();
	weather_t w;
	uint32_t t = 0xFFFFF000u;	// across the clock's wrap
	CHECK(feed("WIMDA,,I,1.0121,B,20.0,C,,C,,,,C,,T,,M,,N,,M", t), "taken");
	CHECK(weather_get(&w, t + WEATHER_STALE_MS - 1u, NULL), "fresh to the last ms");
	CHECK(!weather_get(&w, t + WEATHER_STALE_MS, NULL), "stale after WEATHER_STALE_MS");
	CHECK(weather_get(&w, t - 50u, NULL), "a reading a little newer than the clock read counts");
	weather_init();
	CHECK(!weather_get(&w, t, NULL), "init forgets it");
}

// The reduction against 101325 (1 - 2.25577e-5 h)^5.25588
static void test_sea_level(void)
{
	CHECK(weather_sea_level(10121, 0) == 10121, "at sea level: %u", weather_sea_level(10121, 0));
	int worst = 0;
	for (int h = -600; h <= 6200; h += 7) {
		for (unsigned p = 5000; p <= 10800; p += 431) {
			double ha = h < -500 ? -500 : h > 6000 ? 6000 : h;
			double want = p / pow(1.0 - 2.25577e-5 * ha, 5.25588);
			int d = (int)weather_sea_level((uint16_t)p, h) - (int)lround(want);
			if (d < 0) {
				d = -d;
			}
			if (d > worst) {
				worst = d;
			}
		}
	}
	CHECK(worst <= 1, "within 0.1 hPa of the formula from -500 to 6000 m: %d", worst);
	// The bench in the user's example: 1012.1 hPa at 37 m
	CHECK(weather_sea_level(10121, 37) == 10165, "1012.1 hPa at 37 m: %u", weather_sea_level(10121, 37));
}

// And back: a sea level pressure as the station pressure at a height, the reduction's inverse
static void test_station(void)
{
	CHECK(weather_station(10165, 0) == 10165, "at sea level");
	int worst = 0;
	for (int h = -500; h <= 6000; h += 13) {
		for (unsigned p = 9000; p <= 10600; p += 97) {
			int d = (int)weather_sea_level(weather_station((uint16_t)p, h), h) - (int)p;
			d = d < 0 ? -d : d;
			worst = d > worst ? d : worst;
		}
	}
	// a station pressure is a smaller number: rounding it costs up to 0.1 hPa x (sea level / station) on the way up
	CHECK(worst <= 2, "the round trip within 0.2 hPa: %d", worst);
	CHECK(weather_station(10165, 37) == 10121, "1016.5 hPa at 37 m: %u", weather_station(10165, 37));
	CHECK(weather_station(10153, 1120) == 8875, "1015.3 hPa at Whakapapa's 1120 m: %u", weather_station(10153, 1120));
}

static weather_report_t report(const char *call, int32_t lat, int32_t lon, int16_t temp_c10)
{
	weather_report_t r;
	memset(&r, 0, sizeof r);
	snprintf(r.call, sizeof r.call, "%s", call);
	r.pos = lat != 0;
	r.lat = lat;
	r.lon = lon;
	r.alt_m = WEATHER_ALT_NONE;
	r.temp_c10 = temp_c10;
	r.rh10 = 500;
	r.baro_hpa10 = 10165;
	r.wind_from = 220;
	r.wind_dms = 18;
	return r;
}

#define HAM_LAT	-375000000	// the radio: Hamilton
#define HAM_LON	1752800000
#define KM	90090		// about a kilometer of latitude, 1e-7 degree

// The instrument wins while it is taken and fresh: it is where the radio is. Then the nearest APRS station's
static void test_sources(void)
{
	weather_init();
	weather_here_t here = { true, HAM_LAT, HAM_LON, 37 };
	weather_t w;
	CHECK(!weather_get(&w, 1000, &here), "nothing at start");
	weather_report_t far = report("ZL1ABC-13", HAM_LAT + 20 * KM, HAM_LON, 150);
	weather_report_t near = report("ZL1XYZ", HAM_LAT + 3 * KM, HAM_LON, 160);
	uint32_t s0 = weather_serial();
	weather_aprs(&far, 1000);
	CHECK(weather_serial() != s0, "a report moves the serial");
	CHECK(weather_get(&w, 2000, &here) && w.from == WEATHER_FROM_APRS && strcmp(w.call, "ZL1ABC-13") == 0 &&
	      w.temp_c10 == 150 && w.rh10 == 500 && w.wind_from == 220 && w.wind_dms == 18 && w.ms == 1000,
	      "the only station: %s %d", w.call, w.temp_c10);
	CHECK(w.dist_m > 19000 && w.dist_m < 21000 && w.bearing == 0, "its distance, north: %u %u", w.dist_m, w.bearing);
	CHECK(w.baro_hpa10 == 10165 && w.press_hpa10 == 10121, "its sea level pressure at our 37 m: %u %u",
	      w.baro_hpa10, w.press_hpa10);
	weather_aprs(&near, 1500);
	CHECK(weather_get(&w, 2000, &here) && strcmp(w.call, "ZL1XYZ") == 0, "the nearer one: %s", w.call);
	CHECK(!weather_local(&w, 2000), "an APRS station isn't the instrument");
	// The instrument, fresh, wins over the nearest station
	CHECK(feed("WIMDA,,I,1.0121,B,22.6,C,,C,59.4,,14.3,C,,T,,M,,N,,M", 2500), "the instrument");
	CHECK(weather_get(&w, 3000, &here) && w.from == WEATHER_FROM_HOST && w.temp_c10 == 226 && w.call[0] == '\0' &&
	      w.dist_m == WEATHER_DIST_NONE, "the instrument's: %d", w.temp_c10);
	CHECK(weather_local(&w, 3000) && w.temp_c10 == 226, "and it's the local one");
	// Stale: back to the station
	CHECK(weather_get(&w, 2500 + WEATHER_STALE_MS, &here) && w.from == WEATHER_FROM_APRS, "stale instrument");
	// Not taken: the station's even while the instrument is fresh, and nothing local for our beacons
	weather_set_sources(false, WEATHER_APRS_ALL, "ZL1ABC");
	CHECK(weather_get(&w, 3000, &here) && w.from == WEATHER_FROM_APRS && !weather_local(&w, 3000), "host off");
	// Only our callsign's, with any SSID or none: ZL1ABC-13 though it is farther
	weather_set_sources(false, WEATHER_APRS_MINE, "zl1abc-7");
	CHECK(weather_get(&w, 3000, &here) && strcmp(w.call, "ZL1ABC-13") == 0, "ours: %s", w.call);
	weather_set_sources(false, WEATHER_APRS_MINE, "ZL1AB");
	CHECK(!weather_get(&w, 3000, &here), "a shorter call isn't ours");
	weather_set_sources(false, WEATHER_APRS_MINE, "");
	CHECK(!weather_get(&w, 3000, &here), "without a callsign none is ours");
	weather_set_sources(false, WEATHER_APRS_OFF, "ZL1ABC");
	CHECK(!weather_get(&w, 3000, &here), "APRS off");
	weather_set_sources(true, WEATHER_APRS_OFF, "ZL1ABC");
	CHECK(weather_get(&w, 3000, &here) && w.from == WEATHER_FROM_HOST, "the instrument alone");
	// The settings move the serial only when they change
	s0 = weather_serial();
	weather_set_sources(true, WEATHER_APRS_OFF, "ZL1ABC-9");
	CHECK(weather_serial() == s0, "the same settings");
	weather_set_sources(true, WEATHER_APRS_ALL, "ZL1ABC");
	CHECK(weather_serial() != s0, "new settings");
	// A station counts for WEATHER_APRS_STALE_MS
	weather_init();
	weather_aprs(&near, 1000);
	CHECK(weather_get(&w, 1000 + WEATHER_APRS_STALE_MS - 1u, &here), "fresh to the last ms");
	CHECK(!weather_get(&w, 1000 + WEATHER_APRS_STALE_MS, &here), "stale after");
	// Init takes both sources again
	weather_set_sources(false, WEATHER_APRS_OFF, "");
	weather_init();
	weather_aprs(&near, 1000);
	CHECK(weather_get(&w, 1000, &here) && w.from == WEATHER_FROM_APRS, "init: APRS taken");
	CHECK(feed("WIMDA,,I,1.0121,B,22.6,C,,C,,,,C,,T,,M,,N,,M", 1000) && weather_get(&w, 1000, &here) &&
	      w.from == WEATHER_FROM_HOST, "init: the instrument taken");
}

// Near the radio only (WEATHER_APRS_RANGE_M): a station farther, or not known to be near, doesn't count, unless it is
// ours. Of ours whose places aren't known, the newest; one whose distance is known comes first. The pressure at our
// height, else at the station's, else none
static void test_nearest(void)
{
	weather_init();
	weather_set_sources(true, WEATHER_APRS_ALL, "ZL1AAA");
	weather_t w;
	weather_report_t a = report("ZL1AAA", 0, 0, 100), b = report("ZL1BBB", 0, 0, 110),
			 a2 = report("ZL1AAA-13", 0, 0, 105);
	weather_aprs(&b, 1000);
	CHECK(!weather_get(&w, 3000, NULL), "places unknown: someone else's doesn't count");
	weather_aprs(&a, 1000);
	weather_aprs(&a2, 2000);
	CHECK(weather_get(&w, 3000, NULL) && strcmp(w.call, "ZL1AAA-13") == 0 && w.dist_m == WEATHER_DIST_NONE &&
	      w.bearing == WEATHER_U16_NONE, "places unknown: ours, the newest: %s", w.call);
	CHECK(w.press_hpa10 == 0 && w.baro_hpa10 == 10165, "no height at all: the sea level pressure alone");
	weather_aprs(&a, 2500);
	CHECK(weather_get(&w, 3000, NULL) && strcmp(w.call, "ZL1AAA") == 0, "heard again, newest again");
	weather_init();
	weather_set_sources(true, WEATHER_APRS_ALL, "ZL1AAA");
	weather_here_t here = { true, HAM_LAT, HAM_LON, WEATHER_ALT_NONE };
	weather_report_t far = report("ZL1FAR", HAM_LAT + 31 * KM, HAM_LON, 90);
	weather_aprs(&far, 1000);
	CHECK(!weather_get(&w, 3000, &here), "31 km away: too far");
	weather_report_t c = report("ZL1CCC", HAM_LAT + 25 * KM, HAM_LON, 120);
	c.alt_m = 1120;
	weather_aprs(&c, 2600);
	weather_aprs(&b, 2700);
	CHECK(weather_get(&w, 3000, &here) && strcmp(w.call, "ZL1CCC") == 0 && w.dist_m < WEATHER_APRS_RANGE_M,
	      "25 km away counts; one whose place isn't known doesn't: %s", w.call);
	CHECK(w.press_hpa10 == 8886, "our height unknown: at the station's 1120 m: %u", w.press_hpa10);
	here.alt_m = 37;
	CHECK(weather_get(&w, 3000, &here) && w.press_hpa10 == 10121, "at our 37 m: %u", w.press_hpa10);
	weather_report_t home = report("ZL1AAA-13", HAM_LAT + 80 * KM, HAM_LON, 130);
	weather_aprs(&home, 2800);
	here.alt_m = WEATHER_ALT_NONE;
	CHECK(weather_get(&w, 3000, &here) && strcmp(w.call, "ZL1CCC") == 0, "the nearer still: %s", w.call);
	weather_init();
	weather_set_sources(true, WEATHER_APRS_ALL, "ZL1AAA");
	weather_aprs(&home, 2800);
	weather_aprs(&far, 2900);
	CHECK(weather_get(&w, 3000, &here) && strcmp(w.call, "ZL1AAA-13") == 0, "ours counts 80 km away: %s", w.call);
	// The table: a station heard again keeps its slot; a full table gives the oldest one up
	weather_init();
	char call[12];
	for (int i = 0; i < (int)WEATHER_APRS_MAX; i++) {
		snprintf(call, sizeof call, "ZL1S%c", 'A' + i);
		weather_report_t r = report(call, HAM_LAT + (i + 1) * KM, HAM_LON, (int16_t)(100 + i));
		weather_aprs(&r, (uint32_t)(1000 + i));
	}
	weather_report_t again = report("ZL1SA", HAM_LAT + KM, HAM_LON, 99);
	weather_aprs(&again, 2000);	// ZL1SA, the nearest, again: now ZL1SB is the oldest
	weather_report_t e = report("ZL1SE", HAM_LAT + 9 * KM, HAM_LON, 140);
	weather_aprs(&e, 2100);
	here.alt_m = WEATHER_ALT_NONE;
	CHECK(weather_get(&w, 2200, &here) && strcmp(w.call, "ZL1SA") == 0 && w.temp_c10 == 99, "heard again: %s %d",
	      w.call, w.temp_c10);
	// Moving the radio next to ZL1SB: it was given up for ZL1SE
	here.lat = HAM_LAT + 2 * KM;
	CHECK(weather_get(&w, 2200, &here) && strcmp(w.call, "ZL1SB") != 0, "the oldest went: %s", w.call);
	here.lat = HAM_LAT + 9 * KM;
	CHECK(weather_get(&w, 2200, &here) && strcmp(w.call, "ZL1SE") == 0, "the new one is kept: %s", w.call);
	// A report without temperature, humidity or pressure isn't kept
	weather_init();
	weather_report_t none = report("ZL1NON", HAM_LAT, HAM_LON, WEATHER_TEMP_NONE);
	none.rh10 = WEATHER_U16_NONE;
	none.baro_hpa10 = 0;
	weather_aprs(&none, 1000);
	CHECK(!weather_get(&w, 1000, &here), "wind alone isn't weather we use");
}

int main(void)
{
	test_mda();
	test_refused();
	test_fresh();
	test_sea_level();
	test_station();
	test_sources();
	test_nearest();
	printf("# weatherTest: %d checks, %s\n", checks, failures ? "FAILED" : "PASSED");
	return failures ? 1 : 0;
}
