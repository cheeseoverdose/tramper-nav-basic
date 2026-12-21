// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The radio's ballistic calculator on a computer of its own (docs/spec/ballistics.md 7.6): the calculator's code as the
// radio runs it (core/ui/ui_ballistics.c over the UI simulator, the host port's sentences read by the radio's own
// core/ballistics/compass.c), so that a computer that keeps a copy of the radio's profiles works out the same solution
// while the radio is away. Built as the radio ships the calculator (no range simulator, no shotgun); the release
// carries it built for the Pi. One run:
//
//   ballEngine < in.txt > out.json
//
// In, a line each, the state first and then the sentences, in the order the radio would take them:
//
//   record <hex>                     the profile as the codeplug's settings area stores it (key 0x000A); without
//                                    one, a new radio's
//   book <slot> <hex>                a saved profile, slot 1-8 (key 0x0B00 + slot - 1)
//   weather <temp_c10> <rh10> <press_hpa10>   the weather instrument's reading on the host port (0.1 C, 0.1 %,
//                                    station pressure in 0.1 hPa; "-" for one it hasn't); without it, none
//   fix <lat_e7> <lon_e7> <alt_m>    a GPS fix; without it, no GPS
//   $PTNBS,... $PTNBP,... $PTNBA,...  a setting, a saved profile's operation, an aim, as the host port takes them (7.3,
//                                    7.4, 4.2); one after another, each its own moment (50 ms)
//
// Out, JSON: the records as they are now ("record", "book": 8, "" for none), what the calculator said to each sentence
// ("said": its toast, "" for none), and its state as a computer watching reads it (the debug link's BALL, 7.5:
// "state" and the dope chart's "rows"). 2 and a line on stderr: input it can't read
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "sim/ui_sim.h"
#include "sim/ui_sim_ball.h"
#include "ui/ui_app.h"
#include "ui/ui_nav.h"
#include "ballistics/compass.h"
#include "ballistics/live.h"

#if !COMPASS_BUILT || !CONFIG_BALL_PROFILES
#error "the calculator's engine needs the host port's settings (CONFIG_WEATHER) and saved profiles"
#endif

#define LINE_MAX	1024
#define SENTENCES_MAX	512
#define SAVE_MS		3300u	// the calculator saves its profile 3 s after a change
#define SETTLE_MS	12000u	// ... and works out the solution, the chart and the effect: at most this long after

// No screenshots here (the simulator's PNG writer, sim/ui_png.c, needs zlib)
bool sim_save_png(const char *path, int scale)
{
	(void)path;
	(void)scale;
	return false;
}

static int hexval(int c)
{
	return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

// "" or hex digits, in pairs, at most max bytes: the length, or -1
static int unhex(const char *s, uint8_t *out, int max)
{
	int n = 0;
	while (*s != '\0' && *s != '\n' && *s != '\r') {
		int h = hexval((unsigned char)s[0]), l = h < 0 ? -1 : hexval((unsigned char)s[1]);
		if (l < 0 || n >= max)
			return -1;
		out[n++] = (uint8_t)(h << 4 | l);
		s += 2;
	}
	return n;
}

static void put_hex(const uint8_t *b, uint16_t n)
{
	putchar('"');
	for (uint16_t i = 0; i < n; i++)
		printf("%02x", b[i]);
	putchar('"');
}

// A text of the radio's, Latin-1 (the degree sign is 0xB0), as a JSON string: what the debug link's reader makes of it
static void put_str(const char *s)
{
	putchar('"');
	for (; *s != '\0'; s++) {
		unsigned char c = (unsigned char)*s;
		if (c == '"' || c == '\\')
			printf("\\%c", c);
		else if (c == '\n')
			fputs("\\n", stdout);
		else if (c < 0x20 || c >= 0x7f)
			printf("\\u%04x", c);
		else
			putchar(c);
	}
	putchar('"');
}

// A number, or "-" for none (*there false)
static bool field(const char **p, long *out, bool *there)
{
	char *end;
	while (**p == ' ')
		(*p)++;
	if (**p == '-' && ((*p)[1] == ' ' || (*p)[1] == '\0' || (*p)[1] == '\n')) {
		(*p)++;
		*there = false;
		return true;
	}
	*out = strtol(*p, &end, 10);
	if (end == *p)
		return false;
	*p = end;
	*there = true;
	return true;
}

static void run(const char *script)
{
	char err[160];
	if (!sim_run(script, err, sizeof err)) {
		fprintf(stderr, "ballEngine: the simulator: %s\n", err);
		exit(1);
	}
}

static void watch(void)
{
	ball_live_want(sim_now(), BALL_WANT_DOPE | BALL_WANT_EFFECT);
}

static char *sentence[SENTENCES_MAX];
static char said[SENTENCES_MAX][80];

int main(void)
{
	static uint8_t rec[UI_BALL_REC_MAX];
	static char line[LINE_MAX];
	int n_sent = 0, rec_len = -1;
	bool wx = false, fix = false;
	ui_weather_t w;
	long lat = 0, lon = 0, alt = 0;
	static uint8_t book[UI_BALL_SLOTS][UI_BALL_REC_MAX];
	int book_len[UI_BALL_SLOTS];
	for (int i = 0; i < UI_BALL_SLOTS; i++)
		book_len[i] = 0;

	for (int no = 1; fgets(line, sizeof line, stdin) != NULL; no++) {
		size_t len = strlen(line);
		while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r'))
			line[--len] = '\0';
		const char *p = line;
		bool ok = true;
		if (len == 0) {
			continue;
		} else if (line[0] == '$') {
			ok = n_sent < SENTENCES_MAX;
			if (ok)
				sentence[n_sent++] = strdup(line);
		} else if (strncmp(line, "record ", 7) == 0) {
			rec_len = unhex(line + 7, rec, sizeof rec);
			ok = rec_len >= 0;
		} else if (strncmp(line, "book ", 5) == 0) {
			char *end;
			long slot = strtol(line + 5, &end, 10);
			ok = slot >= 1 && slot <= UI_BALL_SLOTS && *end == ' ';
			if (ok)
				ok = (book_len[slot - 1] = unhex(end + 1, book[slot - 1], UI_BALL_REC_MAX)) >= 0;
		} else if (strncmp(line, "weather ", 8) == 0) {
			long t = 0, rh = 0, pr = 0;
			bool t_in = false, rh_in = false, pr_in = false;
			p += 8;
			ok = field(&p, &t, &t_in) && field(&p, &rh, &rh_in) && field(&p, &pr, &pr_in) &&
			     (!t_in || (t >= -600 && t <= 900)) && (!rh_in || (rh >= 0 && rh <= 1000)) &&
			     (!pr_in || (pr > 0 && pr <= 20000));
			memset(&w, 0, sizeof w);
			w.temp_c10 = t_in ? (int16_t)t : INT16_MIN;
			w.rh10 = rh_in ? (uint16_t)rh : 0xFFFFu;
			w.press_hpa10 = pr_in ? (uint16_t)pr : 0u;
			w.dew_c10 = INT16_MIN;
			w.wind_from = w.wind_dms = 0xFFFFu;
			w.serial = 1;
			w.from = UI_WX_HOST;
			w.dist_m = UINT32_MAX;
			wx = true;
		} else if (strncmp(line, "fix ", 4) == 0) {
			bool a = false, b = false, c = false;
			p += 4;
			ok = field(&p, &lat, &a) && field(&p, &lon, &b) && field(&p, &alt, &c) && a && b && c &&
			     lat >= -900000000L && lat <= 900000000L && lon >= -1800000000L && lon <= 1800000000L &&
			     alt >= -1000 && alt <= 10000;
			fix = true;
		} else {
			ok = false;
		}
		if (!ok) {
			fprintf(stderr, "ballEngine: line %d: can't read \"%.40s\"\n", no, line);
			return 2;
		}
	}

	// A color screen and keys, as the calculator needs (what it works out doesn't depend on which), the profiles as
	// stored, the reading and the position it has
	sim_reset(sim_geom_find("240x320i10x5"), SIM_MAP_K);
	if (rec_len > 0)
		sim_ball_put(rec, (uint16_t)rec_len);
	for (int i = 0; i < UI_BALL_SLOTS; i++)
		if (book_len[i] > 0)
			sim_book_put((uint8_t)i, book[i], (uint16_t)book_len[i]);
	sim_weather_put(wx ? &w : NULL);
	sim_position_put(fix, fix, (int32_t)lat, (int32_t)lon, (int16_t)alt);
	watch();
	run("wait:100");	// the profile read, as a computer's first ask reads it

	// Each sentence its own moment, as the host port's would come, and what the calculator said to it
	for (int i = 0; i < n_sent; i++) {
		ui_toast(NULL);
		watch();
		compass_nmea(sentence[i], strlen(sentence[i]), sim_now());
		run("wait:50");
		ui_app_status_t st;
		ui_app_status(&st);
		snprintf(said[i], sizeof said[i], "%s", st.toast);
	}

	// Saved, and the solution, the chart and the effect worked out
	static ball_live_t bl;
	const uint8_t all = BALL_LIVE_LOADED | BALL_LIVE_SOLVED | BALL_LIVE_EFFECT | BALL_LIVE_DOPE;
	uint32_t from = sim_now();
	do {
		watch();
		run("wait:250");
		ball_live_get(&bl);
	} while ((sim_now() - from < SAVE_MS || (bl.flags & all) != all) && sim_now() - from < SETTLE_MS);

	printf("{\"record\": ");
	put_hex(rec, sim_ball_get(rec, sizeof rec));
	printf(",\n \"book\": [");
	for (uint8_t i = 0; i < UI_BALL_SLOTS; i++) {
		if (i != 0)
			printf(", ");
		put_hex(book[i], sim_book_get(i, book[i], UI_BALL_REC_MAX));
	}
	printf("],\n \"said\": [");
	for (int i = 0; i < n_sent; i++) {
		if (i != 0)
			printf(", ");
		put_str(said[i]);
	}
	printf("],\n \"state\": {\"serial\": %u, \"flags\": %u, \"unit\": %u, \"count\": %u, \"values\": [", (unsigned)bl.serial,
	       bl.flags, bl.unit, bl.count);
	for (uint8_t i = 0; i < bl.count && i < BALL_LIVE_VALUES; i++)
		printf(i != 0 ? ", %d" : "%d", bl.values[i]);
	printf("],\n  \"main\": ");
	put_str(bl.main);
	printf(", \"effect\": ");
	put_str(bl.effect);
	printf(", \"sensor\": ");
	put_str(bl.sensor);
	printf("},\n \"rows\": [");
	for (uint8_t i = 0; i < bl.rows && i < BALL_LIVE_ROWS; i++) {
		const ball_live_row_t *r = &bl.row[i];
		printf("%s{\"m\": %u, \"ok\": %s, \"up\": %ld, \"wind\": %ld, \"fps\": %u, \"ftlb\": %u, \"tof_ms\": %u}",
		       i != 0 ? ",\n  " : "", r->m, r->ok ? "true" : "false", (long)r->up_urad, (long)r->wind_urad, r->fps,
		       r->ftlb, r->tof_ms);
	}
	printf("]}\n");
	for (int i = 0; i < n_sent; i++)
		free(sentence[i]);
	return 0;
}
