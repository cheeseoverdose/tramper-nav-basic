// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The compass on the host port (core/ballistics/compass.c, docs/spec/ballistics.md 7.2): HDT, HDG and HDM sentences,
// true and magnetic, the deviation and the variation either way, what is refused, freshness across the clock's wrap,
// the lock; a phone's aim (7.3); the settings page's settings (7.4): queued in order, each once, what is refused, a
// full queue
#include <stdio.h>
#include <string.h>
#include "ballistics/compass.h"

static int checks, failures;
#define CHECK(c) do { checks++; if (!(c)) { failures++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static int locks, unlocks;
static void lock(void) { locks++; }
static void unlock(void) { unlocks++; }

// The sentence with its checksum: "HCHDT,87.5,T" -> "$HCHDT,87.5,T*2A"
static const char *nmea(const char *body)
{
	static char line[96];
	uint8_t sum = 0;
	for (const char *c = body; *c; c++)
		sum ^= (uint8_t)*c;
	snprintf(line, sizeof line, "$%s*%02X", body, sum);
	return line;
}

static bool feed(const char *body, uint32_t now)
{
	const char *s = nmea(body);
	return compass_nmea(s, strlen(s), now);
}

// After a sentence at now: the heading taken (deg10, true), or none fresh
static void expect(uint16_t deg10, bool true_north, uint32_t now)
{
	compass_t c;
	CHECK(compass_get(&c, now));
	CHECK(c.deg10 == deg10 && c.true_north == true_north && c.ms == now);
}

int main(void)
{
	compass_set_lock(lock, unlock);
	compass_t c;
	CHECK(!compass_get(&c, 0));	// nothing yet

	// HDT: true
	CHECK(feed("HCHDT,87.5,T", 1000));
	expect(875, true, 1000);
	uint32_t s0;
	compass_get(&c, 1000);
	s0 = c.serial;
	CHECK(feed("IIHDT,359.96,T", 1100));	// any talker; rounded to the tenth, 360.0 is 0
	expect(0, true, 1100);
	CHECK(feed("HCHDT,12.34", 1150));	// no reference field: it is HDT's
	expect(123, true, 1150);
	compass_get(&c, 1150);
	CHECK(c.serial == s0 + 2);

	// HDM: magnetic
	CHECK(feed("HCHDM,67.0,M", 1200));
	expect(670, false, 1200);

	// HDG: the sensor's heading, plus the deviation, plus the variation: true; without the variation magnetic
	CHECK(feed("HCHDG,66.8,0.2,E,20.5,E", 1300));
	expect(875, true, 1300);
	CHECK(feed("HCHDG,10.0,,,20.0,W", 1400));	// west: 350
	expect(3500, true, 1400);
	CHECK(feed("HCHDG,355.0,1.0,W,20.0,E", 1450));	// round past north: 14.0
	expect(140, true, 1450);
	CHECK(feed("HCHDG,67.0,,,,", 1500));
	expect(670, false, 1500);
	CHECK(feed("HCHDG,67.0,2.5,W,,", 1550));
	expect(645, false, 1550);

	// Heading sentences that give nothing: claimed (true), the last heading kept
	compass_get(&c, 1550);
	s0 = c.serial;
	CHECK(feed("HCHDT,,T", 1600));			// the sensor not ready
	CHECK(feed("HCHDT,87.5,M", 1600));		// the wrong reference
	CHECK(feed("HCHDM,87.5,T", 1600));
	CHECK(feed("HCHDT,8x.5,T", 1600));		// malformed
	CHECK(feed("HCHDT,-5.0,T", 1600));		// negative
	CHECK(feed("HCHDT,361.0,T", 1600));		// out of range
	CHECK(feed("HCHDG,67.0,2.5,N,20.0,E", 1600));	// a deviation neither east nor west
	CHECK(feed("HCHDG,67.0,,,20.0,", 1600));	// a variation without its letter
	CHECK(feed("HCHDG,67.0,,,200.0,E", 1600));	// a variation past 180
	compass_get(&c, 1600);
	CHECK(c.serial == s0 && c.deg10 == 645);

	// Not heading sentences: left for the others (false)
	const char *bad = "$HCHDT,87.5,T*00";		// a wrong checksum: anyone's to refuse
	CHECK(!compass_nmea(bad, strlen(bad), 1700));
	const char *none = "$HCHDT,87.5,T";		// none at all
	CHECK(!compass_nmea(none, strlen(none), 1700));
	CHECK(!feed("WIMDA,29.887,I,1.0121,B,22.57,C,,C,59.39,,14.26,C,,T,,M,,N,,M", 1700));
	CHECK(!feed("GPRMC,120000,A,3747.000,S,17517.000,E,0.0,0.0,181226,,", 1700));
	CHECK(!feed("HCHDX,87.5,T", 1700));
	CHECK(!feed("HDT,87.5,T", 1700));		// no talker
	CHECK(!feed("PHDT,87.5,T", 1700));
	CHECK(!feed("GPHDTX,87.5,T", 1700));

	// Fresh for COMPASS_STALE_MS, across the clock's wrap too
	CHECK(feed("HCHDT,90.0,T", 10000));
	CHECK(compass_get(&c, 10000 + COMPASS_STALE_MS - 1));
	CHECK(!compass_get(&c, 10000 + COMPASS_STALE_MS));
	CHECK(feed("HCHDT,90.0,T", 0xFFFFF000u));
	CHECK(compass_get(&c, 0x00000300u));	// 4.9 s on
	CHECK(!compass_get(&c, 0xFFFFF000u + COMPASS_STALE_MS));

	// An aim: once per sequence number (it comes three times), its fields all well formed
	compass_aim_t a;
	CHECK(!compass_aim(&a));			// none yet
	CHECK(feed("PTNBA,4182,P,87.64,T,-12.45,", 20000));
	CHECK(compass_aim(&a));
	CHECK(!a.rangefinder && a.bearing && a.deg10 == 876 && a.true_north && a.incline && a.incl10 == -125 &&
	      a.range_m == 0 && a.serial == 1);
	CHECK(feed("PTNBA,4182,P,87.64,T,-12.45,", 20100));	// the same one again
	CHECK(feed("PTNBA,4182,P,10.0,T,1.0,", 20200));		// the same sequence number: not new
	compass_aim(&a);
	CHECK(a.serial == 1 && a.deg10 == 876);
	CHECK(feed("PTNBA,4183,P,67.0,M,+3.6,", 20300));	// magnetic, up
	compass_aim(&a);
	CHECK(a.serial == 2 && a.deg10 == 670 && !a.true_north && a.incl10 == 36);
	CHECK(feed("PTNBA,4184,P,,,5,", 20400));		// the incline alone
	compass_aim(&a);
	CHECK(a.serial == 3 && !a.bearing && a.incline && a.incl10 == 50);
	CHECK(feed("PTNBA,4185,P,359.97,T,,", 20500));		// the bearing alone, 360.0 is 0
	compass_aim(&a);
	CHECK(a.serial == 4 && a.bearing && a.deg10 == 0 && !a.incline);
	CHECK(feed("PTNBA,4186,P,87.6,T", 20600));		// the fields after it left out
	compass_aim(&a);
	CHECK(a.serial == 5 && a.bearing && !a.incline && a.range_m == 0);
	CHECK(feed("PTNBA,4187,R,,,-8.2,412.6", 20650));	// a rangefinder's: the range, rounded, and the angle
	compass_aim(&a);
	CHECK(a.serial == 6 && a.rangefinder && !a.bearing && a.incl10 == -82 && a.range_m == 413);
	CHECK(feed("PTNBA,4188,R,,,,85", 20660));		// the range alone
	compass_aim(&a);
	CHECK(a.serial == 7 && !a.incline && a.range_m == 85);
	// As the Pi writes it (tramper-pi: pi/aim.py), checksum and all
	const char *pi = "$PTNBA,41823,P,87.6,T,-12.4,*52";
	CHECK(compass_nmea(pi, strlen(pi), 20670));
	compass_aim(&a);
	CHECK(a.serial == 8 && a.deg10 == 876 && a.incl10 == -124);
	// Dropped whole: nothing in it, no source or another, a bearing without its letter or with another, out of
	// range, malformed
	CHECK(feed("PTNBA,4190,P,,,,", 20700));
	CHECK(feed("PTNBA,4191,P,87.6,,3.0,", 20700));
	CHECK(feed("PTNBA,4192,P,87.6,X,3.0,", 20700));
	CHECK(feed("PTNBA,4193,P,361.0,T,3.0,", 20700));
	CHECK(feed("PTNBA,4194,P,87.6,T,90.5,", 20700));
	CHECK(feed("PTNBA,4195,P,87.6,T,--3,", 20700));
	CHECK(feed("PTNBA,,P,87.6,T,3.0,", 20700));
	CHECK(feed("PTNBA,x1,P,87.6,T,3.0,", 20700));
	CHECK(feed("PTNBA,4196,,87.6,T,3.0,", 20700));
	CHECK(feed("PTNBA,4197,Q,87.6,T,3.0,", 20700));
	CHECK(feed("PTNBA,4198,R,,,,0", 20700));
	CHECK(feed("PTNBA,4199,R,,,,10000", 20700));
	CHECK(feed("PTNBA,4200,R,,,,4x2", 20700));
	compass_aim(&a);
	CHECK(a.serial == 8);
	CHECK(!feed("PTNBX,4201,P,87.6,T,3.0,", 20800));	// another sentence of ours: not this one
	const char *bad2 = "$PTNBA,4202,P,87.6,T,3.0,*00";
	CHECK(!compass_nmea(bad2, strlen(bad2), 20800));
	// The heading is the compass's still: an aim isn't a heading
	CHECK(feed("HCHDT,45.0,T", 21000));
	CHECK(feed("PTNBA,4203,P,200.0,T,1.0,", 21100));
	CHECK(compass_get(&c, 21100) && c.deg10 == 450);

	// Settings: each sent three times, taken once, in order; the value as stored, with its sign
	compass_set_t s;
	char nm[COMPASS_NAME_MAX + 1];
	CHECK(!compass_set_next(&s, nm));
	for (int k = 0; k < 3; k++)
		CHECK(feed("PTNBS,4183,7,200", 21200));
	for (int k = 0; k < 3; k++)
		CHECK(feed("PTNBS,4184,8,-12", 21210));
	CHECK(feed("PTNBS,4185,1,-1", 21220));			// a load: one's own
	CHECK(feed("PTNBS,4186,4,+2950", 21230));
	CHECK(compass_set_next(&s, nm) && s.index == 7 && s.value == 200);
	CHECK(compass_set_next(&s, nm) && s.index == 8 && s.value == -12);
	CHECK(compass_set_next(&s, nm) && s.index == 1 && s.value == -1);
	CHECK(compass_set_next(&s, nm) && s.index == 4 && s.value == 2950);
	CHECK(!compass_set_next(&s, nm));
	// The Pi's own line (pi/ball_profile.py makes it), checksum and all
	const char *pi_set = "$PTNBS,41823,7,200*4E";
	CHECK(compass_nmea(pi_set, strlen(pi_set), 21300));
	CHECK(compass_set_next(&s, nm) && s.index == 7 && s.value == 200);
	// Refused: a field missing or malformed, past int16 or an index past a byte
	CHECK(feed("PTNBS,4190,7,", 21400));
	CHECK(feed("PTNBS,4191,,200", 21400));
	CHECK(feed("PTNBS,,7,200", 21400));
	CHECK(feed("PTNBS,4192,7,32768", 21400));
	CHECK(feed("PTNBS,4193,7,-32769", 21400));
	CHECK(feed("PTNBS,4194,256,1", 21400));
	CHECK(feed("PTNBS,4195,7,2x0", 21400));
	CHECK(feed("PTNBS,4196,7,-", 21400));
	CHECK(feed("PTNBS,4197,7", 21400));
	CHECK(!compass_set_next(&s, nm));
	CHECK(feed("PTNBS,4198,7,-32768", 21500));		// the ends of int16
	CHECK(feed("PTNBS,4199,255,32767", 21500));
	CHECK(compass_set_next(&s, nm) && s.index == 7 && s.value == -32768);
	CHECK(compass_set_next(&s, nm) && s.index == 255 && s.value == 32767);
	// A full queue: the newer ones dropped (the Pi reads the profile back and sees them not taken)
	char body[32];
	for (int k = 0; k < COMPASS_SETS + 3; k++) {
		snprintf(body, sizeof body, "PTNBS,%d,7,%d", 5000 + k, k);
		CHECK(feed(body, 21600));
	}
	for (int k = 0; k < COMPASS_SETS; k++)
		CHECK(compass_set_next(&s, nm) && s.value == k);
	CHECK(!compass_set_next(&s, nm));
	// Operations on the saved profiles (PTNBP): sent three times, taken once, in order with the settings under one
	// sequence number; the name with an operation, "" with a setting
	for (int k = 0; k < 3; k++)
		CHECK(feed("PTNBS,6000,7,150", 21700));
	for (int k = 0; k < 3; k++)
		CHECK(feed("PTNBP,6001,S,0,Tikka 308", 21710));
	for (int k = 0; k < 3; k++)
		CHECK(feed("PTNBP,6002,L,3,", 21720));
	CHECK(feed("PTNBS,6003,7,100", 21730));
	CHECK(compass_set_next(&s, nm) && s.op == 0 && s.index == 7 && s.value == 150 && nm[0] == '\0');
	CHECK(compass_set_next(&s, nm) && s.op == 'S' && s.index == 0 && strcmp(nm, "Tikka 308") == 0);
	CHECK(compass_set_next(&s, nm) && s.op == 'L' && s.index == 3 && nm[0] == '\0');
	CHECK(compass_set_next(&s, nm) && s.op == 0 && s.value == 100 && nm[0] == '\0');
	CHECK(!compass_set_next(&s, nm));
	CHECK(feed("PTNBP,6004,R,8,0123456789ABCDEF", 21740));	// 16 characters, the last slot
	CHECK(feed("PTNBP,6005,D,1", 21740));			// no name field: a delete needs none
	CHECK(compass_set_next(&s, nm) && s.op == 'R' && s.index == 8 && strcmp(nm, "0123456789ABCDEF") == 0);
	CHECK(compass_set_next(&s, nm) && s.op == 'D' && s.index == 1 && nm[0] == '\0');
	CHECK(feed("PTNBP,6006,S,2,", 21740));			// a save over a profile: its own name
	CHECK(compass_set_next(&s, nm) && s.op == 'S' && s.index == 2 && nm[0] == '\0');
	// The Pi's own line (pi/ball_profile.py makes it), checksum and all
	const char *pi_op = "$PTNBP,41824,S,0,Tikka 308*47";
	CHECK(compass_nmea(pi_op, strlen(pi_op), 21750));
	CHECK(compass_set_next(&s, nm) && s.op == 'S' && strcmp(nm, "Tikka 308") == 0);
	// Refused: an operation not S L R D, a slot past 8, slot 0 but for S, a name missing where it's needed, too long,
	// with a character a sentence can't carry, a space at either end
	const char *refused[] = { "PTNBP,6010,X,1,A", "PTNBP,6011,S,9,A", "PTNBP,6012,L,0,", "PTNBP,6013,R,2,",
		"PTNBP,6014,S,0,", "PTNBP,6015,S,0,0123456789ABCDEFG", "PTNBP,6016,S,0,A~B", "PTNBP,6017,S,0, A",
		"PTNBP,6018,S,0,A ", "PTNBP,6019,SL,1,A", "PTNBP,6020,S,,A", "PTNBP,,S,0,A", "PTNBP,6021,R,1,A^" };
	for (size_t k = 0; k < sizeof refused / sizeof refused[0]; k++)
		CHECK(feed(refused[k], 21760));
	CHECK(!feed("PTNBP", 21760));				// no fields at all: not a sentence, as PTNBS
	CHECK(!compass_set_next(&s, nm));
	// Two operations wait at most (their names): a third dropped, the settings still queued
	CHECK(feed("PTNBP,6030,S,0,One", 21800));
	CHECK(feed("PTNBP,6031,S,0,Two", 21800));
	CHECK(feed("PTNBP,6032,S,0,Three", 21800));
	CHECK(feed("PTNBS,6033,7,300", 21800));
	CHECK(compass_set_next(&s, nm) && s.op == 'S' && strcmp(nm, "One") == 0);
	CHECK(compass_set_next(&s, nm) && s.op == 'S' && strcmp(nm, "Two") == 0);
	CHECK(compass_set_next(&s, nm) && s.op == 0 && s.value == 300);
	CHECK(!compass_set_next(&s, nm));
	// A setting is neither a heading nor an aim
	CHECK(compass_get(&c, 21600) && c.deg10 == 450);
	compass_aim(&a);
	CHECK(a.serial == 9);

	CHECK(locks == unlocks && locks > 0);
	printf("compassTest: %d checks, %d failed\n", checks, failures);
	return failures != 0;
}
