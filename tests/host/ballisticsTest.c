// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The hunter's calculator's solver (core/ballistics, docs/spec/ballistics.md) against a double-precision Runge-Kutta
// solution of the same point-mass model with a step of 20 us, against a published trajectory table, and its
// corrections: zero, incline, wind zones, spin drift, Coriolis, the powder's temperature. libm only for the reference
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "ballistics/ballistics.h"
#include "ballistics/optics.h"
#include "ballistics/ammo.h"
#include "ballistics/steel.h"
#include "ballistics/shot.h"
#include "ballistics/vehicle.h"

static int failures, checks;

#define CHECK(cond)                                                                                                \
	do {                                                                                                       \
		checks++;                                                                                          \
		if (!(cond)) {                                                                                     \
			failures++;                                                                                \
			printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                     \
		}                                                                                                  \
	} while (0)

// ---- the reference: the same model in doubles ----

// The standard drag functions, as the firmware's tables (Mach, Cd)
static const double g1[][2] = {
	{ 0.00, 0.2629 }, { 0.05, 0.2558 }, { 0.10, 0.2487 }, { 0.15, 0.2413 }, { 0.20, 0.2344 }, { 0.25, 0.2278 },
	{ 0.30, 0.2214 }, { 0.35, 0.2155 }, { 0.40, 0.2104 }, { 0.45, 0.2061 }, { 0.50, 0.2032 }, { 0.55, 0.2020 },
	{ 0.60, 0.2034 }, { 0.70, 0.2165 }, { 0.725, 0.2230 }, { 0.75, 0.2313 }, { 0.775, 0.2417 }, { 0.80, 0.2546 },
	{ 0.825, 0.2706 }, { 0.85, 0.2901 }, { 0.875, 0.3136 }, { 0.90, 0.3415 }, { 0.925, 0.3734 }, { 0.95, 0.4084 },
	{ 0.975, 0.4448 }, { 1.0, 0.4805 }, { 1.025, 0.5136 }, { 1.05, 0.5427 }, { 1.075, 0.5677 }, { 1.10, 0.5883 },
	{ 1.125, 0.6053 }, { 1.15, 0.6191 }, { 1.20, 0.6393 }, { 1.25, 0.6518 }, { 1.30, 0.6589 }, { 1.35, 0.6621 },
	{ 1.40, 0.6625 }, { 1.45, 0.6607 }, { 1.50, 0.6573 }, { 1.55, 0.6528 }, { 1.60, 0.6474 }, { 1.65, 0.6413 },
	{ 1.70, 0.6347 }, { 1.75, 0.6280 }, { 1.80, 0.6210 }, { 1.85, 0.6141 }, { 1.90, 0.6072 }, { 1.95, 0.6003 },
	{ 2.00, 0.5934 }, { 2.05, 0.5867 }, { 2.10, 0.5804 }, { 2.15, 0.5743 }, { 2.20, 0.5685 }, { 2.25, 0.5630 },
	{ 2.30, 0.5577 }, { 2.35, 0.5527 }, { 2.40, 0.5481 }, { 2.45, 0.5438 }, { 2.50, 0.5397 }, { 2.60, 0.5325 },
	{ 2.70, 0.5264 }, { 2.80, 0.5211 }, { 2.90, 0.5168 }, { 3.00, 0.5133 }, { 3.10, 0.5105 }, { 3.20, 0.5084 },
	{ 3.30, 0.5067 }, { 3.40, 0.5054 }, { 3.50, 0.5040 }, { 3.60, 0.5030 }, { 3.70, 0.5022 }, { 3.80, 0.5016 },
	{ 3.90, 0.5010 }, { 4.00, 0.5006 }, { 4.20, 0.4998 }, { 4.40, 0.4995 }, { 4.60, 0.4992 }, { 4.80, 0.4990 },
	{ 5.00, 0.4988 },
};
static const double g7[][2] = {
	{ 0.00, 0.1198 }, { 0.05, 0.1197 }, { 0.10, 0.1196 }, { 0.15, 0.1194 }, { 0.20, 0.1193 }, { 0.25, 0.1194 },
	{ 0.30, 0.1194 }, { 0.35, 0.1194 }, { 0.40, 0.1193 }, { 0.45, 0.1193 }, { 0.50, 0.1194 }, { 0.55, 0.1193 },
	{ 0.60, 0.1194 }, { 0.65, 0.1197 }, { 0.70, 0.1202 }, { 0.725, 0.1207 }, { 0.75, 0.1215 }, { 0.775, 0.1226 },
	{ 0.80, 0.1242 }, { 0.825, 0.1266 }, { 0.85, 0.1306 }, { 0.875, 0.1368 }, { 0.90, 0.1464 }, { 0.925, 0.1660 },
	{ 0.95, 0.2054 }, { 0.975, 0.2993 }, { 1.0, 0.3803 }, { 1.025, 0.4015 }, { 1.05, 0.4043 }, { 1.075, 0.4034 },
	{ 1.10, 0.4014 }, { 1.125, 0.3987 }, { 1.15, 0.3955 }, { 1.20, 0.3884 }, { 1.25, 0.3810 }, { 1.30, 0.3732 },
	{ 1.35, 0.3657 }, { 1.40, 0.3580 }, { 1.50, 0.3440 }, { 1.55, 0.3376 }, { 1.60, 0.3315 }, { 1.65, 0.3260 },
	{ 1.70, 0.3209 }, { 1.75, 0.3160 }, { 1.80, 0.3117 }, { 1.85, 0.3078 }, { 1.90, 0.3042 }, { 1.95, 0.3010 },
	{ 2.00, 0.2980 }, { 2.05, 0.2951 }, { 2.10, 0.2922 }, { 2.15, 0.2892 }, { 2.20, 0.2864 }, { 2.25, 0.2835 },
	{ 2.30, 0.2807 }, { 2.35, 0.2779 }, { 2.40, 0.2752 }, { 2.45, 0.2725 }, { 2.50, 0.2697 }, { 2.55, 0.2670 },
	{ 2.60, 0.2643 }, { 2.65, 0.2615 }, { 2.70, 0.2588 }, { 2.75, 0.2561 }, { 2.80, 0.2533 }, { 2.85, 0.2506 },
	{ 2.90, 0.2479 }, { 2.95, 0.2451 }, { 3.00, 0.2424 }, { 3.10, 0.2368 }, { 3.20, 0.2313 }, { 3.30, 0.2258 },
	{ 3.40, 0.2205 }, { 3.50, 0.2154 }, { 3.60, 0.2106 }, { 3.70, 0.2060 }, { 3.80, 0.2017 }, { 3.90, 0.1975 },
	{ 4.00, 0.1935 }, { 4.20, 0.1861 }, { 4.40, 0.1793 }, { 4.60, 0.1730 }, { 4.80, 0.1672 }, { 5.00, 0.1618 },
};

typedef struct {
	const double (*t)[2];
	int n;
	double k, c, ga, gc;
	int zones;
	double until[BALL_ZONES], w[BALL_ZONES][3];
	double om[3];		// the earth's turn in the line of sight's frame, rad/s (0: none)
} rmodel_t;

static double rcd(const rmodel_t *m, double mach)
{
	if (mach <= m->t[0][0])
		return m->t[0][1];
	if (mach >= m->t[m->n - 1][0])
		return m->t[m->n - 1][1];
	int i = 0;
	while (m->t[i + 1][0] < mach)
		i++;
	double f = (mach - m->t[i][0]) / (m->t[i + 1][0] - m->t[i][0]);
	return m->t[i][1] + f * (m->t[i + 1][1] - m->t[i][1]);
}

static void rderiv(const rmodel_t *m, const double *s, double *d)
{
	int z = 0;
	while (z + 1 < m->zones && s[0] >= m->until[z])
		z++;
	double w0 = m->zones ? m->w[z][0] : 0, w1 = m->zones ? m->w[z][1] : 0, w2 = m->zones ? m->w[z][2] : 0;
	double rx = s[3] - w0, ry = s[4] - w1, rz = s[5] - w2;
	double v = sqrt(rx * rx + ry * ry + rz * rz);
	double dr = m->k * rcd(m, v / m->c) * v;
	d[0] = s[3];
	d[1] = s[4];
	d[2] = s[5];
	d[3] = -dr * rx + m->ga;
	d[4] = -dr * ry + m->gc;
	d[5] = -dr * rz;
	// The earth's turn: -2 Omega x v, v over the ground
	d[3] -= 2 * (m->om[1] * s[5] - m->om[2] * s[4]);
	d[4] -= 2 * (m->om[2] * s[3] - m->om[0] * s[5]);
	d[5] -= 2 * (m->om[0] * s[4] - m->om[1] * s[3]);
}

// Flies to each range (m); out: drop, drift (m), time (s), speed (m/s)
static void rfly(const rmodel_t *m, double mv, double sight, double theta, const double *r, int n, double (*out)[4])
{
	double s[6] = { 0, -sight, 0, mv * cos(theta), mv * sin(theta), 0 };
	double dt = 2e-5, t = 0;
	int i = 0;
	while (i < n && t < 8) {
		double k1[6], k2[6], k3[6], k4[6], a[6], nx[6];
		rderiv(m, s, k1);
		for (int j = 0; j < 6; j++)
			a[j] = s[j] + dt / 2 * k1[j];
		rderiv(m, a, k2);
		for (int j = 0; j < 6; j++)
			a[j] = s[j] + dt / 2 * k2[j];
		rderiv(m, a, k3);
		for (int j = 0; j < 6; j++)
			a[j] = s[j] + dt * k3[j];
		rderiv(m, a, k4);
		for (int j = 0; j < 6; j++)
			nx[j] = s[j] + dt / 6 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
		while (i < n && nx[0] >= r[i]) {
			double f = (r[i] - s[0]) / (nx[0] - s[0]);
			out[i][0] = s[1] + f * (nx[1] - s[1]);
			out[i][1] = s[2] + f * (nx[2] - s[2]);
			out[i][2] = t + f * dt;
			double vx = s[3] + f * (nx[3] - s[3]), vy = s[4] + f * (nx[4] - s[4]), vz = s[5] + f * (nx[5] - s[5]);
			out[i][3] = sqrt(vx * vx + vy * vy + vz * vz);
			i++;
		}
		memcpy(s, nx, sizeof s);
		t += dt;
	}
}

static double rpsat(double t)
{
	return 611.21 * exp((18.678 - t / 234.5) * (t / (257.14 + t)));
}

// The reference solution of r and e at the ranges (m)
static void reference(const ball_rifle_t *r, const ball_env_t *e, const uint16_t *range_m, int n, double (*out)[4])
{
	rmodel_t m;
	memset(&m, 0, sizeof m);
	m.t = r->drag == BALL_G1 ? g1 : g7;
	m.n = r->drag == BALL_G1 ? (int)(sizeof g1 / sizeof g1[0]) : (int)(sizeof g7 / sizeof g7[0]);
	double tc = e->temp_c10 / 10.0, p = e->press_hpa10 * 10.0, ev = e->rh / 100.0 * rpsat(tc);
	double tv = (tc + 273.15) / (1 - 0.378 * ev / p);
	double rho = p / (287.058 * tv);
	m.c = sqrt(401.874 * tv);
	m.k = M_PI / 8 * rho / (703.0696 * r->bc / 10000.0);
	double mv = (r->mv_dms + r->mv_per_10c * (e->temp_c10 - r->mv_temp_c10) / 100.0) / 10.0;
	double sight = r->sight_mm10 / 10000.0, zr = r->zero_m;
	m.gc = -9.80665;
	double theta = sight / zr, z[1][4];
	for (int k = 0; k < 12; k++) {
		rfly(&m, mv, sight, theta, &zr, 1, z);
		theta -= z[0][0] / zr;
	}
	double inc = e->incline_d10 / 10.0 * M_PI / 180;
	m.ga = -9.80665 * sin(inc);
	m.gc = -9.80665 * cos(inc);
	m.zones = e->zones;
	for (int i = 0; i < e->zones; i++) {
		double s = e->wind[i].speed_dms / 10.0, a = e->wind[i].from_deg * M_PI / 180;
		double head = -s * cos(a);
		m.w[i][0] = head * cos(inc);
		m.w[i][1] = -head * sin(inc);
		m.w[i][2] = -s * sin(a);
		m.until[i] = e->wind[i].until_m;
	}
	// The earth's turn, from the vectors themselves: the line of sight's axes in east, north, up and the turn
	// (0, w cos L, w sin L), each part dotted with them (the solver's own split: the vertical part with Coriolis, the
	// northern one with Eotvos)
	if (e->coriolis || e->eotvos) {
		double lat = e->lat_e7 / 1e7 * M_PI / 180, az = e->azimuth_d10 / 10.0 * M_PI / 180, w = 7.292115e-5;
		double ax[3][3] = {
			{ sin(az) * cos(inc), cos(az) * cos(inc), sin(inc) },		// x: along the line of sight
			{ -sin(az) * sin(inc), -cos(az) * sin(inc), cos(inc) },	// y: up from it
			{ cos(az), -sin(az), 0 },					// z: right of it
		};
		double turn[3] = { 0, e->eotvos ? w * cos(lat) : 0, e->coriolis ? w * sin(lat) : 0 };
		for (int i = 0; i < 3; i++)
			m.om[i] = ax[i][0] * turn[0] + ax[i][1] * turn[1] + ax[i][2] * turn[2];
	}
	double rr[16];
	for (int i = 0; i < n; i++)
		rr[i] = range_m[i];
	rfly(&m, mv, sight, theta, rr, n, out);
}

// ---- the checks ----

static const ball_rifle_t r308 = {
	.drag = BALL_G7, .bc = 2430, .mv_dms = 7925, .weight_dgr = 1750, .sight_mm10 = 400, .zero_m = 100,
};

static ball_env_t std_air(void)
{
	ball_env_t e;
	memset(&e, 0, sizeof e);
	e.temp_c10 = 150;
	e.press_hpa10 = 10133;
	return e;
}

// The solver within tol_mm of the reference at each range, its time within 0.2 ms and its speed within 0.3 m/s
static void against_reference(const char *name, const ball_rifle_t *r, const ball_env_t *e, const uint16_t *range_m,
			      int n, int tol_mm)
{
	ball_point_t p[16];
	double ref[16][4];
	CHECK(ball_solve(r, e, range_m, (uint8_t)n, p));
	reference(r, e, range_m, n, ref);
	int worst = 0;
	for (int i = 0; i < n; i++) {
		int dy = (int)lround(fabs(p[i].drop_mm - ref[i][0] * 1000)), dz = (int)lround(fabs(p[i].drift_mm - ref[i][1] * 1000));
		double dt = fabs(p[i].tof_us / 1e6 - ref[i][2]), dv = fabs(p[i].vel_mms / 1000.0 - ref[i][3]);
		CHECK(p[i].ok);
		CHECK(dy <= tol_mm && dz <= tol_mm);
		CHECK(dt < 0.0002 && dv < 0.3);
		if (dy > tol_mm || dz > tol_mm || dt >= 0.0002 || dv >= 0.3)
			printf("  %s at %u m: drop %d / %.0f mm, drift %d / %.0f mm, tof %.4f / %.4f s, v %.2f / %.2f m/s\n",
			       name, range_m[i], p[i].drop_mm, ref[i][0] * 1000, p[i].drift_mm, ref[i][1] * 1000,
			       p[i].tof_us / 1e6, ref[i][2], p[i].vel_mms / 1000.0, ref[i][3]);
		worst = dy > worst ? dy : worst;
	}
	printf("%s: within %d mm of the reference to %u m\n", name, worst, range_m[n - 1]);
}

static void test_reference(void)
{
	static const uint16_t rs[] = { 50, 100, 200, 300, 400, 500, 600, 800, 1000, 1200 };
	int n = (int)(sizeof rs / sizeof rs[0]);
	ball_env_t e = std_air();
	against_reference(".308 175 gr G7 0.243 still air", &r308, &e, rs, n, 3);
	// Wind from the right at 4 m/s, warm and humid, high, uphill
	e.zones = 1;
	e.wind[0] = (ball_wind_t){ .until_m = 0, .speed_dms = 40, .from_deg = 90 };
	e.temp_c10 = 280;
	e.rh = 80;
	e.press_hpa10 = 8700;
	e.incline_d10 = 200;
	against_reference(".308 wind 4 m/s, 28 C, 80 %, 870 hPa, 20 deg up", &r308, &e, rs, n, 3);
	// A slow flat-base bullet into the subsonic, downhill, cold, three wind zones
	ball_rifle_t slow = { .drag = BALL_G1, .bc = 2500, .mv_dms = 6700, .weight_dgr = 1500, .sight_mm10 = 500,
			      .zero_m = 150 };
	ball_env_t c = std_air();
	c.temp_c10 = -100;
	c.press_hpa10 = 9900;
	c.incline_d10 = -300;
	c.zones = 3;
	c.wind[0] = (ball_wind_t){ .until_m = 300, .speed_dms = 30, .from_deg = 270 };
	c.wind[1] = (ball_wind_t){ .until_m = 700, .speed_dms = 80, .from_deg = 45 };
	c.wind[2] = (ball_wind_t){ .until_m = 0, .speed_dms = 50, .from_deg = 180 };
	// the zones change at a step's ends, not within one: a few millimeters at 1200 m
	against_reference("G1 0.25 670 m/s, -10 C, 30 deg down, three wind zones", &slow, &c, rs, n, 8);
	// A fast magnum
	ball_rifle_t fast = { .drag = BALL_G7, .bc = 3500, .mv_dms = 9300, .weight_dgr = 2150, .sight_mm10 = 450,
			      .zero_m = 200 };
	ball_env_t f = std_air();
	against_reference("G7 0.350 930 m/s, 200 m zero", &fast, &f, rs, n, 3);
	// An air rifle: a .22 pellet (H&N Baracuda 18, BC 0.029, 18.13 gr) at 265 m/s zeroed at 30 m, and a slug (H&N
	// Slug HP 21 gr, 0.091) at 290 m/s, to 100 m in a crosswind: the drag is a hundred times a rifle bullet's
	ball_rifle_t pellet = { .drag = BALL_G1, .bc = 290, .mv_dms = 2650, .weight_dgr = 181, .sight_mm10 = 450,
				.zero_m = 30 };
	ball_env_t w = std_air();
	w.zones = 1;
	w.wind[0] = (ball_wind_t){ .until_m = 0, .speed_dms = 30, .from_deg = 90 };
	uint16_t ar[] = { 10, 20, 30, 40, 50, 60, 70, 80, 90, 100 };
	against_reference(".22 pellet G1 0.029 265 m/s, 30 m zero, 3 m/s crosswind", &pellet, &w, ar, 10, 1);
	ball_rifle_t slug = { .drag = BALL_G1, .bc = 910, .mv_dms = 2900, .weight_dgr = 210, .sight_mm10 = 450,
			      .zero_m = 50 };
	against_reference(".22 slug G1 0.091 290 m/s, 50 m zero", &slug, &w, ar, 10, 1);
	ball_point_t pp[10];
	CHECK(ball_solve(&pellet, &w, ar, 10, pp));
	// A pellet's low BC: about 60 % of its speed left at 100 m (a rifle bullet keeps over 90 %); on at its zero
	CHECK(pp[9].ok && pp[9].vel_mms > 140000 && pp[9].vel_mms < 190000);
	CHECK(pp[2].ok && abs(pp[2].drop_mm) <= 1);
}

// A published table: Federal Gold Medal 175 gr Sierra MatchKing, G1 0.505 at 2600 fps (le.vistaoutdoor.com), its
// velocities at 100 to 500 yd in the Army standard metro (59 F, 29.53 inHg, 78 %): within 3 fps
static void test_published(void)
{
	ball_rifle_t r = { .drag = BALL_G1, .bc = 5050, .mv_dms = 7925, .weight_dgr = 1750, .sight_mm10 = 381,
			   .zero_m = 91 };
	ball_env_t e = std_air();
	e.press_hpa10 = 10000;	// 29.53 inHg
	e.rh = 78;
	static const uint16_t yd_m[] = { 91, 183, 274, 366, 457 };	// 100 to 500 yd, to the meter
	static const double yd[] = { 91.44, 182.88, 274.32, 365.76, 457.2 };
	static const int fps[] = { 2427, 2262, 2102, 1949, 1803 };
	ball_point_t p[5];
	CHECK(ball_solve(&r, &e, yd_m, 5, p));
	for (int i = 0; i < 5; i++) {
		// a meter short of each yard mark: the speed there, less what the bullet loses over the rest
		double v = p[i].vel_mms / 304.8 - (yd[i] - yd_m[i]) * 0.55;
		CHECK(fabs(v - fps[i]) < 4);
		if (fabs(v - fps[i]) >= 4)
			printf("  published %d yd: %.0f fps, the table %d\n", (i + 1) * 100, v, fps[i]);
	}
}

static void test_zero_and_units(void)
{
	ball_env_t e = std_air();
	uint16_t rs[] = { 100 };
	ball_point_t p;
	CHECK(ball_solve(&r308, &e, rs, 1, &p));
	CHECK(p.ok && abs(p.drop_mm) <= 1 && p.drift_mm == 0);
	// The bore over the line of sight: about the sight height over 100 m plus the drop's angle there
	CHECK(ball_zero_urad() > 400 && ball_zero_urad() < 1300);
	CHECK(ball_urad(-1000, 1000) == 1000 && ball_urad(250, 500) == -500 && ball_urad(5, 0) == 0);
	// 175 gr at 792.5 m/s: 0.5 m v^2 = 3557 J
	uint16_t r0[] = { 1 };
	CHECK(ball_solve(&r308, &e, r0, 1, &p));
	CHECK(p.energy_j > 3520 && p.energy_j < 3560);
	CHECK(p.mach_1000 > 2300 && p.mach_1000 < 2340);
	// Out of range: refused, nothing solved
	ball_rifle_t bad = r308;
	bad.bc = 99;	// under 0.01: even an air rifle's pellet has more
	CHECK(!ball_solve(&bad, &e, rs, 1, &p));
	uint16_t back[] = { 300, 200 };
	ball_point_t two[2];
	CHECK(!ball_solve(&r308, &e, back, 2, two));
	// Beyond what the bullet reaches in 8 s: not ok, the ranges before it are
	ball_rifle_t pistol = { .drag = BALL_G1, .bc = 1200, .mv_dms = 3500, .weight_dgr = 1150, .sight_mm10 = 150,
				.zero_m = 25 };
	uint16_t far[] = { 100, 3500 };
	CHECK(ball_solve(&pistol, &e, far, 2, two));
	CHECK(two[0].ok && !two[1].ok);
}

// Uphill and downhill the bullet strikes higher than level at the same slant range; about the rifleman's rule
static void test_incline(void)
{
	uint16_t rs[] = { 500 };
	ball_point_t lv, up, dn;
	ball_env_t e = std_air();
	CHECK(ball_solve(&r308, &e, rs, 1, &lv));
	e.incline_d10 = 300;
	CHECK(ball_solve(&r308, &e, rs, 1, &up));
	e.incline_d10 = -300;
	CHECK(ball_solve(&r308, &e, rs, 1, &dn));
	CHECK(up.drop_mm > lv.drop_mm && dn.drop_mm > lv.drop_mm);
	// cos 30 deg of the level drop, within a tenth
	double rule = lv.drop_mm * cos(M_PI / 6);
	CHECK(fabs(up.drop_mm - rule) < fabs(rule) * 0.1 && fabs(dn.drop_mm - rule) < fabs(rule) * 0.1);
	// uphill a little lower than downhill: gravity slows the climb (a longer flight) and speeds the descent
	CHECK(up.drop_mm < dn.drop_mm);
}

// A wind from the right pushes left, from the left right; a head wind lowers the strike, a tail wind raises it; a
// wind only beyond the halfway mark moves the strike less than the same wind all the way
static void test_wind(void)
{
	uint16_t rs[] = { 800 };
	ball_point_t a, b;
	ball_env_t e = std_air();
	e.zones = 1;
	e.wind[0] = (ball_wind_t){ 0, 50, 90 };
	CHECK(ball_solve(&r308, &e, rs, 1, &a));
	CHECK(a.drift_mm < -500);
	e.wind[0].from_deg = 270;
	CHECK(ball_solve(&r308, &e, rs, 1, &b));
	CHECK(b.drift_mm > 500 && abs(a.drift_mm + b.drift_mm) <= 2);
	e.wind[0].from_deg = 0;
	CHECK(ball_solve(&r308, &e, rs, 1, &a));
	e.wind[0].from_deg = 180;
	CHECK(ball_solve(&r308, &e, rs, 1, &b));
	CHECK(a.drop_mm < b.drop_mm && a.tof_us > b.tof_us);
	ball_point_t all, half;
	e.wind[0] = (ball_wind_t){ 0, 50, 90 };
	CHECK(ball_solve(&r308, &e, rs, 1, &all));
	e.zones = 2;
	e.wind[0] = (ball_wind_t){ 400, 0, 0 };
	e.wind[1] = (ball_wind_t){ 0, 50, 90 };
	CHECK(ball_solve(&r308, &e, rs, 1, &half));
	CHECK(half.drift_mm < 0 && half.drift_mm > all.drift_mm / 2 && half.drift_mm < all.drift_mm / 5);
}

// Spin drift: Litz's 1.25 (SG + 1.2) t^1.83 inches, right with a right twist; Miller's SG near 2.4 for a 175 gr .308
// in a 1:10 barrel
static void test_spin_drift(void)
{
	ball_rifle_t r = r308;
	r.twist_in100 = 1000;
	r.length_in1000 = 1240;
	r.diam_in1000 = 308;
	ball_env_t e = std_air();
	uint16_t rs[] = { 1000 };
	ball_point_t p, q;
	CHECK(ball_solve(&r, &e, rs, 1, &p));
	CHECK(ball_sg100() > 210 && ball_sg100() < 260);
	if (ball_sg100() <= 210 || ball_sg100() >= 260)
		printf("  SG %u\n", ball_sg100());
	double sg = ball_sg100() / 100.0, t = p.tof_us / 1e6;
	double want = 1.25 * (sg + 1.2) * pow(t, 1.83) * 25.4;
	CHECK(p.drift_mm > 0 && fabs(p.drift_mm - want) < 8);
	if (!(p.drift_mm > 0 && fabs(p.drift_mm - want) < 8))
		printf("  spin drift %d mm, want %.0f\n", p.drift_mm, want);
	r.twist_left = true;
	CHECK(ball_solve(&r, &e, rs, 1, &q));
	CHECK(abs(q.drift_mm + p.drift_mm) <= 1);
	// Without the bullet's length: none
	r.length_in1000 = 0;
	CHECK(ball_solve(&r, &e, rs, 1, &q));
	CHECK(q.drift_mm == 0 && ball_sg100() == 0);
}

// The earth's turn (docs/spec/ballistics.md 2.1) against the reference, which has -2 Omega x v in its equations too, its
// axes worked out from the vectors: what each part moves the shot by, to a millimeter and 2 %. In New Zealand (41 S)
// a shot drifts left; east it strikes high (Eotvos), west low, north neither; the equator has no drift and the most
// height; uphill and downhill turn the parts into the line of sight's frame
static void test_earth_turn(void)
{
	static const struct {
		int32_t lat_e7;
		uint16_t az_d10;
		int16_t inc_d10;
		bool cor, eot;
		int8_t right, up;	// which way each goes: +1, -1, 0 none (under a millimeter)
	} cases[] = {
		{ -410000000, 900, 0, true, true, -1, 1 },
		{ -410000000, 2700, 0, true, true, -1, -1 },
		{ -410000000, 0, 0, true, true, -1, 0 },
		{ -410000000, 900, 0, false, true, 0, 1 },		// Eotvos alone
		{ -410000000, 900, 0, true, false, -1, 0 },		// Coriolis alone
		{ 450000000, 450, 0, true, true, 1, 1 },		// 45 N, north-east: right and high
		{ -378000000, 1200, 250, true, true, -1, 1 },		// uphill
		{ -378000000, 3000, -300, true, true, -1, -1 },	// downhill
		{ 0, 900, 0, true, true, 0, 1 },			// the equator
	};
	uint16_t rs[] = { 300, 600, 1000 };
	for (size_t c = 0; c < sizeof cases / sizeof cases[0]; c++) {
		ball_env_t e0 = std_air(), e = std_air();
		e0.incline_d10 = e.incline_d10 = cases[c].inc_d10;
		e.coriolis = cases[c].cor;
		e.eotvos = cases[c].eot;
		e.lat_e7 = cases[c].lat_e7;
		e.azimuth_d10 = cases[c].az_d10;
		ball_point_t p0[3], p[3];
		double q0[3][4], q[3][4];
		CHECK(ball_solve(&r308, &e0, rs, 3, p0) && ball_solve(&r308, &e, rs, 3, p));
		reference(&r308, &e0, rs, 3, q0);
		reference(&r308, &e, rs, 3, q);
		for (int i = 0; i < 3; i++) {
			double up = p[i].drop_mm - p0[i].drop_mm, right = p[i].drift_mm - p0[i].drift_mm;
			double rup = (q[i][0] - q0[i][0]) * 1000, rright = (q[i][1] - q0[i][1]) * 1000;
			if (fabs(up - rup) > 1 + 0.02 * fabs(rup) || fabs(right - rright) > 1 + 0.02 * fabs(rright)) {
				printf("  case %zu at %u m: up %.1f (reference %.1f), right %.1f (reference %.1f) mm\n", c, rs[i],
				       up, rup, right, rright);
				CHECK(false);
			}
		}
		// Which way, at 1000 m
		double up = p[2].drop_mm - p0[2].drop_mm, right = p[2].drift_mm - p0[2].drift_mm;
		CHECK(cases[c].up ? (cases[c].up > 0 ? up > 5 : up < -5) : fabs(up) < 1.5);
		CHECK(cases[c].right ? (cases[c].right > 0 ? right > 5 : right < -5) : fabs(right) < 1.5);
	}
	// A published figure: Applied Ballistics (B. Litz, "Gyroscopic (spin) Drift and Coriolis Effect") puts a small
	// arms shot at 1000 yards near 45 degrees latitude 2.5 to 3 inches right, and 2.5 to 3 inches high shooting east.
	// The .308's 175 grain bullet at 2600 fps: within that. The flat-fire formula says 3.4 inches, past it
	uint16_t yd1000 = 914;
	ball_env_t n = std_air(), e = std_air();
	e.coriolis = e.eotvos = true;
	e.lat_e7 = 450000000;
	e.azimuth_d10 = 900;
	ball_point_t a, b;
	CHECK(ball_solve(&r308, &n, &yd1000, 1, &a) && ball_solve(&r308, &e, &yd1000, 1, &b));
	int32_t right = b.drift_mm - a.drift_mm, up = b.drop_mm - a.drop_mm;
	CHECK(right >= 64 && right <= 76 && up >= 64 && up <= 76);
	double flat = 7.292115e-5 * 914 * (a.tof_us / 1e6) * sin(M_PI / 4) * 1000;	// mm
	CHECK(flat > 80);
	printf("  1000 yd at 45 N, east: %d mm right, %d mm high (%.0f by the flat-fire formula)\n", right, up, flat);
	// The two hemispheres mirror each other to the millimeter: the same shot as far left south of the equator as right
	// north of it (each solution rounded to the nearest mm, not floored, which put the left one a millimeter out)
	static const int32_t lats[] = { 378000000, 424000000, 450000000, 600000000 };
	uint16_t near[] = { 100, 300, 500 };
	for (size_t i = 0; i < sizeof lats / sizeof lats[0]; i++) {
		ball_env_t nh = std_air(), sh = std_air();
		nh.coriolis = sh.coriolis = true;
		nh.lat_e7 = lats[i];
		sh.lat_e7 = -lats[i];
		ball_point_t pn[3], ps[3], p0[3];
		CHECK(ball_solve(&r308, &n, near, 3, p0) && ball_solve(&r308, &nh, near, 3, pn) &&
		      ball_solve(&r308, &sh, near, 3, ps));
		for (int k = 0; k < 3; k++)
			CHECK(pn[k].drift_mm - p0[k].drift_mm == -(ps[k].drift_mm - p0[k].drift_mm));
	}
}

// The powder's temperature: a warmer charge, a faster bullet
static void test_powder(void)
{
	ball_rifle_t r = r308;
	r.mv_per_10c = 60;	// 6 m/s per 10 C
	r.mv_temp_c10 = 150;
	ball_env_t e = std_air();
	e.temp_c10 = 350;
	uint16_t rs[] = { 1 };
	ball_point_t p;
	CHECK(ball_solve(&r, &e, rs, 1, &p));
	CHECK(p.vel_mms > 803000 && p.vel_mms < 805000);	// 792.5 + 12 m/s, less a meter's drag
}

// The scope table: each scope's figures in range, the field of view at its ends as published and between them as the
// field times the power on a line; m-units to angles
static void test_optics(void)
{
	for (int i = 0; i < OPT_SCOPES; i++) {
		const opt_scope_t *s = &opt_scopes[i];
		CHECK(s->name && s->mag_lo10 >= 10 && s->mag_hi10 >= s->mag_lo10 && s->fov_lo_cm >= s->fov_hi_cm);
		CHECK(s->click_m == 100 || s->click_m == 125 || s->click_m == 250 || s->click_m == 500);	// 0.1 mil, 1/8, 1/4 or 1/2 MOA
		CHECK(s->rev_m >= 10u * s->click_m / 10u * 4u && s->elev_t > 0 && s->wind_t > 0);
		CHECK(opt_reticle_count(s) >= 1);
		CHECK(opt_fov_cm(s, s->mag_lo10) == s->fov_lo_cm && opt_fov_cm(s, s->mag_hi10) == s->fov_hi_cm);
		CHECK(((s->flags & OPT_FIXED) != 0) == (s->mag_lo10 == s->mag_hi10));
		if (!(s->flags & OPT_FFP))
			CHECK(s->cal10 >= s->mag_lo10 && s->cal10 <= s->mag_hi10);
		for (int k = 0; k < opt_reticle_count(s); k++)
			CHECK(s->reticles[k] < RET_COUNT);
		// a zero stop's depth only where there is one; a PEK dial's limit within its travel
		CHECK(s->zero_stop >= -1 && s->zero_stop <= 10);
		if (s->turret == TU_PEK)
			CHECK((s->flags & OPT_PEK) && s->dial_t > 0 && s->dial_t * 2 <= s->elev_t * 2 && s->rev_m * 10 > s->dial_t * 100);
		if (s->flags & OPT_LRF)
			CHECK(!(s->flags & OPT_FFP) && s->reticles[0] == RET_X177);
	}
	// the Eliminator's lights: 177 points a fifth of a minute apart at 20x reach 35.2 MOA
	CHECK(OPT_LED_PITCH == 200 && (OPT_LED_POINTS - 1) * OPT_LED_PITCH / 100 == 352);
	for (int k = 0; k < RET_COUNT; k++)
		CHECK(opt_reticles[k].name != NULL && opt_reticles[k].style <= RS_IRON);
	CHECK(opt_scopes[OPT_SCOPES - 3].flags & OPT_DOT);
	// a pistol's iron sights: no glass, no power but 1x, the view about 6 degrees across (the radio at arm's length)
	const opt_scope_t *g = &opt_scopes[OPT_SCOPES - 2];
	CHECK((g->flags & OPT_IRON) && !(g->flags & OPT_BEAD) && (g->flags & OPT_FIXED) && g->mag_lo10 == 10 &&
	      g->objective_mm == 0);
	CHECK(g->fov_lo_cm == 1050 && opt_reticles[g->reticles[0]].style == RS_IRON);
	// a shotgun's bead and rib: the same, the view about 8 degrees across
	const opt_scope_t *bd = &opt_scopes[OPT_SCOPES - 1];
	CHECK((bd->flags & OPT_IRON) && (bd->flags & OPT_BEAD) && (bd->flags & OPT_FIXED) && bd->fov_lo_cm == 1400);
	// Helix 6-24 FFP: 6.7 m at 6x, 1.7 m at 24x, and at 12x (a third of the way) the field x power on a line:
	// (402 + (408 - 402) / 3) / 12 = 3.37 m
	const opt_scope_t *h = &opt_scopes[3];
	CHECK(opt_fov_cm(h, 120) == 337);
	CHECK(opt_fov_cm(h, 10) == 670 && opt_fov_cm(h, 400) == 170);	// clamped to the range
	CHECK(opt_m_to_urad(1000, OPT_MIL) == 1000 && opt_m_to_urad(1000, OPT_MOA) == 291);
	CHECK(opt_m_to_urad(-250, OPT_MOA) == -73 && opt_urad_to_m(291, OPT_MOA) == 1000);
	opt_scope_t c;
	opt_custom(&c, OPT_MOA, 0, false, 40, 160);
	CHECK(c.click_m == 250 && c.cal10 == 160 && !(c.flags & OPT_FFP) && opt_fov_cm(&c, 100) == 600);
}

// The loads: each calibre has some, in order; BCs and velocities in range (an air rifle's has none)
static void test_ammo(void)
{
	uint8_t total = 0;
	for (uint8_t c = 0; c < AMMO_CALS; c++) {
		uint8_t n, i = ammo_first(c, &n);
		CHECK(n > 0 && ammo_cal_names[c] != NULL);
		total = (uint8_t)(total + n);
		for (uint8_t k = i; k < i + n; k++) {
			const ammo_t *a = &ammo_loads[k];
			CHECK(a->cal == c && a->drag < BALL_DRAGS && a->bc >= 100 && a->bc <= 11000 && a->weight_dgr > 100);
			CHECK(c == AMMO_CAL_22AIR ? a->mv_dms == 0 : a->mv_dms >= 2000 && a->mv_dms <= 12500);
		}
	}
	CHECK(total == AMMO_COUNT);
	// the BCs worked out from a maker's 50 yd speed give it back: Winchester's 115 gr FMJ, 1190 fps at the muzzle and
	// 1071 at 50 yd (ICAO air, as the fit)
	const ammo_t *w115 = NULL;
	for (uint8_t k = 0; k < AMMO_COUNT; k++)
		if (strcmp(ammo_loads[k].name, "Winchester 115 FMJ") == 0)
			w115 = &ammo_loads[k];
	CHECK(w115 != NULL && w115->cal == AMMO_CAL_9MM);
	if (w115 != NULL) {
		ball_rifle_t r = { .drag = w115->drag, .bc = w115->bc, .mv_dms = w115->mv_dms, .weight_dgr = w115->weight_dgr,
				   .sight_mm10 = 150, .zero_m = 25 };
		ball_env_t e = std_air();
		uint16_t at[] = { 46 };	// 50 yd, to the meter
		ball_point_t p;
		CHECK(ball_solve(&r, &e, at, 1, &p));
		double fps = p.vel_mms / 304.8;	// at 46 m, not 45.7: under 1 fps apart
		CHECK(fabs(fps - 1071) < 6);
		if (fabs(fps - 1071) >= 6)
			printf("  Winchester 115 FMJ at 50 yd: %.0f fps, the maker 1071\n", fps);
	}
}

// A shot through the car (vehicle.c) against what testers found: a 9 mm goes through a door's skins and a .22 LR
// pellet doesn't; the window winder or a pillar stops a pistol; tempered side glass shatters and lets it by; the
// engine block stops small arms and a .50 BMG from the front; a windshield turns a bullet down from outside and up
// from inside and strips a cup-and-core jacket; a tire goes flat in minutes through its sidewall, seconds its tread
static void veh_b(veh_bullet_t *b, double gr, double fps, double dia_mm, int gel, int soft10, int kind)
{
	b->m_mg = (uint32_t)(gr * 64.8);
	b->v_mms = (uint32_t)(fps * 304.8);
	b->dia10 = (uint16_t)(dia_mm * 10);
	b->gel_mm = (uint16_t)gel;
	b->soft10 = (uint8_t)soft10;
	b->kind = (uint8_t)kind;
}

static uint8_t veh_kind_of(uint8_t view, const veh_hit_t *h)
{
	veh_part_t p;
	veh_part(view, h->part, (h->how & VH_FAR) != 0, &p);
	return p.kind;
}

static void test_vehicle(void)
{
	veh_bullet_t jhp9, fmj9, lr22, pel, sp308, bmg;
	veh_b(&jhp9, 124, 1150, 9.0, 350, 12, VB_HOLLOW);
	veh_b(&fmj9, 115, 1190, 9.0, 650, 10, VB_JACKETED);
	veh_b(&lr22, 40, 1070, 5.7, 300, 15, VB_LEAD);
	veh_b(&pel, 15.9, 900, 5.5, 40, 16, VB_LEAD);
	veh_b(&sp308, 150, 2820, 7.8, 500, 11, VB_EXPANDING);
	veh_b(&bmg, 750, 2820, 13.0, 2600, 10, VB_JACKETED);
	veh_shot_t s;
	// the front door between its winder's rail and the seat: both skins, the cabin, out (a 9 mm FMJ)
	veh_shoot(VV_SIDE, 700, 650, &fmj9, NULL, 0, &s);
	CHECK(s.n >= 4 && veh_kind_of(VV_SIDE, &s.hit[0]) == VK_DOOR && (s.hit[0].how & VH_THROUGH));
	CHECK(s.exit && s.exit_fps > 500 && s.exit_fps < 1150);
	veh_shoot(VV_SIDE, 700, 650, &pel, NULL, 0, &s);
	CHECK(!s.exit && s.n == 1 && (s.hit[0].how & VH_STOPPED));		// a pellet dents the skin
	veh_shoot(VV_SIDE, 400, 650, &jhp9, NULL, 0, &s);				// on the winder's rail
	CHECK(!s.exit && veh_kind_of(VV_SIDE, &s.hit[s.n - 1]) == VK_REGULATOR);
	veh_shoot(VV_SIDE, -200, 700, &jhp9, NULL, 0, &s);				// the B-pillar
	CHECK(!s.exit && veh_kind_of(VV_SIDE, &s.hit[0]) == VK_PILLAR && (s.hit[0].how & VH_STOPPED));
	veh_shoot(VV_SIDE, -200, 700, &sp308, NULL, 0, &s);
	CHECK(s.exit);								// a rifle through it and on
	// the windows: tempered, they shatter and let even a .22 by
	veh_shoot(VV_SIDE, 300, 1200, &lr22, NULL, 0, &s);
	CHECK(s.exit && s.n == 2 && (s.hit[0].how & VH_SHATTER) && (s.hit[1].how & VH_FAR));
	// the engine bay from the side: a .308 stops in the block; from the front a .50 BMG does too
	veh_shoot(VV_SIDE, 1650, 600, &sp308, NULL, 0, &s);
	CHECK(!s.exit && veh_kind_of(VV_SIDE, &s.hit[s.n - 1]) == VK_ENGINE);
	veh_shoot(VV_FRONT, 0, 600, &bmg, NULL, 0, &s);
	CHECK(!s.exit && veh_kind_of(VV_FRONT, &s.hit[s.n - 1]) == VK_ENGINE);
	CHECK(veh_kind_of(VV_FRONT, &s.hit[0]) == VK_GRILLE && veh_kind_of(VV_FRONT, &s.hit[1]) == VK_CONDENSER);
	// the windshield: from outside turned down (2 to 8 degrees at pistol speed, less at a rifle's), the jacket off;
	// from inside (shot from behind, through the rear window) turned up
	veh_shoot(VV_FRONT, 300, 1150, &fmj9, NULL, 0, &s);
	CHECK(veh_kind_of(VV_FRONT, &s.hit[0]) == VK_WINDSHIELD && (s.hit[0].how & VH_DEFLECT) && (s.hit[0].how & VH_STRIPPED));
	CHECK(s.turn_cdeg >= 200 && s.turn_cdeg <= 800 && s.kept == 70 && s.stop_y < 1150);
	int32_t pistol_turn = s.turn_cdeg;
	veh_shoot(VV_FRONT, 300, 1150, &sp308, NULL, 0, &s);
	CHECK(s.turn_cdeg > 0 && s.turn_cdeg < pistol_turn && s.exit);
	veh_shoot(VV_REAR, 200, 1150, &sp308, NULL, 0, &s);
	CHECK(s.n >= 2 && veh_kind_of(VV_REAR, &s.hit[0]) == VK_REAR_WINDOW && s.turn_cdeg < 0);
	// tires: a 9 mm's sidewall hole empties it in about 105 s, its tread in seconds; a .22's takes minutes; a rifle
	// bullet tumbling out leaves a bigger hole
	CHECK(veh_flat_s(VK_TIRE, 90, 1150) == 105 && veh_flat_s(VK_TREAD, 90, 1150) <= 5);
	CHECK(veh_flat_s(VK_TIRE, 57, 1070) > 200 && veh_flat_s(VK_TIRE, 57, 3200) < veh_flat_s(VK_TIRE, 57, 1070));
	veh_shoot(VV_SIDE, 1620, 325, &fmj9, NULL, 0, &s);
	CHECK(s.n >= 2 && veh_kind_of(VV_SIDE, &s.hit[0]) == VK_TIRE);
	// over a tire, in through the wheelhouse's inner wall to the engine; through a wheel's spokes into its brake
	// caliper; over the nose, in through the hood to the cylinder head; low on the nose, the oil pan
	veh_shoot(VV_SIDE, 1638, 550, &fmj9, NULL, 0, &s);
	CHECK(s.n >= 2 && veh_kind_of(VV_SIDE, &s.hit[0]) == VK_LINER && veh_kind_of(VV_SIDE, &s.hit[1]) == VK_ENGINE);
	veh_shoot(VV_SIDE, 1185, 330, &fmj9, NULL, 0, &s);
	CHECK(!s.exit && veh_kind_of(VV_SIDE, &s.hit[s.n - 1]) == VK_CALIPER);
	veh_shoot(VV_FRONT, 0, 834, &fmj9, NULL, 0, &s);
	CHECK(s.n >= 2 && veh_kind_of(VV_FRONT, &s.hit[0]) == VK_HOOD && veh_kind_of(VV_FRONT, &s.hit[1]) == VK_HEAD);
	veh_shoot(VV_FRONT, 0, 290, &fmj9, NULL, 0, &s);
	CHECK(s.n >= 2 && veh_kind_of(VV_FRONT, &s.hit[1]) == VK_OIL_PAN);
	// a 9 mm full metal jacket leaves a door's skin tumbling (it took over a tenth of its energy); a rifle's doesn't
	veh_shoot(VV_SIDE, 700, 650, &fmj9, NULL, 0, &s);
	CHECK((s.hit[0].how & VH_YAW) != 0);
	veh_shoot(VV_SIDE, 700, 650, &sp308, NULL, 0, &s);
	CHECK(!(s.hit[0].how & VH_YAW));
	// under the hood on the right: the brake's master cylinder (its fluid leaks); low behind the front wheel, the
	// driver's pedals; low in the B-pillar, the seat belt's reel
	veh_shoot(VV_SIDE, 1370, 770, &sp308, NULL, 0, &s);
	bool master = false;
	for (uint8_t i = 0; i < s.n; i++) {
		veh_part_t mp;
		veh_part(VV_SIDE, s.hit[i].part, (s.hit[i].how & VH_FAR) != 0, &mp);
		master |= mp.kind == VK_MASTER && mp.comp == VC_BRAKE_FLUID;
	}
	CHECK(master);
	veh_shoot(VV_SIDE, 1000, 400, &fmj9, NULL, 0, &s);
	CHECK(!s.exit && veh_kind_of(VV_SIDE, &s.hit[s.n - 1]) == VK_PEDALS);
	veh_shoot(VV_SIDE, -200, 400, &sp308, NULL, 0, &s);
	CHECK(s.n >= 2 && veh_kind_of(VV_SIDE, &s.hit[1]) == VK_RETRACTOR);
	// someone aboard (the UI's reptilian at the wheel): its body a limb round the line from its hips up and back to its
	// neck; a 9 mm through the door goes into it (the hide's 70 mm of gelatin to get in, then 1.18 mm a millimeter)
	// and stops there; a .50 BMG through it and out the far door; from the front a .50 BMG stops in the engine short
	// of it, a 9 mm through the windshield reaches it
	veh_part_t side_body = { .x0 = 300, .y0 = 600, .x1 = -300, .y1 = 1050, .d0 = 245, .d1 = 805, .mat = VM_HIDE,
		.kind = VK_RIDER_BODY, .plates = 1, .limb4 = 60 };
	CHECK(veh_part_at(&side_body, 0, 825) && veh_part_at(&side_body, 450, 600) && !veh_part_at(&side_body, 600, 600));
	int8_t aboard_at = -1;
	veh_shoot(VV_SIDE, 0, 700, &fmj9, &side_body, 1, &s);
	for (uint8_t i = 0; i < s.n; i++)
		if (s.hit[i].part >= veh_view(VV_SIDE)->n)
			aboard_at = (int8_t)i;
	CHECK(!s.exit && aboard_at >= 0 && (s.hit[aboard_at].how & VH_STOPPED) && s.stop_d > 245 + 50 && s.stop_d < 805);
	veh_shoot(VV_SIDE, 0, 700, &bmg, &side_body, 1, &s);
	CHECK(s.exit);
	// it is one body: where two of its parts overlap the bullet pays for the second only past the first (its hide only
	// going in); a limb round in section is thinner off its line
	veh_part_t two[2] = { side_body, side_body };
	two[1].d0 = 400;
	two[1].d1 = 900;
	veh_shoot(VV_SIDE, 0, 700, &bmg, two, 2, &s);
	int8_t second = -1;
	for (uint8_t i = 0; i < s.n; i++)
		if (s.hit[i].part == veh_view(VV_SIDE)->n + 1)
			second = (int8_t)i;
	CHECK(s.exit && second > 0 && s.hit[second].d_in == 805 && s.hit[second].d_out == 900);
	veh_part_t round = side_body;
	round.flags = VP_ROUND;
	int32_t c0 = round.d0, c1 = round.d1, e0 = round.d0, e1 = round.d1;
	veh_part_chord(&round, 0, 825, &c0, &c1);
	veh_part_chord(&round, 120, 985, &e0, &e1);
	CHECK(c0 == 245 && c1 == 805 && e0 > 360 && e1 < 690 && e0 + e1 == 1050);
	veh_part_t front_body = { .x0 = -655, .x1 = -95, .y0 = 450, .y1 = 1150, .d0 = 1500, .d1 = 2180, .rake = 10,
		.mat = VM_HIDE, .kind = VK_RIDER_BODY, .plates = 1 };
	veh_shoot(VV_FRONT, -375, 600, &bmg, &front_body, 1, &s);
	CHECK(!s.exit && veh_kind_of(VV_FRONT, &s.hit[s.n - 1]) == VK_ENGINE);
	veh_shoot(VV_FRONT, -150, 1100, &fmj9, &front_body, 1, &s);
	CHECK(s.n >= 2 && s.hit[s.n - 1].part == veh_view(VV_FRONT)->n && (s.hit[s.n - 1].how & VH_STOPPED));
	// a brake disc end on is round: a shot near its rim crosses a short chord of it, one at its middle all of it
	veh_part_t dp;
	int32_t a0, a1, m0, m1;
	for (uint8_t i = 0; i < veh_view(VV_FRONT)->n; i++) {
		veh_part(VV_FRONT, i, false, &dp);
		if (dp.kind == VK_BRAKE)
			break;
	}
	veh_part_span(&dp, 170, &a0, &a1);
	veh_part_span(&dp, 325, &m0, &m1);
	CHECK(dp.kind == VK_BRAKE && a1 - a0 > 0 && a1 - a0 < 80 && m1 - m0 >= 318);
	// the far side's parts are the near side's mirror; the rear view is the front's turned round
	veh_part_t a, b;
	veh_part(VV_SIDE, 0, false, &a);
	veh_part(VV_SIDE, 0, true, &b);
	CHECK(a.d0 + b.d1 == 1800 && a.d1 + b.d0 == 1800);
	veh_part(VV_FRONT, 0, false, &a);
	veh_part(VV_REAR, 0, false, &b);
	CHECK(a.d0 + b.d1 == 4600 && a.x0 == -b.x1);
}

// The highest swing (degrees) of a plate hit by momentum p (g m/s) at x, y mm from its center, and the most twist
static void swing_of(uint8_t kind, uint32_t p, int32_t x, int32_t y, double *swing, double *twist, int *still_s)
{
	steel_t s;
	steel_init(&s, kind);
	steel_hit(&s, p, x, y);
	*swing = *twist = 0;
	*still_s = -1;
	for (int t = 0; t < 60 * 50; t++) {
		bool moving = steel_step(&s, 20);
		double th = fabs(s.th / 65536.0) * 180 / M_PI, ph = fabs(s.ph / 65536.0) * 180 / M_PI;
		if (th > *swing)
			*swing = th;
		if (ph > *twist)
			*twist = ph;
		if (!moving && *still_s < 0)
			*still_s = t / 50;
	}
}

// Steel on chains, 1/2" AR500: a .308 (168 gr, 790 m/s: 8600 g m/s) swings a 12" gong far, a full size IPSC plate a
// little, an air rifle pellet (18 gr, 250 m/s) barely moves either; off the center it twists; it comes to rest. What a
// hit does to the steel: lead-core and copper bullets take the paint off, pitting it fast; the .50 M8 API goes through
// at 100 m and out of reach of that dents or pits it
static void test_steel(void)
{
	for (int a = -400000; a <= 400000; a += 4097) {
		double x = a / 65536.0;
		CHECK(fabs(steel_sin(a) / 65536.0 - sin(x)) < 5e-5 && fabs(steel_cos(a) / 65536.0 - cos(x)) < 5e-5);
	}
	double sw, tw;
	int still;
	swing_of(STEEL_GONG, 8600, 0, 0, &sw, &tw, &still);
	printf("12\" gong, .308 168 gr at 100 m: swings %.0f deg, still after %d s\n", sw, still);
	CHECK(sw > 28 && sw < 50 && tw < 0.1 && still > 5 && still < 40);
	swing_of(STEEL_GONG, 294, 0, 0, &sw, &tw, &still);
	printf("12\" gong, .22 pellet: swings %.1f deg\n", sw);
	CHECK(sw > 0.3 && sw < 3);
	swing_of(STEEL_IPSC, 8600, 0, 0, &sw, &tw, &still);
	printf("IPSC plate, .308: swings %.0f deg\n", sw);
	CHECK(sw > 5 && sw < 12);
	swing_of(STEEL_GONG, 6400, 100, 0, &sw, &tw, &still);
	printf("12\" gong, 6.5 CM at 300 m, 100 mm right of center: swings %.0f deg, twists %.0f deg\n", sw, tw);
	CHECK(sw > 25 && sw < 45 && tw > 20 && tw <= 80.1);
	// High on the plate, nearer the chains: less swing than the same hit low
	double low, high;
	swing_of(STEEL_GONG, 6400, 0, -120, &low, &tw, &still);
	swing_of(STEEL_GONG, 6400, 0, 120, &high, &tw, &still);
	CHECK(low > high * 1.5);
	int32_t ct, cp, rise;
	steel_t s;
	steel_init(&s, STEEL_GONG);
	s.th = 68629;	// 60 degrees: the center rises half the chains' top's height over it
	steel_pose(&s, &ct, &cp, &rise);
	CHECK(abs(ct - 32768) < 8 && cp == 65536 && abs(rise - 150) <= 1);
	uint32_t out;
	CHECK(steel_strike(SB_LEAD, 2600, 3500, 78, &out) == STEEL_PAINT && out == 0);	// a .308 at 100 m
	CHECK(steel_strike(SB_LEAD, 3050, 1700, 57, &out) == STEEL_PIT);			// a fast .223 close
	CHECK(steel_strike(SB_COPPER, 2700, 3400, 67, &out) == STEEL_PIT);
	CHECK(steel_strike(SB_LEAD, 2800, 17700, 130, &out) == STEEL_PAINT);		// the .50 A-MAX: lead
	// the M8 API (40.34 g): at 2850 fps (15.2 kJ) through, about 1400 fps out; at 2100 fps dented; at 1500 pitted
	CHECK(steel_strike(SB_AP, 2850, 15220, 130, &out) == STEEL_HOLE && out > 1200 && out < 1700);
	CHECK(steel_strike(SB_AP, 2100, 8260, 130, &out) == STEEL_DENT && out == 0);
	CHECK(steel_strike(SB_AP, 1500, 4210, 130, &out) == STEEL_PIT);
	// the hit flasher spells HIT in Morse twice (a run of 1 unit lit a dot, 3 a dash; 3 dark between letters, 7
	// between words), then stays dark
	char morse[40];
	unsigned n = 0, run = 0;
	bool was = false;
	for (uint32_t u = 0; u < 60u && n + 2 < sizeof morse; u++) {
		bool on = steel_flasher(u * STEEL_FLASH_UNIT_MS + STEEL_FLASH_UNIT_MS / 2);
		if (on != was && run > 0) {
			if (was)
				morse[n++] = run == 1 ? '.' : run == 3 ? '-' : '?';
			else if (run == 3)
				morse[n++] = ' ';
			else if (run == 7)
				morse[n++] = '/';
			run = 0;
		}
		was = on;
		run++;
	}
	morse[n] = 0;
	CHECK(strcmp(morse, ".... .. -/.... .. -") == 0);
	CHECK(!steel_flasher(52u * STEEL_FLASH_UNIT_MS) && !steel_flasher(600000u));
}

// Shot: #4 lead about 0.21 g (32 g: about 155 pellets, as 1 1/8 oz of #4 counts), steel lighter (more of them);
// a BC that is the ball's sectional density; Rio's velocities; a full choke's pattern 70 % in 30 in at 40 yd
static void test_shot(void)
{
	uint32_t m = shot_mass_ug(SHOT_4, false);
	CHECK(m > 200000u && m < 215000u);
	uint16_t n = shot_count(SHOT_4, false, 32);
	CHECK(n > 145 && n < 160);
	CHECK(shot_count(SHOT_4, true, 32) > n);
	CHECK(shot_count(SHOT_BUCK00, false, 32) == 9 && shot_count(SHOT_BUCK4, false, 34) == 27);
	uint16_t bc = shot_bc(SHOT_4, false);		// 0.000456 lb / 0.0169 in2 = 0.027
	CHECK(bc > 255 && bc < 285);
	CHECK(shot_fps(SHOT_5, false, false, 32) == 1280 && shot_fps(SHOT_5, true, false, 36) == 1350 &&
	      shot_fps(SHOT_2, true, true, 36) == 1400);
	CHECK(shot_sigma_urad(SHOT_SLUG, CHOKE_FULL, false) == 0 && shot_flyers(SHOT_SLUG, false) == 0);
	// the core and its flyers put the choke's share in the 30 in circle at 40 yd (R = 10417 urad): lead full 70 %,
	// modified 60; steel 10 points tighter
	static const struct { uint8_t choke; bool steel; uint8_t pct; } pat[] = { { CHOKE_FULL, false, 70 },
		{ CHOKE_MOD, false, 60 }, { CHOKE_CYL, false, 40 }, { CHOKE_FULL, true, 80 }, { CHOKE_IC, true, 60 } };
	for (unsigned i = 0; i < sizeof pat / sizeof pat[0]; i++) {
		double s = shot_sigma_urad(SHOT_4, pat[i].choke, pat[i].steel), f = shot_flyers(SHOT_4, pat[i].steel) / 100.0;
		double k = SHOT_FLYER_X10 / 10.0, r = 10417.0;
		double p = (1 - f) * (1 - exp(-r * r / (2 * s * s))) + f * (1 - exp(-r * r / (2 * k * k * s * s)));
		CHECK(fabs(p * 100 - pat[i].pct) < 0.5);
	}
	// the string at 40 yd: lead about 11.5 ft (3.5 m), steel about 8.5 ft (2.6 m)
	CHECK(shot_string_mm(SHOT_4, false, 37) > 3400u && shot_string_mm(SHOT_4, false, 37) < 3700u);
	CHECK(shot_string_mm(SHOT_4, true, 37) > 2500u && shot_string_mm(SHOT_4, true, 37) < 2750u);
}

int main(void)
{
	test_optics();
	test_shot();
	test_ammo();
	test_vehicle();
	test_steel();
	test_reference();
	test_published();
	test_zero_and_units();
	test_incline();
	test_wind();
	test_spin_drift();
	test_earth_turn();
	test_powder();
	printf("# %s ballisticsTest (%d checks, %d failures)\n", failures ? "FAILED" : "PASSED", checks, failures);
	return failures ? 1 : 0;
}
