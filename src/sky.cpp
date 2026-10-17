#include "sky.h"
#include "render.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <future>
#include <string>
#include <thread>
#include <utility>

#include <cmath>
#include <cstdio>
#include <ctime>
#ifdef _WIN32
#define timegm _mkgmtime
#define gmtime_r(t, tm) gmtime_s(tm, t)
#define localtime_r(t, tm) localtime_s(tm, t)
#endif
#ifdef _WIN32
#include <process.h>
#define getpid _getpid
#else
#include <unistd.h>
#endif
#ifdef __APPLE__
#include <pthread/qos.h>
#endif

static constexpr double kDeg = 3.14159265358979323846 / 180.0;

// Equatorial (right ascension, declination, degrees) to a world direction for an observer, plus
// the elevation with atmospheric refraction (NOAA's formula), which lifts the sun ~0.5 degree at
// the horizon: sunrise is a few minutes earlier than the geometry says.
static float horizontal(double ra, double dec, double gmst, double lat, double lon, float out[3])
{
	const double ha = (gmst + lon - ra) * kDeg;
	const double sinEl = std::sin(lat * kDeg) * std::sin(dec * kDeg) + std::cos(lat * kDeg) * std::cos(dec * kDeg) * std::cos(ha);
	const double el = std::asin(sinEl) / kDeg;
	// Azimuth from north towards east.
	const double az = std::atan2(-std::sin(ha) * std::cos(dec * kDeg),
		std::cos(lat * kDeg) * std::sin(dec * kDeg) - std::sin(lat * kDeg) * std::cos(dec * kDeg) * std::cos(ha));
	double refraction = 0.0; // degrees
	if (el > 85.0)
		refraction = 0.0;
	else if (el > 5.0) {
		const double t = std::tan(el * kDeg);
		refraction = (58.1 / t - 0.07 / (t * t * t) + 0.000086 / std::pow(t, 5.0)) / 3600.0;
	} else if (el > -0.575)
		refraction = (1735.0 + el * (-518.2 + el * (103.4 + el * (-12.79 + el * 0.711)))) / 3600.0;
	else
		refraction = -20.772 / std::tan(el * kDeg) / 3600.0;
	const double apparent = (el + refraction) * kDeg;
	out[0] = float(-std::cos(apparent) * std::sin(az)); // +X is west
	out[1] = float(std::sin(apparent));
	out[2] = float(std::cos(apparent) * std::cos(az));
	return float(apparent / kDeg);
}

SkyBodies skyBodies(double unixSeconds, double lat, double lon)
{
	const double jd = unixSeconds / 86400.0 + 2440587.5, d = jd - 2451545.0, t = d / 36525.0;
	const double gmst = std::fmod(280.46061837 + 360.98564736629 * d, 360.0);
	// Obliquity of the ecliptic (NOAA), nutation in it from the moon's node.
	const double omega = 125.04 - 1934.136 * t;
	const double eps0 = 23.0 + (26.0 + (21.448 - t * (46.815 + t * (0.00059 - t * 0.001813))) / 60.0) / 60.0;
	const double eps = (eps0 + 0.00256 * std::cos(omega * kDeg)) * kDeg;
	SkyBodies b;

	// Sun: NOAA's apparent ecliptic longitude (the spreadsheet behind their solar calculator).
	const double l0 = std::fmod(280.46646 + t * (36000.76983 + t * 0.0003032), 360.0);
	const double m = (357.52911 + t * (35999.05029 - 0.0001537 * t)) * kDeg;
	const double centre = std::sin(m) * (1.914602 - t * (0.004817 + 0.000014 * t)) + std::sin(2.0 * m) * (0.019993 - 0.000101 * t)
		+ std::sin(3.0 * m) * 0.000289;
	const double sunLong = (l0 + centre - 0.00569 - 0.00478 * std::sin(omega * kDeg)) * kDeg;
	const double sunRa = std::atan2(std::cos(eps) * std::sin(sunLong), std::cos(sunLong)) / kDeg;
	const double sunDec = std::asin(std::sin(eps) * std::sin(sunLong)) / kDeg;
	b.sunElevation = horizontal(sunRa, sunDec, gmst, lat, lon, b.sun);

	// Moon: the Astronomical Almanac's low-precision series (~0.3 degree), geocentric.
	// ponytail: no parallax (the moon sits up to ~1 degree lower than this); fine for lighting.
	auto s = [](double a) { return std::sin(a * kDeg); };
	const double lambda = (218.32 + 481267.881 * t + 6.29 * s(135.0 + 477198.87 * t) - 1.27 * s(259.3 - 413335.36 * t)
		+ 0.66 * s(235.7 + 890534.22 * t) + 0.21 * s(269.9 + 954397.74 * t) - 0.19 * s(357.5 + 35999.05 * t)
		- 0.11 * s(186.5 + 966404.03 * t)) * kDeg;
	const double beta = (5.13 * s(93.3 + 483202.02 * t) + 0.28 * s(228.2 + 960400.89 * t) - 0.28 * s(318.3 + 6003.15 * t)
		- 0.17 * s(217.6 - 407332.21 * t)) * kDeg;
	const double x = std::cos(beta) * std::cos(lambda);
	const double y = std::cos(eps) * std::cos(beta) * std::sin(lambda) - std::sin(eps) * std::sin(beta);
	const double z = std::sin(eps) * std::cos(beta) * std::sin(lambda) + std::cos(eps) * std::sin(beta);
	b.moonElevation = horizontal(std::atan2(y, x) / kDeg, std::asin(z) / kDeg, gmst, lat, lon, b.moon);

	// Lit fraction from the sun-moon angle (elongation) seen from the earth.
	const double cosElong = std::cos(beta) * std::cos(lambda - sunLong);
	b.moonPhase = float(0.5 * (1.0 - cosElong));
	return b;
}

double skyTime(const char* override, int fixedHour, double lon)
{
	const double offset = std::round(lon / 15.0) * 3600.0; // map local standard time - UTC
	std::tm tm{};
	int year, month, day, hour, minute;
	if (override && std::sscanf(override, "%d-%d-%d %d:%d", &year, &month, &day, &hour, &minute) == 5) {
		tm.tm_year = year - 1900;
		tm.tm_mon = month - 1;
		tm.tm_mday = day;
		tm.tm_hour = hour;
		tm.tm_min = minute;
		return double(timegm(&tm)) - offset;
	}
	const std::time_t now = std::time(nullptr);
	if (fixedHour < 0)
		return double(now);
	const std::time_t local = now + std::time_t(offset);
	gmtime_r(&local, &tm);
	tm.tm_hour = fixedHour;
	tm.tm_min = tm.tm_sec = 0;
	return double(timegm(&tm)) - offset;
}

// Linear interpolation in a table of (x, value) rows sorted by x, clamped at the ends.
template <int N, int M> static void lookup(const float (&table)[N][M], float x, float* out)
{
	int i = 0;
	while (i + 2 < N && x > table[i + 1][0])
		++i;
	const float t = std::clamp((x - table[i][0]) / (table[i + 1][0] - table[i][0]), 0.0f, 1.0f);
	for (int c = 1; c < M; ++c)
		out[c - 1] = table[i][c] + (table[i + 1][c] - table[i][c]) * t;
}

static float smoothstep(float a, float b, float x)
{
	const float t = std::clamp((x - a) / (b - a), 0.0f, 1.0f);
	return t * t * (3.0f - 2.0f * t);
}

static float luminance(const float c[3])
{
	return 0.2126f * c[0] + 0.7152f * c[1] + 0.0722f * c[2];
}

// ---- The atmosphere: Earth's air in km (Hillaire 2020's constants), the eye at (0, r, 0) from the
// planet's centre, so +Y is up at the eye and any world direction works unchanged.

namespace {
struct Rgb
{
	float r, g, b;
	Rgb operator+(Rgb o) const { return {r + o.r, g + o.g, b + o.b}; }
	Rgb operator-(Rgb o) const { return {r - o.r, g - o.g, b - o.b}; }
	Rgb operator*(Rgb o) const { return {r * o.r, g * o.g, b * o.b}; }
	Rgb operator/(Rgb o) const { return {r / o.r, g / o.g, b / o.b}; }
	Rgb operator*(float s) const { return {r * s, g * s, b * s}; }
	float luminance() const { return 0.2126f * r + 0.7152f * g + 0.0722f * b; }
};
Rgb rgbExp(Rgb x)
{
	return {std::exp(x.r), std::exp(x.g), std::exp(x.b)};
}

constexpr float kPi = 3.14159265f;
constexpr float kRg = 6360.0f, kRt = 6460.0f;                       // the ground and the top of the air
constexpr Rgb kRayleigh = {5.802e-3f, 13.558e-3f, 33.1e-3f};        // scattering per km at sea level, 8 km scale height
constexpr float kMieScatter = 3.996e-3f, kMieExtinction = 4.44e-3f; // aerosols per km at sea level and haze 1, 1.2 km
constexpr Rgb kOzone = {0.650e-3f, 1.881e-3f, 0.085e-3f};           // absorption per km, a tent from 10 to 40 km up
constexpr float kMieG = 0.8f;
constexpr float kGroundAlbedo = 0.2f; // ponytail: one albedo for the whole ground (fynbos ~0.15, sand ~0.35)

struct Medium
{
	Rgb rayleigh, scatter, extinction;
	float mie;
};
} // namespace

static Atmosphere s_atm;
static Rgb s_sunTop;             // the sun outside the air, in the lighting state's units
static float s_lift[56];         // twilight lift by sun elevation, -20 .. 90 degrees every 2
static float s_middayKey;        // what the eye adapts to at the old fixed sun (exposure 1)
constexpr float kMiddayShown = 1.1f; // midday light x exposure on the linear screen, over the old 1.3
constexpr float kNightScale = 0.04f;  // the night's airglow and moonlight on the linear screen, over the old

static Medium medium(float h, float haze)
{
	h = std::max(h, 0.0f);
	const float mie = haze * std::exp(-h / 1.2f);
	Medium m;
	m.rayleigh = kRayleigh * std::exp(-h / 8.0f);
	m.mie = kMieScatter * mie;
	m.scatter = m.rayleigh + Rgb{m.mie, m.mie, m.mie};
	m.extinction = m.rayleigh + Rgb{kMieExtinction, kMieExtinction, kMieExtinction} * mie
		+ kOzone * std::max(0.0f, 1.0f - std::abs(h - 25.0f) / 15.0f);
	return m;
}

// Distance from radius r along cos zenith mu to the top of the air, and to the ground (-1: misses it).
static float toTop(float r, float mu)
{
	return std::max(0.0f, -r * mu + std::sqrt(std::max(r * r * (mu * mu - 1.0f) + kRt * kRt, 0.0f)));
}

static float toGround(float r, float mu)
{
	const float d = r * r * (mu * mu - 1.0f) + kRg * kRg;
	return mu < 0.0f && d >= 0.0f ? -r * mu - std::sqrt(d) : -1.0f;
}

// Bilinear lookup in an RGBA table whose texel centres span x, y in [0, 1] (as the GPU samples it).
static Rgb table(const std::vector<float>& t, int w, int h, float x, float y)
{
	const float fx = std::clamp(x, 0.0f, 1.0f) * float(w - 1), fy = std::clamp(y, 0.0f, 1.0f) * float(h - 1);
	const int x0 = std::min(int(fx), w - 2), y0 = std::min(int(fy), h - 2);
	const float tx = fx - float(x0), ty = fy - float(y0);
	auto at = [&](int i, int j) {
		const float* p = &t[(size_t(j) * size_t(w) + size_t(i)) * 4];
		return Rgb{p[0], p[1], p[2]};
	};
	return (at(x0, y0) * (1.0f - tx) + at(x0 + 1, y0) * tx) * (1.0f - ty) + (at(x0, y0 + 1) * (1.0f - tx) + at(x0 + 1, y0 + 1) * tx) * ty;
}

// The transmittance table's coordinates (Bruneton 2017): x the distance to the top between its least and
// most for this height, y the height. Rays into the ground use the far side (only for the soft shadow edge).
static void transmittanceXy(float r, float mu, float& x, float& y)
{
	const float big = std::sqrt(kRt * kRt - kRg * kRg), rho = std::sqrt(std::max(r * r - kRg * kRg, 0.0f));
	const float dMin = kRt - r, dMax = rho + big;
	x = (toTop(r, mu) - dMin) / std::max(dMax - dMin, 1e-6f);
	y = rho / big;
}

// Sunlight reaching radius r with the sun at cos zenith muS: through the air (the table holds optical
// depth, which half floats keep precise even where the low sun's blue is down to 1e-5), and gone behind
// the planet over the sun's own width, which is the earth's shadow rising at dusk.
static Rgb sunTransmittance(float r, float muS)
{
	float x, y;
	transmittanceXy(r, muS, x, y);
	const float horizon = -std::sqrt(std::max(1.0f - (kRg / r) * (kRg / r), 0.0f));
	return rgbExp(table(s_atm.transmittance, kTransmittanceW, kTransmittanceH, x, y) * -1.0f)
		* smoothstep(-0.0047f, 0.0047f, muS - horizon);
}

static Rgb multiScatter(float r, float muS)
{
	return table(s_atm.multiScatter, kMultiScatterSize, kMultiScatterSize, muS * 0.5f + 0.5f, (r - kRg) / (kRt - kRg));
}

static float rayleighPhase(float c)
{
	return 3.0f / (16.0f * kPi) * (1.0f + c * c);
}

static float miePhase(float c) // Cornette-Shanks
{
	const float g2 = kMieG * kMieG;
	return 3.0f / (8.0f * kPi) * (1.0f - g2) * (1.0f + c * c) / ((2.0f + g2) * std::pow(1.0f + g2 - 2.0f * kMieG * c, 1.5f));
}

namespace {
struct Scattered
{
	Rgb light, transfer, transmittance;
};
} // namespace

// Light scattered towards the eye along the ray from (0, r, 0) towards dir for t km, per unit of
// sunlight, in steps that grow with the square of the distance (the air is densest near the eye). The
// multiple-scattering table's pass (second) scatters isotropically and without that table, and also
// sums the light the medium passes on (transfer); otherwise single scattering plus the table.
static Scattered integrate(float r, const float dir[3], const float sun[3], float t, int steps, bool second)
{
	Scattered out{{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {1.0f, 1.0f, 1.0f}};
	const float c = dir[0] * sun[0] + dir[1] * sun[1] + dir[2] * sun[2];
	const float phaseR = rayleighPhase(c), phaseM = miePhase(c);
	float prev = 0.0f;
	for (int i = 0; i < steps; ++i) {
		const float x = float(i + 1) / float(steps), next = t * x * x, dt = next - prev, s = 0.5f * (prev + next);
		prev = next;
		const float p[3] = {dir[0] * s, r + dir[1] * s, dir[2] * s};
		const float rr = std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
		const float muS = (p[0] * sun[0] + p[1] * sun[1] + p[2] * sun[2]) / rr;
		const Medium m = medium(rr - kRg, s_atm.haze);
		const Rgb step = rgbExp(m.extinction * -dt);
		const Rgb sunT = sunTransmittance(rr, muS);
		const Rgb source = second ? sunT * m.scatter * (1.0f / (4.0f * kPi))
			: sunT * (m.rayleigh * phaseR + Rgb{m.mie, m.mie, m.mie} * phaseM) + multiScatter(rr, muS) * m.scatter;
		const Rgb through = out.transmittance * (Rgb{1.0f, 1.0f, 1.0f} - step) / m.extinction; // the step's share, exactly
		out.light = out.light + through * source;
		out.transfer = out.transfer + through * m.scatter;
		out.transmittance = out.transmittance * step;
	}
	return out;
}

// Directions spread evenly over the sphere (a Fibonacci spiral), for the multiple scattering and the ambient.
static void sphereDirection(int i, int n, float out[3])
{
	const float y = 1.0f - (float(i) + 0.5f) * 2.0f / float(n), radius = std::sqrt(1.0f - y * y), phi = float(i) * 2.39996323f;
	out[0] = std::cos(phi) * radius;
	out[1] = y;
	out[2] = std::sin(phi) * radius;
}

// The sky's and the ground's light on a surface at radius r facing n, per unit of sunlight, over pi:
// c + d.n, the radiance round the eye in L1 spherical harmonics convolved with the cosine (Ramamoorthi
// and Hanrahan 2001): c is its mean, d = (1 / 2pi) x the integral of L(w) w dw. The ground below the
// horizon is grey kGroundAlbedo, lit by the sky and a quarter of the sun: what a face looking down sees
// is mostly the shade of the thing it belongs to (open sunlit ground would light it more than the sky).
static void skyAmbient(float r, const float sun[3], Rgb& c, Rgb d[3])
{
	constexpr int kN = 96;
	Rgb sky[kN], up{0.0f, 0.0f, 0.0f};
	for (int i = 0; i < kN / 2; ++i) { // the upper half of the spiral
		float dir[3];
		sphereDirection(i, kN, dir);
		sky[i] = integrate(r, dir, sun, toTop(r, dir[1]), 16, false).light;
		up = up + sky[i] * (dir[1] * 4.0f / float(kN));
	}
	const Rgb ground = (up + sunTransmittance(r, sun[1]) * (std::max(sun[1], 0.0f) / (4.0f * kPi))) * kGroundAlbedo;
	c = d[0] = d[1] = d[2] = {0.0f, 0.0f, 0.0f};
	for (int i = 0; i < kN; ++i) {
		float dir[3];
		sphereDirection(i, kN, dir);
		const Rgb l = i < kN / 2 ? sky[i] : ground;
		c = c + l * (1.0f / float(kN));
		for (int k = 0; k < 3; ++k)
			d[k] = d[k] + l * (dir[k] * 2.0f / float(kN));
	}
}

// Twilight: how bright the sky's light is (log10, relative to midday) by the sun's elevation, the old
// model's curve. The physical sky is far darker below the horizon than the eye adaptation's 3 stops can
// follow (a thousandth of midday at -6 degrees), so the sky is lifted to this, keeping its colours.
static constexpr float kLevel[][2] = {{-18.0f, -3.4f}, {-12.0f, -2.7f}, {-9.0f, -1.9f}, {-6.0f, -1.35f}, {-3.0f, -0.95f},
	{0.0f, -0.75f}, {3.0f, -0.55f}, {6.0f, -0.4f}, {10.0f, -0.3f}, {20.0f, -0.15f}, {58.0f, 0.0f}, {90.0f, 0.05f}};
static constexpr float kOldSun[3] = {0.424f, 0.848f, 0.318f}; // the old fixed sun, 58 degrees up

const Atmosphere& skyAtmosphere(float haze)
{
	if (s_atm.haze == haze)
		return s_atm;
	s_atm.haze = haze;
	// Transmittance: optical depth to the top of the air (the table's coordinates inverted).
	s_atm.transmittance.assign(size_t(kTransmittanceW) * kTransmittanceH * 4, 1.0f);
	const float big = std::sqrt(kRt * kRt - kRg * kRg);
	for (int j = 0; j < kTransmittanceH; ++j)
		for (int i = 0; i < kTransmittanceW; ++i) {
			const float rho = big * float(j) / float(kTransmittanceH - 1), r = std::sqrt(rho * rho + kRg * kRg);
			const float dMin = kRt - r, dMax = rho + big, d = dMin + float(i) / float(kTransmittanceW - 1) * (dMax - dMin);
			const float mu = d <= 0.0f ? 1.0f : std::clamp((big * big - rho * rho - d * d) / (2.0f * r * d), -1.0f, 1.0f);
			Rgb depth{0.0f, 0.0f, 0.0f};
			for (int k = 0; k < 40; ++k) {
				const float s = (float(k) + 0.5f) * d / 40.0f;
				depth = depth + medium(std::sqrt(r * r + s * s + 2.0f * r * mu * s) - kRg, haze).extinction * (d / 40.0f);
			}
			float* p = &s_atm.transmittance[(size_t(j) * kTransmittanceW + size_t(i)) * 4];
			p[0] = depth.r;
			p[1] = depth.g;
			p[2] = depth.b;
		}
	// Multiple scattering (Hillaire's section 5.5): from each height and sun, the second order light from
	// every direction and the share the medium passes on, f; all orders together are L2 / (1 - f).
	s_atm.multiScatter.assign(size_t(kMultiScatterSize) * kMultiScatterSize * 4, 1.0f);
	for (int j = 0; j < kMultiScatterSize; ++j)
		for (int i = 0; i < kMultiScatterSize; ++i) {
			const float muS = 2.0f * float(i) / float(kMultiScatterSize - 1) - 1.0f;
			const float r = kRg + 0.01f + (kRt - kRg - 0.02f) * float(j) / float(kMultiScatterSize - 1);
			const float sun[3] = {std::sqrt(1.0f - muS * muS), muS, 0.0f};
			constexpr int kDirections = 64;
			Rgb second{0.0f, 0.0f, 0.0f}, transfer{0.0f, 0.0f, 0.0f};
			for (int k = 0; k < kDirections; ++k) {
				float dir[3];
				sphereDirection(k, kDirections, dir);
				const float ground = toGround(r, dir[1]);
				Scattered s = integrate(r, dir, sun, ground >= 0.0f ? ground : toTop(r, dir[1]), 20, true);
				if (ground >= 0.0f) { // the ground's diffuse bounce where the ray ends
					const float hit[3] = {dir[0] * ground, r + dir[1] * ground, dir[2] * ground};
					const float muG = (hit[0] * sun[0] + hit[1] * sun[1] + hit[2] * sun[2]) / kRg;
					s.light = s.light + s.transmittance * sunTransmittance(kRg, muG) * (std::max(muG, 0.0f) * kGroundAlbedo / kPi);
				}
				second = second + s.light * (1.0f / kDirections);
				transfer = transfer + s.transfer * (1.0f / kDirections);
			}
			const Rgb all = second / (Rgb{1.0f, 1.0f, 1.0f} - transfer);
			float* p = &s_atm.multiScatter[(size_t(j) * kMultiScatterSize + size_t(i)) * 4];
			p[0] = all.r;
			p[1] = all.g;
			p[2] = all.b;
		}

	// The sun outside the air: the old fixed midday colour at 58 degrees through a clear (haze 1) sky
	// from sea level, so a hazier map's sun is a little dimmer and yellower than that.
	{
		Rgb depth{0.0f, 0.0f, 0.0f};
		const float t = toTop(kRg, kOldSun[1]);
		for (int k = 0; k < 200; ++k) {
			const float s = (float(k) + 0.5f) * t / 200.0f;
			depth = depth + medium(std::sqrt(kRg * kRg + s * s + 2.0f * kRg * kOldSun[1] * s) - kRg, 1.0f).extinction * (t / 200.0f);
		}
		s_sunTop = Rgb{1.0f, 0.95f, 0.85f} / rgbExp(depth * -1.0f);
	}
	// The lift, from the sky's light on level ground at sea level against the old curve, faded out above
	// 5-15 degrees where the physical sky is close to it anyway.
	Rgb c, d[3];
	skyAmbient(kRg, kOldSun, c, d);
	const float middayUp = (c + d[1]).luminance();
	s_middayKey = (s_sunTop * (c + d[1]) * kPi).luminance() + (s_sunTop * sunTransmittance(kRg, kOldSun[1])).luminance() * kOldSun[1];
	for (int k = 0; k < 56; ++k) {
		const float e = -20.0f + 2.0f * float(k), sun[3] = {std::cos(e * float(kDeg)), std::sin(e * float(kDeg)), 0.0f};
		float level;
		lookup(kLevel, e, &level);
		skyAmbient(kRg, sun, c, d);
		const float lift = std::min(std::pow(10.0f, level) * middayUp / std::max((c + d[1]).luminance(), 1e-12f), 3000.0f);
		s_lift[k] = 1.0f + (std::max(lift, 1.0f) - 1.0f) * smoothstep(15.0f, 5.0f, e);
	}
	return s_atm;
}

void skyRadiance(float altitude, const float dir[3], const float sun[3], float out[3])
{
	if (s_atm.haze <= 0.0f)
		skyAtmosphere(1.0f);
	const float r = kRg + std::max(altitude, 0.0f) / 1000.0f, ground = toGround(r, dir[1]);
	const Rgb l = integrate(r, dir, sun, ground >= 0.0f ? ground : toTop(r, dir[1]), 32, false).light;
	out[0] = l.r;
	out[1] = l.g;
	out[2] = l.b;
}

void skyTransmittance(float altitude, const float dir[3], float out[3])
{
	if (s_atm.haze <= 0.0f)
		skyAtmosphere(1.0f);
	const Rgb t = sunTransmittance(kRg + std::max(altitude, 0.0f) / 1000.0f, dir[1]);
	out[0] = t.r;
	out[1] = t.g;
	out[2] = t.b;
}

void skyLighting(const SkyBodies& b, float altitude, Lighting& l)
{
	if (s_atm.haze <= 0.0f)
		skyAtmosphere(1.0f);
	const float e = b.sunElevation;
	const float r = kRg + std::max(altitude, 0.0f) / 1000.0f;
	// The sun: its light outside the air through the air to the eye, gone behind the horizon.
	const Rgb sunColor = s_sunTop * sunTransmittance(r, b.sun[1]);
	// The sky: physical light per unit sunlight, x the sun outside the air, x pi (radiance in the lighting
	// state's units, where the albedo multiplies irradiance / pi), x the twilight lift.
	const float at = std::clamp((e + 20.0f) / 2.0f, 0.0f, 54.999f);
	const float lift = s_lift[int(at)] + (s_lift[int(at) + 1] - s_lift[int(at)]) * (at - std::floor(at));
	const Rgb gain = s_sunTop * (kPi * lift);
	Rgb c, d[3];
	skyAmbient(r, b.sun, c, d);

	// The sky's own light without the sun (no moon) and the floor of a moonless night: airglow and stars.
	// It and the moonlit sky below are a twenty-fifth of what the old gamma-space screen showed, as the night's
	// exposure is 2.5x the old (below): the headlights then light the road as brightly as before against as
	// dark a night. Their hues are the old ones (0.46, 0.58, 1 here) in linear light.
	const float kNight[3] = {0.00046f * kNightScale, 0.00067f * kNightScale, 0.0024f * kNightScale};
	// Moon: lit fraction cubed (a half moon gives about a tenth of a full one), dimmed through the
	// air near the horizon, bluish (how moonlight looks to night-adapted eyes). Full and high it is
	// about a hundredth of the midday sun: compressed from the real 1 / 400000 so hills and the track show.
	// Its sky (moonSky) is a ninth of the old share of it (a twenty-fifth overall, as the airglow), nearer
	// the daytime sky's share of the sun, so the moonlit ground reads as before under a sky as dark as before.
	// ponytail: the moon lights the sky and the haze as flat colours, not through the atmosphere's tables.
	const float moonUp = smoothstep(-0.8f, 4.0f, b.moonElevation);
	const float moonStrength = 0.035f * 9.0f * kNightScale * b.moonPhase * b.moonPhase * b.moonPhase * moonUp
		* (0.55f + 0.45f * smoothstep(0.0f, 30.0f, b.moonElevation));
	const float moonSky = moonStrength / 9.0f;
	const float kMoon[3] = {0.35f, 0.52f, 1.0f}; // (0.62, 0.74, 1) on the old screen
	const float gains[3] = {gain.r, gain.g, gain.b}, cs[3] = {c.r, c.g, c.b};
	const float ds[3][3] = {{d[0].r, d[1].r, d[2].r}, {d[0].g, d[1].g, d[2].g}, {d[0].b, d[1].b, d[2].b}};
	for (int k = 0; k < 3; ++k) {
		l.night[k] = kNight[k] + kMoon[k] * moonSky * 0.4f;
		// The night's hemisphere: from above, and less from the ground below.
		const float above = kNight[k] + kMoon[k] * moonSky * 0.35f, below = kNight[k] * 0.4f + kMoon[k] * moonSky * 0.1f;
		l.ambient[k][0] = gains[k] * cs[k] + 0.5f * (above + below);
		l.ambient[k][1] = gains[k] * ds[k][0];
		l.ambient[k][2] = gains[k] * ds[k][1] + 0.5f * (above - below);
		l.ambient[k][3] = gains[k] * ds[k][2];
	}
	// What's behind the sky dome: the horizon a quarter turn from the sun.
	{
		const float dir[3] = {-b.sun[2], 0.05f, b.sun[0]};
		float sky[3];
		skyRadiance(altitude, dir, b.sun, sky);
		for (int k = 0; k < 3; ++k)
			l.clearColor[k] = sky[k] * gains[k] + l.night[k];
	}

	// Key light: the sun while any of it is up, else the moon, which fades in as the dusk dims.
	const float moonKey = smoothstep(-2.0f, -6.0f, e);
	if (e > -2.0f || moonStrength <= 0.0f) {
		std::copy(b.sun, b.sun + 3, l.sunDir);
		l.sunColor[0] = sunColor.r;
		l.sunColor[1] = sunColor.g;
		l.sunColor[2] = sunColor.b;
		std::fill(l.glow, l.glow + 3, 0.0f);
		l.sunDisc = 30.0f;
	} else {
		std::copy(b.moon, b.moon + 3, l.sunDir);
		for (int k = 0; k < 3; ++k) {
			l.sunColor[k] = kMoon[k] * moonStrength * moonKey;
			l.glow[k] = kMoon[k] * moonSky * moonKey * 0.5f;
		}
		l.sunDisc = 0.0f;
	}
	l.glowPower = 48.0f;
	std::copy(b.sun, b.sun + 3, l.sun);
	std::copy(b.moon, b.moon + 3, l.moonDir);
	l.moonDisc = 0.25f * moonUp;
	l.stars = 0.05f * smoothstep(-7.0f, -14.0f, e);
	l.altitude = altitude;
	l.haze = s_atm.haze;
	l.skyGain[0] = gain.r;
	l.skyGain[1] = gain.g;
	l.skyGain[2] = gain.b;
	l.sunTop[0] = s_sunTop.r;
	l.sunTop[1] = s_sunTop.g;
	l.sunTop[2] = s_sunTop.b;

	// What the eye adapts to: the light falling on level ground, relative to midday, lifted part of the
	// way (power 0.8): up to 5.6 stops in the twilight (the sun gone, the dim sky is all the light there
	// is, which keeps the old model's dusk) but at most 3 at night, so night stays night. Midday's sunlit ground shows as bright as the old
	// model's (sun + its brighter ambient, 1.3), so the physically darker sky light deepens the shade only.
	const float up[3] = {l.ambient[0][0] + l.ambient[0][2], l.ambient[1][0] + l.ambient[1][2], l.ambient[2][0] + l.ambient[2][2]};
	const float key = luminance(up) + luminance(l.sunColor) * std::max(l.sunDir[1] / std::sqrt(l.sunDir[0] * l.sunDir[0]
		+ l.sunDir[1] * l.sunDir[1] + l.sunDir[2] * l.sunDir[2]), 0.0f);
	l.exposure = std::clamp(std::pow(s_middayKey / std::max(key, 1e-6f), 0.8f) * 1.3f / s_middayKey, 0.8f,
		8.0f + 40.0f * smoothstep(-14.0f, -4.0f, e));
	// That was for the old gamma-space screen. Light is linear now, through AgX's curve (fs_tonemap), which
	// shows the dark brighter: the same mid albedo looks as it did with ~1.1x the light at midday and ever
	// less as the light the eye has adapted to falls (fitted on the curve; NOTES.md graphics 4), down to a
	// quarter in the twilight, so dusk keeps its old look instead of turning grey. At night the light left is
	// the headlights' (the airglow and the moon are scaled to match, kNightScale): 2.5x the old exposure
	// shows the road in them as before.
	l.exposure *= std::max(kMiddayShown * std::pow(key * l.exposure / 1.3f, 0.75f), 0.25f + 2.25f * smoothstep(-10.0f, -16.0f, e));
}

// Clouds' maps: tiling noise from hashed lattices (period cells across), all in 0..1. They're cached
// (cloudCacheRead): bump this whenever anything below changes what cloudWeather or cloudNoise make, or the
// game keeps showing the old clouds from .cache/clouds.bin.
constexpr uint32_t kCloudVersion = 1;
static float hash01(uint32_t x, uint32_t y, uint32_t z, uint32_t seed)
{
	uint32_t h = x * 0x8da6b343u ^ y * 0xd8163841u ^ z * 0xcb1ab31fu ^ seed * 0x165667b1u;
	h = (h ^ (h >> 15)) * 0x2c1b3c6du;
	h = (h ^ (h >> 12)) * 0x297a2d39u;
	return float((h ^ (h >> 15)) & 0xffffff) / 16777216.0f;
}

// 1 at the feature points of a tiling Worley grid, falling to 0 a cell away (cells across the tile; 2D if
// the tile is flat: z = 0, cells along z ignored).
static float worley(float x, float y, float z, int cells, bool flat, uint32_t seed)
{
	x *= float(cells), y *= float(cells), z *= flat ? 0.0f : float(cells);
	const int ix = int(std::floor(x)), iy = int(std::floor(y)), iz = int(std::floor(z));
	float best = 1.0f;
	for (int k = flat ? 0 : -1; k <= (flat ? 0 : 1); ++k)
		for (int j = -1; j <= 1; ++j)
			for (int i = -1; i <= 1; ++i) {
				const uint32_t cx = uint32_t((ix + i + cells) % cells), cy = uint32_t((iy + j + cells) % cells),
					cz = uint32_t((iz + k + cells) % cells);
				const float px = float(ix + i) + hash01(cx, cy, cz, seed) - x, py = float(iy + j) + hash01(cx, cy, cz, seed + 1) - y,
					pz = flat ? 0.0f : float(iz + k) + hash01(cx, cy, cz, seed + 2) - z;
				best = std::min(best, px * px + py * py + pz * pz);
			}
	return 1.0f - std::min(std::sqrt(best), 1.0f);
}

// Tiling value noise, smoothly interpolated (2D when flat).
static float valueNoise(float x, float y, float z, int cells, bool flat, uint32_t seed)
{
	x *= float(cells), y *= float(cells), z *= flat ? 0.0f : float(cells);
	const int ix = int(std::floor(x)), iy = int(std::floor(y)), iz = int(std::floor(z));
	auto s = [](float t) { return t * t * (3.0f - 2.0f * t); };
	const float fx = s(x - float(ix)), fy = s(y - float(iy)), fz = s(z - float(iz));
	auto at = [&](int i, int j, int k) {
		return hash01(uint32_t((ix + i) % cells), uint32_t((iy + j) % cells), uint32_t((iz + k) % cells), seed);
	};
	float v[2];
	for (int k = 0; k < 2; ++k)
		v[k] = (at(0, 0, k) * (1 - fx) + at(1, 0, k) * fx) * (1 - fy) + (at(0, 1, k) * (1 - fx) + at(1, 1, k) * fx) * fy;
	return v[0] * (1 - fz) + v[1] * fz;
}

// Tiling gradient (Perlin) noise, 0..1 (2D on the plane z = 0).
static float perlin(float x, float y, float z, int cells, uint32_t seed)
{
	x *= float(cells), y *= float(cells), z *= float(cells);
	const int ix = int(std::floor(x)), iy = int(std::floor(y)), iz = int(std::floor(z));
	const float fx = x - float(ix), fy = y - float(iy), fz = z - float(iz);
	auto s = [](float t) { return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f); };
	auto g = [&](int i, int j, int k) { // one of Perlin's 12 edge gradients (of 16), dotted with the offset
		const int h = int(hash01(uint32_t((ix + i) % cells), uint32_t((iy + j) % cells), uint32_t((iz + k) % cells), seed) * 16.0f);
		const float dx = fx - float(i), dy = fy - float(j), dz = fz - float(k);
		const float u = h < 8 ? dx : dy, v = h < 4 ? dy : h == 12 || h == 14 ? dx : dz;
		return (h & 1 ? -u : u) + (h & 2 ? -v : v);
	};
	const float u = s(fx), v = s(fy), w = s(fz);
	float c[2];
	for (int k = 0; k < 2; ++k)
		c[k] = (g(0, 0, k) * (1 - u) + g(1, 0, k) * u) * (1 - v) + (g(0, 1, k) * (1 - u) + g(1, 1, k) * u) * v;
	return std::clamp(0.5f + 0.5f * (c[0] * (1 - w) + c[1] * w), 0.0f, 1.0f);
}

void cloudThreadPriority()
{
#ifdef __APPLE__
	pthread_set_qos_class_self_np(QOS_CLASS_UTILITY, 0);
#endif
}

const std::vector<unsigned char>& cloudWeather()
{
	static std::vector<unsigned char> map;
	if (!map.empty())
		return map;
	// Each channel ranked so its values are evenly spread (coverage c is then a share c of the sky). R the
	// flat layer's cells (Low, Medium): cumulus ~2 km apart (16 to the tile) with smaller ones between,
	// clustered by a few km of value noise. G the volumetric clouds' (High): puffs of three sizes (1.4 km
	// to 300 m) summed, so they run together into clumps and strings with gaps of every size, crowded
	// where a few km of Perlin noise is high; the 3D noise then raises each clump's turrets. (One size of
	// cell made a regular lattice of near-identical domes.) B how tall they grow: flat puffs in some
	// places, towers in others, varying from cloud to cloud.
	constexpr int n = kCloudWeatherSize;
	std::vector<float> field[3];
	for (std::vector<float>& f : field)
		f.resize(size_t(n) * n);
	for (int j = 0; j < n; ++j)
		for (int i = 0; i < n; ++i) {
			const float x = (float(i) + 0.5f) / n, y = (float(j) + 0.5f) / n;
			const size_t at = size_t(j) * n + i;
			const float cells = 0.6f * worley(x, y, 0.0f, 16, true, 1) + 0.25f * worley(x, y, 0.0f, 37, true, 2);
			const float clusters = 0.6f * valueNoise(x, y, 0.0f, 5, true, 3) + 0.4f * valueNoise(x, y, 0.0f, 11, true, 4);
			field[0][at] = cells + 0.45f * clusters;
			const float puffs = 0.55f * worley(x, y, 0.0f, 24, true, 5) + 0.3f * worley(x, y, 0.0f, 53, true, 6)
				+ 0.15f * worley(x, y, 0.0f, 107, true, 7);
			field[1][at] = puffs + 1.2f * perlin(x, y, 0.0f, 6, 8) + 0.6f * perlin(x, y, 0.0f, 13, 9);
			field[2][at] = 0.6f * perlin(x, y, 0.0f, 4, 10) + 0.4f * perlin(x, y, 0.0f, 19, 11);
		}
	map.assign(size_t(n) * n * 4, 0);
	for (int c = 0; c < 3; ++c) {
		std::vector<std::pair<float, int>> order(field[c].size());
		for (size_t k = 0; k < order.size(); ++k)
			order[k] = {field[c][k], int(k)};
		std::sort(order.begin(), order.end());
		for (size_t k = 0; k < order.size(); ++k)
			map[size_t(order[k].second) * 4 + c] = static_cast<unsigned char>(k * 256 / order.size());
	}
	return map;
}

const std::vector<unsigned char>& cloudNoise()
{
	static std::vector<unsigned char> noise;
	if (!noise.empty())
		return noise;
	// Nubis's base shape (Schneider 2015, 2017) in R: Perlin noise lifted onto Worley's (1 at the cells'
	// centres), so it billows in round lumps instead of Perlin's ridges, worn by an fbm of finer Worley,
	// then stretched over 0..1 (it lands in ~0.65..0.95). GBA that finer Worley at 2x, 4x and 8x, which
	// fs_clouds erodes the edges with at a finer scale still. 128^3 (16 m texels over fs_clouds' 2 km) is
	// ~3 s of work on one core, so the slices go to every core (~0.4 s).
	constexpr int n = kCloudNoiseSize;
	noise.resize(size_t(n) * n * n * 4);
	auto slices = [&](int from, int to) {
		cloudThreadPriority();
		for (int k = from; k < to; ++k)
			for (int j = 0; j < n; ++j)
				for (int i = 0; i < n; ++i) {
					const float x = (float(i) + 0.5f) / n, y = (float(j) + 0.5f) / n, z = (float(k) + 0.5f) / n;
					const float w8 = worley(x, y, z, 8, false, 13), w16 = worley(x, y, z, 16, false, 14), w32 = worley(x, y, z, 32, false, 15);
					const float cells = 0.5f * worley(x, y, z, 4, false, 12) + 0.3f * w8 + 0.2f * w16;
					const float p = (0.5f * perlin(x, y, z, 4, 16) + 0.25f * perlin(x, y, z, 8, 17) + 0.125f * perlin(x, y, z, 16, 18)) / 0.875f;
					const float perlinWorley = cells + std::clamp(2.5f * p - 0.75f, 0.0f, 1.0f) * (1.0f - cells);
					const float fbm = 0.625f * w8 + 0.25f * w16 + 0.125f * w32;
					const float shape = (perlinWorley + 1.0f - fbm) / (2.0f - fbm); // remap from fbm - 1..1 to 0..1
					const float c[4] = {(shape - 0.62f) / 0.35f, w8, w16, w32};
					unsigned char* out = &noise[((size_t(k) * n + j) * n + i) * 4];
					for (int ch = 0; ch < 4; ++ch)
						out[ch] = static_cast<unsigned char>(std::lround(std::clamp(c[ch], 0.0f, 1.0f) * 255.0f));
				}
	};
	const int threads = int(std::clamp(std::thread::hardware_concurrency(), 1u, 16u));
	std::vector<std::future<void>> work;
	for (int t = 0; t < threads; ++t)
		work.push_back(std::async(std::launch::async, slices, n * t / threads, n * (t + 1) / threads));
	for (std::future<void>& w : work)
		w.get();
	return noise;
}

namespace {
struct CloudHeader
{
	char magic[8] = {'O', 'F', 'F', 'C', 'L', 'O', 'U', 'D'};
	uint32_t version = kCloudVersion, weatherSize = kCloudWeatherSize, noiseSize = kCloudNoiseSize, pad = 0;
};
constexpr size_t kWeatherBytes = size_t(kCloudWeatherSize) * kCloudWeatherSize * 4;
constexpr size_t kNoiseBytes = size_t(kCloudNoiseSize) * kCloudNoiseSize * kCloudNoiseSize * 4;
} // namespace

bool cloudCacheRead(const char* path, std::vector<unsigned char>& weather, std::vector<unsigned char>& noise)
{
	FILE* f = std::fopen(path, "rb");
	if (!f)
		return false;
	const CloudHeader want;
	CloudHeader got;
	std::vector<unsigned char> w(kWeatherBytes), n(kNoiseBytes);
	const bool ok = std::fread(&got, sizeof(got), 1, f) == 1 && std::memcmp(&got, &want, sizeof(got)) == 0
		&& std::fread(w.data(), 1, w.size(), f) == w.size() && std::fread(n.data(), 1, n.size(), f) == n.size() && std::fgetc(f) == EOF;
	std::fclose(f);
	if (ok) {
		weather = std::move(w);
		noise = std::move(n);
	}
	return ok;
}

bool cloudCacheWrite(const char* path, const std::vector<unsigned char>& weather, const std::vector<unsigned char>& noise)
{
	if (weather.size() != kWeatherBytes || noise.size() != kNoiseBytes)
		return false;
	std::error_code ignored;
	std::filesystem::create_directories(std::filesystem::path(path).parent_path(), ignored);
	const std::string temp = std::string(path) + "." + std::to_string(getpid()); // two games starting at once don't share one
	FILE* f = std::fopen(temp.c_str(), "wb");
	if (!f)
		return false;
	const CloudHeader header;
	bool ok = std::fwrite(&header, sizeof(header), 1, f) == 1 && std::fwrite(weather.data(), 1, weather.size(), f) == weather.size()
		&& std::fwrite(noise.data(), 1, noise.size(), f) == noise.size();
	ok = std::fclose(f) == 0 && ok;
	std::error_code renamed;
	ok = ok && (std::filesystem::rename(temp, path, renamed), !renamed); // replaces, on Windows too
	if (!ok)
		std::remove(temp.c_str());
	return ok;
}

float cloudThickness(float x, float z, float coverage, bool volumetric)
{
	// Bilinear, wrapping, texel centres at half texels (the GPU's RGBA8 sampler, which reads byte / 255).
	const std::vector<unsigned char>& map = cloudWeather();
	constexpr int n = kCloudWeatherSize;
	const float u = x / kCloudWeatherSpan * n - 0.5f, v = z / kCloudWeatherSpan * n - 0.5f;
	const float fu = u - std::floor(u), fv = v - std::floor(v);
	const int i = (int(std::floor(u)) % n + n) % n, j = (int(std::floor(v)) % n + n) % n, i1 = (i + 1) % n, j1 = (j + 1) % n;
	auto at = [&](int a, int b) { return float(map[(size_t(b) * n + a) * 4 + volumetric]) / 255.0f; };
	const float w = (at(i, j) * (1 - fu) + at(i1, j) * fu) * (1 - fv) + (at(i, j1) * (1 - fu) + at(i1, j1) * fu) * fv;
	return std::clamp((w - 1.0f + coverage) / std::max(coverage, 0.01f), 0.0f, 1.0f);
}

float cloudShadow(float thickness)
{
	return 1.0f - 0.9f * smoothstep(0.0f, 0.35f, thickness);
}
