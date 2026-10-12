#include "sky.h"
#include "render.h"

#include <algorithm>

#include <cmath>
#include <cstdio>
#include <ctime>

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

void skyLighting(const SkyBodies& b, Lighting& l)
{
	const float e = b.sunElevation;
	// Sun: the midday colour reddened by the air it crosses (Kasten-Young air mass, per-channel
	// extinction fitted so 53 degrees gives the old colour), gone as its disc sets.
	const float kTau[3] = {0.06f, 0.101f, 0.19f}, kBase[3] = {1.0f, 0.95f, 0.85f};
	const float h = std::max(e, 0.0f);
	const float air = 1.0f / (std::sin(h * float(kDeg)) + 0.50572f * std::pow(h + 6.07995f, -1.6364f));
	const float refAir = 1.0f / (0.848f + 0.50572f * std::pow(58.0f + 6.07995f, -1.6364f));
	const float up = smoothstep(-0.8f, 0.8f, e);
	float sunColor[3];
	for (int c = 0; c < 3; ++c)
		sunColor[c] = kBase[c] * std::exp(-kTau[c] * (air - refAir)) * up;

	// Sky: how bright (log10, relative to midday) and what colour, by the sun's elevation. Twilight
	// is compressed: civil dusk (-6) still shows the land dimly, astronomical night (-18) is gone.
	static constexpr float kLevel[][2] = {{-18.0f, -3.4f}, {-12.0f, -2.7f}, {-9.0f, -1.9f}, {-6.0f, -1.35f}, {-3.0f, -0.95f},
		{0.0f, -0.75f}, {3.0f, -0.55f}, {6.0f, -0.4f}, {10.0f, -0.3f}, {20.0f, -0.15f}, {58.0f, 0.0f}, {90.0f, 0.05f}};
	// elevation, zenith rgb, horizon rgb, glow rgb (x the sun's colour), glow power: blue day, warm
	// horizon and a broad glow round a low sun, violet-blue twilight.
	static constexpr float kColours[][11] = {
		{-12.0f, 0.10f, 0.15f, 0.40f, 0.16f, 0.18f, 0.32f, 0.0f, 0.0f, 0.0f, 8.0f},
		{-6.0f, 0.14f, 0.20f, 0.45f, 0.40f, 0.30f, 0.38f, 0.5f, 0.25f, 0.2f, 6.0f},
		{-2.0f, 0.20f, 0.30f, 0.55f, 0.70f, 0.48f, 0.42f, 1.2f, 0.7f, 0.4f, 5.0f},
		{2.0f, 0.24f, 0.38f, 0.66f, 0.80f, 0.66f, 0.56f, 1.4f, 1.0f, 0.6f, 6.0f},
		{10.0f, 0.28f, 0.46f, 0.76f, 0.66f, 0.72f, 0.78f, 0.8f, 0.7f, 0.5f, 16.0f},
		{58.0f, 0.30f, 0.50f, 0.80f, 0.604f, 0.722f, 0.831f, 0.35f, 0.315f, 0.245f, 64.0f}};
	float level, colours[10];
	lookup(kLevel, e, &level);
	level = std::pow(10.0f, level);
	lookup(kColours, e, colours);
	// The sky's own light (no moon) and the floor of a moonless night: airglow and stars.
	const float kNight[3] = {0.0011f, 0.0014f, 0.0024f};
	const float kAmbientSky[3] = {0.42f, 0.5f, 0.6f}, kAmbientGround[3] = {0.22f, 0.2f, 0.17f};
	const float daySky = luminance(colours + 3) / luminance(kColours[5] + 4); // horizon tint, normalised

	// Moon: lit fraction cubed (a half moon gives about a tenth of a full one), dimmed through the
	// air near the horizon, bluish (how moonlight looks to night-adapted eyes). Full and high it is
	// about a thirtieth of the midday sun: compressed from the real 1 / 400000 so hills and the track show.
	const float moonUp = smoothstep(-0.8f, 4.0f, b.moonElevation);
	const float moonStrength = 0.035f * b.moonPhase * b.moonPhase * b.moonPhase * moonUp
		* (0.55f + 0.45f * smoothstep(0.0f, 30.0f, b.moonElevation));
	const float kMoon[3] = {0.62f, 0.74f, 1.0f};

	for (int c = 0; c < 3; ++c) {
		l.skyZenith[c] = colours[c] * level + kNight[c] * 0.5f + kMoon[c] * moonStrength * 0.25f;
		l.skyHorizon[c] = colours[3 + c] * level + kNight[c] + kMoon[c] * moonStrength * 0.4f;
		l.ambientSky[c] = kAmbientSky[c] * level * (0.6f + 0.4f * colours[3 + c] / std::max(kColours[5][4 + c], 1e-3f) / std::max(daySky, 1e-3f))
			+ kNight[c] + kMoon[c] * moonStrength * 0.35f;
		l.fogColor[c] = l.clearColor[c] = l.skyHorizon[c];
	}
	// Ground bounce: sunlight on the ground plus a little sky, so it follows the light above.
	const float sunOnGround = luminance(sunColor) * std::max(b.sun[1], 0.0f) / (0.955f * 0.848f);
	for (int c = 0; c < 3; ++c)
		l.ambientGround[c] = kAmbientGround[c] * (0.6f * sunOnGround + 0.4f * level) + kNight[c] * 0.4f + kMoon[c] * moonStrength * 0.1f;

	// Key light: the sun while any of it is up, else the moon, which fades in as the dusk dims.
	const float moonKey = smoothstep(-2.0f, -6.0f, e);
	if (e > -2.0f || moonStrength <= 0.0f) {
		std::copy(b.sun, b.sun + 3, l.sunDir);
		for (int c = 0; c < 3; ++c) {
			l.sunColor[c] = sunColor[c];
			l.sunGlow[c] = colours[6 + c] * sunColor[c] / kBase[c];
		}
		l.glowPower = colours[9];
	} else {
		std::copy(b.moon, b.moon + 3, l.sunDir);
		for (int c = 0; c < 3; ++c) {
			l.sunColor[c] = kMoon[c] * moonStrength * moonKey;
			l.sunGlow[c] = kMoon[c] * moonStrength * moonKey * 0.5f;
		}
		l.glowPower = 48.0f;
	}
	std::copy(b.sun, b.sun + 3, l.sun);
	std::copy(b.moon, b.moon + 3, l.moonDir);
	l.sunDisc = 30.0f * up;
	l.moonDisc = 0.25f * moonUp;
	l.stars = 0.12f * smoothstep(-7.0f, -14.0f, e);

	// What the eye adapts to: the light falling on the ground, relative to midday, lifted part of the
	// way (power 0.8) and at most 3 stops at night, so night stays night.
	const float key = luminance(l.ambientSky) + luminance(l.sunColor) * std::max(l.sunDir[1] / std::sqrt(l.sunDir[0] * l.sunDir[0]
		+ l.sunDir[1] * l.sunDir[1] + l.sunDir[2] * l.sunDir[2]), 0.0f);
	const float midday = luminance(kAmbientSky) + 0.955f * 0.848f;
	l.exposure = std::clamp(std::pow(midday / std::max(key, 1e-6f), 0.8f), 0.8f, 8.0f);
}
