#include "sky.h"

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
