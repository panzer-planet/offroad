// Headless sun and moon checks against values worked out independently: noon elevation is
// 90 - |lat - declination| at the solstices, sunrise from the sunrise equation, the moon's phase at
// the 2026 eclipses (a total lunar eclipse is a full moon, a total solar eclipse a new one).
#include "../src/render.h"
#include "../src/sky.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <cstdio>
#include <ctime>
#include <initializer_list>

static int s_failures = 0;

static void check(bool ok, const char* what, float value)
{
	std::printf("%s %-55s %.3f\n", ok ? "PASS" : "FAIL", what, value);
	s_failures += ok ? 0 : 1;
}

static double utc(int year, int month, int day, int hour, int minute)
{
	std::tm tm{};
	tm.tm_year = year - 1900;
	tm.tm_mon = month - 1;
	tm.tm_mday = day;
	tm.tm_hour = hour;
	tm.tm_min = minute;
	return double(timegm(&tm));
}

int main()
{
	const double lat = -29.5856, lon = 29.2871; // Sani Top (assets/maps/sani/map.json)
	// The day's highest sun and when, sampled a minute apart.
	for (int month : {6, 12}) {
		float best = -90.0f;
		double when = 0.0;
		for (int minute = 0; minute < 24 * 60; ++minute) {
			const double t = utc(2026, month, 21, 0, 0) + 60.0 * minute;
			const SkyBodies b = skyBodies(t, lat, lon);
			if (b.sunElevation > best) {
				best = b.sunElevation;
				when = t;
			}
		}
		// Declination +-23.44 at the solstices; solar noon = 12:00 UTC - 4 min/degree east - equation of time.
		const float expected = month == 6 ? 90.0f - float(-lat + 23.44) : 90.0f - float(-lat - 23.44);
		check(std::abs(best - expected) < 0.2f, month == 6 ? "June solstice noon elevation (deg)" : "December solstice noon elevation (deg)", best);
		const double noon = utc(2026, month, 21, 12, 0) - 4.0 * 60.0 * lon + (month == 6 ? 1.7 : -1.9) * 60.0;
		check(std::abs(when - noon) < 180.0, "solar noon within 3 min (min off)", float((when - noon) / 60.0));
		const SkyBodies b = skyBodies(when, lat, lon);
		check(b.sun[2] > 0.0f && std::abs(b.sun[0]) < 0.01f, "noon sun due north (x ~ 0, z > 0)", b.sun[0]);
	}
	// June solstice sunrise at Sani: the upper limb (apparent centre -0.27 degree) at 06:57 SAST.
	{
		double rise = 0.0;
		for (int s = 0; s < 6 * 3600; s += 10) {
			const double t = utc(2026, 6, 21, 2, 0) + s;
			if (skyBodies(t, lat, lon).sunElevation > -0.267f) {
				rise = t;
				break;
			}
		}
		const double expected = utc(2026, 6, 21, 4, 57);
		check(std::abs(rise - expected) < 180.0, "June sunrise 04:57 UTC within 3 min (min off)", float((rise - expected) / 60.0));
		check(skyBodies(rise + 3600.0, lat, lon).sun[0] < 0.0f, "morning sun in the east (x < 0)", 0.0f);
	}
	// Moon: full at the 3 March 2026 total lunar eclipse, new at the 12 August 2026 total solar one.
	{
		const SkyBodies full = skyBodies(utc(2026, 3, 3, 11, 33), lat, lon);
		check(full.moonPhase > 0.99f, "moon full at the lunar eclipse (lit fraction)", full.moonPhase);
		const float opposite = full.sun[0] * full.moon[0] + full.sun[1] * full.moon[1] + full.sun[2] * full.moon[2];
		check(opposite < -0.999f, "moon opposite the sun then (cos angle)", opposite);
		const SkyBodies newMoon = skyBodies(utc(2026, 8, 12, 17, 46), lat, lon);
		check(newMoon.moonPhase < 0.01f, "moon new at the solar eclipse (lit fraction)", newMoon.moonPhase);
		const float together = newMoon.sun[0] * newMoon.moon[0] + newMoon.sun[1] * newMoon.moon[1] + newMoon.sun[2] * newMoon.moon[2];
		check(together > std::cos(1.5f * 3.14159265f / 180.0f), "moon in front of the sun then (cos angle)", together);
		const SkyBodies quarter = skyBodies(utc(2026, 3, 11, 9, 38), lat, lon); // last quarter
		check(std::abs(quarter.moonPhase - 0.5f) < 0.1f, "half lit at last quarter (lit fraction)", quarter.moonPhase);
	}
	// OFFROAD_TIME is the map's local (standard) time: SAST, UTC+2, at Sani.
	{
		const double t = skyTime("2026-06-21 12:00", -1, lon);
		check(t == utc(2026, 6, 21, 10, 0), "OFFROAD_TIME read as UTC+2 at Sani (h off)", float((t - utc(2026, 6, 21, 10, 0)) / 3600.0));
		const double fixed = skyTime(nullptr, 7, lon);
		std::time_t local = std::time_t(fixed + 7200.0);
		std::tm tm{};
		gmtime_r(&local, &tm);
		check(tm.tm_hour == 7 && tm.tm_min == 0, "fixed hour 07:00 local", float(tm.tm_hour));
	}
	// The sky model at the old fixed sun (58 degrees up) keeps the old midday look; night is dark.
	{
		SkyBodies b{};
		const float day[3] = {0.424f, 0.848f, 0.318f}; // the old fixed sun, normalised
		std::copy(day, day + 3, b.sun);
		b.sunElevation = 58.0f;
		b.moon[1] = -1.0f;
		b.moonElevation = -90.0f;
		Lighting l;
		skyLighting(b, l);
		const Lighting old;
		float worst = 0.0f;
		for (int c = 0; c < 3; ++c)
			for (const auto& [a, o] : {std::pair{l.sunColor, old.sunColor}, {l.sunGlow, old.sunGlow}, {l.skyZenith, old.skyZenith},
					 {l.skyHorizon, old.skyHorizon}, {l.ambientSky, old.ambientSky}, {l.ambientGround, old.ambientGround}})
				worst = std::max(worst, std::abs(a[c] - o[c]));
		check(worst < 0.01f && std::abs(l.exposure - 1.0f) < 0.01f, "midday sky = the old fixed look (worst channel off)", worst);
		b.sunElevation = -30.0f;
		b.sun[1] = -0.5f;
		skyLighting(b, l);
		check(l.ambientSky[1] < 0.003f && l.sunColor[1] == 0.0f, "moonless night: near-black ambient, no key light", l.ambientSky[1]);
		check(l.exposure <= 8.0f, "night exposure lifts at most 3 stops", l.exposure);
	}
	std::printf("%d failure(s)\n", s_failures);
	return s_failures ? 1 : 0;
}
