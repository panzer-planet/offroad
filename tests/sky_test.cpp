// Headless sun and moon checks against values worked out independently: noon elevation is
// 90 - |lat - declination| at the solstices, sunrise from the sunrise equation, the moon's phase at
// the 2026 eclipses (a total lunar eclipse is a full moon, a total solar eclipse a new one).
#include "../src/render.h"
#include "../src/sky.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <cstdio>
#include <filesystem>
#include <vector>
#include <ctime>
#ifdef _WIN32
#define timegm _mkgmtime
#define gmtime_r(t, tm) gmtime_s(tm, t)
#define localtime_r(t, tm) localtime_s(tm, t)
#endif
#include <initializer_list>

static int s_failures = 0;

static void check(bool ok, const char* what, float value)
{
	std::printf("%s %-55s %.3f\n", ok ? "PASS" : "FAIL", what, value);
	s_failures += ok ? 0 : 1;
}

// fs_tonemap's curve, the same maths: AgX's sigmoid on the brightest channel, hue kept, run towards white
// as it compresses, 2.2-encoded for the screen.
static void tonemap(const float in[3], float out[3])
{
	const float peak = std::max({in[0], in[1], in[2]});
	const float t = (std::clamp(std::log2(std::max(peak, 1e-10f)), -12.47393f, 4.026069f) + 12.47393f) / 16.5f;
	const float t2 = t * t, t4 = t2 * t2;
	const float curve = std::max(15.5f * t4 * t2 - 40.14f * t4 * t + 31.96f * t4 - 6.868f * t2 * t + 0.4298f * t2 + 0.1191f * t - 0.00232f, 0.0f);
	const float shown = std::pow(curve, 2.2f);
	const float white = 1.0f - 1.0f / (0.15f * std::max(peak - shown, 0.0f) + 1.0f);
	for (int c = 0; c < 3; ++c)
		out[c] = std::pow(in[c] * shown / std::max(peak, 1e-10f) * (1.0f - white) + shown * white, 1.0f / 2.2f);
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
		const double t = skyTime("2026-06-21 12:00", -1, 2.0);
		check(t == utc(2026, 6, 21, 10, 0), "OFFROAD_TIME read as UTC+2 at Sani (h off)", float((t - utc(2026, 6, 21, 10, 0)) / 3600.0));
		const double fixed = skyTime(nullptr, 7, 2.0);
		std::time_t local = std::time_t(fixed + 7200.0);
		std::tm tm{};
		gmtime_r(&local, &tm);
		check(tm.tm_hour == 7 && tm.tm_min == 0, "fixed hour 07:00 local", float(tm.tm_hour));
	}
	// The atmosphere: the air reddens and dims a low sun; the sky model keeps the old midday sun and
	// exposure, lights faces from the sky more than from the ground, and goes dark at night.
	{
		auto lum = [](const float* c) { return 0.2126f * c[0] + 0.7152f * c[1] + 0.0722f * c[2]; };
		const float zenith[3] = {0.0f, 1.0f, 0.0f}, horizon[3] = {1.0f, 0.02f, 0.0f};
		float tz[3], th[3];
		skyTransmittance(0.0f, zenith, tz);
		skyTransmittance(0.0f, horizon, th);
		check(tz[0] > th[0] && tz[2] > th[2] && tz[2] > 0.7f, "transmittance: zenith (blue) > 1 degree up", tz[2]);
		check(th[2] / th[0] < 0.5f * tz[2] / tz[0], "transmittance: low sun reddened (blue / red at 1 degree)", th[2] / th[0]);

		SkyBodies b{};
		const float day[3] = {0.424f, 0.848f, 0.318f}; // the old fixed sun, normalised
		std::copy(day, day + 3, b.sun);
		b.sunElevation = 58.0f;
		b.moon[1] = -1.0f;
		b.moonElevation = -90.0f;
		Lighting l;
		skyLighting(b, 0.0f, l);
		const float oldSun[3] = {1.0f, 0.95f, 0.85f};
		float worst = 0.0f;
		for (int c = 0; c < 3; ++c)
			worst = std::max(worst, std::abs(l.sunColor[c] - oldSun[c]));
		const float ground = (lum(l.sunColor) * day[1] + 0.2126f * (l.ambient[0][0] + l.ambient[0][2]) + 0.7152f * (l.ambient[1][0]
			+ l.ambient[1][2]) + 0.0722f * (l.ambient[2][0] + l.ambient[2][2])) * l.exposure;
		// 1.1x the old 1.3: the linear screen's curve (fs_tonemap) shows the same ground about as bright.
		check(worst < 0.02f && std::abs(ground - 1.43f) < 0.01f, "midday sun = the old colour, sunlit ground as bright (worst off)", worst);
		auto ambient = [&](float x, float y, float z) {
			float out[3];
			for (int c = 0; c < 3; ++c)
				out[c] = l.ambient[c][0] + l.ambient[c][1] * x + l.ambient[c][2] * y + l.ambient[c][3] * z;
			return lum(out);
		};
		const float up = ambient(0, 1, 0), side = ambient(-day[2], 0, day[0]), down = ambient(0, -1, 0);
		std::printf("     ambient up %.3f side %.3f down %.3f; rgb up %.3f %.3f %.3f\n", up, side, down, l.ambient[0][0] + l.ambient[0][2],
			l.ambient[1][0] + l.ambient[1][2], l.ambient[2][0] + l.ambient[2][2]);
		check(up > side && side > down && down > 0.0f, "noon ambient: up > side > down > 0 (up / down)", up / down);
		check(l.ambient[2][0] + l.ambient[2][2] > l.ambient[0][0] + l.ambient[0][2], "noon ambient from above is blue (b > r)", 0.0f);
		float sky[3], low[3];
		skyRadiance(0.0f, zenith, b.sun, sky);
		const float zenithLum = lum(sky) * l.skyGain[1];
		check(sky[2] > sky[1] && sky[1] > sky[0] && zenithLum > 0.03f && zenithLum < 0.3f, "noon zenith blue, 0.03-0.3 (luminance)", zenithLum);
		float altSky[3];
		skyRadiance(2900.0f, zenith, b.sun, altSky);
		check(lum(altSky) < lum(sky), "zenith darker from Sani Top's 2900 m (vs sea level)", lum(altSky) / lum(sky));

		// Sunset, looking towards the sun along the horizon: warm, and still bright enough to see by.
		const float setting[3] = {0.0f, std::sin(1.0f * 3.14159265f / 180.0f), std::cos(1.0f * 3.14159265f / 180.0f)};
		std::copy(setting, setting + 3, b.sun);
		b.sunElevation = 1.0f;
		skyLighting(b, 0.0f, l);
		const float towards[3] = {0.0f, 0.03f, 1.0f};
		skyRadiance(0.0f, towards, b.sun, low);
		check(low[0] > low[2], "sunset horizon towards the sun is warm (r / b)", low[0] / low[2]);
		check(l.sunColor[0] > 2.0f * l.sunColor[2], "setting sun is red (r / b)", l.sunColor[0] / l.sunColor[2]);
		check(l.exposure > 4.0f && l.exposure <= 48.0f, "sunset exposure: up to 5.6 stops in the twilight", l.exposure);

		b.sunElevation = -30.0f;
		b.sun[1] = -0.5f;
		skyLighting(b, 0.0f, l);
		check(l.ambient[1][0] + l.ambient[1][2] < 0.003f && l.sunColor[1] == 0.0f, "moonless night: near-black ambient, no key light",
			l.ambient[1][0] + l.ambient[1][2]);
		check(l.exposure <= 20.0f, "night exposure: 2.5x the old 3 stops' lift, the headlights' share", l.exposure);
	}
	// The tonemap: black stays black, grey rises steadily, mid grey lands mid screen, nothing clips white
	// below ~4 (2.5 stops over the sunlit ground); blue sky stays blue, and a sunset's glare runs towards
	// white (its blue rises) rather than clipping flat orange.
	{
		float prev = -1.0f, out[3];
		bool rising = true;
		for (float x = 1e-3f; x < 100.0f; x *= 1.1f) { // the log encoding's range: 12.5 stops under mid grey to 4 over
			const float grey[3] = {x, x, x};
			tonemap(grey, out);
			rising = rising && (x < 16.0f ? out[0] > prev : out[0] > prev - 1e-6f && out[0] <= 1.0f);
			prev = out[0];
		}
		const float black[3] = {0.0f, 0.0f, 0.0f}, mid[3] = {0.18f, 0.18f, 0.18f}, bright[3] = {4.0f, 4.0f, 4.0f};
		tonemap(black, out);
		check(out[0] == 0.0f && rising, "tonemap: 0 -> 0, grey rising 1e-3 to 16, then flat to 100", out[0]);
		tonemap(mid, out);
		check(out[0] > 0.45f && out[0] < 0.55f, "tonemap: mid grey 0.18 mid screen", out[0]);
		tonemap(bright, out);
		check(out[0] < 0.97f, "tonemap: 4 not yet white", out[0]);
		const float sky[3] = {0.25f, 0.4f, 0.58f}, sunset[3] = {3.0f, 1.5f, 0.5f};
		tonemap(sky, out);
		check(out[2] > out[1] && out[1] > out[0] && out[2] - out[0] > 0.15f, "tonemap: noon sky stays blue (b - r)", out[2] - out[0]);
		tonemap(sunset, out);
		check(out[0] > out[1] && out[1] > out[2] && out[0] < 0.97f && out[2] > 0.5f, "tonemap: sunset glare warm, towards white (b)", out[2]);
	}
	// Clouds (lighting.sh's copy of the weather map's maths): none at coverage 0, so the sky (which takes
	// the clouds' light and transmittance from it) and the ground are as without; at 0.35 about that share
	// of the sky covered, and the ground under the thick of a cell mostly in shade; the same for the
	// volumetric clouds' cells.
	for (const bool volumetric : {false, true}) {
		float most = 0.0f, thickest = 0.0f;
		int covered = 0, samples = 0;
		for (float z = 0.0f; z < kCloudWeatherSpan; z += 97.0f)
			for (float x = 0.0f; x < kCloudWeatherSpan; x += 97.0f, ++samples) {
				most = std::max(most, cloudThickness(x, z, 0.0f, volumetric));
				const float w = cloudThickness(x, z, 0.35f, volumetric);
				covered += w > 0.0f;
				thickest = std::max(thickest, w);
			}
		check(most == 0.0f && cloudShadow(most) == 1.0f, "clouds: coverage 0 leaves sky and sun as they were", most);
		const float share = float(covered) / float(samples);
		check(std::abs(share - 0.35f) < 0.05f, "clouds: coverage 0.35 covers ~35 % of the sky (share)", share);
		check(cloudShadow(thickest) < 0.2f && cloudShadow(0.0f) == 1.0f, "clouds: their shadow darkens the ground under them", cloudShadow(thickest));
	}
	// The clouds' cache: the maps back byte for byte; a file from another version of the generator, or cut
	// short by a crash, isn't read (and leaves what it was reading into alone).
	{
		const char* path = "sky_test_clouds.bin";
		std::vector<unsigned char> weather, noise;
		const bool wrote = cloudCacheWrite(path, cloudWeather(), cloudNoise());
		check(wrote && cloudCacheRead(path, weather, noise) && weather == cloudWeather() && noise == cloudNoise(),
			"clouds: cache round trip gives the same maps", float(weather.size() + noise.size()));
		std::vector<char> bytes;
		if (FILE* f = std::fopen(path, "rb")) {
			bytes.resize(size_t(std::filesystem::file_size(path)));
			bytes.resize(std::fread(bytes.data(), 1, bytes.size(), f));
			std::fclose(f);
		}
		auto rewrite = [&](size_t size, bool stale) {
			std::vector<char> b(bytes.begin(), bytes.begin() + std::min(size, bytes.size()));
			if (stale)
				b[8] ^= 1; // the version, after the magic
			FILE* f = std::fopen(path, "wb");
			std::fwrite(b.data(), 1, b.size(), f);
			std::fclose(f);
			std::vector<unsigned char> w{1}, n{2};
			return !cloudCacheRead(path, w, n) && w.size() == 1 && n.size() == 1;
		};
		check(rewrite(bytes.size(), true), "clouds: a stale cache (another version) is rejected", 0.0f);
		check(rewrite(bytes.size() - 1, false) && rewrite(20, false) && rewrite(0, false), "clouds: a truncated cache is rejected", 0.0f);
		std::remove(path);
		check(!cloudCacheRead(path, weather, noise), "clouds: no cache, nothing read", 0.0f);
	}
	std::printf("%d failure(s)\n", s_failures);
	return s_failures ? 1 : 0;
}
