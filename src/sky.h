#pragma once

#include <vector>

// Where the sun and the moon are, from the clock and the map's latitude/longitude (NOTES.md, time of
// day). Pure maths, no rendering, so it can be checked headless.
struct SkyBodies
{
	float sun[3], moon[3];           // unit vectors towards them, world space (+X west, +Y up, +Z north)
	float sunElevation, moonElevation; // degrees above the horizon, refraction included
	float moonPhase;                 // fraction of the disc lit, 0 new .. 1 full
};
SkyBodies skyBodies(double unixSeconds, double latDeg, double lonDeg);

// The moment to light the scene at, in Unix seconds. override: "YYYY-MM-DD HH:MM" (OFFROAD_TIME) in
// the map's local time, frozen; else fixedHour (0-23) today, frozen; else (fixedHour < 0) the clock.
// The map's local time is its time zone's standard time, UTC + round(lon / 15) hours.
double skyTime(const char* override, int fixedHour, double lonDeg);

// The atmosphere (NOTES.md graphics 1; Hillaire 2020, "A Scalable and Production Ready Sky and Atmosphere
// Rendering Technique"): Earth's air with haze x its aerosols (1 = a clear day; map.json "haze"). The two
// lookup tables that depend only on the air, transmittance to the top of it and multiple scattering, are
// built here (RGBA floats, row by row) and uploaded by the renderer, which renders the sky view and the
// aerial perspective from them every frame (atmosphere.sh, the same maths). Rebuilt when haze changes (~0.1 s).
constexpr int kTransmittanceW = 256, kTransmittanceH = 64, kMultiScatterSize = 32;
struct Atmosphere
{
	float haze = 0.0f;
	std::vector<float> transmittance, multiScatter;
};
const Atmosphere& skyAtmosphere(float haze);
// Light along a view ray from altitude (m), per unit of the sun's light outside the air (no sun disc):
// the sky's radiance, and the share of the sun's light that gets through to there (Rgb in out[3]).
void skyRadiance(float altitude, const float dir[3], const float sun[3], float out[3]);
void skyTransmittance(float altitude, const float dir[3], float out[3]);

// The sky model: the lighting state for these sun and moon positions seen from altitude (m above sea
// level), from the atmosphere above (render.h Lighting), with exposure set to what the eye would adapt
// to (main eases towards it). The sun's colour outside the air is calibrated so it gives the old fixed
// midday colour at 58 degrees from sea level; twilight is lifted to the old model's brightness, so dusk
// stays playable within the eye adaptation's range.
struct Lighting;
void skyLighting(const SkyBodies& bodies, float altitude, Lighting& out);

// Clouds (NOTES.md graphics 3): a weather map of where the cumulus cells are, tiling every kCloudWeatherSpan
// m, its values spread evenly over 0..1 so coverage c covers that share of the sky (cloudThickness; R the
// flat layer's cells, G the volumetric clouds', B how tall those grow), and a tiling 3D noise the
// volumetric clouds build and erode their cells with (RGBA: Perlin-Worley, then Worley at 2x, 4x and 8x).
// Read from the cache at start, or generated off the main thread the first time (~0.6 s, longer on a busy
// machine) and cached; uploaded by the renderer; lighting.sh reads the same maps.
constexpr int kCloudWeatherSize = 512, kCloudNoiseSize = 128;
constexpr float kCloudWeatherSpan = 32768.0f; // m
const std::vector<unsigned char>& cloudWeather(); // RGBA8, row by row
const std::vector<unsigned char>& cloudNoise();   // RGBA8, slice by slice
// The two maps in a file (.cache/clouds.bin): false, and nothing read, if it's missing, short or from another
// version of the generator; written beside it and renamed over it, so a crash never leaves half a file.
bool cloudCacheRead(const char* path, std::vector<unsigned char>& weather, std::vector<unsigned char>& noise);
bool cloudCacheWrite(const char* path, const std::vector<unsigned char>& weather, const std::vector<unsigned char>& noise);
// Generating the maps takes every core beside the title (or its splash): this, first thing on each thread
// doing it, puts it below the game's own (macOS's utility QoS), or with the machine busy the main thread
// went unscheduled for 47-89 ms frames.
void cloudThreadPriority();
// The cloud layer's thickness (0 clear .. 1 a tall cell) at weather map position (x, z) m for a coverage
// (0..1), the flat layer's or the volumetric clouds', and the share of the sun's light its shadow lets
// through: lighting.sh cloudThickness, cloudShadow.
float cloudThickness(float x, float z, float coverage, bool volumetric = false);
float cloudShadow(float thickness);
