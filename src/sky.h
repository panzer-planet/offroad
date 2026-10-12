#pragma once

// Where the sun and the moon are, from the clock and the map's latitude/longitude (PLAN.md, time of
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

// The sky model: the lighting state for these sun and moon positions (render.h Lighting), with
// exposure set to what the eye would adapt to (main eases towards it). Calibrated so the sun at
// 53 degrees gives the old fixed midday look exactly; fogDensity is left at its default.
struct Lighting;
void skyLighting(const SkyBodies& bodies, Lighting& out);
