#pragma once

#include "sim.h"

#include <vector>

// The test circuit: spawn flats, a fast southern loop, round the big hill, past the steep knoll
// and across the moguls. Closed loop, one point per metre, starting at the start/finish line.
struct CoursePoint
{
	float x, z;
	float kmh; // target speed: the leg's limit, eased for corners and braking
};

void courseInit(); // after simInit, it needs the terrain
const std::vector<CoursePoint>& coursePath();

// Lap timing, fed every physics step. Counts a lap when you cross the line having driven most of it.
struct LapInfo
{
	int completed;
	float current, last, best; // s; last/best are 0 until there is one
};
void courseUpdate(double simTime);
LapInfo courseLaps();
// Back to the start line, facing down the course; the current lap is abandoned, best lap kept.
void courseRestart();

// The autopilot: pure-pursuit steering and cruise control along the path. Call once per physics
// step while engaged; it also recovers the truck if it's stuck or rolled.
DriverInput courseAutopilot();
