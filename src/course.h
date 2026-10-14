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

// How hard the autopilot drives. Speeds along the path come from these: corners at cornerAccel,
// braking for them at brakeAccel, and the mogul field at mogulKmh. Defaults are brisk but tidy:
// 53.4 s laps, worst lean 26 deg. 7 / 7 / 25 laps in 51 s but leans 46 deg somewhere.
struct CourseDriving
{
	float cornerAccel = 6.0f; // m/s^2
	float brakeAccel = 6.0f;  // m/s^2
	float mogulKmh = 20.0f;
};
void courseInit(const CourseDriving& driving = {}); // after simInit, it needs the terrain
// Forgets the course before another map: the dashboard's lap strip and the bare track in the grass go by its path.
void courseShutdown();
const std::vector<CoursePoint>& coursePath();

// Lap timing, fed every physics step. Flying laps: the clock starts the first time you cross the line,
// and a lap counts when you cross it again having driven most of the course.
struct LapInfo
{
	int completed;
	float current, last, best; // s; last/best are 0 until there is one
	int rescues;               // times the autopilot had to right or unstick the truck
};
void courseUpdate(double simTime);
LapInfo courseLaps();
// Back to the run-up just before the start line, facing down the course; the current lap is
// abandoned, best lap kept.
void courseRestart();

// The autopilot: pure-pursuit steering and cruise control along the path. Call once per physics
// step while engaged; it also recovers the truck if it's stuck or rolled.
DriverInput courseAutopilot();
