#pragma once

#include "sim.h"

#include <vector>

// Roads stage 5 (NOTES.md): the road driver. A route searched on worldRoads() by travel time, laid out as the lane to
// drive in (the kerb-side lane, on map.json driveOn's side), a point a metre, each with the speed to pass it at; then
// course.cpp's pure pursuit and cruise control along it, stopping at stop signs and at the end. The player's road
// autopilot drives with one (roadAutopilot); AI traffic will have one each.
struct RoadDriver
{
	struct Point
	{
		float x, z;
		float kmh; // the road's limit, eased for bends and braking for them (not for stops or the end: those are live)
	};
	std::vector<Point> path; // empty: no route
	std::vector<int> stops;  // path indices of the stop signs on the way, in order
	float destX = 0.0f, destZ = 0.0f; // where the player asked for (the route ends on the road nearest it)
	int index = 0;           // progress: the nearest path point
	int nextStop = 0;        // the first of stops[] not yet made
	float held = 0.0f;       // s stood at that stop
	float steer = 0.0f;
	float hold = 0.15f;      // the cruise control's held throttle (its integral)
	int stuckSteps = 0;
};
// Plans a route for a vehicle at (x, z) facing heading (degrees from +Z towards +X), on a road (within 6 m of its line),
// the way it faces along it, to the road nearest (toX, toZ). Null if planned, else why not (and the path is empty).
// No U-turns: a destination behind on a road with no way round can't be reached.
const char* roadDriverPlan(RoadDriver& d, float x, float z, float heading, float toX, float toZ);
// One physics step's pedals and wheel for the simulated vehicle (the auto box: it engages it). handBack gets why the
// driver gives the wheel back (arrived, low fuel, off the road, stuck, ...), else null.
DriverInput roadDriverStep(RoadDriver& d, const char*& handBack);
float roadDriverRemaining(const RoadDriver& d); // m left along the route
// Moves d's progress on to the route's point nearest (x, z), up to 40 m a call; how far (x, z) is from that point. The
// driver's own steps do it; the game does it while the player drives a route themselves (re-planned when they leave it).
float roadDriverTrack(RoadDriver& d, float x, float z);
RoadDriver& roadAutopilot(); // the player's
