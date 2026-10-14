#include "course.h"

#include <algorithm>
#include <cmath>

namespace
{
	struct Waypoint
	{
		float x, z;
		bool moguls; // legs starting here cross the mogul field
	};

	// Keeps ~25 m from the steep knoll at (-40, 70): its 42 degree flanks beat dirt grip.
	constexpr Waypoint kWaypoints[] = {
		{0, 0}, {20, -50}, {80, -70}, {125, -30}, {125, 40}, {95, 95},
		{40, 110}, {-10, 108}, {-45, 108}, {-78, 72}, {-100, 30}, {-100, 0, true},
		{-85, 0, true}, {-60, 0, true}, {-38, 0}, {-20, 0},
	};
	constexpr int kRunUp = 32;            // m before the line where a restart puts you: just clear of the moguls
	constexpr float kPi = 3.14159265f;
}

static CourseDriving s_driving;
static std::vector<CoursePoint> s_path;
static int s_index;          // progress: nearest path point ahead of the truck
static int s_driven;         // points advanced since the last line crossing
static double s_lapStart = -1.0;
static LapInfo s_laps;
static float s_steer;
static int s_stuckSteps;
static int s_searchWait;     // steps until the next whole-course search while off it

void courseInit(const CourseDriving& driving)
{
	s_driving = driving;
	s_path.clear();
	constexpr int n = sizeof(kWaypoints) / sizeof(kWaypoints[0]);
	for (int i = 0; i < n; ++i) {
		const Waypoint a = kWaypoints[i], b = kWaypoints[(i + 1) % n];
		const float len = std::hypot(b.x - a.x, b.z - a.z);
		for (float d = 0.0f; d < len; d += 1.0f) {
			const float t = d / len;
			s_path.push_back({a.x + (b.x - a.x) * t, a.z + (b.z - a.z) * t, a.moguls ? driving.mogulKmh : 200.0f});
		}
	}
	const int count = int(s_path.size());
	// Round the corners off, then limit speed by curvature and by braking distance to slower points.
	for (int pass = 0; pass < 8; ++pass) {
		std::vector<CoursePoint> smooth = s_path;
		for (int i = 0; i < count; ++i) {
			const CoursePoint& a = s_path[(i + count - 4) % count];
			const CoursePoint& c = s_path[(i + 4) % count];
			smooth[i].x = 0.5f * s_path[i].x + 0.25f * (a.x + c.x);
			smooth[i].z = 0.5f * s_path[i].z + 0.25f * (a.z + c.z);
		}
		s_path = smooth;
	}
	for (int i = 0; i < count; ++i) {
		const CoursePoint& a = s_path[(i + count - 6) % count];
		const CoursePoint& b = s_path[i];
		const CoursePoint& c = s_path[(i + 6) % count];
		const float turn = std::fabs(std::remainder(
			std::atan2(c.z - b.z, c.x - b.x) - std::atan2(b.z - a.z, b.x - a.x), 2.0f * kPi));
		if (turn > 1e-3f)
			s_path[i].kmh = std::min(s_path[i].kmh, std::sqrt(driving.cornerAccel * 6.0f / turn) * 3.6f);
	}
	for (int rep = 0; rep < 2; ++rep) {
		for (int i = count - 1; i >= 0; --i) {
			const float next = s_path[(i + 1) % count].kmh / 3.6f;
			s_path[i].kmh = std::min(s_path[i].kmh, std::sqrt(next * next + 2.0f * driving.brakeAccel) * 3.6f);
		}
	}
	s_index = s_driven = 0;
	s_lapStart = -1.0;
	s_laps = {};
}

void courseShutdown()
{
	s_path.clear();
	s_index = s_driven = 0;
	s_lapStart = -1.0;
	s_laps = {};
}

const std::vector<CoursePoint>& coursePath()
{
	return s_path;
}

static float distanceTo(int i, float x, float z)
{
	return std::hypot(s_path[i].x - x, s_path[i].z - z);
}

void courseUpdate(double simTime)
{
	float body[16];
	simBodyTransform(body);
	const float x = body[12], z = body[14];
	const int count = int(s_path.size());
	// Far off the course (or just started): find the nearest point from scratch, every 0.1 s
	// rather than every step while free-roaming.
	if (distanceTo(s_index, x, z) > 20.0f) {
		if (s_searchWait-- > 0)
			return;
		s_searchWait = 100;
		int best = 0;
		float bestDistance = distanceTo(0, x, z);
		for (int i = 1; i < count; ++i) {
			const float d = distanceTo(i, x, z);
			if (d < bestDistance)
				best = i, bestDistance = d;
		}
		s_index = best;
		return;
	}
	for (int k = 0; k < 40 && distanceTo((s_index + 1) % count, x, z) < distanceTo(s_index, x, z); ++k) {
		s_index = (s_index + 1) % count;
		++s_driven;
		if (s_index != 0)
			continue;
		// Crossed the line. A lap only counts if most of the course was driven since the last one.
		if (s_lapStart >= 0.0 && s_driven > count * 3 / 4) {
			s_laps.last = float(simTime - s_lapStart);
			s_laps.best = s_laps.best > 0.0f ? std::min(s_laps.best, s_laps.last) : s_laps.last;
			++s_laps.completed;
		}
		s_lapStart = simTime;
		s_driven = 0;
	}
	s_laps.current = s_lapStart >= 0.0 ? float(simTime - s_lapStart) : 0.0f;
}

void courseRestart()
{
	// Flying laps: start on the run-up, and the clock starts when you cross the line at speed.
	const int count = int(s_path.size());
	const CoursePoint& a = s_path[count - kRunUp];
	const CoursePoint& b = s_path[count - kRunUp + 1];
	simPlace(a.x, a.z, std::atan2(b.x - a.x, b.z - a.z) * 180.0f / kPi);
	s_index = count - kRunUp;
	s_driven = 0;
	s_lapStart = -1.0;
	s_laps.current = 0.0f;
	s_steer = 0.0f;
}

LapInfo courseLaps()
{
	return s_laps;
}

DriverInput courseAutopilot()
{
	float body[16];
	simBodyTransform(body);
	const float x = body[12], z = body[14];
	const float fx = body[8], fz = body[10];
	const SimStatus status = simStatus();
	const float v = std::fabs(status.speedKmh) / 3.6f;
	// It only works the pedals. Left in manual, at least get it out of neutral (simPlace leaves it
	// there) or it revs in N forever; the driver engages the auto box when switching it on.
	if (status.manual && status.gear <= 0)
		simShift(1 - status.gear);
	const int count = int(s_path.size());

	// Pure pursuit: aim at a point further ahead the faster we go, steer the arc that reaches it.
	const float lookahead = 6.0f + 0.6f * v;
	const CoursePoint& target = s_path[(s_index + int(lookahead)) % count];
	const float dx = target.x - x, dz = target.z - z;
	const float flat = std::max(std::hypot(fx, fz), 1e-3f);
	const float left = (fz * dx - fx * dz) / flat, ahead = (fx * dx + fz * dz) / flat;
	const float alpha = std::atan2(left, ahead);
	const float wheelAngle = std::atan(2.0f * simParams().wheelbase * std::sin(alpha) / lookahead);
	const float steer = std::clamp(-wheelAngle / (simParams().maxSteer * kPi / 180.0f), -1.0f, 1.0f);
	s_steer += std::clamp(steer - s_steer, -4.0f * kSimStep, 4.0f * kSimStep); // like a driver's hands

	DriverInput input;
	input.steer = s_steer;
	// Aim for the speed a little ahead, so braking starts on time rather than a beat late.
	const float error = s_path[(s_index + int(0.3f * v)) % count].kmh / 3.6f - v;
	input.forward = std::clamp(0.15f + 0.35f * error, 0.0f, 1.0f);
	if (error < -0.5f) {
		input.forward = 0.0f;
		input.brake = std::clamp(-0.4f * error, 0.0f, 1.0f);
	}

	// Rolled or stuck for 5 s: put it back on its wheels, facing the course.
	s_stuckSteps = v < 0.3f ? s_stuckSteps + 1 : 0;
	if (body[5] < 0.3f || s_stuckSteps > 5000) {
		s_stuckSteps = 0;
		++s_laps.rescues;
		s_steer = 0.0f;
		simPlace(x, z, std::atan2(dx, dz) * 180.0f / kPi);
		return {};
	}
	return input;
}
