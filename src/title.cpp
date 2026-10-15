#include "title.h"

#include "sky.h"
#include "world.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

namespace
{
	constexpr float kPi = 3.14159265f;
	constexpr float kCruiseKmh = 55.0f;
	constexpr float kSegmentSeconds = 50.0f;
	constexpr float kHoldSeconds = 0.8f, kFadeIn = 0.8f, kFadeOut = 0.6f; // black between segments: the truck settles

	// Chapman's Peak Drive's centreline every metre, x z, the stretch the vehicles drive; this segment's lane on it.
	struct PathPoint
	{
		float x, z, dx, dz; // the lane's centre and the direction of travel
		float kmh;          // the driver's target: cruise, slowed for the bends
	};
	std::vector<float> s_line;
	std::vector<PathPoint> s_path;
	int s_index;          // the path point the vehicle is nearest
	float s_offLine;      // m from it
	float s_steer;        // the driver's hands
	std::mt19937 s_rng;

	enum Phase { kHold, kIn, kRun, kOut } s_phase;
	float s_phaseTime, s_segmentTime, s_slowTime;

	// The vehicle as the camera sees it: x and z as they are, its height and heading smoothed, so a bump in the
	// road doesn't shake the shots tied to it.
	struct Frame
	{
		float p[3], fx, fz;
	};
	Frame s_car;
	float s_speed;

	// The director's shots. Fixed ones (roadside, long lens, wide) keep their eye and pan; the rest ride with the car.
	enum Kind { kRoadside, kOrbit, kLongLens, kWheel, kWide, kChase, kKinds };
	struct Shot
	{
		int kind = -1;
		float eye[3];     // fixed shots
		float a, b, c, d; // per kind, see pose()
		float fov, length;
	};
	Shot s_shot, s_prev;
	float s_shotTime, s_prevTime, s_blend, s_blendLength, s_bad;

	float rnd(float a, float b)
	{
		return std::uniform_real_distribution<float>(a, b)(s_rng);
	}

	std::vector<float> reversed(const std::vector<float>& xz)
	{
		std::vector<float> out;
		for (size_t i = xz.size(); i >= 2; i -= 2) {
			out.push_back(xz[i - 2]);
			out.push_back(xz[i - 1]);
		}
		return out;
	}

	// The vehicle t s from now, carried on along its lane at its speed (at least 12 m/s: from a standstill too).
	Frame predict(float t)
	{
		if (t <= 0.0f)
			return s_car;
		const PathPoint& q = s_path[size_t(std::min(s_index + int(std::max(s_speed, 12.0f) * t), int(s_path.size()) - 1))];
		const float ride = s_car.p[1] - worldTopHeight(s_car.p[0], s_car.p[2]);
		return {{q.x, worldTopHeight(q.x, q.z) + ride, q.z}, q.dx, q.dz};
	}

	// Nothing between the eye and the car: the eye above the ground and the sea, the line of sight above the ground
	// (to 2 m short of the car, whose own wheels sit on it). ponytail: the ground only; the roadside cameras stand in
	// the 3 m kept clear of scenery and the far ones look over fynbos, trees could still block a long shot.
	bool clearView(const float eye[3], const float car[3])
	{
		if (eye[1] < worldHeight(eye[0], eye[2]) + 0.35f || (worldMap().sea && eye[1] < worldMap().seaLevel + 1.0f))
			return false;
		const float d[3] = {car[0] - eye[0], car[1] - eye[1], car[2] - eye[2]};
		const float length = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
		const int steps = std::clamp(int(length / 3.0f), 2, 40);
		for (int i = 1; i < steps; ++i) {
			const float t = float(i) / float(steps) * std::max(1.0f - 2.0f / length, 0.0f);
			if (eye[1] + t * d[1] < worldHeight(eye[0] + t * d[0], eye[2] + t * d[2]) + 0.3f)
				return false;
		}
		return true;
	}

	// Where shot s looks from and at t s into it, with the car at f.
	void pose(const Shot& s, const Frame& f, float t, float eye[3], float at[3], float& fov)
	{
		const float rx = -f.fz, rz = f.fx; // the car's right
		const float ground = worldHeight(f.p[0], f.p[2]);
		fov = s.fov;
		at[0] = f.p[0];
		at[1] = f.p[1] + 0.3f;
		at[2] = f.p[2];
		switch (s.kind) {
		case kOrbit: { // a drone circling: a angle, b rad/s, c radius, d height; looking over the car to the horizon
			const float angle = s.a + s.b * t;
			at[1] = f.p[1] + 0.3f * s.d;
			eye[0] = f.p[0] + s.c * std::cos(angle);
			eye[1] = f.p[1] + s.d;
			eye[2] = f.p[2] + s.c * std::sin(angle);
			break;
		}
		case kWheel: // low, ahead of the front wheel and out to the side, looking back along the flank: a side (+1 right), b ahead
			eye[0] = f.p[0] + 2.7f * s.a * rx + s.b * f.fx;
			eye[1] = ground + 0.5f;
			eye[2] = f.p[2] + 2.7f * s.a * rz + s.b * f.fz;
			at[0] = f.p[0] + 0.3f * s.a * rx - 0.8f * f.fx;
			at[1] = ground + 0.8f;
			at[2] = f.p[2] + 0.3f * s.a * rz - 0.8f * f.fz;
			break;
		case kChase: // a behind, b up, c to the side
			eye[0] = f.p[0] - s.a * f.fx + s.c * rx;
			eye[1] = std::max(f.p[1] + s.b, ground + 1.0f);
			eye[2] = f.p[2] - s.a * f.fz + s.c * rz;
			at[0] = f.p[0] + 5.0f * f.fx;
			at[1] = f.p[1] + 0.6f;
			at[2] = f.p[2] + 5.0f * f.fz;
			break;
		default: // fixed: roadside, long lens, wide
			std::copy(s.eye, s.eye + 3, eye);
			break;
		}
	}

	// A shot of this kind with its own random framing.
	Shot make(int kind)
	{
		Shot s;
		s.kind = kind;
		s.length = rnd(6.0f, 9.5f);
		switch (kind) {
		case kRoadside: { // a camera on the verge a few seconds up the road, the car coming past it
			const PathPoint& q = s_path[size_t(std::min(s_index + int(std::max(s_speed, 12.0f) * rnd(3.0f, 4.5f)) + 10, int(s_path.size()) - 1))];
			// The lane is 1.75 m left of the line and the road 4.5 m either side of it: just off the kerb, or across.
			// The side that looks out to sea past the car, if either does.
			float side = rnd(0.0f, 1.0f) < 0.5f ? -3.8f : 7.3f; // + right of the lane
			const float beyond = side < 0.0f ? 250.0f : -250.0f;
			if (worldMap().sea && worldHeight(q.x - beyond * q.dz, q.z + beyond * q.dx) >= worldMap().seaLevel)
				side = side < 0.0f ? 7.3f : -3.8f;
			s.eye[0] = q.x - side * q.dz;
			s.eye[2] = q.z + side * q.dx;
			s.eye[1] = worldHeight(s.eye[0], s.eye[2]) + rnd(0.6f, 1.4f);
			s.fov = rnd(30.0f, 38.0f);
			s.length = rnd(6.0f, 8.0f);
			break;
		}
		case kOrbit:
			s.a = rnd(0.0f, 2.0f * kPi);
			s.b = (rnd(0.0f, 1.0f) < 0.5f ? -1.0f : 1.0f) * rnd(0.10f, 0.17f);
			s.c = rnd(14.0f, 24.0f);
			s.d = rnd(3.5f, 8.0f);
			s.fov = 45.0f;
			break;
		case kLongLens:
		case kWide: { // far off, across the bay or from below the cliff, framing where the car will be mid-shot
			// The long lens out over the sea, looking up at the road on the cliffs; the wide shot up on the land with
			// the sea beyond the car. A dozen bearings tried for that, else the last.
			const Frame mid = predict(0.5f * s.length);
			const float far = kind == kWide ? rnd(150.0f, 300.0f) : rnd(160.0f, 320.0f);
			for (int k = 0; k < 12; ++k) {
				const float angle = rnd(0.0f, 2.0f * kPi), c = std::cos(angle), sn = std::sin(angle);
				s.eye[0] = mid.p[0] + far * c;
				s.eye[2] = mid.p[2] + far * sn;
				const float seaX = kind == kWide ? mid.p[0] - 300.0f * c : s.eye[0], seaZ = kind == kWide ? mid.p[2] - 300.0f * sn : s.eye[2];
				if (worldMap().sea && worldHeight(seaX, seaZ) < worldMap().seaLevel)
					break;
			}
			const float floor = std::max(worldHeight(s.eye[0], s.eye[2]), worldMap().sea ? worldMap().seaLevel : -1e9f);
			s.eye[1] = kind == kWide ? std::max(mid.p[1] + rnd(25.0f, 70.0f), floor + 20.0f) : floor + rnd(8.0f, 35.0f);
			s.fov = kind == kWide ? rnd(28.0f, 34.0f) : std::clamp(2.0f * std::atan(25.0f / far) * 180.0f / kPi, 10.0f, 16.0f);
			break;
		}
		case kWheel:
			s.a = rnd(0.0f, 1.0f) < 0.5f ? -1.0f : 1.0f;
			s.b = rnd(3.0f, 4.0f);
			s.fov = 50.0f;
			s.length = rnd(5.0f, 7.0f);
			break;
		case kChase:
			if (rnd(0.0f, 1.0f) < 0.5f) { // low and close
				s.a = 6.0f, s.b = 0.7f, s.fov = 48.0f;
			} else {
				s.a = 9.5f, s.b = 2.6f, s.fov = 55.0f;
			}
			s.c = rnd(-1.5f, 1.5f);
			break;
		}
		return s;
	}

	// The whole shot sees the car: tried on where the car will be every second of it.
	bool works(const Shot& s)
	{
		for (float t = 0.0f; t <= s.length; t += 1.0f) {
			const Frame f = predict(t);
			float eye[3], at[3], fov;
			pose(s, f, t, eye, at, fov);
			if (!clearView(eye, f.p))
				return false;
		}
		return true;
	}

	// The next shot: any kind but the last, its framing tried a few ways; the chase if nothing else fits.
	Shot pick()
	{
		int kinds[kKinds];
		for (int k = 0; k < kKinds; ++k)
			kinds[k] = k;
		std::shuffle(kinds, kinds + kKinds, s_rng);
		// OFFROAD_STATS=1: each cut, and how many framings were blocked on the way to it.
		static const bool log = std::getenv("OFFROAD_STATS") != nullptr;
		static const char* const kNames[kKinds] = {"roadside", "orbit", "long lens", "wheel", "wide", "chase"};
		int blocked = 0;
		for (int k : kinds)
			if (k != s_shot.kind)
				for (int tries = 0; tries < 6; ++tries, ++blocked)
					if (const Shot s = make(k); works(s)) {
						if (log)
							std::fprintf(stderr, "title: %s shot, fov %.0f, %d blocked\n", kNames[k], s.fov, blocked);
						return s;
					}
		Shot s = make(kChase);
		s.a = 9.5f, s.b = 2.6f, s.c = 0.0f, s.fov = 55.0f;
		if (log)
			std::fprintf(stderr, "title: chase shot, nothing else clear\n");
		return s;
	}

	// Cut to the next shot, or now and then ease across to it over a few seconds when the move is short and clear.
	void next(bool mayBlend)
	{
		const Shot s = pick();
		s_blend = 0.0f;
		if (mayBlend && s_shot.kind >= 0 && rnd(0.0f, 1.0f) < 0.35f) {
			float a[3], b[3], at[3], fov;
			pose(s_shot, s_car, s_shotTime, a, at, fov);
			pose(s, s_car, 0.0f, b, at, fov);
			bool clear = std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) < 80.0f;
			for (float w = 0.25f; w < 1.0f && clear; w += 0.25f) {
				const float mid[3] = {a[0] + w * (b[0] - a[0]), a[1] + w * (b[1] - a[1]), a[2] + w * (b[2] - a[2])};
				clear = clearView(mid, s_car.p);
			}
			if (clear) {
				s_prev = s_shot;
				s_prevTime = s_shotTime;
				s_blend = s_blendLength = rnd(2.0f, 3.0f);
			}
		}
		s_shot = s;
		s_shotTime = 0.0f;
		s_bad = 0.0f;
	}
}

bool titleInit()
{
	const Roads& r = worldRoads();
	auto drivable = [&](int e) {
		const RoadWay& w = r.ways[size_t(r.edges[size_t(e)].way)];
		return w.name == "Chapman's Peak Drive" && !w.oneway && !w.tunnel;
	};
	// The piece through the viewpoint over Hout Bay (PLAN.md's screenshot spawn): the cliffs above the sea.
	int first = -1;
	float nearest = 1e18f;
	for (int e = 0; e < int(r.edges.size()); ++e)
		for (size_t i = 0; drivable(e) && i + 1 < r.edges[size_t(e)].xz.size(); i += 2) {
			const float dx = r.edges[size_t(e)].xz[i] - 25977.0f, dz = r.edges[size_t(e)].xz[i + 1] + 45.0f;
			if (dx * dx + dz * dz < nearest) {
				nearest = dx * dx + dz * dz;
				first = e;
			}
		}
	if (first < 0)
		return false;
	// On from both ends through each node where just one more piece of it carries on: the drive between its oneway
	// ramps at the Hout Bay end and the gallery (a tunnel: not carved, so cliff) towards Noordhoek.
	std::vector<float> line = r.edges[size_t(first)].xz;
	for (int end = 0; end < 2; ++end) {
		int from = first, node = end == 0 ? r.edges[size_t(first)].b : r.edges[size_t(first)].a;
		for (int hops = 0; hops < 50; ++hops) {
			int next = -1, count = 0;
			for (int e = 0; e < int(r.edges.size()); ++e)
				if (e != from && (r.edges[size_t(e)].a == node || r.edges[size_t(e)].b == node) && drivable(e)) {
					next = e;
					++count;
				}
			if (count != 1)
				break;
			const RoadEdge& n = r.edges[size_t(next)];
			const std::vector<float> out = n.a == node ? n.xz : reversed(n.xz); // leaving the node
			if (end == 0)
				line.insert(line.end(), out.begin() + 2, out.end());
			else {
				const std::vector<float> in = reversed(out); // arriving at it
				line.insert(line.begin(), in.begin(), in.end() - 2);
			}
			node = n.a == node ? n.b : n.a;
			from = next;
		}
	}
	// Every metre.
	std::vector<float> metres = {line[0], line[1]};
	float carry = 0.0f; // from the last sample to this piece's start
	for (size_t i = 0; i + 3 < line.size(); i += 2) {
		const float dx = line[i + 2] - line[i], dz = line[i + 3] - line[i + 1], l = std::hypot(dx, dz);
		float t = 1.0f - carry;
		for (; t <= l; t += 1.0f) {
			metres.push_back(line[i] + dx * t / std::max(l, 1e-3f));
			metres.push_back(line[i + 1] + dz * t / std::max(l, 1e-3f));
		}
		carry = l - (t - 1.0f);
	}
	// The longest run without a grade over 15 % in 20 m, less 30 m at each end: the cliff section, where OSM's line
	// and the DEM disagree, sits on steep fills (PLAN.md roads stage 2, gaps).
	const int n = int(metres.size() / 2);
	std::vector<float> h(size_t(std::max(n, 0)));
	for (int i = 0; i < n; ++i)
		h[size_t(i)] = worldTopHeight(metres[size_t(2 * i)], metres[size_t(2 * i + 1)]); // on its bridges, their decks
	int start = 0, best = 0, bestStart = 0;
	for (int i = 0; i + 20 < n; ++i) {
		if (std::abs(h[size_t(i + 20)] - h[size_t(i)]) > 3.0f)
			start = i + 1;
		else if (i + 20 - start > best) {
			best = i + 20 - start;
			bestStart = start;
		}
	}
	if (best < 1060)
		return false; // under a kilometre: not worth a title
	s_line.assign(metres.begin() + 2 * (bestStart + 30), metres.begin() + 2 * (bestStart + best - 30));
	// OFFROAD_TITLESEED=n: the same shots every run, for comparing screenshots.
	s_rng.seed(std::getenv("OFFROAD_TITLESEED") ? unsigned(std::atoi(std::getenv("OFFROAD_TITLESEED"))) : std::random_device{}());
	return true;
}

double titleSkyTime(double lat, double lon)
{
	// The sun 5 degrees up: ~25 minutes before it sets into the sea, the cliffs lit orange, the clouds warm.
	const double noon = skyTime(nullptr, 12, lon);
	for (int minute = 0; minute < 10 * 60; ++minute)
		if (skyBodies(noon + 60.0 * minute, lat, lon).sunElevation < 5.0f)
			return noon + 60.0 * minute;
	return noon + 5.6 * 3600.0;
}

const char* titleVehicle(int segment)
{
	static const char* const kVehicles[] = {"defender110", "landcruiser70", "corolla"};
	return kVehicles[segment % 3];
}

void titleStart(int segment)
{
	// Back and forth along the drive, starting somewhere new each time, in the left lane.
	const int n = int(s_line.size() / 2);
	const bool back = segment % 2 == 1;
	const float lane = worldMap().driveLeft ? 1.75f : -1.75f;
	s_path.resize(size_t(n));
	for (int i = 0; i < n; ++i) {
		auto at = [&](int k, int c) { k = std::clamp(k, 0, n - 1); return s_line[size_t(2 * (back ? n - 1 - k : k) + c)]; };
		float dx = at(i + 1, 0) - at(i - 1, 0), dz = at(i + 1, 1) - at(i - 1, 1);
		const float l = std::max(std::hypot(dx, dz), 1e-3f);
		dx /= l;
		dz /= l;
		s_path[size_t(i)] = {at(i, 0) + lane * dz, at(i, 1) - lane * dx, dx, dz, kCruiseKmh};
	}
	// The bends' speeds: 2.5 m/s^2 sideways at most (heading change over 10 m), braking for them at 2 m/s^2.
	for (int i = 5; i + 5 < n; ++i) {
		const PathPoint &a = s_path[size_t(i - 5)], &b = s_path[size_t(i + 5)];
		const float turn = std::abs(std::atan2(a.dx * b.dz - a.dz * b.dx, a.dx * b.dx + a.dz * b.dz)) / 10.0f;
		s_path[size_t(i)].kmh = std::min(kCruiseKmh, 3.6f * std::sqrt(2.5f / std::max(turn, 1e-4f)));
	}
	for (int i = n - 2; i >= 0; --i) {
		const float v = s_path[size_t(i + 1)].kmh / 3.6f;
		s_path[size_t(i)].kmh = std::min(s_path[size_t(i)].kmh, 3.6f * std::sqrt(v * v + 2.0f * 2.0f));
	}
	s_index = int(std::fmod(0.15f + 0.37f * float(segment), 1.0f) * float(std::max(n - 800, 0)));
	const PathPoint& p = s_path[size_t(s_index)];
	simPlace(p.x, p.z, std::atan2(p.dx, p.dz) * 180.0f / kPi);
	simSetFuel(simParams().fuelTank);
	if (simStatus().manual) // the driver works the pedals only
		simToggleManual();
	s_steer = 0.0f;
	s_offLine = 0.0f;
	s_phase = kHold;
	s_phaseTime = s_segmentTime = s_slowTime = 0.0f;
	float m[16];
	simBodyTransform(m);
	s_car = {{m[12], m[13], m[14]}, p.dx, p.dz};
	s_speed = 0.0f;
	s_shot.kind = -1;
	next(false);
}

DriverInput titleDrive()
{
	float m[16];
	simBodyTransform(m);
	const SimStatus st = simStatus();
	const float v = std::abs(st.speedKmh) / 3.6f;
	if (st.manual && st.gear <= 0)
		simShift(1 - st.gear);
	const int n = int(s_path.size());
	float best = 1e18f;
	for (int i = std::max(s_index - 5, 0), from = s_index; i < std::min(from + 30, n); ++i) {
		const float d = (s_path[size_t(i)].x - m[12]) * (s_path[size_t(i)].x - m[12]) + (s_path[size_t(i)].z - m[14]) * (s_path[size_t(i)].z - m[14]);
		if (d < best) {
			best = d;
			s_index = i;
		}
	}
	s_offLine = std::sqrt(best);
	// course.cpp's pure pursuit, aiming a little closer: Chapman's bends are tighter than the testground's.
	const float lookahead = 5.0f + 0.5f * v;
	const PathPoint& aim = s_path[size_t(std::min(s_index + int(lookahead), n - 1))];
	const float dx = aim.x - m[12], dz = aim.z - m[14];
	const float flat = std::max(std::hypot(m[8], m[10]), 1e-3f);
	const float alpha = std::atan2((m[10] * dx - m[8] * dz) / flat, (m[8] * dx + m[10] * dz) / flat);
	const float wheel = std::atan(2.0f * simParams().wheelbase * std::sin(alpha) / lookahead);
	const float steer = std::clamp(-wheel / (simParams().maxSteer * kPi / 180.0f), -1.0f, 1.0f);
	s_steer += std::clamp(steer - s_steer, -4.0f * kSimStep, 4.0f * kSimStep);
	DriverInput input;
	input.steer = s_steer;
	const float error = s_path[size_t(std::min(s_index + int(0.3f * v), n - 1))].kmh / 3.6f - v;
	input.forward = std::clamp(0.15f + 0.35f * error, 0.0f, 1.0f);
	if (error < -0.5f || s_index > n - 60) { // and stop before the end
		input.forward = 0.0f;
		input.brake = s_index > n - 60 ? 0.5f : std::clamp(-0.4f * error, 0.0f, 1.0f);
	}
	return input;
}

TitleView titleFrame(float dt)
{
	float m[16];
	simBodyTransform(m);
	float vel[3];
	simBodyVelocity(vel);
	s_speed = std::hypot(vel[0], vel[2]);
	const float flat = std::max(std::hypot(m[8], m[10]), 1e-3f);
	const float ease = 1.0f - std::exp(-dt / 0.3f);
	s_car.p[0] = m[12];
	s_car.p[2] = m[14];
	s_car.p[1] += (m[13] - s_car.p[1]) * (1.0f - std::exp(-dt / 0.15f));
	s_car.fx += (m[8] / flat - s_car.fx) * ease;
	s_car.fz += (m[10] / flat - s_car.fz) * ease;
	const float fl = std::max(std::hypot(s_car.fx, s_car.fz), 1e-3f);
	s_car.fx /= fl;
	s_car.fz /= fl;

	// The segment: black while the car settles, fade in, run, and fade out when it's done or in trouble (stopped,
	// off the road, rolling) so the title never dwells on a wreck.
	TitleView view{};
	s_phaseTime += dt;
	s_segmentTime += dt;
	s_slowTime = s_speed < 1.5f ? s_slowTime + dt : 0.0f;
	const bool over = s_segmentTime > kSegmentSeconds || s_index > int(s_path.size()) - 80 || (s_segmentTime > 6.0f && s_slowTime > 3.0f)
		|| s_offLine > 4.0f || m[5] < 0.6f;
	if (s_phase == kHold && s_phaseTime > kHoldSeconds)
		s_phase = kIn, s_phaseTime = 0.0f;
	else if (s_phase == kIn && s_phaseTime > kFadeIn)
		s_phase = kRun, s_phaseTime = 0.0f;
	if (s_phase != kOut && over)
		s_phase = kOut, s_phaseTime = 0.0f;
	view.black = s_phase == kHold ? 1.0f : s_phase == kIn ? 1.0f - s_phaseTime / kFadeIn : s_phase == kOut ? std::min(s_phaseTime / kFadeOut, 1.0f) : 0.0f;
	view.next = s_phase == kOut && s_phaseTime >= kFadeOut;

	// The director: the next shot when this one's had its time, or at once if the view gets blocked.
	s_shotTime += dt;
	if (s_blend > 0.0f) {
		s_prevTime += dt;
		s_blend = std::max(s_blend - dt, 0.0f);
	}
	// The depth of field's blur by the shot: a telephoto's background melts, a roadside camera's a little, the drone and
	// the chase barely, the wide shot none. Stronger than a real lens at these distances (a 100 mm lens focused 200 m
	// out is sharp to the horizon), for the look.
	static constexpr float kBlur[kKinds] = {0.005f, 0.002f, 0.006f, 0.005f, 0.0f, 0.002f}; // roadside, orbit, long lens, wheel, wide, chase
	const auto lens = [](const Shot& shot) { return shot.kind >= 0 ? kBlur[shot.kind] : 0.0f; };
	float eye[3], at[3], fov, blur = lens(s_shot);
	pose(s_shot, s_car, s_shotTime, eye, at, fov);
	if (s_blend > 0.0f) {
		float e0[3], a0[3], f0;
		pose(s_prev, s_car, s_prevTime, e0, a0, f0);
		float w = 1.0f - s_blend / s_blendLength;
		w = w * w * (3.0f - 2.0f * w);
		for (int k = 0; k < 3; ++k) {
			eye[k] = e0[k] + w * (eye[k] - e0[k]);
			at[k] = a0[k] + w * (at[k] - a0[k]);
		}
		fov = f0 + w * (fov - f0);
		blur = lens(s_prev) + w * (blur - lens(s_prev));
	}
	s_bad = clearView(eye, s_car.p) ? 0.0f : s_bad + dt;
	const float away = std::hypot(eye[0] - s_car.p[0], eye[1] - s_car.p[1], eye[2] - s_car.p[2]);
	const bool passed = s_shot.kind == kRoadside && s_shotTime > 2.0f && away > 70.0f;
	if (s_bad > 0.2f || passed || (s_shotTime > s_shot.length && s_blend <= 0.0f)) {
		next(s_bad <= 0.2f && !passed);
		return titleFrame(0.0f); // this frame from the new shot
	}
	std::copy(eye, eye + 3, view.eye);
	std::copy(at, at + 3, view.at);
	view.fov = fov;
	view.focus = away;
	view.blur = blur;
	view.level = 0.5f * std::clamp(10.0f / std::max(away, 1.0f), 0.04f, 1.0f);
	return view;
}
