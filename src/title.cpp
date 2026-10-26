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

	// The director's shots, as an editor would cut a car advert: mostly a camera on sticks down the road that the car
	// drives into, through and out of, held 3-6 s; now and then (into a bend, mostly) a burst of quick close details,
	// 0.5-1.2 s each; the car small on the cliffs once a run, to open it. Cuts only, on the car's way out of frame.
	//   holds: verge (by the road a few seconds up it, medium, locked off or a slow pan), low (on the tarmac's edge at
	//     ankle height, the car rushing past), long lens (out over the sea, the car on the cliffs), away (on the verge
	//     just behind it, the car pulling off up the road), wide (the opener: the car small against the cliffs)
	//   burst: grille (head-on into a telephoto), wheel (on the car, the front tyre on the road), flank (the side
	//     sweeping past close), quarter (low behind, the rear quarter going)
	//   chase: high behind the car, only when nothing else has a clear view
	enum Kind { kVerge, kLow, kLongLens, kAway, kWide, kGrille, kWheel, kFlank, kQuarter, kChase, kKinds };
	const char* const kNames[kKinds] = {"verge", "low", "long lens", "away", "wide", "grille", "wheel", "flank", "quarter", "chase"};
	struct Shot
	{
		int kind = -1;
		float eye[3], aim[3]; // fixed shots: where the camera stands and what it looks at, before the pan
		float pan = 0.0f;     // 0 locked off, 1 following the car; in between, a slow pan after it
		float a = 0.0f, b = 0.0f; // wheel: the wheel's place on the car, m ahead of its middle and to its right
		float fov, length;
		float from, to;       // s into the shot the car must be in frame for it to work
	};
	Shot s_shot;
	float s_shotTime, s_bad;
	bool s_seen;           // the car has been well inside this shot's frame
	int s_burst[4], s_bursts; // the burst's shots still to come, last first
	float s_sinceBurst;
	bool s_opened;         // this run's wide shot is done

	// Table View beach: where the vehicle parks (x, z, heading from +z towards +x, map metres and degrees: +x is west), and
	// the shot: back and to the right of it (m), up from its middle, turned from its heading and tilted (deg), the lens.
	// OFFROAD_TITLESHOT="x z heading back side up yaw pitch fov" in place of them, for framing it.
	struct Parked
	{
		float x = 15874.0f, z = 27412.5f, heading = 2.0f; // pulled over askew on the coast road, nose to the camera
		float back = -10.83f, side = 6.25f, up = 0.2f, yaw = 160.7f, pitch = -3.0f, fov = 32.0f; // a long lens: the mountain looms behind it
	};
	Parked s_parked;
	bool s_chapmans; // titleUseChapmans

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

	// The path point the vehicle reaches t s from now, its speed going for the driver's targets at ~1.5 m/s^2 up and
	// 2 down (so a standing start isn't taken for 12 m/s, and the shots placed ahead aren't waiting on empty road).
	int ahead(float t)
	{
		const int n = int(s_path.size());
		float v = s_speed, along = 0.0f;
		for (float u = 0.0f; u < t; u += 0.1f) {
			v += std::clamp(s_path[size_t(std::min(s_index + int(along), n - 1))].kmh / 3.6f - v, -0.2f, 0.15f);
			along += v * std::min(0.1f, t - u);
		}
		return std::min(s_index + int(along), n - 1);
	}

	// The vehicle t s from now, carried on along its lane.
	Frame predict(float t)
	{
		if (t <= 0.0f)
			return s_car;
		const PathPoint& q = s_path[size_t(ahead(t))];
		const float ride = s_car.p[1] - worldTopHeight(s_car.p[0], s_car.p[2]);
		return {{q.x, worldTopHeight(q.x, q.z) + ride, q.z}, q.dx, q.dz};
	}

	// A place across m right of the lane at path point i (+ towards the oncoming lane when driving on the left), up m
	// over the ground.
	void beside(int i, float across, float up, float out[3])
	{
		const PathPoint& q = s_path[size_t(std::clamp(i, 0, int(s_path.size()) - 1))];
		out[0] = q.x - across * q.dz;
		out[2] = q.z + across * q.dx;
		out[1] = worldHeight(out[0], out[2]) + up;
	}

	// Nothing between the eye and the car, nor round the eye: the ground (0.3 m under the line of sight, to 2 m short
	// of the car, whose own wheels sit on it), the sea, buildings, and shrubs: within 1.5 m of the ground anywhere but
	// the road and the 3 m kept clear beside it (scenery.cpp) or water. ponytail: trees taller than that only count
	// near the road; a long shot over the land could still look through a milkwood.
	bool clearView(const float eye[3], const float car[3])
	{
		if (worldMap().sea && eye[1] < worldMap().seaLevel + 1.0f)
			return false;
		const float d[3] = {car[0] - eye[0], car[1] - eye[1], car[2] - eye[2]};
		const float length = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
		const int steps = std::clamp(int(length / 3.0f), 2, 40);
		for (int i = 0; i < steps; ++i) {
			const float t = float(i) / float(steps) * std::max(1.0f - 2.0f / length, 0.0f);
			const float x = eye[0] + t * d[0], y = eye[1] + t * d[1], z = eye[2] + t * d[2], ground = worldHeight(x, z);
			if (y < ground + (i == 0 ? 0.35f : 0.3f) || worldBuildingDistance(x, z, 1.0f) < 0.5f)
				return false;
			if (y < ground + 1.5f && worldRoad(x, z, 6.0f) <= 0.0f && waterLevelAt(x, z) < ground)
				return false;
		}
		return true;
	}

	// Where shot s looks from and at, with the car at f.
	void pose(const Shot& s, const Frame& f, float eye[3], float at[3])
	{
		const float rx = -f.fz, rz = f.fx; // the car's right
		at[0] = f.p[0];
		at[1] = f.p[1] + 0.3f;
		at[2] = f.p[2];
		switch (s.kind) {
		case kWheel: { // on the car, ahead of the front wheel and out from it, low, looking back at the tyre
			const float side = s.b < 0.0f ? -1.0f : 1.0f;
			at[0] = f.p[0] + s.a * f.fx + s.b * rx;
			at[2] = f.p[2] + s.a * f.fz + s.b * rz;
			at[1] = worldHeight(at[0], at[2]) + 0.4f;
			eye[0] = at[0] + 1.4f * f.fx + 1.0f * side * rx;
			eye[2] = at[2] + 1.4f * f.fz + 1.0f * side * rz;
			eye[1] = worldHeight(eye[0], eye[2]) + 0.45f;
			break;
		}
		case kChase: // high behind
			eye[0] = f.p[0] - 9.5f * f.fx;
			eye[1] = std::max(f.p[1] + 2.6f, worldHeight(f.p[0], f.p[2]) + 1.0f);
			eye[2] = f.p[2] - 9.5f * f.fz;
			at[0] = f.p[0] + 5.0f * f.fx;
			at[1] = f.p[1] + 0.6f;
			at[2] = f.p[2] + 5.0f * f.fz;
			break;
		default: // on sticks: the aim, panned that much of the way after the car
			std::copy(s.eye, s.eye + 3, eye);
			for (int k = 0; k < 3; ++k)
				at[k] = s.aim[k] + s.pan * (at[k] - s.aim[k]);
			break;
		}
	}

	// Where p falls in the frame from eye looking at at: x and y -1..1 across and up a 16:9 picture; false if behind.
	bool project(const float eye[3], const float at[3], float fov, const float p[3], float& x, float& y)
	{
		float f[3] = {at[0] - eye[0], at[1] - eye[1], at[2] - eye[2]};
		const float fl = std::max(std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]), 1e-3f);
		for (float& c : f)
			c /= fl;
		const float rl = std::max(std::hypot(f[0], f[2]), 1e-3f), r[3] = {-f[2] / rl, 0.0f, f[0] / rl};
		const float u[3] = {r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0]};
		const float d[3] = {p[0] - eye[0], p[1] - eye[1], p[2] - eye[2]};
		const float depth = d[0] * f[0] + d[1] * f[1] + d[2] * f[2];
		if (depth < 0.3f)
			return false;
		const float tan = std::tan(0.5f * fov * kPi / 180.0f) * depth;
		x = (d[0] * r[0] + d[1] * r[1] + d[2] * r[2]) / (tan * 16.0f / 9.0f);
		y = (d[0] * u[0] + d[1] * u[1] + d[2] * u[2]) / tan;
		return true;
	}

	bool inFrame(const Shot& s, const Frame& f, float margin)
	{
		float eye[3], at[3], x, y;
		pose(s, f, eye, at);
		return project(eye, at, s.fov, f.p, x, y) && std::abs(x) < margin && std::abs(y) < margin;
	}

	// A shot of this kind with its own random framing.
	Shot make(int kind)
	{
		Shot s;
		s.kind = kind;
		const float kerb = worldMap().driveLeft ? -1.0f : 1.0f; // the lane's kerb side, as across
		// Across from the lane to stand: off the kerb or over the road, on the side that looks out to sea past the
		// car if either does.
		auto verge = [&](int i, float nearSide, float farSide) {
			float across = rnd(0.0f, 1.0f) < 0.5f ? nearSide * kerb : -farSide * kerb, beyond[3];
			beside(i, across < 0.0f ? 250.0f : -250.0f, 0.0f, beyond);
			if (worldMap().sea && beyond[1] >= worldMap().seaLevel)
				across = across * kerb > 0.0f ? -farSide * kerb : nearSide * kerb;
			return across;
		};
		switch (kind) {
		case kVerge: { // a few seconds up the road, looking up it at the car coming; out of frame as it draws level
			const float pass = rnd(2.2f, 3.2f);
			const int i = ahead(pass);
			beside(i, verge(i, 4.0f, 5.5f), rnd(0.9f, 1.7f), s.eye);
			const Frame mid = predict(pass * rnd(0.35f, 0.55f));
			std::copy(mid.p, mid.p + 3, s.aim);
			s.pan = rnd(0.0f, 1.0f) < 0.5f ? 0.0f : rnd(0.15f, 0.3f);
			s.fov = rnd(22.0f, 32.0f);
			s.length = std::min(pass + 0.6f, 6.0f), s.from = 0.3f, s.to = pass - 1.0f;
			break;
		}
		case kLow: { // at the tarmac's edge, 0.6 m from the car's flank, the car coming at the lens and past it
			const float pass = rnd(2.2f, 3.4f);
			beside(ahead(pass), 1.6f * kerb, 0.4f, s.eye);
			const Frame mid = predict(pass * 0.3f);
			std::copy(mid.p, mid.p + 3, s.aim);
			s.pan = 0.15f;
			s.fov = rnd(24.0f, 30.0f);
			s.length = pass + 0.4f, s.from = 0.3f, s.to = pass - 0.7f;
			break;
		}
		case kAway: { // the car comes past just in front, then pulls away up the road, a slow pan after it
			const float pass = rnd(0.3f, 0.6f);
			const int i = ahead(pass);
			beside(i, verge(i, 3.5f, 5.0f), rnd(1.0f, 1.5f), s.eye);
			const Frame go = predict(pass + 3.0f);
			std::copy(go.p, go.p + 3, s.aim);
			s.pan = 0.5f;
			s.fov = rnd(26.0f, 34.0f);
			s.length = rnd(3.5f, 5.0f), s.from = pass + 0.5f, s.to = s.length;
			break;
		}
		case kLongLens:
		case kWide: { // out over the sea, looking up at the road on the cliffs; the car's size by the lens, panned after
			s.length = kind == kWide ? rnd(4.5f, 5.5f) : rnd(2.8f, 3.4f);
			const Frame mid = predict(0.5f * s.length);
			const float far = kind == kWide ? rnd(120.0f, 220.0f) : rnd(100.0f, 180.0f); // nearer, less haze
			for (int k = 0; k < 12; ++k) { // a dozen bearings tried for the sea, else the last
				const float angle = rnd(0.0f, 2.0f * kPi);
				s.eye[0] = mid.p[0] + far * std::cos(angle);
				s.eye[2] = mid.p[2] + far * std::sin(angle);
				if (worldMap().sea && worldHeight(s.eye[0], s.eye[2]) < worldMap().seaLevel)
					break;
			}
			s.eye[1] = std::max(worldHeight(s.eye[0], s.eye[2]), worldMap().sea ? worldMap().seaLevel : -1e9f) + rnd(8.0f, 35.0f);
			std::copy(mid.p, mid.p + 3, s.aim);
			s.pan = 1.0f;
			// The frame's height at the car: the wide shot 25-35 m of cliff (the car reads, ~1/14 of it), the long lens
			// 6-8 m (the car a quarter to a third of it).
			s.fov = 2.0f * std::atan((kind == kWide ? rnd(12.5f, 17.5f) : rnd(3.0f, 4.0f)) / far) * 180.0f / kPi;
			s.from = 0.0f, s.to = s.length;
			break;
		}
		case kGrille: { // in the lane up ahead, the grille coming into a telephoto
			s.length = rnd(0.8f, 1.2f);
			beside(ahead(rnd(2.2f, 3.0f) + s.length), 0.5f * kerb, rnd(0.8f, 1.1f), s.eye);
			const Frame mid = predict(0.5f * s.length);
			std::copy(mid.p, mid.p + 3, s.aim);
			s.pan = 1.0f;
			s.fov = std::clamp(2.0f * std::atan(1.4f / std::hypot(mid.p[0] - s.eye[0], mid.p[2] - s.eye[2])) * 180.0f / kPi, 3.0f, 14.0f);
			s.from = 0.0f, s.to = s.length;
			break;
		}
		case kWheel: { // the kerb side's front wheel, where it sits on the car now
			float m[16], w[16];
			simBodyTransform(m);
			simWheelTransform(worldMap().driveLeft ? 0 : 1, w);
			const float dx = w[12] - m[12], dz = w[14] - m[14];
			s.a = dx * s_car.fx + dz * s_car.fz;
			s.b = -dx * s_car.fz + dz * s_car.fx;
			s.fov = 38.0f;
			s.length = rnd(0.6f, 0.9f), s.from = 0.0f, s.to = s.length;
			break;
		}
		case kFlank: { // 1.6 m off the car's side as it draws level, looking a little up the road: the panels sweep by
			const float pass = rnd(0.35f, 0.5f);
			beside(ahead(pass), 2.6f * kerb, rnd(0.8f, 1.1f), s.eye);
			const Frame before = predict(pass - 0.3f);
			std::copy(before.p, before.p + 3, s.aim);
			s.fov = 50.0f;
			s.length = rnd(0.55f, 0.8f), s.from = 0.1f, s.to = 0.3f;
			break;
		}
		case kQuarter: { // low on the verge it's about to pass, looking after it: the rear quarter going
			const float pass = rnd(0.15f, 0.3f);
			beside(ahead(pass), 2.4f * kerb, 0.5f, s.eye);
			const Frame go = predict(pass + 1.2f);
			std::copy(go.p, go.p + 3, s.aim);
			s.pan = 0.3f;
			s.fov = 40.0f;
			s.length = rnd(0.9f, 1.3f), s.from = pass + 0.35f, s.to = s.length;
			break;
		}
		default:
			s.kind = kChase;
			s.fov = 55.0f;
			s.length = 5.0f, s.from = 0.0f, s.to = s.length;
			break;
		}
		return s;
	}

	// The shot works: a clear view of the car from start to end, and the car in frame through its from..to.
	bool works(const Shot& s)
	{
		// The far ones look up at the cliffs or level, never down on the road from a hill (a drone's view).
		if ((s.kind == kLongLens || s.kind == kWide) && s.eye[1] > s.aim[1] + 0.1f * std::hypot(s.eye[0] - s.aim[0], s.eye[2] - s.aim[2]))
			return false;
		const float step = s.length < 1.5f ? 0.2f : 0.5f;
		for (float t = 0.0f; t <= s.length + 1e-3f; t += step) {
			const Frame f = predict(t);
			float eye[3], at[3];
			pose(s, f, eye, at);
			if (!clearView(eye, f.p) || (t >= s.from && t <= s.to && !inFrame(s, f, 0.9f)))
				return false;
		}
		return true;
	}

	// The same subject from much the same side: a cut between them would jump.
	bool alike(int a, int b)
	{
		auto family = [](int k) { return k == kLow || k == kGrille ? 1 : k == kAway || k == kQuarter ? 2 : k == kLongLens || k == kWide ? 3 : 10 + k; };
		return family(a) == family(b);
	}

	// A bend coming up 1-3 s ahead (the driver's target under 3/4 of the cruise): the burst's moment.
	bool bendAhead()
	{
		for (int i = ahead(1.0f), last = ahead(3.0f); i <= last; ++i)
			if (s_path[size_t(i)].kmh < 0.75f * kCruiseKmh)
				return true;
		return false;
	}

	bool burstDue()
	{
		return s_sinceBurst > 20.0f || (s_sinceBurst > 10.0f && bendAhead());
	}

	// The next shot: the burst's next if one's running, the opener, a burst when one's due, else a hold of a kind unlike
	// the last; each framing tried a few ways, the chase if nothing has a clear view.
	void next()
	{
		static const bool log = std::getenv("OFFROAD_STATS") != nullptr; // OFFROAD_STATS=1: each cut
		const int last = s_shot.kind;
		if (s_bursts == 0 && s_opened && burstDue()) { // grille or wheel, the other or the flank, then the quarter
			int details[3] = {kGrille, kWheel, kFlank};
			std::shuffle(details, details + 2, s_rng);
			if (alike(details[0], last))
				std::swap(details[0], details[1]);
			s_bursts = rnd(0.0f, 1.0f) < 0.5f ? 3 : 4;
			s_burst[0] = kQuarter;
			for (int k = 1; k < s_bursts; ++k)
				s_burst[s_bursts - k] = details[k - 1];
			s_sinceBurst = 0.0f;
		}
		int kinds[4] = {kVerge, kLow, kLongLens, kAway}, count = 4;
		if (s_bursts > 0)
			kinds[0] = s_burst[--s_bursts], count = 1;
		else if (!s_opened)
			kinds[0] = kWide, count = 1;
		else
			std::shuffle(kinds, kinds + count, s_rng);
		s_opened = true;
		int blocked = 0;
		for (int k = 0; k < count; ++k)
			if (!alike(kinds[k], last) || count == 1)
				for (int tries = 0; tries < (kinds[k] == kWide ? 12 : 6); ++tries, ++blocked)
					if (const Shot s = make(kinds[k]); works(s)) {
						if (log)
							std::fprintf(stderr, "title t=%.1f: %s shot %.1f s, fov %.0f, %d blocked\n", s_segmentTime, kNames[s.kind], s.length, s.fov, blocked);
						s_shot = s;
						s_shotTime = s_bad = 0.0f;
						s_seen = false;
						return;
					}
		if (s_bursts > 0 || count == 1) // a burst's detail or the opener blocked: on to the next, or a hold
			return next();
		s_shot = make(kChase);
		s_shotTime = s_bad = 0.0f;
		s_seen = false;
		if (log)
			std::fprintf(stderr, "title t=%.1f: chase shot, nothing else clear\n", s_segmentTime);
	}
}

void titleUseChapmans(bool on)
{
	s_chapmans = on;
}

bool titleInit()
{
	if (!s_chapmans) {
		if (const char* shot = std::getenv("OFFROAD_TITLESHOT")) {
			Parked& p = s_parked;
			std::sscanf(shot, "%f %f %f %f %f %f %f %f %f", &p.x, &p.z, &p.heading, &p.back, &p.side, &p.up, &p.yaw, &p.pitch, &p.fov);
		}
		return true;
	}
	const Roads& r = worldRoads();
	auto drivable = [&](int e) {
		const RoadWay& w = r.ways[size_t(r.edges[size_t(e)].way)];
		return w.name == "Chapman's Peak Drive" && !w.oneway && !w.tunnel;
	};
	// The piece through the viewpoint over Hout Bay (NOTES.md's screenshot spawn): the cliffs above the sea.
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
	// and the DEM disagree, sits on steep fills (NOTES.md roads stage 2, gaps).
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

bool titleClearing(float& x, float& z, float& radius)
{
	const Parked& p = s_parked;
	const float h = p.heading * kPi / 180.0f;
	x = p.x - 0.5f * p.back * std::sin(h); // midway from the car to the camera
	z = p.z - 0.5f * p.back * std::cos(h);
	radius = 0.5f * std::abs(p.back) + std::abs(p.side) + 6.0f;
	return !s_chapmans;
}

double titleSkyTime(double lat, double lon, double utcOffset, float sunDeg)
{
	// The sun sunDeg up (1.5: minutes before it sets into the sea, the clouds salmon, the mountain a violet silhouette).
	const double noon = skyTime(nullptr, 12, utcOffset);
	for (int minute = 0; minute < 10 * 60; ++minute)
		if (skyBodies(noon + 60.0 * minute, lat, lon).sunElevation < sunDeg)
			return noon + 60.0 * minute;
	return noon + 5.6 * 3600.0;
}

const char* titleVehicle(int segment)
{
	if (!s_chapmans)
		return "defender110"; // later: the story's vehicle
	static const char* const kVehicles[] = {"defender110", "landcruiser70", "corolla"};
	return kVehicles[segment % 3];
}

namespace
{
	// Table View: the vehicle dropped where s_parked says.
	void park()
	{
		simPlace(s_parked.x, s_parked.z, s_parked.heading);
		float m[16];
		simBodyTransform(m);
		const float h = s_parked.heading * kPi / 180.0f;
		s_car = {{m[12], m[13], m[14]}, std::sin(h), std::cos(h)};
	}
}

const char* titleAdjust(float forward, float right, float turn, float back, float side, float up, float yaw, float pitch, float fov)
{
	if (s_chapmans)
		return nullptr;
	Parked& p = s_parked;
	float m[16];
	simBodyTransform(m);
	if (std::hypot(m[12] - p.x, m[14] - p.z) > 20.0f) { // the map's double-click took it elsewhere: park there
		p.x = m[12], p.z = m[14], p.heading = std::atan2(m[8], m[10]) * 180.0f / kPi;
		park();
	}
	const float h = p.heading * kPi / 180.0f;
	p.x += forward * std::sin(h) - right * std::cos(h);
	p.z += forward * std::cos(h) + right * std::sin(h);
	p.heading += turn;
	p.back += back, p.side += side, p.up += up, p.yaw += yaw, p.pitch += pitch;
	p.fov = std::clamp(p.fov + fov, 5.0f, 120.0f);
	if (forward != 0.0f || right != 0.0f || turn != 0.0f)
		park();
	static char out[128];
	std::snprintf(out, sizeof out, "%.1f %.1f %.1f %.2f %.2f %.2f %.1f %.1f %.1f", p.x, p.z, p.heading, p.back, p.side, p.up, p.yaw, p.pitch, p.fov);
	return out;
}

const char* titleSet(const char* shot)
{
	if (s_chapmans)
		return nullptr;
	Parked& p = s_parked;
	std::sscanf(shot, "%f %f %f %f %f %f %f %f %f", &p.x, &p.z, &p.heading, &p.back, &p.side, &p.up, &p.yaw, &p.pitch, &p.fov);
	park();
	return titleAdjust(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

void titleStart(int segment)
{
	if (!s_chapmans) { // parked: handbrake on (titleDrive), engine off, the view to itself
		park();
		simSetFuel(simParams().fuelTank);
		if (simStatus().engineOn)
			simToggleEngine();
		s_phase = kHold;
		s_phaseTime = s_segmentTime = 0.0f;
		return;
	}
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
	s_bursts = 0;
	s_sinceBurst = 6.0f; // a bend 4 s after the opener may have the first burst
	s_opened = false;
	next();
}

DriverInput titleDrive()
{
	if (!s_chapmans) {
		DriverInput parked;
		parked.handBrake = 1.0f;
		parked.brake = 1.0f; // and a foot on the pedal: the handbrake, on the rear alone, let it slide on a slope
		return parked;
	}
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
	if (!s_chapmans) { // black while it settles on its springs, a fade in, then the one shot for as long as the menu's up
		float m[16];
		simBodyTransform(m);
		TitleView view{};
		s_phaseTime += dt;
		if (s_phase == kHold && s_phaseTime > kHoldSeconds)
			s_phase = kIn, s_phaseTime = 0.0f;
		else if (s_phase == kIn && s_phaseTime > 2.0f * kFadeIn)
			s_phase = kRun, s_phaseTime = 0.0f;
		view.black = s_phase == kHold ? 1.0f : s_phase == kIn ? 1.0f - s_phaseTime / (2.0f * kFadeIn) : 0.0f;
		const Parked& p = s_parked;
		const float rx = -s_car.fz, rz = s_car.fx; // the car's right
		view.eye[0] = m[12] - p.back * s_car.fx + p.side * rx;
		view.eye[2] = m[14] - p.back * s_car.fz + p.side * rz;
		// Up from the car's middle, not the ground, which can be metres higher or lower where it parks on a slope.
		view.eye[1] = std::max(m[13] + p.up, worldHeight(view.eye[0], view.eye[2]) + 0.5f);
		const float yaw = (p.heading + p.yaw) * kPi / 180.0f, pitch = p.pitch * kPi / 180.0f;
		view.at[0] = view.eye[0] + 100.0f * std::cos(pitch) * std::sin(yaw);
		view.at[1] = view.eye[1] + 100.0f * std::sin(pitch);
		view.at[2] = view.eye[2] + 100.0f * std::cos(pitch) * std::cos(yaw);
		view.fov = p.fov;
		view.focus = std::hypot(m[12] - view.eye[0], m[13] - view.eye[1], m[14] - view.eye[2]);
		view.blur = 0.002f; // the car sharp, the city below a little soft
		view.level = 0.5f;  // the wind and the bush; the engine is off
		return view;
	}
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

	// The director: cut when the shot's had its time, the car's on its way out of frame (a hold's cut on the action, not
	// on empty road after it), it's pulled far away, the view's blocked, or a burst is due into the bend coming.
	s_shotTime += dt;
	if (s_bursts == 0)
		s_sinceBurst += dt;
	// The depth of field's blur by the shot: a telephoto's background melts, a roadside camera's a little, the wide shot
	// none. Stronger than a real lens at these distances (a 100 mm lens focused 200 m out is sharp to the horizon), for
	// the look.
	static constexpr float kBlur[kKinds] = {0.004f, 0.005f, 0.006f, 0.003f, 0.0f, 0.007f, 0.004f, 0.003f, 0.004f, 0.002f};
	float eye[3], at[3], x = 0.0f, y = 0.0f;
	pose(s_shot, s_car, eye, at);
	const bool hold = s_shot.kind < kGrille;
	const bool in = project(eye, at, s_shot.fov, s_car.p, x, y) && std::abs(x) < 0.85f && std::abs(y) < 0.9f;
	s_seen = s_seen || in;
	s_bad = clearView(eye, s_car.p) ? 0.0f : s_bad + dt;
	const float away = std::hypot(eye[0] - s_car.p[0], eye[1] - s_car.p[1], eye[2] - s_car.p[2]);
	const bool gone = hold && (s_seen ? !in && s_shot.kind != kWide && s_shot.kind != kLongLens : s_shotTime > 1.0f);
	const bool far = s_shot.kind == kAway && away > 70.0f;
	const bool burst = hold && s_shot.kind != kWide && s_shotTime > 2.5f && burstDue();
	if (s_bad > 0.2f || gone || far || s_shotTime > s_shot.length || burst) {
		next();
		return titleFrame(0.0f); // this frame from the new shot
	}
	std::copy(eye, eye + 3, view.eye);
	std::copy(at, at + 3, view.at);
	view.fov = s_shot.fov;
	// Focused on the car; on the wheel for the wheel.
	view.focus = s_shot.kind == kWheel ? std::hypot(at[0] - eye[0], at[1] - eye[1], at[2] - eye[2]) : away;
	view.blur = kBlur[s_shot.kind];
	view.level = 0.5f * std::clamp(10.0f / std::max(away, 1.0f), 0.04f, 1.0f);
	return view;
}
