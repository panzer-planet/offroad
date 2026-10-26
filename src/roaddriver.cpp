#include "roaddriver.h"

#include "world.h"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <queue>

namespace
{
	constexpr float kPi = 3.14159265f;
	constexpr float kTopKmh = 120.0f;   // the SA freeway limit; the Defender cruises there, flat out ~150
	constexpr float kCornerAccel = 2.5f; // m/s^2 round bends on tarmac: brisk for a tall truck, nobody's coffee spills
	constexpr float kCrestAccel = 3.0f;  // m/s^2 of the weight lifted off the tyres over a crest (a third of g)
	constexpr float kBrakeAccel = 1.5f;  // m/s^2 planned braking (the cruise control lags, so it has room)
	constexpr float kStopSeconds = 2.0f; // stood at a stop sign

	float wayKmh(const RoadWay& w)
	{
		return std::min(float(w.maxspeed > 0 ? w.maxspeed : 60), kTopKmh);
	}

	// m from the centreline to the middle of the kerb-side lane: (lanes / 2 - 0.5) lanes, for a oneway's carriageway as
	// for a two-way road's (world.cpp roadHalf's widths: 3.5 m lanes, 3 m in town, 2.75 m gravel; a farm track's middle).
	float laneOffset(const RoadWay& w)
	{
		if (w.highway == "track")
			return 0.0f;
		const bool minor = w.highway == "residential" || w.highway == "living_street" || w.highway == "service";
		const int lanes = w.lanes > 0 ? w.lanes : w.oneway || w.highway == "service" ? 1 : 2;
		const float lane = w.surface != RoadWay::kPaved ? 2.75f : minor ? 3.0f : 3.5f;
		return (0.5f * float(lanes) - 0.5f) * lane;
	}

	float edgeLength(const RoadEdge& e)
	{
		float l = 0.0f;
		for (size_t i = 0; i + 3 < e.xz.size(); i += 2)
			l += std::hypot(e.xz[i + 2] - e.xz[i], e.xz[i + 3] - e.xz[i + 1]);
		return l;
	}

	// The nearest point of any road's centreline: its edge, m along it from a, the distance and the direction a -> b there.
	struct Near
	{
		int edge = -1;
		float s = 0.0f, distance = FLT_MAX, dx = 0.0f, dz = 1.0f;
	};
	Near nearestRoad(float x, float z)
	{
		const Roads& r = worldRoads();
		Near best;
		for (size_t e = 0; e < r.edges.size(); ++e) {
			const RoadEdge& edge = r.edges[e];
			if (std::max({edge.minX - x, x - edge.maxX, edge.minZ - z, z - edge.maxZ}) > best.distance)
				continue;
			float s = 0.0f;
			for (size_t i = 0; i + 3 < edge.xz.size(); i += 2) {
				const float dx = edge.xz[i + 2] - edge.xz[i], dz = edge.xz[i + 3] - edge.xz[i + 1], l = std::max(std::hypot(dx, dz), 1e-4f);
				const float t = std::clamp(((x - edge.xz[i]) * dx + (z - edge.xz[i + 1]) * dz) / (l * l), 0.0f, 1.0f);
				const float d = std::hypot(edge.xz[i] + t * dx - x, edge.xz[i + 1] + t * dz - z);
				if (d < best.distance)
					best = {int(e), s + t * l, d, dx / l, dz / l};
				s += l;
			}
		}
		return best;
	}

	// One edge driven, the way of travel (forward: a -> b), from t0 to t1 m along it that way.
	struct Leg
	{
		int edge;
		bool forward;
		float t0, t1;
	};
}

const char* roadDriverPlan(RoadDriver& d, float x, float z, float heading, float toX, float toZ)
{
	d = RoadDriver{};
	d.destX = toX;
	d.destZ = toZ;
	const Roads& r = worldRoads();
	if (r.edges.empty())
		return "No roads on this map";
	const Near from = nearestRoad(x, z), to = nearestRoad(toX, toZ);
	if (from.distance > 6.0f)
		return "Drive onto a road first";
	if (to.distance > 1000.0f)
		return "No road near there";
	const float hx = std::sin(heading * kPi / 180.0f), hz = std::cos(heading * kPi / 180.0f);
	const bool forward = hx * from.dx + hz * from.dz >= 0.0f;
	if (!forward && r.ways[size_t(r.edges[size_t(from.edge)].way)].oneway)
		return "Wrong way up a one-way road";

	// Dijkstra by travel time over directed edges (2 e + 0 forward, + 1 backward), so a route never turns straight back
	// along the edge it came in on (a U-turn the driver can't make); cost is the time to that edge's end.
	const size_t edges = r.edges.size();
	std::vector<float> length(edges);
	std::vector<std::vector<int>> at(r.nodes.size() / 2);
	for (size_t e = 0; e < edges; ++e) {
		length[e] = edgeLength(r.edges[e]);
		at[size_t(r.edges[e].a)].push_back(int(e));
		if (r.edges[e].b != r.edges[e].a)
			at[size_t(r.edges[e].b)].push_back(int(e));
	}
	auto speed = [&](int e) { return wayKmh(r.ways[size_t(r.edges[size_t(e)].way)]) / 3.6f; };
	std::vector<float> cost(2 * edges, FLT_MAX);
	std::vector<int> parent(2 * edges, -1);
	using Open = std::pair<float, int>;
	std::priority_queue<Open, std::vector<Open>, std::greater<Open>> open;
	const int seed = 2 * from.edge + (forward ? 0 : 1);
	const float t0 = forward ? from.s : length[size_t(from.edge)] - from.s;
	cost[size_t(seed)] = (length[size_t(from.edge)] - t0) / speed(from.edge);
	open.push({cost[size_t(seed)], seed});
	// The destination: to.s along its edge; reached straight on along the start edge, or entering its edge from an end.
	float best = FLT_MAX;
	int bestFrom = -1;
	bool bestForward = true;
	if (to.edge == from.edge && (forward ? to.s >= from.s : to.s <= from.s)) {
		best = std::abs(to.s - from.s) / speed(from.edge);
		bestForward = forward;
	}
	while (!open.empty()) {
		const auto [c, state] = open.top();
		open.pop();
		if (c > cost[size_t(state)])
			continue;
		if (c >= best)
			break;
		const RoadEdge& in = r.edges[size_t(state / 2)];
		const int node = state % 2 == 0 ? in.b : in.a;
		for (const int e : at[size_t(node)]) {
			const RoadEdge& next = r.edges[size_t(e)];
			const bool fwd = next.a == node;
			if (e == state / 2 || (!fwd && r.ways[size_t(next.way)].oneway))
				continue;
			if (e == to.edge && c + (fwd ? to.s : length[size_t(e)] - to.s) / speed(e) < best) {
				best = c + (fwd ? to.s : length[size_t(e)] - to.s) / speed(e);
				bestFrom = state;
				bestForward = fwd;
			}
			const int s = 2 * e + (fwd ? 0 : 1);
			if (const float nc = c + length[size_t(e)] / speed(e); nc < cost[size_t(s)]) {
				cost[size_t(s)] = nc;
				parent[size_t(s)] = state;
				open.push({nc, s});
			}
		}
	}
	if (best == FLT_MAX)
		return "No route there from here (no U-turns)";

	// The legs, start to destination.
	std::vector<Leg> legs;
	const float toT = bestForward ? to.s : length[size_t(to.edge)] - to.s;
	if (bestFrom < 0) {
		legs.push_back({from.edge, forward, t0, toT});
	} else {
		legs.push_back({to.edge, bestForward, 0.0f, toT});
		for (int s = bestFrom; s >= 0; s = parent[size_t(s)])
			legs.push_back({s / 2, s % 2 == 0, s == seed ? t0 : 0.0f, length[size_t(s / 2)]});
		std::reverse(legs.begin(), legs.end());
	}

	// Each leg's centreline, moved over to its lane; at a node the last few metres either side are cut and the gap
	// bridged straight across, so a turn takes a chord rather than the lanes' overlapping corners.
	const float side = worldMap().driveLeft ? 1.0f : -1.0f;
	std::vector<RoadDriver::Point> line;
	float prevOffset = 0.0f;
	for (size_t k = 0; k < legs.size(); ++k) {
		const Leg& leg = legs[k];
		const RoadEdge& e = r.edges[size_t(leg.edge)];
		const RoadWay& way = r.ways[size_t(e.way)];
		const size_t count = e.xz.size() / 2;
		auto vertex = [&](size_t i) { const size_t j = leg.forward ? i : count - 1 - i; return std::pair(e.xz[2 * j], e.xz[2 * j + 1]); };
		auto pointAt = [&](float want) { // want m along the way of travel
			for (size_t i = 0; i + 1 < count; ++i) {
				const auto [ax, az] = vertex(i);
				const auto [bx, bz] = vertex(i + 1);
				const float l = std::max(std::hypot(bx - ax, bz - az), 1e-4f);
				if (want <= l || i + 2 == count)
					return std::pair(ax + (bx - ax) * std::min(want / l, 1.0f), az + (bz - az) * std::min(want / l, 1.0f));
				want -= l;
			}
			return vertex(0);
		};
		std::vector<std::pair<float, float>> centre{pointAt(leg.t0)};
		float t = 0.0f;
		for (size_t i = 1; i + 1 < count; ++i) {
			t += std::hypot(vertex(i).first - vertex(i - 1).first, vertex(i).second - vertex(i - 1).second);
			if (t > leg.t0 && t < leg.t1)
				centre.push_back(vertex(i));
		}
		centre.push_back(pointAt(leg.t1));
		// Every 2 m: a straight is simplified to its two ends, and the trim below would drop a whole one, the turn's
		// curve then spanning hundreds of metres (through Prince Albert's houses). Each vertex's corner is rounded,
		// straying at most 1.5 m from it and taking at most half of either side: simplified to a metre, a gentle bend
		// comes as long straights with small kinks, which the bend speeds (over 6 m) read as tight corners.
		std::vector<std::pair<float, float>> dense{centre.front()};
		auto to = [&](float x, float z) {
			const auto [ax, az] = dense.back();
			const int steps = std::max(1, int(std::ceil(std::hypot(x - ax, z - az) / 2.0f)));
			for (int j = 1; j <= steps; ++j)
				dense.push_back({ax + (x - ax) * float(j) / float(steps), az + (z - az) * float(j) / float(steps)});
		};
		for (size_t i = 1; i + 1 < centre.size(); ++i) {
			const auto [px, pz] = centre[i - 1];
			const auto [vx, vz] = centre[i];
			const auto [nx, nz] = centre[i + 1];
			const float l0 = std::hypot(vx - px, vz - pz), l1 = std::hypot(nx - vx, nz - vz);
			const float half = l0 > 0.01f && l1 > 0.01f ? 0.5f * std::acos(std::clamp(((vx - px) * (nx - vx) + (vz - pz) * (nz - vz)) / (l0 * l1), -1.0f, 1.0f)) : 0.0f;
			if (half < 1e-3f) {
				to(vx, vz);
				continue;
			}
			// A quadratic Bezier on the corner, c along either side: its apex is 0.5 c sin(half) inside the vertex.
			const float c = std::min({0.5f * l0, 0.5f * l1, 3.0f / std::sin(half)});
			const float ax = vx - c * (vx - px) / l0, az = vz - c * (vz - pz) / l0, bx = vx + c * (nx - vx) / l1, bz = vz + c * (nz - vz) / l1;
			to(ax, az);
			const int steps = std::max(2, int(std::ceil(c)));
			for (int j = 1; j <= steps; ++j) {
				const float u = float(j) / float(steps);
				dense.push_back({(1 - u) * (1 - u) * ax + 2 * u * (1 - u) * vx + u * u * bx, (1 - u) * (1 - u) * az + 2 * u * (1 - u) * vz + u * u * bz});
			}
		}
		to(centre.back().first, centre.back().second);
		centre.swap(dense);
		const float offset = side * laneOffset(way);
		const float kmh = wayKmh(way);
		const float trim = std::abs(prevOffset) + std::abs(offset) + 2.0f;
		const auto [jx, jz] = centre.front(); // the node it leaves from (or the start)
		if (k > 0)
			while (line.size() > 1 && std::hypot(line.back().x - jx, line.back().z - jz) < trim)
				line.pop_back();
		const size_t join = line.size();
		for (size_t i = 0; i < centre.size(); ++i) {
			const auto [px, pz] = centre[std::max(i, size_t(1)) - 1];
			const auto [nx, nz] = centre[std::min(i + 1, centre.size() - 1)];
			const float dx = nx - px, dz = nz - pz, l = std::max(std::hypot(dx, dz), 1e-4f);
			const RoadDriver::Point p{centre[i].first + offset * dz / l, centre[i].second - offset * dx / l, kmh};
			if (k > 0 && i + 1 < centre.size() && std::hypot(p.x - jx, p.z - jz) < trim)
				continue;
			line.push_back(p);
		}
		// The gap across the node as a quadratic Bezier, its control point where the two lanes' lines meet (else halfway):
		// a smooth turn, which pure pursuit follows instead of cutting a chord's corners.
		if (k > 0 && join >= 2 && line.size() >= join + 2) {
			const RoadDriver::Point p0 = line[join - 1], p2 = line[join];
			const float ax = p0.x - line[join - 2].x, az = p0.z - line[join - 2].z, bx = line[join + 1].x - p2.x, bz = line[join + 1].z - p2.z;
			const float gap = std::hypot(p2.x - p0.x, p2.z - p0.z), cross = ax * bz - az * bx;
			float cx = 0.5f * (p0.x + p2.x), cz = 0.5f * (p0.z + p2.z);
			if (std::abs(cross) > 1e-6f) {
				const float a = ((p2.x - p0.x) * bz - (p2.z - p0.z) * bx) / cross, al = a * std::hypot(ax, az);
				const float b = ((p2.z - p0.z) * ax - (p2.x - p0.x) * az) / cross, bl = b * std::hypot(bx, bz);
				if (al > 0.0f && bl > 0.0f && al < 2.0f * gap && bl < 2.0f * gap)
					cx = p0.x + a * ax, cz = p0.z + a * az;
			}
			std::vector<RoadDriver::Point> curve;
			for (float u = 0.5f / gap; u < 1.0f; u += 0.5f / gap)
				curve.push_back({(1 - u) * (1 - u) * p0.x + 2 * u * (1 - u) * cx + u * u * p2.x, (1 - u) * (1 - u) * p0.z + 2 * u * (1 - u) * cz + u * u * p2.z,
					std::min(p0.kmh, p2.kmh)});
			line.insert(line.begin() + std::ptrdiff_t(join), curve.begin(), curve.end());
		}
		prevOffset = offset;
	}

	// A point a metre, then the speeds: the way's limit, eased for bends at kCornerAccel and braking for them at
	// kBrakeAccel.
	for (size_t i = 0; i + 1 < line.size(); ++i) {
		const RoadDriver::Point a = line[i], b = line[i + 1];
		const float l = std::hypot(b.x - a.x, b.z - a.z);
		for (float s = d.path.empty() ? 0.0f : 1.0f - std::hypot(a.x - d.path.back().x, a.z - d.path.back().z); s < l; s += 1.0f)
			d.path.push_back({a.x + (b.x - a.x) * s / l, a.z + (b.z - a.z) * s / l, std::min(a.kmh, b.kmh)});
	}
	if (!line.empty())
		d.path.push_back(line.back());
	const int n = int(d.path.size());
	if (n < 2) {
		d.path.clear();
		return "Already there";
	}
	std::vector<float> height(size_t(n), 0.0f); // the ground (8 m spacing: no gravel bumps), for the crests
	for (int i = 0; i < n; ++i)
		height[size_t(i)] = worldHeight(d.path[size_t(i)].x, d.path[size_t(i)].z, 8.0f);
	for (int i = 0; i < n; ++i) {
		// Over a crest (rising then falling over 20 m) slow enough that the tyres keep most of their weight.
		if (const float crest = (2.0f * height[size_t(i)] - height[size_t(std::max(i - 10, 0))] - height[size_t(std::min(i + 10, n - 1))]) / 100.0f;
			crest > 1e-4f)
			d.path[size_t(i)].kmh = std::min(d.path[size_t(i)].kmh, std::sqrt(kCrestAccel / crest) * 3.6f);
		const RoadDriver::Point& a = d.path[size_t(std::max(i - 6, 0))];
		const RoadDriver::Point& b = d.path[size_t(i)];
		const RoadDriver::Point& c = d.path[size_t(std::min(i + 6, n - 1))];
		if (&a == &b || &b == &c)
			continue;
		const float turn = std::abs(std::remainder(std::atan2(c.z - b.z, c.x - b.x) - std::atan2(b.z - a.z, b.x - a.x), 2.0f * kPi));
		// Round bends at kCornerAccel on tarmac, less on gravel by its grip, and less again going down a grade, which
		// takes some of that grip to hold the truck back.
		const float mu = kSurfaces[worldSurface(b.x, b.z)].mu, down = (height[size_t(i)] - height[size_t(std::min(i + 10, n - 1))]) / 10.0f;
		const float accel = kCornerAccel * mu / kSurfaces[kTarmac].mu * std::max(1.0f - std::max(down, 0.0f) / mu, 0.3f);
		if (turn > 1e-3f)
			d.path[size_t(i)].kmh = std::min(d.path[size_t(i)].kmh, std::sqrt(accel * 6.0f / turn) * 3.6f);
	}
	for (int i = n - 2; i >= 0; --i) {
		const float next = d.path[size_t(i + 1)].kmh / 3.6f;
		d.path[size_t(i)].kmh = std::min(d.path[size_t(i)].kmh, std::sqrt(next * next + 2.0f * kBrakeAccel) * 3.6f);
	}

	// Stop signs on the legs' far ends (a control near the node a leg drives into, not the one it leaves): the nearest
	// path point a few metres short of the sign.
	for (size_t k = 0; k + 1 < legs.size(); ++k) {
		const RoadEdge& e = r.edges[size_t(legs[k].edge)];
		const int node = legs[k].forward ? e.b : e.a;
		for (const RoadControl& c : r.controls) {
			if (c.edge != legs[k].edge || c.kind != RoadControl::kStop
				|| std::hypot(c.x - r.nodes[size_t(node) * 2], c.z - r.nodes[size_t(node) * 2 + 1]) > 30.0f)
				continue;
			int nearest = -1;
			float closest = 12.0f;
			for (int i = 0; i < n; ++i)
				if (const float dist = std::hypot(d.path[size_t(i)].x - c.x, d.path[size_t(i)].z - c.z); dist < closest)
					closest = dist, nearest = i;
			if (nearest >= 0)
				d.stops.push_back(std::max(nearest - 3, 0));
		}
	}
	std::sort(d.stops.begin(), d.stops.end());
	d.stops.erase(std::unique(d.stops.begin(), d.stops.end()), d.stops.end());
	return nullptr;
}

float roadDriverTrack(RoadDriver& d, float x, float z)
{
	const int n = int(d.path.size());
	if (n == 0)
		return 0.0f;
	auto distance = [&](int i) { return std::hypot(d.path[size_t(i)].x - x, d.path[size_t(i)].z - z); };
	for (int k = 0; k < 40 && d.index + 1 < n && distance(d.index + 1) < distance(d.index); ++k)
		++d.index;
	return distance(d.index);
}

DriverInput roadDriverStep(RoadDriver& d, const char*& handBack)
{
	handBack = nullptr;
	const int n = int(d.path.size());
	if (n < 2) {
		handBack = "No route";
		return {};
	}
	float body[16];
	simBodyTransform(body);
	const float x = body[12], z = body[14];
	const float flat = std::max(std::hypot(body[8], body[10]), 1e-3f), fx = body[8] / flat, fz = body[10] / flat;
	const SimStatus status = simStatus();
	const float v = status.speedKmh / 3.6f;
	if (status.manual && status.gear <= 0) // it only works the pedals (course.cpp's autopilot does the same)
		simShift(1 - status.gear);
	auto distance = [&](int i) { return std::hypot(d.path[size_t(i)].x - x, d.path[size_t(i)].z - z); };
	roadDriverTrack(d, x, z);

	// What it can't handle: hand back. ponytail: no punctures or faults are modelled, so none to hand back for yet.
	const RoadDriver::Point& here = d.path[size_t(d.index)];
	const RoadDriver::Point& on = d.path[size_t(std::min(d.index + 1, n - 1))];
	const float along = std::hypot(on.x - here.x, on.z - here.z) > 0.01f ? ((on.x - here.x) * fx + (on.z - here.z) * fz) / std::hypot(on.x - here.x, on.z - here.z) : 1.0f;
	d.stuckSteps = std::abs(v) < 0.5f && (d.nextStop >= int(d.stops.size()) || d.stops[size_t(d.nextStop)] > d.index + 3) ? d.stuckSteps + 1 : 0;
	if (d.index >= n - 4 && std::abs(v) < 0.5f)
		handBack = "Arrived";
	else if (body[5] < 0.5f || (along < 0.5f && v > 2.0f))
		handBack = "Unplanned situation: take over";
	else if (distance(d.index) > 6.0f)
		handBack = "Off the road: take over";
	else if (status.fuel < 0.1f * simParams().fuelTank)
		handBack = "Low fuel: take over";
	else if ((!status.engineRunning && (!status.engineOn || status.stalled)) || status.flooded)
		handBack = "Engine stopped: take over";
	else if (!status.engineRunning) // cranking (main.cpp starts a parked truck for it): wait on the brakes
		return {0.0f, 0.0f, 1.0f, 0.0f};
	else if (status.waterDepth > 0.3f)
		handBack = "Water on the road: take over";
	else if (d.stuckSteps > int(5.0f / kSimStep))
		handBack = "Stuck: take over";
	if (handBack)
		return {0.0f, 0.0f, 1.0f, 0.0f};

	// Progress to a fraction of a point: the index's point plus the truck's projection on to the metre after it (-1..1),
	// so what it aims at and the speed it reads ahead slide along the path. Read at whole points they stepped a metre at
	// a time, ~25 Hz at speed: the steering a staircase, and the cruise control's target too, flicking it between
	// throttle and brake.
	const float sx = on.x - here.x, sz = on.z - here.z, step = sx * sx + sz * sz;
	const float u = float(d.index) + (step > 1e-4f ? std::clamp(((x - here.x) * sx + (z - here.z) * sz) / step, -1.0f, 1.0f) : 0.0f);
	auto pathAt = [&](float s) { // the path at fractional point s
		s = std::clamp(s, 0.0f, float(n - 1));
		const int i = std::min(int(s), n - 2);
		const float f = s - float(i);
		const RoadDriver::Point& a = d.path[size_t(i)];
		const RoadDriver::Point& b = d.path[size_t(i + 1)];
		return RoadDriver::Point{a.x + f * (b.x - a.x), a.z + f * (b.z - a.z), a.kmh + f * (b.kmh - a.kmh)};
	};

	// Pure pursuit (course.cpp's): aim further ahead the faster it goes, steer the arc that reaches it.
	const float lookahead = 4.0f + 0.6f * std::max(v, 0.0f);
	const RoadDriver::Point aim = pathAt(u + lookahead);
	const float dx = aim.x - x, dz = aim.z - z;
	const float alpha = std::atan2(fz * dx - fx * dz, fx * dx + fz * dz);
	const float wheelAngle = std::atan(2.0f * simParams().wheelbase * std::sin(alpha) / lookahead);
	const float steer = std::clamp(-wheelAngle / (simParams().maxSteer * kPi / 180.0f), -1.0f, 1.0f);
	d.steer += std::clamp(steer - d.steer, -4.0f * kSimStep, 4.0f * kSimStep);

	// The speed a little ahead, under what still stops at the next stop sign and at the end at kBrakeAccel.
	float target = pathAt(u + 0.3f * std::max(v, 0.0f)).kmh / 3.6f;
	auto stopIn = [&](int at) { return std::sqrt(2.0f * kBrakeAccel * std::max(float(at) - u - 1.0f, 0.0f)); };
	target = std::min(target, stopIn(n - 1));
	if (d.nextStop < int(d.stops.size())) {
		const int stop = d.stops[size_t(d.nextStop)];
		target = std::min(target, stopIn(stop));
		if (d.index >= stop - 1 && std::abs(v) < 0.3f)
			d.held += kSimStep;
		if (d.held > kStopSeconds || d.index > stop + 5) { // made it, or rolled past
			++d.nextStop;
			d.held = 0.0f;
		}
	}
	DriverInput input;
	input.steer = d.steer;
	// Cruise control: proportional, plus a held throttle that integrates the error near the target (a proportional term
	// alone settled where its error paid for the drag: ~5 km/h under 120), not while far off it (accelerating, braking
	// for a bend), so it doesn't wind up and overshoot.
	const float error = target - v;
	if (std::abs(error) < 2.0f)
		d.hold = std::clamp(d.hold + 0.1f * error * kSimStep, 0.0f, 1.0f);
	// Over 0.5 m/s too fast it brakes, the throttle eased off as the brake comes on (by 1 m/s over: none, 0.2 brake), not
	// cut from ~0.4 to nothing with 0.2 of brake at once: holding a braking curve it sat on that edge and flicked across
	// it every step or two, a 20-30 Hz shudder.
	input.forward = std::clamp(d.hold + 0.35f * error, 0.0f, 1.0f) * std::clamp(2.0f * (error + 1.0f), 0.0f, 1.0f);
	input.brake = std::clamp(-0.4f * error - 0.2f, 0.0f, 1.0f);
	// Pulling away it doesn't floor it, as a driver doesn't: flat out in first a car without traction control (the
	// Corolla) lit its front tyres. A ceiling by road speed, not by wheelspin: easing off and back on as the tyres slip
	// and grip worked the auto box's shift map (light throttle changes up early, pressing on kicks it back down), hunting
	// between first and second. The box still shifts on what it wants: held at the ceiling up a climb, the part-throttle
	// map changed the Corolla up at 3200 into a second that couldn't hold the grade, and it hunted all the same.
	input.shiftDemand = input.forward;
	input.forward = std::min(input.forward, 0.6f + 0.4f * std::clamp((status.speedKmh - 40.0f) / 40.0f, 0.0f, 1.0f));
	if (target < 0.3f) { // stopping: firmly, a grade may be steep
		input.forward = 0.0f;
		input.brake = 1.0f;
	}
	return input;
}

float roadDriverRemaining(const RoadDriver& d)
{
	return std::max(float(d.path.size()) - 1.0f - float(d.index), 0.0f);
}

RoadDriver& roadAutopilot()
{
	static RoadDriver driver;
	return driver;
}
