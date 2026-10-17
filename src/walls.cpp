#include "walls.h"

#include "render.h"
#include "sim.h"
#include "world.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <thread>
#include <vector>

namespace
{
	constexpr float kStep = 2.0f;       // m between samples along a road
	constexpr float kReach = 10.0f;     // m past a road's edge to look for the lower road
	constexpr float kMinDrop = 1.5f;    // m: a step any less is left to the terrain's batter
	constexpr float kParapet = 0.9f;    // m of wall over the upper road
	constexpr float kThick = 0.35f;     // m: the wall's thickness
	constexpr float kDrawRange = 3000.0f;
	// Concrete, as the bridges': fs_lit's concrete block material (the alpha), weathered grey.
	constexpr uint32_t kConcrete = 0xa0969ca0u;

	// One sample where a road's edge stands over another road: on its side, the upper edge and the wall's line.
	struct Sample
	{
		bool wall = false;
		float ex, ez, top;    // the upper road's edge (a little past it) and its height there
		float wx, wz, bottom; // the wall's face, over the lower road's edge, and its foot
		float sx, sz;         // unit, from the upper road towards the lower
	};
	struct Strip
	{
		Mesh mesh;
		float min[3], max[3];
		uint32_t collider;
	};
	std::vector<Strip> s_strips;

	bool wanted(const RoadWay& w)
	{
		return !w.bridge && !w.tunnel
			&& (w.highway.starts_with("motorway") || w.highway.starts_with("trunk") || w.highway.starts_with("primary"));
	}

	// The step beside road e at (x, z) going (dx, dz), on side (+1 left of travel, -1 right).
	Sample probe(int e, float x, float z, float dx, float dz, float side)
	{
		Sample s;
		s.sx = side * dz, s.sz = side * -dx; // (dz, -dx) is the left of travel
		const float half = worldRoadHalfWidth(e);
		s.ex = x + s.sx * (half + 0.3f), s.ez = z + s.sz * (half + 0.3f);
		s.top = worldHeight(x + s.sx * (half - 0.3f), z + s.sz * (half - 0.3f));
		for (int k = 1; k * 0.5f <= kReach; ++k) {
			const float d = half + 0.5f * float(k), px = x + s.sx * d, pz = z + s.sz * d;
			const float h = worldHeight(px, pz);
			if (h > s.top + 0.5f)
				return s; // rising: a cutting, the other road's own wall to make
			// The foot of the step: fallen kMinDrop, on another road (whose shoulder may reach up the step itself), and
			// steeply (a gentle batter between them is the terrain's to draw).
			const float drop = s.top - h;
			if (drop < kMinDrop)
				continue;
			RoadPoint other;
			if (worldRoad(px, pz, 1.0f, nullptr, &other) < 0.5f || other.edge == e || drop < 0.6f * 0.5f * float(k))
				return s;
			// On down to where it stops falling: the wall stands at the foot, the whole batter behind it.
			float foot = d, low = h;
			for (int j = k + 1; 0.5f * float(j) <= kReach + 3.0f; ++j) {
				const float dj = half + 0.5f * float(j), hj = worldHeight(x + s.sx * dj, z + s.sz * dj);
				if (hj > low - 0.1f)
					break;
				foot = dj, low = hj;
			}
			s.wall = true;
			// A little past the foot and into the ground: the 1 m terrain's teeth along the step stay behind the face.
			s.wx = x + s.sx * (foot + 0.4f), s.wz = z + s.sz * (foot + 0.4f);
			s.bottom = low - 0.6f;
			return s;
		}
		return s;
	}

	void quad(std::vector<Vertex>& v, std::vector<uint32_t>& idx, const float a[3], const float b[3], const float c[3], const float d[3],
		const float n[3])
	{
		const uint32_t base = uint32_t(v.size());
		for (const float* p : {a, b, c, d})
			v.push_back({p[0], p[1], p[2], n[0], n[1], n[2], kConcrete});
		// Both windings: seen from either side (the culling's the scene's).
		idx.insert(idx.end(), {base, base + 1, base + 2, base, base + 2, base + 3, base, base + 2, base + 1, base, base + 3, base + 2});
	}

	// A run of samples on one side, as a wall with its parapet and the shoulder over the fill.
	void build(const std::vector<Sample>& run)
	{
		std::vector<Vertex> v;
		std::vector<uint32_t> idx;
		for (size_t i = 0; i + 1 < run.size(); ++i) {
			const Sample &a = run[i], &b = run[i + 1];
			const float top0 = a.top + kParapet, top1 = b.top + kParapet;
			const float n[3] = {a.sx, 0.0f, a.sz}, back[3] = {-a.sx, 0.0f, -a.sz}, up[3] = {0.0f, 1.0f, 0.0f};
			// The face, towards the lower road.
			const float f0[3] = {a.wx, a.bottom, a.wz}, f1[3] = {b.wx, b.bottom, b.wz}, f2[3] = {b.wx, top1, b.wz}, f3[3] = {a.wx, top0, a.wz};
			quad(v, idx, f0, f1, f2, f3, n);
			// The parapet's back, over the shoulder, and its top.
			const float bx0 = a.wx - a.sx * kThick, bz0 = a.wz - a.sz * kThick, bx1 = b.wx - b.sx * kThick, bz1 = b.wz - b.sz * kThick;
			const float k0[3] = {bx0, a.top, bz0}, k1[3] = {bx1, b.top, bz1}, k2[3] = {bx1, top1, bz1}, k3[3] = {bx0, top0, bz0};
			quad(v, idx, k1, k0, k3, k2, back);
			quad(v, idx, f3, f2, k2, k3, up);
			// The shoulder: level with the upper road from its edge to the parapet, over the fill's batter.
			const float s0[3] = {a.ex, a.top + 0.02f, a.ez}, s1[3] = {b.ex, b.top + 0.02f, b.ez};
			const float s2[3] = {bx1, b.top + 0.02f, bz1}, s3[3] = {bx0, a.top + 0.02f, bz0};
			quad(v, idx, s0, s1, s2, s3, up);
		}
		// The ends closed.
		for (const Sample* s : {&run.front(), &run.back()}) {
			const float tx = -s->sz, tz = s->sx; // along
			const float n[3] = {s == &run.front() ? -tx : tx, 0.0f, s == &run.front() ? -tz : tz};
			const float bx = s->wx - s->sx * kThick, bz = s->wz - s->sz * kThick;
			const float a[3] = {s->wx, s->bottom, s->wz}, b[3] = {bx, s->bottom, bz};
			const float c[3] = {bx, s->top + kParapet, bz}, d[3] = {s->wx, s->top + kParapet, s->wz};
			quad(v, idx, a, b, c, d, n);
		}
		Strip strip{meshCreate(v, idx), {1e9f, 1e9f, 1e9f}, {-1e9f, -1e9f, -1e9f}, 0};
		std::vector<float> xyz;
		for (const Vertex& p : v) {
			const float q[3] = {p.x, p.y, p.z};
			for (int k = 0; k < 3; ++k)
				strip.min[k] = std::min(strip.min[k], q[k]), strip.max[k] = std::max(strip.max[k], q[k]);
			xyz.insert(xyz.end(), {p.x, p.y, p.z});
		}
		// The collider: the one-sided half of the triangles (every other three of the twelve a quad has) is enough.
		std::vector<uint32_t> tris;
		for (size_t q = 0; q + 12 <= idx.size(); q += 12)
			tris.insert(tris.end(), idx.begin() + std::ptrdiff_t(q), idx.begin() + std::ptrdiff_t(q + 6));
		strip.collider = simAddMesh(xyz.data(), int(v.size()), tris.data(), int(tris.size() / 3), kTarmac);
		s_strips.push_back(strip);
	}
}

void wallsInit()
{
	wallsShutdown();
	const Roads& roads = worldRoads();
	if (roads.edges.empty())
		return;
	const auto start = std::chrono::steady_clock::now();
	// Each edge's samples, both sides, on every core (worldHeight and worldRoad are pure).
	std::vector<std::vector<Sample>> sides[2];
	sides[0].resize(roads.edges.size());
	sides[1].resize(roads.edges.size());
	std::atomic<size_t> next{0};
	auto work = [&] {
		for (size_t e; (e = next++) < roads.edges.size();) {
			const RoadEdge& edge = roads.edges[e];
			if (!wanted(roads.ways[size_t(edge.way)]))
				continue;
			const std::vector<float>& xz = edge.xz;
			for (size_t i = 0; i + 3 < xz.size(); i += 2) {
				const float dx = xz[i + 2] - xz[i], dz = xz[i + 3] - xz[i + 1], len = std::hypot(dx, dz);
				if (len < 1e-3f)
					continue;
				for (float t = 0.0f; t < len; t += kStep) {
					const float x = xz[i] + dx * t / len, z = xz[i + 1] + dz * t / len;
					for (int side = 0; side < 2; ++side)
						sides[side][e].push_back(probe(int(e), x, z, dx / len, dz / len, side ? -1.0f : 1.0f));
				}
			}
		}
	};
	std::vector<std::thread> pool;
	for (unsigned t = 1; t < std::max(2u, std::thread::hardware_concurrency()); ++t)
		pool.emplace_back(work);
	work();
	for (std::thread& t : pool)
		t.join();
	// Runs of three or more samples with a wall make one (a single sample is a junction's corner, not a retained ramp).
	for (int side = 0; side < 2; ++side)
		for (const std::vector<Sample>& samples : sides[side]) {
			std::vector<Sample> run;
			for (size_t i = 0; i <= samples.size(); ++i) {
				if (i < samples.size() && samples[i].wall) {
					run.push_back(samples[i]);
					continue;
				}
				if (run.size() >= 3)
					build(run);
				run.clear();
			}
		}
	std::fprintf(stderr, "walls: %zu retaining walls in %.0f ms\n", s_strips.size(),
		std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
}

void wallsShutdown()
{
	for (const Strip& s : s_strips)
		meshDestroy(s.mesh); // the colliders go with the physics world (main.cpp's simInit for the next map)
	s_strips.clear();
}

void wallsDraw(const float eye[3])
{
	float viewProj[16], planes[6][4];
	renderViewProj(viewProj);
	worldFrustumPlanes(viewProj, planes);
	const float model[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
	for (const Strip& s : s_strips) {
		if (worldBoxDistance(eye, s.min, s.max) > kDrawRange || !worldBoxInFrustum(planes, s.min, s.max))
			continue;
		const float centre[3] = {0.5f * (s.min[0] + s.max[0]), 0.5f * (s.min[1] + s.max[1]), 0.5f * (s.min[2] + s.max[2])};
		meshDraw(s.mesh, model, 1.0f, 0.0f, renderShadowMask(centre, 0.5f * std::hypot(s.max[0] - s.min[0], s.max[2] - s.min[2])), 1, 1e9f);
	}
}
