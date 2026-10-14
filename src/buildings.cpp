#include "buildings.h"
#include "render.h"
#include "sim.h"
#include "world.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <unordered_map>
#include <vector>

namespace
{
	constexpr float kPi = 3.14159265f;
	constexpr float kChunk = 256.0f;     // m: buildings merge into one mesh per chunk (by their centre)
	constexpr float kRange = 7000.0f;    // m: chunks built and drawn within this of the eye (a house is ~1 px there)
	constexpr float kDetail = 450.0f;    // m: the detailed mesh (windows, doors, eaves' undersides) within this
	constexpr float kColliders = 120.0f; // m: buildings with colliders round the truck
	constexpr int kUploadsPerFrame = 6;  // chunk meshes made a frame (a teleport would otherwise make hundreds)
	constexpr int kCollidersPerFrame = 32;
	constexpr float kFade = 500.0f;     // m: the near chunks fade out and the far town's boxes in over this, to kRange
	constexpr float kFarTile = 2048.0f; // m: the far town's boxes merge into one mesh per tile

	// A footprint's minimum-area bounding rectangle: centre, unit long axis (ux, uz), half length and width,
	// and how much of it the footprint fills (a rectangle ~1, an L ~0.75, a round tank 0.79).
	struct Box
	{
		float cx, cz, ux, uz, halfL, halfW, fill;
	};

	struct Chunk
	{
		int cx, cz;
		std::vector<uint32_t> ids;     // worldBuildings() indices
		float min[3], max[3];          // world box, for culling and range
		std::atomic<int> state{0};     // 0 not wanted, 1 building on the pool, 2 built (CPU), 3 on the GPU
		std::vector<Vertex> verts[2];  // detailed, plain
		std::vector<uint32_t> indices[2];
		Mesh mesh[2] = {{BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE}, {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE}};
	};
}

static std::vector<Box> s_boxes; // per building
static std::unordered_map<uint64_t, std::unique_ptr<Chunk>> s_chunks;
static std::unordered_map<uint32_t, uint32_t> s_bodies; // building -> Jolt body, near the truck
// The far town past kRange: every building one plain box, so Prince Albert still reads from Die Top (15 km).
struct FarTile
{
	float x0, z0; // its corner, the mesh's origin
	float min[3], max[3];
	Mesh mesh;
};
static std::vector<FarTile> s_far;
static bool s_loading;
static char s_stats[96];
static int s_pending;

static uint32_t hash(uint32_t a, uint32_t salt)
{
	uint32_t h = a * 73856093u ^ salt * 83492791u;
	h ^= h >> 13;
	h *= 0x5bd1e995u;
	h ^= h >> 15;
	return h;
}

static float random01(uint32_t a, uint32_t salt)
{
	return float(hash(a, salt) & 0xffffff) / float(0x1000000);
}

static Box boundingBox(const Building& b)
{
	const size_t n = b.xz.size() / 2;
	float area = 0.0f;
	for (size_t i = 0, j = n - 1; i < n; j = i++)
		area += b.xz[2 * j] * b.xz[2 * i + 1] - b.xz[2 * i] * b.xz[2 * j + 1];
	area = 0.5f * std::abs(area);
	// The best rectangle has a side along one of the hull's edges; the footprint's own edges are close enough
	// (ponytail: a concave footprint's hull edge can be missed; its rectangle is then a little big).
	Box best{0, 0, 1, 0, 0, 0, 0};
	float bestArea = FLT_MAX;
	for (size_t i = 0, j = n - 1; i < n; j = i++) {
		float ux = b.xz[2 * i] - b.xz[2 * j], uz = b.xz[2 * i + 1] - b.xz[2 * j + 1];
		const float len = std::hypot(ux, uz);
		if (len < 0.3f)
			continue;
		ux /= len, uz /= len;
		float u0 = FLT_MAX, u1 = -FLT_MAX, v0 = FLT_MAX, v1 = -FLT_MAX;
		for (size_t k = 0; k < n; ++k) {
			const float u = b.xz[2 * k] * ux + b.xz[2 * k + 1] * uz, v = -b.xz[2 * k] * uz + b.xz[2 * k + 1] * ux;
			u0 = std::min(u0, u), u1 = std::max(u1, u), v0 = std::min(v0, v), v1 = std::max(v1, v);
		}
		if ((u1 - u0) * (v1 - v0) < bestArea) {
			bestArea = (u1 - u0) * (v1 - v0);
			const float u = 0.5f * (u0 + u1), v = 0.5f * (v0 + v1);
			best = {u * ux - v * uz, u * uz + v * ux, ux, uz, 0.5f * (u1 - u0), 0.5f * (v1 - v0), 0.0f};
			if (best.halfW > best.halfL) // the long axis first
				best = {best.cx, best.cz, -uz, ux, best.halfW, best.halfL, 0.0f};
		}
	}
	best.fill = area / std::max(4.0f * best.halfL * best.halfW, 1e-3f);
	return best;
}

// ---- geometry: vertex-coloured, flat-shaded, relative to the chunk's corner ----

namespace
{
	struct V3
	{
		float x, y, z;
	};
	V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
	V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
	V3 operator*(V3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
	V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
	float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

	uint32_t abgr(int r, int g, int b, int a = 255) { return uint32_t(a) << 24 | uint32_t(b) << 16 | uint32_t(g) << 8 | uint32_t(r); }
	// The vertex alpha is fs_lit's material for buildings: 0 a lit window, 128 corrugated iron, 255 plaster (and glass).
	uint32_t iron(uint32_t colour) { return (colour & 0xffffffu) | 128u << 24; }
	// a's rgb t of the way to b's, a's alpha.
	uint32_t blend(uint32_t a, uint32_t b, float t)
	{
		int out[3];
		for (int k = 0; k < 3; ++k)
			out[k] = int((1.0f - t) * float(a >> (8 * k) & 0xffu) + t * float(b >> (8 * k) & 0xffu));
		return abgr(out[0], out[1], out[2], int(a >> 24));
	}

	struct Geo
	{
		std::vector<Vertex>& v;
		std::vector<uint32_t>& i;
		V3 origin; // the chunk's corner
		// A flat polygon (a fan, convex) facing out (its normal towards `out`), wound counter-clockwise seen from there.
		void face(std::initializer_list<V3> points, V3 out, uint32_t colour)
		{
			const V3* p = points.begin();
			const size_t n = points.size();
			V3 normal = cross(p[1] - p[0], p[n - 1] - p[0]);
			if (n > 3 && dot(normal, normal) < 1e-8f)
				normal = cross(p[2] - p[1], p[0] - p[1]);
			const bool flip = dot(normal, out) < 0.0f;
			normal = normal * ((flip ? -1.0f : 1.0f) / std::max(std::sqrt(dot(normal, normal)), 1e-6f));
			const uint32_t first = uint32_t(v.size());
			for (size_t k = 0; k < n; ++k) {
				const V3 q = p[k] - origin;
				v.push_back({q.x, q.y, q.z, normal.x, normal.y, normal.z, colour});
			}
			for (uint32_t k = 1; k + 1 < n; ++k)
				i.insert(i.end(), flip ? std::initializer_list<uint32_t>{first, first + k + 1, first + k} : std::initializer_list<uint32_t>{first, first + k, first + k + 1});
		}
	};

	// Ear clipping of a simple polygon (x, z pairs), for flat roofs. ponytail: O(n^3) worst case, footprints are small.
	std::vector<uint32_t> triangulate(const std::vector<float>& xz)
	{
		const size_t n = xz.size() / 2;
		std::vector<uint32_t> left(n), out;
		for (size_t k = 0; k < n; ++k)
			left[k] = uint32_t(k);
		float area = 0.0f;
		for (size_t a = 0, b = n - 1; a < n; b = a++)
			area += xz[2 * b] * xz[2 * a + 1] - xz[2 * a] * xz[2 * b + 1];
		const float sign = area > 0.0f ? 1.0f : -1.0f;
		auto crossAt = [&](uint32_t a, uint32_t b, uint32_t c) {
			return sign * ((xz[2 * b] - xz[2 * a]) * (xz[2 * c + 1] - xz[2 * a + 1]) - (xz[2 * b + 1] - xz[2 * a + 1]) * (xz[2 * c] - xz[2 * a]));
		};
		while (left.size() > 3) {
			bool clipped = false;
			for (size_t k = 0; k < left.size() && !clipped; ++k) {
				const uint32_t a = left[(k + left.size() - 1) % left.size()], b = left[k], c = left[(k + 1) % left.size()];
				if (crossAt(a, b, c) <= 0.0f)
					continue; // reflex
				bool empty = true;
				for (const uint32_t p : left)
					if (p != a && p != b && p != c && crossAt(a, b, p) > 0.0f && crossAt(b, c, p) > 0.0f && crossAt(c, a, p) > 0.0f)
						empty = false;
				if (empty) {
					out.insert(out.end(), {a, b, c});
					left.erase(left.begin() + long(k));
					clipped = true;
				}
			}
			if (!clipped)
				break; // self-intersecting: leave the rest open
		}
		if (left.size() == 3)
			out.insert(out.end(), {left[0], left[1], left[2]});
		return out;
	}
}

// Karoo town: whitewashed and cream plaster, corrugated iron roofs (galvanised grey, some red oxide or green),
// sheds all iron. sRGB.
static uint32_t wallColour(uint32_t id)
{
	static const int kWalls[][3] = {{238, 236, 228}, {240, 238, 232}, {232, 222, 196}, {236, 226, 186}, {224, 222, 214}, {220, 190, 150},
		{226, 200, 190}, {244, 242, 236}};
	const int* c = kWalls[hash(id, 11) % 8];
	return abgr(c[0], c[1], c[2]);
}

static uint32_t roofColour(uint32_t id, bool shed)
{
	static const int kRoofs[][3] = {{150, 154, 156}, {128, 132, 134}, {165, 168, 168}, {96, 100, 102}, {140, 62, 46}, {120, 58, 44},
		{66, 98, 70}, {150, 154, 156}};
	const int* c = kRoofs[shed ? hash(id, 12) % 4 : hash(id, 12) % 8];
	return abgr(c[0], c[1], c[2]);
}

// One building's walls, roof and (detailed) windows and door.
static void buildOne(uint32_t id, const Building& b, const Box& box, bool detailed, Geo& g)
{
	const float y0 = b.base - 0.6f; // into the ground a little, under the levelled apron's bumps
	const bool shed = b.kind == Building::kShed, tank = b.kind == Building::kTank, church = b.kind == Building::kChurch;
	const float area = 4.0f * box.halfL * box.halfW * box.fill;
	const float storey = b.kind == Building::kShop ? 3.8f : 3.4f;
	const float wallH = tank ? 2.6f : church ? 7.5f : shed ? 3.0f + std::clamp(std::sqrt(area) * 0.12f, 0.0f, 3.0f) : storey * float(b.levels);
	const float top = b.base + wallH;
	const uint32_t wall = shed ? iron(random01(id, 13) < 0.7f ? abgr(168, 170, 170) : abgr(132, 96, 70)) : tank ? iron(abgr(170, 166, 158)) : wallColour(id);
	const uint32_t roof = iron(roofColour(id, shed));
	const V3 up{0, 1, 0};
	// Walls: the rectangle when the footprint is about one (so the pitched roof fits), else the footprint itself;
	// a church always (a cross-shaped nave as its long box, ponytail: no transepts).
	const bool rect = (box.fill > 0.8f || church) && !tank;
	std::vector<float> ring;
	if (rect) {
		const float vx = -box.uz, vz = box.ux;
		for (const auto [su, sv] : {std::pair{-1.0f, -1.0f}, {1.0f, -1.0f}, {1.0f, 1.0f}, {-1.0f, 1.0f}})
			ring.insert(ring.end(), {box.cx + su * box.halfL * box.ux + sv * box.halfW * vx, box.cz + su * box.halfL * box.uz + sv * box.halfW * vz});
	} else {
		ring = b.xz;
	}
	const size_t n = ring.size() / 2;
	float cx = 0.0f, cz = 0.0f;
	for (size_t k = 0; k < n; ++k)
		cx += ring[2 * k] / float(n), cz += ring[2 * k + 1] / float(n);
	float longest = 0.0f;
	size_t door = 0;
	for (size_t k = 0; k < n; ++k) {
		const size_t m = (k + 1) % n;
		const float len = std::hypot(ring[2 * m] - ring[2 * k], ring[2 * m + 1] - ring[2 * k + 1]);
		if (len > longest)
			longest = len, door = k;
	}
	for (size_t k = 0; k < n; ++k) {
		const size_t m = (k + 1) % n;
		const V3 a{ring[2 * k], y0, ring[2 * k + 1]}, c{ring[2 * m], y0, ring[2 * m + 1]};
		const float len = std::hypot(c.x - a.x, c.z - a.z);
		if (len < 0.05f)
			continue;
		// Out: away from the footprint's middle (exact for a rectangle, near enough for the rest).
		V3 out{(c.z - a.z) / len, 0.0f, -(c.x - a.x) / len};
		const V3 mid{0.5f * (a.x + c.x) - cx, 0.0f, 0.5f * (a.z + c.z) - cz};
		if (dot(out, mid) < 0.0f)
			out = out * -1.0f;
		if (shed || tank) {
			g.face({a, c, {c.x, top, c.z}, {a.x, top, a.z}}, out, wall);
		} else { // a dirty band at the foot: dark at the bottom (under the ground), clean 0.7 m up
			const float band = b.base + 0.7f;
			g.face({a, c, {c.x, band, c.z}, {a.x, band, a.z}}, out, wall);
			// a and c (face() keeps their order) get the dust splashed up from the yard, an ochre-brown wash.
			g.v[g.v.size() - 4].abgr = g.v[g.v.size() - 3].abgr = blend(wall, abgr(150, 118, 86), 0.55f);
			g.face({{a.x, band, a.z}, {c.x, band, c.z}, {c.x, top, c.z}, {a.x, top, a.z}}, out, wall);
		}
		if (!detailed || shed || tank)
			continue;
		// Windows a storey, ~3.2 m apart, 0.9 x 1.5 m, 0.9 m up; the longest wall's middle one is the door. Some
		// lit at night (alpha 0: fs_lit's lamplight), the rest dark glass.
		const V3 along{(c.x - a.x) / len, 0.0f, (c.z - a.z) / len};
		const int count = int((len - 0.8f) / 3.2f);
		for (int s = 0; s < (church ? 1 : b.levels); ++s)
			for (int w = 0; w < count; ++w) {
				const bool isDoor = s == 0 && k == door && w == count / 2;
				const float at = (float(w) + 0.5f) * len / float(count), halfW = isDoor ? 0.55f : church ? 0.6f : 0.45f;
				const float sill = b.base + float(s) * storey + (isDoor ? 0.05f : 0.9f), h = isDoor ? 2.1f : church ? 3.5f : 1.5f;
				const V3 p = a + along * at + out * 0.04f;
				const bool lit = !isDoor && random01(id * 64u + uint32_t(k * 8 + w), 14) < 0.45f;
				const uint32_t colour = isDoor ? (random01(id, 15) < 0.5f ? abgr(92, 58, 36) : abgr(52, 78, 62)) : abgr(38, 44, 52, lit ? 0 : 255);
				const V3 p0 = p - along * halfW, p1 = p + along * halfW;
				g.face({{p0.x, sill, p0.z}, {p1.x, sill, p1.z}, {p1.x, sill + h, p1.z}, {p0.x, sill + h, p0.z}}, out, colour);
			}
	}
	// Roof.
	const bool flat = !rect || (b.kind == Building::kShop && random01(id, 16) < 0.4f) || random01(id, 17) < 0.06f;
	if (flat) {
		std::vector<V3> cap;
		for (size_t k = 0; k < n; ++k)
			cap.push_back({ring[2 * k], top, ring[2 * k + 1]});
		const std::vector<uint32_t> tris = rect ? std::vector<uint32_t>{0, 1, 2, 0, 2, 3} : triangulate(ring);
		const uint32_t colour = tank ? iron(abgr(150, 146, 140)) : roof;
		for (size_t t = 0; t + 2 < tris.size(); t += 3)
			g.face({cap[tris[t]], cap[tris[t + 1]], cap[tris[t + 2]]}, up, colour);
		return;
	}
	// Pitched: a gable or (a third of the houses) hipped roof along the long axis, eaves 0.4 m out; low on
	// sheds, steep on the church; the ridge no more than 4.5 m up (big sheds' roofs flatten).
	const float o = detailed ? 0.4f : 0.2f;
	float pitch = shed ? 10.0f : church ? 42.0f : b.kind == Building::kShop ? 18.0f : 20.0f + 15.0f * random01(id, 18);
	float t = std::tan(pitch * kPi / 180.0f);
	t = std::min(t, (church ? 9.0f : 4.5f) / box.halfW);
	const V3 u{box.ux, 0.0f, box.uz}, v{-box.uz, 0.0f, box.ux}, centre{box.cx, 0.0f, box.cz};
	auto at = [&](float su, float sv, float y) { const V3 p = centre + u * su + v * sv; return V3{p.x, y, p.z}; };
	const float L = box.halfL, W = box.halfW, eave = top - o * t, ridge = top + W * t;
	const bool hipped = !church && !shed && random01(id, 19) < 0.35f && L > W;
	const float r = hipped ? L - W : L + o; // the ridge's half length
	auto slope = [&](std::initializer_list<V3> points, float side) {
		const V3 out = v * side + up;
		g.face(points, out, roof);
		if (detailed) // the eaves' underside, seen from the street
			g.face(points, out * -1.0f, iron(abgr(110, 108, 104)));
	};
	for (const float side : {-1.0f, 1.0f})
		slope({at(-(L + o), side * (W + o), eave), at(L + o, side * (W + o), eave), at(r, 0.0f, ridge), at(-r, 0.0f, ridge)}, side);
	for (const float end : {-1.0f, 1.0f}) {
		if (hipped) {
			const V3 out = u * end + up;
			g.face({at(end * (L + o), -(W + o), eave), at(end * (L + o), W + o, eave), at(end * r, 0.0f, ridge)}, out, roof);
			if (detailed)
				g.face({at(end * (L + o), -(W + o), eave), at(end * (L + o), W + o, eave), at(end * r, 0.0f, ridge)}, out * -1.0f, iron(abgr(110, 108, 104)));
		} else { // the gable end, plastered
			g.face({at(end * L, -W, top), at(end * L, W, top), at(end * L, 0.0f, ridge)}, u * end, wall);
		}
	}
	if (church) { // NG Kerk: a square tower at one end, a spire on it
		// At the end nearer a road (its frame within reach), else the +u one.
		const float s = std::min(0.55f * W, 2.8f), tower = b.base + 21.0f, spire = b.base + 34.0f;
		float end = 1.0f, nearest = FLT_MAX;
		for (const float e : {1.0f, -1.0f}) {
			RoadPoint rp;
			const V3 p = centre + u * (e * L);
			worldRoad(p.x, p.z, 1.0f, nullptr, &rp);
			if (rp.edge >= 0 && std::abs(rp.across) < nearest)
				nearest = std::abs(rp.across), end = e;
		}
		const V3 c = centre + u * (end * (L - s));
		const V3 corners[4] = {c + u * -s + v * -s, c + u * s + v * -s, c + u * s + v * s, c + u * -s + v * s};
		for (int k = 0; k < 4; ++k) {
			const V3 a = corners[k], d = corners[(k + 1) % 4];
			const V3 out = (a + d) * 0.5f - c;
			g.face({{a.x, y0, a.z}, {d.x, y0, d.z}, {d.x, tower, d.z}, {a.x, tower, a.z}}, out, wall);
			g.face({{a.x, tower, a.z}, {d.x, tower, d.z}, {c.x, spire, c.z}}, out + up * 0.1f, iron(abgr(70, 72, 76)));
		}
	}
}

static void buildChunk(Chunk& c)
{
	const std::vector<Building>& all = worldBuildings();
	for (int lod = 0; lod < 2; ++lod) {
		Geo g{c.verts[lod], c.indices[lod], {c.min[0], 0.0f, c.min[2]}};
		for (const uint32_t id : c.ids)
			buildOne(id, all[id], s_boxes[id], lod == 0, g);
	}
	c.state.store(2, std::memory_order_release);
}

void buildingsInit()
{
	const std::vector<Building>& all = worldBuildings();
	s_boxes.resize(all.size());
	for (size_t k = 0; k < all.size(); ++k) {
		const Building& b = all[k];
		s_boxes[k] = boundingBox(b);
		const int cx = int(std::floor(s_boxes[k].cx / kChunk)), cz = int(std::floor(s_boxes[k].cz / kChunk));
		std::unique_ptr<Chunk>& slot = s_chunks[uint64_t(uint32_t(cx)) << 32 | uint32_t(cz)];
		if (!slot) {
			slot = std::make_unique<Chunk>();
			slot->cx = cx, slot->cz = cz;
			slot->min[0] = slot->min[2] = FLT_MAX, slot->max[0] = slot->max[2] = slot->min[1] = -FLT_MAX;
			slot->min[1] = FLT_MAX, slot->max[1] = -FLT_MAX;
		}
		Chunk& c = *slot;
		c.ids.push_back(uint32_t(k));
		c.min[0] = std::min(c.min[0], b.minX - 1.0f), c.max[0] = std::max(c.max[0], b.maxX + 1.0f);
		c.min[2] = std::min(c.min[2], b.minZ - 1.0f), c.max[2] = std::max(c.max[2], b.maxZ + 1.0f);
		c.min[1] = std::min(c.min[1], b.base - 1.0f), c.max[1] = std::max(c.max[1], b.base + 35.0f);
	}
	// The far boxes: the footprint's rectangle a quarter bigger (a house is a pixel or less out there, and a
	// speck at all beats nothing), up to about the eaves and a bit, whitewashed walls, a top between the roof's
	// colour and the walls' (sunlit iron). ~10 triangles a building, made once.
	std::unordered_map<uint64_t, std::pair<std::vector<Vertex>, std::vector<uint32_t>>> tiles;
	for (size_t k = 0; k < all.size(); ++k) {
		const Building& b = all[k];
		const Box& box = s_boxes[k];
		const int tx = int(std::floor(box.cx / kFarTile)), tz = int(std::floor(box.cz / kFarTile));
		auto& [verts, indices] = tiles[uint64_t(uint32_t(tx)) << 32 | uint32_t(tz)];
		Geo g{verts, indices, {float(tx) * kFarTile, 0.0f, float(tz) * kFarTile}};
		const uint32_t id = uint32_t(k), wall = wallColour(id);
		const float y0 = b.base - 0.6f;
		const float top = b.base + (b.kind == Building::kChurch ? 12.0f : b.kind == Building::kShed ? 4.0f : 3.4f * float(b.levels) + 1.2f);
		const V3 u{box.ux * 1.25f * box.halfL, 0.0f, box.uz * 1.25f * box.halfL}, v{-box.uz * 1.25f * box.halfW, 0.0f, box.ux * 1.25f * box.halfW};
		const V3 c{box.cx, 0.0f, box.cz};
		V3 corner[4] = {c - u - v, c + u - v, c + u + v, c - u + v};
		for (int e = 0; e < 4; ++e) {
			const V3 p = corner[e], q = corner[(e + 1) % 4];
			g.face({{p.x, y0, p.z}, {q.x, y0, q.z}, {q.x, top, q.z}, {p.x, top, p.z}}, (p + q) * 0.5f - c, wall);
		}
		g.face({{corner[0].x, top, corner[0].z}, {corner[1].x, top, corner[1].z}, {corner[2].x, top, corner[2].z}, {corner[3].x, top, corner[3].z}},
			{0.0f, 1.0f, 0.0f}, blend(roofColour(id, b.kind == Building::kShed), wall, 0.5f));
	}
	for (auto& [key, tile] : tiles) {
		FarTile f{float(int32_t(key >> 32)) * kFarTile, float(int32_t(key & 0xffffffffu)) * kFarTile, {FLT_MAX, FLT_MAX, FLT_MAX},
			{-FLT_MAX, -FLT_MAX, -FLT_MAX}, meshCreate(tile.first, tile.second)};
		for (const Vertex& vert : tile.first) {
			const float p[3] = {vert.x + f.x0, vert.y, vert.z + f.z0};
			for (int a = 0; a < 3; ++a)
				f.min[a] = std::min(f.min[a], p[a]), f.max[a] = std::max(f.max[a], p[a]);
		}
		s_far.push_back(f);
	}
	std::fprintf(stderr, "buildings: %zu in %zu chunks, %zu far tiles\n", all.size(), s_chunks.size(), s_far.size());
}

static void dropMeshes(Chunk& c)
{
	for (Mesh& m : c.mesh)
		if (bgfx::isValid(m.vb)) {
			meshDestroy(m);
			m = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE};
		}
}

void buildingsShutdown()
{
	worldPoolDrain();
	for (auto& [key, c] : s_chunks)
		dropMeshes(*c);
	for (FarTile& f : s_far)
		meshDestroy(f.mesh);
	s_far.clear();
	for (const auto& [id, body] : s_bodies)
		simRemoveStatic(body);
	s_bodies.clear();
	s_chunks.clear();
	s_boxes.clear();
}

void buildingsSetLoading(bool loading)
{
	s_loading = loading;
}

static float boxDistance2d(const float p[3], const float min[3], const float max[3])
{
	const float dx = std::max({min[0] - p[0], p[0] - max[0], 0.0f}), dz = std::max({min[2] - p[2], p[2] - max[2], 0.0f});
	return std::sqrt(dx * dx + dz * dz);
}

void buildingsDraw(const float eye[3], const float focus[3], float glow)
{
	if (s_chunks.empty())
		return;
	float viewProj[16], planes[6][4];
	renderViewProj(viewProj);
	worldFrustumPlanes(viewProj, planes);
	int uploads = s_loading ? INT32_MAX : kUploadsPerFrame, drawn = 0, chunks = 0;
	s_pending = 0;
	for (auto& [key, slot] : s_chunks) {
		Chunk& c = *slot;
		const float d = boxDistance2d(eye, c.min, c.max);
		int state = c.state.load(std::memory_order_acquire);
		if (d > kRange + 500.0f) { // well out of range: free it (a job in flight finishes first)
			if (state == 3 || state == 2) {
				dropMeshes(c);
				for (int lod = 0; lod < 2; ++lod)
					c.verts[lod] = {}, c.indices[lod] = {};
				c.state.store(0);
			}
			continue;
		}
		if (d > kRange)
			continue;
		if (state == 0) {
			c.state.store(1);
			Chunk* p = &c;
			worldPoolPush(3 + int(d / kChunk), [p] { buildChunk(*p); });
			state = 1;
		}
		if (state == 2 && uploads > 0) {
			--uploads;
			for (int lod = 0; lod < 2; ++lod) {
				if (!c.indices[lod].empty())
					c.mesh[lod] = meshCreate(c.verts[lod], c.indices[lod]);
				c.verts[lod] = {}, c.indices[lod] = {};
			}
			c.state.store(3);
			state = 3;
		}
		if (state != 3) {
			s_pending += d < 1500.0f;
			continue;
		}
		if (!worldBoxInFrustum(planes, c.min, c.max))
			continue;
		const int lod = d < kDetail ? 0 : 1;
		if (!bgfx::isValid(c.mesh[lod].vb))
			continue;
		const float centre[3] = {0.5f * (c.min[0] + c.max[0]), 0.5f * (c.min[1] + c.max[1]), 0.5f * (c.min[2] + c.max[2])};
		const float model[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, c.min[0], 0, c.min[2], 1};
		meshDraw(c.mesh[lod], model, 1.0f, glow, d < 600.0f ? renderShadowMask(centre, 0.5f * (c.max[0] - c.min[0]) + 20.0f) : 0, 1, kRange);
		++chunks;
		drawn += int(c.ids.size());
	}
	// The far town, where any of a tile lies past the start of the fade (fs_lit discards the boxes' pixels short of it).
	int far = 0;
	for (const FarTile& f : s_far) {
		float reach = 0.0f; // to the farthest corner, squared
		for (int a = 0; a < 3; ++a) {
			const float d = std::max(std::abs(f.min[a] - eye[a]), std::abs(f.max[a] - eye[a]));
			reach += d * d;
		}
		if (reach < (kRange - kFade) * (kRange - kFade) || !worldBoxInFrustum(planes, f.min, f.max))
			continue;
		const float model[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, f.x0, 0, f.z0, 1};
		meshDraw(f.mesh, model, 1.0f, 0.0f, 0, 2, kRange);
		++far;
	}
	// Colliders: boxes for the buildings near the truck, the chunks round it (3 x 3), a budget a frame.
	int budget = s_loading ? INT32_MAX : kCollidersPerFrame;
	const std::vector<Building>& all = worldBuildings();
	for (auto it = s_bodies.begin(); it != s_bodies.end() && budget > 0;) {
		const Box& b = s_boxes[it->first];
		if (std::hypot(b.cx - focus[0], b.cz - focus[2]) > kColliders + 30.0f) {
			simRemoveStatic(it->second);
			it = s_bodies.erase(it);
			--budget;
		} else {
			++it;
		}
	}
	const int fx = int(std::floor(focus[0] / kChunk)), fz = int(std::floor(focus[2] / kChunk));
	for (int j = -1; j <= 1; ++j)
		for (int i = -1; i <= 1; ++i) {
			const auto found = s_chunks.find(uint64_t(uint32_t(fx + i)) << 32 | uint32_t(fz + j));
			if (found == s_chunks.end())
				continue;
			for (const uint32_t id : found->second->ids) {
				const Box& b = s_boxes[id];
				if (s_bodies.count(id) || std::hypot(b.cx - focus[0], b.cz - focus[2]) > kColliders)
					continue;
				if (budget <= 0) {
					++s_pending;
					continue;
				}
				const Building& bd = all[id];
				const float height = bd.kind == Building::kChurch ? 34.0f : 3.8f * float(bd.levels) + b.halfW;
				s_bodies[id] = simAddBox(b.cx, b.cz, std::atan2(-b.uz, b.ux) * 180.0f / kPi, b.halfL, b.halfW, bd.base - 1.0f, height + 1.0f);
				--budget;
			}
		}
	std::snprintf(s_stats, sizeof(s_stats), "buildings %d in %d chunks, %d far tiles, %zu colliders, glow %.2f", drawn, chunks, far, s_bodies.size(), glow);
}

const char* buildingsStats()
{
	return s_stats;
}

int buildingsPending()
{
	return s_pending;
}
