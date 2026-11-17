#include "buildings.h"
#include "render.h"
#include "settings.h"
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
	constexpr float kDetailBase = 450.0f; // m: the detailed mesh (windows, doors, eaves' undersides) within this, times the preset's scale
	constexpr float kCloseBase = 150.0f;  // m: the close mesh (frames, sills, fascias, gutters) within this of a chunk, times the scale
	constexpr float kColliders = 120.0f; // m: buildings with colliders round the truck
	constexpr int kUploadsPerFrame = 6;  // chunk meshes made a frame (a teleport would otherwise make hundreds)
	constexpr int kCollidersPerFrame = 32;
	constexpr float kFade = 500.0f;     // m: the near chunks fade out and the far town's boxes in over this, to s_range
	constexpr float kFarTile = 2048.0f; // m: the far town's boxes merge into one mesh per tile
	constexpr float kSpeck = 200.0f;    // a city's far box is drawn out to its halfL + halfW times this (~4.5 px across at 1080p)
	constexpr float kTownRange = 7000.0f; // m: the buildings' range on a map of towns (MapInfo's default); a city's is shorter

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
		// The close mesh (kClose): made only for the chunks round the eye, its own state as above.
		std::atomic<int> closeState{0};
		std::vector<Vertex> closeVerts;
		std::vector<uint32_t> closeIndices;
		Mesh closeMesh = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE};
	};
}

static std::vector<Box> s_boxes; // per building
static std::unordered_map<uint64_t, std::unique_ptr<Chunk>> s_chunks;
static std::unordered_map<uint32_t, uint32_t> s_bodies; // building -> Jolt body, near the truck
// The far town past the range: every building one plain box, so Prince Albert still reads from Die Top (15 km).
// Built on the pool like the chunks, within the far plane (the cape's 1.2 M boxes all at once were ~800 MB).
struct FarTile
{
	float x0, z0; // its corner, the mesh's origin
	float min[3], max[3];
	std::vector<uint32_t> ids; // biggest first (halfL + halfW), so a distant tile draws the first few only
	std::vector<float> sizes;  // their halfL + halfW, m
	std::atomic<int> state{0}; // as Chunk's
	std::vector<Vertex> verts;
	std::vector<uint32_t> indices;
	Mesh mesh = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE};
};
static std::vector<std::unique_ptr<FarTile>> s_far;
static float s_range = kTownRange; // m: chunks built and drawn within this of the eye (worldMap().buildingRange)
static bool s_loading;
static char s_stats[160];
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
	// The vertex alpha is fs_lit's material for buildings, in steps of 32: 0 a lit window, 32 plain (glass, doors,
	// trim), 64 dark glass behind burglar bars, 96 face brick, 128 corrugated iron, 160 concrete block, 192 roof tile,
	// 224 a lit window behind bars, 255 plaster.
	enum Material : uint32_t { kLit = 0, kPlain = 32, kBarred = 64, kBrick = 96, kIron = 128, kBlock = 160, kTile = 192, kLitBarred = 224,
		kPlaster = 255 };
	uint32_t material(uint32_t colour, Material m) { return (colour & 0xffffffu) | uint32_t(m) << 24; }
	uint32_t iron(uint32_t colour) { return material(colour, kIron); }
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
		// A box round c, x and z unit and level (z out from what it stands against: no back face unless asked), half
		// sizes hx, hy (up), hz; without its underside when it sits on something.
		void block(V3 c, V3 x, V3 z, float hx, float hy, float hz, uint32_t colour, bool underside = true, bool back = false)
		{
			const V3 y{0.0f, 1.0f, 0.0f};
			auto p = [&](float sx, float sy, float sz) { return c + x * (sx * hx) + y * (sy * hy) + z * (sz * hz); };
			face({p(-1, -1, 1), p(1, -1, 1), p(1, 1, 1), p(-1, 1, 1)}, z, colour);
			if (back)
				face({p(-1, -1, -1), p(1, -1, -1), p(1, 1, -1), p(-1, 1, -1)}, z * -1.0f, colour);
			face({p(-1, 1, -1), p(-1, 1, 1), p(1, 1, 1), p(1, 1, -1)}, y, colour);
			if (underside)
				face({p(-1, -1, -1), p(1, -1, -1), p(1, -1, 1), p(-1, -1, 1)}, y * -1.0f, colour);
			for (const float s : {-1.0f, 1.0f})
				face({p(s, -1, -1), p(s, -1, 1), p(s, 1, 1), p(s, 1, -1)}, x * s, colour);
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
// sheds all iron. sRGB. The Cape (worldMap().capePalette): suburbs of red, brown and buff face brick and white or
// cream plaster under terracotta, red-brown and charcoal concrete tile, some iron; the townships' small houses
// (under 40-70 m2, so a suburb's backyard rooms too) grey block and painted plaster under iron, some rusted or painted;
// the big blocks (over 250 m2: flats, the CBD) plaster under grey.
static bool township(uint32_t id, float area)
{
	return area < 40.0f + 30.0f * random01(id, 18);
}

static uint32_t wallColour(uint32_t id, float area)
{
	if (worldMap().englandPalette) { // red, brown and London-stock brick; Cotswold limestone; cream and white render
		static const int kWalls[][3] = {{150, 74, 54}, {122, 70, 52}, {176, 104, 72}, {196, 170, 124}, {214, 190, 142}, {200, 180, 136},
			{232, 222, 196}, {236, 234, 226}};
		const uint32_t k = hash(id, 11) % 8;
		return material(abgr(kWalls[k][0], kWalls[k][1], kWalls[k][2]), k < 4 ? kBrick : kPlaster);
	}
	if (worldMap().capePalette) {
		static const int kSuburb[][3] = {{156, 82, 60}, {128, 84, 64}, {200, 164, 120}, {118, 66, 52}, {238, 236, 228}, {234, 222, 192},
			{212, 210, 202}, {222, 200, 162}};
		static const int kTownship[][3] = {{150, 150, 146}, {168, 166, 160}, {128, 128, 126}, {214, 204, 170}, {168, 192, 186},
			{214, 176, 160}, {220, 196, 128}, {206, 204, 196}};
		// The suburbs' first four are face brick, the rest plaster; the townships' first three grey block.
		const bool small = township(id, area);
		const uint32_t k = small ? hash(id, 11) % 8 : area > 250.0f ? 4 + hash(id, 11) % 4 : hash(id, 11) % 8;
		const int* c = small ? kTownship[k] : kSuburb[k];
		return material(abgr(c[0], c[1], c[2]), small ? (k < 3 ? kBlock : kPlaster) : (k < 4 ? kBrick : kPlaster));
	}
	static const int kWalls[][3] = {{238, 236, 228}, {240, 238, 232}, {232, 222, 196}, {236, 226, 186}, {224, 222, 214}, {220, 190, 150},
		{226, 200, 190}, {244, 242, 236}};
	const int* c = kWalls[hash(id, 11) % 8];
	return abgr(c[0], c[1], c[2]);
}

// A city centre's office block or flats (OSM's height, tools/import_buildings.py "tall"): 7 storeys and up, flat-roofed,
// curtain-walled in bands of glass a storey.
static bool tower(const Building& b)
{
	return b.levels >= 7 && (b.kind == Building::kHouse || b.kind == Building::kShop);
}

// A tower's facade: pale concrete, sandstone, or grey-blue or dark glass.
static uint32_t towerColour(uint32_t id)
{
	static const int kFacades[][3] = {{196, 194, 186}, {178, 174, 166}, {204, 188, 156}, {104, 118, 132}, {76, 88, 102}, {150, 160, 168}};
	const uint32_t k = hash(id, 26) % 6;
	return material(abgr(kFacades[k][0], kFacades[k][1], kFacades[k][2]), k < 3 ? kPlaster : kPlain);
}

// A box's size for the far town's cut: half its rectangle's diagonal, or a tower's half height, whichever's more.
static float farSize(const Building& b, const Box& box)
{
	return std::max(box.halfL + box.halfW, tower(b) ? 1.75f * float(b.levels) : 0.0f);
}

// The roof's colour and material: iron, or a Cape house's tile; the Cape's shops, big blocks
// and the rest galvanised and grey, as sheds.
static uint32_t roofColour(uint32_t id, const Building& b, float area)
{
	const bool cape = worldMap().capePalette, shed = b.kind == Building::kShed || cape;
	if (worldMap().englandPalette && b.kind != Building::kShed) { // Welsh slate and red-brown clay tile
		static const int kRoofs[][3] = {{74, 78, 84}, {62, 64, 70}, {88, 90, 96}, {150, 82, 60}, {124, 70, 54}, {100, 62, 50}};
		const int* c = kRoofs[hash(id, 12) % 6];
		return material(abgr(c[0], c[1], c[2]), kTile);
	}
	if (cape && b.kind == Building::kHouse && area < 250.0f) {
		static const int kSuburb[][3] = {{156, 84, 60}, {126, 68, 52}, {92, 94, 98}, {98, 68, 56}, {70, 72, 76}, {116, 116, 114},
			{150, 154, 156}, {96, 98, 100}}; // the last two iron
		static const int kTownship[][3] = {{150, 154, 156}, {128, 132, 134}, {108, 110, 112}, {128, 80, 58}, {106, 68, 50}, {140, 62, 46},
			{66, 98, 70}, {64, 88, 118}};
		const uint32_t k = hash(id, 12) % 8;
		if (township(id, area))
			return iron(abgr(kTownship[k][0], kTownship[k][1], kTownship[k][2]));
		const uint32_t c = abgr(kSuburb[k][0], kSuburb[k][1], kSuburb[k][2]);
		return k >= 6 ? iron(c) : material(c, kTile);
	}
	static const int kRoofs[][3] = {{150, 154, 156}, {128, 132, 134}, {165, 168, 168}, {96, 100, 102}, {140, 62, 46}, {120, 58, 44},
		{66, 98, 70}, {150, 154, 156}};
	const int* c = kRoofs[shed ? hash(id, 12) % 4 : hash(id, 12) % 8];
	return iron(abgr(c[0], c[1], c[2]));
}

// The levels of detail: within kClose the windows and door framed with sills, the roof's fascia, gutters, bargeboards
// and ridge, a flat roof's parapet, a stoep; within kDetail windows, a door, burglar bars (fs_lit) and chimneys; past
// it the walls and roof alone.
enum Lod { kLodClose, kLodDetailed, kLodPlain };

// One building's walls, roof and (detailed) windows and door.
static void buildOne(uint32_t id, const Building& b, const Box& box, Lod lod, Geo& g)
{
	const bool detailed = lod != kLodPlain, close = lod == kLodClose;
	const float y0 = b.base - 0.6f; // into the ground a little, under the levelled apron's bumps
	const bool shed = b.kind == Building::kShed, tank = b.kind == Building::kTank, church = b.kind == Building::kChurch;
	const float area = 4.0f * box.halfL * box.halfW * box.fill;
	// Trim: white or charcoal frames, fascias and gutters (one per house); most of the Cape's windows barred, a
	// quarter of a Karoo town's.
	const uint32_t trim = material(random01(id, 20) < 0.6f ? abgr(226, 224, 218) : abgr(58, 60, 62), kPlain);
	const bool barred = random01(id, 21) < (worldMap().capePalette ? 0.75f : worldMap().englandPalette ? 0.0f : 0.25f);
	const bool tall = tower(b);
	const float storey = tall ? 3.5f : b.kind == Building::kShop ? 3.8f : 3.4f;
	const float wallH = tank ? 2.6f : church ? 7.5f : shed ? 3.0f + std::clamp(std::sqrt(area) * 0.12f, 0.0f, 3.0f) : storey * float(b.levels);
	const float top = b.base + wallH;
	const uint32_t wall = tall ? towerColour(id) : shed ? iron(random01(id, 13) < 0.7f ? abgr(168, 170, 170) : abgr(132, 96, 70)) : tank ? iron(abgr(170, 166, 158)) : wallColour(id, area);
	const uint32_t roof = roofColour(id, b, area);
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
	// Which way the ring winds (twice its signed area) says which side of every wall is out, whatever its shape.
	float winding = 0.0f;
	for (size_t k = 0, j = n - 1; k < n; j = k++)
		winding += ring[2 * j] * ring[2 * k + 1] - ring[2 * k] * ring[2 * j + 1];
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
		// Out by the ring's winding. Away from the footprint's middle, as it was, turned an L's or a U's inner walls
		// inside out, and culled they were missing: 88 % of the cape's non-rectangular buildings lost some.
		V3 out{(c.z - a.z) / len, 0.0f, -(c.x - a.x) / len};
		if (winding < 0.0f)
			out = out * -1.0f;
		if (tall) { // the facade, and a band of glass a storey, 1.6 m deep, along the whole wall; some lit at night
			g.face({a, c, {c.x, top, c.z}, {a.x, top, a.z}}, out, wall);
			const V3 along{(c.x - a.x) / len, 0.0f, (c.z - a.z) / len}, p0 = a + along * 0.3f + out * 0.04f, p1 = c - along * 0.3f + out * 0.04f;
			for (int s = 0; s < b.levels && len > 1.0f; ++s) {
				const float sill = b.base + float(s) * storey + 1.0f;
				const bool lit = random01(id * 128u + uint32_t(s * 8 + k % 8), 27) < 0.3f;
				g.face({{p0.x, sill, p0.z}, {p1.x, sill, p1.z}, {p1.x, sill + 1.6f, p1.z}, {p0.x, sill + 1.6f, p0.z}}, out,
					material(abgr(38, 46, 56), lit ? kLit : kPlain));
			}
			continue;
		}
		if (shed || tank || !detailed) { // the plain mesh (450 m on, the band ~1 px) without the band: the vertices are the cost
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
				const Material glass = lit ? (barred ? kLitBarred : kLit) : (barred ? kBarred : kPlain);
				const uint32_t colour = material(isDoor ? (random01(id, 15) < 0.5f ? abgr(92, 58, 36) : abgr(52, 78, 62)) : abgr(38, 44, 52), isDoor ? kPlain : glass);
				const V3 p0 = p - along * halfW, p1 = p + along * halfW;
				g.face({{p0.x, sill, p0.z}, {p1.x, sill, p1.z}, {p1.x, sill + h, p1.z}, {p0.x, sill + h, p0.z}}, out, colour);
				if (!close)
					continue;
				// The frame standing 6 cm proud of the wall round the glass (the door's on three sides), a bar up a
				// window's middle, and a sill under it reaching out 10 cm.
				const V3 wallAt{a.x + along.x * at, 0.0f, a.z + along.z * at}; // heights below are absolute
				const float fw = 0.035f, fd = 0.04f; // half the frame's width and depth
				const V3 mid = wallAt + out * fd;
				for (const float s : {-1.0f, 1.0f})
					g.block(mid + along * (s * (halfW + fw)) + V3{0, sill + 0.5f * h, 0}, along, out, fw, 0.5f * h + fw, fd, trim);
				g.block(mid + V3{0, sill + h + fw, 0}, along, out, halfW, fw, fd, trim);
				if (isDoor)
					continue;
				g.block(mid + V3{0, sill + 0.5f * h, 0}, along, out, 0.6f * fw, 0.5f * h, 0.7f * fd, trim);
				g.block(wallAt + out * 0.06f + V3{0, sill - 0.035f, 0}, along, out, halfW + 0.1f, 0.035f, 0.06f, material(abgr(196, 192, 184), kPlain));
			}
		// A stoep: a polished red or plain concrete slab before the door, on half the houses.
		if (close && k == door && b.kind == Building::kHouse && random01(id, 22) < 0.5f) {
			const float half = std::min(0.32f * len, 3.0f), depth = 0.8f;
			const V3 c0 = a + along * (0.5f * len) + out * depth;
			g.block({c0.x, b.base + 0.06f, c0.z}, along, out, half, 0.2f, depth, material(random01(id, 23) < 0.5f ? abgr(150, 62, 52) : abgr(176, 172, 164), kPlain), false);
		}
	}
	// Roof.
	const bool flat = tall || !rect || (b.kind == Building::kShop && random01(id, 16) < 0.4f) || random01(id, 17) < 0.06f;
	if (flat) {
		std::vector<V3> cap;
		for (size_t k = 0; k < n; ++k)
			cap.push_back({ring[2 * k], top, ring[2 * k + 1]});
		const std::vector<uint32_t> tris = rect ? std::vector<uint32_t>{0, 1, 2, 0, 2, 3} : triangulate(ring);
		const uint32_t colour = tank ? iron(abgr(150, 146, 140)) : tall ? material(abgr(150, 148, 142), kBlock) : roof;
		for (size_t t = 0; t + 2 < tris.size(); t += 3)
			g.face({cap[tris[t]], cap[tris[t + 1]], cap[tris[t + 2]]}, up, colour);
		if (close && !tank) // a parapet: the walls on 0.35 m, coped, 0.2 m thick
			for (size_t k = 0; k < n; ++k) {
				const size_t m = (k + 1) % n;
				const float len = std::hypot(ring[2 * m] - ring[2 * k], ring[2 * m + 1] - ring[2 * k + 1]);
				if (len < 0.05f)
					continue;
				V3 out{(ring[2 * m + 1] - ring[2 * k + 1]) / len, 0.0f, -(ring[2 * m] - ring[2 * k]) / len};
				if (winding < 0.0f)
					out = out * -1.0f;
				const V3 a{ring[2 * k], top, ring[2 * k + 1]}, c{ring[2 * m], top, ring[2 * m + 1]}, in = out * -0.2f, rise{0.0f, 0.35f, 0.0f};
				g.face({a, c, c + rise, a + rise}, out, wall);
				g.face({a + in, c + in, c + in + rise, a + in + rise}, out * -1.0f, wall);
				g.face({a + rise, c + rise, c + in + rise, a + in + rise}, up, material(abgr(204, 202, 196), kPlain));
			}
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
	if (close && !shed && !church) {
		// The eaves' fascia boards (0.2 m) and gutters along them; a gable's bargeboards up its edges; the ridge capped.
		const uint32_t gutter = material(random01(id, 25) < 0.5f ? abgr(214, 212, 206) : abgr(120, 122, 124), kPlain);
		const V3 drop{0.0f, -0.2f, 0.0f};
		auto eaves = [&](V3 p0, V3 p1, V3 out) {
			g.face({p0, p1, p1 + drop, p0 + drop}, out, trim);
			const V3 mid = (p0 + p1) * 0.5f + out * 0.06f + V3{0.0f, -0.16f, 0.0f};
			const V3 along = (p1 - p0) * (1.0f / std::max(std::sqrt(dot(p1 - p0, p1 - p0)), 1e-3f));
			g.block(mid, along, out, 0.5f * std::sqrt(dot(p1 - p0, p1 - p0)), 0.05f, 0.06f, gutter);
		};
		for (const float side : {-1.0f, 1.0f})
			eaves(at(-(L + o), side * (W + o), eave), at(L + o, side * (W + o), eave), v * side);
		for (const float end : {-1.0f, 1.0f}) {
			if (hipped) {
				eaves(at(end * (L + o), -(W + o), eave), at(end * (L + o), W + o, eave), u * end);
			} else {
				for (const float side : {-1.0f, 1.0f}) {
					const V3 p0 = at(end * (L + o), side * (W + o), eave), p1 = at(end * (L + o), 0.0f, ridge);
					g.face({p0, p1, p1 + drop, p0 + drop}, u * end, trim);
				}
			}
		}
		for (const float side : {-1.0f, 1.0f}) {
			const float y1 = ridge - 0.18f * t + 0.03f;
			g.face({at(-r, 0.0f, ridge + 0.06f), at(r, 0.0f, ridge + 0.06f), at(r, side * 0.18f, y1), at(-r, side * 0.18f, y1)}, v * side + up, roof);
		}
	}
	// A chimney on a third of the houses big enough, in the walls' brick or plaster, up through one slope.
	if (detailed && b.kind == Building::kHouse && L > 2.5f && random01(id, 24) < 0.35f) {
		const float su = (random01(id, 26) < 0.5f ? -0.5f : 0.5f) * L, sv = (random01(id, 27) < 0.5f ? -0.45f : 0.45f) * W;
		const float bottom = ridge - std::abs(sv) * t - 0.3f, crown = ridge + 0.7f;
		const V3 c0 = at(su, sv, 0.5f * (bottom + crown));
		g.block(c0, u, v, 0.32f, 0.5f * (crown - bottom), 0.32f, wall, false, true);
		g.block(at(su, sv, crown + 0.04f), u, v, 0.38f, 0.04f, 0.38f, material(abgr(90, 88, 84), kPlain), true, true);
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
			buildOne(id, all[id], s_boxes[id], lod == 0 ? kLodDetailed : kLodPlain, g);
	}
	c.state.store(2, std::memory_order_release);
}

static void buildClose(Chunk& c)
{
	const std::vector<Building>& all = worldBuildings();
	Geo g{c.closeVerts, c.closeIndices, {c.min[0], 0.0f, c.min[2]}};
	for (const uint32_t id : c.ids)
		buildOne(id, all[id], s_boxes[id], kLodClose, g);
	c.closeState.store(2, std::memory_order_release);
}

void buildingsInit()
{
	const std::vector<Building>& all = worldBuildings();
	s_range = worldMap().buildingRange;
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
		c.min[1] = std::min(c.min[1], b.base - 1.0f), c.max[1] = std::max(c.max[1], b.base + std::max(35.0f, 3.5f * float(b.levels) + 5.0f));
	}
	// The far tiles: which buildings, and their box (filled on the pool, buildFar).
	std::unordered_map<uint64_t, FarTile*> tiles;
	for (size_t k = 0; k < all.size(); ++k) {
		const Building& b = all[k];
		const Box& box = s_boxes[k];
		const int tx = int(std::floor(box.cx / kFarTile)), tz = int(std::floor(box.cz / kFarTile));
		FarTile*& f = tiles[uint64_t(uint32_t(tx)) << 32 | uint32_t(tz)];
		if (!f) {
			f = s_far.emplace_back(std::make_unique<FarTile>()).get();
			f->x0 = float(tx) * kFarTile, f->z0 = float(tz) * kFarTile;
			f->min[0] = f->min[1] = f->min[2] = FLT_MAX, f->max[0] = f->max[1] = f->max[2] = -FLT_MAX;
		}
		f->ids.push_back(uint32_t(k));
		const float r = 1.25f * (box.halfL + box.halfW);
		f->min[0] = std::min(f->min[0], box.cx - r), f->max[0] = std::max(f->max[0], box.cx + r);
		f->min[2] = std::min(f->min[2], box.cz - r), f->max[2] = std::max(f->max[2], box.cz + r);
		f->min[1] = std::min(f->min[1], b.base - 0.6f), f->max[1] = std::max(f->max[1], b.base + std::max(15.0f, 3.5f * float(b.levels) + 2.0f));
	}
	for (const auto& f : s_far) {
		auto size = [&](uint32_t id) { return farSize(all[id], s_boxes[id]); };
		std::stable_sort(f->ids.begin(), f->ids.end(), [&](uint32_t a, uint32_t b) { return size(a) > size(b); });
		for (const uint32_t id : f->ids)
			f->sizes.push_back(size(id));
		// A city's tile never draws a box nearer than the fade's start (buildingsDraw's kSpeck cut): keep only those
		// it can (~0.5 GB less on the cape: most houses never were).
		if (s_range < kTownRange) {
			const size_t n = size_t(std::partition_point(f->sizes.begin(), f->sizes.end(), [](float s) { return s * kSpeck >= s_range - kFade; }) - f->sizes.begin());
			f->ids.resize(n), f->sizes.resize(n);
			f->ids.shrink_to_fit(), f->sizes.shrink_to_fit();
		}
	}
	std::erase_if(s_far, [](const std::unique_ptr<FarTile>& f) { return f->ids.empty(); });
	std::fprintf(stderr, "buildings: %zu in %zu chunks, %zu far tiles, drawn whole within %.0f m\n", all.size(), s_chunks.size(), s_far.size(), s_range);
}

// The far boxes: the footprint's rectangle a quarter bigger (a house is a pixel or less out there, and a speck at
// all beats nothing), up to about the eaves and a bit, whitewashed walls, a top between the roof's colour and the
// walls' (sunlit iron). ~10 triangles a building.
static void buildFar(FarTile& f)
{
	const std::vector<Building>& all = worldBuildings();
	Geo g{f.verts, f.indices, {f.x0, 0.0f, f.z0}};
	for (const uint32_t id : f.ids) {
		const Building& b = all[id];
		const Box& box = s_boxes[id];
		const float area = 4.0f * box.halfL * box.halfW * box.fill;
		const uint32_t wall = tower(b) ? towerColour(id) : wallColour(id, area);
		const float y0 = b.base - 0.6f;
		const float top = b.base + (b.kind == Building::kChurch ? 12.0f : b.kind == Building::kShed ? 4.0f : 3.4f * float(b.levels) + 1.2f);
		const V3 u{box.ux * 1.25f * box.halfL, 0.0f, box.uz * 1.25f * box.halfL}, v{-box.uz * 1.25f * box.halfW, 0.0f, box.ux * 1.25f * box.halfW};
		const V3 c{box.cx, 0.0f, box.cz};
		V3 corner[4] = {c - u - v, c + u - v, c + u + v, c - u + v};
		if (tower(b)) { // flat walls of their own: on shared corners a tower 100 m up shaded round, a cylinder on the skyline
			for (int e = 0; e < 4; ++e) {
				const V3 a = corner[e], d = corner[(e + 1) % 4], mid = (a + d) * 0.5f - c;
				g.face({{a.x, y0, a.z}, {d.x, y0, d.z}, {d.x, top, d.z}, {a.x, top, a.z}}, mid * (1.0f / std::max(std::sqrt(dot(mid, mid)), 1e-3f)), wall);
			}
			g.face({{corner[0].x, top, corner[0].z}, {corner[1].x, top, corner[1].z}, {corner[2].x, top, corner[2].z}, {corner[3].x, top, corner[3].z}},
				{0.0f, 1.0f, 0.0f}, material(abgr(150, 148, 142), kBlock));
			continue;
		}
		// The walls on 8 shared corners (normals out along the diagonals, a few px don't show the rounding): 12
		// vertices a box rather than 20; the Vega 20 is bound by them at ~6 ns each.
		const uint32_t first = uint32_t(f.verts.size());
		for (int k = 0; k < 8; ++k) {
			const V3 p = corner[k % 4], n = p - c;
			const float len = std::max(std::sqrt(dot(n, n)), 1e-3f);
			f.verts.push_back({p.x - f.x0, k < 4 ? y0 : top, p.z - f.z0, n.x / len, 0.0f, n.z / len, wall});
		}
		for (uint32_t e = 0; e < 4; ++e) {
			const uint32_t p = first + e, q = first + (e + 1) % 4; // bottom; + 4 the top
			const V3 a = corner[e], d = corner[(e + 1) % 4];
			const bool flip = dot(cross(d - a, V3{0.0f, 1.0f, 0.0f}), (a + d) * 0.5f - c) < 0.0f; // as Geo::face
			f.indices.insert(f.indices.end(), flip ? std::initializer_list<uint32_t>{p, q + 4, q, p, p + 4, q + 4}
				: std::initializer_list<uint32_t>{p, q, q + 4, p, q + 4, p + 4});
		}
		g.face({{corner[0].x, top, corner[0].z}, {corner[1].x, top, corner[1].z}, {corner[2].x, top, corner[2].z}, {corner[3].x, top, corner[3].z}},
			{0.0f, 1.0f, 0.0f}, blend(wall, roofColour(id, b, area), 0.5f));
	}
	f.state.store(2, std::memory_order_release);
}

static void dropMeshes(Chunk& c)
{
	for (Mesh& m : c.mesh)
		if (bgfx::isValid(m.vb)) {
			meshDestroy(m);
			m = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE};
		}
}

// The close mesh, unless its job is still running (then on a later frame).
static void dropClose(Chunk& c)
{
	const int state = c.closeState.load(std::memory_order_acquire);
	if (state != 2 && state != 3)
		return;
	if (bgfx::isValid(c.closeMesh.vb))
		meshDestroy(c.closeMesh);
	c.closeMesh = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE};
	c.closeVerts = {}, c.closeIndices = {};
	c.closeState.store(0);
}

void buildingsShutdown()
{
	worldPoolDrain();
	for (auto& [key, c] : s_chunks) {
		dropMeshes(*c);
		dropClose(*c);
	}
	for (const auto& f : s_far)
		if (bgfx::isValid(f->mesh.vb))
			meshDestroy(f->mesh);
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

void buildingsDrawProbe(const float eye[3], float glow)
{
	float viewProj[16], planes[6][4];
	renderViewProj(viewProj);
	worldFrustumPlanes(viewProj, planes);
	for (auto& [key, slot] : s_chunks) {
		const Chunk& c = *slot;
		if (c.state.load(std::memory_order_acquire) != 3 || !bgfx::isValid(c.mesh[1].vb) || boxDistance2d(eye, c.min, c.max) > std::min(s_range, 1000.0f)
			|| !worldBoxInFrustum(planes, c.min, c.max))
			continue;
		const float model[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, c.min[0], 0, c.min[2], 1};
		meshDraw(c.mesh[1], model, 1.0f, glow, 0, 1, s_range);
	}
}

void buildingsDraw(const float eye[3], const float focus[3], float glow)
{
	if (s_chunks.empty())
		return;
	float viewProj[16], planes[6][4];
	renderViewProj(viewProj);
	worldFrustumPlanes(viewProj, planes);
	int uploads = s_loading ? INT32_MAX : kUploadsPerFrame, drawn = 0, chunks = 0, closeChunks = 0;
	const float kDetail = kDetailBase * settingsBuildingScale(), kClose = kCloseBase * settingsBuildingScale();
	s_pending = 0;
	for (auto& [key, slot] : s_chunks) {
		Chunk& c = *slot;
		const float d = boxDistance2d(eye, c.min, c.max);
		int state = c.state.load(std::memory_order_acquire);
		if (d > s_range + 500.0f) { // well out of range: free it (a job in flight finishes first)
			if (state == 3 || state == 2) {
				dropMeshes(c);
				for (int lod = 0; lod < 2; ++lod)
					c.verts[lod] = {}, c.indices[lod] = {};
				c.state.store(0);
			}
			dropClose(c);
			continue;
		}
		// The close mesh: made from 100 m before it's wanted, freed 250 m after.
		int closeState = c.closeState.load(std::memory_order_acquire);
		if (d > kClose + 250.0f) {
			dropClose(c);
		} else if (d < kClose + 100.0f && closeState == 0) {
			c.closeState.store(1);
			Chunk* p = &c;
			worldPoolPush(2, [p] { buildClose(*p); });
		} else if (closeState == 2 && uploads > 0) {
			--uploads;
			if (!c.closeIndices.empty())
				c.closeMesh = meshCreate(c.closeVerts, c.closeIndices);
			c.closeVerts = {}, c.closeIndices = {};
			c.closeState.store(3);
		}
		if (d > s_range)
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
		const bool isClose = d < kClose && c.closeState.load(std::memory_order_acquire) == 3 && bgfx::isValid(c.closeMesh.vb);
		const Mesh& mesh = isClose ? c.closeMesh : c.mesh[d < kDetail ? 0 : 1];
		if (!bgfx::isValid(mesh.vb))
			continue;
		const float centre[3] = {0.5f * (c.min[0] + c.max[0]), 0.5f * (c.min[1] + c.max[1]), 0.5f * (c.min[2] + c.max[2])};
		const float model[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, c.min[0], 0, c.min[2], 1};
		meshDraw(mesh, model, 1.0f, glow, d < 600.0f ? renderShadowMask(centre, 0.5f * (c.max[0] - c.min[0]) + 20.0f) : 0, 1, s_range);
		closeChunks += isClose;
		++chunks;
		drawn += int(c.ids.size());
	}
	// The far town, where any of a tile lies past the start of the fade (fs_lit discards the boxes' pixels short of it).
	int far = 0, farBoxes = 0;
	const float farPlane = settingsFarPlane();
	for (const auto& tile : s_far) {
		FarTile& f = *tile;
		float reach = 0.0f; // to the farthest corner, squared
		for (int a = 0; a < 3; ++a) {
			const float d = std::max(std::abs(f.min[a] - eye[a]), std::abs(f.max[a] - eye[a]));
			reach += d * d;
		}
		reach = std::sqrt(reach);
		const float d = boxDistance2d(eye, f.min, f.max);
		int state = f.state.load(std::memory_order_acquire);
		if (d > farPlane + kFarTile || reach < s_range - kFade - kFarTile) { // well out of the band: free it
			if (state == 3 || state == 2) {
				if (bgfx::isValid(f.mesh.vb))
					meshDestroy(f.mesh);
				f.mesh = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE};
				f.verts = {}, f.indices = {};
				f.state.store(0);
			}
			continue;
		}
		if (d > farPlane || reach < s_range - kFade)
			continue;
		if (state == 0) {
			f.state.store(1);
			FarTile* p = &f;
			worldPoolPush(3 + int(d / kChunk), [p] { buildFar(*p); });
			continue;
		}
		if (state == 2 && uploads > 0) {
			--uploads;
			f.mesh = meshCreate(f.verts, f.indices);
			f.verts = {}, f.indices = {};
			f.state.store(3);
			state = 3;
		}
		if (state != 3 || !worldBoxInFrustum(planes, f.min, f.max))
			continue;
		// A city (a map with a short buildingRange) draws a tile's boxes ~4.5 px across or more (kSpeck) from its
		// nearest point (no nearer than the fade: vs_lit clips the ones inside), biggest first: far boxes cost
		// ~0.15 ms a thousand on the Vega 20, and the Flats' 65,000 at 1.5 px were 9 ms. A town draws them all, a
		// speck at all beats nothing (Prince Albert from 14 km). ponytail: the threshold is in m at 1080p, not from
		// the fov or the window's height; a fuller fix merges a far suburb into blocks or impostors.
		const size_t n = s_range >= kTownRange ? f.sizes.size()
			: size_t(std::partition_point(f.sizes.begin(), f.sizes.end(), [&](float s) { return s * kSpeck >= std::max(d, s_range - kFade); }) - f.sizes.begin());
		if (n == 0)
			continue;
		const float model[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, f.x0, 0, f.z0, 1};
		meshDraw(f.mesh, model, 1.0f, 0.0f, 0, 2, s_range, uint32_t(n * 30));
		++far;
		farBoxes += int(n);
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
				// As buildOne draws it: its rectangle, or else walls along the footprint itself (an L, a wing, a
				// courtyard), so the truck isn't stopped by the rectangle's empty corner.
				if ((b.fill > 0.8f || bd.kind == Building::kChurch) && bd.kind != Building::kTank) {
					s_bodies[id] = simAddBox(b.cx, b.cz, std::atan2(-b.uz, b.ux) * 180.0f / kPi, b.halfL, b.halfW, bd.base - 1.0f, height + 1.0f);
				} else {
					const uint32_t n = uint32_t(bd.xz.size() / 2);
					const float top = bd.base + 3.8f * float(bd.levels) + 1.0f; // a flat roof: no ridge over the walls
					std::vector<float> xyz;
					std::vector<uint32_t> tris;
					for (uint32_t i = 0; i < n; ++i) {
						xyz.insert(xyz.end(), {bd.xz[2 * i], bd.base - 1.0f, bd.xz[2 * i + 1], bd.xz[2 * i], top, bd.xz[2 * i + 1]});
						const uint32_t j = (i + 1) % n;
						tris.insert(tris.end(), {2 * i, 2 * j, 2 * j + 1, 2 * i, 2 * j + 1, 2 * i + 1}); // one side is enough (walls.cpp)
					}
					s_bodies[id] = simAddMesh(xyz.data(), int(2 * n), tris.data(), int(tris.size() / 3), kRock);
				}
				--budget;
			}
		}
	std::snprintf(s_stats, sizeof(s_stats), "buildings %d in %d chunks (%d close), %d far boxes in %d tiles, %zu colliders, glow %.2f", drawn, chunks, closeChunks, farBoxes, far, s_bodies.size(), glow);
}

const char* buildingsStats()
{
	return s_stats;
}

int buildingsPending()
{
	return s_pending;
}
