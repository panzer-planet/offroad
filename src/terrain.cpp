#include "terrain.h"
#include "grass.h"
#include "world.h"

#include <algorithm>
#include <cfloat>
#include <array>
#include <atomic>
#include <cmath>
#include <memory>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace
{
	constexpr int kGrid = int(kLeafSize) + 1;                // vertices per side
	constexpr int kVertsPerNode = kGrid * kGrid + 4 * kGrid; // plus a skirt all round
	constexpr int kCacheCap = 700;        // nodes, ~140 MB of vertices
	constexpr int kUploadsPerFrame = 8;
	constexpr uint32_t kKeepFrames = 30;  // a node unused this long may be evicted

	struct Node
	{
		WorldNode id;
		std::atomic<int> state{0};       // 0 queued, 1 building, 2 built (CPU), 3 resident (GPU)
		std::atomic<bool> jobDone{false}; // the pool job has run; only then may the node be freed
		std::vector<TerrainVertex>* verts = nullptr; // built on the pool, owned by bgfx once uploaded
		bgfx::VertexBufferHandle vb = BGFX_INVALID_HANDLE;
		uint32_t lastUsed = 0; // frame
	};
}

static std::unordered_map<uint64_t, std::unique_ptr<Node>> s_nodes;
// Bridges (world.h worldBridges), merged per kBridgeTile: the road surface in the terrain's vertex and shader (its
// asphalt and markings run on from the approach's), the concrete vertex-coloured (fs_lit). Built once at init:
// on the cape 634 bridges, 2.3 MB of decks and ~15 MB of concrete. ponytail: all resident; stream them like the
// nodes if a map has many more.
struct BridgeTile
{
	float x0, z0, min[3], max[3];
	bgfx::VertexBufferHandle deck;
	bgfx::IndexBufferHandle deckIndices;
	Mesh concrete;
};
static std::vector<BridgeTile> s_bridgeTiles;
constexpr float kBridgeTile = 1024.0f, kBridgeRange = 6000.0f; // m
// Inland water (world.h worldWaterQuads), merged per kBridgeTile too, drawn to kWaterRange. ponytail: all resident, one
// detail at every range (the cape's 2200 lakes and 370 km of river are ~110k quads).
struct WaterTile
{
	float x0, z0, min[3], max[3];
	Mesh mesh;
};
static std::vector<WaterTile> s_waterTiles;
constexpr float kWaterRange = 30000.0f; // m
static bgfx::IndexBufferHandle s_ib;
static uint32_t s_frame;
// Past a real map's edge: a ring of 8 km nodes two deep (to ~16 km, where the fog has it) built like any
// other from the DEM clamped at the edge, so the land carries on to the horizon instead of stopping at the
// skyline. None where the edge is all seabed (under the opaque sea). ponytail: the edge heights stretched
// outward (streaks in the fog), no LOD, no physics; real terrain past the edge if anyone drives up close.
static std::vector<std::unique_ptr<Node>> s_ring;

static uint64_t nodeKey(const WorldNode& n)
{
	return uint64_t(n.level) << 48 | uint64_t(n.ix) << 24 | uint64_t(n.iz);
}

// A road's style for fs_terrain, bytes 1-2 of TerrainVertex::road: lanes (0: no lines, town streets and yards) | oneway << 3
// | unpaved << 4 | the line at the junction mouth ahead 0-4 << 5 (stop, give way, each kerb side + or -), then its half
// width x 8 | urban << 7 (no yellow edges). ponytail: no gore chevrons or arrows.
static uint32_t roadStyle(const RoadWay& way, const RoadPoint& rp)
{
	// A farm track is one lane of dirt (fs_terrain draws an unpaved single lane as two ruts).
	const bool track = way.highway == "track";
	const bool painted = way.highway != "residential" && way.highway != "living_street" && way.highway != "service" && !track;
	const int lanes = !painted && !track ? 0 : track ? 1 : std::clamp(way.lanes > 0 ? way.lanes : way.oneway ? 1 : 2, 1, 7);
	const int stop = rp.stop == 0 ? 0 : 2 * std::abs(rp.stop) - (rp.stop > 0);
	return uint32_t(lanes | way.oneway << 3 | (way.surface != RoadWay::kPaved) << 4 | stop << 5) << 8
		| uint32_t(std::lround(std::min(rp.half * 8.0f, 127.0f)) | rp.urban << 7) << 16;
}

// Heights, normals and texture weights at this level's spacing, plus the height the parent level
// gives at every vertex for the geomorph. Runs on the pool: only world calls and local memory.
static void buildNode(Node& n)
{
	const float spacing = float(1 << n.id.level), size = kLeafSize * spacing;
	const float half = 0.5f * worldMap().size;
	const float x0 = -half + float(n.id.ix) * size, z0 = -half + float(n.id.iz) * size;

	// One sample of border for the normals' central differences.
	constexpr int kB = kGrid + 2;
	std::vector<float> h(size_t(kB) * kB);
	constexpr int kWeights = kGroundTextures + 2; // and the roads, tarmac and unpaved (fs_terrain draws them)
	std::vector<std::array<float, kWeights>> base(size_t(kB) * kB);
	std::vector<RoadPoint> roads(size_t(kB) * kB);
	for (int j = 0; j < kB; ++j) {
		for (int i = 0; i < kB; ++i) {
			const float x = x0 + float(i - 1) * spacing, z = z0 + float(j - 1) * spacing;
			const size_t at = size_t(j) * kB + i;
			h[at] = worldHeight(x, z, spacing);
			// Texture weights (grass, earth, rock, sand, mud, gravel and scree): the surface's own texture; dirt is
			// grass on the flat giving way to bare earth from ~20 degrees. From the DEM slope, so every
			// level agrees. Blurred over 3x3 below so patch edges blend.
			auto& w = base[at];
			w.fill(0.0f);
			switch (worldSurface(x, z, false)) {
			case kRock: w[2] = 1.0f; break;
			case kSand: w[3] = 1.0f; break;
			case kMud: w[4] = 1.0f; break;
			case kGravel:
			case kScree: w[5] = 1.0f; break; // fs_terrain turns it to scree on the steep ground
			case kTarmac: w[6] = 1.0f; break; // a proving ground's tarmac (real roads come in below)
			default: {
				const float slope = worldSlope(x, z);
				const float grass = worldGrassLine(x, z) * (1.0f - ((worldLanduse(x, z) & 7) == kWild ? worldMap().bareGround : 0.0f)) * std::clamp((1.0f / std::sqrt(1.0f + slope * slope) - 0.88f) / 0.06f, 0.0f, 1.0f);
				w[0] = grass;
				w[1] = 1.0f - grass;
			}
			}
			// A road over it, by how much of this level's sample it covers (so far nodes don't dash it).
			Surface road;
			if (const float cover = worldRoad(x, z, spacing, &road, &roads[at]); cover > 0.0f) {
				for (float& v : w)
					v *= 1.0f - cover;
				w[road == kTarmac ? 6 : 7] += cover;
			}
		}
	}
	// The parent's lattice: every other vertex, at the parent's spacing (so with its coarser noise).
	// The root is its own parent and never morphs.
	constexpr int kP = kGrid / 2 + 1;
	std::vector<float> parent(size_t(kP) * kP);
	const bool root = n.id.level == worldLevels();
	for (int j = 0; j < kP; ++j)
		for (int i = 0; i < kP; ++i)
			parent[size_t(j) * kP + i] = root ? h[size_t(2 * j + 1) * kB + 2 * i + 1]
				: worldHeight(x0 + float(2 * i) * spacing, z0 + float(2 * j) * spacing, 2.0f * spacing);

	auto* verts = new std::vector<TerrainVertex>;
	verts->reserve(kVertsPerNode);
	auto hb = [&](int i, int j) { return h[size_t(j + 1) * kB + i + 1]; };
	for (int j = 0; j < kGrid; ++j) {
		for (int i = 0; i < kGrid; ++i) {
			const float dx = (hb(i + 1, j) - hb(i - 1, j)) / (2.0f * spacing);
			const float dz = (hb(i, j + 1) - hb(i, j - 1)) / (2.0f * spacing);
			const float len = std::sqrt(dx * dx + 1.0f + dz * dz);
			std::array<float, kWeights> w{};
			for (int oz = -1; oz <= 1; ++oz)
				for (int ox = -1; ox <= 1; ++ox) {
					const auto& b = base[size_t(j + 1 + oz) * kB + i + 1 + ox];
					for (int k = 0; k < kWeights; ++k)
						w[k] += b[k] / 9.0f;
				}
			// The grass field at this vertex (grass.cpp), so the ground under and past the blades
			// takes their colour; at this level's spacing, so far nodes get its mean, not noise.
			const float x = x0 + float(i) * spacing, z = z0 + float(j) * spacing;
			const GrassSample g = grassAt(x, z, spacing);
			const float w2[4] = {w[4], w[5], g.density, g.green};
			uint32_t packed = 0, packed2 = 0;
			for (int k = 0; k < 4; ++k) {
				packed |= uint32_t(std::lround(w[k] * 255.0f)) << (8 * k);
				packed2 |= uint32_t(std::lround(std::clamp(w2[k], 0.0f, 1.0f) * 255.0f)) << (8 * k);
			}
			// Parent height: its own sample on even vertices, the midpoint of the parent's edge on odd
			// ones, and on the cell centre the midpoint of the parent's diagonal, which runs
			// (x, z)-(x+1, z+1) like Jolt's and this mesh's.
			const int pi = i / 2, pj = j / 2;
			auto p = [&](int a, int b) { return parent[size_t(b) * kP + a]; };
			const float parentY = (i & 1) && (j & 1) ? 0.5f * (p(pi, pj) + p(pi + 1, pj + 1))
				: (i & 1) ? 0.5f * (p(pi, pj) + p(pi + 1, pj))
				: (j & 1) ? 0.5f * (p(pi, pj) + p(pi, pj + 1))
				: p(pi, pj);
			// The nearest road's frame, for fs_terrain's lanes and markings: across with + on the kerb side
			// (the left where they drive on the left), and its style (roadStyle).
			const RoadPoint& rp = roads[size_t(j + 1) * kB + i + 1];
			uint32_t road = uint32_t(std::lround(w[7] * 255.0f)) | uint32_t(std::lround(w[6] * 255.0f)) << 24;
			if (rp.edge >= 0)
				road |= roadStyle(worldRoads().ways[size_t(worldRoads().edges[size_t(rp.edge)].way)], rp);
			// In cm across (reach is the road's half width + its batter, under 50 m) and dm along (from the junction mouths
			// where it has them, so lines end and dashes start there), wrapped
			// (ponytail: a triangle across the wrap shows the dashes' mean, one in 3.2 km of each road).
			const float across = worldMap().driveLeft ? rp.across : -rp.across;
			const int16_t frame[2] = {int16_t(std::lround(std::clamp(across * 100.0f, -32767.0f, 32767.0f))),
				int16_t(std::lround(std::fmod(rp.mouth < FLT_MAX ? rp.mouth : rp.along, kRoadAlongWrap) * 10.0f))};
			// Sky visibility, for the ambient (NOTES.md graphics 2): in 8 directions the horizon, the steepest rise to
			// 4 samples out to 540 m, and the cosine-weighted share of the sky above it, 1 - sin^2. Carried as the
			// normal's length (fs_terrain), the vertex having no spare bytes. By position only, so every level agrees.
			// ponytail: the share level ground would see, whatever this one's tilt; the horizons themselves would
			// also shadow hills past the cascades at a low sun, but 8 of them don't fit.
			float sky = 0.0f;
			for (int k = 0; k < 8; ++k) {
				static const float kDirs[8][2] = {{1.0f, 0.0f}, {0.7071f, 0.7071f}, {0.0f, 1.0f}, {-0.7071f, 0.7071f}, {-1.0f, 0.0f},
					{-0.7071f, -0.7071f}, {0.0f, -1.0f}, {0.7071f, -0.7071f}};
				float rise = 0.0f; // tan of the horizon
				for (float r : {20.0f, 60.0f, 180.0f, 540.0f})
					rise = std::max(rise, (worldHeight(x + kDirs[k][0] * r, z + kDirs[k][1] * r, 0.25f * r) - hb(i, j)) / r);
				sky += 0.125f / (1.0f + rise * rise);
			}
			auto snorm = [](float v) { return int16_t(std::lround(v * 32767.0f)); };
			// Cavity on the 1 m level only (the fine relief's: none on the coarser ones): how far it sits under its four
			// neighbours' mean, full at 12 cm (a deep rut's floor, a hole's), - on a crest. fs_terrain shades it.
			const float hollow = n.id.level == 0 ? 0.25f * (hb(i + 1, j) + hb(i - 1, j) + hb(i, j + 1) + hb(i, j - 1)) - hb(i, j) : 0.0f;
			const float cavity = std::clamp(hollow / 0.12f, -1.0f, 1.0f);
			// Relative to the node's corner (drawn with it as the model translation): small numbers on the GPU.
			verts->push_back({x - x0, hb(i, j), z - z0, {snorm(-dx / len * sky), snorm(sky / len), snorm(-dz / len * sky), snorm(cavity)}, packed,
				packed2, parentY, {frame[0], frame[1]}, road});
		}
	}
	// Skirt: the edge vertices again, dropped by a couple of cells, hiding cracks while a neighbour
	// is still streaming in at another level.
	const float drop = 2.0f * spacing + 1.0f;
	for (int edge = 0; edge < 4; ++edge) {
		for (int k = 0; k < kGrid; ++k) {
			const int i = edge < 2 ? k : edge == 2 ? 0 : kGrid - 1;
			const int j = edge < 2 ? (edge == 0 ? 0 : kGrid - 1) : k;
			TerrainVertex v = (*verts)[size_t(j) * kGrid + i];
			v.y -= drop;
			v.parentY -= drop;
			verts->push_back(v);
		}
	}
	n.verts = verts;
	n.state.store(2, std::memory_order_release);
}

static Node& nodeGet(const WorldNode& id, float distance)
{
	std::unique_ptr<Node>& slot = s_nodes[nodeKey(id)];
	if (!slot) {
		slot = std::make_unique<Node>();
		Node* n = slot.get();
		n->id = id;
		// Nearest first; physics tiles (priority 0) still go ahead of everything.
		worldPoolPush(1 + int(distance), [n] {
			int queued = 0;
			if (n->state.compare_exchange_strong(queued, 1))
				buildNode(*n);
			n->jobDone.store(true, std::memory_order_release);
		});
	}
	slot->lastUsed = s_frame;
	return *slot;
}

static void releaseVerts(void*, void* userData)
{
	delete static_cast<std::vector<TerrainVertex>*>(userData);
}

static void upload(Node& n)
{
	// bgfx keeps the pointer until the data is on the GPU, then releases it: no copy here.
	n.vb = bgfx::createVertexBuffer(bgfx::makeRef(n.verts->data(), uint32_t(n.verts->size() * sizeof(TerrainVertex)),
		releaseVerts, n.verts), terrainVertexLayout());
	n.verts = nullptr;
	n.state.store(3, std::memory_order_relaxed);
}

static void buildBridges()
{
	const Roads& roads = worldRoads();
	struct Build
	{
		std::vector<TerrainVertex> deck;
		std::vector<Vertex> concrete;
		std::vector<uint32_t> deckIndices, concreteIndices;
		float min[3] = {FLT_MAX, FLT_MAX, FLT_MAX}, max[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
	};
	std::unordered_map<uint64_t, Build> tiles;
	// sRGB (160, 156, 150): weathered concrete, ABGR; the alpha is fs_lit's concrete block material (buildings.cpp
	// Material, 5 x 32), so it takes that texture and its normals along each face.
	const uint32_t concrete = 0xa0969ca0u;
	for (const BridgeMesh& b : worldBridges()) {
		const int tx = int(std::floor(0.5f * (b.min[0] + b.max[0]) / kBridgeTile)), tz = int(std::floor(0.5f * (b.min[2] + b.max[2]) / kBridgeTile));
		Build& t = tiles[uint64_t(uint32_t(tx)) << 32 | uint32_t(tz)];
		const float x0 = float(tx) * kBridgeTile, z0 = float(tz) * kBridgeTile;
		for (int a = 0; a < 3; ++a)
			t.min[a] = std::min(t.min[a], b.min[a]), t.max[a] = std::max(t.max[a], b.max[a]);
		const RoadEdge& edge = roads.edges[size_t(b.edge)];
		const RoadWay& way = roads.ways[size_t(edge.way)];
		const float half = b.frame.empty() ? 0.0f : std::abs(b.frame[0]);
		const bool paved = way.surface == RoadWay::kPaved;
		for (size_t q = 0; q * 12 < b.xyz.size(); ++q) {
			const float* p = &b.xyz[q * 12];
			// The quad's normal from its diagonals (flat shaded).
			const float d0[3] = {p[6] - p[0], p[7] - p[1], p[8] - p[2]}, d1[3] = {p[9] - p[3], p[10] - p[4], p[11] - p[5]};
			float n[3] = {d0[1] * d1[2] - d0[2] * d1[1], d0[2] * d1[0] - d0[0] * d1[2], d0[0] * d1[1] - d0[1] * d1[0]};
			const float len = std::max(std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]), 1e-6f);
			for (float& v : n)
				v /= len;
			const bool deck = int(q) < b.deckQuads;
			const uint32_t first = uint32_t(deck ? t.deck.size() : t.concrete.size());
			for (int c = 0; c < 4; ++c) {
				const float x = p[3 * c], y = p[3 * c + 1], z = p[3 * c + 2];
				if (!deck) {
					t.concrete.push_back({x - x0, y, z - z0, n[0], n[1], n[2], concrete});
					continue;
				}
				const float across = b.frame[8 * q + 2 * c], along = b.frame[8 * q + 2 * c + 1];
				RoadPoint rp{b.edge, across, along, half};
				worldRoadMarks(rp);
				const float kerb = worldMap().driveLeft ? across : -across, mark = rp.mouth < FLT_MAX ? rp.mouth : along;
				const int16_t frame[2] = {int16_t(std::lround(kerb * 100.0f)), int16_t(std::lround(std::fmod(mark + kRoadAlongWrap, kRoadAlongWrap) * 10.0f))};
				auto snorm = [](float v) { return int16_t(std::lround(v * 32767.0f)); };
				t.deck.push_back({x - x0, y, z - z0, {snorm(n[0]), snorm(n[1]), snorm(n[2]), 0}, 0u, 0u, y, {frame[0], frame[1]},
					(paved ? 255u << 24 : 255u) | roadStyle(way, rp)});
			}
			std::vector<uint32_t>& indices = deck ? t.deckIndices : t.concreteIndices;
			indices.insert(indices.end(), {first, first + 1, first + 2, first, first + 2, first + 3});
		}
	}
	for (auto& [key, t] : tiles) {
		BridgeTile tile{float(int32_t(key >> 32)) * kBridgeTile, float(int32_t(key & 0xffffffffu)) * kBridgeTile, {}, {},
			bgfx::createVertexBuffer(bgfx::copy(t.deck.data(), uint32_t(t.deck.size() * sizeof(TerrainVertex))), terrainVertexLayout()),
			bgfx::createIndexBuffer(bgfx::copy(t.deckIndices.data(), uint32_t(t.deckIndices.size() * sizeof(uint32_t))), BGFX_BUFFER_INDEX32),
			meshCreate(t.concrete, t.concreteIndices)};
		std::copy(t.min, t.min + 3, tile.min);
		std::copy(t.max, t.max + 3, tile.max);
		s_bridgeTiles.push_back(tile);
	}
}

static void buildWater()
{
	std::vector<float> quads;
	worldWaterQuads(quads);
	struct Build
	{
		std::vector<Vertex> verts;
		std::vector<uint32_t> indices;
		float min[3] = {FLT_MAX, FLT_MAX, FLT_MAX}, max[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
	};
	std::unordered_map<uint64_t, Build> tiles;
	for (size_t q = 0; q + 12 <= quads.size(); q += 12) {
		const float* p = &quads[q];
		const int tx = int(std::floor(p[0] / kBridgeTile)), tz = int(std::floor(p[2] / kBridgeTile));
		Build& t = tiles[uint64_t(uint32_t(tx)) << 32 | uint32_t(tz)];
		const uint32_t first = uint32_t(t.verts.size());
		for (int c = 0; c < 4; ++c) {
			t.verts.push_back({p[3 * c] - float(tx) * kBridgeTile, p[3 * c + 1], p[3 * c + 2] - float(tz) * kBridgeTile, 0, 1, 0, 0});
			for (int a = 0; a < 3; ++a)
				t.min[a] = std::min(t.min[a], p[3 * c + a]), t.max[a] = std::max(t.max[a], p[3 * c + a]);
		}
		t.indices.insert(t.indices.end(), {first, first + 1, first + 2, first, first + 2, first + 3});
	}
	for (auto& [key, t] : tiles) {
		WaterTile tile{float(int32_t(key >> 32)) * kBridgeTile, float(int32_t(key & 0xffffffffu)) * kBridgeTile, {}, {}, meshCreate(t.verts, t.indices)};
		std::copy(t.min, t.min + 3, tile.min);
		std::copy(t.max, t.max + 3, tile.max);
		s_waterTiles.push_back(tile);
	}
}

void terrainDrawWater(const float eye[3])
{
	float viewProj[16], planes[6][4];
	renderViewProj(viewProj);
	worldFrustumPlanes(viewProj, planes);
	for (const WaterTile& t : s_waterTiles)
		if (worldBoxDistance(eye, t.min, t.max) < kWaterRange && worldBoxInFrustum(planes, t.min, t.max)) {
			const float corner[3] = {t.x0, 0.0f, t.z0};
			renderWater(t.mesh, corner);
		}
}

void terrainInit()
{
	// One index buffer for every node: the grid split on the (x, z)-(x+1, z+1) diagonal like Jolt's
	// heightfield, then the skirt quads both ways round so they show from either side.
	std::vector<uint16_t> indices;
	indices.reserve(size_t(kGrid - 1) * (kGrid - 1) * 6 + 4 * (kGrid - 1) * 12);
	for (int j = 0; j < kGrid - 1; ++j)
		for (int i = 0; i < kGrid - 1; ++i) {
			const uint16_t a = uint16_t(j * kGrid + i), b = a + 1, c = uint16_t(a + kGrid), d = c + 1;
			indices.insert(indices.end(), {a, c, d, a, d, b}); // counter-clockwise seen from above
		}
	for (int edge = 0; edge < 4; ++edge)
		for (int k = 0; k < kGrid - 1; ++k) {
			const int i = edge < 2 ? k : edge == 2 ? 0 : kGrid - 1;
			const int j = edge < 2 ? (edge == 0 ? 0 : kGrid - 1) : k;
			const uint16_t t0 = uint16_t(j * kGrid + i), t1 = uint16_t(t0 + (edge < 2 ? 1 : kGrid));
			const uint16_t s0 = uint16_t(kGrid * kGrid + edge * kGrid + k), s1 = s0 + 1;
			indices.insert(indices.end(), {t0, s0, t1, t1, s0, s1, t0, t1, s0, t1, s1, s0});
		}
	s_ib = bgfx::createIndexBuffer(bgfx::copy(indices.data(), uint32_t(indices.size() * sizeof(uint16_t))));
	s_frame = 1;
	buildBridges();
	buildWater();
	// The root right now, so there is ground under the first frame.
	Node& root = nodeGet({worldLevels(), 0, 0}, 0.0f);
	int queued = 0;
	if (root.state.compare_exchange_strong(queued, 1))
		buildNode(root);
	while (root.state.load(std::memory_order_acquire) < 2)
		std::this_thread::yield();
	upload(root);
	if (worldMap().real) {
		const int level = std::min(7, worldLevels()), n = 1 << (worldLevels() - level);
		for (int iz = -2; iz < n + 2; ++iz)
			for (int ix = -2; ix < n + 2; ++ix) {
				float min[3], max[3];
				worldNodeBox({level, ix, iz}, min, max); // the nearest edge node's heights
				if ((ix >= 0 && ix < n && iz >= 0 && iz < n) || (worldMap().sea && max[1] < worldMap().seaLevel))
					continue; // on the map, or all seabed under the opaque sea
				Node* ring = s_ring.emplace_back(std::make_unique<Node>()).get();
				ring->id = {level, ix, iz};
				worldPoolPush(1 << 20, [ring] { // after everything on the map
					buildNode(*ring);
					ring->jobDone.store(true, std::memory_order_release);
				});
			}
	}
}

void terrainShutdown()
{
	worldPoolDrain();
	for (auto& [key, n] : s_nodes) {
		if (bgfx::isValid(n->vb))
			bgfx::destroy(n->vb);
		delete n->verts;
	}
	s_nodes.clear();
	for (auto& n : s_ring) {
		if (bgfx::isValid(n->vb))
			bgfx::destroy(n->vb);
		delete n->verts;
	}
	s_ring.clear();
	for (BridgeTile& t : s_bridgeTiles) {
		bgfx::destroy(t.deck);
		bgfx::destroy(t.deckIndices);
		meshDestroy(t.concrete);
	}
	s_bridgeTiles.clear();
	for (WaterTile& t : s_waterTiles)
		meshDestroy(t.mesh);
	s_waterTiles.clear();
	bgfx::destroy(s_ib);
}

void terrainDrawProbe(const float eye[3], const bgfx::TextureHandle textures[kGroundTextures])
{
	float viewProj[16];
	renderViewProj(viewProj);
	static std::vector<WorldNode> draw;
	draw.clear();
	// A 128 px face needs no finer ground than Low's (1.5): range 1, set for the selection and the morph, then put back.
	const float range = worldSetRangeFactor(1.0f);
	worldSelect(eye, viewProj, [](const WorldNode& id, float) {
		const auto it = s_nodes.find(nodeKey(id));
		return it != s_nodes.end() && it->second->state.load(std::memory_order_acquire) == 3;
	}, draw);
	for (const WorldNode& id : draw) {
		const auto it = s_nodes.find(nodeKey(id));
		if (it == s_nodes.end() || it->second->state.load(std::memory_order_relaxed) != 3)
			continue; // the root only, before it's up
		float min[3], max[3];
		worldNodeBox(id, min, max);
		const float reach = worldNodeRange(id.level), start = worldMorphStart() * reach;
		const float corner[3] = {min[0], 0.0f, min[2]};
		const float lod[8] = {eye[0] - corner[0], eye[1], eye[2] - corner[2], 0.0f, start, 1.0f / (reach - start), 0.0f, 0.0f};
		meshDrawTerrainNode(it->second->vb, s_ib, corner, textures, lod, 0);
	}
	worldSetRangeFactor(range);
}

TerrainStats terrainDraw(const float eye[3], const float focus[3], const bgfx::TextureHandle textures[kGroundTextures])
{
	(void)focus;
	++s_frame;
	float viewProj[16];
	renderViewProj(viewProj);
	std::vector<WorldNode> draw;
	worldSelect(eye, viewProj, [](const WorldNode& id, float distance) {
		return nodeGet(id, distance).state.load(std::memory_order_acquire) == 3;
	}, draw);

	// Uploads, a few per frame; then evict what hasn't been wanted for a while if over the cap.
	TerrainStats stats{};
	int uploads = 0;
	for (auto& [key, n] : s_nodes) {
		// Counted before this frame's uploads: one landing now lets the next frame's selection split
		// further, so 0 only once the selection stopped short of nothing (the loading screen waits on it).
		stats.pending += n->state.load(std::memory_order_acquire) != 3;
		if (n->state.load(std::memory_order_acquire) == 2 && uploads < kUploadsPerFrame) {
			upload(*n);
			++uploads;
			++stats.uploads;
		}
		stats.resident += n->state.load(std::memory_order_relaxed) == 3;
	}
	if (s_nodes.size() > size_t(kCacheCap)) {
		std::vector<Node*> old;
		for (auto& [key, n] : s_nodes)
			if (n->lastUsed + kKeepFrames < s_frame && n->jobDone.load(std::memory_order_acquire)
				&& n->id.level != worldLevels()) // the root stays: it is the fallback for everything
				old.push_back(n.get());
		std::sort(old.begin(), old.end(), [](const Node* a, const Node* b) { return a->lastUsed < b->lastUsed; });
		for (size_t i = 0; i < old.size() && s_nodes.size() > size_t(kCacheCap); ++i) {
			Node& n = *old[i];
			if (bgfx::isValid(n.vb))
				bgfx::destroy(n.vb);
			delete n.verts;
			s_nodes.erase(nodeKey(n.id));
			++stats.evicted;
		}
	}

	for (const WorldNode& id : draw) {
		const auto it = s_nodes.find(nodeKey(id));
		if (it == s_nodes.end() || it->second->state.load(std::memory_order_relaxed) != 3)
			continue; // an eviction race: a frame of hole at worst
		Node& n = *it->second;
		n.lastUsed = s_frame; // split parents are touched as their parent's children; drawn nodes here
		float min[3], max[3];
		worldNodeBox(id, min, max);
		const float range = worldNodeRange(id.level), start = worldMorphStart() * range;
		const float corner[3] = {min[0], 0.0f, min[2]};
		const float lod[8] = {eye[0] - corner[0], eye[1], eye[2] - corner[2], 0.0f, start, 1.0f / (range - start), 0.0f, 0.0f};
		meshDrawTerrainNode(n.vb, s_ib, corner, textures, lod, renderTerrainShadowMask(min, max));
		++stats.drawn;
	}
	// Ground the view leaves out still shades what's in it: a hill behind or beside the camera. Its low-sun shadow came
	// and went as the camera turned. The resident nodes at the view's LOD, frustum or not, into the cascades they reach.
	static std::vector<WorldNode> casters;
	casters.clear();
	worldSelect(eye, nullptr, [](const WorldNode& id, float) {
		const auto it = s_nodes.find(nodeKey(id));
		return it != s_nodes.end() && it->second->state.load(std::memory_order_acquire) == 3;
	}, casters);
	static std::unordered_set<uint64_t> drawn;
	drawn.clear();
	for (const WorldNode& id : draw)
		drawn.insert(nodeKey(id));
	for (const WorldNode& id : casters) {
		const auto it = s_nodes.find(nodeKey(id));
		if (drawn.count(nodeKey(id)) || it == s_nodes.end() || it->second->state.load(std::memory_order_relaxed) != 3)
			continue;
		float min[3], max[3];
		worldNodeBox(id, min, max);
		if (const int mask = renderTerrainShadowMask(min, max)) {
			it->second->lastUsed = s_frame;
			const float corner[3] = {min[0], 0.0f, min[2]};
			meshCastTerrainNode(it->second->vb, s_ib, corner, mask);
		}
	}
	float planes[6][4];
	worldFrustumPlanes(viewProj, planes);
	for (auto& n : s_ring) {
		if (n->state.load(std::memory_order_acquire) == 2)
			upload(*n);
		float min[3], max[3];
		worldNodeBox(n->id, min, max);
		if (n->state.load(std::memory_order_relaxed) != 3 || !worldBoxInFrustum(planes, min, max))
			continue;
		const float corner[3] = {min[0], 0.0f, min[2]};
		const float lod[8] = {eye[0] - corner[0], eye[1], eye[2] - corner[2], 0.0f, 1e9f, 1.0f, 0.0f, 0.0f}; // no morph
		meshDrawTerrainNode(n->vb, s_ib, corner, textures, lod, 0);
	}
	// Bridges within range: the deck's road surface as terrain (no morph), the concrete lit; both cast shadows on the
	// roads under them.
	for (const BridgeTile& t : s_bridgeTiles) {
		if (worldBoxDistance(eye, t.min, t.max) > kBridgeRange || !worldBoxInFrustum(planes, t.min, t.max))
			continue;
		const float centre[3] = {0.5f * (t.min[0] + t.max[0]), 0.5f * (t.min[1] + t.max[1]), 0.5f * (t.min[2] + t.max[2])};
		const int shadows = renderShadowMask(centre, 0.5f * std::hypot(t.max[0] - t.min[0], t.max[2] - t.min[2]));
		const float corner[3] = {t.x0, 0.0f, t.z0};
		const float lod[8] = {eye[0] - corner[0], eye[1], eye[2] - corner[2], 0.0f, 1e9f, 1.0f, 0.0f, 0.0f};
		meshDrawTerrainNode(t.deck, t.deckIndices, corner, textures, lod, shadows);
		const float model[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, t.x0, 0, t.z0, 1};
		meshDraw(t.concrete, model, 1.0f, 0.0f, shadows, 1, 1e9f); // a building chunk's materials, never faded out
	}
	stats.triangles = stats.drawn * (kGrid - 1) * (kGrid - 1) * 2;
	return stats;
}
