#include "grass.h"
#include "course.h"
#include "render.h"
#include "world.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#ifdef _WIN32
#define timegm _mkgmtime
#define gmtime_r(t, tm) gmtime_s(tm, t)
#define localtime_r(t, tm) localtime_s(tm, t)
#endif
#include <memory>
#include <unordered_map>
#include <vector>

namespace
{
	constexpr int kSlots = 32;                  // placement slots per cell side: 0.25 m apart
	constexpr float kLod0 = 12.0f, kLod1 = 26.0f; // m from the eye to a cell: full clumps, then fewer blades
	constexpr float kMorph[2] = {4.0f, 8.0f};     // m before each switch over which the clumps morph into the next
	constexpr int kBlades = 14, kRows[3] = {3, 2, 1};
	constexpr float kWidth[3] = {0.012f, 0.022f, 0.04f};
	constexpr int kUploadsPerFrame = 24;        // cells, so a teleport fills the ring over a few frames
	constexpr int kRemovalsPerFrame = 48;

	struct Clump
	{
		float x, y, z, yaw, height, scale, green, rnd; // grassInstanceLayout
	};

	struct Cell
	{
		int cx, cz;
		std::atomic<int> state{0}; // 0 queued, 1 building, 2 built, 3 uploaded
		std::atomic<bool> jobDone{false};
		std::vector<Clump> clumps; // by rnd, so a prefix is a thinned-out field
		float minY = 0.0f, maxY = 0.0f;
		bgfx::VertexBufferHandle vb = BGFX_INVALID_HANDLE;
		uint32_t count = 0;
	};
}

static std::unordered_map<uint64_t, std::unique_ptr<Cell>> s_cells;
static Mesh s_lods[3];
static int s_lodTriangles[3];
static float s_range = 40.0f, s_density = 0.7f;
static float s_cover = 1.0f; // the biome's share of open grass (grassSetCover)
static char s_stats[96];
struct TrailPoint
{
	float p[4];
	double t;
};
static TrailPoint s_trail[32]; // the last pusher (the body) every 50 ms, for the blades springing back
static int s_trailAt;

static uint32_t hash(int x, int z, uint32_t salt)
{
	uint32_t h = uint32_t(x) * 73856093u ^ uint32_t(z) * 19349663u ^ salt * 83492791u;
	h ^= h >> 13;
	h *= 0x5bd1e995u;
	h ^= h >> 15;
	return h;
}

static float random01(int x, int z, uint32_t salt)
{
	return float(hash(x, z, salt) & 0xffffff) / float(0x1000000);
}

static float valueNoise(float x, float z, uint32_t salt)
{
	const float fx = std::floor(x), fz = std::floor(z);
	const int ix = int(fx), iz = int(fz);
	float u = x - fx, v = z - fz;
	u = u * u * (3.0f - 2.0f * u);
	v = v * v * (3.0f - 2.0f * v);
	const float a = random01(ix, iz, salt), b = random01(ix + 1, iz, salt);
	const float c = random01(ix, iz + 1, salt), d = random01(ix + 1, iz + 1, salt);
	return a + (b - a) * u + (c - a) * v + (a - b - c + d) * u * v;
}

static float smoothstep(float e0, float e1, float x)
{
	const float t = std::clamp((x - e0) / (e1 - e0), 0.0f, 1.0f);
	return t * t * (3.0f - 2.0f * t);
}

GrassSample grassAt(float x, float z, float spacing)
{
	// Dirt only (no rock, gravel, mud or sand), and like the terrain's grass texture weight: grass on
	// the flat giving way to bare earth from ~20 degrees (terrain.cpp). None on a road, coming back over
	// a couple of metres past its edge (worldRoad's footprint reaches spacing / 2 past it).
	if (worldSurface(x, z, false) != kDirt)
		return {};
	const float road = 1.0f - smoothstep(0.0f, 0.5f, worldRoad(x, z, std::max(spacing, 4.0f)));
	if (road <= 0.0f || worldBuildingDistance(x, z, 2.0f) < 1.5f) // and none in a house
		return {};
	const float slope = worldSlope(x, z);
	const float flat = std::clamp((1.0f / std::sqrt(1.0f + slope * slope) - 0.88f) / 0.06f, 0.0f, 1.0f);
	if (flat <= 0.0f)
		return {};
	const float wet = worldWetness(x, z);
	// Irrigated: lucerne fields thick and green whatever the season, some grass under the orchards and vines.
	const int use = worldLanduse(x, z) & 7;
	if (use == kFarmland)
		return {flat * (0.8f + 0.2f * (spacing < 2.0f ? valueNoise(x / 2.1f, z / 2.1f, 2) : 0.5f)), 0.12f, 1.0f};
	const float cover = use != kWild ? std::max(s_cover, 0.4f) : s_cover;
	// Two scales of clumping: swathes and bare patches tens of metres across, tufts within them.
	// A noise finer than the caller's spacing is its mean, so coarse terrain doesn't alias it.
	const float patch = spacing < 16.0f ? valueNoise(x / 29.0f, z / 29.0f, 1) : 0.5f;
	const float tuft = spacing < 2.0f ? valueNoise(x / 2.1f, z / 2.1f, 2) : 0.5f;
	GrassSample g;
	g.density = cover * flat * road * worldGrassLine(x, z) * smoothstep(0.15f, 0.5f, patch + 0.35f * wet) * (0.45f + 0.55f * tuft);
	// Grazed sward everywhere, knee-high tussocks where it's wetter (and the odd one anywhere).
	g.tall = 0.03f + 0.6f * std::clamp((wet - 0.2f) * 2.5f, 0.0f, 1.0f) * (0.3f + 0.7f * tuft);
	g.green = std::clamp(0.45f + 0.5f * wet + 0.3f * (patch - 0.5f) + 0.2f * (tuft - 0.5f), 0.0f, 1.0f);
	return g;
}

float grassSeason()
{
	float month; // 0 = start of January .. 12
	if (const char* forced = std::getenv("OFFROAD_MONTH")) {
		month = std::strtof(forced, nullptr) - 1.0f;
	} else {
		const std::time_t now = std::time(nullptr);
		std::tm local{};
		localtime_r(&now, &local);
		month = float(local.tm_yday) / 365.25f * 12.0f;
	}
	// ponytail: two southern-hemisphere curves, by map.json "rainfall"; a curve per map (or from the
	// latitude) when there is a map elsewhere. Mid-month greenness. Summer rain (Drakensberg,
	// Highveld): green through the rains, straw-gold in July, the new growth coming through in October.
	// Winter rain (the Cape): green May-September, golden in February and March.
	static constexpr float kSummer[12] = {0.9f, 0.9f, 0.8f, 0.55f, 0.3f, 0.12f, 0.05f, 0.05f, 0.2f, 0.45f, 0.7f, 0.85f};
	static constexpr float kWinter[12] = {0.3f, 0.1f, 0.08f, 0.3f, 0.6f, 0.85f, 0.9f, 0.9f, 0.85f, 0.65f, 0.45f, 0.3f};
	if (worldMap().evenRain)
		return 0.6f; // sub-Antarctic: wet and cold all year, the tussock never cures to straw
	const float* green = worldMap().winterRain ? kWinter : kSummer;
	const float m = std::fmod(month - 0.5f + 12.0f, 12.0f);
	const int a = int(m) % 12, b = (a + 1) % 12;
	return green[a] + (green[b] - green[a]) * (m - float(int(m)));
}

// The terrain's own surface where the clump stands: the finest LOD's 1 m grid of worldHeight, split
// on the (x, z)-(x+1, z+1) diagonal like terrain.cpp's mesh, so roots neither float nor sink.
static float groundHeight(float x, float z)
{
	const float fx = std::floor(x), fz = std::floor(z), u = x - fx, v = z - fz;
	const float a = worldHeight(fx, fz), d = worldHeight(fx + 1.0f, fz + 1.0f);
	if (v > u) {
		const float c = worldHeight(fx, fz + 1.0f);
		return a + u * (d - c) + v * (c - a);
	}
	const float b = worldHeight(fx + 1.0f, fz);
	return a + u * (b - a) + v * (d - b);
}

// Places one cell's clumps. Pure: hash, world functions, the course path (read-only).
static void place(int cx, int cz, std::vector<Clump>& out)
{
	const float sub = kGrassCell / float(kSlots), x0 = float(cx) * kGrassCell, z0 = float(cz) * kGrassCell;
	// The testground's course is a track: keep it bare (only cells near it pay for the check).
	const std::vector<CoursePoint>& course = coursePath();
	std::vector<CoursePoint> near;
	for (const CoursePoint& p : course)
		if (std::abs(p.x - x0 - 4.0f) < 12.0f && std::abs(p.z - z0 - 4.0f) < 12.0f)
			near.push_back(p);
	for (int j = 0; j < kSlots; ++j) {
		for (int i = 0; i < kSlots; ++i) {
			const int sx = cx * kSlots + i, sz = cz * kSlots + j;
			const float x = x0 + (float(i) + random01(sx, sz, 1)) * sub, z = z0 + (float(j) + random01(sx, sz, 2)) * sub;
			const GrassSample g = grassAt(x, z);
			if (random01(sx, sz, 3) >= g.density)
				continue;
			bool onTrack = false;
			for (const CoursePoint& p : near)
				onTrack |= (p.x - x) * (p.x - x) + (p.z - z) * (p.z - z) < 3.5f * 3.5f;
			if (onTrack)
				continue;
			Clump c;
			const bool tall = random01(sx, sz, 4) < g.tall;
			const float r = random01(sx, sz, 5);
			c.height = tall ? 0.38f + 0.25f * r : 0.09f + 0.11f * r; // knee-high tussock or ankle-high sward
			c.scale = (tall ? 1.4f : 1.1f) + 0.6f * random01(sx, sz, 6);
			c.yaw = 6.2831853f * random01(sx, sz, 7);
			c.green = g.green;
			c.rnd = random01(sx, sz, 8);
			c.x = x;
			c.z = z;
			c.y = groundHeight(x, z);
			out.push_back(c);
		}
	}
	std::sort(out.begin(), out.end(), [](const Clump& a, const Clump& b) { return a.rnd < b.rnd; });
}

int grassCellInstances(int cx, int cz, float* out, int max)
{
	std::vector<Clump> clumps;
	place(cx, cz, clumps);
	int n = 0;
	for (const Clump& c : clumps) {
		if (n + 8 > max)
			break;
		std::copy(&c.x, &c.x + 8, out + n);
		n += 8;
	}
	return n / 8;
}

// A clump of crossed blades, unit height (each blade 0.65-1), roots within ~0.12 m of the centre,
// leaning outwards and tapering to a point; rows of vertices up each blade so it can bend. LOD 0 has
// kBlades, LOD 1 every second of the same blades and LOD 2 every fourth, wider, so a clump far off covers
// the same ground with fewer blades, and vs_grass can morph one into the next before the switch: the
// blades the next LOD drops thin to nothing (u + 1 marks them), the rest widen to its width (v: the
// vertex's signed half-width across the blade, the face normal giving the direction). u is a random per
// blade (green or straw, brightness), one per kBlades-th of 0..1 (fs_grass offsets it per clump).
void grassClump(int lod, std::vector<TexturedVertex>& verts, std::vector<uint32_t>& indices)
{
	const int stride = 1 << lod, rows = kRows[lod];
	for (int b = 0; b < kBlades; b += stride) {
		const float az = 6.2831853f * (float(b) + 0.6f * random01(b, kBlades, 11)) / float(kBlades);
		const float root = 0.03f + 0.09f * random01(b, kBlades, 12), lean = 0.15f + 0.35f * random01(b, kBlades, 13);
		const float height = 0.65f + 0.35f * random01(b, kBlades, 14), w = kWidth[lod] * (0.7f + 0.6f * random01(b, kBlades, 15));
		const float rnd = (float(b) + random01(b, kBlades, 16)) / float(kBlades), twist = 1.2f * (random01(b, kBlades, 17) - 0.5f);
		const float u = rnd + (lod < 2 && b % (2 * stride) != 0 ? 1.0f : 0.0f);
		const float dx = std::cos(az), dz = std::sin(az);
		const float sx = -std::sin(az + twist), sz = std::cos(az + twist); // across the blade
		// Face normal: across x up the blade, (sx, 0, sz) x (dx lean, 1, dz lean).
		float nx = -sz, ny = sz * dx * lean - sx * dz * lean, nz = sx;
		const float nl = std::sqrt(nx * nx + ny * ny + nz * nz);
		nx /= nl;
		ny /= nl;
		nz /= nl;
		const uint32_t first = uint32_t(verts.size());
		for (int k = 0; k <= rows; ++k) {
			const float t = float(k) / float(rows);
			const float cx = dx * (root + lean * t * t), cz = dz * (root + lean * t * t), y = height * t;
			if (k == rows) {
				verts.push_back({cx, y, cz, nx, ny, nz, u, 0.0f});
				break;
			}
			const float half = 0.5f * w * (1.0f - t);
			verts.push_back({cx - sx * half, y, cz - sz * half, nx, ny, nz, u, -half});
			verts.push_back({cx + sx * half, y, cz + sz * half, nx, ny, nz, u, half});
		}
		for (int k = 0; k < rows; ++k) {
			const uint32_t a = first + uint32_t(2 * k);
			if (k == rows - 1)
				indices.insert(indices.end(), {a, a + 1, a + 2});
			else
				indices.insert(indices.end(), {a, a + 1, a + 3, a, a + 3, a + 2});
		}
	}
}

void grassInit()
{
	// LOD 0 ~70 triangles, then half the blades twice as wide, then four flat blades.
	for (int lod = 0; lod < 3; ++lod) {
		std::vector<TexturedVertex> verts;
		std::vector<uint32_t> indices;
		grassClump(lod, verts, indices);
		s_lods[lod] = meshCreateTextured(verts, indices);
		s_lodTriangles[lod] = int(indices.size() / 3);
	}
	s_stats[0] = 0;
}

static void destroyCell(Cell& c)
{
	if (bgfx::isValid(c.vb))
		bgfx::destroy(c.vb);
	c.vb = BGFX_INVALID_HANDLE;
}

void grassShutdown()
{
	worldPoolDrain();
	for (auto& [key, c] : s_cells)
		destroyCell(*c);
	s_cells.clear();
	std::fill(std::begin(s_trail), std::end(s_trail), TrailPoint{}); // the last map's, as at startup
	s_trailAt = 0;
	for (Mesh& m : s_lods)
		if (bgfx::isValid(m.vb))
			meshDestroy(m);
}

void grassSetCover(float cover)
{
	s_cover = cover;
}

static bool s_loading;

void grassSetLoading(bool loading)
{
	s_loading = loading;
}

void grassSetDetail(float range, float density)
{
	s_range = range;
	s_density = density;
}

const char* grassStats()
{
	return s_stats;
}

static uint64_t cellKey(int cx, int cz)
{
	return uint64_t(uint32_t(cx)) << 32 | uint32_t(cz);
}

// Horizontal distance from (x, z) to a cell's square.
static float cellDistance(int cx, int cz, float x, float z)
{
	const float dx = std::max({float(cx) * kGrassCell - x, 0.0f, x - float(cx + 1) * kGrassCell});
	const float dz = std::max({float(cz) * kGrassCell - z, 0.0f, z - float(cz + 1) * kGrassCell});
	return std::sqrt(dx * dx + dz * dz);
}

void grassDraw(const float eye[3], const float pushers[][4], int pusherCount, double now)
{
	// Ring: every cell within reach of the eye, built on the pool nearest first; cells a cell past
	// it go (once their job has run), a few a frame.
	const float fadeStart = 0.55f * s_range, reach = s_range + 1.0f;
	const int ex = int(std::floor(eye[0] / kGrassCell)), ez = int(std::floor(eye[2] / kGrassCell));
	const int r = int(std::ceil(reach / kGrassCell));
	const float half = 0.5f * worldMap().size;
	for (int j = -r; j <= r; ++j)
		for (int i = -r; i <= r; ++i) {
			const int cx = ex + i, cz = ez + j;
			const float d = cellDistance(cx, cz, eye[0], eye[2]);
			if (d > reach || float(cx) * kGrassCell < -half || float(cx + 1) * kGrassCell > half
				|| float(cz) * kGrassCell < -half || float(cz + 1) * kGrassCell > half)
				continue;
			std::unique_ptr<Cell>& slot = s_cells[cellKey(cx, cz)];
			if (slot)
				continue;
			slot = std::make_unique<Cell>();
			Cell* c = slot.get();
			c->cx = cx;
			c->cz = cz;
			worldPoolPush(2 + int(d), [c] { // after physics tiles and the nearest terrain
				int queued = 0;
				if (c->state.compare_exchange_strong(queued, 1)) {
					place(c->cx, c->cz, c->clumps);
					float lo = 1e9f, hi = -1e9f;
					for (const Clump& k : c->clumps) {
						lo = std::min(lo, k.y);
						hi = std::max(hi, k.y + k.height);
					}
					c->minY = lo;
					c->maxY = hi;
					c->state.store(2, std::memory_order_release);
				}
				c->jobDone.store(true, std::memory_order_release);
			});
		}
	int uploads = 0, removals = 0;
	for (auto it = s_cells.begin(); it != s_cells.end();) {
		Cell& c = *it->second;
		if (cellDistance(c.cx, c.cz, eye[0], eye[2]) > reach + kGrassCell && c.jobDone.load(std::memory_order_acquire)
			&& removals < kRemovalsPerFrame) {
			destroyCell(c);
			it = s_cells.erase(it);
			++removals;
			continue;
		}
		if (c.state.load(std::memory_order_acquire) == 2 && (uploads < kUploadsPerFrame || s_loading)) {
			for (Clump& k : c.clumps) { // relative to the cell's corner, which the draw adds back
				k.x -= float(c.cx) * kGrassCell;
				k.z -= float(c.cz) * kGrassCell;
			}
			if (!c.clumps.empty())
				c.vb = bgfx::createVertexBuffer(bgfx::copy(c.clumps.data(), uint32_t(c.clumps.size() * sizeof(Clump))),
					grassInstanceLayout());
			c.count = uint32_t(c.clumps.size());
			c.clumps = {};
			c.state.store(3, std::memory_order_relaxed);
			++uploads;
		}
		++it;
	}

	// Pushers: the caller's, then where the last one (the body) was 0.25, 0.5 and 0.9 s ago, smaller
	// each time, so flattened blades spring back behind the truck.
	if (pusherCount > 0 && now - s_trail[(s_trailAt + 31) % 32].t >= 0.05) {
		std::copy(pushers[pusherCount - 1], pushers[pusherCount - 1] + 4, s_trail[s_trailAt].p);
		s_trail[s_trailAt].t = now;
		s_trailAt = (s_trailAt + 1) % 32;
	}
	float push[8][4] = {};
	const int current = std::min(pusherCount, 5);
	for (int i = 0; i < current; ++i)
		std::copy(pushers[i], pushers[i] + 4, push[i]);
	static constexpr float kAges[3] = {0.25f, 0.5f, 0.9f}, kShrink[3] = {0.8f, 0.55f, 0.3f};
	for (int k = 0; k < 3 && pusherCount > 0; ++k) {
		const TrailPoint* best = nullptr;
		for (const TrailPoint& p : s_trail)
			if (p.t > 0.0 && (!best || std::abs(now - p.t - kAges[k]) < std::abs(now - best->t - kAges[k])))
				best = &p;
		if (best && std::abs(now - best->t - kAges[k]) < 0.1)
			for (int c = 0; c < 4; ++c)
				push[current + k][c] = c < 3 ? best->p[c] : best->p[3] * kShrink[k];
	}
	renderSetGrass(grassSeason(), fadeStart, s_range, s_density, push);

	// Draw: per cell its LOD by distance, and only the prefix of clumps dense enough to show there.
	float viewProj[16], planes[6][4];
	renderViewProj(viewProj);
	worldFrustumPlanes(viewProj, planes);
	int clumps = 0, triangles = 0;
	for (auto& [key, slot] : s_cells) {
		Cell& c = *slot;
		if (c.state.load(std::memory_order_relaxed) != 3 || c.count == 0 || !bgfx::isValid(c.vb))
			continue; // (invalid: bgfx out of buffers; as an instance buffer it would crash the draw)
		const float d = cellDistance(c.cx, c.cz, eye[0], eye[2]);
		const float density = s_density * std::clamp((s_range - d) / (s_range - fadeStart), 0.0f, 1.0f);
		const uint32_t count = std::min(c.count, uint32_t(std::ceil(float(c.count) * (density + 0.1f))));
		if (density <= 0.0f || count == 0)
			continue;
		const float min[3] = {float(c.cx) * kGrassCell - 1.0f, c.minY, float(c.cz) * kGrassCell - 1.0f};
		const float max[3] = {float(c.cx + 1) * kGrassCell + 1.0f, c.maxY + 0.3f, float(c.cz + 1) * kGrassCell + 1.0f};
		if (!worldBoxInFrustum(planes, min, max))
			continue;
		const int lod = d < kLod0 ? 0 : d < kLod1 ? 1 : 2;
		const float corner[3] = {float(c.cx) * kGrassCell, 0.0f, float(c.cz) * kGrassCell};
		// Morphed fully into the next LOD by its switch: every clump is at least as far as its cell.
		const float end = lod == 0 ? kLod0 : kLod1;
		const float morph[4] = {lod < 2 ? end - kMorph[lod] : 1e9f, 1.0f / kMorph[std::min(lod, 1)],
			lod < 2 ? kWidth[lod + 1] / kWidth[lod] : 1.0f, kWidth[lod]};
		meshDrawGrass(s_lods[lod], c.vb, count, corner, morph);
		clumps += int(count);
		triangles += int(count) * s_lodTriangles[lod];
	}
	std::snprintf(s_stats, sizeof(s_stats), "grass %d clumps %dk tris", clumps, triangles / 1000);
}

int grassPending()
{
	int n = 0;
	for (const auto& [key, c] : s_cells)
		n += c->state.load(std::memory_order_acquire) != 3;
	return n;
}
