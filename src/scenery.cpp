#include "scenery.h"
#include "course.h"
#include "grass.h"
#include "json.h"
#include "model.h"
#include "sim.h"
#include "world.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

static float s_clearing[3]; // sceneryKeepClear: x, z, radius

namespace
{
	constexpr float kPi = 3.14159265f;
	constexpr int kNearCells = 3;   // ring (in 64 m cells) with every kind, and colliders
	constexpr int kFarCells = 32;   // ring with the kinds marked "far" (~2 km)
	constexpr float kFadeTime = 0.3f;   // s, cross-fade between LOD levels
	constexpr float kHysteresis = 1.1f; // a level switches at 10 % past its threshold
	constexpr float kFovDeg = 60.0f;      // render.cpp's projection
	constexpr int kMaxInstances = 60000;  // per draw list, keeps the transient buffer bounded
	// Ring changes are spread over frames so a teleport (spawn, R) doesn't create thousands of
	// cells and a hundred Jolt bodies in one frame: a 128 ms hitch measured. Behind the loading
	// screen there is no cap.
	constexpr int kCellsPerFrame = 120;    // new or dropped cells
	constexpr int kCollidersPerFrame = 32; // Jolt bodies added or removed (~20 us each with the hulls shared)

	struct Lod
	{
		std::string node;
		float minPixels;
		int index;     // node index in the model; -1: the impostor card
		int triangles;
	};

	struct Kind
	{
		std::string name, file;
		Model model;
		std::vector<Lod> lods;
		float height, scaleMin, scaleMax, cell, chance, chanceOnRock, slopeMax, altMin, altMax, keepClear;
		int wet;          // 0 anywhere, 1 only wet ground, -1 only dry
		uint32_t landuse; // bit per world.h Landuse it grows on (default wild land only)
		float nearBuildings; // m: only within this of a building (yards, farmsteads); 0 anywhere
		bool thin, far, shadow, rows; // rows: on a grid along the field's rows (worldRowAngle), little jitter (orchards, vineyards)
		bool road;                    // on the roads only (their surfaces as listed: rocks in the gravel), not kept off them
		enum Collider { kNoCollider, kTrunk, kHull } collider;
		float trunkRadius, trunkHeight, sink;
		uint32_t surfaces; // bit per Surface
		float tint[3];     // multiplies the model's base colour
		float impostorTint[3]; // the impostor's: tint x impostorGain (biome.json), its level matched to the meshes'
		float cutoff = 0.0f; // > 0: the alpha cut-off of the model's cut-out parts, in place of its own (thin leaves lose coverage to the mips at 0.5)
		bgfx::TextureHandle atlas = BGFX_INVALID_HANDLE; // impostor views, the last Lod when valid
		float impostorSize, impostorBase; // card size (m) and where its bottom sits relative to the base
		std::vector<std::array<float, 4>> exclude; // x0, z0, x1, z1 rectangles
		float pixelScale = 1.0f; // budget feedback: > 1 makes every threshold stricter
		int budgetTriangles = 400000;
		int instances = 0, triangles = 0; // this frame
	};

	struct Inst
	{
		float x, y, z, yaw, scale, rnd;
		uint8_t kind;
		int8_t lod = -2, prevLod = -2; // -1: nothing drawn, -2: never evaluated
		float switchTime = -1.0f;
		uint32_t body = 0xffffffffu; // Jolt body handle while the cell is near
	};

	struct Cell
	{
		int cx, cz;
		std::atomic<int> state{0};          // 0 queued, 1 building, 2 built
		std::atomic<bool> jobDone{false};
		std::vector<Inst> insts;            // far kinds
		std::atomic<int> nearState{0};      // near-only kinds: 0 none, 1 building, 2 built
		std::atomic<bool> nearJobDone{true};
		std::vector<Inst> nearInsts;
		bool wantNear = false, colliders = false;
	};
}

static std::vector<Kind> s_kinds;
static std::unordered_map<uint64_t, std::unique_ptr<Cell>> s_cells;
static int s_ringCx = INT32_MIN, s_ringCz;
static bool s_ringDirty; // cells still to create or drop for the current ring
static std::vector<Instance> s_draw;
static char s_stats[512];
static SceneryFrame s_frame;
static bool s_loading;

static float cellRandom(int x, int z, uint32_t salt)
{
	uint32_t h = uint32_t(x) * 73856093u ^ uint32_t(z) * 19349663u ^ salt * 83492791u;
	h ^= h >> 13;
	h *= 0x5bd1e995u;
	h ^= h >> 15;
	return float(h & 0xffffff) / float(0x1000000);
}

static uint64_t cellKey(int cx, int cz)
{
	return uint64_t(uint32_t(cx)) << 32 | uint32_t(cz);
}

// Distance from (x, z) to the course centreline, if there is a course.
static float courseDistance(float x, float z)
{
	float best = 1e18f;
	for (const CoursePoint& p : coursePath())
		best = std::min(best, (p.x - x) * (p.x - x) + (p.z - z) * (p.z - z));
	return std::sqrt(best);
}

// Places one kind in one cell. Pure: hash, world functions, the course path (read-only).
static void place(const Kind& kind, int k, int cx, int cz, std::vector<Inst>& out)
{
	const MapInfo& map = worldMap();
	const int n = std::max(1, int(std::lround(kLeafSize / kind.cell)));
	const float sub = kLeafSize / float(n);
	const uint32_t salt = uint32_t(k) * 7u;
	// One at (x, z), its randoms by (sx, sz), if everything there allows it.
	auto at = [&](float x, float z, int sx, int sz) {
		if (!(kind.landuse & 1u << (worldLanduse(x, z) & 7)))
			return;
		const Surface ground = worldSurface(x, z);
		if (!(kind.surfaces & (1u << ground)))
			return;
		if (cellRandom(sx, sz, salt + 1u) >= (ground == kRock ? kind.chanceOnRock : kind.chance))
			return;
		if (worldSlope(x, z) > kind.slopeMax)
			return;
		if (kind.road ? worldRoad(x, z, 1.0f) < 0.5f : worldRoad(x, z, 6.0f) > 0.0f)
			return; // off the road and its first 3 m (a 6 m footprint reaches 3 m past its edge); a road kind on it only
		if (worldUnderBridge(x, z, 3.0f))
			return; // nor up through a bridge
		// Nor in or against a building: a tree's trunk a third of its height out, so the crown mostly clears the roof.
		const float clear = 2.0f + 0.3f * kind.height * kind.scaleMax;
		if (worldBuildingDistance(x, z, std::max(clear + 1.0f, kind.nearBuildings)) < clear)
			return;
		if (kind.nearBuildings > 0.0f && worldBuildingDistance(x, z, kind.nearBuildings) >= kind.nearBuildings)
			return;
		const float altitude = worldAltitude(x, z);
		if (altitude < kind.altMin || altitude > kind.altMax)
			return;
		if (const float water = waterLevelAt(x, z); water > -FLT_MAX && worldHeight(x, z) < water + 0.3f)
			return; // nothing grows (or lies) under the sea or in a lake or river
		// Riparian: wet-loving kinds thin out away from the stream lines, dry ones towards them.
		const float wet = worldWetness(x, z);
		if (kind.wet > 0 && cellRandom(sx, sz, salt + 7u) > std::clamp((wet - 0.25f) / 0.4f, 0.0f, 1.0f))
			return;
		if (kind.wet < 0 && cellRandom(sx, sz, salt + 7u) > std::clamp((0.75f - wet) / 0.4f, 0.0f, 1.0f))
			return;
		if ((x - s_clearing[0]) * (x - s_clearing[0]) + (z - s_clearing[1]) * (z - s_clearing[1]) < s_clearing[2] * s_clearing[2])
			return;
		const float dsx = x - map.spawnX, dsz = z - map.spawnZ;
		if (dsx * dsx + dsz * dsz < std::max(8.0f, kind.keepClear) * std::max(8.0f, kind.keepClear))
			return; // the spawn stays clear: the truck shouldn't land in a shrub
		if (!coursePath().empty() && courseDistance(x, z) < kind.keepClear)
			return;
		bool excluded = false;
		for (const auto& r : kind.exclude)
			excluded |= x > r[0] && z > r[1] && x < r[2] && z < r[3];
		if (excluded)
			return;
		Inst inst;
		inst.x = x;
		inst.z = z;
		inst.yaw = 360.0f * cellRandom(sx, sz, salt + 4u);
		inst.scale = kind.scaleMin + (kind.scaleMax - kind.scaleMin) * cellRandom(sx, sz, salt + 5u);
		// Sunk as its collider is (addColliders). A rock deeper by 0.8 x how far the ground (as carved: flat on a road) falls
		// away within its footprint, up to half its height, so its downhill side doesn't hang over the ground.
		const float tall = kind.height * inst.scale, h = worldHeight(x, z);
		float bed = 0.0f;
		if (kind.collider == Kind::kHull) {
			const float r = 0.9f * tall; // the boulders are about as wide either way as they are tall
			const float low = std::min({worldHeight(x + r, z), worldHeight(x - r, z), worldHeight(x, z + r), worldHeight(x, z - r)});
			bed = std::clamp(0.8f * (h - low), 0.0f, 0.5f * tall);
		}
		inst.y = h - kind.sink * tall - bed;
		inst.rnd = cellRandom(sx, sz, salt + 6u);
		inst.kind = uint8_t(k);
		out.push_back(inst);
	};
	if (!kind.rows) { // one a sub-cell, anywhere in it
		for (int j = 0; j < n; ++j)
			for (int i = 0; i < n; ++i) {
				const int sx = cx * n + i, sz = cz * n + j;
				at(float(cx) * kLeafSize + (float(i) + cellRandom(sx, sz, salt + 2u)) * sub, float(cz) * kLeafSize + (float(j) + cellRandom(sx, sz, salt + 3u)) * sub, sx, sz);
			}
		return;
	}
	// Rows: on a grid turned to each field's rows (worldRowAngle), so a leaf takes the points of each field's
	// grid that fall inside it and inside that field.
	const float x0 = float(cx) * kLeafSize, z0 = float(cz) * kLeafSize;
	float angles[8];
	int count = 0;
	for (float sz = 4.0f; sz < kLeafSize; sz += 8.0f) // the landuse grid's cells
		for (float sx = 4.0f; sx < kLeafSize; sx += 8.0f)
			if (const float a = worldRowAngle(x0 + sx, z0 + sz); a >= 0.0f && count < 8 && std::find(angles, angles + count, a) == angles + count)
				angles[count++] = a;
	for (int f = 0; f < count; ++f) {
		const float ux = std::cos(angles[f]), uz = std::sin(angles[f]); // along the rows; v = (-uz, ux) across
		float u0 = FLT_MAX, u1 = -FLT_MAX, v0 = FLT_MAX, v1 = -FLT_MAX;
		for (const float x : {x0, x0 + kLeafSize})
			for (const float z : {z0, z0 + kLeafSize}) {
				const float u = x * ux + z * uz, v = z * ux - x * uz;
				u0 = std::min(u0, u), u1 = std::max(u1, u), v0 = std::min(v0, v), v1 = std::max(v1, v);
			}
		for (int iv = int(std::floor(v0 / sub)); iv <= int(std::floor(v1 / sub)); ++iv)
			for (int iu = int(std::floor(u0 / sub)); iu <= int(std::floor(u1 / sub)); ++iu) {
				const float u = (float(iu) + 0.5f + 0.1f * (cellRandom(iu, iv, salt + 2u) - 0.5f)) * sub;
				const float v = (float(iv) + 0.5f + 0.1f * (cellRandom(iu, iv, salt + 3u) - 0.5f)) * sub;
				const float x = u * ux - v * uz, z = u * uz + v * ux;
				if (x >= x0 && x < x0 + kLeafSize && z >= z0 && z < z0 + kLeafSize && worldRowAngle(x, z) == angles[f])
					at(x, z, iu, iv);
			}
	}
}

static void buildCell(Cell& c, bool nearKinds)
{
	std::vector<Inst> out;
	for (size_t k = 0; k < s_kinds.size(); ++k)
		if (s_kinds[k].far != nearKinds)
			place(s_kinds[k], int(k), c.cx, c.cz, out);
	if (nearKinds) {
		c.nearInsts = std::move(out);
		c.nearState.store(2, std::memory_order_release);
	} else {
		c.insts = std::move(out);
		c.state.store(2, std::memory_order_release);
	}
}

static Cell& cellGet(int cx, int cz, float distance)
{
	std::unique_ptr<Cell>& slot = s_cells[cellKey(cx, cz)];
	if (!slot) {
		slot = std::make_unique<Cell>();
		++s_frame.cellsAdded;
		Cell* c = slot.get();
		c->cx = cx;
		c->cz = cz;
		worldPoolPush(2 + int(distance), [c] { // after physics tiles and the nearest terrain nodes
			int queued = 0;
			if (c->state.compare_exchange_strong(queued, 1))
				buildCell(*c, false);
			c->jobDone.store(true, std::memory_order_release);
		});
	}
	return *slot;
}

// Both return how many bodies they touched, for the per-frame budget.
static int removeColliders(Cell& c)
{
	int n = 0;
	for (Inst& inst : c.insts)
		if (inst.body != 0xffffffffu) {
			simRemoveStatic(inst.body);
			inst.body = 0xffffffffu;
			++s_frame.collidersRemoved;
			++n;
		}
	c.colliders = false;
	return n;
}

static int addColliders(Cell& c)
{
	int n = 0;
	for (Inst& inst : c.insts) {
		const Kind& kind = s_kinds[inst.kind];
		if (kind.collider == Kind::kTrunk) {
			inst.body = simAddTrunk(inst.x, inst.z, kind.trunkRadius * inst.scale, kind.trunkHeight * inst.scale);
			++s_frame.collidersAdded;
			++n;
		} else if (kind.collider == Kind::kHull) {
			++s_frame.collidersAdded;
			++n;
			const std::vector<float>& points = modelPositions(kind.model, kind.lods[0].node.c_str());
			if (!points.empty())
				inst.body = simAddBoulder(inst.x, inst.z, inst.yaw, inst.scale, worldHeight(inst.x, inst.z) - inst.y, // as drawn
					points.data(), int(points.size() / 3));
		}
	}
	c.colliders = true;
	return n;
}

// Keeps the far ring around the truck's cell and the near ring inside it; called when the truck
// changes cell and when a cell is still waiting for colliders.
static void updateRings(const float focus[3])
{
	const int fx = int(std::floor(focus[0] / kLeafSize)), fz = int(std::floor(focus[2] / kLeafSize));
	const int half = (1 << worldLevels()) / 2;
	if (fx != s_ringCx || fz != s_ringCz) {
		s_ringCx = fx;
		s_ringCz = fz;
		s_ringDirty = true;
		for (auto& [key, slot] : s_cells) {
			Cell& c = *slot;
			c.wantNear = std::abs(c.cx - fx) <= kNearCells && std::abs(c.cz - fz) <= kNearCells;
		}
	}
	if (s_ringDirty) {
		// Nearest ring first, a few hundred cells a frame; the near ring always lands in the first.
		int budget = s_loading ? INT32_MAX : kCellsPerFrame;
		for (int r = 0; r <= kFarCells && budget > 0; ++r)
			for (int j = -r; j <= r && budget > 0; ++j)
				for (int i = -r; i <= r && budget > 0; ++i) {
					if (std::max(std::abs(i), std::abs(j)) != r)
						continue;
					const int cx = fx + i, cz = fz + j;
					if (cx < -half || cx >= half || cz < -half || cz >= half || s_cells.count(cellKey(cx, cz)))
						continue;
					Cell& c = cellGet(cx, cz, kLeafSize * float(r));
					c.wantNear = r <= kNearCells;
					--budget;
				}
		for (auto it = s_cells.begin(); it != s_cells.end() && budget > 0;) {
			Cell& c = *it->second;
			const bool outside = std::abs(c.cx - fx) > kFarCells || std::abs(c.cz - fz) > kFarCells;
			if (outside && c.jobDone.load(std::memory_order_acquire) && c.nearJobDone.load(std::memory_order_acquire)) {
				removeColliders(c);
				it = s_cells.erase(it);
				++s_frame.cellsRemoved;
				--budget;
			} else {
				++it;
			}
		}
		s_ringDirty = budget <= 0;
	}
	int colliderBudget = s_loading ? INT32_MAX : kCollidersPerFrame;
	for (auto& [key, slot] : s_cells) {
		Cell& c = *slot;
		if (c.state.load(std::memory_order_acquire) != 2)
			continue;
		if (c.wantNear && c.nearState.load(std::memory_order_acquire) == 0) {
			c.nearState.store(1);
			c.nearJobDone.store(false);
			Cell* p = &c;
			worldPoolPush(1, [p] {
				buildCell(*p, true);
				p->nearJobDone.store(true, std::memory_order_release);
			});
		}
		if (c.wantNear && !c.colliders && colliderBudget > 0)
			colliderBudget -= addColliders(c);
		else if (!c.wantNear && c.colliders && colliderBudget > 0)
			colliderBudget -= removeColliders(c);
		if (!c.wantNear && c.nearState.load(std::memory_order_acquire) == 2 && c.nearJobDone.load(std::memory_order_acquire)) {
			c.nearInsts.clear(); // grass isn't kept for far cells
			c.nearState.store(0);
		}
	}
}

int sceneryKinds()
{
	return int(s_kinds.size());
}

static float s_detailScale = 1.0f, s_meshScale = 1.0f; // graphics setting: > 1 is stricter everywhere

void scenerySetDetail(float scale, float meshScale)
{
	s_detailScale = scale;
	s_meshScale = meshScale;
}

int sceneryLodFor(int k, float pixels, int current)
{
	const Kind& kind = s_kinds[size_t(k)];
	pixels /= kind.pixelScale;
	// Detail below 1 extends only the last level's reach: the *Far meshes are near-invisible twigs where their
	// impostors still read, so High drew barer ground than Medium.
	const int last = int(kind.lods.size()) - 1;
	auto threshold = [&](int l) {
		if (l == last)
			return kind.lods[size_t(l)].minPixels * s_detailScale;
		// With three or more levels the one before the last is the *Far mesh: it keeps its own threshold.
		const float mesh = last >= 2 && l == last - 1 ? 1.0f : s_meshScale;
		return kind.lods[size_t(l)].minPixels * std::max(s_detailScale, 1.0f) * mesh;
	};
	// Finest level whose threshold the size clears; the current level holds on 10 % past its own
	// thresholds, so a size sitting on a threshold doesn't flap.
	int target = -1;
	for (int l = int(kind.lods.size()) - 1; l >= 0; --l)
		if (pixels >= threshold(l))
			target = l;
	// OFFROAD_FORCELOD=n: every drawn plant at level n (or its last), for matching the levels' brightness (impostorGain).
	if (static const char* force = std::getenv("OFFROAD_FORCELOD"); force && target >= 0)
		return std::min(std::atoi(force), last);
	if (current < -1 || target == current)
		return target;
	if (target < current || current == -1) { // finer: needs the extra margin
		return pixels >= (target >= 0 ? threshold(target) : 0.0f) * kHysteresis ? target : current;
	}
	// coarser (or nothing): the current level hangs on a little under its threshold
	return pixels < threshold(current) / kHysteresis ? target : current;
}

static float frustumPlanes[6][4];

static bool boxVisible(const float min[3], const float max[3])
{
	for (int p = 0; p < 6; ++p) {
		const float x = frustumPlanes[p][0] >= 0.0f ? max[0] : min[0];
		const float y = frustumPlanes[p][1] >= 0.0f ? max[1] : min[1];
		const float z = frustumPlanes[p][2] >= 0.0f ? max[2] : min[2];
		if (frustumPlanes[p][0] * x + frustumPlanes[p][1] * y + frustumPlanes[p][2] * z + frustumPlanes[p][3] < 0.0f)
			return false;
	}
	return true;
}

static void instanceMatrix(const Inst& inst, float fade, Instance& out)
{
	const float c = std::cos(inst.yaw * kPi / 180.0f) * inst.scale, s = std::sin(inst.yaw * kPi / 180.0f) * inst.scale;
	const Instance m = {{c, 0.0f, -s, fade}, {0.0f, inst.scale, 0.0f, 0.0f}, {s, 0.0f, c, 0.0f}, {inst.x, inst.y, inst.z, 1.0f}};
	out = m;
}

static void impostorInstance(const Inst& inst, const Kind& kind, float fade, Instance& out)
{
	const Instance m = {{inst.x, inst.y, inst.z, fade},
		{inst.yaw * kPi / 180.0f, kind.impostorSize * inst.scale, kind.impostorBase * inst.scale, 0.0f}, {}, {}};
	out = m;
}

void sceneryDrawProbe(const float eye[3])
{
	constexpr float kReach = 300.0f;
	float viewProj[16];
	renderViewProj(viewProj);
	for (int p = 0; p < 6; ++p) // boxVisible's planes, the face's now (sceneryDraw sets them again each frame)
		for (int c = 0; c < 4; ++c) {
			const float r3 = viewProj[4 * c + 3], ri = viewProj[4 * c + (p / 2 == 0 ? 0 : p / 2 == 1 ? 1 : 2)];
			frustumPlanes[p][c] = p % 2 == 0 ? r3 + ri : r3 - ri;
		}
	static std::vector<std::vector<Instance>> lists;
	lists.resize(s_kinds.size());
	for (auto& l : lists)
		l.clear();
	for (auto& [key, slot] : s_cells) {
		const Cell& c = *slot;
		if (c.state.load(std::memory_order_acquire) != 2)
			continue;
		float min[3], max[3];
		worldNodeBox({0, c.cx + (1 << worldLevels()) / 2, c.cz + (1 << worldLevels()) / 2}, min, max);
		max[1] += 8.0f;
		if (worldBoxDistance(eye, min, max) > kReach || !boxVisible(min, max))
			continue;
		for (const Inst& inst : c.insts) {
			const Kind& kind = s_kinds[inst.kind];
			const float dx = inst.x - eye[0], dz = inst.z - eye[2];
			if (!bgfx::isValid(kind.atlas) || kind.height * inst.scale < 2.0f || dx * dx + dz * dz > kReach * kReach
				|| lists[inst.kind].size() >= size_t(kMaxInstances))
				continue;
			lists[inst.kind].emplace_back();
			impostorInstance(inst, kind, 1.0f, lists[inst.kind].back());
		}
	}
	for (size_t k = 0; k < s_kinds.size(); ++k)
		if (!lists[k].empty())
			meshDrawImpostors(s_kinds[k].atlas, s_kinds[k].impostorTint, lists[k].data(), int(lists[k].size()), eye);
}

void sceneryDraw(const float eye[3], const float focus[3], double now)
{
	s_frame = {};
	updateRings(focus);
	float viewProj[16];
	renderViewProj(viewProj);
	// Frustum planes from the view-projection (same as world.cpp's, which is private).
	for (int p = 0; p < 6; ++p)
		for (int c = 0; c < 4; ++c) {
			const float r3 = viewProj[4 * c + 3], ri = viewProj[4 * c + (p / 2 == 0 ? 0 : p / 2 == 1 ? 1 : 2)];
			frustumPlanes[p][c] = p % 2 == 0 ? r3 + ri : r3 - ri;
		}

	// Per kind and level: instances to draw, split by which shadow cascades they cast into
	// (0: none, 1: the far cascade only, 2: all).
	struct List
	{
		std::vector<Instance> lists[3];
	};
	float cascadeCentre[kMaxCascades][3], cascadeRadius[kMaxCascades];
	const int cascades = renderShadowCascades();
	for (int c = 0; c < cascades; ++c)
		renderShadowSphere(c, cascadeCentre[c], cascadeRadius[c]);
	// Kept from frame to frame: made and freed each frame, the few MB of lists cost 10-40 ms frames
	// now and then (freeing them back to the system).
	static std::vector<std::vector<List>> lists;
	lists.resize(s_kinds.size());
	for (size_t k = 0; k < s_kinds.size(); ++k) {
		lists[k].resize(s_kinds[k].lods.size());
		for (List& l : lists[k])
			for (std::vector<Instance>& v : l.lists)
				v.clear();
		s_kinds[k].instances = s_kinds[k].triangles = 0;
	}
	// Projected height in pixels = height / distance x pixels per radian (viewport height / fov).
	const float pixelsPerRadian = 1080.0f / (2.0f * std::tan(0.5f * kFovDeg * kPi / 180.0f));
	const float t = float(now);
	auto emit = [&](Inst& inst, const Kind& kind, int lod, float fade, float distance) {
		if (lod < 0)
			return;
		List& list = lists[inst.kind][size_t(lod)];
		// Mesh levels of shadow kinds cast: the finest into every cascade whose sphere holds them,
		// coarser ones (and anything far off) only into the last; impostors never.
		int which = 0;
		if (kind.shadow && cascades > 0 && kind.lods[size_t(lod)].index >= 0) {
			const float p[3] = {inst.x, inst.y, inst.z};
			const float last = cascadeRadius[cascades - 1];
			const float dl = worldBoxDistance(p, cascadeCentre[cascades - 1], cascadeCentre[cascades - 1]);
			if (dl < last)
				which = 1;
			if (lod == 0 && cascades > 1 && worldBoxDistance(p, cascadeCentre[0], cascadeCentre[0]) < cascadeRadius[cascades - 2] + 5.0f)
				which = 2;
		}
		std::vector<Instance>& out = list.lists[which];
		if (out.size() >= size_t(kMaxInstances))
			return;
		out.emplace_back();
		if (kind.lods[size_t(lod)].index < 0)
			impostorInstance(inst, kind, fade, out.back());
		else
			instanceMatrix(inst, fade, out.back());
		(void)distance;
	};
	auto visit = [&](Inst& inst) {
		Kind& kind = s_kinds[inst.kind];
		const float dx = inst.x - eye[0], dy = inst.y - eye[1], dz = inst.z - eye[2];
		const float distance = std::max(std::sqrt(dx * dx + dy * dy + dz * dz), 0.5f);
		const float pixels = kind.height * inst.scale / distance * pixelsPerRadian;
		int lod = sceneryLodFor(int(inst.kind), pixels, inst.lod);
		// Thinning: small things get sparser towards their end distance, each in or out by its own random number
		// (the switch cross-fades below, over kFadeTime). Fading by distance instead left a plant parked in its band
		// half dissolved, and the band slid with the budget's pixelScale, so bushes dissolved and came back at any
		// distance. A margin either side of the switch so that wobble can't flicker one.
		if (kind.thin) {
			const float end = kind.height * inst.scale * pixelsPerRadian / (kind.lods.back().minPixels * kind.pixelScale * s_detailScale);
			const float density = 1.0f - std::clamp((distance - 0.55f * end) / (0.45f * end), 0.0f, 1.0f);
			if (density < inst.rnd + (inst.lod >= 0 ? -0.03f : 0.03f))
				lod = -1;
		}
		if (inst.lod <= -2) {
			inst.lod = int8_t(lod); // first sight: no fade-in
		} else if (lod != inst.lod) {
			inst.prevLod = inst.lod;
			inst.lod = int8_t(lod);
			inst.switchTime = t;
		}
		const float blend = inst.switchTime < 0.0f ? 1.0f : (t - inst.switchTime) / kFadeTime;
		if (blend < 1.0f && inst.prevLod >= -1) {
			// Cross-fade: the new level takes the pixels under the noise threshold, the old the rest.
			emit(inst, kind, inst.lod, std::max(blend, 1e-3f), distance);
			emit(inst, kind, inst.prevLod, -std::max(blend, 1e-3f), distance);
		} else {
			emit(inst, kind, inst.lod, 1.0f, distance);
		}
	};
	for (auto& [key, slot] : s_cells) {
		Cell& c = *slot;
		if (c.state.load(std::memory_order_acquire) != 2)
			continue;
		float min[3], max[3];
		worldNodeBox({0, c.cx + (1 << worldLevels()) / 2, c.cz + (1 << worldLevels()) / 2}, min, max);
		max[1] += 8.0f; // tallest tree
		if (!boxVisible(min, max))
			continue;
		for (Inst& inst : c.insts)
			visit(inst);
		if (c.nearState.load(std::memory_order_acquire) == 2)
			for (Inst& inst : c.nearInsts)
				visit(inst);
	}

	// Draw, and feed the triangle count back into next frame's thresholds (budget).
	int pos = 0;
	for (size_t k = 0; k < s_kinds.size(); ++k) {
		Kind& kind = s_kinds[k];
		for (size_t l = 0; l < kind.lods.size(); ++l) {
			const Lod& lod = kind.lods[l];
			for (int which = 0; which < 3; ++which) {
				const std::vector<Instance>* list = &lists[k][l].lists[which];
				if (list->empty())
					continue;
				const int mask = which == 2 ? kShadowAll : which == 1 ? 1 << (cascades - 1) : 0;
				kind.instances += int(list->size());
				kind.triangles += int(list->size()) * lod.triangles;
				if (lod.index < 0) {
					meshDrawImpostors(kind.atlas, kind.impostorTint, list->data(), int(list->size()), eye);
					continue;
				}
				for (const ModelPart& part : kind.model.nodes[size_t(lod.index)]) {
					const float material[4] = {part.material[0] * kind.tint[0], part.material[1] * kind.tint[1],
						part.material[2] * kind.tint[2], part.material[3] > 0.0f && kind.cutoff > 0.0f ? kind.cutoff : part.material[3]};
					meshDrawInstanced(part.mesh, part.texture, material, list->data(), int(list->size()), mask,
						kind.collider != Kind::kHull); // rocks (the hulls) don't sway
				}
			}
		}
		// Thinned counts go with 1 / pixelScale^2, so the square root lands on the budget in one step;
		// capped at 3 % a frame so it eases there instead of flapping. The detail setting scales the
		// budget the same way, or the feedback would undo it for kinds the near ring already caps.
		const float budget = float(kind.budgetTriangles) / (s_detailScale * s_detailScale);
		kind.pixelScale = std::max(1.0f, kind.pixelScale
			* std::clamp(std::sqrt(float(kind.triangles) / budget), 0.97f, 1.03f));
		pos += std::snprintf(s_stats + pos, sizeof(s_stats) - size_t(pos), "%s %d/%dk%s  ", kind.name.c_str(), kind.instances,
			kind.triangles / 1000, kind.pixelScale > 1.01f ? "!" : "");
		if (size_t(pos) >= sizeof(s_stats) - 1)
			break;
	}
}

const char* sceneryStats()
{
	return s_stats;
}

SceneryFrame sceneryFrame()
{
	return s_frame;
}

int sceneryCellInstances(int cx, int cz, int kind, float* out, int max)
{
	std::vector<Inst> insts;
	place(s_kinds[size_t(kind)], kind, cx, cz, insts);
	int n = 0;
	for (const Inst& inst : insts) {
		if (n + 4 > max)
			break;
		out[n++] = inst.x;
		out[n++] = inst.z;
		out[n++] = inst.yaw;
		out[n++] = inst.scale;
	}
	return n / 4;
}

void sceneryKeepClear(float x, float z, float radius)
{
	s_clearing[0] = x, s_clearing[1] = z, s_clearing[2] = radius;
}

void sceneryInit(const char* modelDir, const char* biomeFile)
{
	s_clearing[2] = 0.0f;
	std::ifstream file(biomeFile);
	std::stringstream buffer;
	buffer << file.rdbuf();
	const Json biome = Json::parse(buffer.str());
	const Json& table = biome[worldMap().name];
	grassSetCover(biome["grass"].num(1.0f));
	if (table.type != Json::kArray)
		std::fprintf(stderr, "%s: no scenery for map %s\n", biomeFile, worldMap().name);
	static const char* const kSurfaceNames[kSurfaceCount] = {"dirt", "rock", "gravel", "mud", "sand", "tarmac", "scree"};
	// Each kind's model and impostor load on a thread of their own (~1 s one after another, mostly
	// decoding images), then join the table in file order: the order salts the placement hash.
	auto load = [&](const Json& j, Kind& kind) {
		kind.name = j["name"].str();
		kind.file = j["file"].str();
		if (modelDir && !modelLoad((std::string(modelDir) + kind.file).c_str(), kind.model)) {
			std::fprintf(stderr, "can't load %s%s\n", modelDir, kind.file.c_str());
			return false;
		}
		for (const Json& l : j["lods"].items) {
			const int index = modelDir ? modelNode(kind.model, l[0].str()) : 0;
			if (index < 0) {
				std::fprintf(stderr, "%s: no node %s\n", kind.file.c_str(), l[0].str());
				continue;
			}
			kind.lods.push_back({l[0].str(), l[1].num(1.0f), index, modelDir ? kind.model.triangles[size_t(index)] : 0});
		}
		if (kind.lods.empty())
			return false;
		if (!modelDir && j["impostor"].type == Json::kString) {
			kind.lods.push_back({"impostor", j["impostorPixels"].num(2.0f), -1, 2});
		} else if (j["impostor"].type == Json::kString) {
			const std::string dir(biomeFile, std::string(biomeFile).find_last_of('/') + 1);
			kind.atlas = textureLoadFile((dir + j["impostor"].str()).c_str());
			if (bgfx::isValid(kind.atlas)) {
				kind.lods.push_back({"impostor", j["impostorPixels"].num(2.0f), -1, 2});
				kind.impostorSize = j["impostorSize"].num(1.0f);
				kind.impostorBase = j["impostorBase"].num(0.0f);
			} else {
				std::fprintf(stderr, "can't load impostor %s\n", j["impostor"].str());
			}
		}
		kind.height = j["height"].num(1.0f);
		kind.scaleMin = j["scale"][0].num(1.0f);
		kind.scaleMax = j["scale"][1].num(1.0f);
		kind.cell = std::max(j["cell"].num(8.0f), 0.5f);
		kind.chance = j["chance"].num(0.1f);
		kind.chanceOnRock = j["chanceOnRock"].num(kind.chance);
		kind.slopeMax = j["slope"].num(1.0f);
		kind.altMin = j["altitude"][0].num(-1e9f);
		kind.altMax = j["altitude"][1].num(1e9f);
		kind.wet = int(j["wet"].num(0.0f));
		static const char* const kLanduse[] = {"wild", "farmland", "orchard", "olive", "vineyard"};
		kind.landuse = j["landuse"].type == Json::kArray ? 0u : 1u;
		for (uint32_t u = 0; u < 5; ++u)
			if (j["landuse"].contains(kLanduse[u]))
				kind.landuse |= 1u << u;
		kind.nearBuildings = j["nearBuildings"].num(0.0f);
		kind.cutoff = j["cutoff"].num(0.0f);
		kind.rows = j["rows"].num(0.0f) != 0.0f;
		kind.thin = j["thin"].num(0.0f) != 0.0f;
		kind.far = j["far"].num(0.0f) != 0.0f;
		kind.shadow = j["shadow"].num(0.0f) != 0.0f;
		kind.road = j["road"].num(0.0f) != 0.0f;
		kind.keepClear = j["keepClear"].num(0.0f);
		kind.collider = j["collider"].is("trunk") ? Kind::kTrunk : j["collider"].is("hull") ? Kind::kHull : Kind::kNoCollider;
		if (kind.collider != Kind::kNoCollider && !kind.far) // addColliders walks the far kinds' instances only
			std::fprintf(stderr, "scenery: %s has a collider but isn't \"far\": it won't get one\n", kind.name.c_str());
		kind.trunkRadius = j["trunk"][0].num(0.1f);
		kind.trunkHeight = j["trunk"][1].num(2.0f);
		kind.sink = j["sink"].num(0.0f);
		kind.budgetTriangles = int(j["budget"].num(400000.0f));
		for (int c = 0; c < 3; ++c) { // authored by eye on sRGB colours: to linear light
			kind.tint[c] = std::pow(j["tint"][c].num(1.0f), 2.2f);
			kind.impostorTint[c] = kind.tint[c] * j["impostorGain"].num(1.0f);
		}
		kind.surfaces = 0;
		for (int s = 0; s < kSurfaceCount; ++s)
			if (j["surfaces"].contains(kSurfaceNames[s]))
				kind.surfaces |= 1u << s;
		if (kind.surfaces & (1u << kGravel)) // the steep slopes were gravel before scree: what grew there still does
			kind.surfaces |= 1u << kScree;
		for (const Json& r : j["exclude"].items)
			kind.exclude.push_back({r[0].num(), r[1].num(), r[2].num(), r[3].num()});
		return true;
	};
	std::vector<Kind> kinds(table.items.size());
	std::vector<char> ok(kinds.size());
	std::vector<std::thread> threads;
	for (size_t k = 0; k < kinds.size(); ++k)
		threads.emplace_back([&, k] { ok[k] = load(table.items[k], kinds[k]); });
	for (std::thread& t : threads)
		t.join();
	for (size_t k = 0; k < kinds.size(); ++k)
		if (ok[k])
			s_kinds.push_back(std::move(kinds[k]));
	s_ringCx = INT32_MIN;
	s_stats[0] = 0;
}

void sceneryShutdown()
{
	worldPoolDrain();
	for (auto& [key, c] : s_cells)
		removeColliders(*c);
	s_cells.clear();
	for (Kind& kind : s_kinds) {
		modelDestroy(kind.model);
		if (bgfx::isValid(kind.atlas))
			bgfx::destroy(kind.atlas);
	}
	s_kinds.clear();
}

void scenerySetLoading(bool loading)
{
	s_loading = loading;
}

int sceneryPending()
{
	int n = s_ringDirty; // cells not even queued yet
	for (const auto& [key, c] : s_cells)
		n += c->state.load(std::memory_order_acquire) != 2 || (c->wantNear && (!c->colliders || c->nearState.load(std::memory_order_acquire) != 2));
	return n;
}
