#include "scenery.h"
#include "course.h"
#include "model.h"
#include "sim.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace
{
	enum Kind
	{
		kTree,
		kBoulder,
		kGrass,
		kKinds
	};

	struct Item
	{
		Kind kind;
		float x, y, z, yaw, scale;
	};

	struct KindInfo
	{
		const char* file;
		const char* node;     // node name in the GLB
		const char* farNode;  // lighter version past farDistance, or null
		float farDistance;    // m
		float cell;           // m: one chance per grid cell
		float drawDistance;   // m
		bool castShadow;
	};
	// ponytail: two fixed LOD levels by distance; the LOD system in PLAN.md replaces this.
	constexpr KindInfo kKindInfo[kKinds] = {
		{"tree_syringa.glb", "Tree", "TreeFar", 70.0f, 14.0f, 250.0f, true},
		{"boulder_karoo.glb", "Boulder", nullptr, 0.0f, 18.0f, 200.0f, true},
		{"grass_tuft.glb", "GrassTuft", nullptr, 0.0f, 3.0f, 50.0f, false},
	};
	constexpr float kShadowReach = 45.0f; // m from the truck; the sun's shadow map covers 40 m
	constexpr float kTrunkRadius = 0.12f, kTrunkHeight = 2.5f; // model scale; colliders scale with it
	constexpr float kPi = 3.14159265f;
}

static Model s_models[kKinds];
static std::vector<Item> s_items;

// Deterministic per-cell random numbers, so the map is the same every run.
static float cellRandom(int x, int z, uint32_t salt)
{
	uint32_t h = uint32_t(x) * 73856093u ^ uint32_t(z) * 19349663u ^ salt * 83492791u;
	h ^= h >> 13;
	h *= 0x5bd1e995u;
	h ^= h >> 15;
	return float(h & 0xffffff) / float(0x1000000);
}

static float slopeDeg(float x, float z)
{
	const float dx = simTerrainHeight(x + 1.0f, z) - simTerrainHeight(x - 1.0f, z);
	const float dz = simTerrainHeight(x, z + 1.0f) - simTerrainHeight(x, z - 1.0f);
	return std::atan(0.5f * std::sqrt(dx * dx + dz * dz)) * 180.0f / kPi;
}

// Distance from (x, z) to the course centreline.
static float courseDistance(float x, float z)
{
	float best = 1e9f;
	for (const CoursePoint& p : coursePath())
		best = std::min(best, (p.x - x) * (p.x - x) + (p.z - z) * (p.z - z));
	return std::sqrt(best);
}

static bool inMoguls(float x, float z)
{
	return x > -95.0f && x < -30.0f && z > -30.0f && z < 30.0f;
}

void sceneryInit(const char* modelDir)
{
	for (int k = 0; k < kKinds; ++k)
		modelLoad((std::string(modelDir) + kKindInfo[k].file).c_str(), s_models[k]);

	const Terrain& t = simTerrain();
	const float half = 0.5f * float(t.samples - 1) * t.spacing - 10.0f;
	for (int k = 0; k < kKinds; ++k) {
		const float cell = kKindInfo[k].cell;
		const int cells = int(2.0f * half / cell);
		for (int cz = 0; cz < cells; ++cz) {
			for (int cx = 0; cx < cells; ++cx) {
				const float chance = cellRandom(cx, cz, uint32_t(k) * 3u + 1u);
				const float x = -half + (float(cx) + cellRandom(cx, cz, uint32_t(k) * 3u + 2u)) * cell;
				const float z = -half + (float(cz) + cellRandom(cx, cz, uint32_t(k) * 3u + 3u)) * cell;
				const Surface ground = simSurfaceAt(x, z);
				const float slope = slopeDeg(x, z);
				// Keep the course, the spawn and the mogul field clear; the course corridor is wider
				// for things you can hit.
				if (std::sqrt(x * x + z * z) < 25.0f || inMoguls(x, z))
					continue;
				bool place = false;
				float scale = 1.0f;
				switch (Kind(k)) {
				case kTree:
					place = ground == kDirt && slope < 22.0f && chance < 0.22f && courseDistance(x, z) > 10.0f;
					scale = 0.8f + 0.8f * cellRandom(cx, cz, 91u);
					break;
				case kBoulder:
					// More of them where it's rocky, none in the bog.
					place = ground != kMud && chance < (ground == kRock ? 0.6f : 0.12f) && courseDistance(x, z) > 10.0f;
					scale = 0.35f + 0.6f * cellRandom(cx, cz, 92u);
					break;
				case kGrass:
					place = ground == kDirt && slope < 18.0f && chance < 0.35f && courseDistance(x, z) > 4.0f;
					scale = 1.5f + 1.0f * cellRandom(cx, cz, 93u);
					break;
				default:
					break;
				}
				if (!place)
					continue;
				const float yaw = 360.0f * cellRandom(cx, cz, 94u + uint32_t(k));
				s_items.push_back({Kind(k), x, simTerrainHeight(x, z), z, yaw, scale});

				// Colliders: trunks are cylinders; boulders their own (decimated) mesh as a convex hull,
				// sunk a fifth of their height so they sit in the ground rather than on it.
				if (k == kTree) {
					simAddTrunk(x, z, kTrunkRadius * scale, kTrunkHeight * scale);
				} else if (k == kBoulder) {
					const std::vector<float>& points = modelPositions(s_models[kBoulder], kKindInfo[kBoulder].node);
					if (!points.empty()) {
						float height = 0.0f;
						for (size_t i = 1; i < points.size(); i += 3)
							height = std::max(height, points[i]);
						const float sink = 0.2f * height * scale;
						s_items.back().y -= sink;
						simAddBoulder(x, z, yaw, scale, sink, points.data(), int(points.size() / 3));
					}
				}
			}
		}
	}
}

void sceneryShutdown()
{
	for (Model& m : s_models)
		modelDestroy(m);
	s_items.clear();
}

void sceneryDraw(const float eye[3], const float focus[3])
{
	for (const Item& item : s_items) {
		const KindInfo& info = kKindInfo[item.kind];
		const float dx = item.x - eye[0], dz = item.z - eye[2];
		const float distance2 = dx * dx + dz * dz;
		if (distance2 > info.drawDistance * info.drawDistance)
			continue;
		// Only things inside the shadow map's reach can cast into it.
		const float fx = item.x - focus[0], fz = item.z - focus[2];
		const bool casts = info.castShadow && fx * fx + fz * fz < kShadowReach * kShadowReach;
		const char* node = info.farNode && distance2 > info.farDistance * info.farDistance ? info.farNode : info.node;
		// Column-major: yaw about +Y, uniform scale, then translate.
		const float c = std::cos(item.yaw * kPi / 180.0f) * item.scale, s = std::sin(item.yaw * kPi / 180.0f) * item.scale;
		const float mtx[16] = {c, 0, -s, 0, 0, item.scale, 0, 0, s, 0, c, 0, item.x, item.y, item.z, 1};
		modelDraw(s_models[item.kind], node, mtx, casts);
	}
}
