#pragma once

#include "sim.h"

#include <functional>

// The ground as a function of position, for every consumer (physics tiles, render nodes, scenery).
// A map is the procedural "testground" or assets/maps/<name>/ from tools/import_dem.py: a 32 m DEM
// crop plus deterministic detail noise. See PLAN.md, M7.
struct MapInfo
{
	const char* name = nullptr; // null until worldLoad
	float size;                 // m across, kLeafSize << levels; the map spans -size/2 .. size/2
	float spawnX, spawnZ, spawnHeading; // heading in degrees from +Z towards +X
	bool real;                  // DEM map: no course, markers or scenery yet (stage 4/6)
};
// mapDir holds <name>/map.json + height.r16; ignored for "testground". False if the files are missing.
bool worldLoad(const char* name, const char* mapDir);
void worldUnload(); // also stops the worker pool
const MapInfo& worldMap();

constexpr float kLeafSize = 64.0f; // m: a physics tile, and the finest render node

// Ground height. spacing is the caller's sample spacing: detail noise with wavelengths under
// 2 x spacing is left out, so a coarse LOD mesh doesn't alias the 1 m bumps and the geomorph fades
// them in. Physics samples at 1 m. Pure and thread-safe.
float worldHeight(float x, float z, float spacing = 1.0f);
// Rise over run of the DEM (no detail noise): what surface and texture choice are based on, so
// every LOD level agrees and the ground under the tyre is what's drawn.
float worldSlope(float x, float z);
Surface worldSurface(float x, float z);
// Quadtree over the map: level 0 nodes are kLeafSize m, each level doubles; the root is the map.
int worldLevels();
// Height bounds (with margin) of node (level, ix, iz), for culling and LOD distance.
void worldNodeBounds(int level, int ix, int iz, float& lo, float& hi);

// Worker pool shared by physics tiles and render nodes; lower priority runs first. Threads start
// on first use. Jobs must not touch Jolt bodies or bgfx: hand results back to the main thread.
void worldPoolPush(int priority, std::function<void()> job);
// Blocks until every queued job has run; call before freeing anything a job may write to.
void worldPoolDrain();
