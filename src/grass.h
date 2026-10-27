#pragma once

#include <cstdint>
#include <vector>

// Dense clumped grass near the camera (NOTES.md M7 stage 5c): a ring of small cells filled on the
// world pool with clumps of crossed blades, drawn instanced in three LODs, thinning and shrinking
// out with distance onto terrain that carries the same grass colour (grassAt), so there is no
// grass line. Blades sway in the shared wind and lean away from the truck (pushers).

// Where grass grows, from the world functions plus two scales of noise. Pure and thread-safe;
// spacing is the caller's sample spacing (noise finer than it is replaced by its mean), like
// worldHeight's. The terrain stores it per vertex so the ground under and past the blades matches.
struct GrassSample
{
	float density; // 0..1 clumps per placement slot
	float tall;    // 0..1 chance that a clump is a knee-high tussock instead of grazed sward
	float green;   // 0..1 colour bias (wet ground greener), added to the season's greenness
};
GrassSample grassAt(float x, float z, float spacing = 1.0f);
// 0 straw .. 1 green for the real date (southern-hemisphere summer rain: green Dec-Mar, straw in
// July; a winter-rain map the other way round); OFFROAD_MONTH=7.5 overrides, for screenshots.
float grassSeason();

void grassInit();
void grassShutdown();
// Streams cells around the eye and draws them. pushers: spheres (x, y, z, radius) the blades lean
// away from: the wheels and the body now; the trail of where they were is kept here.
void grassDraw(const float eye[3], const float pushers[][4], int pusherCount, double now);
// Graphics setting: how far the grass reaches (m) and how dense it is (0..1).
void grassSetDetail(float range, float density);
// The biome's open grass, 0..1 times the Drakensberg's (fynbos is mostly shrubs). Before streaming.
void grassSetCover(float cover);
// Clumps and triangles drawn, for the HUD.
const char* grassStats();
// Cells not on the GPU yet (the loading screen waits for 0).
int grassPending();
// Behind the loading screen: no cap on uploads a frame (a hitch there is hidden, and it ends sooner).
void grassSetLoading(bool loading);

// A clump's mesh for LOD 0-2, with what vs_grass needs to morph it into the next (grass.cpp). Test hook too.
struct TexturedVertex;
void grassClump(int lod, std::vector<TexturedVertex>& verts, std::vector<uint32_t>& indices);

// Test hook: the clumps a cell holds (x, y, z, yaw, height, scale, green, rnd per clump, flattened),
// in draw order (by rnd).
constexpr float kGrassCell = 8.0f; // m
int grassCellInstances(int cx, int cz, float* out, int max);
