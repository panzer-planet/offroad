#pragma once

// Streamed scenery with dynamic LOD: species from assets/scenery/biome.json placed per 64 m cell
// from a hash (the same every visit), built on the world pool, drawn instanced with LOD by
// projected size, hysteresis, a dithered cross-fade and distance thinning. Trees and boulders get
// physics colliders while their cell is near the truck. See NOTES.md, M7 stage 4.
// Call after simInit (and courseInit on the testground: it keeps clear of the course).
// modelDir null loads the biome table only (no models or atlases, no bgfx): for the tests.
void sceneryInit(const char* modelDir, const char* biomeFile);
void sceneryShutdown();
// A clearing besides the spawn's, nothing growing within radius m of (x, z): the title's parking spot and its camera.
// Before the scenery round it is laid out (sceneryInit clears it).
void sceneryKeepClear(float x, float z, float radius);
// Streams cells around focus (the truck) and draws what the camera at eye sees; now is wall time.
void sceneryDraw(const float eye[3], const float focus[3], double now);
// The reflection probe's face (render.h renderProbeFace) from eye: the big kinds' impostors (2 m and up: trees, the
// tall shrubs) within 300 m, in the cells already built; no LOD state touched.
void sceneryDrawProbe(const float eye[3]);
// Instances and triangles drawn per kind this frame, for the HUD.
const char* sceneryStats();
// Main-thread work this frame, for spike logging: cells added/removed, colliders added/removed.
struct SceneryFrame
{
	int cellsAdded, cellsRemoved, collidersAdded, collidersRemoved;
};
SceneryFrame sceneryFrame();
// Cells queued or still building on the pool, or near ones without their colliders or near kinds yet
// (the loading screen waits for 0).
int sceneryPending();
// Behind the loading screen: no cap on the cells and colliders streamed a frame.
void scenerySetLoading(bool loading);

// Test hooks: the instances a cell would hold (x, z, yaw, scale per instance, flattened), and the
// LOD level picked for a projected size with hysteresis from the current level.
int sceneryKinds();
int sceneryCellInstances(int cx, int cz, int kind, float* out, int max);
int sceneryLodFor(int kind, float pixels, int current);
// Graphics setting: multiplies every LOD threshold (> 1 drops detail sooner, < 1 keeps it longer).
void scenerySetDetail(float scale, float meshScale = 1.0f); // meshScale < 1: the real mesh levels (not the *Far one before an impostor) hold out farther
