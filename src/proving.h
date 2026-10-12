#pragma once

#include <cstdint>
#include <string>
#include <vector>

// The proving ground (--map proving): concrete and timber obstacles from assets/maps/proving/
// obstacles.json, built into static Jolt meshes plus matching render geometry, and the readouts of
// the station the truck is in. The flat gravel, troughs and gullies are terrain (world.cpp).
// No bgfx here, so the tests can drive the course headless.
struct ProvingVertex
{
	float x, y, z, nx, ny, nz, u, v;
	uint32_t abgr; // paint only
};
struct ProvingGeometry
{
	std::vector<ProvingVertex> verts;
	std::vector<uint32_t> indices;
};
enum ProvingMaterial { kConcrete, kBark, kPaint, kProvingMaterials }; // paint has no collider
struct ProvingRock
{
	float x, z, yaw, scale, sink; // boulder model placement, sink in m
};
struct ProvingLabel
{
	float pos[3];
	std::string text;
	bool big;         // a station sign
	float facing[2];  // x, z the sign faces (only readable from that side); 0, 0 for lane labels
};

// After worldLoad("proving") and simInit. False if the file can't be read.
bool provingInit(const char* file);
void provingShutdown();
const ProvingGeometry& provingGeometry(int material);
const std::vector<ProvingRock>& provingRocks();
const std::vector<ProvingLabel>& provingLabels();

// Every physics step: which station the truck is in and what it is doing there.
void provingUpdate(double simTime);
// The HUD panel for the current station (empty when there is none) and a warning (empty if none).
const std::string& provingPanel();
const std::string& provingWarning();
// For the tests: the station the truck is in (-1 none), and the RTI ramp score so far (0 none).
int provingStation();
float provingRti();
// Where to put the truck to drive into station i (0-based), facing in.
bool provingStationStart(int i, float& x, float& z, float& headingDeg);
// Static tip angle from the CoG height and the track, degrees.
float provingTipAngle();
