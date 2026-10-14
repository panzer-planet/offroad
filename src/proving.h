#pragma once

#include <cstdint>
#include <string>
#include <vector>

struct DriverInput;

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

// The elk test (--map elk, ISO 3888-2 obstacle avoidance): a station whose readout is "elk" gets the
// standard's three cone lanes, sized for the truck loaded at provingInit, as loose cones (simAddCone).
// The cones stand back up when the truck drives into the station; the lanes start kElkLead m in.
constexpr float kElkLead = 15.0f;
struct ProvingElk
{
	float x, z, fx, fz;               // the first gate's centre, and down the course
	float lanes[3][4];                // per lane: v from, v to (m past the first gate), u of its centre (m left), width
	std::vector<float> coneXz;        // where each cone stands, x, z
	std::vector<uint32_t> cones;      // their bodies
	float entryKmh, maxRoll, maxLatG; // this run: speed at the first gate (lift off there), deg, g
	int conesHit, lanesMissed;        // missed: the truck's centre outside a lane at its middle (gone round it)
	bool finished, passed;            // out past the last gate; every cone standing, every lane driven, upright
};

// After worldLoad("proving" or "elk") and simInit. False if the file can't be read.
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
// The elk test, null on a map without one; and one cone's model (base at the origin, y up, paint colours).
const ProvingElk* provingElk();
const ProvingGeometry& provingConeGeometry();
// The elk test's scripted driver, one physics step: holds kmh to the first gate, then off the throttle and
// down the lanes' centre lines looking `look` s ahead, the wheel turned at most `rate` a second (a
// gamepad's is 1.7). Keep `in` from step to step: its steer is the wheel's position.
void provingElkDriver(float kmh, float rate, float look, DriverInput& in);
// Static tip angle from the CoG height and the track, degrees.
float provingTipAngle();
