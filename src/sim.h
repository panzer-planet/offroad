#pragma once

#include <cstdint>

struct DriverInput
{
	float forward = 0;   // -1..1, negative = reverse (auto box)
	float steer = 0;     // -1..1, positive = right
	float brake = 0;     // 0..1
	float handBrake = 0; // 0..1
};

struct SimStatus
{
	float speedKmh;
	float rpm;
	int gear; // -1 reverse, 0 neutral, 1..6
	bool lowRange;
	bool centreDiffLocked;
	float articulationDeg[2]; // front, rear axle roll relative to the chassis
	bool manual;
	float clutch; // engagement 0..1
	float drivelineRpm; // what the wheels would turn the engine at with the clutch in
	bool abs, tractionControl;     // enabled
	bool absActive, tcActive;      // intervening this step
	float handBrake; // last applied handbrake input, 0..1
	float tyrePressure; // bar, all four
	float throttle;     // last applied throttle, 0..1, whoever was driving
	int tiles;          // ground tiles resident (M7 streaming)
	int tileStalls;     // tiles the main thread had to build itself, total
	// Physics steps so far with the body box / an axle housing touching the ground or an obstacle
	// (grounded on a crest, diff on a rock). Counts, so a one-step scrape between frames still shows.
	int chassisContacts, axleContacts;
};

// Ground the tyres can be on. Dirt's grip is VehicleParams::surfaceMu; the rest are fixed here.
enum Surface : uint8_t
{
	kDirt,
	kRock,
	kGravel,
	kMud,
	kSand,
	kSurfaceCount
};

struct SurfaceInfo
{
	const char* name;
	float mu;                // peak grip (dirt: from VehicleParams)
	float rollingResistance; // x load, at nominal tyre pressure
	float soilStiffness;     // N/m^3, how hard the tyre has to press to sink in; 0 = doesn't give
	uint32_t abgr;           // terrain colour
};

// ponytail: one value per surface, no moisture or layering (verify against terramechanics data).
inline constexpr SurfaceInfo kSurfaces[kSurfaceCount] = {
	{"dirt", 0.75f, 0.03f, 0.0f, 0xff467d56},
	{"rock", 0.9f, 0.015f, 0.0f, 0xff707678},
	{"gravel", 0.6f, 0.04f, 3.0e6f, 0xff80919a},
	{"mud", 0.3f, 0.05f, 7.0e5f, 0xff283a4a},
	{"sand", 0.55f, 0.04f, 6.0e5f, 0xff8cc4d8},
};

// Land Rover Defender 110 Puma, the tunable part. Geometry stays constexpr below and in
// sim.cpp because the renderer draws the same boxes. See PLAN.md; "verify" = unconfirmed.
struct VehicleParams
{
	float mass = 2040.0f;           // kg, 110 2.4 kerb; spec databases give 2040-2041 (no official source found)
	float frontWeightShare = 0.53f; // (verify)
	float cogHeight = 0.72f;        // m above ground: tall body, but chassis, axles and engine sit low;
	                                // static stability factor ~1.03 (verify, needs tilt-test data)
	float rideFrequency = 1.3f;     // Hz (verify)
	float dampingRatio = 0.35f;     // (verify)
	float frontBump = 0.085f, frontDroop = 0.105f; // m, ~190 mm total (verify)
	float rearBump = 0.096f, rearDroop = 0.120f;   // m, ~216 mm total (verify)
	float frontAntiRoll = 10000.0f; // Nm/rad, Station Wagon anti-roll bars; ~9 deg/g of body roll (verify)
	float rearAntiRoll = 8000.0f;   // Nm/rad (verify)
	float axleMass = 180.0f;        // kg per axle incl. wheels and tyres (verify)
	float tyreStiffness = 250000.0f; // N/m vertical, 235/85R16 at road pressure (verify)
	float relaxationLength = 0.3f;  // m, carcass lag behind slip (verify)
	float maxSteer = 35.0f;         // degrees, inner wheel, from 12.8 m turning circle
	float wheelInertia = 4.0f;      // kg m^2, ~38 kg steel wheel + 235/85R16 (verify)
	float frontBrakeTorque = 2500.0f, rearBrakeTorque = 1700.0f; // Nm
	float handBrakeTorque = 700.0f; // Nm per wheel equivalent, x4 on the transfer box rear output drum
	float maxTorque = 360.0f;       // Nm @ ~2000 rpm
	float engineInertia = 0.4f;     // kg m^2
	float shiftUpRpm = 3200.0f, shiftDownRpm = 1400.0f; // auto mode shift points
	float axleRatio = 3.54f;
	float transferHigh = 1.211f;
	float transferLow = 3.269f;     // 2007+ LT230 per enthusiast/spec sources; 3.32 was the older box
	float surfaceMu = 0.75f;        // dry dirt; surface materials arrive in M5
	float dragArea = 1.8f;          // m^2, Cd x frontal area: ~0.55 x 3.3 for the Defender's brick (verify)
};

struct ParamInfo
{
	const char* name;
	float VehicleParams::*field;
	float min, max; // file values are clamped to this, and it's the slider range
};

inline constexpr ParamInfo kParams[] = {
	{"mass", &VehicleParams::mass, 1500.0f, 3500.0f},
	{"frontWeightShare", &VehicleParams::frontWeightShare, 0.3f, 0.7f},
	{"cogHeight", &VehicleParams::cogHeight, 0.5f, 1.4f},
	{"rideFrequency", &VehicleParams::rideFrequency, 0.6f, 3.0f},
	{"dampingRatio", &VehicleParams::dampingRatio, 0.05f, 1.5f},
	{"frontBump", &VehicleParams::frontBump, 0.02f, 0.2f},
	{"frontDroop", &VehicleParams::frontDroop, 0.02f, 0.25f},
	{"rearBump", &VehicleParams::rearBump, 0.02f, 0.2f},
	{"rearDroop", &VehicleParams::rearDroop, 0.02f, 0.25f},
	{"frontAntiRoll", &VehicleParams::frontAntiRoll, 0.0f, 80000.0f},
	{"rearAntiRoll", &VehicleParams::rearAntiRoll, 0.0f, 80000.0f},
	{"axleMass", &VehicleParams::axleMass, 80.0f, 300.0f},
	{"tyreStiffness", &VehicleParams::tyreStiffness, 80000.0f, 600000.0f},
	{"relaxationLength", &VehicleParams::relaxationLength, 0.05f, 1.0f},
	{"maxSteer", &VehicleParams::maxSteer, 10.0f, 50.0f},
	{"wheelInertia", &VehicleParams::wheelInertia, 0.5f, 15.0f},
	{"frontBrakeTorque", &VehicleParams::frontBrakeTorque, 0.0f, 6000.0f},
	{"rearBrakeTorque", &VehicleParams::rearBrakeTorque, 0.0f, 6000.0f},
	{"handBrakeTorque", &VehicleParams::handBrakeTorque, 0.0f, 3000.0f},
	{"maxTorque", &VehicleParams::maxTorque, 50.0f, 1000.0f},
	{"engineInertia", &VehicleParams::engineInertia, 0.05f, 2.0f},
	{"shiftUpRpm", &VehicleParams::shiftUpRpm, 1500.0f, 4000.0f},
	{"shiftDownRpm", &VehicleParams::shiftDownRpm, 800.0f, 2500.0f},
	{"axleRatio", &VehicleParams::axleRatio, 2.5f, 6.0f},
	{"transferHigh", &VehicleParams::transferHigh, 0.8f, 2.0f},
	{"transferLow", &VehicleParams::transferLow, 1.5f, 5.0f},
	{"surfaceMu", &VehicleParams::surfaceMu, 0.05f, 1.5f},
	{"dragArea", &VehicleParams::dragArea, 0.0f, 4.0f},
};

struct WheelTelemetry
{
	bool contact;
	float loadN;           // suspension force
	float slipRatio;       // longitudinal
	float slipAngleDeg;
	float groundTorqueNm;  // tractive force at the contact patch x radius
	float travel;          // m from ride height at the wheel end, + = bump
	float wheelSpeed;      // m/s, tread speed (omega x radius)
	float groundSpeed;     // m/s, hub speed along the wheel's heading; differs from wheelSpeed = slip
	int surface;           // Surface under the tyre
	float sinkage;         // m into soft ground
};

// Body box half extents, for rendering the same box the physics uses.
constexpr float kBodyHalfExtents[3] = {0.895f, 0.75f, 2.22f};
constexpr float kWheelbase = 2.794f; // m
constexpr float kTrack = 1.486f;     // m (verify)
constexpr float kWheelRadius = 0.403f;
constexpr float kWheelWidth = 0.235f;
constexpr int kNumWheels = 4;
// Axle housing box, centred between the wheels.
constexpr float kAxleHalfExtents[3] = {0.6f, 0.11f, 0.11f};

// Wheel order: front left, front right, rear left, rear right.
void simInit();
void simShutdown();
// Advances the simulation by exactly one fixed step.
void simStep(const DriverInput& input);
constexpr float kSimStep = 1.0f / 1000.0f;

void simToggleLowRange();
void simToggleCentreDiffLock();
// Manual: simShift picks R/N/1-6 and "reverse" on the pedals brakes. Auto: the box shifts itself.
// ABS and traction control, both on by default like the Puma.
void simToggleAbs();
void simToggleTractionControl();
void simToggleManual();
void simShift(int direction); // +1 up, -1 down
// Scales one tyre's grip, e.g. 0 to put a wheel on ice. Stand-in until M5 surface materials.
void simSetWheelGrip(int wheel, float scale);
// Tyre pressure, all four. Airing down lengthens the contact patch: less sinkage on sand and mud,
// a little more grip on rock, more rolling resistance on hard ground.
constexpr float kNominalTyrePressure = 2.4f; // bar (verify against the Puma handbook)
void simSetTyrePressure(float bar);
Surface simSurfaceAt(float x, float z);
// Test hook: pretend the whole map is one surface (-1 back to the map).
void simOverrideSurface(int surface);

// Static scenery the truck can hit. The game places these with its streamed scenery cells and
// removes them again by the returned handle; tests run without them. A tyre on one grips like its
// surface (rock for trunks and boulders), not like the ground under it.
// A tree trunk: vertical cylinder standing on the ground at (x, z).
uint32_t simAddTrunk(float x, float z, float radius, float height);
// A boulder: convex hull of the given model-space points (y up, base at 0), scaled, rotated by
// yawDeg about +Y and placed at (x, z) sunk `sink` m into the ground.
uint32_t simAddBoulder(float x, float z, float yawDeg, float scale, float sink, const float* points, int count);
// A static triangle mesh in world space (counter-clockwise seen from outside), e.g. concrete obstacles.
uint32_t simAddMesh(const float* xyz, int vertices, const uint32_t* indices, int triangles, Surface surface);
void simRemoveStatic(uint32_t handle);
// Puts the truck back on its wheels where it is.
void simRecover();
// Drops the truck on its wheels at (x, z), heading yawDeg from +Z towards +X, settled to the slope.
void simPlace(float x, float z, float yawDeg);

// Edit freely, then simApplyParams() rebuilds the truck with them where it stands.
VehicleParams& simParams();
void simApplyParams();
// Flat JSON object of numbers. Missing keys keep their current value. False if unreadable.
bool simLoadParams(const char* path);
bool simSaveParams(const char* path);

// Ground height under (x, z), from the resident tile's 1 m grid (see world.h for the map itself).
// The map is picked with worldLoad before simInit.
float simTerrainHeight(float x, float z);
SimStatus simStatus();
WheelTelemetry simWheelTelemetry(int wheel);
// Column-major 4x4 matrices, ready for bgfx.
void simBodyTransform(float out[16]);
void simWheelTransform(int wheel, float out[16]);
void simAxleTransform(int axle, float out[16]);
