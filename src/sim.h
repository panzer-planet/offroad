#pragma once

#include "audio.h"

#include <cstddef>
#include <cstdint>
#include <vector>

struct DriverInput
{
	float forward = 0;   // -1..1, negative = reverse (auto box)
	float steer = 0;     // -1..1, positive = right
	float brake = 0;     // 0..1
	float handBrake = 0; // 0..1
	float shiftDemand = 0; // 0..1, what the auto box's shift map reads when more than forward: a driver (the road autopilot)
	                       // holding the pedal under what it wants, so it still holds the gear a firmer foot would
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
	float tyrePressure; // bar, what the compressor last set all four to (each tyre's own: WheelTelemetry)
	float throttle;     // last applied throttle, 0..1, whoever was driving
	float brake;        // last applied foot brake, 0..1, whoever was driving (the brake lights)
	int tiles;          // ground tiles resident (M7 streaming)
	int tileStalls;     // tiles the main thread had to build itself, total
	// Physics steps so far with the body box / an axle housing touching the ground or an obstacle
	// (grounded on a crest, diff on a rock). Counts, so a one-step scrape between frames still shows.
	int chassisContacts, axleContacts;
	bool partTime;                 // the vehicle's transfer: centreDiffLocked then means 4H/4L, else 2H
	bool frontLocked, rearLocked;  // axle diff locks
	bool engineOn, engineRunning;  // switched on (cranking until it runs), and firing
	bool flooded;                  // the air intake is under water: stalled, won't start
	bool stalled;                  // dragged under engine.stallRpm by the load: stopped until restarted
	float waterDepth;              // m of water over the ground at the truck (0 on dry land)
	float fuel, fuelRate;          // litres in the tank (VehicleParams::fuelTank full), and burning now in L/h
	bool crawl;                    // the ECU's crawl is holding VehicleParams::crawlRpm
	double odometer;               // m driven since this truck was built (this session), as the speedo reads the speed
};

// Ground the tyres can be on. Dirt's grip is VehicleParams::surfaceMu; the rest are fixed here.
enum Surface : uint8_t
{
	kDirt,
	kRock,
	kGravel,
	kMud,
	kSand,
	kTarmac, // sealed roads (worldSurface on a paved road, NOTES.md roads stage 2)
	kScree,  // loose stones on the steep slopes (worldSurface): poor grip, it ploughs, and spinning digs in
	kSurfaceCount
};

struct SurfaceInfo
{
	const char* name;
	float mu;                // peak grip (dirt: from VehicleParams)
	float drop;              // share of the tyre curve's fall past peak slip: 1 firm, less where it ploughs
	float rollingResistance; // x load, at nominal tyre pressure
	float soilStiffness;     // N/m^3, how hard the tyre has to press to sink in; 0 = doesn't give
	uint32_t abgr;           // terrain colour
};

// ponytail: one value per surface, no moisture or layering (verify against terramechanics data).
inline constexpr SurfaceInfo kSurfaces[kSurfaceCount] = {
	{"dirt", 0.75f, 1.0f, 0.03f, 0.0f, 0xff467d56},
	{"rock", 0.9f, 1.0f, 0.015f, 0.0f, 0xff707678},
	{"gravel", 0.65f, 0.6f, 0.04f, 3.0e6f, 0xff80919a}, // graded, compacted road gravel (~0.65-0.75); loose is nearer 0.5
	{"mud", 0.3f, 0.3f, 0.05f, 7.0e5f, 0xff283a4a},
	{"sand", 0.55f, 0.3f, 0.04f, 6.0e5f, 0xff8cc4d8},
	{"tarmac", 0.86f, 1.0f, 0.012f, 0.0f, 0xff4a4a4a}, // dry asphalt, an A/T tyre's peak (~0.75 g steady on a 110 with load sensitivity): 0.9 with kGripScale (sim.cpp)
	// Loose shale and stones over the rock, 22-40 degrees: grip ~0.6 (verify); softer than graded gravel, so the tread
	// sinks a little and spinning throws it out (ruts). Straight up it goes at 20 degrees, struggles at 25, not 30.
	{"scree", 0.6f, 0.5f, 0.05f, 2.0e6f, 0xff78848a},
};

// One box of the chassis collider, in the body frame: origin bodyCentreHeight above the ground at
// ride height, +X left, +Y up, +Z forward.
struct BodyShape
{
	float centre[3];
	float halfExtents[3];
	float rotation[3]; // degrees about X, Y, Z (that order); optional in the file

	bool operator==(const BodyShape&) const = default;
};

// One vehicle, everything about it the physics needs: vehicles/<id>/vehicle.json (grouped, see
// kParams for where each number lives), and its engine sound from sound.json next to it. The defaults are the Land Rover Defender 110 Puma and mirror
// vehicles/defender110/vehicle.json (a test checks). See NOTES.md; "verify" = unconfirmed.
struct VehicleParams
{
	char name[64] = "Land Rover Defender 110 Puma 2.4 TDCi";
	char model[64] = "defender110.glb"; // in assets/models: Body, Wheel_FL/FR/RL/RR, a Main_Headlights material
	// body
	float mass = 2040.0f;           // kg, 110 2.4 kerb; spec databases give 2040-2041 (no official source found)
	float frontWeightShare = 0.53f; // (verify)
	float cogHeight = 0.8f;         // m above ground, kerb: static stability factor 0.93, among the lowest on the
	                                // road. 0.72 (SSF 1.03) was over the ~0.8-0.9 g its tyres give on tarmac: it
	                                // slid, never rolled. AMS's elk rolled a 2007 110 at 60 km/h (verify, tilt test)
	float dragArea = 1.8f;          // m^2, Cd x frontal area: ~0.55 x 3.3 for the Defender's brick (verify)
	float wheelbase = 2.794f;       // m
	float track = 1.486f;           // m (verify)
	float frontAxleOffset = 1.52f;  // m ahead of the body box centre, ~0.7 m front overhang
	float bodyCentreHeight = 1.25f; // body frame origin above ground at ride height
	// The chassis' inertia is a solid box this size around its CoG (mass and cogHeight above), whatever
	// the collider's shape.
	float halfExtents[3] = {0.895f, 0.75f, 2.22f};
	// The collider, so the truck grounds where the real one does: approach ~49 deg, breakover ~25 deg,
	// departure ~34 deg (Land Rover's figures for the 110 Station Wagon on 235/85R16; verify the
	// heights against a real chassis). Heights below are above the ground at ride height.
	static constexpr int kMaxShapes = 8;
	BodyShape shapes[kMaxShapes] = {
		{{0.0f, 0.07f, 0.0f}, {0.895f, 0.68f, 2.22f}, {}},   // body tub, 0.64 m .. 2.0 m, bumper to tail
		{{0.0f, -0.78f, 0.123f}, {0.5f, 0.15f, 0.947f}, {}}, // chassis rails, sills and floor between the axles, from 0.32 m
		{{0.0f, -0.63f, -2.07f}, {0.6f, 0.04f, 0.15f}, {}},  // rear crossmember, from 0.58 m
	};
	int shapeCount = 3;
	// suspension
	float rideFrequency = 1.45f;    // Hz (verify)
	float dampingRatio = 0.67f;     // symmetric; 0.35 floated: three pitch swings after a dip (2026-10-15), 0.5 rolled on a 40 km/h flick
	float coilSpacing = 1.0f;       // m between the coils on one axle (verify)
	float frontBump = 0.085f, frontDroop = 0.105f; // m, ~190 mm total (verify)
	float rearBump = 0.096f, rearDroop = 0.120f;   // m, ~216 mm total (verify)
	float frontAntiRoll = 10500.0f; // Nm/rad, Station Wagon anti-roll bars; ~9 deg/g of body roll (verify)
	float rearAntiRoll = 7500.0f;   // Nm/rad (verify)
	float axleMass = 180.0f;        // kg per axle incl. wheels and tyres (verify); independent: both corners' unsprung mass
	float axleHalfExtents[3] = {0.6f, 0.11f, 0.11f}; // axle housing box, centred between the wheels
	// Bump stop rubbers and limit straps: rate builds over the first few cm, and they soak up energy
	// rather than bouncing the axle back (verify rates against a real stop's load curve).
	float stopRate = 300000.0f;     // N/m once fully engaged
	float stopRamp = 0.02f;         // m to reach full rate
	float stopDamping = 5000.0f;    // N s/m, ~half critical on the unsprung corner
	// Per axle, front then rear (suspension.front.type): "solidAxle" or "independent". An independent axle is
	// two hubs, each sliding straight up and down in the body on its own spring at the wheel (motion ratio 1:
	// the file's rates are wheel rates), its anti-roll bar a spring between the two sides' travel. No axle
	// housing to ground on, so what hits rocks is the body: sump, exhaust, floor (chassis.shapes).
	bool independent[2] = {false, false};
	// tyres
	float wheelRadius = 0.403f, wheelWidth = 0.235f; // m, 235/85R16
	float tyreStiffness = 250000.0f; // N/m vertical, 235/85R16 at road pressure (verify)
	float relaxationLength = 0.3f;  // m, carcass lag behind slip (verify)
	float wheelInertia = 4.0f;      // kg m^2, ~38 kg steel wheel + 235/85R16 (verify)
	float nominalPressure = 2.4f;   // bar (verify against the Puma handbook)
	float surfaceMu = 0.75f;        // peak grip on dry dirt; the other surfaces are in kSurfaces
	// This tyre on the other surfaces, x kSurfaces' mu (an all-terrain's): a road tyre grips more on tarmac
	// and far less in mud and sand. Dirt has none: surfaceMu above is this tyre's own.
	float surfaceGrip[kSurfaceCount - 1] = {1.0f, 1.0f, 1.0f, 1.0f, 0.97f, 1.0f}; // [surface - 1]; tarmac 0.97: the 110's narrow 235s
	// Magic Formula shape for an all-terrain tyre, no E term (verify against test data). Peak at ~10% slip
	// ratio, 77% of it at full spin (71% spinning flat out) on firm ground; peak at ~12 degrees slip angle.
	float bx = 17.0f, cx = 1.5f, by = 12.0f, cy = 1.3f;
	float maxSlip = 1.0f;           // carcass deflection limit, as combined slip
	float lowSpeed = 2.0f;          // m/s below which the carcass spring gets damping
	float lowSpeedDamping = 0.5f;   // fraction of critical
	float verticalDamping = 1000.0f; // N s/m
	// steering
	float maxSteer = 35.0f;         // degrees, inner wheel, from 12.8 m turning circle
	// engine
	float maxTorque = 360.0f;       // Nm @ ~2000 rpm
	float idleRpm = 750.0f;
	float stallRpm = 350.0f;        // dragged under this with the clutch in, it stops (verify: a diesel's ~350-450)
	float cutRpm = 4400.0f;         // fuel cut; brochure has >= 90% power to 4350 rpm (exact cut unverified)
	float engineInertia = 0.4f;     // kg m^2
	float motoringDrag = 0.2f;      // diesel's motoring friction at the cut, x peak torque (verify)
	// Turbo lag: the share of the curve's torque that comes from boost, missing until the turbo has
	// spooled (sound.engine.turbo spoolUp/spoolDown), and the rpm from which full throttle holds full
	// boost (below it, proportionally less). The curve is the steady state, so only sudden throttle feels it.
	float boostTorque = 0.45f;      // 0 = no lag (verify: a guess, like the Land Cruiser's)
	float fullBoostRpm = 1750.0f;   // Puma: torque builds to its 2000 rpm peak
	// Air intake, m above the ground at ride height: under water it swallows it and the engine stops.
	// Puma: in the front wing, its bottom ~0.9 m up (owners' figure, verify); Land Rover rates it to
	// wade 0.5 m, the margin being the bow wave and the fan.
	float intakeHeight = 0.9f;
	// Fuel: tank litres (Puma 110: 75 L, verify) and swept volume in litres, which sets the friction the
	// engine burns fuel against at idle (Puma 2402 cc).
	float fuelTank = 75.0f;
	float speedoMaxKmh = 160.0f;    // the dashboard speedometer's full scale
	float displacement = 2.4f;
	bool petrol = false;            // engine.fuel "petrol" or "diesel": what a litre holds and how well it's burnt
	// rpm, fraction of peak. Land Rover figures: 360 Nm at 2000 rpm, 90 kW (122 PS) at 3500, >= 85 % torque
	// from 1500 and >= 90 % power from 2200 to 4350 rpm. 90 kW caps torque past 2000: it can't hold 360 Nm
	// to 2500 (that's 94 kW), so power plateaus at 88-90 kW from 2500 to 3500. Below 1500 is a guess.
	static constexpr int kMaxCurvePoints = 16;
	float torqueCurve[kMaxCurvePoints][2] = {{0.0f, 0.5f}, {750.0f, 0.55f}, {1500.0f, 0.85f}, {2000.0f, 1.0f},
		{2500.0f, 0.94f}, {3000.0f, 0.79f}, {3500.0f, 0.68f}, {4000.0f, 0.57f}, {4400.0f, 0.5f}};
	int curvePoints = 9;
	// transmission
	static constexpr int kMaxGears = 10;
	float gears[kMaxGears] = {5.443f, 2.839f, 1.721f, 1.223f, 1.000f, 0.742f}; // MT82 (verify)
	int gearCount = 6;
	float reverse = 4.935f;         // Puma 6-speed, per enthusiast/spec sources (no official source found)
	float axleRatio = 3.54f;
	float transferHigh = 1.211f;
	float transferLow = 3.269f;     // 2007+ LT230 per enthusiast/spec sources; 3.32 was the older box
	float clutchCapacity = 1.4f;    // x max engine torque
	float efficiency = 0.92f;       // gearbox, transfer box and axles together, of the torque through the clutch (verify)
	float shiftTime = 0.25f;        // s with the clutch out for a gear change
	float shiftUpRpm = 3200.0f, shiftDownRpm = 1400.0f; // auto mode shift points, flat out
	float shiftUpLightRpm = 0.0f; // auto: upshift up to half pedal; 0 = shiftUpRpm whatever the pedal
	// drivetrain. Permanent (the Defender's LT230): open centre diff, C locks it. Part-time: 2H drives the
	// rear axle only, 4H and 4L tie the front prop shaft rigidly to the rear one, no centre diff.
	bool partTime = false;
	// Front-wheel drive (drivetrain.type "fwd"): the gearbox drives the front axle's open diff directly. No
	// transfer box (transferHigh/Low unused), so no low range and no centre diff; the handbrake is on the rear wheels.
	bool fwd = false;
	bool frontLocker = false, rearLocker = false; // axle diff locks fitted
	// brakes
	float frontBrakeTorque = 2500.0f, rearBrakeTorque = 1700.0f; // Nm
	float handBrakeTorque = 1050.0f; // Nm per wheel equivalent, x4 on the transfer box rear output drum
	// Puma driver aids. ABS keeps braked wheels near peak grip; traction control (Land Rover's ETC)
	// brakes a spinning wheel. Thresholds are guesses at the real system's (verify).
	float absSlip = 0.07f;          // target slip under ABS, a little short of the tyre's peak (~96% of it)
	float absMinSpeed = 2.0f;       // m/s; below this ABS lets the wheels lock to stop
	float tcSlip = 0.15f;           // allowed spin over ground speed
	float tcMinSlip = 1.0f;         // m/s of tread speed always allowed, so it can dig in
	// ETC brakes through the ABS modulator's pump, not the pedal: the pressure builds over tcRampTime
	// and tops out well short of a full stop, so a lifted wheel in a twister is held back only so far
	// (owner's report: "far less effective in axle twisters", verify).
	float tcMaxTorque = 1000.0f;    // Nm a wheel at most
	float tcRampTime = 0.7f;        // s from nothing to tcMaxTorque (and back, when the spin stops)
	// Fitted or not, and on at the start: "on", "off" or "none" in the file (aids.abs.mode, aids.tractionControl.mode).
	enum Aid : uint8_t { kAidNone, kAidOff, kAidOn };
	Aid absAid = kAidOn, tcAid = kAidOn;
	EngineSound sound;

	// Virtual ECU, the file's "ecu" block; without one the engine is mechanical: the pedal is the fuel
	// rack, no road-speed limiter, no crawl, and the same idle governor on engine.idleRpm (a mechanical
	// diesel's governor holds idle too). ecu.idleRpm, when given, is the same idleRpm field.
	bool ecu = true;
	// Pedal -> torque demand, [pedal, demand] 0..1, pedal rising, ending at [1, 1]: [0] high range, [1] low.
	// Puma: gentle and progressive in high, long-travel and soft in low (guess, tune by feel).
	float pedalMap[2][kMaxCurvePoints][2] = {{{0.0f, 0.0f}, {0.25f, 0.15f}, {0.5f, 0.4f}, {0.75f, 0.7f}, {1.0f, 1.0f}},
		{{0.0f, 0.0f}, {0.25f, 0.08f}, {0.5f, 0.2f}, {0.75f, 0.45f}, {1.0f, 1.0f}}};
	int pedalPoints[2] = {5, 5};
	// Crawl: with the pedal released in these gears and ranges (and rolling, if crawlMoving), the idle
	// governor holds crawlRpm instead (Puma: 1100 in low 1st and R, owner reports, verify). 0 = none.
	float crawlRpm = 1100.0f;
	uint8_t crawlRanges = 2;      // bit 0 high, bit 1 low
	uint16_t crawlGears = 3;      // bit 0 reverse, bit g gear g
	bool crawlMoving = true;
	float speedLimitKmh = 132.0f; // road-speed limiter, 0 = none

	bool operator==(const VehicleParams&) const = default;
};

// The scalars: where each lives in the file, and its range. Arrays (shapes, torqueCurve, gears...)
// are read and written by hand in sim.cpp.
struct ParamInfo
{
	const char* path;   // "engine.idleRpm": nested objects in the file; "sound.*" is sound.json
	size_t offset;      // of the float in VehicleParams
	float min, max;     // file values are clamped to this, and it's the slider range
	const char* legacy = nullptr; // its key in the old flat params/defender.json
};

inline float& paramRef(VehicleParams& p, const ParamInfo& info)
{
	return *reinterpret_cast<float*>(reinterpret_cast<char*>(&p) + info.offset);
}

#define VEHICLE_PARAM(path, field, min, max, ...) {path, offsetof(VehicleParams, field), min, max, __VA_ARGS__}
inline constexpr ParamInfo kParams[] = {
	VEHICLE_PARAM("chassis.mass", mass, 500.0f, 3500.0f, "mass"),
	VEHICLE_PARAM("chassis.frontWeightShare", frontWeightShare, 0.3f, 0.7f, "frontWeightShare"),
	VEHICLE_PARAM("chassis.cogHeight", cogHeight, 0.5f, 1.4f, "cogHeight"),
	VEHICLE_PARAM("chassis.dragArea", dragArea, 0.0f, 4.0f, "dragArea"),
	VEHICLE_PARAM("dimensions.wheelbase", wheelbase, 1.5f, 4.5f),
	VEHICLE_PARAM("dimensions.track", track, 1.0f, 2.2f),
	VEHICLE_PARAM("dimensions.frontAxleOffset", frontAxleOffset, -1.0f, 3.0f),
	VEHICLE_PARAM("dimensions.bodyCentreHeight", bodyCentreHeight, 0.6f, 2.5f),
	VEHICLE_PARAM("suspension.rideFrequency", rideFrequency, 0.6f, 3.0f, "rideFrequency"),
	VEHICLE_PARAM("suspension.dampingRatio", dampingRatio, 0.05f, 1.5f, "dampingRatio"),
	VEHICLE_PARAM("suspension.coilSpacing", coilSpacing, 0.3f, 2.0f),
	VEHICLE_PARAM("suspension.front.bump", frontBump, 0.02f, 0.2f, "frontBump"),
	VEHICLE_PARAM("suspension.front.droop", frontDroop, 0.02f, 0.25f, "frontDroop"),
	VEHICLE_PARAM("suspension.front.antiRoll", frontAntiRoll, 0.0f, 80000.0f, "frontAntiRoll"),
	VEHICLE_PARAM("suspension.rear.bump", rearBump, 0.02f, 0.2f, "rearBump"),
	VEHICLE_PARAM("suspension.rear.droop", rearDroop, 0.02f, 0.25f, "rearDroop"),
	VEHICLE_PARAM("suspension.rear.antiRoll", rearAntiRoll, 0.0f, 80000.0f, "rearAntiRoll"),
	VEHICLE_PARAM("suspension.bumpStops.rate", stopRate, 10000.0f, 2000000.0f),
	VEHICLE_PARAM("suspension.bumpStops.ramp", stopRamp, 0.001f, 0.1f),
	VEHICLE_PARAM("suspension.bumpStops.damping", stopDamping, 0.0f, 50000.0f),
	VEHICLE_PARAM("suspension.axle.mass", axleMass, 30.0f, 300.0f, "axleMass"),
	VEHICLE_PARAM("tyres.radius", wheelRadius, 0.25f, 0.6f),
	VEHICLE_PARAM("tyres.width", wheelWidth, 0.1f, 0.45f),
	VEHICLE_PARAM("tyres.wheelInertia", wheelInertia, 0.5f, 15.0f, "wheelInertia"),
	VEHICLE_PARAM("tyres.nominalPressure", nominalPressure, 0.8f, 3.5f),
	VEHICLE_PARAM("tyres.carcass.stiffness", tyreStiffness, 80000.0f, 600000.0f, "tyreStiffness"),
	VEHICLE_PARAM("tyres.carcass.verticalDamping", verticalDamping, 0.0f, 10000.0f),
	VEHICLE_PARAM("tyres.carcass.relaxationLength", relaxationLength, 0.05f, 1.0f, "relaxationLength"),
	VEHICLE_PARAM("tyres.grip.dirtMu", surfaceMu, 0.05f, 1.5f, "surfaceMu"),
	VEHICLE_PARAM("tyres.grip.maxSlip", maxSlip, 0.1f, 3.0f),
	VEHICLE_PARAM("tyres.grip.surface.rock", surfaceGrip[kRock - 1], 0.1f, 2.0f),
	VEHICLE_PARAM("tyres.grip.surface.gravel", surfaceGrip[kGravel - 1], 0.1f, 2.0f),
	VEHICLE_PARAM("tyres.grip.surface.mud", surfaceGrip[kMud - 1], 0.1f, 2.0f),
	VEHICLE_PARAM("tyres.grip.surface.sand", surfaceGrip[kSand - 1], 0.1f, 2.0f),
	VEHICLE_PARAM("tyres.grip.surface.tarmac", surfaceGrip[kTarmac - 1], 0.1f, 2.0f),
	VEHICLE_PARAM("tyres.grip.surface.scree", surfaceGrip[kScree - 1], 0.1f, 2.0f),
	VEHICLE_PARAM("tyres.grip.longitudinal.b", bx, 1.0f, 30.0f),
	VEHICLE_PARAM("tyres.grip.longitudinal.c", cx, 1.0f, 2.0f),
	VEHICLE_PARAM("tyres.grip.lateral.b", by, 1.0f, 30.0f),
	VEHICLE_PARAM("tyres.grip.lateral.c", cy, 1.0f, 2.0f),
	VEHICLE_PARAM("tyres.lowSpeed.speed", lowSpeed, 0.1f, 10.0f),
	VEHICLE_PARAM("tyres.lowSpeed.damping", lowSpeedDamping, 0.0f, 2.0f),
	VEHICLE_PARAM("steering.maxSteer", maxSteer, 10.0f, 50.0f, "maxSteer"),
	VEHICLE_PARAM("engine.displacement", displacement, 0.5f, 10.0f),
	VEHICLE_PARAM("engine.peakTorque", maxTorque, 50.0f, 1000.0f, "maxTorque"),
	VEHICLE_PARAM("engine.idleRpm", idleRpm, 400.0f, 1500.0f),
	VEHICLE_PARAM("engine.stallRpm", stallRpm, 150.0f, 1000.0f),
	VEHICLE_PARAM("engine.cutRpm", cutRpm, 2000.0f, 9000.0f),
	VEHICLE_PARAM("engine.inertia", engineInertia, 0.05f, 2.0f, "engineInertia"),
	VEHICLE_PARAM("engine.motoringDrag", motoringDrag, 0.0f, 1.0f),
	VEHICLE_PARAM("engine.turbo.boostTorque", boostTorque, 0.0f, 0.9f),
	VEHICLE_PARAM("engine.turbo.fullBoostRpm", fullBoostRpm, 500.0f, 6000.0f),
	VEHICLE_PARAM("engine.intakeHeight", intakeHeight, 0.3f, 3.0f),
	VEHICLE_PARAM("fuel.tank", fuelTank, 1.0f, 500.0f),
	VEHICLE_PARAM("dashboard.speedoMaxKmh", speedoMaxKmh, 60.0f, 400.0f),
	VEHICLE_PARAM("gearbox.reverse", reverse, 1.0f, 10.0f),
	VEHICLE_PARAM("gearbox.clutchCapacity", clutchCapacity, 1.0f, 4.0f),
	VEHICLE_PARAM("gearbox.shiftTime", shiftTime, 0.0f, 1.5f),
	VEHICLE_PARAM("gearbox.shiftUpRpm", shiftUpRpm, 1500.0f, 8000.0f, "shiftUpRpm"),
	VEHICLE_PARAM("gearbox.shiftDownRpm", shiftDownRpm, 800.0f, 5000.0f, "shiftDownRpm"),
	VEHICLE_PARAM("gearbox.shiftUpLightRpm", shiftUpLightRpm, 0.0f, 8000.0f),
	VEHICLE_PARAM("drivetrain.efficiency", efficiency, 0.5f, 1.0f),
	VEHICLE_PARAM("drivetrain.transferHigh", transferHigh, 0.8f, 2.0f, "transferHigh"),
	VEHICLE_PARAM("drivetrain.transferLow", transferLow, 1.5f, 5.0f, "transferLow"),
	VEHICLE_PARAM("drivetrain.axleRatio", axleRatio, 2.5f, 6.0f, "axleRatio"),
	VEHICLE_PARAM("brakes.front", frontBrakeTorque, 0.0f, 6000.0f, "frontBrakeTorque"),
	VEHICLE_PARAM("brakes.rear", rearBrakeTorque, 0.0f, 6000.0f, "rearBrakeTorque"),
	VEHICLE_PARAM("brakes.handBrake", handBrakeTorque, 0.0f, 3000.0f, "handBrakeTorque"),
	VEHICLE_PARAM("aids.abs.slip", absSlip, 0.02f, 0.5f),
	VEHICLE_PARAM("aids.abs.minSpeed", absMinSpeed, 0.0f, 10.0f),
	VEHICLE_PARAM("aids.tractionControl.slip", tcSlip, 0.0f, 1.0f),
	VEHICLE_PARAM("aids.tractionControl.minSlip", tcMinSlip, 0.0f, 3.0f),
	VEHICLE_PARAM("aids.tractionControl.maxTorque", tcMaxTorque, 0.0f, 6000.0f),
	VEHICLE_PARAM("aids.tractionControl.rampTime", tcRampTime, 0.01f, 3.0f),
	VEHICLE_PARAM("sound.engine.firing.minRpm", sound.minRpm, 0.0f, 1000.0f),
	VEHICLE_PARAM("sound.engine.firing.jitter", sound.fireJitter, 0.0f, 0.1f),
	VEHICLE_PARAM("sound.engine.firing.strikeJitter", sound.strikeJitter, 0.0f, 0.5f),
	VEHICLE_PARAM("sound.engine.firing.loadIdle", sound.loadIdle, 0.0f, 1.0f),
	VEHICLE_PARAM("sound.engine.firing.loadThrottle", sound.loadThrottle, 0.0f, 2.0f),
	VEHICLE_PARAM("sound.engine.firing.pulseFraction", sound.pulseFraction, 0.02f, 1.0f),
	VEHICLE_PARAM("sound.engine.tone.hz", sound.toneHz, 20.0f, 8000.0f),
	VEHICLE_PARAM("sound.engine.tone.hzPerRpm", sound.toneHzPerRpm, 0.0f, 2.0f),
	VEHICLE_PARAM("sound.engine.tone.hzThrottle", sound.toneHzThrottle, 0.0f, 8000.0f),
	VEHICLE_PARAM("sound.engine.tone.level", sound.tone, 0.0f, 3.0f),
	VEHICLE_PARAM("sound.engine.body.lowHz", sound.lowHz, 20.0f, 1000.0f),
	VEHICLE_PARAM("sound.engine.body.lowQ", sound.lowQ, 0.3f, 20.0f),
	VEHICLE_PARAM("sound.engine.body.low", sound.low, 0.0f, 3.0f),
	VEHICLE_PARAM("sound.engine.body.midHz", sound.midHz, 100.0f, 3000.0f),
	VEHICLE_PARAM("sound.engine.body.midQ", sound.midQ, 0.3f, 20.0f),
	VEHICLE_PARAM("sound.engine.body.mid", sound.mid, 0.0f, 3.0f),
	VEHICLE_PARAM("sound.engine.body.highHz", sound.highHz, 300.0f, 8000.0f),
	VEHICLE_PARAM("sound.engine.body.highQ", sound.highQ, 0.3f, 20.0f),
	VEHICLE_PARAM("sound.engine.body.high", sound.high, 0.0f, 3.0f),
	VEHICLE_PARAM("sound.engine.clatter.hz", sound.clatterHz, 100.0f, 12000.0f),
	VEHICLE_PARAM("sound.engine.clatter.q", sound.clatterQ, 0.3f, 20.0f),
	VEHICLE_PARAM("sound.engine.clatter.knockDecay", sound.knockDecay, 0.0001f, 0.02f),
	VEHICLE_PARAM("sound.engine.clatter.level", sound.clatter, 0.0f, 3.0f),
	VEHICLE_PARAM("sound.engine.clatter.revFrom", sound.revFrom, 0.0f, 3000.0f),
	VEHICLE_PARAM("sound.engine.clatter.revSpan", sound.revSpan, 100.0f, 8000.0f),
	VEHICLE_PARAM("sound.engine.clatter.revFade", sound.clatterRevFade, 0.0f, 1.0f),
	VEHICLE_PARAM("sound.engine.intake.hz", sound.intakeHz, 100.0f, 8000.0f),
	VEHICLE_PARAM("sound.engine.intake.q", sound.intakeQ, 0.3f, 20.0f),
	VEHICLE_PARAM("sound.engine.intake.level", sound.intake, 0.0f, 2.0f),
	VEHICLE_PARAM("sound.engine.turbo.fromRpm", sound.turboFromRpm, 0.0f, 6000.0f),
	VEHICLE_PARAM("sound.engine.turbo.spanRpm", sound.turboSpanRpm, 100.0f, 6000.0f),
	VEHICLE_PARAM("sound.engine.turbo.spoolUp", sound.spoolUp, 0.05f, 5.0f),
	VEHICLE_PARAM("sound.engine.turbo.spoolDown", sound.spoolDown, 0.05f, 5.0f),
	VEHICLE_PARAM("sound.engine.turbo.whistleHz", sound.whistleHz, 100.0f, 10000.0f),
	VEHICLE_PARAM("sound.engine.turbo.whistleHzBoost", sound.whistleHzBoost, 0.0f, 10000.0f),
	VEHICLE_PARAM("sound.engine.turbo.whistle", sound.whistle, 0.0f, 0.1f),
	VEHICLE_PARAM("sound.engine.turbo.whooshHz", sound.whooshHz, 100.0f, 8000.0f),
	VEHICLE_PARAM("sound.engine.turbo.whoosh", sound.whoosh, 0.0f, 0.5f),
	VEHICLE_PARAM("sound.engine.exhaust.length", sound.exhaustLength, 0.3f, 10.0f),
	VEHICLE_PARAM("sound.engine.exhaust.reflection", sound.reflection, 0.0f, 0.95f),
	VEHICLE_PARAM("sound.engine.exhaust.lossHz", sound.lossHz, 100.0f, 8000.0f),
	VEHICLE_PARAM("sound.engine.exhaust.silencerHz", sound.silencerHz, 50.0f, 8000.0f),
	VEHICLE_PARAM("sound.engine.exhaust.mufflerLength", sound.mufflerLength, 0.1f, 2.0f),
	VEHICLE_PARAM("sound.engine.exhaust.mufflerFeedback", sound.mufflerFeedback, 0.0f, 0.95f),
	VEHICLE_PARAM("sound.engine.exhaust.outletLength", sound.outletLength, 0.05f, 2.0f),
	VEHICLE_PARAM("sound.engine.exhaust.radiationHz", sound.radiationHz, 10.0f, 500.0f),
	VEHICLE_PARAM("sound.engine.exhaust.level", sound.exhaust, 0.0f, 3.0f),
	VEHICLE_PARAM("sound.engine.output.drive", sound.drive, 0.1f, 10.0f),
	VEHICLE_PARAM("sound.engine.output.level", sound.level, 0.0f, 3.0f),
	VEHICLE_PARAM("sound.tyres.humHz", sound.humHz, 20.0f, 500.0f),
	VEHICLE_PARAM("sound.tyres.humQ", sound.humQ, 0.3f, 20.0f),
	VEHICLE_PARAM("sound.tyres.hum", sound.hum, 0.0f, 3.0f),
	VEHICLE_PARAM("sound.tyres.blockPitch", sound.blockPitch, 0.01f, 0.2f),
	VEHICLE_PARAM("sound.tyres.whir", sound.whir, 0.0f, 0.3f),
};
#undef VEHICLE_PARAM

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
	float sinkage;         // m into soft ground (Bekker, for this load)
	float rut;             // m, mean depth already pressed under the patch
	float newSinkage;      // m, mean depth this step added to it
	float offset[3];       // m, wheel centre from its mount at ride height in the body's drawn frame (x left, y up = travel, z forward)
	float peakLateral;     // m, largest |offset[0]| since simResetWheelPeaks
	float pressure;        // bar, this tyre's own: below the set one while it leaks
	float tread;           // mm left (12 new, 1.6 the legal limit)
	float worn;            // mm worn off since new, exact while tread still reads 12.0
	float leak;            // bar/min it's losing at nominal pressure, 0 sealed
	bool sidewall;         // the hole is in the sidewall
	bool ruined;           // run flat: holds no air
};

constexpr int kNumWheels = 4;

// Wheel order: front left, front right, rear left, rear right.
void simInit();
void simShutdown();
// Advances the simulation by exactly one fixed step.
void simStep(const DriverInput& input);
constexpr float kSimStep = 1.0f / 1000.0f;

// Low range. Part-time: only stopped (under 2 km/h), into 4L from 2H or 4H, and back out to 4H. FWD: none.
void simToggleLowRange();
// Permanent 4WD: the centre diff lock. Part-time: 2H <-> 4H, under 100 km/h and not in 4L. FWD: none.
void simToggleCentreDiffLock();
// Axle diff locks, where fitted, Toyota's rules: only in 4L (low range) and under 8 km/h to engage, the
// front only with the rear locked; unlocking the rear unlocks both. Either one switches ABS and
// traction control off while engaged.
void simToggleRearLocker();
void simToggleFrontLocker();
// Manual: simShift picks R/N/1-6 and "reverse" on the pedals brakes. Auto: the box shifts itself.
// ABS and traction control as the vehicle file has them (aids.abs.mode, aids.tractionControl.mode); unfitted
// ones can't be switched on.
void simToggleAbs();
void simToggleTractionControl();
void simToggleManual();
// Ignition: a stopped engine cranks on the starter and fires; a running (or cranking) one is switched off.
// Not while the air intake is under water (world.h waterLevelAt): it stalled when the water got in,
// nor with the tank dry.
void simToggleEngine();
// Litres in the tank, clamped to VehicleParams::fuelTank. A truck comes full (simInit, simApplyParams).
void simSetFuel(float litres);
void simShift(int direction); // +1 up, -1 down
// Test hook: scales one tyre's grip on top of its surface's, e.g. 0 to put a wheel on ice.
void simSetWheelGrip(int wheel, float scale);
// m/s^2, world frame; (0, -9.81, 0) by default. Tests: a tilt table is gravity tilted, the truck on the flat.
void simSetGravity(float x, float y, float z);
// Tyres, per session: worn by sliding (kWearPerJoule), cut on rock and gravel, pinched by hard hits, ruined run flat.
// simResetTyres: a new set at nominal pressure (simInit, a vehicle loaded). simPuncture: a hole now (tools/ctl.py
// "puncture"). simSetPunctures: the random cuts and pinches on or off (tests).
void simResetTyres();
void simPuncture(int wheel, bool sidewall);
void simSetPunctures(bool on);
// Tyre pressure, all four (the onboard compressor: a leaking one too). Airing down lengthens the contact patch: less sinkage on sand and mud,
// a little more grip on rock, more rolling resistance on hard ground.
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
// A building: a box hx x hz m about (x, z), turned yawDeg about +Y, from base up height m.
uint32_t simAddBox(float x, float z, float yawDeg, float hx, float hz, float base, float height);
// The F3 view's wireframe: the edges (x, y, z pairs, world space) of every collider's triangles within
// radius m of centre, the ground's heightfield tiles left out. lines is cleared first.
void simColliderLines(const float centre[3], float radius, std::vector<float>& lines);
// A static triangle mesh in world space (counter-clockwise seen from outside), e.g. concrete obstacles.
uint32_t simAddMesh(const float* xyz, int vertices, const uint32_t* indices, int triangles, Surface surface);
// A loose traffic cone (dynamic, on its own layer: the body and axles knock it over, the tyres
// don't see it) standing on the ground at (x, z); simConeTransform gives where it went.
uint32_t simAddCone(float x, float z, float height, float base, float mass);
void simConeTransform(uint32_t cone, float out[16]);
// Removes a static or a cone.
void simRemoveStatic(uint32_t handle);
// Puts the truck back on its wheels where it is (on a bridge's deck, or the ground under it).
void simRecover();
// Drops the truck on its wheels at (x, z), heading yawDeg from +Z towards +X, settled to the slope: on a bridge's
// deck where one spans it (world.h worldTopHeight).
void simPlace(float x, float z, float yawDeg);
// simPlace calls so far: main.cpp parks the truck after each one (engine off, handbrake on).
int simPlacements();
// Sets the vehicle rolling straight ahead at speed m/s, as if it had been driving (a film's opening shot): every body
// moving, the wheels turning, the automatic box in the gear that speed wants and the engine at its revs. After simPlace.
void simLaunch(float speed);

// The ECU's torque demand for a pedal position, 0..1 (the pedal itself without an ECU).
float simPedalDemand(const VehicleParams& p, float pedal, bool lowRange);

// Edit freely, then simApplyParams() rebuilds the truck with them where it stands.
VehicleParams& simParams();
void simApplyParams();
// A vehicle file (grouped JSON; the old flat params file too) and the sound.json next to it, if there is
// one; saving writes both. Missing keys keep their current value,
// out-of-range values are clamped and unknown keys warned about; the "ecu" block is all or nothing
// (without it the engine is mechanical). False if unreadable.
bool simLoadParams(const char* path);
bool simSaveParams(const char* path);

// On foot: a person as a capsule (Jolt's CharacterVirtual) in the truck's world, walking on the streamed ground
// (tiles are kept round it as round the truck), stepping over small rocks, stopped by buildings, trunks, boulders, the
// truck, steep slopes, water over the knees and the play area's edge. Its feet at (x, z) on the ground.
void simWalkerStart(float x, float z, float y = -1e9f); // y: its feet's height, if not the ground's (a floor)
void simWalkerStop();
bool simWalkerActive();
// One frame of walking: forward and right -1..1 in the direction of yaw (rad, from +z towards +x), run and crouch
// as held, jump on the press. Moves the walker by dt (s), any rate; the truck's fixed steps don't drive it.
void simWalkerMove(float dt, float yaw, float forward, float right, bool run, bool crouch, bool jump);
// Its feet, its eyes' height over them (lower crouched), and m/s over the ground.
void simWalkerPosition(float feet[3]);
float simWalkerEyeHeight();
float simWalkerSpeed();

// Ground height under (x, z), from the resident tile's 1 m grid (see world.h for the map itself).
// The map is picked with worldLoad before simInit.
float simTerrainHeight(float x, float z);
SimStatus simStatus();
WheelTelemetry simWheelTelemetry(int wheel);
void simResetWheelPeaks();
// Column-major 4x4 matrices, ready for bgfx.
void simBodyTransform(float out[16]);
void simBodyVelocity(float out[3]); // m/s, world frame
void simWheelTransform(int wheel, float out[16]);
void simAxleTransform(int axle, float out[16]);
