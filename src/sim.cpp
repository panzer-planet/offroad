#include "sim.h"
#include "json.h"
#include "rut.h"
#include "world.h"

#include <Jolt/Jolt.h>

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayerInterfaceTable.h>
#include <Jolt/Physics/Collision/BroadPhase/ObjectVsBroadPhaseLayerFilterTable.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ObjectLayerPairFilterTable.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <algorithm>
#include <atomic>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>

using namespace JPH;

constexpr float kGravity = 9.81f;
constexpr float kAirDensity = 1.225f; // kg/m^3

namespace Layers
{
	static constexpr ObjectLayer kStatic = 0;
	static constexpr ObjectLayer kChassis = 1;
	static constexpr ObjectLayer kAxle = 2; // hits the ground, not the chassis it hangs from
	static constexpr ObjectLayer kCone = 3; // loose things the truck knocks over (the elk test's cones)
	static constexpr ObjectLayer kWalker = 4; // the person on foot: the ground, the scenery, the truck
	static constexpr ObjectLayer kCarrier = 5; // a solid axle's carrier (createVehicle): touches nothing
	static constexpr uint kCount = 6;
}

struct Axle
{
	Body* body;        // solid: the housing with both wheels; independent: none
	Body* carrier;     // solid: slides on the chassis (joint), the housing rolls on it (rollJoint)
	Ref<Constraint> joint, rollJoint;
	bool independent;  // VehicleParams::independent
	Body* hubs[2];     // independent: left and right hub, each carrying its wheel
	Ref<Constraint> hubJoints[2];
	Body* chassis;     // what it hangs from
	float z;           // chassis frame
	float rideY;       // chassis frame, axle centre at ride height
	float coilPreload; // N per coil at ride height (independent: per corner)
	float coilRate, coilDamping;
	float bump, droop;
};

struct WheelState
{
	float omega, angle; // spin, rad/s and rad; + = rolling forward
	float steer;        // rad about the axle's up axis
	float u, v;         // tyre carcass deflection, longitudinal and lateral (m)
	float travel;
	bool contact;
	float fz, kappa, alpha, fx;
	int surface;
	float sinkage;      // Bekker z for this load, m
	float rut;          // m, mean depth already pressed under the patch
	float newSinkage;   // m, mean depth added to the rut this step
	float rutSide;      // m, left half's rut depth minus the right's, low-passed (tramlining)
	float digCarry;     // m of slip digging not yet deep enough to write
	float hubSpeed; // m/s along the wheel's heading, contact or not
	float tcLevel;  // 0..1 of traction control's brake pressure, built up while the wheel overspins
	float offset[3], peakLateral; // see WheelTelemetry
};

static std::unique_ptr<TempAllocatorImpl> s_tempAllocator;
static std::unique_ptr<JobSystemSingleThreaded> s_jobSystem;
static std::unique_ptr<BroadPhaseLayerInterfaceTable> s_broadPhaseLayers;
static std::unique_ptr<ObjectLayerPairFilterTable> s_objectLayerFilter;
static std::unique_ptr<ObjectVsBroadPhaseLayerFilterTable> s_objectVsBroadPhaseFilter;
static std::unique_ptr<PhysicsSystem> s_physics;
static VehicleParams s_params;
static Body* s_chassis;
static Axle s_axles[2];
static WheelState s_wheels[kNumWheels];
static RefConst<Shape> s_wheelShape;
static int s_gear; // -1 reverse, 0 neutral, 1..6
static float s_engineOmega = VehicleParams{}.idleRpm * 2.0f * JPH_PI / 60.0f; // rad/s
static float s_boost = 0.0f; // turbo, 0..1 of full boost
static float s_clutchTorque;  // through the clutch last step, Nm
static bool s_engineOn = true, s_engineRunning = true;
static bool s_stalled;        // stopped by the load, for the HUD; I clears it
static float s_crankTime;     // s on the starter
// Fuel, burnt from the work the cylinders do: (brake torque + the engine's own friction) x omega over
// indicated efficiency x diesel's heating value. The friction is the curve's motoring drag (zero at idle)
// plus a base friction mean effective pressure x swept volume, which the governed, net-torque curve never
// shows but which an idling engine burns fuel against. Calibrated on idle and 80 km/h cruise (NOTES.md).
constexpr float kDieselLhv = 42.6e6f;        // J/kg
constexpr float kDieselDensity = 0.835f;     // kg/L
constexpr float kIndicatedEfficiency = 0.42f;
// Petrol: a little more energy a kilogram, a lighter litre, and a throttled spark-ignition engine burns it
// less well (verify: a textbook ~0.3-0.35 indicated at part load).
constexpr float kPetrolLhv = 43.4e6f;
constexpr float kPetrolDensity = 0.745f;
constexpr float kPetrolIndicatedEfficiency = 0.33f;
constexpr float kPetrolIdleAuthority = 0.12f;  // share of full load the idle valve can add, ~2 % climb in a Corolla's first
constexpr float kBaseFmep = 2.4e5f;          // Pa: friction, pumping and accessories (fan, alternator) at idle
static double s_fuel = VehicleParams{}.fuelTank; // L; a double, as a step burns ~1e-6 of 75
static float s_fuelRate;                        // L/h
static double s_odometer;                       // m; a double, as a step adds ~1e-5 m to thousands
static float s_starve = 1.0f; // 1 fed; with the tank dry it falls to 0 over a second and the engine stops
static float s_grip[kNumWheels] = {1.0f, 1.0f, 1.0f, 1.0f};
static bool s_lowRange;
static bool s_centreDiffLocked; // part-time: 4H/4L, the front prop tied to the rear; open = 2H
static bool s_frontLocked, s_rearLocked;

static float smoothstep(float e0, float e1, float x)
{
	const float t = std::clamp((x - e0) / (e1 - e0), 0.0f, 1.0f);
	return t * t * (3.0f - 2.0f * t);
}

// Streamed ground: 64 m HeightFieldShape tiles at 1 m, built on the worker pool, bodies added here
// between steps. Neighbours share their edge samples, so seams are exact.
constexpr int kTileSamples = int(kLeafSize) + 1;
struct Tile
{
	int tx, tz;             // tile coordinates: covers [tx * 64, tx * 64 + 64) in x
	std::atomic<int> state; // 0 queued, 1 building, 2 ready
	std::atomic<bool> jobDone; // the pool job has run (or found it built); only then may it be freed
	std::vector<float> heights; // kTileSamples^2, row z
	RefConst<Shape> shape;
	BodyID body; // invalid until added
};
static std::unordered_map<uint64_t, std::unique_ptr<Tile>> s_tiles;
static int s_lookTx = INT_MIN, s_lookTz; // tile under the look-ahead point at the last ring update
static int s_walkTx = INT_MIN, s_walkTz; // tile under the walker at its last ring update (INT_MIN: none on foot)
static int s_tileStalls; // times the main thread had to build a tile itself
// One hull per point set (a scenery kind's model), scaled per boulder: building the hull was ~2-3 ms a
// boulder, the frame spikes when the near ring's colliders streamed in. ponytail: keyed by the points'
// address, so the caller keeps them alive and unchanged until simShutdown (models live as long).
static std::unordered_map<const float*, RefConst<Shape>> s_hulls;

static uint64_t tileKey(int tx, int tz)
{
	return uint64_t(uint32_t(tx)) << 32 | uint32_t(tz);
}

static int tileIndex(float v)
{
	return int(std::floor(v / kLeafSize));
}

static bool tileInMap(int tx, int tz)
{
	const int half = (1 << worldLevels()) / 2;
	return tx >= -half && tx < half && tz >= -half && tz < half;
}

static void buildTile(Tile& t)
{
	t.heights.resize(size_t(kTileSamples) * kTileSamples);
	const float x0 = float(t.tx) * kLeafSize, z0 = float(t.tz) * kLeafSize;
	for (int j = 0; j < kTileSamples; ++j)
		for (int i = 0; i < kTileSamples; ++i)
			t.heights[size_t(j) * kTileSamples + i] = worldHeight(x0 + float(i), z0 + float(j));
	// Jolt rounds 65 samples up to its block size and pads with no-collision samples. The shape is
	// local to its corner (the body sits there, in doubles), so collision math stays near zero on a 64 km map.
	HeightFieldShapeSettings settings(t.heights.data(), Vec3::sZero(), Vec3::sOne(), uint32(kTileSamples));
	t.shape = settings.Create().Get();
	t.state.store(2, std::memory_order_release);
}

static Tile& tileRequest(int tx, int tz)
{
	std::unique_ptr<Tile>& slot = s_tiles[tileKey(tx, tz)];
	if (!slot) {
		slot = std::make_unique<Tile>();
		Tile* t = slot.get();
		t->tx = tx;
		t->tz = tz;
		worldPoolPush(0, [t] { // top priority: physics never waits on render nodes
			int queued = 0;
			if (t->state.compare_exchange_strong(queued, 1))
				buildTile(*t);
			t->jobDone.store(true, std::memory_order_release);
		});
	}
	return *slot;
}

static std::unordered_map<size_t, uint32_t> s_bridgeBodies; // worldBridges() index -> body (updateBridges)
static void updateBridges(int tx, int tz, int lx, int lz);

// Keeps a 5 x 5 ring of tiles around where the truck will be in 1.5 s, and makes sure the 3 x 3 under
// it exist right now. Called every step; cheap unless the truck crossed into another tile.
static void updateTiles()
{
	BodyInterface& bodies = s_physics->GetBodyInterfaceNoLock();
	const RVec3 pos = s_chassis->GetPosition();
	const Vec3 vel = s_chassis->GetLinearVelocity();
	const int tx = tileIndex(float(pos.GetX())), tz = tileIndex(float(pos.GetZ()));
	const int lx = tileIndex(float(pos.GetX()) + 1.5f * vel.GetX()), lz = tileIndex(float(pos.GetZ()) + 1.5f * vel.GetZ());
	if (lx != s_lookTx || lz != s_lookTz) {
		s_lookTx = lx;
		s_lookTz = lz;
		for (int j = -2; j <= 2; ++j)
			for (int i = -2; i <= 2; ++i)
				if (tileInMap(lx + i, lz + j))
					tileRequest(lx + i, lz + j);
		// Drop what's more than 3 tiles from the truck, once nothing on the pool still refers to it.
		for (auto it = s_tiles.begin(); it != s_tiles.end();) {
			Tile& t = *it->second;
			const bool nearWalker = s_walkTx != INT_MIN && std::abs(t.tx - s_walkTx) <= 3 && std::abs(t.tz - s_walkTz) <= 3;
			if ((std::abs(t.tx - tx) > 3 || std::abs(t.tz - tz) > 3) && !nearWalker && t.jobDone.load(std::memory_order_acquire)) {
				if (!t.body.IsInvalid()) {
					bodies.RemoveBody(t.body);
					bodies.DestroyBody(t.body);
				}
				it = s_tiles.erase(it);
			} else {
				++it;
			}
		}
		updateBridges(tx, tz, lx, lz);
	}
	// Under and around the truck: build it here if the pool hasn't got to it (correctness beats a hitch).
	for (int j = -1; j <= 1; ++j)
		for (int i = -1; i <= 1; ++i) {
			if (!tileInMap(tx + i, tz + j))
				continue;
			Tile& t = tileRequest(tx + i, tz + j);
			int queued = 0;
			if (t.state.compare_exchange_strong(queued, 1)) {
				buildTile(t);
				++s_tileStalls;
			}
			while (t.state.load(std::memory_order_acquire) != 2)
				std::this_thread::yield();
		}
	for (auto& [key, t] : s_tiles) {
		if (!t->body.IsInvalid() || t->state.load(std::memory_order_acquire) != 2)
			continue;
		BodyCreationSettings body(t->shape, RVec3(Real(t->tx) * kLeafSize, 0.0, Real(t->tz) * kLeafSize), Quat::sIdentity(),
			EMotionType::Static, Layers::kStatic);
		body.mFriction = s_params.surfaceMu;
		t->body = bodies.CreateAndAddBody(body, EActivation::DontActivate);
	}
}

// Body box or axle housing against anything static: grounding on a crest, a diff on a rock.
static bool s_chassisTouch, s_axleTouch;
static int s_chassisContacts, s_axleContacts;
class Touches : public ContactListener
{
	void note(const Body& a, const Body& b, ContactSettings& settings)
	{
		// A cone can't push the truck: to it the truck is immovable. At 1 kg against 2 t it hardly could, and
		// a knocked cone wedged under the floor otherwise has the solver throw the truck off it.
		const bool coneA = a.GetObjectLayer() == Layers::kCone, coneB = b.GetObjectLayer() == Layers::kCone;
		if (coneA != coneB && !(a.IsStatic() || b.IsStatic())) {
			(coneA ? settings.mInvMassScale2 : settings.mInvMassScale1) = 0.0f;
			(coneA ? settings.mInvInertiaScale2 : settings.mInvInertiaScale1) = 0.0f;
		}
		const Body& mine = a.IsStatic() ? b : a;
		if (!(a.IsStatic() || b.IsStatic()) || mine.GetObjectLayer() == Layers::kCone)
			return;
		(&mine == s_chassis ? s_chassisTouch : s_axleTouch) = true;
	}
	void OnContactAdded(const Body& a, const Body& b, const ContactManifold&, ContactSettings& s) override { note(a, b, s); }
	void OnContactPersisted(const Body& a, const Body& b, const ContactManifold&, ContactSettings& s) override { note(a, b, s); }
};
static Touches s_touches;

// Independent: each wheel on a hub that only slides along the body's up axis, its rotation locked to the
// body's (steering turns the wheel frame, not the hub). ponytail: strut and link geometry reduced to that
// slide, so no camber or toe change with travel, no static camber, no roll centre height (the tyre's side
// force reaches the body as if at the ground) and no anti-dive or anti-squat; the links would bring them.
static void createHubs(Axle& axle)
{
	const VehicleParams& p = s_params;
	BodyInterface& bodies = s_physics->GetBodyInterfaceNoLock();
	for (int side = 0; side < 2; ++side) {
		const Vec3 centre((side == 0 ? 0.5f : -0.5f) * p.track, axle.rideY, axle.z);
		// A box inside the rim: the tyre (tyreForces) is what touches the ground, this only once it's
		// squashed flat on a rock edge, a rim strike.
		const float rim = 0.6f * p.wheelRadius;
		BodyCreationSettings hub(new BoxShape(Vec3(0.5f * p.wheelWidth, rim, rim)), RVec3(centre), Quat::sIdentity(),
			EMotionType::Dynamic, Layers::kAxle);
		hub.mOverrideMassProperties = EOverrideMassProperties::MassAndInertiaProvided;
		hub.mMassPropertiesOverride.SetMassAndInertiaOfSolidBox(Vec3(p.wheelWidth, 2.0f * p.wheelRadius, 2.0f * p.wheelRadius), 1.0f);
		hub.mMassPropertiesOverride.ScaleToMass(0.5f * p.axleMass);
		hub.mAllowSleeping = false;
		hub.mLinearDamping = hub.mAngularDamping = 0.0f;
		axle.hubs[side] = bodies.CreateBody(hub);
		bodies.AddBody(axle.hubs[side]->GetID(), EActivation::Activate);

		// A slider, not a SixDOF with one limited axis: that one let the hub drift sideways with travel, 1-4 cm on
		// a 20 deg bank and tens of cm in a roll, its lateral error never corrected (cause inside Jolt not found).
		SliderConstraintSettings joint;
		joint.mAutoDetectPoint = false;
		joint.mPoint1 = joint.mPoint2 = RVec3(centre);
		joint.SetSliderAxis(Vec3::sAxisY()); // travel along chassis up
		// Hard backstops just past the bump stops and the strut's full droop, which are springs below.
		joint.mLimitsMin = -axle.droop - 0.05f;
		joint.mLimitsMax = axle.bump + 0.05f;
		axle.hubJoints[side] = joint.Create(*axle.chassis, *axle.hubs[side]);
		s_physics->AddConstraint(axle.hubJoints[side]);
	}
}

static void createVehicle()
{
	const VehicleParams& p = s_params;
	BodyInterface& bodies = s_physics->GetBodyInterfaceNoLock();

	// Jolt vehicle frame: +Z forward, +Y up, +X left. Built at the origin; simPlace moves it.
	const float rearAxleZ = p.frontAxleOffset - p.wheelbase;
	// ponytail: mass is kerb weight, which counts a full tank; burning it off would mean new mass
	// properties every so often, and 63 kg of 2 t barely shows.
	const float chassisMass = p.mass - 2.0f * p.axleMass;
	s_fuel = p.fuelTank; // a fresh truck comes full
	s_odometer = 0.0;
	s_starve = 1.0f;
	// Chassis CoG placed so chassis + axles match the whole-truck CoG and weight split.
	const float comZ = rearAxleZ + p.wheelbase * (p.frontWeightShare * p.mass - p.axleMass) / chassisMass;
	const float comY = (p.cogHeight * p.mass - 2.0f * p.axleMass * p.wheelRadius) / chassisMass - p.bodyCentreHeight;
	const Vec3 com(0.0f, comY, comZ);
	// One body of the chassis: collides as its boxes (tub, chassis, crossmember...), or `solid` without any;
	// weighs and turns as `mass` about `centre`, whatever the boxes' shape.
	auto chassisBody = [&](const std::vector<BodyShape>& list, RefConst<Shape> solid, Vec3Arg centre, const MassProperties& mass) {
		StaticCompoundShapeSettings boxes;
		for (const BodyShape& b : list)
			boxes.AddShape(Vec3(b.centre[0], b.centre[1], b.centre[2]),
				Quat::sEulerAngles(Vec3(b.rotation[0], b.rotation[1], b.rotation[2]) * (JPH_PI / 180.0f)),
				new BoxShape(Vec3(b.halfExtents[0], b.halfExtents[1], b.halfExtents[2])));
		RefConst<Shape> shape = list.empty() ? solid : boxes.Create().Get();
		// The compound's own CoG is where its volume is; move it onto the body's.
		shape = OffsetCenterOfMassShapeSettings(centre - shape->GetCenterOfMass(), shape).Create().Get();
		BodyCreationSettings settings(shape, RVec3::sZero(), Quat::sIdentity(), EMotionType::Dynamic, Layers::kChassis);
		settings.mOverrideMassProperties = EOverrideMassProperties::MassAndInertiaProvided;
		settings.mMassPropertiesOverride = mass;
		settings.mAllowSleeping = false;
		// Jolt's default damping is a hidden ~2.4 kN brake at 80 km/h; drag and losses are modelled instead.
		settings.mLinearDamping = settings.mAngularDamping = 0.0f;
		Body* body = bodies.CreateBody(settings);
		bodies.AddBody(body->GetID(), EActivation::Activate);
		return body;
	};
	const std::vector<BodyShape> shapes(p.shapes, p.shapes + p.shapeCount);
	RefConst<Shape> box = OffsetCenterOfMassShapeSettings(com,
		new BoxShape(Vec3(p.halfExtents[0], p.halfExtents[1], p.halfExtents[2]))).Create().Get();
	MassProperties mass = box->GetMassProperties();
	mass.ScaleToMass(chassisMass);
	mass.mInertia(3, 3) = 1.0f;
	s_chassis = chassisBody(shapes, box, com, mass);

	const float omega = 2.0f * JPH_PI * p.rideFrequency;
	for (int a = 0; a < 2; ++a) {
		Axle& axle = s_axles[a];
		const bool front = a == 0;
		axle.chassis = s_chassis;
		const float cornerLoad = 0.5f * kGravity * p.mass * (front ? p.frontWeightShare : 1.0f - p.frontWeightShare);
		axle.z = front ? p.frontAxleOffset : rearAxleZ;
		// Body box centre lands at ride height once the tyres squash under the corner load.
		axle.rideY = p.wheelRadius - cornerLoad / p.tyreStiffness - p.bodyCentreHeight;
		axle.coilPreload = cornerLoad - 0.5f * kGravity * p.axleMass;
		axle.coilRate = axle.coilPreload / kGravity * omega * omega;
		axle.coilDamping = 2.0f * p.dampingRatio * std::sqrt(axle.coilRate * axle.coilPreload / kGravity);
		axle.bump = front ? p.frontBump : p.rearBump;
		axle.droop = front ? p.frontDroop : p.rearDroop;

		axle.independent = p.independent[a];
		if (axle.independent) {
			createHubs(axle);
			continue;
		}
		const Vec3 centre(0.0f, axle.rideY, axle.z);
		BodyCreationSettings housing(new BoxShape(Vec3(p.axleHalfExtents[0], p.axleHalfExtents[1], p.axleHalfExtents[2])),
			RVec3(centre), Quat::sIdentity(), EMotionType::Dynamic, Layers::kAxle);
		// Inertia of housing plus wheels: a solid block as wide as the axle and as tall as the tyres.
		housing.mOverrideMassProperties = EOverrideMassProperties::MassAndInertiaProvided;
		housing.mMassPropertiesOverride.SetMassAndInertiaOfSolidBox(
			Vec3(p.track + p.wheelWidth, 2.0f * p.wheelRadius, 2.0f * p.wheelRadius), 1.0f);
		constexpr float kCarrierMass = 10.0f; // kg of the axle's, so the truck weighs the same
		housing.mMassPropertiesOverride.ScaleToMass(p.axleMass - kCarrierMass);
		housing.mAllowSleeping = false;
		housing.mLinearDamping = housing.mAngularDamping = 0.0f;
		axle.body = bodies.CreateBody(housing);
		bodies.AddBody(axle.body->GetID(), EActivation::Activate);

		// ponytail: radius arms / trailing links / panhard reduced to their result, axle heave + roll
		// on the chassis. Link geometry (caster change, roll steer, anti-squat) needs the real links.
		// Heave and roll are two joints through a carrier: a slider for the heave, a hinge for the roll. One SixDOF
		// with both let the axle drift sideways with its travel, as it did the Corolla's hubs (createHubs).
		BodyCreationSettings carrier(new BoxShape(Vec3::sReplicate(0.05f)), RVec3(centre), Quat::sIdentity(),
			EMotionType::Dynamic, Layers::kCarrier);
		carrier.mOverrideMassProperties = EOverrideMassProperties::MassAndInertiaProvided;
		// The housing's inertia shape: the axle's torques (drive, brake, uneven tyres) pass through the carrier, and a
		// small one turns under them, letting the axle steer and wind up.
		carrier.mMassPropertiesOverride.SetMassAndInertiaOfSolidBox(
			Vec3(p.track + p.wheelWidth, 2.0f * p.wheelRadius, 2.0f * p.wheelRadius), 1.0f);
		carrier.mMassPropertiesOverride.ScaleToMass(kCarrierMass);
		carrier.mAllowSleeping = false;
		carrier.mLinearDamping = carrier.mAngularDamping = 0.0f;
		axle.carrier = bodies.CreateBody(carrier);
		bodies.AddBody(axle.carrier->GetID(), EActivation::Activate);

		SliderConstraintSettings heave;
		heave.mAutoDetectPoint = false;
		heave.mPoint1 = heave.mPoint2 = RVec3(centre);
		heave.SetSliderAxis(Vec3::sAxisY()); // along chassis up
		// Hard backstops just past the bump stops and straps, which are springs below.
		heave.mLimitsMin = -axle.droop - 0.05f;
		heave.mLimitsMax = axle.bump + 0.05f;
		axle.joint = heave.Create(*axle.chassis, *axle.carrier);
		s_physics->AddConstraint(axle.joint);

		HingeConstraintSettings roll;
		roll.mPoint1 = roll.mPoint2 = RVec3(centre);
		roll.mHingeAxis1 = roll.mHingeAxis2 = Vec3::sAxisZ(); // about the truck's length
		roll.mNormalAxis1 = roll.mNormalAxis2 = Vec3::sAxisY();
		roll.mLimitsMin = -DegreesToRadians(30.0f);
		roll.mLimitsMax = DegreesToRadians(30.0f);
		axle.rollJoint = roll.Create(*axle.carrier, *axle.body);
		s_physics->AddConstraint(axle.rollJoint);
	}

	s_wheelShape = new CylinderShape(0.5f * p.wheelWidth, p.wheelRadius);
	for (WheelState& w : s_wheels)
		w = {};
}

static void destroyVehicle()
{
	BodyInterface& bodies = s_physics->GetBodyInterfaceNoLock();
	for (Axle& axle : s_axles) {
		if (axle.independent) {
			for (int side = 0; side < 2; ++side) {
				s_physics->RemoveConstraint(axle.hubJoints[side]);
				axle.hubJoints[side] = nullptr;
				bodies.RemoveBody(axle.hubs[side]->GetID());
				bodies.DestroyBody(axle.hubs[side]->GetID());
			}
			continue;
		}
		s_physics->RemoveConstraint(axle.rollJoint);
		s_physics->RemoveConstraint(axle.joint);
		axle.joint = axle.rollJoint = nullptr;
		for (Body* body : {axle.body, axle.carrier}) {
			bodies.RemoveBody(body->GetID());
			bodies.DestroyBody(body->GetID());
		}
	}
	bodies.RemoveBody(s_chassis->GetID());
	bodies.DestroyBody(s_chassis->GetID());
	s_wheelShape = nullptr;
}

// Compression (+) from ride height, and its rate, at x across the axle (or the hub). Returns the world point.
static RVec3 travel(const Axle& axle, const Body& body, float x, float& d, float& rate)
{
	const RVec3 point = body.GetWorldTransform() * Vec3(x, 0.0f, 0.0f);
	const RMat44 chassis = axle.chassis->GetWorldTransform();
	d = Vec3(chassis.InversedRotationTranslation() * point).GetY() - axle.rideY;
	rate = chassis.GetAxisY().Dot(body.GetPointVelocity(point) - axle.chassis->GetPointVelocity(point));
	return point;
}

// The body a wheel's forces go to: its axle housing, or its own hub.
static Body& wheelBody(int i)
{
	const Axle& axle = s_axles[i / 2];
	return axle.independent ? *axle.hubs[i % 2] : *axle.body;
}

static float articulation(int a);

static void suspension(int a)
{
	const VehicleParams& p = s_params;
	Axle& axle = s_axles[a];
	Body& chassis = *axle.chassis;
	const Vec3 up = chassis.GetWorldTransform().GetAxisY();
	// Anti-roll bar: a torsion spring between the axle and the body, resisting their relative roll.
	// It's what stops the body leaning ~20 deg/g on its coils alone, at some cost to articulation.
	const float antiRoll = a == 0 ? p.frontAntiRoll : p.rearAntiRoll;
	float bar = 0.0f; // independent: the bar's push at each wheel, + = up on the body at the left
	if (axle.independent) {
		// The same roll stiffness as a spring on the travel difference: roll phi moves the wheels track x phi
		// apart, and the bar's pair of forces makes a moment of force x track.
		float d[2], rate;
		for (int side = 0; side < 2; ++side)
			(void)travel(axle, *axle.hubs[side], 0.0f, d[side], rate);
		bar = antiRoll / (p.track * p.track) * (d[0] - d[1]);
	} else {
		const Vec3 rollTorque = chassis.GetWorldTransform().GetAxisZ() * (antiRoll * DegreesToRadians(articulation(a)));
		axle.body->AddTorque(-rollTorque);
		chassis.AddTorque(rollTorque);
	}
	for (int side = 0; side < 2; ++side) {
		Body& body = wheelBody(2 * a + side);
		auto push = [&](RVec3Arg point, float force) {
			chassis.AddForce(up * force, point);
			body.AddForce(-up * force, point);
		};
		const float sign = side == 0 ? 1.0f : -1.0f; // left, right
		float d, rate;
		RVec3 point = travel(axle, body, axle.independent ? 0.0f : sign * 0.5f * p.coilSpacing, d, rate);
		// Coils sit in seats: they push, never pull. The damper is bolted at both ends, so it pulls in rebound
		// even when the coil has gone slack (clamped together, fast rebound lost its damping).
		push(point, std::max(0.0f, axle.coilPreload + axle.coilRate * d) + axle.coilDamping * rate);

		if (axle.independent) // the spring is at the wheel, so the stops see the same travel
			push(point, sign * bar);
		else
			point = travel(axle, body, sign * 0.5f * p.track, d, rate);
		s_wheels[2 * a + side].travel = d;
		// A stop only pushes and a strap only pulls, damping included.
		if (d > axle.bump) {
			const float x = d - axle.bump;
			push(point, std::max(0.0f, p.stopRate * x * std::min(1.0f, x / p.stopRamp) + p.stopDamping * rate));
		} else if (d < -axle.droop) {
			const float x = -axle.droop - d;
			push(point, std::min(0.0f, -p.stopRate * x * std::min(1.0f, x / p.stopRamp) + p.stopDamping * rate));
		}
	}
}

// Wheel centre frame, steered, not spinning.
static RMat44 wheelFrame(int i)
{
	if (s_axles[i / 2].independent)
		return wheelBody(i).GetWorldTransform() * Mat44::sRotationY(s_wheels[i].steer);
	const float x = (i % 2 == 0 ? 0.5f : -0.5f) * s_params.track;
	return s_axles[i / 2].body->GetWorldTransform() * Mat44::sTranslation(Vec3(x, 0.0f, 0.0f))
		* Mat44::sRotationY(s_wheels[i].steer);
}

static int s_surfaceOverride = -1;
static float s_tyrePressure = VehicleParams{}.nominalPressure; // what the compressor ([ ]) last pumped them all to

// Each tyre's air, tread and damage, for the session (nothing is saved yet). NOTES.md "Tyres".
struct TyreState
{
	float pressure; // bar
	double tread;   // mm left (a step's wear is under a float's resolution at 12 mm)
	float leak;     // bar/s lost at nominal pressure (less as it empties); 0 sealed
	bool sidewall;  // the hole is in the sidewall: fast, and no plug would hold it
	float flatRun;  // m driven under kFlatBar; kRuinDistance of it ruins the tyre
	bool ruined;    // holds no air, grips like a rag
	float hitPeak;  // the deflection (x the wheel's radius) in the hit going on now, 0 between hits
};
static TyreState s_tyres[kNumWheels];
static std::mt19937 s_tyreRng{std::random_device{}()};
static bool s_punctures = true;
constexpr float kNewTread = 12.0f, kLegalTread = 1.6f; // mm: a new all-terrain, the legal limit
constexpr float kFlatBar = 0.4f, kRuinDistance = 1000.0f;
// mm of tread per J slid at the patch, x the ground's abrasion: ~6,000 km of normal driving takes a set from new to the
// legal limit, 10x faster than a real A/T's ~60,000 km, so wear shows within the game (the user's call).
constexpr float kWearPerJoule = 2.0e-7f;
constexpr float kAbrasion[kSurfaceCount] = {1.0f, 3.0f, 2.0f, 0.3f, 0.5f, 1.0f, 2.5f}; // dirt rock gravel mud sand tarmac scree
// Grip lost bald, x the surface's: tread bites loose ground; on dry tarmac a bald tyre has a touch more rubber down.
constexpr float kBaldGripLoss[kSurfaceCount] = {0.2f, 0.1f, 0.15f, 0.4f, 0.25f, -0.03f, 0.25f};
// Cuts a metre on each ground at its share of the weight, 15 m/s, nominal pressure and new tread: rock one in
// ~150 km driven briskly, graded gravel one in ~1,500 km, a nail on tarmac one in ~20,000, shale scree one in ~400.
constexpr float kCutsPerMetre[kSurfaceCount] = {1.0f / 3.0e6f, 1.0f / 1.5e5f, 1.0f / 1.5e6f, 0.0f, 0.0f, 1.0f / 2.0e7f, 1.0f / 4.0e5f};
// A hit squashing the tyre to the rim (kPinchFrom x the wheel's radius: the rim box's strike, ~16 cm on the 110's) can
// pinch it or cut the sidewall, at most kPinchMost, by kPinchFrom + kPinchSpan and kPinchFast m/s; nothing crawling
// (under kPinchSlow). Its deflection, not its load: the load's damping term spikes on a seam in the road that hardly
// squashes it. Off road only: the world has no potholes or kerbs, so a squash that deep on tarmac is the road's profile
// (a crest at a junction), not a hazard; 0.25 x on any ground leaked a tyre every few km on the Swartberg's tar.
constexpr float kPinchFrom = 0.4f, kPinchSpan = 0.2f, kPinchMost = 0.3f, kPinchSlow = 4.0f, kPinchFast = 14.0f;

static void puncture(TyreState& t, bool sidewall)
{
	if (t.ruined || (t.leak > 0.0f && !sidewall))
		return;
	t.sidewall |= sidewall;
	t.leak = sidewall ? std::uniform_real_distribution<float>(0.15f, 0.4f)(s_tyreRng) // flat in seconds
		: std::max(t.leak, std::uniform_real_distribution<float>(0.0005f, 0.003f)(s_tyreRng)); // 0.3-1.8 bar in 10 minutes
}

void simResetTyres()
{
	for (TyreState& t : s_tyres)
		t = {s_params.nominalPressure, kNewTread, 0.0f, false, 0.0f, false, 0.0f};
	s_tyrePressure = s_params.nominalPressure;
}

void simPuncture(int wheel, bool sidewall)
{
	puncture(s_tyres[wheel], sidewall);
}

void simSetPunctures(bool on)
{
	s_punctures = on;
}

Surface simSurfaceAt(float x, float z)
{
	if (s_surfaceOverride >= 0)
		return Surface(s_surfaceOverride);
	return worldSurface(x, z);
}

// Fraction of peak grip at this slip. Past the peak, a tyre on firm ground slides on its rubber and
// grip falls away with the curve; on loose ground it ploughs a wedge of soil, so `drop` scales that fall.
constexpr float kLoadSensitivity = 0.1f; // ponytail: one for all tyres; per tyre in vehicle.json when they differ
constexpr float kGripScale = 1.05f;      // every tyre on every surface: they slipped a little too readily all round (a feel, not a measurement)

static float magicFormula(float slip, float b, float c, float drop)
{
	const float x = c * std::atan(b * slip);
	return x > 0.5f * JPH_PI ? 1.0f - drop * (1.0f - std::sin(x)) : std::sin(x);
}

// The wheels are no bodies (tyreForces queries the ground), so a cone wouldn't feel them: each cone a
// wheel overlaps gets the push that stops it closing on the tyre, plus a little more so it flies, at the
// tyre's surface so it tips. Nothing goes back to the truck (a 1 kg cone, see Touches).
static void knockCones(int i)
{
	const Body& axle = wheelBody(i);
	const RMat44 frame = wheelFrame(i);
	AllHitCollisionCollector<CollideShapeCollector> hits;
	s_physics->GetNarrowPhaseQueryNoLock().CollideShape(s_wheelShape, Vec3::sOne(),
		frame * Mat44::sRotationZ(0.5f * JPH_PI), CollideShapeSettings(), frame.GetTranslation(), hits, {},
		SpecifiedObjectLayerFilter(Layers::kCone));
	BodyInterface& bodies = s_physics->GetBodyInterfaceNoLock();
	for (const CollideShapeResult& hit : hits.mHits) {
		const RVec3 point = frame.GetTranslation() + hit.mContactPointOn2;
		const Vec3 n = hit.mPenetrationAxis.NormalizedOr(Vec3::sAxisX()); // from the tyre into the cone
		const float closing = (axle.GetPointVelocity(point) - bodies.GetPointVelocity(hit.mBodyID2, point)).Dot(n);
		if (closing <= 0.0f)
			continue;
		float mass = 1.0f;
		if (BodyLockRead lock(s_physics->GetBodyLockInterfaceNoLock(), hit.mBodyID2); lock.Succeeded())
			mass = 1.0f / lock.GetBody().GetMotionProperties()->GetInverseMass();
		bodies.AddImpulse(hit.mBodyID2, 1.3f * mass * closing * n, point);
	}
}

// Contact and tyre forces for one wheel, applied to its axle. Returns the tyre's torque on the wheel.
static float tyreForces(int i)
{
	const VehicleParams& p = s_params;
	WheelState& w = s_wheels[i];
	Body& axle = wheelBody(i);
	const RMat44 frame = wheelFrame(i);
	TyreState& tyre = s_tyres[i];
	// Air out of a hole slows as the pressure behind it falls (flow ~ the root of it): a sidewall cut is flat in 7-19 s.
	tyre.pressure = tyre.ruined ? 0.0f : std::max(0.0f, tyre.pressure - tyre.leak * kSimStep * std::sqrt(tyre.pressure / p.nominalPressure));

	// Cylinder, not a ray: a ray drops the wheel into gaps between rocks. Hits come back relative to
	// the hub, so the contact maths is float-exact however far out on the map.
	ClosestHitCollisionCollector<CollideShapeCollector> hit;
	s_physics->GetNarrowPhaseQueryNoLock().CollideShape(s_wheelShape, Vec3::sOne(),
		frame * Mat44::sRotationZ(0.5f * JPH_PI), CollideShapeSettings(), frame.GetTranslation(), hit, {},
		SpecifiedObjectLayerFilter(Layers::kStatic));
	const Vec3 heading = frame.GetAxisZ();
	const Vec3 vel = axle.GetPointVelocity(frame.GetTranslation());
	w.hubSpeed = vel.Dot(heading);
	w.contact = hit.HadHit() && hit.mHit.mPenetrationDepth > 0.0f;
	const auto lift = [&] {
		w.contact = false;
		w.u = w.v = w.fz = w.kappa = w.alpha = w.fx = w.sinkage = w.rut = w.newSinkage = w.rutSide = w.digCarry = 0.0f;
		return 0.0f;
	};
	if (!w.contact)
		return lift();
	const Vec3 n = -hit.mHit.mPenetrationAxis.Normalized();
	const Vec3 lon = (heading - n * heading.Dot(n)).NormalizedOr(heading);
	const Vec3 lat = n.Cross(lon); // left
	const float vx = vel.Dot(lon), vy = vel.Dot(lat);
	// Tyre pressure: carcass stiffness is part construction, mostly inflation. A softer tyre
	// squashes further, so its contact patch (the chord at that deflection) gets longer.
	const float inflation = tyre.pressure / p.nominalPressure;
	const float stiffness = p.tyreStiffness * (0.3f + 0.7f * inflation);
	const auto patchAt = [&](float deflection) { return std::max(0.05f, 2.0f * std::sqrt(2.0f * p.wheelRadius * std::min(deflection, p.wheelRadius))); };
	float depth = hit.mHit.mPenetrationDepth;
	RVec3 contact = frame.GetTranslation() + hit.mHit.mContactPointOn2;
	// Static scenery carries its surface in the user data (see addStatic); ground tiles have none.
	const uint64 tag = s_physics->GetBodyInterfaceNoLock().GetUserData(hit.mHit.mBodyID2);
	w.surface = tag && s_surfaceOverride < 0 ? int(tag - 1) : simSurfaceAt(float(contact.GetX()), float(contact.GetZ()));
	const SurfaceInfo& ground = kSurfaces[w.surface];

	// Ruts, read before anything is written: the soft cells under the patch (the geometric one: the contact
	// isn't lowered yet), as sample points a cell apart in the wheel's heading. A border between soft and firm
	// ground is found by the patch's four corners; only then is each sample's surface looked up.
	constexpr int kPatchSamples = 22;
	float sampleX[kPatchSamples * kPatchSamples], sampleZ[kPatchSamples * kPatchSamples];
	int samples = 0;
	float rutMean = 0.0f, rutAhead = 0.0f; // mean under the patch, and under its leading row
	float rutSide = 0.0f; // left half's mean minus the right's
	int ahead = 0;
	const auto rutting = [](int surface) { return surface == kMud || surface == kSand || surface == kScree; }; // not gravel: roads keep no ruts
	if (rutting(w.surface)) {
		const float length = patchAt(depth);
		const int nl = std::clamp(int(std::lround(length / kRutCell)), 1, kPatchSamples);
		const int nw = std::clamp(int(std::lround(p.wheelWidth / kRutCell)), 1, kPatchSamples);
		const float cx = float(contact.GetX()), cz = float(contact.GetZ());
		const float ax = lon.GetX(), az = lon.GetZ(), norm = std::max(std::hypot(ax, az), 1e-6f);
		const float lx = ax / norm, lz = az / norm; // heading on the ground; its left is (lz, -lx)
		const auto softAt = [&](float x, float z) { return rutting(simSurfaceAt(x, z)); };
		const auto point = [&](float along, float across, float& x, float& z) {
			x = cx + along * length * lx + across * p.wheelWidth * lz;
			z = cz + along * length * lz - across * p.wheelWidth * lx;
		};
		const int lead = vx >= 0.0f ? nl - 1 : 0;
		bool corner[4];
		for (int c = 0; c < 4; ++c) {
			float x, z;
			point(c & 1 ? 0.5f : -0.5f, c & 2 ? 0.5f : -0.5f, x, z);
			corner[c] = softAt(x, z);
		}
		float left = 0.0f, right = 0.0f;
		int nLeft = 0, nRight = 0;
		const bool border = tag == 0 && !(corner[0] && corner[1] && corner[2] && corner[3]);
		for (int a = 0; a < nl; ++a)
			for (int b = 0; b < nw; ++b) {
				float x, z;
				point((float(a) + 0.5f) / float(nl) - 0.5f, (float(b) + 0.5f) / float(nw) - 0.5f, x, z);
				if (border && !softAt(x, z))
					continue;
				sampleX[samples] = x;
				sampleZ[samples++] = z;
				const float d = rutDepth(x, z);
				rutMean += d;
				if (2 * b + 1 > nw) { left += d; ++nLeft; }
				else if (2 * b + 1 < nw) { right += d; ++nRight; }
				if (a == lead) {
					rutAhead += d;
					++ahead;
				}
			}
		if (samples)
			rutMean /= float(samples);
		if (ahead)
			rutAhead /= float(ahead);
		if (nLeft && nRight)
			rutSide = left / float(nLeft) - right / float(nRight);
	}
	// The ground is rutMean lower than the collider says: the tyre sits that much lower, and is
	// clear of it if the rut is deeper than it was pressed in.
	depth -= rutMean;
	if (depth <= 0.0f)
		return lift();
	contact -= n * rutMean;
	const float fz = std::max(0.0f, stiffness * depth - p.verticalDamping * vel.Dot(n));
	const float patch = patchAt(depth);
	const float vsx = w.omega * p.wheelRadius - vx;

	// Carcass deflection lags slip by the relaxation length. At speed it settles to the usual
	// slip ratio / angle; at standstill it is a spring, so a braked truck holds instead of creeping.
	const float sigma = p.relaxationLength;
	const float decay = std::abs(vx) / sigma;
	const float u0 = w.u, v0 = w.v;
	w.u += kSimStep * (vsx - decay * w.u);
	w.v += kSimStep * (-vy - decay * w.v);
	float slip = std::sqrt(w.u * w.u + w.v * w.v) / sigma;
	if (slip > p.maxSlip) {
		w.u *= p.maxSlip / slip;
		w.v *= p.maxSlip / slip;
		slip = p.maxSlip;
	}
	const float kappa = w.u / sigma, tanAlpha = w.v / sigma;

	// Combined slip: one total slip, each direction keeps its own curve shape.
	float mu = kGripScale * (w.surface == kDirt ? p.surfaceMu : ground.mu * p.surfaceGrip[w.surface - 1]);
	if (w.surface == kRock)
		mu *= 1.0f + 0.25f * std::max(0.0f, 1.0f - inflation); // aired down, the tread wraps over edges
	mu *= tyre.ruined ? 0.6f : 1.0f - kBaldGripLoss[w.surface] * (1.0f - float(tyre.tread) / kNewTread);
	// Load sensitivity: a tyre pressed harder grips less per newton (~10 % less at twice its share of the
	// weight), so the outside pair in a hard turn gives less than mu x their load and the truck slides
	// before it tips. Without it the 110 rolled from a flick of the wheel at 40 km/h on tarmac.
	const float fz0 = 0.25f * p.mass * 9.81f;
	mu *= std::clamp(1.0f - kLoadSensitivity * (fz / fz0 - 1.0f), 0.6f, 1.0f); // no gain unloaded: it carried the TC creep over the twister
	const float peak = mu * s_grip[i] * fz;
	float fx = 0.0f, fy = 0.0f;
	// Tramlining: the tyre is pulled toward the deeper side of its patch, as a wheel in a rut is held by its wall.
	// A force, not a tilted normal; low-passed, and counted against the tyre's peak.
	constexpr float kTramGain = 2.0f, kTramMax = 0.3f; // x fz per (depth difference / tyre width); share of fz
	w.rutSide += (rutSide - w.rutSide) * std::min(1.0f, kSimStep / 0.05f);
	const float tram = std::clamp(kTramGain * w.rutSide / p.wheelWidth, -kTramMax, kTramMax) * fz;
	if (slip > 1e-6f) {
		fx = peak * magicFormula(slip, p.bx, p.cx, ground.drop) * kappa / slip;
		fy = peak * magicFormula(slip, p.by, p.cy, ground.drop) * tanAlpha / slip;
	}
	// The carcass spring alone would rock a parked truck forever; damp it at crawling speed. The damper
	// works on how fast the carcass deflects, so a tread sliding at its deflection limit gets none.
	const float fade = std::max(0.0f, 1.0f - std::abs(vx) / p.lowSpeed);
	if (fade > 0.0f) {
		const float wheelMass = p.wheelInertia / (p.wheelRadius * p.wheelRadius);
		fx += fade * p.lowSpeedDamping * 2.0f * std::sqrt(peak * p.bx * p.cx / sigma * wheelMass) * (w.u - u0) / kSimStep;
		fy += fade * p.lowSpeedDamping * 2.0f * std::sqrt(peak * p.by * p.cy / sigma * fz / kGravity) * (w.v - v0) / kSimStep;
		const float f = std::sqrt(fx * fx + fy * fy);
		if (f > peak) {
			fx *= peak / f;
			fy *= peak / f;
		}
	}
	// Soft ground, Bekker-style with n = 1: the soil yields where this load's sinkage z = fz / (b l k) is
	// deeper than what is already pressed, and compacting that costs b k z^2 / 2 of thrust. A longer patch
	// (aired down) sinks less. Only the increment past the rut already there is paid (a second pass in the same
	// track sinks less and rolls easier). The patch's own rut from the step before is most of what it reads
	// (1 mm of travel per step), so the increment is against the leading row, the soil the tyre is just
	// entering; the mean would make the first pass free. It pushes back on the truck at the patch, so the
	// tyre's grip has to cover it on top of the hill.
	float compaction = 0.0f;
	w.sinkage = w.rut = w.newSinkage = 0.0f;
	if (ground.soilStiffness > 0.0f) {
		w.sinkage = fz / (p.wheelWidth * patch * ground.soilStiffness);
		w.rut = rutMean;
		const float increment = std::max(0.0f, w.sinkage * w.sinkage - rutAhead * rutAhead);
		compaction = 0.5f * p.wheelWidth * ground.soilStiffness * increment
			* std::clamp(vx / 0.3f, -1.0f, 1.0f); // faded in so a parked truck isn't pushed
		// The soil yields toward that depth over kSoilYield, not in one step: at once, the ground fell away under
		// the tyre, it dropped in, and the landing's load spike ratcheted the rut to the cap. A tyre at speed is
		// over a cell for less time, so it sinks less, as in real mud.
		constexpr float kSoilYield = 0.08f; // s
		const float rate = std::min(1.0f, kSimStep / kSoilYield);
		// A spinning wheel throws soil out and digs in, past what its load alone presses: m/s at full slip
		// (kDigFull m/s of tread over the ground), nothing under kDigFree. Mud gives way faster than sand.
		constexpr float kDigFree = 0.15f, kDigFull = 1.0f; // m/s
		w.digCarry += (w.surface == kMud ? 0.04f : 0.02f) * kSimStep
			* std::clamp((std::abs(vsx) - kDigFree) / (kDigFull - kDigFree), 0.0f, 1.0f);
		float dig = 0.0f; // a step's worth is under the field's 0.1 mm count, so it is carried until it isn't
		if (w.digCarry >= kRutUnit)
			std::swap(dig, w.digCarry);
		for (int k = 0; k < samples; ++k) {
			const float d = rutDepth(sampleX[k], sampleZ[k]);
			w.newSinkage += rutDeepen(sampleX[k], sampleZ[k], d + std::max(0.0f, w.sinkage - d) * rate + dig, 0.4f * p.wheelRadius);
		}
		if (samples)
			w.newSinkage /= float(samples);
	}
	if (tram != 0.0f) {
		fy += tram;
		const float room = std::sqrt(std::max(0.0f, peak * peak - fx * fx));
		fy = std::clamp(fy, -room, room);
	}
	axle.AddForce(n * fz + lon * (fx - compaction) + lat * fy, contact);

	// Wear: the work the patch does sliding (force x slip speed, along and across), x the ground's abrasion; aired
	// down at speed the shoulders scrub and heat. Then the dice for a cut, and for a pinch at the end of a hard hit.
	const float speed = std::abs(vx);
	const float slid = (std::abs(fx * vsx) + std::abs(fy * vy)) * kSimStep;
	tyre.tread = std::max(0.0, tyre.tread - double(kWearPerJoule * kAbrasion[w.surface] * slid
		* (1.0f + 2.0f * std::max(0.0f, 0.85f - inflation) * std::min(speed / 20.0f, 1.0f))));
	const float worn = 1.0f - float(tyre.tread) / kNewTread;
	if (s_punctures && kCutsPerMetre[w.surface] > 0.0f) {
		const float chance = kCutsPerMetre[w.surface] * speed * kSimStep * std::min((fz / fz0) * (fz / fz0), 4.0f) * std::max(0.2f, speed / 15.0f)
			* inflation * inflation * (1.0f + 3.0f * worn * worn);
		if (std::uniform_real_distribution<float>(0.0f, 1.0f)(s_tyreRng) < chance) {
			std::fprintf(stderr, "tyres: wheel %d cut on %s at %.0f km/h\n", i, ground.name, speed * 3.6f);
			puncture(tyre, false);
		}
	}
	const bool firm = w.surface == kRock || w.surface == kGravel || w.surface == kDirt; // sand and mud give; tarmac: above
	if (firm && depth > kPinchFrom * p.wheelRadius)
		tyre.hitPeak = std::max(tyre.hitPeak, depth / p.wheelRadius);
	else if (tyre.hitPeak > 0.0f) {
		const float chance = kPinchMost * std::clamp((tyre.hitPeak - kPinchFrom) / kPinchSpan, 0.0f, 1.0f)
			* std::clamp((speed - kPinchSlow) / (kPinchFast - kPinchSlow), 0.0f, 1.0f);
		std::fprintf(stderr, "tyres: wheel %d squashed %.2fx its radius on %s at %.0f km/h at (%.0f, %.0f), %.0f%% to pinch\n", i, tyre.hitPeak, ground.name,
			speed * 3.6f, float(contact.GetX()), float(contact.GetZ()),
			100.0f * std::min(chance, 1.0f));
		if (s_punctures && std::uniform_real_distribution<float>(0.0f, 1.0f)(s_tyreRng) < chance)
			puncture(tyre, true);
		tyre.hitPeak = 0.0f;
	}
	if (tyre.pressure < kFlatBar && !tyre.ruined && (tyre.flatRun += speed * kSimStep) > kRuinDistance)
		tyre.ruined = true, tyre.pressure = 0.0f; // run flat: the carcass chewed through

	w.fz = fz;
	w.kappa = kappa;
	w.alpha = std::atan(tanAlpha);
	w.fx = fx;
	// Rolling resistance (tyre hysteresis; more for a soft tyre) resists the wheel's spin, faded in over
	// the first 0.1 m/s so it can't chatter.
	const float rolling = ground.rollingResistance / std::sqrt(std::max(inflation, 0.15f)) * fz * p.wheelRadius
		* std::clamp(w.omega * p.wheelRadius / 0.1f, -1.0f, 1.0f);
	return fx * p.wheelRadius + rolling;
}

static float totalRatio()
{
	const float gear = s_gear > 0 ? s_params.gears[s_gear - 1] : s_gear < 0 ? -s_params.reverse : 0.0f;
	if (s_params.fwd) // the final drive is all there is after the gearbox
		return gear * s_params.axleRatio;
	return gear * s_params.axleRatio * (s_lowRange ? s_params.transferLow : s_params.transferHigh);
}

// Linear between [x, y] points, x rising; held flat past the ends.
static float interpolate(const float (*points)[2], int n, float x)
{
	int k = 1;
	while (k < n - 1 && points[k][0] < x)
		++k;
	const float t = std::clamp((x - points[k - 1][0]) / (points[k][0] - points[k - 1][0]), 0.0f, 1.0f);
	return points[k - 1][1] + t * (points[k][1] - points[k - 1][1]);
}

float simPedalDemand(const VehicleParams& p, float pedal, bool lowRange)
{
	return p.ecu ? interpolate(p.pedalMap[lowRange], p.pedalPoints[lowRange], pedal) : pedal;
}

static float engineTorque(float rpm, float throttle)
{
	const VehicleParams& p = s_params;
	const float curve = interpolate(p.torqueCurve, p.curvePoints, std::clamp(rpm, 0.0f, p.cutRpm));
	if (rpm >= p.cutRpm)
		throttle = 0.0f; // fuel cut at the limiter
	// Motoring friction of the diesel, rising to its share of peak torque at the limiter.
	const float drag = p.motoringDrag * p.maxTorque * std::clamp((rpm - p.idleRpm) / (p.cutRpm - p.idleRpm), 0.0f, 1.0f);
	return throttle * p.maxTorque * curve - (1.0f - throttle) * drag;
}

// Drivetrain: engine -> clutch -> gearbox -> transfer (centre diff, or part-time) -> axle diffs -> wheels.
// States are engine and wheel speeds; everything between is massless. The couplings are velocity
// constraints solved with bounded impulses each step (projected Gauss-Seidel), so a locked centre
// diff is rigid, and a slipping clutch or brake simply caps its impulse at its torque capacity.
// Open diffs need no row of their own: the clutch row spreads its impulse equally to all four
// wheels, which is exactly an open centre diff feeding two open axle diffs. A part-time box in 2H
// spreads it over the rear wheels only; in 4H/4L the centre lock row ties the front prop to the
// rear, which is the same thing as no centre diff. Axle diff locks tie left to right the same way.
constexpr int kSolverIterations = 30;
// Hub bearings, seals and the pads' residual drag on a wheel off the ground, as a share of its static
// load. Without it a wheel nothing else reaches (the LC79's fronts in 2H, the free side of any open
// diff) spins forever once it's off the ground. ponytail: on the ground the tuned rolling resistance
// already holds this drag, so it acts on lifted wheels only (driving is unchanged); one Coulomb number,
// stopping a lifted wheel in a few seconds from first's limiter.
constexpr float kBearingDrag = 0.01f;

static bool s_abs = true, s_tractionControl = true;
static bool s_absActive, s_tcActive;
static float s_shiftTimer;
// The automatic: at least this long in a gear before it shifts again, and the pedal its shift map reads, smoothed over
// kShiftDemandLag. Shifting the moment the last one finished, on a pedal the autopilot moved as each shift jolted it,
// the Corolla went 1-2-3-2-1 in a second.
constexpr float kShiftDwell = 1.0f;     // s, on in the same direction (1-2-3)
constexpr float kShiftBackDwell = 1.5f; // s, back the way it came (1-2-1): a crutch for the player, it never flicks
constexpr float kShiftDemandLag = 0.4f; // s
static float s_gearDwell; // s since the last shift, counting up
static int s_lastShift;   // +1 up, -1 down, 0 none yet
static float s_shiftDemand;
static float s_clutch; // engagement 0..1, for the HUD and the manual's held clutch
// Manual: a driver lets the clutch up over this on the throttle, however the engine takes it. ponytail:
// one pace for every gear and slope; a driver who slips it longer in a tall gear isn't modelled.
constexpr float kClutchLift = 2.0f; // s
static float s_clutchLift;          // 0..1, how far the foot has let it up
// However it's let in, it takes at least this from out to fully in: after a shift it snapped from 0 to 1 in a
// step, a jolt that spun the Corolla's fronts. Pressing it is still instant.
constexpr float kClutchEngage = 0.2f; // s
static bool s_manual;
static float s_drivelineRpm;
static float s_handBrake; // last applied, for the dashboard lamp
static float s_throttle;  // last applied, for the engine sound
static float s_brake;     // last applied, for the brake lights
static bool s_crawl;      // the ECU's crawl is holding crawlRpm

static float forwardSpeed();

static void changeGear(int gear)
{
	gear = std::clamp(gear, -1, s_params.gearCount);
	if (gear != s_gear) {
		s_lastShift = gear > s_gear ? 1 : -1;
		s_gear = gear;
		s_shiftTimer = s_params.shiftTime;
		s_gearDwell = 0.0f;
	}
}

static void drivetrain(float throttle, float shiftDemand, float brake, float handBrake, const float tyreTorque[kNumWheels])
{
	const VehicleParams& p = s_params;
	constexpr float kRpm = 60.0f / (2.0f * JPH_PI);
	const float ratio = totalRatio();
	// 2H: the front axle turns free. ponytail: the hubs are treated as locked and the front diff,
	// shafts and prop spun by the wheels add no drag (the SA V8 has auto hubs that free them in 2H).
	const bool twoWheel = p.partTime && !s_centreDiffLocked;
	float meanOmega = 0.0f;
	if (p.fwd)
		meanOmega = 0.5f * (s_wheels[0].omega + s_wheels[1].omega);
	else if (twoWheel)
		meanOmega = 0.5f * (s_wheels[2].omega + s_wheels[3].omega);
	else
		for (const WheelState& w : s_wheels)
			meanOmega += 0.25f * w.omega;
	const float drivelineRpm = meanOmega * ratio * kRpm; // what the engine would turn with the clutch in
	s_drivelineRpm = drivelineRpm;

	// ponytail: auto box shifts on rpm thresholds with a fixed torque gap; no hill logic.
	// It reads road speed, not wheel speed, so a wheel spinning in the air doesn't upshift it.
	// A shift only happens if the rpm it lands on doesn't trigger the opposite shift, so any pair of
	// shift points works without hunting. Upshift a little under the limiter, which holds rpm below it.
	// Given shiftUpLightRpm, it changes up there up to half pedal, rising to shiftUpRpm flat out, like an auto's
	// shift map. The downshift point moves in proportion: a fixed one would leave the early upshift landing
	// under it, so it wouldn't happen, and pressing harder raises it, which is the kickdown.
	s_shiftTimer = std::max(0.0f, s_shiftTimer - kSimStep);
	s_gearDwell += kSimStep;
	s_shiftDemand += (shiftDemand - s_shiftDemand) * kSimStep / kShiftDemandLag;
	if (!s_manual && s_shiftTimer == 0.0f && s_gear > 0) {
		const float since = s_gearDwell - p.shiftTime; // in the new gear, clutch in
		const bool upOk = since > (s_lastShift < 0 ? kShiftBackDwell : kShiftDwell), downOk = since > (s_lastShift > 0 ? kShiftBackDwell : kShiftDwell);
		const float roadRpm = forwardSpeed() / p.wheelRadius * ratio * kRpm;
		const float light = 1.0f - smoothstep(0.5f, 1.0f, simPedalDemand(p, s_shiftDemand, s_lowRange));
		const float scale = p.shiftUpLightRpm > 0.0f ? 1.0f + (p.shiftUpLightRpm / p.shiftUpRpm - 1.0f) * light : 1.0f;
		const float upAt = std::min(p.shiftUpRpm * scale, p.cutRpm - 150.0f), downAt = p.shiftDownRpm * scale;
		// On the limiter it changes up whatever the road reads and however soon after a kickdown: spinning the fronts,
		// the road read under upAt, and held there by kShiftBackDwell the Corolla sat on the cut.
		const bool limiter = s_engineOmega * kRpm > p.cutRpm - 50.0f && since > kShiftDwell;
		if (((upOk && roadRpm > upAt) || limiter) && s_gear < p.gearCount && roadRpm * p.gears[s_gear] / p.gears[s_gear - 1] > downAt + 100.0f)
			changeGear(s_gear + 1);
		else if (downOk && s_gear > 1 && roadRpm < downAt
			&& roadRpm * p.gears[s_gear - 2] / p.gears[s_gear - 1] < upAt - 100.0f)
			changeGear(s_gear - 1);
	}
	const bool shifting = s_shiftTimer > 0.0f;

	// Engine: torque curve, the driver lifts during a shift, and an idle governor keeps it running.
	const float rpm = s_engineOmega * kRpm;
	// Ignition: the starter cranks a stopped engine to ~250 rpm, and after a moment it fires. Without
	// fuel it stops against its own compression and friction. ponytail: no glow plug wait, no flat battery.
	if (s_engineOn && !s_engineRunning) {
		s_crankTime += kSimStep;
		if (s_crankTime > 0.7f && rpm > 150.0f)
			s_engineRunning = true;
	} else if (s_engineRunning && rpm < (s_clutch > 0.0f ? p.stallRpm : 100.0f)) {
		// Stalled: dragged under stallRpm with the clutch in (last step's), the load more than full fuel holds.
		s_engineRunning = s_engineOn = false;
		s_stalled = true;
	}
	if (s_fuel <= 0.0f && s_engineRunning) { // the last of the fuel in the lines, then it dies
		s_starve = std::max(0.0f, s_starve - kSimStep);
		if (s_starve == 0.0f)
			s_engineRunning = s_engineOn = false;
	}
	// ECU crawl: pedal released in a crawl gear and range, and (if it wants) rolling, which here means the
	// wheels turn the engine at least where the auto clutch starts to bite from their side (idle - 200
	// rpm, ~1 km/h in the Puma's low first). Any pedal hands back to the pedal map over normal idle, and
	// the brakes cancel it: through the auto clutch, the governor's full torque in low would outpull them.
	s_crawl = p.ecu && p.crawlRpm > 0.0f && throttle <= 0.0f && brake <= 0.0f && handBrake <= 0.0f && s_gear != 0 && (p.crawlRanges >> int(s_lowRange) & 1)
		&& (p.crawlGears >> std::max(s_gear, 0) & 1) && (!p.crawlMoving || std::abs(drivelineRpm) > p.idleRpm - 200.0f);
	// A diesel's governor fuels up to full load to hold idle; a petrol's idle valve only opens a little past
	// what the engine needs to keep turning, so in gear at idle it creeps on the flat, and a slight climb
	// or the handbrake drags it down and stalls it. ponytail: one share for every petrol.
	const float idleAuthority = p.petrol && !s_crawl ? kPetrolIdleAuthority : 1.0f;
	const float governor = s_engineRunning
		? idleAuthority * std::clamp(((s_crawl ? p.crawlRpm : p.idleRpm) - rpm) / 100.0f, 0.0f, 1.0f) : 0.0f;
	// The ECU maps the pedal to a torque demand, and its road-speed limiter eases it off over the last 2 km/h.
	float limited = simPedalDemand(p, throttle, s_lowRange);
	if (p.ecu && p.speedLimitKmh > 0.0f)
		limited = std::min(limited, std::clamp((p.speedLimitKmh - 3.6f * forwardSpeed()) / 2.0f, 0.0f, 1.0f));
	const float pedal = s_engineRunning ? s_starve * std::max(shifting ? 0.0f : limited, governor) : 0.0f;
	// Turbo lag: boost eases towards what this rpm and throttle hold steady; until it's there, the
	// boost's share of the torque is missing.
	const float steadyBoost = pedal * std::clamp(rpm / p.fullBoostRpm, 0.0f, 1.0f);
	const float spool = steadyBoost > s_boost ? p.sound.spoolUp : p.sound.spoolDown;
	s_boost += (steadyBoost - s_boost) * (1.0f - std::exp(-kSimStep / spool));
	float te = engineTorque(rpm, pedal);
	if (te > 0.0f)
		te *= 1.0f - p.boostTorque * std::max(steadyBoost - s_boost, 0.0f);
	// Fuel: cut on overrun (the ECU resumes ~250 rpm over idle) and at the limiter. engineTorque(rpm, 0)
	// is minus the motoring drag. ponytail: one indicated efficiency for all loads and both engines.
	const bool fuelled = s_engineRunning && s_fuel > 0.0f && rpm < p.cutRpm && (pedal > 0.0f || rpm < p.idleRpm + 250.0f);
	const float baseFriction = kBaseFmep * p.displacement * 1e-3f / (4.0f * JPH_PI);
	const float burnt = p.petrol ? kPetrolIndicatedEfficiency * kPetrolLhv : kIndicatedEfficiency * kDieselLhv;
	const float density = p.petrol ? kPetrolDensity : kDieselDensity;
	const float fuelKgS = fuelled
		? std::max(te - engineTorque(rpm, 0.0f) + baseFriction, 0.0f) * s_engineOmega / burnt
		: 0.0f;
	s_fuelRate = fuelKgS / density * 3600.0f;
	s_fuel = std::max(0.0, s_fuel - fuelKgS / density * kSimStep);
	if (!s_engineRunning) {
		te -= 0.1f * p.maxTorque * std::clamp(rpm / 50.0f, -1.0f, 1.0f);
		if (s_engineOn)
			te += 0.17f * p.maxTorque * std::clamp((300.0f - rpm) / 100.0f, 0.0f, 1.0f); // starter
	}
	// Gear and bearing friction behind the clutch, as a share of the torque through it: it costs the
	// engine both ways, pulling or being dragged. Last step's torque, 1 ms late.
	te -= (1.0f - p.efficiency) * s_clutchTorque * (s_engineOmega >= 0.0f ? 1.0f : -1.0f);

	// Unconstrained step: engine torque on the engine, tyre torque on the wheels.
	float v[5] = {s_engineOmega + kSimStep * te / p.engineInertia};
	for (int i = 0; i < kNumWheels; ++i)
		v[i + 1] = s_wheels[i].omega - kSimStep * tyreTorque[i] / p.wheelInertia;
	const float invInertia[5] = {1.0f / p.engineInertia, 1.0f / p.wheelInertia, 1.0f / p.wheelInertia,
		1.0f / p.wheelInertia, 1.0f / p.wheelInertia};

	struct Row
	{
		float j[5];
		float lo, hi;  // impulse bounds
		float target;  // velocity the row drives J v towards
		float lambda;
	};
	Row rows[5 + 2 * kNumWheels];
	int count = 0;

	// Auto clutch: bites as the engine comes off idle, so it launches without stalling and a
	// stopped truck doesn't creep. It also stays in while the wheels turn the engine at idle or
	// faster, for engine braking downhill; like a real manual left in gear, that idles along at
	// idle speed once rolling (not braking: then the governor, under idle, fuelled full against the
	// brakes and held the clutch in through the wheels, crawling backwards in low through full brakes).
	// Out while shifting, in neutral, and near a stop.
	// Switched off it's left in gear with the clutch in, so a parked truck holds on the engine; cranking,
	// the clutch is pressed.
	// Manual: on the throttle, the driver's foot lets the pedal up over kClutchLift whatever the engine
	// does, so pulling off in too tall a gear, lugging up a hill in top or driving into a wall drags it
	// under stallRpm and stalls it. Off the throttle and on the brake the foot is on the clutch: no clutch
	// pedal, so braking to a stop never stalls it. The automatic is a torque converter: it never stalls.
	// Manual, off the throttle, the foot stays off the clutch until the brake goes on: rolling in gear,
	// once the clutch is in it stays in, so a climb or the handbrake drags the engine down to a stall.
	const bool lifting = s_manual && throttle > 0.0f && ratio != 0.0f && !shifting && s_engineRunning;
	const float held = s_manual && brake <= 0.0f ? s_clutch : 0.0f;
	s_clutchLift = lifting && (s_clutchLift > 0.0f || rpm > p.idleRpm) ? std::min(1.0f, s_clutchLift + kSimStep / kClutchLift) : 0.0f;
	s_clutch = std::min(s_clutch + kSimStep / kClutchEngage, ratio == 0.0f || shifting ? 0.0f
		: !s_engineOn ? 1.0f
		: !s_engineRunning ? 0.0f
		: std::max({s_clutchLift, held, smoothstep(p.idleRpm + 50.0f, p.idleRpm + 600.0f, rpm),
			brake > 0.0f ? 0.0f : smoothstep(p.idleRpm - 200.0f, p.idleRpm + 50.0f, std::abs(drivelineRpm))}));
	if (s_clutch > 0.0f) {
		// FWD: through the front diff alone, like 2H the other way round.
		const float q = -0.25f * ratio, front = twoWheel ? 0.0f : p.fwd ? 2.0f * q : q, rear = twoWheel ? 2.0f * q : p.fwd ? 0.0f : q;
		const float cap = s_clutch * p.clutchCapacity * p.maxTorque * kSimStep;
		rows[count++] = {{1.0f, front, front, rear, rear}, -cap, cap, 0.0f, 0.0f};
	}
	if (s_centreDiffLocked) // front axle mean speed = rear axle mean speed
		rows[count++] = {{0.0f, 0.5f, 0.5f, -0.5f, -0.5f}, -FLT_MAX, FLT_MAX, 0.0f, 0.0f};
	if (s_frontLocked) // left wheel speed = right wheel speed
		rows[count++] = {{0.0f, 1.0f, -1.0f, 0.0f, 0.0f}, -FLT_MAX, FLT_MAX, 0.0f, 0.0f};
	if (s_rearLocked)
		rows[count++] = {{0.0f, 0.0f, 0.0f, 1.0f, -1.0f}, -FLT_MAX, FLT_MAX, 0.0f, 0.0f};
	// Toyota's diff locks switch ABS (and the traction control of the models that have it) off.
	const bool locked = s_frontLocked || s_rearLocked;
	const bool absOn = s_abs && !locked, tcOn = s_tractionControl && !locked;

	// Wheel brakes. Plain: hold the wheel still up to the brake's torque. ABS and traction control
	// work through the same brakes, as on the Puma: they only ever slow a wheel's spin, down to a
	// target speed set from how fast the ground passes under it, then let go.
	int aidRow[kNumWheels];
	for (int i = 0; i < kNumWheels; ++i) {
		aidRow[i] = -1;
		const float maxImpulse = (i < 2 ? p.frontBrakeTorque : p.rearBrakeTorque) * kSimStep;
		const float omega = v[i + 1];
		const float rolling = s_wheels[i].hubSpeed / p.wheelRadius; // spin with no slip
		const float spin = omega >= 0.0f ? 1.0f : -1.0f;
		auto slowTo = [&](float target, float limit) { // one-sided: against the spin, never past target
			target = spin * std::max(0.0f, spin * target); // brakes stop a wheel, they can't reverse it
			rows[count] = {{}, spin > 0.0f ? -limit : 0.0f, spin > 0.0f ? 0.0f : limit, target, 0.0f};
			rows[count].j[i + 1] = 1.0f;
			aidRow[i] = count++;
		};
		if (brake > 0.0f) {
			if (absOn && std::abs(s_wheels[i].hubSpeed) > p.absMinSpeed) {
				slowTo((1.0f - p.absSlip) * rolling, brake * maxImpulse); // ABS: no slower than absSlip under rolling
			} else {
				rows[count] = {{}, -brake * maxImpulse, brake * maxImpulse, 0.0f, 0.0f};
				rows[count++].j[i + 1] = 1.0f;
			}
		} else if (tcOn) {
			// Traction control: brake a wheel spinning well past the ground, so its open diff sends
			// the torque to the other side instead. Allows enough slip to dig in when crawling.
			// A wheel spinning against the ground's motion (rolling back on a hill start) still gets
			// its minimum slip, rather than a target of zero that would brake it to a standstill.
			const float target = spin * (std::max(0.0f, spin * rolling) * (1.0f + p.tcSlip) + p.tcMinSlip / p.wheelRadius);
			float& level = s_wheels[i].tcLevel;
			level = std::clamp(level + (spin * omega > spin * target ? 1.0f : -1.0f) * kSimStep / p.tcRampTime, 0.0f, 1.0f);
			if (level > 0.0f)
				slowTo(target, level * std::min(p.tcMaxTorque * kSimStep, maxImpulse));
		} else {
			s_wheels[i].tcLevel = 0.0f;
		}
	}
	// The Defender handbrake is one drum on the transfer box's rear output: it stops the rear prop,
	// i.e. the rear axle's mean wheel speed, and reaches the front only through the centre diff and
	// gearbox. A wheel on ice still turns through its open diff.
	// FWD: a drum on each rear wheel, nothing between them, so each holds its own wheel up to its torque.
	if (handBrake > 0.0f && p.fwd)
		for (int i = 2; i < kNumWheels; ++i) {
			const float cap = handBrake * p.handBrakeTorque * kSimStep;
			rows[count] = {{}, -cap, cap, 0.0f, 0.0f};
			rows[count++].j[i + 1] = 1.0f;
		}
	else if (handBrake > 0.0f)
	{
		const float cap = handBrake * 4.0f * p.handBrakeTorque * kSimStep;
		rows[count++] = {{0.0f, 0.0f, 0.0f, 0.5f, 0.5f}, -cap, cap, 0.0f, 0.0f};
	}
	// Bearing drag: a feeble brake on each lifted wheel, so it spins down.
	const float dragCap = kBearingDrag * 0.25f * p.mass * kGravity * p.wheelRadius * kSimStep;
	for (int i = 0; i < kNumWheels; ++i) {
		if (s_wheels[i].contact)
			continue;
		rows[count] = {{}, -dragCap, dragCap, 0.0f, 0.0f};
		rows[count++].j[i + 1] = 1.0f;
	}

	for (int iter = 0; iter < kSolverIterations; ++iter) {
		for (int r = 0; r < count; ++r) {
			Row& row = rows[r];
			float jv = 0.0f, k = 0.0f;
			for (int d = 0; d < 5; ++d) {
				jv += row.j[d] * v[d];
				k += row.j[d] * row.j[d] * invInertia[d];
			}
			const float lambda = std::clamp(row.lambda - (jv - row.target) / k, row.lo, row.hi);
			const float delta = lambda - row.lambda;
			row.lambda = lambda;
			for (int d = 0; d < 5; ++d)
				v[d] += invInertia[d] * row.j[d] * delta;
		}
	}

	// An aid is intervening when it holds a wheel at its target: ABS with less than the driver's
	// brake, traction control with any brake at all.
	s_clutchTorque = s_clutch > 0.0f ? std::abs(rows[0].lambda) / kSimStep : 0.0f;
	s_absActive = s_tcActive = false;
	for (int i = 0; i < kNumWheels; ++i) {
		if (aidRow[i] < 0)
			continue;
		const Row& row = rows[aidRow[i]];
		if (brake > 0.0f)
			s_absActive |= std::abs(row.lambda) < 0.99f * std::max(-row.lo, row.hi);
		else
			s_tcActive |= row.lambda != 0.0f;
	}

	s_engineOmega = v[0];
	for (int i = 0; i < kNumWheels; ++i) {
		s_wheels[i].omega = v[i + 1];
		// Kept within a turn: unbounded, a long drive grows it past where a crawl's 1 ms of spin rounds away (frozen wheels).
		s_wheels[i].angle = std::remainder(s_wheels[i].angle + kSimStep * v[i + 1], 2.0f * JPH_PI);
	}
}

static void steer(float input)
{
	// Ackermann: the inner wheel gets the full lock, the outer follows the same turn centre.
	const float inner = std::abs(input) * DegreesToRadians(s_params.maxSteer);
	const float outer = inner > 1e-4f ? std::atan(1.0f / (1.0f / std::tan(inner) + s_params.track / s_params.wheelbase)) : 0.0f;
	// Steering right (+input) is a negative rotation about +Y; the right wheel (index 1) is inner.
	const float left = input > 0.0f ? outer : inner, right = input > 0.0f ? inner : outer;
	s_wheels[0].steer = -std::copysign(left, input);
	s_wheels[1].steer = -std::copysign(right, input);
}

// The switches as the vehicle comes: high range, centre open (2H), lockers off, aids on where fitted.
static int s_controlsFor; // the drivetrain and aids they were set for
static int controlsKey(const VehicleParams& p)
{
	return p.partTime | p.frontLocker << 1 | p.rearLocker << 2 | p.absAid << 3 | p.tcAid << 5 | p.fwd << 7;
}

static void resetControls()
{
	s_lowRange = s_centreDiffLocked = s_frontLocked = s_rearLocked = false;
	s_abs = s_params.absAid == VehicleParams::kAidOn;
	s_tractionControl = s_params.tcAid == VehicleParams::kAidOn;
	s_controlsFor = controlsKey(s_params);
}

void simInit()
{
	// A fresh world: default params and controls, whatever the last run left behind.
	s_params = {};
	s_manual = false;
	s_engineOn = s_engineRunning = true;
	resetControls();
	simResetTyres();
	s_surfaceOverride = -1;
	rutClear();
	std::fill(std::begin(s_grip), std::end(s_grip), 1.0f);

	RegisterDefaultAllocator();
	Factory::sInstance = new Factory();
	RegisterTypes();

	s_tempAllocator = std::make_unique<TempAllocatorImpl>(10 * 1024 * 1024);
	s_jobSystem = std::make_unique<JobSystemSingleThreaded>(cMaxPhysicsJobs);

	s_broadPhaseLayers = std::make_unique<BroadPhaseLayerInterfaceTable>(Layers::kCount, 2);
	s_broadPhaseLayers->MapObjectToBroadPhaseLayer(Layers::kStatic, BroadPhaseLayer(0));
	s_broadPhaseLayers->MapObjectToBroadPhaseLayer(Layers::kChassis, BroadPhaseLayer(1));
	s_broadPhaseLayers->MapObjectToBroadPhaseLayer(Layers::kAxle, BroadPhaseLayer(1));
	s_broadPhaseLayers->MapObjectToBroadPhaseLayer(Layers::kCone, BroadPhaseLayer(1));
	s_broadPhaseLayers->MapObjectToBroadPhaseLayer(Layers::kWalker, BroadPhaseLayer(1));
	s_broadPhaseLayers->MapObjectToBroadPhaseLayer(Layers::kCarrier, BroadPhaseLayer(1));
	s_objectLayerFilter = std::make_unique<ObjectLayerPairFilterTable>(Layers::kCount);
	s_objectLayerFilter->EnableCollision(Layers::kChassis, Layers::kStatic);
	s_objectLayerFilter->EnableCollision(Layers::kAxle, Layers::kStatic);
	for (ObjectLayer layer : {Layers::kStatic, Layers::kChassis, Layers::kAxle, Layers::kCone})
		s_objectLayerFilter->EnableCollision(Layers::kWalker, layer);
	for (ObjectLayer layer : {Layers::kStatic, Layers::kChassis, Layers::kAxle, Layers::kCone})
		s_objectLayerFilter->EnableCollision(Layers::kCone, layer);
	s_objectVsBroadPhaseFilter = std::make_unique<ObjectVsBroadPhaseLayerFilterTable>(*s_broadPhaseLayers, 2,
		*s_objectLayerFilter, Layers::kCount);

	s_physics = std::make_unique<PhysicsSystem>();
	// Bodies: the scenery's colliders round the truck are thousands in an orchard (a fruit tree every 6 m) or a
	// town, and past the limit nothing more is added, the ground's tiles included: the truck fell through it.
	s_physics->Init(16384, 0, 4096, 1024, *s_broadPhaseLayers, *s_objectVsBroadPhaseFilter, *s_objectLayerFilter);
	s_physics->SetContactListener(&s_touches);
	s_chassisContacts = s_axleContacts = 0;

	// The ground tiles arrive on the first step, around wherever simPlace put the truck.
	createVehicle();
	simPlace(0.0f, 0.0f, 0.0f);
	s_physics->OptimizeBroadPhase();
}

void simShutdown()
{
	simWalkerStop();
	destroyVehicle();
	worldPoolDrain(); // tiles still being built would be freed under the pool's feet
	s_tiles.clear();
	s_bridgeBodies.clear(); // with the physics system
	s_lookTx = INT_MIN;
	s_tileStalls = 0;
	s_hulls.clear();
	s_physics.reset();
	s_objectVsBroadPhaseFilter.reset();
	s_objectLayerFilter.reset();
	s_broadPhaseLayers.reset();
	s_jobSystem.reset();
	s_tempAllocator.reset();
	UnregisterTypes();
	delete Factory::sInstance;
	Factory::sInstance = nullptr;
}

static float forwardSpeed()
{
	return s_chassis->GetWorldTransform().GetAxisZ().Dot(s_chassis->GetLinearVelocity());
}

// Wading (the sea, lakes and rivers: world.h waterLevelAt). Every box below the surface (body shapes, axle housings, tyres as boxes
// round them) is buoyed by the water it keeps out and dragged by what it pushes through; the engine
// floods once the air intake goes under.
constexpr float kWaterDensity = 1025.0f; // kg/m^3, sea water
constexpr float kWaterDrag = 1.0f;       // Cd of a bluff box (verify)
// ponytail: one share of each body box's volume that keeps water out (a cabin leaks, the chassis and
// engine are solid), no flooding over time and no floating away; per-box shares if it matters.
constexpr float kBodyDisplacement = 0.25f;
static bool s_flooded;
static float s_waterDepth;

// The box half extents `half` in `frame` (world), pushing on `body`; displacement is the share of its
// volume that is air or solid.
static void wadeBox(Body& body, RMat44Arg frame, Vec3Arg half, float displacement)
{
	const Vec3 axes[3] = {frame.GetAxisX(), frame.GetAxisY(), frame.GetAxisZ()};
	const float reach = std::abs(axes[0].GetY()) * half.GetX() + std::abs(axes[1].GetY()) * half.GetY()
		+ std::abs(axes[2].GetY()) * half.GetZ(); // half its height, as it's turned
	const RVec3 centre = frame.GetTranslation();
	const float level = waterLevelAt(float(centre.GetX()), float(centre.GetZ()));
	const float depth = std::clamp(float(Real(level) - (centre.GetY() - reach)), 0.0f, 2.0f * reach);
	if (depth <= 0.0f)
		return;
	const float wet = depth / (2.0f * reach); // share of the box under
	const RVec3 at(centre.GetX(), centre.GetY() - reach + 0.5f * depth, centre.GetZ());
	Vec3 force(0.0f, kWaterDensity * kGravity * 8.0f * half.GetX() * half.GetY() * half.GetZ() * wet * displacement, 0.0f);
	// Drag on the box's wet part seen along its motion: each face's area times how square-on it meets the water.
	const Vec3 v = body.GetPointVelocity(at);
	const float speed = v.Length();
	if (speed > 1e-4f) {
		const Vec3 u = v / speed;
		const float area = 4.0f * wet * (std::abs(u.Dot(axes[0])) * half.GetY() * half.GetZ()
			+ std::abs(u.Dot(axes[1])) * half.GetX() * half.GetZ() + std::abs(u.Dot(axes[2])) * half.GetX() * half.GetY());
		force -= 0.5f * kWaterDensity * kWaterDrag * area * speed * v;
	}
	body.AddForce(force, at);
}

// The map's edge (M7 stage 6): an invisible soft wall 100 m inside it on a real or proving-style map (none on
// the testground), so the land cut at the edge isn't a cliff to fall off, or round its play area (map.json "playArea": the Swartberg's town, pass
// and Gamkaskloof road; past it is scenery). A spring that stops 140 km/h in ~5 m (the 110), critically damped, towards
// the nearest point inside, its damping on the speed that way. Over the last 150 m ui.cpp says "turn back" and a
// faint curtain fades in on the line (render.cpp renderBarrier).
static void edgeWall()
{
	const float k = 20000.0f, c = 2.0f * std::sqrt(k * s_params.mass);
	const RVec3 pos = s_chassis->GetCenterOfMassPosition();
	const float px = float(pos.GetX()), pz = float(pos.GetZ());
	float nx, nz; // outside, the nearest point on the outline is the nearest inside
	const float over = -worldPlayEdge(px, pz, &nx, &nz);
	if (over <= 0.0f)
		return;
	const Vec3 in((nx - px) / over, 0.0f, (nz - pz) / over), vel = s_chassis->GetLinearVelocity();
	s_chassis->AddForce(in * (k * over - c * vel.Dot(in)));
}

static void wade()
{
	s_waterDepth = 0.0f;
	const VehicleParams& p = s_params;
	const RMat44 chassis = s_chassis->GetWorldTransform();
	for (int i = 0; i < p.shapeCount; ++i) {
		const BodyShape& b = p.shapes[i];
		const Mat44 local = Mat44::sRotationTranslation(
			Quat::sEulerAngles(Vec3(b.rotation[0], b.rotation[1], b.rotation[2]) * (JPH_PI / 180.0f)), Vec3(b.centre[0], b.centre[1], b.centre[2]));
		wadeBox(*s_chassis, chassis * local, Vec3(b.halfExtents[0], b.halfExtents[1], b.halfExtents[2]), kBodyDisplacement);
	}
	for (Axle& axle : s_axles) // ponytail: an independent axle's hubs, struts and arms float as their tyres only
		if (!axle.independent)
			wadeBox(*axle.body, axle.body->GetWorldTransform(), Vec3(p.axleHalfExtents[0], p.axleHalfExtents[1], p.axleHalfExtents[2]), 1.0f);
	for (int i = 0; i < kNumWheels; ++i) // the tyre's air: a cylinder is pi/4 of its box
		wadeBox(wheelBody(i), wheelFrame(i), Vec3(0.5f * p.wheelWidth, p.wheelRadius, p.wheelRadius), 0.785f);
	const RVec3 centre = chassis.GetTranslation();
	s_waterDepth = std::max(0.0f, waterLevelAt(float(centre.GetX()), float(centre.GetZ())) - simTerrainHeight(float(centre.GetX()), float(centre.GetZ())));
	// The intake over the front axle; under water, the cylinders fill and it stops dead.
	const RVec3 intake = chassis * Vec3(0.0f, p.intakeHeight - p.bodyCentreHeight, p.frontAxleOffset);
	s_flooded = intake.GetY() < Real(waterLevelAt(float(intake.GetX()), float(intake.GetZ())));
	if (s_flooded && s_engineOn)
		s_engineOn = s_engineRunning = false;
}

void simStep(const DriverInput& input)
{
	float forward = input.forward, brake = input.brake;
	if (s_manual) {
		// Manual: the stick picks the gear, so "reverse" on the pedals just means brake.
		if (forward < 0.0f) {
			brake = std::max(brake, -forward);
			forward = 0.0f;
		}
	} else {
		// Auto box: asking for the opposite direction while still rolling means brake first.
		const float speed = forwardSpeed();
		if (forward * speed < 0.0f && std::abs(speed) > 0.5f) {
			brake = std::max(brake, std::abs(forward));
			forward = 0.0f;
		} else if (forward > 0.0f && s_gear <= 0) {
			changeGear(1);
		} else if (forward < 0.0f && s_gear >= 0) {
			changeGear(-1);
		}
	}

	updateTiles();
	edgeWall();
	wade();
	steer(input.steer);
	suspension(0);
	suspension(1);
	float tyreTorque[kNumWheels];
	for (int i = 0; i < kNumWheels; ++i) {
		tyreTorque[i] = tyreForces(i);
		knockCones(i);
	}
	s_handBrake = input.handBrake;
	s_throttle = std::abs(forward);
	s_brake = brake;
	drivetrain(std::abs(forward), forward > 0.0f ? std::max(forward, input.shiftDemand) : std::abs(forward), brake, input.handBrake, tyreTorque);

	// Aero drag at the centre of mass, so it adds no pitch moment. ponytail: no lift, no crosswind,
	// and real drag acts above the CoG and would lift the nose a touch.
	const Vec3 v = s_chassis->GetLinearVelocity();
	s_chassis->AddForce(-0.5f * kAirDensity * s_params.dragArea * v.Length() * v);

	s_chassisTouch = s_axleTouch = false;
	s_physics->Update(kSimStep, 1, s_tempAllocator.get(), s_jobSystem.get());
	s_chassisContacts += s_chassisTouch;
	s_axleContacts += s_axleTouch;
	s_odometer += std::abs(forwardSpeed()) * kSimStep; // velocity, so a teleport (simPlace) adds nothing
	// Each wheel centre from its mount at ride height, in the body's frame. The peak catches a one-step jolt between telemetry reads.
	const RMat44 body = s_chassis->GetWorldTransform().InversedRotationTranslation();
	for (int i = 0; i < kNumWheels; ++i) {
		WheelState& w = s_wheels[i];
		const Vec3 mount((i % 2 == 0 ? 0.5f : -0.5f) * s_params.track, s_axles[i / 2].rideY, s_axles[i / 2].z);
		const Vec3 offset = Vec3(body * wheelFrame(i).GetTranslation()) - mount;
		offset.StoreFloat3(reinterpret_cast<Float3*>(w.offset));
		w.peakLateral = std::max(w.peakLateral, std::abs(w.offset[0]));
	}
}

void simResetWheelPeaks()
{
	for (WheelState& w : s_wheels)
		w.peakLateral = 0.0f;
}

void simToggleLowRange()
{
	if (s_params.fwd)
		return; // no transfer box
	if (s_params.partTime) {
		// Toyota: stop to shift into or out of L4 (approximated as under 2 km/h). The lever goes from 2H
		// or 4H to 4L, and from 4L back to 4H.
		if (std::abs(forwardSpeed()) * 3.6f > 2.0f)
			return;
		s_centreDiffLocked = true;
	}
	if (s_lowRange) // the diff locks only work in low
		s_frontLocked = s_rearLocked = false;
	s_lowRange = !s_lowRange;
}

void simToggleCentreDiffLock()
{
	// Part-time: 2H <-> 4H on the move with the hubs locked, up to 100 km/h (a 79 fleet driving guide's figure
	// for it); 4L comes out through the range lever, not this.
	if (s_params.fwd || (s_params.partTime && (s_lowRange || std::abs(forwardSpeed()) * 3.6f > 100.0f)))
		return;
	s_centreDiffLocked = !s_centreDiffLocked;
}

// ponytail: engaging is instant below 8 km/h; the real actuator waits for the dog teeth to line up.
void simToggleRearLocker()
{
	if (s_rearLocked)
		s_rearLocked = s_frontLocked = false;
	else if (s_params.rearLocker && s_lowRange && std::abs(forwardSpeed()) * 3.6f < 8.0f)
		s_rearLocked = true;
}

void simToggleFrontLocker()
{
	if (s_frontLocked)
		s_frontLocked = false;
	else if (s_params.frontLocker && s_rearLocked && std::abs(forwardSpeed()) * 3.6f < 8.0f)
		s_frontLocked = true;
}

void simToggleAbs()
{
	s_abs = !s_abs && s_params.absAid != VehicleParams::kAidNone;
}

void simToggleTractionControl()
{
	s_tractionControl = !s_tractionControl && s_params.tcAid != VehicleParams::kAidNone;
}

void simToggleEngine()
{
	if ((s_flooded || s_fuel <= 0.0f) && !s_engineOn)
		return; // water in the intake, or a dry tank: it won't turn over
	s_engineOn = !s_engineOn;
	s_engineRunning = s_stalled = false;
	s_crankTime = 0.0f;
}

void simSetFuel(float litres)
{
	s_fuel = std::clamp(litres, 0.0f, s_params.fuelTank);
	if (s_fuel > 0.0f)
		s_starve = 1.0f;
}

void simToggleManual()
{
	s_manual = !s_manual;
}

void simShift(int direction)
{
	changeGear(s_gear + direction);
}

void simSetWheelGrip(int wheel, float scale)
{
	s_grip[wheel] = scale;
}

void simSetGravity(float x, float y, float z)
{
	s_physics->SetGravity(Vec3(x, y, z));
}

void simSetTyrePressure(float bar)
{
	s_tyrePressure = std::clamp(bar, 0.8f, 3.5f);
	for (TyreState& t : s_tyres) // a leaking one too: it keeps leaking, the pump buys time
		if (!t.ruined)
			t.pressure = s_tyrePressure;
}

void simOverrideSurface(int surface)
{
	s_surfaceOverride = surface;
}

static uint32_t addStatic(const Shape* shape, RVec3Arg position, QuatArg rotation, Surface surface = kRock)
{
	BodyCreationSettings body(shape, position, rotation, EMotionType::Static, Layers::kStatic);
	body.mFriction = kSurfaces[surface].mu;
	body.mUserData = uint64(surface) + 1; // the tyre model's surface (tyreForces)
	return s_physics->GetBodyInterface().CreateAndAddBody(body, EActivation::DontActivate).GetIndexAndSequenceNumber();
}

static uint32_t addStatic(const ShapeSettings& settings, RVec3Arg position, QuatArg rotation, Surface surface = kRock)
{
	const ShapeSettings::ShapeResult shape = settings.Create();
	if (shape.HasError())
		return BodyID().GetIndexAndSequenceNumber();
	return addStatic(shape.Get(), position, rotation, surface);
}

uint32_t simAddTrunk(float x, float z, float radius, float height)
{
	return addStatic(CylinderShapeSettings(0.5f * height, radius), RVec3(x, simTerrainHeight(x, z) + 0.5f * height, z),
		Quat::sIdentity());
}

uint32_t simAddBoulder(float x, float z, float yawDeg, float scale, float sink, const float* points, int count)
{
	RefConst<Shape>& hull = s_hulls[points];
	if (!hull) {
		Array<Vec3> verts;
		verts.reserve(size_t(count));
		for (int i = 0; i < count; ++i)
			verts.push_back(Vec3(points[3 * i], points[3 * i + 1], points[3 * i + 2]));
		const ShapeSettings::ShapeResult shape = ConvexHullShapeSettings(verts).Create();
		if (shape.HasError())
			return BodyID().GetIndexAndSequenceNumber();
		hull = shape.Get();
	}
	return addStatic(new ScaledShape(hull, Vec3::sReplicate(scale)), RVec3(x, simTerrainHeight(x, z) - sink, z),
		Quat::sRotation(Vec3::sAxisY(), DegreesToRadians(yawDeg)));
}

uint32_t simAddBox(float x, float z, float yawDeg, float hx, float hz, float base, float height)
{
	return addStatic(new BoxShape(Vec3(hx, 0.5f * height, hz)), RVec3(x, base + 0.5f * height, z),
		Quat::sRotation(Vec3::sAxisY(), DegreesToRadians(yawDeg)));
}

void simColliderLines(const float centre[3], float radius, std::vector<float>& lines)
{
	lines.clear();
	const AABox box(Vec3(centre[0] - radius, centre[1] - radius, centre[2] - radius), Vec3(centre[0] + radius, centre[1] + radius, centre[2] + radius));
	AllHitCollisionCollector<CollideShapeBodyCollector> found;
	s_physics->GetBroadPhaseQuery().CollideAABox(box, found);
	for (const BodyID id : found.mHits) {
		BodyLockRead lock(s_physics->GetBodyLockInterfaceNoLock(), id);
		if (!lock.Succeeded() || lock.GetBody().GetShape()->GetSubType() == EShapeSubType::HeightField)
			continue;
		const Body& body = lock.GetBody();
		Shape::GetTrianglesContext context;
		body.GetShape()->GetTrianglesStart(context, box, Vec3(body.GetCenterOfMassPosition()), body.GetRotation(), Vec3::sOne());
		Float3 tris[3 * 64];
		for (int n; (n = body.GetShape()->GetTrianglesNext(context, 64, tris)) > 0;)
			for (int t = 0; t < n; ++t)
				for (int e = 0; e < 3; ++e) {
					const Float3& a = tris[3 * t + e];
					const Float3& b = tris[3 * t + (e + 1) % 3];
					lines.insert(lines.end(), {a.x, a.y, a.z, b.x, b.y, b.z});
				}
	}
}

uint32_t simAddMesh(const float* xyz, int vertices, const uint32_t* indices, int triangles, Surface surface)
{
	VertexList verts;
	verts.reserve(size_t(vertices));
	for (int i = 0; i < vertices; ++i)
		verts.push_back(Float3(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]));
	IndexedTriangleList tris;
	tris.reserve(size_t(triangles));
	for (int i = 0; i < triangles; ++i)
		tris.push_back(IndexedTriangle(indices[3 * i], indices[3 * i + 1], indices[3 * i + 2]));
	return addStatic(MeshShapeSettings(verts, tris), RVec3::sZero(), Quat::sIdentity(), surface);
}

uint32_t simAddCone(float x, float z, float height, float base, float mass)
{
	// A square foot and a slim top: the hull of the two squares. ponytail: one hull per cone, fine for a few dozen.
	const float b = 0.5f * base, t = 0.08f * base;
	Array<Vec3> points;
	for (float sx : {-1.0f, 1.0f})
		for (float sz : {-1.0f, 1.0f}) {
			points.push_back(Vec3(sx * b, 0.0f, sz * b));
			points.push_back(Vec3(sx * t, height, sz * t));
		}
	const ShapeSettings::ShapeResult shape = ConvexHullShapeSettings(points, 0.01f).Create();
	if (shape.HasError())
		return BodyID().GetIndexAndSequenceNumber();
	BodyCreationSettings body(shape.Get(), RVec3(x, simTerrainHeight(x, z), z), Quat::sIdentity(), EMotionType::Dynamic, Layers::kCone);
	body.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia;
	body.mMassPropertiesOverride.mMass = mass;
	body.mFriction = 0.6f;
	// Asleep until the truck touches it: the ground under it may not be streamed in yet (sim tiles come
	// and go round the truck), and a sleeping cone waits for it. ponytail: one still rocking when its
	// tile is dropped falls through; it would need waking or freezing on tile removal.
	return s_physics->GetBodyInterface().CreateAndAddBody(body, EActivation::DontActivate).GetIndexAndSequenceNumber();
}

void simRemoveStatic(uint32_t handle)
{
	const BodyID id(handle);
	if (id.IsInvalid())
		return;
	BodyInterface& bodies = s_physics->GetBodyInterface();
	bodies.RemoveBody(id);
	bodies.DestroyBody(id);
}

// Bridges' decks (world.h worldBridges): a static mesh body each (the ground under them stays the tiles'), over the
// same rings as the tiles: added once within 2 tiles of the look-ahead's, dropped past 3 of the truck's. Local to
// the deck's corner like the tiles, so float vertices stay exact far out. ponytail: built on the main thread (a
// 60 m bridge ~300 triangles, the longest viaducts a few thousand); on the pool if they ever show as hitches.

static void updateBridges(int tx, int tz, int lx, int lz)
{
	const std::vector<BridgeMesh>& bridges = worldBridges();
	for (size_t k = 0; k < bridges.size(); ++k) {
		const BridgeMesh& b = bridges[k];
		auto within = [&](int cx, int cz, int ring) {
			return b.max[0] >= float(cx - ring) * kLeafSize && b.min[0] < float(cx + ring + 1) * kLeafSize
				&& b.max[2] >= float(cz - ring) * kLeafSize && b.min[2] < float(cz + ring + 1) * kLeafSize;
		};
		const auto it = s_bridgeBodies.find(k);
		if (it == s_bridgeBodies.end() && (within(lx, lz, 2) || within(tx, tz, 1))) {
			VertexList verts;
			IndexedTriangleList tris;
			for (size_t i = 0; i < b.xyz.size(); i += 3)
				verts.push_back(Float3(b.xyz[i] - b.min[0], b.xyz[i + 1], b.xyz[i + 2] - b.min[2]));
			for (uint32 q = 0; q < uint32(verts.size()); q += 4) {
				tris.push_back(IndexedTriangle(q, q + 1, q + 2));
				tris.push_back(IndexedTriangle(q, q + 2, q + 3));
			}
			s_bridgeBodies[k] = addStatic(MeshShapeSettings(verts, tris), RVec3(b.min[0], 0.0, b.min[2]), Quat::sIdentity(), b.surface);
		} else if (it != s_bridgeBodies.end() && !within(tx, tz, 3)) {
			simRemoveStatic(it->second);
			s_bridgeBodies.erase(it);
		}
	}
}

// simPlace, on the highest surface under below: a bridge's deck (worldTopHeight) or the ground.
static void place(float x, float z, float yawDeg, float below)
{
	const VehicleParams& p = s_params;
	// Sit the chassis on the slope under the four wheels, so the tyres land together.
	const float yaw = DegreesToRadians(yawDeg);
	const float fx = std::sin(yaw), fz = std::cos(yaw); // forward on the ground plane
	const float lx = fz, lz = -fx;                        // left
	auto ground = [&](float along, float across) {
		const float px = x + fx * along + lx * across, pz = z + fz * along + lz * across;
		const float terrain = simTerrainHeight(px, pz), top = worldTopHeight(px, pz);
		return top > terrain + 0.5f && top < below ? top : terrain;
	};
	const float rearAxleZ = p.frontAxleOffset - p.wheelbase, half = 0.5f * p.track;
	const float fl = ground(p.frontAxleOffset, half), fr = ground(p.frontAxleOffset, -half);
	const float rl = ground(rearAxleZ, half), rr = ground(rearAxleZ, -half);
	const Vec3 forwardAxis = Vec3(fx * p.wheelbase, 0.5f * (fl + fr - rl - rr), fz * p.wheelbase).Normalized();
	const Vec3 leftAxis0 = Vec3(lx * p.track, 0.5f * (fl + rl - fr - rr), lz * p.track).Normalized();
	const Vec3 up = forwardAxis.Cross(leftAxis0).Normalized();
	const Vec3 left = up.Cross(forwardAxis);
	const Quat rot = Mat44(Vec4(left, 0), Vec4(up, 0), Vec4(forwardAxis, 0), Vec4(0, 0, 0, 1)).GetQuaternion();
	// The wheels' plane passes through their mean height midway between the axles; the body
	// centre sits ride height above that plane, plus a little drop.
	const float midAlong = 0.5f * (p.frontAxleOffset + rearAxleZ);
	const RVec3 mid(x + fx * midAlong, 0.25f * (fl + fr + rl + rr), z + fz * midAlong);
	const RVec3 pos = mid - forwardAxis * midAlong + up * (p.bodyCentreHeight + 0.1f);

	BodyInterface& bodies = s_physics->GetBodyInterfaceNoLock();
	const RMat44 frame = RMat44::sRotationTranslation(rot, pos);
	bodies.SetPositionAndRotation(s_chassis->GetID(), pos, rot, EActivation::Activate);
	bodies.SetLinearAndAngularVelocity(s_chassis->GetID(), Vec3::sZero(), Vec3::sZero());
	for (const Axle& axle : s_axles) {
		if (axle.independent) {
			for (int side = 0; side < 2; ++side) {
				const float x = (side == 0 ? 0.5f : -0.5f) * p.track;
				bodies.SetPositionAndRotation(axle.hubs[side]->GetID(), frame * Vec3(x, axle.rideY, axle.z), rot, EActivation::Activate);
				bodies.SetLinearAndAngularVelocity(axle.hubs[side]->GetID(), Vec3::sZero(), Vec3::sZero());
			}
			continue;
		}
		for (const Body* body : {axle.body, axle.carrier}) {
			bodies.SetPositionAndRotation(body->GetID(), frame * Vec3(0.0f, axle.rideY, axle.z), rot, EActivation::Activate);
			bodies.SetLinearAndAngularVelocity(body->GetID(), Vec3::sZero(), Vec3::sZero());
		}
	}
	// Stop the drivetrain too, or spinning wheels drive the truck off after the reset.
	for (WheelState& w : s_wheels)
		w.omega = w.u = w.v = w.tcLevel = 0.0f;
	s_engineOmega = p.idleRpm * 2.0f * JPH_PI / 60.0f;
	s_boost = 0.0f;
	s_clutchTorque = 0.0f;
	s_clutch = s_clutchLift = 0.0f;
	s_engineOn = s_engineRunning = true;
	s_stalled = false;
	s_gear = 0; // neutral, so it lands without driving off
	s_shiftTimer = s_shiftDemand = 0.0f;
	s_gearDwell = 1e9f;
	s_lastShift = 0;
}

static int s_placements;

int simPlacements()
{
	return s_placements;
}

void simPlace(float x, float z, float yawDeg)
{
	++s_placements;
	// Every drop (the map's double-click, OFFROAD_EVENTS, a respawn) lands inside the play area: from outside, 20 m in
	// past the nearest point of its edge.
	if (float nx, nz, d = worldPlayEdge(x, z, &nx, &nz); d < 0.0f) {
		const float dx = (nx - x) / -d, dz = (nz - z) / -d;
		std::fprintf(stderr, "sim: (%.0f, %.0f) is %.0f m outside the play area, placed at (%.0f, %.0f)\n", x, z, -d,
			nx + 20.0f * dx, nz + 20.0f * dz);
		x = nx + 20.0f * dx;
		z = nz + 20.0f * dz;
	}
	place(x, z, yawDeg, FLT_MAX);
}

void simLaunch(float speed)
{
	BodyInterface& bodies = s_physics->GetBodyInterfaceNoLock();
	const Vec3 velocity = s_chassis->GetWorldTransform().GetAxisZ() * speed;
	bodies.SetLinearAndAngularVelocity(s_chassis->GetID(), velocity, Vec3::sZero());
	for (const Axle& axle : s_axles) {
		if (axle.independent) {
			for (int side = 0; side < 2; ++side)
				bodies.SetLinearAndAngularVelocity(axle.hubs[side]->GetID(), velocity, Vec3::sZero());
		} else {
			bodies.SetLinearAndAngularVelocity(axle.body->GetID(), velocity, Vec3::sZero());
			bodies.SetLinearAndAngularVelocity(axle.carrier->GetID(), velocity, Vec3::sZero());
		}
	}
	for (WheelState& w : s_wheels)
		w.omega = speed / s_params.wheelRadius;
	// The highest gear that keeps the engine well off idle; the box takes it from there.
	constexpr float kRpm = 60.0f / (2.0f * JPH_PI);
	if (!s_manual)
		for (int g = s_params.gearCount; g >= 1; --g) {
			s_gear = g;
			if (speed / s_params.wheelRadius * totalRatio() * kRpm > 1.8f * s_params.idleRpm)
				break;
		}
	s_engineOmega = std::max(speed / s_params.wheelRadius * totalRatio(), s_params.idleRpm / kRpm);
	s_shiftTimer = s_shiftDemand = 0.0f;
	s_gearDwell = 1e9f;
	s_lastShift = 0;
}

void simRecover()
{
	const RMat44 chassis = s_chassis->GetWorldTransform();
	const Vec3 fwd = chassis.GetAxisZ();
	const RVec3 pos = chassis.GetTranslation();
	// On whatever it was on: a bridge's deck, or the road under it.
	place(float(pos.GetX()), float(pos.GetZ()), RadiansToDegrees(std::atan2(fwd.GetX(), fwd.GetZ())), float(pos.GetY()));
}

VehicleParams& simParams()
{
	return s_params;
}

void simApplyParams()
{
	// Springs and mass just changed, so rebuild and start from rest on the wheels where it stood.
	const RMat44 chassis = s_chassis->GetWorldTransform();
	const Vec3 fwd = chassis.GetAxisZ();
	const RVec3 pos = chassis.GetTranslation();
	destroyVehicle();
	createVehicle();
	if (controlsKey(s_params) != s_controlsFor) // another drivetrain or other aids: start it as it comes
		resetControls();
	for (auto& [key, t] : s_tiles)
		if (!t->body.IsInvalid())
			s_physics->GetBodyInterfaceNoLock().SetFriction(t->body, s_params.surfaceMu);
	// On whatever it was on: a bridge's deck, or the road under it.
	place(float(pos.GetX()), float(pos.GetZ()), RadiansToDegrees(std::atan2(fwd.GetX(), fwd.GetZ())), float(pos.GetY()));
}

// The vehicle file: kParams' scalars at their dotted paths, plus the arrays and words below. sound.json
// next to it is read in as its "sound" member.
static constexpr const char* kArrays[] = {"chassis.inertiaHalfExtents", "chassis.shapes", "suspension.axle.halfExtents",
	"engine.torqueCurve", "gearbox.gears", "sound.engine.cylinders", "sound.engine.type", "drivetrain.type",
	"drivetrain.frontLocker", "drivetrain.rearLocker", "aids.abs.mode", "aids.tractionControl.mode", "ecu.pedalMap",
	"ecu.idleRpm", "ecu.crawl", "ecu.speedLimitKmh", "suspension.front.type", "suspension.rear.type", "engine.fuel"};
static constexpr const char* kAidWords[] = {"none", "off", "on"}; // VehicleParams::Aid

static const Json& lookup(const Json& root, const char* path)
{
	const Json* j = &root;
	for (const char* dot; (dot = std::strchr(path, '.')); path = dot + 1)
		j = &(*j)[std::string(path, dot).c_str()];
	return (*j)[path];
}

static void warnUnknown(const Json& object, const std::string& prefix, const char* file)
{
	for (const Json& item : object.items) {
		const std::string at = prefix + item.key;
		bool known = at == "name" || at == "model";
		for (const ParamInfo& info : kParams)
			known |= at == info.path || (prefix.empty() && info.legacy && at == info.legacy);
		for (const char* array : kArrays)
			known |= at == array;
		if (!known && item.type == Json::kObject)
			warnUnknown(item, at + ".", file);
		else if (!known)
			std::fprintf(stderr, "%s: unknown key %s\n", file, at.c_str());
	}
}

// Numbers only, all present; false (and a warning) otherwise.
static bool readNumbers(const Json& j, float* out, size_t count, const char* file, const char* what)
{
	bool ok = j.type == Json::kArray && j.items.size() == count;
	for (size_t i = 0; ok && i < count; ++i)
		ok = j[i].type == Json::kNumber && std::isfinite(j[i].number);
	if (!ok) {
		std::fprintf(stderr, "%s: %s wants %zu numbers\n", file, what, count);
		return false;
	}
	for (size_t i = 0; i < count; ++i)
		out[i] = float(j[i].number);
	return true;
}

static void readBox(const Json& root, const char* path, float out[3], const char* file)
{
	float box[3];
	if (lookup(root, path).type != Json::kNull && readNumbers(lookup(root, path), box, 3, file, path))
		for (int i = 0; i < 3; ++i)
			out[i] = std::clamp(box[i], 0.01f, 5.0f);
}

// [x, y] points, x rising, y 0..maxY, into a VehicleParams curve. All of it or none.
static bool readCurve(const Json& curve, float (*out)[2], int& count, float maxY, const char* file, const char* what)
{
	float points[VehicleParams::kMaxCurvePoints][2];
	const int n = int(curve.items.size());
	bool ok = curve.type == Json::kArray && n >= 2 && n <= VehicleParams::kMaxCurvePoints;
	for (int i = 0; ok && i < n; ++i)
		ok = readNumbers(curve[i], points[i], 2, file, what) && points[i][1] >= 0.0f && points[i][1] <= maxY
			&& (i == 0 || points[i][0] > points[i - 1][0]);
	if (ok) {
		std::copy(&points[0][0], &points[0][0] + 2 * n, &out[0][0]);
		std::fill(&out[0][0] + 2 * n, &out[0][0] + 2 * VehicleParams::kMaxCurvePoints, 0.0f);
		count = n;
	}
	return ok;
}

// A straight pedal map: demand = pedal.
static void straightPedal(VehicleParams& p, int range)
{
	std::fill(&p.pedalMap[range][0][0], &p.pedalMap[range][0][0] + 2 * VehicleParams::kMaxCurvePoints, 0.0f);
	p.pedalMap[range][1][0] = p.pedalMap[range][1][1] = 1.0f;
	p.pedalPoints[range] = 2;
}

// The "ecu" block, all of it: what it leaves out isn't fitted (straight pedal, no crawl, no limiter),
// and without the block the engine is mechanical.
static void readEcu(const Json& root, VehicleParams& p, const char* path)
{
	const Json& ecu = root["ecu"];
	p.ecu = ecu.type == Json::kObject;
	straightPedal(p, 0);
	straightPedal(p, 1);
	p.crawlRpm = 0.0f;
	p.crawlRanges = 3;
	p.crawlGears = 0;
	p.crawlMoving = false;
	p.speedLimitKmh = 0.0f;
	if (!p.ecu)
		return;
	// pedalMap: one curve, or {"high": [...], "low": [...]} by transfer range; [pedal, demand], ending at [1, 1].
	for (int r = 0; r < 2 && ecu["pedalMap"].type != Json::kNull; ++r) {
		const Json& map = ecu["pedalMap"].type == Json::kObject ? ecu["pedalMap"][r ? "low" : "high"] : ecu["pedalMap"];
		if (!readCurve(map, p.pedalMap[r], p.pedalPoints[r], 1.0f, path, "ecu.pedalMap point") || p.pedalMap[r][0][0] < 0.0f
			|| p.pedalMap[r][p.pedalPoints[r] - 1][0] != 1.0f || p.pedalMap[r][p.pedalPoints[r] - 1][1] != 1.0f) {
			std::fprintf(stderr, "%s: ecu.pedalMap wants [pedal, demand] 0..1 points, pedal rising, ending at [1, 1]"
				" (or {\"high\": ..., \"low\": ...}); straight\n", path);
			straightPedal(p, r);
		}
	}
	if (const Json& idle = ecu["idleRpm"]; idle.type == Json::kNumber)
		p.idleRpm = std::clamp(float(idle.number), 400.0f, 1500.0f);
	if (const Json& limit = ecu["speedLimitKmh"]; limit.type == Json::kNumber)
		p.speedLimitKmh = std::clamp(float(limit.number), 0.0f, 300.0f);
	// crawl: {"range": "low" or "high" (omitted: both), "gears": [1, "R"], "rpm": 1100, "moving": true}
	if (const Json& crawl = ecu["crawl"]; crawl.type == Json::kObject) {
		p.crawlRpm = crawl["rpm"].type == Json::kNumber ? std::clamp(float(crawl["rpm"].number), 400.0f, 3000.0f) : 0.0f;
		p.crawlRanges = crawl["range"].is("low") ? 2 : crawl["range"].is("high") ? 1 : 3;
		for (const Json& gear : crawl["gears"].items)
			if (gear.is("R"))
				p.crawlGears |= 1;
			else if (gear.type == Json::kNumber && gear.number >= 1 && gear.number <= VehicleParams::kMaxGears)
				p.crawlGears |= uint16_t(1 << int(gear.number));
		p.crawlMoving = crawl["moving"].type == Json::kBool && crawl["moving"].number != 0.0;
		if (p.crawlRpm == 0.0f || p.crawlGears == 0) {
			std::fprintf(stderr, "%s: ecu.crawl wants an rpm and gears, e.g. [1, \"R\"]; no crawl\n", path);
			p.crawlRpm = 0.0f;
		}
	}
}

bool simLoadParams(const char* path)
{
	std::ifstream file(path);
	if (!file)
		return false;
	std::stringstream buffer;
	buffer << file.rdbuf();
	Json root = Json::parse(buffer.str());
	if (root.type != Json::kObject) {
		std::fprintf(stderr, "%s: not a JSON object, ignored\n", path);
		return false;
	}
	if (root["sound"].type != Json::kNull)
		std::fprintf(stderr, "%s: sound belongs in sound.json next to it; ignored\n", path);
	std::erase_if(root.items, [](const Json& j) { return j.key == "sound"; });
	warnUnknown(root, "", path);
	// The sound, if the vehicle has a sound.json; without one it keeps what it had (defaults, from the panel).
	const std::string soundPath = (std::filesystem::path(path).parent_path() / "sound.json").string();
	if (std::ifstream soundFile(soundPath); soundFile) {
		std::stringstream text;
		text << soundFile.rdbuf();
		Json sound = Json::parse(text.str());
		if (sound.type == Json::kObject) {
			warnUnknown(sound, "sound.", soundPath.c_str());
			sound.key = "sound";
			root.items.push_back(std::move(sound));
		} else {
			std::fprintf(stderr, "%s: not a JSON object, ignored\n", soundPath.c_str());
		}
	}
	VehicleParams& p = s_params;
	if (root["name"].type == Json::kString)
		std::strncpy(p.name, root["name"].str(), sizeof(p.name) - 1);
	if (root["model"].type == Json::kString)
		std::strncpy(p.model, root["model"].str(), sizeof(p.model) - 1);
	bool legacy = false;
	for (const ParamInfo& info : kParams) {
		const Json* j = &lookup(root, info.path);
		if (j->type == Json::kNull && info.legacy && root[info.legacy].type != Json::kNull) {
			j = &root[info.legacy];
			legacy = true;
		}
		if (j->type == Json::kNull)
			continue;
		const float value = j->type == Json::kNumber ? float(j->number) : NAN;
		if (!std::isfinite(value)) {
			std::fprintf(stderr, "%s: %s is not a number\n", path, info.path);
			continue;
		}
		if (value < info.min || value > info.max)
			std::fprintf(stderr, "%s: %s = %g clamped to [%g, %g]\n", path, info.path, value, info.min, info.max);
		paramRef(p, info) = std::clamp(value, info.min, info.max);
	}
	if (lookup(root, "gearbox.shiftUpLightRpm").type == Json::kNull) // not the last vehicle's
		p.shiftUpLightRpm = 0.0f;
	if (legacy)
		std::fprintf(stderr, "%s: old flat params file, read anyway; saving writes the grouped form\n", path);
	readBox(root, "chassis.inertiaHalfExtents", p.halfExtents, path);
	readBox(root, "suspension.axle.halfExtents", p.axleHalfExtents, path);
	// Collider boxes: centre, halfExtents and an optional rotation each. All of them or none.
	if (const Json& shapes = root["chassis"]["shapes"]; shapes.type != Json::kNull) {
		BodyShape boxes[VehicleParams::kMaxShapes] = {};
		const int n = int(shapes.items.size());
		bool ok = n >= 1 && n <= VehicleParams::kMaxShapes;
		for (int i = 0; ok && i < n; ++i) {
			BodyShape& b = boxes[i];
			ok = readNumbers(shapes[i]["centre"], b.centre, 3, path, "chassis.shapes centre")
				&& readNumbers(shapes[i]["halfExtents"], b.halfExtents, 3, path, "chassis.shapes halfExtents")
				&& (shapes[i]["rotation"].type == Json::kNull
					|| readNumbers(shapes[i]["rotation"], b.rotation, 3, path, "chassis.shapes rotation"));
			for (int k = 0; ok && k < 3; ++k)
				ok = b.halfExtents[k] > 0.0f && std::abs(b.centre[k]) < 10.0f;
		}
		if (ok) {
			std::copy(std::begin(boxes), std::end(boxes), p.shapes);
			p.shapeCount = n;
		} else {
			std::fprintf(stderr, "%s: chassis.shapes wants 1-%d boxes of centre, positive halfExtents and an optional"
				" rotation; ignored\n", path, VehicleParams::kMaxShapes);
		}
	}

	// Torque curve: [rpm, fraction of peak] pairs, rpm rising. All of it or none.
	if (const Json& curve = root["engine"]["torqueCurve"]; curve.type != Json::kNull
		&& !readCurve(curve, p.torqueCurve, p.curvePoints, 1.5f, path, "engine.torqueCurve point"))
		std::fprintf(stderr, "%s: engine.torqueCurve wants 2-%d [rpm, 0..1.5] points, rpm rising; ignored\n", path,
			VehicleParams::kMaxCurvePoints);
	readEcu(root, p, path);
	// Gears: 1-10 forward ratios, positive and falling.
	if (const Json& gears = root["gearbox"]["gears"]; gears.type != Json::kNull) {
		float ratios[VehicleParams::kMaxGears] = {};
		const int n = int(gears.items.size());
		bool ok = n >= 1 && n <= VehicleParams::kMaxGears && readNumbers(gears, ratios, size_t(n), path, "gearbox.gears");
		for (int i = 0; ok && i < n; ++i)
			ok = ratios[i] > 0.0f && (i == 0 || ratios[i] < ratios[i - 1]);
		if (ok) {
			std::copy(std::begin(ratios), std::end(ratios), p.gears);
			p.gearCount = n;
		} else {
			std::fprintf(stderr, "%s: gearbox.gears wants 1-%d ratios, positive and falling; ignored\n", path,
				VehicleParams::kMaxGears);
		}
	}
	// Engine sound: "cylinders" holds each one's strike level, so its length is the cylinder count.
	if (!lookup(root, "sound.engine.type").is("synth") && lookup(root, "sound.engine.type").type != Json::kNull)
		std::fprintf(stderr, "%s: sound.engine.type: only \"synth\" so far\n", path);
	if (const Json& cylinders = lookup(root, "sound.engine.cylinders"); cylinders.type != Json::kNull) {
		float levels[EngineSound::kMaxCylinders] = {};
		const int n = int(cylinders.items.size());
		if (n >= 1 && n <= EngineSound::kMaxCylinders && readNumbers(cylinders, levels, size_t(n), path, "sound.engine.cylinders")) {
			for (float& level : levels)
				level = std::clamp(level, 0.0f, 3.0f);
			std::copy(std::begin(levels), std::end(levels), p.sound.cylinderLevels);
			p.sound.cylinders = n;
		} else {
			std::fprintf(stderr, "%s: sound.engine.cylinders wants 1-%d strike levels; ignored\n", path, EngineSound::kMaxCylinders);
		}
	}
	if (const Json& fuel = lookup(root, "engine.fuel"); fuel.is("petrol") || fuel.is("diesel"))
		p.petrol = fuel.is("petrol");
	else if (fuel.type != Json::kNull)
		std::fprintf(stderr, "%s: engine.fuel wants \"petrol\" or \"diesel\"; ignored\n", path);
	// Suspension per axle, as words.
	for (int a = 0; a < 2; ++a) {
		const char* key = a ? "suspension.rear.type" : "suspension.front.type";
		if (const Json& type = lookup(root, key); type.is("solidAxle") || type.is("independent"))
			p.independent[a] = type.is("independent");
		else if (type.type != Json::kNull)
			std::fprintf(stderr, "%s: %s wants \"solidAxle\" or \"independent\"; ignored\n", path, key);
	}
	// Drivetrain type, lockers fitted, and the aids as words.
	if (const Json& type = lookup(root, "drivetrain.type"); type.is("permanent") || type.is("partTime") || type.is("fwd")) {
		p.partTime = type.is("partTime");
		p.fwd = type.is("fwd");
	} else if (type.type != Json::kNull) {
		std::fprintf(stderr, "%s: drivetrain.type wants \"permanent\", \"partTime\" or \"fwd\"; ignored\n", path);
	}
	for (auto [key, fitted] : {std::pair{"drivetrain.frontLocker", &p.frontLocker}, {"drivetrain.rearLocker", &p.rearLocker}}) {
		if (const Json& j = lookup(root, key); j.type == Json::kBool)
			*fitted = j.number != 0.0;
		else if (j.type != Json::kNull)
			std::fprintf(stderr, "%s: %s wants true or false; ignored\n", path, key);
	}
	for (auto [key, aid] : {std::pair{"aids.abs.mode", &p.absAid}, {"aids.tractionControl.mode", &p.tcAid}}) {
		const Json& j = lookup(root, key);
		int k = 0;
		while (k < 3 && !j.is(kAidWords[k]))
			++k;
		if (k < 3)
			*aid = VehicleParams::Aid(k);
		else if (j.type != Json::kNull)
			std::fprintf(stderr, "%s: %s wants \"on\", \"off\" or \"none\"; ignored\n", path, key);
	}
	if (p.cutRpm < p.idleRpm + 500.0f) {
		std::fprintf(stderr, "%s: engine.cutRpm %g too close to idleRpm %g, raised\n", path, p.cutRpm, p.idleRpm);
		p.cutRpm = p.idleRpm + 500.0f;
	}
	return true;
}

static Json& member(Json& object, const char* path)
{
	Json* j = &object;
	for (const char* p = path;;) {
		const char* dot = std::strchr(p, '.');
		const std::string key = dot ? std::string(p, dot) : std::string(p);
		j->type = Json::kObject;
		auto it = std::find_if(j->items.begin(), j->items.end(), [&](const Json& item) { return item.key == key; });
		if (it == j->items.end()) {
			j->items.emplace_back();
			j->items.back().key = key;
			it = j->items.end() - 1;
		}
		j = &*it;
		if (!dot)
			return *j;
		p = dot + 1;
	}
}

static void setNumbers(Json& j, const float* values, int count)
{
	j.type = Json::kArray;
	for (int i = 0; i < count; ++i) {
		j.items.emplace_back();
		j.items.back().type = Json::kNumber;
		j.items.back().number = values[i];
	}
}

// Objects one member a line, arrays on one line; an array of objects has one object a line.
static void writeJson(FILE* f, const Json& j, int indent, bool oneLine = false)
{
	if (j.type == Json::kNumber) {
		// Short for the values people type, but exact for slider values that need all 9 digits.
		const float value = float(j.number);
		char text[32];
		std::snprintf(text, sizeof(text), "%.7g", value);
		if (std::strtof(text, nullptr) != value)
			std::snprintf(text, sizeof(text), "%.9g", value);
		std::fputs(text, f);
	} else if (j.type == Json::kString) {
		std::fprintf(f, "\"%s\"", j.string.c_str());
	} else if (j.type == Json::kBool) {
		std::fputs(j.number != 0.0 ? "true" : "false", f);
	} else if (j.type == Json::kArray && !j.items.empty() && j.items[0].type == Json::kObject) {
		std::fputs("[\n", f);
		for (size_t i = 0; i < j.items.size(); ++i) {
			std::fprintf(f, "%*s", indent + 2, "");
			writeJson(f, j.items[i], indent + 2, true);
			std::fputs(i + 1 < j.items.size() ? ",\n" : "\n", f);
		}
		std::fprintf(f, "%*s]", indent, "");
	} else if (j.type == Json::kArray) {
		std::fputc('[', f);
		for (size_t i = 0; i < j.items.size(); ++i) {
			std::fputs(i ? ", " : "", f);
			writeJson(f, j.items[i], indent);
		}
		std::fputc(']', f);
	} else if (j.type == Json::kObject && oneLine) {
		std::fputc('{', f);
		for (size_t i = 0; i < j.items.size(); ++i) {
			std::fprintf(f, "%s\"%s\": ", i ? ", " : "", j.items[i].key.c_str());
			writeJson(f, j.items[i], indent, true);
		}
		std::fputc('}', f);
	} else if (j.type == Json::kObject) {
		std::fputs("{\n", f);
		for (size_t i = 0; i < j.items.size(); ++i) {
			std::fprintf(f, "%*s\"%s\": ", indent + 2, "", j.items[i].key.c_str());
			writeJson(f, j.items[i], indent + 2);
			std::fputs(i + 1 < j.items.size() ? ",\n" : "\n", f);
		}
		std::fprintf(f, "%*s}", indent, "");
	}
}

bool simSaveParams(const char* path)
{
	VehicleParams& p = s_params;
	Json root;
	member(root, "name").type = Json::kString;
	member(root, "name").string = p.name;
	member(root, "model").type = Json::kString;
	member(root, "model").string = p.model;
	// What isn't a kParams scalar goes in ahead of the scalar it comes before in the file; the rest
	// lands at the end of its object.
	static constexpr std::pair<const char*, const char*> kBefore[] = {{"chassis.inertiaHalfExtents", "chassis.dragArea"},
		{"engine.torqueCurve", "engine.idleRpm"}, {"ecu", "gearbox.reverse"}, {"gearbox.gears", "gearbox.reverse"},
		{"drivetrain.type", "drivetrain.efficiency"}, {"aids.abs.mode", "aids.abs.slip"},
		{"aids.tractionControl.mode", "aids.tractionControl.slip"}};
	for (const ParamInfo& info : kParams) {
		for (auto [key, before] : kBefore)
			if (std::strcmp(before, info.path) == 0)
				member(root, key);
		Json& j = member(root, info.path);
		j.type = Json::kNumber;
		j.number = paramRef(p, info);
	}
	setNumbers(member(root, "chassis.inertiaHalfExtents"), p.halfExtents, 3);
	Json& shapes = member(root, "chassis.shapes");
	shapes.type = Json::kArray;
	shapes.items.resize(size_t(p.shapeCount));
	for (int i = 0; i < p.shapeCount; ++i) {
		const BodyShape& b = p.shapes[i];
		setNumbers(member(shapes.items[size_t(i)], "centre"), b.centre, 3);
		setNumbers(member(shapes.items[size_t(i)], "halfExtents"), b.halfExtents, 3);
		if (b.rotation[0] != 0.0f || b.rotation[1] != 0.0f || b.rotation[2] != 0.0f)
			setNumbers(member(shapes.items[size_t(i)], "rotation"), b.rotation, 3);
	}
	setNumbers(member(root, "suspension.axle.halfExtents"), p.axleHalfExtents, 3);
	Json& curve = member(root, "engine.torqueCurve");
	curve.type = Json::kArray;
	curve.items.resize(size_t(p.curvePoints));
	for (int i = 0; i < p.curvePoints; ++i)
		setNumbers(curve.items[size_t(i)], p.torqueCurve[i], 2);
	setNumbers(member(root, "gearbox.gears"), p.gears, p.gearCount);
	setNumbers(member(root, "sound.engine.cylinders"), p.sound.cylinderLevels, p.sound.cylinders);
	Json& engine = member(root, "sound.engine");
	member(engine, "type").type = Json::kString;
	member(engine, "type").string = "synth"; // the only kind so far
	std::rotate(engine.items.begin(), engine.items.end() - 1, engine.items.end()); // type first
	member(root, "aids.abs.mode").type = Json::kString;
	member(root, "aids.abs.mode").string = kAidWords[p.absAid];
	member(root, "aids.tractionControl.mode").type = Json::kString;
	member(root, "aids.tractionControl.mode").string = kAidWords[p.tcAid];
	for (int a = 0; a < 2; ++a) {
		Json& axle = member(root, a ? "suspension.rear" : "suspension.front");
		member(axle, "type").type = Json::kString;
		member(axle, "type").string = p.independent[a] ? "independent" : "solidAxle";
		std::rotate(axle.items.begin(), axle.items.end() - 1, axle.items.end()); // type first
	}
	member(root, "engine.fuel").type = Json::kString;
	member(root, "engine.fuel").string = p.petrol ? "petrol" : "diesel";
	Json& drivetrain = member(root, "drivetrain");
	member(drivetrain, "type").type = Json::kString;
	member(drivetrain, "type").string = p.fwd ? "fwd" : p.partTime ? "partTime" : "permanent";
	member(drivetrain, "frontLocker").type = Json::kBool;
	member(drivetrain, "frontLocker").number = p.frontLocker;
	member(drivetrain, "rearLocker").type = Json::kBool;
	member(drivetrain, "rearLocker").number = p.rearLocker;
	if (!p.ecu)
		std::erase_if(root.items, [](const Json& j) { return j.key == "ecu"; });
	else { // idle moves into it
		Json& engineBlock = member(root, "engine");
		std::erase_if(engineBlock.items, [](const Json& j) { return j.key == "idleRpm"; });
		Json& ecu = member(root, "ecu");
		Json& map = member(ecu, "pedalMap");
		const bool oneMap = p.pedalPoints[0] == p.pedalPoints[1]
			&& std::equal(&p.pedalMap[0][0][0], &p.pedalMap[0][0][0] + 2 * p.pedalPoints[0], &p.pedalMap[1][0][0]);
		for (int r = 0; r < (oneMap ? 1 : 2); ++r) {
			Json& curve = oneMap ? map : member(map, r ? "low" : "high");
			curve.type = Json::kArray;
			curve.items.resize(size_t(p.pedalPoints[r]));
			for (int i = 0; i < p.pedalPoints[r]; ++i)
				setNumbers(curve.items[size_t(i)], p.pedalMap[r][i], 2);
		}
		member(ecu, "idleRpm").type = Json::kNumber;
		member(ecu, "idleRpm").number = p.idleRpm;
		if (p.crawlRpm > 0.0f) {
			Json& crawl = member(ecu, "crawl");
			if (p.crawlRanges != 3) {
				member(crawl, "range").type = Json::kString;
				member(crawl, "range").string = p.crawlRanges == 2 ? "low" : "high";
			}
			Json& gears = member(crawl, "gears");
			gears.type = Json::kArray;
			for (int g = 1; g <= VehicleParams::kMaxGears + 1; ++g) // reverse (bit 0) last
				if (p.crawlGears >> (g % (VehicleParams::kMaxGears + 1)) & 1) {
					gears.items.emplace_back();
					gears.items.back().type = g <= VehicleParams::kMaxGears ? Json::kNumber : Json::kString;
					gears.items.back().number = g;
					gears.items.back().string = "R";
				}
			member(crawl, "rpm").type = Json::kNumber;
			member(crawl, "rpm").number = p.crawlRpm;
			member(crawl, "moving").type = Json::kBool;
			member(crawl, "moving").number = p.crawlMoving;
		}
		if (p.speedLimitKmh > 0.0f) {
			member(ecu, "speedLimitKmh").type = Json::kNumber;
			member(ecu, "speedLimitKmh").number = p.speedLimitKmh;
		}
	}

	// The sound goes in sound.json next to it, the rest here.
	const auto sound = std::find_if(root.items.begin(), root.items.end(), [](const Json& j) { return j.key == "sound"; });
	Json soundRoot = std::move(*sound);
	root.items.erase(sound);
	const std::string soundPath = (std::filesystem::path(path).parent_path() / "sound.json").string();
	for (auto [file, json] : {std::pair{path, &root}, {soundPath.c_str(), &soundRoot}}) {
		FILE* f = std::fopen(file, "w");
		if (!f)
			return false;
		writeJson(f, *json, 0);
		std::fputc('\n', f);
		if (std::fclose(f) != 0)
			return false;
	}
	return true;
}

float simTerrainHeight(float x, float z)
{
	// Bilinear on the tile's 1 m grid, so it agrees with the collision mesh; the function itself
	// where nothing is resident (camera, scenery placement far from the truck).
	const auto it = s_tiles.find(tileKey(tileIndex(x), tileIndex(z)));
	if (it == s_tiles.end() || it->second->state.load(std::memory_order_acquire) != 2)
		return worldHeight(x, z);
	const Tile& t = *it->second;
	const float fx = std::min(x - float(t.tx) * kLeafSize, kLeafSize - 0.001f);
	const float fz = std::min(z - float(t.tz) * kLeafSize, kLeafSize - 0.001f);
	const int ix = int(fx), iz = int(fz);
	const float tx = fx - float(ix), tz = fz - float(iz);
	auto h = [&](int px, int pz) { return t.heights[size_t(pz) * kTileSamples + px]; };
	return (h(ix, iz) * (1 - tx) + h(ix + 1, iz) * tx) * (1 - tz)
		+ (h(ix, iz + 1) * (1 - tx) + h(ix + 1, iz + 1) * tx) * tz;
}

static float articulation(int a)
{
	if (s_axles[a].independent) { // the wheels' travel difference as an angle across the track
		const float left = s_wheels[2 * a].travel, right = s_wheels[2 * a + 1].travel;
		return RadiansToDegrees(std::atan2(left - right, s_params.track));
	}
	const Vec3 across = s_axles[a].chassis->GetWorldTransform().Multiply3x3Transposed(
		s_axles[a].body->GetWorldTransform().GetAxisX());
	return RadiansToDegrees(std::atan2(across.GetY(), across.GetX()));
}

SimStatus simStatus()
{
	const bool locked = s_frontLocked || s_rearLocked; // switches ABS and TC off
	return {forwardSpeed() * 3.6f, s_engineOmega * 60.0f / (2.0f * JPH_PI), s_gear, s_lowRange, s_centreDiffLocked,
		{articulation(0), articulation(1)}, s_manual, s_clutch, s_drivelineRpm, s_abs && !locked, s_tractionControl && !locked,
		s_absActive, s_tcActive, s_handBrake, s_tyrePressure, s_throttle, s_brake, int(s_tiles.size()), s_tileStalls, s_chassisContacts,
		s_axleContacts, s_params.partTime, s_frontLocked, s_rearLocked, s_engineOn, s_engineRunning, s_flooded, s_stalled, s_waterDepth, float(s_fuel), s_fuelRate, s_crawl, s_odometer};
}

WheelTelemetry simWheelTelemetry(int wheel)
{
	const WheelState& w = s_wheels[wheel];
	return {w.contact, w.fz, w.kappa, RadiansToDegrees(w.alpha), w.fx * s_params.wheelRadius, w.travel,
		w.omega * s_params.wheelRadius, w.hubSpeed, w.surface, w.sinkage, w.rut, w.newSinkage, {w.offset[0], w.offset[1], w.offset[2]}, w.peakLateral,
		s_tyres[wheel].pressure, float(s_tyres[wheel].tread), float(kNewTread - s_tyres[wheel].tread), s_tyres[wheel].leak * 60.0f, s_tyres[wheel].sidewall, s_tyres[wheel].ruined};
}

// Float out: 1-2 mm steps at 30 km from the centre, below a pixel; the renderer draws relative to the eye.
static void storeTransform(RMat44Arg m, float out[16])
{
	m.GetRotation().StoreFloat4x4(reinterpret_cast<Float4*>(out));
	const RVec3 t = m.GetTranslation();
	out[12] = float(t.GetX());
	out[13] = float(t.GetY());
	out[14] = float(t.GetZ());
}

void simBodyTransform(float out[16])
{
	storeTransform(s_chassis->GetWorldTransform(), out);
}

void simConeTransform(uint32_t cone, float out[16])
{
	storeTransform(s_physics->GetBodyInterface().GetWorldTransform(BodyID(cone)), out);
}

void simBodyVelocity(float out[3])
{
	const Vec3 v = s_chassis->GetLinearVelocity();
	out[0] = v.GetX();
	out[1] = v.GetY();
	out[2] = v.GetZ();
}

void simWheelTransform(int wheel, float out[16])
{
	storeTransform(wheelFrame(wheel) * Mat44::sRotationX(s_wheels[wheel].angle), out);
}

void simAxleTransform(int axle, float out[16])
{
	// Independent: no housing; the body's frame at the axle line at ride height.
	const Axle& a = s_axles[axle];
	storeTransform(a.independent ? a.chassis->GetWorldTransform() * Mat44::sTranslation(Vec3(0.0f, a.rideY, a.z))
		: a.body->GetWorldTransform(), out);
}

// ---- on foot ----

namespace
{
	constexpr float kWalkerRadius = 0.3f, kWalkerHeight = 1.8f; // m: a capsule, feet to crown
	constexpr float kEyeStanding = 1.65f, kEyeCrouched = 1.05f; // m over the feet
	constexpr float kWalkSpeed = 1.5f, kRunSpeed = 5.5f, kCrouchSpeed = 0.7f; // m/s
	constexpr float kJumpSpeed = 3.8f;     // m/s up: ~0.7 m
	constexpr float kWadeDepth = 0.7f;     // m of water it won't walk into
	constexpr float kAcceleration = 12.0f; // m/s^2 on the ground, a quarter of it in the air
}
static Ref<CharacterVirtual> s_walker;
static float s_walkerEye = kEyeStanding;
static bool s_walkerJumpHeld;

// The ground's tiles round the walker: as round the truck, the 5 x 5 asked for and the 3 x 3 under it there now.
static void walkerTiles(float x, float z)
{
	const int tx = tileIndex(x), tz = tileIndex(z);
	if (tx != s_walkTx || tz != s_walkTz) {
		s_walkTx = tx, s_walkTz = tz;
		for (int j = -2; j <= 2; ++j)
			for (int i = -2; i <= 2; ++i)
				if (tileInMap(tx + i, tz + j))
					tileRequest(tx + i, tz + j);
	}
	BodyInterface& bodies = s_physics->GetBodyInterfaceNoLock();
	for (int j = -1; j <= 1; ++j)
		for (int i = -1; i <= 1; ++i) {
			if (!tileInMap(tx + i, tz + j))
				continue;
			Tile& t = tileRequest(tx + i, tz + j);
			int queued = 0;
			if (t.state.compare_exchange_strong(queued, 1)) {
				buildTile(t);
				++s_tileStalls;
			}
			while (t.state.load(std::memory_order_acquire) != 2)
				std::this_thread::yield();
			if (t.body.IsInvalid()) {
				BodyCreationSettings body(t.shape, RVec3(Real(t.tx) * kLeafSize, 0.0, Real(t.tz) * kLeafSize), Quat::sIdentity(),
					EMotionType::Static, Layers::kStatic);
				body.mFriction = s_params.surfaceMu;
				t.body = bodies.CreateAndAddBody(body, EActivation::DontActivate);
			}
		}
}

void simWalkerStart(float x, float z, float feet)
{
	simWalkerStop();
	walkerTiles(x, z);
	CharacterVirtualSettings settings;
	const float half = 0.5f * kWalkerHeight - kWalkerRadius;
	settings.mShape = RotatedTranslatedShapeSettings(Vec3(0.0f, half + kWalkerRadius, 0.0f), Quat::sIdentity(),
		new CapsuleShape(half, kWalkerRadius)).Create().Get();
	settings.mMaxSlopeAngle = DegreesToRadians(40.0f);
	settings.mSupportingVolume = Plane(Vec3::sAxisY(), -kWalkerRadius); // the lower sphere stands
	settings.mMass = 80.0f;
	const float y = std::max(feet, worldTopHeight(x, z)) + 0.05f;
	s_walker = new CharacterVirtual(&settings, RVec3(x, y, z), Quat::sIdentity(), 0, s_physics.get());
	s_walkerEye = kEyeStanding;
	s_walkerJumpHeld = false;
}

void simWalkerStop()
{
	s_walker = nullptr;
	s_walkTx = INT_MIN;
}

bool simWalkerActive()
{
	return s_walker != nullptr;
}

void simWalkerMove(float dt, float yaw, float forward, float right, bool run, bool crouch, bool jump)
{
	if (!s_walker || dt <= 0.0f)
		return;
	dt = std::min(dt, 0.05f);
	const RVec3 at = s_walker->GetPosition();
	walkerTiles(float(at.GetX()), float(at.GetZ()));
	// Where it wants to go, flat: forward along yaw, right 90 degrees clockwise of it seen from above.
	const float sy = std::sin(yaw), cy = std::cos(yaw);
	Vec3 wish(forward * sy - right * cy, 0.0f, forward * cy + right * sy);
	if (wish.LengthSq() > 1.0f)
		wish = wish.Normalized();
	const float speed = crouch ? kCrouchSpeed : run ? kRunSpeed : kWalkSpeed;
	wish *= speed;
	// Not into deep water or past the edge: what's ahead there stops the wish.
	const Vec3 ahead = wish.LengthSq() > 0.0f ? wish.Normalized() * 0.6f : Vec3::sZero();
	const float ax = float(at.GetX()) + ahead.GetX(), az = float(at.GetZ()) + ahead.GetZ();
	if (waterLevelAt(ax, az) - worldTopHeight(ax, az) > kWadeDepth || worldPlayEdge(ax, az) < 0.0f)
		wish = Vec3::sZero();

	const bool grounded = s_walker->GetGroundState() == CharacterBase::EGroundState::OnGround;
	Vec3 velocity = s_walker->GetLinearVelocity();
	Vec3 flat(velocity.GetX(), 0.0f, velocity.GetZ());
	const Vec3 change = wish - flat;
	const float most = kAcceleration * (grounded ? 1.0f : 0.25f) * dt;
	flat += change.Length() > most ? change.Normalized() * most : change;
	// Gravity only in the air: on the ground its push into a slope came back from the contacts as a slide downhill, carried
	// into the next frame's flat speed, and standing still on a gentle slope crept down it. Down a slope it stays on the
	// ground by the step down below.
	float up = velocity.GetY() - 9.81f * dt;
	if (grounded)
		up = jump && !s_walkerJumpHeld && !crouch ? kJumpSpeed : 0.0f;
	s_walkerJumpHeld = jump;
	s_walker->SetLinearVelocity(Vec3(flat.GetX(), up, flat.GetZ()));

	CharacterVirtual::ExtendedUpdateSettings update;
	update.mWalkStairsStepUp = Vec3(0.0f, 0.45f, 0.0f);   // a rock, a kerb, a stoep's step
	update.mStickToFloorStepDown = Vec3(0.0f, -0.5f, 0.0f); // down the slope without hopping
	s_walker->ExtendedUpdate(dt, Vec3(0.0f, -9.81f, 0.0f), update, s_physics->GetDefaultBroadPhaseLayerFilter(Layers::kWalker),
		s_physics->GetDefaultLayerFilter(Layers::kWalker), {}, {}, *s_tempAllocator);
	// Never under the ground (a tile swapped beneath it, a gap between colliders).
	RVec3 p = s_walker->GetPosition();
	const float ground = worldTopHeight(float(p.GetX()), float(p.GetZ()));
	if (float(p.GetY()) < ground - 0.3f)
		s_walker->SetPosition(RVec3(p.GetX(), ground, p.GetZ()));
	// Crouching lowers the eyes over a few tenths of a second.
	const float eye = crouch ? kEyeCrouched : kEyeStanding;
	s_walkerEye += (eye - s_walkerEye) * std::min(1.0f, 10.0f * dt);
}

void simWalkerPosition(float feet[3])
{
	const RVec3 p = s_walker ? s_walker->GetPosition() : RVec3::sZero();
	feet[0] = float(p.GetX()), feet[1] = float(p.GetY()), feet[2] = float(p.GetZ());
}

float simWalkerEyeHeight()
{
	return s_walkerEye;
}

float simWalkerSpeed()
{
	if (!s_walker)
		return 0.0f;
	const Vec3 v = s_walker->GetLinearVelocity();
	return std::sqrt(v.GetX() * v.GetX() + v.GetZ() * v.GetZ());
}
