#include "dust.h"
#include "audio.h"
#include "render.h"
#include "sim.h"
#include "world.h"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <vector>

namespace
{
	struct DustLook
	{
		float rate;         // puffs per m/s of wheelspin past 1; 60% of that per m/s of speed past 2
		float size0, size1; // m across, at birth and at death
		float life;         // s
		float alpha;
		float gravity;      // m/s^2: dust floats, mud clods drop
		uint8_t r, g, b;
		BillboardShape shape = kPuff;
	};
	// Water, after the surfaces: spray off the tyres, foam on the surface, drips off the body.
	enum { kSpray = kSurfaceCount, kMist, kWake, kDrip, kLookCount };
	// ponytail: no wind.
	constexpr DustLook kLooks[kLookCount] = {
		{10.0f, 0.5f, 3.5f, 2.8f, 0.45f, 0.2f, 0xa8, 0x90, 0x6c}, // dirt
		{0.0f, 0, 0, 0, 0, 0, 0, 0, 0},                           // rock: nothing to throw
		{5.0f, 0.4f, 2.6f, 2.2f, 0.35f, 0.3f, 0xa6, 0xa1, 0x94},  // gravel
		{6.0f, 0.15f, 0.45f, 0.9f, 0.85f, 9.0f, 0x4a, 0x3a, 0x2a}, // mud: clods
		{16.0f, 0.6f, 4.0f, 3.2f, 0.40f, 0.15f, 0xe0, 0xcf, 0xa0}, // sand
		{0.0f, 0, 0, 0, 0, 0, 0, 0, 0},                           // tarmac
		{5.0f, 0.4f, 2.6f, 2.2f, 0.35f, 0.3f, 0x9a, 0x94, 0x88},  // scree: gravel's, greyer
		{0.0f, 0.06f, 0.25f, 1.2f, 0.6f, 9.8f, 0xe4, 0xec, 0xee, kDrops}, // spray: drops arcing and falling back
		{0.0f, 0.25f, 1.0f, 0.8f, 0.15f, 6.0f, 0xec, 0xf0, 0xf2},         // the mist between them
		{0.0f, 0.5f, 2.6f, 3.5f, 0.3f, 0.0f, 0xe8, 0xee, 0xee, kFoam},   // foam: the bow wave's ring and the wake
		{0.0f, 0.12f, 0.12f, 0.8f, 0.9f, 9.8f, 0xe4, 0xec, 0xee, kDrops}, // drips
	};
	// Spray is small (little to fill), so more of it than dust; foam lies flat and spreads.
	constexpr float kMaxSprayRate = 120.0f, kMaxFoamRate = 24.0f;
	// ponytail: one water line for the whole truck, drying evenly (no sun, wind or panel by panel).
	constexpr float kDryTime = 90.0f; // s for a wet truck to dry in the sun
	constexpr float kDripTime = 4.0f; // s it drips for, out of the water
	constexpr size_t kMaxParticles = 4000;
	// Puffs per second per wheel at most: past it fewer, denser puffs make the same cloud. Each puff is
	// alpha blended into the 4x MSAA float target, and heavy sand spin (~200/s a wheel) cost 18 ms of GPU
	// on the Vega 20. ponytail: a rate cap, not a screen-area budget; a half-res particle target if
	// dust ever needs to be thicker.
	constexpr float kMaxRate = 40.0f;

	struct Particle
	{
		float pos[3], vel[3];
		float age;
		int surface;
		float shade, scale, lifeScale; // per puff, so the cloud looks lumpy rather than printed
		float alpha;                   // the look's, made denser when the rate is capped
		float floor;                   // gone once it falls below this (water drops back into the water)
	};
}

static std::vector<Particle> s_particles;
static float s_debt[kNumWheels];
static uint32_t s_seed = 0x2545f491u;
static float s_sprayDebt[kNumWheels], s_foamDebt[kNumWheels], s_bowDebt, s_dripDebt;
static bool s_wheelWet[kNumWheels];
// The truck's water line, m up its frame from the origin, and the seconds since it was last in the water.
static float s_wetLine = -FLT_MAX, s_dry = FLT_MAX;

static float random01()
{
	s_seed = s_seed * 1664525u + 1013904223u;
	return float(s_seed >> 8) / float(1u << 24);
}

void dustClear()
{
	s_particles.clear();
	std::fill(std::begin(s_debt), std::end(s_debt), 0.0f);
	std::fill(std::begin(s_wheelWet), std::end(s_wheelWet), false);
	s_wetLine = -FLT_MAX;
	s_dry = FLT_MAX;
}

static void emit(int look, const float pos[3], const float vel[3], float alpha, float floor)
{
	if (s_particles.size() >= kMaxParticles)
		return;
	if (look == kSpray && random01() < 0.15f) { // a share of the spray as mist: the sheet between the drops
		look = kMist;
		alpha = kLooks[kMist].alpha;
	}
	Particle p{};
	std::copy(pos, pos + 3, p.pos);
	std::copy(vel, vel + 3, p.vel);
	p.surface = look;
	p.shade = 0.9f + 0.15f * random01();
	p.scale = 0.7f + 0.6f * random01();
	p.lifeScale = 0.75f + 0.5f * random01();
	p.alpha = alpha;
	p.floor = floor;
	s_particles.push_back(p);
}

// Water (waterLevelAt): spray off each tyre in it by its speed and depth, a plume as it hits the water at
// speed, foam round where the truck cuts the surface that it leaves behind as a wake, and the wet line.
static void splashUpdate(float dt)
{
	float body[16], bodyVel[3];
	simBodyTransform(body);
	simBodyVelocity(bodyVel);
	const VehicleParams& params = simParams();
	const float* right = &body[0]; // +X is left in the body frame: the signs below come from where the wheel is
	const float* up = &body[4];
	const float* fwd = &body[8];
	// The body's collider boxes' bounds in its frame: the bumpers, sills and roof near enough.
	float lo[3] = {FLT_MAX, FLT_MAX, FLT_MAX}, hi[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
	for (int i = 0; i < params.shapeCount; ++i)
		for (int k = 0; k < 3; ++k) {
			lo[k] = std::min(lo[k], params.shapes[i].centre[k] - params.shapes[i].halfExtents[k]);
			hi[k] = std::max(hi[k], params.shapes[i].centre[k] + params.shapes[i].halfExtents[k]);
		}
	const float speed = std::abs(bodyVel[0] * fwd[0] + bodyVel[1] * fwd[1] + bodyVel[2] * fwd[2]);
	const float dir = bodyVel[0] * fwd[0] + bodyVel[2] * fwd[2] >= 0.0f ? 1.0f : -1.0f;
	float rush = 0.0f, burst = 0.0f; // for the sound
	for (int i = 0; i < kNumWheels; ++i) {
		float m[16];
		simWheelTransform(i, m);
		const float level = waterLevelAt(m[12], m[14]), r = params.wheelRadius;
		const float depth = std::clamp(level - (m[13] - r), 0.0f, 2.0f * r);
		const bool wet = depth > 0.03f, entered = wet && !s_wheelWet[i];
		s_wheelWet[i] = wet;
		if (!wet) {
			s_sprayDebt[i] = s_foamDebt[i] = 0.0f;
			continue;
		}
		const WheelTelemetry w = simWheelTelemetry(i);
		const float side = (m[12] - body[12]) * right[0] + (m[13] - body[13]) * right[1] + (m[14] - body[14]) * right[2] >= 0.0f ? 1.0f : -1.0f;
		const float tread = std::max(std::abs(w.wheelSpeed), std::abs(w.groundSpeed)); // what throws the water
		const float wade = std::min(depth / 0.3f, 1.0f);
		rush += tread * wade;
		auto at = [&](float across, float along, float* out) {
			for (int k = 0; k < 3; ++k)
				out[k] = m[12 + k] + right[k] * side * across + fwd[k] * along;
			out[1] = level + 0.03f;
		};
		// A sheet off the tyre: sideways and up off the front where it meets the water, a tail off the
		// back where the tread leaves it; both by the tread's speed.
		const float rate = 30.0f * tread * wade;
		s_sprayDebt[i] += dt * std::min(rate, kMaxSprayRate);
		const float alpha = 1.0f - std::pow(1.0f - kLooks[kSpray].alpha, std::max(1.0f, rate / kMaxSprayRate));
		for (; s_sprayDebt[i] >= 1.0f; s_sprayDebt[i] -= 1.0f) {
			const bool bow = random01() < 0.6f;
			float pos[3], vel[3];
			at(0.5f * params.wheelWidth * random01(), dir * (bow ? 0.8f : -0.8f) * r, pos);
			const float out = (bow ? 0.25f : 0.1f) + 0.2f * random01(), lift = 0.35f + 0.45f * random01();
			const float along = bow ? 0.3f * random01() : -0.2f - 0.3f * random01();
			for (int k = 0; k < 3; ++k)
				vel[k] = bodyVel[k] * (bow ? 0.8f : 0.3f) + tread * (right[k] * side * out + fwd[k] * dir * along) + (random01() - 0.5f) * 0.6f;
			vel[1] = std::min(tread * lift, 6.0f) + 0.5f * random01();
			emit(kSpray, pos, vel, alpha, level);
		}
		// Hitting the water at speed: a plume up and out, more the faster.
		if (entered && speed > 2.5f) {
			const int n = std::min(int(10.0f * speed), 120);
			burst += speed * float(n) / 120.0f;
			for (int j = 0; j < n; ++j) {
				float pos[3], vel[3];
				at(0.5f * params.wheelWidth * (random01() - 0.5f), dir * r * (random01() - 0.3f), pos);
				for (int k = 0; k < 3; ++k)
					vel[k] = bodyVel[k] * 0.5f + speed * (right[k] * side * (0.1f + 0.4f * random01()) + fwd[k] * dir * 0.2f * random01());
				vel[1] = std::min(speed * (0.4f + 0.5f * random01()), 8.0f);
				emit(kSpray, pos, vel, 0.6f, level);
			}
		}
		// Foam where the tyre cuts the surface, pushed out sideways: left behind, it's the wake's V.
		s_foamDebt[i] += dt * std::min(2.0f + 6.0f * speed * wade, kMaxFoamRate);
		for (; s_foamDebt[i] >= 1.0f; s_foamDebt[i] -= 1.0f) {
			float pos[3], vel[3];
			at(0.5f * params.wheelWidth + 0.2f * random01(), dir * r * (random01() - 0.5f), pos);
			for (int k = 0; k < 3; ++k)
				vel[k] = right[k] * side * (0.3f + 0.35f * speed) * (0.5f + random01()) + (random01() - 0.5f) * 0.4f;
			vel[1] = 0.0f;
			emit(kWake, pos, vel, kLooks[kWake].alpha, -FLT_MAX);
		}
	}
	// The bow: the bumper pushing through the water throws a plume up and out ahead of it, and leaves
	// foam either side of the truck, the wake's V from the front.
	const float bowZ = dir > 0.0f ? hi[2] : lo[2], bowY = lo[1] + 0.1f;
	float bow[3];
	for (int k = 0; k < 3; ++k)
		bow[k] = body[12 + k] + up[k] * bowY + fwd[k] * bowZ;
	const float bowLevel = waterLevelAt(bow[0], bow[2]), bowDepth = std::min((bowLevel - bow[1]) / 0.3f, 1.0f);
	if (bowDepth > 0.0f && speed > 1.0f) {
		const float rate = 40.0f * speed * bowDepth;
		rush += speed * bowDepth;
		s_bowDebt += dt * std::min(rate, 2.0f * kMaxSprayRate);
		const float alpha = 1.0f - std::pow(1.0f - kLooks[kSpray].alpha, std::max(1.0f, rate / (2.0f * kMaxSprayRate)));
		for (; s_bowDebt >= 1.0f; s_bowDebt -= 1.0f) {
			const float across = 2.0f * random01() - 1.0f; // -1 .. 1 over the width
			const bool foam = random01() < 0.15f;
			float pos[3], vel[3];
			for (int k = 0; k < 3; ++k) {
				pos[k] = bow[k] + right[k] * across * hi[0];
				vel[k] = bodyVel[k] * (0.7f + 0.3f * random01()) + speed * right[k] * across * (0.3f + 0.4f * random01())
					+ (random01() - 0.5f) * 0.6f;
			}
			pos[1] = bowLevel + 0.05f;
			vel[1] = foam ? 0.0f : std::min(speed * (0.3f + 0.6f * random01()), 6.0f);
			emit(foam ? kWake : kSpray, pos, vel, foam ? kLooks[kWake].alpha : alpha, foam ? -FLT_MAX : bowLevel);
		}
	} else {
		s_bowDebt = 0.0f;
	}
	audioSetWater(rush, burst);

	// The wet line: the water's height up the truck's frame, the highest while in it; then it dries.
	const float level = waterLevelAt(body[12], body[14]);
	const float line = up[1] > 0.1f ? (level - body[13]) / up[1] : -FLT_MAX; // m up the frame at its origin
	if (line > -params.bodyCentreHeight) {
		s_wetLine = s_dry > kDryTime ? line : std::max(s_wetLine, line);
		s_dry = 0.0f;
		s_dripDebt = 0.0f;
		return;
	}
	s_dry += dt;
	if (s_dry >= kDripTime || s_wetLine == -FLT_MAX)
		return;
	// Out of the water: drips off the sills, bumpers and axles for a few seconds, thinning out.
	s_dripDebt += dt * 100.0f * (1.0f - s_dry / kDripTime);
	for (; s_dripDebt >= 1.0f; s_dripDebt -= 1.0f) {
		const float x = lo[0] + (hi[0] - lo[0]) * random01(), z = lo[2] + (hi[2] - lo[2]) * random01();
		const float y = lo[1] + (std::min(s_wetLine, hi[1]) - lo[1]) * random01() * random01(); // mostly low down
		float pos[3], vel[3];
		for (int k = 0; k < 3; ++k) {
			pos[k] = body[12 + k] + right[k] * x + up[k] * y + fwd[k] * z;
			vel[k] = bodyVel[k];
		}
		emit(kDrip, pos, vel, kLooks[kDrip].alpha, std::max(worldHeight(pos[0], pos[2]), waterLevelAt(pos[0], pos[2])));
	}
}

void dustWetTruck()
{
	const float amount = 1.0f - s_dry / kDryTime;
	if (amount <= 0.0f || s_wetLine == -FLT_MAX) {
		renderSetWet(nullptr, nullptr, 0.0f);
		return;
	}
	float body[16];
	simBodyTransform(body);
	const float line[3] = {body[12] + body[4] * s_wetLine, body[13] + body[5] * s_wetLine, body[14] + body[6] * s_wetLine};
	renderSetWet(&body[4], line, amount);
}

void dustUpdate(float dt)
{
	for (int i = 0; i < kNumWheels; ++i) {
		const WheelTelemetry w = simWheelTelemetry(i);
		const DustLook& look = kLooks[w.surface];
		if (!w.contact || look.rate <= 0.0f) {
			s_debt[i] = 0.0f;
			continue;
		}
		const float spin = std::abs(w.wheelSpeed - w.groundSpeed), speed = std::abs(w.groundSpeed);
		// Both with a dead zone: a tyre always slips a little under drive, and crawling, that threw a steady trickle.
		const float rate = look.rate * (std::max(0.0f, spin - 1.0f) + 0.6f * std::max(0.0f, speed - 2.0f));
		s_debt[i] += dt * std::min(rate, kMaxRate);
		float m[16];
		simWheelTransform(i, m);
		if (m[13] - simParams().wheelRadius < waterLevelAt(m[12], m[14]) + 0.5f) {
			s_debt[i] = 0.0f; // in the water or on the wet sand by it: nothing to throw up
			continue;
		}
		const float heading[3] = {m[8], m[9], m[10]};
		// Thrown backwards off the tread, relative to which way the wheel is going.
		const float throwBack = (w.wheelSpeed >= 0.0f ? -1.0f : 1.0f) * (0.3f * speed + 0.5f * spin);
		for (; s_debt[i] >= 1.0f && s_particles.size() < kMaxParticles; s_debt[i] -= 1.0f) {
			Particle p{};
			p.pos[0] = m[12] + (random01() - 0.5f) * 0.4f;
			p.pos[1] = m[13] - simParams().wheelRadius * 0.7f;
			p.pos[2] = m[14] + (random01() - 0.5f) * 0.4f;
			for (int k = 0; k < 3; ++k)
				p.vel[k] = heading[k] * throwBack + (random01() - 0.5f) * 1.6f;
			p.vel[1] = 1.0f + 1.5f * random01();
			p.surface = w.surface;
			p.shade = 0.85f + 0.3f * random01();
			p.scale = 0.7f + 0.6f * random01();
			p.lifeScale = 0.75f + 0.5f * random01();
			// One puff for rate / kMaxRate of them: as opaque as that many layers.
			p.alpha = 1.0f - std::pow(1.0f - look.alpha, std::max(1.0f, rate / kMaxRate));
			p.floor = -FLT_MAX;
			s_particles.push_back(p);
		}
		s_debt[i] = std::min(s_debt[i], 1.0f);
	}

	splashUpdate(dt);

	const float drag = std::exp(-1.5f * dt);
	for (size_t i = 0; i < s_particles.size();) {
		Particle& p = s_particles[i];
		const DustLook& look = kLooks[p.surface];
		p.age += dt;
		if (p.age >= look.life * p.lifeScale || (p.pos[1] < p.floor && p.vel[1] < 0.0f)) {
			p = s_particles.back();
			s_particles.pop_back();
			continue;
		}
		for (int k = 0; k < 3; ++k)
			p.vel[k] *= drag;
		p.vel[1] -= look.gravity * dt;
		for (int k = 0; k < 3; ++k)
			p.pos[k] += p.vel[k] * dt;
		++i;
	}
}

void dustDraw()
{
	static std::vector<Billboard> lists[3]; // by BillboardShape
	for (std::vector<Billboard>& list : lists)
		list.clear();
	for (const Particle& p : s_particles) {
		const DustLook& look = kLooks[p.surface];
		const float t = p.age / (look.life * p.lifeScale);
		const float alpha = p.alpha * std::pow(1.0f - t, 1.5f) * std::min(1.0f, p.age * 8.0f); // fade in, then out
		const uint32_t a = uint32_t(std::clamp(alpha, 0.0f, 1.0f) * 255.0f);
		auto channel = [&](uint8_t c) { return uint32_t(std::min(255.0f, float(c) * p.shade)); };
		lists[look.shape].push_back({p.pos[0], p.pos[1], p.pos[2], p.scale * (look.size0 + (look.size1 - look.size0) * std::sqrt(t)),
			a << 24 | channel(look.b) << 16 | channel(look.g) << 8 | channel(look.r)});
	}
	for (BillboardShape shape : {kFoam, kPuff, kDrops}) // foam on the water under the rest
		renderBillboards(lists[shape].data(), int(lists[shape].size()), shape);
}
