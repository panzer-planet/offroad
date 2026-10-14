#include "dust.h"
#include "render.h"
#include "sim.h"
#include "world.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace
{
	struct DustLook
	{
		float rate;         // puffs per m/s of wheelspin; 60% of that per m/s of speed
		float size0, size1; // m across, at birth and at death
		float life;         // s
		float alpha;
		float gravity;      // m/s^2: dust floats, mud clods drop
		uint8_t r, g, b;
	};
	// ponytail: no wind, no lighting on the puffs beyond fog.
	constexpr DustLook kLooks[kSurfaceCount] = {
		{10.0f, 0.5f, 3.5f, 2.8f, 0.45f, 0.2f, 0xa8, 0x90, 0x6c}, // dirt
		{0.0f, 0, 0, 0, 0, 0, 0, 0, 0},                           // rock: nothing to throw
		{5.0f, 0.4f, 2.6f, 2.2f, 0.35f, 0.3f, 0xa6, 0xa1, 0x94},  // gravel
		{6.0f, 0.15f, 0.45f, 0.9f, 0.85f, 9.0f, 0x4a, 0x3a, 0x2a}, // mud: clods
		{16.0f, 0.6f, 4.0f, 3.2f, 0.40f, 0.15f, 0xe0, 0xcf, 0xa0}, // sand
		{0.0f, 0, 0, 0, 0, 0, 0, 0, 0},                           // tarmac
	};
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
	};
}

static std::vector<Particle> s_particles;
static float s_debt[kNumWheels];
static uint32_t s_seed = 0x2545f491u;

static float random01()
{
	s_seed = s_seed * 1664525u + 1013904223u;
	return float(s_seed >> 8) / float(1u << 24);
}

void dustClear()
{
	s_particles.clear();
	std::fill(std::begin(s_debt), std::end(s_debt), 0.0f);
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
		const float rate = look.rate * (spin + 0.6f * std::max(0.0f, speed - 2.0f));
		s_debt[i] += dt * std::min(rate, kMaxRate);
		float m[16];
		simWheelTransform(i, m);
		if (worldMap().sea && m[13] - simParams().wheelRadius < worldMap().seaLevel + 0.5f) {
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
			s_particles.push_back(p);
		}
		s_debt[i] = std::min(s_debt[i], 1.0f);
	}

	const float drag = std::exp(-1.5f * dt);
	for (size_t i = 0; i < s_particles.size();) {
		Particle& p = s_particles[i];
		const DustLook& look = kLooks[p.surface];
		p.age += dt;
		if (p.age >= look.life * p.lifeScale) {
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
	static std::vector<Billboard> billboards;
	billboards.clear();
	for (const Particle& p : s_particles) {
		const DustLook& look = kLooks[p.surface];
		const float t = p.age / (look.life * p.lifeScale);
		const float alpha = p.alpha * std::pow(1.0f - t, 1.5f) * std::min(1.0f, p.age * 8.0f); // fade in, then out
		const uint32_t a = uint32_t(std::clamp(alpha, 0.0f, 1.0f) * 255.0f);
		auto channel = [&](uint8_t c) { return uint32_t(std::min(255.0f, float(c) * p.shade)); };
		billboards.push_back({p.pos[0], p.pos[1], p.pos[2], p.scale * (look.size0 + (look.size1 - look.size0) * std::sqrt(t)),
			a << 24 | channel(look.b) << 16 | channel(look.g) << 8 | channel(look.r)});
	}
	renderBillboards(billboards.data(), int(billboards.size()));
}
