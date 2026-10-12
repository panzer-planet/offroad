#include "audio.h"

#define MINIAUDIO_IMPLEMENTATION
#define MA_NO_ENCODING
#define MA_NO_DECODING
#define MA_NO_RESOURCE_MANAGER
#define MA_NO_ENGINE
#define MA_NO_GENERATION
#include <miniaudio.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>

namespace
{
	constexpr float kPi = 3.14159265f;

	// Targets from the game thread; the audio thread eases towards them.
	std::atomic<float> g_rpm{750.0f}, g_throttle{0.0f}, g_speed{0.0f}, g_scrub{0.0f}, g_gravel{0.0f};
	std::atomic<bool> g_muted{false}, g_paused{false};

	// Two-pole resonator: rings at frequency f with bandwidth bw (Hz) when struck.
	struct Resonator
	{
		float y1 = 0.0f, y2 = 0.0f;
		float run(float x, float f, float bw, float sampleRate)
		{
			const float r = std::exp(-kPi * bw / sampleRate);
			const float y = 2.0f * r * std::cos(2.0f * kPi * f / sampleRate) * y1 - r * r * y2 + x;
			y2 = y1;
			y1 = y;
			return y * (1.0f - r); // roughly level-independent of bandwidth
		}
	};

	struct Synth
	{
		float sampleRate = 48000.0f;
		float rpm = 750.0f, throttle = 0.0f, speed = 0.0f, scrub = 0.0f, gravel = 0.0f, volume = 0.0f;
		float firePhase = 0.0f;   // 0..1 per firing (two per revolution: four cylinders, four-stroke)
		float halfPhase = 0.0f;   // once per revolution, for the uneven-firing rumble
		float knock = 0.0f;       // decaying clatter burst after each firing
		float pilot = 0.0f;       // phase at which this firing's pilot injection ticks
		float blow = 0.0f;        // decaying exhaust blowdown after each firing
		std::array<float, 2048> pipe{}; // exhaust pipe delay line
		int pipePos = 0;
		float pipeLp = 0.0f, mufflerLp = 0.0f, mufflerLp2 = 0.0f, tailDc = 0.0f;
		float tone = 0.0f;        // low-passed engine body
		int cylinder = 0;
		float fireLength = 1.0f;  // this firing interval, jittered, in phase units
		Resonator block, chamber, clackLow, clackHigh;
		float boost = 0.0f;       // 0..1 turbo spool
		float turbinePhase = 0.0f, whooshLp = 0.0f;
		float roar = 0.0f, scrubLp = 0.0f, windLp = 0.0f, windLp2 = 0.0f;
		uint32_t seed = 0x1234567u;

		float noise()
		{
			seed = seed * 1664525u + 1013904223u;
			return float(int32_t(seed)) / 2147483648.0f;
		}

		float next()
		{
			// Ease the controls over ~20 ms so steps in the sim don't click.
			const float ease = 1.0f - std::exp(-1.0f / (0.02f * sampleRate));
			rpm += (g_rpm.load(std::memory_order_relaxed) - rpm) * ease;
			throttle += (g_throttle.load(std::memory_order_relaxed) - throttle) * ease;
			speed += (g_speed.load(std::memory_order_relaxed) - speed) * ease;
			scrub += (g_scrub.load(std::memory_order_relaxed) - scrub) * ease;
			gravel += (g_gravel.load(std::memory_order_relaxed) - gravel) * ease;
			const bool silent = g_muted.load(std::memory_order_relaxed) || g_paused.load(std::memory_order_relaxed);
			volume += ((silent ? 0.0f : 1.0f) - volume) * ease;

			// Engine, built like a diesel sounds: each firing stroke is a hard knock (compression ignition)
			// that rings the block and exhaust, a little different per cylinder and not quite on time.
			// A faint harmonic stack underneath keeps the pitch readable.
			const float fire = std::max(rpm, 300.0f) / 60.0f * 2.0f; // four cylinders, four-stroke: two per rev
			const float load = 0.3f + 0.7f * throttle;
			const float rev = std::clamp((rpm - 750.0f) / 3250.0f, 0.0f, 1.0f);
			firePhase += fire / sampleRate;
			halfPhase += 0.5f * fire / sampleRate;
			halfPhase -= std::floor(halfPhase);
			float strike = 0.0f;
			// Common rail: a small pilot injection ~1 ms ahead of each main one softens the knock into a tick.
			if (firePhase >= pilot && pilot > 0.0f) {
				pilot = 0.0f;
				knock = std::max(knock, 0.35f);
			}
			if (firePhase >= fireLength) {
				firePhase -= fireLength;
				fireLength = 1.0f + 0.008f * noise();
				cylinder = (cylinder + 1) % 4;
				static constexpr float kCylinders[] = {1.0f, 0.96f, 1.03f, 0.98f};
				strike = kCylinders[cylinder] * (1.0f + 0.04f * noise()) * load;
				knock = 1.0f;
				pilot = fireLength - 0.001f * fire;
				blow += strike;
			}
			const float thump = block.run(strike, 50.0f + 0.015f * rpm, 30.0f, sampleRate);
			float harmonics = 0.5f * std::sin(2.0f * kPi * halfPhase);
			for (int k = 1; k <= 4; ++k)
				harmonics += std::sin(2.0f * kPi * float(k) * firePhase) / float(k);
			const float body = 1.2f * thump + 0.03f * harmonics * load;
			const float cutoff = 180.0f + 0.35f * rpm + 400.0f * throttle; // a diesel is dark: mostly below ~1.8 kHz
			tone += (body - tone) * (1.0f - std::exp(-2.0f * kPi * cutoff / sampleRate));

			// The clatter: a short knock around 1-2.5 kHz, loudest at idle and low revs, kept out of the
			// low-pass above so it stays distinct.
			knock *= std::exp(-1.0f / (0.0015f * sampleRate));
			const float crack = knock * noise();
			const float clatter = (clackLow.run(crack, 1200.0f, 600.0f, sampleRate)
				+ 0.5f * clackHigh.run(crack, 2400.0f, 1000.0f, sampleRate))
				* 0.8f * (1.0f - 0.85f * rev) * (0.7f + 0.3f * throttle);

			// Turbo: boost builds above ~1300 rpm under throttle, lags on the way up and spools down
			// slower. A whistle that climbs with turbine speed, and a breathy whoosh.
			const float boostTarget = std::clamp((rpm - 1300.0f) / 1700.0f, 0.0f, 1.0f) * throttle;
			const float spool = boostTarget > boost ? 0.7f : 1.8f;
			boost += (boostTarget - boost) * (1.0f - std::exp(-1.0f / (spool * sampleRate)));
			turbinePhase += (800.0f + 2200.0f * boost) / sampleRate;
			turbinePhase -= std::floor(turbinePhase);
			const float hiss = noise();
			whooshLp += (hiss - whooshLp) * (1.0f - std::exp(-2.0f * kPi * 1200.0f / sampleRate));
			const float turbo = boost * (0.009f * std::sin(2.0f * kPi * turbinePhase) + 0.075f * whooshLp * throttle);

			// Exhaust, the main voice: each firing blows a few ms of hot gas into ~3 m of pipe. The pulse
			// bounces between manifold and open tailpipe (inverting at the open end: a comb ringing at odd
			// multiples of ~60 Hz), then the silencer swallows the top end and booms in its chamber.
			blow *= std::exp(-1.0f / (0.0013f * sampleRate));
			const float gas = blow * (0.9f + 0.2f * noise());
			const int pipeDelay = std::min(int(sampleRate / 120.0f), int(pipe.size()));
			pipePos = (pipePos + 1) % pipeDelay;
			pipeLp += (pipe[pipePos] - pipeLp) * (1.0f - std::exp(-2.0f * kPi * 900.0f / sampleRate)); // wall losses
			const float inPipe = gas - 0.25f * pipeLp;
			pipe[pipePos] = inPipe;
			const float muffle = 1.0f - std::exp(-2.0f * kPi * (220.0f + 0.03f * rpm + 150.0f * throttle) / sampleRate);
			mufflerLp += (inPipe - mufflerLp) * muffle;
			mufflerLp2 += (mufflerLp - mufflerLp2) * muffle;
			// What radiates from the tailpipe is the change in flow, not the mean: block the DC.
			const float tail = 0.5f * mufflerLp + mufflerLp2 + 0.01f * chamber.run(mufflerLp, 90.0f, 60.0f, sampleRate); // peak gain ~40 down here
			tailDc += (tail - tailDc) * (1.0f - std::exp(-2.0f * kPi * 30.0f / sampleRate));
			const float exhaust = 0.3f * (tail - tailDc);

			const float engine = tone + exhaust + clatter + turbo;

			// Tyres: low road roar with speed, a hiss with scrub, crunch on gravel.
			const float n = noise();
			roar += (n - roar) * (1.0f - std::exp(-2.0f * kPi * 180.0f / sampleRate));
			scrubLp += (n - scrubLp) * (1.0f - std::exp(-2.0f * kPi * 1800.0f / sampleRate));
			float tyres = roar * std::min(speed / 25.0f, 1.0f) * 0.25f + scrubLp * std::min(scrub / 8.0f, 1.0f) * 0.12f;
			if (gravel > 0.01f && noise() > 0.995f - 0.01f * std::min(speed / 10.0f, 1.0f))
				tyres += noise() * gravel * 0.35f; // stones popping

			// Wind: band-limited noise rising with the square of speed.
			windLp += (n - windLp) * (1.0f - std::exp(-2.0f * kPi * 900.0f / sampleRate));
			windLp2 += (windLp - windLp2) * (1.0f - std::exp(-2.0f * kPi * 250.0f / sampleRate));
			const float wind = (windLp - windLp2) * std::min(speed * speed / 900.0f, 1.0f) * 0.5f;

			return std::clamp((engine + tyres + wind) * 0.65f * volume, -1.0f, 1.0f); // headroom: full throttle peaks ~0.8
		}
	};

	Synth g_synth;
	ma_device g_device;
	bool g_running = false;

	void callback(ma_device* device, void* output, const void*, ma_uint32 frames)
	{
		float* out = static_cast<float*>(output);
		const ma_uint32 channels = device->playback.channels;
		for (ma_uint32 f = 0; f < frames; ++f) {
			const float s = g_synth.next();
			for (ma_uint32 c = 0; c < channels; ++c)
				out[f * channels + c] = s;
		}
	}
}

bool audioInit()
{
	ma_device_config config = ma_device_config_init(ma_device_type_playback);
	config.playback.format = ma_format_f32;
	config.playback.channels = 2;
	config.sampleRate = 48000;
	config.dataCallback = callback;
	if (ma_device_init(nullptr, &config, &g_device) != MA_SUCCESS)
		return false;
	g_synth.sampleRate = float(g_device.sampleRate);
	g_running = ma_device_start(&g_device) == MA_SUCCESS;
	if (!g_running)
		ma_device_uninit(&g_device);
	return g_running;
}

void audioShutdown()
{
	if (g_running)
		ma_device_uninit(&g_device);
	g_running = false;
}

void audioUpdate(float rpm, float throttle, float speed, float scrub, float gravel)
{
	g_rpm.store(rpm, std::memory_order_relaxed);
	g_throttle.store(std::clamp(throttle, 0.0f, 1.0f), std::memory_order_relaxed);
	g_speed.store(std::abs(speed), std::memory_order_relaxed);
	g_scrub.store(scrub, std::memory_order_relaxed);
	g_gravel.store(std::clamp(gravel, 0.0f, 1.0f), std::memory_order_relaxed);
}

void audioToggleMute()
{
	g_muted.store(!g_muted.load());
}

void audioSetPaused(bool paused)
{
	g_paused.store(paused);
}
