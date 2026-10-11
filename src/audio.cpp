#include "audio.h"

#define MINIAUDIO_IMPLEMENTATION
#define MA_NO_ENCODING
#define MA_NO_DECODING
#define MA_NO_RESOURCE_MANAGER
#define MA_NO_ENGINE
#define MA_NO_GENERATION
#include <miniaudio.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>

namespace
{
	constexpr float kPi = 3.14159265f;

	// Targets from the game thread; the audio thread eases towards them.
	std::atomic<float> g_rpm{750.0f}, g_throttle{0.0f}, g_speed{0.0f}, g_scrub{0.0f}, g_gravel{0.0f};
	std::atomic<bool> g_muted{false};

	struct Synth
	{
		float sampleRate = 48000.0f;
		float rpm = 750.0f, throttle = 0.0f, speed = 0.0f, scrub = 0.0f, gravel = 0.0f, volume = 0.0f;
		float firePhase = 0.0f;   // 0..1 per firing (two per revolution: four cylinders, four-stroke)
		float halfPhase = 0.0f;   // once per revolution, for the uneven-firing rumble
		float knock = 0.0f;       // decaying clatter burst after each firing
		float tone = 0.0f;        // low-passed engine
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
			volume += ((g_muted.load(std::memory_order_relaxed) ? 0.0f : 1.0f) - volume) * ease;

			// Engine: harmonics of the firing frequency plus a half-order rumble.
			const float fire = std::max(rpm, 300.0f) / 60.0f * 2.0f;
			firePhase += fire / sampleRate;
			halfPhase += 0.5f * fire / sampleRate;
			if (firePhase >= 1.0f) {
				firePhase -= 1.0f;
				knock = 1.0f; // each firing stroke: diesel clatter
			}
			halfPhase -= std::floor(halfPhase);
			static constexpr float kHarmonics[] = {1.0f, 0.55f, 0.45f, 0.3f, 0.22f, 0.15f, 0.1f, 0.07f};
			float engine = 0.45f * std::sin(2.0f * kPi * halfPhase);
			for (int k = 0; k < 8; ++k)
				engine += kHarmonics[k] * std::sin(2.0f * kPi * float(k + 1) * firePhase);
			const float load = 0.25f + 0.75f * throttle;
			knock *= std::exp(-1.0f / (0.0025f * sampleRate)); // ~2.5 ms clatter
			engine = 0.12f * engine * load + knock * noise() * (0.08f + 0.25f * load);
			// Brighter under load and at higher revs.
			const float cutoff = 400.0f + 2.5f * rpm + 2500.0f * throttle;
			tone += (engine - tone) * (1.0f - std::exp(-2.0f * kPi * cutoff / sampleRate));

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

			return std::clamp((tone + tyres + wind) * 0.8f * volume, -1.0f, 1.0f);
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
