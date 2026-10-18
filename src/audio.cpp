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
#include <memory>
#include <vector>
#include <mutex>

namespace
{
	constexpr float kPi = 3.14159265f;

	// Targets from the game thread; the audio thread eases towards them.
	std::atomic<float> g_rpm{750.0f}, g_throttle{0.0f}, g_firing{1.0f}, g_speed{0.0f}, g_scrub{0.0f}, g_gravel{0.0f};
	std::atomic<float> g_rush{0.0f}, g_splash{0.0f};
	std::atomic<bool> g_muted{false}, g_paused{false};
	std::atomic<float> g_level{1.0f};
	// The engine's voice: an immutable copy, swapped whole by audioSetEngine.
	const EngineSound kDefaultEngine;
	std::atomic<const EngineSound*> g_engine{&kDefaultEngine};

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
		const EngineSound* engine = &kDefaultEngine; // set once per callback
		float rpm = 750.0f, throttle = 0.0f, firing = 1.0f, speed = 0.0f, scrub = 0.0f, gravel = 0.0f, volume = 0.0f;
		float firePhase = 0.0f;   // 0..1 per firing (cylinders / 2 per revolution, four-stroke)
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
		float rush = 0.0f, washLp = 0.0f, washLp2 = 0.0f, gurgle = 0.0f, splash = 0.0f, splashLp = 0.0f;
		uint32_t seed = 0x1234567u;

		float noise()
		{
			seed = seed * 1664525u + 1013904223u;
			return float(int32_t(seed)) / 2147483648.0f;
		}

		float next()
		{
			const EngineSound& e = *engine;
			// Ease the controls over ~20 ms so steps in the sim don't click.
			const float ease = 1.0f - std::exp(-1.0f / (0.02f * sampleRate));
			rpm += (g_rpm.load(std::memory_order_relaxed) - rpm) * ease;
			throttle += (g_throttle.load(std::memory_order_relaxed) - throttle) * ease;
			firing += (g_firing.load(std::memory_order_relaxed) - firing) * ease;
			speed += (g_speed.load(std::memory_order_relaxed) - speed) * ease;
			scrub += (g_scrub.load(std::memory_order_relaxed) - scrub) * ease;
			gravel += (g_gravel.load(std::memory_order_relaxed) - gravel) * ease;
			const bool silent = g_muted.load(std::memory_order_relaxed) || g_paused.load(std::memory_order_relaxed);
			volume += ((silent ? 0.0f : g_level.load(std::memory_order_relaxed)) - volume) * ease;

			// Engine, built like a diesel sounds: each firing stroke is a hard knock (compression ignition)
			// that rings the block and exhaust, a little different per cylinder and not quite on time.
			// A faint harmonic stack underneath keeps the pitch readable.
			const float perRev = 0.5f * float(e.cylinders); // four-stroke: every cylinder fires every other turn
			const float fire = std::max(rpm, e.minRpm) / 60.0f * perRev;
			const float load = (e.loadIdle + e.loadThrottle * throttle) * firing; // cranking: compression thumps only
			const float rev = std::clamp((rpm - e.revFrom) / e.revSpan, 0.0f, 1.0f);
			firePhase += fire / sampleRate;
			halfPhase += fire / perRev / sampleRate;
			halfPhase -= std::floor(halfPhase);
			float strike = 0.0f;
			// Common rail: a small pilot injection ~1 ms ahead of each main one softens the knock into a tick.
			if (firePhase >= pilot && pilot > 0.0f) {
				pilot = 0.0f;
				knock = std::max(knock, e.pilotKnock * firing);
			}
			if (firePhase >= fireLength) {
				firePhase -= fireLength;
				fireLength = 1.0f + e.fireJitter * noise();
				cylinder = (cylinder + 1) % e.cylinders;
				strike = e.cylinderLevels[cylinder] * (1.0f + e.strikeJitter * noise()) * load;
				knock = firing;
				pilot = fireLength - e.pilotLead * fire;
				blow += strike;
			}
			const float thump = block.run(strike, e.blockHz + e.blockHzPerRpm * rpm, e.blockBandwidth, sampleRate);
			float harmonics = e.rumble * std::sin(2.0f * kPi * halfPhase);
			for (int k = 1; k <= 4; ++k)
				harmonics += std::sin(2.0f * kPi * float(k) * firePhase) / float(k);
			const float body = e.thump * thump + e.harmonics * harmonics * load;
			const float cutoff = e.toneHz + e.toneHzPerRpm * rpm + e.toneHzThrottle * throttle; // a diesel is dark: mostly below ~1.8 kHz
			tone += (body - tone) * (1.0f - std::exp(-2.0f * kPi * cutoff / sampleRate));

			// The clatter: a short knock around 1-2.5 kHz, loudest at idle and low revs, kept out of the
			// low-pass above so it stays distinct.
			knock *= std::exp(-1.0f / (e.knockDecay * sampleRate));
			const float crack = knock * noise();
			const float clatter = (clackLow.run(crack, e.clatterLowHz, e.clatterLowBandwidth, sampleRate)
				+ e.clatterHighLevel * clackHigh.run(crack, e.clatterHighHz, e.clatterHighBandwidth, sampleRate))
				* e.clatter * (1.0f - e.clatterRevFade * rev) * (e.clatterIdle + e.clatterThrottle * throttle);

			// Turbo: boost builds above ~1300 rpm under throttle, lags on the way up and spools down
			// slower. A whistle that climbs with turbine speed, and a breathy whoosh.
			const float boostTarget = std::clamp((rpm - e.turboFromRpm) / e.turboSpanRpm, 0.0f, 1.0f) * throttle;
			const float spool = boostTarget > boost ? e.spoolUp : e.spoolDown;
			boost += (boostTarget - boost) * (1.0f - std::exp(-1.0f / (spool * sampleRate)));
			turbinePhase += (e.whistleHz + e.whistleHzBoost * boost) / sampleRate;
			turbinePhase -= std::floor(turbinePhase);
			const float hiss = noise();
			whooshLp += (hiss - whooshLp) * (1.0f - std::exp(-2.0f * kPi * e.whooshHz / sampleRate));
			const float turbo = boost * (e.whistle * std::sin(2.0f * kPi * turbinePhase) + e.whoosh * whooshLp * throttle);

			// Exhaust, the main voice: each firing blows a few ms of hot gas into ~3 m of pipe. The pulse
			// bounces between manifold and open tailpipe (inverting at the open end: a comb ringing at odd
			// multiples of ~60 Hz), then the silencer swallows the top end and booms in its chamber.
			blow *= std::exp(-1.0f / (e.blowDecay * sampleRate));
			const float gas = blow * (e.blowLevel + e.blowNoise * noise());
			const int pipeDelay = std::clamp(int(sampleRate / e.pipeHz), 1, int(pipe.size()));
			pipePos = (pipePos + 1) % pipeDelay;
			pipeLp += (pipe[pipePos] - pipeLp) * (1.0f - std::exp(-2.0f * kPi * e.pipeLossHz / sampleRate)); // wall losses
			const float inPipe = gas - e.pipeReflection * pipeLp;
			pipe[pipePos] = inPipe;
			const float muffle = 1.0f - std::exp(-2.0f * kPi * (e.silencerHz + e.silencerHzPerRpm * rpm + e.silencerHzThrottle * throttle) / sampleRate);
			mufflerLp += (inPipe - mufflerLp) * muffle;
			mufflerLp2 += (mufflerLp - mufflerLp2) * muffle;
			// What radiates from the tailpipe is the change in flow, not the mean: block the DC.
			const float tail = e.tailDirect * mufflerLp + mufflerLp2 + e.chamber * chamber.run(mufflerLp, e.chamberHz, e.chamberBandwidth, sampleRate); // peak gain ~40 down here
			tailDc += (tail - tailDc) * (1.0f - std::exp(-2.0f * kPi * e.tailHighPassHz / sampleRate));
			const float exhaust = e.exhaust * (tail - tailDc);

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

			// Water: a wash through the wheels that gurgles (band-passed noise, its level wandering a few
			// times a second), and a slap of broadband noise dying away as a wheel hits the water.
			rush += (g_rush.load(std::memory_order_relaxed) - rush) * ease;
			washLp += (n - washLp) * (1.0f - std::exp(-2.0f * kPi * 1400.0f / sampleRate));
			washLp2 += (washLp - washLp2) * (1.0f - std::exp(-2.0f * kPi * 300.0f / sampleRate));
			gurgle += (noise() - gurgle) * (1.0f - std::exp(-2.0f * kPi * 6.0f / sampleRate));
			splash = splash * std::exp(-1.0f / (0.35f * sampleRate)) + g_splash.exchange(0.0f, std::memory_order_relaxed);
			splashLp += (n - splashLp) * (1.0f - std::exp(-2.0f * kPi * 2500.0f / sampleRate));
			const float water = (washLp - washLp2) * std::min(rush / 20.0f, 1.0f) * (0.6f + 4.0f * std::abs(gurgle))
				+ splashLp * std::min(splash, 1.5f) * 0.5f;

			return std::clamp((engine + tyres + wind + water) * 0.65f * volume, -1.0f, 1.0f); // headroom: full throttle peaks ~0.8
		}
	};

	Synth g_synth;
	ma_device g_device;
	bool g_running = false;
	// The voice clip (audioPlayVoice): its samples, where it's got to, and how far each output sample moves it. The
	// callback only try_locks, so it never waits on the editor thread; a missed buffer is ~10 ms of silence.
	std::mutex g_voiceMutex;
	std::vector<float> g_voice;
	double g_voicePos = 0.0, g_voiceStep = 1.0;
	std::atomic<bool> g_voicePlaying{false};

	void callback(ma_device* device, void* output, const void*, ma_uint32 frames)
	{
		float* out = static_cast<float*>(output);
		const ma_uint32 channels = device->playback.channels;
		g_synth.engine = g_engine.load(std::memory_order_acquire);
		std::unique_lock<std::mutex> voice(g_voiceMutex, std::try_to_lock);
		const bool speaking = voice.owns_lock() && !g_voice.empty();
		const bool paused = g_paused.load(std::memory_order_relaxed);
		const float voiceGain = g_muted.load(std::memory_order_relaxed) || paused ? 0.0f : 0.9f;
		for (ma_uint32 f = 0; f < frames; ++f) {
			float s = g_synth.next();
			if (speaking && !paused) {
				const size_t i = size_t(g_voicePos);
				if (i + 1 < g_voice.size()) {
					const float t = float(g_voicePos - double(i));
					s = std::clamp(s + voiceGain * (g_voice[i] + (g_voice[i + 1] - g_voice[i]) * t), -1.0f, 1.0f);
					g_voicePos += g_voiceStep;
				} else {
					g_voice.clear();
					g_voicePlaying.store(false, std::memory_order_relaxed);
				}
			}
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

void audioUpdate(float rpm, float throttle, float firing, float speed, float scrub, float gravel)
{
	g_rpm.store(rpm, std::memory_order_relaxed);
	g_firing.store(firing, std::memory_order_relaxed);
	g_throttle.store(std::clamp(throttle, 0.0f, 1.0f), std::memory_order_relaxed);
	g_speed.store(std::abs(speed), std::memory_order_relaxed);
	g_scrub.store(scrub, std::memory_order_relaxed);
	g_gravel.store(std::clamp(gravel, 0.0f, 1.0f), std::memory_order_relaxed);
}

void audioSetWater(float rush, float splash)
{
	g_rush.store(rush, std::memory_order_relaxed);
	if (splash > 0.0f)
		g_splash.fetch_add(std::min(splash / 10.0f, 1.0f), std::memory_order_relaxed);
}

// The audio thread may still be using the copy this one replaces, so that is freed a swap later.
// ponytail: assumes swaps come more than one audio buffer (~10 ms) apart, true for file loads and
// the panel's Apply; a fast caller would need the audio thread to hand old copies back.
void audioSetEngine(const EngineSound& sound)
{
	static std::unique_ptr<EngineSound> s_current, s_retired;
	s_retired = std::move(s_current);
	s_current = std::make_unique<EngineSound>(sound);
	s_current->cylinders = std::clamp(s_current->cylinders, 1, EngineSound::kMaxCylinders);
	g_engine.store(s_current.get(), std::memory_order_release);
}

void audioSetMuted(bool muted)
{
	g_muted.store(muted, std::memory_order_relaxed);
}

void audioSetLevel(float level)
{
	g_level.store(level, std::memory_order_relaxed);
}

void audioSetPaused(bool paused)
{
	g_paused.store(paused);
}

void audioPlayVoice(std::vector<float> samples, int sampleRate)
{
	std::lock_guard<std::mutex> lock(g_voiceMutex);
	g_voice = std::move(samples);
	g_voicePos = 0.0;
	g_voiceStep = g_running ? double(sampleRate) / double(g_device.sampleRate) : 1.0;
	g_voicePlaying.store(!g_voice.empty(), std::memory_order_relaxed);
}

bool audioVoicePlaying()
{
	return g_voicePlaying.load(std::memory_order_relaxed);
}
