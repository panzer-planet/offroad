#include "audio.h"

#define MINIAUDIO_IMPLEMENTATION
#define MA_NO_ENCODING
#define MA_NO_WAV // decoding just for the music's MP3s
#define MA_NO_FLAC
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
	std::atomic<float> g_rush{0.0f}, g_splash{0.0f}, g_dragArea{1.8f};
	std::atomic<bool> g_muted{false}, g_paused{false};
	std::atomic<float> g_level{1.0f};
	std::atomic<float> g_master{1.0f}, g_musicVolume{1.0f}, g_effects{1.0f}; // the player's (audioSetVolumes)
	// The engine's voice: an immutable copy, swapped whole by audioSetEngine.
	const EngineSound kDefaultEngine;
	std::atomic<const EngineSound*> g_engine{&kDefaultEngine};

	// Band-pass with a 0 dB peak at f (RBJ cookbook), so a resonance's level is just its gain.
	struct Bandpass
	{
		float b0 = 0.0f, a1 = 0.0f, a2 = 0.0f, x1 = 0.0f, x2 = 0.0f, y1 = 0.0f, y2 = 0.0f;
		void set(float f, float q, float sampleRate)
		{
			const float w = 2.0f * kPi * std::min(f, 0.45f * sampleRate) / sampleRate, alpha = std::sin(w) / (2.0f * q);
			b0 = alpha / (1.0f + alpha);
			a1 = -2.0f * std::cos(w) / (1.0f + alpha);
			a2 = (1.0f - alpha) / (1.0f + alpha);
		}
		float run(float x)
		{
			const float y = b0 * (x - x2) - a1 * y1 - a2 * y2;
			x2 = x1, x1 = x, y2 = y1, y1 = y;
			return y;
		}
	};

	// A pipe or chamber: what went in comes back one round trip later, times g (negative off an opening, where
	// the pipe widens) and dulled by the walls (damp, a one-pole low-pass coefficient).
	struct Comb
	{
		std::array<float, 2048> buffer{};
		int pos = 0;
		float lp = 0.0f;
		float run(float x, int delay, float g, float damp)
		{
			pos = (pos + 1) % delay;
			lp += (buffer[pos] - lp) * damp;
			const float y = x + g * lp;
			buffer[pos] = y;
			return y;
		}
	};

	struct Synth
	{
		float sampleRate = 48000.0f;
		const EngineSound* engine = nullptr; // swapped in by setEngine at the start of a callback
		float rpm = 750.0f, throttle = 0.0f, firing = 1.0f, speed = 0.0f, scrub = 0.0f, gravel = 0.0f, volume = 0.0f;
		float firePhase = 0.0f;   // 0..1 per firing (cylinders / 2 per revolution, four-stroke)
		float fireLength = 1.0f;  // this firing interval, jittered, in phase units
		int cylinder = 0;
		// The pulse sounding now and the one before it (it may not have died away yet): strength and age (s).
		float pulseAmp = 0.0f, pulseAge = 1.0f, lastAmp = 0.0f, lastAge = 1.0f;
		float knock = 0.0f;       // decaying clatter burst after each firing
		float toneLp = 0.0f, toneLp2 = 0.0f, dc = 0.0f;
		Comb pipe, mufflers[4], outlet;
		float silencerLp = 0.0f, silencerLp2 = 0.0f, tailpipe = 0.0f;
		Bandpass low, mid, high, clack, breath, crunch;
		float stone = 0.0f;       // decaying burst of the last stone flicked up
		float boost = 0.0f;       // 0..1 turbo spool
		float turbinePhase = 0.0f, whooshLp = 0.0f;
		Bandpass hum;
		float whirPhase = 0.0f, wobble = 0.0f; // the tread's whir, and the slow wander of its pitch and level
		float scrubLp = 0.0f, windLp = 0.0f, windLp2 = 0.0f;
		float humLp = 0.0f, humLp2 = 0.0f; // the hum's band-pass leaks a hiss above it: two more poles at 250 Hz
		float rush = 0.0f, washLp = 0.0f, washLp2 = 0.0f, gurgle = 0.0f, splash = 0.0f, splashLp = 0.0f;
		uint32_t seed = 0x1234567u;

		float noise()
		{
			seed = seed * 1664525u + 1013904223u;
			return float(int32_t(seed)) / 2147483648.0f;
		}

		void setEngine(const EngineSound* e)
		{
			if (e == engine)
				return;
			engine = e;
			low.set(e->lowHz, e->lowQ, sampleRate);
			mid.set(e->midHz, e->midQ, sampleRate);
			high.set(e->highHz, e->highQ, sampleRate);
			clack.set(e->clatterHz, e->clatterQ, sampleRate);
			breath.set(e->intakeHz, e->intakeQ, sampleRate);
			hum.set(e->humHz, e->humQ, sampleRate);
			crunch.set(1600.0f, 0.9f, sampleRate); // not the vehicle's, but set with the rest once the rate is known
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

			// Engine: a pulse per firing, a little different per cylinder and not quite on time. Each is one push of
			// gas, a half sine over a share of the firing interval, so it keeps its shape as the revs rise (putts at
			// idle, a hum higher up) and carries the firing rate itself: a whole sine cycle loses that, and sounds small.
			const float fire = std::max(rpm, e.minRpm) / 60.0f * 0.5f * float(e.cylinders); // every cylinder fires every other turn
			const float load = (e.loadIdle + e.loadThrottle * throttle) * firing; // cranking: compression thumps only
			const float rev = std::clamp((rpm - e.revFrom) / e.revSpan, 0.0f, 1.0f);
			firePhase += fire / sampleRate;
			pulseAge += 1.0f / sampleRate;
			lastAge += 1.0f / sampleRate;
			if (firePhase >= fireLength) {
				firePhase -= fireLength;
				fireLength = 1.0f + e.fireJitter * noise();
				cylinder = (cylinder + 1) % e.cylinders;
				lastAmp = pulseAmp, lastAge = pulseAge;
				pulseAmp = e.cylinderLevels[cylinder] * (1.0f + e.strikeJitter * noise()) * load;
				pulseAge = 0.0f;
				knock = firing;
			}
			const float width = e.pulseFraction / fire; // s
			auto shape = [&](float age) { return age < width ? std::sin(kPi * age / width) : 0.0f; };
			const float pulses = pulseAmp * shape(pulseAge) + lastAmp * shape(lastAge);

			// The pulses straight through, darkened, and ringing the three resonances.
			const float cutoff = 1.0f - std::exp(-2.0f * kPi * (e.toneHz + e.toneHzPerRpm * rpm + e.toneHzThrottle * throttle) / sampleRate);
			toneLp += (pulses - toneLp) * cutoff;
			toneLp2 += (toneLp - toneLp2) * cutoff;
			const float body = e.tone * toneLp2 + e.low * low.run(pulses) + e.mid * mid.run(pulses) + e.high * high.run(pulses);

			// Exhaust, the main voice: the pulses down the pipe (hot gas, ~500 m/s), part of each sent back inverted
			// where it opens into the silencer; the silencer's four chambers side by side, of different lengths
			// (SDT's 0.7-1.3 x mufflerLength), each echoing between its ends so a pulse comes out smeared into a
			// drone; the tailpipe, open at its end; the packing's low-pass; and the opening, too small to send out
			// much below radiationHz.
			const float damp = 1.0f - std::exp(-2.0f * kPi * e.lossHz / sampleRate);
			auto trip = [&](float metres) { return std::clamp(int(2.0f * metres / 500.0f * sampleRate), 1, 2047); };
			const float inPipe = pipe.run(pulses, trip(e.exhaustLength), -e.reflection, damp);
			constexpr float kChambers[4] = {0.7f, 0.9f, 1.1f, 1.3f};
			float muffled = 0.0f;
			for (int i = 0; i < 4; ++i)
				muffled += mufflers[i].run(0.25f * inPipe, trip(kChambers[i] * e.mufflerLength), e.mufflerFeedback, damp);
			const float out = outlet.run(muffled, trip(e.outletLength), -0.5f, damp);
			const float silence = 1.0f - std::exp(-2.0f * kPi * e.silencerHz / sampleRate);
			silencerLp += (out - silencerLp) * silence;
			silencerLp2 += (silencerLp - silencerLp2) * silence;
			tailpipe += (silencerLp2 - tailpipe) * (1.0f - std::exp(-2.0f * kPi * e.radiationHz / sampleRate));
			const float exhaust = e.exhaust * (silencerLp2 - tailpipe);

			// Clatter: noise struck by each firing through a band around 2-3 kHz, fading with revs.
			knock *= std::exp(-1.0f / (e.knockDecay * sampleRate));
			const float clatter = e.clatter * (1.0f - e.clatterRevFade * rev) * clack.run(knock * noise());

			// Intake: noise breathed in time with the pulses, louder with throttle.
			const float intake = e.intake * (0.3f + 0.7f * throttle) * breath.run(pulses * noise());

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

			// What radiates is the change in pressure, not the mean: block the DC, then saturate softly.
			const float raw = body + exhaust + clatter + intake;
			dc += (raw - dc) * (1.0f - std::exp(-2.0f * kPi * 20.0f / sampleRate));
			const float engine = e.level * std::tanh(e.drive * (raw - dc)) / e.drive + turbo;

			// Tyres: a low hum with speed, the tread's whir (its pitch wandering a little, as the blocks aren't all
			// the same size), a hiss with scrub, crunch on gravel.
			const float n = noise();
			wobble += (noise() - wobble) * (1.0f - std::exp(-2.0f * kPi * 3.0f / sampleRate));
			const float wander = 60.0f * wobble; // noise this slow is tiny: ~0.5 RMS after this
			whirPhase += speed / e.blockPitch * (1.0f + 0.04f * wander) / sampleRate;
			whirPhase -= std::floor(whirPhase);
			const float whir = std::sin(2.0f * kPi * whirPhase) * std::max(1.0f + 0.4f * wander, 0.0f);
			// The scrub's hiss: noise under 600 Hz, a dull roar (at 1.8 kHz it whooshed too high and loud).
			scrubLp += (n - scrubLp) * (1.0f - std::exp(-2.0f * kPi * 600.0f / sampleRate));
			const float humPole = 1.0f - std::exp(-2.0f * kPi * 250.0f / sampleRate);
			humLp += (hum.run(n) - humLp) * humPole;
			humLp2 += (humLp - humLp2) * humPole;
			float tyres = std::min(speed / 25.0f, 1.0f) * (e.hum * humLp2 + e.whir * whir)
				+ scrubLp * std::min(scrub / 8.0f, 1.0f) * 0.07f;
			// Stones flicked by the tread, more with speed: each a few ms of noise through a band, not a lone
			// sample (hundreds of those a second are crackle). 270 a second of 3 ms at 3 kHz at 60 km/h crackled, 110 at
			// 1.6 kHz still came too thick and loud: 1.5 per metre driven, ~25 a second at 60, a few ms each.
			if (gravel > 0.01f && 0.5f + 0.5f * noise() < 1.5f * std::abs(speed) * gravel / sampleRate)
				stone = 0.5f + 0.5f * std::abs(noise());
			stone *= std::exp(-1.0f / (0.006f * sampleRate));
			// None under 8 km/h, in by 12: crawling, the stones just get pressed into the road.
			tyres += crunch.run(stone * noise()) * gravel * 0.144f * std::clamp((std::abs(speed) * 3.6f - 8.0f) / 4.0f, 0.0f, 1.0f);
			tyres *= 0.2625f; // the whole tyre bed, turned down by ear: half what it was tuned to still sat too far forward
			// Silent under 1 km/h (standing, creeping: the scrub hiss and gravel ticked on), fading in to 4 km/h.
			tyres *= std::clamp((std::abs(speed) * 3.6f - 1.0f) / 3.0f, 0.0f, 1.0f);

			// Wind: band-limited noise, none under 70 km/h, rising linearly to full at 120 (the freeway limit), and with the
			// drag area (tuned on the Defender's 1.8 m^2).
			windLp += (n - windLp) * (1.0f - std::exp(-2.0f * kPi * 900.0f / sampleRate));
			windLp2 += (windLp - windLp2) * (1.0f - std::exp(-2.0f * kPi * 250.0f / sampleRate));
			const float wind = (windLp - windLp2) * std::clamp((std::abs(speed) * 3.6f - 70.0f) / 50.0f, 0.0f, 1.0f) * 0.0225f
				* g_dragArea.load(std::memory_order_relaxed) / 1.8f;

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
	// The music (audioPlayMusic): streamed from its file, looping, locked like the voice. audioSetMusic turning it up starts
	// it from the top at full (the track fades in itself); turning it down fades it out over ~1.5 s.
	constexpr ma_uint32 kSampleRate = 48000;
	constexpr float kMusicLevel = 0.35f; // a mastered track is loud next to the synth
	std::mutex g_musicMutex;
	ma_decoder g_music;
	bool g_musicOpen = false;
	std::atomic<float> g_musicTarget{0.0f};
	std::atomic<bool> g_musicRestart{false};
	float g_musicGain = 0.0f; // the audio thread's

	void callback(ma_device* device, void* output, const void*, ma_uint32 frames)
	{
		float* out = static_cast<float*>(output);
		const ma_uint32 channels = device->playback.channels;
		g_synth.setEngine(g_engine.load(std::memory_order_acquire));
		std::unique_lock<std::mutex> voice(g_voiceMutex, std::try_to_lock);
		const bool speaking = voice.owns_lock() && !g_voice.empty();
		const bool paused = g_paused.load(std::memory_order_relaxed);
		const float voiceGain = g_muted.load(std::memory_order_relaxed) || paused ? 0.0f : 0.9f;
		std::unique_lock<std::mutex> music(g_musicMutex, std::try_to_lock);
		const bool musicOpen = music.owns_lock() && g_musicOpen;
		const float musicTarget = voiceGain > 0.0f ? kMusicLevel * g_musicTarget.load(std::memory_order_relaxed) : 0.0f;
		const float master = g_master.load(std::memory_order_relaxed), effects = master * g_effects.load(std::memory_order_relaxed);
		const float musicVolume = master * g_musicVolume.load(std::memory_order_relaxed);
		const float musicEase = 1.0f - std::exp(-1.0f / (1.5f * float(device->sampleRate)));
		static float chunk[2 * 512]; // decoded, kept across buffers: what one doesn't use the next plays
		static ma_uint64 have = 0, at = 0;
		if (musicOpen && g_musicRestart.exchange(false, std::memory_order_relaxed)) {
			ma_decoder_seek_to_pcm_frame(&g_music, 0);
			have = at = 0;
		}
		for (ma_uint32 f = 0; f < frames; ++f) {
			float s = effects * g_synth.next();
			if (speaking && !paused) {
				const size_t i = size_t(g_voicePos);
				if (i + 1 < g_voice.size()) {
					const float t = float(g_voicePos - double(i));
					s = std::clamp(s + master * voiceGain * (g_voice[i] + (g_voice[i + 1] - g_voice[i]) * t), -1.0f, 1.0f);
					g_voicePos += g_voiceStep;
				} else {
					g_voice.clear();
					g_voicePlaying.store(false, std::memory_order_relaxed);
				}
			}
			g_musicGain = musicTarget > g_musicGain ? musicTarget : g_musicGain + (musicTarget - g_musicGain) * musicEase;
			if (at == have) {
				at = have = 0;
				if (musicOpen && (musicTarget > 0.0f || g_musicGain > 1e-4f)) {
					ma_decoder_read_pcm_frames(&g_music, chunk, 512, &have);
					if (have < 512) { // the end: round again
						ma_decoder_seek_to_pcm_frame(&g_music, 0);
						ma_uint64 more = 0;
						ma_decoder_read_pcm_frames(&g_music, chunk + 2 * have, 512 - have, &more);
						have += more;
					}
				}
			}
			float left = s, right = s;
			if (at < have) {
				left = std::clamp(s + musicVolume * g_musicGain * chunk[2 * at], -1.0f, 1.0f);
				right = std::clamp(s + musicVolume * g_musicGain * chunk[2 * at + 1], -1.0f, 1.0f);
				++at;
			}
			for (ma_uint32 c = 0; c < channels; ++c)
				out[f * channels + c] = c == 1 ? right : left;
		}
	}
}

bool audioInit()
{
	ma_device_config config = ma_device_config_init(ma_device_type_playback);
	config.playback.format = ma_format_f32;
	config.playback.channels = 2;
	config.sampleRate = kSampleRate;
	config.periodSizeInMilliseconds = 30; // the default 10 ms underruns (crackles) when the game's threads crowd the audio one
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
	audioPlayMusic(nullptr);
}

bool audioPlayMusic(const char* path)
{
	std::lock_guard<std::mutex> lock(g_musicMutex);
	if (g_musicOpen)
		ma_decoder_uninit(&g_music);
	const ma_decoder_config config = ma_decoder_config_init(ma_format_f32, 2, kSampleRate);
	g_musicOpen = path && ma_decoder_init_file(path, &config, &g_music) == MA_SUCCESS;
	return g_musicOpen;
}

void audioSetMusic(float gain)
{
	if (g_musicTarget.exchange(gain, std::memory_order_relaxed) <= 0.0f && gain > 0.0f)
		g_musicRestart.store(true, std::memory_order_relaxed);
}

void audioUpdate(float rpm, float throttle, float firing, float speed, float scrub, float gravel, float dragArea)
{
	g_dragArea.store(dragArea, std::memory_order_relaxed);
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

void audioSetVolumes(int master, int music, int effects)
{
	auto gain = [](int percent) { const float v = std::clamp(percent, 0, 100) / 100.0f; return v * v; }; // squared: even steps by ear
	g_master.store(gain(master), std::memory_order_relaxed);
	g_musicVolume.store(gain(music), std::memory_order_relaxed);
	g_effects.store(gain(effects), std::memory_order_relaxed);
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
