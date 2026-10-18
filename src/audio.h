#pragma once

#include <vector>

// The engine synth's voice, every number of it: "engine" in the vehicle's sound.json (sim.h has the paths).
// Defaults are the Defender's 2.4 Puma, a four-cylinder common-rail diesel.
struct EngineSound
{
	static constexpr int kMaxCylinders = 12;
	// Firing: one strike per cylinder in turn, four-stroke (cylinders / 2 per revolution).
	float cylinderLevels[kMaxCylinders] = {1.0f, 0.96f, 1.03f, 0.98f}; // per cylinder; how many = cylinders
	int cylinders = 4;
	float minRpm = 300.0f;      // the firing rate never drops below this, even stalled
	float fireJitter = 0.008f;  // firing interval wander, fraction
	float strikeJitter = 0.04f; // strike strength wander, fraction
	float loadIdle = 0.3f, loadThrottle = 0.7f; // strike strength: idle + throttle share
	float revFrom = 750.0f, revSpan = 3250.0f;  // rpm range the clatter fades over
	float pilotKnock = 0.35f;   // common rail: pilot injection tick, x the main knock
	float pilotLead = 0.001f;   // s ahead of the main injection
	// Block: each firing rings it; a faint harmonic stack keeps the pitch readable.
	float blockHz = 50.0f, blockHzPerRpm = 0.015f, blockBandwidth = 30.0f;
	float thump = 1.2f, harmonics = 0.03f, rumble = 0.5f; // rumble: once-per-revolution unevenness
	float toneHz = 180.0f, toneHzPerRpm = 0.35f, toneHzThrottle = 400.0f; // low-pass: a diesel is dark
	// Clatter: a short knock around 1-2.5 kHz, loudest at idle.
	float knockDecay = 0.0015f; // s
	float clatterLowHz = 1200.0f, clatterLowBandwidth = 600.0f;
	float clatterHighHz = 2400.0f, clatterHighBandwidth = 1000.0f, clatterHighLevel = 0.5f;
	float clatter = 0.8f, clatterRevFade = 0.85f, clatterIdle = 0.7f, clatterThrottle = 0.3f;
	// Turbo: boost builds above turboFromRpm under throttle; a whistle and a whoosh.
	float turboFromRpm = 1300.0f, turboSpanRpm = 1700.0f;
	float spoolUp = 0.7f, spoolDown = 1.8f; // s
	float whistleHz = 800.0f, whistleHzBoost = 2200.0f, whistle = 0.009f;
	float whooshHz = 1200.0f, whoosh = 0.075f;
	// Exhaust, the main voice: blowdown pulses ringing in the pipe, then the silencer.
	float blowDecay = 0.0013f;  // s
	float blowLevel = 0.9f, blowNoise = 0.2f;
	float pipeHz = 120.0f;      // pipe round trip, ~3 m
	float pipeLossHz = 900.0f, pipeReflection = 0.25f;
	float silencerHz = 220.0f, silencerHzPerRpm = 0.03f, silencerHzThrottle = 150.0f;
	float tailDirect = 0.5f;    // first silencer stage's share at the tailpipe
	float chamber = 0.01f, chamberHz = 90.0f, chamberBandwidth = 60.0f;
	float tailHighPassHz = 30.0f, exhaust = 0.3f;

	bool operator==(const EngineSound&) const = default;
};

// Engine, tyre and wind sound, synthesised (no samples). Safe to call even if there's no
// audio device: everything just stays silent.
bool audioInit();
void audioShutdown();
// Once a frame. throttle 0..1; speed m/s; scrub m/s of tyre slip summed over the wheels;
// gravel 0..1 how much of that is on loose stones.
void audioUpdate(float rpm, float throttle, float firing, float speed, float scrub, float gravel);
// Hands the audio thread a copy (no locks: an atomic pointer swap). Call on every vehicle load.
void audioSetEngine(const EngineSound& sound);
// Once a frame: rush, m/s of tread through the water x how deep (0..1 a wheel), summed over the wheels;
// splash, a wheel hitting the water this frame (~ m/s, 0 none).
void audioSetWater(float rush, float splash);
void audioSetMuted(bool muted);
// The overall gain, 1 in the game: the title's cinematic turns it down with the camera's distance.
void audioSetLevel(float level);
// Silent while the game is paused, separate from the player's mute.
void audioSetPaused(bool paused);
// A voice clip (mono, any rate) over everything else, muted and paused with it; a new one replaces one still playing.
// From any thread (editor.cpp's, Marlene's note read aloud).
void audioPlayVoice(std::vector<float> samples, int sampleRate);
bool audioVoicePlaying();
