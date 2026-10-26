#pragma once

#include <vector>

// The engine synth's voice, every number of it: "engine" in the vehicle's sound.json (sim.h has the paths).
// Defaults are the Defender's 2.4 Puma, a four-cylinder common-rail diesel.
// Each firing is a sharp pressure pulse; the train of them is periodic, so the pitch is the firing rate and
// its harmonics. Three fixed resonances (the exhaust, the block, the bay) colour it like a formant filter,
// which is what makes a diesel sound like a diesel at any rpm instead of a pitched-up recording.
struct EngineSound
{
	static constexpr int kMaxCylinders = 12;
	// Firing: one pulse per cylinder in turn, four-stroke (cylinders / 2 per revolution).
	float cylinderLevels[kMaxCylinders] = {1.0f, 0.96f, 1.03f, 0.98f}; // per cylinder; how many = cylinders
	int cylinders = 4;
	float minRpm = 300.0f;       // the firing rate never drops below this, even stalled
	float fireJitter = 0.002f;   // firing interval wander, fraction
	float strikeJitter = 0.03f;  // pulse strength wander, fraction
	float loadIdle = 0.35f, loadThrottle = 0.65f; // pulse strength: idle + throttle share
	float pulseFraction = 0.4f;  // each pulse: a half sine over this share of the firing interval
	// The engine bay, heard under the exhaust: the pulses straight through a low-pass that opens with rpm and
	// throttle, and three resonances (Hz, Q, level), low to high.
	float toneHz = 500.0f, toneHzPerRpm = 0.3f, toneHzThrottle = 1500.0f, tone = 0.15f;
	float lowHz = 140.0f, lowQ = 1.5f, low = 0.5f;
	float midHz = 550.0f, midQ = 2.0f, mid = 0.15f;
	float highHz = 1700.0f, highQ = 2.5f, high = 0.05f;
	// Clatter: a short knock on each firing (diesel combustion), loudest at idle.
	float clatterHz = 2400.0f, clatterQ = 1.5f, knockDecay = 0.0012f, clatter = 0.12f;
	float revFrom = 750.0f, revSpan = 3250.0f, clatterRevFade = 0.7f; // rpm range the clatter fades over, and by how much
	// Intake: breath through the air box, pulsing with the firings, mostly under throttle.
	float intakeHz = 900.0f, intakeQ = 0.8f, intake = 0.05f;
	// Turbo: boost builds above turboFromRpm under throttle; a whistle and a whoosh.
	float turboFromRpm = 1300.0f, turboSpanRpm = 1700.0f;
	float spoolUp = 0.7f, spoolDown = 1.8f; // s
	float whistleHz = 800.0f, whistleHzBoost = 2200.0f, whistle = 0.0005625f;
	float whooshHz = 600.0f, whoosh = 0.015f;
	// Exhaust, the main voice: a pipe of exhaustLength (m) that sends back reflection of each pulse, inverted, where
	// it opens into the silencer (resonances that swell at some revs); the silencer's four chambers around
	// mufflerLength, each echoing mufflerFeedback of what reaches its ends, which smears the pulses into a drone;
	// a tailpipe of outletLength; lossHz dulling every echo; the packing's low-pass; and the tailpipe's opening,
	// too small to send out much below radiationHz.
	float exhaustLength = 3.0f, reflection = 0.5f, lossHz = 1500.0f;
	float mufflerLength = 0.5f, mufflerFeedback = 0.5f, outletLength = 0.3f;
	float silencerHz = 250.0f, radiationHz = 30.0f, exhaust = 1.5f;
	// Tyres ("tyres" in sound.json, beside "engine"): a low hum, and the tread blocks' whir, a tone at speed /
	// blockPitch (m between blocks) that's loud on mud terrains and next to nothing on road tyres.
	float humHz = 90.0f, humQ = 1.5f, hum = 0.5f;
	float blockPitch = 0.11f, whir = 0.007f; // 0.11 m: ~250 Hz at 100 km/h
	// Output: soft saturation (1 = barely, higher growls), then the level.
	float drive = 1.5f, level = 0.35f;

	bool operator==(const EngineSound&) const = default;
};

// Engine, tyre and wind sound, synthesised (no samples). Safe to call even if there's no
// audio device: everything just stays silent.
bool audioInit();
void audioShutdown();
// Once a frame. throttle 0..1; speed m/s; scrub m/s of tyre slip summed over the wheels;
// gravel 0..1 how much of that is on loose stones; dragArea the vehicle's Cd x frontal area (m^2), for the wind.
void audioUpdate(float rpm, float throttle, float firing, float speed, float scrub, float gravel, float dragArea);
// Hands the audio thread a copy (no locks: an atomic pointer swap). Call on every vehicle load.
void audioSetEngine(const EngineSound& sound);
// Once a frame: rush, m/s of tread through the water x how deep (0..1 a wheel), summed over the wheels;
// splash, a wheel hitting the water this frame (~ m/s, 0 none).
void audioSetWater(float rush, float splash);
void audioSetMuted(bool muted);
// The player's volumes (settings.h), 0-100 each: master over everything; music; effects, the engine, tyres, wind and
// water (a voice clip goes by the master alone).
void audioSetVolumes(int master, int music, int effects);
// The overall gain, 1 in the game: the title's cinematic turns it down with the camera's distance.
void audioSetLevel(float level);
// Silent while the game is paused, separate from the player's mute.
void audioSetPaused(bool paused);
// A voice clip (mono, any rate) over everything else, muted and paused with it; a new one replaces one still playing.
// From any thread (editor.cpp's, Marlene's note read aloud).
void audioPlayVoice(std::vector<float> samples, int sampleRate);
bool audioVoicePlaying();
// A music track (an MP3) to loop under everything, muted and paused with it, from its start; nullptr stops it. False
// if it won't open. audioSetMusic: its gain (0 silent, 1 full); up from 0 it starts again from the top at once, down it
// fades over ~1.5 s.
bool audioPlayMusic(const char* path);
void audioSetMusic(float gain);
