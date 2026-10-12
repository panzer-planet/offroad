#pragma once

// Engine, tyre and wind sound, synthesised (no samples). Safe to call even if there's no
// audio device: everything just stays silent.
bool audioInit();
void audioShutdown();
// Once a frame. throttle 0..1; speed m/s; scrub m/s of tyre slip summed over the wheels;
// gravel 0..1 how much of that is on loose stones.
void audioUpdate(float rpm, float throttle, float speed, float scrub, float gravel);
void audioToggleMute();
// Silent while the game is paused, separate from the player's mute.
void audioSetPaused(bool paused);
