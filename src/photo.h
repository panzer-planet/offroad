#pragma once

#include <string>
#include <vector>

// Scoring a photo (PLAN.md roadmap 3): what a magazine pays for it and why. Deterministic and from the game's own
// facts, not the pixels: where the animals' keypoints (head, ears or horns, feet, tail) fall in the frame or out of it,
// whether the ground hides them, how big the subject is, which way it faces, what it's doing, the light, the camera.
// The price comes from those alone; the editor's note is written from the same facts (canned sentences now, a
// model's voice later: PLAN.md Ideas, AI as flavour). No rendering here, so it can be checked headless.

enum class PhotoKey { Head, Ears, Horns, Foot, Tail, Body };

struct PhotoKeypoint
{
	PhotoKey kind;
	float pos[3]; // map coordinates
};

// An animal at the moment of the shot (animals.h animalsPhotoSubjects).
struct PhotoSubject
{
	std::string species;
	std::string state;   // graze, idle, walk, alert, flee
	int value = 0;       // rand for a perfect picture of one
	float pos[3] = {};   // on the ground under it
	float heading = 0.0f; // rad, from +z towards +x
	std::vector<PhotoKeypoint> keys;
};

struct PhotoView
{
	float eye[3], forward[3]; // forward: unit; the camera has no roll (the horizon is level)
	float fovDeg;             // vertical
	float aspect;             // width / height
	float quality;            // the camera's, 0..1 (story.h PhotoCamera)
	float sun[3];             // unit, towards it
	float sunElevation;       // degrees
};

// One reason the price is what it is: a multiplier on it, and what the editor would say.
struct PhotoFact
{
	std::string id;   // stable, for tests and the album: "head-cut", "golden-hour", ...
	float factor;     // on the price; > 1 helped, < 1 cost
	std::string text; // a phrase for the note: "you cut off its head"
};

struct PhotoScore
{
	int price = 0;          // rand, a multiple of 10
	std::string species;    // the subject, empty if there's none
	int subjectValue = 0;   // its value for a perfect one
	float distance = 0.0f;  // m to it
	float share = 0.0f;     // of the frame it fills (its keypoints' span over the frame's, the larger way)
	std::vector<PhotoFact> facts; // most telling first
	std::string note;       // the editor's
};

// The ground's height at (x, z), for whether it hides a keypoint from the eye.
using PhotoGround = float (*)(float x, float z);

// The best-paying subject's score (the others in frame count as a group); no subject: a price of 0 and a note
// saying so.
PhotoScore photoScore(const PhotoView& view, const std::vector<PhotoSubject>& subjects, PhotoGround ground);
// The score as JSON (saved beside the picture, and tools/ctl.py "photo").
std::string photoJson(const PhotoScore& score);
