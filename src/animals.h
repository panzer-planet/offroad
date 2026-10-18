#pragma once

#include "photo.h"

#include <string>
#include <vector>

// Wild animals (hares, kudu, ...) round the truck: skinned, animated models (skinned.h) that graze, wander, look up
// at an approaching vehicle and run from it. Species and where they live are in assets/animals/animals.json; a map
// lists the ones it has there. Spawned by 256 m cells round the truck, each cell's animals the same every visit.
// No collision: the truck drives through them (they get out of the way first).

// After worldLoad. dir holds animals.json and the models; mapName picks the species that live on it.
void animalsInit(const char* dir, const char* mapName);
void animalsShutdown();
// Moves them on by dt (s), what worries them at threat (map coordinates) going speed m/s: the truck, or a person on
// foot (onFoot), who gets nearer before they look up, and nearer still creeping.
void animalsUpdate(float dt, const float threat[3], float speed, bool onFoot = false);
// After the scenery; eye is the camera's.
void animalsDraw(const float eye[3]);
// A group of each species round (x, z), 10 m apart (tools/ctl.py's "animals at").
void animalsSpawnAt(float x, float z);
// Count of a species penned in the box x0..x1, z0..z1 (the enclosure map): nothing else spawns, and they stay
// inside it whatever scares them, one herd of each species. wariness scales how near anything gets before they look
// up or run (penned animals are used to people). Called again (same box) it adds another species to the pen.
void animalsPen(const char* species, int count, float x0, float z0, float x1, float z1, float wariness = 1.0f);
// Tame: nothing scares them (tools/ctl.py's "animals tame"), for looking at their clips.
void animalsSetTame(bool tame);
// The nearest count to (x, z), nearest first, as a JSON array of {species, x, y, z, distance, heading (deg), state}.
std::string animalsJson(float x, float z, int count);
// The nth nearest to (x, z): its position and heading (rad, from +z towards +x); false if there aren't that many.
bool animalsNearest(float x, float z, int n, float pos[3], float* heading);
// A line for the stats overlay: counts by species and state.
const char* animalsStats();
// Every animal's x, z (map coordinates), in turn: the map's red dots with the debug view on.
std::vector<float> animalsPositions();
// The animals within range (m) of eye, with the photo scorer's keypoints where they stand in their last pose (the
// ones drawn lately: the others haven't been posed).
std::vector<PhotoSubject> animalsPhotoSubjects(const float eye[3], float range);
