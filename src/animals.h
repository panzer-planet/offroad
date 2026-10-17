#pragma once

// Wild animals (hares, kudu, ...) round the truck: skinned, animated models (skinned.h) that graze, wander, look up
// at an approaching vehicle and run from it. Species and where they live are in assets/animals/animals.json; a map
// lists the ones it has there. Spawned by 256 m cells round the truck, each cell's animals the same every visit.
// No collision: the truck drives through them (they get out of the way first).

// After worldLoad. dir holds animals.json and the models; mapName picks the species that live on it.
void animalsInit(const char* dir, const char* mapName);
void animalsShutdown();
// Moves them on by dt (s), the truck at truck (map coordinates) going speed m/s.
void animalsUpdate(float dt, const float truck[3], float speed);
// After the scenery; eye is the camera's.
void animalsDraw(const float eye[3]);
// A line for the stats overlay: counts by species and state.
const char* animalsStats();
