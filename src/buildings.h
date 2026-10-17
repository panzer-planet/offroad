#pragma once

// The map's buildings (world.h worldBuildings, from buildings.json): extruded from their footprints with a roof
// by kind and size, vertex-coloured by the map's palette (the Karoo's plaster and iron, the Cape's brick and
// tile; a church steeple), merged per 256 m chunk into one mesh per detail level, built on the world pool as the eye comes
// within range and dropped behind it; past that a far town of plain boxes; box colliders for those near the truck.
// See NOTES.md, Swartberg map.
void buildingsInit(); // after worldLoad and simInit
void buildingsShutdown();
// Streams chunks round eye, colliders round focus (the truck); glow 0..1 lights the windows (night).
void buildingsDraw(const float eye[3], const float focus[3], float glow);
// The reflection probe's face (render.h renderProbeFace) from eye: the chunks already built within 1 km, plain meshes,
// no shadows, streaming or far town.
void buildingsDrawProbe(const float eye[3], float glow);
// Buildings and chunks drawn this frame, for the HUD.
const char* buildingsStats();
// Chunks near the eye not built yet, or colliders not added (the loading screen waits for 0).
int buildingsPending();
void buildingsSetLoading(bool loading);
