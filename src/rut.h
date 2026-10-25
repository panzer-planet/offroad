#pragma once

#include <cstdint>
#include <vector>

// Ruts in soft ground (NOTES.md "Ruts: deformable soft ground"): how far below the original ground the soil
// has been pressed, in 5 cm cells kept in sparse 2 m chunks that exist only where a tyre has pressed.
// The physics thread owns it.
constexpr float kRutCell = 0.05f;   // m
constexpr int kRutChunkCells = 40;  // per side: 2 m chunks
constexpr float kRutUnit = 1e-4f;   // m per count (0.1 mm)

struct RutChunk
{
	int cx, cz; // chunk coordinates: world x / 2 m, floored
	uint16_t depth[kRutChunkCells * kRutChunkCells]; // counts of kRutUnit, row z * 40 + x
	bool dirty; // is in rutDirty
};

void rutClear();
int rutGeneration(); // bumped by rutClear (the renderer re-uploads)
// m below the original ground at (x, z), 0 where nothing has pressed.
float rutDepth(float x, float z);
// Presses (x, z) down to depth if it is shallower, never past cap (m). Returns how much deeper that made it (m).
float rutDeepen(float x, float z, float depth, float cap);
// Chunks written since the renderer last emptied this list (step 3 copies them at the frame boundary).
std::vector<RutChunk*>& rutDirty();
int rutChunkCount();
const RutChunk* rutChunkAt(int cx, int cz); // null where none exists (the renderer's uploads)
float rutMaxDepth(); // m, deepest cell anywhere
// Cells deeper than minDepth within radius of (x, z), as (x, depth, z) triples at their centres: the F3 view.
void rutCells(float x, float z, float radius, float minDepth, std::vector<float>& out);
