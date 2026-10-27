#pragma once

#include "render.h"

// Streamed, variable-LOD terrain: a quadtree of 65 x 65 vertex nodes over the map (leaves 1 m,
// each level doubling), built on the world pool, uploaded here, geomorphed between levels.
// See NOTES.md, M7 stage 3.
struct TerrainStats
{
	int drawn, resident, pending; // nodes
	int triangles;
	int uploads, evicted; // this frame, main thread
};
// After renderInit and worldLoad. The root is built now so there is ground from the first frame.
void terrainInit();
void terrainShutdown();
// Streams and draws the ground for this frame's camera (renderBeginFrame sets it); the resident nodes round the
// eye, in view or not, cast into the shadow cascades they reach. focus: unused.
TerrainStats terrainDraw(const float eye[3], const float focus[3], const bgfx::TextureHandle textures[kGroundTextures]);
// The lakes and rivers (world.h worldWaterQuads): after everything solid, with the sea.
void terrainDrawWater(const float eye[3]);
// The reflection probe's face (render.h renderProbeFace) from eye: the nodes already there, a coarser cut than the
// scene's, no uploads, requests or shadows; no bridges, lakes or the ring past the map's edge.
void terrainDrawProbe(const float eye[3], const bgfx::TextureHandle textures[kGroundTextures]);
