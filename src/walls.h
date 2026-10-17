#pragma once

// Retaining walls where a road on fill runs beside a lower one (an interchange's ramp climbing to its flyover beside
// the freeway): the 1 m terrain can't make the near-vertical step between them, which drew as a jagged dark face. Found
// at load along the freeways' and main roads' edges (the ground falling more than 1.5 m within a few metres, onto
// another road), each is a concrete wall at the lower road's edge with a parapet, and a flat concrete shoulder over the
// fill from the upper road's edge to it, hiding the step; static colliders with them.

// After worldLoad and simInit (for the colliders).
void wallsInit();
void wallsShutdown();
// With the scene, near the eye.
void wallsDraw(const float eye[3]);
