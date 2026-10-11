#pragma once

// Trees, boulders and grass scattered over the map. Trees and boulders get physics colliders.
// Call after simInit and courseInit (it keeps clear of the course); needs bgfx for the models.
void sceneryInit(const char* modelDir);
void sceneryShutdown();
// Draws what's near enough to the camera to matter; focus is where the sun's shadow map is.
void sceneryDraw(const float eye[3], const float focus[3]);
