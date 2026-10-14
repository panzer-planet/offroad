#pragma once

// Dust kicked up by the wheels: how much depends on wheelspin, speed and the surface (none off rock).
void dustUpdate(float dt);
// Draw after everything solid.
void dustDraw();
// Drops every puff, before another map: they'd hang over the new one at the old one's coordinates.
void dustClear();
