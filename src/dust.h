#pragma once

// Dust kicked up by the wheels: how much depends on wheelspin, speed and the surface (none off rock).
// In water (waterLevelAt): spray, foam and a wake instead, and the truck wet and dripping after.
void dustUpdate(float dt);
// Before drawing the truck: its wet line and how wet (render.h renderSetWet); clear that after.
void dustWetTruck();
// Draw after everything solid.
void dustDraw();
// Drops every puff, before another map: they'd hang over the new one at the old one's coordinates.
void dustClear();
