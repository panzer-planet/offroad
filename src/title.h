#pragma once

#include "sim.h"

// The title screen's cinematic (NOTES.md "Cinematic title screen"): Chapman's Peak Drive at golden hour, the
// vehicles taking turns along it on a road driver, and a camera director cutting between shots, behind the menu.
// A segment is one vehicle's run: placed on the road, driven ~50 s or until it stops, leaves the road or rolls,
// then a fade through black to the next.

// After worldLoad: finds Chapman's Peak Drive in the roads and the stretch of it to drive. False without it.
bool titleInit();
// Golden hour today on this map, as skyTime gives the moment: the sun a few degrees over the sea.
double titleSkyTime(double latDeg, double lonDeg, double utcOffset);
// Segment n's vehicle id (vehicles/<id>), its turn in the rotation.
const char* titleVehicle(int segment);
// Starts segment n with its vehicle already loaded: places it on the road, behind black that fades in.
void titleStart(int segment);
// Once a physics step: the road driver's pedals and steering.
DriverInput titleDrive();
// Once a frame, after the physics: the director's camera, the black over the screen (0..1), and the sound's
// level for the camera's distance. next: the screen is black and the segment is over, start the next one.
struct TitleView
{
	float eye[3], at[3];
	float fov;   // vertical, degrees
	float black; // 0..1
	float level; // the sound's gain
	float focus, blur; // the depth of field (render.h renderSetFocus): on the car, the blur by the lens
	bool next;
};
TitleView titleFrame(float dt);
