#pragma once

#include "sim.h"

// The title screen's scene behind the menu, on the cape at golden hour. Table View: a vehicle driving the coast road
// north from Table View to Bloubergstrand at 60 km/h, lights on, one long-lens shot of it slowly orbiting it, Table
// Mountain coming in first; there, a fade through black and the next vehicle (Defender, LC79, Corolla) from the start
// (later: the vehicle the story has the player in). OFFROAD_TITLE=chapmans,
// the old one (NOTES.md "Cinematic title screen"): Chapman's Peak Drive, the vehicles taking turns along it on a road
// driver, and a camera director cutting between shots. A segment is one vehicle's run: placed on the road, driven
// ~50 s or until it stops, leaves the road or rolls, then a fade through black to the next.

// Chapman's Peak (main: OFFROAD_TITLE=chapmans) instead of Table View, before titleInit.
void titleUseChapmans(bool on);
// After worldLoad: Chapman's Peak, finds the drive in the roads and the stretch of it to drive. False without it.
bool titleInit();
// Table View: the clearing round the vehicle where it sets off and the camera's orbit of it (scenery.h sceneryKeepClear).
// False on Chapman's Peak.
bool titleClearing(float& x, float& z, float& radius);
// Golden hour today on this map, as skyTime gives the moment: the sun sunDeg over the sea, as it goes down.
double titleSkyTime(double latDeg, double lonDeg, double utcOffset, float sunDeg = 1.5f);
// Segment n's vehicle id (vehicles/<id>), its turn in the rotation.
const char* titleVehicle(int segment);
// Table View, OFFROAD_TITLEEDIT: nudges the parked vehicle (m ahead and to its right, deg turned; it's dropped there
// again) and the shot (Parked's fields, added to). Returns the OFFROAD_TITLESHOT string for it; nullptr on Chapman's Peak.
const char* titleAdjust(float forward, float right, float turn, float back, float side, float up, float yaw, float pitch, float fov);
// Table View, tools/ctl.py "titleshot ...": the whole OFFROAD_TITLESHOT string at once, the vehicle dropped there.
const char* titleSet(const char* shot);
// Starts segment n with its vehicle already loaded: places it on the road, behind black that fades in.
void titleStart(int segment);
// Once a physics step: the road driver's pedals and steering.
DriverInput titleDrive();
// Table View: the other two vehicles coming the other way, each passing the one driven once a drive (a third and two
// thirds of the way), drawn only (no physics): its body sat on the ground under its wheels, its wheels turning. A
// vehicle's dimensions (vehicle.json's) for placing it.
struct TitlePasser
{
	float wheelbase, track, frontAxleOffset, bodyCentreHeight, radius;
};
// Passer n's (0 or 1) body and wheels' transforms (FL FR RL RR) now; false while it's off the road out of sight.
bool titlePasser(int n, const TitlePasser& dims, float body[16], float wheels[4][16]);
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
