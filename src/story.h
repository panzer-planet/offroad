#pragma once

// Story mode (the main menu's Story): the game's stages in order, each a map with its own rules, run by main.cpp
// through storyUpdate. For now: the opening (a placeholder card for the cutscene to come), the camera store (no
// vehicle: buy a first camera with R4000 and take a photo, the tutorial, then F at the door), leaving Cape Town on the
// N1 in the Corolla at golden hour (a placeholder for the opening cinematic: the road autopilot and the chase camera),
// and "to be continued". Nothing is saved yet.

// A camera the player can own: what it frames (vertical field of view, degrees, wide and fully zoomed) and how good
// its pictures are (0..1, for the scoring to come).
struct PhotoCamera
{
	const char* name;
	int price;           // rand
	float wideFov, teleFov;
	float quality;
	const char* blurb;
};
// The camera outside Story mode (free roam): the store's best.
const PhotoCamera& photoDefaultCamera();

enum class StoryStage { None, Opening, Store, Leaving, End };

void storyStart(); // from the main menu: the opening, then the store
void storyStop();  // back to the menu
// Straight to the N1 stage with the store's best camera bought (tools/ctl.py "story n1", for working on the cinematic).
void storyStartLeaving();
StoryStage storyStage();
// What the current stage needs loaded, and where the vehicle starts (false: the map's own spawn).
const char* storyMap();
const char* storyVehicle();
bool storySpawn(float& x, float& z, float& headingDeg);
// The sky's fixed hour for the stage (0-23), -1 for the player's setting.
int storyHour();
// The camera bought in the store; null before.
const PhotoCamera* storyCamera();

struct StoryInput
{
	float dt;
	const char* map; // the one loaded: a stage waits for its own
	bool loading, paused;
	float eye[3], look[3]; // the camera, and the unit direction it looks
	bool onFoot;
	bool use, exit, skip;   // E, F, Space / Enter: pressed this frame
	bool moved;             // walked this frame
	bool raised, photoTaken; // the photo camera up; a photo taken this frame
};
struct StoryOutput
{
	bool hideVehicle = false; // the player has none yet: don't draw the truck
	bool lockOnFoot = false;  // F is the stage's (the door), not getting into the truck
	bool freeze = false;      // no walking (a card is up)
	bool letterbox = false;
	bool startWalker = false; // put the person here, looking along yaw (rad)
	float walkerX = 0.0f, walkerY = -1e9f, walkerZ = 0.0f, walkerYaw = 0.0f; // y: on a floor over the ground
	bool driveTo = false;     // the road autopilot to here
	float driveX = 0.0f, driveZ = 0.0f;
	bool reload = false;      // the next stage's map (storyMap, storyVehicle)
	bool toTitle = false;     // the story's done: the main menu
};
// Once a frame while a stage runs (after the map has loaded).
StoryOutput storyUpdate(const StoryInput& in);
// The map's going (main.cpp's teardown): the stage's meshes freed, its colliders forgotten with the physics world.
void storyUnload();
// The stage's own geometry (the store), after the scenery.
void storyDraw();
// The stage's own camera this frame (the opening cinematic's), false if it has none: main.cpp films it as the title's.
struct DepartureView;
bool storyShot(float dt, DepartureView& view);
// Its cards, tutorial, prompts and money, inside the UI's frame (ImGui).
void storyOverlay();
