#pragma once

#include <string>

struct DriverInput;
struct GLFWwindow;

struct FrameStats
{
	float frameMs;   // wall time since the last frame
	float physicsMs; // spent in simStep this frame
	int steps;       // physics steps this frame
	float droppedMs; // sim time cut by the 50 ms catch-up cap
};

// Telemetry plots and the params panel. F1 toggles them. The panel edits vehicles/<id>/vehicle.json
// and sound.json (hot reloaded when it changes on disk) and switches to the other vehicles next to it.
void uiInit(GLFWwindow* window, const char* vehicleFile);
// Switches to another vehicle file: the truck is rebuilt where it stands.
void uiLoadVehicle(const char* vehicleFile);
void uiShutdown();
enum class UiAction { None, Pause, Resume, Restart, Drive, Story, Title, Quit };
// Builds and draws the UI; call between renderBeginFrame and renderEndFrame. Esc pauses; while
// paused it draws the pause menu (graphics settings edit settings() live) and returns its choice.
// headlights: 0 off, 1 low beam, 2 high beam, for the dashboard lamps.
UiAction uiFrame(double simTime, const FrameStats& stats, bool autopilot, bool paused, int headlights);
// Drawn inside the UI's frame after the HUD (story.h storyOverlay), null for none; hides the minimap with it.
void uiSetOverlay(void (*draw)());
// The cutscenes' title font (Cinzel), null if it's missing: draw with ImGui's AddText at any size.
struct ImFont;
ImFont* uiTitleFont();
// A cutscene: the HUD (dashboard, map, messages, the debug text) hidden, the overlay alone.
void uiSetCutscene(bool cutscene);
bool uiCutscene();
// The photo camera raised (0..1: the viewfinder fades in) at a zoom (x, for its readout); a white flash as one's taken.
void uiSetViewfinder(float raised, float zoom);
void uiFlash();
// The photo just taken's score (photo.h): its price and the editor's note on a card for a few seconds.
struct PhotoScore;
void uiPhotoResult(const PhotoScore& score);
// Holds the card up a frame longer (Marlene still reading it out).
void uiPhotoKeep();
// On foot: the dashboard gives way to a dot where the eyes point.
// yaw: where the eyes look (rad, from +z towards +x), for the maps, which follow the person then.
void uiSetOnFoot(bool onFoot, float yaw = 0.0f);
// The F1 panels shut, as a map loads; or opened or shut as F1 does (tools/ctl.py "key f1").
void uiHidePanels();
void uiTogglePanels();
// Everything but the pause menu hidden (tools/ctl.py "hud 0"), for clean screenshots.
void uiSetHidden(bool hidden);
bool uiHidden();
// The backbuffer size in pixels, whenever it changes (ImGui works in window points).
void uiSetRenderSize(int width, int height);
// The map's image, once after worldLoad (and provingInit, for its obstacles); Tab (main.cpp) toggles
// the full map over the minimap. It opens on the whole map; uiMapZoom (OFFROAD_EVENTS t:k) zooms it
// in by factor about the truck. While it is open it takes the mouse (uiWantsMouse), the right stick
// and the triggers.
void uiMapInit();
// Frees the map's image and forgets the trail and the full map's view, before another map's uiMapInit.
void uiMapShutdown();
void uiMapToggle();
void uiMapZoom(float factor);
bool uiMapOpen();
// A message over the view for a few seconds (the road autopilot's hand-backs).
void uiMessage(const char* text);
// The road autopilot's destination (roaddriver.h roadAutopilot): routed from the truck, drawn on both maps; says how
// far and how long, or why there's no route (false).
bool uiSetDestination(float x, float z);
// Each frame the player drives a route themselves: follows their progress along it and, like a satnav, re-plans it
// from where they are when they leave it (a wrong turn), or ends it on arrival.
void uiFollowRoute(double now);
// Call after every simStep: feeds the 30 s recorder that F2 writes to recordings/*.csv.
void uiRecordStep(double simTime, const DriverInput& input);
// This frame's raw stick (-1..1, as the pad reports it) and the steering sent to the sim, for the plots.
void uiSetSteering(float stick, float command);
// True while ImGui has keyboard focus (typing in a field), so driving keys should be ignored.
bool uiWantsKeyboard();
// True while the mouse is over a UI window, so drags there don't move the camera.
bool uiWantsMouse();
// The proving ground's overlay for the next uiFrame: text over a world position (big = a station
// sign), and the station panel (lines) with a warning banner (empty for none).
void uiLabel(const float pos[3], const char* text, bool big);
void uiPanel(const char* text, const char* warning);
// The title screen, one frame: pick a map and a vehicle (ids in, the chosen ids out). Returns Drive,
// Story or Quit when chosen. Call between renderBeginFrame and renderEndFrame, after uiInit. black (0..1): over the
// title's cinematic, its fade, with the menu to one side; under 0, the sky-only title's dimmed, centred menu.
UiAction uiTitle(std::string& map, std::string& vehicle, float black = -1.0f);
// The loading screen, one frame: the map's name and a bar (0..1) over everything; no map: the startup
// splash (the game's name); a progress under 0: only the dark background.
void uiLoading(const std::string& map, float progress);
