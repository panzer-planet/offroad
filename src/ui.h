#pragma once

struct DriverInput;
struct GLFWwindow;

struct FrameStats
{
	float frameMs;   // wall time since the last frame
	float physicsMs; // spent in simStep this frame
	int steps;       // physics steps this frame
	float droppedMs; // sim time cut by the 50 ms catch-up cap
};

// Telemetry plots and the params panel. F1 toggles them.
void uiInit(GLFWwindow* window, const char* paramsPath);
void uiShutdown();
// Builds and draws the UI; call between renderBeginFrame and renderEndFrame.
void uiFrame(double simTime, const FrameStats& stats, bool autopilot);
// Call after every simStep: feeds the 30 s recorder that F2 writes to recordings/*.csv.
void uiRecordStep(double simTime, const DriverInput& input);
// True while ImGui has keyboard focus (typing in a field), so driving keys should be ignored.
bool uiWantsKeyboard();
// True while the mouse is over a UI window, so drags there don't move the camera.
bool uiWantsMouse();
