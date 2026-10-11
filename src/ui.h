#pragma once

struct GLFWwindow;

// Telemetry plots and the params panel. F1 toggles them.
void uiInit(GLFWwindow* window, const char* paramsPath);
void uiShutdown();
// Builds and draws the UI; call between renderBeginFrame and renderEndFrame.
void uiFrame(double simTime);
// True while ImGui has keyboard focus (typing in a field), so driving keys should be ignored.
bool uiWantsKeyboard();
