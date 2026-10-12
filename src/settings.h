#pragma once

// Player-facing graphics options, edited in the pause menu and kept in a small JSON file.
struct GraphicsSettings
{
	int resolution = 2;    // render size cap: 0 1280x720, 1 1600x900, 2 1920x1080
	int antiAliasing = 2;  // 0 off, 1 MSAA 2x, 2 MSAA 4x
	bool vsync = true;
	bool shadows = true;
	int terrainDetail = 1; // 0 low, 1 medium, 2 high
	int foliageDetail = 1; // 0 low, 1 medium, 2 high
	int viewDistance = 1;  // 0 near, 1 normal, 2 far
	bool showStats = true; // the debug text lines at the top of the screen

	bool operator==(const GraphicsSettings&) const = default;
};

GraphicsSettings& settings();
void settingsPreset(int level); // 0 low, 1 medium, 2 high; keeps showStats
bool settingsLoad(const char* path);
bool settingsSave(const char* path);

// What the levels mean to the systems that use them.
void settingsRenderSize(int& maxWidth, int& maxHeight);
float settingsTerrainRange();   // LOD range in node sizes
float settingsFoliageScale();   // > 1 makes every foliage LOD threshold stricter
float settingsFogDensity();     // per metre
