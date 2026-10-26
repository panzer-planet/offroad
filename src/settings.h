#pragma once

constexpr int kResolutionLevels = 5;

// Player-facing graphics options, edited in the pause menu and kept in a small JSON file.
struct GraphicsSettings
{
	int resolution = 2;    // render size cap: 0 1280x720, 1 1600x900, 2 1920x1080, 3 2560x1440, 4 3840x2160
	bool fullscreen = false; // on the window's monitor; below the desktop mode's size it switches the monitor to the render size (main.cpp; F11)
	int antiAliasing = 4;  // 0 off, 1 MSAA 2x, 2 MSAA 4x, 3 MSAA 8x, 4 TAA (no MSAA)
	bool vsync = true;
	int frameCap = 1;      // 0 30 fps, 1 60 fps, 2 none
	bool shadows = true;
	bool bloom = true;     // the glow round bright light (render.cpp, fs_bloom)
	bool ambientOcclusion = true; // the sky's light shut out round things (fs_ao); with TAA or no anti-aliasing only
	bool motionBlur = true;   // the camera's: a 180 degree shutter (fs_motion); with TAA or no anti-aliasing only
	bool depthOfField = false; // a little blur beyond the truck (fs_dof); with TAA or no anti-aliasing only
	bool lensFlare = true;    // the sun's ghosts and star in the glass (fs_tonemap)
	int clouds = 1;        // 0 off, 1 a flat layer, 2 volumetric (render.cpp, fs_clouds)
	int reflections = 1;   // 0 the sky only, 1 the world round the truck (a probe, a face a frame), 2 two faces a frame
	int terrainDetail = 1; // 0 low, 1 medium, 2 high (high is for the 30 fps target), 3 ultra (LOD distances pushed out again)
	int foliageDetail = 1; // 0 low, 1 medium, 2 high, 3 ultra
	int textures = 0;      // the ground's: 0 normal (1K), 1 high (2K, assets/textures/2k/)
	bool anisotropy = false; // anisotropic filtering at the GPU's most (bgfx has no levels): sharp ground far off, ~15% fps
	int viewDistance = 1;  // 0 near, 1 normal, 2 far
	bool showStats = true; // the debug view: the text lines at the top of the screen, the animals on the map
	int timeOfDay = 0;     // 0 real time, 1-24 a fixed hour (00:00-23:00) on today's date
	bool sound = false;    // all game sound; off by default until the engine synth is sorted out
	int masterVolume = 100, musicVolume = 100, effectsVolume = 100; // 0-100 (audio.h audioSetVolumes)
	int minimap = 1;       // 0 off, 1 2.4 km, 2 8 km, 3 25 km, 4 the whole map across

	bool operator==(const GraphicsSettings&) const = default;
};

GraphicsSettings& settings();
// 0 low, 1 medium (both 60 fps at 1080p on this Mac), 2 high (the 30 fps target), 3 ultra (High with every LOD
// distance pushed out, for the big cards); keeps showStats,
// the time of day, sound and its volumes, the minimap, full screen, VSync and the frame rate cap.
void settingsPreset(int level);
bool settingsLoad(const char* path);
bool settingsSave(const char* path);

// What the levels mean to the systems that use them.
void settingsRenderSize(int& maxWidth, int& maxHeight);
float settingsTerrainRange();   // LOD range in node sizes
float settingsBuildingScale();  // x the buildings' detailed and close mesh distances
float settingsFoliageMeshScale(); // x the foliage mesh levels' thresholds (< 1 holds them farther; the *Far twig mesh before an impostor is left)
float settingsFoliageScale();   // > 1 makes every foliage LOD threshold stricter
float settingsFarPlane();       // m, the view distance
void settingsGrass(float& range, float& density); // grass field reach (m) and density (0..1)
double settingsFramePeriod();   // s, 0 when uncapped
