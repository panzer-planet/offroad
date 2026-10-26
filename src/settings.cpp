#include "settings.h"
#include "json.h"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>

static GraphicsSettings s_settings;

GraphicsSettings& settings()
{
	return s_settings;
}

void settingsPreset(int level)
{
	level = std::clamp(level, 0, 3);
	GraphicsSettings preset;
	preset.showStats = s_settings.showStats;
	preset.timeOfDay = s_settings.timeOfDay;
	preset.sound = s_settings.sound;
	preset.masterVolume = s_settings.masterVolume;
	preset.musicVolume = s_settings.musicVolume;
	preset.effectsVolume = s_settings.effectsVolume;
	preset.minimap = s_settings.minimap;
	preset.fullscreen = s_settings.fullscreen;
	preset.vsync = s_settings.vsync; // the frame rate is the player's alone
	preset.frameCap = s_settings.frameCap;
	preset.resolution = level == 0 ? 0 : 2;
	// TAA on Medium and High (no dearer than MSAA 4x, calmer grass), which the ambient occlusion needs: its depth.
	// Medium's AO costs ~0.25 ms at Prince Albert. 8x is menu-only: ~+9 ms GPU on High in the valley.
	preset.antiAliasing = level == 0 ? 0 : 4;
	preset.shadows = preset.bloom = preset.ambientOcclusion = level > 0;
	preset.motionBlur = preset.lensFlare = level > 0;
	preset.depthOfField = level >= 2;
	preset.clouds = level >= 1 ? 2 : 1;
	preset.reflections = std::min(level, 2);
	preset.terrainDetail = preset.foliageDetail = level; // 3 is Ultra: the LOD distances pushed out again
	preset.viewDistance = std::min(level, 2);
	preset.textures = preset.anisotropy = level >= 2;
	s_settings = preset;
}

bool settingsLoad(const char* path)
{
	std::ifstream file(path);
	if (!file)
		return false;
	std::stringstream text;
	text << file.rdbuf();
	const Json j = Json::parse(text.str());
	GraphicsSettings& s = s_settings;
	auto level = [&](const char* key, int value, int max) { return std::clamp(int(j[key].num(float(value))), 0, max); };
	s.resolution = level("resolution", s.resolution, kResolutionLevels - 1);
	s.fullscreen = j["fullscreen"].num(s.fullscreen) != 0.0f;
	s.antiAliasing = level("antiAliasing", s.antiAliasing, 4);
	s.vsync = j["vsync"].num(s.vsync) != 0.0f;
	s.frameCap = level("frameCap", s.frameCap, 2);
	s.shadows = j["shadows"].num(s.shadows) != 0.0f;
	s.bloom = j["bloom"].num(s.bloom) != 0.0f;
	s.ambientOcclusion = j["ambientOcclusion"].num(s.ambientOcclusion) != 0.0f;
	s.motionBlur = j["motionBlur"].num(s.motionBlur) != 0.0f;
	s.depthOfField = j["depthOfField"].num(s.depthOfField) != 0.0f;
	s.lensFlare = j["lensFlare"].num(s.lensFlare) != 0.0f;
	s.clouds = level("clouds", s.clouds, 2);
	s.reflections = level("reflections", s.reflections, 2);
	s.terrainDetail = level("terrainDetail", s.terrainDetail, 3);
	s.foliageDetail = level("foliageDetail", s.foliageDetail, 3);
	s.viewDistance = level("viewDistance", s.viewDistance, 2);
	s.textures = level("textures", s.textures, 1);
	s.anisotropy = j["anisotropy"].num(s.anisotropy) != 0.0f;
	s.showStats = j["showStats"].num(s.showStats) != 0.0f;
	s.timeOfDay = level("timeOfDay", s.timeOfDay, 24);
	s.sound = j["sound"].num(s.sound) != 0.0f;
	s.masterVolume = level("masterVolume", s.masterVolume, 100);
	s.musicVolume = level("musicVolume", s.musicVolume, 100);
	s.effectsVolume = level("effectsVolume", s.effectsVolume, 100);
	s.minimap = level("minimap", s.minimap, 4);
	return true;
}

bool settingsSave(const char* path)
{
	std::error_code ignored;
	std::filesystem::create_directories(std::filesystem::path(path).parent_path(), ignored); // a packaged build's first save
	FILE* f = std::fopen(path, "w");
	if (!f)
		return false;
	const GraphicsSettings& s = s_settings;
	std::fprintf(f,
		"{\n  \"resolution\": %d,\n  \"fullscreen\": %s,\n  \"antiAliasing\": %d,\n  \"vsync\": %s,\n  \"frameCap\": %d,\n  \"shadows\": %s,\n  \"bloom\": %s,\n  \"ambientOcclusion\": %s,\n  \"motionBlur\": %s,\n  \"depthOfField\": %s,\n  \"lensFlare\": %s,\n  \"clouds\": %d,\n  \"reflections\": %d,\n"
		"  \"terrainDetail\": %d,\n  \"foliageDetail\": %d,\n  \"viewDistance\": %d,\n  \"textures\": %d,\n  \"anisotropy\": %s,\n  \"showStats\": %s,\n  \"timeOfDay\": %d,\n  \"sound\": %s,\n"
		"  \"masterVolume\": %d,\n  \"musicVolume\": %d,\n  \"effectsVolume\": %d,\n  \"minimap\": %d\n}\n",
		s.resolution, s.fullscreen ? "true" : "false", s.antiAliasing, s.vsync ? "true" : "false", s.frameCap, s.shadows ? "true" : "false", s.bloom ? "true" : "false", s.ambientOcclusion ? "true" : "false", s.motionBlur ? "true" : "false",
		s.depthOfField ? "true" : "false", s.lensFlare ? "true" : "false", s.clouds, s.reflections, s.terrainDetail,
		s.foliageDetail, s.viewDistance, s.textures, s.anisotropy ? "true" : "false", s.showStats ? "true" : "false", s.timeOfDay, s.sound ? "true" : "false",
		s.masterVolume, s.musicVolume, s.effectsVolume, s.minimap);
	return std::fclose(f) == 0;
}

void settingsRenderSize(int& maxWidth, int& maxHeight)
{
	static constexpr int kSizes[kResolutionLevels][2] = {{1280, 720}, {1600, 900}, {1920, 1080}, {2560, 1440}, {3840, 2160}};
	maxWidth = kSizes[s_settings.resolution][0];
	maxHeight = kSizes[s_settings.resolution][1];
}

float settingsTerrainRange()
{
	static constexpr float kRanges[] = {1.5f, 2.0f, 4.0f, 6.0f};
	return kRanges[s_settings.terrainDetail];
}

float settingsFoliageMeshScale()
{
	static constexpr float kScales[] = {1.0f, 1.0f, 1.0f, 0.6f};
	return kScales[s_settings.foliageDetail];
}

float settingsBuildingScale()
{
	static constexpr float kScales[] = {1.0f, 1.0f, 2.5f, 4.0f};
	return kScales[s_settings.foliageDetail];
}

float settingsFoliageScale()
{
	static constexpr float kScales[] = {1.6f, 1.0f, 0.3f, 0.15f};
	return kScales[s_settings.foliageDetail];
}

void settingsGrass(float& range, float& density)
{
	static constexpr float kRanges[] = {25.0f, 45.0f, 200.0f, 300.0f}, kDensities[] = {0.5f, 0.7f, 1.0f, 1.0f};
	range = kRanges[s_settings.foliageDetail];
	density = kDensities[s_settings.foliageDetail];
}

float settingsFarPlane()
{
	// The far plane; the atmosphere's haze does the rest (the Hottentots Holland are ~50 km from the Flats).
	static constexpr float kDistances[] = {24000.0f, 30000.0f, 80000.0f};
	return kDistances[s_settings.viewDistance];
}

double settingsFramePeriod()
{
	static constexpr double kPeriods[] = {1.0 / 30.0, 1.0 / 60.0, 0.0};
	return kPeriods[s_settings.frameCap];
}
