#include "audio.h"
#include "chassis.h"
#include "course.h"
#include "json.h"
#include "dust.h"
#include "grass.h"
#include "model.h"
#include "proving.h"
#include "render.h"
#include "roaddriver.h"
#include "animals.h"
#include "buildings.h"
#include "scenery.h"
#include "settings.h"
#include "sim.h"
#include "sky.h"
#include "terrain.h"
#include "title.h"
#include "ui.h"
#include "world.h"

#include <bx/math.h>
#include <bx/platform.h>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#if BX_PLATFORM_OSX
#	define GLFW_EXPOSE_NATIVE_COCOA
#elif BX_PLATFORM_WINDOWS
#	define GLFW_EXPOSE_NATIVE_WIN32
#else
#	define GLFW_EXPOSE_NATIVE_X11
#endif
#include <GLFW/glfw3native.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <future>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

// The play area's edge (the edge wall, world.h worldPlayEdge) as a faint curtain fading in over the last 150 m before
// it, as the "turn back" message does: only the stretches of the line round its point nearest the truck, standing on
// the ground (or the water), the falloff round that point widening with the distance (renderBarrier, fs_barrier).
static void drawBarrier()
{
	if (!worldMap().real)
		return;
	float m[16];
	simBodyTransform(m);
	float cx, cz;
	const float d = worldPlayEdge(m[12], m[14], &cx, &cz);
	const float f = std::clamp(1.0f - d / 150.0f, 0.0f, 1.0f);
	if (f <= 0.0f)
		return;
	const float fade = f * f, push = std::clamp(-d / 3.0f, 0.0f, 1.0f);
	const float radius = 40.0f + 0.5f * std::max(d, 0.0f), reach = 2.2f * radius, step = 2.0f, period = 700.0f; // m
	auto ground = [](float x, float z) { return std::max(worldHeight(x, z), waterLevelAt(x, z)); };
	const float centre[3] = {cx, ground(cx, cz), cz};
	const std::vector<float>& edges = worldMap().playEdges;
	static std::vector<float> columns;
	for (size_t e = 0; e + 3 < edges.size(); e += 4) {
		const float x0 = edges[e], z0 = edges[e + 1], x1 = edges[e + 2], z1 = edges[e + 3];
		const bool alongX = z0 == z1;
		const float px = std::clamp(cx, x0, x1), pz = std::clamp(cz, z0, z1), off = std::hypot(px - cx, pz - cz);
		if (off >= reach)
			continue;
		const float half = std::sqrt(reach * reach - off * off), mid = alongX ? px : pz;
		const float lo = std::max(mid - half, alongX ? x0 : z0), hi = std::min(mid + half, alongX ? x1 : z1);
		const int n = std::max(int(std::ceil((hi - lo) / step)), 1) + 1;
		const float base = std::floor(lo / period) * period; // the pattern's place along the line: whole periods off
		columns.clear();
		for (int i = 0; i < n; ++i) {
			const float s = lo + (hi - lo) * float(i) / float(n - 1), x = alongX ? s : x0, z = alongX ? z0 : s;
			columns.insert(columns.end(), {x, ground(x, z), z, s - base});
		}
		renderBarrier(columns.data(), n, 5.0f, centre, radius, fade, push);
	}
}

// The monitor holding the window's centre (the primary if none does).
static GLFWmonitor* monitorOf(GLFWwindow* w)
{
	int x, y, width, height, count;
	glfwGetWindowPos(w, &x, &y);
	glfwGetWindowSize(w, &width, &height);
	x += width / 2;
	y += height / 2;
	GLFWmonitor** monitors = glfwGetMonitors(&count);
	for (int i = 0; i < count; ++i) {
		int mx, my;
		const GLFWvidmode* mode = glfwGetVideoMode(monitors[i]);
		glfwGetMonitorPos(monitors[i], &mx, &my);
		if (mode && x >= mx && x < mx + mode->width && y >= my && y < my + mode->height)
			return monitors[i];
	}
	return glfwGetPrimaryMonitor();
}

static void* nativeWindow(GLFWwindow* w)
{
#if BX_PLATFORM_OSX
	return glfwGetCocoaWindow(w);
#elif BX_PLATFORM_WINDOWS
	return glfwGetWin32Window(w);
#else
	return (void*)(uintptr_t)glfwGetX11Window(w);
#endif
}

static void* nativeDisplay()
{
#if BX_PLATFORM_LINUX
	return glfwGetX11Display();
#else
	return nullptr;
#endif
}

static float axis(GLFWwindow* w, int positiveKey, int negativeKey)
{
	return float(glfwGetKey(w, positiveKey) == GLFW_PRESS) - float(glfwGetKey(w, negativeKey) == GLFW_PRESS);
}

// Column-major model matrix: yaw about +Y so local +X points along (ax, az), then translate.
static void yawMatrix(float x, float y, float z, float ax, float az, float out[16])
{
	const float m[16] = {ax, 0, az, 0, 0, 1, 0, 0, -az, 0, ax, 0, x, y, z, 1};
	std::copy(std::begin(m), std::end(m), out);
}

// Mouse wheel: GLFW only reports it through a callback. Installed before ImGui's, which chains to it.
static float s_scroll;
static void onScroll(GLFWwindow*, double, double y)
{
	s_scroll += float(y);
}

static float approach(float value, float target, float maxDelta)
{
	return value + std::clamp(target - value, -maxDelta, maxDelta);
}

int main(int argc, char** argv)
{
	// No --map: the title screen picks the map and vehicle.
	// --map <name>: a folder in assets/maps, or the procedural testground.
	// --spawn <x> <z>: start somewhere else on the map (metres from its centre), for looking around.
	// --vehicle <id>: vehicles/<id>/vehicle.json (default the Defender).
	std::string mapName = "sani";
	bool title = true;
	std::string vehicle = "defender110";
	bool customSpawn = false;
	float spawnX = 0.0f, spawnZ = 0.0f;
	for (int i = 1; i + 1 < argc; ++i) {
		if (std::string(argv[i]) == "--map") {
			mapName = argv[++i];
			title = false;
		}
		else if (std::string(argv[i]) == "--vehicle")
			vehicle = argv[++i];
		else if (std::string(argv[i]) == "--spawn" && i + 2 < argc) {
			customSpawn = true;
			spawnX = std::strtof(argv[++i], nullptr);
			spawnZ = std::strtof(argv[++i], nullptr);
		}
	}
	if (!glfwInit()) {
		std::fprintf(stderr, "glfwInit failed\n");
		return 1;
	}
	// GLFW's table knows the wired Xbox 360 pad's firmware versions 0 and 1 on macOS, not 0x110 (a
	// generic 360 pad on the dev Mac): same layout. ponytail: one line per pad that turns up.
	glfwUpdateGamepadMappings("030000005e0400008e02000010010000,X360 Controller,a:b0,b:b1,back:b9,dpdown:b12,dpleft:b13,dpright:b14,"
		"dpup:b11,guide:b10,leftshoulder:b4,leftstick:b6,lefttrigger:a2,leftx:a0,lefty:a1,rightshoulder:b5,rightstick:b7,"
		"righttrigger:a5,rightx:a3,righty:a4,start:b8,x:b2,y:b3,platform:Mac OS X,");
	glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
	// 85% of the main screen's usable area, centred: room for both panels and the dashboard.
	int areaX = 0, areaY = 0, areaW = 1280, areaH = 720;
	if (GLFWmonitor* monitor = glfwGetPrimaryMonitor())
		glfwGetMonitorWorkarea(monitor, &areaX, &areaY, &areaW, &areaH);
	const int windowW = std::clamp(areaW * 85 / 100, 1280, 1920), windowH = std::clamp(areaH * 85 / 100, 720, 1080);
	int windowX = areaX + (areaW - windowW) / 2, windowY = areaY + (areaH - windowH) / 2;
	int windowSize[2] = {windowW, windowH};
	// OFFROAD_WINDOW="x y w h": for measuring on another screen without taking the focus.
	if (const char* place = std::getenv("OFFROAD_WINDOW"); place && std::sscanf(place, "%d %d %d %d", &windowX, &windowY, &windowSize[0], &windowSize[1]) == 4) {
		glfwWindowHint(GLFW_FOCUSED, GLFW_FALSE);
		glfwWindowHint(GLFW_FOCUS_ON_SHOW, GLFW_FALSE);
	}
	glfwWindowHint(GLFW_POSITION_X, windowX);
	glfwWindowHint(GLFW_POSITION_Y, windowY);
	GLFWwindow* window = glfwCreateWindow(windowSize[0], windowSize[1], "Offroad", nullptr, nullptr);
	if (!window) {
		std::fprintf(stderr, "glfwCreateWindow failed\n");
		glfwTerminate();
		return 1;
	}
	glfwSetWindowSizeLimits(window, 1280, 720, 1920, 1080);

	// Never more than 1920 x 1080 pixels: the Vega 20 can't fill a 4K Retina backbuffer at 60 fps.
	// GLFW's Retina hint only covers OpenGL views, so the backbuffer is sized here from the window's
	// points (the window is capped at 1080p above) and Metal scales it onto the Retina layer.
	// The graphics setting lowers the cap further (720p/900p), scaled to keep the window's shape.
	settingsLoad(OFFROAD_SETTINGS_FILE); // missing file: defaults
	// Full screen (the setting, or F11 anywhere): borderless on the window's monitor at its desktop mode, so no
	// mode switch, and Alt-Tab doesn't minimise it; leaving puts the window back where it was. Measuring windows
	// (OFFROAD_WINDOW) stay windowed.
	glfwSetWindowAttrib(window, GLFW_AUTO_ICONIFY, GLFW_FALSE);
	const bool placed = std::getenv("OFFROAD_WINDOW") != nullptr;
	int windowed[4] = {windowX, windowY, windowSize[0], windowSize[1]};
	bool fullscreenKey = false;
	auto syncFullscreen = [&] {
		const bool key = glfwGetKey(window, GLFW_KEY_F11) == GLFW_PRESS;
		if (key && !fullscreenKey)
			settings().fullscreen = !settings().fullscreen;
		fullscreenKey = key;
		const bool want = settings().fullscreen && !placed;
		if (want == (glfwGetWindowMonitor(window) != nullptr))
			return;
		if (want) {
			glfwGetWindowPos(window, &windowed[0], &windowed[1]);
			glfwGetWindowSize(window, &windowed[2], &windowed[3]);
			GLFWmonitor* monitor = monitorOf(window);
			const GLFWvidmode* mode = glfwGetVideoMode(monitor);
			glfwSetWindowMonitor(window, monitor, 0, 0, mode->width, mode->height, mode->refreshRate);
		} else {
			glfwSetWindowMonitor(window, nullptr, windowed[0], windowed[1], windowed[2], windowed[3], 0);
		}
	};
	auto renderSize = [&](int& w, int& h) {
		syncFullscreen(); // first: going full screen changes the size
		glfwGetWindowSize(window, &w, &h);
		int maxW, maxH;
		settingsRenderSize(maxW, maxH);
		const float scale = std::min({1.0f, float(maxW) / float(std::max(w, 1)), float(maxH) / float(std::max(h, 1))});
		w = int(float(w) * scale);
		h = int(float(h) * scale);
	};
	int width, height;
	renderSize(width, height);
	if (!renderInit(nativeWindow(window), nativeDisplay(), width, height)) {
		std::fprintf(stderr, "bgfx::init failed\n");
		glfwTerminate();
		return 1;
	}
	renderLoadBuildingMaterials(OFFROAD_TEXTURE_DIR "buildings/");

	simInit();
	glfwSetScrollCallback(window, onScroll);
	uiInit(window, (OFFROAD_VEHICLE_DIR + vehicle + "/vehicle.json").c_str());
	uiSetRenderSize(width, height);

	// Measuring without the keyboard (never sent to another game window): OFFROAD_PRESET=0-2 picks a
	// preset and isn't saved, OFFROAD_DRIVE="throttle steer" holds the pedals, OFFROAD_CAMERA="yaw
	// pitch distance [spin]" sets the orbit (radians, m, rad/s turning it round; a pitch below the player's lets the eye down to the ground, for
	// looking under the truck), OFFROAD_AA=0-4 the anti-aliasing, OFFROAD_AO=0/1 the
	// ambient occlusion, OFFROAD_REFLECTIONS=0-2 the reflections, OFFROAD_VSYNC=0 neither vsync nor a frame cap and OFFROAD_POST=1,0,1 the motion blur, depth of field and lens flare (with a preset, so unsaved).
	if (const char* preset = std::getenv("OFFROAD_PRESET")) {
		settingsPreset(std::clamp(std::atoi(preset), 0, 2));
		if (const char* aa = std::getenv("OFFROAD_AA"))
			settings().antiAliasing = std::clamp(std::atoi(aa), 0, 4);
		if (const char* ao = std::getenv("OFFROAD_AO"))
			settings().ambientOcclusion = std::atoi(ao) != 0;
		if (const char* reflections = std::getenv("OFFROAD_REFLECTIONS"))
			settings().reflections = std::clamp(std::atoi(reflections), 0, 2);
		if (const char* vsync = std::getenv("OFFROAD_VSYNC"); vsync && std::atoi(vsync) == 0) { // uncapped, for measuring
			settings().vsync = false;
			settings().frameCap = 2;
		}
		if (int blur, focus, flare; std::getenv("OFFROAD_POST") && std::sscanf(std::getenv("OFFROAD_POST"), "%d,%d,%d", &blur, &focus, &flare) == 3) {
			settings().motionBlur = blur != 0;
			settings().depthOfField = focus != 0;
			settings().lensFlare = flare != 0;
		}
	}
	// OFFROAD_SHOTS="prefix t1 t2 ...": a screenshot at each wall time (s), as <prefix><t>.tga (<t> as given: 12, 12.5,
	// 12.05).
	char shotPrefix[256] = "";
	std::vector<float> shotTimes;
	if (const char* shots = std::getenv("OFFROAD_SHOTS")) {
		int used = 0;
		float t;
		for (std::sscanf(shots, "%255s%n", shotPrefix, &used); std::sscanf(shots += used, "%f%n", &t, &used) == 1;)
			shotTimes.push_back(t);
	}
	auto takeShots = [&](double wall) { // before renderEndFrame: the shot is of the frame it ends
		if (!shotTimes.empty() && wall >= shotTimes.front()) {
			char t[32];
			std::snprintf(t, sizeof t, "%g", shotTimes.front());
			const std::string path = std::string(shotPrefix) + t + ".tga";
			renderScreenshot(path.c_str());
			shotTimes.erase(shotTimes.begin());
		}
	};
	// OFFROAD_EVENTS="t:r t:p2 t:x,z t:vlandcruiser70 t:h t:o13 t:l ...": at wall time t respawn, pick preset
	// n, teleport to (x, z) facing north (t:x,z,heading in degrees for another way), switch vehicle, cycle the headlights, toggle the full map (t:m), zoom it in by f about the truck (t:kf), set the minimap range (t:n0-4, as in the menu), set the time of day (0 real, 1-24
	// the hours 00:00-23:00, as in the pause menu), set the fuel in litres (t:f<litres>), run the elk test's driver at a speed (t:e<km/h>), drive to (x, z) on the road autopilot
	// (t:dx,z: the map's right-click, then P), or press L, C, X or Z.
	// Round trips: t:b goes back to the title (the pause menu's Main menu), t:g<map>[,<vehicle>] drives from it.
	// The times run on across round trips, so one list scripts several maps.
	const char* events = std::getenv("OFFROAD_EVENTS");
	float driveThrottle = 0.0f, driveSteer = 0.0f;
	const bool drive = std::getenv("OFFROAD_DRIVE") && std::sscanf(std::getenv("OFFROAD_DRIVE"), "%f %f", &driveThrottle, &driveSteer) >= 1;
	std::future<bool> audioLoading; // the sound device opens once, beside the first map's load

	// The title's backdrop, set up and begun for one frame: the sky over Sani right now, looking east.
	auto titleSky = [&] {
		renderSetOptions(settings().vsync, settings().antiAliasing, 0, settingsFarPlane(), settings().bloom, settings().clouds,
			settings().ambientOcclusion, 0);
		Lighting lighting;
		skyLighting(skyBodies(skyTime(std::getenv("OFFROAD_TIME"), settings().timeOfDay - 1, 29.2871f), -29.5856f, 29.2871f), 2000.0f,
			lighting);
		renderSetLighting(lighting);
		const float eye[3] = {0.0f, 0.0f, 0.0f}, at[3] = {1.0f, 0.25f, 0.0f};
		renderBeginFrame(width, height, eye, at, eye);
	};
	// The splash, at process start only (not back from a map): from the window's first frames until the
	// title can run smoothly. Behind it the sky's tables (~0.15 s), the first time the clouds' maps being made
	// (~0.5 s, the cache has them after that), then a few frames of the title's own sky and clouds, so their
	// pipelines are built here (the first run after the shaders change, seconds of them). With the clouds
	// cached that's 0.2-0.3 s, so it's just the dark unless it runs past 0.5 s: no name and bar flashing up.
	// ponytail: the bar's shares are fixed guesses, as the loading screen's.
	if (title) {
		const bool logSplash = std::getenv("OFFROAD_STATS") != nullptr;
		const double from = glfwGetTime();
		bool named = !renderCloudsReady();
		auto splash = [&](float progress) {
			takeShots(glfwGetTime());
			named = named || glfwGetTime() - from > 0.5;
			uiLoading("", named ? progress : -1.0f);
			renderEndFrame();
		};
		for (int i = 0; i < 2; ++i) { // the second makes sure the first reached the screen
			const float origin[3] = {0.0f, 0.0f, 0.0f}, ahead[3] = {1.0f, 0.0f, 0.0f};
			renderBeginFrame(width, height, origin, ahead, origin);
			splash(0.0f);
		}
		if (logSplash)
			std::fprintf(stderr, "splash: first frame t=%.2f\n", from);
		renderSetAtmosphere(skyAtmosphere(1.0f));
		for (int warm = 0; warm < 3 && !glfwWindowShouldClose(window);) {
			glfwPollEvents();
			titleSky();
			const float waited = float(glfwGetTime() - from);
			splash(renderCloudsReady() ? 0.9f + 0.03f * float(warm) : 0.3f + 0.5f * std::min(waited / 0.8f, 1.0f));
			// Frames with the clouds (or, on a machine so busy they take 5 s, without: they'll fade in on the title).
			warm += renderCloudsReady() || waited > 5.0f;
			std::this_thread::sleep_for(std::chrono::milliseconds(15)); // ponytail: no frame cap here, just not spinning
		}
		if (logSplash)
			std::fprintf(stderr, "splash: done t=%.2f\n", glfwGetTime());
	}

	// The title is a cinematic on the cape (title.h): it loads like a map behind the splash's name and bar, and
	// runs in the drive loop below with the director's camera and the menu instead of the dashboard. Without the
	// cape or Chapman's Peak in its roads, the sky-only title.
	bool skyTitle = !std::filesystem::exists(OFFROAD_MAP_DIR "cape/roads.json") || !std::filesystem::exists(OFFROAD_MAP_DIR "cape/height.r16");
	std::string menuMap, menuVehicle; // the menu's picks over the cinematic, whose own vehicle changes every segment
	int titleSegment = 0;
	auto vehicleFile = [](const std::string& id) { return OFFROAD_VEHICLE_DIR + id + "/vehicle.json"; };

	// Title, map, title again: the window, renderer, UI and sound live through every round trip; the world,
	// physics and everything built for the map are torn down and loaded again as at startup.
	for (bool first = true;; first = false) {
		bool cinematic = title && !skyTitle;
		if (cinematic) {
			menuMap = mapName;
			menuVehicle = vehicle;
			mapName = "cape";
			uiLoadVehicle(vehicleFile(titleVehicle(titleSegment)).c_str());
		}
		// The sky-only title: the sky over Sani right now behind a map and vehicle picker.
		if (title && skyTitle) {
			renderSetAtmosphere(skyAtmosphere(1.0f)); // the map's own haze once it's loaded
			const std::string startVehicle = vehicle;
			UiAction chosen = UiAction::None;
			GraphicsSettings saved = settings();
			double nextTitleFrame = 0.0;
			// OFFROAD_STATS=1: when the first frame and the clouds turn up, once a second the frames and the longest
			// gap, and as the drive loop's SPIKE lines every gap over 1.5 x the 60 fps period, with the phases.
			const bool logTitle = std::getenv("OFFROAD_STATS") != nullptr;
			double lastStart = 0.0;
			char lastPhases[128] = "";
			double worstGap = 0.0, nextSummary = 0.0;
			int frames = 0;
			bool clouds = renderCloudsReady();
			while (chosen == UiAction::None && !glfwWindowShouldClose(window)) {
				const double frameStart = glfwGetTime();
				glfwPollEvents();
				const double polled = glfwGetTime();
				// The Graphics page works here too: resolution, MSAA and vsync apply live, and are saved.
				int w, h;
				renderSize(w, h);
				if (w > 0 && h > 0 && (w != width || h != height)) {
					width = w;
					height = h;
					renderResize(width, height);
					uiSetRenderSize(width, height);
				}
				titleSky();
				const double begun = glfwGetTime();
				chosen = uiTitle(mapName, vehicle);
				const double drawn = glfwGetTime();
				takeShots(drawn);
				renderEndFrame();
				if (logTitle) { // the gap to this frame's start is the last frame's: its work, then the frame cap's sleep
					const double ended = glfwGetTime();
					if (lastStart == 0.0)
						std::fprintf(stderr, "title: first frame t=%.2f\n", frameStart);
					else if (frameStart - lastStart > 1.5 / 60.0)
						std::fprintf(stderr, "SPIKE t=%.2f title frame %.1f ms: %s\n", lastStart, 1000.0 * (frameStart - lastStart), lastPhases);
					const bgfx::Stats* gpu = bgfx::getStats();
					const double gpuMs = 1000.0 * double(gpu->gpuTimeEnd - gpu->gpuTimeBegin) / double(std::max<int64_t>(gpu->gpuTimerFreq, 1));
					std::snprintf(lastPhases, sizeof(lastPhases), "input %.1f  sky %.1f  ui %.1f  bgfx %.1f  gpu %.1f",
						1000.0 * (polled - frameStart), 1000.0 * (begun - polled), 1000.0 * (drawn - begun),
						1000.0 * (ended - drawn), gpuMs);
					if (lastStart > 0.0)
						worstGap = std::max(worstGap, frameStart - lastStart);
					++frames;
					if (frameStart >= nextSummary) { // once a second: how many frames, the longest gap
						std::fprintf(stderr, "title t=%.0f: %d frames, worst %.1f ms, gpu %.1f ms\n", frameStart, frames, 1000.0 * worstGap, gpuMs);
						nextSummary = std::floor(frameStart) + 1.0;
						frames = 0;
						worstGap = 0.0;
					}
					if (!clouds && renderCloudsReady())
						std::fprintf(stderr, "title: clouds up t=%.2f\n", frameStart);
					clouds = renderCloudsReady();
					lastStart = frameStart;
				}
				if (!(settings() == saved) && !std::getenv("OFFROAD_PRESET")) {
					settingsSave(OFFROAD_SETTINGS_FILE);
					saved = settings();
				}
				if (float t; events && *events && std::sscanf(events, "%f:", &t) == 1 && glfwGetTime() >= t) {
					char m[64], v[64] = "";
					if (std::sscanf(events, "%*f:g%63[^, ],%63[^ ]", m, v) >= 1) {
						mapName = m;
						if (*v)
							vehicle = v;
						chosen = UiAction::Drive;
					}
					events = std::strchr(events, ' ') ? std::strchr(events, ' ') + 1 : "";
				}
				// 60 fps, so the menu doesn't spin the GPU (Metal's vsync doesn't hold it back, ~350 fps). On a deadline,
				// as the drive loop's cap: 1/60 s from each frame's start, overshooting by up to 1 ms, made 17-18 ms
				// frames, 58 fps on a 60 Hz screen, so a frame showed twice every half second: the title's jitter.
				// ponytail: sleep-based, ~1 ms jitter.
				nextTitleFrame = std::max(nextTitleFrame + 1.0 / 60.0, glfwGetTime() - 1.0 / 60.0);
				while (glfwGetTime() < nextTitleFrame)
					std::this_thread::sleep_for(std::chrono::microseconds(500));
			}
			if (chosen != UiAction::Drive)
				break;
			if (vehicle != startVehicle || !first) // after a round trip the physics is fresh, with no vehicle in it
				uiLoadVehicle((OFFROAD_VEHICLE_DIR + vehicle + "/vehicle.json").c_str());
		}
		// The loading screen at once: the synchronous part below (map, textures, models) blocks for a while
		// (~1.7 s of ~2.1 on the cape: the map ~0.7, then waiting on the scenery's models), so the bar steps
		// between its pieces to 80 %, about in proportion; the streaming after it fills the rest.
		// ponytail: fixed shares, nothing moves inside a step.
		const bool logLoad = std::getenv("OFFROAD_STATS") != nullptr;
		auto loadingStep = [&](float progress) {
			if (logLoad)
				std::fprintf(stderr, "load %.2f s: %.0f %%\n", glfwGetTime(), 100.0f * progress);
			for (int i = 0; i < 2; ++i) { // the second frame makes sure the first reached the screen
				const float origin[3] = {0.0f, 0.0f, 0.0f}, ahead[3] = {1.0f, 0.0f, 0.0f};
				renderBeginFrame(width, height, origin, ahead, origin);
				uiLoading(cinematic ? "" : mapName, progress);
				renderEndFrame();
			}
		};
		loadingStep(0.0f);
		// The slow loads run beside each other: the sound, the truck's model and the ground textures from here, the
		// scenery's models once the map is in. Mostly image decoding; bgfx's create calls take its
		// resource lock, so any thread may make them.
		audioSetPaused(true); // until the loading screen is done
		if (first)
			audioLoading = std::async(std::launch::async, audioInit); // ~0.4 s opening the device
		Model truck;
		// The cinematic's other vehicles, loaded beside the map so its swaps between segments don't load anything;
		// kept until the map goes, so the player's pick and a return to the title swap too.
		std::vector<std::pair<std::string, Model>> spares;
		if (cinematic)
			for (int i = 0; i < 3; ++i) {
				std::ifstream file(vehicleFile(titleVehicle(i)));
				std::stringstream text;
				text << file.rdbuf();
				if (const std::string model = Json::parse(text.str())["model"].str(); !model.empty() && model != simParams().model)
					spares.push_back({model, {}});
			}
		std::vector<std::future<bool>> sparesLoading;
		for (auto& [file, model] : spares)
			sparesLoading.push_back(std::async(std::launch::async, [&model = model, path = OFFROAD_MODEL_DIR + file] { return modelLoad(path.c_str(), model); }));
		std::future<bool> truckLoading = std::async(std::launch::async, [&truck, path = std::string(OFFROAD_MODEL_DIR) + simParams().model] {
			return modelLoad(path.c_str(), truck);
		});
		static const char* const kGroundNames[kGroundTextures] = {"grass", "earth", "rock", "sand", "mud", "gravel"};
		std::future<bgfx::TextureHandle> groundLoading[kGroundTextures];
		for (int i = 0; i < kGroundTextures; ++i)
			groundLoading[i] = std::async(std::launch::async, [i] {
				return textureLoadFile((std::string(OFFROAD_TEXTURE_DIR) + kGroundNames[i] + ".jpg").c_str());
			});
		if (!worldLoad(mapName.c_str(), OFFROAD_MAP_DIR))
			return 1;
		// A map's own biome.json (the Cape's fynbos) replaces the shared table.
		const std::string mapBiome = OFFROAD_MAP_DIR + mapName + "/biome.json";
		std::future<void> sceneryLoading = std::async(std::launch::async, [&mapBiome] {
			sceneryInit(OFFROAD_SCENERY_DIR, std::filesystem::exists(mapBiome) ? mapBiome.c_str() : OFFROAD_BIOME_FILE);
		});
		animalsInit(OFFROAD_ANIMAL_DIR, mapName.c_str());
		loadingStep(0.35f);
		MapInfo map = worldMap();
		renderSetAtmosphere(skyAtmosphere(map.haze));
		const bool proving = !map.real && std::strcmp(map.name, "testground") != 0; // proving, elk: assets/maps/<name>/obstacles.json
		bool course = !map.real && !proving; // the testground circuit, its markers and the autopilot
		if (customSpawn) {
			map.spawnX = spawnX;
			map.spawnZ = spawnZ;
			course = false; // no course here either way
		}

		// Poly Haven ground textures, in TerrainVertex weight order; flat grey if a file is missing.
		bgfx::TextureHandle ground[kGroundTextures];
		for (int i = 0; i < kGroundTextures; ++i) {
			ground[i] = groundLoading[i].get();
			if (!bgfx::isValid(ground[i])) {
				std::fprintf(stderr, "can't load %s%s.jpg\n", OFFROAD_TEXTURE_DIR, kGroundNames[i]);
				const uint32_t grey = 0xff808080;
				ground[i] = textureCreateRgba8(1, 1, &grey);
			}
		}
		loadingStep(0.5f);
		if (audioLoading.valid() && !audioLoading.get())
			std::fprintf(stderr, "no audio device, running silent\n");
		// The course, its markers and the scenery are built for the testground; a real map just spawns
		// the truck where map.json says (scenery streams in stage 4, a course needs real tracks, stage 7).
		auto respawn = [&] { // a restart, so with a full tank (shift-R recovers as it is)
			simSetFuel(simParams().fuelTank);
			if (course)
				courseRestart(); // on the run-up to the line, facing down the course
			else
				simPlace(map.spawnX, map.spawnZ, map.spawnHeading);
		};
		if (course)
			courseInit();
		// The proving ground's obstacles: one mesh per material in world space, and hand-placed boulders.
		struct Rock
		{
			float mtx[16];
			uint32_t body;
		};
		std::vector<Rock> rocks;
		Mesh provingMesh[kProvingMaterials];
		for (Mesh& m : provingMesh)
			m = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE};
		bgfx::TextureHandle provingTexture[2] = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE}, flatRough = BGFX_INVALID_HANDLE;
		Model boulder;
		Mesh coneMesh = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE};
		if (proving && provingInit((OFFROAD_MAP_DIR + mapName + "/obstacles.json").c_str())) {
			if (provingElk()) {
				std::vector<Vertex> verts;
				for (const ProvingVertex& v : provingConeGeometry().verts)
					verts.push_back({v.x, v.y, v.z, v.nx, v.ny, v.nz, v.abgr});
				coneMesh = meshCreate(verts, provingConeGeometry().indices);
			}
			for (int m = 0; m < kProvingMaterials; ++m) {
				const ProvingGeometry& g = provingGeometry(m);
				if (g.indices.empty())
					continue;
				if (m == kPaint) {
					std::vector<Vertex> verts;
					for (const ProvingVertex& v : g.verts)
						verts.push_back({v.x, v.y, v.z, v.nx, v.ny, v.nz, v.abgr});
					provingMesh[m] = meshCreate(verts, g.indices);
				} else {
					std::vector<TexturedVertex> verts;
					for (const ProvingVertex& v : g.verts)
						verts.push_back({v.x, v.y, v.z, v.nx, v.ny, v.nz, v.u, v.v});
					provingMesh[m] = meshCreateTextured(verts, g.indices);
				}
			}
			for (int i = 0; i < 2; ++i) {
				const std::string path = std::string(OFFROAD_TEXTURE_DIR) + (i ? "bark.jpg" : "concrete.jpg");
				provingTexture[i] = textureLoadFile(path.c_str());
				if (!bgfx::isValid(provingTexture[i])) {
					const uint32_t grey = 0xff909090;
					provingTexture[i] = textureCreateRgba8(1, 1, &grey);
				}
			}
			const uint32_t rough = 0xff00ff00; // glTF metal-rough: green = roughness 1, not metal
			flatRough = textureCreateRgba8(1, 1, &rough, false);
			if (modelLoad(OFFROAD_SCENERY_DIR "boulder_karoo.glb", boulder)) {
				const std::vector<float>& points = modelPositions(boulder, "Boulder");
				for (const ProvingRock& r : provingRocks()) {
					Rock rock;
					const float c = std::cos(r.yaw * 0.0174533f) * r.scale, s = std::sin(r.yaw * 0.0174533f) * r.scale;
					const float m[16] = {c, 0, -s, 0, 0, r.scale, 0, 0, s, 0, c, 0, r.x, simTerrainHeight(r.x, r.z) - r.sink, r.z, 1};
					std::copy(std::begin(m), std::end(m), rock.mtx);
					rock.body = simAddBoulder(r.x, r.z, r.yaw, r.scale, r.sink, points.data(), int(points.size() / 3));
					rocks.push_back(rock);
				}
			}
		}
		loadingStep(0.55f);
		for (std::future<bool>& f : sparesLoading)
			f.get();
		sceneryLoading.get();
		loadingStep(0.7f);
		terrainInit(); // after the biome, which sets how much of the ground is grass
		buildingsInit();
		grassInit();
		uiMapInit(); // the map image, from the heights (and the proving ground's obstacles)
		loadingStep(0.8f);
		renderSetSea(worldMap().sea, worldMap().seaLevel, 0.5f * worldMap().size);
		renderSetRock(worldMap().rock, worldMap().soil);
		respawn();
		// Course markers: poles either side of the track every 15 m, alternating orange and white,
		// and a start/finish gate with a red crossbar.
		const Mesh poleOrange = meshBox(0.08f, 0.6f, 0.08f, 0xff1a8cff);
		const Mesh poleWhite = meshBox(0.08f, 0.6f, 0.08f, 0xffe6e6e6);
		const Mesh gatePole = meshBox(0.15f, 2.7f, 0.15f, 0xffe6e6e6); // tall enough for the chase camera to pass under
		const Mesh gateBar = meshBox(6.15f, 0.25f, 0.1f, 0xff2a2ad0);
		struct Marker
		{
			const Mesh* mesh;
			float mtx[16];
		};
		std::vector<Marker> markers;
		if (course) {
			const std::vector<CoursePoint>& path = coursePath();
			const int count = int(path.size());
			auto across = [&](int i, float& ax, float& az) { // unit vector to the left of the track at i
				const CoursePoint& a = path[i];
				const CoursePoint& b = path[(i + 1) % count];
				const float len = std::max(std::hypot(b.x - a.x, b.z - a.z), 1e-3f);
				ax = (b.z - a.z) / len;
				az = -(b.x - a.x) / len;
			};
			for (int i = 15; i < count; i += 15) {
				float ax, az;
				across(i, ax, az);
				for (float side : {4.5f, -4.5f}) {
					const float x = path[i].x + side * ax, z = path[i].z + side * az;
					Marker m{(i / 15) % 2 ? &poleOrange : &poleWhite};
					yawMatrix(x, simTerrainHeight(x, z) + 0.6f, z, 1.0f, 0.0f, m.mtx);
					markers.push_back(m);
				}
			}
			float ax, az;
			across(0, ax, az);
			for (float side : {6.0f, -6.0f}) {
				const float x = path[0].x + side * ax, z = path[0].z + side * az;
				Marker m{&gatePole};
				yawMatrix(x, simTerrainHeight(x, z) + 2.7f, z, 1.0f, 0.0f, m.mtx);
				markers.push_back(m);
			}
			Marker bar{&gateBar};
			const float barY = std::max(simTerrainHeight(path[0].x + 6.0f * ax, path[0].z + 6.0f * az),
				simTerrainHeight(path[0].x - 6.0f * ax, path[0].z - 6.0f * az)) + 5.15f;
			yawMatrix(path[0].x, barY, path[0].z, ax, az, bar.mtx);
			markers.push_back(bar);
		}

		// The Defender (see CREDITS.md). Without it, or with F3, the physics shapes are drawn instead.
		// The vehicle's model (vehicle.json "model", see CREDITS.md), loaded again when another vehicle
		// is picked. Without one, or with F3, the physics shapes are drawn instead.
		std::string truckFile;
		float lampLocal[2][3]; // headlamps in the body's frame
		auto loadTruckModel = [&] {
			const std::string path = OFFROAD_MODEL_DIR + std::string(simParams().model);
			const auto spare = std::find_if(spares.begin(), spares.end(), [](const auto& s) { return s.first == simParams().model; });
			bool loaded;
			if (truckLoading.valid()) // the first is already loading
				loaded = truckLoading.get();
			else if (spare != spares.end()) { // swapped in, the one leaving kept for its next turn
				std::swap(truck, spare->second);
				spare->first = truckFile;
				loaded = !truck.names.empty();
			} else {
				modelDestroy(truck);
				truck = {};
				loaded = modelLoad(path.c_str(), truck);
			}
			truckFile = simParams().model;
			if (!loaded)
				std::fprintf(stderr, "can't load %s, drawing the physics shapes\n", path.c_str());
			// The round main lamps (material Main_Headlights, both in one primitive) are as tall as they
			// are wide, so each centre is a half-height in from the outer edge.
			const float fallback[2][3] = {{0.58f, -0.45f, 2.14f}, {-0.58f, -0.45f, 2.14f}};
			std::copy(&fallback[0][0], &fallback[0][0] + 6, &lampLocal[0][0]);
			if (const int body = modelNode(truck, "Body"); body >= 0)
				for (const ModelPart& part : truck.nodes[size_t(body)])
					if (part.materialName == "Main_Headlights")
						for (int side = 0; side < 2; ++side) {
							const float half = 0.5f * (part.max[1] - part.min[1]);
							lampLocal[side][0] = side == 0 ? part.max[0] - half : part.min[0] + half;
							lampLocal[side][1] = 0.5f * (part.min[1] + part.max[1]);
							lampLocal[side][2] = part.max[2];
						}
		};
		loadTruckModel();
		bool physicsView = truck.names.empty(), prevPhysicsView = false;
		int headlights = 0; // 0 off, 1 low beam, 2 high beam (H cycles)
		static const char* const kWheelNodes[kNumWheels] = {"Wheel_FL", "Wheel_FR", "Wheel_RL", "Wheel_RR"};

		// Physics view meshes, rebuilt when the vehicle's numbers change (hot reload, another vehicle).
		const Mesh none{BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE};
		Mesh body[VehicleParams::kMaxShapes], axle = none, wheel = none;
		std::fill(std::begin(body), std::end(body), none);
		float shapeMtx[VehicleParams::kMaxShapes][16]; // each collider box in the body frame
		VehicleParams meshParams;
		auto buildTruckMeshes = [&] {
			for (const Mesh& m : body)
				if (bgfx::isValid(m.vb))
					meshDestroy(m);
			for (const Mesh* m : {&axle, &wheel})
				if (bgfx::isValid(m->vb))
					meshDestroy(*m);
			const VehicleParams& p = meshParams = simParams();
			for (int i = 0; i < VehicleParams::kMaxShapes; ++i) {
				const BodyShape& s = p.shapes[i];
				body[i] = i < p.shapeCount ? meshBox(s.halfExtents[0], s.halfExtents[1], s.halfExtents[2], 0xff3d5a2e) : none;
				bx::mtxSRT(shapeMtx[i], 1.0f, 1.0f, 1.0f, bx::toRad(s.rotation[0]), bx::toRad(s.rotation[1]), bx::toRad(s.rotation[2]),
					s.centre[0], s.centre[1], s.centre[2]);
			}
			axle = meshBox(p.axleHalfExtents[0], p.axleHalfExtents[1], p.axleHalfExtents[2], 0xff1e1e1e);
			wheel = meshCylinder(p.wheelRadius, 0.5f * p.wheelWidth, 0xff262626, 0xff9a9a9a, 0xff5a5a5a);
		};
		buildTruckMeshes();

		DriverInput input;
		float keySteer = 0.0f, padSteer = 0.0f;
		bool prevLow = false, prevLock = false, prevRearLocker = false, prevFrontLocker = false, prevRecover = false, prevManual = false, prevUp = false, prevDown = false,
			prevAbs = false, prevTc = false, prevAuto = false,
			prevAirDown = false, prevAirUp = false, prevMute = false, prevLights = false, prevHandBrake = false, prevEngine = false,
			prevMap = false;
		bool handBrakeOn = false; // the lever stays where it's put
		bool prevStation[9] = {};
		bool autopilot = false;
		bool roadPilot = false;  // the road autopilot (P on the real maps) drives roadAutopilot()'s route
		float elkKmh = 0.0f;     // the elk test's scripted driver, 0 off
		DriverInput elkInput;
		float eye[3] = {0.0f, 5.0f, -10.0f};
		float drawnSink = 0.0f; // m the truck is drawn into soft ground
		float exposure = 0.0f;  // the eye's adaptation (0 until the first frame)
		// Orbit camera, relative to the truck's heading: yaw 0 is straight behind. Defaults are the chase view.
		constexpr float kChaseYaw = 0.0f, kChasePitch = 0.29f, kChaseDistance = 9.4f; // ~9 m behind, 3.5 m up
		float camYaw = kChaseYaw, camPitch = kChasePitch, camDistance = kChaseDistance;
		// The orbit's centre over the body's origin and the eye's least height over the ground (m); a measuring
		// camera pitched below the player's lies in the dirt looking at the chassis.
		float aimHeight = 0.8f, minPitch = 0.05f, eyeClearance = 1.5f;
		float camSpin = 0.0f; // rad/s: OFFROAD_CAMERA's fourth number turns the orbit round, for looking all round in screenshots
		if (const char* cam = std::getenv("OFFROAD_CAMERA")) {
			std::sscanf(cam, "%f %f %f %f", &camYaw, &camPitch, &camDistance, &camSpin);
			if (camPitch < minPitch)
				aimHeight = -0.5f, minPitch = -0.6f, eyeClearance = 0.2f;
		}
		double prevCursorX = 0.0, prevCursorY = 0.0;
		bool prevView = false;
		double simTime = glfwGetTime();
		double lastFrame = simTime;
		// Esc pauses: the sim clock (wall time minus time spent paused) stands still, so lap times and
		// the physics catch-up don't see the pause.
		double nextFrame = glfwGetTime(); // frame cap deadline
		bool paused = false, backToTitle = false, reload = false; // reload: another map picked over the cinematic
		// Loading: the scene streams in behind the loading screen with the sim and sound held, as if
		// paused, until the terrain, scenery and grass around the truck are all there.
		bool loading = true;
		int loadingFrames = 0, loadingMost = 1;
		const double loadingStart = glfwGetTime();
		double pausedTime = 0.0;
		GraphicsSettings applied, saved = settings();
		auto applySettings = [&] {
			const GraphicsSettings& gs = settings();
			// Medium: two cascades to 150 m; High: three to 600 m (NOTES.md stage 5).
			int cascades = gs.shadows ? (gs.terrainDetail == 2 ? 3 : 2) : 0;
			if (const char* forced = std::getenv("OFFROAD_CASCADES")) // for measuring
				cascades = std::clamp(std::atoi(forced), 0, kMaxCascades);
			renderSetOptions(gs.vsync, gs.antiAliasing, cascades, settingsFarPlane(), gs.bloom, gs.clouds, gs.ambientOcclusion, gs.reflections);
			worldSetRangeFactor(settingsTerrainRange());
			scenerySetDetail(settingsFoliageScale());
			float grassRange, grassDensity;
			settingsGrass(grassRange, grassDensity);
			grassSetDetail(grassRange, grassDensity);
			applied = gs;
		};
		applySettings();
		// The cinematic: on the cape, Chapman's Peak's stretch found (else the sky-only title), the time fixed at golden hour.
		const bool titleReady = mapName == "cape" && !skyTitle && titleInit();
		const double titleTime = titleReady ? titleSkyTime(map.lat, map.lon) : 0.0;
		if (cinematic && !titleReady) {
			skyTitle = true;
			backToTitle = true;
			mapName = menuMap;
		} else if (cinematic)
			titleStart(titleSegment);
		bool snapCamera = false; // the chase camera straight behind the truck next frame, not easing in from the cinematic
		// The menu's Main menu: the cinematic in this world if it's the cape, else back through a reload.
		auto enterTitle = [&] {
			if (!titleReady) {
				backToTitle = true;
				return;
			}
			cinematic = true;
			paused = false;
			headlights = 0;
			menuMap = mapName;
			menuVehicle = vehicle;
			uiLoadVehicle(vehicleFile(titleVehicle(++titleSegment)).c_str());
			titleStart(titleSegment);
		};
		// Drive, picked over the cinematic: from this world at once if it's the map picked (the vehicle swaps, its
		// model is a spare), else a reload. Either way the vehicle starts at the map's spawn with a full tank.
		auto startDrive = [&] {
			vehicle = menuVehicle;
			if (menuMap != mapName) {
				mapName = menuMap;
				reload = true;
				return;
			}
			cinematic = false;
			uiLoadVehicle(vehicleFile(vehicle).c_str());
			respawn();
			renderSetFov(60.0f);
			audioSetLevel(1.0f);
			camYaw = kChaseYaw;
			camPitch = kChasePitch;
			camDistance = kChaseDistance;
			snapCamera = true;
		};
		FrameStats smooth{};
		float droppedTotalMs = 0.0f;
		float lastFrameMs = 0.0f, lastUiMs = 0.0f, lastCapMs = 0.0f; // this frame's bgfx::frame, UI and frame-cap time
		int lastStalls = 0;
		float recent[300] = {}; // the last 5 s of frame times, for the spike count
		int recentAt = 0;

		while (!glfwWindowShouldClose(window) && !backToTitle && !reload) {
			const double frameStart = glfwGetTime();
			glfwPollEvents();
			if (!(settings() == applied))
				applySettings();

			const double wall = glfwGetTime();
			const float frameDt = float(wall - lastFrame);
			lastFrame = wall;
			const bool frozen = paused || loading;
			if (frozen)
				pausedTime += frameDt;
			const double now = wall - pausedTime;

			// Typing in a UI field, or the pause menu, shouldn't drive the truck.
			const bool keys = !uiWantsKeyboard() && !frozen && !cinematic;
			float throttle = axis(window, GLFW_KEY_W, GLFW_KEY_S) + axis(window, GLFW_KEY_UP, GLFW_KEY_DOWN);
			float steer = axis(window, GLFW_KEY_D, GLFW_KEY_A) + axis(window, GLFW_KEY_RIGHT, GLFW_KEY_LEFT);
			bool handBrakeKey = glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS;
			bool engineKey = glfwGetKey(window, GLFW_KEY_I) == GLFW_PRESS;
			bool lowKey = glfwGetKey(window, GLFW_KEY_L) == GLFW_PRESS;
			bool lockKey = glfwGetKey(window, GLFW_KEY_C) == GLFW_PRESS;
			bool rearLockerKey = glfwGetKey(window, GLFW_KEY_X) == GLFW_PRESS;
			bool frontLockerKey = glfwGetKey(window, GLFW_KEY_Z) == GLFW_PRESS;
			bool recoverKey = glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS;
			bool manualKey = glfwGetKey(window, GLFW_KEY_M) == GLFW_PRESS;
			bool upKey = glfwGetKey(window, GLFW_KEY_E) == GLFW_PRESS;
			bool downKey = glfwGetKey(window, GLFW_KEY_Q) == GLFW_PRESS;
			bool absKey = glfwGetKey(window, GLFW_KEY_B) == GLFW_PRESS;
			bool tcKey = glfwGetKey(window, GLFW_KEY_T) == GLFW_PRESS;
			bool airDownKey = glfwGetKey(window, GLFW_KEY_LEFT_BRACKET) == GLFW_PRESS;
			bool airUpKey = glfwGetKey(window, GLFW_KEY_RIGHT_BRACKET) == GLFW_PRESS;
			bool autoKey = glfwGetKey(window, GLFW_KEY_P) == GLFW_PRESS;
			bool muteKey = glfwGetKey(window, GLFW_KEY_N) == GLFW_PRESS;
			bool lightsKey = glfwGetKey(window, GLFW_KEY_H) == GLFW_PRESS;
			bool mapKey = glfwGetKey(window, GLFW_KEY_TAB) == GLFW_PRESS;
			if (!keys) {
				throttle = steer = 0.0f;
				handBrakeKey = engineKey = false;
				lowKey = lockKey = rearLockerKey = frontLockerKey = recoverKey = manualKey = upKey = downKey = absKey = tcKey = autoKey = airDownKey = airUpKey = muteKey = false;
				lightsKey = mapKey = false;
			}

			float padTarget = 0.0f, padStick = 0.0f;
			GLFWgamepadstate pad;
			if (!frozen && !cinematic && glfwGetGamepadState(GLFW_JOYSTICK_1, &pad)) {
				// Triggers rest at -1. The full map zooms with them instead.
				throttle += uiMapOpen() ? 0.0f : 0.5f * (pad.axes[GLFW_GAMEPAD_AXIS_RIGHT_TRIGGER] + 1.0f)
					- 0.5f * (pad.axes[GLFW_GAMEPAD_AXIS_LEFT_TRIGGER] + 1.0f);
				const float stick = padStick = pad.axes[GLFW_GAMEPAD_AXIS_LEFT_X];
				// Past a 7 % dead zone (an Xbox 360 stick rests within ~5 %), a quarter linear and three quarters
				// cubed: fine about the centre, yet a slight tilt still turns the wheel. The stick's full throw narrows
				// with speed (half the lock at 70 km/h, a third at 100, never under 30 %), as hands do on a real wheel: full lock
				// at speed is far past what the tyres can use, so on a pad every correction overshot.
				// ponytail: one curve for every vehicle; per-vehicle steering ratio if they need different feel.
				const float s = std::max(std::abs(stick) - 0.07f, 0.0f) / 0.93f;
				const float kmh = std::abs(simStatus().speedKmh) / 70.0f;
				padTarget = std::copysign(0.25f * s + 0.75f * s * s * s, stick) * std::max(1.0f / (1.0f + kmh * kmh), 0.3f);
				handBrakeKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_A] != 0;
				engineKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_B] != 0;
				lowKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_Y] != 0;
				lockKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_X] != 0;
				rearLockerKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_DPAD_UP] != 0;
				frontLockerKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_DPAD_DOWN] != 0;
				mapKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_DPAD_LEFT] != 0;
				recoverKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_BACK] != 0;
				manualKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_START] != 0;
				upKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_RIGHT_BUMPER] != 0;
				downKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_LEFT_BUMPER] != 0;
			}

			if (drive && !frozen) {
				throttle += driveThrottle;
				steer += driveSteer;
			}
			input.forward = std::clamp(throttle, -1.0f, 1.0f);
			// Keys and the stick turn the wheel at a hand's pace instead of snapping it: centre to full lock in
			// 0.4 s from the keys, 0.6 s from the stick (a flick of the thumb would otherwise be 0 s).
			keySteer = approach(keySteer, std::clamp(steer, -1.0f, 1.0f), 2.5f * frameDt);
			padSteer = approach(padSteer, padTarget, 1.7f * frameDt);
			input.steer = std::clamp(keySteer + padSteer, -1.0f, 1.0f);
			uiSetSteering(padStick, input.steer);
			if (handBrakeKey && !prevHandBrake)
				handBrakeOn = !handBrakeOn;
			prevHandBrake = handBrakeKey;
			input.handBrake = handBrakeOn ? 1.0f : 0.0f;
			if (engineKey && !prevEngine)
				simToggleEngine();
			prevEngine = engineKey;
			if (lowKey && !prevLow)
				simToggleLowRange();
			if (lockKey && !prevLock)
				simToggleCentreDiffLock();
			if (rearLockerKey && !prevRearLocker)
				simToggleRearLocker();
			if (frontLockerKey && !prevFrontLocker)
				simToggleFrontLocker();
			prevRearLocker = rearLockerKey;
			prevFrontLocker = frontLockerKey;
			// Proving ground: 1-9 drop the truck at a station's start.
			for (int i = 0; i < 9; ++i) {
				const bool down = keys && proving && glfwGetKey(window, GLFW_KEY_1 + i) == GLFW_PRESS;
				float x, z, heading;
				if (down && !prevStation[i] && provingStationStart(i, x, z, heading))
					simPlace(x, z, heading);
				prevStation[i] = down;
			}
			if (float t, a, b; events && *events && std::sscanf(events, "%f:", &t) == 1 && wall >= t) {
				int used = 0;
				char what = 0;
				std::sscanf(events, "%*f:%c%n", &what, &used);
				if (what == 'r')
					respawn();
				else if (what == 'b' && !cinematic)
					enterTitle();
				else if (char m[64], v[64] = ""; what == 'g' && cinematic && std::sscanf(events + used, "%63[^, ],%63[^ ]", m, v) >= 1) {
					menuMap = m;
					if (*v)
						menuVehicle = v;
					startDrive();
				}
				else if (what == 'm')
					uiMapToggle();
				else if (what == 'd' && std::sscanf(events + used, "%f,%f", &a, &b) == 2 && uiSetDestination(a, b)) {
					roadPilot = true;
					handBrakeOn = false;
					if (simStatus().manual)
						simToggleManual();
				}
				else if (what == 'f' && std::sscanf(events + used, "%f", &a) == 1)
					simSetFuel(a);
				else if (what == 'k' && std::sscanf(events + used, "%f", &a) == 1)
					uiMapZoom(a);
				else if (what == 'n' && std::sscanf(events + used, "%f", &a) == 1)
					settings().minimap = std::clamp(int(a), 0, 4);
				else if (what == 'h')
					headlights = (headlights + 1) % 3;
				else if (what == 'l' || what == 'c' || what == 'x' || what == 'z') // the drivetrain keys
					(what == 'l' ? simToggleLowRange : what == 'c' ? simToggleCentreDiffLock : what == 'x' ? simToggleRearLocker
						: simToggleFrontLocker)();
				else if (what == 'o' && std::sscanf(events + used, "%f", &a) == 1)
					settings().timeOfDay = std::clamp(int(a), 0, 24);
				else if (what == 'p' && std::sscanf(events + used, "%f", &a) == 1)
					settingsPreset(int(a));
				else if (what == 'e' && std::sscanf(events + used, "%f", &a) == 1) { // the elk test's driver at a km/h
					elkKmh = a;
					elkInput = {};
					respawn();
				}
				else if (char id[64]; what == 'v' && std::sscanf(events + used, "%63[^ ]", id) == 1)
					uiLoadVehicle((OFFROAD_VEHICLE_DIR + std::string(id) + "/vehicle.json").c_str());
				else if (float heading = 0.0f; std::sscanf(events + used - 1, "%f,%f,%f", &a, &b, &heading) >= 2)
					simPlace(a, b, heading);
				events = std::strchr(events, ' ') ? std::strchr(events, ' ') + 1 : "";
			}
			if (recoverKey && !prevRecover) {
				if (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS)
					simRecover(); // right it in place
				else
					respawn();
			}
			if (manualKey && !prevManual && !autopilot && !roadPilot) // the autopilot only works the pedals, so it needs the auto box
				simToggleManual();
			if (upKey && !prevUp)
				simShift(1);
			if (downKey && !prevDown)
				simShift(-1);
			if (absKey && !prevAbs)
				simToggleAbs();
			if (tcKey && !prevTc)
				simToggleTractionControl();
			if (autoKey && !prevAuto && course) { // the autopilot follows the testground course
				autopilot = !autopilot;
				if (autopilot && simStatus().manual)
					simToggleManual();
			} else if (autoKey && !prevAuto && map.real) { // the road autopilot: re-planned from here to the map's destination
				const RoadDriver& route = roadAutopilot();
				if (roadPilot)
					uiMessage("Autopilot off");
				else if (route.path.empty())
					uiMessage("Right-click the map (Tab) for a destination");
				roadPilot = !roadPilot && !route.path.empty() && uiSetDestination(route.destX, route.destZ);
				handBrakeOn = handBrakeOn && !roadPilot; // it lets the handbrake off as it pulls away
				if (roadPilot && simStatus().manual)
					simToggleManual();
			} else if (autoKey && !prevAuto && provingElk()) { // the elk test's driver: P for 50, 60, 70, 80 km/h, off
				elkKmh = elkKmh >= 80.0f ? 0.0f : elkKmh == 0.0f ? 50.0f : elkKmh + 10.0f;
				elkInput = {};
				if (elkKmh > 0.0f) {
					respawn();
					if (simStatus().manual)
						simToggleManual();
				}
			}
			prevAuto = autoKey;
			// ponytail: pressure changes instantly; real airing down takes a gauge and ten minutes.
			if (airDownKey && !prevAirDown)
				simSetTyrePressure(simStatus().tyrePressure - 0.2f);
			if (airUpKey && !prevAirUp)
				simSetTyrePressure(simStatus().tyrePressure + 0.2f);
			if (muteKey && !prevMute)
				settings().sound = !settings().sound; // the menu's Sound setting, saved like the rest
			audioSetMuted(!settings().sound);
			prevMute = muteKey;
			if (lightsKey && !prevLights)
				headlights = (headlights + 1) % 3;
			prevLights = lightsKey;
			if (mapKey && !prevMap)
				uiMapToggle();
			prevMap = mapKey;
			prevAirDown = airDownKey;
			prevAirUp = airUpKey;
			prevAbs = absKey;
			prevTc = tcKey;
			prevManual = manualKey;
			prevUp = upKey;
			prevDown = downKey;
			prevLow = lowKey;
			prevLock = lockKey;
			prevRecover = recoverKey;

			// Fixed 1 kHz steps; never simulate more than 50 ms per frame so a hitch can't snowball.
			// Whatever the cap cuts off is sim time lost: the truck ran slower than real time.
			FrameStats stats{1000.0f * frameDt};
			stats.droppedMs = float(1000.0 * std::max(0.0, now - 0.05 - simTime));
			droppedTotalMs += stats.droppedMs;
			simTime = std::max(simTime, now - 0.05);
			// Any pedal, the wheel or the handbrake takes the road autopilot's place.
			if (roadPilot && (input.forward != 0.0f || std::abs(input.steer) > 0.02f || handBrakeKey || handBrakeOn)) {
				roadPilot = false;
				uiMessage("You have the wheel");
			}
			if (!roadPilot && map.real && !cinematic)
				uiFollowRoute(now);
			const double physicsStart = glfwGetTime();
			const float inputMs = float(1000.0 * (physicsStart - frameStart)); // events, keys, respawn
			while (simTime + kSimStep <= now) {
				if (elkKmh > 0.0f)
					provingElkDriver(elkKmh, 1.7f, 0.6f, elkInput);
				const char* handBack = nullptr;
				const DriverInput stepInput = cinematic ? titleDrive() : autopilot ? courseAutopilot() : roadPilot ? roadDriverStep(roadAutopilot(), handBack)
					: elkKmh > 0.0f ? elkInput : input;
				if (handBack) {
					roadPilot = false;
					uiMessage(handBack);
					if (std::strcmp(handBack, "Arrived") == 0) { // parked: the handbrake on, the route done
						handBrakeOn = true;
						roadAutopilot() = {};
					}
				}
				simStep(stepInput);
				simTime += kSimStep;
				if (course)
					courseUpdate(simTime);
				if (proving)
					provingUpdate(simTime);
				uiRecordStep(simTime, stepInput);
				++stats.steps;
			}
			stats.physicsMs = float(1000.0 * (glfwGetTime() - physicsStart));
			smooth.frameMs += 0.05f * (stats.frameMs - smooth.frameMs);
			smooth.physicsMs += 0.05f * (stats.physicsMs - smooth.physicsMs);

			int w, h;
			renderSize(w, h);
			// Minimised: 0x0 window, nothing to draw. The sim keeps running so time doesn't jump on restore.
			if (w == 0 || h == 0) {
				glfwWaitEventsTimeout(0.01); // no vsync to pace us while hidden, so don't spin a core
				continue;
			}
			if (w != width || h != height) {
				width = w;
				height = h;
				renderResize(width, height);
				uiSetRenderSize(width, height);
			}

			float bodyMtx[16];
			simBodyTransform(bodyMtx);
			// The physics keeps the tyres on top of soft ground and models the sinkage as drag; drawn,
			// the truck settles into mud and sand by the average sinkage, smoothed so it doesn't bob.
			{
				float sink = 0.0f;
				int touching = 0;
				for (int i = 0; i < kNumWheels; ++i) {
					const WheelTelemetry w = simWheelTelemetry(i);
					sink += w.contact ? w.sinkage : 0.0f;
					touching += w.contact;
				}
				drawnSink += ((touching ? sink / float(touching) : 0.0f) - drawnSink) * (1.0f - std::exp(-5.0f * frameDt));
				bodyMtx[13] -= drawnSink;
			}

			// Orbit: drag with either mouse button (outside the UI) or the right stick; scroll zooms; V resets.
			double cursorX, cursorY;
			glfwGetCursorPos(window, &cursorX, &cursorY);
			const bool dragging = !uiWantsMouse() && (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS
				|| glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS);
			if (dragging) {
				camYaw -= 0.006f * float(cursorX - prevCursorX);
				camPitch += 0.006f * float(cursorY - prevCursorY);
			}
			prevCursorX = cursorX;
			prevCursorY = cursorY;
			if (!uiWantsMouse())
				camDistance *= std::pow(0.9f, s_scroll);
			s_scroll = 0.0f;
			GLFWgamepadstate camPad;
			bool stickOrbit = false;
			if (!uiMapOpen() && glfwGetGamepadState(GLFW_JOYSTICK_1, &camPad)) { // the full map pans with the stick
				const float sx = camPad.axes[GLFW_GAMEPAD_AXIS_RIGHT_X], sy = camPad.axes[GLFW_GAMEPAD_AXIS_RIGHT_Y];
				stickOrbit = std::abs(sx) > 0.15f || std::abs(sy) > 0.15f;
				if (stickOrbit) {
					camYaw -= 2.0f * sx * frameDt;
					camPitch += 1.5f * sy * frameDt;
				}
			}
			const bool viewKey = keys && glfwGetKey(window, GLFW_KEY_V) == GLFW_PRESS;
			if (viewKey && !prevView) {
				camYaw = kChaseYaw;
				camPitch = kChasePitch;
				camDistance = kChaseDistance;
			}
			prevView = viewKey;
			if (!frozen)
				camYaw += camSpin * frameDt;
			camPitch = std::clamp(camPitch, minPitch, 1.45f);
			camDistance = std::clamp(camDistance, 4.0f, 40.0f);

			// Camera follows the truck's heading on the ground plane, offset by the orbit.
			const float pos[3] = {bodyMtx[12], bodyMtx[13], bodyMtx[14]};
			float fx = bodyMtx[8], fz = bodyMtx[10];
			const float flen = std::max(std::sqrt(fx * fx + fz * fz), 1e-3f);
			fx /= flen;
			fz /= flen;
			// Rotate "behind" (-forward) about +Y by the orbit yaw.
			const float bx = -fx * std::cos(camYaw) - fz * std::sin(camYaw);
			const float bz = -fz * std::cos(camYaw) + fx * std::sin(camYaw);
			const float horizontal = camDistance * std::cos(camPitch);
			float desired[3] = {pos[0] + horizontal * bx, pos[1] + aimHeight + camDistance * std::sin(camPitch),
				pos[2] + horizontal * bz};
			desired[1] = std::max(desired[1], simTerrainHeight(desired[0], desired[2]) + eyeClearance);
			desired[1] = std::max(desired[1], waterLevelAt(desired[0], desired[2]) + 1.0f); // never under the water
			// Smooth chase, but the camera tracks a drag directly so orbiting doesn't feel laggy, and sits behind
			// the truck from the first loading frame (easing in from the map's centre streamed the ground under a
			// camera flying across it).
			const float follow = dragging || stickOrbit || loading || snapCamera ? 1.0f : 1.0f - std::exp(-4.0f * frameDt);
			snapCamera = false;
			for (int i = 0; i < 3; ++i)
				eye[i] += (desired[i] - eye[i]) * follow;
			float at[3] = {pos[0], pos[1] + aimHeight, pos[2]};
			// The cinematic's director has the camera instead, and the sound's level; between segments, behind the
			// black, the next vehicle in its turn (its model a spare: no loading).
			float black = 0.0f;
			struct { float distance, blur; } titleFocus = {10.0f, 0.0f};
			if (cinematic) {
				const TitleView view = titleFrame(loading ? 0.0f : frameDt);
				titleFocus = {view.focus, view.blur};
				std::copy(view.eye, view.eye + 3, eye);
				std::copy(view.at, view.at + 3, at);
				renderSetFov(view.fov);
				audioSetLevel(view.level);
				black = view.black;
				if (view.next) {
					uiLoadVehicle(vehicleFile(titleVehicle(++titleSegment)).c_str());
					titleStart(titleSegment);
				}
			}

			// The sun and moon over the map now (or at the pause menu's fixed hour, or OFFROAD_TIME="YYYY-MM-DD
			// HH:MM" in the map's local time, for screenshots).
			const SkyBodies sky = skyBodies(cinematic ? titleTime : skyTime(std::getenv("OFFROAD_TIME"), settings().timeOfDay - 1, map.lon), map.lat, map.lon);
			Lighting lighting;
			skyLighting(sky, eye[1] + map.altitude, lighting);
			lighting.clouds = map.clouds;
			lighting.cloudBase = map.cloudBase - map.altitude;
			// Eye adaptation: exposure eases towards the sky model's in log space, quickly when it gets
			// brighter (the eye stops down in a second or so), slowly into the dark.
			// ponytail: metered from the sky model, not the image, so it ignores the headlights and a
			// shadowed valley; a luminance downsample of the float target if that matters.
			exposure = exposure > 0.0f ? exposure * std::pow(lighting.exposure / exposure, 1.0f - std::exp(-frameDt
				/ (lighting.exposure < exposure ? 0.7f : 3.0f))) : lighting.exposure;
			lighting.exposure = exposure;
			renderSetLighting(lighting);
			// Lamplight in the town's windows from dusk (smoothstep isn't in scope here).
			const float dusk = std::clamp((0.06f - lighting.sun[1]) / 0.14f, 0.0f, 1.0f), windowGlow = 0.12f * dusk * dusk * (3.0f - 2.0f * dusk);
			{
				float lamps[2][3];
				for (int side = 0; side < 2; ++side)
					for (int k = 0; k < 3; ++k)
						lamps[side][k] = bodyMtx[k] * lampLocal[side][0] + bodyMtx[4 + k] * lampLocal[side][1] + bodyMtx[8 + k] * lampLocal[side][2]
							+ bodyMtx[12 + k];
				renderSetHeadlights(headlights, lamps, &bodyMtx[8], &bodyMtx[4]);
			}
			// The camera's effects: the title's director sets its own focus and has the blurs whatever the settings; the
			// chase camera focuses on the truck, with only a little blur beyond it.
			{
				const GraphicsSettings& gs = settings();
				const bool title = cinematic && !std::getenv("OFFROAD_POST"); // which measures it as set
				renderSetPost(title || gs.motionBlur, title || gs.depthOfField, gs.lensFlare);
				if (cinematic)
					renderSetFocus(titleFocus.distance, titleFocus.blur);
				else
					renderSetFocus(std::hypot(eye[0] - pos[0], eye[1] - pos[1], eye[2] - pos[2]), 0.0015f);
			}
			double tick = glfwGetTime();
			renderBeginFrame(width, height, eye, at, pos);
			const float beginMs = float(1000.0 * (glfwGetTime() - tick));
			(void)beginMs;
			// Grass before the terrain, so early depth spares the terrain's texturing under the blades.
			// It leans away from the wheels and the body.
			tick = glfwGetTime();
			{
				float pushers[kNumWheels + 1][4];
				for (int i = 0; i < kNumWheels; ++i) {
					float wheelMtx[16];
					simWheelTransform(i, wheelMtx);
					const float p[4] = {wheelMtx[12], wheelMtx[13] - drawnSink, wheelMtx[14], simParams().wheelRadius + 0.25f};
					std::copy(p, p + 4, pushers[i]);
				}
				const float b[4] = {bodyMtx[12], bodyMtx[13], bodyMtx[14], 1.9f};
				std::copy(b, b + 4, pushers[kNumWheels]);
				grassSetLoading(loading);
				grassDraw(eye, pushers, kNumWheels + 1, now);
			}
			const float grassMs = float(1000.0 * (glfwGetTime() - tick));
			tick = glfwGetTime();
			const TerrainStats terrain = terrainDraw(eye, pos, ground);
			const float terrainMs = float(1000.0 * (glfwGetTime() - tick));
			for (const Marker& m : markers)
				meshDraw(*m.mesh, m.mtx);
			if (proving) {
				static const float kIdentity[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
				const float material[4] = {1.0f, 1.0f, 1.0f, 0.0f}, pbr[4] = {0.85f, 0.0f, 0.0f, 0.0f};
				for (int m : {kConcrete, kBark})
					if (bgfx::isValid(provingMesh[m].vb))
						meshDrawTextured(provingMesh[m], provingTexture[m], flatRough, material, pbr, kIdentity, kShadowNear);
				if (bgfx::isValid(provingMesh[kPaint].vb))
					meshDraw(provingMesh[kPaint], kIdentity);
				for (const Rock& r : rocks)
					modelDraw(boulder, "Boulder", r.mtx, kShadowNear);
				if (const ProvingElk* elk = provingElk())
					for (uint32_t cone : elk->cones) {
						float mtx[16];
						simConeTransform(cone, mtx);
						meshDraw(coneMesh, mtx);
					}
			}
			tick = glfwGetTime();
			scenerySetLoading(loading);
			sceneryDraw(eye, pos, now);
			animalsUpdate(frozen ? 0.0f : frameDt, pos, std::abs(simStatus().speedKmh) / 3.6f);
			animalsDraw(eye);
			buildingsSetLoading(loading);
			buildingsDraw(eye, pos, windowGlow);
			// The reflection probe round the truck: this frame's face or two of the world it reflects.
			for (int k = 0; renderProbeFace(k, pos); ++k) {
				terrainDrawProbe(pos, ground);
				sceneryDrawProbe(pos);
				buildingsDrawProbe(pos, windowGlow);
			}
			const float sceneryMs = float(1000.0 * (glfwGetTime() - tick));
			int pending = 0;
			if (loading) {
				pending = terrain.pending + sceneryPending() + grassPending() + buildingsPending();
				loadingMost = std::max(loadingMost, pending);
				// ponytail: a 20 s timeout in case something never settles (a cell that keeps re-queuing).
				loading = ++loadingFrames < 5 || (pending > 0 && glfwGetTime() - loadingStart < 20.0);
				if (!loading)
					std::fprintf(stderr, "loaded in %.1f s (%d frames, %d still pending), first live frame at %.2f s\n", glfwGetTime() - loadingStart,
							loadingFrames, pending, glfwGetTime());
			}
			tick = glfwGetTime();
			if (!(simParams() == meshParams))
				buildTruckMeshes();
			// ponytail: loads on the main thread (a few hundred ms); only the params panel's switcher gets
			// here mid-drive, the title screen picks the vehicle before the loading screen.
			if (truckFile != simParams().model) {
				loadTruckModel();
				physicsView = truck.names.empty();
			}
			const bool physicsKey = glfwGetKey(window, GLFW_KEY_F3) == GLFW_PRESS;
			if (physicsKey && !prevPhysicsView && !truck.names.empty())
				physicsView = !physicsView;
			prevPhysicsView = physicsKey;
			if (physicsView) {
				for (int i = 0; i < 2; ++i) {
					if (simParams().independent[i])
						continue; // no housing
					float axleMtx[16];
					simAxleTransform(i, axleMtx);
					axleMtx[13] -= drawnSink;
					meshDraw(axle, axleMtx);
				}
			}
			// The truck is 174k triangles: it casts only into the cascades its shadow (~5 m) can land in.
			const int truckShadow = renderShadowMask(pos, 5.0f);
			// For the motion blur, the wheels (turning) and the body move with the truck, not with the world.
			const float tyre[3] = {0.5f * simParams().wheelWidth + 0.03f, simParams().wheelRadius + 0.03f, simParams().wheelRadius + 0.03f};
			const float tyreMin[3] = {-tyre[0], -tyre[1], -tyre[2]};
			{
				// The body's bounds in its frame (the model's, else the inertia box), a few cm over; set before it's drawn, as the
				// wheels are, since its AO is looked up by its own motion (render.cpp bindAoMotion).
				float lo[3] = {-simParams().halfExtents[0], -simParams().halfExtents[1], -simParams().halfExtents[2]};
				float hi[3] = {simParams().halfExtents[0], simParams().halfExtents[1], simParams().halfExtents[2]};
				if (const int node = modelNode(truck, "Body"); node >= 0 && !physicsView && !truck.nodes[size_t(node)].empty()) {
					std::fill(lo, lo + 3, 1e9f);
					std::fill(hi, hi + 3, -1e9f);
					for (const ModelPart& part : truck.nodes[size_t(node)])
						for (int k = 0; k < 3; ++k) {
							lo[k] = std::min(lo[k], part.min[k] - 0.05f);
							hi[k] = std::max(hi[k], part.max[k] + 0.05f);
						}
				}
				renderMotionObject(kNumWheels, bodyMtx, lo, hi, false);
			}
			dustWetTruck();
			for (int i = 0; i < kNumWheels; ++i) {
				float wheelMtx[16];
				simWheelTransform(i, wheelMtx);
				wheelMtx[13] -= drawnSink;
				renderMotionObject(i, wheelMtx, tyreMin, tyre, true);
				if (physicsView)
					meshDraw(wheel, wheelMtx);
				else
					modelDraw(truck, kWheelNodes[i], wheelMtx, truckShadow);
			}
			if (physicsView) {
				for (int i = 0; i < meshParams.shapeCount; ++i) {
					float mtx[16];
					bx::mtxMul(mtx, shapeMtx[i], bodyMtx);
					meshDraw(body[i], mtx, 0.35f); // see-through, so the axles and wheels show
				}
			}
			else {
				modelDraw(truck, "Body", bodyMtx, truckShadow);
				chassisDraw(truck, bodyMtx, drawnSink, truckShadow); // the live axles and links, if the model has them
			}
			renderSetWet(nullptr, nullptr, 0.0f);

			{
				// Sound follows the sim: engine rpm and pedal, speed, and how much the tyres are scrubbing.
				const SimStatus st = simStatus();
				float scrub = 0.0f, gravel = 0.0f;
				for (int i = 0; i < kNumWheels; ++i) {
					const WheelTelemetry w = simWheelTelemetry(i);
					if (!w.contact)
						continue;
					scrub += std::abs(w.wheelSpeed - w.groundSpeed) + 0.2f * std::abs(w.slipAngleDeg) * std::abs(w.groundSpeed) / 57.3f;
					gravel += w.surface == kGravel ? 0.25f : 0.0f;
				}
				const float firing = st.engineRunning ? 1.0f : st.engineOn ? 0.3f : 0.0f; // cranking: compression only
				audioUpdate(st.rpm, st.throttle * firing, firing, st.speedKmh / 3.6f, scrub, gravel);
			}
			terrainDrawWater(eye); // before the sea, which is hidden under the lakes below its level
			renderSea();
			drawBarrier();
			dustUpdate(frameDt);
			dustDraw();
			const float truckMs = float(1000.0 * (glfwGetTime() - tick)); // truck, audio, dust

			const SimStatus s = simStatus();
			char gear[4];
			std::snprintf(gear, sizeof(gear), "%s", s.gear < 0 ? "R" : s.gear == 0 ? "N" : "");
			if (s.gear > 0)
				std::snprintf(gear, sizeof(gear), "%d", s.gear);
			const bool showStats = settings().showStats && !loading && !cinematic; // graphics setting: the debug text lines
			if (showStats) {
				char drive[48]; // the transfer and diffs
				if (simParams().fwd)
					std::snprintf(drive, sizeof(drive), "FWD");
				else if (s.partTime)
					std::snprintf(drive, sizeof(drive), "%s  diff locks %s", s.lowRange ? "4L" : s.centreDiffLocked ? "4H" : "2H",
						s.frontLocked ? "F+R" : s.rearLocked ? "R" : "off");
				else
					std::snprintf(drive, sizeof(drive), "%s range  centre diff %s", s.lowRange ? "LOW" : "HIGH",
						s.centreDiffLocked ? "LOCKED" : "open");
				bgfx::dbgTextPrintf(1, 1, 0x0f,
					"%s  %5.1f km/h  %4.0f rpm%s  %s %s  clutch %3.0f%%  %s  axles %+5.1f %+5.1f deg  ABS %s  TC %s",
					simParams().name, s.speedKmh, s.rpm, s.crawl ? " crawl" : "", s.manual ? "manual" : "auto", gear, 100.0f * s.clutch, drive,
					s.articulationDeg[0], s.articulationDeg[1],
					simParams().absAid == VehicleParams::kAidNone ? "none" : !s.abs ? "off" : s.absActive ? "ACTIVE" : "on",
					simParams().tcAid == VehicleParams::kAidNone ? "none" : !s.tractionControl ? "off" : s.tcActive ? "ACTIVE" : "on");
				bgfx::dbgTextPrintf(1, 2, 0x08,
					"W/S drive  A/D steer  Space handbrake  I engine  L range  C centre lock / 2H-4H  X Z rear front locker  M manual  Q/E shift  B ABS  T traction  P autopilot  [ ] tyre pressure  N sound  H lights  Tab map (+/- zoom, F truck)  R restart  shift-R recover  %sF1 panels  F2 save 30 s  F3 physics view  drag/scroll camera  V reset view  Esc pause", proving ? "1-9 station  " : "");
			}
			const bgfx::Stats* gpu = bgfx::getStats();
			const float gpuMs = 1000.0f * float(gpu->gpuTimeEnd - gpu->gpuTimeBegin) / float(std::max<int64_t>(gpu->gpuTimerFreq, 1));
			// Spikes: the smoothed averages hide hitches, so keep the last 5 s of frame times and count
			// the ones over 1.5 x the target period (33 ms on a 30 fps cap, 16.7 ms otherwise).
			recent[recentAt] = stats.frameMs;
			recentAt = (recentAt + 1) % 300;
			const float period = float(1000.0 * (settingsFramePeriod() > 0.0 ? settingsFramePeriod() : 1.0 / 60.0));
			const float spikeMs = 1.5f * period;
			float worstMs = 0.0f;
			int spikes = 0;
			for (float f : recent) {
				worstMs = std::max(worstMs, f);
				spikes += f > spikeMs;
			}
			char hud[384];
			std::snprintf(hud, sizeof(hud),
				"%3.0f fps  frame %5.2f ms  gpu %5.2f ms  physics %5.2f ms (%2d steps)  worst %.0f ms, %d spikes/5 s  dropped %.0f ms  terrain %d nodes %dk tris, %d resident, %d pending  tiles %d, %d stalls  fuel %.1f L, %.1f L/h",
				1000.0f / std::max(smooth.frameMs, 0.01f), smooth.frameMs, gpuMs, smooth.physicsMs, stats.steps, worstMs, spikes, droppedTotalMs,
				terrain.drawn, terrain.triangles / 1000, terrain.resident, terrain.pending, s.tiles, s.tileStalls, s.fuel, s.fuelRate);
			if (showStats) {
				bgfx::dbgTextPrintf(1, 3, 0x08, "%s", hud);
				bgfx::dbgTextPrintf(1, 5, 0x08, "scenery (instances/triangles, ! = over budget): %s  %s  %s", sceneryStats(), grassStats(), buildingsStats());
				bgfx::dbgTextPrintf(1, 6, 0x08, "%s", animalsStats());
			}
			// OFFROAD_STATS=1: the same line on stderr once a second, for measuring from a terminal, and
			// every spike with what the main thread was doing that frame.
			static const bool logStats = std::getenv("OFFROAD_STATS") != nullptr;
			static double nextLog = 0.0;
			if (logStats && now >= nextLog) {
				nextLog = now + 1.0;
				std::fprintf(stderr, "%s  pos %.0f %.0f %.0f  %dx%d  scenery %s  %s  %s  %s\n", hud, pos[0], pos[1], pos[2], width, height, sceneryStats(),
					grassStats(), buildingsStats(), animalsStats());
			}
			if (proving) {
				for (const ProvingLabel& l : provingLabels())
					if ((eye[0] - l.pos[0]) * l.facing[0] + (eye[2] - l.pos[2]) * l.facing[1] >= 0.0f) // signs: front only
						uiLabel(l.pos, l.text.c_str(), l.big);
				uiPanel(provingPanel().c_str(), provingWarning().c_str());
			}
			tick = glfwGetTime();
			if (loading)
				uiLoading(cinematic ? "" : mapName, 1.0f - 0.2f * float(pending) / float(loadingMost));
			else if (cinematic) {
				const UiAction action = uiTitle(menuMap, menuVehicle, black);
				if (action == UiAction::Drive)
					startDrive();
				else if (action == UiAction::Quit)
					glfwSetWindowShouldClose(window, GLFW_TRUE);
			}
			else switch (uiFrame(simTime, stats, autopilot || roadPilot || elkKmh > 0.0f, paused, headlights)) {
			case UiAction::Pause: paused = true; break;
			case UiAction::Resume: paused = false; break;
			case UiAction::Restart: respawn(); paused = false; break;
			case UiAction::Title: enterTitle(); break;
			case UiAction::Quit: glfwSetWindowShouldClose(window, GLFW_TRUE); break;
			default: break;
			}
			audioSetPaused(paused || loading);
			if (!paused && !(settings() == saved) && !std::getenv("OFFROAD_PRESET")) { // measuring runs leave the file alone
				settingsSave(OFFROAD_SETTINGS_FILE);
				saved = settings();
			}
			lastUiMs = float(1000.0 * (glfwGetTime() - tick));
			takeShots(wall);
			tick = glfwGetTime();
			renderEndFrame();
			lastFrameMs = float(1000.0 * (glfwGetTime() - tick)); // bgfx::frame: submit + the vsync wait
			// This frame's whole main-thread time, section by section; anything left is the HUD text and
			// the frame cap below. "input" includes glfwPollEvents, which stalls when another app is activated.
			const float thisFrameMs = float(1000.0 * (glfwGetTime() - frameStart));
			if (logStats && thisFrameMs > spikeMs && wall > 2.0) {
				const SceneryFrame sf = sceneryFrame();
				std::fprintf(stderr, "SPIKE t=%.1f frame %.1f ms (wall since last %.1f): input %.1f  physics %.1f (%d steps, %d stalls)  "
					"grass %.1f  terrain %.1f (uploads %d evicted %d)  scenery %.1f (cells +%d -%d colliders +%d -%d)  truck %.1f  ui %.1f  bgfx %.1f  dropped %.0f  gpu %.1f\n",
					wall, thisFrameMs, stats.frameMs, inputMs, stats.physicsMs, stats.steps, s.tileStalls - lastStalls, grassMs, terrainMs, terrain.uploads,
					terrain.evicted, sceneryMs, sf.cellsAdded, sf.cellsRemoved, sf.collidersAdded, sf.collidersRemoved, truckMs, lastUiMs, lastFrameMs,
					stats.droppedMs, gpuMs);
			}
			lastStalls = s.tileStalls;
			// Frame cap: a steady 30 feels better than 30-45 wandering. With vsync on, 30 lands on every
			// other refresh. ponytail: sleep-based, ~1 ms jitter; the swap interval isn't exposed by bgfx.
			if (const double period = settingsFramePeriod(); period > 0.0) {
				nextFrame = std::max(nextFrame + period, glfwGetTime() - period);
				tick = glfwGetTime();
				while (glfwGetTime() < nextFrame)
					std::this_thread::sleep_for(std::chrono::microseconds(500));
				lastCapMs = float(1000.0 * (glfwGetTime() - tick));
			}
		}

		const double leaving = glfwGetTime();
		sceneryShutdown();
		animalsShutdown();
		buildingsShutdown();
		grassShutdown();
		for (const Rock& r : rocks)
			simRemoveStatic(r.body);
		modelDestroy(boulder);
		provingShutdown();
		for (const Mesh& m : provingMesh)
			if (bgfx::isValid(m.vb))
				meshDestroy(m);
		if (bgfx::isValid(coneMesh.vb))
			meshDestroy(coneMesh);
		for (bgfx::TextureHandle t : {provingTexture[0], provingTexture[1], flatRough})
			if (bgfx::isValid(t))
				bgfx::destroy(t);
		for (const Mesh* m : {&poleOrange, &poleWhite, &gatePole, &gateBar})
			meshDestroy(*m);
		modelDestroy(truck);
		for (auto& [file, model] : spares)
			modelDestroy(model);
		meshDestroy(wheel);
		meshDestroy(axle);
		for (int i = 0; i < meshParams.shapeCount; ++i)
			meshDestroy(body[i]);
		for (bgfx::TextureHandle t : ground)
			bgfx::destroy(t);
		terrainShutdown();
		simShutdown();
		worldUnload();
		dustClear();
		courseShutdown();
		uiMapShutdown();
		renderSetFov(60.0f);
		audioSetLevel(1.0f);
		if (!backToTitle && !reload)
			break;
		// Back to the title screen (or on to the map picked over it), with a fresh physics world, as at startup.
		if (!std::getenv("OFFROAD_PRESET"))
			settingsSave(OFFROAD_SETTINGS_FILE); // changed in the pause menu, not saved yet (that's on resume)
		audioSetPaused(true);
		simInit();
		title = backToTitle;
		if (reload) // no vehicle in the fresh physics
			uiLoadVehicle(vehicleFile(vehicle).c_str());
		customSpawn = false; // --spawn was for the command line's map
		if (logLoad)
			std::fprintf(stderr, "back to the title in %.2f s\n", glfwGetTime() - leaving);
	}

	audioShutdown();
	uiShutdown();
	renderShutdown();
	glfwDestroyWindow(window);
	glfwTerminate();
	return 0;
}
