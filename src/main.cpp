#include "audio.h"
#include "course.h"
#include "dust.h"
#include "model.h"
#include "render.h"
#include "scenery.h"
#include "sim.h"
#include "ui.h"
#include "world.h"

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
#include <array>
#include <cmath>
#include <cstdio>
#include <string>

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

// ponytail: one mesh of at most 513 x 513 samples over the whole map; stage 3's quadtree replaces it.
static Mesh meshTerrain()
{
	const float size = worldMap().size;
	const float spacing = std::max(1.0f, size / 512.0f);
	const int n = int(size / spacing) + 1;
	const float originX = -0.5f * size, originZ = -0.5f * size;
	std::vector<float> heights(size_t(n) * n);
	std::vector<uint8_t> surfaces(size_t(n) * n);
	for (int z = 0; z < n; ++z)
		for (int x = 0; x < n; ++x) {
			heights[size_t(z) * n + x] = worldHeight(originX + float(x) * spacing, originZ + float(z) * spacing, spacing);
			surfaces[size_t(z) * n + x] = worldSurface(originX + float(x) * spacing, originZ + float(z) * spacing);
		}
	auto h = [&](int x, int z) {
		return heights[size_t(std::clamp(z, 0, n - 1)) * n + std::clamp(x, 0, n - 1)];
	};

	// Texture weights per sample (grass, earth, rock, sand, mud, gravel): the surface's own texture;
	// dirt is grass on the flat giving way to bare earth from ~20 degrees. Blurred over 3x3 below so
	// patch edges blend.
	std::vector<std::array<float, kGroundTextures>> base(size_t(n) * n);
	for (int z = 0; z < n; ++z) {
		for (int x = 0; x < n; ++x) {
			const size_t i = size_t(z) * n + x;
			const float dx = (h(x + 1, z) - h(x - 1, z)) / (2.0f * spacing);
			const float dz = (h(x, z + 1) - h(x, z - 1)) / (2.0f * spacing);
			const float ny = 1.0f / std::sqrt(dx * dx + 1.0f + dz * dz);
			auto& w = base[i];
			w.fill(0.0f);
			switch (surfaces[i]) {
			case kRock: w[2] = 1.0f; break;
			case kSand: w[3] = 1.0f; break;
			case kMud: w[4] = 1.0f; break;
			case kGravel: w[5] = 1.0f; break;
			default: {
				const float grass = std::clamp((ny - 0.88f) / 0.06f, 0.0f, 1.0f);
				w[0] = grass;
				w[1] = 1.0f - grass;
			}
			}
		}
	}

	std::vector<TerrainVertex> verts;
	verts.reserve(size_t(n) * n);
	for (int z = 0; z < n; ++z) {
		for (int x = 0; x < n; ++x) {
			// Central differences; normal of the surface y = h(x, z).
			const float dx = (h(x + 1, z) - h(x - 1, z)) / (2.0f * spacing);
			const float dz = (h(x, z + 1) - h(x, z - 1)) / (2.0f * spacing);
			const float len = std::sqrt(dx * dx + 1.0f + dz * dz);
			std::array<float, kGroundTextures> w{};
			for (int oz = -1; oz <= 1; ++oz)
				for (int ox = -1; ox <= 1; ++ox) {
					const auto& b = base[size_t(std::clamp(z + oz, 0, n - 1)) * n + std::clamp(x + ox, 0, n - 1)];
					for (int k = 0; k < kGroundTextures; ++k)
						w[k] += b[k] / 9.0f;
				}
			uint32_t packed = 0;
			for (int k = 0; k < 4; ++k)
				packed |= uint32_t(std::lround(w[k] * 255.0f)) << (8 * k);
			verts.push_back({originX + float(x) * spacing, h(x, z), originZ + float(z) * spacing,
				-dx / len, 1.0f / len, -dz / len, packed, w[4], w[5]});
		}
	}

	std::vector<uint32_t> indices;
	indices.reserve(size_t(n - 1) * (n - 1) * 6);
	for (int z = 0; z < n - 1; ++z) {
		for (int x = 0; x < n - 1; ++x) {
			const uint32_t i = uint32_t(z * n + x);
			const uint32_t below = i + uint32_t(n);
			// Counter-clockwise seen from above (+Y), right-handed.
			indices.insert(indices.end(), {i, below, i + 1, i + 1, below, below + 1});
		}
	}
	return meshCreateTerrain(verts, indices);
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
	// --map <name>: a folder in assets/maps, or the procedural testground (default until stage 6).
	const char* mapName = "testground";
	for (int i = 1; i + 1 < argc; ++i)
		if (std::string(argv[i]) == "--map")
			mapName = argv[++i];
	if (!worldLoad(mapName, OFFROAD_MAP_DIR))
		return 1;
	const MapInfo& map = worldMap();
	if (!glfwInit()) {
		std::fprintf(stderr, "glfwInit failed\n");
		return 1;
	}
	glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
	// 85% of the main screen's usable area, centred: room for both panels and the dashboard.
	int areaX = 0, areaY = 0, areaW = 1280, areaH = 720;
	if (GLFWmonitor* monitor = glfwGetPrimaryMonitor())
		glfwGetMonitorWorkarea(monitor, &areaX, &areaY, &areaW, &areaH);
	const int windowW = std::max(1280, areaW * 85 / 100), windowH = std::max(720, areaH * 85 / 100);
	glfwWindowHint(GLFW_POSITION_X, areaX + (areaW - windowW) / 2);
	glfwWindowHint(GLFW_POSITION_Y, areaY + (areaH - windowH) / 2);
	GLFWwindow* window = glfwCreateWindow(windowW, windowH, "Offroad", nullptr, nullptr);
	if (!window) {
		std::fprintf(stderr, "glfwCreateWindow failed\n");
		glfwTerminate();
		return 1;
	}

	int width, height;
	glfwGetFramebufferSize(window, &width, &height);
	if (!renderInit(nativeWindow(window), nativeDisplay(), width, height)) {
		std::fprintf(stderr, "bgfx::init failed\n");
		glfwTerminate();
		return 1;
	}

	simInit();
	glfwSetScrollCallback(window, onScroll);
	uiInit(window, OFFROAD_PARAMS_FILE);

	const Mesh terrain = meshTerrain();
	// Poly Haven ground textures, in TerrainVertex weight order; flat grey if a file is missing.
	bgfx::TextureHandle ground[kGroundTextures];
	for (int i = 0; i < kGroundTextures; ++i) {
		static const char* const kNames[kGroundTextures] = {"grass", "earth", "rock", "sand", "mud", "gravel"};
		const std::string path = std::string(OFFROAD_TEXTURE_DIR) + kNames[i] + ".jpg";
		ground[i] = textureLoadFile(path.c_str());
		if (!bgfx::isValid(ground[i])) {
			std::fprintf(stderr, "can't load %s\n", path.c_str());
			const uint32_t grey = 0xff808080;
			ground[i] = textureCreateRgba8(1, 1, &grey);
		}
	}
	const Mesh body = meshBox(kBodyHalfExtents[0], kBodyHalfExtents[1], kBodyHalfExtents[2], 0xff3d5a2e);
	if (!audioInit())
		std::fprintf(stderr, "no audio device, running silent\n");
	// The course, its markers and the scenery are built for the testground; a real map just spawns
	// the truck where map.json says (scenery streams in stage 4, a course needs real tracks, stage 7).
	auto respawn = [&] {
		if (map.real)
			simPlace(map.spawnX, map.spawnZ, map.spawnHeading);
		else
			courseRestart(); // on the run-up to the line, facing down the course
	};
	if (!map.real) {
		courseInit();
		sceneryInit(OFFROAD_SCENERY_DIR);
	}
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
	if (!map.real) {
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
	Model defender;
	if (!modelLoad(OFFROAD_MODEL_FILE, defender))
		std::fprintf(stderr, "can't load %s, drawing the physics shapes\n", OFFROAD_MODEL_FILE);
	bool physicsView = defender.names.empty(), prevPhysicsView = false;
	static const char* const kWheelNodes[kNumWheels] = {"Wheel_FL", "Wheel_FR", "Wheel_RL", "Wheel_RR"};

	const Mesh axle = meshBox(kAxleHalfExtents[0], kAxleHalfExtents[1], kAxleHalfExtents[2], 0xff1e1e1e);
	const Mesh wheel = meshCylinder(kWheelRadius, 0.5f * kWheelWidth, 0xff262626, 0xff9a9a9a, 0xff5a5a5a);
	const float identity[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

	DriverInput input;
	float keySteer = 0.0f;
	bool prevLow = false, prevLock = false, prevRecover = false, prevManual = false, prevUp = false, prevDown = false,
		prevAbs = false, prevTc = false, prevAuto = false,
		prevAirDown = false, prevAirUp = false, prevMute = false;
	bool autopilot = false;
	float eye[3] = {0.0f, 5.0f, -10.0f};
	float drawnSink = 0.0f; // m the truck is drawn into soft ground
	// Orbit camera, relative to the truck's heading: yaw 0 is straight behind. Defaults are the chase view.
	constexpr float kChaseYaw = 0.0f, kChasePitch = 0.29f, kChaseDistance = 9.4f; // ~9 m behind, 3.5 m up
	float camYaw = kChaseYaw, camPitch = kChasePitch, camDistance = kChaseDistance;
	double prevCursorX = 0.0, prevCursorY = 0.0;
	bool prevView = false;
	double simTime = glfwGetTime();
	double lastFrame = simTime;
	FrameStats smooth{};
	float droppedTotalMs = 0.0f;

	while (!glfwWindowShouldClose(window)) {
		glfwPollEvents();
		if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
			glfwSetWindowShouldClose(window, GLFW_TRUE);

		const double now = glfwGetTime();
		const float frameDt = float(now - lastFrame);
		lastFrame = now;

		// Typing in a UI field shouldn't drive the truck.
		const bool keys = !uiWantsKeyboard();
		float throttle = axis(window, GLFW_KEY_W, GLFW_KEY_S) + axis(window, GLFW_KEY_UP, GLFW_KEY_DOWN);
		float steer = axis(window, GLFW_KEY_D, GLFW_KEY_A) + axis(window, GLFW_KEY_RIGHT, GLFW_KEY_LEFT);
		float handBrake = float(glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS);
		bool lowKey = glfwGetKey(window, GLFW_KEY_L) == GLFW_PRESS;
		bool lockKey = glfwGetKey(window, GLFW_KEY_C) == GLFW_PRESS;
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
		if (!keys) {
			throttle = steer = handBrake = 0.0f;
			lowKey = lockKey = recoverKey = manualKey = upKey = downKey = absKey = tcKey = autoKey = airDownKey = airUpKey = muteKey = false;
		}

		float padSteer = 0.0f;
		GLFWgamepadstate pad;
		if (glfwGetGamepadState(GLFW_JOYSTICK_1, &pad)) {
			// Triggers rest at -1.
			throttle += 0.5f * (pad.axes[GLFW_GAMEPAD_AXIS_RIGHT_TRIGGER] + 1.0f)
				- 0.5f * (pad.axes[GLFW_GAMEPAD_AXIS_LEFT_TRIGGER] + 1.0f);
			const float stick = pad.axes[GLFW_GAMEPAD_AXIS_LEFT_X];
			if (std::abs(stick) > 0.1f)
				padSteer = stick;
			handBrake = std::max(handBrake, float(pad.buttons[GLFW_GAMEPAD_BUTTON_A]));
			lowKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_Y] != 0;
			lockKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_X] != 0;
			recoverKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_BACK] != 0;
			manualKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_START] != 0;
			upKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_RIGHT_BUMPER] != 0;
			downKey |= pad.buttons[GLFW_GAMEPAD_BUTTON_LEFT_BUMPER] != 0;
		}

		input.forward = std::clamp(throttle, -1.0f, 1.0f);
		// Keyboard steering ramps like a real wheel instead of snapping; the stick is already analog.
		keySteer = approach(keySteer, std::clamp(steer, -1.0f, 1.0f), 2.5f * frameDt);
		input.steer = std::clamp(keySteer + padSteer, -1.0f, 1.0f);
		input.handBrake = handBrake;
		if (lowKey && !prevLow)
			simToggleLowRange();
		if (lockKey && !prevLock)
			simToggleCentreDiffLock();
		if (recoverKey && !prevRecover) {
			if (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS)
				simRecover(); // right it in place
			else
				respawn();
		}
		if (manualKey && !prevManual && !autopilot) // the autopilot only works the pedals, so it needs the auto box
			simToggleManual();
		if (upKey && !prevUp)
			simShift(1);
		if (downKey && !prevDown)
			simShift(-1);
		if (absKey && !prevAbs)
			simToggleAbs();
		if (tcKey && !prevTc)
			simToggleTractionControl();
		if (autoKey && !prevAuto && !map.real) { // the autopilot follows the testground course
			autopilot = !autopilot;
			if (autopilot && simStatus().manual)
				simToggleManual();
		}
		prevAuto = autoKey;
		// ponytail: pressure changes instantly; real airing down takes a gauge and ten minutes.
		if (airDownKey && !prevAirDown)
			simSetTyrePressure(simStatus().tyrePressure - 0.2f);
		if (airUpKey && !prevAirUp)
			simSetTyrePressure(simStatus().tyrePressure + 0.2f);
		if (muteKey && !prevMute)
			audioToggleMute();
		prevMute = muteKey;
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
		const double physicsStart = glfwGetTime();
		while (simTime + kSimStep <= now) {
			const DriverInput stepInput = autopilot ? courseAutopilot() : input;
			simStep(stepInput);
			simTime += kSimStep;
			if (!map.real)
				courseUpdate(simTime);
			uiRecordStep(simTime, stepInput);
			++stats.steps;
		}
		stats.physicsMs = float(1000.0 * (glfwGetTime() - physicsStart));
		smooth.frameMs += 0.05f * (stats.frameMs - smooth.frameMs);
		smooth.physicsMs += 0.05f * (stats.physicsMs - smooth.physicsMs);

		int w, h;
		glfwGetFramebufferSize(window, &w, &h);
		// Minimised: 0x0 framebuffer, nothing to draw. The sim keeps running so time doesn't jump on restore.
		if (w == 0 || h == 0) {
			glfwWaitEventsTimeout(0.01); // no vsync to pace us while hidden, so don't spin a core
			continue;
		}
		if (w != width || h != height) {
			width = w;
			height = h;
			renderResize(width, height);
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
		if (glfwGetGamepadState(GLFW_JOYSTICK_1, &camPad)) {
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
		camPitch = std::clamp(camPitch, 0.05f, 1.45f);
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
		float desired[3] = {pos[0] + horizontal * bx, pos[1] + 0.8f + camDistance * std::sin(camPitch),
			pos[2] + horizontal * bz};
		desired[1] = std::max(desired[1], simTerrainHeight(desired[0], desired[2]) + 1.5f);
		// Smooth chase, but the camera tracks a drag directly so orbiting doesn't feel laggy.
		const float follow = dragging || stickOrbit ? 1.0f : 1.0f - std::exp(-4.0f * frameDt);
		for (int i = 0; i < 3; ++i)
			eye[i] += (desired[i] - eye[i]) * follow;
		const float at[3] = {pos[0], pos[1] + 0.8f, pos[2]};

		renderBeginFrame(width, height, eye, at, pos);
		meshDrawTerrain(terrain, ground, identity);
		for (const Marker& m : markers)
			meshDraw(*m.mesh, m.mtx);
		if (!map.real)
			sceneryDraw(eye, pos);
		const bool physicsKey = glfwGetKey(window, GLFW_KEY_F3) == GLFW_PRESS;
		if (physicsKey && !prevPhysicsView && !defender.names.empty())
			physicsView = !physicsView;
		prevPhysicsView = physicsKey;
		if (physicsView) {
			for (int i = 0; i < 2; ++i) {
				float axleMtx[16];
				simAxleTransform(i, axleMtx);
				axleMtx[13] -= drawnSink;
				meshDraw(axle, axleMtx);
			}
		}
		for (int i = 0; i < kNumWheels; ++i) {
			float wheelMtx[16];
			simWheelTransform(i, wheelMtx);
			wheelMtx[13] -= drawnSink;
			if (physicsView)
				meshDraw(wheel, wheelMtx);
			else
				modelDraw(defender, kWheelNodes[i], wheelMtx);
		}
		if (physicsView)
			meshDraw(body, bodyMtx, 0.35f); // see-through, so the axles and wheels show
		else
			modelDraw(defender, "Body", bodyMtx);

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
			audioUpdate(st.rpm, st.throttle, st.speedKmh / 3.6f, scrub, gravel);
		}
		dustUpdate(frameDt);
		dustDraw();

		const SimStatus s = simStatus();
		char gear[4];
		std::snprintf(gear, sizeof(gear), "%s", s.gear < 0 ? "R" : s.gear == 0 ? "N" : "");
		if (s.gear > 0)
			std::snprintf(gear, sizeof(gear), "%d", s.gear);
		bgfx::dbgTextPrintf(1, 1, 0x0f,
			"Defender 110  %5.1f km/h  %4.0f rpm  %s %s  clutch %3.0f%%  %s range  centre diff %s  axles %+5.1f %+5.1f deg  ABS %s  TC %s",
			s.speedKmh, s.rpm, s.manual ? "manual" : "auto", gear, 100.0f * s.clutch, s.lowRange ? "LOW" : "HIGH",
			s.centreDiffLocked ? "LOCKED" : "open", s.articulationDeg[0], s.articulationDeg[1],
			!s.abs ? "off" : s.absActive ? "ACTIVE" : "on", !s.tractionControl ? "off" : s.tcActive ? "ACTIVE" : "on");
		bgfx::dbgTextPrintf(1, 2, 0x08,
			"W/S drive  A/D steer  Space handbrake  L range  C centre lock  M manual  Q/E shift  B ABS  T traction  P autopilot  [ ] tyre pressure  N mute  R restart  shift-R recover  F1 panels  F2 save 30 s  F3 physics view  drag/scroll camera  V reset view");
		bgfx::dbgTextPrintf(1, 3, 0x08, "%3.0f fps  frame %5.2f ms  physics %5.2f ms (%2d steps)  sim time dropped %.0f ms",
			1000.0f / std::max(smooth.frameMs, 0.01f), smooth.frameMs, smooth.physicsMs, stats.steps, droppedTotalMs);
		uiFrame(simTime, stats, autopilot);
		renderEndFrame();
	}

	sceneryShutdown();
	audioShutdown();
	uiShutdown();
	for (const Mesh* m : {&poleOrange, &poleWhite, &gatePole, &gateBar})
		meshDestroy(*m);
	modelDestroy(defender);
	meshDestroy(wheel);
	meshDestroy(axle);
	meshDestroy(body);
	for (bgfx::TextureHandle t : ground)
		bgfx::destroy(t);
	meshDestroy(terrain);
	simShutdown();
	worldUnload();
	renderShutdown();
	glfwDestroyWindow(window);
	glfwTerminate();
	return 0;
}
