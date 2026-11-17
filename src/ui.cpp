#include "ui.h"
#include "animals.h"
#include "paths.h"
#include "audio.h"
#include "course.h"
#include "grass.h"
#include "json.h"
#include "photo.h"
#include "proving.h"
#include "render.h"
#include "roaddriver.h"
#include "settings.h"
#include "sim.h"
#include "world.h"

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <implot.h>

#include <algorithm>
#include <array>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

static std::string s_paramsPath;
static std::filesystem::file_time_type s_paramsTime;
static std::string s_paramsMessage;
static std::vector<std::string> s_vehicles; // folder names in vehicles/
static std::vector<std::string> s_vehicleNames; // and each one's "name", for the title screen
// Sliders edit this; Apply/Save copy it into the live params so the truck never runs half-applied.
static VehicleParams s_draft;
static bool s_visible; // F1: the telemetry and params panels, hidden as each map loads (uiHidePanels)

// Rolling telemetry history for the plots, one sample per frame.
constexpr int kHistory = 1200;
enum { kLoad, kSlip, kAngle, kTorque, kTreadSpeed, kChannels }; // per wheel
enum { kSpeed, kRpm, kDrivelineRpm, kClutch, kGear, kFrameMs, kPhysicsMs, kStick, kSteer, kPitch, kRoll, kScalars };
static float s_time[kHistory];
static float s_values[kChannels][kNumWheels][kHistory];
static float s_scalars[kScalars][kHistory];
static int s_head, s_count;
static float s_stick, s_steer; // uiSetSteering

void uiSetSteering(float stick, float command)
{
	s_stick = stick;
	s_steer = command;
}

// Recorder: every physics step of the last 30 s, written to CSV on F2.
struct Sample
{
	float t;
	DriverInput input;
	SimStatus status;
	float body[16];
	WheelTelemetry wheels[kNumWheels];
};
constexpr int kRecordSteps = 30000;
static Sample s_samples[kRecordSteps];
static int s_sampleHead, s_sampleCount;
static std::string s_recordMessage = "F2 saves the last 30 s to CSV";

static const char* const kWheelNames[kNumWheels] = {"FL", "FR", "RL", "RR"};

// The later of vehicle.json and the sound.json next to it.
static std::filesystem::file_time_type paramsFileTime()
{
	std::error_code ec;
	const auto sound = std::filesystem::last_write_time(std::filesystem::path(s_paramsPath).parent_path() / "sound.json", ec);
	return std::max(std::filesystem::last_write_time(s_paramsPath, ec), sound);
}

// Loads over the defaults, so a key missing from this file doesn't keep another vehicle's value. False: unreadable,
// the params as they were.
static bool loadParams(const char* verb)
{
	const auto start = std::chrono::steady_clock::now();
	const VehicleParams before = simParams();
	simParams() = VehicleParams{};
	const bool loaded = simLoadParams(s_paramsPath.c_str());
	if (loaded) {
		simApplyParams();
		audioSetEngine(simParams().sound);
		char ms[32];
		std::snprintf(ms, sizeof(ms), " (%.1f ms)", std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - start).count());
		s_paramsMessage = std::string(verb) + " " + s_paramsPath + ms;
		std::fprintf(stderr, "%s\n", s_paramsMessage.c_str());
	} else {
		simParams() = before;
		s_paramsMessage = "can't read " + s_paramsPath;
	}
	s_paramsTime = paramsFileTime();
	s_draft = simParams();
	return loaded;
}

static void applyDraft()
{
	simParams() = s_draft;
	simApplyParams();
	audioSetEngine(simParams().sound);
}

static ImFont* s_titleFont; // uiTitleFont

void uiInit(GLFWwindow* window, const char* paramsPath)
{
	ImGui::CreateContext();
	ImPlot::CreateContext();
	ImGui::GetIO().IniFilename = nullptr; // windows open where the code puts them
	// ImGui's own font for everything; Cinzel (assets/fonts, SIL OFL) for the cutscenes' titles, any size crisp.
	ImGui::GetIO().Fonts->AddFontDefault();
	if (const char* title = offroadPath("assets/fonts/Cinzel.ttf"); std::filesystem::exists(title))
		s_titleFont = ImGui::GetIO().Fonts->AddFontFromFileTTF(title, 64.0f);
	ImGui_ImplGlfw_InitForOther(window, true);
	renderImguiInit();

	s_paramsPath = paramsPath;
	// First run writes the defaults out so there's a file to edit.
	if (!std::filesystem::exists(s_paramsPath)) {
		std::filesystem::create_directories(std::filesystem::path(s_paramsPath).parent_path());
		simSaveParams(s_paramsPath.c_str());
	}
	loadParams("loaded");
	// Every vehicles/<id>/vehicle.json, for the switcher in the params panel.
	std::error_code ec;
	for (const auto& entry : std::filesystem::directory_iterator(std::filesystem::path(s_paramsPath).parent_path().parent_path(), ec))
		if (std::filesystem::exists(entry.path() / "vehicle.json"))
			s_vehicles.push_back(entry.path().filename().string());
	std::sort(s_vehicles.begin(), s_vehicles.end());
	for (const std::string& id : s_vehicles) {
		std::ifstream file(std::filesystem::path(s_paramsPath).parent_path().parent_path() / id / "vehicle.json");
		std::stringstream text;
		text << file.rdbuf();
		s_vehicleNames.push_back(Json::parse(text.str())["name"].str(id.c_str()));
	}
}

void uiLoadVehicle(const char* path)
{
	const std::string previous = s_paramsPath;
	s_paramsPath = path;
	if (!loadParams("switched to")) { // a bad id (event v): keep the vehicle there was, and its file for Save and Reload
		s_paramsPath = previous;
		s_paramsTime = paramsFileTime();
		return;
	}
	simResetTyres(); // a new set with each vehicle (nothing is saved yet)
}

// Map: the whole map as one texture built at load (worldMapImage), a corner minimap turning with
// the truck, and Tab's full map with the trail driven so far.
static bgfx::TextureHandle s_mapTexture = BGFX_INVALID_HANDLE;
// The small buildings' coverage over the map's square on screen, redrawn when the view (key) moves: the full map's
// and the minimap's.
struct BuiltLayer
{
	bgfx::TextureHandle tex = BGFX_INVALID_HANDLE;
	int w = 0, h = 0;
	std::array<float, 5> key{};
};
static BuiltLayer s_built[2];
static bool s_fullMap;
static float s_viewX, s_viewZ, s_viewSpan; // the full map's view: its centre (world x, z) and metres across
static std::vector<ImVec2> s_trail; // world x, z every 20 m
static PhotoScore s_photo;          // uiPhotoResult's, shown for a while from s_photoTime
static double s_photoTime = -1e9;
static std::string s_message;       // uiMessage's, shown for a few seconds from s_messageTime (ImGui's clock)
static double s_messageTime = -1e9;

void uiShutdown()
{
	uiMapShutdown();
	renderImguiShutdown();
	ImGui_ImplGlfw_Shutdown();
	ImPlot::DestroyContext();
	ImGui::DestroyContext();
}

bool uiWantsKeyboard()
{
	return ImGui::GetIO().WantCaptureKeyboard;
}

bool uiWantsMouse()
{
	return ImGui::GetIO().WantCaptureMouse || s_fullMap; // the full map takes the wheel and drags
}

static void record(float t, const FrameStats& stats)
{
	s_time[s_head] = t;
	for (int i = 0; i < kNumWheels; ++i) {
		const WheelTelemetry w = simWheelTelemetry(i);
		s_values[kLoad][i][s_head] = w.loadN;
		s_values[kSlip][i][s_head] = w.slipRatio;
		s_values[kAngle][i][s_head] = w.slipAngleDeg;
		s_values[kTorque][i][s_head] = w.groundTorqueNm;
		s_values[kTreadSpeed][i][s_head] = w.wheelSpeed * 3.6f;
	}
	const SimStatus st = simStatus();
	s_scalars[kSpeed][s_head] = st.speedKmh;
	s_scalars[kRpm][s_head] = st.rpm;
	s_scalars[kDrivelineRpm][s_head] = st.drivelineRpm;
	s_scalars[kClutch][s_head] = st.clutch;
	s_scalars[kGear][s_head] = float(st.gear);
	s_scalars[kFrameMs][s_head] = stats.frameMs;
	s_scalars[kPhysicsMs][s_head] = stats.physicsMs;
	s_scalars[kStick][s_head] = s_stick;
	s_scalars[kSteer][s_head] = s_steer;
	// The body's attitude: its forward axis (column 2) up out of level is pitch, its left axis (column 0) is roll.
	float body[16];
	simBodyTransform(body);
	constexpr float kDeg = 180.0f / 3.14159265f;
	s_scalars[kPitch][s_head] = std::asin(std::clamp(body[9], -1.0f, 1.0f)) * kDeg;
	s_scalars[kRoll][s_head] = std::asin(std::clamp(body[1], -1.0f, 1.0f)) * kDeg;
	s_head = (s_head + 1) % kHistory;
	s_count = std::min(s_count + 1, kHistory);
}

void uiRecordStep(double simTime, const DriverInput& input)
{
	Sample& s = s_samples[s_sampleHead];
	s.t = float(simTime);
	s.input = input;
	s.status = simStatus();
	simBodyTransform(s.body);
	for (int i = 0; i < kNumWheels; ++i)
		s.wheels[i] = simWheelTelemetry(i);
	s_sampleHead = (s_sampleHead + 1) % kRecordSteps;
	s_sampleCount = std::min(s_sampleCount + 1, kRecordSteps);
}

// ponytail: formats ~30k rows on the main thread, a visible hitch; fine for a debug key.
static void saveRecording()
{
	// vehicles/<id>/vehicle.json -> the repo's recordings/
	const std::filesystem::path dir = std::filesystem::path(s_paramsPath).parent_path().parent_path().parent_path() / "recordings";
	std::error_code ec;
	std::filesystem::create_directories(dir, ec);
	char name[64];
	const std::time_t now = std::time(nullptr);
	std::strftime(name, sizeof(name), "offroad-%Y%m%d-%H%M%S.csv", std::localtime(&now));
	const std::string path = (dir / name).string();
	FILE* f = std::fopen(path.c_str(), "w");
	if (!f) {
		s_recordMessage = "can't write " + path;
		return;
	}
	std::fprintf(f, "t,forward,steer,brake,handbrake,speed_kmh,rpm,driveline_rpm,gear,clutch,manual,low_range,"
		"centre_locked,artic_front_deg,artic_rear_deg,x,y,z,up_y");
	for (const char* w : kWheelNames)
		std::fprintf(f, ",%s_contact,%s_load,%s_slip,%s_angle,%s_torque,%s_travel,%s_wheel_speed,%s_ground_speed", w,
			w, w, w, w, w, w, w);
	std::fprintf(f, "\n");
	const int first = s_sampleCount == kRecordSteps ? s_sampleHead : 0;
	for (int k = 0; k < s_sampleCount; ++k) {
		const Sample& s = s_samples[(first + k) % kRecordSteps];
		const SimStatus& st = s.status;
		std::fprintf(f, "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f,%.1f,%d,%.3f,%d,%d,%d,%.2f,%.2f,%.3f,%.3f,%.3f,%.4f", s.t,
			s.input.forward, s.input.steer, s.input.brake, s.input.handBrake, st.speedKmh, st.rpm, st.drivelineRpm,
			st.gear, st.clutch, st.manual, st.lowRange, st.centreDiffLocked, st.articulationDeg[0],
			st.articulationDeg[1], s.body[12], s.body[13], s.body[14], s.body[5]);
		for (const WheelTelemetry& w : s.wheels)
			std::fprintf(f, ",%d,%.0f,%.4f,%.2f,%.1f,%.4f,%.3f,%.3f", w.contact, w.loadN, w.slipRatio, w.slipAngleDeg,
				w.groundTorqueNm, w.travel, w.wheelSpeed, w.groundSpeed);
		std::fprintf(f, "\n");
	}
	s_recordMessage = (std::fclose(f) == 0 ? "saved " : "error writing ") + path;
}

static bool beginPlot(const char* title, float t, float height = 120.0f, ImPlotFlags flags = 0)
{
	if (!ImPlot::BeginPlot(title, ImVec2(-1, height), flags))
		return false;
	ImPlot::SetupAxes(nullptr, nullptr, ImPlotAxisFlags_NoTickLabels, ImPlotAxisFlags_AutoFit);
	ImPlot::SetupAxisLimits(ImAxis_X1, t - 10.0f, t, ImGuiCond_Always);
	return true;
}

static ImPlotSpec ringSpec()
{
	// Once the ring is full, the oldest sample sits at s_head.
	ImPlotSpec spec;
	spec.Offset = s_count == kHistory ? s_head : 0;
	return spec;
}

static void plot(const char* title, int channel, float t)
{
	if (!beginPlot(title, t))
		return;
	for (int i = 0; i < kNumWheels; ++i)
		ImPlot::PlotLine(kWheelNames[i], s_time, s_values[channel][i], s_count, ringSpec());
	ImPlot::EndPlot();
}

static void drivetrainPlots(float t)
{
	// Engine and driveline rpm part ways = clutch slipping; a staircase in gear = the box hunting.
	if (beginPlot("Drivetrain (rpm, gear)", t, 140.0f)) {
		ImPlot::SetupAxis(ImAxis_Y2, nullptr, ImPlotAxisFlags_AuxDefault);
		ImPlot::SetupAxisLimits(ImAxis_Y2, -1.5, 6.5, ImGuiCond_Always);
		ImPlot::PlotLine("engine", s_time, s_scalars[kRpm], s_count, ringSpec());
		ImPlot::PlotLine("driveline", s_time, s_scalars[kDrivelineRpm], s_count, ringSpec());
		ImPlot::SetAxes(ImAxis_X1, ImAxis_Y2);
		ImPlot::PlotStairs("gear", s_time, s_scalars[kGear], s_count, ringSpec());
		ImPlot::EndPlot();
	}
	if (beginPlot("Clutch engagement", t, 70.0f, ImPlotFlags_NoLegend)) {
		ImPlot::SetupAxisLimits(ImAxis_Y1, -0.05, 1.05, ImGuiCond_Always);
		ImPlot::PlotLine("engaged", s_time, s_scalars[kClutch], s_count, ringSpec());
		ImPlot::EndPlot();
	}
	// A wheel above the ground line is spinning, below it is locking; one alone in the air = cross-axle.
	if (beginPlot("Tread vs ground speed (km/h)", t)) {
		for (int i = 0; i < kNumWheels; ++i)
			ImPlot::PlotLine(kWheelNames[i], s_time, s_values[kTreadSpeed][i], s_count, ringSpec());
		ImPlotSpec ground = ringSpec();
		ground.LineColor = ImVec4(1, 1, 1, 1);
		ground.LineWeight = 2.0f;
		ImPlot::PlotLine("ground", s_time, s_scalars[kSpeed], s_count, ground);
		ImPlot::EndPlot();
	}
}

// The panels' top, in ImGui's points: under main.cpp's debug text, bgfx's 16 backbuffer pixel rows down to the 7th.
static float belowHud()
{
	return 136.0f / std::max(ImGui::GetIO().DisplayFramebufferScale.y, 0.1f);
}

static void telemetryWindow(float t)
{
	ImGui::SetNextWindowPos(ImVec2(10, belowHud()), ImGuiCond_FirstUseEver);
	ImGui::SetNextWindowSize(ImVec2(420, ImGui::GetIO().DisplaySize.y - belowHud() - 10.0f), ImGuiCond_FirstUseEver);
	if (!ImGui::Begin("Telemetry")) {
		ImGui::End();
		return;
	}
	if (ImGui::BeginTable("wheels", 7, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingStretchSame)) {
		for (const char* h : {"", "load N", "slip", "angle deg", "torque Nm", "travel m", "ground"})
			ImGui::TableSetupColumn(h);
		ImGui::TableHeadersRow();
		for (int i = 0; i < kNumWheels; ++i) {
			const WheelTelemetry w = simWheelTelemetry(i);
			ImGui::TableNextRow();
			ImGui::TableNextColumn();
			ImGui::TextColored(w.contact ? ImVec4(1, 1, 1, 1) : ImVec4(1, 0.4f, 0.4f, 1), "%s", kWheelNames[i]);
			ImGui::TableNextColumn();
			ImGui::Text("%.0f", w.loadN);
			ImGui::TableNextColumn();
			ImGui::Text("%+.3f", w.slipRatio);
			ImGui::TableNextColumn();
			ImGui::Text("%+.1f", w.slipAngleDeg);
			ImGui::TableNextColumn();
			ImGui::Text("%+.0f", w.groundTorqueNm);
			ImGui::TableNextColumn();
			ImGui::Text("%+.3f", w.travel);
			ImGui::TableNextColumn();
			if (w.sinkage > 0.005f)
				ImGui::Text("%s %.0fcm", kSurfaces[w.surface].name, 100.0f * w.sinkage);
			else
				ImGui::Text("%s", kSurfaces[w.surface].name);
		}
		ImGui::EndTable();
	}
	ImGui::TextDisabled("%s", s_recordMessage.c_str());
	// The pad's raw stick against what reaches the wheels: a flat stretch round 0 in the stick line is the
	// pad's own dead zone; the command lags (hand-pace ramp), is curved and narrows with speed (main.cpp).
	if (ImGui::CollapsingHeader("Steering", ImGuiTreeNodeFlags_DefaultOpen) && beginPlot("Steering (stick, command; wheel deg)", t, 120.0f)) {
		ImPlot::SetupAxisLimits(ImAxis_Y1, -1.05, 1.05, ImGuiCond_Always);
		const double lock = simParams().maxSteer;
		ImPlot::SetupAxis(ImAxis_Y2, nullptr, ImPlotAxisFlags_AuxDefault);
		ImPlot::SetupAxisLimits(ImAxis_Y2, -1.05 * lock, 1.05 * lock, ImGuiCond_Always); // the command as the inner wheel's angle
		ImPlot::PlotLine("stick", s_time, s_scalars[kStick], s_count, ringSpec());
		ImPlot::PlotLine("command", s_time, s_scalars[kSteer], s_count, ringSpec());
		ImPlot::EndPlot();
	}
	// Nose up and leaning right are positive: squat and dive under the pedals, roll in a turn, the slope it stands on.
	if (ImGui::CollapsingHeader("Body", ImGuiTreeNodeFlags_DefaultOpen) && beginPlot("Body (pitch, roll deg)", t, 120.0f)) {
		ImPlot::PlotLine("pitch", s_time, s_scalars[kPitch], s_count, ringSpec());
		ImPlot::PlotLine("roll", s_time, s_scalars[kRoll], s_count, ringSpec());
		ImPlot::EndPlot();
	}
	if (ImGui::CollapsingHeader("Drivetrain", ImGuiTreeNodeFlags_DefaultOpen))
		drivetrainPlots(t);
	if (ImGui::CollapsingHeader("Tyres", ImGuiTreeNodeFlags_DefaultOpen)) {
		plot("Wheel load (N)", kLoad, t);
		plot("Slip ratio", kSlip, t);
		plot("Slip angle (deg)", kAngle, t);
		plot("Ground torque (Nm)", kTorque, t);
	}
	// Spikes in frame time are hitches; physics creeping towards frame time means 1 kHz is getting expensive.
	if (ImGui::CollapsingHeader("Performance") && beginPlot("Frame and physics (ms)", t)) {
		ImPlot::PlotLine("frame", s_time, s_scalars[kFrameMs], s_count, ringSpec());
		ImPlot::PlotLine("physics", s_time, s_scalars[kPhysicsMs], s_count, ringSpec());
		ImPlot::EndPlot();
	}
	ImGui::End();
}

// The torque curve with its power curve; drag the points (rpm stays between its neighbours).
static bool torqueCurveEditor()
{
	VehicleParams& p = s_draft;
	bool changed = false;
	if (!ImPlot::BeginPlot("Torque (Nm) and power (kW)", ImVec2(-1, 180)))
		return false;
	ImPlot::SetupAxes("rpm", nullptr);
	ImPlot::SetupAxesLimits(0, p.cutRpm + 200.0, 0, 1.6 * p.maxTorque);
	float rpm[VehicleParams::kMaxCurvePoints], torque[VehicleParams::kMaxCurvePoints], kw[VehicleParams::kMaxCurvePoints];
	for (int i = 0; i < p.curvePoints; ++i) {
		rpm[i] = p.torqueCurve[i][0];
		torque[i] = p.torqueCurve[i][1] * p.maxTorque;
		kw[i] = torque[i] * rpm[i] / 9549.3f;
	}
	ImPlot::PlotLine("torque", rpm, torque, p.curvePoints);
	ImPlot::PlotLine("power", rpm, kw, p.curvePoints);
	for (int i = 0; i < p.curvePoints; ++i) {
		double x = rpm[i], y = torque[i];
		if (ImPlot::DragPoint(i, &x, &y, ImVec4(1.0f, 0.6f, 0.2f, 1.0f))) {
			const float lower = i > 0 ? p.torqueCurve[i - 1][0] + 10.0f : 0.0f;
			const float upper = i + 1 < p.curvePoints ? p.torqueCurve[i + 1][0] - 10.0f : 9000.0f;
			p.torqueCurve[i][0] = std::clamp(float(x), lower, upper);
			p.torqueCurve[i][1] = std::clamp(float(y) / p.maxTorque, 0.0f, 1.5f);
			changed = true;
		}
	}
	ImPlot::EndPlot();
	return changed;
}

static void paramsWindow()
{
	ImGui::SetNextWindowPos(ImVec2(ImGui::GetIO().DisplaySize.x - 370, belowHud()), ImGuiCond_FirstUseEver);
	ImGui::SetNextWindowSize(ImVec2(360, std::min(640.0f, ImGui::GetIO().DisplaySize.y - belowHud() - 10.0f)), ImGuiCond_FirstUseEver);
	if (!ImGui::Begin("Params")) {
		ImGui::End();
		return;
	}
	// Switching rebuilds the truck where it stands, like Apply.
	const std::filesystem::path folder = std::filesystem::path(s_paramsPath).parent_path();
	if (ImGui::BeginCombo("vehicle", folder.filename().string().c_str())) {
		for (const std::string& id : s_vehicles)
			if (ImGui::Selectable(id.c_str(), id == folder.filename().string()))
				uiLoadVehicle((folder.parent_path() / id / "vehicle.json").string().c_str());
		ImGui::EndCombo();
	}
	ImGui::TextUnformatted(s_draft.name);
	// One header per group of the file; the sliders are labelled with the rest of their path.
	bool changed = false;
	std::string group;
	bool open = false;
	for (const ParamInfo& info : kParams) {
		const char* dot = std::strchr(info.path, '.');
		if (group != std::string(info.path, dot)) {
			group.assign(info.path, dot);
			open = ImGui::CollapsingHeader(group.c_str());
			if (open && group == "engine")
				changed |= torqueCurveEditor();
			if (open && group == "drivetrain") {
				// Transfer type and the axle diff locks fitted.
				int type = s_draft.fwd ? 2 : s_draft.partTime;
				changed |= ImGui::Combo("type", &type, "permanent\0partTime\0fwd\0");
				s_draft.partTime = type == 1;
				s_draft.fwd = type == 2;
				changed |= ImGui::Checkbox("front locker", &s_draft.frontLocker);
				ImGui::SameLine();
				changed |= ImGui::Checkbox("rear locker", &s_draft.rearLocker);
			}
			if (open && group == "aids")
				for (auto [label, aid] : {std::pair{"abs", &s_draft.absAid}, {"tractionControl", &s_draft.tcAid}}) {
					int k = *aid;
					changed |= ImGui::Combo(label, &k, "none\0off\0on\0");
					*aid = VehicleParams::Aid(k);
				}
			if (open && group == "gearbox")
				for (int i = 0; i < s_draft.gearCount; ++i) { // falling, as the file wants
					const float lower = i + 1 < s_draft.gearCount ? s_draft.gears[i + 1] + 0.01f : 0.3f;
					const float upper = i > 0 ? s_draft.gears[i - 1] - 0.01f : 8.0f;
					char label[16];
					std::snprintf(label, sizeof(label), "gear %d", i + 1);
					changed |= ImGui::SliderFloat(label, &s_draft.gears[i], lower, upper, "%.4g", ImGuiSliderFlags_AlwaysClamp);
				}
		}
		if (open)
			changed |= ImGui::SliderFloat(dot + 1, &paramRef(s_draft, info), info.min, info.max, "%.4g",
				ImGuiSliderFlags_AlwaysClamp);
	}
	static bool live = false;
	ImGui::Checkbox("apply while dragging", &live);
	if (ImGui::Button("Apply") || (live && changed)) // button first, so it's drawn every frame
		applyDraft();
	ImGui::SameLine();
	if (ImGui::Button("Save")) {
		applyDraft();
		s_paramsMessage = (simSaveParams(s_paramsPath.c_str()) ? "saved " : "can't write ") + s_paramsPath;
		s_paramsTime = paramsFileTime(); // our own write isn't an outside edit
	}
	ImGui::SameLine();
	if (ImGui::Button("Reload"))
		loadParams("reloaded");
	if (!(s_draft == simParams()))
		ImGui::TextDisabled("unapplied changes");
	ImGui::TextWrapped("%s", s_paramsMessage.c_str());
	ImGui::End();
}

// Round gauge: 270 degree sweep from bottom left, clockwise. Labels every major tick, divided by labelDiv.
static void gauge(ImDrawList* dl, ImVec2 c, float r, float value, float maxValue, float major, int minors,
	float redFrom, float labelDiv, const char* title, const char* readout)
{
	constexpr float kStart = 0.75f * 3.14159265f, kSweep = 1.5f * 3.14159265f;
	auto angle = [&](float v) { return kStart + kSweep * std::clamp(v / maxValue, 0.0f, 1.0f); };
	auto at = [&](float a, float radius) { return ImVec2(c.x + std::cos(a) * radius, c.y + std::sin(a) * radius); };
	dl->AddCircleFilled(c, r, IM_COL32(18, 20, 24, 255), 48);
	dl->AddCircle(c, r, IM_COL32(90, 95, 105, 255), 48, 2.0f);
	if (redFrom < maxValue) {
		dl->PathArcTo(c, r * 0.88f, angle(redFrom), angle(maxValue), 16);
		dl->PathStroke(IM_COL32(200, 40, 30, 255), 0, r * 0.08f);
	}
	const float step = major / float(minors);
	for (int k = 0; k * step <= maxValue + 0.01f; ++k) {
		const bool isMajor = k % minors == 0;
		const float a = angle(k * step);
		dl->AddLine(at(a, r * (isMajor ? 0.78f : 0.85f)), at(a, r * 0.94f), IM_COL32(230, 230, 230, 255),
			isMajor ? 2.0f : 1.0f);
		if (isMajor) {
			char text[8];
			std::snprintf(text, sizeof(text), "%.0f", k * step / labelDiv);
			const ImVec2 size = ImGui::CalcTextSize(text);
			const ImVec2 p = at(a, r * 0.62f);
			dl->AddText(ImVec2(p.x - size.x * 0.5f, p.y - size.y * 0.5f), IM_COL32(230, 230, 230, 255), text);
		}
	}
	ImVec2 size = ImGui::CalcTextSize(title);
	dl->AddText(ImVec2(c.x - size.x * 0.5f, c.y - r * 0.38f), IM_COL32(150, 155, 165, 255), title);
	size = ImGui::CalcTextSize(readout);
	dl->AddText(ImVec2(c.x - size.x * 0.5f, c.y + r * 0.42f), IM_COL32(255, 255, 255, 255), readout);
	// At rest the needle lies on a stop pin just below 0, clear of its label, and lifts off it by 3 % of the dial.
	const float a = angle(value) - 0.2f * std::max(1.0f - value / (0.03f * maxValue), 0.0f);
	dl->AddLine(at(a + 3.14159265f, r * 0.12f), at(a, r * 0.86f), IM_COL32(255, 120, 30, 255), 3.0f);
	dl->AddCircleFilled(c, r * 0.07f, IM_COL32(60, 60, 64, 255));
}

// Tell-tale lamp: dark when off, lit in its colour when on.
static void lamp(ImDrawList* dl, ImVec2 p, ImVec2 size, const char* text, bool on, ImU32 colour)
{
	dl->AddRectFilled(p, ImVec2(p.x + size.x, p.y + size.y), on ? colour : IM_COL32(38, 40, 46, 255), 4.0f);
	const ImVec2 t = ImGui::CalcTextSize(text);
	dl->AddText(ImVec2(p.x + (size.x - t.x) * 0.5f, p.y + (size.y - t.y) * 0.5f),
		on ? IM_COL32(15, 15, 15, 255) : IM_COL32(85, 88, 96, 255), text);
}

static void lapTime(char* out, size_t size, float seconds)
{
	if (seconds <= 0.0f)
		std::snprintf(out, size, "--:--.-");
	else {
		// Round once, then split, so 59.97 s reads 1:00.0 rather than 0:60.0.
		const int tenths = int(std::lround(seconds * 10.0f));
		std::snprintf(out, size, "%d:%02d.%d", tenths / 600, tenths / 10 % 60, tenths % 10);
	}
}

// The Puma's instrument cluster, roughly: tacho and speedo with the warning lamps between them.
static void dashboard(float t, bool autopilot, int headlights)
{
	const SimStatus st = simStatus();
	const ImVec2 display = ImGui::GetIO().DisplaySize;
	const ImVec2 size(600.0f, 200.0f);
	const ImVec2 origin((display.x - size.x) * 0.5f, display.y - size.y - 10.0f);
	ImDrawList* dl = ImGui::GetForegroundDrawList();
	dl->AddRectFilled(origin, ImVec2(origin.x + size.x, origin.y + size.y), IM_COL32(10, 11, 14, 225), 22.0f);

	// Lap strip above the cluster, where there is a lap course (the testground); elsewhere the
	// autopilot's tag while it drives (the road autopilot's with the km to go, the elk test's driver).
	if (const bool course = !coursePath().empty(); course || autopilot) {
		const LapInfo laps = courseLaps();
		char current[16], last[16], best[16], strip[128];
		lapTime(current, sizeof(current), laps.current);
		lapTime(last, sizeof(last), laps.last);
		lapTime(best, sizeof(best), laps.best);
		if (course)
			std::snprintf(strip, sizeof(strip), "LAP %d   %s     last %s     best %s%s", laps.completed + 1, current, last,
				best, autopilot ? "     AUTOPILOT" : "");
		else if (!roadAutopilot().path.empty())
			std::snprintf(strip, sizeof(strip), "AUTOPILOT     %.1f km to go", roadDriverRemaining(roadAutopilot()) / 1000.0f);
		else
			std::snprintf(strip, sizeof(strip), "AUTOPILOT");
		const ImVec2 textSize = ImGui::CalcTextSize(strip);
		const ImVec2 p0(origin.x + (size.x - textSize.x) * 0.5f - 14.0f, origin.y - textSize.y - 18.0f);
		dl->AddRectFilled(p0, ImVec2(p0.x + textSize.x + 28.0f, origin.y - 6.0f), IM_COL32(10, 11, 14, 225), 10.0f);
		dl->AddText(ImVec2(p0.x + 14.0f, p0.y + 6.0f), autopilot ? IM_COL32(120, 200, 255, 255) : IM_COL32(230, 230, 230, 255),
			strip);
	}

	const float r = 88.0f;
	char text[32];
	std::snprintf(text, sizeof(text), "%4.0f rpm", st.rpm);
	// Red from the fuel cut, the dial to the next 1000 at least 500 past it (Defender 4400 -> 5000).
	const float cut = simParams().cutRpm;
	gauge(dl, ImVec2(origin.x + 100.0f, origin.y + 100.0f), r, st.rpm, std::ceil((cut + 500.0f) / 1000.0f) * 1000.0f,
		1000.0f, 4, cut, 1000.0f, "x1000 r/min", text);
	// Odometer: km to the tenth on a dark strip in the tacho's open bottom, as the fuel bar sits in the speedo's.
	{
		std::snprintf(text, sizeof(text), "%07.1f", std::min(st.odometer / 1000.0, 99999.9));
		const ImVec2 size = ImGui::CalcTextSize(text), at(origin.x + 100.0f - 0.5f * size.x, origin.y + 100.0f + 0.62f * r);
		dl->AddRectFilled(ImVec2(at.x - 4.0f, at.y - 1.0f), ImVec2(at.x + size.x + 4.0f, at.y + size.y + 1.0f), IM_COL32(38, 40, 46, 255), 2.0f);
		dl->AddText(at, IM_COL32(230, 230, 230, 255), text);
	}
	std::snprintf(text, sizeof(text), "%.0f km/h", std::abs(st.speedKmh)); // no padding: centred, it ran into the 160
	const ImVec2 speedo(origin.x + size.x - 100.0f, origin.y + 100.0f);
	// Full scale from the vehicle (dashboard.speedoMaxKmh), rounded up to a labelled 20.
	gauge(dl, speedo, r, std::abs(st.speedKmh), std::ceil(simParams().speedoMaxKmh / 20.0f) * 20.0f, 20.0f, 2, 1e9f, 1.0f,
		"km/h", text);
	// Fuel: a small E-1/2-F bar in the speedo's open bottom, its lamp under it from 10 %. Narrow and low
	// enough that the E clears the needle at rest (it runs down-left to 0.86 r).
	{
		const float level = st.fuel / simParams().fuelTank, w = 0.22f * r, y = speedo.y + 0.66f * r;
		const bool low = level < 0.1f;
		const ImU32 grey = IM_COL32(150, 155, 165, 255);
		dl->AddRectFilled(ImVec2(speedo.x - w, y), ImVec2(speedo.x + w, y + 5.0f), IM_COL32(38, 40, 46, 255));
		dl->AddRectFilled(ImVec2(speedo.x - w, y), ImVec2(speedo.x - w + 2.0f * w * level, y + 5.0f),
			low ? IM_COL32(245, 165, 20, 255) : IM_COL32(230, 230, 230, 255));
		dl->AddLine(ImVec2(speedo.x, y - 2.0f), ImVec2(speedo.x, y + 7.0f), grey);
		const float th = ImGui::GetFontSize();
		dl->AddText(ImVec2(speedo.x - w - ImGui::CalcTextSize("E").x - 4.0f, y + 2.5f - 0.5f * th), grey, "E");
		dl->AddText(ImVec2(speedo.x + w + 4.0f, y + 2.5f - 0.5f * th), grey, "F");
		lamp(dl, ImVec2(speedo.x - 0.36f * r, y + 10.0f), ImVec2(0.72f * r, th + 2.0f), "LOW FUEL", low,
			IM_COL32(245, 165, 20, 255));
	}

	// Centre column: gear, then the lamps.
	const float cx = origin.x + size.x * 0.5f;
	std::snprintf(text, sizeof(text), "%s", st.gear < 0 ? "R" : st.gear == 0 ? "N" : "");
	if (st.gear > 0)
		std::snprintf(text, sizeof(text), "%d", st.gear);
	const float big = ImGui::GetFontSize() * 2.6f;
	const ImVec2 gearSize = ImGui::CalcTextSize(text);
	dl->AddText(ImGui::GetFont(), big, ImVec2(cx - gearSize.x * 1.3f, origin.y + 14.0f), IM_COL32(255, 255, 255, 255), text);
	const char* mode = st.manual ? "MANUAL" : "AUTO";
	const ImVec2 modeSize = ImGui::CalcTextSize(mode);
	dl->AddText(ImVec2(cx - modeSize.x * 0.5f, origin.y + 14.0f + big), IM_COL32(150, 155, 165, 255), mode);
	// The pressure the compressor set, amber once aired down; flashing TYRE LEAK while one loses air or is ruined.
	bool leaking = false;
	for (int i = 0; i < kNumWheels; ++i)
		leaking |= simWheelTelemetry(i).leak > 0.0f || simWheelTelemetry(i).ruined;
	char tyres[24];
	std::snprintf(tyres, sizeof(tyres), leaking ? "TYRE LEAK" : "TYRES %.1f bar", st.tyrePressure);
	const ImVec2 tyreSize = ImGui::CalcTextSize(tyres);
	const ImU32 tyreColour = leaking ? (std::fmod(t, 0.5f) < 0.25f ? IM_COL32(225, 45, 35, 255) : IM_COL32(85, 88, 96, 255))
		: st.tyrePressure < simParams().nominalPressure - 0.1f ? IM_COL32(245, 165, 20, 255) : IM_COL32(150, 155, 165, 255);
	dl->AddText(ImVec2(cx - tyreSize.x * 0.5f, origin.y + 18.0f + big + modeSize.y), tyreColour, tyres);
	// Water in the air intake, or a dry tank: it stalled and won't start until it's out, or fuelled (R). Else
	// stalled by the load, or switched off: say how to start it.
	if (const char* dead = st.flooded ? "ENGINE FLOODED" : st.fuel <= 0.0f ? "OUT OF FUEL" : st.stalled ? "STALLED - I TO START" : !st.engineOn ? "ENGINE OFF - I TO START" : nullptr) {
		const ImVec2 deadSize = ImGui::CalcTextSize(dead);
		dl->AddText(ImVec2(cx - deadSize.x * 0.5f, origin.y + 20.0f + big + modeSize.y + tyreSize.y), IM_COL32(225, 45, 35, 255),
			dead);
	}

	const bool flash = std::fmod(t, 0.5f) < 0.25f; // the real ETC lamp flashes while it works
	const ImVec2 lampSize(84.0f, 22.0f);
	const float lx = cx - lampSize.x - 4.0f, rx = cx + 4.0f;
	float y = origin.y + 92.0f;
	const ImU32 red = IM_COL32(225, 45, 35, 255), amber = IM_COL32(245, 165, 20, 255), green = IM_COL32(60, 200, 80, 255);
	lamp(dl, ImVec2(lx, y), lampSize, "BRAKE", st.handBrake > 0.0f, red);
	const VehicleParams& p = simParams();
	if (st.partTime) // the transfer lever's position
		lamp(dl, ImVec2(rx, y), lampSize, st.lowRange ? "4L" : st.centreDiffLocked ? "4H" : "2H", st.centreDiffLocked, green);
	else if (!p.fwd) // a front driver has no transfer box: no lamps for it
		lamp(dl, ImVec2(rx, y), lampSize, "DIFF LOCK", st.centreDiffLocked, amber);
	y += lampSize.y + 6.0f;
	if (p.tcAid != VehicleParams::kAidNone)
		lamp(dl, ImVec2(lx, y), lampSize, st.tractionControl ? "TC" : "TC OFF",
			!st.tractionControl || (st.tcActive && flash), amber);
	if (p.absAid != VehicleParams::kAidNone)
		lamp(dl, ImVec2(rx, y), lampSize, "ABS", !st.abs, amber);
	y += lampSize.y + 6.0f;
	if (st.partTime && (p.frontLocker || p.rearLocker)) // 4L shows low range, so this slot shows the axle diff locks
		lamp(dl, ImVec2(lx, y), lampSize, st.frontLocked ? "F+R LOCK" : st.rearLocked ? "REAR LOCK" : "DIFF LOCK",
			st.rearLocked || st.frontLocked, amber);
	else if (!p.fwd)
		lamp(dl, ImVec2(lx, y), lampSize, "LOW", st.lowRange, green);
	if (p.absAid != VehicleParams::kAidNone)
		lamp(dl, ImVec2(rx, y), lampSize, "ABS ACTIVE", st.absActive, amber);
	y += lampSize.y + 6.0f;
	lamp(dl, ImVec2(lx, y), lampSize, "LIGHTS", headlights > 0, green);
	lamp(dl, ImVec2(rx, y), lampSize, "MAIN BEAM", headlights == 2, IM_COL32(40, 110, 255, 255));
}

// Inclinometer, bottom left apart from the dash: roll (the truck from behind) and pitch (from the side), each a
// silhouette tilting against a fixed level scale. Amber from 30 deg, red from 40: the 110 tips at ~45.
// shortcut: always fitted; gate it on the upgrade once there's a shop.
static void inclinometer()
{
	float m[16];
	simBodyTransform(m); // column-major: m[0..2] left, m[4..6] up, m[8..10] forward
	const float rollDeg = std::atan2(m[1], m[5]) * 57.2958f; // + left side up
	const float pitchDeg = std::asin(std::clamp(m[9], -1.0f, 1.0f)) * 57.2958f; // + nose up
	const ImVec2 display = ImGui::GetIO().DisplaySize;
	const float r = 44.0f, th = ImGui::GetFontSize();
	const ImVec2 size(4.0f * r + 36.0f, 2.0f * r + th + 26.0f);
	const ImVec2 origin(10.0f, display.y - size.y - 10.0f);
	ImDrawList* dl = ImGui::GetForegroundDrawList();
	dl->AddRectFilled(origin, ImVec2(origin.x + size.x, origin.y + size.y), IM_COL32(10, 11, 14, 225), 16.0f);
	// Body and wheels as boxes in the dial's units (r = 1), x right, y up; rear: track wide, side: wheelbase long.
	struct Box { float x0, y0, x1, y1; };
	const Box rear[] = {{-0.55f, -0.05f, 0.55f, 0.55f}, {-0.62f, -0.35f, -0.36f, 0.0f}, {0.36f, -0.35f, 0.62f, 0.0f}};
	const Box side[] = {{-0.7f, -0.05f, 0.7f, 0.3f}, {-0.7f, 0.3f, 0.35f, 0.58f}, {-0.6f, -0.35f, -0.32f, -0.07f},
		{0.32f, -0.35f, 0.6f, -0.07f}};
	auto dial = [&](ImVec2 c, float deg, const Box* boxes, int count, const char* title) {
		const float a = std::abs(deg);
		const ImU32 colour = a >= 40.0f ? IM_COL32(225, 45, 35, 255) : a >= 30.0f ? IM_COL32(245, 165, 20, 255) : IM_COL32(230, 230, 230, 255);
		dl->AddCircleFilled(c, r, IM_COL32(18, 20, 24, 255), 40);
		dl->AddCircle(c, r, IM_COL32(90, 95, 105, 255), 40, 2.0f);
		// The level scale: ticks every 15 deg over the top, and the ground line.
		for (int k = -3; k <= 3; ++k) {
			const float t = (90.0f + 15.0f * k) / 57.2958f;
			const float inner = k == 0 ? 0.74f : 0.82f;
			dl->AddLine(ImVec2(c.x + std::cos(t) * r * inner, c.y - std::sin(t) * r * inner),
				ImVec2(c.x + std::cos(t) * r * 0.94f, c.y - std::sin(t) * r * 0.94f),
				std::abs(k) == 3 ? IM_COL32(225, 45, 35, 255) : IM_COL32(150, 155, 165, 255), k == 0 ? 2.0f : 1.0f);
		}
		dl->AddLine(ImVec2(c.x - 0.9f * r, c.y + 0.35f * r), ImVec2(c.x + 0.9f * r, c.y + 0.35f * r), IM_COL32(70, 74, 82, 255), 1.0f);
		// The truck, turned about the dial's centre by the angle (+ = anticlockwise on screen).
		const float s = std::sin(deg / 57.2958f), co = std::cos(deg / 57.2958f);
		auto at = [&](float x, float y) { return ImVec2(c.x + 0.62f * r * (x * co - y * s), c.y - 0.62f * r * (x * s + y * co)); };
		for (int i = 0; i < count; ++i) {
			const Box& b = boxes[i];
			dl->AddQuadFilled(at(b.x0, b.y0), at(b.x1, b.y0), at(b.x1, b.y1), at(b.x0, b.y1), colour);
		}
		char text[16];
		std::snprintf(text, sizeof(text), "%s %.0f deg", title, a);
		const ImVec2 ts = ImGui::CalcTextSize(text);
		dl->AddText(ImVec2(c.x - 0.5f * ts.x, c.y + r + 6.0f), colour, text);
	};
	// From behind, the left side is on the left, so left side up turns it clockwise; the side view faces right,
	// nose up anticlockwise.
	dial(ImVec2(origin.x + 12.0f + r, origin.y + 10.0f + r), -rollDeg, rear, 3, "ROLL");
	dial(ImVec2(origin.x + size.x - 12.0f - r, origin.y + 10.0f + r), pitchDeg, side, 4, "PITCH");
}

// The tyres from above, right of the inclinometer: each one's pressure (amber aired down, red flat, flashing while it
// leaks) and its tread, the wheel filled to how much is left (amber near the legal limit, red past it).
static void tyrePanel(float t)
{
	const ImVec2 display = ImGui::GetIO().DisplaySize;
	const float th = ImGui::GetFontSize(), height = 88.0f + th + 26.0f; // the inclinometer's
	const ImVec2 size(150.0f, height), origin(10.0f + 212.0f + 10.0f, display.y - height - 10.0f);
	ImDrawList* dl = ImGui::GetForegroundDrawList();
	dl->AddRectFilled(origin, ImVec2(origin.x + size.x, origin.y + size.y), IM_COL32(10, 11, 14, 225), 16.0f);
	const ImVec2 c(origin.x + 0.5f * size.x, origin.y + 0.5f * size.y);
	dl->AddRectFilled(ImVec2(c.x - 14.0f, c.y - 38.0f), ImVec2(c.x + 14.0f, c.y + 38.0f), IM_COL32(60, 64, 72, 255), 5.0f);
	const ImU32 grey = IM_COL32(150, 155, 165, 255), amber = IM_COL32(245, 165, 20, 255), red = IM_COL32(225, 45, 35, 255);
	const bool flash = std::fmod(t, 0.5f) < 0.25f;
	for (int i = 0; i < kNumWheels; ++i) { // FL FR RL RR: front up, the truck's left on the left
		const WheelTelemetry w = simWheelTelemetry(i);
		const bool left = i % 2 == 0;
		const ImVec2 w0(c.x + (left ? -24.0f : 14.0f), c.y + (i < 2 ? -36.0f : 12.0f)), w1(w0.x + 10.0f, w0.y + 24.0f);
		dl->AddRectFilled(w0, w1, IM_COL32(25, 27, 31, 255), 2.0f);
		const float tread = std::clamp(w.tread / 12.0f, 0.0f, 1.0f);
		dl->AddRectFilled(ImVec2(w0.x, w1.y - 24.0f * tread), w1, w.tread < 1.6f ? red : w.tread < 4.0f ? amber : IM_COL32(60, 200, 80, 255), 2.0f);
		const bool flat = w.ruined || w.pressure < 0.4f;
		const ImU32 colour = flat || (w.leak > 0.0f && flash) ? red : w.pressure < simParams().nominalPressure - 0.1f ? amber : grey;
		char bar[16], mm[16];
		std::snprintf(bar, sizeof(bar), w.ruined ? "FLAT" : "%.1f", w.pressure);
		std::snprintf(mm, sizeof(mm), "%.0f mm", w.tread);
		const float bx = left ? w0.x - 6.0f - ImGui::CalcTextSize(bar).x : w1.x + 6.0f;
		const float mx = left ? w0.x - 6.0f - ImGui::CalcTextSize(mm).x : w1.x + 6.0f;
		dl->AddText(ImVec2(bx, w0.y - 1.0f), colour, bar);
		dl->AddText(ImVec2(mx, w0.y + th), grey, mm);
	}
}

// Pause menu: a main page plus graphics, controls and sound pages.
static int s_page; // 0 main, 1 graphics, 2 controls, 3 sound
static bool s_choosing; // the title's Play pressed: the map and vehicle picker
static int s_renderWidth = 1920, s_renderHeight = 1080;

void uiSetRenderSize(int width, int height)
{
	s_renderWidth = width;
	s_renderHeight = height;
}

static void newFrame()
{
	ImGui_ImplGlfw_NewFrame();
	// The backbuffer is the window's size in points, capped (main.cpp, graphics setting), not Retina
	// pixels: scale ImGui's point coordinates onto it.
	ImGuiIO& io = ImGui::GetIO();
	if (io.DisplaySize.x > 0.0f && io.DisplaySize.y > 0.0f)
		io.DisplayFramebufferScale = ImVec2(float(s_renderWidth) / io.DisplaySize.x, float(s_renderHeight) / io.DisplaySize.y);
	ImGui::NewFrame();
}

static bool menuButton(const char* label)
{
	return ImGui::Button(label, ImVec2(-FLT_MIN, 0.0f));
}

static UiAction pauseMenu()
{
	const ImGuiIO& io = ImGui::GetIO();
	ImGui::GetBackgroundDrawList()->AddRectFilled(ImVec2(0, 0), io.DisplaySize, IM_COL32(0, 0, 0, 110));
	ImGui::SetNextWindowPos(ImVec2(0.5f * io.DisplaySize.x, 0.45f * io.DisplaySize.y), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
	ImGui::SetNextWindowSize(ImVec2(s_page == 0 ? 300.0f : s_page == 1 ? 900.0f : 460.0f, 0.0f));
	ImGui::Begin("##pause", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
	ImGui::SetWindowFontScale(1.3f);
	UiAction action = UiAction::None;
	if (s_page == 0) {
		ImGui::TextUnformatted("PAUSED");
		ImGui::Separator();
		if (menuButton("Resume"))
			action = UiAction::Resume;
		if (menuButton("Restart at the start"))
			action = UiAction::Restart;
		if (menuButton("Graphics"))
			s_page = 1;
		if (menuButton("Sound"))
			s_page = 3;
		if (menuButton("Controls"))
			s_page = 2;
		ImGui::Separator();
		if (menuButton("Main menu")) {
			action = UiAction::Title;
			s_choosing = false; // the title opens on its first page, as at startup
		}
		if (menuButton("Quit"))
			action = UiAction::Quit;
	} else if (s_page == 1) {
		static const char* const kLevels[] = {"Low", "Medium", "High", "Ultra"};
		static const char* const kResolutions[kResolutionLevels] = {"1280 x 720", "1600 x 900", "1920 x 1080", "2560 x 1440", "3840 x 2160 (4K)"};
		static const char* const kAa[] = {"Off", "MSAA 2x", "MSAA 4x", "MSAA 8x", "TAA"};
		static const char* const kDistances[] = {"Near", "Normal", "Far"};
		GraphicsSettings& s = settings();
		ImGui::TextUnformatted("GRAPHICS");
		ImGui::SameLine(ImGui::GetContentRegionAvail().x - 90.0f);
		ImGui::Text("%3.0f fps", io.Framerate);
		ImGui::Separator();
		ImGui::TextUnformatted("Preset");
		for (int level = 0; level < 4; ++level) {
			ImGui::SameLine();
			if (ImGui::Button(kLevels[level]))
				settingsPreset(level);
		}
		ImGui::Separator();
		// Two columns: display and detail on the left, effects and HUD on the right.
		ImGui::BeginTable("##graphics", 2);
		ImGui::TableNextColumn();
		ImGui::Checkbox("Full screen (F11)", &s.fullscreen);
		ImGui::Checkbox("VSync", &s.vsync);
		ImGui::PushItemWidth(200.0f);
		static const char* const kCaps[] = {"30 fps", "60 fps", "Off"};
		ImGui::Combo("Frame rate cap", &s.frameCap, kCaps, 3);
		ImGui::Combo("Resolution", &s.resolution, kResolutions, kResolutionLevels);
		ImGui::Combo("Anti-aliasing", &s.antiAliasing, kAa, 5);
		ImGui::Combo("Terrain detail", &s.terrainDetail, kLevels, 4);
		ImGui::Combo("Foliage detail", &s.foliageDetail, kLevels, 4);
		ImGui::Combo("View distance", &s.viewDistance, kDistances, 3);
		static const char* const kTextures[] = {"Normal", "High"};
		ImGui::Combo("Textures", &s.textures, kTextures, 2);
		static const char* const kClouds[] = {"Off", "Flat", "Volumetric"};
		ImGui::Combo("Clouds", &s.clouds, kClouds, 3);
		static const char* const kReflections[] = {"Sky", "World", "World, faster"};
		ImGui::Combo("Reflections", &s.reflections, kReflections, 3);
		ImGui::PopItemWidth();
		ImGui::TableNextColumn();
		ImGui::Checkbox("Shadows", &s.shadows);
		ImGui::Checkbox("Bloom", &s.bloom);
		// It needs the scene's depth, which the MSAA modes can't give it.
		ImGui::BeginDisabled(s.antiAliasing > 0 && s.antiAliasing < 4);
		ImGui::Checkbox("Ambient occlusion (TAA or AA off)", &s.ambientOcclusion);
		ImGui::Checkbox("Motion blur (TAA or AA off)", &s.motionBlur);
		ImGui::Checkbox("Depth of field (TAA or AA off)", &s.depthOfField);
		ImGui::EndDisabled();
		ImGui::Checkbox("Lens flare", &s.lensFlare);
		ImGui::Checkbox("Anisotropic filtering", &s.anisotropy);
		static const char* const kMinimap[] = {"Off", "2.4 km", "8 km", "25 km", "Whole map"};
		ImGui::PushItemWidth(200.0f);
		ImGui::Combo("Minimap", &s.minimap, kMinimap, 5);
		ImGui::PopItemWidth();
		// Real time follows the clock at the map (its sun, moon and night); a fixed hour holds that hour today.
		static const char* const kHours[] = {"Real time", "00:00", "01:00", "02:00", "03:00", "04:00", "05:00", "06:00", "07:00",
			"08:00", "09:00", "10:00", "11:00", "12:00", "13:00", "14:00", "15:00", "16:00", "17:00", "18:00", "19:00", "20:00",
			"21:00", "22:00", "23:00"};
		ImGui::PushItemWidth(200.0f);
		ImGui::Combo("Time of day", &s.timeOfDay, kHours, 25);
		ImGui::PopItemWidth();
		ImGui::EndTable();
		ImGui::Checkbox("Debug view (status, keys, stats, animals on the map)", &s.showStats);
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
		ImGui::TextWrapped("Changes apply now and are saved when you leave the menu.");
		ImGui::PopStyleColor();
		ImGui::Separator();
		if (menuButton("Back"))
			s_page = 0;
	} else if (s_page == 3) {
		ImGui::TextUnformatted("SOUND");
		ImGui::Separator();
		GraphicsSettings& s = settings();
		ImGui::Checkbox("Sound on", &s.sound);
		ImGui::BeginDisabled(!s.sound);
		ImGui::SliderInt("Master", &s.masterVolume, 0, 100, "%d%%", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SliderInt("Music", &s.musicVolume, 0, 100, "%d%%", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SliderInt("Sound effects", &s.effectsVolume, 0, 100, "%d%%", ImGuiSliderFlags_AlwaysClamp);
		ImGui::EndDisabled();
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
		ImGui::TextWrapped("Sound effects: the engine, tyres, wind and water. N toggles all sound while driving.");
		ImGui::PopStyleColor();
		ImGui::Separator();
		if (menuButton("Back"))
			s_page = 0;
	} else {
		static const char* const kControls[][2] = {
			{"W / S", "throttle / brake, reverse when stopped"}, {"A / D", "steer"}, {"Space", "handbrake on / off"}, {"I", "engine on / off"},
			{"L", "low range (part-time 4WD: stop first)"}, {"C", "centre diff lock; 2H / 4H on a part-time 4WD"},
			{"X / Z", "rear / front diff lock, where fitted: in low range, rear first"}, {"M", "manual / auto box"}, {"Q / E", "shift down / up"},
			{"B / T", "ABS / traction control"}, {"[ / ]", "tyre pressure down / up"}, {"R", "restart"},
			{"Shift-R", "right the truck where it is"}, {"P", "autopilot: the test ground's course, or the road route (map: right-click)"}, {"N", "sound on / off"}, {"H", "headlights: low beam, high beam, off"}, {"Tab", "map (pad: d-pad left)"},
			{"+ / -", "map zoom, minimap range (pad: triggers, d-pad right)"}, {"Map: drag, wheel", "pan, zoom (pad: right stick); F (R3) centres on the truck"},
			{"Drag / scroll", "orbit / zoom the camera, V resets it"}, {"F", "get out / back in (pad: R3); the handbrake stays as it was"},
			{"On foot", "mouse looks, W A S D walk, Shift runs, Ctrl crouches, Space jumps (pad: sticks, L3 runs, B crouches, A jumps)"},
			{"F1", "telemetry and params panels"},
			{"F2", "save the last 30 s to CSV"}, {"F3", "physics view"}, {"F11", "full screen"}, {"Esc", "pause"},
		};
		ImGui::TextUnformatted("CONTROLS");
		ImGui::Separator();
		if (ImGui::BeginTable("##controls", 2)) {
			for (const auto& row : kControls) {
				ImGui::TableNextRow();
				ImGui::TableNextColumn();
				ImGui::TextUnformatted(row[0]);
				ImGui::TableNextColumn();
				ImGui::TextUnformatted(row[1]);
			}
			ImGui::EndTable();
		}
		ImGui::Separator();
		if (menuButton("Back"))
			s_page = 0;
	}
	ImGui::End();
	return action;
}

struct Label
{
	float pos[3];
	std::string text;
	bool big;
};
static std::vector<Label> s_labels;
static std::string s_panel, s_warning;

void uiLabel(const float pos[3], const char* text, bool big)
{
	s_labels.push_back({{pos[0], pos[1], pos[2]}, text, big});
}

void uiPanel(const char* text, const char* warning)
{
	s_panel = text;
	s_warning = warning;
}

// Labels projected onto the screen, faded out with distance; the panel top centre, the warning under it.
static void provingOverlay()
{
	ImDrawList* dl = ImGui::GetForegroundDrawList();
	const ImVec2 display = ImGui::GetIO().DisplaySize;
	ImFont* font = ImGui::GetFont();
	float vp[16];
	renderViewProj(vp);
	for (const Label& l : s_labels) {
		const float* p = l.pos;
		const float cx = vp[0] * p[0] + vp[4] * p[1] + vp[8] * p[2] + vp[12];
		const float cy = vp[1] * p[0] + vp[5] * p[1] + vp[9] * p[2] + vp[13];
		const float cw = vp[3] * p[0] + vp[7] * p[1] + vp[11] * p[2] + vp[15]; // distance in front of the eye
		if (cw < 2.0f || cw > 120.0f)
			continue;
		const int alpha = int(255.0f * std::clamp((120.0f - cw) / 40.0f, 0.0f, 1.0f));
		float size = ImGui::GetFontSize() * (l.big ? 1.7f : 1.15f) * std::clamp(30.0f / cw, 0.7f, 1.4f);
		ImVec2 extent = font->CalcTextSizeA(size, FLT_MAX, 0.0f, l.text.c_str());
		if (l.big) { // fit the 2.6 m board, less a margin: metres x focal length / distance
			const float board = 2.4f * 0.5f * display.y * 1.732f / cw; // 60 deg fov
			if (extent.x > board) {
				size *= board / extent.x;
				extent = font->CalcTextSizeA(size, FLT_MAX, 0.0f, l.text.c_str());
			}
			if (size < 6.0f)
				continue;
		}
		const ImVec2 at((cx / cw * 0.5f + 0.5f) * display.x - 0.5f * extent.x, (0.5f - cy / cw * 0.5f) * display.y - 0.5f * extent.y);
		if (l.big) // on the yellow sign board
			dl->AddText(font, size, at, IM_COL32(20, 20, 20, alpha), l.text.c_str());
		else {
			dl->AddRectFilled(ImVec2(at.x - 5.0f, at.y - 2.0f), ImVec2(at.x + extent.x + 5.0f, at.y + extent.y + 2.0f),
				IM_COL32(10, 11, 14, alpha * 3 / 4), 4.0f);
			dl->AddText(font, size, at, IM_COL32(255, 220, 40, alpha), l.text.c_str());
		}
	}
	s_labels.clear();
	float y = 100.0f; // under the HUD text lines
	if (!s_panel.empty()) {
		const float size = ImGui::GetFontSize() * 1.1f;
		const ImVec2 extent = font->CalcTextSizeA(size, FLT_MAX, 0.0f, s_panel.c_str());
		const ImVec2 at(0.5f * (display.x - extent.x), y);
		dl->AddRectFilled(ImVec2(at.x - 12.0f, at.y - 8.0f), ImVec2(at.x + extent.x + 12.0f, at.y + extent.y + 8.0f),
			IM_COL32(10, 11, 14, 215), 10.0f);
		dl->AddText(font, size, at, IM_COL32(235, 235, 235, 255), s_panel.c_str());
		y += extent.y + 24.0f;
	}
	if (!s_warning.empty()) {
		const float size = ImGui::GetFontSize() * 2.2f;
		const ImVec2 extent = font->CalcTextSizeA(size, FLT_MAX, 0.0f, s_warning.c_str());
		const ImVec2 at(0.5f * (display.x - extent.x), y);
		dl->AddRectFilled(ImVec2(at.x - 14.0f, at.y - 6.0f), ImVec2(at.x + extent.x + 14.0f, at.y + extent.y + 6.0f),
			IM_COL32(150, 20, 20, 230), 8.0f);
		dl->AddText(font, size, at, IM_COL32(255, 255, 255, 255), s_warning.c_str());
	}
	s_panel.clear();
	s_warning.clear();
}

// The proving ground's obstacles on the map image: their top faces over the ground, shaded like it
// (the concrete and timber are meshes, not heights). The highest face wins a texel.
static void provingFootprints(int n, uint32_t* abgr)
{
	const float size = worldMap().size, px = size / float(n);
	std::vector<float> top(size_t(n) * n, -FLT_MAX);
	for (int m = 0; m < kProvingMaterials; ++m) {
		const ProvingGeometry& g = provingGeometry(m);
		for (size_t t = 0; t + 2 < g.indices.size(); t += 3) {
			const ProvingVertex* v[3] = {&g.verts[g.indices[t]], &g.verts[g.indices[t + 1]], &g.verts[g.indices[t + 2]]};
			const float nx = v[0]->nx + v[1]->nx + v[2]->nx, ny = v[0]->ny + v[1]->ny + v[2]->ny, nz = v[0]->nz + v[1]->nz + v[2]->nz;
			const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
			if (ny < 0.3f * len) // walls and undersides
				continue;
			float u[3], w[3]; // texel coordinates: columns from the west (+X), rows from the north (+Z)
			for (int k = 0; k < 3; ++k) {
				u[k] = (0.5f * size - v[k]->x) / px;
				w[k] = (0.5f * size - v[k]->z) / px;
			}
			const float area = (u[1] - u[0]) * (w[2] - w[0]) - (u[2] - u[0]) * (w[1] - w[0]);
			if (std::abs(area) < 1e-6f)
				continue;
			const uint32_t c = m == kConcrete ? 0xffa8acae : m == kBark ? 0xff3c5a78 : v[0]->abgr;
			const float shade = 0.3f + 0.7f * std::clamp((ny + (nx + nz) / 1.4f) / len, 0.2f, 1.4f);
			const uint32_t lit = 0xff000000u | uint32_t(std::min(shade * float(c >> 16 & 0xff), 255.0f)) << 16
				| uint32_t(std::min(shade * float(c >> 8 & 0xff), 255.0f)) << 8 | uint32_t(std::min(shade * float(c & 0xff), 255.0f));
			const int i0 = std::max(int(std::min({u[0], u[1], u[2]})), 0), i1 = std::min(int(std::max({u[0], u[1], u[2]})), n - 1);
			const int j0 = std::max(int(std::min({w[0], w[1], w[2]})), 0), j1 = std::min(int(std::max({w[0], w[1], w[2]})), n - 1);
			for (int j = j0; j <= j1; ++j)
				for (int i = i0; i <= i1; ++i) {
					const float pu = float(i) + 0.5f - u[0], pw = float(j) + 0.5f - w[0];
					const float b1 = (pu * (w[2] - w[0]) - (u[2] - u[0]) * pw) / area, b2 = ((u[1] - u[0]) * pw - pu * (w[1] - w[0])) / area;
					const float y = v[0]->y + b1 * (v[1]->y - v[0]->y) + b2 * (v[2]->y - v[0]->y);
					if (b1 >= 0.0f && b2 >= 0.0f && b1 + b2 <= 1.0f && y > top[size_t(j) * n + i]) {
						top[size_t(j) * n + i] = y;
						abgr[size_t(j) * n + i] = lit;
					}
				}
		}
	}
}

// Dirt on the map as the game draws it (fs_terrain, grass.sh): the grass field's colour for the season
// and how wet the place is (not its patches: camouflage from above), from straw to the surface table's green;
// bare earth (map.json bareGround, the Karoo's ochre) over it on wild land.
static float s_mapSeason;
static uint32_t mapDirt(float x, float z, float spacing)
{
	const float green = std::clamp(s_mapSeason + 0.6f * (grassAt(x, z, std::max(spacing, 16.0f)).green - 0.5f), 0.0f, 1.0f);
	const float t = std::clamp((green - 0.3f) / 0.3f, 0.0f, 1.0f); // ponytail: by eye; half green already reads green from above
	const uint32_t straw = 0xff3c6a82, lush = kSurfaces[kDirt].abgr;
	uint32_t c = 0xff000000u;
	const float bare = (worldLanduse(x, z) & 7) == kWild ? worldMap().bareGround : 0.0f;
	const uint32_t earth = 0xff4a72a8; // sRGB 168, 114, 74
	for (int sh = 0; sh < 24; sh += 8) {
		const float v = float(straw >> sh & 255) + t * (float(lush >> sh & 255) - float(straw >> sh & 255));
		c |= uint32_t(v + bare * (float(earth >> sh & 255) - v)) << sh;
	}
	return c;
}

// The roads as the maps draw them: edges of one style and route joined end to end through the junctions
// (greedily), so the whole cape is a few hundred polylines, not 8000 mostly two-point ones. Style 0 town streets,
// yards and tracks, 1 gravel and dirt, 2 the other roads, 3 the N routes, motorways and trunks.
struct RoadChain
{
	int style;
	std::string ref; // the first route of the ref, for the shields
	std::vector<ImVec2> xz;
	ImVec4 box;      // min x, min z, max x, max z
};
static std::vector<RoadChain> s_roadChains;

static void buildRoadChains()
{
	const Roads& r = worldRoads();
	auto style = [&](const RoadEdge& e) {
		const RoadWay& w = r.ways[size_t(e.way)];
		const bool minor = w.highway == "residential" || w.highway == "living_street" || w.highway == "service" || w.highway == "track";
		return minor ? 0 : w.surface != RoadWay::kPaved ? 1 : w.ref[0] == 'N' || w.highway.starts_with("motorway") || w.highway.starts_with("trunk") ? 3 : 2;
	};
	auto ref = [&](const RoadEdge& e) { const std::string& s = r.ways[size_t(e.way)].ref; return s.substr(0, s.find(';')); };
	std::vector<std::vector<int>> at(r.nodes.size() / 2);
	for (size_t i = 0; i < r.edges.size(); ++i) {
		at[size_t(r.edges[i].a)].push_back(int(i));
		at[size_t(r.edges[i].b)].push_back(int(i));
	}
	std::vector<bool> used(r.edges.size());
	s_roadChains.clear();
	for (size_t i = 0; i < r.edges.size(); ++i) {
		if (used[i])
			continue;
		used[i] = true;
		RoadChain chain{style(r.edges[i]), ref(r.edges[i]), {}, {}};
		// Walk on from each end of edge i (b, then a), each time along an unused edge of the same style and route.
		std::vector<ImVec2> ends[2];
		for (int side = 0; side < 2; ++side) {
			for (int n = side == 0 ? r.edges[i].b : r.edges[i].a;;) {
				int next = -1;
				for (const int j : at[size_t(n)])
					if (!used[size_t(j)] && style(r.edges[size_t(j)]) == chain.style && ref(r.edges[size_t(j)]) == chain.ref) {
						next = j;
						break;
					}
				if (next < 0)
					break;
				used[size_t(next)] = true;
				const RoadEdge& e = r.edges[size_t(next)];
				const bool forward = e.a == n;
				for (size_t k = 1; k < e.xz.size() / 2; ++k) { // the first point is n, already there
					const size_t p = forward ? k : e.xz.size() / 2 - 1 - k;
					ends[side].emplace_back(e.xz[2 * p], e.xz[2 * p + 1]);
				}
				n = forward ? e.b : e.a;
			}
		}
		chain.xz.assign(ends[1].rbegin(), ends[1].rend());
		for (size_t k = 0; k < r.edges[i].xz.size(); k += 2)
			chain.xz.emplace_back(r.edges[i].xz[k], r.edges[i].xz[k + 1]);
		chain.xz.insert(chain.xz.end(), ends[0].begin(), ends[0].end());
		// The smooth curves' arcs (world.cpp smoothRoads) thinned to 1 m (Douglas-Peucker), a quarter pixel at the
		// closest zoom: the maps walk every point in view each frame.
		std::vector<bool> keep(chain.xz.size(), false);
		keep.front() = keep.back() = true;
		std::vector<std::pair<size_t, size_t>> open{{0, chain.xz.size() - 1}};
		while (!open.empty()) {
			const auto [i, j] = open.back();
			open.pop_back();
			const ImVec2 a = chain.xz[i], d(chain.xz[j].x - a.x, chain.xz[j].y - a.y);
			const float length = std::max(std::hypot(d.x, d.y), 1e-3f);
			size_t far = 0;
			float most = 1.0f;
			for (size_t k = i + 1; k < j; ++k)
				if (const float off = std::abs(d.x * (chain.xz[k].y - a.y) - d.y * (chain.xz[k].x - a.x)) / length; off > most)
					most = off, far = k;
			if (far) {
				keep[far] = true;
				open.insert(open.end(), {{i, far}, {far, j}});
			}
		}
		size_t kept = 0;
		for (size_t k = 0; k < chain.xz.size(); ++k)
			if (keep[k])
				chain.xz[kept++] = chain.xz[k];
		chain.xz.resize(kept);
		chain.box = ImVec4(FLT_MAX, FLT_MAX, -FLT_MAX, -FLT_MAX);
		for (const ImVec2& p : chain.xz)
			chain.box = ImVec4(std::min(chain.box.x, p.x), std::min(chain.box.y, p.y), std::max(chain.box.z, p.x), std::max(chain.box.w, p.y));
		s_roadChains.push_back(std::move(chain));
	}
}

void uiMapInit()
{
	buildRoadChains();
	// ~One texel per DEM sample on the cape (32 m), finer on smaller maps; a power of two for the mips.
	const int n = worldMap().size > 40000.0f ? 2048 : 1024;
	std::vector<uint32_t> image((size_t(n) * n * 4 - 1) / 3); // and every mip below it
	s_mapSeason = grassSeason();
	worldMapImage(n, image.data(), mapDirt);
	provingFootprints(n, image.data()); // nothing off the proving ground
	// Mips by a plain 2x2 box (textureCreateRgba8's sRGB-aware one took 330 ms at 2048), so the
	// whole-map minimap doesn't sparkle. Each level's rim is dark: the clamp stretches it past the edge.
	uint32_t* src = image.data();
	for (int s = n;; s /= 2) {
		for (int i = 0; i < s; ++i)
			src[i] = src[size_t(s - 1) * s + i] = src[size_t(i) * s] = src[size_t(i) * s + s - 1] = 0xff0e0b0a;
		if (s == 1)
			break;
		uint32_t* dst = src + size_t(s) * s;
		for (int j = 0; j < s / 2; ++j)
			for (int i = 0; i < s / 2; ++i) {
				const uint32_t* a = src + size_t(2 * j) * s + 2 * i;
				uint32_t c = 0;
				for (int sh = 0; sh < 32; sh += 8)
					c |= (((a[0] >> sh & 255) + (a[1] >> sh & 255) + (a[s] >> sh & 255) + (a[s + 1] >> sh & 255) + 2) / 4) << sh;
				dst[size_t(j) * (s / 2) + i] = c;
			}
		src = dst;
	}
	s_mapTexture = bgfx::createTexture2D(uint16_t(n), uint16_t(n), true, 1, bgfx::TextureFormat::RGBA8,
		BGFX_SAMPLER_U_CLAMP | BGFX_SAMPLER_V_CLAMP, bgfx::copy(image.data(), uint32_t(image.size() * 4)));
}

void uiMapShutdown()
{
	if (bgfx::isValid(s_mapTexture))
		bgfx::destroy(s_mapTexture);
	s_mapTexture = BGFX_INVALID_HANDLE;
	for (BuiltLayer& layer : s_built) {
		if (bgfx::isValid(layer.tex))
			bgfx::destroy(layer.tex);
		layer = {};
	}
	s_fullMap = false;
	s_trail.clear();
	s_roadChains.clear();
	roadAutopilot() = {};
}

void uiMapToggle()
{
	s_fullMap = !s_fullMap;
	s_viewX = s_viewZ = 0.0f; // opens on the whole map
	s_viewSpan = worldMap().size;
}

void uiMapZoom(float factor)
{
	float m[16];
	simBodyTransform(m);
	s_viewX = m[12];
	s_viewZ = m[14];
	s_viewSpan /= factor;
}

bool uiMapOpen()
{
	return s_fullMap;
}

void uiMessage(const char* text)
{
	s_message = text;
	s_messageTime = ImGui::GetTime();
}

void uiPhotoResult(const PhotoScore& score)
{
	s_photo = score;
	s_photoTime = ImGui::GetTime();
}

void uiPhotoKeep()
{
	s_photoTime = std::max(s_photoTime, ImGui::GetTime() - 5.0); // full for another 3 s whenever asked
}

// The last photo's score for 9 s, fading over the last: what the magazine would pay, the subject, the editor's note.
static void photoCard()
{
	const float age = float(ImGui::GetTime() - s_photoTime), alpha = std::clamp(9.0f - age, 0.0f, 1.0f);
	if (alpha <= 0.0f || age < 0.15f) // not over the flash
		return;
	const ImVec2 display = ImGui::GetIO().DisplaySize;
	const float width = std::min(560.0f, display.x - 48.0f), pad = 18.0f;
	char head[96];
	if (s_photo.price < 0) // Marlene still looking at it: the price comes with her note
		std::snprintf(head, sizeof head, "%s", s_photo.species.empty() ? "Photo" : s_photo.species.c_str());
	else if (s_photo.species.empty())
		std::snprintf(head, sizeof head, "R0");
	else
		std::snprintf(head, sizeof head, "R%d  %s", s_photo.price, s_photo.species.c_str());
	ImFont* font = ImGui::GetFont();
	const float big = ImGui::GetFontSize() * 2.0f, small = ImGui::GetFontSize() * 1.25f;
	const ImVec2 headSize = font->CalcTextSizeA(big, FLT_MAX, 0.0f, head);
	const ImVec2 noteSize = font->CalcTextSizeA(small, FLT_MAX, width - 2.0f * pad, s_photo.note.c_str());
	const ImVec2 p0(24.0f, display.y * 0.55f);
	const ImVec2 p1(p0.x + width, p0.y + pad + headSize.y + 10.0f + noteSize.y + pad);
	ImDrawList* dl = ImGui::GetForegroundDrawList();
	dl->AddRectFilled(p0, p1, IM_COL32(10, 11, 14, int(225.0f * alpha)), 10.0f);
	dl->AddText(font, big, ImVec2(p0.x + pad, p0.y + pad), IM_COL32(240, 220, 120, int(255.0f * alpha)), head);
	dl->AddText(font, small, ImVec2(p0.x + pad, p0.y + pad + headSize.y + 10.0f), IM_COL32(225, 225, 225, int(255.0f * alpha)),
		s_photo.note.c_str(), nullptr, width - 2.0f * pad);
}

bool uiSetDestination(float x, float z)
{
	float m[16];
	simBodyTransform(m);
	RoadDriver plan; // a failed plan keeps the route there was
	if (const char* failed = roadDriverPlan(plan, m[12], m[14], std::atan2(m[8], m[10]) * 57.29578f, x, z)) {
		uiMessage(failed);
		return false;
	}
	RoadDriver& d = roadAutopilot() = std::move(plan);
	float seconds = 0.0f;
	for (const RoadDriver::Point& p : d.path)
		seconds += 3.6f / std::max(p.kmh, 5.0f);
	char text[64];
	std::snprintf(text, sizeof(text), "Route: %.1f km, about %.0f min", float(d.path.size()) / 1000.0f, std::ceil(seconds / 60.0f));
	uiMessage(text);
	return true;
}

void uiFollowRoute(double now)
{
	static double tried = -1e9; // the last re-plan tried: off a road it can't, so it keeps the old route and tries again
	RoadDriver& d = roadAutopilot();
	if (d.path.empty())
		return;
	float m[16];
	simBodyTransform(m);
	const float off = roadDriverTrack(d, m[12], m[14]);
	if (d.index + 15 >= int(d.path.size()) && off < 15.0f) {
		d = {};
		uiMessage("Arrived");
	} else if (off > 25.0f && now - tried > 2.0) {
		tried = now;
		RoadDriver again;
		if (!roadDriverPlan(again, m[12], m[14], std::atan2(m[8], m[10]) * 57.29578f, d.destX, d.destZ)) {
			d = std::move(again);
			uiMessage("Recalculating");
		}
	}
}

static void arrow(ImDrawList* dl, ImVec2 c, ImVec2 d, float size) // d: unit screen direction
{
	const ImVec2 side(-d.y * 0.6f * size, d.x * 0.6f * size);
	const ImVec2 tip(c.x + d.x * size, c.y + d.y * size), back(c.x - d.x * 0.6f * size, c.y - d.y * 0.6f * size);
	const ImVec2 l(back.x + side.x, back.y + side.y), r(back.x - side.x, back.y - side.y);
	dl->AddTriangleFilled(tip, l, r, IM_COL32(255, 70, 40, 255));
	dl->AddTriangle(tip, l, r, IM_COL32(20, 20, 20, 255), 1.5f);
}

static bool s_onFoot; // uiSetOnFoot: no dashboard, a dot in the middle
static float s_footYaw; // and where the eyes look, for the maps

static void mapOverlay(bool paused)
{
	if (!bgfx::isValid(s_mapTexture))
		return;
	float m[16];
	simBodyTransform(m);
	float px = m[12], pz = m[14], flen = std::max(std::hypot(m[8], m[10]), 1e-3f), fx = m[8] / flen, fz = m[10] / flen;
	// A jump of over 100 m since the last point (a point is laid every 20 m) is a teleport: the map's double-click,
	// tools/ctl.py, an event. The trail starts again from there rather than joining two drives.
	if (!s_trail.empty() && std::hypot(px - s_trail.back().x, pz - s_trail.back().y) > 100.0f)
		s_trail.clear();
	// ponytail: capped at 10000 points (200 km), then it stops growing.
	if (s_trail.size() < 10000 && (s_trail.empty() || std::hypot(px - s_trail.back().x, pz - s_trail.back().y) > 20.0f))
		s_trail.push_back(ImVec2(px, pz)); // the first is where this run started (--spawn, the course's run-up)
	// On foot the maps follow the person, turned the way the eyes look; the trail stays the truck's.
	if (s_onFoot && simWalkerActive()) {
		float feet[3];
		simWalkerPosition(feet);
		px = feet[0], pz = feet[2], fx = std::sin(s_footYaw), fz = std::cos(s_footYaw);
	}

	const MapInfo& map = worldMap();
	ImGuiIO& io = ImGui::GetIO();
	const ImVec2 display = io.DisplaySize;
	ImDrawList* dl = ImGui::GetForegroundDrawList();
	const ImTextureRef tex(ImTextureID(s_mapTexture.idx));
	const ImU32 frame = IM_COL32(10, 11, 14, 225), white = IM_COL32(255, 255, 255, 255), dark = IM_COL32(20, 20, 20, 255);
	// The trail through toScreen, outlined so it shows on any ground, a point per 2 px so the whole
	// map's worth stays cheap (a teleport starts it again: no jumps in it).
	auto trail = [&](auto toScreen) {
		static std::vector<ImVec2> line;
		auto flush = [&] {
			dl->AddPolyline(line.data(), int(line.size()), dark, 0, 5.0f);
			dl->AddPolyline(line.data(), int(line.size()), IM_COL32(255, 200, 40, 255), 0, 2.5f);
			line.clear();
		};
		for (size_t i = 0; i < s_trail.size(); ++i) {
			const ImVec2 p = toScreen(s_trail[i]);
			if (line.empty() || std::abs(p.x - line.back().x) + std::abs(p.y - line.back().y) > 2.0f || i + 1 == s_trail.size())
				line.push_back(p);
		}
		flush();
	};
	// With the debug view on (settings showStats), every animal as a red dot through toScreen, outlined: where they are,
	// for finding them while working on them. Off, the player has to find them.
	auto animalDots = [&](auto toScreen) {
		if (!settings().showStats)
			return;
		const std::vector<float> xz = animalsPositions();
		for (size_t i = 0; i + 1 < xz.size(); i += 2) {
			const ImVec2 p = toScreen(ImVec2(xz[i], xz[i + 1]));
			dl->AddCircleFilled(p, 3.5f, IM_COL32(0, 0, 0, 200));
			dl->AddCircleFilled(p, 2.5f, IM_COL32(230, 40, 40, 255));
		}
	};
	// The road autopilot's route (roadAutopilot) through toScreen, what's left of it, blue and outlined (a point per 2 px,
	// like the trail), with a ring at the destination.
	auto route = [&](auto toScreen) {
		const RoadDriver& d = roadAutopilot();
		if (d.path.empty())
			return;
		static std::vector<ImVec2> line;
		line.clear();
		for (size_t i = size_t(d.index); i < d.path.size(); ++i) {
			const ImVec2 p = toScreen(ImVec2(d.path[i].x, d.path[i].z));
			if (line.empty() || std::abs(p.x - line.back().x) + std::abs(p.y - line.back().y) > 2.0f || i + 1 == d.path.size())
				line.push_back(p);
		}
		const ImU32 blue = IM_COL32(70, 160, 255, 255);
		dl->AddPolyline(line.data(), int(line.size()), dark, 0, 6.5f);
		dl->AddPolyline(line.data(), int(line.size()), blue, 0, 3.5f);
		dl->AddCircleFilled(line.back(), 7.0f, dark);
		dl->AddCircle(line.back(), 4.5f, blue, 0, 3.0f);
	};
	static std::vector<ImVec4> taken; // drawn labels' boxes (and reserved), kept between frames for the capacity
	auto isClear = [&](const ImVec4& box) {
		for (const ImVec4& b : taken)
			if (!(box.z < b.x || box.x > b.z || box.w < b.y || box.y > b.w))
				return false;
		return true;
	};
	// Roads (s_roadChains) through toScreen, chains outside the world box lo..hi skipped: dark casings under
	// everything, then town streets and farm tracks thin and pale, gravel and dirt tan, the other roads yellow,
	// on top the N routes, motorways and trunks orange-red; width is the main roads' in px. A point per 2 px,
	// like the trail.
	auto roads = [&](auto toScreen, ImVec2 lo, ImVec2 hi, float width) {
		static std::vector<ImVec2> line;
		static constexpr ImU32 kColours[] = {IM_COL32(225, 205, 175, 255), IM_COL32(235, 180, 115, 255), IM_COL32(250, 215, 90, 255),
			IM_COL32(240, 95, 50, 255)};
		for (int pass = -1; pass < 4; ++pass)
			for (const RoadChain& c : s_roadChains) {
				if (c.box.z < lo.x || c.box.x > hi.x || c.box.w < lo.y || c.box.y > hi.y || (pass >= 0 && c.style != pass))
					continue;
				line.clear();
				for (size_t i = 0; i < c.xz.size(); ++i) {
					const ImVec2 p = toScreen(c.xz[i]);
					if (line.empty() || std::abs(p.x - line.back().x) + std::abs(p.y - line.back().y) > 2.0f || i + 1 == c.xz.size())
						line.push_back(p);
				}
				const float wide = c.style == 3 ? width : c.style == 0 ? 0.4f * width : 0.75f * width;
				dl->AddPolyline(line.data(), int(line.size()), pass < 0 ? IM_COL32(25, 20, 15, 230) : kColours[pass], 0, pass < 0 ? wide + 2.0f : wide);
			}
	};
	// Building footprints (worldBuildings) through toScreen inside the world box lo..hi, pale cream, under the
	// roads; only from k 0.08 px a metre (a 10 m house ~1 px). Under 6 px across a building is its box's coverage
	// summed into layer, a texture over the map's square q0..q1 drawn as one quad and redrawn when the view (key)
	// moves; from 6 px its polygon. As polygons or dots a city was unbounded: Khayelitsha at 4 px a house put
	// 540,000 vertices in the UI's list, more than bgfx's transient buffers hold, and the whole list, the dashboard
	// too, was dropped for the frame. The buildings by minZ (worldBuildingsByZ): a box test over only the z band
	// in view (every one of the cape's 1.2 M a frame was ~6 ms).
	auto buildings = [&](BuiltLayer& layer, auto toScreen, ImVec2 lo, ImVec2 hi, float k, ImVec2 q0, ImVec2 q1, std::array<float, 5> key) {
		if (k < 0.08f)
			return;
		const int w = int(q1.x - q0.x + 0.5f), h = int(q1.y - q0.y + 0.5f);
		const bool redraw = w != layer.w || h != layer.h || key != layer.key;
		if (w != layer.w || h != layer.h) {
			if (bgfx::isValid(layer.tex))
				bgfx::destroy(layer.tex);
			layer.tex = bgfx::createTexture2D(uint16_t(w), uint16_t(h), false, 1, bgfx::TextureFormat::RGBA8, BGFX_SAMPLER_POINT | BGFX_SAMPLER_UVW_CLAMP);
			layer.w = w;
			layer.h = h;
		}
		layer.key = key;
		const ImU32 fill = IM_COL32(232, 224, 204, 255);
		dl->AddImage(ImTextureRef(ImTextureID(layer.tex.idx)), q0, q1, ImVec2(0, 0), ImVec2(1, 1), fill); // under the polygons
		static std::vector<ImVec2> ring;
		static std::vector<uint8_t> cover;
		if (redraw)
			cover.assign(size_t(w) * size_t(h), 0);
		const std::vector<Building>& all = worldBuildings();
		float tallest; // the most any spans in z
		const std::vector<uint32_t>& byZ = worldBuildingsByZ(&tallest);
		auto first = std::lower_bound(byZ.begin(), byZ.end(), lo.y - tallest, [&](uint32_t i, float z) { return all[i].minZ < z; });
		for (auto it = first; it != byZ.end() && all[*it].minZ <= hi.y; ++it) {
			const Building& b = all[*it];
			if (b.maxX < lo.x || b.minX > hi.x || b.maxZ < lo.y)
				continue;
			if (std::max(b.maxX - b.minX, b.maxZ - b.minZ) * k >= 6.0f) {
				ring.clear();
				for (size_t i = 0; i + 1 < b.xz.size(); i += 2)
					ring.push_back(toScreen(ImVec2(b.xz[i], b.xz[i + 1])));
				dl->AddConcavePolyFilled(ring.data(), int(ring.size()), fill);
				continue;
			}
			if (!redraw)
				continue;
			// Its box's corners on screen (the minimap turns), each pixel under the box given the part it covers.
			float x0 = FLT_MAX, y0 = FLT_MAX, x1 = -FLT_MAX, y1 = -FLT_MAX;
			for (const ImVec2 c : {ImVec2(b.minX, b.minZ), ImVec2(b.maxX, b.minZ), ImVec2(b.minX, b.maxZ), ImVec2(b.maxX, b.maxZ)}) {
				const ImVec2 s = toScreen(c);
				x0 = std::min(x0, s.x - q0.x);
				y0 = std::min(y0, s.y - q0.y);
				x1 = std::max(x1, s.x - q0.x);
				y1 = std::max(y1, s.y - q0.y);
			}
			for (int y = std::max(int(y0), 0); y < std::min(int(std::ceil(y1)), h); ++y)
				for (int x = std::max(int(x0), 0); x < std::min(int(std::ceil(x1)), w); ++x) {
					const float part = (std::min(x1, x + 1.0f) - std::max(x0, float(x))) * (std::min(y1, y + 1.0f) - std::max(y0, float(y)));
					uint8_t& c = cover[size_t(y) * size_t(w) + size_t(x)];
					c = uint8_t(std::min(255, int(c) + int(255.0f * part)));
				}
		}
		if (redraw) { // white, the coverage its alpha, tinted by the quad's colour
			const bgfx::Memory* mem = bgfx::alloc(uint32_t(cover.size() * 4));
			uint32_t* px = reinterpret_cast<uint32_t*>(mem->data);
			for (size_t i = 0; i < cover.size(); ++i)
				px[i] = 0x00ffffffu | uint32_t(cover[i]) << 24;
			bgfx::updateTexture2D(layer.tex, 0, 0, 0, 0, uint16_t(w), uint16_t(h), mem);
		}
	};
	// Outside the play area (MapInfo playArea, worldPlayEdge) within the world box lo..hi: a dark wash and its edge in
	// amber. The boxes' sides cut the view into a grid (a few cells: a handful of boxes), each cell out of every box
	// one quad, so it stays a few dozen vertices however the map is zoomed.
	auto noGo = [&](auto toScreen, ImVec2 lo, ImVec2 hi) {
		const std::vector<float>& boxes = map.playArea;
		if (boxes.empty())
			return;
		std::vector<float> xs{lo.x, hi.x}, zs{lo.y, hi.y};
		for (size_t b = 0; b + 3 < boxes.size(); b += 4) {
			for (float x : {boxes[b], boxes[b + 2]})
				if (x > lo.x && x < hi.x)
					xs.push_back(x);
			for (float z : {boxes[b + 1], boxes[b + 3]})
				if (z > lo.y && z < hi.y)
					zs.push_back(z);
		}
		std::sort(xs.begin(), xs.end());
		std::sort(zs.begin(), zs.end());
		const ImU32 wash = IM_COL32(0, 0, 0, 150);
		for (size_t i = 0; i + 1 < xs.size(); ++i)
			for (size_t j = 0; j + 1 < zs.size(); ++j)
				if (xs[i + 1] > xs[i] && zs[j + 1] > zs[j] && worldPlayEdge(0.5f * (xs[i] + xs[i + 1]), 0.5f * (zs[j] + zs[j + 1])) < 0.0f)
					dl->AddQuadFilled(toScreen(ImVec2(xs[i], zs[j])), toScreen(ImVec2(xs[i + 1], zs[j])), toScreen(ImVec2(xs[i + 1], zs[j + 1])),
						toScreen(ImVec2(xs[i], zs[j + 1])), wash);
		const std::vector<float>& edges = map.playEdges;
		for (size_t e = 0; e + 3 < edges.size(); e += 4) {
			const ImVec2 a(std::clamp(edges[e], lo.x, hi.x), std::clamp(edges[e + 1], lo.y, hi.y));
			const ImVec2 b(std::clamp(edges[e + 2], lo.x, hi.x), std::clamp(edges[e + 3], lo.y, hi.y));
			const bool inView = edges[e] == edges[e + 2] ? a.x == edges[e] : a.y == edges[e + 1]; // in view, not clamped onto its side
			if (inView && (a.x != b.x || a.y != b.y))
				dl->AddLine(toScreen(a), toScreen(b), IM_COL32(255, 170, 40, 220), 1.5f);
		}
	};
	// Route shields ("N2", "M6") every 400 px along the chains, among the place names (after them, so names
	// win), the same route no closer than 250 px to itself.
	auto shields = [&](auto toScreen, ImVec2 lo, ImVec2 hi, ImVec2 clip0, ImVec2 clip1) {
		static std::vector<std::pair<const std::string*, ImVec2>> drawn;
		drawn.clear();
		for (const RoadChain& c : s_roadChains) {
			if (c.ref.empty() || c.box.z < lo.x || c.box.x > hi.x || c.box.w < lo.y || c.box.y > hi.y)
				continue;
			const ImVec2 extent = ImGui::CalcTextSize(c.ref.c_str());
			float along = 250.0f; // px to the next try
			ImVec2 last = toScreen(c.xz[0]);
			for (size_t i = 1; i < c.xz.size(); ++i) {
				const ImVec2 at = toScreen(c.xz[i]);
				along -= std::hypot(at.x - last.x, at.y - last.y);
				last = at;
				if (along > 0.0f)
					continue;
				const ImVec4 box(at.x - 0.5f * extent.x - 4.0f, at.y - 0.5f * extent.y - 2.0f, at.x + 0.5f * extent.x + 4.0f, at.y + 0.5f * extent.y + 2.0f);
				bool clear = box.x > clip0.x && box.y > clip0.y && box.z < clip1.x && box.w < clip1.y && isClear(box);
				for (const auto& [ref, p] : drawn)
					clear = clear && (*ref != c.ref || std::hypot(p.x - at.x, p.y - at.y) > 250.0f);
				if (!clear)
					continue; // try the next point
				along = 400.0f;
				taken.push_back(box);
				drawn.emplace_back(&c.ref, at);
				dl->AddRectFilled(ImVec2(box.x, box.y), ImVec2(box.z, box.w), c.style == 3 ? IM_COL32(170, 50, 30, 240) : IM_COL32(40, 40, 45, 240), 3.0f);
				dl->AddRect(ImVec2(box.x, box.y), ImVec2(box.z, box.w), IM_COL32(255, 255, 255, 220), 3.0f, 0, 1.0f);
				dl->AddText(ImVec2(box.x + 4.0f, box.y + 2.0f), IM_COL32(255, 255, 255, 255), c.ref.c_str());
			}
		}
	};
	// Place names (places.json) through toScreen inside clip0..clip1 and off reserved, ranks up to maxRank, most important
	// first, each skipped if it would overlap one already drawn. Text stays upright on the turning minimap.
	// Fuel stations (fuel 1: the pump icon, 2: and the name) are never dropped, only their names.
	// ponytail: O(n^2) overlap test, fine for the few dozen names drawn at once; a grid if that grows to hundreds.
	auto places = [&](auto toScreen, ImVec2 clip0, ImVec2 clip1, ImVec4 reserved, int maxRank, bool minimap, int fuel) {
		taken.assign(1, reserved);
		ImFont* font = ImGui::GetFont();
		for (int pass = 0; pass < 2; ++pass) // the pump icons under every name
		for (const Place& p : worldPlaces()) {
			const bool pump = p.kind == Place::kFuel;
			if (pump ? fuel == 0 : pass == 0 || p.rank > maxRank || (minimap && (p.kind == Place::kBay || p.kind == Place::kArea)))
				continue;
			const ImVec2 at = toScreen(ImVec2(p.x, p.z));
			if (at.x < clip0.x - 300.0f || at.x > clip1.x || at.y < clip0.y - 20.0f || at.y > clip1.y + 20.0f)
				continue; // off the map before any text work: the cape has 460 pumps
			const ImU32 shade = IM_COL32(15, 15, 18, 230);
			if (pump && pass == 0) { // a red pump with a hose, its name to the right when zoomed right in
				if (at.x < clip0.x + 4.0f || at.x > clip1.x - 5.0f || at.y < clip0.y + 5.0f || at.y > clip1.y - 5.0f)
					continue;
				dl->AddRectFilled(ImVec2(at.x - 4.0f, at.y - 5.0f), ImVec2(at.x + 3.0f, at.y + 5.0f), shade, 1.5f);
				dl->AddRectFilled(ImVec2(at.x - 3.0f, at.y - 4.0f), ImVec2(at.x + 2.0f, at.y + 4.0f), IM_COL32(225, 50, 40, 255), 1.0f);
				dl->AddRectFilled(ImVec2(at.x - 2.0f, at.y - 3.0f), ImVec2(at.x + 1.0f, at.y - 1.0f), IM_COL32(255, 255, 255, 255));
				dl->AddLine(ImVec2(at.x + 2.5f, at.y - 2.0f), ImVec2(at.x + 5.0f, at.y + 3.0f), shade, 1.5f);
				continue;
			}
			if (pump && fuel < 2)
				continue;
			const bool marker = p.kind <= Place::kCape || pump, big = p.rank == 0 && !minimap;
			const float size = ImGui::GetFontSize() * (minimap ? 0.9f : big ? 1.3f : 1.0f);
			char text[96];
			std::snprintf(text, sizeof(text), p.ele && !minimap ? "%s %d m" : "%s", p.name.c_str(), p.ele);
			const ImVec2 extent = font->CalcTextSizeA(size, FLT_MAX, 0.0f, text);
			// Marked places: the marker on the spot, the name to its right; the rest centred on the spot.
			const ImVec2 t0 = marker ? ImVec2(at.x + 7.0f, at.y - 0.5f * extent.y) : ImVec2(at.x - 0.5f * extent.x, at.y - 0.5f * extent.y);
			const ImVec4 box(marker ? at.x - 5.0f : t0.x - 2.0f, t0.y - 2.0f, t0.x + extent.x + 2.0f, t0.y + extent.y + 2.0f);
			if (box.x < clip0.x || box.y < clip0.y || box.z > clip1.x || box.w > clip1.y)
				continue;
			if (!isClear(box))
				continue;
			taken.push_back(box);
			ImU32 colour = IM_COL32(255, 255, 255, 255);
			if (pump) {
				colour = IM_COL32(255, 190, 180, 255);
			} else if (p.kind == Place::kPeak) {
				colour = IM_COL32(255, 228, 190, 255);
				dl->AddTriangleFilled(ImVec2(at.x, at.y - 5.0f), ImVec2(at.x + 4.5f, at.y + 3.5f), ImVec2(at.x - 4.5f, at.y + 3.5f), colour);
				dl->AddTriangle(ImVec2(at.x, at.y - 5.0f), ImVec2(at.x + 4.5f, at.y + 3.5f), ImVec2(at.x - 4.5f, at.y + 3.5f), shade, 1.5f);
			} else if (marker) {
				colour = p.kind == Place::kTown ? colour : IM_COL32(255, 236, 150, 255); // passes and capes yellow
				dl->AddCircleFilled(at, big ? 4.0f : 3.0f, colour);
				dl->AddCircle(at, big ? 4.0f : 3.0f, shade, 0, 1.5f);
			} else {
				colour = p.kind == Place::kBay ? IM_COL32(170, 215, 255, 255) : p.kind == Place::kIsland ? IM_COL32(255, 236, 150, 255)
					: IM_COL32(230, 215, 190, 220);
			}
			for (const ImVec2 o : {ImVec2(-1, -1), ImVec2(1, -1), ImVec2(-1, 1), ImVec2(1, 1)}) // the dark outline
				dl->AddText(font, size, ImVec2(t0.x + o.x, t0.y + o.y), shade, text);
			dl->AddText(font, size, t0, colour, text);
		}
	};
	const bool typing = io.WantTextInput;
	GLFWgamepadstate pad{};
	const bool hasPad = glfwGetGamepadState(GLFW_JOYSTICK_1, &pad);
	static bool prevPadCycle, prevPadCentre;
	const bool padCycle = hasPad && pad.buttons[GLFW_GAMEPAD_BUTTON_DPAD_RIGHT], padCentre = hasPad && pad.buttons[GLFW_GAMEPAD_BUTTON_RIGHT_THUMB];
	const bool cycle = padCycle && !prevPadCycle, centre = padCentre && !prevPadCentre;
	prevPadCycle = padCycle;
	prevPadCentre = padCentre;
	const bool zoomIn = !typing && (ImGui::IsKeyPressed(ImGuiKey_Equal) || ImGui::IsKeyPressed(ImGuiKey_KeypadAdd));
	const bool zoomOut = !typing && (ImGui::IsKeyPressed(ImGuiKey_Minus) || ImGui::IsKeyPressed(ImGuiKey_KeypadSubtract));

	if (s_fullMap && !paused) {
		// North up, west on the left (the image's layout), as big as fits under the stats lines, showing
		// s_viewSpan metres across around (s_viewX, s_viewZ): wheel or +/- zoom, drag pans, F re-centres.
		dl->AddRectFilled(ImVec2(0, 0), display, IM_COL32(0, 0, 0, 170));
		const float side = std::min(display.x - 80.0f, display.y - 130.0f);
		const ImVec2 p0((display.x - side) * 0.5f, 90.0f), p1(p0.x + side, p0.y + side);
		const ImVec2 mouse = io.MousePos;
		const bool over = mouse.x >= p0.x && mouse.x < p1.x && mouse.y >= p0.y && mouse.y < p1.y;
		float k = side / s_viewSpan;
		auto toWorld = [&](ImVec2 s) { return ImVec2(s_viewX + 0.5f * s_viewSpan - (s.x - p0.x) / k, s_viewZ + 0.5f * s_viewSpan - (s.y - p0.y) / k); };
		auto toScreen = [&](ImVec2 w) { return ImVec2(p0.x + (s_viewX + 0.5f * s_viewSpan - w.x) * k, p0.y + (s_viewZ + 0.5f * s_viewSpan - w.y) * k); };
		// Zoom by factor about a screen point, which stays over the same ground (unless the view would leave the map).
		auto zoom = [&](float factor, ImVec2 at) {
			const ImVec2 w = toWorld(at);
			s_viewSpan /= factor;
			s_viewSpan = std::clamp(s_viewSpan, std::min(1500.0f, map.size), map.size);
			k = side / s_viewSpan;
			s_viewX = w.x - 0.5f * s_viewSpan + (at.x - p0.x) / k;
			s_viewZ = w.y - 0.5f * s_viewSpan + (at.y - p0.y) / k;
		};
		const ImVec2 middle(p0.x + 0.5f * side, p0.y + 0.5f * side);
		if (over && io.MouseWheel != 0.0f)
			zoom(std::pow(1.25f, io.MouseWheel), mouse);
		if (zoomIn || zoomOut)
			zoom(zoomIn ? 2.0f : 0.5f, middle);
		if (ImGui::IsMouseDown(ImGuiMouseButton_Left) || ImGui::IsMouseDown(ImGuiMouseButton_Right)) {
			s_viewX += io.MouseDelta.x / k;
			s_viewZ += io.MouseDelta.y / k;
		}
		if (hasPad) { // right stick pans, the triggers zoom (driving with them waits till the map closes)
			const float sx = pad.axes[GLFW_GAMEPAD_AXIS_RIGHT_X], sy = pad.axes[GLFW_GAMEPAD_AXIS_RIGHT_Y];
			const float pan = 0.6f * s_viewSpan * io.DeltaTime;
			s_viewX -= std::abs(sx) > 0.15f ? sx * pan : 0.0f;
			s_viewZ -= std::abs(sy) > 0.15f ? sy * pan : 0.0f;
			const float in = 0.5f * (pad.axes[GLFW_GAMEPAD_AXIS_RIGHT_TRIGGER] - pad.axes[GLFW_GAMEPAD_AXIS_LEFT_TRIGGER]);
			if (std::abs(in) > 0.05f)
				zoom(std::exp(1.5f * in * io.DeltaTime), middle);
		}
		// Double-click: take the truck there; on foot, arrive beside its driver's door.
		// ponytail: anywhere in the play area (simPlace keeps it inside), sea and cliffs included; the sea floods it as wading in would.
		if (over && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
			const ImVec2 w = toWorld(mouse);
			simPlace(w.x, w.y, std::atan2(fx, fz) * 57.29578f);
			if (s_onFoot && simWalkerActive()) {
				simBodyTransform(m);
				const float len = std::max(std::hypot(m[0], m[2]), 1e-3f);
				const float side = 0.5f * simParams().track + 1.0f;
				simWalkerStart(m[12] - side * m[0] / len, m[14] - side * m[2] / len);
			}
			s_fullMap = false;
			return;
		}
		// Right-click (not a drag): the road autopilot's destination, routed from the truck; P drives it.
		if (over && ImGui::IsMouseReleased(ImGuiMouseButton_Right) && io.MouseDragMaxDistanceSqr[ImGuiMouseButton_Right] < 25.0f) {
			const ImVec2 w = toWorld(mouse);
			uiSetDestination(w.x, w.y);
		}
		if (centre || (!typing && ImGui::IsKeyPressed(ImGuiKey_F, false))) {
			s_viewX = px;
			s_viewZ = pz;
		}
		s_viewSpan = std::clamp(s_viewSpan, std::min(1500.0f, map.size), map.size);
		const float lim = 0.5f * (map.size - s_viewSpan);
		s_viewX = std::clamp(s_viewX, -lim, lim);
		s_viewZ = std::clamp(s_viewZ, -lim, lim);
		k = side / s_viewSpan;
		const ImVec2 uv0((0.5f * map.size - s_viewX - 0.5f * s_viewSpan) / map.size, (0.5f * map.size - s_viewZ - 0.5f * s_viewSpan) / map.size);
		const ImVec2 uv1(uv0.x + s_viewSpan / map.size, uv0.y + s_viewSpan / map.size);
		dl->AddRect(ImVec2(p0.x - 3, p0.y - 3), ImVec2(p1.x + 3, p1.y + 3), frame, 0.0f, 0, 6.0f);
		dl->AddImage(tex, p0, p1, uv0, uv1);
		dl->PushClipRect(p0, p1, true);
		const ImVec2 lo(s_viewX - 0.5f * s_viewSpan, s_viewZ - 0.5f * s_viewSpan), hi(s_viewX + 0.5f * s_viewSpan, s_viewZ + 0.5f * s_viewSpan);
		buildings(s_built[0], toScreen, lo, hi, k, p0, p1, {s_viewX, s_viewZ, s_viewSpan, 0.0f, 0.0f});
		roads(toScreen, lo, hi, std::clamp(1.5f + 0.5f * std::log2(map.size / s_viewSpan), 2.0f, 4.0f));
		noGo(toScreen, lo, hi);
		// Clear of the help line and the scale bar.
		places(toScreen, ImVec2(p0.x, p0.y + 22.0f), p1, ImVec4(p0.x, p1.y - 52.0f, p0.x + 130.0f, p1.y), s_viewSpan > 40000.0f ? 1 : s_viewSpan > 20000.0f ? 2 : 3, false,
			s_viewSpan <= 4500.0f ? 2 : s_viewSpan <= 17000.0f ? 1 : 0);
		if (s_viewSpan <= 34000.0f)
			shields(toScreen, lo, hi, ImVec2(p0.x, p0.y + 22.0f), p1);
		trail(toScreen);
		route(toScreen);
		animalDots(toScreen);
		const ImVec2 start = toScreen(s_trail.front());
		dl->AddCircleFilled(start, 6.0f, white);
		dl->AddCircle(start, 6.0f, dark, 0, 2.0f);
		dl->AddText(ImVec2(start.x + 9.0f, start.y - 8.0f), white, "start");
		arrow(dl, toScreen(ImVec2(px, pz)), ImVec2(-fx, -fz), 12.0f);
		dl->PopClipRect();
		// Scale bar: the biggest 1, 2 or 5 x 10^k m up to a fifth of the view.
		const float most = 0.2f * s_viewSpan;
		float bar = std::pow(10.0f, std::floor(std::log10(most)));
		bar *= most >= 5.0f * bar ? 5.0f : most >= 2.0f * bar ? 2.0f : 1.0f;
		const ImVec2 b0(p0.x + 16.0f, p1.y - 20.0f), b1(b0.x + bar * k, b0.y);
		dl->AddRectFilled(ImVec2(b0.x - 8, b0.y - 26), ImVec2(b1.x + 8, b0.y + 10), frame, 6.0f);
		dl->AddLine(b0, b1, white, 3.0f);
		for (const ImVec2& e : {b0, b1})
			dl->AddLine(ImVec2(e.x, e.y - 6), ImVec2(e.x, e.y + 4), white, 2.0f);
		char label[32];
		std::snprintf(label, sizeof(label), bar >= 1000.0f ? "%.0f km" : "%.0f m", bar >= 1000.0f ? bar / 1000.0f : bar);
		dl->AddText(ImVec2(b0.x, b0.y - 23), white, label);
		dl->AddText(ImVec2(middle.x - 4.0f, p0.y + 6.0f), white, "N");
		const char* help = worldRoads().edges.empty() ? "wheel / + - zoom   drag pan   double-click drive there   F truck   Tab closes"
			: "wheel / + - zoom   drag pan   double-click drive there   right-click route (P drives)   F truck   Tab closes";
		dl->AddText(ImVec2(p1.x - ImGui::CalcTextSize(help).x - 8.0f, p0.y + 6.0f), white, help);
		if (!worldPlaces().empty() || !worldRoads().edges.empty()) { // the names and roads are OpenStreetMap's (ODbL)
			const char* osm = "\xc2\xa9 OpenStreetMap contributors";
			const ImVec2 at(p1.x - ImGui::CalcTextSize(osm).x - 6.0f, p1.y - ImGui::GetFontSize() - 4.0f);
			dl->AddRectFilled(ImVec2(at.x - 4.0f, at.y - 2.0f), p1, IM_COL32(10, 11, 14, 160));
			dl->AddText(at, IM_COL32(220, 220, 220, 255), osm);
		}
		return;
	}

	// Minimap: bottom-right (clear of the centred dashboard), heading up; +/- (pad d-pad right) step
	// its range, the pause menu turns it off.
	int& range = settings().minimap;
	if (!paused && (zoomIn || zoomOut))
		range = std::clamp(range + (zoomOut ? 1 : -1), 1, 4);
	if (!paused && cycle)
		range = range % 4 + 1;
	if (range == 0)
		return;
	static constexpr float kRanges[] = {2400.0f, 8000.0f, 25000.0f, FLT_MAX};
	const float across = std::min(kRanges[range - 1], map.size);
	const float side = 220.0f, h = 0.5f * side, k = side / across;
	const ImVec2 p0(display.x - side - 16.0f, display.y - side - 16.0f), c(p0.x + h, p0.y + h);
	// Screen right is the truck's right, (-fz, fx) in world x, z; screen up is forward.
	auto toScreen = [&](ImVec2 w) {
		const float dx = w.x - px, dz = w.y - pz;
		return ImVec2(c.x + (dz * fx - dx * fz) * k, c.y - (dx * fx + dz * fz) * k);
	};
	auto uv = [&](float sx, float sy) { // a screen offset from the centre, to the map texture
		const float x = px - (sx * fz + sy * fx) / k, z = pz + (sx * fx - sy * fz) / k;
		return ImVec2((0.5f * map.size - x) / map.size, (0.5f * map.size - z) / map.size);
	};
	dl->AddRectFilled(ImVec2(p0.x - 4, p0.y - 4), ImVec2(p0.x + side + 4, p0.y + side + 4), frame, 8.0f);
	dl->AddImageQuad(tex, p0, ImVec2(p0.x + side, p0.y), ImVec2(p0.x + side, p0.y + side), ImVec2(p0.x, p0.y + side),
		uv(-h, -h), uv(h, -h), uv(h, h), uv(-h, h));
	dl->PushClipRect(p0, ImVec2(p0.x + side, p0.y + side), true);
	buildings(s_built[1], toScreen, ImVec2(px - 0.71f * across, pz - 0.71f * across), ImVec2(px + 0.71f * across, pz + 0.71f * across), k,
		p0, ImVec2(p0.x + side, p0.y + side), {px, pz, across, fx, fz});
	roads(toScreen, ImVec2(px - 0.71f * across, pz - 0.71f * across), ImVec2(px + 0.71f * across, pz + 0.71f * across), 2.0f);
	noGo(toScreen, ImVec2(px - 0.71f * across, pz - 0.71f * across), ImVec2(px + 0.71f * across, pz + 0.71f * across));
	places(toScreen, ImVec2(p0.x + 2.0f, p0.y + 2.0f), ImVec2(p0.x + side - 2.0f, p0.y + side - 2.0f),
		ImVec4(p0.x, p0.y + side - 22.0f, p0.x + 54.0f, p0.y + side), across <= 8000.0f ? 3 : across <= 25000.0f ? 1 : 0, true,
		across <= 8000.0f ? 1 : 0);
	trail(toScreen);
	route(toScreen);
	animalDots(toScreen);
	dl->AddCircleFilled(toScreen(s_trail.front()), 4.0f, white);
	dl->PopClipRect();
	arrow(dl, c, ImVec2(0.0f, -1.0f), 9.0f);
	// N on the rim where north is; the range in the corner.
	const ImVec2 north(c.x + fx * (h - 13.0f), c.y - fz * (h - 13.0f));
	dl->AddCircleFilled(north, 9.0f, frame);
	dl->AddText(ImVec2(north.x - 4.0f, north.y - 7.0f), white, "N");
	char label[16];
	std::snprintf(label, sizeof(label), range == 4 ? "map" : "%.*f km", across < 5000.0f ? 1 : 0, across / 1000.0f);
	dl->AddRectFilled(ImVec2(p0.x, p0.y + side - 20.0f), ImVec2(p0.x + 52.0f, p0.y + side), frame, 4.0f);
	dl->AddText(ImVec2(p0.x + 5.0f, p0.y + side - 18.0f), white, label);
}

// "Turn back" over the last 150 m before the edge wall, fading in as it nears, in the dashboard's dark
// rounded panel and amber.
static void edgeMessage()
{
	if (s_fullMap)
		return;
	float m[16];
	simBodyTransform(m);
	const float alpha = std::clamp(1.0f - std::max(worldPlayEdge(m[12], m[14]), 0.0f) / 150.0f, 0.0f, 1.0f);
	if (alpha <= 0.0f)
		return;
	const char* text = "Turn back: edge of the map";
	const float size = ImGui::GetFontSize() * 1.4f;
	const ImVec2 extent = ImGui::GetFont()->CalcTextSizeA(size, FLT_MAX, 0.0f, text), display = ImGui::GetIO().DisplaySize;
	const ImVec2 p0((display.x - extent.x) * 0.5f - 18.0f, display.y * 0.28f);
	ImDrawList* dl = ImGui::GetForegroundDrawList();
	dl->AddRectFilled(p0, ImVec2(p0.x + extent.x + 36.0f, p0.y + extent.y + 16.0f), IM_COL32(10, 11, 14, int(225.0f * alpha)), 10.0f);
	dl->AddText(ImGui::GetFont(), size, ImVec2(p0.x + 18.0f, p0.y + 8.0f), IM_COL32(245, 165, 20, int(255.0f * alpha)), text);
}

// uiMessage's text for 4 s, fading over the last, in the edge message's panel, above it; light blue.
static void message()
{
	const float age = float(ImGui::GetTime() - s_messageTime), alpha = std::clamp(4.0f - age, 0.0f, 1.0f);
	if (alpha <= 0.0f)
		return;
	const float size = ImGui::GetFontSize() * 1.4f;
	const ImVec2 extent = ImGui::GetFont()->CalcTextSizeA(size, FLT_MAX, 0.0f, s_message.c_str()), display = ImGui::GetIO().DisplaySize;
	const ImVec2 p0((display.x - extent.x) * 0.5f - 18.0f, display.y * 0.18f);
	ImDrawList* dl = ImGui::GetForegroundDrawList();
	dl->AddRectFilled(p0, ImVec2(p0.x + extent.x + 36.0f, p0.y + extent.y + 16.0f), IM_COL32(10, 11, 14, int(225.0f * alpha)), 10.0f);
	dl->AddText(ImGui::GetFont(), size, ImVec2(p0.x + 18.0f, p0.y + 8.0f), IM_COL32(120, 200, 255, int(255.0f * alpha)), s_message.c_str());
}

static bool s_hidden; // uiSetHidden
static void (*s_overlay)(); // uiSetOverlay
static bool s_cutscene; // uiSetCutscene
ImFont* uiTitleFont()
{
	return s_titleFont;
}

void uiSetCutscene(bool cutscene)
{
	s_cutscene = cutscene;
}

bool uiCutscene()
{
	return s_cutscene;
}
static float s_viewfinder, s_zoom, s_flash; // uiSetViewfinder, uiFlash (s)

void uiSetOverlay(void (*draw)())
{
	s_overlay = draw;
}

void uiSetViewfinder(float raised, float zoom)
{
	s_viewfinder = raised;
	s_zoom = zoom;
}

void uiFlash()
{
	s_flash = 0.12f;
}

// The photo camera's frame: corner marks, the zoom, and the flash as it fires.
static void viewfinder()
{
	const ImGuiIO& io = ImGui::GetIO();
	ImDrawList* dl = ImGui::GetForegroundDrawList();
	if (s_viewfinder > 0.01f) {
		const ImU32 c = IM_COL32(255, 255, 255, int(200.0f * s_viewfinder));
		const float w = io.DisplaySize.x, h = io.DisplaySize.y, m = 0.08f * h, l = 0.06f * h;
		const ImVec2 corners[4] = {{m, m}, {w - m, m}, {w - m, h - m}, {m, h - m}};
		for (int i = 0; i < 4; ++i) {
			const float sx = i == 0 || i == 3 ? 1.0f : -1.0f, sy = i < 2 ? 1.0f : -1.0f;
			dl->AddLine(corners[i], ImVec2(corners[i].x + sx * l, corners[i].y), c, 2.0f);
			dl->AddLine(corners[i], ImVec2(corners[i].x, corners[i].y + sy * l), c, 2.0f);
		}
		const ImVec2 mid(0.5f * w, 0.5f * h);
		dl->AddLine(ImVec2(mid.x - 12.0f, mid.y), ImVec2(mid.x + 12.0f, mid.y), c, 1.0f);
		dl->AddLine(ImVec2(mid.x, mid.y - 12.0f), ImVec2(mid.x, mid.y + 12.0f), c, 1.0f);
		char text[32];
		std::snprintf(text, sizeof text, "%.1fx", s_zoom);
		dl->AddText(ImVec2(w - m - 60.0f, h - m - 24.0f), c, text);
	}
	if (s_flash > 0.0f) {
		dl->AddRectFilled(ImVec2(0, 0), io.DisplaySize, IM_COL32(255, 255, 255, int(255.0f * std::min(1.0f, s_flash / 0.12f))));
		s_flash -= io.DeltaTime;
	}
}

void uiHidePanels()
{
	s_visible = false;
}

void uiTogglePanels()
{
	s_visible = !s_visible;
}

void uiSetOnFoot(bool onFoot, float yaw)
{
	s_onFoot = onFoot;
	s_footYaw = yaw;
}

void uiSetHidden(bool hidden)
{
	s_hidden = hidden;
}

bool uiHidden()
{
	return s_hidden;
}

UiAction uiFrame(double simTime, const FrameStats& stats, bool autopilot, bool paused, int headlights)
{
	// Hot reload: the file changed on disk, e.g. saved from an editor.
	// ponytail: polls mtime every frame; one stat() is cheap next to 16 ms.
	if (paramsFileTime() != s_paramsTime)
		loadParams("hot reloaded");

	const float t = float(simTime);
	record(t, stats);

	newFrame();
	UiAction action = UiAction::None;
	// Esc pauses; in the menu it steps back a page, then resumes.
	if (ImGui::IsKeyPressed(ImGuiKey_Escape, false)) {
		if (!paused)
			action = UiAction::Pause;
		else if (s_page != 0)
			s_page = 0;
		else
			action = UiAction::Resume;
	}
	if (ImGui::IsKeyPressed(ImGuiKey_F1, false))
		s_visible = !s_visible;
	if (ImGui::IsKeyPressed(ImGuiKey_F2, false))
		saveRecording();
	if (s_visible && !paused && !s_hidden) {
		telemetryWindow(t);
		paramsWindow();
	}
	if (!paused && !s_hidden)
		provingOverlay(); // first, so the dashboard covers labels behind it
	s_labels.clear();
	if (!s_hidden && !s_cutscene) {
		if (s_onFoot && s_viewfinder > 0.5f) {
			// the viewfinder's own marks instead
		} else if (s_onFoot) {
			// Where the eyes point: a small dot, dark-edged so it shows on sky and sand alike.
			const ImVec2 c(ImGui::GetIO().DisplaySize.x * 0.5f, ImGui::GetIO().DisplaySize.y * 0.5f);
			ImDrawList* dl = ImGui::GetForegroundDrawList();
			dl->AddCircleFilled(c, 3.0f, IM_COL32(0, 0, 0, 120));
			dl->AddCircleFilled(c, 1.8f, IM_COL32(255, 255, 255, 200));
		} else {
			dashboard(t, autopilot, headlights);
			inclinometer();
			tyrePanel(t);
		}
		if (!paused)
			edgeMessage();
		if (!s_overlay)
			mapOverlay(paused);
		if (!paused)
			message();
		if (!paused)
			photoCard();
		if (!paused)
			viewfinder();
	}
	if (!s_hidden && s_overlay)
		s_overlay();
	if (paused) {
		const UiAction chosen = pauseMenu();
		if (chosen != UiAction::None)
			action = chosen;
	} else {
		s_page = 0;
	}
	ImGui::Render();
	renderImgui(ImGui::GetDrawData());
	return action;
}

// ponytail: the maps are a fixed list; scan assets/maps once maps carry their own title.
static constexpr const char* kMaps[][2] = {
	{"sani", "Sani Pass"},
	{"swartberg", "Prince Albert and the Swartberg"},
	{"cape", "Cape Peninsula"},
	{"marion", "Prince Edward Islands"},
	{"oxford", "Oxford"},
	{"proving", "Proving ground"},
	{"elk", "Elk test"},
	{"testground", "Test ground"},
};

UiAction uiTitle(std::string& map, std::string& vehicle, float black)
{
	newFrame();
	const ImGuiIO& io = ImGui::GetIO();
	// Over the cinematic: its fade through black under the menu, which stands aside so the shots keep their middle.
	const bool cinematic = black >= 0.0f;
	if (cinematic)
		ImGui::GetBackgroundDrawList()->AddRectFilled(ImVec2(0, 0), io.DisplaySize, IM_COL32(0, 0, 0, int(255.0f * std::min(black, 1.0f))));
	// Graphics, Controls and Sound are the pause menu's pages; Esc or Back returns here.
	if (s_page != 0) {
		if (ImGui::IsKeyPressed(ImGuiKey_Escape, false))
			s_page = 0;
		pauseMenu();
		ImGui::Render();
		renderImgui(ImGui::GetDrawData());
		return UiAction::None;
	}
	if (s_fullMap) { // OFFROAD_TITLEEDIT's Tab: the map instead of the menu, for its double-click
		mapOverlay(false);
		ImGui::Render();
		renderImgui(ImGui::GetDrawData());
		return UiAction::None;
	}
	if (!cinematic)
		ImGui::GetBackgroundDrawList()->AddRectFilled(ImVec2(0, 0), io.DisplaySize, IM_COL32(0, 0, 0, 60));
	ImGui::SetNextWindowPos(ImVec2(cinematic ? 0.06f * io.DisplaySize.x : 0.5f * io.DisplaySize.x, 0.5f * io.DisplaySize.y), ImGuiCond_Always,
		ImVec2(cinematic ? 0.0f : 0.5f, 0.5f));
	if (cinematic)
		ImGui::SetNextWindowBgAlpha(0.55f);
	ImGui::SetNextWindowSize(ImVec2(s_choosing ? 560.0f : 340.0f, 0.0f));
	ImGui::Begin("##title", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
	ImGui::SetWindowFontScale(2.4f);
	ImGui::TextUnformatted("BUSH PHOTOGRAPHER");
	ImGui::SetWindowFontScale(1.3f);
	ImGui::Separator();
	UiAction action = UiAction::None;
	if (!s_choosing) {
		if (menuButton("Story") || ImGui::IsKeyPressed(ImGuiKey_Enter, false))
			action = UiAction::Story;
		if (menuButton("Free roam"))
			s_choosing = true;
		if (menuButton("Graphics"))
			s_page = 1;
		if (menuButton("Sound"))
			s_page = 3;
		if (menuButton("Controls"))
			s_page = 2;
		if (menuButton("Quit"))
			action = UiAction::Quit;
	} else {
		ImGui::TextDisabled("Map");
		for (const auto& m : kMaps)
			if (ImGui::Selectable(m[1], map == m[0]))
				map = m[0];
		ImGui::Spacing();
		ImGui::TextDisabled("Vehicle");
		for (size_t i = 0; i < s_vehicles.size(); ++i)
			if (ImGui::Selectable(s_vehicleNames[i].c_str(), vehicle == s_vehicles[i]))
				vehicle = s_vehicles[i];
		ImGui::Spacing();
		ImGui::Separator();
		if (menuButton("Drive") || ImGui::IsKeyPressed(ImGuiKey_Enter, false))
			action = UiAction::Drive;
		if (menuButton("Back") || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
			s_choosing = false;
	}
	ImGui::End();
	ImGui::Render();
	renderImgui(ImGui::GetDrawData());
	return action;
}

void uiLoading(const std::string& map, float progress)
{
	const char* name = map.c_str();
	for (const auto& m : kMaps)
		if (map == m[0])
			name = m[1];
	newFrame();
	const ImGuiIO& io = ImGui::GetIO();
	ImGui::GetBackgroundDrawList()->AddRectFilled(ImVec2(0, 0), io.DisplaySize, IM_COL32(18, 20, 24, 255));
	if (progress >= 0.0f) {
		ImGui::SetNextWindowPos(ImVec2(0.5f * io.DisplaySize.x, 0.5f * io.DisplaySize.y), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
		ImGui::SetNextWindowSize(ImVec2(420.0f, 0.0f));
		ImGui::Begin("##loading", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings
			| ImGuiWindowFlags_NoBackground);
		ImGui::SetWindowFontScale(1.6f);
		if (map.empty())
			ImGui::TextUnformatted("BUSH PHOTOGRAPHER");
		else
			ImGui::Text("Loading %s", name);
		ImGui::ProgressBar(std::min(progress, 1.0f), ImVec2(-FLT_MIN, 0.0f), "");
		ImGui::End();
	}
	ImGui::Render();
	renderImgui(ImGui::GetDrawData());
}
