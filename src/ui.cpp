#include "ui.h"
#include "render.h"
#include "sim.h"

#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <implot.h>

#include <filesystem>
#include <string>

static std::string s_paramsPath;
static std::filesystem::file_time_type s_paramsTime;
static std::string s_paramsMessage;
// Sliders edit this; Apply/Save copy it into the live params so the truck never runs half-applied.
static VehicleParams s_draft;
static bool s_visible = true;

// Rolling telemetry history, one sample per frame.
constexpr int kHistory = 1200;
constexpr int kChannels = 4; // load, slip ratio, slip angle, ground torque
static float s_time[kHistory];
static float s_values[kChannels][kNumWheels][kHistory];
static int s_head, s_count;

static const char* const kWheelNames[kNumWheels] = {"FL", "FR", "RL", "RR"};

static std::filesystem::file_time_type paramsFileTime()
{
	std::error_code ec;
	return std::filesystem::last_write_time(s_paramsPath, ec);
}

static void loadParams(const char* verb)
{
	if (simLoadParams(s_paramsPath.c_str())) {
		simApplyParams();
		s_paramsMessage = std::string(verb) + " " + s_paramsPath;
	} else {
		s_paramsMessage = "can't read " + s_paramsPath;
	}
	s_paramsTime = paramsFileTime();
	s_draft = simParams();
}

static void applyDraft()
{
	simParams() = s_draft;
	simApplyParams();
}

void uiInit(GLFWwindow* window, const char* paramsPath)
{
	ImGui::CreateContext();
	ImPlot::CreateContext();
	ImGui::GetIO().IniFilename = nullptr; // windows open where the code puts them
	ImGui_ImplGlfw_InitForOther(window, true);
	renderImguiInit();

	s_paramsPath = paramsPath;
	// First run writes the defaults out so there's a file to edit.
	if (!std::filesystem::exists(s_paramsPath)) {
		std::filesystem::create_directories(std::filesystem::path(s_paramsPath).parent_path());
		simSaveParams(s_paramsPath.c_str());
	}
	loadParams("loaded");
}

void uiShutdown()
{
	renderImguiShutdown();
	ImGui_ImplGlfw_Shutdown();
	ImPlot::DestroyContext();
	ImGui::DestroyContext();
}

bool uiWantsKeyboard()
{
	return ImGui::GetIO().WantCaptureKeyboard;
}

static void record(float t)
{
	s_time[s_head] = t;
	for (int i = 0; i < kNumWheels; ++i) {
		const WheelTelemetry w = simWheelTelemetry(i);
		s_values[0][i][s_head] = w.loadN;
		s_values[1][i][s_head] = w.slipRatio;
		s_values[2][i][s_head] = w.slipAngleDeg;
		s_values[3][i][s_head] = w.groundTorqueNm;
	}
	s_head = (s_head + 1) % kHistory;
	s_count = std::min(s_count + 1, kHistory);
}

static void plot(const char* title, int channel, float t)
{
	if (!ImPlot::BeginPlot(title, ImVec2(-1, 120)))
		return;
	ImPlot::SetupAxes(nullptr, nullptr, ImPlotAxisFlags_NoTickLabels, ImPlotAxisFlags_AutoFit);
	ImPlot::SetupAxisLimits(ImAxis_X1, t - 10.0f, t, ImGuiCond_Always);
	// Once the ring is full, the oldest sample sits at s_head.
	ImPlotSpec spec;
	spec.Offset = s_count == kHistory ? s_head : 0;
	for (int i = 0; i < kNumWheels; ++i)
		ImPlot::PlotLine(kWheelNames[i], s_time, s_values[channel][i], s_count, spec);
	ImPlot::EndPlot();
}

static void telemetryWindow(float t)
{
	ImGui::SetNextWindowPos(ImVec2(10, 50), ImGuiCond_FirstUseEver);
	ImGui::SetNextWindowSize(ImVec2(420, ImGui::GetIO().DisplaySize.y - 60), ImGuiCond_FirstUseEver);
	if (!ImGui::Begin("Telemetry")) {
		ImGui::End();
		return;
	}
	if (ImGui::BeginTable("wheels", 6, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingStretchSame)) {
		for (const char* h : {"", "load N", "slip", "angle deg", "torque Nm", "travel m"})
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
		}
		ImGui::EndTable();
	}
	plot("Wheel load (N)", 0, t);
	plot("Slip ratio", 1, t);
	plot("Slip angle (deg)", 2, t);
	plot("Ground torque (Nm)", 3, t);
	ImGui::End();
}

static void paramsWindow()
{
	ImGui::SetNextWindowPos(ImVec2(ImGui::GetIO().DisplaySize.x - 370, 50), ImGuiCond_FirstUseEver);
	ImGui::SetNextWindowSize(ImVec2(360, 640), ImGuiCond_FirstUseEver);
	if (!ImGui::Begin("Params")) {
		ImGui::End();
		return;
	}
	bool changed = false;
	for (const ParamInfo& info : kParams)
		changed |= ImGui::SliderFloat(info.name, &(s_draft.*info.field), info.min, info.max, "%.4g",
			ImGuiSliderFlags_AlwaysClamp);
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
	for (const ParamInfo& info : kParams) {
		if (s_draft.*info.field != simParams().*info.field) {
			ImGui::TextDisabled("unapplied changes");
			break;
		}
	}
	ImGui::TextWrapped("%s", s_paramsMessage.c_str());
	ImGui::End();
}

void uiFrame(double simTime)
{
	// Hot reload: the file changed on disk, e.g. saved from an editor.
	// ponytail: polls mtime every frame; one stat() is cheap next to 16 ms.
	if (paramsFileTime() != s_paramsTime)
		loadParams("hot reloaded");

	const float t = float(simTime);
	record(t);

	ImGui_ImplGlfw_NewFrame();
	ImGui::NewFrame();
	if (ImGui::IsKeyPressed(ImGuiKey_F1, false))
		s_visible = !s_visible;
	if (s_visible) {
		telemetryWindow(t);
		paramsWindow();
	}
	ImGui::Render();
	renderImgui(ImGui::GetDrawData());
}
