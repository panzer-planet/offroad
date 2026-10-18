#include "story.h"
#include "departure.h"
#include "paths.h"
#include "render.h"
#include "sim.h"
#include "skinned.h"
#include "ui.h"
#include "world.h"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace
{
	constexpr float kPi = 3.14159265f;
	constexpr int kBudget = 4000; // rand to start with

	// The store's cameras, cheapest first: the trade-off is zoom and picture quality against money left for the road.
	const PhotoCamera kCameras[] = {
		{"Used phone", 900, 65.0f, 65.0f, 0.35f, "An old smartphone with a cracked corner. No zoom: get close."},
		{"Budget smartphone", 2200, 65.0f, 32.0f, 0.5f, "New, with 2x digital zoom. Fine in good light."},
		{"Used compact camera", 3400, 60.0f, 12.0f, 0.75f, "A second-hand digital compact with a 5x optical zoom. The best pictures here."},
	};
	constexpr int kCameraCount = int(sizeof(kCameras) / sizeof(kCameras[0]));

	// Where they stand on the counter (store coordinates: x across, z in from the door, y up from the floor).
	const float kItemPos[kCameraCount][3] = {{-1.6f, 1.0f, 1.0f}, {0.0f, 1.0f, 1.0f}, {1.6f, 1.0f, 1.0f}};

	// The store: 10 x 8 m round the origin, 3.2 m high, its door in the front wall (z = -4) facing the car park.
	constexpr float kHalfW = 5.0f, kHalfD = 4.0f, kHeight = 3.2f, kWall = 0.1f;
	constexpr float kDoorHalf = 0.5f, kDoorTop = 2.1f;
	const float kSpringbok[3] = {3.2f, 0.4f, -2.7f}; // on a plinth by the door, the tutorial's subject

	enum Step { kWalk, kBrowse, kBuy, kRaise, kShoot, kDone };
	const char* const kStepText[] = {
		"Welcome to Kaap Kamera. Walk with W A S D and look round with the mouse.",
		"Have a look at the cameras on the counter: walk up to one and look at it.",
		"You have R4,000 to your name. Press E to buy the camera you want; what's left is for the road.",
		"Hold the right mouse button to raise your camera. Scroll to zoom, if it has zoom.",
		"Click to take a photo. Try the springbok on display by the door.",
		"Nice. Your photos are kept in the photos folder. Walk to the door and press F to leave the store.",
	};

	struct Piece
	{
		Mesh mesh;
		float mtx[16];
		float opacity;
	};

	StoryStage s_stage = StoryStage::None;
	bool s_started;      // this stage's set-up done (after its map loaded)
	float s_time;        // s in this stage
	int s_budget = kBudget;
	int s_owned = -1;    // kCameras index, -1 none
	Step s_step = kWalk;
	float s_walked;      // m, for the first step
	float s_lastEye[3];
	bool s_haveLast;
	int s_focus = -1;    // the camera looked at
	std::string s_message; // a line under the prompt (can't afford, ...), for a few seconds
	float s_messageTime;
	bool s_nearDoor;
	float s_ground;      // the floor's height (the map's flat gravel)
	std::vector<Piece> s_pieces;
	std::vector<uint32_t> s_colliders;
	Mesh s_items[kCameraCount][3]; // per camera: body, a second part, a third (lens, stand)
	int s_itemParts[kCameraCount];
	SkinnedModel s_springbok;
	float s_black; // the cinematic's fade, for the overlay
	std::vector<float> s_springbokBones;
	float s_springbokMtx[16];

	void identity(float m[16])
	{
		std::fill(m, m + 16, 0.0f);
		m[0] = m[5] = m[10] = m[15] = 1.0f;
	}

	// A box from (x0, y0, z0) to (x1, y1, z1) in store coordinates, drawn; solid ones collide too.
	void box(float x0, float y0, float z0, float x1, float y1, float z1, uint32_t abgr, bool solid = true, float opacity = 1.0f)
	{
		Piece p{meshBox(0.5f * (x1 - x0), 0.5f * (y1 - y0), 0.5f * (z1 - z0), abgr), {}, opacity};
		identity(p.mtx);
		p.mtx[12] = 0.5f * (x0 + x1), p.mtx[13] = s_ground + 0.5f * (y0 + y1), p.mtx[14] = 0.5f * (z0 + z1);
		s_pieces.push_back(p);
		if (solid)
			s_colliders.push_back(simAddBox(p.mtx[12], p.mtx[14], 0.0f, 0.5f * (x1 - x0), 0.5f * (z1 - z0), s_ground + y0, y1 - y0));
	}

	// An invisible wall (the door's collider: it's drawn without one).
	void blocker(float x0, float z0, float x1, float z1)
	{
		s_colliders.push_back(simAddBox(0.5f * (x0 + x1), 0.5f * (z0 + z1), 0.0f, 0.5f * (x1 - x0), 0.5f * (z1 - z0), s_ground, kHeight));
	}

	void buildStore()
	{
		// The floor over the highest of the ground under it (the map's gravel has its bumps), so none shows through.
		s_ground = -1e9f;
		for (float x = -kHalfW; x <= kHalfW; x += 1.0f)
			for (float z = -kHalfD; z <= kHalfD; z += 1.0f)
				s_ground = std::max(s_ground, worldHeight(x, z));
		s_ground += 0.05f;
		const uint32_t floor = 0xffc8c8c4, wall = 0xffe6ecee, ceiling = 0xfff4f4f4, trim = 0xff3a4450, wood = 0xff2a4a6a;
		const uint32_t door = 0xff3c4a58, shelf = 0xff8a9aa6;
		box(-kHalfW, -0.1f, -kHalfD, kHalfW, 0.0f, kHalfD, floor);
		box(-kHalfW, kHeight, -kHalfD, kHalfW, kHeight + 0.1f, kHalfD, ceiling, false);
		box(-kHalfW, 0.0f, kHalfD - kWall, kHalfW, kHeight, kHalfD, wall);   // back
		box(-kHalfW, 0.0f, -kHalfD, -kHalfW + kWall, kHeight, kHalfD, wall); // left
		box(kHalfW - kWall, 0.0f, -kHalfD, kHalfW, kHeight, kHalfD, wall);   // right
		// The front: solid, the door in the middle (interior only: nothing outside is ever seen), an exit sign over it.
		const float fz0 = -kHalfD, fz1 = -kHalfD + kWall;
		box(-kHalfW, 0.0f, fz0, -kDoorHalf, kHeight, fz1, wall);
		box(kDoorHalf, 0.0f, fz0, kHalfW, kHeight, fz1, wall);
		box(-kDoorHalf, kDoorTop, fz0, kDoorHalf, kHeight, fz1, wall);
		box(-kDoorHalf, 0.0f, fz1, kDoorHalf, kDoorTop, fz1 + 0.04f, door);
		blocker(-kDoorHalf, fz0, kDoorHalf, fz1 + 0.04f);
		box(-0.3f, kDoorTop + 0.15f, fz1, 0.3f, kDoorTop + 0.4f, fz1 + 0.03f, 0xff30b030, false); // EXIT
		box(-0.35f, 1.0f, fz1 + 0.04f, -0.25f, 1.1f, fz1 + 0.08f, 0xffa0a0a0, false); // the handle
		box(-kDoorHalf - 0.06f, 0.0f, fz1, -kDoorHalf, kDoorTop + 0.06f, fz1 + 0.06f, trim, false); // its frame
		box(kDoorHalf, 0.0f, fz1, kDoorHalf + 0.06f, kDoorTop + 0.06f, fz1 + 0.06f, trim, false);
		box(-kDoorHalf - 0.06f, kDoorTop, fz1, kDoorHalf + 0.06f, kDoorTop + 0.06f, fz1 + 0.06f, trim, false);
		// The counter across the room, the cameras on it; shelves of boxes behind; posters on the side walls.
		box(-2.6f, 0.0f, 0.65f, 2.6f, 0.95f, 1.35f, wood);
		box(-2.65f, 0.95f, 0.6f, 2.65f, 1.0f, 1.4f, 0xff505860, false);
		for (int row = 0; row < 3; ++row) {
			const float y = 0.5f + 0.75f * float(row);
			box(-4.0f, y, 3.45f, 4.0f, y + 0.04f, kHalfD - kWall, shelf);
			for (int i = 0; i < 9; ++i) {
				const float x = -3.7f + 0.85f * float(i), h = 0.2f + 0.12f * float((i * 7 + row * 3) % 4);
				const uint32_t colours[] = {0xff2040c0, 0xff30a0e0, 0xff606060, 0xff2a7a2a, 0xffc06020};
				box(x, y + 0.04f, 3.55f, x + 0.5f, y + 0.04f + h, 3.85f, colours[(i + row) % 5], false);
			}
		}
		box(-kHalfW + kWall, 1.2f, -1.5f, -kHalfW + kWall + 0.02f, 2.4f, 0.5f, 0xff3080c0, false); // posters
		box(kHalfW - kWall - 0.02f, 1.2f, -0.5f, kHalfW - kWall, 2.4f, 1.5f, 0xff4a8a3a, false);
		box(kSpringbok[0] - 0.45f, 0.0f, kSpringbok[2] - 0.6f, kSpringbok[0] + 0.45f, kSpringbok[1], kSpringbok[2] + 0.6f, wood); // plinth

		// The cameras: two phones on stands and a compact with its lens towards the customer.
		s_items[0][0] = meshBox(0.036f, 0.074f, 0.005f, 0xff202428);
		s_items[0][1] = meshBox(0.05f, 0.012f, 0.04f, 0xff707880);
		s_itemParts[0] = 2;
		s_items[1][0] = meshBox(0.037f, 0.078f, 0.004f, 0xff6a3010);
		s_items[1][1] = meshBox(0.05f, 0.012f, 0.04f, 0xff707880);
		s_itemParts[1] = 2;
		s_items[2][0] = meshBox(0.056f, 0.034f, 0.02f, 0xffb0b0b0);
		s_items[2][1] = meshCylinder(0.022f, 0.016f, 0xff303030, 0xff202020, 0xff404040);
		s_items[2][2] = meshBox(0.012f, 0.004f, 0.008f, 0xff202020);
		s_itemParts[2] = 3;

		// The springbok on display, standing still: its idle clip's first frame.
		if (skinnedLoad((std::string(OFFROAD_ANIMAL_DIR) + "springbok.glb").c_str(), s_springbok)) {
			const PoseLayer pose{skinnedClip(s_springbok, "Idle"), 0.5f, 1.0f};
			skinnedPose(s_springbok, &pose, 1, -1, s_springbokBones);
			const float height = s_springbok.max[1] - s_springbok.min[1], scale = 1.1f / std::max(height, 1e-6f);
			const float cx = 0.5f * (s_springbok.min[0] + s_springbok.max[0]), cz = 0.5f * (s_springbok.min[2] + s_springbok.max[2]);
			// Turned side on to the room (its +z, the model's forward, to the store's -x), so it reads as a springbok.
			identity(s_springbokMtx);
			s_springbokMtx[0] = 0.0f, s_springbokMtx[2] = scale;
			s_springbokMtx[5] = scale;
			s_springbokMtx[8] = -scale, s_springbokMtx[10] = 0.0f;
			s_springbokMtx[12] = kSpringbok[0] + scale * cz;
			s_springbokMtx[13] = s_ground + kSpringbok[1] - scale * s_springbok.min[1];
			s_springbokMtx[14] = kSpringbok[2] - scale * cx;
		}
	}

	void destroyStore()
	{
		for (const Piece& p : s_pieces)
			meshDestroy(p.mesh);
		s_pieces.clear();
		for (uint32_t c : s_colliders)
			simRemoveStatic(c);
		s_colliders.clear();
		for (int i = 0; i < kCameraCount; ++i)
			for (int k = 0; k < s_itemParts[i]; ++k)
				meshDestroy(s_items[i][k]);
		std::fill(s_itemParts, s_itemParts + kCameraCount, 0);
		if (!s_springbok.parts.empty())
			skinnedDestroy(s_springbok);
	}

	void enter(StoryStage stage)
	{
		s_stage = stage;
		s_started = false;
		s_time = 0.0f;
	}

	void message(const char* text)
	{
		s_message = text;
		s_messageTime = 3.0f;
	}

	// Text centred at the top of the screen in a dark box.
	void banner(const char* id, float y, const char* text, float alpha = 1.0f)
	{
		const ImGuiIO& io = ImGui::GetIO();
		ImGui::SetNextWindowPos(ImVec2(0.5f * io.DisplaySize.x, y), ImGuiCond_Always, ImVec2(0.5f, 0.0f));
		ImGui::SetNextWindowSizeConstraints(ImVec2(0.0f, 0.0f), ImVec2(0.6f * io.DisplaySize.x, FLT_MAX));
		ImGui::SetNextWindowBgAlpha(0.6f * alpha);
		ImGui::PushStyleVar(ImGuiStyleVar_Alpha, alpha);
		ImGui::Begin(id, nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings
			| ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoFocusOnAppearing);
		ImGui::SetWindowFontScale(1.25f);
		ImGui::PushTextWrapPos(0.58f * io.DisplaySize.x);
		ImGui::TextUnformatted(text);
		ImGui::PopTextWrapPos();
		ImGui::End();
		ImGui::PopStyleVar();
	}

	// A full-screen black card with lines of text in the middle.
	void card(const char* title, const char* line, const char* hint)
	{
		const ImGuiIO& io = ImGui::GetIO();
		ImDrawList* dl = ImGui::GetForegroundDrawList();
		dl->AddRectFilled(ImVec2(0, 0), io.DisplaySize, IM_COL32(0, 0, 0, 255));
		ImFont* font = ImGui::GetFont();
		const float size = ImGui::GetFontSize();
		auto centred = [&](const char* text, float scale, float y, ImU32 colour) {
			const ImVec2 extent = font->CalcTextSizeA(size * scale, FLT_MAX, 0.0f, text);
			dl->AddText(font, size * scale, ImVec2(0.5f * (io.DisplaySize.x - extent.x), y), colour, text);
		};
		centred(title, 2.6f, 0.42f * io.DisplaySize.y, IM_COL32(235, 230, 220, 255));
		if (line)
			centred(line, 1.3f, 0.42f * io.DisplaySize.y + 3.2f * size, IM_COL32(170, 170, 170, 255));
		if (hint)
			centred(hint, 1.0f, 0.85f * io.DisplaySize.y, IM_COL32(120, 120, 120, 255));
	}
}

const PhotoCamera& photoDefaultCamera()
{
	return kCameras[kCameraCount - 1];
}

void storyStart()
{
	storyStop();
	s_budget = kBudget;
	s_owned = -1;
	s_step = kWalk;
	s_walked = 0.0f;
	s_haveLast = false;
	enter(StoryStage::Opening);
}

void storyStartLeaving()
{
	storyStart();
	s_owned = kCameraCount - 1;
	s_budget -= kCameras[s_owned].price;
	s_step = kDone;
	enter(StoryStage::Leaving);
}

void storyStop()
{
	destroyStore();
	s_stage = StoryStage::None;
}

StoryStage storyStage()
{
	return s_stage;
}

const char* storyMap()
{
	return s_stage == StoryStage::Leaving || s_stage == StoryStage::End ? "cape" : "store";
}

const char* storyVehicle()
{
	return "corolla";
}

bool storySpawn(float& x, float& z, float& headingDeg)
{
	if (s_stage != StoryStage::Leaving)
		return false;
	x = 15866.0f, z = 16493.0f, headingDeg = -27.0f; // the M5 northbound at the split for the flyover onto the N1
	return true;
}

int storyHour()
{
	return s_stage == StoryStage::Leaving || s_stage == StoryStage::End ? 18 : s_stage == StoryStage::None ? -1 : 11;
}

const PhotoCamera* storyCamera()
{
	return s_owned >= 0 ? &kCameras[s_owned] : nullptr;
}

StoryOutput storyUpdate(const StoryInput& in)
{
	StoryOutput out;
	if (s_stage == StoryStage::None || in.loading || std::strcmp(in.map, storyMap()) != 0)
		return out;
	if (!in.paused)
		s_time += in.dt;
	s_messageTime = std::max(0.0f, s_messageTime - in.dt);
	switch (s_stage) {
	case StoryStage::Opening:
	case StoryStage::Store: {
		out.hideVehicle = out.lockOnFoot = true;
		if (!s_started) {
			s_started = true;
			destroyStore();
			buildStore();
			out.startWalker = true;
			out.walkerX = 0.0f, out.walkerY = s_ground, out.walkerZ = -1.6f, out.walkerYaw = 0.0f; // a few steps in, facing the counter
		}
		if (s_stage == StoryStage::Opening) {
			out.freeze = true;
			if (in.skip && s_time > 0.3f)
				enter(StoryStage::Store), s_started = true;
			break;
		}
		if (s_haveLast)
			s_walked += std::hypot(in.eye[0] - s_lastEye[0], in.eye[2] - s_lastEye[2]);
		std::copy(in.eye, in.eye + 3, s_lastEye);
		s_haveLast = true;
		// The camera looked at: within reach and near the middle of the view.
		s_focus = -1;
		float best = std::cos(9.0f * kPi / 180.0f);
		for (int i = 0; i < kCameraCount; ++i) {
			const float d[3] = {kItemPos[i][0] - in.eye[0], s_ground + kItemPos[i][1] + 0.05f - in.eye[1], kItemPos[i][2] - in.eye[2]};
			const float len = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
			const float facing = (d[0] * in.look[0] + d[1] * in.look[1] + d[2] * in.look[2]) / std::max(len, 1e-3f);
			if (len < 2.6f && facing > best)
				best = facing, s_focus = i;
		}
		for (int i = 0; i < kCameraCount; ++i) {
			char price[32];
			std::snprintf(price, sizeof price, i == s_owned ? "sold" : "R%d", kCameras[i].price);
			const float at[3] = {kItemPos[i][0], s_ground + kItemPos[i][1] + 0.3f, kItemPos[i][2]};
			uiLabel(at, price, false);
		}
		if (in.use && s_focus >= 0) {
			const PhotoCamera& c = kCameras[s_focus];
			if (s_owned >= 0)
				message(s_owned == s_focus ? "That's yours now." : "You've got a camera already. Time to use it.");
			else if (c.price > s_budget)
				message("You can't afford that.");
			else {
				s_owned = s_focus;
				s_budget -= c.price;
				char text[128];
				std::snprintf(text, sizeof text, "Bought: %s. R%d left.", c.name, s_budget);
				message(text);
			}
		}
		// The tutorial's steps, each done by doing it.
		if (s_step == kWalk && s_walked > 1.5f)
			s_step = kBrowse;
		if (s_step == kBrowse && s_focus >= 0)
			s_step = kBuy;
		if (s_step <= kBuy && s_owned >= 0)
			s_step = kRaise;
		if (s_step == kRaise && in.raised)
			s_step = kShoot;
		if (s_step >= kRaise && s_step <= kShoot && in.photoTaken)
			s_step = kDone;
		// The door: F there leaves, once the tutorial's done.
		s_nearDoor = std::hypot(in.eye[0], in.eye[2] + kHalfD) < 1.4f;
		if (in.exit && s_nearDoor) {
			if (s_step == kDone) {
				enter(StoryStage::Leaving);
				out.reload = true;
			} else {
				message(s_owned < 0 ? "Buy a camera first." : "Take a photo first.");
			}
		}
		break;
	}
	case StoryStage::Leaving:
		out.letterbox = true;
		if (!s_started) {
			// Already driving when the picture comes up (65: the autopilot takes the flyover's ramp at 40, and it shouldn't
			// stand on the brakes in the first shot), the autopilot taking it over the flyover onto the N1 and on towards Paarl.
			s_started = true;
			simLaunch(65.0f / 3.6f);
			departureStart();
			out.driveTo = true;
			out.driveX = -15555.0f, out.driveZ = 28678.0f;
		}
		if (departureTime() >= departureLength() || (in.skip && s_time > 1.0f))
			enter(StoryStage::End);
		break;
	case StoryStage::End:
		out.letterbox = true; // a cutscene's card: no HUD over it
		if (s_time > 4.0f || (in.skip && s_time > 0.5f)) {
			storyStop();
			out.toTitle = true;
		}
		break;
	case StoryStage::None:
		break;
	}
	return out;
}

void storyUnload()
{
	s_colliders.clear(); // gone with the world
	destroyStore();
	s_started = false;
}

bool storyShot(float dt, DepartureView& view)
{
	if (s_stage != StoryStage::Leaving || !s_started)
		return false;
	view = departureFrame(dt);
	s_black = view.black;
	return true;
}

void storyDraw()
{
	if (s_stage != StoryStage::Opening && s_stage != StoryStage::Store)
		return;
	// No shadows indoors: under the roof everything would sit in the dark (there are no lamps yet).
	for (int pass = 0; pass < 2; ++pass) // see-through pieces after the solid ones (none yet)
		for (const Piece& p : s_pieces)
			if ((p.opacity < 1.0f) == (pass == 1))
				meshDraw(p.mesh, p.mtx, p.opacity, 0.0f, 0);
	for (int i = 0; i < kCameraCount; ++i) {
		if (i == s_owned || s_itemParts[i] == 0)
			continue; // in the player's hands now
		float m[16];
		identity(m);
		m[12] = kItemPos[i][0], m[14] = kItemPos[i][2];
		if (i < 2) { // a phone upright on its stand
			m[13] = s_ground + kItemPos[i][1] + 0.012f;
			meshDraw(s_items[i][1], m, 1.0f, 0.0f, 0);
			m[13] += 0.012f + 0.074f;
			meshDraw(s_items[i][0], m, 1.0f, 0.0f, 0);
		} else { // the compact, its lens (the cylinder's axis turned to z) towards the customer
			m[13] = s_ground + kItemPos[i][1] + 0.034f;
			meshDraw(s_items[i][0], m, 1.0f, 0.0f, 0);
			float lens[16];
			identity(lens);
			lens[0] = 0.0f, lens[2] = -1.0f, lens[8] = 1.0f, lens[10] = 0.0f;
			lens[12] = m[12], lens[13] = m[13], lens[14] = m[14] - 0.02f - 0.016f;
			meshDraw(s_items[i][1], lens, 1.0f, 0.0f, 0);
			m[13] += 0.034f + 0.004f, m[12] += 0.03f;
			meshDraw(s_items[i][2], m, 1.0f, 0.0f, 0);
		}
	}
	if (!s_springbok.parts.empty())
		skinnedDraw(s_springbok, s_springbokMtx, s_springbokBones, 0);
}

void storyOverlay()
{
	const ImGuiIO& io = ImGui::GetIO();
	switch (s_stage) {
	case StoryStage::Opening:
		card("BUSH PHOTOGRAPHER", "[ the opening cutscene goes here ]", "Space to continue");
		break;
	case StoryStage::Store: {
		banner("##step", 20.0f, kStepText[s_step]);
		char money[32];
		std::snprintf(money, sizeof money, "R%d", s_budget);
		ImDrawList* dl = ImGui::GetForegroundDrawList();
		const float size = 1.6f * ImGui::GetFontSize();
		const ImVec2 extent = ImGui::GetFont()->CalcTextSizeA(size, FLT_MAX, 0.0f, money);
		dl->AddText(ImGui::GetFont(), size, ImVec2(io.DisplaySize.x - extent.x - 24.0f, 20.0f), IM_COL32(240, 220, 120, 255), money);
		std::string prompt;
		if (s_focus >= 0 && s_focus != s_owned) {
			const PhotoCamera& c = kCameras[s_focus];
			char text[256];
			std::snprintf(text, sizeof text, "%s  R%d\n%s\n%s", c.name, c.price, c.blurb, s_owned < 0 ? "E: buy" : "");
			prompt = text;
		} else if (s_nearDoor) {
			prompt = s_step == kDone ? "F: leave the store" : "The door. Buy a camera and take a photo first.";
		}
		if (!prompt.empty())
			banner("##prompt", 0.68f * io.DisplaySize.y, prompt.c_str());
		if (s_messageTime > 0.0f)
			banner("##message", 0.8f * io.DisplaySize.y, s_message.c_str(), std::min(1.0f, s_messageTime));
		break;
	}
	case StoryStage::Leaving: {
		// 2.39:1, the fades, and the titles in Cinzel: the game's name over the road ahead, the chapter's over the crane.
		ImDrawList* dl = ImGui::GetForegroundDrawList();
		const float w = io.DisplaySize.x, h = io.DisplaySize.y, bar = std::max(0.0f, 0.5f * (h - w / 2.39f));
		if (s_black > 0.0f)
			dl->AddRectFilled(ImVec2(0, 0), io.DisplaySize, IM_COL32(0, 0, 0, int(255.0f * std::min(s_black, 1.0f))));
		dl->AddRectFilled(ImVec2(0, 0), ImVec2(w, bar), IM_COL32(0, 0, 0, 255));
		dl->AddRectFilled(ImVec2(0, h - bar), io.DisplaySize, IM_COL32(0, 0, 0, 255));
		ImFont* font = uiTitleFont() ? uiTitleFont() : ImGui::GetFont();
		const float t = departureTime();
		auto title = [&](const char* text, float from, float to, float size, float y) {
			const float alpha = std::clamp((t - from) / 1.5f, 0.0f, 1.0f) * std::clamp((to - t) / 1.2f, 0.0f, 1.0f);
			if (alpha <= 0.0f)
				return;
			ImVec2 extent = font->CalcTextSizeA(size, FLT_MAX, 0.0f, text);
			if (extent.x > 0.86f * w) { // no wider than the screen, with a margin (a narrow window)
				size *= 0.86f * w / extent.x;
				extent = font->CalcTextSizeA(size, FLT_MAX, 0.0f, text);
			}
			const ImVec2 at(0.5f * (w - extent.x), y - 0.5f * extent.y);
			dl->AddText(font, size, ImVec2(at.x + 2.0f, at.y + 2.0f), IM_COL32(0, 0, 0, int(110.0f * alpha)), text); // a soft lift
			dl->AddText(font, size, at, IM_COL32(244, 236, 220, int(255.0f * alpha)), text);
		};
		title("B U S H   P H O T O G R A P H E R", 18.5f, 23.5f, 0.11f * h, 0.42f * h);
		title("The Adventure Begins", 40.5f, 46.0f, 0.065f * h, 0.36f * h);
		break;
	}
	case StoryStage::End:
		card("To be continued", "Chapter 1 is on its way.", nullptr);
		break;
	case StoryStage::None:
		break;
	}
}
