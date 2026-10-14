#include "proving.h"
#include "json.h"
#include "sim.h"
#include "world.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <sstream>

namespace
{
	constexpr float kPi = 3.14159265f;
	constexpr float kTexMetres = 2.5f;   // one repeat of the concrete texture
	constexpr float kPanelHold = 8.0f;   // s the last station's panel stays up after leaving it

	float smoothstep(float e0, float e1, float x)
	{
		const float t = std::clamp((x - e0) / (e1 - e0), 0.0f, 1.0f);
		return t * t * (3.0f - 2.0f * t);
	}

	// Where an obstacle sits: origin on the ground, unit forward (heading from +Z towards +X);
	// u is metres to the left, v metres forward, as the truck sees it driving in.
	struct Frame
	{
		float x, z, fx, fz;
		void world(float u, float v, float& wx, float& wz) const
		{
			wx = x + fz * u + fx * v;
			wz = z - fx * u + fz * v;
		}
	};

	Frame frameOf(const Json& j)
	{
		const float heading = j["heading"].num() * kPi / 180.0f;
		return {j["pos"][0].num(), j["pos"][1].num(), std::sin(heading), std::cos(heading)};
	}

	uint32_t colourOf(const Json& j, uint32_t fallback)
	{
		struct Named { const char* name; uint32_t abgr; };
		static const Named kColours[] = {{"yellow", 0xff1ad4ffu}, {"white", 0xffe6e6e6u}, {"red", 0xff2828d2u},
			{"green", 0xff3caa28u}, {"orange", 0xff1a8cffu}, {"black", 0xff202020u}, {"blue", 0xffc06020u}};
		for (const Named& c : kColours)
			if (j.is(c.name))
				return c.abgr;
		return fallback;
	}

	struct Station
	{
		std::string name, readout, hint;
		float x, z, fx, fz, length, width;
		float rampDeg; // rti: the ramp's angle
		float startX, startZ; // where keys 1-9 drop the truck
		float lastTime = -1.0f; // s from the start gate to the end gate, last time through
	};

	// What the truck did in the current station, reset on entering it.
	struct Readout
	{
		float maxArticulation[2], maxTwist, maxFrameTwist, maxRoll, maxPitch, maxSinkage;
		int maxOff, chassisTouches, axleTouches;
		float rti, rtiBest, rtiScore; // live, best with four wheels down, frozen when a wheel lifted
		bool rtiLocked;
	};
}

static ProvingGeometry s_geo[kProvingMaterials];
static std::vector<ProvingRock> s_rocks;
static std::vector<ProvingLabel> s_labels;
static std::vector<Station> s_stations;
static std::vector<uint32_t> s_bodies;
static int s_station = -1, s_shown = -1; // the one the truck is in; the one on the panel
static double s_enterTime, s_leaveTime, s_now, s_warnUntil;
static Readout s_r;
static int s_lastChassis, s_lastAxle;
static double s_chassisAt = -1e9, s_axleAt = -1e9; // last step each was touching
static std::string s_panel, s_warning, s_warnText;
static ProvingElk s_elk;
static int s_elkStation = -1;
static ProvingGeometry s_cone;
static float s_lastVel[3], s_latG; // the body's velocity last step; lateral g, smoothed
static float s_elkV; // m down the elk course last step

constexpr float kConeHeight = 0.75f, kConeBase = 0.38f, kConeMass = 1.0f; // tall enough that the body tub (0.64 m up) catches it

static uint32_t vertex(ProvingGeometry& g, const float p[3], const float n[3], float s, float t, uint32_t abgr)
{
	g.verts.push_back({p[0], p[1], p[2], n[0], n[1], n[2], s, t, abgr});
	return uint32_t(g.verts.size() - 1);
}

// Cross product of b - a and c - a: the face normal, its length twice the area.
static void faceNormal(const ProvingVertex& a, const ProvingVertex& b, const ProvingVertex& c, float n[3])
{
	const float e1[3] = {b.x - a.x, b.y - a.y, b.z - a.z}, e2[3] = {c.x - a.x, c.y - a.y, c.z - a.z};
	n[0] = e1[1] * e2[2] - e1[2] * e2[1];
	n[1] = e1[2] * e2[0] - e1[0] * e2[2];
	n[2] = e1[0] * e2[1] - e1[1] * e2[0];
}

// A triangle wound counter-clockwise seen from the side `out` points to (render and Jolt agree on
// that). Slivers are dropped: they come from the doubled rows at the profile's kinks.
static void triangle(ProvingGeometry& g, uint32_t a, uint32_t b, uint32_t c, const float out[3])
{
	float n[3];
	faceNormal(g.verts[a], g.verts[b], g.verts[c], n);
	const float dot = n[0] * out[0] + n[1] * out[1] + n[2] * out[2];
	if (n[0] * n[0] + n[1] * n[1] + n[2] * n[2] < 1e-10f)
		return;
	if (dot < 0.0f)
		std::swap(b, c);
	g.indices.insert(g.indices.end(), {a, b, c});
}

// Flat quad, corners in order around it.
static void quad(ProvingGeometry& g, const float p[4][3], const float n[3], const float st[4][2], uint32_t abgr)
{
	uint32_t v[4];
	for (int i = 0; i < 4; ++i)
		v[i] = vertex(g, p[i], n, st[i][0], st[i][1], abgr);
	triangle(g, v[0], v[1], v[2], n);
	triangle(g, v[0], v[2], v[3], n);
}

// A box centred on the frame's origin: w across, l along, from y0 up h. No bottom face.
static void box(ProvingGeometry& g, const Frame& f, float w, float h, float l, float y0, uint32_t abgr)
{
	const float half[3] = {0.5f * w, 0.5f * h, 0.5f * l}, centre[3] = {0.0f, y0 + 0.5f * h, 0.0f};
	const float dirs[3][3] = {{f.fz, 0.0f, -f.fx}, {0.0f, 1.0f, 0.0f}, {f.fx, 0.0f, f.fz}}; // u, y, v in world
	static const float kCorners[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
	for (int axis = 0; axis < 3; ++axis)
		for (float sign : {1.0f, -1.0f}) {
			if (axis == 1 && sign < 0.0f)
				continue;
			const int a1 = (axis + 1) % 3, a2 = (axis + 2) % 3;
			float p[4][3], st[4][2];
			for (int c = 0; c < 4; ++c) {
				float local[3];
				local[axis] = centre[axis] + sign * half[axis];
				local[a1] = centre[a1] + kCorners[c][0] * half[a1];
				local[a2] = centre[a2] + kCorners[c][1] * half[a2];
				f.world(local[0], local[2], p[c][0], p[c][2]);
				p[c][1] = local[1];
				st[c][0] = local[a1] / kTexMetres;
				st[c][1] = local[a2] / kTexMetres;
			}
			const float n[3] = {sign * dirs[axis][0], sign * dirs[axis][1], sign * dirs[axis][2]};
			quad(g, p, n, st, abgr);
		}
}

// A log lying across the lane at the frame's origin, sunk a little into the ground.
static void log(ProvingGeometry& g, const Frame& f, float diameter, float length, float sink)
{
	constexpr int kSegments = 16;
	const float r = 0.5f * diameter, yc = r - sink;
	const float left[3] = {f.fz, 0.0f, -f.fx};
	const uint32_t base = uint32_t(g.verts.size());
	for (int k = 0; k <= kSegments; ++k) {
		const float a = 2.0f * kPi * float(k) / kSegments;
		const float n[3] = {f.fx * std::sin(a), std::cos(a), f.fz * std::sin(a)};
		for (float u : {-0.5f * length, 0.5f * length}) {
			float p[3];
			f.world(u, r * std::sin(a), p[0], p[2]);
			p[1] = yc + r * std::cos(a);
			vertex(g, p, n, a * r / 0.8f, u / 0.8f, 0); // bark grain runs along the log
		}
	}
	for (int k = 0; k < kSegments; ++k) {
		const uint32_t a = base + 2 * k, b = a + 1, c = a + 3, d = a + 2;
		const ProvingVertex& va = g.verts[a];
		float out[3] = {va.nx, va.ny, va.nz};
		triangle(g, a, b, c, out);
		triangle(g, a, c, d, out);
	}
	for (float side : {-1.0f, 1.0f}) { // end caps
		const float n[3] = {side * left[0], 0.0f, side * left[2]};
		float centre[3];
		f.world(side * 0.5f * length, 0.0f, centre[0], centre[2]);
		centre[1] = yc;
		const uint32_t hub = vertex(g, centre, n, 0.0f, 0.0f, 0);
		uint32_t prev = 0;
		for (int k = 0; k <= kSegments; ++k) {
			const float a = 2.0f * kPi * float(k) / kSegments;
			float p[3];
			f.world(side * 0.5f * length, r * std::sin(a), p[0], p[2]);
			p[1] = yc + r * std::cos(a);
			const uint32_t v = vertex(g, p, n, 0.3f * std::sin(a), 0.3f * std::cos(a), 0);
			if (k > 0)
				triangle(g, hub, prev, v, n);
			prev = v;
		}
	}
}

// A surface over the frame's grid (us across, vs along, both ascending; a repeated v makes a crisp
// kink), h(u, v) on top, with walls down into the ground on all four sides.
static void deck(ProvingGeometry& g, const Frame& f, const std::vector<float>& us, const std::vector<float>& vs,
	const std::function<float(float, float)>& h)
{
	const int nu = int(us.size()), nv = int(vs.size());
	const uint32_t base = uint32_t(g.verts.size());
	float arc = 0.0f; // along the surface at the centre, so the texture doesn't stretch up a ramp
	for (int j = 0; j < nv; ++j) {
		if (j > 0)
			arc += std::hypot(vs[j] - vs[j - 1], h(0.0f, vs[j]) - h(0.0f, vs[j - 1]));
		for (int i = 0; i < nu; ++i) {
			float p[3];
			f.world(us[i], vs[j], p[0], p[2]);
			p[1] = h(us[i], vs[j]);
			const float n[3] = {0.0f, 0.0f, 0.0f};
			vertex(g, p, n, us[i] / kTexMetres, arc / kTexMetres, 0);
		}
	}
	// Area-weighted face normals; the zero-area cells at doubled rows add nothing, so kinks stay sharp.
	const float up[3] = {0.0f, 1.0f, 0.0f};
	for (int j = 0; j + 1 < nv; ++j)
		for (int i = 0; i + 1 < nu; ++i) {
			const uint32_t a = base + uint32_t(j * nu + i), b = a + 1, c = a + uint32_t(nu) + 1, d = a + uint32_t(nu);
			const uint32_t tris[2][3] = {{a, d, c}, {a, c, b}};
			for (const auto& t : tris) {
				const size_t first = g.indices.size();
				triangle(g, t[0], t[1], t[2], up);
				if (g.indices.size() == first)
					continue;
				float n[3];
				faceNormal(g.verts[g.indices[first]], g.verts[g.indices[first + 1]], g.verts[g.indices[first + 2]], n);
				for (int k = 0; k < 3; ++k) {
					ProvingVertex& v = g.verts[g.indices[first + size_t(k)]];
					v.nx += n[0];
					v.ny += n[1];
					v.nz += n[2];
				}
			}
		}
	for (size_t k = base; k < g.verts.size(); ++k) {
		ProvingVertex& v = g.verts[k];
		const float len = std::max(std::sqrt(v.nx * v.nx + v.ny * v.ny + v.nz * v.nz), 1e-9f);
		v.nx /= len;
		v.ny /= len;
		v.nz /= len;
	}
	// Walls: each edge's samples, from the top down to just under the ground.
	auto wall = [&](bool alongV, int fixed, float outSign) {
		const int n = alongV ? nv : nu;
		const float* dir = nullptr;
		const float left[3] = {f.fz, 0.0f, -f.fx}, fwd[3] = {f.fx, 0.0f, f.fz};
		dir = alongV ? left : fwd;
		const float out[3] = {outSign * dir[0], 0.0f, outSign * dir[2]};
		float top = 0.0f;
		for (int k = 0; k < n; ++k)
			top = std::max(top, alongV ? h(us[fixed], vs[k]) : h(us[k], vs[fixed]));
		if (top < 0.02f)
			return;
		float along = 0.0f;
		for (int k = 0; k + 1 < n; ++k) {
			float p[4][3], st[4][2];
			const float u0 = alongV ? us[fixed] : us[k], v0 = alongV ? vs[k] : vs[fixed];
			const float u1 = alongV ? us[fixed] : us[k + 1], v1 = alongV ? vs[k + 1] : vs[fixed];
			const float step = std::hypot(u1 - u0, v1 - v0);
			if (step < 1e-4f)
				continue;
			f.world(u0, v0, p[0][0], p[0][2]);
			f.world(u1, v1, p[1][0], p[1][2]);
			f.world(u1, v1, p[2][0], p[2][2]);
			f.world(u0, v0, p[3][0], p[3][2]);
			p[0][1] = p[1][1] = -0.3f;
			p[2][1] = h(u1, v1);
			p[3][1] = h(u0, v0);
			const float s[4] = {along, along + step, along + step, along};
			for (int c = 0; c < 4; ++c) {
				st[c][0] = s[c] / kTexMetres;
				st[c][1] = p[c][1] / kTexMetres;
			}
			along += step;
			quad(g, p, out, st, 0);
		}
	};
	wall(true, nu - 1, 1.0f);
	wall(true, 0, -1.0f);
	wall(false, 0, -1.0f);
	wall(false, nv - 1, 1.0f);
}

// Ascending samples from 0 to length every step (none if step <= 0), plus the breakpoints, the
// inner ones doubled so the deck gets a crisp kink there.
static std::vector<float> samples(float length, float step, const std::vector<float>& breaks)
{
	std::vector<float> out;
	if (step > 0.0f)
		for (int k = 0, n = int(std::ceil(length / step)); k < n; ++k) {
			const float v = length * float(k) / float(n);
			bool nearBreak = false;
			for (float b : breaks)
				nearBreak |= std::abs(v - b) < 0.3f * step;
			if (!nearBreak)
				out.push_back(v);
		}
	for (size_t k = 0; k < breaks.size(); ++k) {
		out.push_back(breaks[k]);
		if (k > 0 && k + 1 < breaks.size())
			out.push_back(breaks[k]);
	}
	std::sort(out.begin(), out.end());
	return out;
}

// A concrete deck: a profile of [angle, run] segments along the lane, optionally banked sideways
// (side slopes, eased in and out over bankRamp) and with an axle-twister pattern on top.
static void buildDeck(const Json& j, const Frame& f)
{
	const float width = j["width"].num(4.0f);
	std::vector<float> pv{0.0f}, ph{j["base"].num(0.0f)};
	for (const Json& seg : j["profile"].items) {
		const float run = seg[1].num(1.0f);
		ph.push_back(ph.back() + run * std::tan(seg[0].num() * kPi / 180.0f));
		pv.push_back(pv.back() + run);
	}
	const float length = pv.back();
	const float bank = std::tan(j["bank"].num() * kPi / 180.0f), bankRamp = j["bankRamp"].num(6.0f);
	// The twister is built for the Defender 110's wheelbase and track, whatever drives on it.
	constexpr float kTwisterWheelbase = 2.794f, kTwisterTrack = 1.486f;
	const float amp = j["twist"][0].num(), from = j["twist"][1].num(), to = from + j["twist"][2].num() * 2.0f * kTwisterWheelbase;
	auto profile = [&](float v) {
		size_t k = 1;
		while (k + 1 < pv.size() && pv[k] < v)
			++k;
		const float t = std::clamp((v - pv[k - 1]) / std::max(pv[k] - pv[k - 1], 1e-6f), 0.0f, 1.0f);
		return ph[k - 1] + t * (ph[k] - ph[k - 1]);
	};
	// Twister: the wheel lines (u = +-track / 2) go up and down in antiphase, a wheelbase per half
	// wave, so diagonally opposite wheels are on humps while the other two are in the pits.
	auto h = [&](float u, float v) {
		float y = profile(v);
		if (bank != 0.0f)
			y += bank * (u + 0.5f * width) * smoothstep(0.0f, bankRamp, v) * smoothstep(0.0f, bankRamp, length - v);
		if (amp != 0.0f && v > from && v < to)
			y += amp * std::sin(kPi * std::clamp(u, -0.5f * kTwisterTrack, 0.5f * kTwisterTrack) / kTwisterTrack) * std::cos(kPi * (v - from) / kTwisterWheelbase)
				* smoothstep(0.0f, 0.5f * kTwisterWheelbase, v - from) * smoothstep(0.0f, 0.5f * kTwisterWheelbase, to - v);
		return y;
	};
	const bool curved = amp != 0.0f || bank != 0.0f;
	const std::vector<float> vs = samples(length, amp != 0.0f ? 0.2f : bank != 0.0f ? 0.5f : 0.0f, pv);
	const std::vector<float> us = samples(width, curved ? 0.25f : 0.0f, {0.0f, width});
	std::vector<float> centred(us);
	for (float& u : centred)
		u -= 0.5f * width;
	deck(s_geo[kConcrete], f, centred, vs, h);
	// Painted stripes across the deck, [v0, v1] (stop lines, ramp edges).
	for (const Json& s : j["stripes"].items) {
		const float v0 = s[0].num(), v1 = s[1].num();
		ProvingGeometry& paint = s_geo[kPaint];
		for (size_t i = 0; i + 1 < centred.size(); ++i) {
			float p[4][3];
			const float corners[4][2] = {{centred[i], v0}, {centred[i + 1], v0}, {centred[i + 1], v1}, {centred[i], v1}};
			for (int c = 0; c < 4; ++c) {
				f.world(corners[c][0], corners[c][1], p[c][0], p[c][2]);
				p[c][1] = h(corners[c][0], corners[c][1]) + 0.012f;
			}
			ProvingVertex a{p[0][0], p[0][1], p[0][2]}, b{p[1][0], p[1][1], p[1][2]}, c{p[2][0], p[2][1], p[2][2]};
			float n[3];
			faceNormal(a, b, c, n);
			const float len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
			const float sign = n[1] < 0.0f ? -1.0f : 1.0f;
			for (float& x : n)
				x *= sign / len;
			const float st[4][2] = {};
			quad(paint, p, n, st, colourOf(s[2], 0xff1ad4ffu));
		}
	}
	if (j["label"].type == Json::kString) {
		ProvingLabel label{{}, j["label"].str(), false};
		f.world(0.0f, -1.0f, label.pos[0], label.pos[2]);
		label.pos[1] = h(0.0f, 0.0f) + 2.2f;
		s_labels.push_back(label);
	}
}

// Start and end gates (green and red banded posts) and a sign board beside the start.
static void buildStationMarkers(const Station& st, int number)
{
	ProvingGeometry& paint = s_geo[kPaint];
	const Frame f{st.x, st.z, st.fx, st.fz};
	for (int end = 0; end < 2; ++end)
		for (float side : {-1.0f, 1.0f}) {
			Frame post = f;
			f.world(side * 0.5f * st.width, end ? st.length : 0.0f, post.x, post.z);
			for (int band = 0; band < 5; ++band)
				box(paint, post, 0.16f, 0.45f, 0.16f, 0.45f * float(band),
					band % 2 ? 0xffe6e6e6u : end ? 0xff2828d2u : 0xff3caa28u);
		}
	Frame sign = f;
	f.world(0.5f * st.width + 2.5f, -1.0f, sign.x, sign.z);
	box(paint, sign, 2.8f, 1.5f, 0.06f, 1.0f, 0xff202020u);
	Frame face = sign;
	f.world(0.5f * st.width + 2.5f, -1.04f, face.x, face.z);
	box(paint, face, 2.6f, 1.3f, 0.06f, 1.1f, 0xff1ad4ffu);
	for (float side : {-1.0f, 1.0f}) {
		Frame leg = sign;
		f.world(0.5f * st.width + 2.5f + side * 1.1f, -0.96f, leg.x, leg.z);
		box(paint, leg, 0.1f, 1.0f, 0.1f, 0.0f, 0xff606060u);
	}
	ProvingLabel label{{}, std::to_string(number) + "  " + st.name, true, {-st.fx, -st.fz}};
	f.world(0.5f * st.width + 2.5f, -1.2f, label.pos[0], label.pos[2]);
	label.pos[1] = 1.75f;
	s_labels.push_back(label);
}

// One cone, base at the origin: a square foot and an orange frustum with a white band.
static void buildCone()
{
	box(s_cone, {0.0f, 0.0f, 0.0f, 1.0f}, kConeBase, 0.03f, kConeBase, 0.0f, 0xff202020u);
	constexpr int kSegments = 12;
	const float rings[][2] = {{0.03f, 0.16f}, {0.4f, 0.11f}, {0.4f, 0.11f}, {0.55f, 0.085f}, {0.55f, 0.085f}, {kConeHeight, 0.025f}};
	for (int r = 0; r + 1 < 6; r += 2) {
		const uint32_t abgr = r == 2 ? 0xffe6e6e6u : 0xff1a8cffu;
		const float y0 = rings[r][0], r0 = rings[r][1], y1 = rings[r + 1][0], r1 = rings[r + 1][1];
		const float slope = (r0 - r1) / (y1 - y0);
		for (int k = 0; k < kSegments; ++k) {
			const float a0 = 2.0f * kPi * float(k) / kSegments, a1 = 2.0f * kPi * float(k + 1) / kSegments;
			const float p[4][3] = {{r0 * std::sin(a0), y0, r0 * std::cos(a0)}, {r0 * std::sin(a1), y0, r0 * std::cos(a1)},
				{r1 * std::sin(a1), y1, r1 * std::cos(a1)}, {r1 * std::sin(a0), y1, r1 * std::cos(a0)}};
			const float am = 0.5f * (a0 + a1), len = std::sqrt(1.0f + slope * slope);
			const float n[3] = {std::sin(am) / len, slope / len, std::cos(am) / len}, st[4][2] = {};
			quad(s_cone, p, n, st, abgr);
		}
	}
}

// ISO 3888-2 for a vehicle width W (the body box: the 110 is 1.79 m without mirrors):
//   lane 1: 12 m long, 1.1 W + 0.25 wide; 13.5 m gap;
//   lane 2: 11 m, W + 1 wide, 1 m to the left of lane 1 (its right edge 1 m past lane 1's left one); 12.5 m gap;
//   lane 3: 12 m, 1.3 W + 0.25 wide but at least 3 m, its right edge in line with lane 1's.
// From memory of the standard's figure: the 3 m floor and lane 3's right-edge alignment are the parts
// I'm least sure of (some write the floor as a cap; it only matters for W < 2.12 m, i.e. here).
// Five cones down each side of each lane, as the figure draws them.
static void buildElk(const Station& st)
{
	const float w = 2.0f * simParams().halfExtents[0];
	const float w1 = 1.1f * w + 0.25f, w2 = w + 1.0f, w3 = std::max(1.3f * w + 0.25f, 3.0f);
	const float right[3] = {-0.5f * w1, 0.5f * w1 + 1.0f, -0.5f * w1}, width[3] = {w1, w2, w3};
	const float from[3] = {0.0f, 25.5f, 49.0f}, length[3] = {12.0f, 11.0f, 12.0f};
	s_elk = {};
	const Frame f{st.x, st.z, st.fx, st.fz};
	f.world(0.0f, kElkLead, s_elk.x, s_elk.z);
	s_elk.fx = st.fx;
	s_elk.fz = st.fz;
	for (int l = 0; l < 3; ++l) {
		s_elk.lanes[l][0] = from[l];
		s_elk.lanes[l][1] = from[l] + length[l];
		s_elk.lanes[l][2] = right[l] + 0.5f * width[l];
		s_elk.lanes[l][3] = width[l];
		for (int k = 0; k < 5; ++k)
			for (float u : {right[l] - 0.5f * kConeBase, right[l] + width[l] + 0.5f * kConeBase}) { // the width is the gap between them
				float x, z;
				f.world(u, kElkLead + from[l] + length[l] * float(k) / 4.0f, x, z);
				s_elk.coneXz.insert(s_elk.coneXz.end(), {x, z});
			}
	}
	char text[64];
	std::snprintf(text, sizeof(text), "LIFT OFF  lane %.2f m", w1);
	ProvingLabel label{{}, text, false};
	f.world(0.0f, kElkLead - 1.0f, label.pos[0], label.pos[2]);
	label.pos[1] = 2.2f;
	s_labels.push_back(label);
}

// Every cone back on its spot, standing.
static void standCones()
{
	for (uint32_t c : s_elk.cones)
		simRemoveStatic(c);
	s_elk.cones.clear();
	for (size_t i = 0; i < s_elk.coneXz.size(); i += 2)
		s_elk.cones.push_back(simAddCone(s_elk.coneXz[i], s_elk.coneXz[i + 1], kConeHeight, kConeBase, kConeMass));
}

bool provingInit(const char* file)
{
	provingShutdown();
	std::ifstream in(file);
	std::stringstream buffer;
	buffer << in.rdbuf();
	const Json json = Json::parse(buffer.str());
	if (json.type != Json::kObject) {
		std::fprintf(stderr, "can't read %s\n", file);
		return false;
	}
	buildCone();
	for (const Json& j : json["stations"].items) {
		Station st;
		st.name = j["name"].str();
		st.readout = j["readout"].str();
		st.hint = j["hint"].str();
		std::replace(st.hint.begin(), st.hint.end(), '|', '\n'); // json.h has no escapes
		st.x = j["from"][0].num();
		st.z = j["from"][1].num();
		const float dx = j["to"][0].num() - st.x, dz = j["to"][1].num() - st.z;
		st.length = std::max(std::hypot(dx, dz), 1.0f);
		st.fx = dx / st.length;
		st.fz = dz / st.length;
		st.width = j["width"].num(10.0f);
		st.rampDeg = j["rampDeg"].num(20.0f);
		st.startX = j["start"][0].num(st.x - 8.0f * st.fx);
		st.startZ = j["start"][1].num(st.z - 8.0f * st.fz);
		s_stations.push_back(st);
		buildStationMarkers(st, int(s_stations.size()));
		if (st.readout == "elk" && s_elkStation < 0) {
			s_elkStation = int(s_stations.size()) - 1;
			buildElk(st);
			standCones();
		}
	}
	for (const Json& j : json["obstacles"].items) {
		const Frame f = frameOf(j);
		if (j["type"].is("deck")) {
			buildDeck(j, f);
		} else if (j["type"].is("box")) {
			const bool paint = j["paint"].type == Json::kString;
			box(s_geo[paint ? kPaint : kConcrete], f, j["size"][0].num(1.0f), j["size"][1].num(1.0f), j["size"][2].num(1.0f),
				j["y"].num(), colourOf(j["paint"], 0));
			if (j["label"].type == Json::kString) {
				ProvingLabel label{{}, j["label"].str(), false};
				f.world(0.0f, -0.5f * j["size"][2].num(1.0f) - 1.0f, label.pos[0], label.pos[2]);
				label.pos[1] = j["size"][1].num(1.0f) + 2.0f;
				s_labels.push_back(label);
			}
		} else if (j["type"].is("log")) {
			log(s_geo[kBark], f, j["diameter"].num(0.3f), j["length"].num(4.0f), j["sink"].num(0.03f));
			if (j["label"].type == Json::kString) {
				ProvingLabel label{{}, j["label"].str(), false};
				f.world(0.0f, -1.5f, label.pos[0], label.pos[2]);
				label.pos[1] = 2.0f;
				s_labels.push_back(label);
			}
		} else if (j["type"].is("rock")) {
			s_rocks.push_back({j["pos"][0].num(), j["pos"][1].num(), j["heading"].num(), j["scale"].num(0.5f), j["sink"].num(0.2f)});
		} else if (j["type"].is("depth")) { // depth marker: red and white 25 cm bands from the bottom up
			const float bottom = -j["depth"].num(0.5f);
			for (int band = 0; bottom + 0.25f * float(band) < 1.2f; ++band)
				box(s_geo[kPaint], f, 0.12f, 0.25f, 0.12f, bottom + 0.25f * float(band), band % 2 ? 0xffe6e6e6u : 0xff2828d2u);
		} else if (j["type"].is("label")) {
			ProvingLabel label{{f.x, j["y"].num(2.0f), f.z}, j["text"].str(), false};
			s_labels.push_back(label);
		}
	}
	for (int m : {kConcrete, kBark}) {
		const ProvingGeometry& g = s_geo[m];
		if (g.indices.empty())
			continue;
		std::vector<float> xyz;
		xyz.reserve(g.verts.size() * 3);
		for (const ProvingVertex& v : g.verts)
			xyz.insert(xyz.end(), {v.x, v.y, v.z});
		s_bodies.push_back(simAddMesh(xyz.data(), int(g.verts.size()), g.indices.data(), int(g.indices.size() / 3), kRock));
	}
	s_station = s_shown = -1;
	return true;
}

void provingShutdown()
{
	for (uint32_t c : s_elk.cones)
		simRemoveStatic(c);
	s_elk = {};
	s_elkStation = -1;
	s_cone = {};
	for (uint32_t body : s_bodies)
		simRemoveStatic(body);
	s_bodies.clear();
	for (ProvingGeometry& g : s_geo)
		g = {};
	s_rocks.clear();
	s_labels.clear();
	s_stations.clear();
	s_station = s_shown = -1;
	s_panel.clear();
	s_warning.clear();
}

const ProvingGeometry& provingGeometry(int material)
{
	return s_geo[material];
}

const ProvingElk* provingElk()
{
	return s_elkStation >= 0 ? &s_elk : nullptr;
}

void provingElkDriver(float kmh, float rate, float look, DriverInput& in)
{
	const ProvingElk& e = s_elk;
	// The path: each lane's centre line, joined by smoothsteps from one lane's end to the next one's start
	// (the look-ahead turns in early; best of a sweep of start, end and look-ahead).
	auto laneU = [&](float v) {
		float u = e.lanes[0][2];
		for (int l = 1; l < 3; ++l) {
			const float a0 = e.lanes[l - 1][1], a1 = e.lanes[l][0];
			const float t = std::clamp((v - a0) / (a1 - a0), 0.0f, 1.0f);
			u += (e.lanes[l][2] - e.lanes[l - 1][2]) * t * t * (3.0f - 2.0f * t);
		}
		return u;
	};
	float m[16];
	simBodyTransform(m);
	const float v = (m[12] - e.x) * e.fx + (m[14] - e.z) * e.fz, speed = simStatus().speedKmh / 3.6f;
	// Holds kmh down the run-up, lifts off at the first gate (as ISO 3888-2 has it), brakes once through.
	in.forward = v < 0.0f ? std::clamp(0.3f * (kmh - simStatus().speedKmh), 0.0f, 1.0f) : 0.0f;
	in.brake = v > 80.0f ? 1.0f : 0.0f;
	// Pure pursuit: a point `look` seconds ahead on the path, the wheel turned no faster than `rate` a second.
	const float ahead = std::max(4.0f, look * speed), u = laneU(v + ahead);
	const float dx = e.x + e.fz * u + e.fx * (v + ahead) - m[12], dz = e.z - e.fx * u + e.fz * (v + ahead) - m[14];
	const float alpha = std::atan2(dx * m[0] + dz * m[2], dx * m[8] + dz * m[10]); // + = target to the left
	const float want = -std::atan(2.0f * simParams().wheelbase * std::sin(alpha) / ahead) / (simParams().maxSteer * kPi / 180.0f);
	in.steer += std::clamp(std::clamp(want, -1.0f, 1.0f) - in.steer, -rate * kSimStep, rate * kSimStep);
}

const ProvingGeometry& provingConeGeometry()
{
	return s_cone;
}

const std::vector<ProvingRock>& provingRocks()
{
	return s_rocks;
}

const std::vector<ProvingLabel>& provingLabels()
{
	return s_labels;
}

float provingTipAngle()
{
	return std::atan(0.5f * simParams().track / simParams().cogHeight) * 180.0f / kPi;
}

void provingUpdate(double simTime)
{
	s_now = simTime;
	float m[16];
	simBodyTransform(m);
	int inside = -1;
	for (size_t i = 0; i < s_stations.size() && inside < 0; ++i) {
		const Station& st = s_stations[i];
		const float dx = m[12] - st.x, dz = m[14] - st.z;
		const float v = dx * st.fx + dz * st.fz, u = dx * st.fz - dz * st.fx;
		if (v >= 0.0f && v <= st.length && std::abs(u) <= 0.5f * st.width)
			inside = int(i);
	}
	if (inside != s_station) {
		if (s_station >= 0) {
			Station& st = s_stations[size_t(s_station)];
			// Out through the end gate: that's a time. Out the side or back: abandoned.
			if ((m[12] - st.x) * st.fx + (m[14] - st.z) * st.fz > st.length)
				st.lastTime = float(simTime - s_enterTime);
			s_leaveTime = simTime;
		}
		s_station = inside;
		if (inside >= 0) {
			s_shown = inside;
			s_enterTime = simTime;
			s_r = {};
			if (inside == s_elkStation) { // a new run: the cones back up, the readings cleared
				standCones();
				s_elk.entryKmh = s_elk.maxRoll = s_elk.maxLatG = 0.0f;
				s_elkV = -kElkLead;
				s_elk.conesHit = s_elk.lanesMissed = 0;
				s_elk.finished = s_elk.passed = false;
				simBodyVelocity(s_lastVel);
				s_latG = 0.0f;
			}
		}
	}
	const SimStatus status = simStatus();
	// Touches: a rising edge of "the count went up since last step" is one touch.
	const bool chassis = status.chassisContacts != s_lastChassis, axle = status.axleContacts != s_lastAxle;
	s_lastChassis = status.chassisContacts;
	s_lastAxle = status.axleContacts;
	if (chassis || axle) {
		s_warnUntil = simTime + 0.8;
		s_warnText = chassis ? "CHASSIS GROUNDED" : "AXLE / DIFF TOUCHING";
	}
	// A touch counts once until it has been clear for 0.3 s, so a scrape that chatters is one.
	if (s_station >= 0) {
		s_r.chassisTouches += chassis && simTime - s_chassisAt > 0.3;
		s_r.axleTouches += axle && simTime - s_axleAt > 0.3;
	}
	s_chassisAt = chassis ? simTime : s_chassisAt;
	s_axleAt = axle ? simTime : s_axleAt;
	if (s_station < 0)
		return;

	const float roll = std::asin(std::clamp(m[1], -1.0f, 1.0f)) * 180.0f / kPi;
	const float pitch = std::asin(std::clamp(m[9], -1.0f, 1.0f)) * 180.0f / kPi;
	s_r.maxRoll = std::max(s_r.maxRoll, std::abs(roll));
	s_r.maxPitch = std::max(s_r.maxPitch, std::abs(pitch));
	if (s_station == s_elkStation) {
		// Lateral g: the body's change of velocity along its left axis, smoothed over ~50 ms (contact chatter).
		float vel[3];
		simBodyVelocity(vel);
		const float lat = ((vel[0] - s_lastVel[0]) * m[0] + (vel[1] - s_lastVel[1]) * m[1] + (vel[2] - s_lastVel[2]) * m[2]) / kSimStep / 9.81f;
		std::copy(vel, vel + 3, s_lastVel);
		s_latG += (lat - s_latG) * kSimStep / 0.05f;
		const float v = (m[12] - s_elk.x) * s_elk.fx + (m[14] - s_elk.z) * s_elk.fz;
		if (s_elk.entryKmh == 0.0f && v >= 0.0f)
			s_elk.entryKmh = simStatus().speedKmh;
		if (s_elk.entryKmh > 0.0f) { // from the first gate to the end of the station (a roll can come after the last gate)
			s_elk.maxRoll = std::max(s_elk.maxRoll, std::abs(roll));
			s_elk.maxLatG = std::max(s_elk.maxLatG, std::abs(s_latG));
		}
		// A cone is hit when it has moved 10 cm or leans past ~25 deg; it never stands back up by itself.
		int hit = 0;
		for (size_t i = 0; i < s_elk.cones.size(); ++i) {
			float c[16];
			simConeTransform(s_elk.cones[i], c);
			hit += std::hypot(c[12] - s_elk.coneXz[2 * i], c[14] - s_elk.coneXz[2 * i + 1]) > 0.1f || c[5] < 0.9f;
		}
		s_elk.conesHit = std::max(s_elk.conesHit, hit);
		// Straight on misses the offset lane's cones altogether: each lane has to be driven through.
		const float u = (m[12] - s_elk.x) * s_elk.fz - (m[14] - s_elk.z) * s_elk.fx;
		for (const float* lane : s_elk.lanes) {
			const float mid = 0.5f * (lane[0] + lane[1]);
			s_elk.lanesMissed += s_elkV < mid && v >= mid && std::abs(u - lane[2]) > 0.5f * lane[3];
		}
		s_elkV = v;
		if (!s_elk.finished && v > s_elk.lanes[2][1] + simParams().halfExtents[2]) { // its tail past the last gate
			s_elk.finished = true;
			s_elk.passed = s_elk.conesHit == 0 && s_elk.lanesMissed == 0 && s_elk.maxRoll < 60.0f;
		}
		s_elk.passed &= s_elk.maxRoll < 60.0f;
	}
	for (int a = 0; a < 2; ++a)
		s_r.maxArticulation[a] = std::max(s_r.maxArticulation[a], std::abs(status.articulationDeg[a]));
	// Axle against axle: each one's articulation on its half of the frame, and the frame's own twist.
	s_r.maxTwist = std::max(s_r.maxTwist, std::abs(status.articulationDeg[0] - status.articulationDeg[1] - status.frameTwistDeg));
	s_r.maxFrameTwist = std::max(s_r.maxFrameTwist, std::abs(status.frameTwistDeg));
	int off = 0;
	bool all = true;
	for (int i = 0; i < kNumWheels; ++i) {
		const WheelTelemetry w = simWheelTelemetry(i);
		off += !w.contact;
		all &= w.contact;
		s_r.maxSinkage = std::max(s_r.maxSinkage, w.sinkage);
	}
	s_r.maxOff = std::max(s_r.maxOff, off);

	// RTI: how far up the ramp the climbing (higher) front wheel got, over the wheelbase, x 1000,
	// at the moment another wheel left the ground. Back at the bottom starts a new attempt.
	const Station& st = s_stations[size_t(s_station)];
	if (st.readout == "rti") {
		float rise = 0.0f;
		for (int i = 0; i < 2; ++i) {
			float w[16];
			simWheelTransform(i, w);
			rise = std::max(rise, w[13] - simParams().wheelRadius - simTerrainHeight(w[12], w[14]));
		}
		s_r.rti = std::max(0.0f, rise) / std::sin(st.rampDeg * kPi / 180.0f) / simParams().wheelbase * 1000.0f;
		if (rise < 0.05f)
			s_r.rtiLocked = false, s_r.rtiBest = 0.0f;
		else if (!s_r.rtiLocked && all)
			s_r.rtiBest = std::max(s_r.rtiBest, s_r.rti);
		else if (!s_r.rtiLocked && rise > 0.15f) {
			s_r.rtiLocked = true;
			s_r.rtiScore = s_r.rtiBest;
		}
	}
}

bool provingStationStart(int i, float& x, float& z, float& headingDeg)
{
	if (i < 0 || i >= int(s_stations.size()))
		return false;
	const Station& st = s_stations[size_t(i)];
	x = st.startX;
	z = st.startZ;
	headingDeg = std::atan2(st.fx, st.fz) * 180.0f / kPi;
	return true;
}

int provingStation()
{
	return s_station;
}

float provingRti()
{
	return s_r.rtiScore > 0.0f ? s_r.rtiScore : s_r.rtiBest;
}

const std::string& provingWarning()
{
	s_warning.clear();
	float m[16];
	simBodyTransform(m);
	const float roll = std::abs(std::asin(std::clamp(m[1], -1.0f, 1.0f))) * 180.0f / kPi;
	char text[96];
	if (roll > provingTipAngle() - 10.0f) {
		std::snprintf(text, sizeof(text), "TIP WARNING  %.0f deg", roll);
		s_warning = text;
	} else if (s_now < s_warnUntil) {
		s_warning = s_warnText;
	}
	return s_warning;
}

const std::string& provingPanel()
{
	s_panel.clear();
	if (s_shown < 0 || (s_station < 0 && s_now - s_leaveTime > kPanelHold))
		return s_panel;
	const Station& st = s_stations[size_t(s_shown)];
	const SimStatus status = simStatus();
	char line[256];
	auto add = [&](const char* fmt, auto... args) {
		std::snprintf(line, sizeof(line), fmt, args...);
		s_panel += line;
		s_panel += '\n';
	};
	if (s_station >= 0)
		add("%d  %s    %.1f s", s_shown + 1, st.name.c_str(), float(s_now - s_enterTime));
	else
		add("%d  %s    %s", s_shown + 1, st.name.c_str(), st.lastTime >= 0.0f ? "done" : "left");
	if (st.lastTime >= 0.0f)
		add("last time through  %.1f s", st.lastTime);
	float m[16];
	simBodyTransform(m);
	const float roll = std::asin(std::clamp(m[1], -1.0f, 1.0f)) * 180.0f / kPi;
	const float pitch = std::asin(std::clamp(m[9], -1.0f, 1.0f)) * 180.0f / kPi;
	static const char* const kWheels[kNumWheels] = {"FL", "FR", "RL", "RR"};
	std::string off;
	for (int i = 0; i < kNumWheels; ++i)
		if (!simWheelTelemetry(i).contact)
			off += std::string(off.empty() ? "" : " ") + kWheels[i];
	const std::string& r = st.readout;
	if (r == "twister" || r == "gully" || r == "rocks" || r == "steps")
		add("articulation  front %+5.1f  rear %+5.1f  frame %+4.1f deg   max %.1f / %.1f / %.1f   twist max %.1f",
			status.articulationDeg[0], status.articulationDeg[1], status.frameTwistDeg, s_r.maxArticulation[0],
			s_r.maxArticulation[1], s_r.maxFrameTwist, s_r.maxTwist);
	if (r == "twister" || r == "gully" || r == "rocks" || r == "steps" || r == "crest" || r == "rti")
		add("wheels in the air  %-11s  most at once %d", off.empty() ? "none" : off.c_str(), s_r.maxOff);
	if (r == "rti")
		add("RTI %3.0f   score %3.0f%s", s_r.rti, provingRti(), s_r.rtiLocked ? "  (a wheel lifted: that's the score)" : "");
	if (r == "elk") {
		if (s_elk.entryKmh > 0.0f)
			add("entry %.1f km/h   cones down %d%s   %s", s_elk.entryKmh, s_elk.conesHit, s_elk.lanesMissed ? "   MISSED A LANE" : "",
				s_elk.maxRoll >= 60.0f ? "ROLLED" : !s_elk.finished ? "" : s_elk.passed ? "PASS" : "FAIL");
		else
			add("run up to speed, lift off at the first gate   cones down %d", s_elk.conesHit);
		add("roll  %+5.1f deg   max %.1f   lateral max %.2f g   wheels up at once %d   static tip angle %.0f deg", roll,
			s_elk.maxRoll, s_elk.maxLatG, s_r.maxOff, provingTipAngle());
	}
	if (r == "slope")
		add("tilt  %+5.1f deg   max %.1f   static tip angle %.0f deg", roll, s_r.maxRoll, provingTipAngle());
	if (r == "climb")
		add("pitch  %+5.1f deg   max %.1f   %s range  gear %s%d  %s", pitch, s_r.maxPitch, status.lowRange ? "LOW" : "high",
			status.gear < 0 ? "R" : "", std::abs(status.gear), status.handBrake > 0.0f ? "HANDBRAKE" : "");
	if (r == "crest" || r == "rocks" || r == "steps")
		add("chassis grounded %d x   axle/diff touches %d x", s_r.chassisTouches, s_r.axleTouches);
	if (r == "trough") {
		float sink[kNumWheels];
		for (int i = 0; i < kNumWheels; ++i)
			sink[i] = 1000.0f * simWheelTelemetry(i).sinkage;
		add("sinkage mm  FL %3.0f  FR %3.0f  RL %3.0f  RR %3.0f   max %.0f   %s   tyres %.1f bar", sink[0], sink[1], sink[2],
			sink[3], 1000.0f * s_r.maxSinkage, kSurfaces[simWheelTelemetry(0).surface].name, status.tyrePressure);
	}
	add("centre diff %s   traction control %s%s   %s range", status.centreDiffLocked ? "LOCKED" : "open",
		status.tractionControl ? "on" : "OFF", status.tcActive ? " (ACTIVE)" : "", status.lowRange ? "LOW" : "high");
	if (!st.hint.empty())
		s_panel += st.hint;
	return s_panel;
}
