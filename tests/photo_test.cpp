// Headless checks of the photo scorer (src/photo.h) on a made-up springbok: a good picture pays, and each fault the
// editor names costs what it should: the head cut off, its backside, a speck, behind a ridge, an empty frame.
#include "../src/photo.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

static int s_failures = 0;

static void check(bool ok, const char* what, float value)
{
	std::printf("%s %-60s %.3f\n", ok ? "PASS" : "FAIL", what, value);
	s_failures += ok ? 0 : 1;
}

static bool has(const PhotoScore& s, const char* id)
{
	return std::any_of(s.facts.begin(), s.facts.end(), [&](const PhotoFact& f) { return f.id == id; });
}

static float flat(float, float)
{
	return 0.0f;
}

static float ridge(float, float z) // a bank 1.5 m high halfway to the animal
{
	return z > 9.0f && z < 11.0f ? 1.5f : 0.0f;
}

// A springbok standing at (x, 0, z), its heading (rad from +z towards +x), the keypoints laid out round it as a
// 1.2 m long, 1.15 m tall animal: head forward and up, horns over it, feet at the corners, tail behind.
static PhotoSubject springbok(float x, float z, float heading, const char* state = "idle")
{
	PhotoSubject s;
	s.species = "springbok";
	s.state = state;
	s.value = 600;
	s.pos[0] = x, s.pos[2] = z;
	s.heading = heading;
	const float fx = std::sin(heading), fz = std::cos(heading), sx = fz, sz = -fx; // forward, and its side
	auto key = [&](PhotoKey kind, float along, float up, float across) {
		s.keys.push_back({kind, {x + along * fx + across * sx, up, z + along * fz + across * sz}});
	};
	key(PhotoKey::Body, 0.0f, 0.8f, 0.0f);
	key(PhotoKey::Head, 0.75f, 1.15f, 0.0f);
	key(PhotoKey::Horns, 0.7f, 1.45f, 0.0f);
	key(PhotoKey::Ears, 0.65f, 1.3f, 0.08f);
	key(PhotoKey::Ears, 0.65f, 1.3f, -0.08f);
	for (float along : {0.45f, -0.45f})
		for (float across : {0.12f, -0.12f})
			key(PhotoKey::Foot, along, 0.0f, across);
	key(PhotoKey::Tail, -0.6f, 0.75f, 0.0f);
	return s;
}

int main()
{
	// From 1.6 m up, looking north and a little down at golden hour with the sun behind: a springbok side-on 12 m off.
	PhotoView view{};
	view.eye[1] = 1.6f;
	view.forward[1] = -0.05f, view.forward[2] = std::sqrt(1.0f - 0.05f * 0.05f);
	view.fovDeg = 12.0f;
	view.aspect = 16.0f / 9.0f;
	view.quality = 0.9f;
	view.sunElevation = 8.0f;
	view.sun[1] = std::sin(8.0f * 3.14159265f / 180.0f), view.sun[2] = -std::cos(8.0f * 3.14159265f / 180.0f);

	const PhotoScore good = photoScore(view, {springbok(0.0f, 12.0f, 1.5708f)}, flat);
	std::printf("     %s\n", photoJson(good).c_str());
	check(good.species == "springbok" && good.price >= 600, "a side-on springbok at golden hour pays its value or more (R)", float(good.price));
	check(has(good, "golden-hour") && has(good, "profile") && !has(good, "head-cut"), "...for the light and the profile, nothing cut", 0.0f);

	// Zoomed in until the frame holds only the body: the head is out.
	PhotoView tight = view;
	tight.fovDeg = 3.0f;
	const PhotoScore cut = photoScore(tight, {springbok(0.0f, 12.0f, 1.5708f)}, flat);
	std::printf("     %s\n", cut.note.c_str());
	check(has(cut, "head-cut") && cut.price < good.price / 2, "zoomed onto its middle: head cut off, under half the price (R)", float(cut.price));

	const PhotoScore away = photoScore(view, {springbok(0.0f, 12.0f, 0.0f)}, flat);
	check(has(away, "backside") && away.price < good.price, "walking away from the camera: its backside, less (R)", float(away.price));

	PhotoView wide = view;
	wide.fovDeg = 60.0f;
	const PhotoScore far = photoScore(wide, {springbok(0.0f, 150.0f, 1.5708f)}, flat);
	check(has(far, "speck") && far.price < 100, "150 m off on a wide lens: a speck (R)", float(far.price));

	const PhotoScore hidden = photoScore(view, {springbok(0.0f, 20.0f, 1.5708f)}, ridge);
	check(hidden.species.empty() && hidden.price == 0, "behind a bank: not in the picture (R)", float(hidden.price));

	const PhotoScore empty = photoScore(view, {}, flat);
	std::printf("     %s\n", empty.note.c_str());
	check(empty.price == 0 && !empty.note.empty(), "no animal: nothing, and the editor says so", 0.0f);

	PhotoView night = view;
	night.sunElevation = -20.0f;
	const PhotoScore dark = photoScore(night, {springbok(0.0f, 12.0f, 1.5708f)}, flat);
	check(has(dark, "dark") && dark.price < 0.2f * good.price, "the same shot at night: too dark (R)", float(dark.price));

	const PhotoScore running = photoScore(view, {springbok(0.0f, 12.0f, 1.5708f, "flee")}, flat);
	check(has(running, "action") && running.price > good.price, "the same shot on the run: more (R)", float(running.price));

	std::printf(s_failures ? "%d FAILED\n" : "all passed\n", s_failures);
	return s_failures ? 1 : 0;
}
