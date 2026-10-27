#include "photo.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace
{
	struct Projected
	{
		float x, y;  // -1..1 across the frame (right, up) when in it
		bool inFrame, hidden;
	};

	float dot(const float a[3], const float b[3])
	{
		return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
	}

	struct Frame
	{
		float right[3], up[3];
		float tanX, tanY;
	};

	Frame frameOf(const PhotoView& v)
	{
		Frame f;
		// right = forward x world up; up = right x forward. No roll: the walker's camera only yaws and pitches.
		const float h = std::max(std::hypot(v.forward[0], v.forward[2]), 1e-4f);
		f.right[0] = -v.forward[2] / h, f.right[1] = 0.0f, f.right[2] = v.forward[0] / h;
		f.up[0] = f.right[1] * v.forward[2] - f.right[2] * v.forward[1];
		f.up[1] = f.right[2] * v.forward[0] - f.right[0] * v.forward[2];
		f.up[2] = f.right[0] * v.forward[1] - f.right[1] * v.forward[0];
		f.tanY = std::tan(0.5f * v.fovDeg * 3.14159265f / 180.0f);
		f.tanX = f.tanY * v.aspect;
		return f;
	}

	Projected project(const PhotoView& v, const Frame& f, const float p[3], PhotoGround ground)
	{
		const float d[3] = {p[0] - v.eye[0], p[1] - v.eye[1], p[2] - v.eye[2]};
		const float z = dot(d, v.forward);
		Projected out{};
		if (z < 0.1f) {
			out.x = out.y = 9.0f; // behind: out of frame
			return out;
		}
		out.x = dot(d, f.right) / (z * f.tanX);
		out.y = dot(d, f.up) / (z * f.tanY);
		out.inFrame = std::abs(out.x) <= 1.0f && std::abs(out.y) <= 1.0f;
		// The ground in the way: sampled along the line short of the point (a foot stands on it).
		if (ground)
			for (int i = 1; i < 24; ++i) {
				const float t = 0.92f * float(i) / 24.0f;
				if (ground(v.eye[0] + t * d[0], v.eye[2] + t * d[2]) > v.eye[1] + t * d[1] + 0.02f) {
					out.hidden = true;
					break;
				}
			}
		return out;
	}

	void add(std::vector<PhotoFact>& facts, const char* id, float factor, std::string text)
	{
		facts.push_back({id, factor, std::move(text)});
	}

	std::string capitalised(std::string s)
	{
		if (!s.empty() && s[0] >= 'a' && s[0] <= 'z')
			s[0] = char(s[0] - 'a' + 'A');
		return s;
	}

	// The editor's note from the facts: a verdict, the best two things, the worst two.
	std::string note(const PhotoScore& s)
	{
		if (s.species.empty())
			return "Nice view, but we buy wildlife. There's no animal in this one.";
		const float r = float(s.price) / float(std::max(s.subjectValue, 1));
		std::string out = r >= 1.2f ? "Superb." : r >= 0.8f ? "Good one." : r >= 0.45f ? "Usable." : r >= 0.15f ? "Not much to work with." : "Not for us.";
		std::vector<const PhotoFact*> good, bad;
		for (const PhotoFact& f : s.facts)
			(f.factor > 1.0f ? good : bad).push_back(&f);
		std::stable_sort(good.begin(), good.end(), [](const PhotoFact* a, const PhotoFact* b) { return a->factor > b->factor; });
		std::stable_sort(bad.begin(), bad.end(), [](const PhotoFact* a, const PhotoFact* b) { return a->factor < b->factor; });
		auto join = [](const std::vector<const PhotoFact*>& list) {
			std::string text = list[0]->text;
			if (list.size() > 1)
				text += ", and " + list[1]->text;
			return text;
		};
		if (!good.empty())
			out += " " + capitalised(join(good)) + ".";
		if (!bad.empty())
			out += (good.empty() ? " " + capitalised(join(bad)) : " But " + join(bad)) + ".";
		return out;
	}

	std::string escaped(const std::string& s)
	{
		std::string out;
		for (char c : s) {
			if (c == '"' || c == '\\')
				out += '\\';
			out += c;
		}
		return out;
	}
}

PhotoScore photoScore(const PhotoView& view, const std::vector<PhotoSubject>& subjects, PhotoGround ground)
{
	const Frame frame = frameOf(view);
	// Each subject's keypoints projected; in the picture if its body or head is.
	std::vector<std::vector<Projected>> projected(subjects.size());
	std::vector<bool> pictured(subjects.size(), false);
	for (size_t i = 0; i < subjects.size(); ++i) {
		for (const PhotoKeypoint& k : subjects[i].keys) {
			projected[i].push_back(project(view, frame, k.pos, ground));
			if ((k.kind == PhotoKey::Body || k.kind == PhotoKey::Head) && projected[i].back().inFrame && !projected[i].back().hidden)
				pictured[i] = true;
		}
	}

	PhotoScore best;
	for (size_t i = 0; i < subjects.size(); ++i) {
		if (!pictured[i])
			continue;
		const PhotoSubject& s = subjects[i];
		const std::vector<Projected>& p = projected[i];
		PhotoScore score;
		score.species = s.species;
		score.subjectValue = s.value;
		std::vector<PhotoFact>& facts = score.facts;

		// Where it is in the frame, and how much of it it fills.
		float minX = 1e9f, maxX = -1e9f, minY = 1e9f, maxY = -1e9f, cx = 0.0f, cy = 0.0f, headX = 0.0f;
		int bodies = 0, heads = 0;
		bool headCut = false, headHidden = false, hornsCut = false, earsCut = false, bodyHidden = false;
		int feet = 0, feetCut = 0;
		for (size_t k = 0; k < p.size(); ++k) {
			minX = std::min(minX, p[k].x), maxX = std::max(maxX, p[k].x);
			minY = std::min(minY, p[k].y), maxY = std::max(maxY, p[k].y);
			switch (s.keys[k].kind) {
			case PhotoKey::Body:
				cx += p[k].x, cy += p[k].y, ++bodies;
				bodyHidden |= p[k].hidden;
				break;
			case PhotoKey::Head:
				headX += p[k].x, ++heads;
				headCut |= !p[k].inFrame;
				headHidden |= p[k].hidden;
				break;
			case PhotoKey::Horns: hornsCut |= !p[k].inFrame; break;
			case PhotoKey::Ears: earsCut |= !p[k].inFrame; break;
			case PhotoKey::Foot: ++feet, feetCut += p[k].inFrame ? 0 : 1; break;
			case PhotoKey::Tail: break;
			}
		}
		if (bodies)
			cx /= float(bodies), cy /= float(bodies);
		if (heads)
			headX /= float(heads);
		score.share = std::max(maxX - minX, maxY - minY) * 0.5f;
		const float dx = s.pos[0] - view.eye[0], dy = s.pos[1] - view.eye[1], dz = s.pos[2] - view.eye[2];
		score.distance = std::sqrt(dx * dx + dy * dy + dz * dz);

		// What's cut off or hidden.
		if (headCut)
			add(facts, "head-cut", 0.25f, "you cut off its head");
		else if (headHidden)
			add(facts, "head-hidden", 0.35f, "its head is behind the ground");
		if (hornsCut && !headCut)
			add(facts, "horns-cut", 0.6f, "you clipped the horns");
		if (earsCut && !headCut)
			add(facts, "ears-cut", 0.8f, "you clipped its ears");
		if (bodyHidden && !headHidden)
			add(facts, "body-hidden", 0.6f, "half of it is behind the ground");
		if (feetCut > 0 && score.share < 0.6f) // a tight portrait may crop the legs
			feetCut == feet ? add(facts, "legs-cut", 0.85f, "its legs are cut off")
				: add(facts, "foot-cut", 0.9f, feetCut == 1 ? "a foot is cut off" : "some feet are cut off");

		// How big it is.
		if (score.share < 0.03f)
			add(facts, "speck", 0.08f, "it's a speck in the frame");
		else if (score.share < 0.08f)
			add(facts, "too-small", 0.45f, "it's too small in the frame");
		else if (score.share < 0.18f)
			add(facts, "small", 0.8f, "it's a bit small in the frame");
		else if (score.share >= 0.3f && score.share <= 0.75f)
			add(facts, "fills-frame", 1.1f, "it fills the frame well");

		// Where it sits, and which way it faces.
		const float ah[3] = {std::sin(s.heading), 0.0f, std::cos(s.heading)};
		float toEye[3] = {view.eye[0] - s.pos[0], 0.0f, view.eye[2] - s.pos[2]};
		const float te = std::max(std::hypot(toEye[0], toEye[2]), 1e-4f);
		toEye[0] /= te, toEye[2] /= te;
		const float facing = dot(ah, toEye); // 1 straight at the camera, -1 straight away
		if (std::max(std::abs(cx), std::abs(cy)) > 0.8f)
			add(facts, "edge", 0.8f, "it's jammed against the edge");
		else if (std::abs(std::abs(cx) - 0.33f) < 0.12f && std::abs(cy) < 0.5f)
			add(facts, "third", 1.1f, "it's sitting on a third");
		if (std::abs(cx) > 0.2f && std::abs(facing) < 0.8f && heads) {
			if ((headX - cx) * cx < 0.0f)
				add(facts, "looking-room", 1.1f, "there's room for it to look into");
			else
				add(facts, "looking-out", 0.9f, "it's looking out of the frame");
		}
		if (facing > 0.7f)
			s.state == "alert" ? add(facts, "eye-contact", 1.15f, "it's looking straight at you")
				: add(facts, "facing", 1.05f, "it's facing you");
		else if (std::abs(facing) < 0.5f)
			add(facts, "profile", 1.1f, "it's a clean side-on profile");
		else if (facing < -0.7f)
			add(facts, "backside", 0.6f, "we mostly see its backside");

		// What it's doing.
		if (s.state == "flee")
			add(facts, "action", 1.3f, "you caught it on the run");
		else if (s.state == "alert")
			add(facts, "alert", 1.15f, "it's alert, ears up");
		else if (s.state == "graze")
			add(facts, "grazing", 0.9f, "its head is down in the grass");

		// Others of its kind in the picture.
		int group = 0;
		for (size_t j = 0; j < subjects.size(); ++j)
			if (j != i && pictured[j] && subjects[j].species == s.species)
				++group;
		if (group >= 2) {
			char text[64];
			std::snprintf(text, sizeof text, "the group of %d makes the picture", group + 1);
			add(facts, "group", 1.0f + 0.05f * float(std::min(group, 4)), text);
		}

		// The light.
		const float e = view.sunElevation;
		if (e < -6.0f)
			add(facts, "dark", 0.1f, "it's too dark to see");
		else if (e < 0.0f)
			add(facts, "dim", 0.5f, "the light's very dim");
		else if (e < 12.0f)
			add(facts, "golden-hour", 1.3f, "the golden-hour light is lovely");
		else if (e < 25.0f)
			add(facts, "low-sun", 1.1f, "the low sun is warm");
		else if (e > 55.0f)
			add(facts, "harsh", 0.85f, "the midday sun is harsh");
		const float sh = std::max(std::hypot(view.sun[0], view.sun[2]), 1e-4f), fh = std::max(std::hypot(view.forward[0], view.forward[2]), 1e-4f);
		const float intoSun = (view.sun[0] * view.forward[0] + view.sun[2] * view.forward[2]) / (sh * fh);
		if (e > 0.0f && e < 30.0f && intoSun > 0.6f)
			add(facts, "into-sun", 0.8f, "you shot into the sun");
		else if (e > 0.0f && intoSun < -0.5f)
			add(facts, "sun-behind", 1.05f, "the sun's behind you");

		// The camera: its quality scales the price, and the editor only remarks on a soft one.
		const float camera = 0.6f + 0.4f * view.quality;
		if (view.quality < 0.5f)
			add(facts, "soft-camera", camera, "the camera's pictures are soft");

		float price = float(s.value) * (view.quality < 0.5f ? 1.0f : camera);
		for (const PhotoFact& f : facts)
			price *= f.factor;
		score.price = int(std::lround(price / 10.0f)) * 10;
		// Most telling first.
		std::stable_sort(facts.begin(), facts.end(), [](const PhotoFact& a, const PhotoFact& b) {
			return std::abs(std::log(a.factor)) > std::abs(std::log(b.factor));
		});
		if (best.species.empty() || score.price > best.price)
			best = std::move(score);
	}
	best.note = note(best);
	return best;
}

std::string photoJson(const PhotoScore& s)
{
	char head[256];
	std::snprintf(head, sizeof head, "{\"price\": %d, \"species\": \"%s\", \"value\": %d, \"distance\": %.1f, \"share\": %.3f, \"facts\": [",
		s.price, escaped(s.species).c_str(), s.subjectValue, s.distance, s.share);
	std::string out = head;
	for (size_t i = 0; i < s.facts.size(); ++i) {
		char f[64];
		std::snprintf(f, sizeof f, "%.2f", s.facts[i].factor);
		out += (i ? ", " : "") + std::string("{\"id\": \"") + s.facts[i].id + "\", \"factor\": " + f + ", \"text\": \"" + escaped(s.facts[i].text) + "\"}";
	}
	return out + "], \"note\": \"" + escaped(s.note) + "\"}";
}
