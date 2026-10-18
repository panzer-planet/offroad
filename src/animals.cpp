#include "animals.h"
#include "json.h"
#include "photo.h"
#include "render.h"
#include "skinned.h"
#include "world.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

namespace
{
	constexpr float kPi = 3.14159265f;
	constexpr float kCell = 256.0f;     // m: animals are placed by cell, the same ones every time a cell comes in
	constexpr int kRing = 4;            // cells either side of the truck's with animals in (~1 km)
	constexpr float kDrawRange = 600.0f; // m: drawn (and posed) within this of the eye
	constexpr float kShadowRange = 60.0f; // m: casting shadows within this
	constexpr float kBlendRate = 5.0f;  // 1/s: clip weights ease towards their targets

	enum Clip { kIdle, kGraze, kWalk, kRun, kAlert, kClips };
	const char* const kClipKeys[kClips] = {"idle", "graze", "walk", "run", "alert"};

	struct Species
	{
		std::string name;
		std::unique_ptr<SkinnedModel> model = std::make_unique<SkinnedModel>();
		float scale = 1.0f, yaw = 0.0f; // the model to metres, and its forward's turn from +z (rad)
		float centre[3] = {};          // the bind pose's bounds' centre (x, z) and floor (y), in the model's frame
		int hold = -1;                 // root motion's node, held in place (skinned.h)
		int clip[kClips];              // -1 where the model has none
		float clipSpeed[kClips] = {};  // m/s the walk and run clips move at as played (feet matched by playback rate)
		float walkSpeed = 1.0f, runSpeed = 8.0f, accel = 6.0f, turnRate = 3.0f; // m/s, m/s^2, rad/s
		float alert = 50.0f, flee = 30.0f, calm = 120.0f; // m from the truck: looks up, runs, settles again
		float perSpeed = 2.0f;         // s: the truck's speed adds this times it (m/s) to alert and flee
		int groupMin = 1, groupMax = 1;
		float spread = 10.0f;          // m: a group's members round its middle
		float density = 1.0f;          // groups per km^2 of suitable ground
		float wander = 20.0f;          // m: how far a calm walk goes
		float slopeMax = 0.6f, roadClear = 8.0f, buildingClear = 30.0f;
		uint32_t landuse = 1u << kWild;
		bool zigzag = false;           // jinks as it runs (a hare)
		float length = 1.0f;           // m nose to tail, for leaning to the slope
		int value = 0;                 // rand a magazine pays for a perfect photo of one (photo.h)
		struct Key
		{
			PhotoKey kind;
			size_t joint;  // in the skin's order (the bones' index)
			float bind[3]; // where it is in the bind pose, the model's frame
		};
		std::vector<Key> keys;         // the photo scorer's keypoints: "keypoints" in animals.json, by bone name
	};

	enum State { kStateGraze, kStateIdle, kStateWalk, kStateAlert, kStateFlee };
	const char* const kStateNames[] = {"graze", "idle", "walk", "alert", "flee"};

	struct Animal
	{
		int species;
		int64_t cell;
		int group;           // members share it: they keep together and run together
		float x, z, y, heading, speed = 0.0f;
		State state = kStateGraze;
		float timer = 0.0f;   // s left in the state
		float tx = 0.0f, tz = 0.0f; // a walk's goal
		float clipTime[kClips] = {};
		float weight[kClips] = {};
		float jink = 0.0f;    // s to the next zigzag
		float jinkTurn = 0.0f; // rad off the line away
		float safe = 0.0f;    // s fleeing out of reach: long enough (or cornered there) and it stops to look back
		float used = 0.0f;    // 0..1: used to a threat that keeps still (a parked truck, a person standing or creeping)
		uint32_t rnd;
		std::vector<float> bones;
	};

	std::vector<Species> s_species;
	std::vector<Animal> s_animals;
	std::unordered_set<int64_t> s_cells;
	int s_groups = 0;
	bool s_tame = false;
	bool s_penned = false; // animalsPen: no cells spawned, and everything kept inside s_pen (x0, z0, x1, z1)
	float s_pen[4];
	float s_wariness = 1.0f; // the pen's: its distances scaled by this
	char s_stats[512];

	int64_t cellKey(int cx, int cz)
	{
		return (int64_t(cx) << 32) ^ int64_t(uint32_t(cz));
	}

	uint32_t hash(uint32_t x)
	{
		x ^= x >> 16;
		x *= 0x7feb352dU;
		x ^= x >> 15;
		x *= 0x846ca68bU;
		x ^= x >> 16;
		return x;
	}

	// 0..1, and the state moved on.
	float random01(uint32_t& state)
	{
		state = hash(state + 0x9e3779b9U);
		return float(state >> 8) / 16777216.0f;
	}

	float wrapAngle(float a)
	{
		while (a > kPi)
			a -= 2.0f * kPi;
		while (a < -kPi)
			a += 2.0f * kPi;
		return a;
	}

	// The model's frame to the map's: on the ground, leaning with the slope along its heading.
	void placement(const Animal& a, const Species& s, float mtx[16])
	{
		const float half = 0.4f * s.length;
		const float sh = std::sin(a.heading), ch = std::cos(a.heading);
		const float rise = worldHeight(a.x + half * sh, a.z + half * ch) - worldHeight(a.x - half * sh, a.z - half * ch);
		float f[3] = {sh, rise / (2.0f * half), ch};
		const float fl = std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
		for (float& v : f)
			v /= fl;
		// up = f x side, side = (0, 1, 0) x f
		float side[3] = {f[2], 0.0f, -f[0]};
		const float sl = std::sqrt(side[0] * side[0] + side[2] * side[2]);
		side[0] /= sl, side[2] /= sl;
		const float up[3] = {f[1] * side[2] - f[2] * side[1], f[2] * side[0] - f[0] * side[2], f[0] * side[1] - f[1] * side[0]};
		// The model's own frame turned by its yaw, scaled, its floor's centre at the origin.
		const float cy = std::cos(s.yaw), sy = std::sin(s.yaw), k = s.scale;
		const float mx[3] = {k * cy, 0.0f, -k * sy}, mz[3] = {k * sy, 0.0f, k * cy}; // the model's x and z in the basis
		for (int row = 0; row < 3; ++row) {
			mtx[0 + row] = mx[0] * side[row] + mx[2] * f[row];
			mtx[4 + row] = k * up[row];
			mtx[8 + row] = mz[0] * side[row] + mz[2] * f[row];
		}
		mtx[3] = mtx[7] = mtx[11] = 0.0f;
		const float pos[3] = {a.x, a.y, a.z};
		for (int row = 0; row < 3; ++row)
			mtx[12 + row] = pos[row] - (mtx[row] * s.centre[0] + mtx[4 + row] * s.centre[1] + mtx[8 + row] * s.centre[2]);
		mtx[15] = 1.0f;
	}

	// Can this species stand at (x, z): not too steep, dry, off the roads, clear of buildings, on its kind of land.
	bool habitat(const Species& s, float x, float z)
	{
		if (s_penned && (x < s_pen[0] || x > s_pen[2] || z < s_pen[1] || z > s_pen[3]))
			return false; // the fence: steered along it like any other edge
		const float half = 0.5f * worldMap().size - 200.0f;
		if (std::abs(x) > half || std::abs(z) > half || worldPlayEdge(x, z) < 50.0f)
			return false;
		if (worldSlope(x, z) > s.slopeMax || waterLevelAt(x, z) > worldHeight(x, z) - 0.05f)
			return false;
		if (!(s.landuse >> (worldLanduse(x, z) & 7) & 1))
			return false;
		if (worldRoad(x, z, 2.0f * s.roadClear) > 0.0f)
			return false;
		return worldBuildingDistance(x, z, s.buildingClear) >= s.buildingClear;
	}

	// A group of species si round (gx, gz), its members where they can stand, belonging to cell key.
	void spawnGroup(size_t si, float gx, float gz, uint32_t& rnd, int64_t key)
	{
		const Species& s = s_species[si];
		const int size = s.groupMin + int(random01(rnd) * float(s.groupMax - s.groupMin + 1) * 0.999f);
		const int group = s_groups++;
		for (int m = 0; m < size; ++m) {
			// Somewhere round the middle it can stand, or the last try anyway (not the middle: they'd all stack there).
			float x = gx, z = gz;
			for (int tries = 0; tries < 6; ++tries) {
				const float a = random01(rnd) * 2.0f * kPi, r = s.spread * std::sqrt(random01(rnd));
				x = gx + r * std::cos(a), z = gz + r * std::sin(a);
				if (habitat(s, x, z))
					break;
			}
			Animal a{int(si), key, group, x, z, worldHeight(x, z), random01(rnd) * 2.0f * kPi};
			a.rnd = hash(rnd + uint32_t(m));
			a.timer = 2.0f + 8.0f * random01(a.rnd);
			a.state = random01(a.rnd) < 0.7f ? kStateGraze : kStateIdle;
			for (float& t : a.clipTime)
				t = 10.0f * random01(a.rnd); // out of step with each other
			a.weight[a.state == kStateGraze ? kGraze : kIdle] = 1.0f;
			s_animals.push_back(std::move(a));
		}
	}

	void spawnCell(int cx, int cz)
	{
		if (s_penned)
			return;
		const int64_t key = cellKey(cx, cz);
		for (size_t si = 0; si < s_species.size(); ++si) {
			const Species& s = s_species[si];
			uint32_t rnd = hash(uint32_t(cx) * 73856093U ^ uint32_t(cz) * 19349663U ^ uint32_t(si + 1) * 83492791U);
			const float expected = s.density * kCell * kCell * 1e-6f;
			const int groups = int(expected) + (random01(rnd) < expected - std::floor(expected) ? 1 : 0);
			for (int g = 0; g < groups; ++g)
				for (int tries = 0; tries < 8; ++tries) {
					const float gx = (float(cx) + random01(rnd)) * kCell, gz = (float(cz) + random01(rnd)) * kCell;
					if (habitat(s, gx, gz)) {
						spawnGroup(si, gx, gz, rnd, key);
						break;
					}
				}
		}
	}

	// The group's middle (calm members walk back towards it).
	void groupCentre(int group, float& x, float& z)
	{
		float sx = 0.0f, sz = 0.0f;
		int n = 0;
		for (const Animal& a : s_animals)
			if (a.group == group)
				sx += a.x, sz += a.z, ++n;
		x = n ? sx / float(n) : 0.0f;
		z = n ? sz / float(n) : 0.0f;
	}

	void calmNext(Animal& a, const Species& s)
	{
		const float r = random01(a.rnd);
		if (r < 0.5f) {
			a.state = kStateGraze;
			a.timer = 4.0f + 10.0f * random01(a.rnd);
		} else if (r < 0.75f) {
			a.state = kStateIdle;
			a.timer = 2.0f + 5.0f * random01(a.rnd);
		} else {
			// A walk somewhere near the group's middle, where it can stand.
			float cx, cz;
			groupCentre(a.group, cx, cz);
			for (int tries = 0; tries < 4; ++tries) {
				const float ang = random01(a.rnd) * 2.0f * kPi, dist = s.wander * (0.3f + 0.7f * random01(a.rnd));
				const float tx = 0.5f * (a.x + cx) + dist * std::cos(ang), tz = 0.5f * (a.z + cz) + dist * std::sin(ang);
				if (habitat(s, tx, tz)) {
					a.state = kStateWalk;
					a.tx = tx, a.tz = tz;
					a.timer = 3.0f * s.wander / s.walkSpeed;
					return;
				}
			}
			a.state = kStateIdle;
			a.timer = 3.0f;
		}
	}

	// In a pen they collide with nothing, so held inside the fence (steering keeps them off it: this is for a turn too
	// slow to make it, or a push from a neighbour).
	void penKeep(Animal& a)
	{
		if (s_penned) {
			a.x = std::clamp(a.x, s_pen[0], s_pen[2]);
			a.z = std::clamp(a.z, s_pen[1], s_pen[3]);
		}
	}

	// Pushed apart where two overlap: nothing else stops them walking into the same spot. A circle 0.3 of its length
	// round each.
	void separate()
	{
		for (size_t i = 0; i < s_animals.size(); ++i)
			for (size_t j = i + 1; j < s_animals.size(); ++j) {
				Animal& a = s_animals[i];
				Animal& b = s_animals[j];
				const float r = 0.3f * (s_species[size_t(a.species)].length + s_species[size_t(b.species)].length);
				float dx = b.x - a.x, dz = b.z - a.z;
				if (std::abs(dx) > r || std::abs(dz) > r)
					continue;
				const float d = std::sqrt(dx * dx + dz * dz);
				if (d >= r)
					continue;
				if (d < 1e-3f)
					dx = 1.0f, dz = 0.0f;
				const float push = 0.5f * (r - d) / std::max(d, 1e-3f);
				a.x -= push * dx, a.z -= push * dz;
				b.x += push * dx, b.z += push * dz;
				penKeep(a), penKeep(b);
				a.y = worldHeight(a.x, a.z), b.y = worldHeight(b.x, b.z);
			}
	}

	void update(Animal& a, const Species& s, float dt, const float truck[3], float truckSpeed, bool onFoot)
	{
		const float dx = a.x - truck[0], dz = a.z - truck[2];
		const float d = std::sqrt(dx * dx + dz * dz);
		// A parked truck is less of a worry than a moving one: it can creep up on them.
		const float moving = std::clamp(truckSpeed / 2.0f, 0.0f, 1.0f);
		// Used to a threat that keeps (nearly) still, down to a third of its distances in half a minute; moving again
		// soon undoes that.
		if (truckSpeed < 0.8f && a.state != kStateFlee)
			a.used = std::min(1.0f, a.used + dt / 30.0f);
		else if (truckSpeed >= 0.8f)
			a.used = std::max(0.0f, a.used - dt / 4.0f);
		const float fear = s_tame ? 0.0f : s_wariness * (1.0f - 0.65f * a.used);
		// A person on foot is smaller and quieter than a truck: 70 % of its distances, walking or standing; and moving
		// slowly (creeping, crouched) counts as standing still.
		const float person = onFoot ? 0.7f : 1.0f;
		const float flee = fear * person * (s.flee + s.perSpeed * truckSpeed) * (0.5f + 0.5f * moving);
		const float alert = fear * person * (s.alert + s.perSpeed * truckSpeed) * (0.6f + 0.4f * moving);
		a.timer -= dt;
		float want = a.heading, wantSpeed = 0.0f;
		const float away = std::atan2(dx, dz); // heading straight away from the truck
		switch (a.state) {
		case kStateGraze:
		case kStateIdle:
		case kStateWalk:
			if (d < flee) {
				a.state = kStateFlee;
				a.timer = 3.0f + 3.0f * random01(a.rnd);
			} else if (d < alert) {
				a.state = kStateAlert;
				a.timer = 3.0f + 5.0f * random01(a.rnd);
			} else if (a.state == kStateWalk) {
				const float wx = a.tx - a.x, wz = a.tz - a.z;
				if (wx * wx + wz * wz < 1.0f || a.timer <= 0.0f)
					calmNext(a, s);
				else
					want = std::atan2(wx, wz), wantSpeed = s.walkSpeed;
			} else if (a.timer <= 0.0f) {
				calmNext(a, s);
			}
			break;
		case kStateAlert:
			want = away + kPi; // facing it
			if (d < flee) {
				a.state = kStateFlee;
				a.timer = 3.0f + 3.0f * random01(a.rnd);
			} else if (a.timer <= 0.0f && d > alert) {
				calmNext(a, s);
			} else if (a.timer <= 0.0f) {
				a.timer = 1.0f;
			}
			break;
		case kStateFlee:
			wantSpeed = s.runSpeed;
			if (s.zigzag) {
				a.jink -= dt;
				if (a.jink <= 0.0f) {
					a.jink = 0.4f + 0.6f * random01(a.rnd);
					a.jinkTurn = (a.jinkTurn > 0.0f ? -1.0f : 1.0f) * (0.3f + 0.5f * random01(a.rnd));
				}
			}
			want = away + a.jinkTurn;
			a.safe = d > flee ? a.safe + dt : 0.0f;
			if (d > s.calm && a.timer <= 0.0f) {
				// Far enough: trot off a little, then settle.
				a.state = kStateWalk;
				a.tx = a.x + s.wander * std::sin(away), a.tz = a.z + s.wander * std::cos(away);
				a.timer = 2.0f * s.wander / s.walkSpeed;
			} else if (a.safe > 3.0f && a.timer <= 0.0f) {
				// Out of reach a while (in a pen, or a threat that gave up): stops and looks back.
				a.state = kStateAlert;
				a.timer = 3.0f + 5.0f * random01(a.rnd);
			}
			break;
		}
		// Steer round what it can't cross: try turning either way, in widening steps, for ground it can stand on 4 m on.
		if (wantSpeed > 0.0f) {
			const float look = std::max(4.0f, a.speed * 0.6f);
			for (float off : {0.0f, 0.5f, -0.5f, 1.0f, -1.0f, 1.6f, -1.6f, 2.4f, -2.4f}) {
				const float h = want + off;
				if (habitat(s, a.x + look * std::sin(h), a.z + look * std::cos(h)) || off == -2.4f) {
					want = h;
					break;
				}
			}
		}
		const float turn = std::clamp(wrapAngle(want - a.heading), -s.turnRate * dt, s.turnRate * dt);
		a.heading = wrapAngle(a.heading + turn);
		// Slow for a sharp turn, so a walk ends facing its goal rather than circling it.
		const float targetSpeed = wantSpeed * std::max(0.2f, std::cos(std::min(std::abs(wrapAngle(want - a.heading)), 1.5f)));
		a.speed += std::clamp(targetSpeed - a.speed, -2.0f * s.accel * dt, s.accel * dt);
		a.x += a.speed * dt * std::sin(a.heading);
		a.z += a.speed * dt * std::cos(a.heading);
		penKeep(a);
		a.y = worldHeight(a.x, a.z);

		// The clips: idle, graze or alert standing; walk into run by speed.
		float target[kClips] = {};
		if (a.speed > 0.05f) {
			const float run = std::clamp((a.speed - s.walkSpeed) / std::max(s.runSpeed - s.walkSpeed, 0.1f), 0.0f, 1.0f);
			const float move = std::clamp(a.speed / s.walkSpeed, 0.0f, 1.0f);
			target[kWalk] = move * (1.0f - run);
			target[kRun] = move * run;
			target[a.state == kStateGraze ? kGraze : kIdle] = 1.0f - move;
		} else {
			target[a.state == kStateGraze ? kGraze : a.state == kStateAlert ? kAlert : kIdle] = 1.0f;
		}
		for (int c = 0; c < kClips; ++c) {
			a.weight[c] += (target[c] - a.weight[c]) * std::min(1.0f, kBlendRate * dt);
			// The walk and run play at the rate that keeps the feet on the ground; the rest as made.
			const float rate = (c == kWalk || c == kRun) && s.clipSpeed[c] > 0.0f ? a.speed / s.clipSpeed[c] : 1.0f;
			a.clipTime[c] += dt * rate;
		}
	}
}

void animalsInit(const char* dir, const char* mapName)
{
	animalsShutdown();
	std::ifstream file(std::string(dir) + "animals.json");
	if (!file)
		return;
	std::stringstream text;
	text << file.rdbuf();
	const Json root = Json::parse(text.str());
	for (const Json& j : root["species"].items) {
		if (!j["maps"].contains(mapName))
			continue;
		Species s;
		s.name = j["name"].str();
		const std::string path = std::string(dir) + j["model"].str();
		if (!skinnedLoad(path.c_str(), *s.model)) {
			std::fprintf(stderr, "animals: %s: can't load %s\n", s.name.c_str(), path.c_str());
			continue;
		}
		const SkinnedModel& m = *s.model;
		// Scaled to the species' height at the shoulder (or the model's own size, with "scale").
		const float height = m.max[1] - m.min[1];
		s.scale = j["scale"].num(0.0f) > 0.0f ? j["scale"].num() : j["height"].num(1.0f) / std::max(height, 1e-4f);
		s.yaw = j["yaw"].num(0.0f) * kPi / 180.0f;
		s.centre[0] = 0.5f * (m.min[0] + m.max[0]);
		s.centre[1] = m.min[1] + j["sink"].num(0.0f) / s.scale;
		s.centre[2] = 0.5f * (m.min[2] + m.max[2]);
		s.length = s.scale * std::max(m.max[0] - m.min[0], m.max[2] - m.min[2]);
		s.hold = j["rootNode"].type == Json::kString ? skinnedNode(m, j["rootNode"].str()) : -1;
		const Json& clips = j["clips"];
		for (int c = 0; c < kClips; ++c) {
			const Json& clip = clips[kClipKeys[c]];
			s.clip[c] = skinnedClip(m, clip["name"].str(clip.str()));
			s.clipSpeed[c] = clip["speed"].num(0.0f);
		}
		// Missing clips stand in for each other: no graze or alert is the idle, no idle the first clip.
		if (s.clip[kIdle] < 0)
			s.clip[kIdle] = m.clips.empty() ? -1 : 0;
		for (int c : {kGraze, kAlert, kWalk})
			if (s.clip[c] < 0)
				s.clip[c] = s.clip[kIdle];
		if (s.clip[kRun] < 0)
			s.clip[kRun] = s.clip[kWalk];
		s.walkSpeed = j["walkSpeed"].num(s.walkSpeed);
		s.runSpeed = j["runSpeed"].num(s.runSpeed);
		s.accel = j["accel"].num(s.accel);
		s.turnRate = j["turnRate"].num(180.0f) * kPi / 180.0f;
		s.alert = j["alertDistance"].num(s.alert);
		s.flee = j["fleeDistance"].num(s.flee);
		s.calm = j["calmDistance"].num(s.calm);
		s.perSpeed = j["perSpeed"].num(s.perSpeed);
		s.groupMin = std::max(1, int(j["group"][0].num(1.0f)));
		s.groupMax = std::max(s.groupMin, int(j["group"][1].num(float(s.groupMin))));
		s.spread = j["spread"].num(s.spread);
		s.density = j["density"].num(s.density);
		s.wander = j["wander"].num(s.wander);
		s.zigzag = j["zigzag"].num(0.0f) != 0.0f;
		const Json& home = j["habitat"];
		s.slopeMax = home["slopeMax"].num(s.slopeMax);
		s.roadClear = home["roadClear"].num(s.roadClear);
		s.buildingClear = home["buildingClear"].num(s.buildingClear);
		if (home["landuse"].type == Json::kArray) {
			static const char* const kLanduse[] = {"wild", "farmland", "orchard", "olive", "vineyard"};
			s.landuse = 0;
			for (int l = 0; l < 5; ++l)
				if (home["landuse"].contains(kLanduse[l]))
					s.landuse |= 1u << l;
		}
		// The photo scorer's keypoints: each named bone's joint, and where it sits in the bind pose (the inverse bind's
		// inverse applied to the origin), so the pose's skinning matrix carries it to where it is now.
		s.value = int(j["value"].num(0.0f));
		static const std::pair<const char*, PhotoKey> kKinds[] = {{"head", PhotoKey::Head}, {"ears", PhotoKey::Ears},
			{"horns", PhotoKey::Horns}, {"feet", PhotoKey::Foot}, {"tail", PhotoKey::Tail}, {"body", PhotoKey::Body}};
		for (const auto& [key, kind] : kKinds)
			for (const Json& bone : j["keypoints"][key].items) {
				const int node = skinnedNode(m, bone.str());
				const auto it = std::find(m.joints.begin(), m.joints.end(), node);
				if (node < 0 || it == m.joints.end()) {
					std::fprintf(stderr, "animals: %s: no bone %s for its %s\n", s.name.c_str(), bone.str(), key);
					continue;
				}
				Species::Key k{kind, size_t(it - m.joints.begin()), {}};
				const float* ib = m.inverseBind[k.joint].data(); // column-major [A | t]: the point is -A^-1 t
				const float a[3][3] = {{ib[0], ib[4], ib[8]}, {ib[1], ib[5], ib[9]}, {ib[2], ib[6], ib[10]}};
				const float det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
					+ a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
				if (std::abs(det) < 1e-12f)
					continue;
				const float inv[3][3] = {
					{a[1][1] * a[2][2] - a[1][2] * a[2][1], a[0][2] * a[2][1] - a[0][1] * a[2][2], a[0][1] * a[1][2] - a[0][2] * a[1][1]},
					{a[1][2] * a[2][0] - a[1][0] * a[2][2], a[0][0] * a[2][2] - a[0][2] * a[2][0], a[0][2] * a[1][0] - a[0][0] * a[1][2]},
					{a[1][0] * a[2][1] - a[1][1] * a[2][0], a[0][1] * a[2][0] - a[0][0] * a[2][1], a[0][0] * a[1][1] - a[0][1] * a[1][0]}};
				for (int r = 0; r < 3; ++r)
					k.bind[r] = -(inv[r][0] * ib[12] + inv[r][1] * ib[13] + inv[r][2] * ib[14]) / det;
				s.keys.push_back(k);
			}
		std::fprintf(stderr, "animals: %s, %d triangles, %zu bones, %zu clips, x%.3f\n", s.name.c_str(), m.triangles, m.joints.size(),
			m.clips.size(), s.scale);
		s_species.push_back(std::move(s));
	}
}

void animalsShutdown()
{
	for (Species& s : s_species)
		skinnedDestroy(*s.model);
	s_species.clear();
	s_animals.clear();
	s_cells.clear();
	s_groups = 0;
	s_penned = false;
	s_wariness = 1.0f;
}

void animalsUpdate(float dt, const float truck[3], float speed, bool onFoot)
{
	if (s_species.empty())
		return;
	dt = std::min(dt, 0.1f);
	// The ring of cells round the truck: new ones filled, ones left behind emptied.
	const int tx = int(std::floor(truck[0] / kCell)), tz = int(std::floor(truck[2] / kCell));
	for (int j = -kRing; j <= kRing; ++j)
		for (int i = -kRing; i <= kRing; ++i)
			if (s_cells.insert(cellKey(tx + i, tz + j)).second)
				spawnCell(tx + i, tz + j);
	for (auto it = s_cells.begin(); it != s_cells.end();) {
		const int cx = int(*it >> 32), cz = int(int32_t(uint32_t(*it)));
		if (std::abs(cx - tx) > kRing + 1 || std::abs(cz - tz) > kRing + 1) {
			const int64_t key = *it;
			std::erase_if(s_animals, [key](const Animal& a) { return a.cell == key; });
			it = s_cells.erase(it);
		} else {
			++it;
		}
	}
	for (Animal& a : s_animals)
		update(a, s_species[size_t(a.species)], dt, truck, speed, onFoot);
	separate();
}

void animalsDraw(const float eye[3])
{
	int counts[5] = {};
	float viewProj[16], planes[6][4];
	renderViewProj(viewProj);
	worldFrustumPlanes(viewProj, planes);
	int drawn = 0;
	for (Animal& a : s_animals) {
		++counts[a.state];
		const Species& s = s_species[size_t(a.species)];
		const float dx = a.x - eye[0], dy = a.y - eye[1], dz = a.z - eye[2];
		const float d2 = dx * dx + dy * dy + dz * dz;
		const float r = s.length;
		const float min[3] = {a.x - r, a.y - r, a.z - r}, max[3] = {a.x + r, a.y + 2.0f * r, a.z + r};
		if (d2 > kDrawRange * kDrawRange || !worldBoxInFrustum(planes, min, max))
			continue;
		++drawn;
		PoseLayer layers[kClips];
		int count = 0;
		for (int c = 0; c < kClips; ++c)
			if (a.weight[c] > 0.01f && s.clip[c] >= 0)
				layers[count++] = {s.clip[c], a.clipTime[c], a.weight[c]};
		skinnedPose(*s.model, layers, count, s.hold, a.bones);
		float mtx[16];
		placement(a, s, mtx);
		skinnedDraw(*s.model, mtx, a.bones, d2 < kShadowRange * kShadowRange ? kShadowNear : 0);
	}
	// The nearest to the eye, where it is from there.
	const Animal* nearest = nullptr;
	float nearestD2 = 1e30f;
	for (const Animal& a : s_animals) {
		const float d2 = (a.x - eye[0]) * (a.x - eye[0]) + (a.z - eye[2]) * (a.z - eye[2]);
		if (d2 < nearestD2)
			nearestD2 = d2, nearest = &a;
	}
	int pos = std::snprintf(s_stats, sizeof(s_stats), "animals %zu (%d drawn): %d graze %d idle %d walk %d alert %d flee", s_animals.size(),
		drawn, counts[0], counts[1], counts[2], counts[3], counts[4]);
	if (nearest)
		std::snprintf(s_stats + pos, sizeof(s_stats) - size_t(pos), ", nearest a %s %.0f m off (%+.0f, %+.0f), %s",
			s_species[size_t(nearest->species)].name.c_str(), std::sqrt(nearestD2), nearest->x - eye[0], nearest->z - eye[2],
			kStateNames[nearest->state]);
}

void animalsSpawnAt(float x, float z)
{
	static uint32_t rnd = 1;
	for (size_t si = 0; si < s_species.size(); ++si)
		spawnGroup(si, x + 10.0f * float(si), z, rnd, cellKey(int(std::floor(x / kCell)), int(std::floor(z / kCell))));
}

void animalsSetTame(bool tame)
{
	s_tame = tame;
}

static std::vector<const Animal*> byDistance(float x, float z)
{
	std::vector<const Animal*> sorted;
	for (const Animal& a : s_animals)
		sorted.push_back(&a);
	auto d2 = [x, z](const Animal* a) { return (a->x - x) * (a->x - x) + (a->z - z) * (a->z - z); };
	std::sort(sorted.begin(), sorted.end(), [&](const Animal* a, const Animal* b) { return d2(a) < d2(b); });
	return sorted;
}

std::string animalsJson(float x, float z, int count)
{
	const std::vector<const Animal*> sorted = byDistance(x, z);
	std::string out = "[";
	for (int i = 0; i < count && i < int(sorted.size()); ++i) {
		const Animal& a = *sorted[size_t(i)];
		char item[256];
		std::snprintf(item, sizeof item, "%s{\"species\": \"%s\", \"x\": %.1f, \"y\": %.1f, \"z\": %.1f, \"distance\": %.1f, \"heading\": %.0f, \"state\": \"%s\"}",
			i ? ", " : "", s_species[size_t(a.species)].name.c_str(), a.x, a.y, a.z, std::hypot(a.x - x, a.z - z),
			a.heading * 180.0f / kPi, kStateNames[a.state]);
		out += item;
	}
	return out + "]";
}

bool animalsNearest(float x, float z, int n, float pos[3], float* heading)
{
	const std::vector<const Animal*> sorted = byDistance(x, z);
	if (n < 0 || n >= int(sorted.size()))
		return false;
	const Animal& a = *sorted[size_t(n)];
	pos[0] = a.x, pos[1] = a.y, pos[2] = a.z;
	*heading = a.heading;
	return true;
}

const char* animalsStats()
{
	return s_stats;
}

std::vector<PhotoSubject> animalsPhotoSubjects(const float eye[3], float range)
{
	std::vector<PhotoSubject> out;
	for (const Animal& a : s_animals) {
		const Species& s = s_species[size_t(a.species)];
		const float dx = a.x - eye[0], dy = a.y - eye[1], dz = a.z - eye[2];
		if (a.bones.empty() || s.keys.empty() || dx * dx + dy * dy + dz * dz > range * range)
			continue; // never posed (not drawn yet), or nothing to score it by
		float mtx[16];
		placement(a, s, mtx);
		PhotoSubject p;
		p.species = s.name;
		p.state = kStateNames[a.state];
		p.value = s.value;
		p.pos[0] = a.x, p.pos[1] = a.y, p.pos[2] = a.z;
		p.heading = a.heading;
		for (const Species::Key& k : s.keys) {
			if ((k.joint + 1) * 12 > a.bones.size())
				continue;
			const float* b = &a.bones[k.joint * 12]; // the last pose's skinning matrix, rows of 4
			float posed[3];
			for (int r = 0; r < 3; ++r)
				posed[r] = b[r * 4] * k.bind[0] + b[r * 4 + 1] * k.bind[1] + b[r * 4 + 2] * k.bind[2] + b[r * 4 + 3];
			PhotoKeypoint key{k.kind, {}};
			for (int r = 0; r < 3; ++r)
				key.pos[r] = mtx[r] * posed[0] + mtx[4 + r] * posed[1] + mtx[8 + r] * posed[2] + mtx[12 + r];
			p.keys.push_back(key);
		}
		out.push_back(std::move(p));
	}
	return out;
}

std::vector<float> animalsPositions()
{
	std::vector<float> xz;
	xz.reserve(2 * s_animals.size());
	for (const Animal& a : s_animals)
		xz.push_back(a.x), xz.push_back(a.z);
	return xz;
}

void animalsPen(const char* species, int count, float x0, float z0, float x1, float z1, float wariness)
{
	const auto it = std::find_if(s_species.begin(), s_species.end(), [&](const Species& s) { return s.name == species; });
	if (it == s_species.end())
		return;
	if (!s_penned)
		s_animals.clear();
	s_penned = true;
	s_pen[0] = x0, s_pen[1] = z0, s_pen[2] = x1, s_pen[3] = z1;
	s_wariness = wariness;
	uint32_t rnd = 7 + uint32_t(s_animals.size());
	const int group = s_groups++; // one herd of each
	for (int i = 0; i < count; ++i) {
		const float x = x0 + (x1 - x0) * random01(rnd), z = z0 + (z1 - z0) * random01(rnd);
		Animal a{int(it - s_species.begin()), cellKey(int(std::floor(x / kCell)), int(std::floor(z / kCell))), group, x, z,
			worldHeight(x, z), random01(rnd) * 2.0f * kPi};
		a.rnd = hash(rnd + uint32_t(i));
		a.timer = 2.0f + 8.0f * random01(a.rnd);
		a.state = random01(a.rnd) < 0.7f ? kStateGraze : kStateIdle;
		for (float& t : a.clipTime)
			t = 10.0f * random01(a.rnd);
		a.weight[a.state == kStateGraze ? kGraze : kIdle] = 1.0f;
		s_animals.push_back(std::move(a));
	}
}
