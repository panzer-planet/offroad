#include "departure.h"

#include "roaddriver.h"
#include "sim.h"
#include "world.h"

#include <algorithm>
#include <cmath>

namespace
{
	constexpr float kPi = 3.14159265f;

	enum Kind { kPostcard, kWheel, kTrack, kHeadOn, kRoadAhead, kPass, kBacklit, kDeck, kCrane, kShots };
	// When each starts (s); the last ends the sequence.
	constexpr float kStart[kShots + 1] = {0.0f, 6.0f, 8.5f, 13.0f, 17.5f, 24.0f, 27.0f, 34.0f, 38.0f, 48.0f};

	// Table Mountain's top (places.json): the shots that want it behind the car look its way.
	constexpr float kMountainX = 20697.0f, kMountainZ = 11485.0f;

	// The car as the camera sees it: its height and heading smoothed, so the road's bumps don't shake the shots.
	struct Frame
	{
		float p[3], fx, fz;
	};
	Frame s_car;
	float s_speed, s_time;
	int s_shot = -1;
	float s_eye[3], s_aim[3], s_pan, s_fov; // a fixed shot's camera, planted at its start

	// Left of the car: the kerb side on South Africa's roads (and the outside of a dual carriageway).
	float leftX(const Frame& f) { return f.fz; }
	float leftZ(const Frame& f) { return -f.fx; }

	// The car t s from now at its speed: on along the autopilot's route (its lane a point a metre, so the shots planted
	// ahead sit right on the flyover's curve), or straight on if it has none.
	Frame predict(float t)
	{
		Frame f = s_car;
		const float ride = s_car.p[1] - worldTopHeight(s_car.p[0], s_car.p[2]);
		const RoadDriver& d = roadAutopilot();
		const int n = int(d.path.size()), i = d.index + int(s_speed * t + 0.5f);
		if (i + 1 < n) {
			const RoadDriver::Point &p = d.path[size_t(i)], &o = d.path[size_t(std::max(i - 4, 0))], &q = d.path[size_t(std::min(i + 4, n - 1))];
			const float l = std::max(std::hypot(q.x - o.x, q.z - o.z), 1e-3f);
			f.p[0] = p.x, f.p[2] = p.z;
			f.fx = (q.x - o.x) / l, f.fz = (q.z - o.z) / l;
		} else {
			f.p[0] += f.fx * s_speed * t;
			f.p[2] += f.fz * s_speed * t;
		}
		f.p[1] = worldTopHeight(f.p[0], f.p[2]) + ride;
		return f;
	}

	// Nothing in the way from eye to p: the ground (0.3 m under the sight line, to 3 m short of the car) and buildings.
	bool clear(const float eye[3], const float p[3])
	{
		const float d[3] = {p[0] - eye[0], p[1] - eye[1], p[2] - eye[2]};
		const float length = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
		const int steps = std::clamp(int(length / 2.0f), 2, 60);
		for (int i = 0; i <= steps; ++i) {
			const float t = float(i) / float(steps) * std::max(1.0f - 3.0f / length, 0.0f);
			const float x = eye[0] + t * d[0], y = eye[1] + t * d[1], z = eye[2] + t * d[2];
			if (y < worldTopHeight(x, z) + 0.3f || worldBuildingDistance(x, z, 1.0f) < 0.5f)
				return false;
		}
		return true;
	}

	// Raises a fixed camera until it sees the car, up to 12 m.
	void unblock(float eye[3], const float p[3])
	{
		for (int k = 0; k < 12 && !clear(eye, p); ++k)
			eye[1] += 1.0f;
	}

	// A fixed shot's camera, planted as the shot begins.
	void plant(int shot)
	{
		const Frame now = s_car;
		switch (shot) {
		case kPostcard: { // a long lens off the road's right, a little over the car: it comes up the M5 under Table Mountain
			const Frame there = predict(5.0f);
			s_eye[0] = there.p[0] - 100.0f * leftX(there);
			s_eye[2] = there.p[2] - 100.0f * leftZ(there);
			s_eye[1] = now.p[1] + 8.0f; // over the road's barrier (the ramp climbs ahead, so from where the car is now)
			const Frame mid = predict(3.0f);
			std::copy(mid.p, mid.p + 3, s_aim);
			s_aim[1] += 6.0f; // the sight line near level: the car low in the frame, the mountain over it
			s_pan = 0.8f;
			s_fov = 12.0f;
			break;
		}
		case kHeadOn: { // a long lens in the lane far ahead, the car coming straight at it onto the ramp
			const Frame there = predict(5.5f);
			s_eye[0] = there.p[0], s_eye[2] = there.p[2];
			s_eye[1] = worldTopHeight(s_eye[0], s_eye[2]) + 1.1f;
			std::copy(now.p, now.p + 3, s_aim);
			s_pan = 1.0f;
			s_fov = 0.0f; // set as it runs: the car kept the same size, the road compressing behind it
			unblock(s_eye, predict(2.0f).p);
			break;
		}
		case kPass: { // low on the verge a second up the ramp: the car flashes past and away up onto the flyover
			const Frame there = predict(1.3f);
			s_eye[0] = there.p[0] + 4.5f * leftX(there);
			s_eye[2] = there.p[2] + 4.5f * leftZ(there);
			s_eye[1] = worldTopHeight(s_eye[0], s_eye[2]) + 0.6f;
			const Frame before = predict(0.6f);
			std::copy(before.p, before.p + 3, s_aim);
			s_pan = 0.9f; // after it as it goes
			s_fov = 34.0f;
			unblock(s_eye, before.p);
			break;
		}
		case kDeck: { // on the flyover's shoulder up ahead: the car comes at the lens with the mountain behind it and sweeps by
			const Frame there = predict(3.0f);
			s_eye[0] = there.p[0] + 3.5f * leftX(there);
			s_eye[2] = there.p[2] + 3.5f * leftZ(there);
			s_eye[1] = worldTopHeight(s_eye[0], s_eye[2]) + 1.0f;
			const Frame before = predict(1.0f);
			std::copy(before.p, before.p + 3, s_aim);
			s_aim[1] += 1.0f;
			s_pan = 0.5f;
			s_fov = 30.0f;
			break;
		}
		default:
			break;
		}
	}

	// Height over the ground for an eye riding with the car: never under it, nor in a cutting's bank.
	void keepOver(float eye[3], float least)
	{
		eye[1] = std::max(eye[1], worldTopHeight(eye[0], eye[2]) + least);
	}
}

void departureStart()
{
	float m[16];
	simBodyTransform(m);
	const float flat = std::max(std::hypot(m[8], m[10]), 1e-3f);
	s_car = {{m[12], m[13], m[14]}, m[8] / flat, m[10] / flat};
	float v[3];
	simBodyVelocity(v);
	s_speed = std::hypot(v[0], v[2]);
	s_time = 0.0f;
	s_shot = -1;
}

float departureTime()
{
	return s_time;
}

float departureLength()
{
	return kStart[kShots];
}

DepartureView departureFrame(float dt)
{
	float m[16];
	simBodyTransform(m);
	float v[3];
	simBodyVelocity(v);
	s_speed = std::hypot(v[0], v[2]);
	const float flat = std::max(std::hypot(m[8], m[10]), 1e-3f);
	const float ease = 1.0f - std::exp(-dt / 0.3f);
	s_car.p[0] = m[12];
	s_car.p[2] = m[14];
	s_car.p[1] += (m[13] - s_car.p[1]) * (1.0f - std::exp(-dt / 0.15f));
	s_car.fx += (m[8] / flat - s_car.fx) * ease;
	s_car.fz += (m[10] / flat - s_car.fz) * ease;
	const float fl = std::max(std::hypot(s_car.fx, s_car.fz), 1e-3f);
	s_car.fx /= fl, s_car.fz /= fl;

	s_time += dt;
	int shot = 0;
	while (shot + 1 < kShots && s_time >= kStart[shot + 1])
		++shot;
	if (shot != s_shot) {
		s_shot = shot;
		plant(shot);
	}
	const float t = s_time - kStart[shot]; // s into this shot
	const Frame& f = s_car;
	DepartureView view{};
	view.at[0] = f.p[0], view.at[1] = f.p[1] + 0.3f, view.at[2] = f.p[2];
	view.blur = 0.003f;
	switch (shot) {
	case kPostcard:
	case kHeadOn:
	case kPass:
	case kDeck:
		std::copy(s_eye, s_eye + 3, view.eye);
		for (int k = 0; k < 3; ++k)
			view.at[k] = s_aim[k] + s_pan * (view.at[k] - s_aim[k]);
		view.fov = s_fov;
		if (shot == kHeadOn) { // the frame 3.5 m tall at the car
			const float d = std::hypot(f.p[0] - s_eye[0], f.p[2] - s_eye[2]);
			view.fov = std::clamp(2.0f * std::atan(1.75f / std::max(d, 1.0f)) * 180.0f / kPi, 3.0f, 30.0f);
			view.blur = 0.007f;
		}
		if (shot == kPass)
			view.blur = 0.004f;
		if (shot == kPostcard || shot == kDeck)
			view.blur = 0.0015f; // the mountain and the sky kept sharp
		break;
	case kWheel: { // ahead of the left front wheel and out from it, low, looking back along the flank at the tyre
		float w[16];
		simWheelTransform(0, w);
		const float wx = w[12], wz = w[14];
		view.at[0] = wx, view.at[2] = wz, view.at[1] = worldTopHeight(wx, wz) + 0.35f;
		view.eye[0] = wx + 1.6f * f.fx + 0.9f * leftX(f);
		view.eye[2] = wz + 1.6f * f.fz + 0.9f * leftZ(f);
		view.eye[1] = worldTopHeight(view.eye[0], view.eye[2]) + 0.4f;
		view.fov = 40.0f;
		view.blur = 0.004f;
		break;
	}
	case kRoadAhead: { // behind and above, the car slowly pulling away up the ramp onto the flyover
		const float back = 9.0f + 2.2f * t;
		view.eye[0] = f.p[0] - back * f.fx;
		view.eye[2] = f.p[2] - back * f.fz;
		view.eye[1] = f.p[1] + 3.0f + 0.3f * t;
		keepOver(view.eye, 2.0f);
		view.at[0] = f.p[0] + 30.0f * f.fx, view.at[2] = f.p[2] + 30.0f * f.fz, view.at[1] = f.p[1] + 0.8f;
		view.fov = 46.0f;
		view.blur = 0.0015f;
		break;
	}
	case kTrack: { // side on from the left, a long lens pacing the car, its flank in the low sun, the verge streaming past
		view.eye[0] = f.p[0] + 12.0f * leftX(f) + 0.8f * f.fx;
		view.eye[2] = f.p[2] + 12.0f * leftZ(f) + 0.8f * f.fz;
		view.eye[1] = f.p[1] + 1.2f;
		keepOver(view.eye, 0.9f);
		view.fov = 22.0f;
		view.blur = 0.005f;
		break;
	}
	case kBacklit: { // off the right flank, low, looking west past the car: backlit, its shadow reaching for the lens
		view.eye[0] = f.p[0] - 8.0f * leftX(f) + 1.0f * f.fx;
		view.eye[2] = f.p[2] - 8.0f * leftZ(f) + 1.0f * f.fz;
		view.eye[1] = f.p[1] + 0.7f;
		keepOver(view.eye, 0.6f);
		view.at[0] += 1.5f * leftX(f), view.at[2] += 1.5f * leftZ(f); // the car right of centre, the sunset sky on the left
		view.fov = 32.0f;
		view.blur = 0.004f;
		break;
	}
	case kCrane: { // ahead of it on the flyover, drawing away and rising: the car comes on, the mountain and the sunset behind it
		const float ahead = 14.0f + 2.0f * t, up = 1.6f + 0.55f * t;
		view.eye[0] = f.p[0] + ahead * f.fx;
		view.eye[2] = f.p[2] + ahead * f.fz;
		view.eye[1] = f.p[1] + up;
		keepOver(view.eye, 1.0f);
		// Looking back at the car, tilted so it sits under the middle (clear of the letterbox) whatever the height:
		// the mountain's skyline stays in over it.
		view.fov = 36.0f;
		const float down = std::atan2(view.eye[1] - (f.p[1] + 0.5f), ahead);
		const float tilt = down - 0.14f * view.fov * kPi / 180.0f;
		view.at[0] = view.eye[0] - std::cos(tilt) * f.fx * 50.0f;
		view.at[2] = view.eye[2] - std::cos(tilt) * f.fz * 50.0f;
		view.at[1] = view.eye[1] - std::sin(tilt) * 50.0f;
		view.blur = 0.0f;
		break;
	}
	default:
		break;
	}
	view.focus = std::hypot(f.p[0] - view.eye[0], f.p[1] - view.eye[1], f.p[2] - view.eye[2]);
	if (shot == kWheel)
		view.focus = std::hypot(view.at[0] - view.eye[0], view.at[1] - view.eye[1], view.at[2] - view.eye[2]);
	// Out of black at the start, into it at the end.
	view.black = std::max(std::clamp(1.0f - s_time / 2.0f, 0.0f, 1.0f), std::clamp((s_time - (kStart[kShots] - 2.5f)) / 2.5f, 0.0f, 1.0f));
	return view;
}
