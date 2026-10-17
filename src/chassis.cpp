#include "chassis.h"

#include "model.h"
#include "sim.h"

#include <cmath>

namespace {

// Where each link ends: a point in its axle's frame (origin at the housing centre at hub height, x left, y up,
// z forward) and one in the body's. These are the brackets tools/add_defender_chassis.py builds; change them
// together. The coils stand on the axle's spring seats, 55 mm up, and reach the chassis cups at -0.60.
struct Link
{
	const char* node;
	int axle;    // 0 front, 1 rear
	float a[3];  // axle frame
	float b[3];  // body frame
};

constexpr float kCoilX = 0.46f, kCoilTop = -0.60f, kFrontZ = 1.52f, kRearZ = 1.52f - 2.794f;
const Link kLinks[] = {
	{"Coil", 0, {kCoilX, 0.055f, 0.0f}, {kCoilX, kCoilTop, kFrontZ}},
	{"Coil", 0, {-kCoilX, 0.055f, 0.0f}, {-kCoilX, kCoilTop, kFrontZ}},
	{"Coil", 1, {kCoilX, 0.055f, 0.0f}, {kCoilX, kCoilTop, kRearZ}},
	{"Coil", 1, {-kCoilX, 0.055f, 0.0f}, {-kCoilX, kCoilTop, kRearZ}},
	// Front dampers stand inside the coils up into the turrets; the rear ones lean forward to brackets on the rails.
	{"Damper", 0, {kCoilX, 0.055f, 0.0f}, {kCoilX, -0.48f, kFrontZ}},
	{"Damper", 0, {-kCoilX, 0.055f, 0.0f}, {-kCoilX, -0.48f, kFrontZ}},
	{"Damper", 1, {0.28f, -0.01f, 0.10f}, {0.255f, -0.70f, -1.02f}},
	{"Damper", 1, {-0.28f, -0.01f, 0.10f}, {-0.255f, -0.70f, -1.02f}},
	// Radius arms back from under the front axle to the chassis brackets under the footwells; a Panhard rod from
	// the left of the axle to the right rail.
	{"Radius_Arm", 0, {0.40f, -0.05f, 0.0f}, {0.37f, -0.915f, 0.51f}},
	{"Radius_Arm", 0, {-0.40f, -0.05f, 0.0f}, {-0.37f, -0.915f, 0.51f}},
	{"Link_Bar", 0, {0.41f, 0.03f, 0.12f}, {-0.345f, -0.72f, 1.72f}},
	// Rear trailing links forward to brackets under the rails, and the A-frame from the ball joint by the diff to
	// the crossmember ahead of the axle.
	{"Link_Bar", 1, {0.40f, -0.05f, 0.0f}, {0.37f, -0.915f, -0.45f}},
	{"Link_Bar", 1, {-0.40f, -0.05f, 0.0f}, {-0.37f, -0.915f, -0.45f}},
	{"Link_Bar", 1, {0.15f, 0.15f, 0.0f}, {0.26f, -0.75f, -0.81f}},
	{"Link_Bar", 1, {0.15f, 0.15f, 0.0f}, {-0.26f, -0.75f, -0.81f}},
	// Prop shafts from the transfer box's flanges to the pinion flanges (the front diff's nose points back).
	{"Prop_Shaft", 0, {-0.17f, 0.0f, -0.27f}, {-0.22f, -0.70f, 0.64f}},
	{"Prop_Shaft", 1, {-0.17f, 0.0f, 0.27f}, {-0.22f, -0.70f, 0.23f}},
};

void transformPoint(const float m[16], const float p[3], float out[3])
{
	for (int k = 0; k < 3; ++k)
		out[k] = m[k] * p[0] + m[4 + k] * p[1] + m[8 + k] * p[2] + m[12 + k];
}

} // namespace

void chassisDraw(const Model& truck, const float bodyMtx[16], float drawnSink, int shadowMask)
{
	static const char* const kAxleNodes[2] = {"Axle_Front", "Axle_Rear"};
	if (modelNode(truck, kAxleNodes[0]) < 0 || modelNode(truck, kAxleNodes[1]) < 0)
		return;
	float axleMtx[2][16];
	for (int i = 0; i < 2; ++i) {
		simAxleTransform(i, axleMtx[i]);
		axleMtx[i][13] -= drawnSink;
		modelDraw(truck, kAxleNodes[i], axleMtx[i], shadowMask);
	}
	for (const Link& link : kLinks) {
		if (modelNode(truck, link.node) < 0)
			continue;
		float a[3], b[3];
		transformPoint(axleMtx[link.axle], link.a, a);
		transformPoint(bodyMtx, link.b, b);
		// The mesh runs along +z from 0 to 1: z along a -> b, scaled to its length, x and y any pair across it.
		const float d[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
		const float length = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
		if (length < 1e-4f)
			continue;
		const float z[3] = {d[0] / length, d[1] / length, d[2] / length};
		const float helper[3] = {std::abs(z[0]) < 0.9f ? 1.0f : 0.0f, std::abs(z[0]) < 0.9f ? 0.0f : 1.0f, 0.0f};
		float x[3] = {helper[1] * z[2] - helper[2] * z[1], helper[2] * z[0] - helper[0] * z[2], helper[0] * z[1] - helper[1] * z[0]};
		const float xl = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
		for (float& v : x)
			v /= xl;
		const float y[3] = {z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]};
		const float mtx[16] = {x[0], x[1], x[2], 0.0f, y[0], y[1], y[2], 0.0f, z[0] * length, z[1] * length, z[2] * length, 0.0f,
			a[0], a[1], a[2], 1.0f};
		modelDraw(truck, link.node, mtx, shadowMask);
	}
}
