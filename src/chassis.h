#pragma once

struct Model;

// The live axles and the links hanging the body on them, for a model that has them (the Defender,
// tools/add_defender_chassis.py): nodes Axle_Front and Axle_Rear drawn on the sim's axle frames, and the
// unit-length Coil, Damper, Link_Bar, Radius_Arm and Prop_Shaft meshes stretched each frame from an anchor on
// an axle to one on the body, so they heave, roll, compress and extend with the sim. A model without the nodes
// (the LC79, the Corolla) draws nothing here. bodyMtx: the body's, sunk as drawn; drawnSink the same for the
// axles; shadowMask as the truck's.
void chassisDraw(const Model& truck, const float bodyMtx[16], float drawnSink, int shadowMask);
