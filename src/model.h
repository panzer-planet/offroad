#pragma once

#include "render.h"

#include <string>
#include <vector>

// A textured glTF/GLB model, kept as named parts (one per mesh node) so each can be placed on
// its own: the body on the chassis, each wheel on its hub.
struct ModelPart
{
	Mesh mesh;
	bgfx::TextureHandle texture;
	bgfx::TextureHandle metalRough;
	float material[4]; // base colour factor rgb, alpha cut-off
	float pbr[4];      // roughness factor, metallic factor, -, clear coat (shadeGlossy)
	std::string materialName;
	float min[3], max[3]; // bounds in the node's frame, e.g. to find the headlamps
	bool glass;           // window glass (material Glass, glass or window_glass): cut out here, drawn by modelDrawGlass
};

struct Model
{
	std::vector<std::string> names;              // node names
	std::vector<std::vector<ModelPart>> nodes;   // one entry per name, a part per primitive
	std::vector<std::vector<float>> positions;   // per name: xyz of every vertex, e.g. for colliders
	std::vector<int> triangles;                  // per name
	std::vector<bgfx::TextureHandle> textures;
	// The cab: the Body node's window glass's bounds, down to about the floor (its frame), for renderSetCabin. A
	// station wagon's is the whole body, a single cab's only the cab. hasCabin false without glass.
	bool hasCabin = false;
	float cabinMin[3], cabinMax[3];
};

// A GLB's embedded image, decoded and mipped (skinned.cpp too); invalid if it isn't embedded or won't decode.
struct cgltf_image;
bgfx::TextureHandle modelLoadTexture(const cgltf_image* image, bool srgb);
// False if the file is missing or not a glTF it can read; the model is left empty.
bool modelLoad(const char* path, Model& model);
void modelDestroy(Model& model);
// Draws the named node's meshes in the given frame. The node's own placement in the file is
// ignored: the caller decides where it goes. Unknown names draw nothing.
// shadowMask: the cascades it casts into (render.h), 0 for none.
void modelDraw(const Model& model, const char* node, const float mtx[16], int shadowMask = kShadowAll);
// The lamps' lenses lit from here on (render.h meshDrawTextured's emission): head on materials Main_Headlights, tail on
// Lamp_Red (tail and brake lights in one, as on all three vehicles); 0 unlit.
void modelSetLamps(float head, float tail);
// The named node's window glass, tinted and reflecting (render.h meshDrawGlass), after the dust.
void modelDrawGlass(const Model& model, const char* node, const float mtx[16]);
// Vertex positions of the named node (empty if unknown).
const std::vector<float>& modelPositions(const Model& model, const char* node);
// Index of the named node, -1 if unknown.
int modelNode(const Model& model, const char* node);
