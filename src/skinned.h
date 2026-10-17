#pragma once

#include "render.h"

#include <string>
#include <vector>

// A skinned, animated glTF/GLB model (the animals): its meshes bound to one skeleton, and the file's animation
// clips, sampled and blended into a pose on the CPU and drawn by render.cpp's meshDrawSkinned.
struct SkinnedPart
{
	Mesh mesh;
	bgfx::TextureHandle texture, metalRough;
	float material[4], pbr[4]; // as ModelPart's
};

struct AnimChannel
{
	int node;
	int path; // 0 translation, 1 rotation (quaternion xyzw), 2 scale
	bool step;
	std::vector<float> times, values;
};

struct AnimClip
{
	std::string name;
	float duration = 0.0f; // s
	std::vector<AnimChannel> channels;
};

struct SkinnedModel
{
	std::vector<SkinnedPart> parts;
	std::vector<std::string> names;    // per glTF node
	std::vector<int> parent;           // per glTF node, -1 at a root
	std::vector<int> order;            // nodes, parents before their children
	std::vector<std::vector<float>> rest; // per node: translation 3, rotation 4, scale 3
	std::vector<int> joints;           // the skin's joints (nodes), in its order: the shader's bones
	std::vector<std::vector<float>> inverseBind; // per joint, 16 (column-major)
	std::vector<AnimClip> clips;
	std::vector<bgfx::TextureHandle> textures;
	float min[3], max[3]; // the bind pose's bounds in the scene's frame
	int triangles = 0;
};

// False if the file is missing, not a glTF it can read, or has no skinned mesh; the model is left empty.
bool skinnedLoad(const char* path, SkinnedModel& model);
void skinnedDestroy(SkinnedModel& model);
// Index of the named clip, -1 if none.
int skinnedClip(const SkinnedModel& model, const char* name);

// One clip at a time in its own timeline, weighted; the weights of a pose sum to about 1 (normalised anyway).
struct PoseLayer
{
	int clip;
	float time;   // s, wrapped into the clip
	float weight;
};
// The skinning matrices for the shader, 12 floats a joint (meshDrawSkinned). holdNode: a node whose translation's
// horizontal part (x and z, in its parent's frame) is held at its rest, so a clip that walks off (root motion) stays
// on the spot; -1 for none.
void skinnedPose(const SkinnedModel& model, const PoseLayer* layers, int count, int holdNode, std::vector<float>& bones);
// Every part, posed, placed by mtx (the scene's frame to the map's).
void skinnedDraw(const SkinnedModel& model, const float mtx[16], const std::vector<float>& bones, int shadowMask = kShadowAll);
// The node with this name, -1 if none.
int skinnedNode(const SkinnedModel& model, const char* name);
