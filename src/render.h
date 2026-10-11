#pragma once

#include <bgfx/bgfx.h>
#include <cstdint>
#include <vector>

struct Vertex
{
	float x, y, z;
	float nx, ny, nz;
	uint32_t abgr;
};

struct Mesh
{
	bgfx::VertexBufferHandle vb;
	bgfx::IndexBufferHandle ib;
};

bool renderInit(void* nwh, void* ndt, int width, int height);
void renderShutdown();
void renderResize(int width, int height);
// Right-handed, y-up, matching Jolt.
void renderBeginFrame(int width, int height, const float eye[3], const float at[3]);
void renderEndFrame();

struct ImDrawData;
// Call after ImGui::CreateContext / before DestroyContext.
void renderImguiInit();
void renderImguiShutdown();
// Draws over the 3D view. Call between renderBeginFrame and renderEndFrame.
void renderImgui(ImDrawData* data);

Mesh meshCreate(const std::vector<Vertex>& verts, const std::vector<uint32_t>& indices);
Mesh meshBox(float hx, float hy, float hz, uint32_t abgr);
// Axis along X. Caps alternate two colours so wheel rotation is visible.
Mesh meshCylinder(float radius, float halfWidth, uint32_t tread, uint32_t hubA, uint32_t hubB);
void meshDestroy(const Mesh& mesh);
// opacity < 1 blends; draw those last.
void meshDraw(const Mesh& mesh, const float model[16], float opacity = 1.0f);
