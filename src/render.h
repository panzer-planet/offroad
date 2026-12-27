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

struct TexturedVertex
{
	float x, y, z;
	float nx, ny, nz;
	float u, v;
};

// A skinned model's vertex (render.cpp meshDrawSkinned): up to four bones (indices into the pose) and their weights.
struct SkinnedVertex
{
	float x, y, z;
	float nx, ny, nz;
	float u, v;
	float bones[4];
	float weights[4];
};
constexpr int kMaxBones = 128; // shaders/skin.sh

struct Mesh
{
	bgfx::VertexBufferHandle vb;
	bgfx::IndexBufferHandle ib;
};

bool renderInit(void* nwh, void* ndt, int width, int height);
void renderShutdown();
void renderResize(int width, int height);
// Graphics settings: msaa 0 off, 1 2x, 2 4x, 3 8x, 4 TAA (temporal, without MSAA); farPlane (m): the view distance, the scene fading
// into the sky over its last quarter; bloom: the glow round bright light; clouds 0 none, 1 a flat layer,
// 2 volumetric; ao: ambient occlusion, under TAA or without anti-aliasing only (it needs the scene's depth);
// reflections: the probe's faces redrawn a frame (renderProbeFace), 0 none (the glossy draws reflect the sky only);
// anisotropy: the samplers' anisotropic filtering at the device's most (bgfx ignores their flags without it).
void renderSetOptions(bool vsync, int msaa, int cascades, float farPlane, bool bloom, int clouds, bool ao, int reflections, bool anisotropy);
// The reflection probe the glossy draws (meshDrawTextured) reflect: a cube round centre (map coordinates, the truck's),
// one face or two redrawn a frame in turn. After renderBeginFrame: for k = 0, 1, ... while it returns true, draw the
// probe's share of the world (terrain, buildings, the big scenery: renderViewProj is the face's while it lasts, and
// nothing casts shadows); false when this frame's faces are done, the draws going to the scene again.
bool renderProbeFace(int k, const float centre[3]);
// The camera's effects (NOTES.md graphics 4), set each frame (the title has the blurs whatever the settings): motion
// blur (a 180 degree shutter), depth of field (renderSetFocus) and the sun's lens flare. The blurs need the scene's
// depth, so they're off under MSAA; the flare works in every mode.
void renderSetPost(bool motionBlur, bool depthOfField, bool lensFlare);
// The depth of field: the distance in focus (m from the eye) and the blur, a thin lens's circle of confusion at
// infinity as a share of the screen's height (blur x |1 - focus / distance| at any distance); 0 none.
void renderSetFocus(float distance, float blur);
// Things moving on their own, for the motion blur: slot 0-4 is at model (map coordinates) this frame, its box
// min..max in its own frame, round about its x axis (a wheel) or not. Set each frame it's drawn; the first match
// counts, so the wheels before the body. The rest of the scene stands still.
void renderMotionObject(int slot, const float model[16], const float min[3], const float max[3], bool round);
// Everything the lit shaders know about the light, set once a frame (before renderBeginFrame) and
// read by every lit shader through u_light (lighting.sh). The sky model (sky.h skyLighting) fills it
// from the sun, the moon and the atmosphere. Nothing else may hard-code a light colour. The "sun" is the
// key light: the sun by day, the moon at night (it casts the shadows).
struct Lighting
{
	float sunDir[3] = {0.4f, 0.8f, 0.3f};          // towards the key light, normalised on use
	float sunColor[3] = {1.0f, 0.95f, 0.85f};
	// Sky-lit ambient: the light from the sky and the ground reaching a surface facing n, over pi (what
	// the albedo multiplies), as c + d.n per channel, rows (c, dx, dy, dz): L1 spherical harmonics.
	float ambient[3][4] = {{0.32f, 0.0f, 0.1f, 0.0f}, {0.35f, 0.0f, 0.15f, 0.0f}, {0.385f, 0.0f, 0.215f, 0.0f}};
	float glow[3] = {};                             // the sky brightening round the moon at night
	float glowPower = 48.0f;                        // its falloff
	float night[3] = {};                            // airglow, stars and the moonlit sky, on the sky and the haze
	float clearColor[3] = {0.604f, 0.722f, 0.831f};
	// Drawn on the sky dome only: the real sun's disc, the moon's (lit by the sun, so it shows its
	// phase) and the stars, each a brightness (0 = hidden).
	float sun[3] = {0.4f, 0.8f, 0.3f};
	float sunDisc = 0.0f;
	float moonDir[3] = {0.0f, -1.0f, 0.0f};
	float moonDisc = 0.0f;
	float stars = 0.0f;
	float exposure = 1.0f; // scene light -> screen, for the tonemap (eye adaptation in main)
	// For the atmosphere's lookup tables (render.cpp): the eye's altitude (m above sea level), the air's
	// haze (sky.h Atmosphere) and the sky's radiance per unit of the tables (the sun outside the air x pi,
	// x the twilight lift).
	float altitude = 0.0f, haze = 1.0f;
	float skyGain[3] = {3.3f, 3.4f, 3.7f};
	float sunTop[3] = {1.0f, 1.0f, 1.0f}; // the sun's light outside the air (lights the clouds through it)
	// Clouds (sky.h cloudThickness): the share of the sky they cover (map.json "clouds") and the layer's
	// base (m, worldHeight's scale; map.json "cloudBase" is above sea level).
	float clouds = 0.35f, cloudBase = 1500.0f;
};
// The atmosphere's tables from sky.h skyAtmosphere, uploaded when they change.
struct Atmosphere;
void renderSetAtmosphere(const Atmosphere& atmosphere);
void renderSetLighting(const Lighting& lighting);
// Headlights, two spot lights from the lamps (world positions), pointing along forward with up the
// truck's up; mode 0 off, 1 low beam (aimed down, cut off above the lamps), 2 high beam. Every lit
// shader adds them (lighting.sh headlights). Set once a frame, before the draws.
void renderSetHeadlights(int mode, const float lamps[2][3], const float forward[3], const float up[3]);
// The tail and brake lights' red light, from the lamps (world positions) over the half behind the truck
// (renderSetHeadlights' forward, so set after it); strength each, 0 off. Every lit shader adds it (lighting.sh tailLights).
void renderSetTailLights(const float lamps[2][3], float strength);
// Right-handed, y-up, matching Jolt. Positions given to the renderer are map coordinates; it draws
// relative to a floating origin near the eye (render.cpp s_origin).
// focus: unused (the shadow cascades are fitted to the view, kSplits).
void renderBeginFrame(int width, int height, const float eye[3], const float at[3], const float focus[3]);
// The vertical field of view, degrees (60 unless set; the title's shots set their own), from the next renderBeginFrame.
void renderSetFov(float degrees);
// The scene's near plane, m (0.5 by default): on foot the eyes come within a few tenths of a wall.
void renderSetNear(float metres);
// Sun shadows: up to 3 cascades fitted to slices of the view frustum (see renderSetOptions).
// Casters say which cascades they cast into with a bit mask; kShadowNear = the first two (things
// near the truck), kShadowAll = every cascade. The cascade's bounding sphere, for picking casters.
constexpr int kMaxCascades = 3;
constexpr int kShadowNear = 0x3, kShadowAll = 0x7;
int renderShadowCascades();
// The cascades a caster within radius of centre can shadow anything in. Receivers pick their cascade
// by distance from the eye, so a caster only goes into those whose distance band its reach overlaps:
// the truck seen from the chase camera needs only the first.
int renderShadowMask(const float centre[3], float radius);
void renderShadowSphere(int cascade, float centre[3], float& radius);
// The cascades a terrain node (world box) casts into: those whose sphere, swept up-sun as far as
// casters reach, touches it, so a hill outside the view still shadows the valley. Not the first
// cascade while the sun is high (terrain shadows itself through hills, not its own bumps, and the
// first cascade's texel is finer than the grid), but at a low sun the hills' shadows reach the
// truck and the first cascade must have them too, or a ring of light follows the camera.
int renderTerrainShadowMask(const float min[3], const float max[3]);
void renderEndFrame();
// Writes the next frame to path as a TGA (for measuring scripts).
void renderScreenshot(const char* path);
// True once the clouds' maps are on the GPU (generated or read from the cache at startup).
bool renderCloudsReady();

struct ImDrawData;
// Call after ImGui::CreateContext / before DestroyContext.
void renderImguiInit();
void renderImguiShutdown();
// Draws over the 3D view. Call between renderBeginFrame and renderEndFrame.
void renderImgui(ImDrawData* data);

// Terrain vertices carry blend weights for the ground textures (0-255) in the order grass, earth,
// rock, sand (weights) then mud, gravel, plus the grass field's density and colour bias there
// (weights2, grassAt), and the height the parent LOD level gives at this vertex, for the geomorph
// (terrain.cpp).
constexpr int kGroundTextures = 6;
struct TerrainVertex
{
	float x, y, z;
	int16_t normal[4]; // x, y, z (normalized) x the sky's share past the hills round it (terrain.cpp), and the cavity
	uint32_t weights, weights2;
	float parentY;     // the geomorph's target height
	int16_t frame[2];  // the nearest road's frame (worldRoad's RoadPoint): cm across (+ on the kerb side), dm along mod kRoadAlongWrap
	uint32_t road;     // bytes: unpaved road's blend weight, style (terrain.cpp), road half width x 8, tarmac's weight
};                     // 40 bytes, as before roads stage 3: every 8 more cost ~0.35 ms GPU on the cape (M-series)
constexpr float kRoadAlongWrap = 3240.0f; // m, a multiple of the dashes' periods (fs_terrain)
const bgfx::VertexLayout& terrainVertexLayout();
// JPEG/PNG colour image from disk (sRGB), mipmapped. Invalid handle if it can't be read.
bgfx::TextureHandle textureLoadFile(const char* path);
// The buildings' materials (dir: assets/textures/buildings/, tools/prepare_building_textures.py), once after renderInit;
// without them fs_lit draws the buildings in their plain colours.
void renderLoadBuildingMaterials(const char* dir);
// One terrain node, its vertices relative to corner (map coordinates). lod: eye xyz relative to the
// corner, then morph start and 1 / morph length (m).
void meshDrawTerrainNode(bgfx::VertexBufferHandle vb, bgfx::IndexBufferHandle ib, const float corner[3],
	const bgfx::TextureHandle textures[kGroundTextures], const float lod[8], int shadowMask);
// The same node into the shadow cascades in the mask only, not drawn: ground outside the view that shades it.
void meshCastTerrainNode(bgfx::VertexBufferHandle vb, bgfx::IndexBufferHandle ib, const float corner[3], int shadowMask);
// This frame's view-projection (column-major), for culling.
void renderViewProj(float out[16]);

// Instanced scenery: one TexturedVertex mesh drawn count times. An instance is the model matrix's
// four columns (xyz of the first three; the fourth is the translation) with the fade in col0.w:
// (0, 1] keeps the pixels whose screen noise is under it, [-1, 0) the others, 1 = solid.
struct Instance
{
	float col0[4], col1[4], col2[4], col3[4];
};
// A vehicle's window glass (fs_glass): blended over everything drawn so far, the dust too (after dustDraw). through:
// the share of what's behind it that it lets through head on (its tint); the rest it reflects, more at a grazing angle.
void meshDrawGlass(const Mesh& mesh, float through, const float model[16]);
// The cab (model.h Model cabin, in the body's frame) placed by the body's matrix, before dustDraw: no dust inside it.
// nullptr: no cab.
void renderSetCabin(const float body[16], const float min[3], const float max[3]);
// sway: in the wind (wind.sh), for plants; false for rocks.
void meshDrawInstanced(const Mesh& mesh, bgfx::TextureHandle texture, const float material[4], const Instance* instances,
	int count, int shadowMask, bool sway = true);
// Impostor cards from an atlas of 8 azimuth views: instance col0 = (x, y, z, fade),
// col1 = (yaw radians, card size m, card centre height m, 0). Face the eye, no shadows. tint: rgb
// on the atlas colour, like the model's.
void meshDrawImpostors(bgfx::TextureHandle atlas, const float tint[3], const Instance* instances, int count, const float eye[3]);

// Grass (grass.cpp): a clump mesh (TexturedVertex, unit height; u = per-blade random) drawn for
// count instances from a static buffer of grassInstanceLayout: (x, y, z, yaw, height m, scale,
// colour bias, rnd). renderSetGrass, once a frame before the grass and the terrain: the season's
// greenness (0 straw .. 1 green), full density out to fadeStart m and none past fadeEnd, the preset
// density, and up to 8 spheres (x, y, z, radius) the blades lean away from.
const bgfx::VertexLayout& grassInstanceLayout();
void renderSetGrass(float season, float fadeStart, float fadeEnd, float density, const float push[8][4]);
// The instances' positions are relative to corner (map coordinates); morph: vs_grass's morph into the
// next LOD (start m, 1 / length m, the next LOD's width over this one's, this LOD's blade width m).
void meshDrawGrass(const Mesh& clump, bgfx::VertexBufferHandle instances, uint32_t count, const float corner[3],
	const float morph[4]);

struct Billboard
{
	float x, y, z;
	float size;    // m across
	uint32_t abgr; // alpha is opacity at the centre
};
// The sea (map.json seaLevel): level in worldHeight's scale, halfSize where the map (and its seabed)
// ends. renderSea draws it round the eye, after everything solid and before the billboards.
void renderSetSea(bool sea, float level, float halfSize);
// The mountains' rock for fs_terrain: linear rgb seen whole, and its strata 0-1 (world.h WorldMap::rock); soil
// multiplies the earth and gravel textures (linear, world.h WorldMap::soil).
void renderSetRock(const float rock[4], const float soil[3]);
void renderSea();
// Inland water (terrain.cpp, world.h worldWaterQuads): a mesh of its surface, its vertices relative to corner (map
// coordinates), drawn as the sea is.
void renderWater(const Mesh& mesh, const float corner[3]);

// Sprites blended over the scene, drawn after everything solid. kPuff soft and round, facing the camera
// (dust); kFoam a broken ring lying level (foam on the water); kDrops a tight bright core (water spray).
enum BillboardShape { kPuff, kFoam, kDrops, kLines };
// Lines (x, y, z pairs, world space) in one colour over everything: the F3 view's collider wireframe.
void renderLines(const float* xyz, int points, uint32_t abgr);
void renderBillboards(const Billboard* billboards, int count, BillboardShape shape = kPuff);
// The play area's edge as a faint curtain (main.cpp drawBarrier, fs_barrier), blended like the billboards: one strip of
// count columns along the line, each [x, ground y, z, m along it] (map metres), standing height m; centre the point on
// the line nearest the truck, radius the falloff's width (m) round it, fade 0..1 with the truck's distance, push 0..1
// the edge wall pushing.
void renderBarrier(const float* columns, int count, float height, const float centre[3], float radius, float fade, float push);
// The truck's wet paint and tyres for the textured draws until it's cleared (nullptr): up is its up axis
// (unit), line the map point on its water line, amount 0 dry .. 1 just out of the water.
void renderSetWet(const float up[3], const float line[3], float amount);

Mesh meshCreate(const std::vector<Vertex>& verts, const std::vector<uint32_t>& indices);
Mesh meshBox(float hx, float hy, float hz, uint32_t abgr);
// Axis along X. Caps alternate two colours so wheel rotation is visible.
Mesh meshCylinder(float radius, float halfWidth, uint32_t tread, uint32_t hubA, uint32_t hubB);
void meshDestroy(const Mesh& mesh);
Mesh meshCreateTextured(const std::vector<TexturedVertex>& verts, const std::vector<uint32_t>& indices);
// RGBA8 pixels, top row first; mipmaps are generated. srgb: colour (sampled as linear light); false for
// data (glTF metal-rough).
bgfx::TextureHandle textureCreateRgba8(int width, int height, const void* pixels, bool srgb = true);
// material: rgb tints the texture, a is the alpha cut-off (0 for opaque). metalRough is the glTF
// texture (green roughness, blue metalness), scaled by pbr.x (roughness) and pbr.y (metallic). emission: a lamp's lens
// lit, glowing its own colour (the textured base colour) x this over the lighting, 0 unlit.
void meshDrawTextured(const Mesh& mesh, bgfx::TextureHandle texture, bgfx::TextureHandle metalRough,
	const float material[4], const float pbr[4], const float model[16], int shadowMask = kShadowAll, float emission = 0.0f);
Mesh meshCreateSkinned(const std::vector<SkinnedVertex>& verts, const std::vector<uint32_t>& indices);
// meshDrawTextured with a pose: bones x 12 floats, each bone's skinning matrix (its pose times its inverse bind, in the
// model's frame) as the top three rows of the 4x4, row by row; at most kMaxBones.
void meshDrawSkinned(const Mesh& mesh, bgfx::TextureHandle texture, bgfx::TextureHandle metalRough, const float material[4],
	const float pbr[4], const float model[16], const float* bones, int boneCount, int shadowMask = kShadowAll);
// opacity < 1 blends; draw those last. glow lights the vertices whose colour alpha is under 1 (lit windows,
// by 1 - alpha) with warm lamplight, 0 by day; shadowMask: the cascades it casts into. building 1 (a chunk) or 2
// (the far town's boxes): its vertex alpha is a material instead (fs_lit: lit window, corrugated iron, plaster),
// and the two cross-fade, dithered, over the 500 m before fadeEnd.
void meshDraw(const Mesh& mesh, const float model[16], float opacity = 1.0f, float glow = 0.0f, int shadowMask = kShadowNear,
	int building = 0, float fadeEnd = 0.0f, uint32_t indices = UINT32_MAX); // indices: the first n only (the far town's LOD)
