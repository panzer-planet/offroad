#include "render.h"
#include "paths.h"
#include "rut.h"
#include "sky.h"

#include <bimg/bimg.h>
#include <bimg/decode.h>
#include <bx/allocator.h>
#include <bx/math.h>
#include <bx/platform.h>

// Shaders are compiled to headers by CMake; we only build the default profiles, not WGSL.
#define BGFX_PLATFORM_SUPPORTS_WGSL 0
#include <bgfx/embedded_shader.h>
#include <generated/shaders/spirv/vs_lit.sc.bin.h>
#include <generated/shaders/spirv/fs_lit.sc.bin.h>
#include <generated/shaders/spirv/vs_tex.sc.bin.h>
#include <generated/shaders/spirv/fs_tex.sc.bin.h>
#include <generated/shaders/spirv/fs_glass.sc.bin.h>
#include <generated/shaders/spirv/vs_shadow.sc.bin.h>
#include <generated/shaders/spirv/vs_skin.sc.bin.h>
#include <generated/shaders/spirv/vs_shadow_skin.sc.bin.h>
#include <generated/shaders/spirv/fs_shadow.sc.bin.h>
#include <generated/shaders/spirv/vs_dust.sc.bin.h>
#include <generated/shaders/spirv/fs_dust.sc.bin.h>
#include <generated/shaders/spirv/fs_barrier.sc.bin.h>
#include <generated/shaders/spirv/vs_sky.sc.bin.h>
#include <generated/shaders/spirv/fs_sky.sc.bin.h>
#include <generated/shaders/spirv/vs_terrain.sc.bin.h>
#include <generated/shaders/spirv/fs_terrain.sc.bin.h>
#include <generated/shaders/spirv/vs_foliage.sc.bin.h>
#include <generated/shaders/spirv/fs_foliage.sc.bin.h>
#include <generated/shaders/spirv/vs_shadow_inst.sc.bin.h>
#include <generated/shaders/spirv/vs_impostor.sc.bin.h>
#include <generated/shaders/spirv/fs_impostor.sc.bin.h>
#include <generated/shaders/spirv/vs_grass.sc.bin.h>
#include <generated/shaders/spirv/fs_grass.sc.bin.h>
#include <generated/shaders/spirv/fs_tonemap.sc.bin.h>
#include <generated/shaders/spirv/fs_bloom.sc.bin.h>
#include <generated/shaders/spirv/vs_water.sc.bin.h>
#include <generated/shaders/spirv/fs_water.sc.bin.h>
#include <generated/shaders/spirv/fs_skyview.sc.bin.h>
#include <generated/shaders/spirv/fs_aerial.sc.bin.h>
#include <generated/shaders/spirv/fs_clouds.sc.bin.h>
#include <generated/shaders/spirv/fs_taa.sc.bin.h>
#include <generated/shaders/spirv/fs_aodepth.sc.bin.h>
#include <generated/shaders/spirv/fs_ao.sc.bin.h>
#include <generated/shaders/spirv/fs_aofilter.sc.bin.h>
#include <generated/shaders/spirv/fs_velocity.sc.bin.h>
#include <generated/shaders/spirv/fs_motion.sc.bin.h>
#include <generated/shaders/spirv/fs_dof.sc.bin.h>
#include <generated/shaders/spirv/fs_flare.sc.bin.h>
#include <generated/shaders/glsl/vs_lit.sc.bin.h>
#include <generated/shaders/glsl/fs_lit.sc.bin.h>
#include <generated/shaders/glsl/vs_tex.sc.bin.h>
#include <generated/shaders/glsl/fs_tex.sc.bin.h>
#include <generated/shaders/glsl/fs_glass.sc.bin.h>
#include <generated/shaders/glsl/vs_shadow.sc.bin.h>
#include <generated/shaders/glsl/vs_skin.sc.bin.h>
#include <generated/shaders/glsl/vs_shadow_skin.sc.bin.h>
#include <generated/shaders/glsl/fs_shadow.sc.bin.h>
#include <generated/shaders/glsl/vs_dust.sc.bin.h>
#include <generated/shaders/glsl/fs_dust.sc.bin.h>
#include <generated/shaders/glsl/fs_barrier.sc.bin.h>
#include <generated/shaders/glsl/vs_sky.sc.bin.h>
#include <generated/shaders/glsl/fs_sky.sc.bin.h>
#include <generated/shaders/glsl/vs_terrain.sc.bin.h>
#include <generated/shaders/glsl/fs_terrain.sc.bin.h>
#include <generated/shaders/glsl/vs_foliage.sc.bin.h>
#include <generated/shaders/glsl/fs_foliage.sc.bin.h>
#include <generated/shaders/glsl/vs_shadow_inst.sc.bin.h>
#include <generated/shaders/glsl/vs_impostor.sc.bin.h>
#include <generated/shaders/glsl/fs_impostor.sc.bin.h>
#include <generated/shaders/glsl/vs_grass.sc.bin.h>
#include <generated/shaders/glsl/fs_grass.sc.bin.h>
#include <generated/shaders/glsl/fs_tonemap.sc.bin.h>
#include <generated/shaders/glsl/fs_bloom.sc.bin.h>
#include <generated/shaders/glsl/vs_water.sc.bin.h>
#include <generated/shaders/glsl/fs_water.sc.bin.h>
#include <generated/shaders/glsl/fs_skyview.sc.bin.h>
#include <generated/shaders/glsl/fs_aerial.sc.bin.h>
#include <generated/shaders/glsl/fs_clouds.sc.bin.h>
#include <generated/shaders/glsl/fs_taa.sc.bin.h>
#include <generated/shaders/glsl/fs_aodepth.sc.bin.h>
#include <generated/shaders/glsl/fs_ao.sc.bin.h>
#include <generated/shaders/glsl/fs_aofilter.sc.bin.h>
#include <generated/shaders/glsl/fs_velocity.sc.bin.h>
#include <generated/shaders/glsl/fs_motion.sc.bin.h>
#include <generated/shaders/glsl/fs_dof.sc.bin.h>
#include <generated/shaders/glsl/fs_flare.sc.bin.h>
#include <generated/shaders/essl/vs_lit.sc.bin.h>
#include <generated/shaders/essl/fs_lit.sc.bin.h>
#include <generated/shaders/essl/vs_tex.sc.bin.h>
#include <generated/shaders/essl/fs_tex.sc.bin.h>
#include <generated/shaders/essl/fs_glass.sc.bin.h>
#include <generated/shaders/essl/vs_shadow.sc.bin.h>
#include <generated/shaders/essl/vs_skin.sc.bin.h>
#include <generated/shaders/essl/vs_shadow_skin.sc.bin.h>
#include <generated/shaders/essl/fs_shadow.sc.bin.h>
#include <generated/shaders/essl/vs_dust.sc.bin.h>
#include <generated/shaders/essl/fs_dust.sc.bin.h>
#include <generated/shaders/essl/fs_barrier.sc.bin.h>
#include <generated/shaders/essl/vs_sky.sc.bin.h>
#include <generated/shaders/essl/fs_sky.sc.bin.h>
#include <generated/shaders/essl/vs_terrain.sc.bin.h>
#include <generated/shaders/essl/fs_terrain.sc.bin.h>
#include <generated/shaders/essl/vs_foliage.sc.bin.h>
#include <generated/shaders/essl/fs_foliage.sc.bin.h>
#include <generated/shaders/essl/vs_shadow_inst.sc.bin.h>
#include <generated/shaders/essl/vs_impostor.sc.bin.h>
#include <generated/shaders/essl/fs_impostor.sc.bin.h>
#include <generated/shaders/essl/vs_grass.sc.bin.h>
#include <generated/shaders/essl/fs_grass.sc.bin.h>
#include <generated/shaders/essl/fs_tonemap.sc.bin.h>
#include <generated/shaders/essl/fs_bloom.sc.bin.h>
#include <generated/shaders/essl/vs_water.sc.bin.h>
#include <generated/shaders/essl/fs_water.sc.bin.h>
#include <generated/shaders/essl/fs_skyview.sc.bin.h>
#include <generated/shaders/essl/fs_aerial.sc.bin.h>
#include <generated/shaders/essl/fs_clouds.sc.bin.h>
#include <generated/shaders/essl/fs_taa.sc.bin.h>
#include <generated/shaders/essl/fs_aodepth.sc.bin.h>
#include <generated/shaders/essl/fs_ao.sc.bin.h>
#include <generated/shaders/essl/fs_aofilter.sc.bin.h>
#include <generated/shaders/essl/fs_velocity.sc.bin.h>
#include <generated/shaders/essl/fs_motion.sc.bin.h>
#include <generated/shaders/essl/fs_dof.sc.bin.h>
#include <generated/shaders/essl/fs_flare.sc.bin.h>
#if BX_PLATFORM_OSX
#	include <generated/shaders/metal/vs_lit.sc.bin.h>
#	include <generated/shaders/metal/fs_lit.sc.bin.h>
#	include <generated/shaders/metal/vs_tex.sc.bin.h>
#	include <generated/shaders/metal/fs_tex.sc.bin.h>
#	include <generated/shaders/metal/fs_glass.sc.bin.h>
#	include <generated/shaders/metal/vs_shadow.sc.bin.h>
#	include <generated/shaders/metal/vs_skin.sc.bin.h>
#	include <generated/shaders/metal/vs_shadow_skin.sc.bin.h>
#	include <generated/shaders/metal/fs_shadow.sc.bin.h>
#	include <generated/shaders/metal/vs_dust.sc.bin.h>
#	include <generated/shaders/metal/fs_dust.sc.bin.h>
#	include <generated/shaders/metal/fs_barrier.sc.bin.h>
#	include <generated/shaders/metal/vs_sky.sc.bin.h>
#	include <generated/shaders/metal/fs_sky.sc.bin.h>
#	include <generated/shaders/metal/vs_terrain.sc.bin.h>
#	include <generated/shaders/metal/fs_terrain.sc.bin.h>
#	include <generated/shaders/metal/vs_foliage.sc.bin.h>
#	include <generated/shaders/metal/fs_foliage.sc.bin.h>
#	include <generated/shaders/metal/vs_shadow_inst.sc.bin.h>
#	include <generated/shaders/metal/vs_impostor.sc.bin.h>
#	include <generated/shaders/metal/fs_impostor.sc.bin.h>
#	include <generated/shaders/metal/vs_grass.sc.bin.h>
#	include <generated/shaders/metal/fs_grass.sc.bin.h>
#	include <generated/shaders/metal/fs_tonemap.sc.bin.h>
#	include <generated/shaders/metal/fs_bloom.sc.bin.h>
#	include <generated/shaders/metal/vs_water.sc.bin.h>
#	include <generated/shaders/metal/fs_water.sc.bin.h>
#	include <generated/shaders/metal/fs_skyview.sc.bin.h>
#	include <generated/shaders/metal/fs_aerial.sc.bin.h>
#	include <generated/shaders/metal/fs_clouds.sc.bin.h>
#	include <generated/shaders/metal/fs_taa.sc.bin.h>
#	include <generated/shaders/metal/fs_aodepth.sc.bin.h>
#	include <generated/shaders/metal/fs_ao.sc.bin.h>
#	include <generated/shaders/metal/fs_aofilter.sc.bin.h>
#	include <generated/shaders/metal/fs_velocity.sc.bin.h>
#	include <generated/shaders/metal/fs_motion.sc.bin.h>
#	include <generated/shaders/metal/fs_dof.sc.bin.h>
#	include <generated/shaders/metal/fs_flare.sc.bin.h>
#elif BX_PLATFORM_WINDOWS
#	include <generated/shaders/dxbc/vs_lit.sc.bin.h>
#	include <generated/shaders/dxbc/fs_lit.sc.bin.h>
#	include <generated/shaders/dxbc/vs_tex.sc.bin.h>
#	include <generated/shaders/dxbc/fs_tex.sc.bin.h>
#	include <generated/shaders/dxbc/fs_glass.sc.bin.h>
#	include <generated/shaders/dxbc/vs_shadow.sc.bin.h>
#	include <generated/shaders/dxbc/vs_skin.sc.bin.h>
#	include <generated/shaders/dxbc/vs_shadow_skin.sc.bin.h>
#	include <generated/shaders/dxbc/fs_shadow.sc.bin.h>
#	include <generated/shaders/dxbc/vs_dust.sc.bin.h>
#	include <generated/shaders/dxbc/fs_dust.sc.bin.h>
#	include <generated/shaders/dxbc/fs_barrier.sc.bin.h>
#	include <generated/shaders/dxbc/vs_sky.sc.bin.h>
#	include <generated/shaders/dxbc/fs_sky.sc.bin.h>
#	include <generated/shaders/dxbc/vs_terrain.sc.bin.h>
#	include <generated/shaders/dxbc/fs_terrain.sc.bin.h>
#	include <generated/shaders/dxbc/vs_foliage.sc.bin.h>
#	include <generated/shaders/dxbc/fs_foliage.sc.bin.h>
#	include <generated/shaders/dxbc/vs_shadow_inst.sc.bin.h>
#	include <generated/shaders/dxbc/vs_impostor.sc.bin.h>
#	include <generated/shaders/dxbc/fs_impostor.sc.bin.h>
#	include <generated/shaders/dxbc/vs_grass.sc.bin.h>
#	include <generated/shaders/dxbc/fs_grass.sc.bin.h>
#	include <generated/shaders/dxbc/fs_tonemap.sc.bin.h>
#	include <generated/shaders/dxbc/fs_bloom.sc.bin.h>
#	include <generated/shaders/dxbc/vs_water.sc.bin.h>
#	include <generated/shaders/dxbc/fs_water.sc.bin.h>
#	include <generated/shaders/dxbc/fs_skyview.sc.bin.h>
#	include <generated/shaders/dxbc/fs_aerial.sc.bin.h>
#	include <generated/shaders/dxbc/fs_clouds.sc.bin.h>
#	include <generated/shaders/dxbc/fs_taa.sc.bin.h>
#	include <generated/shaders/dxbc/fs_aodepth.sc.bin.h>
#	include <generated/shaders/dxbc/fs_ao.sc.bin.h>
#	include <generated/shaders/dxbc/fs_aofilter.sc.bin.h>
#	include <generated/shaders/dxbc/fs_velocity.sc.bin.h>
#	include <generated/shaders/dxbc/fs_motion.sc.bin.h>
#	include <generated/shaders/dxbc/fs_dof.sc.bin.h>
#	include <generated/shaders/dxbc/fs_flare.sc.bin.h>
#	include <generated/shaders/dxil/vs_lit.sc.bin.h>
#	include <generated/shaders/dxil/fs_lit.sc.bin.h>
#	include <generated/shaders/dxil/vs_tex.sc.bin.h>
#	include <generated/shaders/dxil/fs_tex.sc.bin.h>
#	include <generated/shaders/dxil/fs_glass.sc.bin.h>
#	include <generated/shaders/dxil/vs_shadow.sc.bin.h>
#	include <generated/shaders/dxil/vs_skin.sc.bin.h>
#	include <generated/shaders/dxil/vs_shadow_skin.sc.bin.h>
#	include <generated/shaders/dxil/fs_shadow.sc.bin.h>
#	include <generated/shaders/dxil/vs_dust.sc.bin.h>
#	include <generated/shaders/dxil/fs_dust.sc.bin.h>
#	include <generated/shaders/dxil/fs_barrier.sc.bin.h>
#	include <generated/shaders/dxil/vs_sky.sc.bin.h>
#	include <generated/shaders/dxil/fs_sky.sc.bin.h>
#	include <generated/shaders/dxil/vs_terrain.sc.bin.h>
#	include <generated/shaders/dxil/fs_terrain.sc.bin.h>
#	include <generated/shaders/dxil/vs_foliage.sc.bin.h>
#	include <generated/shaders/dxil/fs_foliage.sc.bin.h>
#	include <generated/shaders/dxil/vs_shadow_inst.sc.bin.h>
#	include <generated/shaders/dxil/vs_impostor.sc.bin.h>
#	include <generated/shaders/dxil/fs_impostor.sc.bin.h>
#	include <generated/shaders/dxil/vs_grass.sc.bin.h>
#	include <generated/shaders/dxil/fs_grass.sc.bin.h>
#	include <generated/shaders/dxil/fs_tonemap.sc.bin.h>
#	include <generated/shaders/dxil/fs_bloom.sc.bin.h>
#	include <generated/shaders/dxil/vs_water.sc.bin.h>
#	include <generated/shaders/dxil/fs_water.sc.bin.h>
#	include <generated/shaders/dxil/fs_skyview.sc.bin.h>
#	include <generated/shaders/dxil/fs_aerial.sc.bin.h>
#	include <generated/shaders/dxil/fs_clouds.sc.bin.h>
#	include <generated/shaders/dxil/fs_taa.sc.bin.h>
#	include <generated/shaders/dxil/fs_aodepth.sc.bin.h>
#	include <generated/shaders/dxil/fs_ao.sc.bin.h>
#	include <generated/shaders/dxil/fs_aofilter.sc.bin.h>
#	include <generated/shaders/dxil/fs_velocity.sc.bin.h>
#	include <generated/shaders/dxil/fs_motion.sc.bin.h>
#	include <generated/shaders/dxil/fs_dof.sc.bin.h>
#	include <generated/shaders/dxil/fs_flare.sc.bin.h>
#endif

#include <imgui/vs_ocornut_imgui.bin.h>
#include <imgui/fs_ocornut_imgui.bin.h>

#include <imgui.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <future>
#include <string>
#include <utility>

static const bgfx::EmbeddedShader kShaders[] = {
	BGFX_EMBEDDED_SHADER(vs_lit),
	BGFX_EMBEDDED_SHADER(fs_lit),
	BGFX_EMBEDDED_SHADER(vs_tex),
	BGFX_EMBEDDED_SHADER(fs_tex),
	BGFX_EMBEDDED_SHADER(fs_glass),
	BGFX_EMBEDDED_SHADER(vs_shadow),
	BGFX_EMBEDDED_SHADER(vs_skin),
	BGFX_EMBEDDED_SHADER(vs_shadow_skin),
	BGFX_EMBEDDED_SHADER(fs_shadow),
	BGFX_EMBEDDED_SHADER(vs_dust),
	BGFX_EMBEDDED_SHADER(fs_dust),
	BGFX_EMBEDDED_SHADER(fs_barrier),
	BGFX_EMBEDDED_SHADER(vs_sky),
	BGFX_EMBEDDED_SHADER(fs_sky),
	BGFX_EMBEDDED_SHADER(vs_terrain),
	BGFX_EMBEDDED_SHADER(fs_terrain),
	BGFX_EMBEDDED_SHADER(vs_foliage),
	BGFX_EMBEDDED_SHADER(fs_foliage),
	BGFX_EMBEDDED_SHADER(vs_shadow_inst),
	BGFX_EMBEDDED_SHADER(vs_impostor),
	BGFX_EMBEDDED_SHADER(fs_impostor),
	BGFX_EMBEDDED_SHADER(vs_grass),
	BGFX_EMBEDDED_SHADER(fs_grass),
	BGFX_EMBEDDED_SHADER(fs_tonemap),
	BGFX_EMBEDDED_SHADER(fs_bloom),
	BGFX_EMBEDDED_SHADER(vs_water),
	BGFX_EMBEDDED_SHADER(fs_water),
	BGFX_EMBEDDED_SHADER(fs_skyview),
	BGFX_EMBEDDED_SHADER(fs_aerial),
	BGFX_EMBEDDED_SHADER(fs_clouds),
	BGFX_EMBEDDED_SHADER(fs_taa),
	BGFX_EMBEDDED_SHADER(fs_aodepth),
	BGFX_EMBEDDED_SHADER(fs_ao),
	BGFX_EMBEDDED_SHADER(fs_aofilter),
	BGFX_EMBEDDED_SHADER(fs_velocity),
	BGFX_EMBEDDED_SHADER(fs_motion),
	BGFX_EMBEDDED_SHADER(fs_dof),
	BGFX_EMBEDDED_SHADER(fs_flare),
	BGFX_EMBEDDED_SHADER(vs_ocornut_imgui),
	BGFX_EMBEDDED_SHADER(fs_ocornut_imgui),
	BGFX_EMBEDDED_SHADER_END()
};

constexpr bgfx::ViewId kImguiView = 1;
constexpr bgfx::ViewId kShadowView = 2; // cascade i is view kShadowView + i, drawn first (setViewOrder)
constexpr bgfx::ViewId kTonemapView = 5; // the scene's float target onto the screen, before the UI
constexpr bgfx::ViewId kSkyViewView = 6, kAerialView = 7; // the atmosphere's tables, first of all
// Bloom (fs_bloom): view kBloomView + i draws level i down (half the screen, a quarter, ...), then
// kBloomView + kMaxBloom + i adds level i + 1's blur up into it, between the scene and the tonemap.
constexpr int kMaxBloom = 6;
constexpr bgfx::ViewId kBloomView = 8;
constexpr bgfx::ViewId kCloudView = kBloomView + 2 * kMaxBloom; // the clouds (fs_clouds), after the tables
constexpr bgfx::ViewId kTaaView = kCloudView + 1; // TAA's resolve (fs_taa), after the scene, before the bloom
// Ambient occlusion (fs_ao, fs_aofilter, ao.sh): the raw AO at half the screen's size, then filtered into one
// of two targets in turn, which the lit shaders read the next frame. After the scene, before TAA.
constexpr bgfx::ViewId kAoDepthView = kTaaView + 1, kAoView = kAoDepthView + 1, kAoFilterView = kAoView + 1;
constexpr float kAoRadius = 1.2f; // m
// Depth of field (fs_dof: taken down, gathered, laid over the scene), motion blur (fs_velocity, then fs_motion: the
// tiles, their neighbourhoods, the gather) and the lens flare's meter (fs_flare): after TAA's resolve, before the bloom.
constexpr bgfx::ViewId kVelocityView = kAoFilterView + 1, kDofDownView = kVelocityView + 1, kDofBlurView = kDofDownView + 1,
	kDofView = kDofBlurView + 1, kTileView = kDofView + 1, kNeighbourView = kTileView + 1, kMotionView = kNeighbourView + 1,
	kFlareView = kMotionView + 1;
constexpr int kPostViews = 8;
// The scene's second half, into the same target after view 0: the water, the sea's and the lakes' (over copies of
// the scene so far, blitted at its start), then the dust over it.
constexpr bgfx::ViewId kWaterView = kFlareView + 1;
// The reflection probe (renderProbeFace): a cube round the truck's centre the glossy draws (shadeGlossy) reflect, one face
// a frame (two on High) redrawn in turn into views kProbeView + k, before the scene, from a cheap share of the world:
// the terrain and its roads, the buildings, the big scenery's impostors, no shadows cast. No truck, grass, water, dust,
// sky dome or post: where nothing was drawn the alpha stays 0 and the sky model shows through (shadeGlossy). The GPU
// box-filters the mips after each face (bgfx's auto mips), which the roughness picks from.
constexpr bgfx::ViewId kProbeView = kWaterView + 1;
constexpr int kProbeViews = 2;
constexpr uint16_t kProbeSize = 128;
static int s_probeRate;          // faces a frame, 0 off
static int s_probeNext, s_probeDrawn; // the next face due; faces drawn since the last reset (all six: valid)
static float s_probeCentre[3];   // map coordinates
static float s_probeViewProj[16]; // the face being drawn's, in map coordinates, for culling
static bgfx::TextureHandle s_probeTex = BGFX_INVALID_HANDLE, s_probeDepth = BGFX_INVALID_HANDLE;
// Zero, 1x1: bound where a shader's sampler has nothing this frame (Vulkan reads an unbound one as a lost device).
static bgfx::TextureHandle s_blank = BGFX_INVALID_HANDLE;
static const uint16_t kBlankTexel[4] = {}; // RGBA16F zeros
static bgfx::FrameBufferHandle s_probeFb[6];
static bgfx::UniformHandle s_probeSampler, s_probeUniform;
static bgfx::ViewId s_drawView = 0; // where the lit draws go: the scene (0) or a probe face
constexpr float kBloomShare = 0.05f; // of the scene's light spread into the glow (camera lens and eye scatter)
constexpr uint16_t kSkyViewW = 192, kSkyViewH = 108, kAerialW = 1024, kAerialH = 32; // atmosphere.sh's sizes
constexpr uint16_t kShadowSize = 2048;  // texels per cascade
// Cascade ends (m from the eye) per cascade count; each blends into the next over its last 10 %.
constexpr float kSplits[kMaxCascades + 1][kMaxCascades] = {{}, {150.0f}, {30.0f, 150.0f}, {25.0f, 120.0f, 600.0f}};
// m up-sun of a cascade's sphere that can still cast into it (hills): at 5 deg of sun a 90 m rise shades 1 km off.
// D16 over the range: ~2 cm a step, under the 3 cm bias.
constexpr float kCasterReach = 1000.0f;

static bgfx::VertexLayout s_layout;
static bgfx::ProgramHandle s_program;
static bgfx::UniformHandle s_opacity;
static bgfx::VertexLayout s_texLayout;
static bgfx::ProgramHandle s_texProgram;
static bgfx::VertexLayout s_skinLayout;
static bgfx::ProgramHandle s_skinProgram, s_shadowSkinProgram;
static bgfx::UniformHandle s_bonesUniform;
static bgfx::UniformHandle s_albedo, s_material;
static bgfx::UniformHandle s_emission; // fs_tex u_emission: x, a lamp lens lit (meshDrawTextured)
static bgfx::ProgramHandle s_shadowProgram;
static bgfx::FrameBufferHandle s_shadowMaps[kMaxCascades] = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE};
static bgfx::UniformHandle s_shadowSamplers[kMaxCascades], s_lightUniform, s_lightMtxUniform, s_cascadeUniform, s_spotUniform;
static float s_spot[8][4]; // headlights and tail lights, lighting.sh u_spot
static Lighting s_light; // this frame's; the shadow cascades follow its sun
static int s_cascades = 2;                  // 0: shadows off
static float s_lightMtx[kMaxCascades][16];  // world -> shadow texture space
static float s_cascadeParams[kMaxCascades][4]; // end distance, texel (m), 1 / depth range, cascade count
static float s_cascadeCentre[kMaxCascades][3], s_cascadeRadius[kMaxCascades];
static float s_eye[3];
// Floating origin: the GPU sees everything relative to this, the eye snapped to a 1 km grid, so a 64 km
// map's positions stay small in its float maths (vertex wobble, shadow crawl). Callers pass map
// coordinates; a float minus a multiple of 1024 is exact, so nothing is lost in the subtraction.
constexpr float kOriginStep = 1024.0f;
static float s_origin[3];
static bgfx::UniformHandle s_originUniform;
// The buildings' materials: a layer each in two texture arrays, the detail (fs_lit: the palette colour times twice it)
// and the normal map, 512 px, mipped here by halving. The order is fs_lit's (its material codes, buildings.cpp's
// vertex alpha); the sizes on the building are fs_lit's too.
static const char* const kBuildingMaterials[] = {"plaster", "brick", "block", "tile", "iron"};
static bgfx::TextureHandle s_buildingDetail = BGFX_INVALID_HANDLE, s_buildingNormal = BGFX_INVALID_HANDLE;
static bgfx::UniformHandle s_buildingDetailSampler = BGFX_INVALID_HANDLE, s_buildingNormalSampler = BGFX_INVALID_HANDLE;
static bgfx::ProgramHandle s_waterProgram;
static bgfx::UniformHandle s_seaUniform;
static float s_sea[4]; // level, on, half map size, time (fs_water, fs_terrain)
static bgfx::UniformHandle s_rockUniform, s_soilUniform;
// Ruts (NOTES.md "Ruts"): an R16 texture of rut depth, 5 cm a texel, 50 x 50 chunks of 2 m, toroidal: chunk (cx, cz)
// lives at texel rect (cx mod 50, cz mod 50) x 40. s_rutParams (u_rut): xy the window's centre (m), z the fade's
// start, w its end (0: no ruts, the shader skips them).
constexpr int kRutWindow = 50;
static bgfx::UniformHandle s_rutUniform, s_rutSampler;
static bgfx::TextureHandle s_rutTexture;
static int s_rutWindow[2]; // the window's first chunk
static bool s_rutValid;
static int s_rutGeneration; // rutGeneration() last frame: a change means rutClear()
static float s_rutParams[4];
static float s_rock[4], s_soil[4] = {1.0f, 1.0f, 1.0f, 0.0f};
static bgfx::UniformHandle s_noiseSampler;
static bgfx::TextureHandle s_noise;
static Mesh s_waterGrid;
// The scene's colour and depth before the water, which fs_water reads for the water's depth, refraction and
// soft edges: only without MSAA (bgfx's Metal backend resolves no multisampled depth); invalid under it.
static bgfx::TextureHandle s_sceneCopy[2] = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE};
static bgfx::UniformHandle s_waterUniform;
static bool s_sceneCopied; // this frame
// Reversed depth on the scene view: a float depth buffer with the near plane at 1 and the far at 0 keeps
// ~constant relative precision all the way out, so distant low shores no longer fight the sea (24-bit
// depth from 0.5 m was ~20 m of error at 10 km). Shadow views keep the usual less-than.
constexpr uint64_t kSceneDepthTest = BGFX_STATE_DEPTH_TEST_GREATER;
static uint32_t s_reset = BGFX_RESET_VSYNC;
static int s_msaa = 2; // 0 off, 1 2x, 2 4x, 3 8x, on the scene's float target; kTaa: TAA, no MSAA
constexpr int kTaa = 4;
static bgfx::FrameBufferHandle s_hdr = BGFX_INVALID_HANDLE;
static bgfx::TextureHandle s_hdrColor, s_hdrDepth; // kept: bgfx::getTexture(s_hdr) crashed in the frame it was made
// TAA (fs_taa): two history targets in turn, the resolve writing one from the other; the last frame's
// view-projection (unjittered, relative to its origin), and this frame's clip space to it.
static bgfx::FrameBufferHandle s_taaFb[2] = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE};
static bgfx::TextureHandle s_taaTex[2];
static bgfx::ProgramHandle s_taaProgram;
static bgfx::UniformHandle s_taaUniform, s_taaMtxUniform, s_taaThenUniform, s_depthSampler, s_historySampler;
static uint32_t s_taaFrame;
static bool s_taaFresh = true; // no history to blend: new targets, or a camera cut
static float s_taaPrev[16], s_taaPrevOrigin[3], s_taaPrevFov, s_taaPrevEye[3], s_taaPrevForward[3];
static float s_taaMtx[2 + 2 * 5][16]; // fs_taa's u_taaMtx: [0] clip (unjittered) to the world, [1] the world to last frame's
                                    // clip, then the truck's boxes (motionMatrices: its own motion, not the camera's)
static float s_taaDither; // u_far.z: the screen-door dithers' offset this frame, 0 without TAA
// Ambient occlusion: asked for in the settings; it runs only where the scene's depth can be read (TAA, or no
// MSAA: bgfx's Metal backend never resolves a multisampled depth). Targets, all half size: the depth in metres,
// the raw AO, then two filtered.
static bool s_ao;
static bgfx::FrameBufferHandle s_aoFb[4] = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE};
static bgfx::TextureHandle s_aoTex[4];
static int s_aoLast = -1; // the filtered target last frame wrote, which the lit shaders read; -1 none (or a cut)
static uint32_t s_aoFrame;
static float s_aoPrevViewProj[16], s_aoPrev[16], s_aoProj[16], s_aoInvProj[16], s_aoInvViewProj[16];
static bgfx::ProgramHandle s_aoDepthProgram, s_aoProgram, s_aoFilterProgram;
static bgfx::UniformHandle s_aoUniform, s_aoPassUniform, s_aoMtxUniform, s_aoPrevUniform, s_aoSampler, s_aoRawSampler;
// The truck's own motion for the AO, as TAA's (motionMatrices): ao.sh aoMoved finds where a point on it was last frame,
// so its AO (a frame late, read through the camera's motion alone) doesn't come from the parts that were there before.
static bgfx::UniformHandle s_aoMotionUniform, s_aoMotionInfoUniform;
static bool aoRuns()
{
	return s_ao && (s_msaa == 0 || s_msaa == kTaa);
}
// Depth of field, motion blur and lens flare (renderSetPost). The two blurs need the scene's depth, so not under MSAA.
// They write s_postTex, then (the second) s_hdrColor again, which nothing reads after TAA's resolve or before them.
static bool s_motionBlur, s_dof, s_flare;
static bool postRuns()
{
	return (s_motionBlur || s_dof) && (s_msaa == 0 || s_msaa == kTaa);
}
static float s_focus = 10.0f, s_dofBlur; // m; the circle of confusion at infinity, a share of the screen's height
constexpr float kMaxDof = 0.009f;        // the largest circle (radius), a share of the screen's height
constexpr float kShutter = 0.5f;         // of the frame: a 180 degree shutter
constexpr float kMaxMotion = 0.015f;     // the longest half blur, a share of the screen's height
constexpr int kMotionObjects = 5; // s_taaMtx has room for as many
struct MotionObject
{
	float model[16], before[16]; // map coordinates, now and last frame
	float min[3], max[3];        // the box in its own frame
	bool round, now, last;       // round about x (a wheel); set this frame, last frame
};
static MotionObject s_motionObjects[kMotionObjects];
static float s_motionMtx[2 + 2 * kMotionObjects][16], s_motion[5][4];
static float s_motionPrev[16]; // last frame's view-projection (unjittered, its origin)
static bool s_motionFresh = true;
static uint32_t s_motionFrame;
static float s_flareParams[3][4];
static bgfx::FrameBufferHandle s_velocityFb = BGFX_INVALID_HANDLE, s_postFb = BGFX_INVALID_HANDLE, s_sceneFb = BGFX_INVALID_HANDLE,
	s_tileFb[2] = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE}, s_dofFb[2] = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE}, s_flareFb = BGFX_INVALID_HANDLE;
static bgfx::TextureHandle s_velocityTex, s_postTex, s_tileTex[2], s_dofTex[2], s_flareTex;
static uint16_t s_tileSize[2];
static bgfx::ProgramHandle s_velocityProgram, s_motionProgram, s_dofProgram, s_flareProgram;
static bgfx::UniformHandle s_motionMtxUniform, s_motionUniform, s_motionBlurUniform, s_velocitySampler, s_tilesSampler, s_dofUniform,
	s_dofSampler, s_flareUniform, s_flareSampler;
static bgfx::ProgramHandle s_tonemapProgram;
static bgfx::UniformHandle s_hdrSampler, s_tonemapUniform;
static int s_bloom = kMaxBloom; // levels, 0 off
static bgfx::FrameBufferHandle s_bloomFb[kMaxBloom];
static bgfx::TextureHandle s_bloomTex[kMaxBloom];
static uint16_t s_bloomSize[kMaxBloom][2];
static bgfx::ProgramHandle s_bloomProgram;
static bgfx::UniformHandle s_bloomUniform, s_bloomSampler;
static Mesh s_fullscreen; // one triangle covering the screen in clip space
// The atmosphere (sky.h): the CPU's two tables, and the sky view and aerial perspective tables rendered
// from them as the sun and the eye move (fs_skyview, fs_aerial; their textures kept, as s_hdrColor).
static bgfx::TextureHandle s_transmittance = BGFX_INVALID_HANDLE, s_multiScatter = BGFX_INVALID_HANDLE;
static bgfx::FrameBufferHandle s_skyViewFb = BGFX_INVALID_HANDLE, s_aerialFb = BGFX_INVALID_HANDLE;
static bgfx::TextureHandle s_skyView, s_aerial;
static bgfx::ProgramHandle s_skyViewProgram, s_aerialProgram;
static bgfx::UniformHandle s_atmosUniform, s_tableSamplers[4]; // s_transmittance, s_multiScatter, s_skyView, s_aerial
static float s_farPlane = 24000.0f; // m, also the aerial perspective table's reach
static float s_near = 0.5f;         // m: the scene's near plane; nearer on foot (renderSetNear)
static float s_fov = 60.0f;         // degrees, vertical: the title's director narrows it per shot
static float s_tablesFor[2][4];     // the u_atmos they were last drawn with (zero: never, or lost in a reset)
// Clouds (sky.h; lighting.sh u_clouds): the weather map and 3D noise, and two targets fs_clouds draws
// into in turn (each frame's march blended into the other's), fs_sky laying the latest over the sky.
static int s_cloudMode = 1;
static float s_clouds[4][4];
static float s_cloudsUp = -100.0f; // s_time when the maps came up, to fade them in (long before: from the cache)
static bgfx::UniformHandle s_cloudsUniform, s_cloudRayUniform, s_cloudSamplers[4]; // s_weather, s_cloudNoise, s_cloudMap, s_cloudHistory
static std::future<void> s_cloudMaps; // with no cache, generated off the main thread (~0.6 s); no clouds until they're up
static bgfx::TextureHandle s_weather = BGFX_INVALID_HANDLE, s_cloudNoise = BGFX_INVALID_HANDLE, s_cloudTex[2];
static bgfx::FrameBufferHandle s_cloudFb[2] = {BGFX_INVALID_HANDLE, BGFX_INVALID_HANDLE};
static uint16_t s_cloudSize[2]; // the targets' size; 0 to remake them
static uint32_t s_cloudFrame;
static float s_cloudPrev[3][4]; // last frame's forward, right / tan, up / tan; zero: no history
static bgfx::ProgramHandle s_cloudProgram;
static bgfx::VertexLayout s_billboardLayout;
static bgfx::ProgramHandle s_billboardProgram, s_glassProgram;
static bgfx::UniformHandle s_cabinUniform;
static float s_cabin[16]; // renderSetCabin: world to the cab box, rows of a 3 x 4, and its half extents (fs_dust)
static bgfx::ProgramHandle s_barrierProgram; // vs_dust + fs_barrier, on the billboards' layout
static bgfx::UniformHandle s_barrierUniform;
static float s_view[16]; // this frame's camera, for facing billboards at it
static bgfx::ProgramHandle s_skyProgram;
static Mesh s_skyDome;
static bgfx::UniformHandle s_metalRough, s_pbr, s_wetUniform;
static float s_wet[8]; // fs_tex's u_wet: the up axis and the water line along it (origin-relative), the wetness
static bgfx::VertexLayout s_terrainLayout;
static bgfx::ProgramHandle s_terrainProgram;
static bgfx::UniformHandle s_groundSamplers[kGroundTextures];
static bgfx::UniformHandle s_lodUniform;
static bgfx::ProgramHandle s_foliageProgram, s_shadowInstProgram, s_impostorProgram;
static bgfx::UniformHandle s_windUniform;
static float s_time;
static bgfx::UniformHandle s_impostorUniform;
static Mesh s_card; // unit quad for impostors: x -0.5..0.5, y 0..1
static bgfx::VertexLayout s_instanceLayout;
static bgfx::VertexLayout s_grassLayout;
static bgfx::ProgramHandle s_grassProgram;
static bgfx::UniformHandle s_grassUniform, s_pushUniform;
static float s_grass[4], s_push[8][4];
static float s_viewProj[16];
static void bindLighting();
static void fromOrigin(const float model[16], float out[16]);
static bgfx::VertexLayout s_imguiLayout;
static bgfx::ProgramHandle s_imguiProgram;
static bgfx::UniformHandle s_imguiTexture;
static bgfx::SwapChain s_swapChain;

// bgfx callbacks, only for renderScreenshot: the frame as a TGA, readable while the window can't be
// captured (a locked screen composites nothing). Everything else is bgfx's default behaviour.
struct Callback : bgfx::CallbackI
{
	void fatal(const char* file, uint16_t line, bgfx::Fatal::Enum code, const char* str) override
	{
		std::fprintf(stderr, "bgfx fatal %s:%d: %s\n", file, line, str);
		if (code != bgfx::Fatal::DebugCheck)
			std::abort();
	}
	void traceVargs(const char*, uint16_t, const char* format, va_list args) override { std::vfprintf(stderr, format, args); }
	void profilerBegin(const char*, uint32_t, const char*, uint16_t) override {}
	void profilerBeginLiteral(const char*, uint32_t, const char*, uint16_t) override {}
	void profilerEnd() override {}
	uint32_t cacheReadSize(uint64_t) override { return 0; }
	bool cacheRead(uint64_t, void*, uint32_t) override { return false; }
	void cacheWrite(uint64_t, const void*, uint32_t) override {}
	void screenShot(const char* path, uint32_t width, uint32_t height, uint32_t pitch, bgfx::TextureFormat::Enum,
		const void* data, uint32_t, bool yflip) override
	{
		// Written beside it and renamed when whole, so a watcher (tools/ctl.py) never reads half a file.
		const std::string part = std::string(path) + ".part";
		FILE* f = std::fopen(part.c_str(), "wb");
		if (!f)
			return;
		// Uncompressed 32-bit TGA; the pixels are BGRA like TGA's, bottom row first unless flipped.
		const uint8_t header[18] = {0, 0, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, uint8_t(width), uint8_t(width >> 8), uint8_t(height),
			uint8_t(height >> 8), 32, uint8_t(yflip ? 0 : 0x20)};
		std::fwrite(header, 1, sizeof(header), f);
		for (uint32_t y = 0; y < height; ++y)
			std::fwrite(static_cast<const uint8_t*>(data) + size_t(y) * pitch, 4, width, f);
		std::fclose(f);
		std::remove(path);
		std::rename(part.c_str(), path);
	}
	void captureBegin(uint32_t, uint32_t, uint32_t, bgfx::TextureFormat::Enum, bool) override {}
	void captureEnd() override {}
	void captureFrame(const void*, uint32_t) override {}
};
static Callback s_callback;

void renderScreenshot(const char* path)
{
	bgfx::requestScreenShot(BGFX_INVALID_HANDLE, path);
}

static void uploadClouds(const std::vector<unsigned char>& weather, const std::vector<unsigned char>& noise)
{
	s_weather = bgfx::createTexture2D(kCloudWeatherSize, kCloudWeatherSize, false, 1, bgfx::TextureFormat::RGBA8, 0,
		bgfx::copy(weather.data(), uint32_t(weather.size())));
	s_cloudNoise = bgfx::createTexture3D(kCloudNoiseSize, kCloudNoiseSize, kCloudNoiseSize, false, bgfx::TextureFormat::RGBA8, 0,
		bgfx::copy(noise.data(), uint32_t(noise.size())));
}

bool renderCloudsReady()
{
	return bgfx::isValid(s_weather);
}

// The cascades' depth maps and the scene's float target (HDR colour + depth, multisampled; Metal
// resolves the colour at the end of the pass, and the tonemap reads the resolved texture).
// Recreated after every bgfx::reset: on Metal a reset (vsync or window size change) leaves render
// targets made before it never written again, so the lookups read zero and the whole shadow range
// went black (the "MSAA 8x" bug of stage 5 was this: any mode other than the one bgfx started with).
static void createTargets()
{
	if (bgfx::isValid(s_hdr))
		bgfx::destroy(s_hdr);
	for (bgfx::FrameBufferHandle* fb : {&s_velocityFb, &s_postFb, &s_sceneFb, &s_tileFb[0], &s_tileFb[1], &s_dofFb[0], &s_dofFb[1], &s_flareFb})
		if (bgfx::isValid(*fb)) {
			bgfx::destroy(*fb);
			*fb = BGFX_INVALID_HANDLE;
		}
	// The MSAA modes are values of the RT field, not bits to OR onto BGFX_TEXTURE_RT (RT | X2 is X4).
	static constexpr uint64_t kRt[] = {BGFX_TEXTURE_RT, BGFX_TEXTURE_RT_MSAA_X2, BGFX_TEXTURE_RT_MSAA_X4, BGFX_TEXTURE_RT_MSAA_X8, BGFX_TEXTURE_RT};
	const uint64_t rt = kRt[s_msaa];
	const bool taa = s_msaa == kTaa;
	const uint16_t w = uint16_t(s_swapChain.width), h = uint16_t(s_swapChain.height);
	// TAA reads the depth back to reproject the history, and the AO to find what's round each pixel.
	const bgfx::TextureHandle targets[2] = {
		bgfx::createTexture2D(w, h, false, 1, bgfx::TextureFormat::RGBA16F, rt | BGFX_SAMPLER_POINT | BGFX_SAMPLER_UVW_CLAMP),
		bgfx::createTexture2D(w, h, false, 1, bgfx::TextureFormat::D32F,
			rt | (taa || s_msaa == 0 || postRuns() ? BGFX_SAMPLER_POINT | BGFX_SAMPLER_UVW_CLAMP : BGFX_TEXTURE_RT_WRITE_ONLY))};
	s_hdr = bgfx::createFrameBuffer(2, targets, true);
	s_hdrColor = targets[0];
	s_hdrDepth = targets[1];
	bgfx::setViewFrameBuffer(0, s_hdr);
	bgfx::setViewFrameBuffer(kWaterView, s_hdr);
	for (bgfx::TextureHandle& copy : s_sceneCopy)
		if (bgfx::isValid(copy)) {
			bgfx::destroy(copy);
			copy = BGFX_INVALID_HANDLE;
		}
	if (taa || s_msaa == 0) {
		s_sceneCopy[0] = bgfx::createTexture2D(w, h, false, 1, bgfx::TextureFormat::RGBA16F, BGFX_TEXTURE_BLIT_DST | BGFX_SAMPLER_UVW_CLAMP);
		s_sceneCopy[1] = bgfx::createTexture2D(w, h, false, 1, bgfx::TextureFormat::D32F,
			BGFX_TEXTURE_BLIT_DST | BGFX_SAMPLER_POINT | BGFX_SAMPLER_UVW_CLAMP);
	}
	for (bgfx::FrameBufferHandle& fb : s_taaFb)
		if (bgfx::isValid(fb)) {
			bgfx::destroy(fb);
			fb = BGFX_INVALID_HANDLE;
		}
	if (taa)
		for (int i = 0; i < 2; ++i) {
			s_taaTex[i] = bgfx::createTexture2D(w, h, false, 1, bgfx::TextureFormat::RGBA16F, BGFX_TEXTURE_RT | BGFX_SAMPLER_UVW_CLAMP);
			s_taaFb[i] = bgfx::createFrameBuffer(1, &s_taaTex[i], true);
		}
	s_taaFresh = true;
	// Depth of field and motion blur: the blur and distance per pixel, the two full-size targets they write in turn
	// (s_hdrColor's on its own), the motion's tiles, the depth of field at half size; and the flare's meter.
	s_motionFresh = true;
	if (postRuns()) {
		s_velocityTex = bgfx::createTexture2D(w, h, false, 1, bgfx::TextureFormat::RGBA16F, BGFX_TEXTURE_RT | BGFX_SAMPLER_POINT | BGFX_SAMPLER_UVW_CLAMP);
		s_velocityFb = bgfx::createFrameBuffer(1, &s_velocityTex, true);
		s_postTex = bgfx::createTexture2D(w, h, false, 1, bgfx::TextureFormat::RGBA16F, BGFX_TEXTURE_RT | BGFX_SAMPLER_UVW_CLAMP);
		s_postFb = bgfx::createFrameBuffer(1, &s_postTex, true);
		s_sceneFb = bgfx::createFrameBuffer(1, &s_hdrColor, false);
		s_tileSize[0] = uint16_t((w + 15) / 16);
		s_tileSize[1] = uint16_t((h + 15) / 16);
		const uint16_t hw = uint16_t((w + 1) / 2), hh = uint16_t((h + 1) / 2);
		for (int i = 0; i < 2; ++i) {
			s_tileTex[i] = bgfx::createTexture2D(s_tileSize[0], s_tileSize[1], false, 1, bgfx::TextureFormat::RG16F,
				BGFX_TEXTURE_RT | BGFX_SAMPLER_POINT | BGFX_SAMPLER_UVW_CLAMP);
			s_tileFb[i] = bgfx::createFrameBuffer(1, &s_tileTex[i], true);
			s_dofTex[i] = bgfx::createTexture2D(hw, hh, false, 1, bgfx::TextureFormat::RGBA16F, BGFX_TEXTURE_RT | BGFX_SAMPLER_UVW_CLAMP);
			s_dofFb[i] = bgfx::createFrameBuffer(1, &s_dofTex[i], true);
		}
		bgfx::setViewFrameBuffer(kVelocityView, s_velocityFb);
		bgfx::setViewRect(kVelocityView, 0, 0, w, h);
		bgfx::setViewFrameBuffer(kTileView, s_tileFb[0]);
		bgfx::setViewFrameBuffer(kNeighbourView, s_tileFb[1]);
		for (bgfx::ViewId view : {kTileView, kNeighbourView})
			bgfx::setViewRect(view, 0, 0, s_tileSize[0], s_tileSize[1]);
		bgfx::setViewFrameBuffer(kDofDownView, s_dofFb[0]);
		bgfx::setViewFrameBuffer(kDofBlurView, s_dofFb[1]);
		for (bgfx::ViewId view : {kDofDownView, kDofBlurView})
			bgfx::setViewRect(view, 0, 0, hw, hh);
		for (bgfx::ViewId view : {kDofView, kMotionView})
			bgfx::setViewRect(view, 0, 0, w, h);
	}
	s_flareTex = bgfx::createTexture2D(1, 1, false, 1, bgfx::TextureFormat::RGBA16F, BGFX_TEXTURE_RT | BGFX_SAMPLER_POINT | BGFX_SAMPLER_UVW_CLAMP);
	s_flareFb = bgfx::createFrameBuffer(1, &s_flareTex, true);
	bgfx::setViewFrameBuffer(kFlareView, s_flareFb);
	bgfx::setViewRect(kFlareView, 0, 0, 1, 1);
	for (bgfx::FrameBufferHandle& fb : s_aoFb)
		if (bgfx::isValid(fb)) {
			bgfx::destroy(fb);
			fb = BGFX_INVALID_HANDLE;
		}
	s_aoLast = -1;
	if (aoRuns()) {
		const uint16_t aw = uint16_t((w + 1) / 2), ah = uint16_t((h + 1) / 2);
		for (int i = 0; i < 4; ++i) {
			s_aoTex[i] = bgfx::createTexture2D(aw, ah, false, 1, i == 0 ? bgfx::TextureFormat::R32F : bgfx::TextureFormat::RG16F,
				BGFX_TEXTURE_RT | BGFX_SAMPLER_UVW_CLAMP | (i < 2 ? BGFX_SAMPLER_POINT : 0)); // the filtered: bilinear for the lit shaders
			s_aoFb[i] = bgfx::createFrameBuffer(1, &s_aoTex[i], true);
		}
		for (bgfx::ViewId view : {kAoDepthView, kAoView, kAoFilterView})
			bgfx::setViewRect(view, 0, 0, aw, ah);
		bgfx::setViewFrameBuffer(kAoDepthView, s_aoFb[0]);
		bgfx::setViewFrameBuffer(kAoView, s_aoFb[1]);
	}

	for (bgfx::FrameBufferHandle fb : {s_skyViewFb, s_aerialFb})
		if (bgfx::isValid(fb))
			bgfx::destroy(fb);
	s_skyView = bgfx::createTexture2D(kSkyViewW, kSkyViewH, false, 1, bgfx::TextureFormat::RGBA16F, BGFX_TEXTURE_RT | BGFX_SAMPLER_UVW_CLAMP);
	s_aerial = bgfx::createTexture2D(kAerialW, kAerialH, false, 1, bgfx::TextureFormat::RGBA16F, BGFX_TEXTURE_RT | BGFX_SAMPLER_UVW_CLAMP);
	s_skyViewFb = bgfx::createFrameBuffer(1, &s_skyView, true);
	s_aerialFb = bgfx::createFrameBuffer(1, &s_aerial, true);
	bgfx::setViewFrameBuffer(kSkyViewView, s_skyViewFb);
	bgfx::setViewFrameBuffer(kAerialView, s_aerialFb);
	s_tablesFor[0][2] = 0.0f;
	for (bgfx::FrameBufferHandle& fb : s_cloudFb)
		if (bgfx::isValid(fb)) {
			bgfx::destroy(fb);
			fb = BGFX_INVALID_HANDLE;
		}
	s_cloudSize[0] = 0;

	// Bloom levels, in 11-11-10 floats where the GPU renders to them (half the bandwidth of RGBA16F).
	const bgfx::TextureFormat::Enum bloomFormat = bgfx::isTextureValid(0, false, 1, bgfx::TextureFormat::RG11B10F, BGFX_TEXTURE_RT)
		? bgfx::TextureFormat::RG11B10F : bgfx::TextureFormat::RGBA16F;
	for (int i = 0; i < kMaxBloom; ++i) {
		if (bgfx::isValid(s_bloomFb[i]))
			bgfx::destroy(s_bloomFb[i]);
		s_bloomSize[i][0] = uint16_t(std::max(w >> (i + 1), 1));
		s_bloomSize[i][1] = uint16_t(std::max(h >> (i + 1), 1));
		s_bloomTex[i] = bgfx::createTexture2D(s_bloomSize[i][0], s_bloomSize[i][1], false, 1, bloomFormat, BGFX_TEXTURE_RT | BGFX_SAMPLER_UVW_CLAMP);
		s_bloomFb[i] = bgfx::createFrameBuffer(1, &s_bloomTex[i], true);
		for (bgfx::ViewId view : {bgfx::ViewId(kBloomView + i), bgfx::ViewId(kBloomView + kMaxBloom + i)}) {
			bgfx::setViewFrameBuffer(view, s_bloomFb[i]);
			bgfx::setViewRect(view, 0, 0, s_bloomSize[i][0], s_bloomSize[i][1]);
		}
	}

	for (int i = 0; i < kMaxCascades; ++i) {
		if (bgfx::isValid(s_shadowMaps[i]))
			bgfx::destroy(s_shadowMaps[i]);
		const bgfx::TextureHandle depth = bgfx::createTexture2D(kShadowSize, kShadowSize, false, 1, bgfx::TextureFormat::D16,
			BGFX_TEXTURE_RT | BGFX_SAMPLER_COMPARE_LEQUAL | BGFX_SAMPLER_UVW_CLAMP);
		s_shadowMaps[i] = bgfx::createFrameBuffer(1, &depth, true);
		bgfx::setViewFrameBuffer(bgfx::ViewId(kShadowView + i), s_shadowMaps[i]);
	}
}

bool renderInit(void* nwh, void* ndt, int width, int height)
{
	// Calling renderFrame before init keeps bgfx single-threaded, which macOS needs.
	bgfx::renderFrame();

	bgfx::Init init;
	init.swapChain.nwh = nwh;
	init.swapChain.ndt = ndt;
	init.swapChain.width = uint32_t(width);
	init.swapChain.height = uint32_t(height);
	init.reset = s_reset;
	init.swapChain.flags = 0; // MSAA lives on the scene's float target (createTargets), not the screen
	init.callback = &s_callback;
	// The frame's transient vertex memory, which the scenery's instance data shares with the UI (drawn last): bgfx's 6 MB
	// filled up on the cape and the HUD's tail was dropped, flickering. tools/ctl.py state's transientVbKb says how much.
	init.limits.maxTransientVbSize = 32 << 20;
	// OFFROAD_RENDERER=d3d11|d3d12|vulkan|metal|opengl: another backend than bgfx's pick, for comparing them.
	if (const char* forced = std::getenv("OFFROAD_RENDERER")) {
		static const std::pair<const char*, bgfx::RendererType::Enum> kNames[] = {{"d3d11", bgfx::RendererType::Direct3D11},
			{"d3d12", bgfx::RendererType::Direct3D12}, {"vulkan", bgfx::RendererType::Vulkan}, {"metal", bgfx::RendererType::Metal},
			{"opengl", bgfx::RendererType::OpenGL}};
		for (const auto& [name, type] : kNames)
			if (std::strcmp(forced, name) == 0)
				init.type = type;
	}
	if (!bgfx::init(init))
		return false;
	std::fprintf(stderr, "renderer: %s\n", bgfx::getRendererName(bgfx::getRendererType()));
	s_swapChain = init.swapChain;

	bgfx::setDebug(BGFX_DEBUG_TEXT);

	s_layout.begin()
		.add(bgfx::Attrib::Position, 3, bgfx::AttribType::Float)
		.add(bgfx::Attrib::Normal, 3, bgfx::AttribType::Float)
		.add(bgfx::Attrib::Color0, 4, bgfx::AttribType::Uint8, true)
		.end();

	bgfx::RendererType::Enum renderer = bgfx::getRendererType();
	s_program = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_lit"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_lit"),
		true);

	s_opacity = bgfx::createUniform("u_opacity", bgfx::UniformType::Vec4);

	s_texLayout.begin()
		.add(bgfx::Attrib::Position, 3, bgfx::AttribType::Float)
		.add(bgfx::Attrib::Normal, 3, bgfx::AttribType::Float)
		.add(bgfx::Attrib::TexCoord0, 2, bgfx::AttribType::Float)
		.end();
	s_texProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_tex"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_tex"),
		true);
	s_skinLayout.begin()
		.add(bgfx::Attrib::Position, 3, bgfx::AttribType::Float)
		.add(bgfx::Attrib::Normal, 3, bgfx::AttribType::Float)
		.add(bgfx::Attrib::TexCoord0, 2, bgfx::AttribType::Float)
		.add(bgfx::Attrib::Indices, 4, bgfx::AttribType::Float)
		.add(bgfx::Attrib::Weight, 4, bgfx::AttribType::Float)
		.end();
	s_skinProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_skin"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_tex"),
		true);
	s_shadowSkinProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_shadow_skin"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_shadow"),
		true);
	s_bonesUniform = bgfx::createUniform("u_bones", bgfx::UniformType::Vec4, 3 * kMaxBones);
	s_albedo = bgfx::createUniform("s_albedo", bgfx::UniformType::Sampler);
	s_material = bgfx::createUniform("u_material", bgfx::UniformType::Vec4);
	s_emission = bgfx::createUniform("u_emission", bgfx::UniformType::Vec4);
	// Draw in submit order, so translucent meshes drawn last land on top of what's behind them.
	bgfx::setViewMode(0, bgfx::ViewMode::Sequential);
	bgfx::setViewMode(kWaterView, bgfx::ViewMode::Sequential); // lakes, then the sea (failing under them), then dust

	s_imguiLayout.begin()
		.add(bgfx::Attrib::Position, 2, bgfx::AttribType::Float)
		.add(bgfx::Attrib::TexCoord0, 2, bgfx::AttribType::Float)
		.add(bgfx::Attrib::Color0, 4, bgfx::AttribType::Uint8, true)
		.end();
	s_imguiProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_ocornut_imgui"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_ocornut_imgui"),
		true);
	s_imguiTexture = bgfx::createUniform("s_tex", bgfx::UniformType::Sampler);
	bgfx::setViewMode(kImguiView, bgfx::ViewMode::Sequential);

	// Sun shadow map: a depth texture the lit shaders compare against (hardware PCF).
	s_shadowProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_shadow"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_shadow"),
		true);
	static const char* const kShadowSamplerNames[kMaxCascades] = {"s_shadowMap0", "s_shadowMap1", "s_shadowMap2"};
	for (int i = 0; i < kMaxCascades; ++i) {
		s_shadowSamplers[i] = bgfx::createUniform(kShadowSamplerNames[i], bgfx::UniformType::Sampler);
		bgfx::setViewRect(bgfx::ViewId(kShadowView + i), 0, 0, kShadowSize, kShadowSize);
		bgfx::setViewClear(bgfx::ViewId(kShadowView + i), BGFX_CLEAR_DEPTH, 0, 1.0f, 0);
	}
	// The probe's cube (made whether it's used or not, so fs_tex always has one bound), a depth shared by its faces.
	s_probeTex = bgfx::createTextureCube(kProbeSize, true, 1, bgfx::TextureFormat::RGBA16F, BGFX_TEXTURE_RT | BGFX_SAMPLER_UVW_CLAMP);
	s_blank = bgfx::createTexture2D(1, 1, false, 1, bgfx::TextureFormat::RGBA16F, BGFX_SAMPLER_POINT, bgfx::makeRef(kBlankTexel, sizeof kBlankTexel));
	s_probeDepth = bgfx::createTexture2D(kProbeSize, kProbeSize, false, 1, bgfx::TextureFormat::D32F, BGFX_TEXTURE_RT_WRITE_ONLY);
	for (uint16_t face = 0; face < 6; ++face) {
		bgfx::Attachment at[2];
		at[0].init(s_probeTex, bgfx::Access::Write, face); // auto mips: the whole chain after each face
		at[1].init(s_probeDepth, bgfx::Access::Write, 0, 1, 0, BGFX_ATTACHMENT_NONE); // no auto mips on depth
		s_probeFb[face] = bgfx::createFrameBuffer(2, at, false);
	}
	s_probeSampler = bgfx::createUniform("s_probe", bgfx::UniformType::Sampler);
	s_probeUniform = bgfx::createUniform("u_probe", bgfx::UniformType::Vec4);
	for (int k = 0; k < kProbeViews; ++k) {
		bgfx::setViewRect(bgfx::ViewId(kProbeView + k), 0, 0, kProbeSize, kProbeSize);
		bgfx::setViewClear(bgfx::ViewId(kProbeView + k), BGFX_CLEAR_COLOR | BGFX_CLEAR_DEPTH, 0, 0.0f, 0); // reversed depth
		bgfx::setViewMode(bgfx::ViewId(kProbeView + k), bgfx::ViewMode::Sequential);
	}
	s_tonemapProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_sky"), // passes clip-space positions through
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_tonemap"),
		true);
	s_hdrSampler = bgfx::createUniform("s_hdr", bgfx::UniformType::Sampler);
	s_tonemapUniform = bgfx::createUniform("u_tonemap", bgfx::UniformType::Vec4);
	s_bloomProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_sky"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_bloom"),
		true);
	s_bloomUniform = bgfx::createUniform("u_bloom", bgfx::UniformType::Vec4);
	s_bloomSampler = bgfx::createUniform("s_bloom", bgfx::UniformType::Sampler);
	for (bgfx::FrameBufferHandle& fb : s_bloomFb)
		fb = BGFX_INVALID_HANDLE;
	s_skyViewProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_sky"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_skyview"),
		true);
	s_aerialProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_sky"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_aerial"),
		true);
	s_atmosUniform = bgfx::createUniform("u_atmos", bgfx::UniformType::Vec4, 2);
	static const char* const kTableNames[4] = {"s_transmittance", "s_multiScatter", "s_skyView", "s_aerial"};
	for (int i = 0; i < 4; ++i)
		s_tableSamplers[i] = bgfx::createUniform(kTableNames[i], bgfx::UniformType::Sampler);
	bgfx::setViewRect(kSkyViewView, 0, 0, kSkyViewW, kSkyViewH);
	bgfx::setViewRect(kAerialView, 0, 0, kAerialW, kAerialH);
	s_cloudProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_sky"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_clouds"),
		true);
	s_taaProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_sky"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_taa"),
		true);
	s_taaUniform = bgfx::createUniform("u_taa", bgfx::UniformType::Vec4, 3);
	s_taaMtxUniform = bgfx::createUniform("u_taaMtx", bgfx::UniformType::Mat4, 2 + 2 * 5);
	s_taaThenUniform = bgfx::createUniform("u_taaThen", bgfx::UniformType::Mat4, kMotionObjects);
	s_depthSampler = bgfx::createUniform("s_depth", bgfx::UniformType::Sampler);
	s_historySampler = bgfx::createUniform("s_history", bgfx::UniformType::Sampler);
	s_aoDepthProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_sky"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_aodepth"),
		true);
	s_aoProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_sky"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_ao"),
		true);
	s_aoFilterProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_sky"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_aofilter"),
		true);
	s_aoUniform = bgfx::createUniform("u_ao", bgfx::UniformType::Vec4);
	s_aoPassUniform = bgfx::createUniform("u_aoPass", bgfx::UniformType::Vec4, 4);
	s_aoMtxUniform = bgfx::createUniform("u_aoMtx", bgfx::UniformType::Mat4);
	s_aoPrevUniform = bgfx::createUniform("u_aoPrev", bgfx::UniformType::Mat4);
	s_aoMotionUniform = bgfx::createUniform("u_aoMotion", bgfx::UniformType::Mat4, 2 * kMotionObjects);
	s_aoMotionInfoUniform = bgfx::createUniform("u_aoMotionInfo", bgfx::UniformType::Vec4, 2);
	s_aoSampler = bgfx::createUniform("s_ao", bgfx::UniformType::Sampler);
	s_aoRawSampler = bgfx::createUniform("s_aoRaw", bgfx::UniformType::Sampler);
	s_cloudsUniform = bgfx::createUniform("u_clouds", bgfx::UniformType::Vec4, 4);
	for (auto [program, name] : {std::pair{&s_velocityProgram, "fs_velocity"}, {&s_motionProgram, "fs_motion"}, {&s_dofProgram, "fs_dof"},
			 {&s_flareProgram, "fs_flare"}})
		*program = bgfx::createProgram(bgfx::createEmbeddedShader(kShaders, renderer, "vs_sky"), bgfx::createEmbeddedShader(kShaders, renderer, name), true);
	s_motionMtxUniform = bgfx::createUniform("u_motionMtx", bgfx::UniformType::Mat4, 2 + 2 * kMotionObjects);
	s_motionUniform = bgfx::createUniform("u_motion", bgfx::UniformType::Vec4, 5);
	s_motionBlurUniform = bgfx::createUniform("u_motionBlur", bgfx::UniformType::Vec4);
	s_dofUniform = bgfx::createUniform("u_dof", bgfx::UniformType::Vec4, 2);
	s_flareUniform = bgfx::createUniform("u_flare", bgfx::UniformType::Vec4, 3);
	s_velocitySampler = bgfx::createUniform("s_velocity", bgfx::UniformType::Sampler);
	s_tilesSampler = bgfx::createUniform("s_tiles", bgfx::UniformType::Sampler);
	s_dofSampler = bgfx::createUniform("s_dof", bgfx::UniformType::Sampler);
	s_flareSampler = bgfx::createUniform("s_flare", bgfx::UniformType::Sampler);
	s_cloudRayUniform = bgfx::createUniform("u_cloudRay", bgfx::UniformType::Vec4, 7);
	static const char* const kCloudNames[4] = {"s_weather", "s_cloudNoise", "s_cloudMap", "s_cloudHistory"};
	for (int i = 0; i < 4; ++i)
		s_cloudSamplers[i] = bgfx::createUniform(kCloudNames[i], bgfx::UniformType::Sampler);
	// The clouds' maps from the cache (~5 ms), so they're up from the first frame; the first time, generated
	// beside everything else and cached for the next.
	if (std::vector<unsigned char> weather, noise; cloudCacheRead(OFFROAD_CLOUD_CACHE, weather, noise))
		uploadClouds(weather, noise);
	else
		s_cloudMaps = std::async(std::launch::async, [] {
			cloudThreadPriority();
			if (!cloudCacheWrite(OFFROAD_CLOUD_CACHE, cloudWeather(), cloudNoise()))
				std::fprintf(stderr, "can't write %s\n", OFFROAD_CLOUD_CACHE);
		});
	createTargets();
	s_lightUniform = bgfx::createUniform("u_light", bgfx::UniformType::Vec4, 10);
	s_lightMtxUniform = bgfx::createUniform("u_lightMtx", bgfx::UniformType::Mat4, kMaxCascades);
	s_cascadeUniform = bgfx::createUniform("u_cascade", bgfx::UniformType::Vec4, kMaxCascades);
	s_spotUniform = bgfx::createUniform("u_spot", bgfx::UniformType::Vec4, 8);
	s_billboardLayout.begin()
		.add(bgfx::Attrib::Position, 3, bgfx::AttribType::Float)
		.add(bgfx::Attrib::TexCoord0, 2, bgfx::AttribType::Float)
		.add(bgfx::Attrib::Color0, 4, bgfx::AttribType::Uint8, true)
		.end();
	s_billboardProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_dust"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_dust"),
		true);
	s_glassProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_tex"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_glass"),
		true);
	s_cabinUniform = bgfx::createUniform("u_cabin", bgfx::UniformType::Vec4, 4);
	s_barrierProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_dust"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_barrier"),
		true);
	s_barrierUniform = bgfx::createUniform("u_barrier", bgfx::UniformType::Vec4, 2);
	s_skyProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_sky"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_sky"),
		true);
	{
		// Lat-long sphere; only positions matter, the shader colours it by direction.
		constexpr int kRings = 12, kSegments = 24;
		constexpr float kRadius = 500.0f;
		std::vector<Vertex> verts;
		std::vector<uint32_t> indices;
		for (int r = 0; r <= kRings; ++r) {
			const float phi = bx::kPi * float(r) / kRings;
			for (int sgm = 0; sgm <= kSegments; ++sgm) {
				const float theta = 2.0f * bx::kPi * float(sgm) / kSegments;
				verts.push_back({kRadius * std::sin(phi) * std::cos(theta), kRadius * std::cos(phi),
					kRadius * std::sin(phi) * std::sin(theta), 0, 0, 0, 0});
			}
		}
		for (int r = 0; r < kRings; ++r)
			for (int sgm = 0; sgm < kSegments; ++sgm) {
				const uint32_t a = uint32_t(r * (kSegments + 1) + sgm), b = a + kSegments + 1;
				indices.insert(indices.end(), {a, b, a + 1, a + 1, b, b + 1});
			}
		s_skyDome = meshCreate(verts, indices);
		s_fullscreen = meshCreate({{-1, -1, 0, 0, 0, 0, 0}, {3, -1, 0, 0, 0, 0, 0}, {-1, 3, 0, 0, 0, 0, 0}}, {0, 1, 2});
	}
	s_metalRough = bgfx::createUniform("s_metalRough", bgfx::UniformType::Sampler);
	s_terrainLayout.begin()
		.add(bgfx::Attrib::Position, 3, bgfx::AttribType::Float)
		.add(bgfx::Attrib::Normal, 4, bgfx::AttribType::Int16, true)
		.add(bgfx::Attrib::Color0, 4, bgfx::AttribType::Uint8, true)
		.add(bgfx::Attrib::Color1, 4, bgfx::AttribType::Uint8, true)
		.add(bgfx::Attrib::TexCoord1, 1, bgfx::AttribType::Float)
		.add(bgfx::Attrib::TexCoord2, 2, bgfx::AttribType::Int16, true)
		.add(bgfx::Attrib::Color2, 4, bgfx::AttribType::Uint8, true)
		.end();
	s_grassLayout.begin()
		.add(bgfx::Attrib::TexCoord7, 4, bgfx::AttribType::Float)
		.add(bgfx::Attrib::TexCoord6, 4, bgfx::AttribType::Float)
		.end();
	s_grassProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_grass"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_grass"),
		true);
	s_grassUniform = bgfx::createUniform("u_grass", bgfx::UniformType::Vec4);
	s_pushUniform = bgfx::createUniform("u_push", bgfx::UniformType::Vec4, 8);
	s_lodUniform = bgfx::createUniform("u_lod", bgfx::UniformType::Vec4, 2);
	s_terrainProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_terrain"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_terrain"),
		true);
	static const char* const kGroundSamplerNames[kGroundTextures] = {"s_grass", "s_earth", "s_rock", "s_sand", "s_mud", "s_gravel"};
	for (int i = 0; i < kGroundTextures; ++i)
		s_groundSamplers[i] = bgfx::createUniform(kGroundSamplerNames[i], bgfx::UniformType::Sampler);
	s_pbr = bgfx::createUniform("u_pbr", bgfx::UniformType::Vec4);
	s_wetUniform = bgfx::createUniform("u_wet", bgfx::UniformType::Vec4, 2);
	s_foliageProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_foliage"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_foliage"),
		true);
	s_shadowInstProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_shadow_inst"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_shadow"),
		true);
	s_impostorProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_impostor"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_impostor"),
		true);
	s_impostorUniform = bgfx::createUniform("u_impostor", bgfx::UniformType::Vec4);
	s_windUniform = bgfx::createUniform("u_wind", bgfx::UniformType::Vec4);
	s_originUniform = bgfx::createUniform("u_origin", bgfx::UniformType::Vec4);
	s_seaUniform = bgfx::createUniform("u_sea", bgfx::UniformType::Vec4);
	s_waterUniform = bgfx::createUniform("u_water", bgfx::UniformType::Vec4);
	s_rockUniform = bgfx::createUniform("u_rock", bgfx::UniformType::Vec4);
	s_soilUniform = bgfx::createUniform("u_soil", bgfx::UniformType::Vec4);
	s_noiseSampler = bgfx::createUniform("s_noise", bgfx::UniformType::Sampler);
	s_rutSampler = bgfx::createUniform("s_rut", bgfx::UniformType::Sampler);
	s_rutUniform = bgfx::createUniform("u_rut", bgfx::UniformType::Vec4);
	s_rutTexture = bgfx::createTexture2D(kRutWindow * kRutChunkCells, kRutWindow * kRutChunkCells, false, 1, bgfx::TextureFormat::R16, BGFX_SAMPLER_NONE);
	{
		// Tiling value noise for fs_terrain's mountains, so its octaves are texture taps whose mips fade
		// them to their mean far off: r, g, b at cells of 32, 8 and 4 texels, a another at 8.
		constexpr int kSize = 256, kCells[4] = {32, 8, 4, 8};
		auto lattice = [](int x, int z, uint32_t salt) {
			uint32_t h = uint32_t(x) * 73856093u ^ uint32_t(z) * 19349663u ^ salt * 83492791u;
			h ^= h >> 13;
			h *= 0x5bd1e995u;
			h ^= h >> 15;
			return float(h & 0xffffu) / 65535.0f;
		};
		auto smooth = [](float t) { return t * t * (3.0f - 2.0f * t); };
		std::vector<uint32_t> pixels(size_t(kSize) * kSize);
		for (int z = 0; z < kSize; ++z)
			for (int x = 0; x < kSize; ++x)
				for (int c = 0; c < 4; ++c) {
					const int k = kCells[c], n = kSize / k, ix = x / k, iz = z / k;
					const float fx = smooth(float(x % k) / float(k)), fz = smooth(float(z % k) / float(k));
					auto v = [&](int a, int b) { return lattice(a % n, b % n, uint32_t(c + 1)); };
					const float value = std::lerp(std::lerp(v(ix, iz), v(ix + 1, iz), fx), std::lerp(v(ix, iz + 1), v(ix + 1, iz + 1), fx), fz);
					pixels[size_t(z) * kSize + x] |= uint32_t(std::lround(value * 255.0f)) << (8 * c);
				}
		s_noise = textureCreateRgba8(kSize, kSize, pixels.data(), false);
	}
	s_waterProgram = bgfx::createProgram(
		bgfx::createEmbeddedShader(kShaders, renderer, "vs_water"),
		bgfx::createEmbeddedShader(kShaders, renderer, "fs_water"),
		true);
	{
		// The sea round the eye out past the far plane: a 49 x 49 grid, cells growing with the square of
		// the distance (~140 m by the eye), so the interpolated positions stay fine where it's looked at.
		constexpr int kN = 48;
		constexpr float kReach = 80000.0f; // the farthest view distance (settings.cpp)
		std::vector<Vertex> verts;
		std::vector<uint32_t> indices;
		for (int j = 0; j <= kN; ++j)
			for (int i = 0; i <= kN; ++i) {
				const float u = 2.0f * float(i) / kN - 1.0f, v = 2.0f * float(j) / kN - 1.0f;
				verts.push_back({std::copysign(u * u, u) * kReach, 0.0f, std::copysign(v * v, v) * kReach, 0, 1, 0, 0});
			}
		for (int j = 0; j < kN; ++j)
			for (int i = 0; i < kN; ++i) {
				const uint32_t a = uint32_t(j * (kN + 1) + i), b = a + 1, c = a + kN + 1, d = c + 1;
				indices.insert(indices.end(), {a, c, d, a, d, b});
			}
		s_waterGrid = meshCreate(verts, indices);
	}
	{
		// v flipped: atlas row 0 is the top of the tree.
		const std::vector<TexturedVertex> card = {{-0.5f, 0.0f, 0.0f, 0, 1, 0, 0.0f, 1.0f}, {0.5f, 0.0f, 0.0f, 0, 1, 0, 1.0f, 1.0f},
			{0.5f, 1.0f, 0.0f, 0, 1, 0, 1.0f, 0.0f}, {-0.5f, 1.0f, 0.0f, 0, 1, 0, 0.0f, 0.0f}};
		s_card = meshCreateTextured(card, {0, 1, 2, 0, 2, 3});
	}
	constexpr int kPre = 12 + kProbeViews + kPostViews; // the views before the bloom
	bgfx::ViewId order[kPre + 2 + 2 * kMaxBloom] = {kSkyViewView, kAerialView, kCloudView, kShadowView, kShadowView + 1, kShadowView + 2,
		kProbeView, kProbeView + 1, 0,
		kWaterView, kAoDepthView, kAoView, kAoFilterView, kTaaView, kVelocityView, kDofDownView, kDofBlurView, kDofView, kTileView, kNeighbourView,
		kMotionView, kFlareView};
	for (int i = 0; i < kMaxBloom; ++i) {
		order[kPre + i] = bgfx::ViewId(kBloomView + i);                             // down, largest first
		order[kPre + kMaxBloom + i] = bgfx::ViewId(kBloomView + 2 * kMaxBloom - 1 - i); // up, smallest first
	}
	order[kPre + 2 * kMaxBloom] = kTonemapView;
	order[kPre + 1 + 2 * kMaxBloom] = kImguiView;
	bgfx::setViewOrder(0, kPre + 2 + 2 * kMaxBloom, order);
	return true;
}

void renderShutdown()
{
	for (bgfx::FrameBufferHandle fb : s_probeFb)
		bgfx::destroy(fb);
	bgfx::destroy(s_probeTex);
	bgfx::destroy(s_blank);
	bgfx::destroy(s_probeDepth);
	bgfx::destroy(s_probeSampler);
	bgfx::destroy(s_probeUniform);
	bgfx::destroy(s_imguiTexture);
	bgfx::destroy(s_imguiProgram);
	for (bgfx::UniformHandle u : s_groundSamplers)
		bgfx::destroy(u);
	bgfx::destroy(s_terrainProgram);
	bgfx::destroy(s_grassProgram);
	bgfx::destroy(s_grassUniform);
	bgfx::destroy(s_pushUniform);
	bgfx::destroy(s_lodUniform);
	bgfx::destroy(s_foliageProgram);
	bgfx::destroy(s_shadowInstProgram);
	bgfx::destroy(s_impostorProgram);
	bgfx::destroy(s_impostorUniform);
	bgfx::destroy(s_windUniform);
	bgfx::destroy(s_originUniform);
	bgfx::destroy(s_seaUniform);
	bgfx::destroy(s_waterUniform);
	for (bgfx::TextureHandle copy : s_sceneCopy)
		if (bgfx::isValid(copy))
			bgfx::destroy(copy);
	bgfx::destroy(s_rockUniform);
	bgfx::destroy(s_soilUniform);
	bgfx::destroy(s_noiseSampler);
	bgfx::destroy(s_rutSampler);
	bgfx::destroy(s_rutUniform);
	bgfx::destroy(s_rutTexture);
	bgfx::destroy(s_noise);
	bgfx::destroy(s_waterProgram);
	meshDestroy(s_waterGrid);
	meshDestroy(s_card);
	bgfx::destroy(s_pbr);
	bgfx::destroy(s_wetUniform);
	bgfx::destroy(s_metalRough);
	meshDestroy(s_skyDome);
	meshDestroy(s_fullscreen);
	for (bgfx::TextureHandle t : {s_transmittance, s_multiScatter})
		if (bgfx::isValid(t))
			bgfx::destroy(t);
	bgfx::destroy(s_skyViewFb);
	bgfx::destroy(s_aerialFb);
	bgfx::destroy(s_skyViewProgram);
	bgfx::destroy(s_aerialProgram);
	bgfx::destroy(s_cloudProgram);
	bgfx::destroy(s_cloudsUniform);
	bgfx::destroy(s_cloudRayUniform);
	for (bgfx::UniformHandle u : s_cloudSamplers)
		bgfx::destroy(u);
	if (bgfx::isValid(s_weather)) {
		bgfx::destroy(s_weather);
		bgfx::destroy(s_cloudNoise);
	}
	for (bgfx::FrameBufferHandle fb : s_cloudFb)
		if (bgfx::isValid(fb))
			bgfx::destroy(fb);
	bgfx::destroy(s_atmosUniform);
	for (bgfx::UniformHandle u : s_tableSamplers)
		bgfx::destroy(u);
	bgfx::destroy(s_hdr);
	for (bgfx::FrameBufferHandle fb : s_taaFb)
		if (bgfx::isValid(fb))
			bgfx::destroy(fb);
	bgfx::destroy(s_taaProgram);
	for (bgfx::UniformHandle u : {s_taaUniform, s_taaMtxUniform, s_taaThenUniform, s_depthSampler, s_historySampler})
		bgfx::destroy(u);
	for (bgfx::FrameBufferHandle fb : s_aoFb)
		if (bgfx::isValid(fb))
			bgfx::destroy(fb);
	bgfx::destroy(s_aoDepthProgram);
	bgfx::destroy(s_aoProgram);
	bgfx::destroy(s_aoFilterProgram);
	for (bgfx::UniformHandle u : {s_aoUniform, s_aoPassUniform, s_aoMtxUniform, s_aoPrevUniform, s_aoSampler, s_aoRawSampler, s_aoMotionUniform,
			 s_aoMotionInfoUniform})
		bgfx::destroy(u);
	for (bgfx::FrameBufferHandle fb : {s_velocityFb, s_postFb, s_sceneFb, s_tileFb[0], s_tileFb[1], s_dofFb[0], s_dofFb[1], s_flareFb})
		if (bgfx::isValid(fb))
			bgfx::destroy(fb);
	for (bgfx::ProgramHandle program : {s_velocityProgram, s_motionProgram, s_dofProgram, s_flareProgram})
		bgfx::destroy(program);
	for (bgfx::UniformHandle u : {s_motionMtxUniform, s_motionUniform, s_motionBlurUniform, s_dofUniform, s_flareUniform, s_velocitySampler,
			 s_tilesSampler, s_dofSampler, s_flareSampler})
		bgfx::destroy(u);
	bgfx::destroy(s_tonemapProgram);
	bgfx::destroy(s_hdrSampler);
	bgfx::destroy(s_tonemapUniform);
	for (bgfx::FrameBufferHandle fb : s_bloomFb)
		bgfx::destroy(fb);
	bgfx::destroy(s_bloomProgram);
	bgfx::destroy(s_bloomUniform);
	bgfx::destroy(s_bloomSampler);
	bgfx::destroy(s_skyProgram);
	bgfx::destroy(s_billboardProgram);
	bgfx::destroy(s_glassProgram);
	bgfx::destroy(s_cabinUniform);
	bgfx::destroy(s_barrierProgram);
	bgfx::destroy(s_barrierUniform);
	bgfx::destroy(s_lightMtxUniform);
	bgfx::destroy(s_lightUniform);
	for (int i = 0; i < kMaxCascades; ++i) {
		bgfx::destroy(s_shadowSamplers[i]);
		bgfx::destroy(s_shadowMaps[i]);
	}
	bgfx::destroy(s_cascadeUniform);
	bgfx::destroy(s_spotUniform);
	bgfx::destroy(s_shadowProgram);
	bgfx::destroy(s_material);
	bgfx::destroy(s_emission);
	bgfx::destroy(s_albedo);
	for (bgfx::TextureHandle t : {s_buildingDetail, s_buildingNormal})
		if (bgfx::isValid(t))
			bgfx::destroy(t);
	for (bgfx::UniformHandle u : {s_buildingDetailSampler, s_buildingNormalSampler})
		if (bgfx::isValid(u))
			bgfx::destroy(u);
	bgfx::destroy(s_texProgram);
	bgfx::destroy(s_skinProgram);
	bgfx::destroy(s_shadowSkinProgram);
	bgfx::destroy(s_bonesUniform);
	bgfx::destroy(s_opacity);
	bgfx::destroy(s_program);
	bgfx::shutdown();
}

void renderResize(int width, int height)
{
	s_swapChain.width = uint32_t(width);
	s_swapChain.height = uint32_t(height);
	bgfx::reset(s_reset, &s_swapChain);
	createTargets();
}

void renderSetLighting(const Lighting& lighting)
{
	s_light = lighting;
}

void renderSetAtmosphere(const Atmosphere& atmosphere)
{
	// Half floats; the transmittance table holds optical depth, which they keep precise.
	auto upload = [](bgfx::TextureHandle& texture, const std::vector<float>& data, int w, int h) {
		if (bgfx::isValid(texture))
			bgfx::destroy(texture);
		const bgfx::Memory* mem = bgfx::alloc(uint32_t(data.size() * sizeof(uint16_t)));
		uint16_t* half = reinterpret_cast<uint16_t*>(mem->data);
		for (size_t i = 0; i < data.size(); ++i)
			half[i] = bx::halfFromFloat(data[i]);
		texture = bgfx::createTexture2D(uint16_t(w), uint16_t(h), false, 1, bgfx::TextureFormat::RGBA16F, BGFX_SAMPLER_UVW_CLAMP, mem);
	};
	upload(s_transmittance, atmosphere.transmittance, kTransmittanceW, kTransmittanceH);
	upload(s_multiScatter, atmosphere.multiScatter, kMultiScatterSize, kMultiScatterSize);
}

void renderSetHeadlights(int mode, const float lamps[2][3], const float forward[3], const float up[3])
{
	// Halogen-warm white. Low beam: a wide spread, brightest just under the cut-off and falling off
	// steeply downwards, so the road from 5 to 30 m is lit about evenly (as real beam patterns are
	// shaped) rather than a blinding pool at the bumper; main beam on top of it: level, narrower,
	// reaching further. Intensity in the lighting state's units (the midday sun is ~1), the road lit
	// through its retroreflection (lighting.sh kGroundRetro).
	const float low = mode >= 1 ? 265.0f : 0.0f, main = mode == 2 ? 530.0f : 0.0f;
	float dir[3];
	for (int k = 0; k < 3; ++k)
		dir[k] = forward[k] - 0.01f * up[k]; // the low beam aims a little down
	const float len = std::sqrt(dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]);
	const float spot[6][4] = {{lamps[0][0], lamps[0][1], lamps[0][2], low}, {lamps[1][0], lamps[1][1], lamps[1][2], 0.77f},
		{dir[0] / len, dir[1] / len, dir[2] / len, 0.94f}, {up[0], up[1], up[2], 0.03f},
		{forward[0], forward[1], forward[2], 0.985f}, {main, 0.87f, 0.03f, 0.0f}};
	std::copy(&spot[0][0], &spot[0][0] + 24, &s_spot[0][0]);
}

void renderSetTailLights(const float lamps[2][3], float strength)
{
	std::copy(lamps[0], lamps[0] + 3, s_spot[6]);
	std::copy(lamps[1], lamps[1] + 3, s_spot[7]);
	s_spot[6][3] = strength;
}

void renderSetOptions(bool vsync, int msaa, int cascades, float farPlane, bool bloom, int clouds, bool ao, int reflections, bool anisotropy)
{
	reflections = std::clamp(reflections, 0, kProbeViews);
	if (reflections != s_probeRate)
		s_probeDrawn = 0;
	s_probeRate = reflections;
	s_farPlane = farPlane;
	s_cloudMode = clouds;
	s_bloom = bloom ? kMaxBloom : 0;
	const uint32_t reset = (vsync ? BGFX_RESET_VSYNC : 0) | (anisotropy ? BGFX_RESET_MAXANISOTROPY : 0);
	msaa = std::clamp(msaa, 0, kTaa);
	if (reset != s_reset || msaa != s_msaa || ao != s_ao) {
		if (reset != s_reset)
			bgfx::reset(reset, &s_swapChain);
		s_reset = reset;
		s_msaa = msaa;
		s_ao = ao;
		createTargets();
	}
	// Unused cascades (and all of them with shadows off) rasterise into one texel; the shaders skip them.
	s_cascades = std::clamp(cascades, 0, kMaxCascades);
	for (int i = 0; i < kMaxCascades; ++i) {
		const uint16_t size = i < s_cascades ? kShadowSize : 1;
		bgfx::setViewRect(bgfx::ViewId(kShadowView + i), 0, 0, size, size);
	}
}

void renderSetPost(bool motionBlur, bool depthOfField, bool lensFlare)
{
	const bool before = postRuns();
	s_motionBlur = motionBlur;
	s_dof = depthOfField;
	s_flare = lensFlare;
	if (postRuns() != before)
		createTargets(); // the depth readable, the targets
}

void renderSetFocus(float distance, float blur)
{
	s_focus = distance;
	s_dofBlur = blur;
}

// motionMatrices: for each object set this frame, the world (relative to the origin) to its box (-1..1, w 2 if
// it's round) and its box to where it was last frame; bound, a sphere round them all. face: a wheel's turn only as
// far as the eye sees its face (the motion blur), else its whole turn (TAA's history). Returns how many.
static int motionMatrices(float (*out)[16], float bound[4], bool face, float (*then)[16] = nullptr)
{
	float sphere[4] = {}, set = 0.0f; // round them all, to spare the rest of the screen the tests
	for (const MotionObject& o : s_motionObjects)
		if (o.now) {
			set += 1.0f;
			for (int k = 0; k < 3; ++k)
				sphere[k] += o.model[12 + k];
		}
	for (int k = 0; k < 3; ++k)
		sphere[k] /= std::max(set, 1.0f);
	for (const MotionObject& o : s_motionObjects)
		if (o.now) // the box's corners are within its origin's offset plus its half diagonal of the origin
			sphere[3] = std::max(sphere[3], std::hypot(o.model[12] - sphere[0], o.model[13] - sphere[1], o.model[14] - sphere[2])
				+ 0.5f * std::hypot(o.min[0] + o.max[0], o.min[1] + o.max[1], o.min[2] + o.max[2])
				+ 0.5f * std::hypot(o.max[0] - o.min[0], o.max[1] - o.min[1], o.max[2] - o.min[2]));
	std::copy(sphere, sphere + 4, bound);
	bound[0] -= s_origin[0];
	bound[2] -= s_origin[2];
	int count = 0;
	for (const MotionObject& o : s_motionObjects) {
		if (o.now) {
			float box[16], model[16], before[16], now[16];
			bx::mtxSRT(box, 0.5f * (o.max[0] - o.min[0]), 0.5f * (o.max[1] - o.min[1]), 0.5f * (o.max[2] - o.min[2]), 0.0f, 0.0f, 0.0f,
				0.5f * (o.max[0] + o.min[0]), 0.5f * (o.max[1] + o.min[1]), 0.5f * (o.max[2] + o.min[2]));
			fromOrigin(o.model, model);
			fromOrigin(o.last ? o.before : o.model, before);
			if (o.round && face) {
				// A wheel's outline stands still while it turns: blurred only as far as the eye sees its face, where
				// the turn stays inside the outline, not its tread edge on, where the blur would smear it up and down
				// past its own shape. ponytail: the turn scaled linearly (along the chord, not the arc).
				const float axis[3] = {model[0], model[1], model[2]}, to[3] = {model[12] - s_eye[0] + s_origin[0], model[13] - s_eye[1],
					model[14] - s_eye[2] + s_origin[2]};
				const float c = std::abs(axis[0] * to[0] + axis[1] * to[1] + axis[2] * to[2])
					/ std::max(std::sqrt((axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]) * (to[0] * to[0] + to[1] * to[1] + to[2] * to[2])), 1e-6f);
				const float seen = std::clamp((c - 0.25f) / 0.5f, 0.0f, 1.0f);
				for (int k = 0; k < 12; ++k) // the turn; its hub still goes where it went
					before[k] = model[k] + seen * (before[k] - model[k]);
			}
			bx::mtxMul(now, box, model);
			bx::mtxInverse(out[2 * count], now);
			out[2 * count][15] = o.round ? 2.0f : 1.0f;
			bx::mtxMul(out[2 * count + 1], box, before);
			if (then) { // the world to its box last frame
				float was[16];
				bx::mtxMul(was, box, before);
				bx::mtxInverse(then[count], was);
				then[count][15] = out[2 * count][15];
			}
			++count;
		}
	}
	return count;
}

// ao.sh's u_aoMotion and u_aoMotionInfo (x: objects, then the sphere round them) from this frame's motion objects so far.
static void bindAoMotion()
{
	float mtx[2 * kMotionObjects][16], info[2][4] = {};
	info[0][0] = float(motionMatrices(mtx, info[1], false));
	bgfx::setUniform(s_aoMotionUniform, mtx, 2 * kMotionObjects);
	bgfx::setUniform(s_aoMotionInfoUniform, info, 2);
}

void renderMotionObject(int slot, const float model[16], const float min[3], const float max[3], bool round)
{
	MotionObject& o = s_motionObjects[slot];
	std::copy(model, model + 16, o.model);
	std::copy(min, min + 3, o.min);
	std::copy(max, max + 3, o.max);
	o.round = round;
	o.now = true;
}

void renderSetNear(float metres)
{
	s_near = metres;
}

void renderSetFov(float degrees)
{
	s_fov = degrees;
}

// Copies the chunks the window holds into the rut texture, at the frame boundary (bgfx applies it before the frame's draws).
static void rutUpload(const float eye[3])
{
	auto modPos = [](int a) { return ((a % kRutWindow) + kRutWindow) % kRutWindow; };
	auto put = [&](int cx, int cz) {
		const RutChunk* chunk = rutChunkAt(cx, cz);
		const bgfx::Memory* mem = bgfx::alloc(kRutChunkCells * kRutChunkCells * 2);
		if (chunk)
			std::memcpy(mem->data, chunk->depth, mem->size);
		else
			std::memset(mem->data, 0, mem->size);
		bgfx::updateTexture2D(s_rutTexture, 0, 0, uint16_t(modPos(cx) * kRutChunkCells), uint16_t(modPos(cz) * kRutChunkCells),
			kRutChunkCells, kRutChunkCells, mem, kRutChunkCells * 2);
	};
	const int count = rutChunkCount();
	if (rutGeneration() != s_rutGeneration)
		s_rutValid = false; // rutClear(): a map load or reset; the next ruts upload everything afresh
	s_rutGeneration = rutGeneration();
	s_rutParams[3] = 0.0f;
	if (count == 0) {
		rutDirty().clear();
		return;
	}
	const float chunkM = kRutCell * kRutChunkCells;
	const int camera[2] = {int(std::floor(eye[0] / chunkM)), int(std::floor(eye[2] / chunkM))};
	if (!s_rutValid || std::abs(camera[0] - (s_rutWindow[0] + kRutWindow / 2)) > 3 || std::abs(camera[1] - (s_rutWindow[1] + kRutWindow / 2)) > 3) {
		const int next[2] = {camera[0] - kRutWindow / 2, camera[1] - kRutWindow / 2};
		for (int cz = next[1]; cz < next[1] + kRutWindow; ++cz)
			for (int cx = next[0]; cx < next[0] + kRutWindow; ++cx) {
				const bool old = s_rutValid && cx >= s_rutWindow[0] && cx < s_rutWindow[0] + kRutWindow && cz >= s_rutWindow[1] && cz < s_rutWindow[1] + kRutWindow;
				if (!old)
					put(cx, cz); // shortcut: a teleport reuploads all 2500 chunks (a few ms, once)
			}
		s_rutWindow[0] = next[0];
		s_rutWindow[1] = next[1];
		s_rutValid = true;
	}
	for (RutChunk* chunk : rutDirty()) {
		chunk->dirty = false;
		if (chunk->cx >= s_rutWindow[0] && chunk->cx < s_rutWindow[0] + kRutWindow && chunk->cz >= s_rutWindow[1] && chunk->cz < s_rutWindow[1] + kRutWindow)
			put(chunk->cx, chunk->cz);
	}
	rutDirty().clear();
	s_rutParams[0] = (s_rutWindow[0] + kRutWindow / 2) * chunkM;
	s_rutParams[1] = (s_rutWindow[1] + kRutWindow / 2) * chunkM;
	s_rutParams[2] = 40.0f;
	s_rutParams[3] = 0.5f * kRutWindow * chunkM; // 50 m
}

void renderBeginFrame(int width, int height, const float eye[3], const float at[3], const float focus[3])
{
	rutUpload(eye);
	static const auto start = std::chrono::steady_clock::now(); // wind clock, real seconds
	s_time = std::chrono::duration<float>(std::chrono::steady_clock::now() - start).count();
	// Sun cascades: each an orthographic camera down the sun's rays, sized to the bounding sphere
	// of its slice of the view frustum (so turning the camera doesn't change the texel grid) and
	// snapped to whole texels so edges don't crawl. The depth range reaches kCasterReach up-sun of
	// the sphere, so a hill outside the view can still shadow what's in it.
	const bx::Vec3 sun = bx::normalize(bx::Vec3{s_light.sunDir[0], s_light.sunDir[1], s_light.sunDir[2]});
	std::copy(eye, eye + 3, s_eye);
	s_origin[0] = std::round(eye[0] / kOriginStep) * kOriginStep;
	s_origin[2] = std::round(eye[2] / kOriginStep) * kOriginStep;
	// The eye and what it looks at, relative to the origin: everything below is in that frame.
	const bx::Vec3 eyeV = {eye[0] - s_origin[0], eye[1], eye[2] - s_origin[2]};
	const bx::Vec3 atV = {at[0] - s_origin[0], at[1], at[2] - s_origin[2]};
	const bx::Vec3 forward = bx::normalize(bx::sub(atV, eyeV));
	const bx::Vec3 right = bx::normalize(bx::cross(forward, {0.0f, 1.0f, 0.0f}));
	const bx::Vec3 upV = bx::cross(right, forward);
	const float tanY = std::tan(0.5f * s_fov * bx::kPi / 180.0f), tanX = tanY * float(width) / float(height);
	const bgfx::Caps* caps = bgfx::getCaps();
	for (int i = 0; i < kMaxCascades; ++i) {
		if (i >= s_cascades) {
			std::fill(std::begin(s_cascadeParams[i]), std::end(s_cascadeParams[i]), 0.0f);
			continue;
		}
		const float near = i == 0 ? s_near : kSplits[s_cascades][i - 1], far = kSplits[s_cascades][i];
		// Sphere round the slice's eight corners, centred on the view axis.
		bx::Vec3 centre = bx::mad(forward, 0.5f * (near + far), eyeV);
		float radius = 0.0f;
		for (float d : {near, far})
			for (float sx : {-1.0f, 1.0f})
				for (float sy : {-1.0f, 1.0f}) {
					const bx::Vec3 corner = bx::add(bx::mad(forward, d, eyeV), bx::add(bx::mul(right, sx * tanX * d), bx::mul(upV, sy * tanY * d)));
					radius = std::max(radius, bx::length(bx::sub(corner, centre)));
				}
		radius *= 1.02f;
		const float absolute[3] = {centre.x + s_origin[0], centre.y, centre.z + s_origin[2]}; // for the caster tests
		std::copy(absolute, absolute + 3, s_cascadeCentre[i]);
		s_cascadeRadius[i] = radius;
		float lightView[16], lightProj[16];
		bx::mtxLookAt(lightView, bx::mad(sun, radius + kCasterReach, centre), centre, {0.0f, 1.0f, 0.0f}, bx::Handedness::Right);
		const float texel = 2.0f * radius / kShadowSize;
		// Snapped on the map's texel grid (in doubles), not the origin's, so an origin jump doesn't move it.
		const double lx = double(lightView[0] * centre.x + lightView[4] * centre.y + lightView[8] * centre.z + lightView[12])
			+ double(lightView[0]) * s_origin[0] + double(lightView[8]) * s_origin[2];
		const double ly = double(lightView[1] * centre.x + lightView[5] * centre.y + lightView[9] * centre.z + lightView[13])
			+ double(lightView[1]) * s_origin[0] + double(lightView[9]) * s_origin[2];
		lightView[12] += float(std::round(lx / texel) * texel - lx);
		lightView[13] += float(std::round(ly / texel) * texel - ly);
		const float depthRange = 2.0f * radius + kCasterReach + 1.0f;
		bx::mtxOrtho(lightProj, -radius, radius, -radius, radius, 1.0f, depthRange + 1.0f, 0.0f, caps->homogeneousDepth,
			bx::Handedness::Right);
		bgfx::setViewTransform(bgfx::ViewId(kShadowView + i), lightView, lightProj);
		bgfx::touch(bgfx::ViewId(kShadowView + i));
		// Clip space to shadow map texture coordinates, per backend conventions.
		const float sy = caps->originBottomLeft ? 0.5f : -0.5f;
		const float sz = caps->homogeneousDepth ? 0.5f : 1.0f;
		const float tz = caps->homogeneousDepth ? 0.5f : 0.0f;
		const float crop[16] = {0.5f, 0, 0, 0, 0, sy, 0, 0, 0, 0, sz, 0, 0.5f, 0.5f, tz, 1.0f};
		float projCrop[16];
		bx::mtxMul(projCrop, lightProj, crop);
		bx::mtxMul(s_lightMtx[i], lightView, projCrop);
		s_cascadeParams[i][0] = far;
		s_cascadeParams[i][1] = texel;
		s_cascadeParams[i][2] = 1.0f / depthRange;
		s_cascadeParams[i][3] = float(s_cascades);
	}
	(void)focus;

	bgfx::setViewRect(0, 0, 0, uint16_t(width), uint16_t(height));
	auto byte = [](float c) { return uint32_t(std::lround(std::clamp(c, 0.0f, 1.0f) * 255.0f)); };
	bgfx::setViewClear(0, BGFX_CLEAR_COLOR | BGFX_CLEAR_DEPTH,
		byte(s_light.clearColor[0]) << 24 | byte(s_light.clearColor[1]) << 16 | byte(s_light.clearColor[2]) << 8 | 0xff, 0.0f, 0);
	float view[16], proj[16], depthProj[16];
	bx::mtxLookAt(view, eyeV, atV, {0.0f, 1.0f, 0.0f}, bx::Handedness::Right);
	bx::mtxProj(proj, s_fov, float(width) / float(height), s_near, s_farPlane,
		bgfx::getCaps()->homogeneousDepth, bx::Handedness::Right);
	// Near and far swapped: reversed depth (kSceneDepthTest). Culling keeps the usual one.
	bx::mtxProj(depthProj, s_fov, float(width) / float(height), s_farPlane, s_near,
		bgfx::getCaps()->homogeneousDepth, bx::Handedness::Right);
	bgfx::setViewTransform(0, view, depthProj);
	std::copy(std::begin(view), std::end(view), s_view);
	// TAA: the scene's projection a sub-pixel off each frame, along Halton(2, 3) over 8 frames, and this frame's
	// clip space mapped back to the last one's. Only the scene view: the shadow cascades, the clouds (their own
	// jitter) and the UI stay put. A cut (a respawn, a teleport, a new map, the title's director) leaves nothing
	// worth reprojecting: a jump of over 4 m or 12 degrees in a frame, or a new field of view, starts afresh.
	s_taaDither = 0.0f;
	const float moved = std::hypot(eye[0] - s_taaPrevEye[0], eye[1] - s_taaPrevEye[1], eye[2] - s_taaPrevEye[2]);
	const float turned = forward.x * s_taaPrevForward[0] + forward.y * s_taaPrevForward[1] + forward.z * s_taaPrevForward[2];
	const bool cut = moved > 4.0f || turned < 0.978f || s_fov != s_taaPrevFov;
	float sceneProj[16]; // the projection the scene is drawn with
	std::copy(std::begin(depthProj), std::end(depthProj), sceneProj);
	float shift[16]; // this frame's origin to the last one's
	bx::mtxTranslate(shift, s_origin[0] - s_taaPrevOrigin[0], 0.0f, s_origin[2] - s_taaPrevOrigin[2]);
	if (s_msaa == kTaa) {
		if (cut)
			s_taaFresh = true;
		const auto halton = [](int i, int base) {
			float f = 1.0f, r = 0.0f;
			for (; i > 0; i /= base) {
				f /= float(base);
				r += f * float(i % base);
			}
			return r;
		};
		const int k = int(s_taaFrame++ % 8) + 1;
		s_taaDither = std::fmod(0.618034f * float(s_taaFrame % 64), 1.0f);
		sceneProj[8] += (2.0f * halton(k, 2) - 1.0f) / float(width) * sceneProj[11]; // clip x / w moves by the offset
		sceneProj[9] += (2.0f * halton(k, 3) - 1.0f) / float(height) * sceneProj[11];
		bgfx::setViewTransform(0, view, sceneProj);
		// A pixel back to the world through the unjittered projection, so each one keeps the same point from frame
		// to frame. Through the jittered one the history followed the jitter and the whole picture shook by up to
		// half a pixel (easiest seen parked); the jitter now only reaches this frame's share of the blend.
		float viewProj[16];
		bx::mtxMul(viewProj, view, depthProj);
		bx::mtxInverse(s_taaMtx[0], viewProj);
		bx::mtxMul(s_taaMtx[1], shift, s_taaPrev);
		bx::mtxMul(s_taaPrev, view, depthProj); // the history is unjittered: the jitter averages out
	}
	bgfx::setViewRect(kWaterView, 0, 0, uint16_t(width), uint16_t(height));
	bgfx::setViewTransform(kWaterView, view, sceneProj);
	bgfx::touch(kWaterView);
	s_sceneCopied = false;
	// Ambient occlusion: the lit shaders find last frame's at a point through last frame's view (jittered, as
	// its depth was); the filter goes from this frame's depth back to the world. A cut leaves none to read.
	if (aoRuns()) {
		float viewProj[16];
		bx::mtxMul(viewProj, view, sceneProj);
		bx::mtxMul(s_aoPrev, shift, s_aoPrevViewProj);
		bx::mtxInverse(s_aoInvViewProj, viewProj);
		bx::mtxInverse(s_aoInvProj, sceneProj);
		std::copy(std::begin(sceneProj), std::end(sceneProj), s_aoProj);
		std::copy(std::begin(viewProj), std::end(viewProj), s_aoPrevViewProj);
		if (cut)
			s_aoLast = -1;
	}
	// Motion blur: this frame's clip space back to the world, and the world into the last frame's, both unjittered
	// (TAA's jitter is in the depth only, a fraction of a pixel: no blur from it). After a cut, none.
	{
		float viewProj[16];
		bx::mtxMul(viewProj, view, depthProj);
		bx::mtxInverse(s_motionMtx[0], viewProj);
		bx::mtxMul(s_motionMtx[1], shift, s_motionPrev);
		std::copy(std::begin(viewProj), std::end(viewProj), s_motionPrev);
		s_motionFresh = s_motionFresh || cut;
		const float motion[4][4] = {{s_motionFresh ? 0.0f : 0.5f * kShutter, kMaxMotion * float(height), 0.0f, caps->originBottomLeft ? 1.0f : -1.0f},
			{caps->homogeneousDepth ? 2.0f : 1.0f, caps->homogeneousDepth ? -1.0f : 0.0f, 0.0f, 0.0f}, {eyeV.x, eyeV.y, eyeV.z, 0.0f},
			{forward.x, forward.y, forward.z, 0.0f}};
		std::copy(&motion[0][0], &motion[0][0] + 16, &s_motion[0][0]);
		s_motionFresh = false;
		// The lens flare: the sun on the screen (the moon at night, fainter), if it's in front and near the frame. The meter
		// (fs_flare) reads the scene over the disc's inner 85 % (radius 0.004 rad); 30 x 0.8 is the disc's mean (fs_sky).
		s_flareParams[0][3] = 0.0f;
		const bool sun = s_light.sunDisc > 0.0f;
		const float* to = sun ? s_light.sun : s_light.moonDir;
		const float len = std::sqrt(to[0] * to[0] + to[1] * to[1] + to[2] * to[2]);
		float clip[4];
		const float dir[4] = {to[0] / len, to[1] / len, to[2] / len, 0.0f};
		bx::vec4MulMtx(clip, dir, viewProj);
		const float disc = sun ? s_light.sunDisc * 0.8f : 0.95f * 0.5f * s_light.moonDisc; // the moon: half lit, say
		if (s_flare && clip[3] > 0.0f && disc > 0.0f && std::abs(clip[0]) < 1.3f * clip[3] && std::abs(clip[1]) < 1.3f * clip[3]) {
			const float u = 0.5f + 0.5f * clip[0] / clip[3], v = 0.5f + 0.5f * clip[1] / clip[3] * (caps->originBottomLeft ? 1.0f : -1.0f);
			const float* c = s_light.sunColor;
			const float luma = sun ? 0.2126f * c[0] + 0.7152f * c[1] + 0.0722f * c[2] : 1.0f;
			const float strength = sun ? 1.0f : 0.3f;
			const float flare[3][4] = {{u, v, float(width) / float(height), 1.0f},
				{c[0] * strength, c[1] * strength, c[2] * strength, (sun ? 0.004f : 0.0045f) / (2.0f * tanY)},
				{1.0f / std::max(disc * luma, 1e-6f), 0.2f + 0.3f * u, 0.0f, 0.0f}};
			std::copy(&flare[0][0], &flare[0][0] + 12, &s_flareParams[0][0]);
		}
	}
	std::copy(s_origin, s_origin + 3, s_taaPrevOrigin);
	std::copy(eye, eye + 3, s_taaPrevEye);
	s_taaPrevForward[0] = forward.x;
	s_taaPrevForward[1] = forward.y;
	s_taaPrevForward[2] = forward.z;
	s_taaPrevFov = s_fov;
	// Culling (renderViewProj) works in map coordinates.
	float mapView[16];
	bx::mtxLookAt(mapView, {eye[0], eye[1], eye[2]}, {at[0], at[1], at[2]}, {0.0f, 1.0f, 0.0f}, bx::Handedness::Right);
	bx::mtxMul(s_viewProj, mapView, proj);
	bgfx::touch(0);

	// The atmosphere's tables for this sun and eye (atmosphere.sh), drawn before everything (setViewOrder)
	// when the sun has moved (~0.01 degree), the eye climbed or sank 5 m, or the haze, gain or reach changed:
	// ~0.3 ms on this GPU, every few seconds instead of every frame. Not before renderSetAtmosphere (the splash's
	// frames): with no tables bound, Vulkan reads descriptors never written.
	if (bgfx::isValid(s_transmittance)) {
		const float sunY = s_light.sun[1] / std::sqrt(s_light.sun[0] * s_light.sun[0] + s_light.sun[1] * s_light.sun[1] + s_light.sun[2] * s_light.sun[2]);
		const float atmos[2][4] = {{std::sqrt(std::max(1.0f - sunY * sunY, 0.0f)), sunY, 6360.0f + std::max(s_light.altitude, 0.0f) / 1000.0f, s_light.haze},
			{s_light.skyGain[0], s_light.skyGain[1], s_light.skyGain[2], s_farPlane / 1000.0f}};
		bool stale = std::abs(atmos[0][1] - s_tablesFor[0][1]) > 2e-4f || std::abs(atmos[0][2] - s_tablesFor[0][2]) > 0.005f
			|| atmos[0][3] != s_tablesFor[0][3] || atmos[1][3] != s_tablesFor[1][3];
		for (int c = 0; c < 3; ++c)
			stale = stale || std::abs(atmos[1][c] - s_tablesFor[1][c]) > 0.003f * atmos[1][c];
		if (stale) {
			std::copy(&atmos[0][0], &atmos[0][0] + 8, &s_tablesFor[0][0]);
			for (const auto& [view, program] : {std::pair{kSkyViewView, s_skyViewProgram}, {kAerialView, s_aerialProgram}}) {
				bgfx::setViewTransform(view, nullptr, nullptr);
				bgfx::setUniform(s_atmosUniform, atmos, 2);
				bgfx::setTexture(0, s_tableSamplers[0], s_transmittance);
				bgfx::setTexture(1, s_tableSamplers[1], s_multiScatter);
				bgfx::setVertexBuffer(0, s_fullscreen.vb);
				bgfx::setIndexBuffer(s_fullscreen.ib);
				bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A);
				bgfx::submit(view, program);
			}
		}
	}

	// Clouds: the weather map drifting on the wind (the Cape's summer south-easter, ~10 m/s towards the
	// north-west), placed relative to the origin. ponytail: one wind on every map, on the real clock.
	// Generated (no cache) they turn up a moment after the title: they and their shadows fade in over 1.5 s.
	if (!bgfx::isValid(s_weather) && s_cloudMaps.valid() && s_cloudMaps.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
		uploadClouds(cloudWeather(), cloudNoise());
		s_cloudsUp = s_time;
	}
	const int cloudMode = bgfx::isValid(s_weather) ? s_cloudMode : 0;
	{
		constexpr double kWind[2] = {7.0, 7.0}; // m/s, +x west, +z north
		for (int k = 0; k < 2; ++k)
			s_clouds[0][k] = float(std::fmod(double(s_origin[2 * k]) - kWind[k] * double(s_time), double(kCloudWeatherSpan)));
		s_clouds[0][2] = s_light.clouds;
		s_clouds[0][3] = float(cloudMode);
		const float clouds[2][4] = {{s_light.cloudBase, s_light.cloudBase + 1200.0f, 1.0f / kCloudWeatherSpan, s_time},
			{s_light.sunTop[0], s_light.sunTop[1], s_light.sunTop[2], float(s_cloudFrame++ % 1024)}};
		std::copy(&clouds[0][0], &clouds[0][0] + 8, &s_clouds[1][0]);
		const float fade = std::clamp((s_time - s_cloudsUp) / 1.5f, 0.0f, 1.0f);
		s_clouds[3][0] = fade * fade * (3.0f - 2.0f * fade);
	}
	const int cloudTarget = s_cloudFrame & 1;
	if (cloudMode > 0) {
		// The flat layer at a quarter of the screen's size, the volumetric clouds marched at half it into
		// this frame's target, the other one last frame's.
		const int scale = cloudMode == 2 ? 2 : 4;
		const uint16_t w = uint16_t((width + scale - 1) / scale), h = uint16_t((height + scale - 1) / scale);
		if (w != s_cloudSize[0] || h != s_cloudSize[1]) {
			for (int i = 0; i < 2; ++i) {
				if (bgfx::isValid(s_cloudFb[i]))
					bgfx::destroy(s_cloudFb[i]);
				s_cloudTex[i] = bgfx::createTexture2D(w, h, false, 1, bgfx::TextureFormat::RGBA16F, BGFX_TEXTURE_RT | BGFX_SAMPLER_UVW_CLAMP);
				s_cloudFb[i] = bgfx::createFrameBuffer(1, &s_cloudTex[i], true);
			}
			s_cloudSize[0] = w;
			s_cloudSize[1] = h;
			s_cloudPrev[0][0] = s_cloudPrev[0][1] = s_cloudPrev[0][2] = 0.0f;
		}
		const bool fresh = cloudMode < 2 || s_cloudPrev[0][0] == 0.0f && s_cloudPrev[0][1] == 0.0f && s_cloudPrev[0][2] == 0.0f;
		const float ray[7][4] = {{forward.x, forward.y, forward.z, bgfx::getCaps()->originBottomLeft ? -1.0f : 1.0f},
			{right.x * tanX, right.y * tanX, right.z * tanX, 0.0f}, {upV.x * tanY, upV.y * tanY, upV.z * tanY, 0.0f},
			{s_cloudPrev[0][0], s_cloudPrev[0][1], s_cloudPrev[0][2], 0.0f}, {s_cloudPrev[1][0], s_cloudPrev[1][1], s_cloudPrev[1][2], 0.0f},
			{s_cloudPrev[2][0], s_cloudPrev[2][1], s_cloudPrev[2][2], fresh ? 1.0f : 0.2f}, {eyeV.x, eyeV.y, eyeV.z, 0.0f}};
		const float prev[3][4] = {{forward.x, forward.y, forward.z, 0.0f}, {right.x / tanX, right.y / tanX, right.z / tanX, 0.0f},
			{upV.x / tanY, upV.y / tanY, upV.z / tanY, 0.0f}};
		std::copy(&prev[0][0], &prev[0][0] + 12, &s_cloudPrev[0][0]);
		bgfx::setViewFrameBuffer(kCloudView, s_cloudFb[cloudTarget]);
		bgfx::setViewRect(kCloudView, 0, 0, w, h);
		bgfx::setViewTransform(kCloudView, nullptr, nullptr);
		bindLighting();
		bgfx::setUniform(s_cloudRayUniform, ray, 7);
		bgfx::setTexture(0, s_tableSamplers[0], bgfx::isValid(s_transmittance) ? s_transmittance : s_blank); // the splash's frames
		bgfx::setTexture(2, s_cloudSamplers[1], s_cloudNoise);
		bgfx::setTexture(3, s_cloudSamplers[3], s_cloudTex[cloudTarget ^ 1]);
		bgfx::setVertexBuffer(0, s_fullscreen.vb);
		bgfx::setIndexBuffer(s_fullscreen.ib);
		bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A);
		bgfx::submit(kCloudView, s_cloudProgram);
	} else
		s_cloudPrev[0][0] = s_cloudPrev[0][1] = s_cloudPrev[0][2] = 0.0f;

	// Sky first: a dome centred on the eye, behind everything (no depth write).
	float dome[16];
	bx::mtxTranslate(dome, eyeV.x, eyeV.y, eyeV.z);
	bgfx::setTransform(dome);
	bgfx::setVertexBuffer(0, s_skyDome.vb);
	bgfx::setIndexBuffer(s_skyDome.ib);
	bindLighting();
	bgfx::setTexture(3, s_cloudSamplers[2], cloudMode > 0 ? s_cloudTex[cloudTarget] : s_weather);
	bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_MSAA);
	bgfx::submit(0, s_skyProgram);
	bgfx::dbgTextClear();
}

bool renderProbeFace(int k, const float centre[3])
{
	s_drawView = 0;
	if (k >= s_probeRate)
		return false;
	if (k == 0) {
		// A jump (respawn, teleport, a new map): sky only again until all six faces are of the new place.
		if (std::hypot(centre[0] - s_probeCentre[0], centre[1] - s_probeCentre[1], centre[2] - s_probeCentre[2]) > 20.0f)
			s_probeDrawn = 0;
		std::copy(centre, centre + 3, s_probeCentre);
	}
	// Faces in the cube's order (+x, -x, +y, -y, +z, -z), looked up z-mirrored (shadeGlossy), so each is seen by a
	// right-handed camera (Metal's and D3D's top-left origin): +z's face looks down -z, -z's up +z.
	static constexpr float kForward[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, -1}, {0, 0, 1}};
	static constexpr float kUp[6][3] = {{0, 1, 0}, {0, 1, 0}, {0, 0, 1}, {0, 0, -1}, {0, 1, 0}, {0, 1, 0}};
	const int face = s_probeNext;
	s_probeNext = (s_probeNext + 1) % 6;
	s_probeDrawn = std::min(s_probeDrawn + 1, 6);
	const bgfx::ViewId view = bgfx::ViewId(kProbeView + k);
	const bx::Vec3 eye = {centre[0] - s_origin[0], centre[1], centre[2] - s_origin[2]};
	const bx::Vec3 fwd = {kForward[face][0], kForward[face][1], kForward[face][2]}, up = {kUp[face][0], kUp[face][1], kUp[face][2]};
	const bool ndc = bgfx::getCaps()->homogeneousDepth;
	float mtxView[16], proj[16], cull[16], mapView[16];
	bx::mtxLookAt(mtxView, eye, bx::add(eye, fwd), up, bx::Handedness::Right);
	bx::mtxProj(proj, 90.0f, 1.0f, s_farPlane, 0.1f, ndc, bx::Handedness::Right); // reversed, as the scene's
	bgfx::setViewFrameBuffer(view, s_probeFb[face]);
	bgfx::setViewTransform(view, mtxView, proj);
	bgfx::touch(view);
	const bx::Vec3 mapEye = {centre[0], centre[1], centre[2]};
	bx::mtxLookAt(mapView, mapEye, bx::add(mapEye, fwd), up, bx::Handedness::Right);
	bx::mtxProj(cull, 90.0f, 1.0f, 0.1f, s_farPlane, ndc, bx::Handedness::Right);
	bx::mtxMul(s_probeViewProj, mapView, cull);
	s_drawView = view;
	return true;
}

void renderEndFrame()
{
	// Ambient occlusion from this frame's depth: at half size in metres (fs_aodepth), the AO (fs_ao), filtered into
	// the target the last frame didn't write (fs_aofilter), for the lit shaders to read the next frame.
	if (aoRuns()) {
		const bgfx::Caps* caps = bgfx::getCaps();
		const int target = s_aoLast == 2 ? 3 : 2;
		const float pass[4][4] = {
			{caps->originBottomLeft ? 1.0f : -1.0f, caps->homogeneousDepth ? 2.0f : 1.0f, caps->homogeneousDepth ? -1.0f : 0.0f, float(s_aoFrame++ % 64)},
			{kAoRadius, 0.5f * float(s_swapChain.height) * s_aoProj[5], s_aoLast < 0 ? 0.0f : 0.9f, 0.0f},
			{1.0f / float(s_swapChain.width), 1.0f / float(s_swapChain.height), 0.0f, 0.0f},
			{s_aoProj[8], s_aoProj[9], 1.0f / s_aoProj[0], 1.0f / s_aoProj[5]}};
		const auto submit = [&](bgfx::ViewId view, bgfx::ProgramHandle program, const float* mtx, bgfx::TextureHandle depth) {
			bgfx::setViewTransform(view, nullptr, nullptr);
			bgfx::setUniform(s_aoPassUniform, pass, 4);
			bgfx::setUniform(s_aoMtxUniform, mtx);
			bgfx::setTexture(1, s_depthSampler, depth);
			bgfx::setVertexBuffer(0, s_fullscreen.vb);
			bgfx::setIndexBuffer(s_fullscreen.ib);
			bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A);
			bgfx::submit(view, program);
		};
		bgfx::setViewFrameBuffer(kAoFilterView, s_aoFb[target]);
		submit(kAoDepthView, s_aoDepthProgram, s_aoInvProj, s_hdrDepth);
		submit(kAoView, s_aoProgram, s_aoInvProj, s_aoTex[0]);
		bgfx::setUniform(s_aoPrevUniform, s_aoPrev);
		bgfx::setTexture(0, s_aoRawSampler, s_aoTex[1]);
		bgfx::setTexture(13, s_aoSampler, s_aoTex[s_aoLast < 0 ? 1 : s_aoLast]); // unread without a history
		bindAoMotion();
		submit(kAoFilterView, s_aoFilterProgram, s_aoInvViewProj, s_hdrDepth);
		s_aoLast = target;
	}
	// TAA's resolve (fs_taa) into this frame's history target; the bloom and the tonemap read it from there.
	bgfx::TextureHandle scene = s_hdrColor;
	if (s_msaa == kTaa) {
		const int target = s_taaFrame & 1;
		const bgfx::Caps* caps = bgfx::getCaps();
		float taa[3][4] = {{s_taaFresh ? 0.0f : 0.9f, caps->originBottomLeft ? 1.0f : -1.0f,
			caps->homogeneousDepth ? 2.0f : 1.0f, caps->homogeneousDepth ? -1.0f : 0.0f}, {s_light.exposure, 0.0f, 0.0f, 0.0f}, {}};
		// The truck moves with a chase camera: its pixels' history is where it was, not where the road was.
		float then[kMotionObjects][16];
		taa[1][1] = float(motionMatrices(s_taaMtx + 2, taa[2], false, then));
		bgfx::setUniform(s_taaThenUniform, then, kMotionObjects);
		s_taaFresh = false;
		bgfx::setViewFrameBuffer(kTaaView, s_taaFb[target]);
		bgfx::setViewRect(kTaaView, 0, 0, uint16_t(s_swapChain.width), uint16_t(s_swapChain.height));
		bgfx::setViewTransform(kTaaView, nullptr, nullptr);
		bgfx::setUniform(s_taaUniform, taa, 3);
		bgfx::setUniform(s_taaMtxUniform, s_taaMtx, 2 + 2 * 5);
		bgfx::setTexture(0, s_hdrSampler, s_hdrColor);
		bgfx::setTexture(1, s_depthSampler, s_hdrDepth);
		bgfx::setTexture(2, s_historySampler, s_taaTex[target ^ 1]);
		bgfx::setVertexBuffer(0, s_fullscreen.vb);
		bgfx::setIndexBuffer(s_fullscreen.ib);
		bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A);
		bgfx::submit(kTaaView, s_taaProgram);
		scene = s_taaTex[target];
	}
	// Depth of field, then motion blur, each into the full-size target the last didn't write (the first s_postTex).
	const auto pass = [](bgfx::ViewId view, bgfx::ProgramHandle program) {
		bgfx::setViewTransform(view, nullptr, nullptr);
		bgfx::setVertexBuffer(0, s_fullscreen.vb);
		bgfx::setIndexBuffer(s_fullscreen.ib);
		bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A);
		bgfx::submit(view, program);
	};
	constexpr uint32_t kBilinear = BGFX_SAMPLER_UVW_CLAMP; // the scene's own sampler is point without TAA
	const float height = float(s_swapChain.height);
	const bool dof = s_dof && s_dofBlur * 0.5f * height > 0.25f;
	if (postRuns() && (dof || s_motionBlur)) {
		const int count = motionMatrices(s_motionMtx + 2, s_motion[4], true);
		s_motion[0][2] = float(count);
		bgfx::setUniform(s_motionMtxUniform, s_motionMtx, 2 + 2 * kMotionObjects);
		bgfx::setUniform(s_motionUniform, s_motion, 5);
		bgfx::setTexture(1, s_depthSampler, s_hdrDepth);
		pass(kVelocityView, s_velocityProgram);
		bool first = true;
		const auto output = [&](bgfx::ViewId view) {
			bgfx::setViewFrameBuffer(view, first ? s_postFb : s_sceneFb);
			const bgfx::TextureHandle out = first ? s_postTex : s_hdrColor;
			first = false;
			return out;
		};
		if (dof) {
			const float circle = 0.5f * height * s_dofBlur;
			// The gather reaches the largest circle there can be: three times the far one (a near one can be larger), within kMaxDof.
			const float reach = std::min(0.5f * height * kMaxDof, std::max(3.0f * circle, 2.0f));
			for (int mode = 0; mode < 3; ++mode) {
				const float params[2][4] = {{float(mode), s_focus, circle, reach}, {1.0f / float(s_swapChain.width), 1.0f / height, 0.0f, 0.0f}};
				bgfx::setUniform(s_dofUniform, params, 2);
				bgfx::setTexture(0, s_hdrSampler, mode == 1 ? s_dofTex[0] : scene, mode == 1 ? UINT32_MAX : kBilinear);
				bgfx::setTexture(1, s_dofSampler, mode == 2 ? s_dofTex[1] : s_velocityTex); // never the target
				bgfx::setTexture(2, s_velocitySampler, s_velocityTex);
				const bgfx::ViewId view = mode == 0 ? kDofDownView : mode == 1 ? kDofBlurView : kDofView;
				const bgfx::TextureHandle out = mode == 2 ? output(view) : scene;
				pass(view, s_dofProgram);
				scene = out;
			}
		}
		if (s_motionBlur) {
			const float tile[2] = {1.0f / float(s_tileSize[0]), 1.0f / float(s_tileSize[1])};
			const float modes[3][4] = {{0.0f, 0.0f, 1.0f / float(s_swapChain.width), 1.0f / height}, {1.0f, 0.0f, 0.0f, 0.0f},
				{2.0f, float(s_motionFrame++ % 64), tile[0], tile[1]}};
			for (int mode = 0; mode < 3; ++mode) {
				bgfx::setUniform(s_motionBlurUniform, modes[mode]);
				bgfx::setTexture(0, s_hdrSampler, mode == 0 ? s_velocityTex : mode == 1 ? s_tileTex[0] : scene, mode == 2 ? kBilinear : UINT32_MAX);
				bgfx::setTexture(1, s_velocitySampler, s_velocityTex);
				bgfx::setTexture(2, s_tilesSampler, mode == 2 ? s_tileTex[1] : s_velocityTex);
				const bgfx::ViewId view = mode == 0 ? kTileView : mode == 1 ? kNeighbourView : kMotionView;
				const bgfx::TextureHandle out = mode == 2 ? output(view) : scene;
				pass(view, s_motionProgram);
				scene = out;
			}
		}
	}
	for (MotionObject& o : s_motionObjects) {
		o.last = o.now;
		o.now = false;
		std::copy(o.model, o.model + 16, o.before);
	}
	// The lens flare's meter: the scene over the sun's disc.
	if (s_flareParams[0][3] > 0.0f) {
		bgfx::setUniform(s_flareUniform, s_flareParams, 3);
		bgfx::setTexture(0, s_hdrSampler, scene, kBilinear);
		pass(kFlareView, s_flareProgram);
	}
	// Bloom: down the levels from the scene, then each level's blur added up into the one above.
	for (int i = 0; i < s_bloom; ++i) {
		const bool first = i == 0;
		const float w = first ? float(s_swapChain.width) : float(s_bloomSize[i - 1][0]);
		const float h = first ? float(s_swapChain.height) : float(s_bloomSize[i - 1][1]);
		const float bloom[4] = {1.0f / w, 1.0f / h, 1.0f, first ? s_light.exposure : 0.0f};
		bgfx::setViewTransform(bgfx::ViewId(kBloomView + i), nullptr, nullptr);
		bgfx::setUniform(s_bloomUniform, bloom);
		bgfx::setTexture(0, s_bloomSampler, first ? scene : s_bloomTex[i - 1]);
		bgfx::setVertexBuffer(0, s_fullscreen.vb);
		bgfx::setIndexBuffer(s_fullscreen.ib);
		bgfx::setState(BGFX_STATE_WRITE_RGB);
		bgfx::submit(bgfx::ViewId(kBloomView + i), s_bloomProgram);
	}
	for (int i = s_bloom - 2; i >= 0; --i) {
		const float bloom[4] = {1.0f / float(s_bloomSize[i + 1][0]), 1.0f / float(s_bloomSize[i + 1][1]), 0.0f, 0.0f};
		bgfx::setViewTransform(bgfx::ViewId(kBloomView + kMaxBloom + i), nullptr, nullptr);
		bgfx::setUniform(s_bloomUniform, bloom);
		bgfx::setTexture(0, s_bloomSampler, s_bloomTex[i + 1]);
		bgfx::setVertexBuffer(0, s_fullscreen.vb);
		bgfx::setIndexBuffer(s_fullscreen.ib);
		bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_BLEND_ADD);
		bgfx::submit(bgfx::ViewId(kBloomView + kMaxBloom + i), s_bloomProgram);
	}
	const float tonemap[4] = {s_light.exposure, s_bloom ? kBloomShare : 0.0f, s_bloom ? 1.0f / float(s_bloom) : 0.0f,
		s_msaa == kTaa ? 0.25f : 0.0f}; // w: TAA's sharpening
	bgfx::setViewRect(kTonemapView, 0, 0, uint16_t(s_swapChain.width), uint16_t(s_swapChain.height));
	bgfx::setViewTransform(kTonemapView, nullptr, nullptr);
	bgfx::setUniform(s_tonemapUniform, tonemap);
	bgfx::setTexture(0, s_hdrSampler, scene);
	bgfx::setTexture(1, s_bloomSampler, s_bloom ? s_bloomTex[0] : scene);
	bgfx::setTexture(2, s_flareSampler, s_flareTex);
	bgfx::setUniform(s_flareUniform, s_flareParams, 3);
	bgfx::setVertexBuffer(0, s_fullscreen.vb);
	bgfx::setIndexBuffer(s_fullscreen.ib);
	bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A);
	bgfx::submit(kTonemapView, s_tonemapProgram);
	bgfx::frame();
}

Mesh meshCreate(const std::vector<Vertex>& verts, const std::vector<uint32_t>& indices)
{
	Mesh mesh;
	mesh.vb = bgfx::createVertexBuffer(bgfx::copy(verts.data(), uint32_t(verts.size() * sizeof(Vertex))), s_layout);
	mesh.ib = bgfx::createIndexBuffer(bgfx::copy(indices.data(), uint32_t(indices.size() * sizeof(uint32_t))),
		BGFX_BUFFER_INDEX32);
	return mesh;
}

Mesh meshBox(float hx, float hy, float hz, uint32_t abgr)
{
	// One quad per face so each face gets a flat normal.
	static const float faces[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
	std::vector<Vertex> verts;
	std::vector<uint32_t> indices;
	for (const auto& n : faces) {
		// Two tangents u, v with u x v = n, so the quad winds counter-clockwise seen from outside.
		const float u[3] = {n[1], n[2], n[0]};
		const float v[3] = {n[1] * u[2] - n[2] * u[1], n[2] * u[0] - n[0] * u[2], n[0] * u[1] - n[1] * u[0]};
		const uint32_t base = uint32_t(verts.size());
		static const float corners[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
		for (const auto& c : corners) {
			verts.push_back({
				hx * (n[0] + c[0] * u[0] + c[1] * v[0]),
				hy * (n[1] + c[0] * u[1] + c[1] * v[1]),
				hz * (n[2] + c[0] * u[2] + c[1] * v[2]),
				n[0], n[1], n[2], abgr});
		}
		indices.insert(indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
	}
	return meshCreate(verts, indices);
}

Mesh meshCylinder(float radius, float halfWidth, uint32_t tread, uint32_t hubA, uint32_t hubB)
{
	const int segments = 24;
	std::vector<Vertex> verts;
	std::vector<uint32_t> indices;
	for (int i = 0; i < segments; ++i) {
		const float a0 = 2.0f * bx::kPi * float(i) / segments;
		const float a1 = 2.0f * bx::kPi * float(i + 1) / segments;
		const float y0 = std::cos(a0) * radius, z0 = std::sin(a0) * radius;
		const float y1 = std::cos(a1) * radius, z1 = std::sin(a1) * radius;

		// Tread quad, smooth normals.
		uint32_t base = uint32_t(verts.size());
		verts.push_back({-halfWidth, y0, z0, 0, y0 / radius, z0 / radius, tread});
		verts.push_back({halfWidth, y0, z0, 0, y0 / radius, z0 / radius, tread});
		verts.push_back({halfWidth, y1, z1, 0, y1 / radius, z1 / radius, tread});
		verts.push_back({-halfWidth, y1, z1, 0, y1 / radius, z1 / radius, tread});
		indices.insert(indices.end(), {base, base + 2, base + 1, base, base + 3, base + 2});

		// Cap slices on both sides.
		const uint32_t hub = (i / 3) % 2 ? hubA : hubB;
		for (float side : {1.0f, -1.0f}) {
			base = uint32_t(verts.size());
			const float x = side * halfWidth;
			verts.push_back({x, 0, 0, side, 0, 0, hub});
			verts.push_back({x, y0, z0, side, 0, 0, hub});
			verts.push_back({x, y1, z1, side, 0, 0, hub});
			if (side > 0)
				indices.insert(indices.end(), {base, base + 1, base + 2});
			else
				indices.insert(indices.end(), {base, base + 2, base + 1});
		}
	}
	return meshCreate(verts, indices);
}

void meshDestroy(const Mesh& mesh)
{
	bgfx::destroy(mesh.vb);
	bgfx::destroy(mesh.ib);
}

int renderShadowCascades()
{
	return s_cascades;
}

int renderShadowMask(const float centre[3], float radius)
{
	const float d = std::sqrt((centre[0] - s_eye[0]) * (centre[0] - s_eye[0]) + (centre[1] - s_eye[1]) * (centre[1] - s_eye[1])
		+ (centre[2] - s_eye[2]) * (centre[2] - s_eye[2]));
	int mask = 0;
	for (int i = 0; i < s_cascades; ++i) {
		// Cascade i serves receivers from where the previous one starts blending into it (90 %) to its end.
		const float start = i == 0 ? 0.0f : 0.9f * kSplits[s_cascades][i - 1], end = kSplits[s_cascades][i];
		if (d + radius > start && d - radius < end)
			mask |= 1 << i;
	}
	return mask;
}

void renderShadowSphere(int cascade, float centre[3], float& radius)
{
	std::copy(std::begin(s_cascadeCentre[cascade]), std::end(s_cascadeCentre[cascade]), centre);
	radius = s_cascadeRadius[cascade];
}

int renderTerrainShadowMask(const float min[3], const float max[3])
{
	const float len = std::sqrt(s_light.sunDir[0] * s_light.sunDir[0] + s_light.sunDir[1] * s_light.sunDir[1]
		+ s_light.sunDir[2] * s_light.sunDir[2]);
	const float sun[3] = {s_light.sunDir[0] / len, s_light.sunDir[1] / len, s_light.sunDir[2] / len};
	int mask = 0;
	for (int i = sun[1] < 0.35f ? 0 : 1; i < s_cascades; ++i) {
		// Spheres along the sweep, a radius apart, against the box.
		const float r = s_cascadeRadius[i];
		for (float t = 0.0f; t <= kCasterReach + r && !(mask >> i & 1); t += r) {
			float d2 = 0.0f;
			for (int k = 0; k < 3; ++k) {
				const float p = s_cascadeCentre[i][k] + sun[k] * std::min(t, kCasterReach);
				const float out = std::max({min[k] - p, 0.0f, p - max[k]});
				d2 += out * out;
			}
			if (d2 < r * r)
				mask |= 1 << i;
		}
	}
	return mask;
}

// A model matrix in map coordinates, moved to the origin's frame.
static void fromOrigin(const float model[16], float out[16])
{
	std::copy(model, model + 16, out);
	out[12] -= s_origin[0];
	out[14] -= s_origin[2];
}

// Casts into the sun's shadow cascades in the mask, then leaves the buffers bound for the main
// draw that follows.
static void castShadow(const Mesh& mesh, const float mapModel[16], int mask)
{
	float model[16];
	fromOrigin(mapModel, model);
	for (int i = 0; i < s_cascades && s_drawView == 0; ++i) { // the probe's faces cast none
		if (!(mask >> i & 1))
			continue;
		bgfx::setTransform(model);
		bgfx::setVertexBuffer(0, mesh.vb);
		bgfx::setIndexBuffer(mesh.ib);
		bgfx::setState(BGFX_STATE_WRITE_Z | BGFX_STATE_DEPTH_TEST_LESS);
		bgfx::submit(bgfx::ViewId(kShadowView + i), s_shadowProgram);
	}
	bgfx::setTransform(model);
	bgfx::setVertexBuffer(0, mesh.vb);
	bgfx::setIndexBuffer(mesh.ib);
}

// The lighting state (layout in lighting.sh), cascade matrices and shadow maps for the lit shaders.
static void bindLighting()
{
	const Lighting& l = s_light;
	const float len = std::sqrt(l.sunDir[0] * l.sunDir[0] + l.sunDir[1] * l.sunDir[1] + l.sunDir[2] * l.sunDir[2]);
	const float light[10][4] = {
		// No shadow maps in the probe's faces: seen from the truck's middle, the ground below is the truck's own shadow,
		// and the rims and sills, which see the sunlit road beside it, went black.
		{l.sunDir[0] / len, l.sunDir[1] / len, l.sunDir[2] / len, s_cascades > 0 && s_drawView == 0 ? 1.0f : 0.0f},
		{l.sunColor[0], l.sunColor[1], l.sunColor[2], 0.0f},
		{l.glow[0], l.glow[1], l.glow[2], l.glowPower},
		{l.ambient[0][0], l.ambient[0][1], l.ambient[0][2], l.ambient[0][3]},
		{l.ambient[1][0], l.ambient[1][1], l.ambient[1][2], l.ambient[1][3]},
		{l.ambient[2][0], l.ambient[2][1], l.ambient[2][2], l.ambient[2][3]},
		{l.night[0], l.night[1], l.night[2], l.stars},
		{l.moonDir[0], l.moonDir[1], l.moonDir[2], l.moonDisc},
		{l.sun[0], l.sun[1], l.sun[2], l.sunDisc},
		{s_farPlane, s_farPlane, s_taaDither, 0.0f}};
	bgfx::setUniform(s_lightUniform, light, 10);
	bgfx::setUniform(s_lightMtxUniform, s_lightMtx, kMaxCascades);
	bgfx::setUniform(s_cascadeUniform, s_cascadeParams, kMaxCascades);
	float spot[8][4];
	std::copy(&s_spot[0][0], &s_spot[0][0] + 32, &spot[0][0]);
	for (int lamp : {0, 1, 6, 7}) {
		spot[lamp][0] -= s_origin[0];
		spot[lamp][2] -= s_origin[2];
	}
	bgfx::setUniform(s_spotUniform, spot, 8);
	bgfx::setUniform(s_originUniform, s_origin);
	// y: 2 where the water shades what's under it from the scene's copies (fs_terrain leaves the seabed untinted)
	const float sea[4] = {s_sea[0], s_sea[1] * (bgfx::isValid(s_sceneCopy[0]) && s_drawView == 0 ? 2.0f : 1.0f), s_sea[2], s_time};
	bgfx::setUniform(s_seaUniform, sea);
	for (int i = 0; i < kMaxCascades; ++i)
		bgfx::setTexture(uint8_t(7 + i), s_shadowSamplers[i], bgfx::getTexture(s_shadowMaps[i]));
	bgfx::setTexture(10, s_tableSamplers[2], s_skyView);
	bgfx::setTexture(11, s_tableSamplers[3], s_aerial);
	bgfx::setUniform(s_cloudsUniform, s_clouds, 4);
	bgfx::setTexture(12, s_cloudSamplers[0], s_weather);
	// The probe's faces take none: the AO is the screen's.
	const float ao[4] = {s_aoLast < 0 || s_drawView != 0 ? 0.0f : 1.0f, bgfx::getCaps()->originBottomLeft ? 1.0f : -1.0f, 0.0f, 0.0f};
	bgfx::setUniform(s_aoUniform, ao);
	bgfx::setUniform(s_aoPrevUniform, s_aoPrev);
	bgfx::setTexture(13, s_aoSampler, s_aoLast < 0 ? s_skyView : s_aoTex[s_aoLast]); // without AO, any texture: unread
}

void meshDraw(const Mesh& mesh, const float model[16], float opacity, float glow, int shadowMask, int building, float fadeEnd, uint32_t indices)
{
	castShadow(mesh, model, shadowMask);
	if (indices != UINT32_MAX)
		bgfx::setIndexBuffer(mesh.ib, 0, indices);
	bindLighting();
	// A chunk with the materials loaded is 3 to fs_lit (textured), else as given: 1 plain, 2 the far boxes.
	// Bound for every fs_lit draw, read only by buildings: Vulkan wants each sampler the shader declares bound.
	// shortcut: without the material files they stay unbound (Vulkan may lose the device), fine while they ship.
	const bool materials = building == 1 && bgfx::isValid(s_buildingDetail);
	if (bgfx::isValid(s_buildingDetail)) {
		bgfx::setTexture(2, s_buildingDetailSampler, s_buildingDetail);
		bgfx::setTexture(3, s_buildingNormalSampler, s_buildingNormal);
	}
	const float uniform[4] = {opacity, glow, materials ? 3.0f : float(building), fadeEnd};
	bgfx::setUniform(s_opacity, uniform);
	const uint64_t state = BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A | kSceneDepthTest | BGFX_STATE_CULL_CW
		| BGFX_STATE_MSAA;
	// Translucent: blend, and don't write depth so what's behind still draws through it.
	bgfx::setState(opacity < 1.0f ? state | BGFX_STATE_BLEND_ALPHA : state | BGFX_STATE_WRITE_Z);
	bgfx::submit(s_drawView, s_program);
}

void renderImguiInit()
{
	ImGuiIO& io = ImGui::GetIO();
	io.BackendRendererName = "offroad_bgfx";
	io.BackendFlags |= ImGuiBackendFlags_RendererHasVtxOffset | ImGuiBackendFlags_RendererHasTextures;
}

static void destroyTexture(ImTextureData* tex)
{
	bgfx::destroy(bgfx::TextureHandle{uint16_t(tex->GetTexID())});
	tex->SetTexID(ImTextureID_Invalid);
	tex->SetStatus(ImTextureStatus_Destroyed);
}

void renderImguiShutdown()
{
	for (ImTextureData* tex : ImGui::GetPlatformIO().Textures)
		if (tex->Status != ImTextureStatus_Destroyed && tex->GetTexID() != ImTextureID_Invalid)
			destroyTexture(tex);
}

static void updateTexture(ImTextureData* tex)
{
	if (tex->Status == ImTextureStatus_WantCreate) {
		// Created empty, then filled: a bgfx texture created with data is immutable, and ImGui bakes
		// new glyphs into this one whenever a new font size shows up.
		const bgfx::TextureHandle handle = bgfx::createTexture2D(uint16_t(tex->Width), uint16_t(tex->Height), false, 1,
			bgfx::TextureFormat::RGBA8, 0);
		bgfx::updateTexture2D(handle, 0, 0, 0, 0, uint16_t(tex->Width), uint16_t(tex->Height),
			bgfx::copy(tex->GetPixels(), uint32_t(tex->GetSizeInBytes())));
		tex->SetTexID(ImTextureID(handle.idx));
		tex->SetStatus(ImTextureStatus_OK);
	} else if (tex->Status == ImTextureStatus_WantUpdates) {
		// ponytail: re-uploads the whole atlas; only happens when new glyphs get baked.
		bgfx::updateTexture2D(bgfx::TextureHandle{uint16_t(tex->GetTexID())}, 0, 0, 0, 0, uint16_t(tex->Width),
			uint16_t(tex->Height), bgfx::copy(tex->GetPixels(), uint32_t(tex->GetSizeInBytes())));
		tex->SetStatus(ImTextureStatus_OK);
	} else if (tex->Status == ImTextureStatus_WantDestroy && tex->UnusedFrames > 0) {
		destroyTexture(tex);
	}
}

// bgfx's getAvail* align the buffer's offset up to the stride first, and with the buffer full to within one stride (a
// user of another stride left it there: 64-byte instances fill it to exactly its 32 MB (renderInit), not a multiple of the UI's 20-byte
// vertices) the room left underflows to ~214 M; every caller then wrote that much (the UI's memcpy crashed). So never
// more than asked: past it, none.
static uint32_t availVerts(uint32_t n, const bgfx::VertexLayout& layout)
{
	const uint32_t avail = bgfx::getAvailTransientVertexBuffer(n, layout);
	if (avail > n) {
		static bool warned;
		if (!std::exchange(warned, true))
			std::fprintf(stderr, "render: the transient vertex buffer is full (bgfx reported room for %u of %u)\n", avail, n);
		return 0;
	}
	return avail;
}

static uint32_t availIndices(uint32_t n, bool index32)
{
	const uint32_t avail = bgfx::getAvailTransientIndexBuffer(n, index32);
	return avail > n ? 0 : avail;
}

static uint32_t availInstances(uint32_t n, uint16_t stride)
{
	const uint32_t avail = bgfx::getAvailInstanceDataBuffer(n, stride);
	return avail > n ? 0 : avail;
}

void renderImgui(ImDrawData* data)
{
	if (data->Textures)
		for (ImTextureData* tex : *data->Textures)
			if (tex->Status != ImTextureStatus_OK)
				updateTexture(tex);

	const float sx = data->FramebufferScale.x, sy = data->FramebufferScale.y;
	const float w = data->DisplaySize.x * sx, h = data->DisplaySize.y * sy;
	if (w <= 0 || h <= 0)
		return;
	float ortho[16];
	const float x0 = data->DisplayPos.x, y0 = data->DisplayPos.y;
	bx::mtxOrtho(ortho, x0, x0 + data->DisplaySize.x, y0 + data->DisplaySize.y, y0, 0.0f, 1000.0f, 0.0f,
		bgfx::getCaps()->homogeneousDepth);
	bgfx::setViewTransform(kImguiView, nullptr, ortho);
	bgfx::setViewRect(kImguiView, 0, 0, uint16_t(w), uint16_t(h));

	for (const ImDrawList* list : data->CmdLists) {
		// What fits in the transient memory left this frame: past that the list's tail is dropped (the commands whose
		// vertices or indices lie beyond), not the whole list; the dashboard comes before the map in the foreground list.
		const uint32_t numVerts = availVerts(uint32_t(list->VtxBuffer.size()), s_imguiLayout);
		const uint32_t numIndices = availIndices(uint32_t(list->IdxBuffer.size()), sizeof(ImDrawIdx) == 4);
		if (numVerts == 0 || numIndices == 0)
			continue;
		static bool warned;
		if ((numVerts < uint32_t(list->VtxBuffer.size()) || numIndices < uint32_t(list->IdxBuffer.size())) && !std::exchange(warned, true))
			std::fprintf(stderr, "ui: %d vertices, %d indices, room for %u, %u: the rest dropped this frame\n", list->VtxBuffer.size(),
				list->IdxBuffer.size(), numVerts, numIndices);
		bgfx::TransientVertexBuffer tvb;
		bgfx::TransientIndexBuffer tib;
		bgfx::allocTransientVertexBuffer(&tvb, numVerts, s_imguiLayout);
		bgfx::allocTransientIndexBuffer(&tib, numIndices, sizeof(ImDrawIdx) == 4);
		// What was actually handed over, not what was asked for: the copies and draws never run past it.
		if (tvb.data == nullptr || tib.data == nullptr || tvb.size < numVerts * sizeof(ImDrawVert) || tib.size < numIndices * sizeof(ImDrawIdx))
			continue;
		std::memcpy(tvb.data, list->VtxBuffer.Data, numVerts * sizeof(ImDrawVert));
		std::memcpy(tib.data, list->IdxBuffer.Data, numIndices * sizeof(ImDrawIdx));

		for (int c = 0; c < list->CmdBuffer.size(); ++c) {
			const ImDrawCmd& cmd = list->CmdBuffer[c];
			if (cmd.UserCallback) {
				if (cmd.UserCallback != ImDrawCallback_ResetRenderState)
					cmd.UserCallback(list, &cmd);
				continue;
			}
			const float cx0 = std::max((cmd.ClipRect.x - x0) * sx, 0.0f);
			const float cy0 = std::max((cmd.ClipRect.y - y0) * sy, 0.0f);
			const float cx1 = std::min((cmd.ClipRect.z - x0) * sx, w);
			const float cy1 = std::min((cmd.ClipRect.w - y0) * sy, h);
			if (cx1 <= cx0 || cy1 <= cy0 || cmd.ElemCount == 0)
				continue;
			// The command's vertices run to the next offset's (a list past 65535 vertices is drawn in parts), else the list's end.
			uint32_t vtxEnd = uint32_t(list->VtxBuffer.size());
			for (int n = c + 1; n < list->CmdBuffer.size(); ++n)
				if (list->CmdBuffer[n].VtxOffset != cmd.VtxOffset) {
					vtxEnd = list->CmdBuffer[n].VtxOffset;
					break;
				}
			if (vtxEnd > numVerts || cmd.IdxOffset + cmd.ElemCount > numIndices)
				break;
			bgfx::setScissor(uint16_t(cx0), uint16_t(cy0), uint16_t(cx1 - cx0), uint16_t(cy1 - cy0));
			bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A | BGFX_STATE_MSAA
				| BGFX_STATE_BLEND_FUNC(BGFX_STATE_BLEND_SRC_ALPHA, BGFX_STATE_BLEND_INV_SRC_ALPHA));
			bgfx::setTexture(0, s_imguiTexture, bgfx::TextureHandle{uint16_t(cmd.GetTexID())});
			bgfx::setVertexBuffer(0, &tvb, cmd.VtxOffset, vtxEnd - cmd.VtxOffset);
			bgfx::setIndexBuffer(&tib, cmd.IdxOffset, cmd.ElemCount);
			bgfx::submit(kImguiView, s_imguiProgram);
		}
	}
}

Mesh meshCreateTextured(const std::vector<TexturedVertex>& verts, const std::vector<uint32_t>& indices)
{
	return {bgfx::createVertexBuffer(bgfx::copy(verts.data(), uint32_t(verts.size() * sizeof(TexturedVertex))), s_texLayout),
		bgfx::createIndexBuffer(bgfx::copy(indices.data(), uint32_t(indices.size() * sizeof(uint32_t))), BGFX_BUFFER_INDEX32)};
}

bgfx::TextureHandle textureCreateRgba8(int width, int height, const void* pixels, bool srgb)
{
	// Full mip chain, so detailed textures don't shimmer at a distance. Box filter, sRGB-aware.
	int levels = 1;
	size_t bytes = size_t(width) * height * 4;
	for (int w = width, h = height; w > 1 || h > 1; ++levels) {
		w = std::max(1, w / 2);
		h = std::max(1, h / 2);
		bytes += size_t(w) * h * 4;
	}
	const bgfx::Memory* mem = bgfx::alloc(uint32_t(bytes));
	std::memcpy(mem->data, pixels, size_t(width) * height * 4);
	uint8_t* src = mem->data;
	for (int w = width, h = height; w > 1 || h > 1;) {
		uint8_t* dst = src + size_t(w) * h * 4;
		bimg::imageRgba8Downsample2x2(dst, uint32_t(w), uint32_t(h), 1, uint32_t(w * 4), uint32_t(std::max(1, w / 2) * 4), src);
		w = std::max(1, w / 2);
		h = std::max(1, h / 2);
		src = dst;
	}
	return bgfx::createTexture2D(uint16_t(width), uint16_t(height), true, 1, bgfx::TextureFormat::RGBA8,
		BGFX_SAMPLER_MIN_ANISOTROPIC | BGFX_SAMPLER_MAG_ANISOTROPIC | (srgb ? BGFX_TEXTURE_SRGB : 0), mem);
}

void meshDrawTextured(const Mesh& mesh, bgfx::TextureHandle texture, bgfx::TextureHandle metalRough,
	const float material[4], const float pbr[4], const float model[16], int shadowMask, float emission)
{
	if (shadowMask) {
		castShadow(mesh, model, shadowMask); // leaves the buffers bound for the draw below
	} else {
		float relative[16];
		fromOrigin(model, relative);
		bgfx::setTransform(relative);
		bgfx::setVertexBuffer(0, mesh.vb);
		bgfx::setIndexBuffer(mesh.ib);
	}
	bindLighting();
	bgfx::setTexture(0, s_albedo, texture);
	bgfx::setTexture(1, s_metalRough, metalRough);
	bgfx::setUniform(s_material, material);
	// z: fs_tex's cut-out fade, none without MSAA (alpha to coverage can't fade one sample)
	const float pbrFade[4] = {pbr[0], pbr[1], s_msaa > 0 && s_msaa != kTaa ? 0.15f : 0.0f, pbr[3]};
	bgfx::setUniform(s_pbr, pbrFade);
	const float lit[4] = {emission, 0.0f, 0.0f, 0.0f};
	bgfx::setUniform(s_emission, lit);
	bgfx::setUniform(s_wetUniform, s_wet, 2);
	bgfx::setTexture(14, s_probeSampler, s_probeTex);
	bindAoMotion(); // the truck: its motion objects are set before it's drawn (main)
	const float probe[4] = {s_probeRate > 0 && s_probeDrawn >= 6 ? 1.0f : 0.0f, std::log2(float(kProbeSize)), 0.0f, 0.0f};
	bgfx::setUniform(s_probeUniform, probe);
	// No culling: the glTF materials are two-sided.
	bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A | BGFX_STATE_WRITE_Z | kSceneDepthTest
		| BGFX_STATE_MSAA | BGFX_STATE_BLEND_ALPHA_TO_COVERAGE);
	bgfx::submit(s_drawView, s_texProgram);
}

void meshDrawGlass(const Mesh& mesh, float through, const float model[16])
{
	float relative[16];
	fromOrigin(model, relative);
	bgfx::setTransform(relative);
	bgfx::setVertexBuffer(0, mesh.vb);
	bgfx::setIndexBuffer(mesh.ib);
	bindLighting();
	const float material[4] = {through, 0.0f, 0.0f, 0.0f};
	bgfx::setUniform(s_material, material);
	bgfx::setTexture(14, s_probeSampler, s_probeTex);
	const float probe[4] = {s_probeRate > 0 && s_probeDrawn >= 6 ? 1.0f : 0.0f, std::log2(float(kProbeSize)), 0.0f, 0.0f};
	bgfx::setUniform(s_probeUniform, probe);
	// Over the dust (submitted after it in the sequential view), depth-tested, not written: what's behind still shows.
	bgfx::setState(BGFX_STATE_WRITE_RGB | kSceneDepthTest | BGFX_STATE_BLEND_FUNC(BGFX_STATE_BLEND_ONE, BGFX_STATE_BLEND_INV_SRC_ALPHA)
		| BGFX_STATE_MSAA);
	bgfx::submit(kWaterView, s_glassProgram);
}

void renderSetCabin(const float body[16], const float min[3], const float max[3])
{
	std::fill(s_cabin, s_cabin + 16, 0.0f);
	if (!body)
		return; // half extents 0: nothing is inside
	// The box's centre in the body's frame, and world (relative to the origin, as fs_dust's positions are) into it:
	// the body's axes as rows (it's rigid), each with its dot of the centre's world position taken off.
	const float c[3] = {0.5f * (min[0] + max[0]), 0.5f * (min[1] + max[1]), 0.5f * (min[2] + max[2])};
	float centre[3];
	for (int k = 0; k < 3; ++k)
		centre[k] = body[k] * c[0] + body[4 + k] * c[1] + body[8 + k] * c[2] + body[12 + k] - (k == 1 ? 0.0f : s_origin[k]);
	for (int r = 0; r < 3; ++r) {
		const float* axis = body + 4 * r;
		const float len = std::max(std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]), 1e-6f);
		for (int k = 0; k < 3; ++k)
			s_cabin[4 * r + k] = axis[k] / len;
		s_cabin[4 * r + 3] = -(s_cabin[4 * r] * centre[0] + s_cabin[4 * r + 1] * centre[1] + s_cabin[4 * r + 2] * centre[2]);
		s_cabin[12 + r] = 0.5f * (max[r] - min[r]);
	}
}

Mesh meshCreateSkinned(const std::vector<SkinnedVertex>& verts, const std::vector<uint32_t>& indices)
{
	return {bgfx::createVertexBuffer(bgfx::copy(verts.data(), uint32_t(verts.size() * sizeof(SkinnedVertex))), s_skinLayout),
		bgfx::createIndexBuffer(bgfx::copy(indices.data(), uint32_t(indices.size() * sizeof(uint32_t))), BGFX_BUFFER_INDEX32)};
}

void meshDrawSkinned(const Mesh& mesh, bgfx::TextureHandle texture, bgfx::TextureHandle metalRough, const float material[4],
	const float pbr[4], const float mapModel[16], const float* bones, int boneCount, int shadowMask)
{
	const uint16_t rows = uint16_t(3 * std::min(boneCount, kMaxBones));
	float model[16];
	fromOrigin(mapModel, model);
	for (int i = 0; i < s_cascades && s_drawView == 0; ++i) { // castShadow, posed
		if (!(shadowMask >> i & 1))
			continue;
		bgfx::setTransform(model);
		bgfx::setUniform(s_bonesUniform, bones, rows);
		bgfx::setVertexBuffer(0, mesh.vb);
		bgfx::setIndexBuffer(mesh.ib);
		bgfx::setState(BGFX_STATE_WRITE_Z | BGFX_STATE_DEPTH_TEST_LESS);
		bgfx::submit(bgfx::ViewId(kShadowView + i), s_shadowSkinProgram);
	}
	bgfx::setTransform(model);
	bgfx::setVertexBuffer(0, mesh.vb);
	bgfx::setIndexBuffer(mesh.ib);
	bgfx::setUniform(s_bonesUniform, bones, rows);
	bindLighting();
	bgfx::setTexture(0, s_albedo, texture);
	bgfx::setTexture(1, s_metalRough, metalRough);
	bgfx::setUniform(s_material, material);
	const float pbrFade[4] = {pbr[0], pbr[1], s_msaa > 0 && s_msaa != kTaa ? 0.15f : 0.0f, pbr[3]};
	bgfx::setUniform(s_pbr, pbrFade);
	const float dry[2][4] = {};
	bgfx::setUniform(s_wetUniform, dry, 2);
	bgfx::setUniform(s_emission, dry[0]); // fs_tex's, unlit (uniforms stay as last set)
	bgfx::setTexture(14, s_probeSampler, s_probeTex);
	bindAoMotion();
	const float probe[4] = {0.0f, std::log2(float(kProbeSize)), 0.0f, 0.0f}; // the sky's reflection only: fur isn't glossy
	bgfx::setUniform(s_probeUniform, probe);
	bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A | BGFX_STATE_WRITE_Z | kSceneDepthTest | BGFX_STATE_CULL_CW
		| BGFX_STATE_MSAA | BGFX_STATE_BLEND_ALPHA_TO_COVERAGE);
	bgfx::submit(s_drawView, s_skinProgram);
}

void meshDrawInstanced(const Mesh& mesh, bgfx::TextureHandle texture, const float material[4], const Instance* instances,
	int count, int shadowMask, bool sway)
{
	count = std::min(count, int(availInstances(uint32_t(count), sizeof(Instance))));
	if (count <= 0)
		return;
	bgfx::InstanceDataBuffer idb;
	bgfx::allocInstanceDataBuffer(&idb, uint32_t(count), sizeof(Instance));
	Instance* out = reinterpret_cast<Instance*>(idb.data);
	for (int i = 0; i < count; ++i) {
		out[i] = instances[i];
		out[i].col3[0] -= s_origin[0];
		out[i].col3[2] -= s_origin[2];
	}
	for (int i = 0; i < s_cascades && s_drawView == 0; ++i) {
		if (!(shadowMask >> i & 1))
			continue;
		bgfx::setVertexBuffer(0, mesh.vb);
		bgfx::setIndexBuffer(mesh.ib);
		bgfx::setInstanceDataBuffer(&idb);
		bgfx::setState(BGFX_STATE_WRITE_Z | BGFX_STATE_DEPTH_TEST_LESS);
		bgfx::submit(bgfx::ViewId(kShadowView + i), s_shadowInstProgram);
	}
	bgfx::setVertexBuffer(0, mesh.vb);
	bgfx::setIndexBuffer(mesh.ib);
	bgfx::setInstanceDataBuffer(&idb);
	bindLighting();
	bgfx::setTexture(0, s_albedo, texture);
	bgfx::setUniform(s_material, material);
	const float wind[4] = {s_time, sway ? 0.04f : 0.0f, 0.0f, 0.0f};
	bgfx::setUniform(s_windUniform, wind);
	// No culling: leaf cards are two-sided. Alpha to coverage softens the cut-out edges with MSAA.
	bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A | BGFX_STATE_WRITE_Z | kSceneDepthTest
		| BGFX_STATE_MSAA | BGFX_STATE_BLEND_ALPHA_TO_COVERAGE);
	bgfx::submit(s_drawView, s_foliageProgram);
}

void meshDrawImpostors(bgfx::TextureHandle atlas, const float tint[3], const Instance* instances, int count, const float eye[3])
{
	count = std::min(count, int(availInstances(uint32_t(count), sizeof(Instance))));
	if (count <= 0)
		return;
	bgfx::InstanceDataBuffer idb;
	bgfx::allocInstanceDataBuffer(&idb, uint32_t(count), sizeof(Instance));
	Instance* out = reinterpret_cast<Instance*>(idb.data);
	for (int i = 0; i < count; ++i) {
		out[i] = instances[i];
		out[i].col0[0] -= s_origin[0];
		out[i].col0[2] -= s_origin[2];
	}
	bgfx::setVertexBuffer(0, s_card.vb);
	bgfx::setIndexBuffer(s_card.ib);
	bgfx::setInstanceDataBuffer(&idb);
	bindLighting();
	bgfx::setTexture(0, s_albedo, atlas);
	const float uniform[4] = {eye[0] - s_origin[0], eye[2] - s_origin[2], 0.125f, 0.0f};
	bgfx::setUniform(s_impostorUniform, uniform);
	const float material[4] = {tint[0], tint[1], tint[2], 0.0f};
	bgfx::setUniform(s_material, material);
	bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A | BGFX_STATE_WRITE_Z | kSceneDepthTest
		| BGFX_STATE_MSAA);
	bgfx::submit(s_drawView, s_impostorProgram);
}

void renderSetWet(const float up[3], const float line[3], float amount)
{
	std::fill(std::begin(s_wet), std::end(s_wet), 0.0f);
	if (!up)
		return;
	std::copy(up, up + 3, s_wet);
	s_wet[3] = up[0] * (line[0] - s_origin[0]) + up[1] * line[1] + up[2] * (line[2] - s_origin[2]);
	s_wet[4] = amount;
}

void renderBillboards(const Billboard* billboards, int count, BillboardShape shape)
{
	struct BillboardVertex
	{
		float x, y, z, u, v;
		uint32_t abgr;
	};
	count = int(std::min(availVerts(uint32_t(count) * 4, s_billboardLayout) / 4, availIndices(uint32_t(count) * 6, true) / 6));
	if (count == 0)
		return;
	bgfx::TransientVertexBuffer tvb;
	bgfx::TransientIndexBuffer tib;
	bgfx::allocTransientVertexBuffer(&tvb, uint32_t(count) * 4, s_billboardLayout);
	bgfx::allocTransientIndexBuffer(&tib, uint32_t(count) * 6, true);
	// The camera's right and up axes are the first two rows of the view matrix.
	float right[3] = {s_view[0], s_view[4], s_view[8]}, up[3] = {s_view[1], s_view[5], s_view[9]};
	if (shape == kFoam) {
		const float east[3] = {1, 0, 0}, south[3] = {0, 0, 1};
		std::copy(east, east + 3, right);
		std::copy(south, south + 3, up);
	}
	auto* verts = reinterpret_cast<BillboardVertex*>(tvb.data);
	auto* indices = reinterpret_cast<uint32_t*>(tib.data);
	for (int i = 0; i < count; ++i) {
		const Billboard& b = billboards[i];
		const float h = 0.5f * b.size;
		static constexpr float kCorners[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
		for (int c = 0; c < 4; ++c) {
			const float sx = kCorners[c][0] * h, sy = kCorners[c][1] * h;
			verts[i * 4 + c] = {b.x - s_origin[0] + right[0] * sx + up[0] * sy, b.y + right[1] * sx + up[1] * sy,
				b.z - s_origin[2] + right[2] * sx + up[2] * sy, 0.5f + 0.5f * kCorners[c][0], 0.5f + 0.5f * kCorners[c][1], b.abgr};
		}
		const uint32_t base = uint32_t(i) * 4;
		const uint32_t quad[6] = {base, base + 1, base + 2, base, base + 2, base + 3};
		std::copy(std::begin(quad), std::end(quad), indices + i * 6);
	}
	bgfx::setVertexBuffer(0, &tvb);
	bgfx::setIndexBuffer(&tib);
	// Blended over the scene, depth-tested but not written, so puffs overlap softly.
	bindLighting();
	const float look[4] = {float(shape), 0.0f, 0.0f, 0.0f}; // fs_dust's
	bgfx::setUniform(s_material, look);
	bgfx::setUniform(s_cabinUniform, s_cabin, 4);
	bgfx::setState(BGFX_STATE_WRITE_RGB | kSceneDepthTest | BGFX_STATE_BLEND_ALPHA | BGFX_STATE_MSAA);
	bgfx::submit(kWaterView, s_billboardProgram); // after the water
}

void renderLines(const float* xyz, int points, uint32_t abgr)
{
	struct LineVertex
	{
		float x, y, z, u, v;
		uint32_t abgr;
	};
	points = int(availVerts(uint32_t(points), s_billboardLayout)) & ~1;
	if (points == 0)
		return;
	bgfx::TransientVertexBuffer tvb;
	bgfx::allocTransientVertexBuffer(&tvb, uint32_t(points), s_billboardLayout);
	auto* verts = reinterpret_cast<LineVertex*>(tvb.data);
	for (int i = 0; i < points; ++i)
		verts[i] = {xyz[3 * i] - s_origin[0], xyz[3 * i + 1], xyz[3 * i + 2] - s_origin[2], 0.0f, 0.0f, abgr};
	bgfx::setVertexBuffer(0, &tvb);
	bindLighting();
	const float look[4] = {float(kLines), 0.0f, 0.0f, 0.0f}; // fs_dust's
	bgfx::setUniform(s_material, look);
	// Not depth-tested: a collider inside or behind the mesh it stands for is the point of looking.
	bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_BLEND_ALPHA | BGFX_STATE_PT_LINES);
	bgfx::submit(kWaterView, s_billboardProgram);
}

void renderBarrier(const float* columns, int count, float height, const float centre[3], float radius, float fade, float push)
{
	struct BarrierVertex
	{
		float x, y, z, u, v;
		uint32_t abgr;
	};
	if (count < 2 || availVerts(uint32_t(count) * 2, s_billboardLayout) < uint32_t(count) * 2
		|| availIndices(uint32_t(count - 1) * 6, true) < uint32_t(count - 1) * 6)
		return;
	bgfx::TransientVertexBuffer tvb;
	bgfx::TransientIndexBuffer tib;
	bgfx::allocTransientVertexBuffer(&tvb, uint32_t(count) * 2, s_billboardLayout);
	bgfx::allocTransientIndexBuffer(&tib, uint32_t(count - 1) * 6, true);
	auto* verts = reinterpret_cast<BarrierVertex*>(tvb.data);
	auto* indices = reinterpret_cast<uint32_t*>(tib.data);
	const float sink = 1.5f; // the foot below the ground, over its dips between columns
	for (int i = 0; i < count; ++i) {
		const float* c = columns + i * 4;
		verts[i * 2] = {c[0] - s_origin[0], c[1] - sink, c[2] - s_origin[2], c[3], -sink / height, 0xffffffff};
		verts[i * 2 + 1] = {c[0] - s_origin[0], c[1] + height, c[2] - s_origin[2], c[3], 1.0f, 0xffffffff};
		if (i + 1 < count) {
			const uint32_t b = uint32_t(i) * 2, quad[6] = {b, b + 1, b + 3, b, b + 3, b + 2};
			std::copy(std::begin(quad), std::end(quad), indices + i * 6);
		}
	}
	bgfx::setVertexBuffer(0, &tvb);
	bgfx::setIndexBuffer(&tib);
	// Its own light, set against the exposure so it reads the same on the screen at noon and at night.
	const float barrier[2][4] = {{centre[0] - s_origin[0], centre[1], centre[2] - s_origin[2], radius},
		{s_time, fade, push, 1.0f / std::max(s_light.exposure, 1e-6f)}};
	bgfx::setUniform(s_barrierUniform, barrier, 2);
	bgfx::setState(BGFX_STATE_WRITE_RGB | kSceneDepthTest | BGFX_STATE_BLEND_ALPHA | BGFX_STATE_MSAA);
	bgfx::submit(kWaterView, s_barrierProgram);
}

const bgfx::VertexLayout& terrainVertexLayout()
{
	return s_terrainLayout;
}

void renderViewProj(float out[16])
{
	const float* viewProj = s_drawView != 0 ? s_probeViewProj : s_viewProj;
	std::copy(viewProj, viewProj + 16, out);
}

static bgfx::TextureHandle loadMaterialArray(const char* dir, const char* suffix)
{
	constexpr int kSize = 512;
	const uint16_t layers = uint16_t(std::size(kBuildingMaterials));
	const bgfx::TextureHandle array = bgfx::createTexture2D(kSize, kSize, true, layers, bgfx::TextureFormat::RGBA8,
		BGFX_SAMPLER_MIN_ANISOTROPIC | BGFX_SAMPLER_MAG_ANISOTROPIC);
	static bx::DefaultAllocator allocator;
	for (uint16_t layer = 0; layer < layers; ++layer) {
		const std::string path = std::string(dir) + kBuildingMaterials[layer] + suffix;
		std::vector<uint8_t> bytes;
		if (FILE* f = std::fopen(path.c_str(), "rb")) {
			uint8_t chunk[65536];
			for (size_t n; (n = std::fread(chunk, 1, sizeof(chunk), f)) > 0;)
				bytes.insert(bytes.end(), chunk, chunk + n);
			std::fclose(f);
		}
		bimg::ImageContainer* image = bytes.empty() ? nullptr
			: bimg::imageParse(&allocator, bytes.data(), uint32_t(bytes.size()), bimg::TextureFormat::RGBA8);
		if (!image || image->m_width != kSize || image->m_height != kSize) {
			std::fprintf(stderr, "can't load %s (512 x 512)\n", path.c_str());
			if (image)
				bimg::imageFree(image);
			bgfx::destroy(array);
			return BGFX_INVALID_HANDLE;
		}
		std::vector<uint8_t> level(static_cast<const uint8_t*>(image->m_data), static_cast<const uint8_t*>(image->m_data) + kSize * kSize * 4);
		bimg::imageFree(image);
		for (int mip = 0, size = kSize;; ++mip, size /= 2) {
			bgfx::updateTexture2D(array, layer, uint8_t(mip), 0, 0, uint16_t(size), uint16_t(size), bgfx::copy(level.data(), uint32_t(size * size * 4)));
			if (size == 1)
				break;
			const int half = size / 2;
			for (int y = 0; y < half; ++y)
				for (int x = 0; x < half; ++x)
					for (int c = 0; c < 4; ++c) {
						const int i = ((2 * y) * size + 2 * x) * 4 + c;
						level[size_t((y * half + x) * 4 + c)] = uint8_t((level[size_t(i)] + level[size_t(i + 4)] + level[size_t(i + size * 4)] + level[size_t(i + size * 4 + 4)] + 2) / 4);
					}
		}
	}
	return array;
}

void renderLoadBuildingMaterials(const char* dir)
{
	if (bgfx::getCaps()->limits.maxTextureLayers < std::size(kBuildingMaterials))
		return;
	s_buildingDetail = loadMaterialArray(dir, "_detail.jpg");
	s_buildingNormal = loadMaterialArray(dir, "_normal.jpg");
	if (!bgfx::isValid(s_buildingDetail) || !bgfx::isValid(s_buildingNormal)) {
		for (bgfx::TextureHandle* t : {&s_buildingDetail, &s_buildingNormal})
			if (bgfx::isValid(*t))
				bgfx::destroy(*t), *t = BGFX_INVALID_HANDLE;
		return;
	}
	s_buildingDetailSampler = bgfx::createUniform("s_buildingDetail", bgfx::UniformType::Sampler);
	s_buildingNormalSampler = bgfx::createUniform("s_buildingNormal", bgfx::UniformType::Sampler);
}

bgfx::TextureHandle textureLoadFile(const char* path)
{
	FILE* f = std::fopen(path, "rb");
	if (!f)
		return BGFX_INVALID_HANDLE;
	std::vector<uint8_t> bytes;
	uint8_t chunk[65536];
	for (size_t n; (n = std::fread(chunk, 1, sizeof(chunk), f)) > 0;)
		bytes.insert(bytes.end(), chunk, chunk + n);
	std::fclose(f);
	static bx::DefaultAllocator allocator;
	bimg::ImageContainer* image = bimg::imageParse(&allocator, bytes.data(), uint32_t(bytes.size()), bimg::TextureFormat::RGBA8);
	if (!image)
		return BGFX_INVALID_HANDLE;
	const bgfx::TextureHandle texture = textureCreateRgba8(int(image->m_width), int(image->m_height), image->m_data);
	bimg::imageFree(image);
	return texture;
}

void meshDrawTerrainNode(bgfx::VertexBufferHandle vb, bgfx::IndexBufferHandle ib, const float corner[3],
	const bgfx::TextureHandle textures[kGroundTextures], const float lod[8], int shadowMask)
{
	const float model[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, corner[0], corner[1], corner[2], 1};
	if (shadowMask) {
		// The shadow pass has no morph; the far cascades' bias covers the morph delta.
		castShadow({vb, ib}, model, shadowMask);
	} else {
		float relative[16];
		fromOrigin(model, relative);
		bgfx::setTransform(relative);
		bgfx::setVertexBuffer(0, vb);
		bgfx::setIndexBuffer(ib);
	}
	bindLighting();
	bgfx::setUniform(s_grassUniform, s_grass);
	bgfx::setUniform(s_lodUniform, lod, 2);
	bgfx::setUniform(s_rockUniform, s_rock);
	bgfx::setUniform(s_soilUniform, s_soil);
	bgfx::setTexture(6, s_noiseSampler, s_noise);
	bgfx::setTexture(15, s_rutSampler, s_rutTexture);
	bgfx::setUniform(s_rutUniform, s_rutParams);
	for (int i = 0; i < kGroundTextures; ++i)
		bgfx::setTexture(uint8_t(i), s_groundSamplers[i], textures[i]);
	bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A | BGFX_STATE_WRITE_Z | kSceneDepthTest
		| BGFX_STATE_CULL_CW | BGFX_STATE_MSAA);
	bgfx::submit(s_drawView, s_terrainProgram);
}

void meshCastTerrainNode(bgfx::VertexBufferHandle vb, bgfx::IndexBufferHandle ib, const float corner[3], int shadowMask)
{
	const float model[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, corner[0], corner[1], corner[2], 1};
	castShadow({vb, ib}, model, shadowMask);
	bgfx::discard(); // castShadow leaves the buffers bound for a main draw there isn't
}

const bgfx::VertexLayout& grassInstanceLayout()
{
	return s_grassLayout;
}

void renderSetGrass(float season, float fadeStart, float fadeEnd, float density, const float push[8][4])
{
	const float grass[4] = {season, fadeStart, 1.0f / std::max(fadeEnd - fadeStart, 0.1f), density};
	std::copy(std::begin(grass), std::end(grass), s_grass);
	std::copy(&push[0][0], &push[0][0] + 32, &s_push[0][0]);
	for (auto& sphere : s_push) {
		sphere[0] -= s_origin[0];
		sphere[2] -= s_origin[2];
	}
}

void meshDrawGrass(const Mesh& clump, bgfx::VertexBufferHandle instances, uint32_t count, const float corner[3],
	const float morph[4])
{
	const float model[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, corner[0] - s_origin[0], corner[1], corner[2] - s_origin[2], 1};
	bgfx::setTransform(model);
	bgfx::setVertexBuffer(0, clump.vb);
	bgfx::setIndexBuffer(clump.ib);
	bgfx::setInstanceDataBuffer(instances, 0, count);
	bindLighting();
	bgfx::setUniform(s_grassUniform, s_grass);
	bgfx::setUniform(s_pushUniform, s_push, 8);
	bgfx::setUniform(s_lodUniform, morph); // vs_grass reads u_lod[0] only
	const float wind[4] = {s_time, 0.04f, 0.0f, 0.0f}; // the same field as the foliage
	bgfx::setUniform(s_windUniform, wind);
	// Solid blades, no alpha test, so early depth still culls what's behind them; two-sided.
	bgfx::setState(BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_A | BGFX_STATE_WRITE_Z | kSceneDepthTest
		| BGFX_STATE_MSAA);
	bgfx::submit(s_drawView, s_grassProgram);
}

void renderSetSea(bool sea, float level, float halfSize)
{
	s_sea[0] = level;
	s_sea[1] = sea ? 1.0f : 0.0f;
	s_sea[2] = halfSize;
}

void renderSetRock(const float rock[4], const float soil[3])
{
	std::copy(soil, soil + 3, s_soil);
	std::copy(rock, rock + 4, s_rock);
}

// The water's draw, the sea's (surf: its swell breaking on the shore) or a lake's, after the model, vertices and
// indices are set. Without MSAA (TAA, Off): opaque, over copies of the scene so far (colour and depth, blitted once a
// frame at the start of its view, ~0.3 ms), from which it finds the water's depth per pixel and what's seen through
// it. Under MSAA (no readable depth): over the bed by alpha to coverage, depth-tested, not written (real blending
// of a screenful into the multisampled float target cost 50-70 ms a frame on the Vega 20 at 4x).
static void drawWater(bool surf)
{
	bindLighting();
	const bool copies = bgfx::isValid(s_sceneCopy[0]);
	if (copies) {
		if (!s_sceneCopied)
			for (int i = 0; i < 2; ++i) {
				bgfx::TextureRegion dst, src;
				dst.init(s_sceneCopy[i]);
				src.init(i == 0 ? s_hdrColor : s_hdrDepth);
				bgfx::blit(kWaterView, dst, src);
			}
		s_sceneCopied = true;
		bgfx::setTexture(0, s_hdrSampler, s_sceneCopy[0]);
		bgfx::setTexture(1, s_depthSampler, s_sceneCopy[1]);
	} else {
		bgfx::setTexture(0, s_hdrSampler, s_blank); // unread under MSAA (u_water.x), but Vulkan wants them bound
		bgfx::setTexture(1, s_depthSampler, s_blank);
	}
	const bgfx::Caps* caps = bgfx::getCaps();
	const float water[4] = {copies ? 1.0f : 0.0f, caps->originBottomLeft ? 1.0f : -1.0f, caps->homogeneousDepth ? 1.0f : 0.0f, surf ? 1.0f : 0.0f};
	bgfx::setUniform(s_waterUniform, water);
	bgfx::setState(copies ? BGFX_STATE_WRITE_RGB | BGFX_STATE_WRITE_Z | kSceneDepthTest
		: BGFX_STATE_WRITE_RGB | kSceneDepthTest | BGFX_STATE_MSAA | BGFX_STATE_BLEND_ALPHA_TO_COVERAGE);
	bgfx::submit(kWaterView, s_waterProgram);
}

void renderSea()
{
	if (s_sea[1] == 0.0f)
		return;
	float model[16];
	bx::mtxTranslate(model, s_eye[0] - s_origin[0], s_sea[0], s_eye[2] - s_origin[2]);
	bgfx::setTransform(model);
	bgfx::setVertexBuffer(0, s_waterGrid.vb);
	bgfx::setIndexBuffer(s_waterGrid.ib);
	drawWater(true);
}

void renderWater(const Mesh& mesh, const float corner[3])
{
	float model[16];
	bx::mtxTranslate(model, corner[0] - s_origin[0], corner[1], corner[2] - s_origin[2]);
	bgfx::setTransform(model);
	bgfx::setVertexBuffer(0, mesh.vb);
	bgfx::setIndexBuffer(mesh.ib);
	drawWater(false);
}
