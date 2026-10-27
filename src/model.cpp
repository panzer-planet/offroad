#include "model.h"

#define CGLTF_IMPLEMENTATION
#include <cgltf/cgltf.h>

#include <bimg/decode.h>
#include <bx/allocator.h>

#include <algorithm>
#include <atomic>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>
#include <unordered_map>
#include <vector>

bgfx::TextureHandle modelLoadTexture(const cgltf_image* image, bool srgb)
{
	static bx::DefaultAllocator allocator;
	if (!image->buffer_view)
		return BGFX_INVALID_HANDLE; // ponytail: only images embedded in a GLB, not external files
	const void* bytes = cgltf_buffer_view_data(image->buffer_view);
	bimg::ImageContainer* decoded = bimg::imageParse(&allocator, bytes, uint32_t(image->buffer_view->size));
	if (!decoded)
		return BGFX_INVALID_HANDLE;
	// Greyscale images decode as R8 (grey) or RG8 (grey + alpha), which convert to red or red/green:
	// spread the grey over RGB instead.
	if (decoded->m_format == bimg::TextureFormat::R8 || decoded->m_format == bimg::TextureFormat::RG8) {
		const uint8_t* grey = static_cast<const uint8_t*>(decoded->m_data);
		const int channels = decoded->m_format == bimg::TextureFormat::RG8 ? 2 : 1;
		const int width = int(decoded->m_width), height = int(decoded->m_height);
		std::vector<uint32_t> rgba(size_t(width) * size_t(height));
		for (size_t i = 0; i < rgba.size(); ++i)
			rgba[i] = uint32_t(channels == 2 ? grey[2 * i + 1] : 255) << 24 | uint32_t(grey[channels * i]) * 0x010101u;
		bimg::imageFree(decoded);
		return textureCreateRgba8(width, height, rgba.data(), srgb);
	}
	if (decoded->m_format != bimg::TextureFormat::RGBA8) {
		bimg::ImageContainer* converted = bimg::imageConvert(&allocator, bimg::TextureFormat::RGBA8, *decoded);
		bimg::imageFree(decoded);
		decoded = converted;
		if (!decoded)
			return BGFX_INVALID_HANDLE;
	}
	const bgfx::TextureHandle texture = textureCreateRgba8(int(decoded->m_width), int(decoded->m_height), decoded->m_data, srgb);
	bimg::imageFree(decoded);
	return texture;
}

// Window glass: decimating the body left its panes' triangles a few degrees off true, so as a mirror (fs_glass) each
// showed the world from its own angle, a mottle. Each triangle takes its pane's normal instead: the area-weighted mean of
// the triangles facing within 25 degrees of its first (a vehicle's panes face a handful of ways; the panes' far sides
// face away, so form their own). Unshared vertices, so no corner averages two panes.
static void flattenGlass(std::vector<TexturedVertex>& verts, std::vector<uint32_t>& indices)
{
	const size_t triangles = indices.size() / 3;
	std::vector<std::array<float, 3>> panes; // summed area-weighted normals
	std::vector<size_t> pane(triangles);
	for (size_t t = 0; t < triangles; ++t) {
		const TexturedVertex &a = verts[indices[3 * t]], &b = verts[indices[3 * t + 1]], &c = verts[indices[3 * t + 2]];
		const float ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z, vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
		const std::array<float, 3> n = {uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx}; // its length is twice the area
		const float len = std::max(std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]), 1e-12f);
		size_t p = 0;
		for (; p < panes.size(); ++p) {
			const std::array<float, 3>& g = panes[p];
			const float gl = std::max(std::sqrt(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]), 1e-12f);
			if ((g[0] * n[0] + g[1] * n[1] + g[2] * n[2]) / (gl * len) > 0.906f) // cos 25 degrees
				break;
		}
		if (p == panes.size())
			panes.push_back({0.0f, 0.0f, 0.0f});
		for (int k = 0; k < 3; ++k)
			panes[p][size_t(k)] += n[size_t(k)];
		pane[t] = p;
	}
	std::vector<TexturedVertex> out;
	out.reserve(indices.size());
	for (size_t t = 0; t < triangles; ++t) {
		const std::array<float, 3>& g = panes[pane[t]];
		const float gl = std::max(std::sqrt(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]), 1e-12f);
		for (int k = 0; k < 3; ++k) {
			TexturedVertex v = verts[indices[3 * t + size_t(k)]];
			v.nx = g[0] / gl, v.ny = g[1] / gl, v.nz = g[2] / gl;
			out.push_back(v);
		}
	}
	verts = std::move(out);
	for (size_t i = 0; i < indices.size(); ++i)
		indices[i] = uint32_t(i);
}

// The game spins a wheel about its node's X through the node's origin, but a modelled wheel can sit a little off
// that: the LC79's rears are cambered 1.3 deg in the source, so they wobbled as they turned. This turns the mesh
// so its axis of symmetry is X and centres it on that axis (the centre across the tread's bounds, which lettering
// doesn't move). The axis is the surface's least second moment of area: a wheel is a disc, flatter along its
// axle than across it, and its tread blocks and spokes come round evenly enough not to tip it.
static void straightenWheel(std::vector<std::vector<TexturedVertex>>& prims, const std::vector<std::vector<uint32_t>>& indices,
	const char* name)
{
	double area = 0.0, mean[3] = {}, moment[3][3] = {};
	for (size_t p = 0; p < prims.size(); ++p)
		for (size_t i = 0; i + 2 < indices[p].size(); i += 3) {
			const TexturedVertex &a = prims[p][indices[p][i]], &b = prims[p][indices[p][i + 1]], &c = prims[p][indices[p][i + 2]];
			const double u[3] = {b.x - a.x, b.y - a.y, b.z - a.z}, v[3] = {c.x - a.x, c.y - a.y, c.z - a.z};
			const double cross[3] = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
			const double w = 0.5 * std::sqrt(cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]);
			const double centroid[3] = {(a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0, (a.z + b.z + c.z) / 3.0};
			area += w;
			for (int r = 0; r < 3; ++r) {
				mean[r] += w * centroid[r];
				for (int k = 0; k < 3; ++k)
					moment[r][k] += w * centroid[r] * centroid[k];
			}
		}
	if (area <= 0.0)
		return;
	double trace = 0.0;
	for (int r = 0; r < 3; ++r)
		mean[r] /= area;
	for (int r = 0; r < 3; ++r) {
		for (int k = 0; k < 3; ++k)
			moment[r][k] = moment[r][k] / area - mean[r] * mean[k];
		trace += moment[r][r];
	}
	// The least eigenvector, by power iteration on trace - moment (whose greatest it is), from X.
	double axis[3] = {1.0, 0.0, 0.0};
	for (int it = 0; it < 100; ++it) {
		double next[3], length = 0.0;
		for (int r = 0; r < 3; ++r) {
			next[r] = trace * axis[r];
			for (int k = 0; k < 3; ++k)
				next[r] -= moment[r][k] * axis[k];
			length += next[r] * next[r];
		}
		for (int r = 0; r < 3; ++r)
			axis[r] = next[r] / std::sqrt(length);
	}
	if (axis[0] < 0.0)
		for (double& a : axis)
			a = -a;
	const double tilt = std::acos(std::min(axis[0], 1.0));
	if (tilt > 10.0 * 3.14159265 / 180.0) {
		std::fprintf(stderr, "model: %s's axis is %.1f deg off X, not a wheel's; left as it is\n", name, tilt * 180.0 / 3.14159265);
		return;
	}
	// Rodrigues: the rotation about axis x X taking the axis onto X.
	const double s = std::hypot(axis[1], axis[2]), c = axis[0];
	const double k[3] = {0.0, s > 0.0 ? axis[2] / s : 0.0, s > 0.0 ? -axis[1] / s : 0.0};
	auto turn = [&](float& x, float& y, float& z) {
		const double p[3] = {x, y, z}, dot = k[1] * p[1] + k[2] * p[2];
		const double kp[3] = {k[1] * p[2] - k[2] * p[1], k[2] * p[0], -k[1] * p[0]};
		x = float(p[0] * c + kp[0] * s + k[0] * dot * (1.0 - c));
		y = float(p[1] * c + kp[1] * s + k[1] * dot * (1.0 - c));
		z = float(p[2] * c + kp[2] * s + k[2] * dot * (1.0 - c));
	};
	float lo[2] = {1e9f, 1e9f}, hi[2] = {-1e9f, -1e9f};
	for (std::vector<TexturedVertex>& verts : prims)
		for (TexturedVertex& v : verts) {
			turn(v.x, v.y, v.z);
			turn(v.nx, v.ny, v.nz);
			lo[0] = std::min(lo[0], v.y), hi[0] = std::max(hi[0], v.y);
			lo[1] = std::min(lo[1], v.z), hi[1] = std::max(hi[1], v.z);
		}
	const float dy = (lo[0] + hi[0]) / 2.0f, dz = (lo[1] + hi[1]) / 2.0f;
	for (std::vector<TexturedVertex>& verts : prims)
		for (TexturedVertex& v : verts)
			v.y -= dy, v.z -= dz;
	if (tilt > 0.1 * 3.14159265 / 180.0 || std::hypot(dy, dz) > 0.001f)
		std::fprintf(stderr, "model: %s straightened (axis %.2f deg off X, centre %.1f mm off)\n", name, tilt * 180.0 / 3.14159265,
			1000.0 * std::hypot(dy, dz));
}

bool modelLoad(const char* path, Model& model)
{
	cgltf_options options{};
	cgltf_data* data = nullptr;
	if (cgltf_parse_file(&options, path, &data) != cgltf_result_success)
		return false;
	if (cgltf_load_buffers(&options, data, path) != cgltf_result_success) {
		cgltf_free(data);
		return false;
	}

	// Parts without textures sample these, so one shader covers everything: plain white albedo, and roughness
	// and metalness both 1 (green, blue), so the material's own factors decide (blue 0 made every untextured
	// chrome non-metal).
	const uint32_t white = 0xffffffff, rough = 0xffffff00;
	model.textures.push_back(textureCreateRgba8(1, 1, &white));
	model.textures.push_back(textureCreateRgba8(1, 1, &rough, false));
	// Every material's images, decoded (and mipped) on a few threads at once: the Defender's 46 (before
	// its re-export) took ~2.5 s one after another. bgfx's create calls take its resource lock, so any thread may make them.
	std::unordered_map<const cgltf_image*, bgfx::TextureHandle> textures;
	std::vector<std::pair<const cgltf_image*, bool>> images; // image, sRGB
	for (size_t m = 0; m < data->materials_count; ++m) {
		const cgltf_pbr_metallic_roughness& pbr = data->materials[m].pbr_metallic_roughness;
		for (const auto& [view, srgb] : {std::pair{&pbr.base_color_texture, true}, std::pair{&pbr.metallic_roughness_texture, false}})
			if (view->texture && view->texture->image && textures.try_emplace(view->texture->image, bgfx::TextureHandle{bgfx::kInvalidHandle}).second)
				images.push_back({view->texture->image, srgb});
	}
	std::vector<bgfx::TextureHandle> loaded(images.size(), BGFX_INVALID_HANDLE);
	std::atomic<size_t> next{0};
	auto decode = [&] {
		for (size_t i; (i = next++) < images.size();)
			loaded[i] = modelLoadTexture(images[i].first, images[i].second);
	};
	std::vector<std::thread> threads;
	for (size_t i = 1; i < std::min<size_t>(images.size(), 6); ++i) // ponytail: a thread per call, ~1 ms to start
		threads.emplace_back(decode);
	decode();
	for (std::thread& t : threads)
		t.join();
	for (size_t i = 0; i < images.size(); ++i) {
		textures[images[i].first] = loaded[i];
		if (bgfx::isValid(loaded[i]))
			model.textures.push_back(loaded[i]);
	}
	auto texture = [&](const cgltf_texture_view& view, bool) {
		const auto it = view.texture ? textures.find(view.texture->image) : textures.end();
		return it == textures.end() ? bgfx::TextureHandle{bgfx::kInvalidHandle} : it->second;
	};

	for (size_t n = 0; n < data->nodes_count; ++n) {
		const cgltf_node& node = data->nodes[n];
		if (!node.mesh)
			continue;
		std::vector<ModelPart> parts;
		std::vector<std::vector<TexturedVertex>> partVerts; // per part, made into meshes once the node's all read
		std::vector<std::vector<uint32_t>> partIndices;
		std::vector<float> positions;
		int triangles = 0;
		for (size_t p = 0; p < node.mesh->primitives_count; ++p) {
			const cgltf_primitive& prim = node.mesh->primitives[p];
			if (prim.type != cgltf_primitive_type_triangles || !prim.indices)
				continue;
			const cgltf_material* mat = prim.material;
			const cgltf_texture_view* base = mat ? &mat->pbr_metallic_roughness.base_color_texture : nullptr;
			const int uvSet = base && base->texture ? base->texcoord : 0;

			const cgltf_accessor *position = nullptr, *normal = nullptr, *uv = nullptr;
			for (size_t a = 0; a < prim.attributes_count; ++a) {
				const cgltf_attribute& attr = prim.attributes[a];
				if (attr.type == cgltf_attribute_type_position)
					position = attr.data;
				else if (attr.type == cgltf_attribute_type_normal)
					normal = attr.data;
				else if (attr.type == cgltf_attribute_type_texcoord && attr.index == uvSet)
					uv = attr.data;
			}
			if (!position)
				continue;

			std::vector<TexturedVertex> verts(position->count);
			for (size_t v = 0; v < verts.size(); ++v) {
				TexturedVertex& out = verts[v];
				cgltf_accessor_read_float(position, v, &out.x, 3);
				out.ny = 1.0f;
				if (normal)
					cgltf_accessor_read_float(normal, v, &out.nx, 3);
				if (uv)
					cgltf_accessor_read_float(uv, v, &out.u, 2);
			}
			std::vector<uint32_t> indices(prim.indices->count);
			for (size_t i = 0; i < indices.size(); ++i)
				indices[i] = uint32_t(cgltf_accessor_read_index(prim.indices, i));
			triangles += int(indices.size() / 3);

			ModelPart part{Mesh{}, model.textures[0], model.textures[1],
				{1.0f, 1.0f, 1.0f, 0.0f}, {1.0f, 0.0f, 0.0f, 0.0f}};
			if (mat) {
				const float* factor = mat->pbr_metallic_roughness.base_color_factor;
				part.material[0] = factor[0];
				part.material[1] = factor[1];
				part.material[2] = factor[2];
				part.material[3] = mat->alpha_mode == cgltf_alpha_mode_mask ? mat->alpha_cutoff : 0.0f;
				// ponytail: blended materials are drawn as cut-outs at 0.5 (the LC79's glass; modelDrawGlass draws it after).
				if (mat->alpha_mode == cgltf_alpha_mode_blend)
					part.material[3] = 0.5f;
				if (const bgfx::TextureHandle albedo = texture(*base, true); bgfx::isValid(albedo))
					part.texture = albedo;
				const cgltf_pbr_metallic_roughness& pbr = mat->pbr_metallic_roughness;
				part.pbr[0] = pbr.roughness_factor;
				part.pbr[1] = pbr.metallic_factor;
				if (const bgfx::TextureHandle mr = texture(pbr.metallic_roughness_texture, false); bgfx::isValid(mr))
					part.metalRough = mr;
			}
			if (mat && mat->name)
				part.materialName = mat->name;
			part.pbr[3] = part.materialName == "Paint" ? 1.0f : 0.0f; // every vehicle's body colour, clear-coated
			part.glass = part.materialName == "Glass" || part.materialName == "glass" || part.materialName == "window_glass";
			parts.push_back(part);
			partVerts.push_back(std::move(verts));
			partIndices.push_back(std::move(indices));
		}
		if (node.name && std::strncmp(node.name, "Wheel", 5) == 0)
			straightenWheel(partVerts, partIndices, node.name);
		for (size_t p = 0; p < parts.size(); ++p)
			if (parts[p].glass)
				flattenGlass(partVerts[p], partIndices[p]);
		for (size_t p = 0; p < parts.size(); ++p) {
			ModelPart& part = parts[p];
			part.mesh = meshCreateTextured(partVerts[p], partIndices[p]);
			std::fill(part.min, part.min + 3, partVerts[p].empty() ? 0.0f : 1e9f);
			std::fill(part.max, part.max + 3, partVerts[p].empty() ? 0.0f : -1e9f);
			for (const TexturedVertex& v : partVerts[p]) {
				positions.insert(positions.end(), {v.x, v.y, v.z});
				const float xyz[3] = {v.x, v.y, v.z};
				for (int k = 0; k < 3; ++k)
					part.min[k] = std::min(part.min[k], xyz[k]), part.max[k] = std::max(part.max[k], xyz[k]);
			}
		}
		// The cab from the body's glass: its box, 3 cm in from the panes, and from the sills (the lowest glass) down
		// 0.55 m to about the floor, where the footwells are seen through the windows.
		if (node.name && std::strcmp(node.name, "Body") == 0)
			for (const ModelPart& part : parts)
				if (part.glass)
					for (int k = 0; k < 3; ++k) {
						model.cabinMin[k] = model.hasCabin ? std::min(model.cabinMin[k], part.min[k]) : part.min[k];
						model.cabinMax[k] = model.hasCabin ? std::max(model.cabinMax[k], part.max[k]) : part.max[k];
						if (k == 2)
							model.hasCabin = true;
					}
		model.names.push_back(node.name ? node.name : "");
		model.nodes.push_back(std::move(parts));
		model.positions.push_back(std::move(positions));
		model.triangles.push_back(triangles);
	}
	cgltf_free(data);
	if (model.hasCabin)
		for (int k = 0; k < 3; ++k) {
			model.cabinMin[k] += k == 1 ? -0.55f : 0.03f;
			model.cabinMax[k] -= 0.03f;
		}
	return true;
}

void modelDestroy(Model& model)
{
	for (std::vector<ModelPart>& parts : model.nodes)
		for (ModelPart& part : parts)
			meshDestroy(part.mesh);
	for (bgfx::TextureHandle texture : model.textures)
		bgfx::destroy(texture);
	model = {};
}

static float s_headLamps, s_tailLamps; // modelSetLamps

void modelSetLamps(float head, float tail)
{
	s_headLamps = head;
	s_tailLamps = tail;
}

void modelDraw(const Model& model, const char* node, const float mtx[16], int shadowMask)
{
	for (size_t i = 0; i < model.names.size(); ++i)
		if (model.names[i] == node)
			for (const ModelPart& part : model.nodes[i])
				meshDrawTextured(part.mesh, part.texture, part.metalRough, part.material, part.pbr, mtx, shadowMask,
					part.materialName == "Main_Headlights" ? s_headLamps : part.materialName == "Lamp_Red" ? s_tailLamps : 0.0f);
}

void modelDrawGlass(const Model& model, const char* node, const float mtx[16])
{
	constexpr float kThrough = 0.7f; // a light tint: what's outside a third darker seen through it
	for (size_t i = 0; i < model.names.size(); ++i)
		if (model.names[i] == node)
			for (const ModelPart& part : model.nodes[i])
				if (part.glass)
					meshDrawGlass(part.mesh, kThrough, mtx);
}

int modelNode(const Model& model, const char* node)
{
	for (size_t i = 0; i < model.names.size(); ++i)
		if (model.names[i] == node)
			return int(i);
	return -1;
}

const std::vector<float>& modelPositions(const Model& model, const char* node)
{
	static const std::vector<float> kNone;
	for (size_t i = 0; i < model.names.size(); ++i)
		if (model.names[i] == node)
			return model.positions[i];
	return kNone;
}
