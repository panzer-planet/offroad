#include "model.h"

#define CGLTF_IMPLEMENTATION
#include <cgltf/cgltf.h>

#include <bimg/decode.h>
#include <bx/allocator.h>

#include <atomic>
#include <cstdio>
#include <thread>
#include <unordered_map>
#include <vector>

static bgfx::TextureHandle loadTexture(const cgltf_image* image, bool srgb)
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
	// Every material's images, decoded (and mipped) on a few threads at once: the Defender's 46 took
	// ~2.5 s one after another. bgfx's create calls take its resource lock, so any thread may make them.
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
			loaded[i] = loadTexture(images[i].first, images[i].second);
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
			for (const TexturedVertex& v : verts)
				positions.insert(positions.end(), {v.x, v.y, v.z});
			std::vector<uint32_t> indices(prim.indices->count);
			for (size_t i = 0; i < indices.size(); ++i)
				indices[i] = uint32_t(cgltf_accessor_read_index(prim.indices, i));
			triangles += int(indices.size() / 3);

			ModelPart part{meshCreateTextured(verts, indices), model.textures[0], model.textures[1],
				{1.0f, 1.0f, 1.0f, 0.0f}, {1.0f, 0.0f, 0.0f, 0.0f}};
			if (mat) {
				const float* factor = mat->pbr_metallic_roughness.base_color_factor;
				part.material[0] = factor[0];
				part.material[1] = factor[1];
				part.material[2] = factor[2];
				part.material[3] = mat->alpha_mode == cgltf_alpha_mode_mask ? mat->alpha_cutoff : 0.0f;
				// ponytail: blended materials are drawn as cut-outs at 0.5; this truck has none.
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
			for (int k = 0; k < 3; ++k) {
				part.min[k] = position->has_min ? position->min[k] : 0.0f;
				part.max[k] = position->has_max ? position->max[k] : 0.0f;
			}
			parts.push_back(part);
		}
		model.names.push_back(node.name ? node.name : "");
		model.nodes.push_back(std::move(parts));
		model.positions.push_back(std::move(positions));
		model.triangles.push_back(triangles);
	}
	cgltf_free(data);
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

void modelDraw(const Model& model, const char* node, const float mtx[16], int shadowMask)
{
	for (size_t i = 0; i < model.names.size(); ++i)
		if (model.names[i] == node)
			for (const ModelPart& part : model.nodes[i])
				meshDrawTextured(part.mesh, part.texture, part.metalRough, part.material, part.pbr, mtx, shadowMask);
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
