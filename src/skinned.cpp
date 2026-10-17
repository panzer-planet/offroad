#include "skinned.h"
#include "model.h"

#include <cgltf/cgltf.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <unordered_map>

namespace
{
	// 4x4s column-major, as glTF's and render.cpp's: m[column * 4 + row].
	void multiply(const float* a, const float* b, float* out)
	{
		float r[16];
		for (int c = 0; c < 4; ++c)
			for (int row = 0; row < 4; ++row)
				r[c * 4 + row] = a[row] * b[c * 4] + a[4 + row] * b[c * 4 + 1] + a[8 + row] * b[c * 4 + 2] + a[12 + row] * b[c * 4 + 3];
		std::copy(r, r + 16, out);
	}

	// Translation, rotation (xyzw) and scale to a matrix.
	void compose(const float* trs, float* m)
	{
		const float x = trs[3], y = trs[4], z = trs[5], w = trs[6];
		const float sx = trs[7], sy = trs[8], sz = trs[9];
		m[0] = (1 - 2 * (y * y + z * z)) * sx, m[1] = 2 * (x * y + z * w) * sx, m[2] = 2 * (x * z - y * w) * sx, m[3] = 0;
		m[4] = 2 * (x * y - z * w) * sy, m[5] = (1 - 2 * (x * x + z * z)) * sy, m[6] = 2 * (y * z + x * w) * sy, m[7] = 0;
		m[8] = 2 * (x * z + y * w) * sz, m[9] = 2 * (y * z - x * w) * sz, m[10] = (1 - 2 * (x * x + y * y)) * sz, m[11] = 0;
		m[12] = trs[0], m[13] = trs[1], m[14] = trs[2], m[15] = 1;
	}

	// A channel's value at t (held at its first and last keys): linear (rotations nlerped), step, or a cubic spline's
	// value keys taken linearly (ponytail: its tangents ignored).
	void sample(const AnimChannel& ch, float t, float* out)
	{
		const int width = ch.path == 1 ? 4 : 3;
		const int stride = ch.values.size() == size_t(3 * width) * ch.times.size() ? 3 : 1; // in-tangent, value, out-tangent
		auto key = [&](size_t k) { return &ch.values[(k * size_t(stride) + (stride == 3 ? 1 : 0)) * size_t(width)]; };
		const size_t n = ch.times.size();
		if (n == 1 || t <= ch.times.front()) {
			std::copy(key(0), key(0) + width, out);
			return;
		}
		if (t >= ch.times.back()) {
			std::copy(key(n - 1), key(n - 1) + width, out);
			return;
		}
		const size_t k = size_t(std::upper_bound(ch.times.begin(), ch.times.end(), t) - ch.times.begin()) - 1;
		const float f = ch.step ? 0.0f : (t - ch.times[k]) / std::max(ch.times[k + 1] - ch.times[k], 1e-6f);
		const float *a = key(k), *b = key(k + 1);
		const float sign = width == 4 && a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] < 0.0f ? -1.0f : 1.0f;
		for (int i = 0; i < width; ++i)
			out[i] = a[i] + (sign * b[i] - a[i]) * f;
	}

	void normalise4(float* q)
	{
		const float len = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
		if (len > 1e-8f)
			for (int i = 0; i < 4; ++i)
				q[i] /= len;
		else
			q[0] = q[1] = q[2] = 0.0f, q[3] = 1.0f;
	}

	// Every node's frame in the scene from local TRS (10 floats a node), parents first.
	void worldFrames(const SkinnedModel& model, const float* trs, std::vector<float>& world)
	{
		world.resize(model.parent.size() * 16);
		for (int n : model.order) {
			float m[16];
			compose(&trs[size_t(n) * 10], m);
			const int p = model.parent[size_t(n)];
			if (p >= 0)
				multiply(&world[size_t(p) * 16], m, &world[size_t(n) * 16]);
			else
				std::copy(m, m + 16, &world[size_t(n) * 16]);
		}
	}
}

bool skinnedLoad(const char* path, SkinnedModel& model)
{
	model = {};
	cgltf_options options{};
	cgltf_data* data = nullptr;
	if (cgltf_parse_file(&options, path, &data) != cgltf_result_success)
		return false;
	if (cgltf_load_buffers(&options, data, path) != cgltf_result_success || data->skins_count == 0) {
		cgltf_free(data);
		return false;
	}
	auto nodeIndex = [&](const cgltf_node* n) { return n ? int(n - data->nodes) : -1; };
	const size_t nodes = data->nodes_count;
	model.names.resize(nodes);
	model.parent.assign(nodes, -1);
	model.rest.assign(nodes, std::vector<float>{0, 0, 0, 0, 0, 0, 1, 1, 1, 1});
	for (size_t n = 0; n < nodes; ++n) {
		const cgltf_node& node = data->nodes[n];
		model.names[n] = node.name ? node.name : "";
		model.parent[n] = nodeIndex(node.parent);
		std::vector<float>& r = model.rest[n];
		if (node.has_matrix) {
			// ponytail: a matrix node is taken apart assuming no shear (Blender's exports use TRS anyway).
			const float* m = node.matrix;
			r[0] = m[12], r[1] = m[13], r[2] = m[14];
			for (int c = 0; c < 3; ++c)
				r[7 + c] = std::sqrt(m[c * 4] * m[c * 4] + m[c * 4 + 1] * m[c * 4 + 1] + m[c * 4 + 2] * m[c * 4 + 2]);
			float a[9];
			for (int c = 0; c < 3; ++c)
				for (int row = 0; row < 3; ++row)
					a[c * 3 + row] = m[c * 4 + row] / std::max(r[7 + c], 1e-8f);
			const float trace = a[0] + a[4] + a[8];
			float* q = &r[3];
			if (trace > 0.0f) {
				const float s = 0.5f / std::sqrt(trace + 1.0f);
				q[3] = 0.25f / s, q[0] = (a[5] - a[7]) * s, q[1] = (a[6] - a[2]) * s, q[2] = (a[1] - a[3]) * s;
			} else if (a[0] > a[4] && a[0] > a[8]) {
				const float s = 2.0f * std::sqrt(1.0f + a[0] - a[4] - a[8]);
				q[3] = (a[5] - a[7]) / s, q[0] = 0.25f * s, q[1] = (a[3] + a[1]) / s, q[2] = (a[6] + a[2]) / s;
			} else if (a[4] > a[8]) {
				const float s = 2.0f * std::sqrt(1.0f + a[4] - a[0] - a[8]);
				q[3] = (a[6] - a[2]) / s, q[0] = (a[3] + a[1]) / s, q[1] = 0.25f * s, q[2] = (a[7] + a[5]) / s;
			} else {
				const float s = 2.0f * std::sqrt(1.0f + a[8] - a[0] - a[4]);
				q[3] = (a[1] - a[3]) / s, q[0] = (a[6] + a[2]) / s, q[1] = (a[7] + a[5]) / s, q[2] = 0.25f * s;
			}
		}
		if (node.has_translation)
			std::copy(node.translation, node.translation + 3, r.begin());
		if (node.has_rotation)
			std::copy(node.rotation, node.rotation + 4, r.begin() + 3);
		if (node.has_scale)
			std::copy(node.scale, node.scale + 3, r.begin() + 7);
	}
	// Parents first: by depth.
	std::vector<int> depth(nodes, 0);
	for (size_t n = 0; n < nodes; ++n)
		for (int p = model.parent[n]; p >= 0; p = model.parent[size_t(p)])
			++depth[n];
	for (size_t n = 0; n < nodes; ++n)
		model.order.push_back(int(n));
	std::stable_sort(model.order.begin(), model.order.end(), [&](int a, int b) { return depth[size_t(a)] < depth[size_t(b)]; });

	// The first skin is the skeleton; meshes bound to another are left out (ponytail: one skeleton per animal).
	const cgltf_skin& skin = data->skins[0];
	for (size_t j = 0; j < skin.joints_count; ++j) {
		model.joints.push_back(nodeIndex(skin.joints[j]));
		std::vector<float> inv{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
		if (skin.inverse_bind_matrices)
			cgltf_accessor_read_float(skin.inverse_bind_matrices, j, inv.data(), 16);
		model.inverseBind.push_back(std::move(inv));
	}
	if (model.joints.size() > size_t(kMaxBones))
		std::fprintf(stderr, "skinned: %s has %zu joints, posing the first %d\n", path, model.joints.size(), kMaxBones);

	const uint32_t white = 0xffffffff, rough = 0xffffff00;
	model.textures.push_back(textureCreateRgba8(1, 1, &white));
	model.textures.push_back(textureCreateRgba8(1, 1, &rough, false));
	std::unordered_map<const cgltf_image*, bgfx::TextureHandle> textures;
	auto texture = [&](const cgltf_texture_view& view, bool srgb) {
		if (!view.texture || !view.texture->image)
			return bgfx::TextureHandle{bgfx::kInvalidHandle};
		auto [it, added] = textures.try_emplace(view.texture->image, bgfx::TextureHandle{bgfx::kInvalidHandle});
		if (added) {
			it->second = modelLoadTexture(view.texture->image, srgb);
			if (bgfx::isValid(it->second))
				model.textures.push_back(it->second);
		}
		return it->second;
	};

	// The bind pose's skinning matrices, for the bounds: the joints' rest frames times their inverse binds.
	std::vector<float> rest(nodes * 10), world, bind(model.joints.size() * 16);
	for (size_t n = 0; n < nodes; ++n)
		std::copy(model.rest[n].begin(), model.rest[n].end(), &rest[n * 10]);
	worldFrames(model, rest.data(), world);
	for (size_t j = 0; j < model.joints.size(); ++j)
		multiply(&world[size_t(model.joints[j]) * 16], model.inverseBind[j].data(), &bind[j * 16]);
	std::fill(model.min, model.min + 3, 1e9f);
	std::fill(model.max, model.max + 3, -1e9f);

	for (size_t n = 0; n < nodes; ++n) {
		const cgltf_node& node = data->nodes[n];
		if (!node.mesh || node.skin != &skin)
			continue;
		for (size_t p = 0; p < node.mesh->primitives_count; ++p) {
			const cgltf_primitive& prim = node.mesh->primitives[p];
			if (prim.type != cgltf_primitive_type_triangles || !prim.indices)
				continue;
			const cgltf_material* mat = prim.material;
			const cgltf_texture_view* base = mat ? &mat->pbr_metallic_roughness.base_color_texture : nullptr;
			const int uvSet = base && base->texture ? base->texcoord : 0;
			const cgltf_accessor *position = nullptr, *normal = nullptr, *uv = nullptr, *joints = nullptr, *weights = nullptr;
			for (size_t a = 0; a < prim.attributes_count; ++a) {
				const cgltf_attribute& attr = prim.attributes[a];
				if (attr.type == cgltf_attribute_type_position)
					position = attr.data;
				else if (attr.type == cgltf_attribute_type_normal)
					normal = attr.data;
				else if (attr.type == cgltf_attribute_type_texcoord && attr.index == uvSet)
					uv = attr.data;
				else if (attr.type == cgltf_attribute_type_joints && attr.index == 0)
					joints = attr.data;
				else if (attr.type == cgltf_attribute_type_weights && attr.index == 0)
					weights = attr.data;
			}
			if (!position || !joints || !weights)
				continue;
			std::vector<SkinnedVertex> verts(position->count);
			for (size_t v = 0; v < verts.size(); ++v) {
				SkinnedVertex& out = verts[v];
				cgltf_accessor_read_float(position, v, &out.x, 3);
				out.ny = 1.0f;
				if (normal)
					cgltf_accessor_read_float(normal, v, &out.nx, 3);
				if (uv)
					cgltf_accessor_read_float(uv, v, &out.u, 2);
				cgltf_uint j[4] = {};
				cgltf_accessor_read_uint(joints, v, j, 4);
				cgltf_accessor_read_float(weights, v, out.weights, 4);
				const float sum = out.weights[0] + out.weights[1] + out.weights[2] + out.weights[3];
				float posed[3] = {};
				for (int k = 0; k < 4; ++k) {
					const cgltf_uint bone = std::min<cgltf_uint>(j[k], cgltf_uint(std::min<size_t>(model.joints.size(), kMaxBones) - 1));
					out.bones[k] = float(bone);
					out.weights[k] = sum > 0.0f ? out.weights[k] / sum : (k == 0 ? 1.0f : 0.0f);
					const float* m = &bind[size_t(bone) * 16];
					for (int r = 0; r < 3; ++r)
						posed[r] += out.weights[k] * (m[r] * out.x + m[4 + r] * out.y + m[8 + r] * out.z + m[12 + r]);
				}
				for (int r = 0; r < 3; ++r)
					model.min[r] = std::min(model.min[r], posed[r]), model.max[r] = std::max(model.max[r], posed[r]);
			}
			std::vector<uint32_t> indices(prim.indices->count);
			for (size_t i = 0; i < indices.size(); ++i)
				indices[i] = uint32_t(cgltf_accessor_read_index(prim.indices, i));
			model.triangles += int(indices.size() / 3);
			SkinnedPart part{meshCreateSkinned(verts, indices), model.textures[0], model.textures[1], {1, 1, 1, 0}, {1, 0, 0, 0}};
			if (mat) {
				const cgltf_pbr_metallic_roughness& pbr = mat->pbr_metallic_roughness;
				std::copy(pbr.base_color_factor, pbr.base_color_factor + 3, part.material);
				part.material[3] = mat->alpha_mode == cgltf_alpha_mode_mask ? mat->alpha_cutoff
					: mat->alpha_mode == cgltf_alpha_mode_blend ? 0.5f : 0.0f;
				if (const bgfx::TextureHandle albedo = texture(*base, true); bgfx::isValid(albedo))
					part.texture = albedo;
				// Some (the hare) are coloured by emission over a black base: that's the colour, lit like any other.
				if (part.material[0] + part.material[1] + part.material[2] < 0.01f && mat->emissive_texture.texture) {
					const bgfx::TextureHandle emissive = texture(mat->emissive_texture, true);
					if (bgfx::isValid(emissive))
						part.texture = emissive;
					for (int i = 0; i < 3; ++i)
						part.material[i] = mat->emissive_factor[i] > 0.0f ? mat->emissive_factor[i] : 1.0f;
				}
				part.pbr[0] = pbr.roughness_factor;
				part.pbr[1] = pbr.metallic_factor;
				if (const bgfx::TextureHandle mr = texture(pbr.metallic_roughness_texture, false); bgfx::isValid(mr))
					part.metalRough = mr;
			}
			model.parts.push_back(part);
		}
	}

	for (size_t a = 0; a < data->animations_count; ++a) {
		const cgltf_animation& anim = data->animations[a];
		AnimClip clip;
		clip.name = anim.name ? anim.name : "";
		for (size_t c = 0; c < anim.channels_count; ++c) {
			const cgltf_animation_channel& ch = anim.channels[c];
			if (!ch.target_node || !ch.sampler)
				continue;
			const int path = ch.target_path == cgltf_animation_path_type_translation ? 0
				: ch.target_path == cgltf_animation_path_type_rotation ? 1
				: ch.target_path == cgltf_animation_path_type_scale ? 2 : -1;
			if (path < 0)
				continue;
			AnimChannel out{nodeIndex(ch.target_node), path, ch.sampler->interpolation == cgltf_interpolation_type_step, {}, {}};
			out.times.resize(ch.sampler->input->count);
			cgltf_accessor_unpack_floats(ch.sampler->input, out.times.data(), out.times.size());
			out.values.resize(cgltf_accessor_unpack_floats(ch.sampler->output, nullptr, 0));
			cgltf_accessor_unpack_floats(ch.sampler->output, out.values.data(), out.values.size());
			if (out.times.empty())
				continue;
			clip.duration = std::max(clip.duration, out.times.back());
			clip.channels.push_back(std::move(out));
		}
		model.clips.push_back(std::move(clip));
	}
	cgltf_free(data);
	if (model.parts.empty()) {
		skinnedDestroy(model);
		return false;
	}
	return true;
}

void skinnedDestroy(SkinnedModel& model)
{
	for (SkinnedPart& part : model.parts)
		meshDestroy(part.mesh);
	for (bgfx::TextureHandle texture : model.textures)
		bgfx::destroy(texture);
	model = {};
}

int skinnedClip(const SkinnedModel& model, const char* name)
{
	for (size_t i = 0; i < model.clips.size(); ++i)
		if (model.clips[i].name == name)
			return int(i);
	return -1;
}

int skinnedNode(const SkinnedModel& model, const char* name)
{
	for (size_t i = 0; i < model.names.size(); ++i)
		if (model.names[i] == name)
			return int(i);
	return -1;
}

void skinnedPose(const SkinnedModel& model, const PoseLayer* layers, int count, int holdNode, std::vector<float>& bones)
{
	const size_t nodes = model.parent.size();
	// Each node's local TRS: the layers' weighted sum (rotations' signs aligned to the rest, then normalised), the rest
	// making up whatever weight the layers don't animate.
	thread_local std::vector<float> trs, weight, world;
	trs.assign(nodes * 10, 0.0f);
	weight.assign(nodes * 3, 0.0f);
	float total = 0.0f;
	for (int l = 0; l < count; ++l)
		if (layers[l].clip >= 0 && layers[l].clip < int(model.clips.size()))
			total += std::max(layers[l].weight, 0.0f);
	for (int l = 0; l < count && total > 0.0f; ++l) {
		const PoseLayer& layer = layers[l];
		if (layer.clip < 0 || layer.clip >= int(model.clips.size()) || layer.weight <= 0.0f)
			continue;
		const AnimClip& clip = model.clips[size_t(layer.clip)];
		const float w = layer.weight / total;
		const float t = clip.duration > 0.0f ? std::fmod(std::max(layer.time, 0.0f), clip.duration) : 0.0f;
		for (const AnimChannel& ch : clip.channels) {
			float v[4];
			sample(ch, t, v);
			float* out = &trs[size_t(ch.node) * 10 + (ch.path == 0 ? 0 : ch.path == 1 ? 3 : 7)];
			if (ch.path == 1) {
				const float* rest = &model.rest[size_t(ch.node)][3];
				const float s = v[0] * rest[0] + v[1] * rest[1] + v[2] * rest[2] + v[3] * rest[3] < 0.0f ? -w : w;
				for (int i = 0; i < 4; ++i)
					out[i] += s * v[i];
			} else {
				for (int i = 0; i < 3; ++i)
					out[i] += w * v[i];
			}
			weight[size_t(ch.node) * 3 + size_t(ch.path)] += w;
		}
	}
	for (size_t n = 0; n < nodes; ++n) {
		float* local = &trs[n * 10];
		const float* rest = model.rest[n].data();
		const float* w = &weight[n * 3];
		for (int i = 0; i < 3; ++i)
			local[i] += (1.0f - std::min(w[0], 1.0f)) * rest[i];
		for (int i = 0; i < 4; ++i)
			local[3 + i] += (1.0f - std::min(w[1], 1.0f)) * rest[3 + i];
		for (int i = 0; i < 3; ++i)
			local[7 + i] += (1.0f - std::min(w[2], 1.0f)) * rest[7 + i];
		normalise4(local + 3);
		if (int(n) == holdNode)
			local[0] = rest[0], local[2] = rest[2];
	}
	worldFrames(model, trs.data(), world);
	const size_t joints = std::min(model.joints.size(), size_t(kMaxBones));
	bones.resize(joints * 12);
	for (size_t j = 0; j < joints; ++j) {
		float m[16];
		multiply(&world[size_t(model.joints[j]) * 16], model.inverseBind[j].data(), m);
		for (int r = 0; r < 3; ++r)
			for (int c = 0; c < 4; ++c)
				bones[j * 12 + size_t(r) * 4 + size_t(c)] = m[c * 4 + r];
	}
}

void skinnedDraw(const SkinnedModel& model, const float mtx[16], const std::vector<float>& bones, int shadowMask)
{
	for (const SkinnedPart& part : model.parts)
		meshDrawSkinned(part.mesh, part.texture, part.metalRough, part.material, part.pbr, mtx, bones.data(),
			int(bones.size() / 12), shadowMask);
}
