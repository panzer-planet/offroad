// Skinning (render.cpp meshDrawSkinned): each bone's model-space pose times its inverse bind, as the top three rows of
// its 4x4 (affine), in u_bones; a vertex blends up to four by a_indices and a_weight.
#define kMaxBones 128
uniform vec4 u_bones[3 * kMaxBones];

vec3 skinPoint(vec4 p, vec4 indices, vec4 weights)
{
	vec3 out_ = vec3_splat(0.0);
	for (int k = 0; k < 4; ++k) {
		int b = int(indices[k]) * 3;
		out_ += weights[k] * vec3(dot(u_bones[b], p), dot(u_bones[b + 1], p), dot(u_bones[b + 2], p));
	}
	return out_;
}
