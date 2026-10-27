$input a_position, a_normal, a_texcoord0, a_indices, a_weight
$output v_normal, v_worldPos, v_texcoord0

#include <bgfx_shader.sh>
#include "skin.sh"

// vs_tex with the skeleton's pose: the vertex and its normal moved by its bones before the model matrix.
void main()
{
	vec3 pos = skinPoint(vec4(a_position, 1.0), a_indices, a_weight);
	vec3 normal = skinPoint(vec4(a_normal.xyz, 0.0), a_indices, a_weight);
	gl_Position = mul(u_modelViewProj, vec4(pos, 1.0));
	v_normal = mul(u_model[0], vec4(normal, 0.0)).xyz;
	v_worldPos = mul(u_model[0], vec4(pos, 1.0)).xyz;
	v_texcoord0 = a_texcoord0;
}
