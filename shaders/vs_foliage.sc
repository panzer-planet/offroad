$input a_position, a_normal, a_texcoord0, i_data0, i_data1, i_data2, i_data3
$output v_normal, v_worldPos, v_color0, v_texcoord0

#include <bgfx_shader.sh>
#include "wind.sh"

// Instanced scenery: the instance carries the model matrix's columns (xyz of the first three,
// the translation in the fourth) and the fade in i_data0.w (see render.h Instance).
void main()
{
	mat4 model = mtxFromCols(vec4(i_data0.xyz, 0.0), vec4(i_data1.xyz, 0.0), vec4(i_data2.xyz, 0.0), i_data3);
	vec4 worldPos = mul(model, vec4(a_position, 1.0));
	// Wind (wind.sh), phase from the instance position so neighbours don't move in step.
	vec2 at = i_data3.xz + u_origin.xz; // map coordinates, so the phase survives an origin jump
	float phase = dot(at, vec2(0.37, 0.61));
	float height = max(a_position.y, 0.0);
	worldPos.xz += windSway(at, phase) * height * height;
	gl_Position = mul(u_viewProj, worldPos);
	v_normal = mul(model, vec4(a_normal.xyz, 0.0)).xyz;
	v_worldPos = worldPos.xyz;
	// y: colour variation 0..1 per plant, z: height up the plant in metres for base darkening.
	v_color0 = vec4(i_data0.w, fract(phase * 7.31), height * i_data1.y, 0.0);
	v_texcoord0 = a_texcoord0;
}
