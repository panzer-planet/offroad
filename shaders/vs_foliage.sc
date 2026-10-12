$input a_position, a_normal, a_texcoord0, i_data0, i_data1, i_data2, i_data3
$output v_normal, v_worldPos, v_color0, v_texcoord0

#include <bgfx_shader.sh>

// Instanced scenery: the instance carries the model matrix's columns (xyz of the first three,
// the translation in the fourth) and the fade in i_data0.w (see render.h Instance).
void main()
{
	mat4 model = mtxFromCols(vec4(i_data0.xyz, 0.0), vec4(i_data1.xyz, 0.0), vec4(i_data2.xyz, 0.0), i_data3);
	vec4 worldPos = mul(model, vec4(a_position, 1.0));
	gl_Position = mul(u_viewProj, worldPos);
	v_normal = mul(model, vec4(a_normal, 0.0)).xyz;
	v_worldPos = worldPos.xyz;
	v_color0 = vec4(i_data0.w, 0.0, 0.0, 0.0);
	v_texcoord0 = a_texcoord0;
}
