$input a_position, a_normal, a_texcoord0, i_data0, i_data1, i_data2, i_data3
$output v_normal, v_worldPos, v_color0, v_texcoord0

#include <bgfx_shader.sh>

uniform vec4 u_wind; // x: time (s), y: sway amplitude (m at the top of a 1 m plant)

// Instanced scenery: the instance carries the model matrix's columns (xyz of the first three,
// the translation in the fourth) and the fade in i_data0.w (see render.h Instance).
void main()
{
	mat4 model = mtxFromCols(vec4(i_data0.xyz, 0.0), vec4(i_data1.xyz, 0.0), vec4(i_data2.xyz, 0.0), i_data3);
	vec4 worldPos = mul(model, vec4(a_position, 1.0));
	// Wind: a slow gust field over the map plus a per-plant flutter, bending with height so the
	// base stays put. Phase from the instance position, so neighbours don't move in step.
	float phase = dot(i_data3.xz, vec2(0.37, 0.61));
	float gust = sin(u_wind.x * 0.9 + i_data3.x * 0.05 + i_data3.z * 0.03) * 0.6 + 0.4;
	float sway = (sin(u_wind.x * 2.1 + phase) * 0.7 + sin(u_wind.x * 3.7 + phase * 1.9) * 0.3) * gust;
	float height = max(a_position.y, 0.0);
	worldPos.xz += vec2(0.8, 0.6) * sway * u_wind.y * height * height;
	gl_Position = mul(u_viewProj, worldPos);
	v_normal = mul(model, vec4(a_normal, 0.0)).xyz;
	v_worldPos = worldPos.xyz;
	// y: colour variation 0..1 per plant, z: height up the plant in metres for base darkening.
	v_color0 = vec4(i_data0.w, fract(phase * 7.31), height * i_data1.y, 0.0);
	v_texcoord0 = a_texcoord0;
}
