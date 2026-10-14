$input a_position, a_texcoord0, i_data0, i_data1, i_data2, i_data3
$output v_normal, v_worldPos, v_color0, v_texcoord0

#include <bgfx_shader.sh>

// Far trees as camera-facing cards from an 8-view atlas. Instance: i_data0 = (x, y, z, fade),
// i_data1 = (yaw radians, size m, centre height m, 0). The card turns about Y to face the eye;
// the two atlas views nearest the eye's azimuth (relative to the tree's yaw) blend in the
// fragment shader, so a far tree doesn't swivel as you drive round it.
uniform vec4 u_impostor; // x: eye x, y: eye z, z: 1/8 (view width in atlas u), w: unused
uniform vec4 u_origin;   // the floating origin (render.cpp): positions here are relative to it

void main()
{
	vec3 base = i_data0.xyz;
	float yaw = i_data1.x, size = i_data1.y;
	vec2 toEye = vec2(u_impostor.x, u_impostor.y) - base.xz;
	float azimuth = atan2(toEye.x, toEye.y); // from +Z towards +X, like the heading
	vec3 right = vec3(cos(azimuth), 0.0, -sin(azimuth));
	vec3 pos = base + right * (a_position.x * size) + vec3(0.0, i_data1.z + a_position.y * size, 0.0);
	gl_Position = mul(u_viewProj, vec4(pos, 1.0));
	v_worldPos = pos;
	// Lit as a rounded thing: up plus a lean towards the eye.
	v_normal = normalize(vec3(toEye.x, length(toEye) * 1.2, toEye.y));
	// View index: the atlas was rendered with the camera going round from -Y (Blender) in 45 degree
	// steps anticlockwise; pick where the eye is relative to the tree's own yaw.
	float view = (azimuth - yaw) / (2.0 * 3.14159265) * 8.0;
	view = view - 8.0 * floor(view / 8.0);
	// z: the plant's colour variation, as vs_foliage gives its mesh (same hash of its map position).
	v_color0 = vec4(i_data0.w, view, fract(dot(base.xz + u_origin.xz, vec2(0.37, 0.61)) * 7.31), 0.0);
	v_texcoord0 = a_texcoord0;
}
