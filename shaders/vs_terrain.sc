$input a_position, a_normal, a_color0, a_color1, a_color2, a_texcoord1, a_texcoord2
$output v_normal, v_worldPos, v_color0, v_color1, v_texcoord0, v_road, v_cavity

#include <bgfx_shader.sh>

uniform vec4 u_lod[2]; // [0].xyz: eye; [1].x: morph start, [1].y: 1 / morph length (m)

void main()
{
	// Geomorph: over the last part of this node's LOD range the vertex slides to the height its
	// parent level gives (a_texcoord1), so the switch to the parent is invisible. By vertex
	// distance, so neighbouring nodes agree along their shared edge.
	vec3 pos = a_position;
	float morph = clamp((length(pos - u_lod[0].xyz) - u_lod[1].x) * u_lod[1].y, 0.0, 1.0);
	pos.y = mix(a_position.y, a_texcoord1, morph);
	gl_Position = mul(u_modelViewProj, vec4(pos, 1.0));
	v_normal = mul(u_model[0], vec4(a_normal.xyz, 0.0)).xyz;
	v_cavity = a_normal.w * (1.0 - morph); // gone with the fine relief as the parent's height takes over
	v_worldPos = mul(u_model[0], vec4(pos, 1.0)).xyz;
	v_color0 = a_color0; // blend weights: grass, earth, rock, sand
	v_color1 = a_color1; // mud, gravel, grass field density, grass colour bias
	v_texcoord0 = vec2(a_color2.w, a_color2.x); // road blend weights: tarmac, unpaved
	// The nearest road's frame (m across, + kerb side; m along from its junction mouths, wrapped at 3240 m), its code
	// (style + 256 x (half width x 8 + urban x 128)) and the line at the mouth ahead (the style byte's top 3 bits,
	// terrain.cpp roadStyle): apart, as that one changes halfway along a road (the code mustn't).
	float style = floor(a_color2.y * 255.0 + 0.5);
	v_road = vec4(a_texcoord2.x * 327.67, a_texcoord2.y * 3276.7, mod(style, 32.0) + 256.0 * floor(a_color2.z * 255.0 + 0.5),
		floor(style / 32.0));
}
