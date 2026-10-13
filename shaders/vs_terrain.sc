$input a_position, a_normal, a_color0, a_color1, a_texcoord1
$output v_normal, v_worldPos, v_color0, v_color1, v_texcoord0

#include <bgfx_shader.sh>

uniform vec4 u_lod[2]; // [0].xyz: eye; [1].x: morph start, [1].y: 1 / morph length (m)

void main()
{
	// Geomorph: over the last part of this node's LOD range the vertex slides to the height its
	// parent level gives (a_texcoord1.x), so the switch to the parent is invisible. By vertex
	// distance, so neighbouring nodes agree along their shared edge.
	vec3 pos = a_position;
	float morph = clamp((length(pos - u_lod[0].xyz) - u_lod[1].x) * u_lod[1].y, 0.0, 1.0);
	pos.y = mix(a_position.y, a_texcoord1.x, morph);
	gl_Position = mul(u_modelViewProj, vec4(pos, 1.0));
	v_normal = mul(u_model[0], vec4(a_normal, 0.0)).xyz;
	v_worldPos = mul(u_model[0], vec4(pos, 1.0)).xyz;
	v_color0 = a_color0; // blend weights: grass, earth, rock, sand
	v_color1 = a_color1; // mud, gravel, grass field density, grass colour bias
	v_texcoord0 = vec2(a_texcoord1.y, 0.0); // tarmac
}
