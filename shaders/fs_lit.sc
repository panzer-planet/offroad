$input v_normal, v_color0, v_worldPos

#include <bgfx_shader.sh>
#include "lighting.sh"

uniform vec4 u_opacity; // x: 1 = solid

void main()
{
	vec3 n = normalize(v_normal);
	vec3 albedo = v_color0.rgb;

	vec3 color = shade(albedo, n, v_worldPos);

	gl_FragColor = vec4(color, u_opacity.x);
}
