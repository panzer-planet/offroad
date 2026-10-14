$input v_normal, v_color0, v_worldPos

#include <bgfx_shader.sh>
#include "lighting.sh"

uniform vec4 u_opacity; // x: 1 = solid; y: lamplight in the windows (render.h meshDraw glow)

void main()
{
	vec3 n = normalize(v_normal);
	vec3 albedo = toLinear(v_color0.rgb);

	vec3 color = shade(albedo, n, v_worldPos, 0.0, 1.0);
	// A lit window: warm incandescent light from inside, by the vertex alpha (1 = not a window, or dark).
	color += (1.0 - v_color0.a) * u_opacity.y * vec3(1.0, 0.55, 0.22);

	gl_FragColor = vec4(color, u_opacity.x);
}
