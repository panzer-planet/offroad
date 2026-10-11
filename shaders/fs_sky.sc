$input v_worldPos

#include <bgfx_shader.sh>
#include "lighting.sh"

void main()
{
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	gl_FragColor = vec4(skyColor(normalize(v_worldPos - eye)), 1.0);
}
