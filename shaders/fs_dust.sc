$input v_color0, v_texcoord0, v_worldPos

#include <bgfx_shader.sh>
#include "lighting.sh"

void main()
{
	// Soft round puff: alpha falls off from the centre of the quad.
	vec2 d = v_texcoord0 * 2.0 - 1.0;
	float puff = max(1.0 - dot(d, d), 0.0);
	puff *= puff;
	// Fades into the fog colour, faster than the scene (its own haze density). ponytail: the puff
	// colours aren't lit yet (they read as daylight); time of day should scale them by the light.
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	float fog = 1.0 - exp(-length(v_worldPos - eye) * 0.006);
	vec3 color = mix(v_color0.rgb, u_fog.rgb, fog);
	gl_FragColor = vec4(color, v_color0.a * puff);
}
