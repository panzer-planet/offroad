$input v_color0, v_texcoord0, v_worldPos

#include <bgfx_shader.sh>

void main()
{
	// Soft round puff: alpha falls off from the centre of the quad.
	vec2 d = v_texcoord0 * 2.0 - 1.0;
	float puff = max(1.0 - dot(d, d), 0.0);
	puff *= puff;
	// Same distance fog as the lit shaders, so far dust fades into the haze.
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	float fog = 1.0 - exp(-length(v_worldPos - eye) * 0.006);
	vec3 color = mix(v_color0.rgb, vec3(0.604, 0.722, 0.831), fog);
	gl_FragColor = vec4(color, v_color0.a * puff);
}
