$input v_color0, v_texcoord0, v_worldPos

#include <bgfx_shader.sh>
#include "lighting.sh"

void main()
{
	// Soft round puff: alpha falls off from the centre of the quad.
	vec2 d = v_texcoord0 * 2.0 - 1.0;
	float puff = max(1.0 - dot(d, d), 0.0);
	puff *= puff;
	// Lit like a soft cloud by the sky and the key light (the colours are its midday look), through the
	// air like the scene, and thinning out with distance faster than the scene's haze.
	// The headlights light puffs in their beams from any side: a dust cloud shows the beams' cones.
	vec3 l0, l1;
	vec3 beams = u_spot[0].w > 0.0 ? headlightAt(v_worldPos, u_spot[0].xyz, l0) + headlightAt(v_worldPos, u_spot[1].xyz, l1) : vec3_splat(0.0);
	vec3 light = (ambientLight(vec3(0.0, 1.0, 0.0)) + u_sunColor * 0.6) * 0.9 + min(beams * 0.15, vec3_splat(0.4));
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	float thin = exp(-length(v_worldPos - eye) * 0.006);
	gl_FragColor = vec4(aerialPerspective(toLinear(v_color0.rgb) * light, v_worldPos), v_color0.a * puff * thin);
}
