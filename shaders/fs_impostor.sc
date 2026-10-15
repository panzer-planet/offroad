$input v_normal, v_worldPos, v_color0, v_texcoord0

#include <bgfx_shader.sh>
#include "lighting.sh"

SAMPLER2D(s_albedo, 0); // the atlas: 8 views side by side
uniform vec4 u_material; // rgb: the kind's tint

float gradientNoise(vec2 p)
{
	return fract(52.9829189 * fract(dot(p, vec2(0.06711056, 0.00583715))));
}

void main()
{
	float view = v_color0.y;
	float v0 = floor(view), t = view - v0;
	float v1 = v0 + 1.0 < 8.0 ? v0 + 1.0 : 0.0;
	vec2 uv = vec2(v_texcoord0.x / 8.0, v_texcoord0.y);
	vec4 a = texture2D(s_albedo, uv + vec2(v0 / 8.0, 0.0));
	vec4 b = texture2D(s_albedo, uv + vec2(v1 / 8.0, 0.0));
	vec4 texel = mix(a, b, t);
	if (texel.a < 0.4)
		discard;
	float fade = v_color0.x;
	float noise = fract(gradientNoise(gl_FragCoord.xy) + u_far.z); // moving under TAA, so a fade resolves to a blend
	if ((fade > 0.0 && noise >= fade) || (fade < 0.0 && noise < -fade))
		discard;
	// The sun on a clump of two-sided leaf cards (the mesh LODs), not on the card's one normal: half its top,
	// half its sides seen from the eye, which a random clump lights (1 + cos phase) / 2 on average, plus light
	// through the leaves as in fs_foliage. One normal lost the sun altogether looking towards it (the far
	// fynbos went near-black once the ambient was the sky's real light, graphics 1-2).
	vec3 albedo = texel.rgb * u_material.rgb * mix(vec3(0.7, 0.79, 0.61), vec3(1.36, 1.18, 0.89), v_color0.z); // fs_foliage's
	vec3 n = normalize(v_normal);
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	vec3 toEye = normalize(eye - v_worldPos);
	float up = clamp(u_sun.y * 20.0, 0.0, 1.0); // none once the light has set
	// The top half goes to the leaves with open sky above them in the view (the clumps' lit tops, as the
	// mesh shows them), not evenly over the card, and more of it shows looking down on the plant.
	float top = 1.0 - texture2D(s_albedo, uv + vec2(v0 / 8.0, -0.03)).a;
	float clump = 0.5 * max(u_sun.y, 0.0) * (0.5 + 1.5 * top) * (1.0 + 2.0 * max(toEye.y, 0.0))
		+ 0.25 * (1.0 + dot(toEye, u_sun.xyz)) * up;
	float backlit = pow(max(dot(-toEye, u_sun.xyz), 0.0), 6.0) * 0.5 * 0.35 * up;
	vec3 sun = u_sunColor * (clump * sunVisibility(v_worldPos, n) + backlit * vec3(1.0, 1.0, 0.82));
	gl_FragColor = vec4(aerialPerspective(albedo * (sun + ambientLight(n) * ambientOcclusion(v_worldPos) + headlights(n, v_worldPos, 0.0)), v_worldPos), 1.0);
}
