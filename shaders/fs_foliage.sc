$input v_normal, v_worldPos, v_color0, v_texcoord0

#include <bgfx_shader.sh>
#include "lighting.sh"

SAMPLER2D(s_albedo, 0);
uniform vec4 u_material; // rgb: base colour factor, a: alpha cutoff (0 = opaque)

// Screen-door fade: fade in (0, 1] keeps the pixels whose noise is under it, fade in [-1, 0) keeps
// the rest, so a level fading out at -t and its replacement fading in at t tile the screen exactly.
float gradientNoise(vec2 p)
{
	return fract(52.9829189 * fract(dot(p, vec2(0.06711056, 0.00583715))));
}

void main()
{
	vec4 texel = texture2D(s_albedo, v_texcoord0);
	// Alpha to coverage takes the edge; sharpen the alpha round the cut-off so it stays crisp.
	float coverage = clamp((texel.a - u_material.a) * 4.0 + 0.5, 0.0, 1.0);
	if (coverage <= 0.0)
		discard;
	float fade = v_color0.x;
	float noise = fract(gradientNoise(gl_FragCoord.xy) + u_far.z); // moving under TAA, so a fade resolves to a blend
	if ((fade > 0.0 && noise >= fade) || (fade < 0.0 && noise < -fade))
		discard;
	vec3 n = normalize(v_normal);
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	vec3 toEye = normalize(eye - v_worldPos);
	if (dot(n, toEye) < 0.0)
		n = -n; // leaf cards are two-sided
	// Per-plant colour variation (greener / strawier), darker towards the base where plants shade
	// themselves, and a little light through the leaves when the sun is behind them. (Factors are the old
	// gamma-space screen's to the 2.2 power: light is linear now.)
	vec3 albedo = texel.rgb * u_material.rgb * mix(vec3(0.7, 0.79, 0.61), vec3(1.36, 1.18, 0.89), v_color0.y);
	albedo *= 0.36 + 0.64 * clamp(v_color0.z / 0.4, 0.0, 1.0);
	vec3 color = shade(albedo, n, v_worldPos, 0.0, 1.0);
	float backlit = pow(max(dot(-toEye, u_sun.xyz), 0.0), 6.0) * max(0.0, 1.0 - abs(dot(n, u_sun.xyz)));
	color += albedo * u_sunColor * vec3(1.0, 1.0, 0.82) * backlit * 0.35; // light through leaves, yellowed by them
	gl_FragColor = vec4(color, coverage);
}
