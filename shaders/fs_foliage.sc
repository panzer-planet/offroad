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
	if (texel.a < u_material.a)
		discard;
	float fade = v_color0.x;
	float noise = gradientNoise(gl_FragCoord.xy);
	if ((fade > 0.0 && noise >= fade) || (fade < 0.0 && noise < -fade))
		discard;
	vec3 n = normalize(v_normal);
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	if (dot(n, eye - v_worldPos) < 0.0)
		n = -n; // leaf cards are two-sided
	gl_FragColor = vec4(shade(texel.rgb * u_material.rgb, n, v_worldPos), 1.0);
}
