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
	float noise = gradientNoise(gl_FragCoord.xy);
	if ((fade > 0.0 && noise >= fade) || (fade < 0.0 && noise < -fade))
		discard;
	gl_FragColor = vec4(shade(texel.rgb * u_material.rgb, normalize(v_normal), v_worldPos, 0.0, 1.0), 1.0);
}
