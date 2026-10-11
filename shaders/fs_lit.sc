$input v_normal, v_color0, v_worldPos

#include <bgfx_shader.sh>

uniform vec4 u_opacity; // x: 1 = solid

float hash(vec2 p)
{
	return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
}

float valueNoise(vec2 p)
{
	vec2 i = floor(p);
	vec2 f = fract(p);
	f = f * f * (3.0 - 2.0 * f);
	return mix(mix(hash(i), hash(i + vec2(1.0, 0.0)), f.x),
		mix(hash(i + vec2(0.0, 1.0)), hash(i + vec2(1.0, 1.0)), f.x), f.y);
}

// Antialiased grid lines: 1 where a line of the given spacing passes, fading out with distance.
float gridLine(vec2 p, float spacing, float width)
{
	vec2 q = p / spacing;
	vec2 d = abs(fract(q - 0.5) - 0.5) / max(fwidth(q), vec2(1e-4, 1e-4));
	return 1.0 - min(min(d.x, d.y) / width, 1.0);
}

void main()
{
	vec3 n = normalize(v_normal);
	vec3 albedo = v_color0.rgb;

	// Vertex alpha 0 marks ground: patchy colour plus 1 m / 10 m grid to read speed and heading.
	float ground = 1.0 - v_color0.a;
	vec2 xz = v_worldPos.xz;
	float patches = valueNoise(xz * 0.15) * 0.6 + valueNoise(xz * 0.9) * 0.3 + valueNoise(xz * 4.0) * 0.1;
	albedo *= mix(1.0, 0.75 + 0.5 * patches, ground);
	float lines = max(gridLine(xz, 1.0, 1.0) * 0.12, gridLine(xz, 10.0, 1.5) * 0.3);
	albedo *= 1.0 - ground * lines;

	// Warm sun plus sky/ground hemisphere ambient, so faces turned away from the sun still read.
	vec3 sunDir = normalize(vec3(0.4, 0.8, 0.3));
	vec3 sun = vec3(1.0, 0.95, 0.85) * max(dot(n, sunDir), 0.0);
	vec3 ambient = mix(vec3(0.22, 0.2, 0.17), vec3(0.42, 0.5, 0.6), 0.5 + 0.5 * n.y);
	vec3 color = albedo * (sun + ambient);

	// Distance fog into the clear colour (0x9ab8d4).
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	float fog = 1.0 - exp(-length(v_worldPos - eye) * 0.006);
	color = mix(color, vec3(0.604, 0.722, 0.831), fog);

	gl_FragColor = vec4(color, u_opacity.x);
}
