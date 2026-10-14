$input v_normal, v_color0, v_worldPos

#include <bgfx_shader.sh>
#include "lighting.sh"

uniform vec4 u_opacity; // x: 1 = solid; y: lamplight in the windows (render.h meshDraw glow); z: 1 a building chunk,
	// 2 the far town's boxes (buildings.cpp, the vertex alpha a material), else 0; w: where the near ones end (m)

float hash(vec2 p)
{
	return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
}

float valueNoise(vec2 p)
{
	vec2 i = floor(p);
	vec2 f = fract(p);
	f = f * f * (3.0 - 2.0 * f);
	return mix(mix(hash(i), hash(i + vec2(1.0, 0.0)), f.x), mix(hash(i + vec2(0.0, 1.0)), hash(i + vec2(1.0, 1.0)), f.x), f.y);
}

void main()
{
	vec3 n = normalize(v_normal);
	vec3 albedo = toLinear(v_color0.rgb);
	// A lit window: warm incandescent light from inside, by the vertex alpha (1 = not a window, or dark).
	float lamp = 1.0 - v_color0.a;
	if (u_opacity.z > 0.0) {
		// Along the sheet, level: across a roof's slope, along a wall (a flat roof's any way); the corrugation's
		// phase there, and its derivative before any discard (after one they're undefined).
		vec3 t = normalize(vec3(-n.z, 0.0, n.x) + vec3(1e-4, 0.0, 0.0));
		float s = dot(v_worldPos, t) * (6.2831853 / 0.076);
		float ridges = fwidth(s) / 6.2831853;
		// The chunks fade out and the far boxes in over the 500 m before w: complementary dithers, per pixel.
		vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
		float far = smoothstep(u_opacity.w - 500.0, u_opacity.w, distance(eye, v_worldPos));
		float dither = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))) + u_far.z);
		if ((dither < far) != (u_opacity.z > 1.5))
			discard;
		// Buildings' alpha: 0 a lit window, 0.5 corrugated iron, 1 plaster (and glass, doors).
		lamp = step(v_color0.a, 0.25);
		if (v_color0.a > 0.25 && v_color0.a < 0.75) {
			// Corrugated iron: 76 mm ridges down the slope (up a shed's wall), lit by the tilted normal; gone by
			// the time a ridge is under ~4 px, before it can shimmer.
			float fade = 1.0 - smoothstep(0.15, 0.3, ridges);
			n = normalize(n + t * (0.5 * cos(s) * fade));
		} else {
			// Plaster: soft mottling of the whitewash, a metre or two across with finer blotches in it.
			vec2 p = vec2(dot(v_worldPos, t), v_worldPos.y);
			albedo *= 0.93 + 0.1 * (0.65 * valueNoise(p * 0.8) + 0.35 * valueNoise(p * 3.1 + 17.0));
		}
	}

	vec3 color = shade(albedo, n, v_worldPos, 0.0, 1.0);
	color += lamp * u_opacity.y * vec3(1.0, 0.55, 0.22);

	gl_FragColor = vec4(color, u_opacity.x);
}
