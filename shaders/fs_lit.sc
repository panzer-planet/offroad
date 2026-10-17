$input v_normal, v_color0, v_worldPos

#include <bgfx_shader.sh>
#include "lighting.sh"

uniform vec4 u_opacity; // x: 1 = solid; y: lamplight in the windows (render.h meshDraw glow); z: 1 a building chunk,
	// 3 one with its materials (below), 2 the far town's boxes (buildings.cpp, the vertex alpha a material), else 0;
	// w: where the near ones end (m)
uniform vec4 u_origin;  // the floating origin (render.cpp): world positions here are relative to it
SAMPLER2DARRAY(s_buildingDetail, 2); // render.cpp kBuildingMaterials: plaster, brick, block, tile, iron
SAMPLER2DARRAY(s_buildingNormal, 3);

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
		// Burglar bars' grid on barred glass: uprights 12.5 cm apart, rails 45 cm; how many a pixel spans.
		vec2 grid = vec2(dot(v_worldPos, t) / 0.125, v_worldPos.y / 0.45);
		float bars = max(fwidth(grid.x), fwidth(grid.y));
		// The chunks fade out and the far boxes in over the 500 m before w: complementary dithers, per pixel.
		bool farBox = abs(u_opacity.z - 2.0) < 0.5;
		vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
		float far = smoothstep(u_opacity.w - 500.0, u_opacity.w, distance(eye, v_worldPos));
		float dither = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))) + u_far.z);
		if ((dither < far) != farBox)
			discard;
		// Buildings' alpha, a material in steps of 32 (buildings.cpp Material): 0 a lit window, 1 plain (glass, doors,
		// trim), 2 dark glass behind burglar bars, 3 face brick, 4 corrugated iron, 5 concrete block, 6 roof tile,
		// 7 a lit window behind bars, 8 plaster.
		float code = floor(v_color0.a * 255.0 / 32.0 + 0.5);
		bool barred = abs(code - 2.0) < 0.5 || abs(code - 7.0) < 0.5;
		lamp = code < 0.5 || abs(code - 7.0) < 0.5 ? 1.0 : 0.0;
		bool textured = code > 2.5 && abs(code - 7.0) > 0.5;
		if (barred) {
			// Steel bars over the glass, 2 cm thick, painted white (weathered); gone by the time they'd be under ~3 px apart.
			vec2 f = abs(fract(grid) - 0.5);
			float bar = max(step(f.x, 0.08), step(f.y, 0.025)) * (1.0 - smoothstep(0.2, 0.35, bars));
			albedo = mix(albedo, vec3(0.42, 0.42, 0.4), bar);
			lamp *= 1.0 - bar;
		}
		if (u_opacity.z > 2.5 && textured) {
			// The material's texture in metres along the face (t) and up it (b: up a wall, up a roof's slope),
			// map coordinates (the origin's share wrapped first, so no precision is lost to its kilometres).
			float layer = code > 7.5 ? 0.0 : code < 3.5 ? 1.0 : code < 4.5 ? 4.0 : code < 5.5 ? 2.0 : 3.0;
			float metres = (layer == 1.0 || layer == 4.0) ? 1.0 : 2.0;
			vec3 b = cross(t, n);
			vec2 base = fract(vec2(dot(u_origin.xyz, t), -dot(u_origin.xyz, b)) / metres);
			vec2 uv = base + vec2(dot(v_worldPos, t), -dot(v_worldPos, b)) / metres; // image up the face
			albedo *= 2.0 * texture2DArray(s_buildingDetail, vec3(uv, layer)).rgb;
			vec3 bump = texture2DArray(s_buildingNormal, vec3(uv, layer)).xyz * 2.0 - 1.0;
			n = normalize(t * bump.x + b * bump.y + n * max(bump.z, 0.2));
		} else if (code > 3.5 && code < 4.5) {
			// Corrugated iron: 76 mm ridges down the slope (up a shed's wall), lit by the tilted normal; gone by
			// the time a ridge is under ~4 px, before it can shimmer.
			float fade = 1.0 - smoothstep(0.15, 0.3, ridges);
			n = normalize(n + t * (0.5 * cos(s) * fade));
		}
		if (textured && abs(code - 4.0) > 0.5) {
			// Masonry and plaster: soft mottling, a metre or two across with finer blotches in it.
			vec2 p = vec2(dot(v_worldPos, t), v_worldPos.y);
			albedo *= 0.93 + 0.1 * (0.65 * valueNoise(p * 0.8) + 0.35 * valueNoise(p * 3.1 + 17.0));
		}
	}

	vec3 color = shade(albedo, n, v_worldPos, 0.0, 1.0);
	color += lamp * u_opacity.y * vec3(1.0, 0.55, 0.22);

	gl_FragColor = vec4(color, u_opacity.x);
}
