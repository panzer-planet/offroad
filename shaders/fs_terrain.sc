$input v_normal, v_worldPos, v_color0, v_color1, v_texcoord0

#include <bgfx_shader.sh>
#include "lighting.sh"
#include "grass.sh"

// Poly Haven ground textures (CC0), one per surface; see CREDITS.md. Stage 7 is the shadow map.
SAMPLER2D(s_grass, 0);
SAMPLER2D(s_earth, 1);
SAMPLER2D(s_rock, 2);
SAMPLER2D(s_sand, 3);
SAMPLER2D(s_mud, 4);
SAMPLER2D(s_gravel, 5);
uniform vec4 u_origin; // the floating origin (render.cpp): v_worldPos is relative to it
uniform vec4 u_sea;    // x: sea level (worldHeight's scale), y: 1 with a sea, z: half map size, w: time (s)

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

void main()
{
	vec3 n = normalize(v_normal);
	// Textures by map position. ponytail: float, so ~1 mm steps 30 km out (fine at 1-2 m texture repeats);
	// per-period offsets from the CPU if a texture ever repeats at the mm scale.
	vec3 mapPos = v_worldPos + vec3(u_origin.x, 0.0, u_origin.z);
	vec2 xz = mapPos.xz;
	// Each texture at its real-world size, mixed with a 7x larger copy so tiling doesn't show far off.
	vec3 grass = mix(texture2D(s_grass, xz / 2.0).rgb, texture2D(s_grass, xz / 14.0).rgb, 0.4);
	vec3 earth = mix(texture2D(s_earth, xz / 2.0).rgb, texture2D(s_earth, xz / 14.0).rgb, 0.4);
	vec3 sand = mix(texture2D(s_sand, xz / 1.5).rgb, texture2D(s_sand, xz / 10.0).rgb, 0.4);
	vec3 mud = mix(texture2D(s_mud, xz / 1.3).rgb, texture2D(s_mud, xz / 9.0).rgb, 0.4);
	vec3 gravel = mix(texture2D(s_gravel, xz / 2.25).rgb, texture2D(s_gravel, xz / 15.0).rgb, 0.4);
	// Rock sits on steep slopes: project from all three axes so faces don't smear.
	vec3 axis = abs(n) / (abs(n).x + abs(n).y + abs(n).z);
	vec3 p = mapPos / 3.0;
	vec3 rock = texture2D(s_rock, p.zy).rgb * axis.x + texture2D(s_rock, p.xz).rgb * axis.y
		+ texture2D(s_rock, p.xy).rgb * axis.z;

	vec4 w0 = v_color0;
	vec4 w1 = v_color1;
	// Where the grass field grows, the grass texture takes the field's colour (its root mat, darker
	// than the lit blades), keeping the texture's detail: the far field reads as the same grass.
	float detail = dot(grass, vec3(0.3, 0.59, 0.11)) * 2.2;
	grass = mix(grass, grassColor(grassGreen(w1.w)) * 0.6 * detail, w1.z * 0.85);
	// Tarmac (sealed roads): the gravel's grain, grey and dark like worn asphalt. ponytail: no texture of
	// its own; roads stage 3 draws textured ribbons with markings over it.
	vec3 tarmac = vec3_splat(dot(gravel, vec3(0.3, 0.59, 0.11))) * vec3(0.36, 0.36, 0.38);
	float total = max(w0.x + w0.y + w0.z + w0.w + w1.x + w1.y + v_texcoord0.x, 1e-3);
	vec3 albedo = (grass * w0.x + earth * w0.y + rock * w0.z + sand * w0.w + mud * w1.x + gravel * w1.y + tarmac * v_texcoord0.x) / total;

	// Large, soft colour variation so the ground doesn't look printed.
	float patches = valueNoise(xz * 0.03) * 0.6 + valueNoise(xz * 0.11) * 0.4;
	albedo *= 0.8 + 0.4 * patches;

	// The shore: wet sand darker for a metre above the water, the swash's foam line rising and falling
	// on it, and the seabed fading into the sea's colour with depth (the water drawn over it is
	// partly see-through, fs_water).
	if (u_sea.y > 0.0) {
		float depth = u_sea.x - mapPos.y;
		float swash = 0.04 * sin(u_sea.w * 0.7 + dot(xz, vec2(0.031, 0.047))) + 0.02 * sin(u_sea.w * 1.9 + xz.x * 0.11);
		albedo *= mix(0.55, 1.0, smoothstep(-0.1, -1.0, depth - swash));
		float foam = smoothstep(0.07, 0.0, abs(depth - swash)) * smoothstep(0.3, 0.8, valueNoise(xz * vec2(0.6, 2.3) + u_sea.w * 0.3));
		albedo = mix(albedo, vec3(0.85, 0.88, 0.88), foam * step(-0.06, depth)); // at the water's edge, not up the dry sand
		if (depth > 0.0)
			albedo = mix(albedo * vec3(0.6, 0.85, 0.8), vec3(0.01, 0.05, 0.06), 1.0 - exp(-depth * 0.3));
	}

	gl_FragColor = vec4(shade(albedo, n, v_worldPos), 1.0);
}
