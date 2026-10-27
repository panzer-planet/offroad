// Shared by the lit shaders: one sun with cascaded shadow maps, the sky-lit ambient and the
// atmosphere's aerial perspective, all from the lighting state (render.h Lighting), set once a frame.
uniform vec4 u_light[10];
#define u_sun u_light[0]           // xyz: direction towards the key light (sun or moon); w: 1 with shadows, 0 without
#define u_sunColor u_light[1].xyz
#define u_glow u_light[2]          // rgb: the sky brightening round the key light at night (the moon), w: its falloff power
#define u_ambientR u_light[3]      // the sky-lit ambient, per channel c + d.n as (c, d)
#define u_ambientG u_light[4]
#define u_ambientB u_light[5]
#define u_night u_light[6]         // rgb: airglow and the moonlit sky, on the sky and the haze; w: star brightness
#define u_moon u_light[7]          // xyz: direction towards the moon, w: disc brightness
#define u_realSun u_light[8]       // xyz: the sun itself (u_sun is the moon at night), w: disc brightness
#define u_far u_light[9]           // x: the view distance (m), y: the aerial perspective table's reach (m),
                                   // z: the screen-door dithers' offset this frame (TAA's golden-ratio walk, else 0)
SAMPLER2D(s_skyView, 10);          // the atmosphere's tables (render.cpp, atmosphere.sh)
SAMPLER2D(s_aerial, 11);
uniform vec4 u_spot[8];     // headlights: lamp xyz + low beam strength, lamp xyz + cos outer, aim + cos inner,
                            // up + focus angle (rad); the main beam's aim + cos inner, (strength, cos outer, focus, 0);
                            // the tail lights: lamp xyz + each one's strength, lamp xyz (render.h renderSetTailLights)
uniform mat4 u_lightMtx[3]; // world -> shadow texture space, per cascade
uniform vec4 u_cascade[3];  // x: cascade end (m from the eye), y: texel size (m), z: 1 / depth range (m), w: cascades
SAMPLER2DSHADOW(s_shadowMap0, 7); // stages 7-9: the terrain uses 0-6
SAMPLER2DSHADOW(s_shadowMap1, 8);
SAMPLER2DSHADOW(s_shadowMap2, 9);
// Clouds (sky.h, render.cpp): [0] xy: added to a position (relative to the origin) to give its place on the
// weather map (the origin, less the wind's drift), z: coverage, w: 0 none, 1 a flat layer, 2 volumetric;
// [1] x, y: the layer's base and top (m), z: 1 / the weather map's span (m), w: time (s); [2] rgb: the sun
// outside the air, w: this frame's number (the volumetric clouds' jitter); [3] x: how far they've faded in
// (0..1, render.cpp: over 1.5 s when the maps are generated at start).
uniform vec4 u_clouds[4];
SAMPLER2D(s_weather, 12);
// The reflection probe round the truck (render.cpp renderProbeFace), HDR, alpha 0 where it saw only sky; looked up
// z-mirrored (its faces are drawn by right-handed cameras). u_probe x: 1 when all six faces are there, y: its last mip.
SAMPLERCUBE(s_probe, 14);
uniform vec4 u_probe;
#include "ao.sh"

// Light is linear throughout (the tonemap encodes for the screen); colours picked by eye on sRGB (vertex
// colours, the paint, foam) go through this. ponytail: the 2.2 power, not sRGB's exact curve.
vec3 toLinear(vec3 c)
{
	return pow(abs(c), vec3_splat(2.2)); // abs: fxc refuses a pow() of a base it can't prove >= 0 (and so below)
}

// Four hardware-filtered taps, half a texel apart, in one cascade's map.
float shadowTaps(int cascade, vec3 uvz)
{
	float texel = 1.0 / 2048.0;
	float lit = 0.0;
	if (cascade == 0) {
		lit += shadow2D(s_shadowMap0, uvz + vec3(-0.5, -0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap0, uvz + vec3( 0.5, -0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap0, uvz + vec3(-0.5,  0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap0, uvz + vec3( 0.5,  0.5, 0.0) * texel);
	} else if (cascade == 1) {
		lit += shadow2D(s_shadowMap1, uvz + vec3(-0.5, -0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap1, uvz + vec3( 0.5, -0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap1, uvz + vec3(-0.5,  0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap1, uvz + vec3( 0.5,  0.5, 0.0) * texel);
	} else {
		lit += shadow2D(s_shadowMap2, uvz + vec3(-0.5, -0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap2, uvz + vec3( 0.5, -0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap2, uvz + vec3(-0.5,  0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap2, uvz + vec3( 0.5,  0.5, 0.0) * texel);
	}
	return lit * 0.25;
}

// 0 in shadow, 1 lit, in one cascade. The receiver is pushed along its normal by a texel or so
// and the depth bias grows with the slope towards the sun, both in that cascade's texel size, so
// a surface never shadows itself at grazing angles (the old fixed bias did, on steep slopes).
float cascadeVisibility(int cascade, vec3 worldPos, vec3 n, float ndotl)
{
	float texel = u_cascade[cascade].y;
	float sinTheta = sqrt(max(1.0 - ndotl * ndotl, 0.0));
	float tanTheta = min(sinTheta / max(ndotl, 0.05), 10.0);
	vec4 coord = mul(u_lightMtx[cascade], vec4(worldPos + n * (1.5 * texel * sinTheta + 0.02), 1.0));
	vec3 uvz = coord.xyz / coord.w;
	if (uvz.x <= 0.0 || uvz.x >= 1.0 || uvz.y <= 0.0 || uvz.y >= 1.0 || uvz.z >= 1.0)
		return 1.0;
	float bias = (0.03 + 2.0 * texel * tanTheta) * u_cascade[cascade].z;
	return shadowTaps(cascade, vec3(uvz.xy, uvz.z - bias));
}

// The cloud layer's thickness over xz (relative to the origin), 0 clear .. 1 a tall cell (sky.cpp's copy):
// the flat layer's cells, or the volumetric clouds' (Medium up), so the shadows fall where those are.
float cloudThickness(vec2 xz)
{
	vec4 map = texture2DLod(s_weather, (xz + u_clouds[0].xy) * u_clouds[1].z, 0.0);
	float w = u_clouds[0].w > 1.5 ? map.g : map.r;
	return clamp((w - 1.0 + u_clouds[0].z) / max(u_clouds[0].z, 0.01), 0.0, 1.0);
}

// The share of the key light the clouds let through to worldPos: the weather map where the ray towards
// the light crosses the layer's lower part, as sky.cpp cloudShadow. ponytail: the cells' shape, not the
// volumetric clouds' eroded edges, so a shadow is a little rounder than its cloud.
float cloudShadow(vec3 worldPos)
{
	float low = mix(u_clouds[1].x, u_clouds[1].y, 0.25) - worldPos.y;
	if (u_clouds[0].w < 0.5 || low < 0.0)
		return 1.0;
	float w = cloudThickness(worldPos.xz + u_sun.xz * (low / max(u_sun.y, 0.05)));
	return 1.0 - 0.9 * u_clouds[3].x * smoothstep(0.0, 0.35, w);
}

// Picks the cascade by distance from the eye, blending into the next (or into daylight after the
// last) over the final 10 % of each, so no edge can follow the truck around. Times the clouds' shadow.
float sunVisibility(vec3 worldPos, vec3 n)
{
	float clouds = cloudShadow(worldPos);
	if (u_sun.w < 0.5)
		return clouds;
	float ndotl = max(dot(n, u_sun.xyz), 0.0);
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	float d = length(worldPos - eye);
	int count = int(u_cascade[0].w);
	int cascade = 0;
	for (int i = 0; i < 2; ++i)
		if (i + 1 < count && d > u_cascade[i].x)
			cascade = i + 1;
	float end = u_cascade[cascade].x;
	if (d >= end)
		return clouds;
	float lit = cascadeVisibility(cascade, worldPos, n, ndotl);
	float band = 0.1 * end;
	if (d > end - band) {
		float next = cascade + 1 < count ? cascadeVisibility(cascade + 1, worldPos, n, ndotl) : 1.0;
		lit = mix(lit, next, (d - (end - band)) / band);
	}
	return lit * clouds;
}

// The azimuth of dir from the sun as the atmosphere's tables take it (they're symmetric about the sun):
// sin(azimuth / 2), 0 towards the sun .. 1 away, about even in the angle where the sun's glow is.
float sunAzimuth(vec3 dir)
{
	float across = dot(dir.xz, dir.xz) * dot(u_realSun.xz, u_realSun.xz);
	return sqrt(clamp(0.5 - 0.5 * dot(dir.xz, u_realSun.xz) * inversesqrt(max(across, 1e-12)), 0.0, 1.0));
}

// The sky's light from dir (below the horizon: the horizon's), also used by the sky dome (fs_sky): the
// atmosphere's sky view table, the night's floor (paler at the horizon) and the glow round the moon.
vec3 skyColor(vec3 dir)
{
	float up = sqrt(clamp(dir.y, 0.0, 1.0));
	vec2 uv = (vec2_splat(0.5) + vec2(sunAzimuth(dir), up) * vec2(191.0, 107.0)) / vec2(192.0, 108.0);
	vec3 sky = texture2DLod(s_skyView, uv, 0.0).rgb + u_night.rgb * (1.0 - 0.45 * up);
	return sky + u_glow.rgb * pow(max(dot(dir, u_sun.xyz), 0.0), u_glow.w);
}
// Light from the two headlamps arriving at worldPos, before the surface's cosine: inverse square
// from each lamp, a soft cone round the aim, full only within the focus angle of the lamps' horizon
// and falling as (focus / angle)^2.5 beyond it (the ground near the truck gets little). The low beam
// has a cut-off just above that horizon (in the truck's frame), so it lights the road, not the eyes of
// oncoming drivers; the main beam (strength 0 when off) adds its level, narrower reach on top of it, as
// the dipped filament stays lit with main on real lamps.
// ponytail: no shadow map for them; whatever is in the beam is lit, even behind a rock.
float beamCone(vec3 l, float above, vec4 aim, float cosOuter, float focus)
{
	return smoothstep(cosOuter, aim.w, dot(-l, aim.xyz)) * min(pow(abs(focus) / max(abs(above), 0.001), 2.5), 1.0);
}
vec3 headlightAt(vec3 worldPos, vec3 lamp, out vec3 l)
{
	vec3 toLamp = lamp - worldPos;
	float d2 = dot(toLamp, toLamp);
	l = toLamp * inversesqrt(d2);
	float above = dot(-l, u_spot[3].xyz);
	float low = beamCone(l, above, u_spot[2], u_spot[1].w, u_spot[3].w) * (0.04 + 0.96 * smoothstep(0.012, -0.004, above));
	float main = u_spot[5].x > 0.0 ? beamCone(l, above, u_spot[4], u_spot[5].y, u_spot[5].z) : 0.0;
	return vec3(1.0, 0.93, 0.8) * ((u_spot[0].w * low + u_spot[5].x * main) / (d2 + 1.0));
}

// Both lamps' light on a surface with normal n (diffuse); none when they're off. retro: the ground's
// (kGroundRetro) takes them as if lit at least that squarely, wherever they reach it: rough asphalt, gravel
// and dirt send grazing light back towards the lamps (dry asphalt's retroreflection is ~15 mcd/m2/lx,
// ~15x a matt surface's at the beams' angle). Without it the lamps had to be ~8x too strong to light the
// road, and everything facing them, the fynbos beside it, came out chalk-white. It fades in over the first
// 0.003 of the cosine only (a wider fade darkened flat ground from ~30 m, where the main beam reaches, and
// far boulders facing the lamps glowed against it).
#define kGroundRetro 0.5
// The tail and brake lights' red on it: each lamp lighting the half behind the truck (by the cosine round straight
// back, the lenses' wide spread), the main beam's forward the truck's.
vec3 tailLightAt(vec3 worldPos, vec3 lamp, out vec3 l)
{
	vec3 toLamp = lamp - worldPos;
	float d2 = dot(toLamp, toLamp);
	l = toLamp * inversesqrt(d2);
	return vec3(1.0, 0.03, 0.02) * (u_spot[6].w * max(dot(l, u_spot[4].xyz), 0.0) / (d2 + 1.0));
}
vec3 tailLights(vec3 n, vec3 worldPos, float retro)
{
	if (u_spot[6].w <= 0.0)
		return vec3_splat(0.0);
	vec3 l0, l1;
	vec3 a = tailLightAt(worldPos, u_spot[6].xyz, l0);
	vec3 b = tailLightAt(worldPos, u_spot[7].xyz, l1);
	float c0 = dot(n, l0), c1 = dot(n, l1);
	return a * max(c0, retro * smoothstep(0.0, 0.003, c0)) + b * max(c1, retro * smoothstep(0.0, 0.003, c1));
}

vec3 headlights(vec3 n, vec3 worldPos, float retro)
{
	vec3 tail = tailLights(n, worldPos, retro);
	if (u_spot[0].w <= 0.0)
		return tail;
	vec3 l0, l1;
	vec3 a = headlightAt(worldPos, u_spot[0].xyz, l0);
	vec3 b = headlightAt(worldPos, u_spot[1].xyz, l1);
	float c0 = dot(n, l0), c1 = dot(n, l1);
	return tail + a * max(c0, retro * smoothstep(0.0, 0.003, c0)) + b * max(c1, retro * smoothstep(0.0, 0.003, c1));
}

// One channel of the ambient below, (c, d): Geomerics' non-linear L1, c (a + (1 - a)(p + 1) q^p) round d's direction,
// with r = |d| / 2c: the same mean and first moment as c + d.n, but never below 0.
float ambientChannel(vec4 cd, vec3 n)
{
	float len = length(cd.yzw);
	float r = min(len / max(2.0 * cd.x, 1e-6), 1.0);
	float q = clamp(0.5 + 0.5 * dot(cd.yzw, n) / max(len, 1e-6), 0.0, 1.0);
	float p = 1.0 + 2.0 * r, a = (1.0 - r) / (1.0 + r);
	return max(cd.x, 0.0) * (a + (1.0 - a) * (p + 1.0) * pow(q, p));
}

// The sky's and the ground's light on a surface facing n (sky.cpp skyAmbient). Not c + d.n as it is: at sunset
// nearly all the red is the glow round the sun, so facing away from it red went below 0 and clamped (white went cyan).
vec3 ambientLight(vec3 n)
{
	return vec3(ambientChannel(u_ambientR, n), ambientChannel(u_ambientG, n), ambientChannel(u_ambientB, n));
}

// The air d m along dir (fs_aerial's table, two slices blended; its reach at most): its own light with the
// night's floor in the haze (rgb) and the share it lets through (a).
vec4 aerialAir(vec3 dir, float d)
{
	float u = 0.5 + sunAzimuth(dir) * 31.0, v = (0.5 + (0.5 + 0.5 * sign(dir.y) * sqrt(abs(dir.y))) * 31.0) / 32.0;
	float slice = min(sqrt(d / u_far.y) * 32.0 - 1.0, 31.0); // slice k at ((k + 1) / 32)^2 of the reach
	float k = floor(slice);
	vec4 near = k < 0.0 ? vec4(0.0, 0.0, 0.0, 1.0) : texture2DLod(s_aerial, vec2((k * 32.0 + u) / 1024.0, v), 0.0);
	vec4 far = texture2DLod(s_aerial, vec2((min(k + 1.0, 31.0) * 32.0 + u) / 1024.0, v), 0.0);
	vec4 air = mix(near, far, slice - k);
	return vec4(air.rgb + u_night.rgb * (1.0 - air.a), air.a);
}

// The air between the eye and worldPos: its own light added and the surface's dimmed, which turns far
// ridges blue-grey and a low sun's haze warm; then over the view distance's last quarter into the sky
// behind, so the far plane never shows.
vec3 aerialPerspective(vec3 color, vec3 worldPos)
{
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	vec3 ray = worldPos - eye;
	float d = length(ray);
	vec3 dir = ray / max(d, 1e-3);
	vec4 air = aerialAir(dir, d);
	color = color * air.a + air.rgb;
	float fade = smoothstep(0.75 * u_far.x, u_far.x, d);
	if (fade > 0.0)
		color = mix(color, skyColor(dir), fade);
	return color;
}

// What a glossy surface at roughness reflects along dir: the probe's world (blurrier mips the rougher, sqrt so a
// box-filtered mip's width tracks the lobe's) over the sky model where the probe saw only sky, or isn't there.
vec3 reflection(vec3 dir, float roughness)
{
	vec3 sky = skyColor(dir);
	if (u_probe.x < 0.5)
		return sky;
	vec4 world = textureCubeLod(s_probe, vec3(dir.x, dir.y, -dir.z), sqrt(roughness) * u_probe.y);
	return world.rgb + sky * (1.0 - world.a);
}

// Glossy version for the truck: roughness and metalness from its textures. Blinn-Phong sun
// highlight plus a blurred reflection of the world round it (the probe) and the sky, both fading with roughness;
// metals tint their reflections and lose their diffuse. coat 0..1: car paint's clear lacquer over all that, a sharp
// colourless mirror (f0 0.04) rising to whole at grazing angles: the world in the doors, the sky along the bonnet.
vec3 shadeGlossy(vec3 albedo, vec3 n, vec3 worldPos, float roughness, float metallic, float coat)
{
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	vec3 v = normalize(eye - worldPos);
	if (dot(n, v) < 0.0)
		n = -n; // two-sided parts: light the side facing the camera
	float ndotl = max(dot(n, u_sun.xyz), 0.0);
	float visible = ndotl > 0.0 ? sunVisibility(worldPos, n) : 1.0;
	vec3 f0 = mix(vec3_splat(0.04), albedo, metallic);
	float fresnel = pow(abs(1.0 - max(dot(n, v), 0.0)), 5.0);
	vec3 reflectance = f0 + (vec3_splat(1.0) - f0) * fresnel * (1.0 - roughness);

	float r2 = max(roughness * roughness, 0.002);
	float shininess = clamp(2.0 / (r2 * r2) - 2.0, 1.0, 2048.0);
	vec3 h = normalize(u_sun.xyz + v);
	float highlight = pow(max(dot(n, h), 0.0), shininess) * (shininess + 8.0) / 25.0;
	vec3 sunLight = u_sunColor * ndotl * visible;
	float ao = ambientOcclusionAt(worldPos, aoMoved(worldPos).xyz); // the sky's light only, in the sky's reflection too
	// The sky alone was dimmed with roughness (it's bright and unblurred); the probe's mips are blurred to the lobe already,
	// so with it only a rough lobe's lost share (half at roughness 1): the metals' darker world (the road under silver rims)
	// would otherwise go near-black.
	float gain = u_probe.x > 0.5 ? 1.0 - 0.5 * roughness : (1.0 - roughness) * 0.6;
	vec3 specular = reflectance * (highlight * sunLight + reflection(reflect(-v, n), roughness) * gain * ao);
	vec3 color = albedo * (1.0 - metallic) * (sunLight + ambientLight(n) * ao + headlights(n, worldPos, 0.0)) + specular;
	// The lacquer: what it reflects, the base gets less of. Roughness 0.03: the sun's glint at full shininess.
	float coatF = coat * (0.04 + 0.96 * fresnel);
	vec3 coatSpec = reflection(reflect(-v, n), 0.03) * ao + pow(max(dot(n, h), 0.0), 2048.0) * (2056.0 / 25.0) * sunLight;
	color = color * (1.0 - coatF) + coatF * coatSpec;
	return aerialPerspective(color, worldPos);
}

// retro: kGroundRetro for the ground, else 0 (headlights); sky: how much of the sky's light gets past the
// hills round it (the terrain's), else 1. The ambient occlusion dims the sky's light only, never the sun's.
vec3 shade(vec3 albedo, vec3 n, vec3 worldPos, float retro, float sky)
{
	// Warm sun plus sky/ground hemisphere ambient, so faces turned away from the sun still read.
	float ndotl = max(dot(n, u_sun.xyz), 0.0);
	vec3 sun = u_sunColor * ndotl * (ndotl > 0.0 ? sunVisibility(worldPos, n) : 1.0);
	return aerialPerspective(albedo * (sun + ambientLight(n) * (sky * ambientOcclusion(worldPos)) + headlights(n, worldPos, retro)), worldPos);
}
