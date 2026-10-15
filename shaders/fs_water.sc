$input v_worldPos

#include <bgfx_shader.sh>
#include "lighting.sh"
#include "sea.sh"

SAMPLER2D(s_hdr, 0);   // the scene before the water (render.cpp s_sceneCopy), when u_water.x is 1
SAMPLER2D(s_depth, 1); // its depth (reversed: 1 at the near plane, 0 the far)
uniform vec4 u_origin; // the floating origin (render.cpp): v_worldPos is relative to it
uniform vec4 u_sea;    // x: sea level (worldHeight's scale), y: 1 with a sea, z: half the map size (m), w: time (s)
uniform vec4 u_water;  // x: 1 with the scene's copies (no MSAA), y: 1 if clip y runs up the textures, else -1,
                       // z: 1 for -1..1 clip depth, w: 1 for the sea's surf (not on lakes)

// Slope (xy) and height (z, m) of 16 deep-water waves (Airy: speed from the wavelength), 30 m down to
// 0.14 m, spread +-75 degrees about the wind by the golden angle so no two line up, their crests bent by a
// slow warp; each faded out before it's finer than a few pixels (TAA calms the rest), so the far sea doesn't
// sparkle.
vec3 waves(vec2 p, float t, float dist)
{
	vec3 sum = vec3(0.0, 0.0, 0.0);
	// Patches of rougher and calmer water tens of metres across, so the pattern doesn't read as stripes.
	float rough = 0.6 + 0.4 * sin(p.x * 0.021 + t * 0.05) * sin(p.y * 0.017 - t * 0.04);
	vec2 q = p + 6.0 * vec2(seaNoise(p * 0.023), seaNoise(p.yx * 0.019 + 5.2)) - 3.0;
	float wavelength = 30.0;
	for (int i = 0; i < 16; ++i) {
		float angle = 0.6 + 2.6 * (fract(float(i) * 0.618034) - 0.5);
		vec2 dir = vec2(cos(angle), sin(angle));
		float k = 6.2831853 / wavelength;
		float steep = 0.035 + 0.001 * float(i);
		float phase = dot(dir, i < 6 ? q : p) * k - sqrt(9.81 * k) * t;
		float fade = clamp(wavelength * 40.0 / dist - 0.5, 0.0, 1.0) * rough;
		sum += vec3(dir * steep * cos(phase), steep / k * sin(phase)) * fade;
		wavelength *= 0.7;
	}
	return sum;
}

// The scene's point behind the pixel at uv, in view space (s_depth: reversed, so 0 is the far plane).
vec3 sceneAt(vec2 uv)
{
	float depth = texture2DLod(s_depth, uv, 0.0).r;
	vec4 clip = vec4(uv.x * 2.0 - 1.0, u_water.y * (uv.y * 2.0 - 1.0), u_water.z > 0.5 ? depth * 2.0 - 1.0 : depth, 1.0);
	vec4 view = mul(u_invProj, clip);
	return view.xyz / view.w;
}

void main()
{
	vec3 mapPos = v_worldPos + vec3(u_origin.x, 0.0, u_origin.z);
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	vec3 toEye = eye - v_worldPos;
	float dist = length(toEye);
	vec3 v = toEye / dist;
	vec3 wave = waves(mapPos.xz, u_sea.w, dist);
	vec3 n = normalize(vec3(-wave.x, 1.0, -wave.y));
	// Fresnel (water's f0 ~0.02): the sky in the glancing distance, into the water close below.
	float fresnel = 0.02 + 0.98 * pow(1.0 - max(dot(n, v), 0.0), 5.0);
	vec3 r = reflect(-v, n);
	r.y = abs(r.y); // a wave can't reflect the ground under the horizon; mirror it up
	vec3 sky = skyColor(r);
	// Shadows on the water: the cliffs' and the truck's take the sun's glint and its light in the water.
	float sun = step(0.0, u_sun.y) * sunVisibility(v_worldPos, vec3(0.0, 1.0, 0.0));
	// The water's own colour: light scattered back up from the deep, lit by sun and sky.
	vec3 deep = vec3(0.0001, 0.002, 0.0039) * // (0.015, 0.06, 0.08) on the old gamma-space screen
		(u_sunColor * max(u_sun.y, 0.0) * mix(0.3, 1.0, sun) + ambientLight(vec3(0.0, 1.0, 0.0)));
	vec3 h = normalize(u_sun.xyz + v);
	// The sun's glint: sharp near, broader far off where the waves finer than a pixel are faded out of the
	// normal and only roughen it (energy kept: the peak scales with the power).
	float sharp = mix(400.0, 60.0, smoothstep(50.0, 1500.0, dist));
	float glint = pow(max(dot(n, h), 0.0), sharp) * 0.15 * sharp * sun;
	// Light through the crests: looking towards a low sun, the thin tops of the waves glow green-blue.
	float through = pow(max(dot(-v, u_sun.xyz), 0.0), 4.0) * (1.0 - max(u_sun.y, 0.0)) * clamp(wave.z * 6.0 + 0.3, 0.0, 1.0);
	vec3 glow = vec3(0.02, 0.12, 0.1) * u_sunColor * through * sun;
	vec3 surface = sky * fresnel + u_sunColor * glint * fresnel + headlights(n, v_worldPos, 0.0) * 0.15;

	if (u_water.x < 0.5) {
		// Under MSAA: see-through near the shore by alpha to coverage (fs_terrain tints the seabed by depth),
		// solid where the glance makes it a mirror, and past the map's edge, where there's no seabed.
		float alpha = mix(0.6, 1.0, fresnel);
		if (max(abs(mapPos.x), abs(mapPos.z)) > u_sea.z)
			alpha = 1.0;
		gl_FragColor = vec4(aerialPerspective(mix(deep + glow, sky, fresnel) + u_sunColor * glint * fresnel, v_worldPos), alpha);
		return;
	}

	// The water's depth here from the scene's copy: the seabed (or anything else under the surface) behind the
	// pixel, how far the view travels through the water to it and how deep it lies under this water's level
	// (v_worldPos.y: the sea's, or a lake's).
	vec2 uv = gl_FragCoord.xy * u_viewTexel.xy;
	float viewDist = length(mul(u_view, vec4(v_worldPos, 1.0)).xyz);
	vec3 bed = sceneAt(uv);
	float depth = max(v_worldPos.y - mul(u_invView, vec4(bed, 1.0)).y, 0.0);
	// Refraction: the bed seen through the waves, bent by their slope, more the more water there is, never
	// pulling in something that stands in front of the water (the truck wading).
	vec2 bent = uv + wave.xy * 0.25 * clamp(depth * 0.5, 0.0, 1.0) / (1.0 + viewDist * 0.05);
	vec3 bentBed = sceneAt(bent);
	if (length(bentBed) > viewDist)
		bed = bentBed;
	else
		bent = uv;
	float path = max(length(bed) - viewDist, 0.0);
	float bedDepth = max(v_worldPos.y - mul(u_invView, vec4(bed, 1.0)).y, 0.0);
	// Beer-Lambert: red goes in a few metres, green and blue carry on (coastal water, ~10 m visibility), so
	// sand under a metre or two reads turquoise and deeper water deep blue-green. The bed is lit through the
	// water above it (down) and seen through the path; the water itself scatters the deep colour along the path.
	vec3 sigma = vec3(0.45, 0.09, 0.07);
	vec3 bedShare = exp(-sigma * (path + bedDepth));
	vec3 water = deep * (vec3_splat(1.0) - exp(-sigma * path)) + glow * smoothstep(0.3, 2.0, depth); // no crests to glow in the shallows
	vec3 seen = texture2DLod(s_hdr, bent, 0.0).rgb; // with its own air in front of it
	// The surf: white water on the shallows, lit as a matt surface.
	float foam = u_water.w > 0.5 ? surfFoam(mapPos.xz, depth, u_sea.w) : 0.0;
	vec3 foamLit = vec3(0.75, 0.78, 0.8) * (u_sunColor * max(u_sun.y, 0.0) * sun + ambientLight(vec3(0.0, 1.0, 0.0)));
	// The water's edge: the reflection fades out over the last few cm of water the view passes through, so it
	// meets the sand without a line.
	float edge = smoothstep(0.0, 0.3, min(path, 3.0 * depth));
	surface *= edge;
	water = mix(water * (1.0 - fresnel * edge) + surface, foamLit, foam);
	vec3 bedSeen = bedShare * (1.0 - fresnel * edge) * (1.0 - foam);
	// The air between: on the water's own light; the bed's came through it already.
	vec3 dir = -v;
	vec4 air = aerialAir(dir, dist);
	vec3 color = water * air.a + air.rgb * (vec3_splat(1.0) - bedSeen) + seen * bedSeen;
	color = mix(color, skyColor(dir), smoothstep(0.75 * u_far.x, u_far.x, dist));
	gl_FragColor = vec4(color, 1.0);
}
