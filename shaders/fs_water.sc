$input v_worldPos

#include <bgfx_shader.sh>
#include "lighting.sh"

uniform vec4 u_origin; // the floating origin (render.cpp): v_worldPos is relative to it
uniform vec4 u_sea;    // x: sea level (worldHeight's scale), y: 1 with a sea, z: half the map size (m), w: time (s)

// Slope of a few deep-water waves (Airy: speed from the wavelength), each faded out where it is
// finer than a pixel can show, so the far sea doesn't sparkle.
vec2 waveSlope(vec2 p, float t, float dist)
{
	vec2 slope = vec2(0.0, 0.0);
	// direction (unit-ish), wavelength m, steepness (amplitude x wavenumber)
	vec4 waves[7];
	waves[0] = vec4(0.8, 0.6, 11.0, 0.05);
	waves[1] = vec4(0.5, -0.87, 6.7, 0.045);
	waves[2] = vec4(-0.3, 0.95, 4.3, 0.04);
	waves[3] = vec4(0.97, -0.24, 2.9, 0.04);
	waves[4] = vec4(-0.7, -0.71, 1.9, 0.035);
	waves[5] = vec4(0.17, 0.98, 1.3, 0.03);
	waves[6] = vec4(-0.92, 0.39, 0.8, 0.03);
	// Patches of rougher and calmer water tens of metres across, so the pattern doesn't read as stripes.
	float rough = 0.6 + 0.4 * sin(p.x * 0.021 + t * 0.05) * sin(p.y * 0.017 - t * 0.04);
	for (int i = 0; i < 7; ++i) {
		float k = 6.2831853 / waves[i].z;
		float phase = dot(waves[i].xy, p) * k - sqrt(9.81 * k) * t;
		float fade = clamp(waves[i].z * 12.0 / dist - 0.5, 0.0, 1.0);
		slope += waves[i].xy * waves[i].w * cos(phase) * fade * rough;
	}
	return slope;
}

void main()
{
	vec3 mapPos = v_worldPos + vec3(u_origin.x, 0.0, u_origin.z);
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	vec3 toEye = eye - v_worldPos;
	float dist = length(toEye);
	vec3 v = toEye / dist;
	vec2 slope = waveSlope(mapPos.xz, u_sea.w, dist);
	vec3 n = normalize(vec3(-slope.x, 1.0, -slope.y));
	// Fresnel (water's f0 ~0.02): the sky in the glancing distance, into the water close below.
	float fresnel = 0.02 + 0.98 * pow(1.0 - max(dot(n, v), 0.0), 5.0);
	vec3 r = reflect(-v, n);
	r.y = abs(r.y); // a wave can't reflect the ground under the horizon; mirror it up
	vec3 sky = skyColor(r);
	// The water's own colour: light scattered back up from the deep, lit by sun and sky.
	vec3 deep = vec3(0.0001, 0.002, 0.0039) * // (0.015, 0.06, 0.08) on the old gamma-space screen
		(u_sunColor * max(u_sun.y, 0.0) + ambientLight(vec3(0.0, 1.0, 0.0)));
	vec3 h = normalize(u_sun.xyz + v);
	float glint = pow(max(dot(n, h), 0.0), 400.0) * 60.0 * step(0.0, u_sun.y);
	vec3 color = mix(deep, sky, fresnel) + u_sunColor * glint * fresnel + headlights(n, v_worldPos, 0.0) * 0.15;
	// See-through near the shore (alpha to coverage; the seabed is tinted by depth in fs_terrain), solid where
	// the glance makes it a mirror, and past the map's edge, where there's no seabed.
	float alpha = mix(0.6, 1.0, fresnel);
	if (max(abs(mapPos.x), abs(mapPos.z)) > u_sea.z)
		alpha = 1.0;
	gl_FragColor = vec4(aerialPerspective(color, v_worldPos), alpha);
}
