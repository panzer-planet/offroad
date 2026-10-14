$input v_worldPos

#include <bgfx_shader.sh>
#include "lighting.sh"

SAMPLER2D(s_cloudMap, 3); // the clouds (fs_clouds), at a half or a quarter of the screen's size

float hash3(vec3 p)
{
	return fract(sin(dot(p, vec3(127.1, 311.7, 74.7))) * 43758.5453);
}

void main()
{
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	vec3 dir = normalize(v_worldPos - eye);
	vec3 color = skyColor(dir);
	// The sun's disc (0.27 degree radius, soft edge) through the air (u_sunColor while it's the key light),
	// darker towards its limb (the Sun's limb darkening, 1 - 0.6 (1 - cos) of the angle into it).
	float across = sqrt(max(2.0 - 2.0 * dot(dir, u_realSun.xyz), 0.0)) / 0.0047;
	if (across < 1.0)
		color += u_sunColor * u_realSun.w * (0.4 + 0.6 * sqrt(1.0 - across * across)) * smoothstep(1.0, 0.9, across);
	// The moon (drawn 0.3 degree across the radius): a sphere lit from the sun's side, so it shows its
	// phase, with a little earthshine on the dark part.
	float moonCos = dot(dir, u_moon.xyz);
	if (moonCos > 0.99998 && u_moon.w > 0.0) {
		vec3 q = (dir - u_moon.xyz * moonCos) / 0.005236; // sin(0.3 degree)
		float r2 = dot(q, q);
		vec3 n = q - u_moon.xyz * sqrt(max(1.0 - r2, 0.0));
		float lit = smoothstep(-0.05, 0.1, dot(n, u_realSun.xyz));
		float edge = smoothstep(1.0, 0.85, r2);
		color = mix(color, color + vec3(0.95, 0.93, 0.88) * u_moon.w * (lit + 0.02), edge);
	}
	// Stars: one in a few hundred cells of a fine 3D grid, a soft point at a random spot in its cell,
	// fading into the haze near the horizon. ponytail: fixed to the world, they don't wheel round
	// the south celestial pole through the night.
	if (u_night.w > 0.0 && dir.y > 0.0) {
		vec3 p = dir * 400.0;
		vec3 cell = floor(p);
		float h = hash3(cell);
		vec3 at = cell + 0.25 + 0.5 * vec3(h, fract(h * 13.7), fract(h * 71.3));
		float star = step(0.993, fract(h * 197.3)) * smoothstep(0.35, 0.0, length(p - at));
		color += vec3(0.9, 0.95, 1.0) * star * u_night.w * (0.3 + 0.7 * fract(h * 31.1)) * smoothstep(0.0, 0.25, dir.y);
	}
	// The clouds over the sun, the moon and the stars, as far as they've faded in.
	if (u_clouds[0].w > 0.5) {
		vec4 cloud = texture2D(s_cloudMap, gl_FragCoord.xy * u_viewTexel.xy);
		color = color * mix(1.0, cloud.a, u_clouds[3].x) + cloud.rgb * u_clouds[3].x;
	}
	gl_FragColor = vec4(color, 1.0);
}
