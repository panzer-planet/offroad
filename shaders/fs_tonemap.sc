$input v_worldPos

#include <bgfx_shader.sh>

// The scene's float target (linear light) to the screen: a little bloom mixed in, exposure (eye adaptation,
// set from the sky model), then a filmic curve: AgX's (Sobotka, as in Blender 4: log2 exposure into a sigmoid,
// Wrensch's polynomial fit), but on the brightest channel with the hue kept, as Khronos PBR Neutral does,
// and the colour run towards white as the curve compresses it (Neutral's path to white). Per channel, AgX
// greyed the noon sky (its shoulder squeezes blue and red together; the sky sits there, ~3 stops over the
// ground); this way the sky stays blue, the low sun's light warm, and a sunset's glare goes to white instead
// of clipping into flat orange. Then the screen's 2.2 encoding (the UI drawn after it is unchanged), and a
// little dither so the dark night sky doesn't band. sky_test has a CPU copy (tonemap there).
SAMPLER2D(s_hdr, 0);
SAMPLER2D(s_bloom, 1); // fs_bloom's top level: the scene blurred at every scale, summed
SAMPLER2D(s_flare, 2); // fs_flare's meter: the scene's mean over the sun's disc
uniform vec4 u_tonemap; // x: exposure, y: bloom share, z: 1 / bloom levels, w: sharpening (TAA's, else 0)
uniform vec4 u_flare[3]; // [0] xy: the sun on the screen (uv), z: width / height, w: 1 with a flare, else 0;
                         // [1] rgb: the flare's light; [2] x: 1 / the disc's mean uncovered, y: the star's turn

// Lens flare (NOTES.md graphics 4): what a camera's glass makes of the sun in the frame, as much as its disc shows
// (fs_flare's meter): ghosts, reflections between the lens's elements, strung along the line from the sun through
// the screen's centre, each a soft disc with a brighter rim in its coating's tint; a faint ring round the sun with
// the colours a little apart; and a six-point star (a six-bladed aperture's diffraction). Linear light, before the
// exposure, so it's as bright as the sun's light now. ponytail: no ghost is the aperture's hexagon, all round.
float ghost(vec2 uv, vec2 at, float radius)
{
	float d = length((uv - at) * vec2(u_flare[0].z, 1.0)) / radius;
	return smoothstep(1.0, 0.8, d) * (0.4 + 0.6 * d * d);
}

vec3 lensFlare(vec2 uv)
{
	vec3 meter = texture2DLod(s_flare, vec2_splat(0.5), 0.0).rgb;
	float shown = clamp(dot(meter, vec3(0.2126, 0.7152, 0.0722)) * u_flare[2].x, 0.0, 1.0);
	shown = smoothstep(0.03, 0.8, shown);
	vec2 sun = u_flare[0].xy, axis = vec2_splat(0.5) - sun;
	vec3 c = vec3(1.0, 0.55, 0.25) * 0.05 * ghost(uv, sun + axis * 0.55, 0.025)
		+ vec3(0.3, 0.9, 0.6) * 0.02 * ghost(uv, sun + axis * 1.2, 0.07)
		+ vec3(0.6, 0.45, 1.0) * 0.05 * ghost(uv, sun + axis * 1.5, 0.018)
		+ vec3(0.35, 0.6, 1.0) * 0.012 * ghost(uv, sun + axis * 1.85, 0.11)
		+ vec3(1.0, 0.8, 0.45) * 0.03 * ghost(uv, sun + axis * 2.3, 0.04)
		+ vec3(0.4, 0.9, 0.9) * 0.008 * ghost(uv, sun + axis * 2.8, 0.16);
	vec2 r = (uv - sun) * vec2(u_flare[0].z, 1.0);
	float dist = length(r), angle = atan2(r.y, r.x) - u_flare[2].y;
	vec3 ring = vec3(0.32, 0.31, 0.30);
	c += 0.012 * exp(-(dist - ring) * (dist - ring) * 2000.0);
	float star = pow(abs(cos(3.0 * angle)), 300.0) + 0.4 * pow(abs(cos(3.0 * angle + 1.5708)), 600.0);
	c += vec3_splat(star * 0.25 / (1.0 + dist * 60.0) * smoothstep(0.4, 0.0, dist));
	return c * u_flare[1].rgb * shown;
}

// AgX's curve: display value (2.2-encoded) for linear light x; 0.18 -> 0.5, 1 -> 0.79, 16 x mid grey -> 1.
float agxCurve(float x)
{
	float t = (clamp(log2(max(x, 1e-10)), -12.47393, 4.026069) + 12.47393) / 16.5;
	float t2 = t * t, t4 = t2 * t2;
	return max(15.5 * t4 * t2 - 40.14 * t4 * t + 31.96 * t4 - 6.868 * t2 * t + 0.4298 * t2 + 0.1191 * t - 0.00232, 0.0);
}

void main()
{
	vec2 uv = gl_FragCoord.xy * u_viewTexel.xy;
	vec3 c = texture2D(s_hdr, uv).rgb;
	if (u_tonemap.w > 0.0) {
		// TAA's resolve is a little soft: an unsharp mask from the four neighbours, held inside their range so
		// it can't ring round a bright edge. Here, after the history, so the sharpening never feeds back into it.
		vec2 t = u_viewTexel.xy;
		vec3 a = texture2D(s_hdr, uv - vec2(t.x, 0.0)).rgb, b = texture2D(s_hdr, uv + vec2(t.x, 0.0)).rgb;
		vec3 d = texture2D(s_hdr, uv - vec2(0.0, t.y)).rgb, e = texture2D(s_hdr, uv + vec2(0.0, t.y)).rgb;
		vec3 lo = min(min(min(a, b), min(d, e)), c), hi = max(max(max(a, b), max(d, e)), c);
		c = clamp(c + u_tonemap.w * (c - 0.25 * (a + b + d + e)), lo, hi);
	}
	c = mix(c, texture2D(s_bloom, uv).rgb * u_tonemap.z, u_tonemap.y);
	if (u_flare[0].w > 0.0)
		c += lensFlare(uv);
	c *= u_tonemap.x;
	float peak = max(max(c.r, c.g), c.b);
	float shown = pow(abs(agxCurve(peak)), 2.2);
	c *= shown / max(peak, 1e-10);
	c = mix(c, vec3_splat(shown), 1.0 - 1.0 / (0.15 * max(peak - shown, 0.0) + 1.0));
	float dither = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715)))) - 0.5;
	gl_FragColor = vec4(pow(abs(c), vec3_splat(1.0 / 2.2)) + dither / 255.0, 1.0);
}
