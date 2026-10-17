$input v_worldPos

#include <bgfx_shader.sh>

// Motion blur (NOTES.md graphics 4), McGuire et al. 2012, "A reconstruction filter for plausible motion blur": the
// longest blur in each 16 px tile (mode 0) and of the 3 x 3 tiles round it (mode 1), then each pixel gathers along
// that and along its own blur (mode 2, half the taps each, Jimenez 2014), each tap weighted by whether it's in front
// and blurred over this pixel, or behind and seen through this pixel's own blur. So a fast thing smears out over
// a still background, and a still thing (the chased truck) stays sharp in front of a moving one. Between the
// TAA's resolve (and the depth of field) and the bloom.
SAMPLER2D(s_hdr, 0);      // mode 2: the scene (bilinear); modes 0, 1: fs_velocity's target, the tiles
SAMPLER2D(s_velocity, 1); // fs_velocity's target: the half blur (px), the distance (m)
SAMPLER2D(s_tiles, 2);    // the neighbourhoods' longest blur
uniform vec4 u_motionBlur; // x: mode, y: frame number (for the taps' jitter), zw: mode 0 the source's texel size, mode 2 the tiles'

float cone(float d, float v)
{
	return clamp(1.0 - d / v, 0.0, 1.0);
}

float cylinder(float d, float v)
{
	return 1.0 - smoothstep(0.95 * v, 1.05 * v, d);
}

void main()
{
	if (u_motionBlur.x < 1.5) {
		// The longest of the source's texels: a 16 x 16 tile's (every other texel of it), or the 3 x 3 tiles round this one.
		vec2 best = vec2_splat(0.0);
		float most = 0.0;
		if (u_motionBlur.x < 0.5) {
			for (int y = 0; y < 8; ++y)
				for (int x = 0; x < 8; ++x) {
					vec2 v = texture2DLod(s_hdr, (floor(gl_FragCoord.xy) * 16.0 + vec2(float(x), float(y)) * 2.0 + 0.5) * u_motionBlur.zw, 0.0).xy;
					if (dot(v, v) > most) {
						most = dot(v, v);
						best = v;
					}
				}
		} else {
			for (int y = -1; y <= 1; ++y)
				for (int x = -1; x <= 1; ++x) {
					vec2 v = texture2DLod(s_hdr, (gl_FragCoord.xy + vec2(float(x), float(y))) * u_viewTexel.xy, 0.0).xy;
					if (dot(v, v) > most) {
						most = dot(v, v);
						best = v;
					}
				}
		}
		gl_FragColor = vec4(best, 0.0, 1.0);
		return;
	}
	vec2 uv = gl_FragCoord.xy * u_viewTexel.xy;
	vec3 colour = texture2DLod(s_hdr, uv, 0.0).rgb;
	vec2 vn = texture2DLod(s_tiles, (floor(gl_FragCoord.xy / 16.0) + 0.5) * u_motionBlur.zw, 0.0).xy;
	float ln = length(vn);
	if (ln < 0.5) {
		gl_FragColor = vec4(colour, 1.0);
		return;
	}
	vec4 x0 = texture2DLod(s_velocity, uv, 0.0);
	float lx = max(length(x0.xy), 0.5);
	vec2 vx = lx > 0.75 ? x0.xy : vn; // its own blur's direction, the neighbourhood's if it has none
	float soft = max(0.05 * x0.z, 0.05);
	float weight = 1.0 / lx;
	vec3 sum = colour * weight;
	// Interleaved gradient noise (Jimenez) moves the taps along the line, so their steps show as a little grain.
	float jitter = fract(52.9829189 * fract(dot(gl_FragCoord.xy + 5.588238 * u_motionBlur.y, vec2(0.06711056, 0.00583715)))) - 0.5;
	const int kTaps = 14;
	for (int i = 0; i < kTaps; ++i) {
		float pair = floor(float(i) * 0.5); // float maths: fxc refuses integer divides
		float t = (pair + 0.5 + jitter * 0.5) / (float(kTaps) * 0.5) * (float(i) - 2.0 * pair == 0.0 ? 1.0 : -1.0);
		vec2 dir = float(i) - 4.0 * floor(float(i) * 0.25) < 2.0 ? vn : vx * (ln / max(length(vx), 1e-3)); // reach as far either way
		vec2 at = uv + dir * t * u_viewTexel.xy;
		float d = abs(t) * ln;
		vec4 y0 = texture2DLod(s_velocity, at, 0.0);
		float ly = max(length(y0.xy), 0.5);
		float front = clamp(1.0 - (y0.z - x0.z) / soft, 0.0, 1.0); // the tap is nearer
		float back = clamp(1.0 - (x0.z - y0.z) / soft, 0.0, 1.0);  // the tap is further
		float a = front * cone(d, ly) + back * cone(d, lx) + 2.0 * cylinder(d, ly) * cylinder(d, lx);
		sum += a * texture2DLod(s_hdr, at, 0.0).rgb;
		weight += a;
	}
	gl_FragColor = vec4(sum / weight, 1.0);
}
