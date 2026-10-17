$input v_worldPos

#include <bgfx_shader.sh>

// Bloom (NOTES.md graphics 4): the scene's float target halved down a chain of mips, then each mip's blur
// added back up into the one above it (Jimenez 2014, "Next generation post processing in Call of Duty"),
// so the tonemap gets the scene through a wide, soft glow (fs_tonemap mixes a little of it in).
SAMPLER2D(s_bloom, 0); // down: the level above (the scene for the first); up: the level below
uniform vec4 u_bloom;  // xy: the source's texel size, z: 1 down / 0 up, w: the exposure on the first down, else 0

vec4 tap(vec2 uv)
{
	return texture2DLod(s_bloom, uv, 0.0);
}

// The first down's taps weighted by 1 / (1 + luma) (Karis), so a lone bright texel (a glint on the sea, the
// sun's disc through leaves) can't flicker the glow in and out as it crosses texels.
vec3 karis(vec3 c, out float w)
{
	w = 1.0 / (1.0 + u_bloom.w * dot(c, vec3(0.2126, 0.7152, 0.0722)));
	return c * w;
}

void main()
{
	vec2 uv = gl_FragCoord.xy * u_viewTexel.xy, t = u_bloom.xy;
	vec3 c;
	if (u_bloom.z > 0.5) {
		// Down (dual filter): the 2x2 source texels under this one, and the four 2x2s at its corners.
		vec3 m = tap(uv).rgb, a = tap(uv + vec2(-t.x, -t.y)).rgb, b = tap(uv + vec2(t.x, -t.y)).rgb;
		vec3 d = tap(uv + vec2(-t.x, t.y)).rgb, e = tap(uv + t).rgb;
		if (u_bloom.w > 0.0) {
			float wm, wa, wb, wd, we;
			c = karis(m, wm) * 4.0 + karis(a, wa) + karis(b, wb) + karis(d, wd) + karis(e, we);
			c /= 4.0 * wm + wa + wb + wd + we;
		} else {
			c = (m * 4.0 + a + b + d + e) / 8.0;
		}
	} else {
		// Up: a 3x3 tent over the level below, added onto this one's own (blend state).
		c = tap(uv).rgb * 4.0;
		c += (tap(uv + vec2(-t.x, 0.0)).rgb + tap(uv + vec2(t.x, 0.0)).rgb + tap(uv + vec2(0.0, -t.y)).rgb
			+ tap(uv + vec2(0.0, t.y)).rgb) * 2.0;
		c += tap(uv - t).rgb + tap(uv + t).rgb + tap(uv + vec2(-t.x, t.y)).rgb + tap(uv + vec2(t.x, -t.y)).rgb;
		c /= 16.0;
	}
	gl_FragColor = vec4(c, 1.0);
}
