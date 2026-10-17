$input v_worldPos

#include <bgfx_shader.sh>

// Lens flare's light meter (NOTES.md graphics 4): the scene's mean over the sun's (or the moon's) disc, into one
// texel fs_tonemap reads. Whatever covers the disc (a hill, the truck, a cloud, the screen's edge) dims it as it
// dims the disc, so the flare fades as the sun goes behind things with no read back to the CPU, in any AA mode.
SAMPLER2D(s_hdr, 0);
uniform vec4 u_flare[3]; // [0] xy: the disc's centre (uv), z: the screen's width / height; [1] w: the disc's radius (uv's y)

void main()
{
	vec3 sum = vec3_splat(0.0);
	for (int i = 0; i < 16; ++i) {
		float r = sqrt((float(i) + 0.5) / 16.0) * u_flare[1].w, angle = float(i) * 2.39996323;
		vec2 at = u_flare[0].xy + vec2(cos(angle) / u_flare[0].z, sin(angle)) * r;
		if (at.x > 0.0 && at.x < 1.0 && at.y > 0.0 && at.y < 1.0)
			sum += texture2DLod(s_hdr, at, 0.0).rgb;
	}
	gl_FragColor = vec4(sum / 16.0, 1.0);
}
