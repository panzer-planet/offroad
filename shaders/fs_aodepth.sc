$input v_worldPos

#include <bgfx_shader.sh>

// Ambient occlusion, first (NOTES.md graphics 6): the scene's depth at half its size, as metres from the eye, for
// fs_ao's taps: a quarter of the texels to fetch from, and no reconstruction per tap.
SAMPLER2D(s_depth, 1);    // the scene's depth (reversed: 1 at the near plane, 0 the far)
uniform vec4 u_aoPass[4]; // as fs_ao
uniform mat4 u_aoMtx;     // clip space to view space

void main()
{
	vec2 uv = (floor(gl_FragCoord.xy) * 2.0 + 0.5) * u_aoPass[2].xy; // one screen pixel of the four, always the same
	float d = texture2DLod(s_depth, uv, 0.0).r;
	vec4 p = mul(u_aoMtx, vec4(uv.x * 2.0 - 1.0, (uv.y * 2.0 - 1.0) * u_aoPass[0].x, d * u_aoPass[0].y + u_aoPass[0].z, 1.0));
	gl_FragColor = vec4_splat(-p.z / p.w);
}
