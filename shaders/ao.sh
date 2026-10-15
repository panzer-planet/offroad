// Ambient occlusion (PLAN.md graphics 6; render.cpp, fs_aodepth, fs_ao, fs_aofilter): how much of the sky's and the
// ground's light gets into a spot past what stands round it, from the depth at half the screen's size. The
// lit shaders read last frame's result, reprojected, so it costs no depth prepass.
SAMPLER2D(s_ao, 13); // x: the AO (0 shut in .. 1 open), y: that pixel's depth from the eye (m)
uniform mat4 u_aoPrev; // the world (relative to this frame's origin) to the last frame's clip space
uniform vec4 u_ao;     // x: 1 when s_ao holds last frame's AO, else 0; y: +1 or -1, clip space's y to uv's

// The AO last frame found at worldPos, 1 where it saw nothing like it (off screen, newly in view).
float ambientOcclusion(vec3 worldPos)
{
	if (u_ao.x < 0.5)
		return 1.0;
	// One bilinear tap, not fs_aofilter's four depth-matched ones (every lit pixel pays it, under the foliage's
	// overdraw): across an edge its depth is a blend that matches neither side, so the edge goes without.
	vec4 prev = mul(u_aoPrev, vec4(worldPos, 1.0));
	vec2 ao = texture2DLod(s_ao, vec2(prev.x, prev.y * u_ao.y) / prev.w * 0.5 + 0.5, 0.0).rg;
	return mix(1.0, ao.x, max(1.0 - abs(ao.y - prev.w) / (0.05 * prev.w + 0.1), 0.0));
}
