// Ambient occlusion (NOTES.md graphics 6; render.cpp, fs_aodepth, fs_ao, fs_aofilter): how much of the sky's and the
// ground's light gets into a spot past what stands round it, from the depth at half the screen's size. The
// lit shaders read last frame's result, reprojected, so it costs no depth prepass.
SAMPLER2D(s_ao, 13); // x: the AO (0 shut in .. 1 open), y: that pixel's depth from the eye (m)
uniform mat4 u_aoPrev; // the world (relative to this frame's origin) to the last frame's clip space
uniform vec4 u_ao;     // x: 1 when s_ao holds last frame's AO, else 0; y: +1 or -1, clip space's y to uv's

// The truck's own motion (render.cpp bindAoMotion; set for fs_tex and fs_aofilter only): [2i] the world to object i's
// box (-1..1; w 2 if it's a wheel, round about x), [2i + 1] its box to the world last frame; info [0].x the objects,
// [1] a sphere round them.
uniform mat4 u_aoMotion[10];
uniform vec4 u_aoMotionInfo[2];

// Where worldPos was last frame if it's on the truck (in one of its boxes; the wheels first), else worldPos. x: 1 if it was.
vec4 aoMoved(vec3 worldPos)
{
	vec3 off = worldPos - u_aoMotionInfo[1].xyz;
	if (dot(off, off) > u_aoMotionInfo[1].w * u_aoMotionInfo[1].w)
		return vec4(worldPos, 0.0);
	for (int i = 0; i < 5; ++i) {
		if (float(i) >= u_aoMotionInfo[0].x)
			break;
		vec4 q = mul(u_aoMotion[2 * i], vec4(worldPos, 1.0));
		if (q.w > 1.5 ? abs(q.x) <= 1.0 && dot(q.yz, q.yz) <= 1.0 : max(max(abs(q.x), abs(q.y)), abs(q.z)) <= 1.0)
			return vec4(mul(u_aoMotion[2 * i + 1], vec4(q.xyz, 1.0)).xyz, 1.0);
	}
	return vec4(worldPos, 0.0);
}

// The AO last frame found at worldPos (where it was then: moved, for a point on the truck), 1 where it saw nothing
// like it (off screen, newly in view).
float ambientOcclusionAt(vec3 worldPos, vec3 then)
{
	if (u_ao.x < 0.5)
		return 1.0;
	vec4 prev = mul(u_aoPrev, vec4(then, 1.0));
	vec2 ao = texture2DLod(s_ao, vec2(prev.x, prev.y * u_ao.y) / prev.w * 0.5 + 0.5, 0.0).rg;
	return mix(1.0, ao.x, max(1.0 - abs(ao.y - prev.w) / (0.05 * prev.w + 0.1), 0.0));
}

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
