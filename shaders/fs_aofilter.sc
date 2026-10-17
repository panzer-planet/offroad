$input v_worldPos

#include <bgfx_shader.sh>
#include "ao.sh"

// Ambient occlusion, filtered (NOTES.md graphics 6): fs_ao's raw AO blurred over its 3x3 among the pixels at
// about its depth (so the blur stops at edges), then blended into the last frames' result found by the
// camera's motion (as TAA finds its history), so the spiral's per-pixel and per-frame turn averages away and
// TAA's jitter doesn't shimmer it. A history at another depth there (a disocclusion) isn't used.
SAMPLER2D(s_aoRaw, 0);  // fs_ao's output, point-sampled; s_ao (ao.sh) is the last frame's result
SAMPLER2D(s_depth, 1);
uniform vec4 u_aoPass[4]; // as fs_ao
uniform mat4 u_aoMtx;     // this frame's clip space to the world (relative to the origin)

// The AO at uv for a surface depth m from the eye: the four texels round uv, bilinear, each counted only as far
// as its depth agrees with this one, so an edge lends nothing across it (no halo round the truck against far
// ground, no light rim round a trunk). x: the AO, y: how much of it was found (0: nothing like this there).
vec2 aoAt(vec2 uv, float depth, vec2 size)
{
	vec2 p = uv * size - 0.5;
	vec2 f = fract(p), base = (floor(p) + 0.5) / size;
	float tolerance = 0.05 * depth + 0.1;
	float sum = 0.0, found = 0.0;
	for (int i = 0; i < 4; ++i) {
		float row = floor(float(i) * 0.5); // float maths: fxc refuses integer divides
		vec2 o = vec2(float(i) - 2.0 * row, row);
		vec2 t = texture2DLod(s_ao, base + o / size, 0.0).rg;
		vec2 w2 = mix(1.0 - f, f, o);
		float w = w2.x * w2.y * max(1.0 - abs(t.y - depth) / tolerance, 0.0);
		sum += t.x * w;
		found += w;
	}
	return vec2(found > 1e-4 ? sum / found : 1.0, found);
}

void main()
{
	vec2 uv = gl_FragCoord.xy * u_viewTexel.xy;
	float depth = texture2DLod(s_aoRaw, uv, 0.0).g;
	float tolerance = 0.05 * depth + 0.1;
	float sum = 0.0, weight = 0.0;
	for (int y = -1; y <= 1; ++y) {
		for (int x = -1; x <= 1; ++x) {
			vec2 t = texture2DLod(s_aoRaw, uv + vec2(float(x), float(y)) * u_viewTexel.xy, 0.0).rg;
			float w = max(1.0 - abs(t.y - depth) / tolerance, 0.0);
			sum += t.x * w;
			weight += w;
		}
	}
	float ao = sum / weight; // the centre always counts
	if (u_aoPass[1].z > 0.0) {
		vec2 at = (floor(gl_FragCoord.xy) * 2.0 + 0.5) * u_aoPass[2].xy; // fs_ao's screen pixel
		float d = texture2DLod(s_depth, at, 0.0).r;
		vec4 world = mul(u_aoMtx, vec4(at.x * 2.0 - 1.0, (at.y * 2.0 - 1.0) * u_aoPass[0].x, d * u_aoPass[0].y + u_aoPass[0].z, 1.0));
		// On the truck, its history is where that part was (its own motion); round it, the ground's AO changes as the
		// truck passes (its shade moves on with it), so the history counts for less there: at 0.9 the shade it left
		// trailed a row of wheel-arch ghosts behind it, along the road and onto its own sides.
		vec4 moved = aoMoved(world.xyz / world.w);
		vec3 off = world.xyz / world.w - u_aoMotionInfo[1].xyz;
		float reach = u_aoMotionInfo[1].w + 2.0 * u_aoPass[1].x;
		float keep = moved.w > 0.5 || u_aoMotionInfo[0].x < 0.5 || dot(off, off) > reach * reach ? 1.0 : 0.3;
		vec4 prev = mul(u_aoPrev, vec4(moved.xyz, 1.0));
		vec2 prevUv = vec2(prev.x, prev.y * u_aoPass[0].x) / prev.w * 0.5 + 0.5;
		if (prevUv.x > 0.0 && prevUv.x < 1.0 && prevUv.y > 0.0 && prevUv.y < 1.0) {
			vec2 h = aoAt(prevUv, prev.w, 1.0 / u_viewTexel.xy);
			ao = mix(ao, h.x, keep * u_aoPass[1].z * clamp(h.y * 2.0, 0.0, 1.0));
		}
	}
	gl_FragColor = vec4(ao, depth, 0.0, 1.0);
}
