$input v_worldPos

#include <bgfx_shader.sh>

// Temporal anti-aliasing (NOTES.md graphics 4): the scene, drawn each frame a sub-pixel off (render.cpp jitters
// the projection along a Halton sequence), blended into what the last frames saw at the same spot, so edges,
// grass blades, thin branches and glints average over 8 sample positions instead of flickering between pixels.
// The history is found by the camera's motion (this pixel's depth back through last frame's view), the truck's
// body and wheels by their own (render.cpp motionMatrices, as fs_velocity: a chase camera moves with the truck,
// so by the camera's motion alone its history was the road it passed, clipped into a blur), and is clipped to the colours round the pixel now (Salvi's variance box in YCoCg, Playdead's clip towards its
// centre), so whatever moved on its own (the truck, its wheels, swaying grass, dust) can't leave a trail.
// Blended in HDR before the bloom and the tonemap, each colour weighted down by its brightness first (Karis),
// so a lone glint can't burn into the history.
SAMPLER2D(s_hdr, 0);     // this frame, point-sampled
SAMPLER2D(s_depth, 1);   // its depth (reversed: 1 at the near plane, 0 the far)
SAMPLER2D(s_history, 2); // the last frame's result, bilinear
uniform vec4 u_taa[3];   // [0] x: the history's weight (0: none, after a cut), y: +1 or -1, uv's y to clip space's,
                         // z, w: depth to clip space's z (scale, offset); [1] x: the exposure, y: objects;
                         // [2] a sphere round them (centre, radius)
uniform mat4 u_taaMtx[12]; // [0] this frame's clip space (unjittered) to the world, [1] the world to last frame's clip
                           // space, [2 + 2i] the world to object i's box (-1..1; w out 2 if it's round about x, a
                           // wheel), [3 + 2i] its box to the world last frame
uniform mat4 u_taaThen[5]; // the world to object i's box last frame (w out as above)

// Inside a box (-1..1), or a wheel's cylinder round x.
bool inBox(vec4 q)
{
	return q.w > 1.5 ? abs(q.x) <= 1.0 && dot(q.yz, q.yz) <= 1.0 : max(max(abs(q.x), abs(q.y)), abs(q.z)) <= 1.0;
}

vec3 toYCoCg(vec3 c)
{
	return vec3(dot(c, vec3(0.25, 0.5, 0.25)), dot(c, vec3(0.5, 0.0, -0.5)), dot(c, vec3(-0.25, 0.5, -0.25)));
}

vec3 fromYCoCg(vec3 c)
{
	return vec3(c.x + c.y - c.z, c.x + c.z, c.x - c.y - c.z);
}

// Light to the weighted space and back: c / (1 + luma), luma as the screen will show it (after the exposure).
vec3 compress(vec3 c)
{
	return c / (1.0 + u_taa[1].x * dot(c, vec3(0.25, 0.5, 0.25)));
}

vec3 expand(vec3 c)
{
	return c / max(1.0 - u_taa[1].x * dot(c, vec3(0.25, 0.5, 0.25)), 1e-3);
}

// The history at uv through a Catmull-Rom filter in 5 bilinear taps (Jimenez), so following the camera
// doesn't blur it a little more every frame as plain bilinear would.
vec3 history(vec2 uv)
{
	vec2 texel = u_viewTexel.xy;
	vec2 p = uv / texel, c = floor(p - 0.5) + 0.5, f = p - c;
	vec2 w0 = f * (-0.5 + f * (1.0 - 0.5 * f)), w1 = 1.0 + f * f * (-2.5 + 1.5 * f);
	vec2 w2 = f * (0.5 + f * (2.0 - 1.5 * f)), w3 = f * f * (-0.5 + 0.5 * f);
	vec2 w12 = w1 + w2;
	vec2 t0 = (c - 1.0) * texel, t3 = (c + 2.0) * texel, t12 = (c + w2 / w12) * texel;
	vec3 sum = texture2DLod(s_history, vec2(t12.x, t0.y), 0.0).rgb * (w12.x * w0.y)
		+ texture2DLod(s_history, vec2(t0.x, t12.y), 0.0).rgb * (w0.x * w12.y)
		+ texture2DLod(s_history, t12, 0.0).rgb * (w12.x * w12.y)
		+ texture2DLod(s_history, vec2(t3.x, t12.y), 0.0).rgb * (w3.x * w12.y)
		+ texture2DLod(s_history, vec2(t12.x, t3.y), 0.0).rgb * (w12.x * w3.y);
	float weight = w12.x * w0.y + w0.x * w12.y + w12.x * w12.y + w3.x * w12.y + w12.x * w3.y;
	return max(sum / weight, vec3_splat(0.0));
}

void main()
{
	vec2 uv = gl_FragCoord.xy * u_viewTexel.xy;
	// The 3x3 round the pixel: its colours' mean and spread, and the nearest depth (of five), so an
	// edge is moved with whatever is in front of it there.
	vec3 centre = vec3_splat(0.0), m1 = vec3_splat(0.0), m2 = vec3_splat(0.0);
	float depth = 0.0;
	for (int y = -1; y <= 1; ++y) {
		for (int x = -1; x <= 1; ++x) {
			vec2 at = uv + vec2(float(x), float(y)) * u_viewTexel.xy;
			vec3 c = toYCoCg(compress(texture2DLod(s_hdr, at, 0.0).rgb));
			if (x == 0 && y == 0)
				centre = c;
			m1 += c;
			m2 += c * c;
			if ((x != 0 && y != 0) || x == y)
				depth = max(depth, texture2DLod(s_depth, at, 0.0).r); // the centre and corners: an X catches any edge
		}
	}
	vec3 result = centre;
	if (u_taa[0].x > 0.0) {
		vec4 p = mul(u_taaMtx[0], vec4(uv.x * 2.0 - 1.0, (uv.y * 2.0 - 1.0) * u_taa[0].y, depth * u_taa[0].z + u_taa[0].w, 1.0));
		vec3 world = p.xyz / p.w, off = world - u_taa[2].xyz;
		bool moving = false, uncovered = false;
		for (int i = 0; i < 5; ++i) {
			if (float(i) >= u_taa[1].y || dot(off, off) > u_taa[2].w * u_taa[2].w)
				break;
			vec4 q = mul(u_taaMtx[2 + 2 * i], vec4(world, 1.0));
			if (inBox(q)) {
				world = mul(u_taaMtx[3 + 2 * i], vec4(q.xyz, 1.0)).xyz;
				moving = true;
				break;
			}
		}
		// Ground the truck just uncovered (a point that was inside it last frame): its history there is the truck, which
		// on dark tarmac the clip lets through, so the wheels and sills left a row of ghost copies behind them.
		for (int j = 0; j < 5; ++j) { // j: fxc takes a second i for the loop above's
			if (moving || float(j) >= u_taa[1].y || dot(off, off) > u_taa[2].w * u_taa[2].w)
				break;
			uncovered = uncovered || inBox(mul(u_taaThen[j], vec4(world, 1.0)));
		}
		vec4 prev = mul(u_taaMtx[1], vec4(world, 1.0));
		vec2 prevUv = vec2(prev.x, prev.y * u_taa[0].y) / prev.w * 0.5 + 0.5;
		if (prevUv.x > 0.0 && prevUv.x < 1.0 && prevUv.y > 0.0 && prevUv.y < 1.0) {
			vec3 mean = m1 / 9.0, sigma = sqrt(max(m2 / 9.0 - mean * mean, vec3_splat(0.0)));
			vec3 extent = 1.25 * sigma + 1e-4;
			vec3 h = toYCoCg(compress(history(prevUv)));
			// Clipped onto the box along the line to its centre; how far outside it was says the history saw
			// something else here (a disocclusion, a moving thing), so it then counts for less.
			vec3 off = (h - mean) / extent;
			float outside = max(max(abs(off.x), abs(off.y)), abs(off.z));
			if (outside > 1.0)
				h = mean + (h - mean) / outside;
			float feedback = uncovered ? 0.0 : u_taa[0].x * mix(1.0, 0.6, clamp(outside - 1.0, 0.0, 1.0));
			result = mix(centre, h, feedback);
		}
	}
	gl_FragColor = vec4(expand(fromYCoCg(result)), 1.0);
}
