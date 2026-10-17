$input v_worldPos

#include <bgfx_shader.sh>

// Ambient occlusion, raw (NOTES.md graphics 6): McGuire's scalable AO (2012) at half the screen's size, from
// fs_aodepth's depths. Six taps on a spiral round each pixel, a metre or so across in the world; each point
// nearer than that and above the surface shuts out some sky, falling to nothing at the radius, so the truck
// against far ground or the sky casts no halo. The spiral turns per pixel and per frame; fs_aofilter blurs and
// averages that out. x: the AO, y: the pixel's depth (m), which the filter and the lit shaders match against.
SAMPLER2D(s_depth, 1);    // here fs_aodepth's: m from the eye, point-sampled
uniform vec4 u_aoPass[4]; // [0] x: +1 or -1, uv's y to clip space's, y, z: depth to clip space's z (scale,
                          // offset), w: the frame (0-63); [1] x: the radius (m), y: screen pixels per m at
                          // 1 m, z: the history's weight (fs_aofilter); [2] xy: the screen's texel; [3] xy: the
                          // projection's offset (TAA's jitter), zw: 1 / its scale, for view rays

#define kTaps 6
#define kIntensity 2.5

// The point seen at a half-size pixel (whole numbers), in view space: its depth along the ray through the
// screen pixel fs_aodepth took it from.
vec3 viewAt(vec2 pixel)
{
	float z = texture2DLod(s_depth, (pixel + 0.5) * u_viewTexel.xy, 0.0).r;
	vec2 uv = (pixel * 2.0 + 0.5) * u_aoPass[2].xy;
	vec2 ndc = vec2(uv.x * 2.0 - 1.0, (uv.y * 2.0 - 1.0) * u_aoPass[0].x);
	return vec3((ndc + u_aoPass[3].xy) * u_aoPass[3].zw * z, -z);
}

void main()
{
	vec2 c = floor(gl_FragCoord.xy);
	vec3 p = viewAt(c);
	float depth = -p.z;
	// The surface's normal across the 2x2 quad (free; four more taps for a nearer-neighbour normal cost ~0.1 ms,
	// and the filter's blur hides the quads' edges).
	vec3 n = normalize(cross(dFdx(p), dFdy(p)));
	if (dot(n, p) > 0.0)
		n = -n; // towards the eye
	float radius = u_aoPass[1].x;
	float pixels = min(0.5 * radius * u_aoPass[1].y / depth, 40.0); // half-size; up close, a cap keeps the taps in the cache
	// Interleaved gradient noise (Jimenez), walked by the golden ratio per frame.
	float phi = 6.2831853 * fract(52.9829189 * fract(dot(c, vec2(0.06711056, 0.00583715))) + 0.618034 * u_aoPass[0].w);
	float r2 = radius * radius, sum = 0.0;
	for (int i = 0; i < kTaps; ++i) {
		float t = (float(i) + 0.5) / float(kTaps);
		float a = phi + t * 6.2831853 * 3.0; // three turns
		vec3 v = viewAt(floor(c + 0.5 + vec2(cos(a), sin(a)) * (t * pixels))) - p;
		float vv = dot(v, v), f = max(r2 - vv, 0.0);
		sum += f * f * f * max((dot(v, n) - 0.01 - 0.001 * depth) / (vv + 0.01), 0.0);
	}
	float ao = max(1.0 - sum * kIntensity * 5.0 / (r2 * r2 * r2 * float(kTaps)), 0.0);
	// Gone past a few hundred metres, where the radius is under a pixel; never on the sky.
	ao = mix(ao, 1.0, smoothstep(150.0, 300.0, depth));
	gl_FragColor = vec4(ao, min(depth, 60000.0), 0.0, 1.0);
}
