$input v_worldPos

#include <bgfx_shader.sh>
#include "lighting.sh"
#include "atmosphere.sh"
#include "clouds.sh"

// The clouds into a float target fs_sky lays over the sky: the flat layer (Low) at a quarter of the
// screen's size, or the volumetric clouds (Medium up; Schneider 2015, Hillaire 2016) marched through the layer
// at half its size, each ray jittered a different way every frame and blended into last frame's (reprojected as if the clouds were infinitely far: they are km
// away, so the truck's motion hardly moves them), which smooths the jitter's noise out.
SAMPLER2D(s_cloudHistory, 3);
uniform vec4 u_cloudRay[7]; // [0-2]: the view ray at the screen's centre and per unit of clip x and y (w of [0]: 1 when
                            // texture v runs down the screen, -1 up); [3-5]: last frame's forward, right / tan, up / tan
                            // (w of [5]: the share of this frame's march kept, 1 without a history); [6]: the eye

#define kSteps 40
#define kSigma 0.06        // extinction per m at full density (cumulus: ~0.05; most of a cloud is at part density)
#define kNoiseSpan 2048.0  // m the 3D noise repeats over (a sixteenth of the weather map's span)
#define kDetail 4.0        // the erosion's copy of the noise is this much finer (512 m)

// Density 0..1 at p (relative to the origin), h of the way up the layer, after Nubis (Schneider 2015,
// 2017): the weather map's coverage (G) and how tall the cloud grows there (B) narrow with height into a
// threshold on the 3D noise's billowy base shape, which raises the turrets, eroded on the view ray by
// the noise's finer Worley. (Each weather cell as one smooth dome, the noise only roughening it, made rows
// of near-identical lampshades.)
float cloudDensity(vec3 p, float h, bool fine)
{
	vec4 map = texture2DLod(s_weather, (p.xz + u_clouds[0].xy) * u_clouds[1].z, 0.0);
	float c = clamp((map.g - 1.0 + u_clouds[0].z) / max(u_clouds[0].z, 0.01), 0.0, 1.0);
	// The top: a clump's core climbs higher than its fringe, flat puffs in some places, towers through
	// the layer in others. The coverage narrows towards it (round, lumpy tops) and, less, towards the base,
	// rounding its underside (a 3 % shelf left them sliced flat).
	float top = mix(0.1, 1.0, map.b) * c * sqrt(c);
	if (h >= top)
		return 0.0;
	float x = h / top;
	float cover = c * (1.0 - x * x) * smoothstep(0.0, min(0.12, 0.4 * top), h);
	vec3 q = (vec3(p.x + u_clouds[0].x, p.y, p.z + u_clouds[0].y) + vec3(0.4, 0.8, 0.2) * u_clouds[1].w) / kNoiseSpan;
	vec4 n = texture3DLod(s_cloudNoise, q, 0.0);
	float d = clamp((n.r - 0.9 + cover) * 1.5, 0.0, 1.0);
	if (fine && d > 0.0) {
		// Finer Worley, swirled a little by the coarse noise (a cheap stand-in for curl noise): billows
		// above (eaten between its cells), wisps at the base (eaten at them).
		vec4 e = texture3DLod(s_cloudNoise, q * kDetail + (n.gba - 0.5) * 0.2, 0.0);
		float detail = 0.625 * e.g + 0.25 * e.b + 0.125 * e.a;
		float erode = 0.6 * mix(detail, 1.0 - detail, clamp(h * 8.0, 0.0, 1.0));
		d = clamp((d - erode) / (1.0 - erode), 0.0, 1.0);
	}
	return d;
}

// Optical depth from p towards the key light, in steps growing to ~750 m.
float lightDepth(vec3 p)
{
	float od = 0.0, s = 0.0, ds = 40.0;
	for (int i = 0; i < 4; ++i) {
		vec3 q = p + u_sun.xyz * (s + 0.5 * ds);
		float h = (q.y - u_clouds[1].x) / (u_clouds[1].y - u_clouds[1].x);
		if (h > 1.0)
			break;
		od += cloudDensity(q, h, false) * ds;
		s += ds;
		ds *= 2.2;
	}
	return od * kSigma;
}

// The clouds along dir from below the layer: light (rgb, through the air) and transmittance (a).
vec4 march(vec3 eye, vec3 dir, float jitter)
{
	float base = u_clouds[1].x, top = u_clouds[1].y;
	if (eye.y >= base || dir.y < -0.02) // ponytail: seen from below only (no flying above the clouds)
		return vec4(0.0, 0.0, 0.0, 1.0);
	float t0 = toLayer(dir.y, base - eye.y);
	if (t0 > kCloudFar)
		return vec4(0.0, 0.0, 0.0, 1.0);
	float t1 = min(min(toLayer(dir.y, top - eye.y), t0 + 20000.0), kCloudFar);
	float dt = (t1 - t0) / float(kSteps), t = t0 + dt * jitter;
	vec3 ambientUp = ambientLight(vec3(0.0, 1.0, 0.0)), ambientDown = ambientLight(vec3(0.0, -1.0, 0.0));
	// The sky's glow round the sun's side of the horizon, lighting the clouds as a second, soft key light
	// from there: after sunset, when the layer is in the Earth's shadow (~18:00 on the Cape in October),
	// it's what still models them, pink on the glow's side and darker away, instead of a flat silhouette.
	// The ambient's up / down blend has no say in where round the horizon its light comes from.
	vec3 towards = normalize(vec3(u_sun.x, 0.0, u_sun.z) + vec3(0.0, 0.0, 1e-4));
	vec3 glow = max(ambientLight(towards) - ambientLight(-towards), 0.0) * 2.0;
	// Multiple scattering (Wrenninge 2013): octaves of ever weaker light, less extinguished and less
	// forward-scattered; the phase a forward lobe (the silver lining) and a little back-scatter. Three
	// octaves catch only part of what a km of cloud scatters, which left sunlit domes no brighter than the
	// sky and as grey as the bases under them, so the eye couldn't tell top from bottom; 2.5x brings a
	// sunlit top near a white surface in the sun (shade's albedo 1), the bases staying grey.
	float c = dot(dir, u_sun.xyz);
	float phase[3];
	for (int k = 0; k < 3; ++k) {
		float g = pow(0.5, float(k));
		phase[k] = mix(henyeyGreenstein(c, -0.2 * g), henyeyGreenstein(c, 0.8 * g), 0.6);
	}
	vec3 light = vec3_splat(0.0);
	float transmittance = 1.0, weight = 0.0, mean = 0.0;
	for (int i = 0; i < kSteps; ++i) {
		float y = eye.y + dir.y * t + kCurve * t * t; // over the curved ground
		float h = (y - base) / (top - base);
		vec3 p = vec3(eye.x + dir.x * t, y, eye.z + dir.z * t);
		float d = h >= 0.0 && h <= 1.0 ? cloudDensity(p, h, true) : 0.0;
		if (d > 0.0) {
			float od = lightDepth(p);
			float scatter = phase[0] * exp(-od) + 0.5 * phase[1] * exp(-0.5 * od) + 0.25 * phase[2] * exp(-0.25 * od);
			// The sun at the sample's own height: round sunset the tops keep it minutes after the bases lose it.
			// The sky's light reaches the base too, diffused down through the cloud, not just the ground's.
			vec3 source = (cloudSunLight(y) + glow) * (2.5 * kPi * scatter) + mix(ambientDown, ambientUp, 0.4 + 0.6 * h);
			float through = exp(-d * kSigma * dt);
			float share = transmittance * (1.0 - through);
			light += source * share; // energy-conserving (Hillaire 2016), single-scattering albedo 1
			weight += share;
			mean += share * t;
			transmittance *= through;
			if (transmittance < 0.02)
				break;
		}
		t += dt;
	}
	if (weight <= 0.0)
		return vec4(0.0, 0.0, 0.0, 1.0);
	return cloudThroughAir(dir, light, transmittance, mean / weight);
}

// The flat cloud layer (Low): the weather map where the ray meets a level a third of the way up
// the volumetric clouds' layer, its cells worn ragged by a finer copy of it; lit through to the sun as
// thick as the cells are there and towards it, silver-edged against it.
vec4 flatClouds(vec3 eye, vec3 dir)
{
	float y = mix(u_clouds[1].x, u_clouds[1].y, 0.3);
	if (eye.y > y || dir.y <= 0.0)
		return vec4(0.0, 0.0, 0.0, 1.0);
	float t = toLayer(dir.y, y - eye.y);
	vec2 xz = eye.xz + dir.xz * t;
	float w = cloudThickness(xz);
	if (w <= 0.0)
		return vec4(0.0, 0.0, 0.0, 1.0);
	float fine = texture2DLod(s_weather, (xz + u_clouds[0].xy) * u_clouds[1].z * 1.9 + vec2(0.37, 0.71), 0.0).r;
	float density = clamp(w * 1.6 - (1.0 - fine) * 0.6, 0.0, 1.0);
	float alpha = 1.0 - exp(-3.0 * density); // soft edges: they're drawn at a quarter of the screen's size
	vec2 towards = u_sun.xz * inversesqrt(max(dot(u_sun.xz, u_sun.xz), 1e-6));
	float shade = exp(-3.5 * (0.4 * density + 0.6 * cloudThickness(xz + towards * 400.0 * (1.0 - u_sun.y))));
	float c = dot(dir, u_sun.xyz);
	vec3 sun = cloudSunLight(y) * (0.5 * mix(0.3, 1.0, shade) + 4.0 * kPi * henyeyGreenstein(c, 0.7) * (1.0 - density) * shade);
	vec3 ambient = mix(ambientLight(vec3(0.0, -1.0, 0.0)), ambientLight(vec3(0.0, 1.0, 0.0)), 0.6) * (1.0 - 0.35 * density);
	return cloudThroughAir(dir, (sun + ambient) * alpha, 1.0 - alpha, t);
}

void main()
{
	vec2 clip = v_worldPos.xy;
	vec3 dir = normalize(u_cloudRay[0].xyz + clip.x * u_cloudRay[1].xyz + clip.y * u_cloudRay[2].xyz);
	if (u_clouds[0].w < 1.5) {
		gl_FragColor = flatClouds(u_cloudRay[6].xyz, dir);
		return;
	}
	// Interleaved gradient noise (Jimenez 2014), stepped by the golden ratio every frame.
	float jitter = fract(fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715)))) + 0.618034 * u_clouds[2].w);
	vec4 now = march(u_cloudRay[6].xyz, dir, jitter);
	float keep = u_cloudRay[5].w;
	float ahead = dot(dir, u_cloudRay[3].xyz);
	vec2 was = vec2(dot(dir, u_cloudRay[4].xyz), dot(dir, u_cloudRay[5].xyz)) / max(ahead, 1e-4);
	if (ahead <= 0.0 || abs(was.x) > 1.0 || abs(was.y) > 1.0)
		keep = 1.0;
	if (keep >= 1.0) { // no history (the first frame, or new targets: unwritten, maybe NaNs that a mix would keep)
		gl_FragColor = now;
		return;
	}
	vec4 history = texture2DLod(s_cloudHistory, vec2(0.5 + 0.5 * was.x, 0.5 - 0.5 * u_cloudRay[0].w * was.y), 0.0);
	gl_FragColor = mix(history, now, keep);
}
