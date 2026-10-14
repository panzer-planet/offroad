$input v_normal, v_worldPos, v_color0, v_color1, v_texcoord0, v_road

#include <bgfx_shader.sh>
#include "lighting.sh"
#include "grass.sh"

// Poly Haven ground textures (CC0), one per surface; see CREDITS.md. Stage 7 is the shadow map.
SAMPLER2D(s_grass, 0);
SAMPLER2D(s_earth, 1);
SAMPLER2D(s_rock, 2);
SAMPLER2D(s_sand, 3);
SAMPLER2D(s_mud, 4);
SAMPLER2D(s_gravel, 5);
uniform vec4 u_origin; // the floating origin (render.cpp): v_worldPos is relative to it
uniform vec4 u_sea;    // x: sea level (worldHeight's scale), y: 1 with a sea, z: half map size, w: time (s)

// The road paint, linear (sRGB 0.8, 0.8, 0.78 and 0.8, 0.6, 0.12).
#define kWhitePaint vec3(0.61, 0.61, 0.58)
#define kYellowPaint vec3(0.61, 0.325, 0.0094)

float hash(vec2 p)
{
	return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
}

float valueNoise(vec2 p)
{
	vec2 i = floor(p);
	vec2 f = fract(p);
	f = f * f * (3.0 - 2.0 * f);
	return mix(mix(hash(i), hash(i + vec2(1.0, 0.0)), f.x),
		mix(hash(i + vec2(0.0, 1.0)), hash(i + vec2(1.0, 1.0)), f.x), f.y);
}

// How much of a pixel fw wide, d from the middle of a strip w wide, the strip covers (a box filter).
float strip(float d, float w, float fw)
{
	return max(min(d + 0.5 * fw, 0.5 * w) - max(d - 0.5 * fw, -0.5 * w), 0.0) / fw;
}

// Dashes length long every period m along, filtered the same way; their mean once a pixel spans a period.
float dashes(float along, float period, float length, float fw)
{
	float p = mod(along, period) - 0.5 * length;
	p = p > 0.5 * period ? p - period : p;
	return mix(strip(p, length, fw), length / period, smoothstep(0.25 * period, 0.5 * period, fw));
}

void main()
{
	float sky = length(v_normal); // the share of the sky the hills leave this ground (terrain.cpp)
	vec3 n = v_normal / sky;
	// Textures by map position. ponytail: float, so ~1 mm steps 30 km out (fine at 1-2 m texture repeats);
	// per-period offsets from the CPU if a texture ever repeats at the mm scale.
	vec3 mapPos = v_worldPos + vec3(u_origin.x, 0.0, u_origin.z);
	vec2 xz = mapPos.xz;
	// Each texture at its real-world size, mixed with a 7x larger copy so tiling doesn't show far off.
	vec3 grass = mix(texture2D(s_grass, xz / 2.0).rgb, texture2D(s_grass, xz / 14.0).rgb, 0.4);
	vec3 earth = mix(texture2D(s_earth, xz / 2.0).rgb, texture2D(s_earth, xz / 14.0).rgb, 0.4);
	vec3 sand = mix(texture2D(s_sand, xz / 1.5).rgb, texture2D(s_sand, xz / 10.0).rgb, 0.4);
	vec3 mud = mix(texture2D(s_mud, xz / 1.3).rgb, texture2D(s_mud, xz / 9.0).rgb, 0.4);
	vec3 gravel = mix(texture2D(s_gravel, xz / 2.25).rgb, texture2D(s_gravel, xz / 15.0).rgb, 0.4);
	// Rock sits on steep slopes: project from all three axes so faces don't smear.
	vec3 axis = abs(n) / (abs(n).x + abs(n).y + abs(n).z);
	vec3 p = mapPos / 3.0;
	vec3 rock = texture2D(s_rock, p.zy).rgb * axis.x + texture2D(s_rock, p.xz).rgb * axis.y
		+ texture2D(s_rock, p.xy).rgb * axis.z;

	vec4 w0 = v_color0;
	vec4 w1 = v_color1;
	// Where the grass field grows, the grass texture takes the field's colour (its root mat, darker
	// than the lit blades), keeping the texture's detail: the far field reads as the same grass.
	float detail = dot(grass, vec3(0.3, 0.59, 0.11)) * 5.66; // over its mean, about
	grass = mix(grass, grassColor(grassGreen(w1.w)) * 0.33 * detail, w1.z * 0.85);
	// The ground without the roads (a pinch of earth where they cover it all).
	vec3 albedo = (grass * w0.x + earth * w0.y + rock * w0.z + sand * w0.w + mud * w1.x + gravel * w1.y + earth * 0.02)
		/ (w0.x + w0.y + w0.z + w0.w + w1.x + w1.y + 0.02);

	// Roads (PLAN.md roads stage 3), drawn here rather than as ribbons, so they follow every LOD and morph
	// without z-fighting and take the terrain's shadows: each vertex has its nearest road's frame (across,
	// along) and code, which interpolate exactly along a straight road, so its edges, lanes and markings
	// are crisp at any distance (box-filtered by the pixel's footprint, so they fade to their mean far
	// out instead of shimmering). Where a triangle spans two roads' frames (a junction, a link beside its
	// freeway, two carriageways whose surfaces overlap) the frame jumps: no markings there and the road's
	// extent is the blend weights'. Along's wrap (terrain.cpp) isn't a jump: the dashes there take their mean.
	float across = v_road.x, along = v_road.y, code = v_road.z;
	float fwX = max(fwidth(across), 1e-4), fwA = max(fwidth(along), 1e-4);
	float footprint = fwidth(xz.x) + fwidth(xz.y); // a unit-gradient frame changes no faster
	bool valid = code > 0.5 && fwidth(code) < 0.5 && fwX < 2.5 * footprint + 1e-3 && (fwA < 2.5 * footprint + 1e-3 || fwA > 1600.0);
	float roadW = min(v_texcoord0.x + v_texcoord0.y, 1.0), fwW = max(fwidth(roadW), 1e-3);
	float halfW = floor(code / 256.0) / 8.0;
	float roadMask = 0.0;
	vec3 marks = vec3_splat(0.0); // white and yellow lines' coverage, for the headlights' retroreflection
	// No frame (code 0: a proving ground's tarmac, terrain.cpp): plain asphalt, edged where the blurred
	// weight crosses a half (a pixel wide), not smeared over the blur's metres.
	if (roadW > 0.003 || (code > 0.5 && abs(across) < halfW + fwX)) {
		float style = mod(code, 256.0);
		float lanes = mod(style, 8.0), oneway = mod(floor(style / 8.0), 2.0), unpaved = floor(style / 16.0);
		roadMask = valid ? max(strip(across, 2.0 * halfW, fwX), smoothstep(0.75, 1.0, roadW))
			: code > 0.5 ? roadW : clamp((roadW - 0.5) / fwW + 0.5, 0.0, 1.0);
		float unpavedShare = valid ? unpaved : v_texcoord0.y / max(roadW, 1e-3);
		float lum1 = pow(dot(gravel, vec3(0.3, 0.59, 0.11)), 1.0 / 2.2); // as picked, on sRGB
		// Asphalt (SA's are mostly chip seal): the gravel's stone grain, grey, in blotches of wear and
		// patching; oil darkening down each lane's middle.
		float blotch = valueNoise(xz * 0.45) * 0.6 + valueNoise(xz * 1.7) * 0.4;
		vec3 asphalt = toLinear(vec3(0.22, 0.22, 0.23) * (0.3 + 1.4 * lum1) * (0.7 + 0.6 * blotch * blotch));
		float looseShare = 0.45;
		if (valid) {
			float lane = unpaved > 0.5 ? 2.75 : 3.5, width = lanes * 0.5 * lane;
			float inLane = mod(across + width, lane) - 0.5 * lane; // from the lane's middle
			asphalt *= 1.0 - 0.2 * (1.0 - smoothstep(0.15, 0.6, abs(inLane))) * step(abs(across), width);
			// Gravel: one pair of wheel tracks down the crown (everyone drives the middle), soft, fading out
			// once a pixel is wider than them.
			float tracks = (1.0 - smoothstep(0.12, 0.4, abs(abs(across) - 0.8))) * (1.0 - smoothstep(0.15, 0.5, fwX));
			looseShare = max(smoothstep(halfW - 1.2, halfW, abs(across)), 0.65 * (1.0 - tracks));
			// SA markings: a yellow edge line on the kerb side, white on a oneway's median side, white lane
			// lines (3 m in 12, a two-way road's centre 3 m in 9), a solid centre on four lanes and up.
			float wear = (0.75 + 0.25 * lum1) * (1.0 - unpaved) * v_road.w;
			float yellow = strip(across - (width - 0.1), 0.15, fwX);
			float edge2 = strip(across + (width - 0.1), 0.15, fwX);
			yellow += edge2 * (1.0 - oneway);
			float white = edge2 * oneway;
			for (int k = 1; k < 7; ++k) {
				if (float(k) >= lanes)
					break;
				float at = float(k) * lane - width;
				bool centre = oneway < 0.5 && abs(at) < 0.01;
				float solid = centre && lanes > 3.5 ? 1.0 : dashes(along, centre ? 9.0 : 12.0, 3.0, fwA);
				white += strip(across - at, 0.1, fwX) * solid;
			}
			marks = vec3(min(white, 1.0), min(yellow, 1.0), 0.0) * wear;
		}
		vec3 road = asphalt;
		if (unpavedShare > 0.0) {
			// Gravel roads: compacted tan in the wheel tracks, loose stones between them and along the edges.
			vec3 compacted = mix(earth, texture2D(s_gravel, xz / 1.1).rgb, 0.6) * vec3(1.28, 1.14, 0.96);
			road = mix(road, mix(compacted, gravel * vec3(0.89, 0.85, 0.79), looseShare), unpavedShare);
		}
		road = mix(road, kWhitePaint, marks.x);
		road = mix(road, kYellowPaint, marks.y);
		albedo = mix(albedo, road, roadMask);
		marks *= roadMask;
	}

	// Large, soft colour variation so the ground doesn't look printed; less on the roads.
	float patches = valueNoise(xz * 0.03) * 0.6 + valueNoise(xz * 0.11) * 0.4;
	float vary = mix(0.8 + 0.4 * patches, 0.9 + 0.2 * patches, roadMask);
	albedo *= vary * vary;

	// The shore: wet sand darker for a metre above the water, the swash's foam line rising and falling
	// on it, and the seabed fading into the sea's colour with depth (the water drawn over it is
	// partly see-through, fs_water).
	if (u_sea.y > 0.0) {
		float depth = u_sea.x - mapPos.y;
		float swash = 0.04 * sin(u_sea.w * 0.7 + dot(xz, vec2(0.031, 0.047))) + 0.02 * sin(u_sea.w * 1.9 + xz.x * 0.11);
		albedo *= mix(0.27, 1.0, smoothstep(-0.1, -1.0, depth - swash));
		float foam = smoothstep(0.07, 0.0, abs(depth - swash)) * smoothstep(0.3, 0.8, valueNoise(xz * vec2(0.6, 2.3) + u_sea.w * 0.3));
		albedo = mix(albedo, vec3(0.7, 0.75, 0.75), foam * step(-0.06, depth)); // at the water's edge, not up the dry sand
		if (depth > 0.0)
			albedo = mix(albedo * vec3(0.33, 0.7, 0.61), vec3(0.0001, 0.0014, 0.002), 1.0 - exp(-depth * 0.3));
	}

	// Road paint is retroreflective (glass beads): it sends the headlights back towards them.
	vec3 color = shade(albedo, n, v_worldPos, kGroundRetro, sky);
	if (marks.x + marks.y > 0.0)
		color += (kWhitePaint * marks.x + kYellowPaint * marks.y) * headlights(vec3(0.0, 1.0, 0.0), v_worldPos, kGroundRetro) * 2.0;
	gl_FragColor = vec4(color, 1.0);
}
