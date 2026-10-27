$input v_normal, v_worldPos, v_color0, v_color1, v_texcoord0, v_road, v_cavity

#include <bgfx_shader.sh>
#include "lighting.sh"
#include "grass.sh"
#include "sea.sh"

// Poly Haven ground textures (CC0), one per surface; see CREDITS.md. Stages 7-9 are the shadow cascades (lighting.sh).
SAMPLER2D(s_grass, 0);
SAMPLER2D(s_earth, 1);
SAMPLER2D(s_rock, 2);
SAMPLER2D(s_sand, 3);
SAMPLER2D(s_mud, 4);
SAMPLER2D(s_gravel, 5);
SAMPLER2D(s_noise, 6); // tiling value noise (render.cpp): r, g, b at 1/8, 1/32 and 1/64 of its width, a at 1/32
SAMPLER2D(s_rut, 15);  // rut depth, R16 unorm = 6.5535 m, 5 cm a texel, 2000 wide, wrapping (render.cpp rutUpload)
uniform vec4 u_rut;    // xy: the rut window's centre (map m), z: where it starts to fade, w: where it ends (0: no ruts)
uniform vec4 u_origin; // the floating origin (render.cpp): v_worldPos is relative to it
uniform vec4 u_sea;    // x: sea level (worldHeight's scale), y: 1 with a sea, z: half map size, w: time (s)
uniform vec4 u_rock;   // rgb: the mountains' rock seen whole, linear; w: its strata 0-1 (map.json, world.h WorldMap::rock)
uniform vec4 u_soil;   // rgb: the map's tint on the earth and gravel, linear (map.json "soil")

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

// rock.jpg's and gravel.jpg's linear means: the mountains take their grain over the map's own rock colour.
#define kRockMean vec3(0.184, 0.150, 0.113)
#define kGravelMean vec3(0.382, 0.256, 0.148)

// One octave of beds period m thick: each its own shade (-0.5..0.5), soft-edged, a dark line under each
// bed's overhang; gone once a pixel spans a few of them (so no shimmer far off).
float beds(float y, float period, float fy)
{
	float c = y / period;
	float i = floor(c), f = fract(c);
	float shade = mix(hash(vec2(i, period)), hash(vec2(i + 1.0, period)), smoothstep(0.85, 1.0, f)) - 0.5;
	shade -= 0.6 * smoothstep(0.8, 0.95, f) * (1.0 - smoothstep(0.95, 1.0, f));
	return shade * (1.0 - smoothstep(0.15, 0.5, fy / period));
}

// The mountains' rock at mapPos, facing n (NOTES.md graphics 5); ground: what grows on its ledges.
vec3 mountainRock(vec3 mapPos, vec3 n, vec3 ground)
{
	// Triplanar, sharpened so a cliff takes its side projections whole rather than a smear of all three.
	vec3 axis = pow(abs(n), vec3_splat(4.0));
	axis /= axis.x + axis.y + axis.z;
	vec3 p = mapPos / 3.0;
	vec3 grit = texture2D(s_rock, p.zy).rgb * axis.x + texture2D(s_rock, p.xz).rgb * axis.y
		+ texture2D(s_rock, p.xy).rgb * axis.z;
	// The map's rock (u_rock) with the grit's grain, so far faces show the Cape's grey sandstone or Sani's
	// basalt rather than the grit's pale mean; lichen-dark and fresh-pale reaches from 150 m cells down to 19.
	vec4 big = texture2D(s_noise, mapPos.xz / 1200.0);
	vec3 rock = u_rock.rgb * grit / kRockMean * mix(vec3(0.55, 0.55, 0.6), vec3(1.3, 1.22, 1.1), big.r * 0.5 + big.g * 0.3 + big.b * 0.2);
	float steep = smoothstep(0.97, 0.8, n.y);
	// Dark runoff streaks down the steep faces, ~4 m wide and tens long, by the faces' two side projections;
	// their mean once a pixel spans them.
	vec2 side = abs(n.xz) / (abs(n.x) + abs(n.z) + 1e-4);
	float streaks = texture2D(s_noise, vec2(mapPos.z / 128.0, mapPos.y / 1440.0)).g * side.x
		+ texture2D(s_noise, vec2(mapPos.x / 128.0 + 0.5, mapPos.y / 1440.0)).g * side.y;
	rock *= 1.0 - 0.45 * steep * mix(smoothstep(0.45, 0.85, streaks), 0.15, smoothstep(1.0, 3.0, length(fwidth(mapPos))));
	// Strata: flat-lying beds (Table Mountain sandstone), gently warped, 2-25 m thick, on the steep faces.
	float strata = u_rock.w * steep;
	if (strata > 0.0) {
		float y = mapPos.y + 40.0 * big.r + 5.0 * big.g;
		float fy = fwidth(y);
		float s = beds(y, 23.0, fy) * 1.2 + beds(y, 6.5, fy) + beds(y, 1.9, fy) * 0.6;
		rock *= exp2(strata * s);
	}
	// Clumps of the ground's cover where the rock lies back a little, so a face isn't bare from end to end.
	float cover = big.a * 0.6 + big.b * 0.4;
	return mix(rock, ground * 0.8, smoothstep(0.5, 0.7, cover) * smoothstep(0.6, 0.85, n.y));
}

void main()
{
	float sky = length(v_normal); // the share of the sky the hills leave this ground (terrain.cpp)
	vec3 n = v_normal / sky;
	// The 1 m relief's hollows (ruts, holes, runnels: terrain.cpp's cavity, + in a hollow) see less of the sky and
	// gather the finer, darker soil and the shade; its crests catch a little more light. So they read in flat light too.
	sky *= 1.0 - 0.6 * max(v_cavity, 0.0);
	// Textures by map position. ponytail: float, so ~1 mm steps 30 km out (fine at 1-2 m texture repeats);
	// per-period offsets from the CPU if a texture ever repeats at the mm scale.
	vec3 mapPos = v_worldPos + vec3(u_origin.x, 0.0, u_origin.z);
	vec2 xz = mapPos.xz;
	// Each texture at its real-world size, mixed with a 7x larger copy so tiling doesn't show far off.
	vec3 grass = mix(texture2D(s_grass, xz / 2.0).rgb, texture2D(s_grass, xz / 14.0).rgb, 0.4);
	vec3 earth = mix(texture2D(s_earth, xz / 2.0).rgb, texture2D(s_earth, xz / 14.0).rgb, 0.4);
	vec3 sand = mix(texture2D(s_sand, xz / 1.5).rgb, texture2D(s_sand, xz / 10.0).rgb, 0.4);
	vec3 mud = mix(texture2D(s_mud, xz / 1.3).rgb, texture2D(s_mud, xz / 9.0).rgb, 0.4);
	vec3 gravel = mix(texture2D(s_gravel, xz / 2.25).rgb, texture2D(s_gravel, xz / 15.0).rgb, 0.4) * u_soil.rgb;
	earth *= u_soil.rgb;
	vec4 w0 = v_color0;
	vec4 w1 = v_color1;
	// Where the grass field grows, the grass texture takes the field's colour (its root mat, darker
	// than the lit blades), keeping the texture's detail: the far field reads as the same grass.
	float detail = dot(grass, vec3(0.3, 0.59, 0.11)) * 5.66; // over its mean, about
	vec3 field = grassColor(grassGreen(w1.w));
	float lum = dot(mix(grass, field * 0.33 * detail, w1.z * 0.85), vec3(0.3, 0.59, 0.11));
	// The blades' hue, not half the texture's: low down the blades cover the ground and set the field's
	// colour, so any other hue under them shows as a ring where they thin out (even a sparse field covers
	// the ground seen low down). Brighter seen low down too, where it's the blades' lit sides, not the mat.
	float low = smoothstep(0.7, 1.0, 1.0 - abs(dot(normalize(mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz - v_worldPos), n)));
	grass = mix(grass, field * lum * (1.0 + 0.15 * low) / dot(field, vec3(0.3, 0.59, 0.11)), min(w1.z * 4.0, 1.0));
	// The mountains' rock on the steep faces.
	vec3 rock = w0.z > 0.0 ? mountainRock(mapPos, n, grass) : vec3_splat(0.0);
	// Scree is the same rock broken up: the gravel's grain in the rock's colour. Not on the
	// gentle ground (gravel patches) nor the roads, which keep the gravel as it is.
	vec3 scree = mix(gravel, u_rock.rgb * gravel / kGravelMean, smoothstep(0.97, 0.9, n.y));
	// Stones on the open ground: small patches of them in the dirt and grass, more on the rises (the 1 m relief's
	// crests): the gravel's grain in the earth's own colour, so they read as its stones, not paler ground. Hollows
	// instead gather silt: below.
	float hollow = max(v_cavity, 0.0), crest = max(-v_cavity, 0.0);
	float stony = clamp(0.05 + 0.35 * smoothstep(0.55, 0.8, valueNoise(xz * 0.7)) + 0.5 * crest - 0.6 * hollow, 0.0, 0.6);
	vec3 pebbles = texture2D(s_gravel, xz / 2.25).rgb;
	vec3 stones = pebbles / kGravelMean * texture2DLod(s_earth, vec2_splat(0.5), 16.0).rgb * u_soil.rgb;
	vec4 g0 = vec4(w0.x * (1.0 - stony), w0.y * (1.0 - stony), w0.z, w0.w);
	vec3 g1 = vec3(w1.x, w1.y, stony * (w0.x + w0.y));
	// Height blending: each texel's brightness over its texture's mean (the 1x1 mip) stands in for its height, so
	// where grounds meet the higher texels win: stones stand proud of the dust between them, and sand and silt
	// fill the gaps, not a cross-fade. A ground on its own is as it was; far off the mips flatten the heights to 1.
	vec3 kLum = vec3(0.2126, 0.7152, 0.0722);
	#define HEIGHT(c, s) clamp(dot(c, kLum) / max(dot(texture2DLod(s, vec2_splat(0.5), 16.0).rgb, kLum), 1e-3), 0.0, 2.0)
	float hGrass = HEIGHT(grass, s_grass), hEarth = HEIGHT(earth, s_earth), hRock = w0.z > 0.0 ? HEIGHT(rock, s_rock) : 1.0;
	float hSand = 0.6 * HEIGHT(sand, s_sand), hMud = 0.5 * HEIGHT(mud, s_mud), hScree = 1.2 * HEIGHT(scree, s_gravel); // sand and mud lie low
	float hStones = 1.3 * clamp(dot(pebbles, kLum) / dot(kGravelMean, kLum), 0.0, 2.0);
	const float kHeight = 0.35, kBand = 0.25; // how much a texel's height counts against its weight; the blend's depth
	vec4 a0 = g0 + kHeight * vec4(hGrass, hEarth, hRock, hSand);
	vec3 a1 = g1 + kHeight * vec3(hMud, hScree, hStones);
	float top = max(max(max(a0.x, a0.y), max(a0.z, a0.w)), max(max(a1.x, a1.y), a1.z)) - kBand;
	vec4 b0 = max(a0 - top, 0.0) * step(1e-4, g0);
	vec3 b1 = max(a1 - top, 0.0) * step(1e-4, g1);
	// The ground without the roads (a pinch of earth where they cover it all).
	vec3 albedo = (grass * b0.x + earth * b0.y + rock * b0.z + sand * b0.w + mud * b1.x + scree * b1.y + stones * b1.z + earth * 0.002)
		/ (b0.x + b0.y + b0.z + b0.w + b1.x + b1.y + b1.z + 0.002);
	// Silt in the hollows (ruts, holes, runnels): the earth's fine soil without its grain, the 14 m copy's smooth colour.
	albedo = mix(albedo, texture2D(s_earth, xz / 14.0).rgb * u_soil.rgb * 0.85, 0.6 * smoothstep(0.1, 0.6, hollow) * (w0.x + w0.y + w1.y));

	// Roads (NOTES.md roads stage 3), drawn here rather than as ribbons, so they follow every LOD and morph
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
	float halfW = mod(floor(code / 256.0), 128.0) / 8.0, urban = step(32768.0, code);
	float roadMask = 0.0;
	vec3 marks = vec3_splat(0.0); // white and yellow lines' coverage, for the headlights' retroreflection
	// No frame (code 0: a proving ground's tarmac, terrain.cpp): plain asphalt, edged where the blurred
	// weight crosses a half (a pixel wide), not smeared over the blur's metres.
	if (roadW > 0.003 || (code > 0.5 && abs(across) < halfW + fwX)) {
		float style = mod(code, 256.0);
		float lanes = mod(style, 8.0), oneway = mod(floor(style / 8.0), 2.0), unpaved = floor(style / 16.0);
		float painted = step(0.5, lanes); // town streets and yards: no lines (lanes 0)
		lanes = max(lanes, 2.0 - oneway);
		// Another road's surface (a ramp beside its freeway, the far side of a junction) is where the blurred weight
		// crosses a half: a pixel-wide edge there, as the frame's road has (a soft 0.75-1 ramp of it smeared a metre
		// or two of verge over the tarmac between a ramp and its freeway, a muddy streak up to the nose). Far off,
		// where the pixel spans the blur, the weight itself (its mean, and a narrow road on a coarse level).
		float other = mix(clamp((roadW - 0.55) / fwW + 0.5, 0.0, 1.0), roadW, smoothstep(1.0, 4.0, footprint));
		roadMask = valid ? max(strip(across, 2.0 * halfW, fwX), other) : other;
		// Gravel or tarmac by the blend weights (worldRoad's surface: the paved road's where two cover a junction), not
		// the frame's road, which near a minor road's mouth is that road's over the through road's tarmac; the frame's
		// only where the weights fade out (a narrow road on a coarse level).
		float unpavedShare = v_texcoord0.y / max(roadW, 1e-3);
		unpavedShare = valid ? mix(unpaved, unpavedShare, smoothstep(0.0, 0.1, roadW)) : unpavedShare;
		float lum1 = pow(abs(dot(gravel, vec3(0.3, 0.59, 0.11))), 1.0 / 2.2); // as picked, on sRGB
		// Asphalt (SA's are mostly chip seal): the gravel's stone grain, grey, fine and low in contrast (the texture at
		// two unrelated scales, so neither repeat shows from above), weathered a little lighter or darker over tens of
		// metres; in the lanes, patches and the wheel paths (below). It was the grain's 15 m copy in 2 m blotches of
		// wear squared: high-contrast mottling that read as camouflage from a few metres up.
		float grainA = pow(abs(dot(texture2D(s_gravel, xz / 2.25).rgb, vec3(0.3, 0.59, 0.11))), 1.0 / 2.2);
		float grainB = pow(abs(dot(texture2D(s_gravel, xz / 5.7 + vec2(0.37, 0.61)).rgb, vec3(0.3, 0.59, 0.11))), 1.0 / 2.2);
		float weather = valueNoise(xz * 0.045) * 0.6 + valueNoise(xz * 0.17 + 3.0) * 0.4;
		vec3 asphalt = toLinear(vec3(0.225, 0.225, 0.23) * (0.3 + 0.62 * (grainA + grainB)) * (0.88 + 0.24 * weather));
		float looseShare = 0.45;
		if (valid) {
			float lane = unpaved > 0.5 ? 2.75 : 3.5, width = lanes * 0.5 * lane;
			float inLane = mod(across + width, lane) - 0.5 * lane; // from the lane's middle
			// Oil down each lane's middle; the wheel paths either side of it darker (the chips worn smooth, the
			// binder come up), their mean once a pixel spans the lane. Patching: in some 6 m cells of a lane a
			// rectangle of newer (darker) or older (paler) seal, square to the road (box-filtered like the paint).
			float inside = step(abs(across), width);
			float wheel = (1.0 - smoothstep(0.2, 0.5, abs(abs(inLane) - 0.9))) * (1.0 - smoothstep(0.5, 2.0, fwX));
			asphalt *= 1.0 - (0.2 * (1.0 - smoothstep(0.15, 0.6, abs(inLane))) + 0.13 * wheel + 0.04 * smoothstep(0.5, 2.0, fwX)) * inside;
			vec2 cell = vec2(floor(along / 6.0), floor((across + width) / lane));
			float pick = hash(cell + vec2(0.37, 0.71));
			if (pick < 0.14 && unpaved < 0.5) {
				vec2 size = vec2(1.5, 0.8) + vec2(4.0, 1.8) * vec2(hash(cell + vec2(7.1, 0.3)), hash(cell + vec2(3.3, 5.9)));
				size.y = min(size.y, lane);
				vec2 mid = vec2(cell.x * 6.0 + 3.0 + (hash(cell + vec2(1.7, 2.9)) - 0.5) * (6.0 - size.x),
					(cell.y + 0.5) * lane - width + (hash(cell + vec2(4.1, 8.3)) - 0.5) * (lane - size.y));
				float seal = strip(along - mid.x, size.x, fwA) * strip(across - mid.y, size.y, fwX) * inside;
				asphalt *= mix(1.0, pick < 0.08 ? 0.82 : 1.12, seal);
			}
			// Gravel: one pair of wheel tracks down the crown (everyone drives the middle), soft, fading out
			// once a pixel is wider than them.
			float tracks = (1.0 - smoothstep(0.12, 0.4, abs(abs(across) - 0.8))) * (1.0 - smoothstep(0.15, 0.5, fwX));
			looseShare = max(smoothstep(halfW - 1.2, halfW, abs(across)), 0.65 * (1.0 - tracks));
			// A single lane of dirt (a farm track, a yard): just the two ruts worn bare, the veld between and
			// beside them; their mean once a pixel is wider than a rut.
			if (unpaved > 0.5 && lanes < 1.5 && oneway < 0.5) {
				float ruts = 1.0 - smoothstep(0.2, 0.45, abs(abs(across) - 0.8));
				roadMask *= 0.3 + 0.7 * mix(ruts, 0.5, smoothstep(0.15, 0.5, fwX));
				looseShare *= 0.5;
			}
			// SA markings: a yellow edge line on the kerb side, white on a oneway's median side (rural roads and
			// freeways: none built up), white lane lines (3 m in 12, a two-way road's centre 3 m in 9), a solid
			// centre on four lanes and up; from the junction mouths on (along is from them), or from the stop line.
			// That's across the lanes coming to the mouth: solid, or dashes for a give way.
			float wear = (0.75 + 0.25 * lum1) * (1.0 - unpaved);
			float stop = floor(v_road.w + 0.5);
			float lines = painted * clamp((along - (stop > 0.5 ? 0.3 : 0.0)) / fwA + 0.5, 0.0, 1.0);
			float yellow = strip(across - (width - 0.1), 0.15, fwX);
			float edge2 = strip(across + (width - 0.1), 0.15, fwX);
			yellow += edge2 * (1.0 - oneway);
			float white = edge2 * oneway;
			yellow *= lines * (1.0 - urban);
			white *= lines * (1.0 - urban);
			for (int k = 1; k < 7; ++k) {
				if (float(k) >= lanes)
					break;
				float at = float(k) * lane - width;
				bool centre = oneway < 0.5 && abs(at) < 0.01;
				float solid = centre && lanes > 3.5 ? 1.0 : dashes(along, centre ? 9.0 : 12.0, 3.0, fwA);
				white += strip(across - at, 0.1, fwX) * solid * lines;
			}
			if (stop > 0.5) {
				float side = mod(stop, 2.0) > 0.5 ? 1.0 : -1.0; // codes 1, 3 kerb side +; 2, 4 -
				float lo = oneway > 0.5 || side > 0.0 ? -width * oneway : -width, hi = oneway > 0.5 || side > 0.0 ? width : 0.0;
				float span = strip(across - 0.5 * (lo + hi), hi - lo, fwX) * (stop > 2.5 ? dashes(across - lo, 0.9, 0.6, fwX) : 1.0);
				white += strip(along - 0.3, 0.5, fwA) * span;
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
	albedo *= (1.0 - 0.45 * hollow) * (1.0 + 0.12 * crest);

	// Ruts (rut.h): a normal from the depth's gradient at one texel, and the floor darker and wetter with depth.
	if (u_rut.w > 0.0) {
		float fade = 1.0 - smoothstep(u_rut.z, u_rut.w, max(abs(xz.x - u_rut.x), abs(xz.y - u_rut.y)));
		if (fade > 0.0) {
			vec2 uv = (xz - u_rut.xy) / 100.0 + fract(u_rut.xy / 100.0), texel = vec2(0.0005, 0.0005); // 2000 texels of 5 cm; small near the window
			// Four bilinear taps a texel off diagonally: a tent over 4 x 4 cells, so the cells' staircase on a
			// diagonal rut edge blurs out; the gradient from the same taps.
			float a = texture2D(s_rut, uv - texel).r, b = texture2D(s_rut, uv + vec2(texel.x, -texel.y)).r;
			float c = texture2D(s_rut, uv + vec2(-texel.x, texel.y)).r, e = texture2D(s_rut, uv + texel).r;
			float d = (a + b + c + e) * 0.25 * 6.5535;
			vec2 grad = vec2(b + e - a - c, c + e - a - b) * (0.5 * 6.5535 / 0.1);
			n = normalize(n + fade * vec3(grad.x, 0.0, grad.y));
			albedo *= mix(1.0, 0.45, fade * smoothstep(0.02, 0.15, d));
		}
	}

	// The shore (sea.sh): wet sand darker up to the swash's highest, the swash's sheet of water running up it
	// and draining back, its foam at the front. Without the scene's copies (MSAA: the water drawn over it is
	// partly see-through, fs_water) the seabed fades into the sea's colour with depth and carries the surf;
	// with them (u_sea.y 2) the water does both.
	float sheet = 0.0;
	float depth = u_sea.x - mapPos.y;
	if (u_sea.y > 0.0 && depth > -0.6) {
		albedo *= mix(0.3, 1.0, smoothstep(0.2, 0.6, -depth));
		if (depth < 0.05) { // the swash's reach (under 0.4 m) and the water's edge
			float reach = swashReach(xz, u_sea.w);
			sheet = smoothstep(reach + 0.01, reach - 0.02, -depth);
			albedo *= 1.0 - 0.25 * sheet;
			float lace = seaLace(xz * 0.6 + 1.5 * seaLace(xz * 0.07));
			float bubbles = seaLace(xz * 1.7 + 4.0 * lace);
			float front = smoothstep(0.025, 0.0, abs(-depth - reach)) * smoothstep(0.02, 0.1, reach) * smoothstep(0.4, 0.5, bubbles);
			albedo = mix(albedo, vec3(0.7, 0.75, 0.75), max(front, 0.7 * sheet * smoothstep(0.62, 0.68, bubbles)));
		}
		if (depth > 0.0 && u_sea.y < 1.5) {
			albedo = mix(albedo, vec3(0.7, 0.75, 0.75), surfFoam(xz, depth, u_sea.w));
			albedo = mix(albedo * vec3(0.33, 0.7, 0.61), vec3(0.0001, 0.0014, 0.002), 1.0 - exp(-depth * 0.3));
		}
	}
	// Road paint is retroreflective (glass beads): it sends the headlights back towards them.
	vec3 color = shade(albedo, n, v_worldPos, kGroundRetro, sky);
	if (sheet > 0.0) {
		// The swash's sheet mirrors the sky. ponytail: no air in front of it (it's only seen near).
		vec3 v = normalize(mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz - v_worldPos);
		color += sheet * (0.02 + 0.98 * pow(abs(1.0 - max(v.y, 0.0)), 5.0)) * skyColor(reflect(-v, vec3(0.0, 1.0, 0.0)));
	}
	if (marks.x + marks.y > 0.0)
		color += (kWhitePaint * marks.x + kYellowPaint * marks.y) * headlights(vec3(0.0, 1.0, 0.0), v_worldPos, kGroundRetro) * 2.0;
	gl_FragColor = vec4(color, 1.0);
}
