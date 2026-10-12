// Shared by the lit shaders: one sun with cascaded shadow maps, a sky/ground hemisphere ambient and
// distance fog, all from the lighting state (render.h Lighting), set once a frame.
uniform vec4 u_light[10];
#define u_sun u_light[0]           // xyz: direction towards the key light (sun or moon); w: 1 with shadows, 0 without
#define u_sunColor u_light[1].xyz
#define u_sunGlow u_light[2]       // rgb: sky brightening round the key light, w: its falloff power
#define u_skyZenith u_light[3]     // w: star brightness
#define u_skyHorizon u_light[4]    // w: sun disc brightness
#define u_ambientSky u_light[5].xyz
#define u_ambientGround u_light[6].xyz
#define u_fog u_light[7]           // rgb: fog colour, w: density per metre
#define u_moon u_light[8]          // xyz: direction towards the moon, w: disc brightness
#define u_realSun u_light[9].xyz   // the sun itself (u_sun is the moon at night)
uniform vec4 u_spot[4];     // headlights: lamp xyz + strength, lamp xyz + cos outer, aim + cos inner,
                            // up + focus angle (rad; negative: low beam with its cut-off)
uniform mat4 u_lightMtx[3]; // world -> shadow texture space, per cascade
uniform vec4 u_cascade[3];  // x: cascade end (m from the eye), y: texel size (m), z: 1 / depth range (m), w: cascades
SAMPLER2DSHADOW(s_shadowMap0, 7); // stages 7-9: the terrain uses 0-6
SAMPLER2DSHADOW(s_shadowMap1, 8);
SAMPLER2DSHADOW(s_shadowMap2, 9);

// Four hardware-filtered taps, half a texel apart, in one cascade's map.
float shadowTaps(int cascade, vec3 uvz)
{
	float texel = 1.0 / 2048.0;
	float lit = 0.0;
	if (cascade == 0) {
		lit += shadow2D(s_shadowMap0, uvz + vec3(-0.5, -0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap0, uvz + vec3( 0.5, -0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap0, uvz + vec3(-0.5,  0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap0, uvz + vec3( 0.5,  0.5, 0.0) * texel);
	} else if (cascade == 1) {
		lit += shadow2D(s_shadowMap1, uvz + vec3(-0.5, -0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap1, uvz + vec3( 0.5, -0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap1, uvz + vec3(-0.5,  0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap1, uvz + vec3( 0.5,  0.5, 0.0) * texel);
	} else {
		lit += shadow2D(s_shadowMap2, uvz + vec3(-0.5, -0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap2, uvz + vec3( 0.5, -0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap2, uvz + vec3(-0.5,  0.5, 0.0) * texel);
		lit += shadow2D(s_shadowMap2, uvz + vec3( 0.5,  0.5, 0.0) * texel);
	}
	return lit * 0.25;
}

// 0 in shadow, 1 lit, in one cascade. The receiver is pushed along its normal by a texel or so
// and the depth bias grows with the slope towards the sun, both in that cascade's texel size, so
// a surface never shadows itself at grazing angles (the old fixed bias did, on steep slopes).
float cascadeVisibility(int cascade, vec3 worldPos, vec3 n, float ndotl)
{
	float texel = u_cascade[cascade].y;
	float sinTheta = sqrt(max(1.0 - ndotl * ndotl, 0.0));
	float tanTheta = min(sinTheta / max(ndotl, 0.05), 10.0);
	vec4 coord = mul(u_lightMtx[cascade], vec4(worldPos + n * (1.5 * texel * sinTheta + 0.02), 1.0));
	vec3 uvz = coord.xyz / coord.w;
	if (uvz.x <= 0.0 || uvz.x >= 1.0 || uvz.y <= 0.0 || uvz.y >= 1.0 || uvz.z >= 1.0)
		return 1.0;
	float bias = (0.03 + 2.0 * texel * tanTheta) * u_cascade[cascade].z;
	return shadowTaps(cascade, vec3(uvz.xy, uvz.z - bias));
}

// Picks the cascade by distance from the eye, blending into the next (or into daylight after the
// last) over the final 10 % of each, so no edge can follow the truck around.
float sunVisibility(vec3 worldPos, vec3 n)
{
	if (u_sun.w < 0.5)
		return 1.0;
	float ndotl = max(dot(n, u_sun.xyz), 0.0);
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	float d = length(worldPos - eye);
	int count = int(u_cascade[0].w);
	int cascade = 0;
	for (int i = 0; i < 2; ++i)
		if (i + 1 < count && d > u_cascade[i].x)
			cascade = i + 1;
	float end = u_cascade[cascade].x;
	if (d >= end)
		return 1.0;
	float lit = cascadeVisibility(cascade, worldPos, n, ndotl);
	float band = 0.1 * end;
	if (d > end - band) {
		float next = cascade + 1 < count ? cascadeVisibility(cascade + 1, worldPos, n, ndotl) : 1.0;
		lit = mix(lit, next, (d - (end - band)) / band);
	}
	return lit;
}

// Sky colours, also used by the sky dome (fs_sky) so the horizon and the fog match.
vec3 skyColor(vec3 dir)
{
	vec3 sky = mix(u_skyHorizon.rgb, u_skyZenith.rgb, pow(clamp(dir.y, 0.0, 1.0), 0.5));
	return sky + u_sunGlow.rgb * pow(max(dot(dir, u_sun.xyz), 0.0), u_sunGlow.w);
}

// Light from the two headlamps arriving at worldPos, before the surface's cosine: inverse square
// from each lamp, a soft cone round the aim, full only within the focus angle of the lamps' horizon
// and falling as (focus / angle)^2.5 beyond it (the ground near the truck gets little), and for the
// low beam a cut-off just above that horizon (in the truck's frame), so it lights the road, not
// the eyes of oncoming drivers.
// ponytail: no shadow map for them; whatever is in the beam is lit, even behind a rock.
vec3 headlightAt(vec3 worldPos, vec3 lamp, out vec3 l)
{
	vec3 toLamp = lamp - worldPos;
	float d2 = dot(toLamp, toLamp);
	l = toLamp * inversesqrt(d2);
	float cone = smoothstep(u_spot[1].w, u_spot[2].w, dot(-l, u_spot[2].xyz));
	float above = dot(-l, u_spot[3].xyz);
	float focus = abs(u_spot[3].w);
	cone *= min(pow(focus / max(abs(above), 0.001), 2.5), 1.0);
	if (u_spot[3].w < 0.0)
		cone *= 0.04 + 0.96 * smoothstep(0.012, -0.004, above);
	return vec3(1.0, 0.93, 0.8) * (u_spot[0].w * cone / (d2 + 1.0));
}

// Both lamps' light on a surface with normal n (diffuse); none when they're off.
vec3 headlights(vec3 n, vec3 worldPos)
{
	if (u_spot[0].w <= 0.0)
		return vec3_splat(0.0);
	vec3 l0, l1;
	vec3 a = headlightAt(worldPos, u_spot[0].xyz, l0);
	vec3 b = headlightAt(worldPos, u_spot[1].xyz, l1);
	return a * max(dot(n, l0), 0.0) + b * max(dot(n, l1), 0.0);
}

vec3 ambientLight(vec3 n)
{
	return mix(u_ambientGround, u_ambientSky, 0.5 + 0.5 * n.y);
}

// Distance fog towards the fog colour: hides far LOD and the map edge.
vec3 applyFog(vec3 color, vec3 worldPos)
{
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	return mix(color, u_fog.rgb, 1.0 - exp(-length(worldPos - eye) * u_fog.w));
}

// Glossy version for the truck: roughness and metalness from its textures. Blinn-Phong sun
// highlight plus a blurred sky reflection, both fading with roughness; metals tint their
// reflections and lose their diffuse.
vec3 shadeGlossy(vec3 albedo, vec3 n, vec3 worldPos, float roughness, float metallic)
{
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	vec3 v = normalize(eye - worldPos);
	if (dot(n, v) < 0.0)
		n = -n; // two-sided parts: light the side facing the camera
	float ndotl = max(dot(n, u_sun.xyz), 0.0);
	float visible = ndotl > 0.0 ? sunVisibility(worldPos, n) : 1.0;
	vec3 f0 = mix(vec3_splat(0.04), albedo, metallic);
	float fresnel = pow(1.0 - max(dot(n, v), 0.0), 5.0);
	vec3 reflectance = f0 + (vec3_splat(1.0) - f0) * fresnel * (1.0 - roughness);

	float r2 = max(roughness * roughness, 0.002);
	float shininess = clamp(2.0 / (r2 * r2) - 2.0, 1.0, 2048.0);
	vec3 h = normalize(u_sun.xyz + v);
	float highlight = pow(max(dot(n, h), 0.0), shininess) * (shininess + 8.0) / 25.0;
	vec3 sunLight = u_sunColor * ndotl * visible;
	vec3 specular = reflectance * (highlight * sunLight + skyColor(reflect(-v, n)) * (1.0 - roughness) * 0.6);
	vec3 color = albedo * (1.0 - metallic) * (sunLight + ambientLight(n) + headlights(n, worldPos)) + specular;
	return applyFog(color, worldPos);
}

vec3 shade(vec3 albedo, vec3 n, vec3 worldPos)
{
	// Warm sun plus sky/ground hemisphere ambient, so faces turned away from the sun still read.
	float ndotl = max(dot(n, u_sun.xyz), 0.0);
	vec3 sun = u_sunColor * ndotl * (ndotl > 0.0 ? sunVisibility(worldPos, n) : 1.0);
	return applyFog(albedo * (sun + ambientLight(n) + headlights(n, worldPos)), worldPos);
}
