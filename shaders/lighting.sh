// Shared by the lit shaders: one sun with a shadow map, a sky/ground hemisphere ambient and distance fog.
uniform vec4 u_sun;      // xyz: direction towards the sun; w: 1 with shadows, 0 without
uniform vec4 u_fog;      // x: fog density per metre (graphics setting)
uniform mat4 u_lightMtx; // world -> shadow map texture space
SAMPLER2DSHADOW(s_shadowMap, 7); // stage 7: the terrain uses 0-6

// 0 in shadow, 1 lit. Four hardware-filtered taps soften the edge; outside the map counts as lit.
float sunVisibility(vec3 worldPos, vec3 n)
{
	// Nudge along the normal so surfaces don't shadow themselves (acne).
	if (u_sun.w < 0.5)
		return 1.0;
	vec4 coord = mul(u_lightMtx, vec4(worldPos + n * 0.05, 1.0));
	vec3 uvz = coord.xyz / coord.w;
	if (uvz.x <= 0.0 || uvz.x >= 1.0 || uvz.y <= 0.0 || uvz.y >= 1.0 || uvz.z >= 1.0)
		return 1.0;
	float texel = 1.0 / 2048.0;
	float bias = 0.0008;
	float lit = 0.0;
	lit += shadow2D(s_shadowMap, vec3(uvz.xy + vec2(-0.5, -0.5) * texel, uvz.z - bias));
	lit += shadow2D(s_shadowMap, vec3(uvz.xy + vec2( 0.5, -0.5) * texel, uvz.z - bias));
	lit += shadow2D(s_shadowMap, vec3(uvz.xy + vec2(-0.5,  0.5) * texel, uvz.z - bias));
	lit += shadow2D(s_shadowMap, vec3(uvz.xy + vec2( 0.5,  0.5) * texel, uvz.z - bias));
	return lit * 0.25;
}

// Sky colours, also used by the sky dome (fs_sky) so the horizon and the fog match.
vec3 skyColor(vec3 dir)
{
	vec3 horizon = vec3(0.604, 0.722, 0.831);
	vec3 zenith = vec3(0.30, 0.50, 0.80);
	vec3 sky = mix(horizon, zenith, pow(clamp(dir.y, 0.0, 1.0), 0.5));
	float sunGlow = pow(max(dot(dir, u_sun.xyz), 0.0), 64.0);
	return sky + vec3(1.0, 0.9, 0.7) * sunGlow * 0.35;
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
	vec3 sunLight = vec3(1.0, 0.95, 0.85) * ndotl * visible;
	vec3 specular = reflectance * (highlight * sunLight + skyColor(reflect(-v, n)) * (1.0 - roughness) * 0.6);

	vec3 ambient = mix(vec3(0.22, 0.2, 0.17), vec3(0.42, 0.5, 0.6), 0.5 + 0.5 * n.y);
	vec3 color = albedo * (1.0 - metallic) * (sunLight + ambient) + specular;
	float fog = 1.0 - exp(-length(worldPos - eye) * u_fog.x);
	return mix(color, vec3(0.604, 0.722, 0.831), fog);
}

vec3 shade(vec3 albedo, vec3 n, vec3 worldPos)
{
	// Warm sun plus sky/ground hemisphere ambient, so faces turned away from the sun still read.
	float ndotl = max(dot(n, u_sun.xyz), 0.0);
	vec3 sun = vec3(1.0, 0.95, 0.85) * ndotl * (ndotl > 0.0 ? sunVisibility(worldPos, n) : 1.0);
	vec3 ambient = mix(vec3(0.22, 0.2, 0.17), vec3(0.42, 0.5, 0.6), 0.5 + 0.5 * n.y);
	vec3 color = albedo * (sun + ambient);

	// Distance fog into the clear colour (0x9ab8d4): half gone at ~3 km by default, hides far LOD and the map edge.
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	float fog = 1.0 - exp(-length(worldPos - eye) * u_fog.x);
	return mix(color, vec3(0.604, 0.722, 0.831), fog);
}
