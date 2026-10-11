// Shared by the lit shaders: one sun with a shadow map, a sky/ground hemisphere ambient and distance fog.
uniform vec4 u_sun;      // xyz: direction towards the sun
uniform mat4 u_lightMtx; // world -> shadow map texture space
SAMPLER2DSHADOW(s_shadowMap, 4);

// 0 in shadow, 1 lit. Four hardware-filtered taps soften the edge; outside the map counts as lit.
float sunVisibility(vec3 worldPos, vec3 n)
{
	// Nudge along the normal so surfaces don't shadow themselves (acne).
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

vec3 shade(vec3 albedo, vec3 n, vec3 worldPos)
{
	// Warm sun plus sky/ground hemisphere ambient, so faces turned away from the sun still read.
	float ndotl = max(dot(n, u_sun.xyz), 0.0);
	vec3 sun = vec3(1.0, 0.95, 0.85) * ndotl * (ndotl > 0.0 ? sunVisibility(worldPos, n) : 1.0);
	vec3 ambient = mix(vec3(0.22, 0.2, 0.17), vec3(0.42, 0.5, 0.6), 0.5 + 0.5 * n.y);
	vec3 color = albedo * (sun + ambient);

	// Distance fog into the clear colour (0x9ab8d4).
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	float fog = 1.0 - exp(-length(worldPos - eye) * 0.006);
	return mix(color, vec3(0.604, 0.722, 0.831), fog);
}
