// Shared by the lit shaders: one sun, a sky/ground hemisphere ambient and distance fog.
vec3 shade(vec3 albedo, vec3 n, vec3 worldPos)
{
	// Warm sun plus sky/ground hemisphere ambient, so faces turned away from the sun still read.
	vec3 sunDir = normalize(vec3(0.4, 0.8, 0.3));
	vec3 sun = vec3(1.0, 0.95, 0.85) * max(dot(n, sunDir), 0.0);
	vec3 ambient = mix(vec3(0.22, 0.2, 0.17), vec3(0.42, 0.5, 0.6), 0.5 + 0.5 * n.y);
	vec3 color = albedo * (sun + ambient);

	// Distance fog into the clear colour (0x9ab8d4).
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	float fog = 1.0 - exp(-length(worldPos - eye) * 0.006);
	return mix(color, vec3(0.604, 0.722, 0.831), fog);
}
