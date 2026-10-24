$input v_normal, v_worldPos, v_color0

#include <bgfx_shader.sh>
#include "lighting.sh"
#include "grass.sh"

void main()
{
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	vec3 toEye = normalize(eye - v_worldPos);
	vec3 n = normalize(v_normal);
	if (dot(n, toEye) < 0.0)
		n = -n; // blades are two-sided
	float t = v_color0.y, blade = v_color0.z;
	// Each blade is this season's green or last season's straw; how many are green follows the
	// season and the ground (grass.sh), each only 40% of the way from the field's mean (all the way was
	// speckle); the mean is kept, so the ground under them (fs_terrain) still matches. A little brightness
	// variation per blade (factors in linear light).
	float green = grassGreen(v_color0.x);
	vec3 albedo = mix(grassColor(green), grassColor(step(blade, green)), 0.4) * (0.8 + 0.4 * fract(blade * 7.13));
	albedo *= mix(0.1, 1.0, smoothstep(0.0, 0.7, t)); // darker towards the root: the clump shades itself
	// Lit through the lighting state only: a soft normal halfway to up (a clump, not a card), the
	// sun with cascaded shadows, the sky/ground ambient, and light through the blades when the sun
	// is behind them (strongest at a low sun). And the headlights.
	vec3 soft = normalize(n + vec3(0.0, 1.0, 0.0));
	float visible = sunVisibility(v_worldPos, vec3(0.0, 1.0, 0.0));
	vec3 light = u_sunColor * max(dot(soft, u_sun.xyz), 0.0) * visible + ambientLight(soft) * ambientOcclusion(v_worldPos);
	light += u_sunColor * visible * pow(max(dot(-toEye, u_sun.xyz), 0.0), 4.0) * t * 0.8;
	// The headlights as on flat ground: the terrain beyond the blades is lit that way, so the beam
	// has no edge where the field thins out.
	light += headlights(vec3(0.0, 1.0, 0.0), v_worldPos, kGroundRetro);
	gl_FragColor = vec4(aerialPerspective(albedo * light, v_worldPos), 1.0);
}
