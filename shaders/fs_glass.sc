$input v_normal, v_worldPos, v_texcoord0

#include <bgfx_shader.sh>
#include "lighting.sh"

uniform vec4 u_material; // x: the share of the light behind it the glass lets through head on (its tint)

// A vehicle's window glass (render.cpp meshDrawGlass), blended over the scene and the dust: premultiplied, the
// blend takes the destination times 1 - alpha. Head on it lets through u_material.x of what's behind it; the rest
// it reflects by Fresnel's term (the world round the truck in the probe, and the sky), most at a grazing angle.
void main()
{
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	vec3 v = normalize(eye - v_worldPos);
	vec3 n = normalize(v_normal);
	if (dot(n, v) < 0.0)
		n = -n; // seen from inside the cab too
	float f = 0.04 + 0.96 * pow(1.0 - clamp(dot(n, v), 0.0, 1.0), 5.0);
	vec3 mirrored = reflection(reflect(-v, n), 0.03);
	gl_FragColor = vec4(mirrored * f, 1.0 - (1.0 - f) * u_material.x);
}
