$input v_color0, v_texcoord0, v_worldPos

#include <bgfx_shader.sh>
#include "lighting.sh"

uniform vec4 u_material; // x: the shape, render.h BillboardShape: 0 dust, 1 foam, 2 water drops, 3 lines
uniform vec4 u_cabin[4]; // render.cpp renderSetCabin: rows 0-2 world (from the origin) into the cab's box, 3 its half extents

void main()
{
	if (u_material.x == 3.0) { // renderLines: flat, lit by the sky so it reads at any time of day
		gl_FragColor = vec4(toLinear(v_color0.rgb) * (ambientLight(vec3(0.0, 1.0, 0.0)) + u_sunColor), v_color0.a);
		return;
	}
	// None inside the cab: a puff drifting through the body would hang in it, seen through the windows.
	vec3 cab = vec3(dot(u_cabin[0].xyz, v_worldPos) + u_cabin[0].w, dot(u_cabin[1].xyz, v_worldPos) + u_cabin[1].w,
		dot(u_cabin[2].xyz, v_worldPos) + u_cabin[2].w);
	if (all(lessThan(abs(cab), u_cabin[3].xyz)))
		discard;
	// Soft round puff: alpha falls off from the centre of the quad. Foam: a ring spreading out (the
	// billboard grows), broken up round it by a phase from the puff's shade, with a thin fill, so the
	// rings overlap as lacy foam and ripples rather than fog. Drops: a tight core, lit by the sun more.
	vec2 d = v_texcoord0 * 2.0 - 1.0;
	float puff = max(1.0 - dot(d, d), 0.0);
	puff *= puff;
	float sun = 0.6;
	if (u_material.x == 1.0) {
		float ring = (length(d) - 0.65) / 0.2;
		float a = atan2(d.y, d.x), phase = fract(v_color0.r * 97.0) * 6.283;
		float lace = 0.5 + 0.5 * sin(a * 5.0 + phase) * sin(a * 3.0 - 2.0 * phase);
		puff = exp(-ring * ring) * lace + 0.12 * puff;
	} else if (u_material.x == 2.0) {
		puff = puff * puff * puff;
		sun = 1.0;
	}
	// Lit like a soft cloud by the sky and the key light (the colours are its midday look), through the
	// air like the scene, and thinning out with distance faster than the scene's haze.
	// The headlights light puffs in their beams from any side: a dust cloud shows the beams' cones; the tail and
	// brake lights redden the dust behind.
	vec3 l0, l1;
	vec3 beams = u_spot[0].w > 0.0 ? headlightAt(v_worldPos, u_spot[0].xyz, l0) + headlightAt(v_worldPos, u_spot[1].xyz, l1) : vec3_splat(0.0);
	vec3 rear = u_spot[6].w > 0.0 ? tailLightAt(v_worldPos, u_spot[6].xyz, l0) + tailLightAt(v_worldPos, u_spot[7].xyz, l1) : vec3_splat(0.0);
	vec3 light = (ambientLight(vec3(0.0, 1.0, 0.0)) + u_sunColor * sun) * 0.9 + min((beams + rear) * 0.15, vec3_splat(0.4));
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	float thin = exp(-length(v_worldPos - eye) * 0.006);
	gl_FragColor = vec4(aerialPerspective(toLinear(v_color0.rgb) * light, v_worldPos), v_color0.a * puff * thin);
}
