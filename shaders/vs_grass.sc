$input a_position, a_normal, a_texcoord0, i_data0, i_data1
$output v_normal, v_worldPos, v_color0

#include <bgfx_shader.sh>
#include "wind.sh"
#include "grass.sh"

uniform vec4 u_push[8]; // spheres (xyz, radius) the blades lean away from: wheels, body, its trail
uniform vec4 u_lod[2];  // [0]: morph start (m), 1 / morph length (m), the next LOD's width over this one's,
                        // this LOD's blade width (m, grass.cpp kWidth)

// A clump of crossed blades (grass.cpp: unit height, a_position.y 0 at the root .. 1 at the tips,
// a_texcoord0.x a random per blade, + 1 if the next LOD drops the blade, a_texcoord0.y the vertex's
// signed half-width). Instance: i_data0 = (x, y, z, yaw), i_data1 = (height m,
// scale, colour bias, rnd).
void main()
{
	vec3 base = mul(u_model[0], vec4(i_data0.xyz, 1.0)).xyz; // the cell's corner, from the origin
	float h = i_data1.x, rnd = i_data1.w, t = a_position.y;
	vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	// Distance thinning: past the full-density range the clumps whose rnd is over the density there
	// shrink into the ground (the draw already stops at the cell's densest), over a short band so
	// none pops. The terrain under them has the same colour, so the field just gets shorter.
	float dist = length(base.xz - eye.xz);
	float density = clamp((u_grass.y - dist) * u_grass.z + 1.0, 0.0, 1.0) * u_grass.w;
	// Morph into the next LOD before the cell switches to it (grass.cpp grassClump): the blades it drops
	// thin to nothing, the rest widen to its width, so the switch changes nothing on screen.
	float morph = clamp((dist - u_lod[0].x) * u_lod[0].y, 0.0, 1.0);
	float kept = 1.0 + (u_lod[0].z - 1.0) * morph;
	// No blade under 3 pixels wide at its root (~1.5 on average, it tapers): thinner ones flicker in and out
	// of the pixels whatever the AA (halves the far field's shimmer).
	// Wider by as much as that takes, and fewer clumps by the same, so the field covers as much ground.
	float pixel = dist * 2.0 / (u_proj[1][1] * u_viewRect.w); // m per pixel there
	float widen = max(3.0 * pixel / (u_lod[0].w * kept * i_data1.y), 1.0);
	float grow = clamp((density / widen - rnd) * 12.0, 0.0, 1.0);
	h *= grow;
	float width = (a_texcoord0.x >= 1.0 ? 1.0 - morph : kept) * widen;
	vec2 across = normalize(vec2(a_normal.z, -a_normal.x));
	float c = cos(i_data0.w), s = sin(i_data0.w);
	vec2 local = (a_position.xz + across * a_texcoord0.y * (width - 1.0)) * i_data1.y;
	vec2 offset = vec2(local.x * c + local.y * s, -local.x * s + local.y * c);
	vec3 n = vec3(a_normal.x * c + a_normal.z * s, a_normal.y, -a_normal.x * s + a_normal.z * c);
	// Per-clump lean, then the wind (bends with height squared), then the truck: every sphere pushes
	// the clump away by how far into it the clump's middle is; the trail spheres shrink behind the
	// truck, so the blades spring back.
	float rise = t * t * h;
	offset += vec2(cos(rnd * 37.0), sin(rnd * 37.0)) * (0.35 * fract(rnd * 13.7)) * rise;
	offset += windSway(base.xz + u_origin.xz, rnd * 6.28) * 6.0 * rise * h;
	vec2 push = vec2(0.0, 0.0);
	for (int i = 0; i < 8; ++i) {
		vec3 d = vec3(base.x, base.y + 0.5 * h, base.z) - u_push[i].xyz;
		float reach = sqrt(max(u_push[i].w * u_push[i].w - d.y * d.y, 0.0));
		float dist = length(d.xz);
		push += d.xz / max(dist, 0.01) * max(reach - dist, 0.0);
	}
	float bent = min(length(push) * 1.5, 0.95 * h);
	offset += (bent > 0.0 ? normalize(push) * bent : vec2(0.0, 0.0)) * t;
	// Keep the blades' length: the further the tips go sideways, the lower they get.
	float k = min(bent / max(h, 0.02), 0.95);
	vec3 pos = base + vec3(offset.x, t * h * sqrt(1.0 - k * k), offset.y);
	gl_Position = mul(u_viewProj, vec4(pos, 1.0));
	v_worldPos = pos;
	v_normal = n;
	v_color0 = vec4(i_data1.z, t, fract(a_texcoord0.x + rnd), 0.0);
}
