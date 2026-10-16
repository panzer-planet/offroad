$input v_color0, v_texcoord0, v_worldPos

#include <bgfx_shader.sh>

// The play area's edge (render.cpp renderBarrier): a faint cool sheen on the line, a bright foot on the ground thinning
// out upwards, a fine hex grid drifting up through it, all fading round the point nearest the truck. Self-lit against
// the exposure, so it reads the same at noon and at night.
uniform vec4 u_barrier[2]; // [0] xyz: the nearest point (origin-relative), w: the falloff's width (m);
                           // [1] x: time (s), y: fade 0..1, z: push 0..1, w: 1 / exposure

// The distance (in cells) from p to the nearest edge of a hex grid of unit cells.
float hexEdge(vec2 p)
{
	vec2 s = vec2(1.0, 1.7320508);
	vec4 c = floor(vec4(p, p - vec2(0.5, 1.0)) / s.xyxy) + 0.5;
	vec4 h = vec4(p - c.xy * s, p - (c.zw + 0.5) * s);
	vec2 g = dot(h.xy, h.xy) < dot(h.zw, h.zw) ? h.xy : h.zw;
	g = abs(g);
	return 0.5 - max(dot(g, s * 0.5), g.x);
}

void main()
{
	float h = clamp(v_texcoord0.y, 0.0, 1.0), t = u_barrier[1].x, push = u_barrier[1].z;
	float r = length(v_worldPos.xz - u_barrier[0].xz);
	float near = exp(-(r * r) / (u_barrier[0].w * u_barrier[0].w));
	float fall = (1.0 - h) * (1.0 - h);           // thinning out up the curtain
	float foot = exp(-max(v_texcoord0.y, 0.0) * 28.0); // a line of light where it meets the ground

	// 0.7 m cells drifting slowly up; their lines fade out where they'd shimmer (under a pixel or so).
	vec2 p = vec2(v_texcoord0.x, h * 5.0 - t * 0.12) / 0.7;
	float e = hexEdge(p), w = fwidth(p.x) + fwidth(p.y);
	float grid = (1.0 - smoothstep(0.0, 0.03 + w, e)) * (1.0 - smoothstep(0.15, 0.4, w));
	// Slow bands of light rising through it, and a ripple spreading from the truck while the wall pushes.
	float band = 0.75 + 0.25 * sin(h * 9.0 - t * 1.3 + v_texcoord0.x * 0.1436);
	float ripple = push * (0.5 + 0.5 * sin(r * 1.2 - t * 7.0)) * exp(-r * 0.08);

	float glow = (0.09 * band + 0.32 * grid + 0.5 * ripple) * fall + 0.45 * foot;
	float alpha = clamp(glow * near * u_barrier[1].y, 0.0, 0.85);
	vec3 tint = vec3(0.62, 0.82, 1.0);
	gl_FragColor = vec4(tint * (0.9 * u_barrier[1].w), alpha);
}
