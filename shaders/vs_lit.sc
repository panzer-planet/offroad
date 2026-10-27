$input a_position, a_normal, a_color0
$output v_normal, v_color0, v_worldPos

#include <bgfx_shader.sh>

uniform vec4 u_opacity; // as fs_lit's: z 2 the far town's boxes, w where the near buildings end (m)

void main()
{
	gl_Position = mul(u_modelViewProj, vec4(a_position, 1.0));
	v_normal = mul(u_model[0], vec4(a_normal.xyz, 0.0)).xyz;
	v_worldPos = mul(u_model[0], vec4(a_position, 1.0)).xyz;
	v_color0 = a_color0;
	// A far box well inside the near buildings' range, where fs_lit would discard every pixel of it: behind the
	// near plane, clipped before it rasterises (the boxes of the 2 km tiles round the eye, big on screen, were
	// ~4 ms in a city). 250 m short of the fade, so a straddling box (up to 250 m across) loses no visible pixel.
	if (abs(u_opacity.z - 2.0) < 0.5) { // the far boxes
		vec3 eye = mul(u_invView, vec4(0.0, 0.0, 0.0, 1.0)).xyz;
		if (distance(eye, v_worldPos) < u_opacity.w - 750.0)
			gl_Position = vec4(0.0, 0.0, -2.0, 1.0);
	}
}
