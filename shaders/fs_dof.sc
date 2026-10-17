$input v_worldPos

#include <bgfx_shader.sh>

// Depth of field (NOTES.md graphics 4): a thin lens's circle of confusion, blur x |1 - focus / distance|, at half the
// screen's size: the scene and its signed circle (+ beyond the focus, - nearer) taken down (mode 0), then gathered
// (mode 1) along a golden-angle spiral out to the largest circle (Gustafsson 2018, "Bokeh depth of field in a single
// pass"): each tap counts where its own circle reaches this pixel, and one behind this pixel no further than twice
// this pixel's own, so a sharp thing keeps its edge in front of a blurred background while a blurred foreground
// spreads over it. Mode 2 lays that over the full-size scene by the circle there (or the foreground's spread).
SAMPLER2D(s_hdr, 0);      // mode 0, 2: the scene (bilinear); mode 1: mode 0's target
SAMPLER2D(s_dof, 1);      // mode 2: mode 1's target, the gathered scene and how far the blur reaches (half px)
SAMPLER2D(s_velocity, 2); // fs_velocity's target: z is the distance along the view (m)
uniform vec4 u_dof[2]; // [0] x: mode, y: focus (m), z: the circle's radius at infinity (half-size px), w: the largest
                       // circle (half-size px); [1] xy: the full-size texel

float circle(float z)
{
	return clamp(u_dof[0].z * (1.0 - u_dof[0].y / max(z, 0.01)), -u_dof[0].w, u_dof[0].w);
}

void main()
{
	vec2 uv = gl_FragCoord.xy * u_viewTexel.xy;
	if (u_dof[0].x < 0.5) {
		// The nearest of the four texels under this one sets its circle, so a thin near edge isn't lost.
		vec2 t = 0.5 * u_dof[1].xy;
		float z = min(min(texture2DLod(s_velocity, uv + vec2(-t.x, -t.y), 0.0).z, texture2DLod(s_velocity, uv + vec2(t.x, -t.y), 0.0).z),
			min(texture2DLod(s_velocity, uv + vec2(-t.x, t.y), 0.0).z, texture2DLod(s_velocity, uv + t, 0.0).z));
		gl_FragColor = vec4(texture2DLod(s_hdr, uv, 0.0).rgb, circle(z));
	} else if (u_dof[0].x < 1.5) {
		vec4 centre = texture2DLod(s_hdr, uv, 0.0);
		float size = abs(centre.a), reach = size;
		vec3 sum = centre.rgb;
		float count = 1.0, radius = 1.0;
		for (int i = 0; i < 80; ++i) {
			if (radius >= u_dof[0].w)
				break;
			float angle = float(i) * 2.39996323;
			vec4 tap = texture2DLod(s_hdr, uv + vec2(cos(angle), sin(angle)) * radius * u_viewTexel.xy, 0.0);
			float tapSize = tap.a > centre.a ? min(abs(tap.a), 2.0 * size) : abs(tap.a);
			float m = smoothstep(radius - 0.5, radius + 0.5, tapSize);
			sum += mix(sum / count, tap.rgb, m);
			reach = max(reach, m * tapSize);
			count += 1.0;
			radius += 1.0 / radius;
		}
		gl_FragColor = vec4(sum / count, reach);
	} else {
		vec3 sharp = texture2DLod(s_hdr, uv, 0.0).rgb;
		vec4 blurred = texture2DLod(s_dof, uv, 0.0);
		float size = max(abs(circle(texture2DLod(s_velocity, uv, 0.0).z)), blurred.a); // half-size px
		gl_FragColor = vec4(mix(sharp, blurred.rgb, smoothstep(0.25, 0.75, size)), 1.0);
	}
}
