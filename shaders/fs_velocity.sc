$input v_worldPos

#include <bgfx_shader.sh>

// Motion blur and depth of field, first pass (NOTES.md graphics 4): each pixel's blur from its depth, as a camera
// with a 180 degree shutter would see it. The point it shows, back through the last frame's view: the world stands
// still, but the truck's body and wheels (render.cpp renderMotionObject: boxes, the wheels round) went where they
// were last frame, so a chase camera doesn't blur the truck it follows and its wheels blur round as they turn.
// Out: the blur's half length (pixels, clamped) and the distance along the view (m), for fs_motion and fs_dof.
SAMPLER2D(s_depth, 1);    // the scene's depth (reversed)
uniform mat4 u_motionMtx[12]; // [0] clip space to the world (unjittered), [1] the world to last frame's clip space,
                              // [2 + 2i] the world to object i's box (-1..1; w out 2 if it's round about its x axis,
                              // a wheel, else 1), [3 + 2i] its box to the world last frame
uniform vec4 u_motion[5];  // [0] x: shutter share (0: a cut, no blur), y: the longest half blur (px), z: objects,
                           // w: uv's y to clip space's (+1 or -1); [1] xy: depth to clip space's z (scale, offset);
                           // [2] the eye; [3] the view's forward; [4] a sphere round all the objects (centre, radius)

void main()
{
	vec2 uv = gl_FragCoord.xy * u_viewTexel.xy;
	float depth = texture2DLod(s_depth, uv, 0.0).r;
	vec4 p = mul(u_motionMtx[0], vec4(uv.x * 2.0 - 1.0, (uv.y * 2.0 - 1.0) * u_motion[0].w, depth * u_motion[1].x + u_motion[1].y, 1.0));
	vec3 world = p.xyz / p.w;
	vec3 before = world;
	vec3 off = world - u_motion[4].xyz;
	for (int i = 0; i < 5; ++i) {
		if (float(i) >= u_motion[0].z || dot(off, off) > u_motion[4].w * u_motion[4].w)
			break;
		vec4 q = mul(u_motionMtx[2 + 2 * i], vec4(world, 1.0));
		bool inside = q.w > 1.5 ? abs(q.x) <= 1.0 && dot(q.yz, q.yz) <= 1.0 : max(max(abs(q.x), abs(q.y)), abs(q.z)) <= 1.0;
		if (inside) {
			before = mul(u_motionMtx[3 + 2 * i], vec4(q.xyz, 1.0)).xyz;
			break;
		}
	}
	vec4 prev = mul(u_motionMtx[1], vec4(before, 1.0));
	vec2 blur = vec2_splat(0.0);
	if (prev.w > 0.0) {
		vec2 prevUv = vec2(prev.x, prev.y * u_motion[0].w) / prev.w * 0.5 + 0.5;
		blur = (uv - prevUv) * u_viewRect.zw * u_motion[0].x;
		float len = length(blur);
		if (len > u_motion[0].y)
			blur *= u_motion[0].y / len;
	}
	gl_FragColor = vec4(blur, min(dot(world - u_motion[2].xyz, u_motion[3].xyz), 60000.0), 0.0);
}
