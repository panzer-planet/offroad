$input v_worldPos

#include <bgfx_shader.sh>

// The scene's float target to the screen: exposure (eye adaptation, set from the sky model), then a
// curve that leaves everything up to 0.7 alone (so midday looks as it did before HDR) and rolls
// the rest off towards white, plus a little dither so the dark night sky doesn't band.
SAMPLER2D(s_hdr, 0);
uniform vec4 u_tonemap; // x: exposure

void main()
{
	vec3 c = texture2D(s_hdr, gl_FragCoord.xy * u_viewTexel.xy).rgb * u_tonemap.x;
	vec3 knee = vec3_splat(0.7);
	vec3 shoulder = knee + 0.3 * (vec3_splat(1.0) - exp(-(c - knee) / 0.3));
	c = mix(c, shoulder, step(knee, c));
	float dither = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715)))) - 0.5;
	gl_FragColor = vec4(c + dither / 255.0, 1.0);
}
