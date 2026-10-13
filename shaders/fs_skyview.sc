$input v_worldPos

#include <bgfx_shader.sh>
#include "atmosphere.sh"

// The sky view table, 192 x 108: the sky's light from the eye towards each direction above the horizon,
// x the gain (render.h Lighting skyGain). Across: the azimuth from the sun (lighting.sh sunAzimuth; the sky
// is symmetric about the sun's side); up: the sine of the elevation, squared so the horizon gets most rows.
void main()
{
	vec2 xy = (gl_FragCoord.xy - vec2_splat(0.5)) / vec2(191.0, 107.0);
	vec3 dir = tableDir(xy.x, xy.y * xy.y);
	vec4 sky = integrate(dir, toTop(u_atmos[0].z, dir.y), 30.0);
	gl_FragColor = vec4(sky.rgb * u_atmos[1].rgb, 1.0);
}
