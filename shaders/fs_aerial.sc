$input v_worldPos

#include <bgfx_shader.sh>
#include "atmosphere.sh"

// The aerial perspective table, 32 slices side by side of 32 x 32: the light the air adds between the eye
// and a point (x the gain) and how much of the point's own light gets through, by direction (azimuth from
// the sun across a slice, the sine of the elevation up it as a signed square so the horizon gets most rows)
// and distance (slice k reaches (k + 1)^2 / 32^2 of the reach). lighting.sh aerialAir reads it.
void main()
{
	float slice = floor((gl_FragCoord.x - 0.5) / 32.0);
	float x = (gl_FragCoord.x - 0.5 - slice * 32.0) / 31.0, y = (gl_FragCoord.y - 0.5) / 31.0 * 2.0 - 1.0;
	vec3 dir = tableDir(x, sign(y) * y * y);
	float t = u_atmos[1].w * (slice + 1.0) * (slice + 1.0) / 1024.0;
	// Through the planet where it curves away below: the terrain is flat (the air below sea level is
	// sea level's), so a valley seen far below the horizon still gets its haze.
	vec4 air = integrate(dir, t, 12.0);
	gl_FragColor = vec4(air.rgb * u_atmos[1].rgb, air.a);
}
