// The clouds seen in the sky (NOTES.md graphics 3; fs_clouds), after lighting.sh and atmosphere.sh: the flat
// layer (Low and Medium) and the volumetric march (High), lit the same way: the key light
// through the air to the cloud (the sun from the transmittance table at the cloud's height, so a low sun
// reddens the undersides and still lights them a little after it has set for the ground; the moon at
// night) and the sky's ambient, then the air in front of them (aerialAir) and a fade into the sky far off.
SAMPLER3D(s_cloudNoise, 2);

#define kCurve (0.5 / 6360000.0) // the ground falls away by d^2 / 2R
#define kCloudFar 60000.0        // m: clouds fade into the sky by here

// Distance along a ray (dy: its direction's y) to h m above the eye's level over the curved Earth (h > 0):
// the layer bends down away from the eye, so it meets the horizon instead of running flat for ever.
float toLayer(float dy, float h)
{
	return 2.0 * h / (dy + sqrt(max(dy * dy + 4.0 * kCurve * h, 0.0)));
}

float henyeyGreenstein(float c, float g)
{
	return (1.0 - g * g) / (4.0 * kPi * pow(max(1.0 + g * g - 2.0 * g * c, 1e-4), 1.5));
}

// The key light on a cloud at height y (m): the sun's through the air to there, or the moon's.
vec3 cloudSunLight(float y)
{
	if (u_realSun.w <= 0.0)
		return u_sunColor;
	return u_clouds[2].rgb * sunTransmittance(kRg + max(y, 0.0) / 1000.0, u_realSun.y);
}

// Light (rgb) and transmittance (a) of a cloud seen along dir from the eye: in-scattered light, the share of
// the background let through, and the distance its light comes from, through the air in front and fading
// into the sky far off.
vec4 cloudThroughAir(vec3 dir, vec3 light, float transmittance, float d)
{
	vec4 air = aerialAir(dir, d);
	float fade = smoothstep(0.5 * kCloudFar, kCloudFar, d);
	return vec4((light * air.a + air.rgb * (1.0 - transmittance)) * (1.0 - fade), mix(transmittance, 1.0, fade));
}
