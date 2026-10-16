// The atmosphere's lookup-table passes (fs_skyview, fs_aerial): the same maths as sky.cpp, which builds
// the two tables these read (transmittance as optical depth, and multiple scattering). Lengths in km, the
// eye at (0, r, 0) from the planet's centre, the sun in the xy plane.
SAMPLER2D(s_transmittance, 0);
SAMPLER2D(s_multiScatter, 1);
uniform vec4 u_atmos[2]; // [0]: the sun's (cos, sin) elevation, the eye's radius (km), haze; [1]: rgb gain, w: aerial reach (km)

#define kRg 6360.0
#define kRt 6460.0
#define kPi 3.14159265

void medium(float h, out vec3 rayleigh, out float mie, out vec3 scatter, out vec3 extinction)
{
	h = max(h, 0.0);
	float aerosol = u_atmos[0].w * exp(-h / 1.2);
	rayleigh = vec3(5.802e-3, 13.558e-3, 33.1e-3) * exp(-h / 8.0);
	mie = 3.996e-3 * aerosol;
	scatter = rayleigh + vec3_splat(mie);
	extinction = rayleigh + vec3_splat(4.44e-3 * aerosol) + vec3(0.650e-3, 1.881e-3, 0.085e-3) * max(0.0, 1.0 - abs(h - 25.0) / 15.0);
}

float toTop(float r, float mu)
{
	return max(0.0, -r * mu + sqrt(max(r * r * (mu * mu - 1.0) + kRt * kRt, 0.0)));
}

// Texel centres span [0, 1], as sky.cpp's table().
vec2 tableUv(vec2 xy, vec2 size)
{
	return (vec2_splat(0.5) + clamp(xy, 0.0, 1.0) * (size - vec2_splat(1.0))) / size;
}

vec3 sunTransmittance(float r, float muS)
{
	float big = sqrt(kRt * kRt - kRg * kRg), rho = sqrt(max(r * r - kRg * kRg, 0.0));
	float dMin = kRt - r, dMax = rho + big;
	vec2 xy = vec2((toTop(r, muS) - dMin) / max(dMax - dMin, 1e-6), rho / big);
	float horizon = -sqrt(max(1.0 - (kRg / r) * (kRg / r), 0.0));
	return exp(-texture2DLod(s_transmittance, tableUv(xy, vec2(256.0, 64.0)), 0.0).rgb) * smoothstep(-0.0047, 0.0047, muS - horizon);
}

vec3 multiScatter(float r, float muS)
{
	return texture2DLod(s_multiScatter, tableUv(vec2(muS * 0.5 + 0.5, (r - kRg) / (kRt - kRg)), vec2(32.0, 32.0)), 0.0).rgb;
}

// Light scattered towards the eye along dir for t km, per unit of sunlight, and the mean transmittance
// (sky.cpp integrate, single scattering plus the table), in steps growing with the square of the distance.
vec4 integrate(vec3 dir, float t, float steps)
{
	vec3 sun = vec3(u_atmos[0].x, u_atmos[0].y, 0.0);
	float r = u_atmos[0].z;
	float c = dot(dir, sun);
	float phaseR = 3.0 / (16.0 * kPi) * (1.0 + c * c);
	float g = 0.8;
	float phaseM = 3.0 / (8.0 * kPi) * (1.0 - g * g) * (1.0 + c * c) / ((2.0 + g * g) * pow(abs(1.0 + g * g - 2.0 * g * c), 1.5));
	vec3 light = vec3_splat(0.0), transmittance = vec3_splat(1.0);
	float prev = 0.0;
	for (int i = 0; i < 32; ++i) {
		if (float(i) >= steps)
			break;
		float x = (float(i) + 1.0) / steps, next = t * x * x, dt = next - prev, s = 0.5 * (prev + next);
		prev = next;
		vec3 p = vec3(dir.x * s, r + dir.y * s, dir.z * s);
		float rr = length(p);
		float muS = dot(p, sun) / rr;
		vec3 rayleigh, scatter, extinction;
		float mie;
		medium(rr - kRg, rayleigh, mie, scatter, extinction);
		vec3 step = exp(-extinction * dt);
		vec3 source = sunTransmittance(rr, muS) * (rayleigh * phaseR + vec3_splat(mie * phaseM)) + multiScatter(rr, muS) * scatter;
		light += transmittance * (vec3_splat(1.0) - step) / extinction * source;
		transmittance *= step;
	}
	return vec4(light, dot(transmittance, vec3_splat(1.0 / 3.0)));
}

// A direction in the tables' frame from the azimuth from the sun as sin(azimuth / 2) and the sine of the
// elevation (lighting.sh sunAzimuth).
vec3 tableDir(float azimuth, float up)
{
	float c = 1.0 - 2.0 * azimuth * azimuth, s = sqrt(max(1.0 - c * c, 0.0)), across = sqrt(max(1.0 - up * up, 0.0));
	return vec3(across * c, up, across * s);
}
