// The surf, shared by the water (fs_water: white water on the surface) and the beach (fs_terrain: the swash
// running up the sand), so the two meet at the water's edge. Driven by the depth alone: the made-up seabed
// shelves evenly (import_dem.py), so depth stands in for the distance to the shore.

float seaHash(vec2 p)
{
	return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
}

float seaNoise(vec2 p)
{
	vec2 i = floor(p);
	vec2 f = fract(p);
	f = f * f * (3.0 - 2.0 * f);
	return mix(mix(seaHash(i), seaHash(i + vec2(1.0, 0.0)), f.x), mix(seaHash(i + vec2(0.0, 1.0)), seaHash(i + vec2(1.0, 1.0)), f.x), f.y);
}

// Where in its cycle the swell is at depth d m (0 as a crest passes .. 1 just before the next): a 9 s swell
// slowing as it shoals (shallow-water speed sqrt(g d) over a ~1:30 shelf, so the crests bunch up towards the
// beach), each stretch of coast a little ahead or behind so the lines aren't contours.
float surfPhase(vec2 xz, float d, float t)
{
	return fract(t / 9.0 + 2.0 * sqrt(max(d, 0.0)) + 0.6 * seaNoise(xz * 0.006));
}

// Foam's lace: three octaves of value noise, each turned 37 degrees from the last so no grid shows, 0..1.
float seaLace(vec2 p)
{
	float f = 0.5 * seaNoise(p);
	p = vec2(0.8 * p.x - 0.6 * p.y, 0.6 * p.x + 0.8 * p.y) * 2.03;
	f += 0.3 * seaNoise(p);
	p = vec2(0.8 * p.x - 0.6 * p.y, 0.6 * p.x + 0.8 * p.y) * 2.01;
	return f + 0.2 * seaNoise(p);
}

// White water at depth d (m, > 0 under the surface): a bore breaking on each crest once it's shallower than
// ~1.5 m (the break line wandering along the coast), solid white at its front, then left behind where it
// passed and torn into a thinning lace over the next few seconds; 0 in deep water.
float surfFoam(vec2 xz, float d, float t)
{
	float breaking = smoothstep(1.2 + 0.8 * seaNoise(xz * 0.013 + 3.7), 0.6, d) * smoothstep(-0.05, 0.1, d);
	if (breaking <= 0.0)
		return 0.0;
	float s = surfPhase(xz, d, t);
	float lace = seaLace(xz * 0.6 + 1.5 * seaLace(xz * 0.07));
	// The threshold the lace must clear: solid white for the first metre behind the front, torn to a sparse
	// lace a few metres on, the last of it a scatter of slicks.
	float cover = 0.25 + 0.43 * smoothstep(0.0, 0.12, s) + 0.1 * smoothstep(0.12, 0.6, s);
	return breaking * smoothstep(cover, cover + 0.1, lace);
}

// The swash on the beach: after each bore reaches the shore, a sheet of water runs up the sand to ~0.35 m
// above the sea and drains back. Height of its front above the sea level at xz now (m).
float swashReach(vec2 xz, float t)
{
	float s = surfPhase(xz, 0.0, t);
	float up = sin(min(s / 0.3, 1.0) * 1.5707963);
	float back = 1.0 - smoothstep(0.3, 1.0, s);
	return (0.15 + 0.25 * seaNoise(xz * 0.02 + 9.1)) * up * back;
}
