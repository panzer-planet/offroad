// The grass field's colours, shared by the clumps (fs_grass) and the ground under and beyond them
// (fs_terrain), so the field has no edge where the blades thin out. Albedo only: lit as usual.
uniform vec4 u_grass; // x: season greenness (0 straw .. 1 green), y: full density out to (m),
                      // z: 1 / fade length (m), w: preset density (render.h renderSetGrass)

// How green a place is: the season plus its bias (wet ground greener), 0 straw .. 1 green.
float grassGreen(float bias)
{
	return clamp(u_grass.x + 1.2 * (bias - 0.5), 0.0, 1.0);
}

// Linear: sRGB (0.50, 0.42, 0.24) straw and (0.16, 0.28, 0.06) green.
vec3 grassColor(float green)
{
	return mix(vec3(0.218, 0.148, 0.043), vec3(0.018, 0.061, 0.002), green);
}
