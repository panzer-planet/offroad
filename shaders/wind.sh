// Wind shared by the foliage and the grass (vs_foliage, vs_grass): a slow gust field travelling over
// the map plus a flutter with a per-plant phase. Metres of sway at the top of a 1 m plant; bend
// with height squared so the base stays put.
uniform vec4 u_wind; // x: time (s), y: sway amplitude (m at the top of a 1 m plant)
uniform vec4 u_origin; // the floating origin (render.cpp): world positions here are relative to it

// xz is in map coordinates (position + u_origin.xz), so an origin jump doesn't change the wind.
vec2 windSway(vec2 xz, float phase)
{
	float gust = sin(u_wind.x * 0.9 + xz.x * 0.05 + xz.y * 0.03) * 0.6 + 0.4;
	float sway = (sin(u_wind.x * 2.1 + phase) * 0.7 + sin(u_wind.x * 3.7 + phase * 1.9) * 0.3) * gust;
	return vec2(0.8, 0.6) * sway * u_wind.y;
}
