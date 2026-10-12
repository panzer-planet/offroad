$input a_position
$output v_worldPos

#include <bgfx_shader.sh>

// The sea: a flat grid round the eye at sea level (render.cpp renderSea), shaded per pixel.
void main()
{
	v_worldPos = mul(u_model[0], vec4(a_position, 1.0)).xyz;
	gl_Position = mul(u_modelViewProj, vec4(a_position, 1.0));
}
