$input a_position
$output v_worldPos

#include <bgfx_shader.sh>

void main()
{
	// A dome around the camera: the model matrix centres it on the eye.
	v_worldPos = mul(u_model[0], vec4(a_position, 1.0)).xyz;
	gl_Position = mul(u_modelViewProj, vec4(a_position, 1.0));
}
