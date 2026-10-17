$input a_position, a_indices, a_weight

#include <bgfx_shader.sh>
#include "skin.sh"

void main()
{
	gl_Position = mul(u_modelViewProj, vec4(skinPoint(vec4(a_position, 1.0), a_indices, a_weight), 1.0));
}
