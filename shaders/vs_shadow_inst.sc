$input a_position, i_data0, i_data1, i_data2, i_data3

#include <bgfx_shader.sh>

void main()
{
	mat4 model = mtxFromCols(vec4(i_data0.xyz, 0.0), vec4(i_data1.xyz, 0.0), vec4(i_data2.xyz, 0.0), i_data3);
	gl_Position = mul(u_viewProj, mul(model, vec4(a_position, 1.0)));
}
