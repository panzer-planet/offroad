$input v_normal, v_worldPos, v_texcoord0

#include <bgfx_shader.sh>
#include "lighting.sh"

SAMPLER2D(s_albedo, 0);
uniform vec4 u_material; // rgb: base colour factor, a: alpha cutoff (0 = opaque)

void main()
{
	vec4 texel = texture2D(s_albedo, v_texcoord0);
	// glTF "mask" materials (glass, light lenses) are cut-outs, so nothing here needs sorting.
	if (texel.a < u_material.a)
		discard;
	gl_FragColor = vec4(shade(texel.rgb * u_material.rgb, normalize(v_normal), v_worldPos), 1.0);
}
