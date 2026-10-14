$input v_normal, v_worldPos, v_texcoord0

#include <bgfx_shader.sh>
#include "lighting.sh"

SAMPLER2D(s_albedo, 0);
SAMPLER2D(s_metalRough, 1); // glTF: green = roughness, blue = metalness
uniform vec4 u_material; // rgb: base colour factor, a: alpha cutoff (0 = opaque)
uniform vec4 u_pbr;      // x: roughness factor, y: metallic factor, z: cut-out fade (render.cpp)

void main()
{
	vec4 texel = texture2D(s_albedo, v_texcoord0);
	// glTF "mask" materials (glass, light lenses) are cut-outs, so nothing here needs sorting; alpha to
	// coverage (render.cpp) fades them over +-u_pbr.z (0.15; 0, a hard cut, without MSAA) round the cutoff, so the glass's grime, whose alpha
	// wanders across the cutoff on the Defender's rear window, fades out instead of a ragged opaque patch.
	float cover = u_material.a > 0.0 ? clamp((texel.a - u_material.a) / max(2.0 * u_pbr.z, 1e-4) + 0.5, 0.0, 1.0) : 1.0;
	if (cover <= 0.0)
		discard;
	vec4 mr = texture2D(s_metalRough, v_texcoord0);
	gl_FragColor = vec4(shadeGlossy(texel.rgb * u_material.rgb, normalize(v_normal), v_worldPos,
		clamp(mr.g * u_pbr.x, 0.05, 1.0), clamp(mr.b * u_pbr.y, 0.0, 1.0)), cover);
}
