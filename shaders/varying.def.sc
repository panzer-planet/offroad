// Centroid: with MSAA a pixel's centre can lie outside a sliver triangle (far terrain near the horizon),
// where these would be extrapolated: terrain blend weights and road codes far out of range drew black and
// blue 1-3 px dashes along Sani's far roads and streams. v_worldPos stays at the centre for the derivatives.
centroid vec3 v_normal : NORMAL;
centroid vec4 v_color0 : COLOR0;
vec3 v_worldPos : TEXCOORD0;
centroid vec2 v_texcoord0 : TEXCOORD1;
centroid vec4 v_color1 : COLOR1;
centroid vec4 v_road : TEXCOORD2;

vec3 a_position : POSITION;
vec3 a_normal   : NORMAL;
vec4 a_color0   : COLOR0;
vec4 a_color1   : COLOR1;
vec2 a_texcoord0 : TEXCOORD0;
float a_texcoord1 : TEXCOORD1;
vec2 a_texcoord2 : TEXCOORD2;
vec4 a_color2   : COLOR2;

vec4 i_data0 : TEXCOORD7;
vec4 i_data1 : TEXCOORD6;
vec4 i_data2 : TEXCOORD5;
vec4 i_data3 : TEXCOORD4;
