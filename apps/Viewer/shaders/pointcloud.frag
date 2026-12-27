R"glsl(
#version 330 core

in vec3 FragColor;
out vec4 FragColorOut;

void main() {
    vec2 d = gl_PointCoord * 2.0 - 1.0;
    if (dot(d, d) > 1.0)
        discard;
    FragColorOut = vec4(FragColor, 1.0);
}
)glsl"
