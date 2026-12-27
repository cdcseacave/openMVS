R"glsl(
#version 330 core

flat in uint vVertexID;
layout (location = 0) out uint outID;

void main() {
    vec2 c = gl_PointCoord - vec2(0.5);
    if (dot(c, c) > 0.25)
        discard;
    outID = vVertexID;
}
)glsl"
