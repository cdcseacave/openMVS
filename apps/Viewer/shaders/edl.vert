R"glsl(
#version 330 core

out vec2 vTexCoord;

void main() {
    // Fullscreen triangle from gl_VertexID (0, 1, 2) without a VBO
    vec2 pos = vec2((gl_VertexID == 1) ? 3.0 : -1.0, (gl_VertexID == 2) ? 3.0 : -1.0);
    vTexCoord = pos * 0.5 + 0.5;
    gl_Position = vec4(pos, 0.0, 1.0);
}
)glsl"
