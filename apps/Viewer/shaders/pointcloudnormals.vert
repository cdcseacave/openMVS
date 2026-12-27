R"glsl(
#version 330 core

// Instanced point-normal rendering: 1 packed normal per point (4 bytes GL_INT_2_10_10_10_REV)
// expanded into a 2-vertex line segment via gl_VertexID (0 = base, 1 = base + normal * normalLength).
layout (location = 0) in vec3 aPos;    // divisor 1
layout (location = 1) in vec4 aColor;  // divisor 1 (only alpha confidence is used)
layout (location = 2) in vec3 aNormal; // divisor 1 (packed unit normal)

uniform float normalLength = 0.02;
uniform vec2 confidenceWindow; // normals of points with a confidence outside [x, y] are hidden

// Uniform Block for ViewProjection
layout (std140) uniform ViewProjection {
    mat4 view;
    mat4 projection;
    mat4 viewProjection;
    vec3 cameraPos;
    float padding;
};

void main() {
    if (aColor.a < confidenceWindow.x || aColor.a > confidenceWindow.y) {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
        return;
    }
    vec3 worldPos = aPos + aNormal * (gl_VertexID == 1 ? normalLength : 0.0);
    gl_Position = viewProjection * vec4(worldPos, 1.0);
}
)glsl"
