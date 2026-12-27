R"glsl(
#version 330 core

layout (location = 0) in vec3 aPos;

layout (std140) uniform ViewProjection {
    mat4 view;
    mat4 projection;
    mat4 viewProjection;
    vec3 cameraPos;
};

uniform float pointSize = 1.0;

void main() {
    gl_Position = viewProjection * vec4(aPos, 1.0);
    gl_PointSize = pointSize;
}
)glsl"
