R"glsl(
#version 330 core

// Instanced thick line segment expansion (replaces geometry shader and clips against near plane)
layout (location = 0) in vec3 aStart; // divisor 1
layout (location = 1) in vec3 aEnd;   // divisor 1

layout (std140) uniform ViewProjection {
    mat4 view;
    mat4 projection;
    mat4 viewProjection;
    vec3 cameraPos;
};

uniform vec2 viewportSize;
uniform float lineWidth = 2.0;

void main() {
    vec4 clip0 = viewProjection * vec4(aStart, 1.0);
    vec4 clip1 = viewProjection * vec4(aEnd, 1.0);

    // Clip against the near plane (z + w >= 0) in clip space before perspective divide
    float d0 = clip0.z + clip0.w;
    float d1 = clip1.z + clip1.w;
    if (d0 < 0.0 && d1 < 0.0) {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
        return;
    }
    if (d0 < 0.0) {
        float t = d0 / (d0 - d1);
        clip0 = mix(clip0, clip1, t);
    } else if (d1 < 0.0) {
        float t = d0 / (d0 - d1);
        clip1 = mix(clip0, clip1, t);
    }

    // Clamp denominators so segments grazing w = 0 never flip or produce NaN
    float w0 = max(clip0.w, 1e-6);
    float w1 = max(clip1.w, 1e-6);
    vec2 ndc0 = clip0.xy / w0;
    vec2 ndc1 = clip1.xy / w1;
    vec2 segPx = (ndc1 - ndc0) * (viewportSize * 0.5);
    float segLen = length(segPx);
    if (segLen <= 1e-4 || viewportSize.x <= 0.0 || viewportSize.y <= 0.0) {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
        return;
    }

    // Compute perpendicular offset in pixel space so thickness is uniform across aspect ratios
    vec2 dirPx = segPx / segLen;
    vec2 perpPx = vec2(-dirPx.y, dirPx.x);
    float halfWidth = max(0.5, lineWidth * 0.5);
    vec2 ndcOffset = (perpPx * halfWidth * 2.0) / viewportSize;

    // Triangle strip vertices: 0=(start,+), 1=(start,-), 2=(end,+), 3=(end,-)
    bool isEnd = (gl_VertexID & 2) != 0;
    float side = ((gl_VertexID & 1) == 0) ? 1.0 : -1.0;
    vec4 base = isEnd ? clip1 : clip0;
    float w = isEnd ? w1 : w0;
    gl_Position = base + vec4(ndcOffset * (side * w), 0.0, 0.0);
}
)glsl"
