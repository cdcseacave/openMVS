R"glsl(
#version 330 core

in vec2 texCoord;
in vec3 normal;
in vec3 viewDir;

out vec4 FragColor;

uniform sampler2D diffuseTexture;
uniform bool wireframe = false;
uniform bool applyShading = false;

void main() {
    if (wireframe) {
        FragColor = vec4(0.0, 0.0, 0.0, 1.0);
        return;
    }
    vec3 color = texture(diffuseTexture, texCoord).rgb;
    if (applyShading) {
        vec3 V = normalize(viewDir);
        vec3 N = normalize(normal);
        if (dot(N, V) < 0.0)
            N = -N;
        float shade = 0.35 + 0.65 * max(dot(N, V), 0.0);
        color *= shade;
    }
    FragColor = vec4(color, 1.0);
}
)glsl"
