R"glsl(
#version 330 core

in vec3 fragPos;
in vec3 normal;
in vec3 viewDir;

out vec4 FragColor;

uniform bool wireframe = false;
uniform bool flatShading = false;
uniform vec3 meshColor = vec3(0.8, 0.8, 0.8);

layout (std140) uniform Lighting {
    vec3 lightDirection;
    float lightIntensity;
    vec3 lightColor;
    float ambientStrength;
    vec3 ambientColor;
};

void main() {
    if (wireframe) {
        FragColor = vec4(0.0, 0.0, 0.0, 1.0);
        return;
    }

    vec3 V = normalize(viewDir);
    vec3 rawN = flatShading ? cross(dFdx(fragPos), dFdy(fragPos)) : normal;
    float nLen = length(rawN);
    vec3 N = nLen > 1e-12 ? (rawN / nLen) : V;

    bool isBackFace = dot(N, V) < 0.0;
    if (isBackFace)
        N = -N;

    // Two-sided camera-aligned Blinn-Phong key + ambient lighting (respects UBO fields)
    float ambScale = isBackFace ? ambientStrength * 0.6 : ambientStrength;
    float diffScale = isBackFace ? 0.55 : 0.85;
    float specScale = isBackFace ? 0.0 : 0.18;

    float diff = max(dot(N, V), 0.0);
    float spec = pow(diff, 32.0);

    vec3 baseColor = isBackFace ? mix(meshColor, vec3(0.55, 0.62, 0.72), 0.35) : meshColor;
    vec3 ambient = ambScale * ambientColor;
    vec3 diffuse = diffScale * diff * lightColor * lightIntensity;
    vec3 specular = specScale * spec * lightColor * lightIntensity;

    vec3 color = clamp(baseColor * (ambient + diffuse) + specular, 0.0, 1.0);
    FragColor = vec4(color, 1.0);
}
)glsl"
