R"glsl(
#version 330 core

in vec2 vTexCoord;
out vec4 FragColor;

uniform sampler2D colorTex;
uniform sampler2D depthTex;
uniform vec2 texelSize;
uniform float edlStrength = 1.0;
uniform float nearPlane = 0.1;
uniform float farPlane = 1000.0;
uniform bool isOrtho = false;

uniform vec2 uvMin = vec2(0.0);
uniform vec2 uvMax = vec2(1.0);

float LinearizeDepth(float depth) {
    if (isOrtho)
        return depth * max(farPlane - nearPlane, 1e-4) + 1e-3;
    float zNdc = depth * 2.0 - 1.0;
    return (2.0 * nearPlane * farPlane) / max(farPlane + nearPlane - zNdc * (farPlane - nearPlane), 1e-6);
}

void main() {
    vec4 baseColor = texture(colorTex, vTexCoord);
    float centerDepth = texture(depthTex, vTexCoord).r;
    gl_FragDepth = centerDepth;
    if (centerDepth >= 0.99999 || edlStrength <= 0.0) {
        FragColor = baseColor;
        return;
    }

    float centerLog = log2(max(LinearizeDepth(centerDepth), 1e-6));
    float radius = 1.5;
    const vec2 offsets[8] = vec2[8](
        vec2( 1.0,  0.0), vec2(-1.0,  0.0),
        vec2( 0.0,  1.0), vec2( 0.0, -1.0),
        vec2( 0.7071,  0.7071), vec2(-0.7071,  0.7071),
        vec2( 0.7071, -0.7071), vec2(-0.7071, -0.7071)
    );

    float response = 0.0;
    int validNeighbors = 0;
    for (int i = 0; i < 8; ++i) {
        vec2 uv = clamp(vTexCoord + offsets[i] * texelSize * radius, uvMin, uvMax);
        float nd = texture(depthTex, uv).r;
        if (nd < 0.99999) {
            float nLog = log2(max(LinearizeDepth(nd), 1e-6));
            response += max(0.0, centerLog - nLog);
            ++validNeighbors;
        }
    }
    if (validNeighbors > 0)
        response /= float(validNeighbors);

    float shade = exp(-response * edlStrength * 150.0);
    FragColor = vec4(baseColor.rgb * shade, baseColor.a);
}
)glsl"
