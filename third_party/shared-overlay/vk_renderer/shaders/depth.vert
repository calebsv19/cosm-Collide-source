#version 450
layout(push_constant) uniform PushConstants { vec2 screenSize; } pc;
layout(location=0) in vec3 inPosition;
layout(location=1) in vec4 inColor;
layout(location=0) out vec4 fsColor;
void main() {
    gl_Position = vec4(inPosition.xy / pc.screenSize * 2.0 - 1.0, inPosition.z, 1.0);
    fsColor = inColor;
}
