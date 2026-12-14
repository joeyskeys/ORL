#version 450

layout(binding = 0) uniform CameraUBO {
    mat4 view;
    mat4 proj;
} ubo;

struct ControllerDrawData {
    mat4 model;
    vec4 value;
};

layout(std430, binding = 1) readonly buffer ControllerDraws {
    ControllerDrawData values[];
} draw_buf;

layout(location = 0) in vec3 inPosition;
layout(location = 0) flat out vec4 fragColor;

void main() {
    const ControllerDrawData draw =
        draw_buf.values[gl_InstanceIndex];
    fragColor = draw.value;
    gl_Position = ubo.proj * ubo.view * draw.model
        * vec4(inPosition, 1.0);
}
