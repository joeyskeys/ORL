#version 450

layout(binding = 0) uniform CameraUBO {
    mat4 view;
    mat4 proj;
} camera;

layout(push_constant) uniform ControllerPickModel {
    mat4 model;
} draw;

layout(location = 0) in vec3 inPosition;
layout(location = 0) flat out uint element_id;

void main() {
    element_id = 0u;
    gl_Position = camera.proj * camera.view * draw.model
        * vec4(inPosition, 1.0);
}
