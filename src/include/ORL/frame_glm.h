#pragma once

#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/mat3x3.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

#include "ORL/frame_conversion.h"

namespace ORL
{

inline glm::mat4 to_glm_matrix(const Mat4f& value) {
    glm::mat4 result{1.0f};
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) {
            result[column][row] = value(row, column);
        }
    }
    return result;
}

inline glm::mat3 to_glm_matrix(const Mat3f& value) {
    glm::mat3 result{1.0f};
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            result[column][row] = value(row, column);
        }
    }
    return result;
}

inline glm::mat4 frame_change_matrix_glm(
    const Frame& from, const Frame& to)
{
    return to_glm_matrix(frame_change_matrix(from, to));
}

inline glm::mat3 frame_linear_matrix_glm(
    const Frame& from, const Frame& to)
{
    return to_glm_matrix(frame_linear_matrix(from, to));
}

inline glm::vec3 frame_convert_point(
    const Frame& from, const Frame& to, const glm::vec3& point)
{
    return glm::vec3{
        frame_change_matrix_glm(from, to) * glm::vec4{point, 1.0f}};
}

inline glm::vec3 frame_convert_vector(
    const Frame& from, const Frame& to, const glm::vec3& vector)
{
    return glm::vec3{
        frame_change_matrix_glm(from, to) * glm::vec4{vector, 0.0f}};
}

inline glm::vec3 frame_convert_normal(
    const Frame& from, const Frame& to, const glm::vec3& normal)
{
    const glm::mat3 linear = frame_linear_matrix_glm(from, to);
    const glm::vec3 converted =
        glm::transpose(glm::inverse(linear)) * normal;
    const float length = glm::length(converted);
    return length > 1.0e-8f ? converted / length : glm::vec3{0.0f};
}

inline glm::mat4 frame_convert_matrix(
    const Frame& from, const Frame& to, const glm::mat4& matrix)
{
    const glm::mat4 change = frame_change_matrix_glm(from, to);
    return change * matrix * glm::inverse(change);
}

struct FrameTrs {
    glm::vec3 translation{0.0f};
    glm::quat rotation{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec3 scale{1.0f};
};

inline FrameTrs frame_convert_trs(
    const Frame& from, const Frame& to, const FrameTrs& value)
{
    const glm::mat4 matrix =
        glm::translate(glm::mat4{1.0f}, value.translation)
        * glm::mat4_cast(value.rotation)
        * glm::scale(glm::mat4{1.0f}, value.scale);
    const glm::mat4 converted = frame_convert_matrix(from, to, matrix);
    FrameTrs result;
    result.translation = glm::vec3{converted[3]};
    glm::vec3 axes[3] = {
        glm::vec3{converted[0]},
        glm::vec3{converted[1]},
        glm::vec3{converted[2]},
    };
    result.scale = {
        glm::length(axes[0]),
        glm::length(axes[1]),
        glm::length(axes[2])};
    glm::mat3 rotation{1.0f};
    for (int axis = 0; axis < 3; ++axis) {
        if (result.scale[axis] > 1.0e-8f) {
            rotation[axis] = axes[axis] / result.scale[axis];
        }
    }
    result.rotation = glm::normalize(glm::quat_cast(rotation));
    return result;
}

inline glm::quat frame_convert_quaternion(
    const Frame& from, const Frame& to, const glm::quat& quaternion)
{
    const glm::mat3 change = frame_linear_matrix_glm(from, to);
    const glm::mat3 rotation = glm::mat3_cast(quaternion);
    return glm::normalize(glm::quat_cast(
        change * rotation * glm::inverse(change)));
}

} // namespace ORL
