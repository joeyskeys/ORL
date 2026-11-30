#pragma once

#include "ORL/frame.h"

namespace ORL
{

// A frame change maps coordinates expressed in `from` into coordinates
// expressed in `to`. Frame bases are orthonormal, but the explicit inverse
// keeps the matrix contract correct for affine transforms as well.
inline Mat4f frame_change_matrix(const Frame& from, const Frame& to) {
    return Frame::get_base_change_matrix(from, to);
}

inline Mat3f frame_linear_matrix(const Frame& from, const Frame& to) {
    const Mat4f change = frame_change_matrix(from, to);
    return Mat3f{change.block<3, 3>(0, 0)};
}

inline Vec3f frame_convert_point(
    const Frame& from, const Frame& to, const Vec3f& point)
{
    const Vec4f homogeneous{
        point.x(), point.y(), point.z(), 1.0f};
    return Vec3f{(frame_change_matrix(from, to) * homogeneous).template head<3>()};
}

inline Vec3f frame_convert_vector(
    const Frame& from, const Frame& to, const Vec3f& vector)
{
    const Vec4f homogeneous{
        vector.x(), vector.y(), vector.z(), 0.0f};
    return Vec3f{(frame_change_matrix(from, to) * homogeneous).template head<3>()};
}

inline Vec3f frame_convert_normal(
    const Frame& from, const Frame& to, const Vec3f& normal)
{
    const Mat3f linear = frame_linear_matrix(from, to);
    const Vec3f converted = linear.inverse().transpose() * normal;
    const auto length = converted.norm();
    return length > 1.0e-8f
        ? Vec3f{converted / length}
        : Vec3f::Zero();
}

inline Mat4f frame_convert_matrix(
    const Frame& from, const Frame& to, const Mat4f& matrix)
{
    const Mat4f change = frame_change_matrix(from, to);
    return change * matrix * change.inverse();
}

inline bool frame_change_is_reflection(
    const Frame& from, const Frame& to)
{
    return frame_linear_matrix(from, to).determinant() < 0.0f;
}

} // namespace ORL
