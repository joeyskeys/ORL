#pragma once

#include <array>

#include "ORL/mathutils.h"

namespace ORL
{

class Frame {
public:
    constexpr Frame() = default;
    constexpr Frame(const uint32_t dir_x, const uint32_t dir_y,
        const uint32_t dir_z)
        : right_handed(handedness_for_dirs(dir_x, dir_y, dir_z))
        , flag(validate_dirs(dir_x, dir_y, dir_z)
            ? create_flag(dir_x, dir_y, dir_z) : 0)
    {
    }

public:
    // We use a uint32_t type to record the frame axis info
    // Only the lower 12 bits is used: 0x 0 Z Y X
    // Each four bits records a index indicating the direction of
    // cooresponding axis

    static constexpr uint32_t axis_x_mask = 0x0000000F;
    static constexpr uint32_t axis_y_mask = 0x000000F0;
    static constexpr uint32_t axis_z_mask = 0x00000F00;
    static constexpr uint32_t axis_masks[3] = {
        axis_x_mask,
        axis_y_mask,
        axis_z_mask
    };

    template <uint32_t stride>
    inline static constexpr uint32_t get_axis_index(const uint32_t frame_flag) {
        return (frame_flag & axis_masks[stride]) >> (stride << 2);
    }

    static constexpr auto get_axis_x_index = get_axis_index<0>;
    static constexpr auto get_axis_y_index = get_axis_index<1>;
    static constexpr auto get_axis_z_index = get_axis_index<2>;

    // Index for the six direction of possible axis is encoded
    // in the following graph:
    //
    //              up 0b0100 |   / 0b1000 out
    //                        |  /
    //                        | /
    //                        |/
    // left 0b0011 ___________|___________ 0b0010 right
    //                       /|
    //                      / |
    //                     /  |
    //                    /   |
    //         in 0b1001 /    | 0b0101 down
    //
    // A more straightforward explaination will be like this:
    // 0b in/out_bit up/down_bit left/right_bit sign_bit

    constexpr static uint32_t dir_right = 0b0010;
    constexpr static uint32_t dir_left  = 0b0011;
    constexpr static uint32_t dir_up    = 0b0100;
    constexpr static uint32_t dir_down  = 0b0101;
    constexpr static uint32_t dir_out   = 0b1000;
    constexpr static uint32_t dir_in    = 0b1001;
    constexpr static uint32_t orientation_bits_mask = 0b1110;

    inline constexpr static bool is_direction(const uint32_t direction) {
        return direction == dir_right || direction == dir_left
            || direction == dir_up || direction == dir_down
            || direction == dir_out || direction == dir_in;
    }

    inline constexpr static uint32_t orientation(
        const uint32_t direction)
    {
        return direction & orientation_bits_mask;
    }

    inline constexpr static int orientation_index(
        const uint32_t direction)
    {
        switch (orientation(direction)) {
        case dir_right & orientation_bits_mask:
            return 0;
        case dir_up & orientation_bits_mask:
            return 1;
        case dir_in & orientation_bits_mask:
            return 2;
        default:
            return -1;
        }
    }

    inline constexpr static int direction_sign(
        const uint32_t direction)
    {
        // The default ORL/OpenGL/Maya basis is right, up, in.  The encoded
        // sign bit is uniform for the lateral and vertical axes, while the
        // positive depth direction is `in` (not `out`).
        if (orientation(direction) == (dir_in & orientation_bits_mask)) {
            return direction == dir_in ? 1 : -1;
        }
        return (direction & 1u) == 0u ? 1 : -1;
    }

    inline constexpr static int permutation_sign(
        const int x, const int y, const int z)
    {
        return (x == 0 && y == 1 && z == 2)
            || (x == 1 && y == 2 && z == 0)
            || (x == 2 && y == 0 && z == 1)
            ? 1 : -1;
    }

    inline constexpr static bool handedness_for_dirs(
        const uint32_t dir_x, const uint32_t dir_y,
        const uint32_t dir_z)
    {
        if (!validate_dirs(dir_x, dir_y, dir_z)) {
            return false;
        }
        const int sign = direction_sign(dir_x)
            * direction_sign(dir_y) * direction_sign(dir_z)
            * permutation_sign(
                orientation_index(dir_x),
                orientation_index(dir_y),
                orientation_index(dir_z));
        return sign > 0;
    }

    /*
    inline constexpr static bool validate_frame(const uint32_t frame_flag) {
        return ((get_axis_x_index(frame_flag) | get_axis_y_index(frame_flag) |
            get_axis_z_index(frame_flag)) & orientation_bits_mask) == orientation_bits_mask;
    }
    */

    inline constexpr static bool validate_dirs(const uint32_t dir_x, const uint32_t dir_y, const uint32_t dir_z) {
        if (!is_direction(dir_x) || !is_direction(dir_y)
            || !is_direction(dir_z))
        {
            return false;
        }
        const auto axes = orientation(dir_x)
            | orientation(dir_y) | orientation(dir_z);
        return axes == orientation_bits_mask
            && orientation(dir_x) != orientation(dir_y)
            && orientation(dir_x) != orientation(dir_z)
            && orientation(dir_y) != orientation(dir_z);
    }

    inline constexpr bool valid() const {
        return validate_flag(flag)
            && right_handed == handedness_for_flag(flag);
    }

    inline constexpr bool same_basis(const Frame& other) const {
        return flag == other.flag;
    }

    inline constexpr bool is_right_handed() const {
        return handedness_for_flag(flag);
    }

    inline constexpr static bool validate_flag(const uint32_t frame_flag) {
        return validate_dirs(
            get_axis_x_index(frame_flag),
            get_axis_y_index(frame_flag),
            get_axis_z_index(frame_flag));
    }

    inline constexpr static bool handedness_for_flag(
        const uint32_t frame_flag)
    {
        return handedness_for_dirs(
            get_axis_x_index(frame_flag),
            get_axis_y_index(frame_flag),
            get_axis_z_index(frame_flag));
    }

    inline constexpr static uint32_t create_flag(const uint32_t dir_x, const uint32_t dir_y, const uint32_t dir_z) {
        return (dir_z << 8) | (dir_y << 4) | dir_x;
    }

    const static Mat4f get_base_change_matrix(const Frame& from, const Frame& to) {
        if (!from.valid() || !to.valid()) {
            return Mat4f::Identity();
        }
        // The change base matrix is composed by represent to-frame's axes
        // in from-frame
        const auto to_x_axis = get_axis_x_index(to.flag);
        const auto to_y_axis = get_axis_y_index(to.flag);
        const auto to_z_axis = get_axis_z_index(to.flag);
        const std::array<uint32_t, 3> to_axes = {to_x_axis, to_y_axis, to_z_axis};
        const auto from_x_axis = get_axis_x_index(from.flag);
        const auto from_y_axis = get_axis_y_index(from.flag);
        const auto from_z_axis = get_axis_z_index(from.flag);
        const std::array<uint32_t, 3> from_axes = {from_x_axis, from_y_axis, from_z_axis};

        // The matrix to store the result
        Mat4f ret = Mat4f::Identity();

        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                // calculation below will need negative numbers
                const int to_axis = to_axes[i];
                const int from_axis = from_axes[j];
                if ((from_axis & orientation_bits_mask) == (to_axis & orientation_bits_mask)) {
                    Vec4f new_axis = 0;
                    new_axis[j] = static_cast<Vec3f::ScalarType>(1 - 2 * static_cast<int>((from_axis & 1) ^ (to_axis & 1)));
                    ret[i] = new_axis;
                    break;
                }
            }
        }

        return ret;
    }

public:
    // We take the following frame as the default coordinate system
    // which is the same as OpenGL and Maya
    //
    //              |+y
    //              |
    //              |
    //              |
    //              |___________+x
    //             /
    //            /
    //           /
    //          /
    //         /+z
    //
    bool right_handed = true;

    uint32_t flag = 0x00000942;
};

constexpr static Frame frame_gl = Frame();
constexpr static Frame frame_dx = Frame(Frame::dir_right, Frame::dir_up, Frame::dir_out);

}