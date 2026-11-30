#include <catch2/catch_all.hpp>

#include <ORL/frame.h>
#include <ORL/frame_conversion.h>
#include <ORL/frame_glm.h>

using namespace ORL;
using Catch::Approx;

TEST_CASE("frame tests", "[frame]")
{
    SECTION("getting axis") {
        Frame frame;

        REQUIRE(frame.valid());
        REQUIRE(frame.is_right_handed());
        REQUIRE(frame_dx.valid());
        REQUIRE_FALSE(frame_dx.is_right_handed());
        REQUIRE(Frame::get_axis_x_index(frame.flag) == Frame::dir_right);
        REQUIRE(Frame::get_axis_y_index(frame.flag) == Frame::dir_up);
        REQUIRE(Frame::get_axis_z_index(frame.flag) == Frame::dir_in);
    }

    SECTION("construct frame") {
        Frame frame(Frame::dir_in, Frame::dir_right, Frame::dir_up);

        REQUIRE(Frame::get_axis_x_index(frame.flag) == Frame::dir_in);
        REQUIRE(Frame::get_axis_y_index(frame.flag) == Frame::dir_right);
        REQUIRE(Frame::get_axis_z_index(frame.flag) == Frame::dir_up);
        REQUIRE(frame.valid());
        REQUIRE(frame.is_right_handed());
    }

    SECTION("reject invalid or duplicate axes") {
        const Frame invalid(
            Frame::dir_right, Frame::dir_left, Frame::dir_in);
        REQUIRE_FALSE(invalid.valid());
        REQUIRE(invalid.flag == 0);
        REQUIRE_FALSE(invalid.right_handed);

        REQUIRE_FALSE(Frame::validate_dirs(
            Frame::dir_right, Frame::dir_up, Frame::dir_up));
        REQUIRE_FALSE(Frame::validate_flag(0));
    }

    SECTION("compute base change matrix"){
        Frame from = frame_gl;
        Frame to = frame_dx;

        auto base_change_matrix = Frame::get_base_change_matrix(from, to);

        REQUIRE(base_change_matrix[0] == Vec4f(1, 0, 0, 0));
        REQUIRE(base_change_matrix[1] == Vec4f(0, 1, 0, 0));
        REQUIRE(base_change_matrix[2] == Vec4f(0, 0, -1, 0));
        REQUIRE(base_change_matrix[3] == Vec4f(0, 0, 0, 1));

        Vec4f pt(1, 1, 1, 1);
        Vec4f new_pt = base_change_matrix * pt;
        REQUIRE(new_pt == Vec4f(1, 1, -1, 1));
    }

    SECTION("change of basis for transformations") {
        Frame from = frame_gl;
        Frame to = frame_dx;
        auto base_change_matrix = Frame::get_base_change_matrix(from, to);
        auto inverse_base_change_matrix = base_change_matrix.inverse();
        // We're only considering orthogonal basis so we can get inverse of the basis change
        // matrix by just using the transpose
        auto transpose_base_change_matrix = base_change_matrix.transpose();

        Vec4f pt_in_from = {1, 1, 1, 1};
        Mat4f translation_in_from = translate3f(Vec3f(1, 1, 1));
        Vec4f translated_pt_in_to = base_change_matrix * translation_in_from * pt_in_from;
        Vec4f pt_in_to = base_change_matrix * pt_in_from;

        Mat4f translation_in_to_using_inverse = base_change_matrix * translation_in_from * inverse_base_change_matrix;
        Vec4f new_pt_using_inverse = translation_in_to_using_inverse * pt_in_to;
        REQUIRE(new_pt_using_inverse == translated_pt_in_to);

        Mat4f translation_in_to_using_transpose = base_change_matrix * translation_in_from * transpose_base_change_matrix;
        Vec4f new_pt_using_transpose = translation_in_to_using_transpose * pt_in_to;
        REQUIRE(new_pt_using_transpose == translated_pt_in_to);

        Frame another_to = Frame(Frame::dir_right, Frame::dir_in, Frame::dir_up);
        auto base_change_matrix2 = Frame::get_base_change_matrix(from, another_to);
        auto inverse_base_change_matrix2 = base_change_matrix2.inverse();

        Vec4f translated_pt_in_to2 = base_change_matrix2 * translation_in_from * pt_in_from;
        Vec4f pt_in_to2 = base_change_matrix2 * pt_in_from;
        
        Mat4f translation_in_to_using_inverse2 = base_change_matrix2 * translation_in_from * inverse_base_change_matrix2;
        Vec4f new_pt_using_inverse2 = translation_in_to_using_inverse2 * pt_in_to2;
        REQUIRE(new_pt_using_inverse2 == translated_pt_in_to2);
    }

    SECTION("convert geometry, normals, transforms, and rotations") {
        const Frame from = frame_gl;
        const Frame to(
            Frame::dir_up, Frame::dir_out, Frame::dir_right);
        const Vec3f point{1.0f, 2.0f, 3.0f};
        const Vec3f vector{0.0f, 1.0f, 0.0f};
        const Mat4f transform = translate3f(Vec3f{1.0f, 2.0f, 3.0f})
            * rotate3f(Vec3f{0.0f, 1.0f, 0.0f}, 30.0f);

        const Vec3f converted_point =
            frame_convert_point(from, to, point);
        const Vec3f converted_vector =
            frame_convert_vector(from, to, vector);
        const Vec3f converted_normal =
            frame_convert_normal(from, to, vector);
        const Mat4f converted_transform =
            frame_convert_matrix(from, to, transform);

        REQUIRE(frame_convert_point(to, from, converted_point)
            .isApprox(point, 1.0e-5f));
        REQUIRE(frame_convert_vector(to, from, converted_vector)
            .isApprox(vector, 1.0e-5f));
        REQUIRE(frame_convert_normal(to, from, converted_normal)
            .isApprox(vector, 1.0e-5f));
        REQUIRE(frame_convert_normal(from, to, Vec3f::Zero())
            .isApprox(Vec3f::Zero(), 1.0e-5f));
        REQUIRE(frame_convert_matrix(to, from, converted_transform)
            .isApprox(transform, 1.0e-5f));

        const glm::quat rotation = glm::angleAxis(
            glm::radians(30.0f), glm::vec3{0.0f, 1.0f, 0.0f});
        const glm::quat converted_rotation =
            frame_convert_quaternion(from, to, rotation);
        const glm::quat round_trip =
            frame_convert_quaternion(to, from, converted_rotation);
        REQUIRE((glm::length(round_trip - rotation) < 1.0e-5f
            || glm::length(round_trip + rotation) < 1.0e-5f));

        const FrameTrs trs{
            {1.0f, 2.0f, 3.0f}, rotation, {2.0f, 1.0f, 0.5f}};
        const FrameTrs converted_trs = frame_convert_trs(from, to, trs);
        const FrameTrs round_trip_trs =
            frame_convert_trs(to, from, converted_trs);
        REQUIRE(glm::length(round_trip_trs.translation - trs.translation)
            < 1.0e-5f);
        REQUIRE(glm::length(round_trip_trs.scale - trs.scale)
            < 1.0e-5f);
    }
}