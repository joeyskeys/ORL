#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <glm/ext/matrix_clip_space.hpp>
#include <glm/geometric.hpp>
#include <glm/gtc/matrix_inverse.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

#include "ORL/frame_glm.h"
#include "concepts/camera.h"

namespace ORL
{

// World-space unit vector for a Frame semantic direction (right/up/in/...).
// Viewport world axes are the Frame's local +X/+Y/+Z.
inline glm::vec3 frame_world_direction(const Frame& frame, std::uint32_t semantic_dir) {
    const std::uint32_t encoded[3] = {
        Frame::get_axis_x_index(frame.flag),
        Frame::get_axis_y_index(frame.flag),
        Frame::get_axis_z_index(frame.flag),
    };
    const glm::vec3 world[3] = {
        {1.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f},
        {0.0f, 0.0f, 1.0f},
    };
    for (int i = 0; i < 3; ++i) {
        if ((encoded[i] & Frame::orientation_bits_mask)
            != (semantic_dir & Frame::orientation_bits_mask))
        {
            continue;
        }
        const float sign = ((encoded[i] & 1u) == (semantic_dir & 1u)) ? 1.0f : -1.0f;
        return world[i] * sign;
    }
    return {};
}

struct CameraNavigator {
    CameraNavigator(vkkk::Camera& camera, const Frame& frame, bool right_handed)
        : camera(camera)
        , target(camera.pos + camera.front * glm::length(camera.pos))
        , right_handed(right_handed)
        , semantic_right(frame_world_direction(frame, Frame::dir_right))
        , semantic_up(frame_world_direction(frame, Frame::dir_up))
        , semantic_in(frame_world_direction(frame, Frame::dir_in))
    {
        store_persp();
    }

    void convert_coordinate_frame(
        const Frame& from, const Frame& to)
    {
        if (!from.valid() || !to.valid() || from.same_basis(to)) {
            return;
        }
        camera.pos = frame_convert_point(from, to, camera.pos);
        camera.front = glm::normalize(
            frame_convert_vector(from, to, camera.front));
        camera.up = glm::normalize(
            frame_convert_vector(from, to, camera.up));
        target = frame_convert_point(from, to, target);
        persp.pos = frame_convert_point(from, to, persp.pos);
        persp.front = glm::normalize(
            frame_convert_vector(from, to, persp.front));
        persp.up = glm::normalize(
            frame_convert_vector(from, to, persp.up));
        persp.target = frame_convert_point(from, to, persp.target);
        semantic_right = frame_world_direction(to, Frame::dir_right);
        semantic_up = frame_world_direction(to, Frame::dir_up);
        semantic_in = frame_world_direction(to, Frame::dir_in);
        right_handed = to.is_right_handed();
    }

    enum class OrthoView { None, Front, Right, Top };

    struct ViewState {
        glm::vec3 pos{0.0f};
        glm::vec3 front{0.0f, 0.0f, 1.0f};
        glm::vec3 up{0.0f, 1.0f, 0.0f};
        glm::vec3 target{0.0f};
        float fov = 45.0f;
    };

    float screen_x_sign() const {
        return right_handed ? 1.0f : -1.0f;
    }

    glm::vec3 stable_view_up(const glm::vec3& front) const {
        glm::vec3 up = camera.up;
        const float up_length = glm::length(up);
        if (up_length > 1.0e-6f) {
            up /= up_length;
            up -= front * glm::dot(up, front);
            const float orthogonal_length = glm::length(up);
            if (orthogonal_length > 1.0e-6f) {
                return up / orthogonal_length;
            }
        }

        // Recover from a legacy/persisted camera state whose up vector is
        // parallel to the view direction. Choose the semantic axis least
        // aligned with the view so the fallback remains well-conditioned.
        const glm::vec3 candidates[] = {
            semantic_up, semantic_right, semantic_in,
            glm::vec3{0.0f, 1.0f, 0.0f},
            glm::vec3{1.0f, 0.0f, 0.0f},
            glm::vec3{0.0f, 0.0f, 1.0f},
        };
        glm::vec3 best = candidates[0];
        float best_alignment = 1.0f;
        for (const glm::vec3 candidate : candidates) {
            const float candidate_length = glm::length(candidate);
            if (candidate_length <= 1.0e-6f) {
                continue;
            }
            const glm::vec3 normalized = candidate / candidate_length;
            const float alignment = std::abs(glm::dot(normalized, front));
            if (alignment < best_alignment) {
                best = normalized;
                best_alignment = alignment;
            }
        }
        best -= front * glm::dot(best, front);
        const float best_length = glm::length(best);
        return best_length > 1.0e-6f
            ? best / best_length : glm::vec3{0.0f, 1.0f, 0.0f};
    }

    glm::vec3 world_right() const {
        const float front_length = glm::length(camera.front);
        if (front_length <= 1.0e-6f) {
            return {};
        }
        const glm::vec3 front = camera.front / front_length;
        return glm::normalize(glm::cross(front, stable_view_up(front)));
    }

    // Hit the view plane through pivot with a window-space cursor. Uses the
    // live view/proj (current Frame handedness, ortho/persp, Vulkan Y flip)
    // so screen motion matches what is drawn.
    bool window_ray(double cursor_x, double cursor_y, int width, int height,
        glm::vec3& origin, glm::vec3& direction) const
    {
        if (width <= 0 || height <= 0) {
            return false;
        }

        const float ndc_x = static_cast<float>(
            2.0 * cursor_x / static_cast<double>(width) - 1.0);
        const float ndc_y = static_cast<float>(
            2.0 * cursor_y / static_cast<double>(height) - 1.0);
        const glm::mat4 inv = glm::inverse(
            camera.ubo_data.proj * camera.ubo_data.view);

        const auto unproject = [&](float ndc_z, glm::vec3& out) {
            glm::vec4 clip = inv * glm::vec4{ndc_x, ndc_y, ndc_z, 1.0f};
            if (std::abs(clip.w) < 1e-8f) {
                return false;
            }
            out = glm::vec3{clip / clip.w};
            return true;
        };

        glm::vec3 ray_far{};
        if (!unproject(-1.0f, origin) || !unproject(1.0f, ray_far)) {
            return false;
        }

        direction = ray_far - origin;
        const float ray_length = glm::length(direction);
        if (ray_length < 1e-8f) {
            return false;
        }
        direction /= ray_length;
        return true;
    }

    bool plane_hit(double cursor_x, double cursor_y, int width, int height,
        const glm::vec3& point, const glm::vec3& plane_normal,
        glm::vec3& world) const
    {
        const float normal_length = glm::length(plane_normal);
        if (normal_length < 1.0e-6f) {
            return false;
        }

        glm::vec3 ray_origin{};
        glm::vec3 ray_direction{};
        if (!window_ray(cursor_x, cursor_y, width, height,
                ray_origin, ray_direction))
        {
            return false;
        }

        const glm::vec3 normal = plane_normal / normal_length;
        const float denominator = glm::dot(ray_direction, normal);
        if (std::abs(denominator) < 1.0e-6f) {
            return false;
        }

        const float distance =
            glm::dot(point - ray_origin, normal) / denominator;
        world = ray_origin + ray_direction * distance;
        return true;
    }

    bool view_plane_hit(double cursor_x, double cursor_y, int width, int height,
        const glm::vec3& pivot, glm::vec3& world) const
    {
        if (!plane_hit(cursor_x, cursor_y, width, height,
                pivot, camera.front, world))
        {
            return false;
        }
        return glm::dot(world - camera.pos, camera.front) > 0.0f;
    }

    bool project_window(const glm::vec3& world, int width, int height, glm::vec2& window) const {
        if (width <= 0 || height <= 0) {
            return false;
        }
        const glm::vec4 clip = camera.ubo_data.proj * camera.ubo_data.view * glm::vec4{world, 1.0f};
        if (std::abs(clip.w) < 1e-8f) {
            return false;
        }
        const glm::vec3 ndc = glm::vec3{clip / clip.w};
        window.x = (ndc.x * 0.5f + 0.5f) * static_cast<float>(width);
        window.y = (ndc.y * 0.5f + 0.5f) * static_cast<float>(height);
        return true;
    }

    static constexpr float kMinOrthoFov = 0.5f;
    static constexpr float kMaxOrthoFov = 90.0f;

    float ortho_half_height() const {
        const float distance = std::max(0.1f, glm::length(camera.pos - target));
        return distance * std::tan(glm::radians(camera.fov) * 0.5f);
    }

    float ortho_park_distance() const {
        return std::max(50.0f, camera.far * 0.5f);
    }

    void store_persp() {
        persp.pos = camera.pos;
        persp.front = camera.front;
        persp.up = camera.up;
        persp.target = target;
        persp.fov = camera.fov;
    }

    void restore_persp() {
        camera.pos = persp.pos;
        camera.front = persp.front;
        camera.up = persp.up;
        target = persp.target;
        camera.fov = persp.fov;
    }

    void leave_orthographic() {
        restore_persp();
        orthographic = false;
        ortho_view = OrthoView::None;
    }

    void orbit(float dx, float dy) {
        if (orthographic) {
            return;
        }
        const float front_length = glm::length(camera.front);
        const float offset_length = glm::length(camera.pos - target);
        if (front_length <= 1.0e-6f || offset_length <= 1.0e-6f) {
            return;
        }

        const glm::vec3 front = camera.front / front_length;
        const glm::vec3 up = stable_view_up(front);
        const glm::vec3 right_cross = glm::cross(front, up);
        const float right_length = glm::length(right_cross);
        if (right_length <= 1.0e-6f) {
            return;
        }
        const glm::vec3 right = right_cross / right_length;

        const glm::vec3 offset = camera.pos - target;
        const float semantic_up_length = glm::length(semantic_up);
        const glm::vec3 orbit_up = semantic_up_length > 1.0e-6f
            ? semantic_up / semantic_up_length
            : glm::vec3{0.0f, 1.0f, 0.0f};
        const glm::quat yaw = glm::angleAxis(
            -dx * 0.005f * screen_x_sign(), orbit_up);
        const glm::vec3 yawed_right = glm::normalize(yaw * right);
        const glm::quat pitch = glm::angleAxis(-dy * 0.005f, yawed_right);
        const glm::quat rotation = glm::normalize(pitch * yaw);
        camera.pos = target + rotation * offset;
        camera.front = glm::normalize(target - camera.pos);

        // Keep the horizon locked to the active semantic up direction. A
        // freely rotated up vector makes diagonal mouse motion introduce
        // camera roll even though the user is only tumbling the view.
        glm::vec3 horizon_up =
            orbit_up - camera.front * glm::dot(orbit_up, camera.front);
        const float horizon_length = glm::length(horizon_up);
        if (horizon_length > 1.0e-4f) {
            horizon_up /= horizon_length;
            if (glm::dot(horizon_up, up) < 0.0f) {
                horizon_up = -horizon_up;
            }
            camera.up = horizon_up;
        } else {
            // At the pole the world-up projection is undefined. Preserve the
            // continuously rotated basis for that single singular position;
            // the horizon projection takes over again as soon as the view
            // moves away from the pole.
            camera.up = glm::normalize(rotation * up);
            camera.up -= camera.front * glm::dot(camera.up, camera.front);
            camera.up = glm::normalize(camera.up);
        }
    }

    void pan(float dx, float dy) {
        const float scale = orthographic ? ortho_half_height() : glm::length(camera.pos - target);
        const glm::vec3 right = world_right();
        const glm::vec3 up = glm::normalize(glm::cross(right, camera.front));
        const glm::vec3 translation =
            (-right * dx * screen_x_sign() + up * dy) * scale * 0.002f;
        camera.pos += translation;
        target += translation;
    }

    void zoom(float amount) {
        if (orthographic) {
            camera.fov = std::clamp(camera.fov * (1.0f - amount * 0.1f), kMinOrthoFov, kMaxOrthoFov);
            return;
        }
        const glm::vec3 offset = camera.pos - target;
        const float distance = std::max(0.1f, glm::length(offset) * (1.0f - amount * 0.1f));
        camera.pos = target + glm::normalize(offset) * distance;
        camera.front = glm::normalize(target - camera.pos);
    }

    // Place the camera on the semantic "from" axis, looking at the pivot.
    // Numpad 1/3/7: front (from in), right (from right), top (from up).
    // Top uses world +Z as camera up so look-at rebuilds right as +X.
    // Pressing the same view key again returns to perspective.
    void look_front() { toggle_look(OrthoView::Front, semantic_in, semantic_up); }
    void look_right() { toggle_look(OrthoView::Right, semantic_right, semantic_up); }
    void look_top() { toggle_look(OrthoView::Top, semantic_up, {0.0f, 0.0f, 1.0f}); }

    void look_from(glm::vec3 from, glm::vec3 up) {
        const float from_len = glm::length(from);
        const float up_len = glm::length(up);
        if (from_len < 1.0e-6f || up_len < 1.0e-6f) {
            return;
        }
        from /= from_len;
        up /= up_len;
        if (std::abs(glm::dot(from, up)) > 0.99f) {
            up = std::abs(glm::dot(from, semantic_in)) > 0.99f ? semantic_right : semantic_in;
        }

        if (!orthographic) {
            store_persp();
        }
        const float half_h = ortho_half_height();
        const float parked = ortho_park_distance();
        camera.fov = std::clamp(
            glm::degrees(2.0f * std::atan(half_h / parked)), kMinOrthoFov, kMaxOrthoFov);
        camera.pos = target + from * parked;
        camera.front = glm::normalize(target - camera.pos);
        camera.up = glm::normalize(up - camera.front * glm::dot(up, camera.front));
        orthographic = true;
    }

    void toggle_look(OrthoView view, glm::vec3 from, glm::vec3 up) {
        if (orthographic && ortho_view == view) {
            leave_orthographic();
            return;
        }
        look_from(from, up);
        ortho_view = view;
    }

    void update_ubo() {
        if (!orthographic && right_handed) {
            camera.update_ubo_data();
            return;
        }

        if (right_handed) {
            camera.ubo_data.view = glm::lookAt(camera.pos, camera.pos + camera.front, camera.up);
        }
        else {
            camera.ubo_data.view = glm::lookAtLH(camera.pos, camera.pos + camera.front, camera.up);
        }

        if (!orthographic) {
            glm::mat4 proj = glm::perspectiveLH(
                glm::radians(camera.fov), camera.ratio, camera.near, camera.far);
            proj[1][1] *= -1.0f;
            camera.ubo_data.proj = proj;
            return;
        }

        const float distance = std::max(0.1f, glm::length(camera.pos - target));
        const float half_h = distance * std::tan(glm::radians(camera.fov) * 0.5f);
        const float half_w = half_h * std::max(camera.ratio, 1.0e-4f);
        const float ortho_near = std::min(camera.near, distance * 0.01f);
        const float ortho_far = std::max(camera.far, distance * 2.0f);
        // Vulkan clips NDC z to [0, 1]. Default GLM ortho uses OpenGL [-1, 1],
        // which puts the look plane (and the XZ grid in top view) at z <= 0.
        glm::mat4 proj = right_handed
            ? glm::orthoRH_ZO(-half_w, half_w, -half_h, half_h, ortho_near, ortho_far)
            : glm::orthoLH_ZO(-half_w, half_w, -half_h, half_h, ortho_near, ortho_far);
        proj[1][1] *= -1.0f;
        camera.ubo_data.proj = proj;
    }

    vkkk::Camera& camera;
    glm::vec3 target{0.0f};
    bool right_handed = true;
    bool orthographic = false;
    OrthoView ortho_view = OrthoView::None;
    ViewState persp;
    glm::vec3 semantic_right{1.0f, 0.0f, 0.0f};
    glm::vec3 semantic_up{0.0f, 1.0f, 0.0f};
    glm::vec3 semantic_in{0.0f, 0.0f, 1.0f};
};

} // namespace ORL
