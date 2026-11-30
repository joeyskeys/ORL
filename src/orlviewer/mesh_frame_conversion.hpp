#pragma once

#include <cstdint>
#include <string>
#include <utility>

#include <glm/mat3x3.hpp>
#include <glm/gtc/matrix_inverse.hpp>
#include <glm/vec3.hpp>

#include "ORL/frame_glm.h"
#include "concepts/mesh.h"

namespace ORL
{

// Convert the coordinate representation of an interleaved vkkk mesh in
// place.  The mesh's local coordinates and normals are changed together with
// its index winding, so an object model matrix can be converted independently
// with frame_convert_matrix().
inline bool convert_mesh_to_frame(
    vkkk::Mesh& mesh, const Frame& from, const Frame& to,
    std::string* error = nullptr)
{
    const auto fail = [error](std::string message) {
        if (error != nullptr) {
            *error = std::move(message);
        }
        return false;
    };
    if (!from.valid() || !to.valid()) {
        return fail("Cannot convert a mesh through an invalid coordinate frame");
    }
    if (from.same_basis(to) || mesh.vbuf == nullptr || mesh.vcnt == 0) {
        return true;
    }

    const glm::mat3 linear = frame_linear_matrix_glm(from, to);
    const glm::mat3 normal_matrix = glm::transpose(glm::inverse(linear));
    const bool flip_winding = glm::determinant(linear) < 0.0f;

    int vertex_offset = -1;
    int normal_offset = -1;
    int packed_offset = 0;
    for (const auto component : mesh.comps) {
        if (component == vkkk::VERTEX) {
            vertex_offset = packed_offset;
        } else if (component == vkkk::NORMAL) {
            normal_offset = packed_offset;
        }
        packed_offset += static_cast<int>(vkkk::comp_sizes[component]);
    }
    if (vertex_offset < 0) {
        return fail("Mesh has no vertex component");
    }

    for (std::uint32_t vertex = 0; vertex < mesh.vcnt; ++vertex) {
        float* values = mesh.vbuf + vertex * mesh.comp_size;
        if (vertex_offset >= 0) {
            const glm::vec3 converted =
                linear * glm::vec3{
                    values[vertex_offset + 0],
                    values[vertex_offset + 1],
                    values[vertex_offset + 2]};
            values[vertex_offset + 0] = converted.x;
            values[vertex_offset + 1] = converted.y;
            values[vertex_offset + 2] = converted.z;
        }
        if (normal_offset >= 0) {
            glm::vec3 converted{
                values[normal_offset + 0],
                values[normal_offset + 1],
                values[normal_offset + 2]};
            converted = normal_matrix * converted;
            const float length = glm::length(converted);
            if (length > 1.0e-8f) {
                converted /= length;
            }
            values[normal_offset + 0] = converted.x;
            values[normal_offset + 1] = converted.y;
            values[normal_offset + 2] = converted.z;
        }
    }

    if (flip_winding && mesh.ibuf != nullptr && mesh.icnt != 0) {
        for (std::uint32_t triangle = 0; triangle < mesh.icnt; ++triangle) {
            std::swap(mesh.ibuf[triangle * 3 + 1],
                mesh.ibuf[triangle * 3 + 2]);
        }
    }
    return true;
}

} // namespace ORL
