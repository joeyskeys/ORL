#pragma once

#include <string>
#include <string_view>

#include "asset_mgr/drawable_mgr.h"
#include "core/mesh_geometry_provider.hpp"
#include "core/scene_model.hpp"
#include "vk_ins/context.hpp"

namespace ORL
{

// Viewer rest-geometry access. DrawableMgr owns the CPU/GPU mesh copies.
// Rest queries read the GPU rest buffer when a context is available so a
// posed CPU copy is never returned as the rest pose.
class ViewerMeshGeometryProvider final
    : public viewer_core::MeshGeometryProvider {
public:
    ViewerMeshGeometryProvider(
        vkkk::DrawableMgr& meshes,
        viewer_core::SceneModel& scene,
        vkkk::Context* context);

    std::optional<orlrig::MeshData> rest_geometry(
        std::string_view mesh_id,
        bool need_indices,
        std::string* error = nullptr) override;
    std::optional<exec::DeviceBufferView> device_rest_positions(
        std::string_view mesh_id,
        std::string* error = nullptr) override;
    std::optional<exec::DeviceBufferView> device_indices(
        std::string_view mesh_id,
        std::string* error = nullptr) override;
    bool write_evaluated_positions(
        std::string_view mesh_id,
        const viewer_core::EvaluatedPositionSource& source,
        std::string* error = nullptr) override;
    std::optional<orlrig::MeshData> evaluated_geometry(
        std::string_view mesh_id,
        std::string* error = nullptr) override;

    std::size_t vertex_count(std::string_view mesh_id) const override;
    std::size_t index_count(std::string_view mesh_id) const override;
    std::uint64_t geometry_revision(std::string_view mesh_id) const override;

private:
    bool set_error(std::string* error, std::string message) const;
    bool extract_cpu_mesh(
        const vkkk::Mesh& mesh,
        const glm::mat4& model,
        bool need_indices,
        orlrig::MeshData& destination,
        std::string* error) const;

    vkkk::DrawableMgr& meshes_;
    viewer_core::SceneModel& scene_;
    vkkk::Context* context_ = nullptr;
};

} // namespace ORL
