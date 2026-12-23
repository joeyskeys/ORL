#include "viewer_mesh_geometry_provider.hpp"

#include <utility>
#include <vector>

#include "concepts/mesh.h"

namespace ORL
{
namespace
{

int vertex_float_offset(const vkkk::Mesh& mesh) {
    int offset = 0;
    for (const auto component : mesh.comps) {
        if (component == vkkk::VERTEX) {
            return offset;
        }
        offset += static_cast<int>(vkkk::comp_sizes[component]);
    }
    return -1;
}

} // namespace

ViewerMeshGeometryProvider::ViewerMeshGeometryProvider(
    vkkk::DrawableMgr& meshes,
    viewer_core::SceneModel& scene,
    vkkk::Context* context)
    : meshes_(meshes)
    , scene_(scene)
    , context_(context)
{
}

bool ViewerMeshGeometryProvider::set_error(
    std::string* error, std::string message) const
{
    if (error != nullptr) {
        *error = std::move(message);
    }
    return false;
}

bool ViewerMeshGeometryProvider::extract_cpu_mesh(
    const vkkk::Mesh& mesh,
    const glm::mat4& model,
    bool need_indices,
    orlrig::MeshData& destination,
    std::string* error) const
{
    const int offset = vertex_float_offset(mesh);
    if (offset < 0 || mesh.vbuf == nullptr || mesh.vcnt == 0) {
        return set_error(error, "Viewer mesh geometry is unavailable");
    }
    destination.model = model;
    destination.positions.resize(mesh.vcnt);
    for (std::uint32_t vertex = 0; vertex < mesh.vcnt; ++vertex) {
        const float* source =
            mesh.vbuf + vertex * mesh.comp_size + offset;
        destination.positions[vertex] = {
            source[0], source[1], source[2]};
    }
    if (need_indices && mesh.ibuf != nullptr && mesh.icnt != 0) {
        destination.indices.assign(
            mesh.ibuf, mesh.ibuf + mesh.icnt * 3);
    }
    return true;
}

std::optional<orlrig::MeshData> ViewerMeshGeometryProvider::rest_geometry(
    std::string_view mesh_id, bool need_indices, std::string* error)
{
    const auto* reference = scene_.find_mesh(mesh_id);
    auto* mesh = meshes_.find_mesh(std::string{mesh_id});
    if (reference == nullptr || mesh == nullptr) {
        set_error(error, "Viewer mesh geometry is unavailable");
        return std::nullopt;
    }

    orlrig::MeshData result;
    if (context_ != nullptr && mesh->vcnt != 0 && mesh->comp_size != 0) {
        const auto vertex_bytes =
            static_cast<std::size_t>(mesh->vcnt) * mesh->comp_size
            * sizeof(float);
        std::vector<float> vertices(mesh->vcnt * mesh->comp_size);
        std::vector<std::uint32_t> indices(
            need_indices ? static_cast<std::size_t>(mesh->icnt) * 3u : 0u);
        if (context_->read_mesh_rest_vertices(
                std::string{mesh_id}, vertices.data(), vertex_bytes)
            && (!need_indices || indices.empty()
                || context_->read_mesh_indices(
                    std::string{mesh_id}, indices.data(),
                    indices.size() * sizeof(std::uint32_t))))
        {
            const int offset = vertex_float_offset(*mesh);
            if (offset < 0) {
                set_error(error, "Viewer mesh has no vertex component");
                return std::nullopt;
            }
            result.model = reference->model;
            result.positions.resize(mesh->vcnt);
            for (std::uint32_t vertex = 0; vertex < mesh->vcnt; ++vertex) {
                const float* source =
                    vertices.data() + vertex * mesh->comp_size + offset;
                result.positions[vertex] = {
                    source[0], source[1], source[2]};
            }
            if (need_indices) {
                result.indices = std::move(indices);
            }
            return result;
        }
    }

    const bool restored = !mesh->cpu_data_resident()
        && context_ != nullptr
        && meshes_.restore_cpu_mesh(context_, std::string{mesh_id});
    if (!mesh->cpu_data_resident()
        || !extract_cpu_mesh(*mesh, reference->model, need_indices,
            result, error))
    {
        if (restored) {
            meshes_.release_cpu_mesh(std::string{mesh_id});
        }
        if (error != nullptr && error->empty()) {
            *error = "Viewer mesh geometry is unavailable";
        }
        return std::nullopt;
    }
    if (restored) {
        meshes_.release_cpu_mesh(std::string{mesh_id});
    }
    return result;
}

std::optional<exec::DeviceBufferView>
ViewerMeshGeometryProvider::device_rest_positions(
    std::string_view, std::string* error)
{
    set_error(error, "Viewer device mesh views stay on the existing GPU path");
    return std::nullopt;
}

std::optional<exec::DeviceBufferView>
ViewerMeshGeometryProvider::device_indices(
    std::string_view, std::string* error)
{
    set_error(error, "Viewer device mesh views stay on the existing GPU path");
    return std::nullopt;
}

bool ViewerMeshGeometryProvider::write_evaluated_positions(
    std::string_view,
    const viewer_core::EvaluatedPositionSource&,
    std::string* error)
{
    return set_error(error,
        "Viewer evaluated positions stay on the existing display path");
}

std::optional<orlrig::MeshData>
ViewerMeshGeometryProvider::evaluated_geometry(
    std::string_view mesh_id, std::string* error)
{
    return rest_geometry(mesh_id, true, error);
}

std::size_t ViewerMeshGeometryProvider::vertex_count(
    std::string_view mesh_id) const
{
    const auto* mesh = meshes_.find_mesh(std::string{mesh_id});
    return mesh == nullptr ? 0 : mesh->vcnt;
}

std::size_t ViewerMeshGeometryProvider::index_count(
    std::string_view mesh_id) const
{
    const auto* mesh = meshes_.find_mesh(std::string{mesh_id});
    return mesh == nullptr ? 0 : static_cast<std::size_t>(mesh->icnt) * 3u;
}

std::uint64_t ViewerMeshGeometryProvider::geometry_revision(
    std::string_view mesh_id) const
{
    return scene_.find_mesh(mesh_id) == nullptr ? 0 : scene_.revision();
}

} // namespace ORL
