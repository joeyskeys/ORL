#include "scene_mesh_batches.hpp"

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "asset_mgr/drawable_mgr.h"
#include "vk_ins/context.hpp"

namespace ORL
{
namespace
{

constexpr std::string_view kBatchPrefix = "orl_scene_batch_";

std::string batch_name(std::uint32_t stride, std::uint32_t position_offset)
{
    return std::string{kBatchPrefix} + std::to_string(stride) + "_"
        + std::to_string(position_offset);
}

} // namespace

SceneMeshBatches::SceneMeshBatches(vkkk::Context& context)
    : context_(context)
{
}

void SceneMeshBatches::set_enabled(bool enabled)
{
    enabled_ = enabled;
    if (!enabled_) {
        clear();
    }
}

bool SceneMeshBatches::rebuild(const vkkk::DrawableMgr& meshes)
{
    if (!enabled_) {
        return true;
    }

    std::vector<std::string> owned;
    owned.reserve(context_.mesh_batches.size());
    for (const auto& [name, _] : context_.mesh_batches) {
        if (name.starts_with(kBatchPrefix)) {
            owned.push_back(name);
        }
    }
    for (const auto& name : owned) {
        context_.destroy_mesh_batch(name);
    }

    // Group every uploaded scene mesh by vertex layout, then build each
    // compatible group in one pass.
    std::map<std::pair<std::uint32_t, std::uint32_t>, std::vector<std::string>>
        groups;
    for (const auto& mesh_name : meshes.mesh_names()) {
        if (excluded_.contains(mesh_name)) {
            continue;
        }
        const vkkk::MeshGPU* mesh = nullptr;
        if (const auto deformable = context_.deformable_meshes.find(mesh_name);
            deformable != context_.deformable_meshes.end())
        {
            mesh = &deformable->second;
        }
        else if (const auto found = context_.meshes.find(mesh_name);
            found != context_.meshes.end())
        {
            mesh = &found->second;
        }
        if (mesh == nullptr
            || mesh->vcnt == 0
            || mesh->icnt == 0
            || mesh->vertex_stride == 0)
        {
            continue;
        }
        groups[{mesh->vertex_stride, mesh->vertex_position_offset}]
            .push_back(mesh_name);
    }

    bool ok = true;
    for (auto& [layout, names] : groups) {
        if (names.size() < 2) {
            continue;
        }
        if (!context_.create_mesh_batch(
                batch_name(layout.first, layout.second), names))
        {
            ok = false;
        }
    }
    return ok;
}

bool SceneMeshBatches::break_mesh(std::string_view mesh_name)
{
    if (mesh_name.empty()) {
        return false;
    }
    excluded_.insert(std::string{mesh_name});
    return context_.unbatch_mesh(std::string{mesh_name});
}

bool SceneMeshBatches::allow_mesh(
    std::string_view mesh_name, const vkkk::DrawableMgr& meshes)
{
    excluded_.erase(std::string{mesh_name});
    return rebuild(meshes);
}

void SceneMeshBatches::clear()
{
    excluded_.clear();
    std::vector<std::string> owned;
    for (const auto& [name, _] : context_.mesh_batches) {
        if (name.starts_with(kBatchPrefix)) {
            owned.push_back(name);
        }
    }
    for (const auto& name : owned) {
        context_.destroy_mesh_batch(name);
    }
}

bool SceneMeshBatches::is_excluded(std::string_view mesh_name) const
{
    return excluded_.contains(std::string{mesh_name});
}

} // namespace ORL
