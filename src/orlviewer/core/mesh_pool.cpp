#include "mesh_pool.hpp"

#include <algorithm>
#include <utility>

namespace ORL::viewer_core
{

void MeshPool::clear() {
    meshes_.clear();
    asset_trees_.clear();
    ++revision_;
}

bool MeshPool::add(MeshReference mesh) {
    if (mesh.name.empty() || contains(mesh.name)) {
        return false;
    }
    meshes_.push_back(std::move(mesh));
    ++revision_;
    return true;
}

bool MeshPool::remove(std::string_view name) {
    const auto found = std::find_if(
        meshes_.begin(), meshes_.end(),
        [name](const MeshReference& mesh) { return mesh.name == name; });
    if (found == meshes_.end()) {
        return false;
    }
    meshes_.erase(found);
    ++revision_;
    return true;
}

const MeshReference* MeshPool::find(std::string_view name) const {
    const auto found = std::find_if(
        meshes_.begin(), meshes_.end(),
        [name](const MeshReference& mesh) { return mesh.name == name; });
    return found == meshes_.end() ? nullptr : &*found;
}

MeshReference* MeshPool::find_mutable(std::string_view name) {
    const auto found = std::find_if(
        meshes_.begin(), meshes_.end(),
        [name](const MeshReference& mesh) { return mesh.name == name; });
    return found == meshes_.end() ? nullptr : &*found;
}

bool MeshPool::set_source_path(
    std::string_view name, std::filesystem::path source_path)
{
    auto* mesh = find_mutable(name);
    if (mesh == nullptr) {
        return false;
    }
    mesh->source_path = std::move(source_path);
    ++revision_;
    return true;
}

bool MeshPool::set_source_submesh(
    std::string_view name, std::uint32_t submesh)
{
    auto* mesh = find_mutable(name);
    if (mesh == nullptr) {
        return false;
    }
    mesh->source_submesh = submesh;
    ++revision_;
    return true;
}

bool MeshPool::set_model(std::string_view name, const glm::mat4& model) {
    auto* mesh = find_mutable(name);
    if (mesh == nullptr) {
        return false;
    }
    mesh->model = model;
    ++revision_;
    return true;
}

bool MeshPool::set_counts(
    std::string_view name,
    std::size_t vertex_count,
    std::size_t index_count)
{
    auto* mesh = find_mutable(name);
    if (mesh == nullptr) {
        return false;
    }
    mesh->vertex_count = vertex_count;
    mesh->index_count = index_count;
    ++revision_;
    return true;
}

bool MeshPool::set_source_prim(
    std::string_view name, std::string source_prim)
{
    auto* mesh = find_mutable(name);
    if (mesh == nullptr) {
        return false;
    }
    mesh->source_prim = std::move(source_prim);
    ++revision_;
    return true;
}

const MeshPoolNode* find_mesh_pool_node(
    const MeshPoolNode& node, std::string_view prim_path)
{
    if (!prim_path.empty() && node.prim_path == prim_path) {
        return &node;
    }
    for (const auto& child : node.children) {
        if (const auto* found = find_mesh_pool_node(child, prim_path)) {
            return found;
        }
    }
    return nullptr;
}

bool MeshPool::add_asset_tree(MeshPoolAssetTree tree) {
    if (tree.name.empty() || tree.source_path.empty()) {
        return false;
    }
    const auto found = std::find_if(
        asset_trees_.begin(), asset_trees_.end(),
        [&tree](const MeshPoolAssetTree& existing) {
            return existing.source_path == tree.source_path;
        });
    if (found != asset_trees_.end()) {
        *found = std::move(tree);
    } else {
        asset_trees_.push_back(std::move(tree));
    }
    ++revision_;
    return true;
}

} // namespace ORL::viewer_core
