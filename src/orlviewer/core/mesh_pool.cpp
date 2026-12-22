#include "mesh_pool.hpp"

#include <algorithm>
#include <utility>

namespace ORL::viewer_core
{

void MeshPool::clear() {
    meshes_.clear();
    ++revision_;
}

bool MeshPool::add(MeshAsset mesh) {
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
        [name](const MeshAsset& mesh) { return mesh.name == name; });
    if (found == meshes_.end()) {
        return false;
    }
    meshes_.erase(found);
    ++revision_;
    return true;
}

const MeshAsset* MeshPool::find(std::string_view name) const {
    const auto found = std::find_if(
        meshes_.begin(), meshes_.end(),
        [name](const MeshAsset& mesh) { return mesh.name == name; });
    return found == meshes_.end() ? nullptr : &*found;
}

MeshAsset* MeshPool::find(std::string_view name) {
    const auto found = std::find_if(
        meshes_.begin(), meshes_.end(),
        [name](const MeshAsset& mesh) { return mesh.name == name; });
    return found == meshes_.end() ? nullptr : &*found;
}

} // namespace ORL::viewer_core
