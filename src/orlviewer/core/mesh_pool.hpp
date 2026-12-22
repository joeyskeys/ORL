#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "orlrig/mesh.hpp"

namespace ORL::viewer_core
{

// Renderer-independent mesh data held by the shared scene inventory.  A
// renderer may mirror this record into GPU resources, while a headless
// session can consume it directly.
struct MeshAsset {
    std::string name;
    std::filesystem::path source_path;
    orlrig::MeshData data;
};

// Explicit mesh inventory for a scene.  Meshes are assets, not hierarchy
// nodes: registering one here never creates or implies a parent/child
// relationship.  The pool is part of the shared core state so GUI and
// headless sessions expose the same mesh data and lifecycle.
class MeshPool final {
public:
    void clear();

    bool add(MeshAsset mesh);
    bool remove(std::string_view name);
    const MeshAsset* find(std::string_view name) const;
    MeshAsset* find(std::string_view name);
    bool contains(std::string_view name) const {
        return find(name) != nullptr;
    }

    const std::vector<MeshAsset>& meshes() const { return meshes_; }
    std::vector<MeshAsset>& meshes() { return meshes_; }

    std::uint64_t revision() const { return revision_; }

private:
    std::vector<MeshAsset> meshes_;
    std::uint64_t revision_ = 1;
};

} // namespace ORL::viewer_core
