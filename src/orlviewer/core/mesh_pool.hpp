#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include <glm/mat4x4.hpp>

namespace ORL::viewer_core
{

// Metadata-only mesh inventory entry. Geometry lives in the run-mode store
// and is reached through MeshGeometryProvider, never through this record.
struct MeshReference {
    std::string name;
    std::filesystem::path source_path;
    std::uint32_t source_submesh = 0;
    glm::mat4 model{1.0f};
    std::size_t vertex_count = 0;
    std::size_t index_count = 0;
};

// Explicit mesh inventory for a scene. Meshes are assets, not hierarchy
// nodes: registering one here never creates or implies a parent/child
// relationship. The pool is part of the shared core state so GUI and
// headless sessions expose the same mesh identity and lifecycle.
class MeshPool final {
public:
    void clear();

    bool add(MeshReference mesh);
    bool remove(std::string_view name);
    const MeshReference* find(std::string_view name) const;
    bool contains(std::string_view name) const {
        return find(name) != nullptr;
    }

    bool set_source_path(
        std::string_view name, std::filesystem::path source_path);
    bool set_source_submesh(std::string_view name, std::uint32_t submesh);
    bool set_model(std::string_view name, const glm::mat4& model);
    bool set_counts(
        std::string_view name,
        std::size_t vertex_count,
        std::size_t index_count);

    const std::vector<MeshReference>& meshes() const { return meshes_; }

    std::uint64_t revision() const { return revision_; }

private:
    MeshReference* find_mutable(std::string_view name);

    std::vector<MeshReference> meshes_;
    std::uint64_t revision_ = 1;
};

} // namespace ORL::viewer_core
