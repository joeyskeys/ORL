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
    // USD prim path when this reference points at a native USD mesh.
    std::string source_prim;
    glm::mat4 model{1.0f};
    std::size_t vertex_count = 0;
    std::size_t index_count = 0;
};

enum class MeshPoolNodeKind : std::uint8_t {
    Asset,
    Prim,
    Mesh,
};

// Display tree for one imported asset. Non-mesh nodes preserve source
// hierarchy and are not mesh-pool inventory entries.
struct MeshPoolNode {
    std::string name;
    std::string prim_path;
    std::string mesh_name;
    MeshPoolNodeKind kind = MeshPoolNodeKind::Prim;
    // Local and world transforms from the source asset. Hierarchy import
    // uses the world matrix for placement and parents children under the
    // created locator or mesh object.
    glm::mat4 local_model{1.0f};
    glm::mat4 world_model{1.0f};
    std::vector<MeshPoolNode> children;
};

const MeshPoolNode* find_mesh_pool_node(
    const MeshPoolNode& node, std::string_view prim_path);

struct MeshPoolAssetTree {
    std::string name;
    std::filesystem::path source_path;
    MeshPoolNode root;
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
    bool set_source_prim(std::string_view name, std::string source_prim);

    bool add_asset_tree(MeshPoolAssetTree tree);
    const std::vector<MeshPoolAssetTree>& asset_trees() const {
        return asset_trees_;
    }

    const std::vector<MeshReference>& meshes() const { return meshes_; }

    std::uint64_t revision() const { return revision_; }

private:
    MeshReference* find_mutable(std::string_view name);

    std::vector<MeshReference> meshes_;
    std::vector<MeshPoolAssetTree> asset_trees_;
    std::uint64_t revision_ = 1;
};

} // namespace ORL::viewer_core
