#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include <glm/mat4x4.hpp>

#include "ORL/frame.h"
#include "mesh_pool.hpp"
#include "orlrig/component_store.hpp"

namespace ORL::viewer_core
{

using SceneObjectId = std::uint64_t;

enum class SceneObjectParentKind : std::uint8_t {
    World,
    Joint,
    Locator,
    SceneObject,
};

struct SceneObjectParentRelation {
    SceneObjectId child = 0;
    SceneObjectParentKind parent_kind = SceneObjectParentKind::World;
    std::uint64_t parent_id = 0;
    glm::mat4 local_offset{1.0f};
    bool inherit_translation = true;
    bool inherit_rotation = true;
    bool inherit_scale = true;
    bool enabled = true;
};

struct SceneObject {
    SceneObjectId id = 0;
    std::string name;
    std::string mesh_name;
    // Mesh instances always remain transform nodes in the authored
    // hierarchy. This flag controls whether a typed solver mesh handle may
    // be exposed to graph inputs; disabling it does not remove the object
    // from the viewport or mixed transform hierarchy.
    bool solver_participates = true;
    // Authored transform in the object's local space. The evaluated world
    // transform is kept separately so hierarchy evaluation never destroys
    // the user's authored value.
    glm::mat4 model{1.0f};
    glm::mat4 evaluated_model{1.0f};
};

// Logical scene inventory shared by GUI and headless sessions. GPU meshes,
// draw objects, materials, and window resources are deliberately absent.
class SceneModel {
public:
    void clear();

    const MeshPool& mesh_pool() const { return mesh_pool_; }

    bool add_mesh(MeshReference mesh);
    bool remove_mesh(std::string_view name);
    const MeshReference* find_mesh(std::string_view name) const;
    const std::vector<MeshReference>& meshes() const {
        return mesh_pool_.meshes();
    }
    bool set_mesh_source_path(
        std::string_view name, std::filesystem::path source_path);
    bool set_mesh_counts(
        std::string_view name,
        std::size_t vertex_count,
        std::size_t index_count);
    bool set_mesh_model(std::string_view name, const glm::mat4& model);
    bool set_mesh_source_prim(std::string_view name, std::string source_prim);
    bool add_mesh_asset_tree(MeshPoolAssetTree tree);
    const std::vector<MeshPoolAssetTree>& mesh_asset_trees() const {
        return mesh_pool_.asset_trees();
    }

    SceneObjectId add_object(
        std::string name,
        std::string mesh_name,
        const glm::mat4& model = glm::mat4{1.0f},
        SceneObjectId id = 0);
    bool remove_object(SceneObjectId id);
    bool remove_object(std::string_view name);
    const SceneObject* find_object(SceneObjectId id) const;
    SceneObject* find_object(SceneObjectId id);
    const SceneObject* find_object(std::string_view name) const;
    SceneObject* find_object(std::string_view name);
    const std::vector<SceneObject>& objects() const { return objects_; }
    std::vector<SceneObject>& objects() { return objects_; }

    bool set_object_local_model(
        SceneObjectId id, const glm::mat4& model);
    bool set_object_evaluated_model(
        SceneObjectId id, const glm::mat4& model);
    bool set_object_solver_participates(
        SceneObjectId id, bool participates);
    const glm::mat4* object_world_model(SceneObjectId id) const;
    const glm::mat4* object_world_model(std::string_view name) const;

    bool set_object_parent(
        SceneObjectId child,
        SceneObjectParentRelation relation,
        const glm::mat4& selected_parent_world,
        bool maintain_world = true,
        std::string* error = nullptr);
    bool clear_object_parent(
        SceneObjectId child, bool maintain_world = true);
    const SceneObjectParentRelation* object_parent(
        SceneObjectId child) const;
    std::vector<SceneObjectParentRelation> object_parents() const {
        return object_parents_;
    }

    std::uint64_t revision() const { return revision_; }
    std::uint64_t pose_revision() const { return pose_revision_; }
    std::uint64_t relation_revision() const {
        return relation_revision_;
    }
    bool convert_coordinate_frame(
        const Frame& from,
        const Frame& to,
        std::string* error = nullptr);

private:
    bool has_object_name(std::string_view name) const;
    bool has_object_parent_cycle(
        SceneObjectId child, SceneObjectId parent) const;
    SceneObjectParentRelation* mutable_object_parent(SceneObjectId child);

    SceneObjectId next_object_id_ = 1;
    std::uint64_t revision_ = 1;
    std::uint64_t pose_revision_ = 1;
    std::uint64_t relation_revision_ = 1;
    MeshPool mesh_pool_;
    std::vector<SceneObject> objects_;
    std::vector<SceneObjectParentRelation> object_parents_;
};

} // namespace ORL::viewer_core
