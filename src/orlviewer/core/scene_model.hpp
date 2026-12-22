#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include <glm/mat4x4.hpp>

#include "ORL/frame.h"
#include "mesh_pool.hpp"

namespace ORL::viewer_core
{

using SceneObjectId = std::uint64_t;

struct SceneObject {
    SceneObjectId id = 0;
    std::string name;
    std::string mesh_name;
    glm::mat4 model{1.0f};
};

// Logical scene inventory shared by GUI and headless sessions. GPU meshes,
// draw objects, materials, and window resources are deliberately absent.
class SceneModel {
public:
    void clear();

    const MeshPool& mesh_pool() const { return mesh_pool_; }

    bool add_mesh(MeshAsset mesh);
    bool remove_mesh(std::string_view name);
    const MeshAsset* find_mesh(std::string_view name) const;
    MeshAsset* find_mesh(std::string_view name);
    const std::vector<MeshAsset>& meshes() const {
        return mesh_pool_.meshes();
    }
    std::vector<MeshAsset>& meshes() { return mesh_pool_.meshes(); }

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

    std::uint64_t revision() const { return revision_; }
    bool convert_coordinate_frame(
        const Frame& from,
        const Frame& to,
        std::string* error = nullptr);

private:
    bool has_object_name(std::string_view name) const;

    SceneObjectId next_object_id_ = 1;
    std::uint64_t revision_ = 1;
    MeshPool mesh_pool_;
    std::vector<SceneObject> objects_;
};

} // namespace ORL::viewer_core
