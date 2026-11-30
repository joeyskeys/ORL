#include "scene_model.hpp"

#include <algorithm>
#include <utility>

#include "ORL/frame_glm.h"

namespace ORL::viewer_core
{
namespace
{

bool set_error(std::string* error, std::string message) {
    if (error != nullptr) {
        *error = std::move(message);
    }
    return false;
}

} // namespace

void SceneModel::clear() {
    meshes_.clear();
    objects_.clear();
    next_object_id_ = 1;
    ++revision_;
}

bool SceneModel::has_mesh(std::string_view name) const {
    return find_mesh(name) != nullptr;
}

bool SceneModel::has_object_name(std::string_view name) const {
    return find_object(name) != nullptr;
}

bool SceneModel::add_mesh(MeshAsset mesh) {
    if (mesh.name.empty() || has_mesh(mesh.name)) {
        return false;
    }
    meshes_.push_back(std::move(mesh));
    ++revision_;
    return true;
}

bool SceneModel::remove_mesh(std::string_view name) {
    const auto found = std::find_if(
        meshes_.begin(), meshes_.end(),
        [name](const MeshAsset& mesh) { return mesh.name == name; });
    if (found == meshes_.end()) {
        return false;
    }
    meshes_.erase(found);
    std::erase_if(
        objects_,
        [name](const SceneObject& object) {
            return object.mesh_name == name;
        });
    ++revision_;
    return true;
}

const MeshAsset* SceneModel::find_mesh(std::string_view name) const {
    const auto found = std::find_if(
        meshes_.begin(), meshes_.end(),
        [name](const MeshAsset& mesh) { return mesh.name == name; });
    return found == meshes_.end() ? nullptr : &*found;
}

MeshAsset* SceneModel::find_mesh(std::string_view name) {
    const auto found = std::find_if(
        meshes_.begin(), meshes_.end(),
        [name](const MeshAsset& mesh) { return mesh.name == name; });
    return found == meshes_.end() ? nullptr : &*found;
}

SceneObjectId SceneModel::add_object(
    std::string name,
    std::string mesh_name,
    const glm::mat4& model,
    SceneObjectId id)
{
    if (name.empty() || has_object_name(name)) {
        return 0;
    }
    if (!mesh_name.empty() && !has_mesh(mesh_name)) {
        return 0;
    }
    if (id == 0) {
        id = next_object_id_++;
    } else {
        if (find_object(id) != nullptr) {
            return 0;
        }
        next_object_id_ = std::max(next_object_id_, id + 1);
    }
    objects_.push_back(SceneObject{id, std::move(name),
        std::move(mesh_name), model});
    ++revision_;
    return id;
}

bool SceneModel::remove_object(SceneObjectId id) {
    const auto found = std::find_if(
        objects_.begin(), objects_.end(),
        [id](const SceneObject& object) { return object.id == id; });
    if (found == objects_.end()) {
        return false;
    }
    objects_.erase(found);
    ++revision_;
    return true;
}

bool SceneModel::remove_object(std::string_view name) {
    const auto found = std::find_if(
        objects_.begin(), objects_.end(),
        [name](const SceneObject& object) { return object.name == name; });
    if (found == objects_.end()) {
        return false;
    }
    objects_.erase(found);
    ++revision_;
    return true;
}

const SceneObject* SceneModel::find_object(SceneObjectId id) const {
    const auto found = std::find_if(
        objects_.begin(), objects_.end(),
        [id](const SceneObject& object) { return object.id == id; });
    return found == objects_.end() ? nullptr : &*found;
}

SceneObject* SceneModel::find_object(SceneObjectId id) {
    const auto found = std::find_if(
        objects_.begin(), objects_.end(),
        [id](const SceneObject& object) { return object.id == id; });
    return found == objects_.end() ? nullptr : &*found;
}

const SceneObject* SceneModel::find_object(std::string_view name) const {
    const auto found = std::find_if(
        objects_.begin(), objects_.end(),
        [name](const SceneObject& object) { return object.name == name; });
    return found == objects_.end() ? nullptr : &*found;
}

SceneObject* SceneModel::find_object(std::string_view name) {
    const auto found = std::find_if(
        objects_.begin(), objects_.end(),
        [name](const SceneObject& object) { return object.name == name; });
    return found == objects_.end() ? nullptr : &*found;
}

bool SceneModel::convert_coordinate_frame(
    const Frame& from,
    const Frame& to,
    std::string* error)
{
    if (!from.valid() || !to.valid()) {
        return set_error(
            error, "Cannot convert scene model through an invalid frame");
    }
    if (from.same_basis(to)) {
        return true;
    }

    const glm::mat3 linear = frame_linear_matrix_glm(from, to);
    const bool flip_winding = glm::determinant(linear) < 0.0f;
    for (auto& mesh : meshes_) {
        for (auto& position : mesh.data.positions) {
            position = frame_convert_vector(from, to, position);
        }
        if (flip_winding) {
            for (std::size_t index = 0;
                index + 2 < mesh.data.indices.size(); index += 3)
            {
                std::swap(mesh.data.indices[index + 1],
                    mesh.data.indices[index + 2]);
            }
        }
        mesh.data.model = frame_convert_matrix(
            from, to, mesh.data.model);
    }
    for (auto& object : objects_) {
        object.model = frame_convert_matrix(from, to, object.model);
    }
    ++revision_;
    return true;
}

} // namespace ORL::viewer_core
