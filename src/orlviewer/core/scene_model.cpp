#include "scene_model.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "ORL/frame_glm.h"
#include <glm/gtc/matrix_inverse.hpp>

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

bool finite_matrix(const glm::mat4& value) {
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 4; ++row) {
            if (!std::isfinite(value[column][row])) {
                return false;
            }
        }
    }
    return true;
}

bool same_matrix(const glm::mat4& left, const glm::mat4& right) {
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 4; ++row) {
            if (left[column][row] != right[column][row]) {
                return false;
            }
        }
    }
    return true;
}

} // namespace

void SceneModel::clear() {
    mesh_pool_.clear();
    objects_.clear();
    object_parents_.clear();
    next_object_id_ = 1;
    ++revision_;
    ++pose_revision_;
    ++relation_revision_;
}

bool SceneModel::has_object_name(std::string_view name) const {
    return find_object(name) != nullptr;
}

bool SceneModel::add_mesh(MeshReference mesh) {
    if (!mesh_pool_.add(std::move(mesh))) {
        return false;
    }
    ++revision_;
    return true;
}

bool SceneModel::remove_mesh(std::string_view name) {
    if (!mesh_pool_.remove(name)) {
        return false;
    }
    std::vector<SceneObjectId> removed;
    for (const auto& object : objects_) {
        if (object.mesh_name == name) {
            removed.push_back(object.id);
        }
    }
    for (const auto id : removed) {
        remove_object(id);
    }
    if (removed.empty()) {
        ++revision_;
    }
    return true;
}

const MeshReference* SceneModel::find_mesh(std::string_view name) const {
    return mesh_pool_.find(name);
}

bool SceneModel::set_mesh_source_path(
    std::string_view name, std::filesystem::path source_path)
{
    if (!mesh_pool_.set_source_path(name, std::move(source_path))) {
        return false;
    }
    ++revision_;
    return true;
}

bool SceneModel::set_mesh_source_prim(
    std::string_view name, std::string source_prim)
{
    if (!mesh_pool_.set_source_prim(name, std::move(source_prim))) {
        return false;
    }
    ++revision_;
    return true;
}

bool SceneModel::add_mesh_asset_tree(MeshPoolAssetTree tree) {
    if (!mesh_pool_.add_asset_tree(std::move(tree))) {
        return false;
    }
    ++revision_;
    return true;
}

bool SceneModel::set_mesh_counts(
    std::string_view name,
    std::size_t vertex_count,
    std::size_t index_count)
{
    if (!mesh_pool_.set_counts(name, vertex_count, index_count)) {
        return false;
    }
    ++revision_;
    return true;
}

bool SceneModel::set_mesh_model(
    std::string_view name, const glm::mat4& model)
{
    if (!mesh_pool_.set_model(name, model)) {
        return false;
    }
    ++revision_;
    return true;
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
    if (!mesh_name.empty() && !mesh_pool_.contains(mesh_name)) {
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
    SceneObject object;
    object.id = id;
    object.name = std::move(name);
    object.mesh_name = std::move(mesh_name);
    object.model = model;
    object.evaluated_model = model;
    objects_.push_back(std::move(object));
    ++revision_;
    ++pose_revision_;
    return id;
}

bool SceneModel::remove_object(SceneObjectId id) {
    const auto found = std::find_if(
        objects_.begin(), objects_.end(),
        [id](const SceneObject& object) { return object.id == id; });
    if (found == objects_.end()) {
        return false;
    }

    bool relation_changed = false;
    for (const auto& relation : object_parents_) {
        if (relation.parent_kind == SceneObjectParentKind::SceneObject
            && relation.parent_id == id)
        {
            if (auto* child = find_object(relation.child);
                child != nullptr)
            {
                child->model = child->evaluated_model;
            }
            relation_changed = true;
        }
        if (relation.child == id) {
            relation_changed = true;
        }
    }
    objects_.erase(found);
    std::erase_if(
        object_parents_,
        [id](const SceneObjectParentRelation& relation) {
            return relation.child == id
                || (relation.parent_kind
                        == SceneObjectParentKind::SceneObject
                    && relation.parent_id == id);
        });
    ++revision_;
    ++pose_revision_;
    if (relation_changed) {
        ++relation_revision_;
    }
    return true;
}

bool SceneModel::remove_object(std::string_view name) {
    const auto* object = find_object(name);
    if (object == nullptr) {
        return false;
    }
    return remove_object(object->id);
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

bool SceneModel::set_object_local_model(
    SceneObjectId id, const glm::mat4& model)
{
    if (!finite_matrix(model)) {
        return false;
    }
    auto* object = find_object(id);
    if (object == nullptr) {
        return false;
    }
    if (same_matrix(object->model, model)) {
        return true;
    }
    object->model = model;
    const auto* relation = object_parent(id);
    if (relation == nullptr || !relation->enabled
        || relation->parent_kind == SceneObjectParentKind::World)
    {
        object->evaluated_model = model;
    }
    ++pose_revision_;
    return true;
}

bool SceneModel::set_object_evaluated_model(
    SceneObjectId id, const glm::mat4& model)
{
    if (!finite_matrix(model)) {
        return false;
    }
    auto* object = find_object(id);
    if (object == nullptr) {
        return false;
    }
    if (same_matrix(object->evaluated_model, model)) {
        return true;
    }
    object->evaluated_model = model;
    ++pose_revision_;
    return true;
}

bool SceneModel::set_object_solver_participates(
    SceneObjectId id, bool participates)
{
    auto* object = find_object(id);
    if (object == nullptr) {
        return false;
    }
    if (object->solver_participates == participates) {
        return true;
    }
    object->solver_participates = participates;
    // Participation changes the typed solver-handle catalog and therefore
    // require a structural refresh, while the object itself remains a
    // transform node in the mixed hierarchy.
    ++revision_;
    ++pose_revision_;
    return true;
}

const glm::mat4* SceneModel::object_world_model(SceneObjectId id) const {
    const auto* object = find_object(id);
    return object == nullptr ? nullptr : &object->evaluated_model;
}

const glm::mat4* SceneModel::object_world_model(
    std::string_view name) const
{
    const auto* object = find_object(name);
    return object == nullptr ? nullptr : &object->evaluated_model;
}

bool SceneModel::has_object_parent_cycle(
    SceneObjectId child, SceneObjectId parent) const
{
    std::uint64_t current = parent;
    for (std::size_t steps = 0; steps <= objects_.size(); ++steps) {
        if (current == child) {
            return true;
        }
        const auto* relation = object_parent(current);
        if (relation == nullptr
            || !relation->enabled
            || relation->parent_kind != SceneObjectParentKind::SceneObject)
        {
            return false;
        }
        current = relation->parent_id;
    }
    return true;
}

SceneObjectParentRelation* SceneModel::mutable_object_parent(
    SceneObjectId child)
{
    const auto found = std::find_if(
        object_parents_.begin(), object_parents_.end(),
        [child](const SceneObjectParentRelation& relation) {
            return relation.child == child;
        });
    return found == object_parents_.end() ? nullptr : &*found;
}

bool SceneModel::set_object_parent(
    SceneObjectId child,
    SceneObjectParentRelation relation,
    const glm::mat4& selected_parent_world,
    bool maintain_world,
    std::string* error)
{
    const auto fail = [error](std::string message) {
        return set_error(error, std::move(message));
    };
    auto* object = find_object(child);
    if (object == nullptr) {
        return fail("Scene object does not exist");
    }
    if (relation.child != 0 && relation.child != child) {
        return fail("Scene object parent relation has a mismatched child");
    }
    relation.child = child;
    if (!finite_matrix(relation.local_offset)
        || !finite_matrix(selected_parent_world))
    {
        return fail("Scene object parent relation contains a non-finite matrix");
    }
    if (relation.parent_kind != SceneObjectParentKind::World
        && relation.parent_kind != SceneObjectParentKind::Joint
        && relation.parent_kind != SceneObjectParentKind::Locator
        && relation.parent_kind != SceneObjectParentKind::SceneObject)
    {
        return fail("Scene object parent relation has an invalid parent kind");
    }
    if (relation.parent_kind == SceneObjectParentKind::World) {
        relation.parent_id = 0;
        relation.enabled = false;
        if (maintain_world) {
            object->model = object->evaluated_model;
            relation.local_offset = glm::mat4{1.0f};
        }
    } else if (relation.parent_id == 0) {
        return fail("Scene object parent relation has an empty parent");
    } else if (relation.parent_kind == SceneObjectParentKind::SceneObject) {
        if (find_object(relation.parent_id) == nullptr) {
            return fail("Scene object parent does not exist");
        }
        if (relation.parent_id == child
            || has_object_parent_cycle(child, relation.parent_id))
        {
            return fail("Scene object parent relation would create a cycle");
        }
    }

    if (maintain_world) {
        const glm::mat4 local = object->model;
        const glm::mat4 local_inverse = glm::inverse(local);
        relation.local_offset = glm::inverse(selected_parent_world)
            * object->evaluated_model * local_inverse;
        if (!finite_matrix(relation.local_offset)) {
            return fail("Unable to preserve scene object world transform");
        }
    }

    if (auto* current = mutable_object_parent(child); current != nullptr) {
        *current = relation;
    } else {
        object_parents_.push_back(relation);
    }
    ++revision_;
    ++pose_revision_;
    ++relation_revision_;
    return true;
}

bool SceneModel::clear_object_parent(
    SceneObjectId child, bool maintain_world)
{
    auto* object = find_object(child);
    if (object == nullptr) {
        return false;
    }
    const auto* relation = object_parent(child);
    if (relation == nullptr) {
        return true;
    }
    if (maintain_world) {
        object->model = object->evaluated_model;
    }
    std::erase_if(
        object_parents_,
        [child](const SceneObjectParentRelation& value) {
            return value.child == child;
        });
    ++revision_;
    ++pose_revision_;
    ++relation_revision_;
    return true;
}

const SceneObjectParentRelation* SceneModel::object_parent(
    SceneObjectId child) const
{
    const auto found = std::find_if(
        object_parents_.begin(), object_parents_.end(),
        [child](const SceneObjectParentRelation& relation) {
            return relation.child == child;
        });
    return found == object_parents_.end() ? nullptr : &*found;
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

    for (const auto& mesh : mesh_pool_.meshes()) {
        if (!mesh_pool_.set_model(
                mesh.name, frame_convert_matrix(from, to, mesh.model)))
        {
            return set_error(error, "Unable to convert mesh model");
        }
    }
    for (auto& object : objects_) {
        object.model = frame_convert_matrix(from, to, object.model);
        object.evaluated_model =
            frame_convert_matrix(from, to, object.evaluated_model);
    }
    for (auto& relation : object_parents_) {
        relation.local_offset =
            frame_convert_matrix(from, to, relation.local_offset);
    }
    ++revision_;
    ++pose_revision_;
    return true;
}

} // namespace ORL::viewer_core
