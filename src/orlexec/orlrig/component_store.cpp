#include "component_store.hpp"

#include <algorithm>
#include <utility>
#include <vector>

#include "ORL/frame_glm.h"
#include "joint.hpp"

namespace orlrig
{

ComponentId ComponentStore::create(std::string name, ComponentKind kind, Payload payload) {
    if (name.empty() || names.contains(name)) {
        return {};
    }

    const ComponentId id{next_id++};
    Record rec;
    rec.meta.id = id;
    rec.meta.name = name;
    rec.meta.kind = kind;
    rec.payload = std::move(payload);
    names.emplace(name, id.value);
    records.emplace(id.value, std::move(rec));
    if (kind == ComponentKind::Joint) {
        joint_order.push_back(id);
    }
    if (kind == ComponentKind::Locator) {
        locator_order.push_back(id);
    }
    ++revision;
    return id;
}

ComponentId ComponentStore::create_joint(std::string name, Joint joint) {
    return create(std::move(name), ComponentKind::Joint, std::move(joint));
}

ComponentId ComponentStore::create_controller(std::string name, Controller controller) {
    return create(std::move(name), ComponentKind::Controller, std::move(controller));
}

ComponentId ComponentStore::create_locator(std::string name, Locator locator) {
    return create(std::move(name), ComponentKind::Locator, std::move(locator));
}

ComponentId ComponentStore::create_curve(std::string name) {
    return create(std::move(name), ComponentKind::Curve, std::monostate{});
}

ComponentId ComponentStore::create_weight(std::string name, WeightData weight) {
    return create(std::move(name), ComponentKind::Weight, std::move(weight));
}

ComponentId ComponentStore::create_constraint(std::string name, ConstraintData constraint) {
    return create(std::move(name), ComponentKind::Constraint, std::move(constraint));
}

ComponentId ComponentStore::create_deformer(std::string name, DeformerData deformer) {
    return create(std::move(name), ComponentKind::Deformer, std::move(deformer));
}

bool ComponentStore::destroy(ComponentId id) {
    const auto found = records.find(id.value);
    if (found == records.end()) {
        return false;
    }
    names.erase(found->second.meta.name);
    if (found->second.meta.kind == ComponentKind::Joint) {
        std::erase(joint_order, id);
    }
    if (found->second.meta.kind == ComponentKind::Locator) {
        std::erase(locator_order, id);
    }
    if (transform_parents_.erase(id.value) != 0) {
        ++relation_revision_;
    }
    records.erase(found);
    ++revision;
    return true;
}

bool ComponentStore::destroy(std::string_view name) {
    const auto* comp = find(name);
    return comp != nullptr && destroy(comp->id);
}

void ComponentStore::destroy_kind(ComponentKind kind) {
    std::vector<ComponentId> ids;
    for (const auto& [_, rec] : records) {
        if (rec.meta.kind == kind) {
            ids.push_back(rec.meta.id);
        }
    }
    for (const ComponentId id : ids) {
        destroy(id);
    }
}

bool ComponentStore::rename(ComponentId id, std::string new_name) {
    auto* rec = record(id);
    if (rec == nullptr || new_name.empty()) {
        return false;
    }
    if (rec->meta.name == new_name) {
        return true;
    }
    if (names.contains(new_name)) {
        return false;
    }

    names.erase(rec->meta.name);
    rec->meta.name = new_name;
    names.emplace(new_name, id.value);
    return true;
}

const Component* ComponentStore::find(ComponentId id) const {
    const auto* rec = record(id);
    return rec == nullptr ? nullptr : &rec->meta;
}

Component* ComponentStore::find(ComponentId id) {
    auto* rec = record(id);
    return rec == nullptr ? nullptr : &rec->meta;
}

const Component* ComponentStore::find(std::string_view name) const {
    const auto found = names.find(std::string{name});
    return found == names.end() ? nullptr : find(ComponentId{found->second});
}

Component* ComponentStore::find(std::string_view name) {
    const auto found = names.find(std::string{name});
    return found == names.end() ? nullptr : find(ComponentId{found->second});
}

Joint* ComponentStore::joint(ComponentId id) {
    return payload_as<Joint>(id);
}

const Joint* ComponentStore::joint(ComponentId id) const {
    return payload_as<Joint>(id);
}

Controller* ComponentStore::controller(ComponentId id) {
    return payload_as<Controller>(id);
}

const Controller* ComponentStore::controller(ComponentId id) const {
    return payload_as<Controller>(id);
}

Locator* ComponentStore::locator(ComponentId id) {
    return payload_as<Locator>(id);
}

const Locator* ComponentStore::locator(ComponentId id) const {
    return payload_as<Locator>(id);
}

WeightData* ComponentStore::weight(ComponentId id) {
    return payload_as<WeightData>(id);
}

const WeightData* ComponentStore::weight(ComponentId id) const {
    return payload_as<WeightData>(id);
}

ConstraintData* ComponentStore::constraint(ComponentId id) {
    return payload_as<ConstraintData>(id);
}

const ConstraintData* ComponentStore::constraint(ComponentId id) const {
    return payload_as<ConstraintData>(id);
}

DeformerData* ComponentStore::deformer(ComponentId id) {
    return payload_as<DeformerData>(id);
}

const DeformerData* ComponentStore::deformer(ComponentId id) const {
    return payload_as<DeformerData>(id);
}

std::size_t ComponentStore::size(ComponentKind kind) const {
    std::size_t count = 0;
    for (const auto& [_, rec] : records) {
        if (rec.meta.kind == kind) {
            ++count;
        }
    }
    return count;
}

bool ComponentStore::contains(std::string_view name) const {
    return names.contains(std::string{name});
}

std::vector<Joint> ComponentStore::packed_joints() const {
    std::vector<Joint> joints;
    joints.reserve(joint_order.size());
    for (const ComponentId id : joint_order) {
        if (const auto* value = joint(id)) {
            joints.push_back(*value);
        }
    }
    return joints;
}

std::vector<ComponentId> ComponentStore::packed_joint_ids() const {
    std::vector<ComponentId> ids;
    ids.reserve(joint_order.size());
    for (const ComponentId id : joint_order) {
        if (joint(id) != nullptr) {
            ids.push_back(id);
        }
    }
    return ids;
}

std::int64_t ComponentStore::joint_index(ComponentId id) const {
    for (std::size_t i = 0; i < joint_order.size(); ++i) {
        if (joint_order[i] == id) {
            return static_cast<std::int64_t>(i);
        }
    }
    return -1;
}

std::vector<Locator> ComponentStore::packed_locators() const {
    std::vector<Locator> locators;
    locators.reserve(locator_order.size());
    for (const ComponentId id : locator_order) {
        if (const auto* value = locator(id)) {
            locators.push_back(*value);
        }
    }
    return locators;
}

std::vector<ComponentId> ComponentStore::packed_locator_ids() const {
    std::vector<ComponentId> ids;
    ids.reserve(locator_order.size());
    for (const ComponentId id : locator_order) {
        if (locator(id) != nullptr) {
            ids.push_back(id);
        }
    }
    return ids;
}

std::int64_t ComponentStore::locator_index(ComponentId id) const {
    for (std::size_t i = 0; i < locator_order.size(); ++i) {
        if (locator_order[i] == id) {
            return static_cast<std::int64_t>(i);
        }
    }
    return -1;
}

bool ComponentStore::set_transform_parent(
    TransformParentRelation relation, std::string* error)
{
    const auto fail = [error](std::string message) {
        if (error != nullptr) {
            *error = std::move(message);
        }
        return false;
    };
    const auto* child = find(relation.child);
    if (child == nullptr || child->kind != ComponentKind::Locator) {
        return fail("Transform parent child must be an existing locator");
    }
    if (relation.parent_kind == TransformParentKind::World) {
        relation.parent = {};
        relation.parent_kind = TransformParentKind::World;
    } else {
        const auto* parent = find(relation.parent);
        const ComponentKind expected =
            relation.parent_kind == TransformParentKind::Joint
                ? ComponentKind::Joint : ComponentKind::Locator;
        if (parent == nullptr || parent->kind != expected) {
            return fail("Transform parent does not match the declared kind");
        }
        if (relation.parent == relation.child) {
            return fail("A transform cannot be its own parent");
        }
        if (relation.parent_kind == TransformParentKind::Locator) {
            ComponentId current = relation.parent;
            for (std::size_t step = 0; step <= transform_parents_.size();
                 ++step)
            {
                if (current == relation.child) {
                    return fail("Transform parent relationship contains a cycle");
                }
                const auto found = transform_parents_.find(current.value);
                if (found == transform_parents_.end()
                    || !found->second.enabled
                    || found->second.parent_kind
                        != TransformParentKind::Locator)
                {
                    break;
                }
                current = found->second.parent;
            }
        }
    }
    transform_parents_[relation.child.value] = relation;
    ++relation_revision_;
    ++revision;
    return true;
}

bool ComponentStore::set_transform_local_offset(
    ComponentId child, const glm::mat4& local_offset)
{
    const auto found = transform_parents_.find(child.value);
    if (found == transform_parents_.end() || !found->second.enabled
        || found->second.parent_kind == TransformParentKind::World)
    {
        return false;
    }
    found->second.local_offset = local_offset;
    return true;
}

bool ComponentStore::clear_transform_parent(ComponentId child)
{
    if (transform_parents_.erase(child.value) == 0) {
        return false;
    }
    ++relation_revision_;
    ++revision;
    return true;
}

bool ComponentStore::set_joint_parent(
    ComponentId child, ComponentId parent, std::string* error)
{
    const auto fail = [error](std::string message) {
        if (error != nullptr) {
            *error = std::move(message);
        }
        return false;
    };
    const auto* child_meta = find(child);
    auto* child_value = joint(child);
    if (child_meta == nullptr || child_meta->kind != ComponentKind::Joint
        || child_value == nullptr)
    {
        return fail("Joint parent child must be an existing joint");
    }

    std::int64_t parent_index = -1;
    if (parent) {
        const auto* parent_meta = find(parent);
        if (parent_meta == nullptr
            || parent_meta->kind != ComponentKind::Joint)
        {
            return fail("Joint parent must be another joint");
        }
        if (parent == child) {
            return fail("A joint cannot be its own parent");
        }
        parent_index = joint_index(parent);
        if (parent_index < 0) {
            return fail("Joint parent is not in the packed hierarchy");
        }

        ComponentId current = parent;
        bool reached_root = false;
        for (std::size_t step = 0; step <= joint_order.size(); ++step) {
            if (current == child) {
                return fail("Joint parent relationship contains a cycle");
            }
            const auto* current_value = joint(current);
            if (current_value == nullptr) {
                return fail("Joint parent hierarchy contains a missing joint");
            }
            if (current_value->parent < 0) {
                reached_root = true;
                break;
            }
            if (static_cast<std::size_t>(current_value->parent)
                >= joint_order.size())
            {
                return fail(
                    "Joint parent hierarchy contains an invalid parent index");
            }
            current = joint_order[
                static_cast<std::size_t>(current_value->parent)];
        }
        if (!reached_root) {
            return fail("Joint parent relationship contains a cycle");
        }
    }

    if (child_value->parent == parent_index) {
        return true;
    }
    child_value->parent = parent_index;
    ++revision;
    return true;
}

const TransformParentRelation* ComponentStore::transform_parent(
    ComponentId child) const
{
    const auto found = transform_parents_.find(child.value);
    return found == transform_parents_.end() ? nullptr : &found->second;
}

std::vector<TransformParentRelation> ComponentStore::transform_parents() const
{
    std::vector<TransformParentRelation> result;
    result.reserve(transform_parents_.size());
    for (const auto& [_, relation] : transform_parents_) {
        result.push_back(relation);
    }
    std::sort(result.begin(), result.end(),
        [](const TransformParentRelation& left,
            const TransformParentRelation& right) {
            return left.child.value < right.child.value;
        });
    return result;
}

bool ComponentStore::convert_coordinate_frame(
    const ORL::Frame& from, const ORL::Frame& to, std::string* error)
{
    const auto fail = [error](std::string message) {
        if (error != nullptr) {
            *error = std::move(message);
        }
        return false;
    };
    if (!from.valid() || !to.valid()) {
        return fail("Cannot convert component storage through an invalid frame");
    }
    if (from.same_basis(to)) {
        return true;
    }

    // Compute all joint locals before mutating the store. The parent indices
    // and creation order remain the same; only the represented transforms
    // change basis.
    const auto ids = packed_joint_ids();
    const auto old_joints = packed_joints();
    if (ids.size() != old_joints.size()) {
        return fail("Joint storage is inconsistent during frame conversion");
    }
    std::vector<glm::mat4> converted_world(ids.size());
    std::vector<Joint> converted_joints = old_joints;
    for (std::size_t index = 0; index < old_joints.size(); ++index) {
        converted_world[index] = ORL::frame_convert_matrix(
            from, to, joint_world_matrix(
                old_joints, static_cast<std::int64_t>(index)));
    }
    for (std::size_t index = 0; index < converted_joints.size(); ++index) {
        const auto parent = old_joints[index].parent;
        if (parent >= 0
            && static_cast<std::size_t>(parent) >= converted_world.size())
        {
            return fail("Joint hierarchy contains an invalid parent index");
        }
        const glm::mat4 local = parent < 0
            ? converted_world[index]
            : glm::inverse(converted_world[
                static_cast<std::size_t>(parent)]) * converted_world[index];
        if (!write_joint_local_matrix(converted_joints[index], local)) {
            return fail(
                "A joint transform cannot be decomposed after frame conversion");
        }
    }

    // Validate all payload pointers before changing any value so malformed
    // buffers do not leave the store half-converted.
    for (const auto& [_, record] : records) {
        if (record.meta.kind != ComponentKind::Deformer) {
            continue;
        }
        const auto* deformer = std::get_if<DeformerData>(&record.payload);
        if (deformer == nullptr) {
            return fail("Deformer payload is unavailable during frame conversion");
        }
        if ((deformer->bind_positions.count() != 0
                && deformer->bind_positions.data() == nullptr)
            || (deformer->inverse_binds.count() != 0
                && deformer->inverse_binds.data() == nullptr))
        {
            return fail("Deformer buffer has no storage during frame conversion");
        }
    }

    for (std::size_t index = 0; index < ids.size(); ++index) {
        auto* value = joint(ids[index]);
        if (value == nullptr) {
            return fail("Joint disappeared during frame conversion");
        }
        *value = converted_joints[index];
    }
    for (const ComponentId id : locator_order) {
        auto* value = locator(id);
        if (value == nullptr) {
            return fail("Locator disappeared during frame conversion");
        }
        value->xform = ORL::frame_convert_matrix(
            from, to, value->xform);
    }
    for (const auto& [id, record] : records) {
        if (record.meta.kind != ComponentKind::Controller) {
            continue;
        }
        auto* value = controller(ComponentId{id});
        if (value == nullptr) {
            return fail("Controller disappeared during frame conversion");
        }
        value->xform = ORL::frame_convert_matrix(
            from, to, value->xform);
        value->input_xform = ORL::frame_convert_matrix(
            from, to, value->input_xform);
    }
    for (auto& [_, relation] : transform_parents_) {
        if (relation.parent_kind != TransformParentKind::World) {
            relation.local_offset = ORL::frame_convert_matrix(
                from, to, relation.local_offset);
        }
    }
    for (auto& [_, record] : records) {
        if (record.meta.kind != ComponentKind::Deformer) {
            continue;
        }
        auto* deformer = std::get_if<DeformerData>(&record.payload);
        deformer->bind_model = ORL::frame_convert_matrix(
            from, to, deformer->bind_model);
        auto* points = static_cast<double*>(
            deformer->bind_positions.data());
        for (std::size_t index = 0;
             index < deformer->bind_positions.count(); ++index)
        {
            const glm::vec3 point{
                static_cast<float>(points[index * 4 + 0]),
                static_cast<float>(points[index * 4 + 1]),
                static_cast<float>(points[index * 4 + 2])};
            const glm::vec3 converted = ORL::frame_convert_point(
                from, to, point);
            points[index * 4 + 0] = converted.x;
            points[index * 4 + 1] = converted.y;
            points[index * 4 + 2] = converted.z;
        }
        auto* matrices = static_cast<double*>(
            deformer->inverse_binds.data());
        for (std::size_t index = 0;
             index < deformer->inverse_binds.count(); ++index)
        {
            glm::mat4 matrix{1.0f};
            for (int row = 0; row < 4; ++row) {
                for (int column = 0; column < 4; ++column) {
                    matrix[column][row] = static_cast<float>(
                        matrices[index * 16 + row * 4 + column]);
                }
            }
            const glm::mat4 converted = ORL::frame_convert_matrix(
                from, to, matrix);
            for (int row = 0; row < 4; ++row) {
                for (int column = 0; column < 4; ++column) {
                    matrices[index * 16 + row * 4 + column] =
                        static_cast<double>(converted[column][row]);
                }
            }
        }
    }
    ++revision;
    return true;
}

ComponentStore::Record* ComponentStore::record(ComponentId id) {
    const auto found = records.find(id.value);
    return found == records.end() ? nullptr : &found->second;
}

const ComponentStore::Record* ComponentStore::record(ComponentId id) const {
    const auto found = records.find(id.value);
    return found == records.end() ? nullptr : &found->second;
}

} // namespace orlrig
