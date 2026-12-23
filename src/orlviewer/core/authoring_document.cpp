#include "authoring_document.hpp"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include <glm/gtc/matrix_inverse.hpp>
#include <glm/vec4.hpp>

#include "ORL/frame_glm.h"
#include "orlrig/ik.hpp"
#include "orlrig/joint.hpp"
#include "orlrig/locator.hpp"
#include "orlrig/transform_hierarchy.hpp"

namespace ORL::viewer_core
{
namespace
{

bool contains_id(
    const std::vector<AuthoringDocument::ComponentId>& ids,
    AuthoringDocument::ComponentId id)
{
    return std::find(ids.begin(), ids.end(), id) != ids.end();
}

bool is_identity_matrix(const glm::mat4& matrix) {
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 4; ++row) {
            const float expected = column == row ? 1.0f : 0.0f;
            if (std::abs(matrix[column][row] - expected) > 1.0e-5f) {
                return false;
            }
        }
    }
    return true;
}

bool matrices_equal(
    const glm::mat4& lhs,
    const glm::mat4& rhs,
    float epsilon = 1.0e-6f)
{
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 4; ++row) {
            if (std::abs(lhs[column][row] - rhs[column][row]) > epsilon) {
                return false;
            }
        }
    }
    return true;
}

glm::vec3 mirrored_position(
    const glm::vec3& position,
    MirrorAxis axis)
{
    glm::vec3 mirrored = position;
    switch (axis) {
    case MirrorAxis::X:
        mirrored.x = -mirrored.x;
        break;
    case MirrorAxis::Y:
        mirrored.y = -mirrored.y;
        break;
    case MirrorAxis::Z:
        mirrored.z = -mirrored.z;
        break;
    }
    return mirrored;
}

} // namespace

AuthoringDocument::ChangeJournal AuthoringDocument::take_change_journal() {
    ChangeJournal result = std::move(pending_changes_);
    pending_changes_ = {};
    return result;
}

void AuthoringDocument::record_inventory_change() {
    ++inventory_revision_;
    pending_changes_.inventory_changed = true;
    pending_changes_.generation = ++change_generation_;
}

void AuthoringDocument::record_relation_change() {
    ++relation_revision_;
    pending_changes_.relations_changed = true;
    pending_changes_.generation = ++change_generation_;
}

void AuthoringDocument::record_authoring_change(ComponentId id) {
    const auto* component = components_.find(id);
    if (component == nullptr) {
        return;
    }
    auto* ids = &pending_changes_.locators;
    if (component->kind == orlrig::ComponentKind::Joint) {
        ids = &pending_changes_.joints;
    } else if (component->kind == orlrig::ComponentKind::Controller) {
        ids = &pending_changes_.controllers;
    }
    if (!contains_id(*ids, id)) {
        ids->push_back(id);
    }
    ++authoring_input_revision_;
    pending_changes_.generation = ++change_generation_;
}

void AuthoringDocument::record_runtime_pose_change() {
    ++runtime_pose_revision_;
}

void AuthoringDocument::clear() {
    std::vector<ComponentId> ids;
    components_.for_each([&ids](const orlrig::Component& component) {
        ids.push_back(component.id);
    });
    for (const auto id : ids) {
        destroy(id);
    }
    controller_shapes_.clear();
    controller_attachments_.clear();
    target_controllers_.clear();
    scene_.clear();
    pending_mesh_geometry_.clear();
    solver_graph_ = {};
    deformer_graph_ = {};
    staged_graphs_ = false;
    input_mappings_.clear();
    roles_.clear();
    selected_components_.clear();
    ++graph_revision_;
    ++selection_revision_;
    coordinate_frame_ = frame_gl;
    record_inventory_change();
    record_relation_change();
    touch_revision();
}

AuthoringDocument::ComponentId AuthoringDocument::create_joint(
    std::string name,
    const glm::vec3& world,
    ComponentId parent,
    std::string* error)
{
    if (name.empty()) {
        set_error(error, "Joint name cannot be empty");
        return {};
    }
    std::int64_t parent_index = -1;
    if (parent) {
        const auto* parent_meta = components_.find(parent);
        if (parent_meta == nullptr
            || parent_meta->kind != orlrig::ComponentKind::Joint)
        {
            set_error(error, "Joint parent must be another joint");
            return {};
        }
        parent_index = components_.joint_index(parent);
        if (parent_index < 0) {
            set_error(error, "Joint parent is unavailable");
            return {};
        }
    }

    auto joint = orlrig::make_identity_joint();
    joint.parent = parent_index;
    const glm::vec3 local = orlrig::world_to_local(
        components_.packed_joints(), parent_index, world);
    joint.translation[0] = local.x;
    joint.translation[1] = local.y;
    joint.translation[2] = local.z;

    const auto id = components_.create_joint(std::move(name), joint);
    if (!id) {
        set_error(error, "A component with that name already exists");
    } else {
        record_inventory_change();
        touch_revision();
    }
    return id;
}

AuthoringDocument::ComponentId AuthoringDocument::create_joint(
    std::string name,
    const orlrig::Joint& joint)
{
    const auto id = components_.create_joint(std::move(name), joint);
    if (id) {
        record_inventory_change();
        touch_revision();
    }
    return id;
}

AuthoringDocument::ComponentId AuthoringDocument::create_locator(
    std::string name,
    const glm::vec3& world,
    std::string* error)
{
    return create_locator_impl(
        std::move(name), orlrig::make_locator(world), true, error);
}

AuthoringDocument::ComponentId AuthoringDocument::create_locator(
    std::string name,
    const orlrig::Locator& locator)
{
    return create_locator_impl(std::move(name), locator, true, nullptr);
}

AuthoringDocument::ComponentId
AuthoringDocument::create_locator_without_default_controller(
    std::string name,
    const glm::vec3& world,
    std::string* error)
{
    return create_locator_impl(
        std::move(name), orlrig::make_locator(world), false, error);
}

AuthoringDocument::ComponentId
AuthoringDocument::create_locator_without_default_controller(
    std::string name,
    const orlrig::Locator& locator)
{
    return create_locator_impl(std::move(name), locator, false, nullptr);
}

AuthoringDocument::ComponentId AuthoringDocument::create_locator_impl(
    std::string name,
    const orlrig::Locator& locator,
    bool create_default_controller,
    std::string* error)
{
    if (name.empty()) {
        set_error(error, "Locator name cannot be empty");
        return {};
    }
    const auto id = components_.create_locator(std::move(name), locator);
    if (!id) {
        set_error(error, "A component with that name already exists");
        return {};
    }
    record_inventory_change();
    touch_revision();

    if (!create_default_controller) {
        return id;
    }
    if (!ensure_locator_default_controller(id, error)) {
        destroy(id);
        return {};
    }
    return id;
}

AuthoringDocument::ComponentId AuthoringDocument::create_controller(
    std::string name,
    const glm::vec3& world,
    std::string shape,
    std::string* error)
{
    if (name.empty()) {
        set_error(error, "Controller name cannot be empty");
        return {};
    }
    shape = normalized_shape(shape);
    if (!valid_controller_shape(shape)) {
        set_error(error,
            "Unknown controller shape '" + shape
            + "' (expected circle, square, triangle, diamond, star, cross, "
              "arrow, or polygon)");
        return {};
    }
    const auto id = components_.create_controller(
        std::move(name), orlrig::make_controller(world));
    if (!id) {
        set_error(error, "A component with that name already exists");
        return {};
    }
    controller_shapes_.emplace(id.value, std::move(shape));
    record_inventory_change();
    touch_revision();
    return id;
}

AuthoringDocument::ComponentId AuthoringDocument::create_controller(
    std::string name,
    const orlrig::Controller& controller,
    std::string shape,
    std::string* error)
{
    if (name.empty()) {
        set_error(error, "Controller name cannot be empty");
        return {};
    }
    shape = normalized_shape(shape);
    if (!valid_controller_shape(shape)) {
        set_error(error, "Unknown controller shape '" + shape + "'");
        return {};
    }
    const auto id = components_.create_controller(
        std::move(name), controller);
    if (!id) {
        set_error(error, "A component with that name already exists");
        return {};
    }
    controller_shapes_[id.value] = std::move(shape);
    record_inventory_change();
    touch_revision();
    return id;
}

AuthoringDocument::ComponentId AuthoringDocument::create_curve(
    std::string name)
{
    const auto id = components_.create_curve(std::move(name));
    if (id) {
        record_inventory_change();
        touch_revision();
    }
    return id;
}

AuthoringDocument::ComponentId AuthoringDocument::create_weight(
    std::string name,
    orlrig::WeightData weight)
{
    const auto id = components_.create_weight(
        std::move(name), std::move(weight));
    if (id) {
        record_inventory_change();
        touch_revision();
    }
    return id;
}

AuthoringDocument::ComponentId AuthoringDocument::create_constraint(
    std::string name,
    orlrig::ConstraintData constraint)
{
    const auto id = components_.create_constraint(
        std::move(name), std::move(constraint));
    if (id) {
        record_inventory_change();
        touch_revision();
    }
    return id;
}

AuthoringDocument::ComponentId AuthoringDocument::create_deformer(
    std::string name,
    orlrig::DeformerData deformer)
{
    const auto id = components_.create_deformer(
        std::move(name), std::move(deformer));
    if (id) {
        record_inventory_change();
        touch_revision();
    }
    return id;
}

bool AuthoringDocument::rename(
    ComponentId id,
    std::string new_name,
    std::string* error)
{
    if (new_name.empty()) {
        return set_error(error, "Component name cannot be empty");
    }
    const auto* component = components_.find(id);
    if (component == nullptr) {
        return set_error(error, "Component was not found");
    }
    if (component->name == new_name) {
        return true;
    }
    if (components_.find(new_name) != nullptr) {
        return set_error(
            error, "A component with that name already exists");
    }
    if (!components_.rename(id, std::move(new_name))) {
        return set_error(error, "Unable to rename component");
    }
    record_inventory_change();
    touch_revision();
    return true;
}

bool AuthoringDocument::destroy(ComponentId id) {
    const auto* meta = components_.find(id);
    if (meta == nullptr) {
        return false;
    }
    const auto kind = meta->kind;

    if (kind == orlrig::ComponentKind::Locator) {
        const auto target_controller = target_controllers_.find(id.value);
        if (target_controller != target_controllers_.end()) {
            const auto* attachment =
                controller_attachment(target_controller->second);
            if (attachment != nullptr && attachment->is_default) {
                // A default controller is the locator's representation, so
                // deleting the logical locator must not leave a detached
                // viewport control behind.
                destroy(target_controller->second);
            }
        }
    }
    if (kind == orlrig::ComponentKind::Controller
        && controller_attachments_.contains(id.value))
    {
        detach_controller(id);
    }
    if (const auto found = target_controllers_.find(id.value);
        found != target_controllers_.end())
    {
        detach_controller(found->second);
    }

    // Constraints are logical owners of these relationships. Do not leave
    // dangling references when an endpoint is deleted.
    std::vector<ComponentId> constraints;
    components_.for_each([&](const orlrig::Component& component) {
        if (component.kind != orlrig::ComponentKind::Constraint) {
            return;
        }
        const auto* data = components_.constraint(component.id);
        if (data == nullptr) {
            return;
        }
        if (data->root == id || data->mid == id || data->end == id
            || data->target == id || data->pole == id)
        {
            constraints.push_back(component.id);
        }
    });
    for (const auto constraint : constraints) {
        if (constraint != id) {
            components_.destroy(constraint);
        }
    }

    // A transform-parent relation is authored by the child, but its parent
    // is also a logical reference. Remove children of a deleted target so
    // the shared document cannot retain a dangling hierarchy edge.
    const auto relations = components_.transform_parents();
    for (const auto& relation : relations) {
        if (relation.parent == id && relation.child != id) {
            components_.clear_transform_parent(relation.child);
        }
    }

    if (!components_.destroy(id)) {
        return false;
    }
    controller_shapes_.erase(id.value);
    if (const auto attachment = controller_attachments_.find(id.value);
        attachment != controller_attachments_.end())
    {
        target_controllers_.erase(attachment->second.target.value);
        controller_attachments_.erase(attachment);
    }
    target_controllers_.erase(id.value);
    for (auto it = controller_attachments_.begin();
        it != controller_attachments_.end();)
    {
        if (it->second.target == id) {
            target_controllers_.erase(it->second.target.value);
            it = controller_attachments_.erase(it);
        } else {
            ++it;
        }
    }
    for (auto it = roles_.begin(); it != roles_.end();) {
        if (it->second == id) {
            it = roles_.erase(it);
        } else {
            ++it;
        }
    }
    const auto old_selection_size = selected_components_.size();
    std::erase(selected_components_, id);
    if (selected_components_.size() != old_selection_size) {
        ++selection_revision_;
    }
    record_inventory_change();
    record_relation_change();
    touch_revision();
    return true;
}

bool AuthoringDocument::destroy_joint_recursive(ComponentId root) {
    const auto* meta = components_.find(root);
    if (meta == nullptr || meta->kind != orlrig::ComponentKind::Joint) {
        return false;
    }

    const auto packed = components_.packed_joints();
    const auto ids = components_.packed_joint_ids();
    const auto root_index = components_.joint_index(root);
    if (root_index < 0
        || static_cast<std::size_t>(root_index) >= packed.size()
        || packed.size() != ids.size())
    {
        return false;
    }

    std::vector<bool> removed(packed.size(), false);
    removed[static_cast<std::size_t>(root_index)] = true;
    bool changed = true;
    while (changed) {
        changed = false;
        for (std::size_t index = 0; index < packed.size(); ++index) {
            if (removed[index]) {
                continue;
            }
            const auto parent = packed[index].parent;
            if (parent >= 0
                && static_cast<std::size_t>(parent) < removed.size()
                && removed[static_cast<std::size_t>(parent)])
            {
                removed[index] = true;
                changed = true;
            }
        }
    }

    std::vector<std::int64_t> remapped(packed.size(), -1);
    std::int64_t next_index = 0;
    for (std::size_t index = 0; index < packed.size(); ++index) {
        if (!removed[index]) {
            remapped[index] = next_index++;
        }
    }

    for (std::size_t index = packed.size(); index-- > 0;) {
        if (removed[index] && !destroy(ids[index])) {
            return false;
        }
    }

    for (std::size_t index = 0; index < packed.size(); ++index) {
        if (removed[index]) {
            continue;
        }
        auto* joint = components_.joint(ids[index]);
        if (joint == nullptr || joint->parent < 0) {
            if (joint != nullptr) {
                joint->parent = -1;
            }
            continue;
        }
        const auto parent = joint->parent;
        if (static_cast<std::size_t>(parent) >= packed.size()
            || removed[static_cast<std::size_t>(parent)])
        {
            joint->parent = -1;
            continue;
        }
        joint->parent = remapped[static_cast<std::size_t>(parent)];
    }
    return true;
}

bool AuthoringDocument::set_joint_parent(
    ComponentId child,
    ComponentId parent,
    bool maintain_world,
    std::string* error)
{
    const auto* child_meta = components_.find(child);
    if (child_meta == nullptr
        || child_meta->kind != orlrig::ComponentKind::Joint)
    {
        return set_error(error, "Joint parent child must be a joint");
    }
    if (parent) {
        const auto* parent_meta = components_.find(parent);
        if (parent_meta == nullptr
            || parent_meta->kind != orlrig::ComponentKind::Joint)
        {
            return set_error(error, "Joint parent must be another joint");
        }
    }

    const auto packed = components_.packed_joints();
    const auto child_index = components_.joint_index(child);
    const auto parent_index = parent
        ? components_.joint_index(parent) : static_cast<std::int64_t>(-1);
    auto* child_value = components_.joint(child);
    if (child_value == nullptr || child_index < 0
        || static_cast<std::size_t>(child_index) >= packed.size()
        || parent_index < -1
        || (parent && static_cast<std::size_t>(parent_index) >= packed.size()))
    {
        return set_error(error, "Joint parent transform is unavailable");
    }

    orlrig::Joint updated = *child_value;
    if (maintain_world) {
        const glm::mat4 world =
            orlrig::joint_world_matrix(packed, child_index);
        const glm::mat4 parent_world = parent_index < 0
            ? glm::mat4{1.0f}
            : orlrig::joint_world_matrix(packed, parent_index);
        if (!orlrig::write_joint_local_matrix(
                updated, glm::inverse(parent_world) * world))
        {
            return set_error(
                error, "Joint world transform cannot be decomposed");
        }
    }

    if (!components_.set_joint_parent(child, parent, error)) {
        return false;
    }
    updated.parent = parent_index;
    *child_value = updated;
    record_relation_change();
    record_authoring_change(child);
    touch_revision();
    return true;
}

bool AuthoringDocument::set_joint_world_translation(
    ComponentId joint,
    const glm::vec3& world,
    std::string* error)
{
    const auto* meta = components_.find(joint);
    if (meta == nullptr || meta->kind != orlrig::ComponentKind::Joint) {
        return set_error(error, "Transform target must be a joint");
    }
    const auto index = components_.joint_index(joint);
    const auto packed = components_.packed_joints();
    if (index < 0
        || static_cast<std::size_t>(index) >= packed.size())
    {
        return set_error(error, "Joint transform is unavailable");
    }
    auto world_matrix = orlrig::joint_world_matrix(packed, index);
    world_matrix[3] = glm::vec4{world, 1.0f};
    return set_joint_world_xform(joint, world_matrix, error);
}

bool AuthoringDocument::set_joint_world_xform(
    ComponentId joint,
    const glm::mat4& world,
    std::string* error)
{
    const auto* meta = components_.find(joint);
    if (meta == nullptr || meta->kind != orlrig::ComponentKind::Joint) {
        return set_error(error, "Transform target must be a joint");
    }
    const auto index = components_.joint_index(joint);
    const auto packed = components_.packed_joints();
    auto* value = components_.joint(joint);
    if (value == nullptr || index < 0
        || static_cast<std::size_t>(index) >= packed.size())
    {
        return set_error(error, "Joint transform is unavailable");
    }
    const glm::mat4 previous_world =
        orlrig::joint_world_matrix(packed, index);
    if (matrices_equal(previous_world, world)) {
        return true;
    }
    if (!orlrig::write_joint_world_matrix(
            packed, index, world, *value))
    {
        return set_error(error, "Joint world transform cannot be decomposed");
    }
    record_authoring_change(joint);
    touch_revision();
    return true;
}

bool AuthoringDocument::attach_controller(
    ComponentId controller,
    ComponentId target,
    std::string* error)
{
    return attach_controller_impl(controller, target, false, error);
}

bool AuthoringDocument::attach_default_controller(
    ComponentId controller,
    ComponentId target,
    std::string* error)
{
    return attach_controller_impl(controller, target, true, error);
}

bool AuthoringDocument::attach_controller_impl(
    ComponentId controller,
    ComponentId target,
    bool is_default,
    std::string* error)
{
    const auto* controller_meta = components_.find(controller);
    if (controller_meta == nullptr
        || controller_meta->kind != orlrig::ComponentKind::Controller)
    {
        return set_error(error, "Attachment source is not a controller");
    }
    const auto* target_meta = components_.find(target);
    if (target_meta == nullptr
        || (target_meta->kind != orlrig::ComponentKind::Joint
            && target_meta->kind != orlrig::ComponentKind::Locator))
    {
        return set_error(error, "Attachment target must be a joint or locator");
    }
    const auto target_kind = target_meta->kind;
    if (is_default && target_kind != orlrig::ComponentKind::Locator) {
        return set_error(
            error, "Default controllers can only represent locators");
    }
    if (const auto found = target_controllers_.find(target.value);
        found != target_controllers_.end() && found->second != controller)
    {
        const auto* existing = controller_attachment(found->second);
        if (existing == nullptr || !existing->is_default
            || is_default)
        {
            return set_error(error, "Attachment target already has a controller");
        }
        // A user-authored controller replaces the locator's automatic
        // representation. Removing the default first prevents two controls
        // from occupying the same viewport location.
        if (!destroy(found->second)) {
            return set_error(
                error, "Unable to replace the locator default controller");
        }
    }
    if (!is_default && target_kind == orlrig::ComponentKind::Locator) {
        // Older in-memory documents could retain a default attachment after
        // the reverse target index had been replaced by a user controller.
        // Remove every such stale representation before authoring the new
        // controller attachment, so the viewport cannot draw two controls
        // for one locator.
        std::vector<ComponentId> stale_defaults;
        for (const auto& [attached_id, attachment] :
             controller_attachments_)
        {
            if (attachment.is_default
                && attachment.target == target
                && attached_id != controller.value)
            {
                stale_defaults.push_back(ComponentId{attached_id});
            }
        }
        for (const auto stale : stale_defaults) {
            if (!destroy(stale)) {
                return set_error(
                    error, "Unable to remove a stale locator controller");
            }
        }
    }

    if (controller_attachments_.contains(controller.value)) {
        detach_controller(controller);
    }
    glm::mat4 target_world{1.0f};
    if (!target_world_xform(target, target_world)) {
        return set_error(error, "Attachment target transform is unavailable");
    }

    ControllerAttachment attachment;
    attachment.target_kind = target_kind == orlrig::ComponentKind::Joint
        ? AttachmentTargetKind::Joint : AttachmentTargetKind::Locator;
    attachment.target = target;
    const bool locator_attachment =
        attachment.target_kind == AttachmentTargetKind::Locator;
    const glm::mat4 controller_world = locator_attachment
        ? target_world : controller_world_xform(controller);
    // A locator control is the locator's viewport representation, rather
    // than an independently placed control with a target-local offset.
    attachment.xform = locator_attachment
        ? glm::mat4{1.0f}
        : glm::inverse(target_world) * controller_world;
    attachment.is_default = is_default;
    controller_attachments_[controller.value] = attachment;
    target_controllers_[target.value] = controller;
    sync_locator_controller(controller, controller_world);
    if (!locator_attachment) {
        if (auto* value = components_.controller(controller)) {
            value->xform = controller_world;
            value->input_xform = glm::mat4{1.0f};
        }
    }
    record_relation_change();
    touch_revision();
    return true;
}

bool AuthoringDocument::detach_controller(ComponentId controller) {
    const auto found = controller_attachments_.find(controller.value);
    if (found == controller_attachments_.end()) {
        return false;
    }
    if (auto* value = components_.controller(controller)) {
        value->xform = controller_world_xform(controller);
        value->input_xform = glm::mat4{1.0f};
    }
    const auto target = found->second.target;
    if (const auto target_controller = target_controllers_.find(target.value);
        target_controller != target_controllers_.end()
        && target_controller->second == controller)
    {
        target_controllers_.erase(target_controller);
    }
    controller_attachments_.erase(found);
    record_relation_change();
    touch_revision();
    return true;
}

ControllerAttachment* AuthoringDocument::controller_attachment(
    ComponentId controller)
{
    const auto found = controller_attachments_.find(controller.value);
    return found == controller_attachments_.end()
        ? nullptr : &found->second;
}

const ControllerAttachment* AuthoringDocument::controller_attachment(
    ComponentId controller) const
{
    const auto found = controller_attachments_.find(controller.value);
    return found == controller_attachments_.end() ? nullptr : &found->second;
}

AuthoringDocument::ComponentId AuthoringDocument::attached_controller(
    ComponentId target) const
{
    const auto found = target_controllers_.find(target.value);
    return found == target_controllers_.end() ? ComponentId{} : found->second;
}

AuthoringDocument::ComponentId AuthoringDocument::default_controller(
    ComponentId target) const
{
    const auto controller = attached_controller(target);
    return controller && is_default_controller(controller)
        ? controller : ComponentId{};
}

bool AuthoringDocument::is_default_controller(ComponentId controller) const {
    const auto* attachment = controller_attachment(controller);
    return attachment != nullptr && attachment->is_default;
}

AuthoringDocument::ComponentId
AuthoringDocument::ensure_locator_default_controller(
    ComponentId locator,
    std::string* error)
{
    const auto* meta = components_.find(locator);
    if (meta == nullptr
        || meta->kind != orlrig::ComponentKind::Locator)
    {
        set_error(error, "Default controller target must be a locator");
        return {};
    }
    if (const auto existing = attached_controller(locator)) {
        if (is_default_controller(existing)) {
            return existing;
        }
        set_error(error, "Locator already has a user controller");
        return {};
    }
    const auto* value = components_.locator(locator);
    if (value == nullptr) {
        set_error(error, "Locator transform is unavailable");
        return {};
    }
    const auto controller = create_controller(
        unique_name(meta->name + "_ctrl"),
        orlrig::make_controller(glm::vec3{value->xform[3]}),
        "cross",
        error);
    if (!controller) {
        return {};
    }
    if (!attach_default_controller(controller, locator, error)) {
        destroy(controller);
        return {};
    }
    return controller;
}

bool AuthoringDocument::validate_controller_attachments(
    std::string* error) const
{
    for (const auto& [controller_id, attachment] : controller_attachments_) {
        const ComponentId controller{controller_id};
        const auto* controller_meta = components_.find(controller);
        const auto* target_meta = components_.find(attachment.target);
        if (controller_meta == nullptr
            || controller_meta->kind != orlrig::ComponentKind::Controller)
        {
            return set_error(
                error, "Attachment source is not a live controller");
        }
        if (target_meta == nullptr
            || (target_meta->kind != orlrig::ComponentKind::Joint
                && target_meta->kind != orlrig::ComponentKind::Locator))
        {
            return set_error(
                error, "Attachment target is not a live joint or locator");
        }
        const auto expected_kind = target_meta->kind
            == orlrig::ComponentKind::Joint
            ? AttachmentTargetKind::Joint : AttachmentTargetKind::Locator;
        if (attachment.target_kind != expected_kind) {
            return set_error(
                error, "Attachment target kind is inconsistent");
        }
        if (attachment.is_default
            && attachment.target_kind != AttachmentTargetKind::Locator)
        {
            return set_error(
                error, "Default controller must target a locator");
        }
        if (attachment.target_kind == AttachmentTargetKind::Locator) {
            const auto* value = components_.controller(controller);
            if (!is_identity_matrix(attachment.xform)
                || value == nullptr
                || !is_identity_matrix(value->input_xform))
            {
                return set_error(
                    error,
                    "Locator controller must use the locator transform directly");
            }
        }
        const auto reverse = target_controllers_.find(
            attachment.target.value);
        if (reverse == target_controllers_.end()
            || reverse->second != controller)
        {
            return set_error(
                error, "Attachment reverse index is inconsistent");
        }
        if (attachment.target == controller) {
            return set_error(
                error, "Controller attachment cycle detected");
        }
    }
    for (const auto& [target_id, controller] : target_controllers_) {
        const auto found = controller_attachments_.find(controller.value);
        if (found == controller_attachments_.end()
            || found->second.target.value != target_id)
        {
            return set_error(
                error, "Attachment target index is inconsistent");
        }
    }
    return true;
}

glm::mat4 AuthoringDocument::controller_world_xform(
    ComponentId controller) const
{
    if (is_locator_controller_attachment(controller)) {
        const auto* attachment = controller_attachment(controller);
        glm::mat4 world{1.0f};
        if (attachment != nullptr
            && target_world_xform(attachment->target, world))
        {
            return world;
        }
    }
    const auto* value = components_.controller(controller);
    return value == nullptr
        ? glm::mat4{1.0f} : value->xform * value->input_xform;
}

bool AuthoringDocument::set_controller_world_xform(
    ComponentId controller,
    const glm::mat4& world,
    std::string* error)
{
    auto* value = components_.controller(controller);
    if (value == nullptr) {
        return set_error(error, "Transform target is not a controller");
    }
    const auto* attachment = controller_attachment(controller);
    if (attachment == nullptr) {
        if (matrices_equal(
                value->xform * value->input_xform, world))
        {
            return true;
        }
        value->input_xform = glm::inverse(value->xform) * world;
        record_authoring_change(controller);
        touch_revision();
        return true;
    }
    if (attachment->target_kind == AttachmentTargetKind::Locator) {
        const auto* locator = components_.locator(attachment->target);
        if (locator != nullptr && matrices_equal(locator->xform, world)) {
            return true;
        }
        if (!set_locator_world_xform_internal(
                attachment->target, world, true, false, error))
        {
            return false;
        }
        auto* mutable_attachment =
            &controller_attachments_.at(controller.value);
        mutable_attachment->xform = glm::mat4{1.0f};
        mutable_attachment->input_drives_target = true;
        // The locator is the canonical runtime input for this attachment.
        // The controller is also journaled for its packed representation, but
        // dirty propagation must include the locator so graphs that read the
        // IK target are dispatched and its packed value is refreshed.
        record_authoring_change(attachment->target);
        sync_locator_controller(controller, world);
        record_authoring_change(controller);
        touch_revision();
        return true;
    }
    if (matrices_equal(
            value->xform * value->input_xform, world))
    {
        return true;
    }
    value->input_xform = glm::inverse(value->xform) * world;
    auto* mutable_attachment = &controller_attachments_.at(controller.value);
    mutable_attachment->input_drives_target = true;
    // A controller edit is applied to the attached target at the beginning
    // of the next evaluation tick. Journal the target as well as the
    // controller so both controller-driven and direct target graph inputs
    // receive the same dirty event.
    record_authoring_change(attachment->target);
    record_authoring_change(controller);
    touch_revision();
    return true;
}

bool AuthoringDocument::set_controller_setup_world_xform(
    ComponentId controller,
    const glm::mat4& world,
    std::string* error)
{
    auto* value = components_.controller(controller);
    if (value == nullptr) {
        return set_error(error, "Transform target is not a controller");
    }
    auto* attachment = controller_attachment(controller);
    if (attachment == nullptr) {
        if (matrices_equal(value->xform, world)
            && is_identity_matrix(value->input_xform))
        {
            return true;
        }
        value->xform = world;
        value->input_xform = glm::mat4{1.0f};
        record_authoring_change(controller);
        touch_revision();
        return true;
    }
    if (attachment->target_kind == AttachmentTargetKind::Locator) {
        if (!set_locator_world_xform_internal(
                attachment->target, world, true, false, error))
        {
            return false;
        }
        auto* mutable_attachment =
            &controller_attachments_.at(controller.value);
        mutable_attachment->xform = glm::mat4{1.0f};
        mutable_attachment->input_drives_target = false;
        record_authoring_change(attachment->target);
        sync_locator_controller(controller, world);
        record_authoring_change(controller);
        touch_revision();
        return true;
    }
    const glm::mat4 target_setup_world =
        value->xform * glm::inverse(attachment->xform);
    attachment->xform = glm::inverse(target_setup_world) * world;
    value->xform = world;
    value->input_xform = glm::mat4{1.0f};
    attachment->input_drives_target = false;
    record_authoring_change(controller);
    touch_revision();
    return true;
}

bool AuthoringDocument::apply_controller_inputs(std::string* error) {
    bool changed = false;
    for (const auto& [controller_id, attachment] : controller_attachments_) {
        if (!attachment.input_drives_target) {
            continue;
        }
        const auto* controller =
            components_.controller(ComponentId{controller_id});
        if (controller == nullptr) {
            return set_error(
                error, "Controller input source is no longer available");
        }
        if (attachment.target_kind == AttachmentTargetKind::Locator) {
            glm::mat4 target_world{1.0f};
            if (!target_world_xform(attachment.target, target_world)) {
                return set_error(
                    error, "Locator controller target is no longer available");
            }
            // Locator transforms are authoritative. There is no controller
            // input/offset to apply; keep the payload mirror canonical for
            // serialization and legacy consumers.
            sync_locator_controller(
                ComponentId{controller_id}, target_world);
            continue;
        }
        const glm::mat4 controller_world =
            controller->xform * controller->input_xform;
        const glm::mat4 target_world =
            controller_world * glm::inverse(attachment.xform);
        glm::mat4 previous_world{1.0f};
        if (target_world_xform(attachment.target, previous_world)
            && matrices_equal(previous_world, target_world))
        {
            continue;
        }
        if (!set_target_world_xform(
                attachment.target, target_world, error))
        {
            return false;
        }
        changed = true;
    }
    if (changed) {
        record_runtime_pose_change();
        touch_revision();
    }
    return true;
}

bool AuthoringDocument::set_locator_world_xform(
    ComponentId locator,
    const glm::mat4& world,
    bool driven_write,
    bool pose_edit,
    std::string* error)
{
    return set_locator_world_xform_internal(
        locator, world, driven_write, pose_edit, error);
}

bool AuthoringDocument::bind_transform_parent(
    ComponentId child,
    ComponentId parent,
    bool maintain_world,
    bool inherit_translation,
    bool inherit_rotation,
    bool inherit_scale,
    std::string* error)
{
    const auto* child_meta = components_.find(child);
    if (child_meta == nullptr
        || child_meta->kind != orlrig::ComponentKind::Locator)
    {
        return set_error(
            error, "Transform-parent child must be a locator");
    }
    const auto* parent_meta = components_.find(parent);
    if (parent_meta == nullptr
        || (parent_meta->kind != orlrig::ComponentKind::Joint
            && parent_meta->kind != orlrig::ComponentKind::Locator))
    {
        return set_error(
            error, "Transform-parent parent must be a joint or locator");
    }
    const auto* child_value = components_.locator(child);
    if (child_value == nullptr) {
        return set_error(
            error, "Transform-parent child transform is unavailable");
    }
    glm::mat4 parent_world{1.0f};
    if (!target_world_xform(parent, parent_world)) {
        return set_error(
            error, "Transform-parent parent transform is unavailable");
    }

    orlrig::TransformParentRelation relation;
    relation.child = child;
    relation.parent = parent;
    relation.parent_kind = parent_meta->kind == orlrig::ComponentKind::Joint
        ? orlrig::TransformParentKind::Joint
        : orlrig::TransformParentKind::Locator;
    relation.inherit_translation = inherit_translation;
    relation.inherit_rotation = inherit_rotation;
    relation.inherit_scale = inherit_scale;
    const glm::mat4 inherited_parent = orlrig::inherited_parent_matrix(
        parent_world,
        relation.inherit_translation,
        relation.inherit_rotation,
        relation.inherit_scale);
    relation.local_offset = maintain_world
        ? glm::inverse(inherited_parent) * child_value->xform
        : glm::mat4{1.0f};
    relation.enabled = true;
    const bool result = components_.set_transform_parent(
        std::move(relation), error);
    if (result) {
        record_relation_change();
        record_authoring_change(child);
        touch_revision();
    }
    return result;
}

bool AuthoringDocument::clear_transform_parent(
    ComponentId child,
    bool maintain_world,
    std::string* error)
{
    auto* child_value = components_.locator(child);
    const auto* relation = components_.transform_parent(child);
    if (child_value == nullptr || relation == nullptr) {
        return set_error(
            error, "Transform-parent locator or relation is unavailable");
    }

    glm::mat4 world = child_value->xform;
    if (maintain_world && relation->enabled
        && relation->parent_kind != orlrig::TransformParentKind::World)
    {
        glm::mat4 parent_world{1.0f};
        if (!target_world_xform(relation->parent, parent_world)) {
            return set_error(
                error, "Transform-parent parent transform is unavailable");
        }
        const glm::mat4 inherited = orlrig::inherited_parent_matrix(
            parent_world,
            relation->inherit_translation,
            relation->inherit_rotation,
            relation->inherit_scale);
        world = inherited * relation->local_offset;
    }
    if (!components_.clear_transform_parent(child)) {
        return set_error(error, "Unable to clear transform parent");
    }
    if (maintain_world) {
        child_value->xform = world;
    }
    record_relation_change();
    record_authoring_change(child);
    touch_revision();
    return true;
}

const orlrig::TransformParentRelation*
AuthoringDocument::transform_parent(ComponentId child) const
{
    return components_.transform_parent(child);
}

bool AuthoringDocument::mirror_joints(
    const std::vector<ComponentId>& selected_joints,
    MirrorAxis axis,
    std::vector<ComponentId>* created,
    std::string* error)
{
    if (selected_joints.empty()) {
        return set_error(error, "Select one or more joints first");
    }
    const auto packed = components_.packed_joints();
    const auto ids = components_.packed_joint_ids();
    if (packed.empty() || packed.size() != ids.size()) {
        return set_error(error, "No valid joints are selected");
    }

    std::vector<bool> copied(packed.size(), false);
    for (const auto id : selected_joints) {
        if (components_.joint(id) == nullptr) {
            return set_error(error, "Selection contains an unavailable joint");
        }
        const auto found = std::find(ids.begin(), ids.end(), id);
        if (found == ids.end()) {
            return set_error(error, "Selection contains an unavailable joint");
        }
        copied[static_cast<std::size_t>(
            std::distance(ids.begin(), found))] = true;
    }

    bool changed = true;
    while (changed) {
        changed = false;
        for (std::size_t index = 0; index < packed.size(); ++index) {
            if (copied[index]) {
                continue;
            }
            const auto parent = packed[index].parent;
            if (parent >= 0
                && static_cast<std::size_t>(parent) < copied.size()
                && copied[static_cast<std::size_t>(parent)])
            {
                copied[index] = true;
                changed = true;
            }
        }
    }

    std::vector<std::size_t> pending;
    for (std::size_t index = 0; index < packed.size(); ++index) {
        if (copied[index]) {
            pending.push_back(index);
        }
    }
    std::vector<ComponentId> copied_ids(packed.size());
    std::vector<ComponentId> created_ids;

    const auto rollback = [&] {
        for (auto it = created_ids.rbegin(); it != created_ids.rend(); ++it) {
            if (components_.find(*it) != nullptr) {
                destroy_joint_recursive(*it);
            }
        }
    };

    while (!pending.empty()) {
        bool progress = false;
        for (auto it = pending.begin(); it != pending.end();) {
            const std::size_t index = *it;
            const auto original_parent = packed[index].parent;
            if (original_parent >= 0
                && static_cast<std::size_t>(original_parent) < copied.size()
                && copied[static_cast<std::size_t>(original_parent)]
                && !copied_ids[static_cast<std::size_t>(original_parent)])
            {
                ++it;
                continue;
            }

            ComponentId parent_id;
            if (original_parent >= 0
                && static_cast<std::size_t>(original_parent) < packed.size())
            {
                parent_id = copied[static_cast<std::size_t>(original_parent)]
                    ? copied_ids[static_cast<std::size_t>(original_parent)]
                    : ids[static_cast<std::size_t>(original_parent)];
            }

            const auto current = components_.packed_joints();
            const auto parent_index = parent_id
                ? components_.joint_index(parent_id)
                : static_cast<std::int64_t>(-1);
            if (parent_index >= 0
                && static_cast<std::size_t>(parent_index) >= current.size())
            {
                rollback();
                return set_error(error, "Mirrored joint parent is invalid");
            }

            const glm::vec3 original_world = glm::vec3{
                orlrig::joint_world_matrix(packed,
                    static_cast<std::int64_t>(index))[3]};
            const glm::vec3 mirrored_world =
                mirrored_position(original_world, axis);
            auto joint = packed[index];
            joint.parent = parent_index;
            joint.selected = 0;
            const glm::vec3 local = orlrig::world_to_local(
                current, parent_index, mirrored_world);
            joint.translation[0] = local.x;
            joint.translation[1] = local.y;
            joint.translation[2] = local.z;
            joint.translation[3] = 0.0;

            const auto* source = components_.find(ids[index]);
            const std::string source_name =
                source == nullptr ? "joint" : source->name;
            const std::string mirror_base = source_name + "_mirror";
            std::string mirror_name = mirror_base;
            for (std::size_t suffix = 2;
                 components_.contains(mirror_name);
                 ++suffix)
            {
                mirror_name = mirror_base + std::to_string(suffix);
            }
            const auto id = components_.create_joint(
                std::move(mirror_name), std::move(joint));
            if (!id) {
                rollback();
                return set_error(error, "Failed to create mirrored joint");
            }
            copied_ids[index] = id;
            created_ids.push_back(id);
            it = pending.erase(it);
            progress = true;
        }
        if (!progress) {
            rollback();
            return set_error(error,
                "Joint hierarchy contains an invalid cycle");
        }
    }

    if (created != nullptr) {
        *created = std::move(created_ids);
    }
    touch_revision();
    return true;
}

bool AuthoringDocument::create_two_bone_ik(
    ComponentId end_joint,
    ComponentId* constraint_id,
    ComponentId* target_controller,
    ComponentId* pole_controller,
    std::string* error)
{
    if (components_.joint(end_joint) == nullptr) {
        return set_error(error, "End joint is unavailable");
    }
    bool already_bound = false;
    components_.for_each([&](const orlrig::Component& component) {
        if (component.kind != orlrig::ComponentKind::Constraint) {
            return;
        }
        const auto* constraint = components_.constraint(component.id);
        already_bound = already_bound || (constraint != nullptr
            && constraint->bound && constraint->end == end_joint);
    });
    if (already_bound) {
        return set_error(error, "That end already has a two-bone solver");
    }

    const auto end_index = components_.joint_index(end_joint);
    const auto packed = components_.packed_joints();
    if (end_index < 0
        || static_cast<std::size_t>(end_index) >= packed.size())
    {
        return set_error(error, "End joint is unavailable");
    }
    const auto chain = orlrig::make_two_bone_chain(packed, end_index);
    if (!chain.has_value()) {
        return set_error(error, "End joint needs a parent and grandparent");
    }
    const auto ids = components_.packed_joint_ids();
    const ComponentId root_id = ids[static_cast<std::size_t>(chain->root)];
    const ComponentId mid_id = ids[static_cast<std::size_t>(chain->mid)];

    const auto target_locator = create_locator(
        unique_name("ik_target_locator"), chain->end_world, error);
    if (!target_locator) {
        return false;
    }
    const auto target = default_controller(target_locator);
    if (!target
        || !set_controller_shape(target, "circle", error))
    {
        destroy(target_locator);
        return set_error(error, "Failed to create IK target controller");
    }

    const auto pole_position = orlrig::pole_position(
        chain->root_world, chain->mid_world, chain->end_world);
    const auto pole_locator = create_locator(
        unique_name("ik_pole_locator"), pole_position, error);
    if (!pole_locator) {
        destroy(target_locator);
        return false;
    }
    const auto pole = default_controller(pole_locator);
    if (!pole
        || !set_controller_shape(pole, "polygon", error))
    {
        destroy(pole_locator);
        destroy(target_locator);
        return set_error(error, "Failed to create IK pole controller");
    }

    orlrig::ConstraintData data;
    data.type = "ik_two_bone";
    data.root = root_id;
    data.mid = mid_id;
    data.end = end_joint;
    data.target = target_locator;
    data.pole = pole_locator;
    data.bound = true;

    const auto constraint = components_.create_constraint(
        unique_name("ik_two_bone"), data);
    if (!constraint) {
        destroy(pole_locator);
        destroy(target_locator);
        return set_error(error, "Failed to create IK constraint");
    }

    if (constraint_id != nullptr) {
        *constraint_id = constraint;
    }
    if (target_controller != nullptr) {
        *target_controller = target;
    }
    if (pole_controller != nullptr) {
        *pole_controller = pole;
    }
    touch_revision();
    return true;
}

bool AuthoringDocument::convert_coordinate_frame(
    const Frame& from,
    const Frame& to,
    std::string* error)
{
    if (!scene_.convert_coordinate_frame(from, to, error)) {
        return false;
    }
    if (!components_.convert_coordinate_frame(from, to, error)) {
        std::string rollback_error;
        scene_.convert_coordinate_frame(to, from, &rollback_error);
        return false;
    }
    for (auto& [_, attachment] : controller_attachments_) {
        if (attachment.target_kind == AttachmentTargetKind::Joint) {
            attachment.xform =
                frame_convert_matrix(from, to, attachment.xform);
        } else if (attachment.target_kind == AttachmentTargetKind::Locator) {
            attachment.xform = glm::mat4{1.0f};
        }
    }
    coordinate_frame_ = to;
    touch_revision();
    return true;
}

void AuthoringDocument::set_graph(orlgraph::GraphModule module) {
    deformer_graph_ = std::move(module);
    solver_graph_ = {};
    staged_graphs_ = false;
    input_mappings_.clear();
    ++graph_revision_;
    touch_revision();
}

void AuthoringDocument::set_stage_graphs(
    orlgraph::GraphModule solver,
    orlgraph::GraphModule deformer)
{
    solver_graph_ = std::move(solver);
    deformer_graph_ = std::move(deformer);
    staged_graphs_ = true;
    input_mappings_.clear();
    ++graph_revision_;
    touch_revision();
}

void AuthoringDocument::ensure_stage_graphs() {
    if (staged_graphs_) {
        return;
    }
    solver_graph_ = {};
    solver_graph_.module_id = deformer_graph_.module_id.empty()
        ? "orlrig.solver" : deformer_graph_.module_id + ".solver";
    solver_graph_.language_version = deformer_graph_.language_version;
    solver_graph_.logical_abi_version = deformer_graph_.logical_abi_version;
    staged_graphs_ = true;
    ++graph_revision_;
    touch_revision();
}

void AuthoringDocument::reset_project_graphs() {
    orlgraph::GraphModule solver;
    solver.module_id = "orl.project.solver";
    orlgraph::GraphModule deformer;
    deformer.module_id = "orl.project.deformer";
    set_stage_graphs(std::move(solver), std::move(deformer));
}

orlgraph::GraphModule& AuthoringDocument::stage_graph(
    orlgraph::GraphStage stage)
{
    if (stage == orlgraph::GraphStage::Solver) {
        ensure_stage_graphs();
        return solver_graph_;
    }
    return deformer_graph_;
}

const orlgraph::GraphModule& AuthoringDocument::stage_graph(
    orlgraph::GraphStage stage) const
{
    return stage == orlgraph::GraphStage::Solver
        ? solver_graph_ : deformer_graph_;
}

bool AuthoringDocument::map_input(
    const orlgraph::StableId& graph_input,
    const orlgraph::StableId& scene_input,
    std::string* error)
{
    const auto contains_input = [&graph_input](
        const orlgraph::GraphModule& graph) {
        return graph.input(graph_input) != nullptr;
    };
    if (!contains_input(deformer_graph_)
        && (!staged_graphs_ || !contains_input(solver_graph_)))
    {
        return set_error(
            error, "Unknown graph input: " + graph_input.value);
    }
    input_mappings_[graph_input] = scene_input;
    touch_graph();
    return true;
}

bool AuthoringDocument::map_input_by_binding(
    std::string_view graph_binding,
    std::string scene_binding,
    std::string* error)
{
    const auto find_binding = [&](const orlgraph::GraphModule& graph)
        -> std::optional<orlgraph::StableId> {
        for (const auto& [id, input] : graph.inputs()) {
            if (id.value == graph_binding || input.binding == graph_binding) {
                return id;
            }
        }
        return std::nullopt;
    };
    auto id = find_binding(deformer_graph_);
    if (!id.has_value() && staged_graphs_) {
        id = find_binding(solver_graph_);
    }
    if (!id.has_value()) {
        return set_error(
            error, "No graph input has binding '"
                + std::string{graph_binding} + "'");
    }
    return map_input(
        *id, orlgraph::StableId{std::move(scene_binding)}, error);
}

bool AuthoringDocument::unmap_input(
    const orlgraph::StableId& graph_input,
    std::string* error)
{
    if (input_mappings_.erase(graph_input) == 0) {
        return set_error(
            error, "Graph input is not mapped: " + graph_input.value);
    }
    touch_graph();
    return true;
}

void AuthoringDocument::set_role(std::string role_name, ComponentId id) {
    if (role_name.empty()) {
        return;
    }
    if (id && components_.find(id) == nullptr) {
        return;
    }
    if (!id) {
        roles_.erase(role_name);
        touch_revision();
        return;
    }
    roles_[std::move(role_name)] = id;
    touch_revision();
}

AuthoringDocument::ComponentId AuthoringDocument::role(
    std::string_view role_name) const
{
    const auto found = roles_.find(std::string{role_name});
    return found == roles_.end() ? ComponentId{} : found->second;
}

bool AuthoringDocument::select_components(
    const std::vector<ComponentId>& ids,
    bool add,
    std::string* error)
{
    for (const auto id : ids) {
        if (components_.find(id) == nullptr) {
            return set_error(
                error, "Selection contains an unknown component");
        }
    }

    const auto previous = selected_components_;
    if (!add) {
        selected_components_.clear();
    }
    for (const auto id : ids) {
        if (!contains_id(selected_components_, id)) {
            selected_components_.push_back(id);
        }
    }
    if (selected_components_ != previous) {
        ++selection_revision_;
        touch_revision();
    }
    return true;
}

void AuthoringDocument::clear_selection() {
    if (selected_components_.empty()) {
        return;
    }
    selected_components_.clear();
    ++selection_revision_;
    touch_revision();
}

bool AuthoringDocument::is_component_selected(ComponentId id) const {
    return contains_id(selected_components_, id);
}

const std::string* AuthoringDocument::controller_shape(ComponentId id) const {
    const auto found = controller_shapes_.find(id.value);
    return found == controller_shapes_.end() ? nullptr : &found->second;
}

bool AuthoringDocument::set_controller_shape(
    ComponentId id,
    std::string shape,
    std::string* error)
{
    if (components_.controller(id) == nullptr) {
        return set_error(error, "Component is not a controller");
    }
    shape = normalized_shape(shape);
    if (!valid_controller_shape(shape)) {
        return set_error(error, "Unknown controller shape '" + shape + "'");
    }
    controller_shapes_[id.value] = std::move(shape);
    touch_revision();
    return true;
}

bool AuthoringDocument::adopt_coordinate_frame(
    const Frame& frame,
    std::string* error)
{
    if (!frame.valid()) {
        return set_error(error, "Coordinate frame is invalid");
    }
    coordinate_frame_ = frame;
    touch_revision();
    return true;
}

bool AuthoringDocument::set_coordinate_frame(
    const Frame& frame,
    std::string* error)
{
    if (!frame.valid()) {
        return set_error(error, "Coordinate frame is invalid");
    }
    if (coordinate_frame_.same_basis(frame)) {
        return true;
    }
    return convert_coordinate_frame(coordinate_frame_, frame, error);
}

bool AuthoringDocument::set_error(
    std::string* error,
    std::string message) const
{
    if (error != nullptr) {
        *error = std::move(message);
    }
    return false;
}

bool AuthoringDocument::target_world_xform(
    ComponentId target,
    glm::mat4& world) const
{
    const auto* meta = components_.find(target);
    if (meta == nullptr) {
        return false;
    }
    if (meta->kind == orlrig::ComponentKind::Locator) {
        const auto* locator = components_.locator(target);
        if (locator == nullptr) {
            return false;
        }
        world = locator->xform;
        return true;
    }
    if (meta->kind != orlrig::ComponentKind::Joint) {
        return false;
    }
    const auto index = components_.joint_index(target);
    const auto packed = components_.packed_joints();
    if (index < 0 || static_cast<std::size_t>(index) >= packed.size()) {
        return false;
    }
    world = orlrig::joint_world_matrix(packed, index);
    return true;
}

bool AuthoringDocument::set_target_world_xform(
    ComponentId target,
    const glm::mat4& world,
    std::string* error)
{
    const auto* meta = components_.find(target);
    if (meta == nullptr) {
        return set_error(error, "Transform target no longer exists");
    }
    if (meta->kind == orlrig::ComponentKind::Locator) {
        return set_locator_world_xform_internal(
            target, world, true, false, error);
    }
    if (meta->kind != orlrig::ComponentKind::Joint) {
        return set_error(error, "Transform target is not a joint or locator");
    }
    auto* joint = components_.joint(target);
    const auto index = components_.joint_index(target);
    const auto packed = components_.packed_joints();
    if (joint == nullptr || index < 0
        || static_cast<std::size_t>(index) >= packed.size())
    {
        return set_error(error, "Joint transform is unavailable");
    }
    if (matrices_equal(
            orlrig::joint_world_matrix(packed, index), world))
    {
        return true;
    }
    if (!orlrig::write_joint_world_matrix(packed, index, world, *joint)) {
        return set_error(error, "Joint world transform cannot be decomposed");
    }
    record_runtime_pose_change();
    return true;
}

bool AuthoringDocument::set_locator_world_xform_internal(
    ComponentId locator,
    const glm::mat4& world,
    bool driven_write,
    bool pose_edit,
    std::string* error)
{
    auto* value = components_.locator(locator);
    if (value == nullptr) {
        return set_error(error, "Locator transform is unavailable");
    }
    if (matrices_equal(value->xform, world)) {
        return true;
    }
    const auto attached = attached_controller(locator);
    const auto* attachment = attached
        ? controller_attachment(attached) : nullptr;
    const auto* existing = components_.transform_parent(locator);
    const bool parented = existing != nullptr
        && existing->enabled
        && existing->parent_kind != orlrig::TransformParentKind::World;
    if (!driven_write && attached
        && (attachment == nullptr || !attachment->is_default))
    {
        return set_error(
            error, "Controller-owned locator cannot be edited directly");
    }
    if (parented && !driven_write && !pose_edit) {
        return set_error(
            error, "Parented locator cannot be edited in the current mode");
    }
    if (parented) {
        glm::mat4 parent_world{1.0f};
        if (!target_world_xform(existing->parent, parent_world)) {
            return set_error(
                error, "Transform-parent parent transform is unavailable");
        }
        const glm::mat4 inherited = orlrig::inherited_parent_matrix(
            parent_world,
            existing->inherit_translation,
            existing->inherit_rotation,
            existing->inherit_scale);
        if (!components_.set_transform_local_offset(
                locator, glm::inverse(inherited) * world))
        {
            return set_error(
                error, "Unable to update locator transform-parent offset");
        }
    }
    value->xform = world;
    auto* mutable_attachment = attached
        ? controller_attachment(attached) : nullptr;
    if (attached && mutable_attachment != nullptr
        && mutable_attachment->target_kind
            == AttachmentTargetKind::Locator)
    {
        // Every locator controller is a representation of this transform.
        // Keep the legacy controller payload synchronized, but never let it
        // introduce an independent setup or input offset.
        mutable_attachment->xform = glm::mat4{1.0f};
        sync_locator_controller(attached, world);
    }
    if (driven_write) {
        record_runtime_pose_change();
    } else {
        record_authoring_change(locator);
    }
    touch_revision();
    return true;
}

bool AuthoringDocument::is_locator_controller_attachment(
    ComponentId controller) const
{
    const auto* attachment = controller_attachment(controller);
    return attachment != nullptr
        && attachment->target_kind == AttachmentTargetKind::Locator;
}

void AuthoringDocument::sync_locator_controller(
    ComponentId controller,
    const glm::mat4& world)
{
    auto* attachment = controller_attachment(controller);
    if (attachment == nullptr
        || attachment->target_kind != AttachmentTargetKind::Locator)
    {
        return;
    }
    attachment->xform = glm::mat4{1.0f};
    if (auto* value = components_.controller(controller)) {
        value->xform = world;
        value->input_xform = glm::mat4{1.0f};
    }
}

std::string AuthoringDocument::unique_name(std::string_view prefix) const {
    for (std::size_t index = 1;; ++index) {
        const std::string candidate =
            std::string{prefix} + std::to_string(index);
        if (!components_.contains(candidate)) {
            return candidate;
        }
    }
}

bool AuthoringDocument::valid_controller_shape(
    std::string_view shape) const
{
    return shape == "circle" || shape == "square"
        || shape == "triangle" || shape == "diamond"
        || shape == "star" || shape == "cross"
        || shape == "arrow" || shape == "polygon";
}

void AuthoringDocument::set_pending_mesh_geometry(
    std::string name, orlrig::MeshData mesh)
{
    pending_mesh_geometry_[std::move(name)] = std::move(mesh);
}

std::optional<orlrig::MeshData>
AuthoringDocument::take_pending_mesh_geometry(std::string_view name) {
    const auto found = pending_mesh_geometry_.find(std::string{name});
    if (found == pending_mesh_geometry_.end()) {
        return std::nullopt;
    }
    orlrig::MeshData mesh = std::move(found->second);
    pending_mesh_geometry_.erase(found);
    return mesh;
}

void AuthoringDocument::clear_pending_mesh_geometry() {
    pending_mesh_geometry_.clear();
}

std::string AuthoringDocument::normalized_shape(std::string_view shape) {
    std::string result{shape};
    for (char& value : result) {
        value = static_cast<char>(
            std::tolower(static_cast<unsigned char>(value)));
    }
    if (result == "curve") {
        result = "circle";
    }
    return result;
}

} // namespace ORL::viewer_core
