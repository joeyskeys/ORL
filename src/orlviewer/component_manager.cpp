#include "component_manager.hpp"

#include "runtime_config.hpp"

#include <glm/gtc/matrix_inverse.hpp>

#include "../orlexec/orlrig/transform_hierarchy.hpp"
#include "ORL/frame_glm.h"

#include <utility>
#include <vector>

namespace ORL
{

namespace
{

std::string shape_name(orlviewer::ControllerShape shape) {
    switch (shape) {
    case orlviewer::ControllerShape::Circle:
        return "circle";
    case orlviewer::ControllerShape::Square:
        return "square";
    case orlviewer::ControllerShape::Triangle:
        return "triangle";
    case orlviewer::ControllerShape::Diamond:
        return "diamond";
    case orlviewer::ControllerShape::Star:
        return "star";
    case orlviewer::ControllerShape::Cross:
        return "cross";
    case orlviewer::ControllerShape::Arrow:
        return "arrow";
    case orlviewer::ControllerShape::Polygon:
        return "polygon";
    }
    return "circle";
}

orlviewer::ControllerShape shape_value(std::string_view shape) {
    if (shape == "square") {
        return orlviewer::ControllerShape::Square;
    }
    if (shape == "triangle") {
        return orlviewer::ControllerShape::Triangle;
    }
    if (shape == "diamond") {
        return orlviewer::ControllerShape::Diamond;
    }
    if (shape == "star") {
        return orlviewer::ControllerShape::Star;
    }
    if (shape == "cross") {
        return orlviewer::ControllerShape::Cross;
    }
    if (shape == "arrow") {
        return orlviewer::ControllerShape::Arrow;
    }
    if (shape == "polygon") {
        return orlviewer::ControllerShape::Polygon;
    }
    return orlviewer::ControllerShape::Circle;
}

} // namespace

ComponentManager::ComponentManager()
    : owned_document_(std::make_unique<viewer_core::AuthoringDocument>())
    , document_(owned_document_.get())
{
}

ComponentManager::ComponentManager(
    viewer_core::AuthoringDocument& document)
    : document_(&document)
{
}

ComponentId ComponentManager::create_joint(std::string name, orlviewer::Joint joint) {
    return document_->create_joint(std::move(name), joint);
}

ComponentId ComponentManager::create_controller(std::string name,
    orlrig::Controller controller,
    orlviewer::ControllerShape shape)
{
    const auto id = document_->create_controller(
        name, controller, shape_name(shape));
    return id;
}

ComponentId ComponentManager::create_locator(std::string name,
    orlrig::Locator locator)
{
    return document_->create_locator(std::move(name), locator);
}

ComponentId ComponentManager::create_locator_without_default_controller(
    std::string name, orlrig::Locator locator)
{
    return document_->create_locator_without_default_controller(
        std::move(name), locator);
}

ComponentId ComponentManager::create_curve(std::string name, CurveLink curve) {
    const auto id = document_->create_curve(name);
    if (id) {
        display_.curves.emplace(id.value, std::move(curve));
    }
    return id;
}

ComponentId ComponentManager::create_weight(std::string name, WeightData weight) {
    return document_->create_weight(std::move(name), std::move(weight));
}

ComponentId ComponentManager::create_constraint(std::string name, ConstraintData constraint) {
    return document_->create_constraint(
        std::move(name), std::move(constraint));
}

ComponentId ComponentManager::create_deformer(std::string name, DeformerData deformer) {
    return document_->create_deformer(
        std::move(name), std::move(deformer));
}

bool ComponentManager::destroy(ComponentId id) {
    if (!document_->destroy(id)) {
        return false;
    }
    display_.links.erase(id.value);
    display_.curves.erase(id.value);
    prune_display_state();
    return true;
}

bool ComponentManager::destroy(std::string_view name) {
    const auto* comp = find(name);
    return comp != nullptr && destroy(comp->id);
}

bool ComponentManager::destroy_joint_recursive(ComponentId root) {
    const bool destroyed = document_->destroy_joint_recursive(root);
    if (!destroyed) {
        return false;
    }
    prune_display_state();
    return true;
}

void ComponentManager::destroy_kind(ComponentKind kind) {
    std::vector<ComponentId> ids;
    document_->components().for_each([&](const Component& meta) {
        if (meta.kind == kind) {
            ids.push_back(meta.id);
        }
    });
    for (const ComponentId id : ids) {
        destroy(id);
    }
}

bool ComponentManager::rename(ComponentId id, std::string new_name) {
    return document_->components().rename(id, std::move(new_name));
}

bool ComponentManager::bind_display(ComponentId id, DisplayLink display) {
    auto* meta = find(id);
    if (meta == nullptr) {
        return false;
    }
    display_.links[id.value] = std::move(display);
    return true;
}

bool ComponentManager::unbind_display(ComponentId id) {
    return bind_display(id, {});
}

void ComponentManager::prune_display_state() {
    for (auto it = display_.links.begin(); it != display_.links.end();) {
        if (document_->components().find(ComponentId{it->first}) == nullptr) {
            it = display_.links.erase(it);
        } else {
            ++it;
        }
    }
    for (auto it = display_.curves.begin(); it != display_.curves.end();) {
        if (document_->components().find(ComponentId{it->first}) == nullptr) {
            it = display_.curves.erase(it);
        } else {
            ++it;
        }
    }
}

const Component* ComponentManager::find(ComponentId id) const {
    return document_->components().find(id);
}

Component* ComponentManager::find(ComponentId id) {
    return document_->components().find(id);
}

const Component* ComponentManager::find(std::string_view name) const {
    return document_->components().find(name);
}

Component* ComponentManager::find(std::string_view name) {
    return document_->components().find(name);
}

orlviewer::Joint* ComponentManager::joint(ComponentId id) {
    return document_->components().joint(id);
}

const orlviewer::Joint* ComponentManager::joint(ComponentId id) const {
    return document_->components().joint(id);
}

orlrig::Controller* ComponentManager::controller(ComponentId id) {
    return document_->components().controller(id);
}

const orlrig::Controller* ComponentManager::controller(ComponentId id) const {
    return document_->components().controller(id);
}

orlrig::Locator* ComponentManager::locator(ComponentId id) {
    return document_->components().locator(id);
}

const orlrig::Locator* ComponentManager::locator(ComponentId id) const {
    return document_->components().locator(id);
}

orlviewer::ControllerShape ComponentManager::controller_shape(ComponentId id) const {
    const auto* shape = document_->controller_shape(id);
    return shape == nullptr
        ? orlviewer::ControllerShape::Curve : shape_value(*shape);
}

bool ComponentManager::set_controller_shape(
    ComponentId id, orlviewer::ControllerShape shape)
{
    std::string error;
    return document_->set_controller_shape(
        id, shape_name(shape), &error);
}

CurveLink* ComponentManager::curve(ComponentId id) {
    const auto found = display_.curves.find(id.value);
    return found == display_.curves.end() ? nullptr : &found->second;
}

const CurveLink* ComponentManager::curve(ComponentId id) const {
    const auto found = display_.curves.find(id.value);
    return found == display_.curves.end() ? nullptr : &found->second;
}

WeightData* ComponentManager::weight(ComponentId id) {
    return document_->components().weight(id);
}

const WeightData* ComponentManager::weight(ComponentId id) const {
    return document_->components().weight(id);
}

ConstraintData* ComponentManager::constraint(ComponentId id) {
    return document_->components().constraint(id);
}

const ConstraintData* ComponentManager::constraint(ComponentId id) const {
    return document_->components().constraint(id);
}

DeformerData* ComponentManager::deformer(ComponentId id) {
    return document_->components().deformer(id);
}

const DeformerData* ComponentManager::deformer(ComponentId id) const {
    return document_->components().deformer(id);
}

std::size_t ComponentManager::size(ComponentKind kind) const {
    return document_->components().size(kind);
}

bool ComponentManager::contains(std::string_view name) const {
    return document_->components().contains(name);
}

std::vector<orlviewer::Joint> ComponentManager::packed_joints() const {
    return document_->components().packed_joints();
}

std::vector<ComponentId> ComponentManager::packed_joint_ids() const {
    return document_->components().packed_joint_ids();
}

std::int64_t ComponentManager::joint_index(ComponentId id) const {
    return document_->components().joint_index(id);
}

std::vector<orlrig::Locator> ComponentManager::packed_locators() const {
    return document_->components().packed_locators();
}

std::vector<ComponentId> ComponentManager::packed_locator_ids() const {
    return document_->components().packed_locator_ids();
}

std::int64_t ComponentManager::locator_index(ComponentId id) const {
    return document_->components().locator_index(id);
}

bool ComponentManager::attach_controller(ComponentId controller,
    ComponentId target, std::string* error)
{
    return document_->attach_controller(controller, target, error);
}

bool ComponentManager::detach_controller(ComponentId controller) {
    return document_->detach_controller(controller);
}

ControllerAttachment* ComponentManager::controller_attachment(
    ComponentId controller)
{
    return document_->controller_attachment(controller);
}

const ControllerAttachment* ComponentManager::controller_attachment(
    ComponentId controller) const
{
    return document_->controller_attachment(controller);
}

ComponentId ComponentManager::attached_controller(ComponentId target) const {
    return document_->attached_controller(target);
}

ComponentId ComponentManager::default_controller(ComponentId target) const {
    return document_->default_controller(target);
}

bool ComponentManager::is_default_controller(ComponentId controller) const {
    return document_->is_default_controller(controller);
}

bool ComponentManager::validate_controller_attachments(
    std::string* error) const
{
    return document_->validate_controller_attachments(error);
}

glm::mat4 ComponentManager::controller_world_xform(ComponentId controller) const {
    return document_->controller_world_xform(controller);
}

glm::mat4 ComponentManager::controller_display_world_xform(
    ComponentId controller) const
{
    // The shared document resolves locator attachments directly from the
    // locator transform. Keep display and runtime/query transforms on the
    // same path for both automatic and user-authored locator controls.
    return controller_world_xform(controller);
}

bool ComponentManager::set_controller_world_xform(ComponentId controller,
    const glm::mat4& world, std::string* error)
{
    return document_->set_controller_world_xform(controller, world, error);
}

bool ComponentManager::set_controller_setup_world_xform(
    ComponentId controller, const glm::mat4& world, std::string* error)
{
    return document_->set_controller_setup_world_xform(
        controller, world, error);
}

bool ComponentManager::apply_controller_inputs(std::string* error) {
    return document_->apply_controller_inputs(error);
}

bool ComponentManager::set_locator_world_xform(ComponentId locator,
    const glm::mat4& world)
{
    // Evaluation is a posing session. A parented locator stays movable so it
    // can drive solvers; the write updates the pose offset, not the blueprint.
    return document_->set_locator_world_xform(
        locator, world, false, runtime_config.evaluate_orl);
}

bool ComponentManager::set_joint_parent(
    ComponentId child, ComponentId parent, bool maintain_world,
    std::string* error)
{
    return document_->set_joint_parent(child, parent, maintain_world, error);
}

bool ComponentManager::bind_transform_parent(
    ComponentId child, ComponentId parent, bool maintain_world,
    bool inherit_translation, bool inherit_rotation,
    bool inherit_scale, std::string* error)
{
    return document_->bind_transform_parent(
        child, parent, maintain_world,
        inherit_translation, inherit_rotation, inherit_scale, error);
}

bool ComponentManager::clear_transform_parent(
    ComponentId child, bool maintain_world)
{
    return document_->clear_transform_parent(child, maintain_world);
}

bool ComponentManager::convert_coordinate_frame(
    const Frame& from, const Frame& to, std::string* error)
{
    return document_->convert_coordinate_frame(from, to, error);
}

const orlrig::TransformParentRelation*
ComponentManager::transform_parent(ComponentId child) const
{
    return document_->transform_parent(child);
}

bool ComponentManager::set_error(std::string* error, std::string message) const {
    if (error != nullptr) {
        *error = std::move(message);
    }
    return false;
}

} // namespace ORL
