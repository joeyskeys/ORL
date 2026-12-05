#include "ops_session.hpp"

#include <algorithm>
#include <cctype>
#include <stdexcept>
#include <utility>

namespace ORL::python
{
namespace
{

[[noreturn]] void fail(const std::string& message) {
    throw std::runtime_error(message);
}

} // namespace

OpsSession::OpsSession() = default;

OpsSession::OpsSession(std::string backend)
    : session_(std::move(backend))
{
}

void OpsSession::new_project() {
    session_.new_project();
}

void OpsSession::save(const std::string& path) const {
    std::string error;
    if (!session_.save(path, &error)) {
        fail(error.empty() ? "Failed to save project" : error);
    }
}

void OpsSession::load(const std::string& path) {
    std::string error;
    if (!session_.load(path, &error)) {
        fail(error.empty() ? "Failed to load project" : error);
    }
}

std::string OpsSession::unique_name(std::string_view prefix) const {
    for (std::size_t index = 1;; ++index) {
        const std::string name =
            std::string{prefix} + std::to_string(index);
        if (!session_.document().components().contains(name)) {
            return name;
        }
    }
}

std::string OpsSession::kind_name(ComponentKind kind) {
    switch (kind) {
    case ComponentKind::Joint:
        return "joint";
    case ComponentKind::Locator:
        return "locator";
    case ComponentKind::Controller:
        return "controller";
    case ComponentKind::Constraint:
        return "constraint";
    case ComponentKind::Curve:
        return "curve";
    case ComponentKind::Weight:
        return "weight";
    case ComponentKind::Deformer:
        return "deformer";
    }
    return "unknown";
}

ComponentRef OpsSession::make_ref(ComponentId id) const {
    const auto* meta = session_.document().components().find(id);
    if (meta == nullptr) {
        fail("Component disappeared after creation");
    }
    return ComponentRef{id.value, meta->name, kind_name(meta->kind)};
}

ComponentId OpsSession::resolve_component(const std::string& name) const {
    const auto* meta = session_.document().components().find(name);
    if (meta == nullptr) {
        fail("Unknown component '" + name + "'");
    }
    return meta->id;
}

ComponentId OpsSession::require_component(
    const std::string& name, ComponentKind kind) const
{
    const auto* meta = session_.document().components().find(name);
    if (meta == nullptr) {
        fail("Unknown component '" + name + "'");
    }
    if (meta->kind != kind) {
        fail("Component '" + name + "' is a " + kind_name(meta->kind)
            + ", expected " + kind_name(kind));
    }
    return meta->id;
}

ComponentRef OpsSession::create_joint(
    const std::optional<std::string>& name,
    const glm::vec3& translation,
    const std::optional<std::string>& parent)
{
    ComponentId parent_id{};
    if (parent.has_value() && !parent->empty()) {
        parent_id = require_component(*parent, ComponentKind::Joint);
    }

    const std::string joint_name = name.has_value() && !name->empty()
        ? *name
        : unique_name("joint");
    if (session_.document().components().contains(joint_name)) {
        fail("Component '" + joint_name + "' already exists");
    }
    std::string error;
    const auto id = session_.create_joint(
        joint_name, translation, parent_id, &error);
    if (!id) {
        fail(error.empty()
            ? "Failed to create joint '" + joint_name + "'" : error);
    }
    session_.select({id});
    return make_ref(id);
}

ComponentRef OpsSession::create_locator(
    const std::optional<std::string>& name,
    const glm::vec3& translation)
{
    const std::string locator_name = name.has_value() && !name->empty()
        ? *name
        : unique_name("loc");
    if (session_.document().components().contains(locator_name)) {
        fail("Component '" + locator_name + "' already exists");
    }
    std::string error;
    const auto id = session_.create_locator(locator_name, translation, &error);
    if (!id) {
        fail(error.empty()
            ? "Failed to create locator '" + locator_name + "'" : error);
    }
    session_.select({id});
    return make_ref(id);
}

ComponentRef OpsSession::create_controller(
    const std::optional<std::string>& name,
    const glm::vec3& translation,
    const std::string& shape)
{
    const std::string controller_name = name.has_value() && !name->empty()
        ? *name
        : unique_name("ctrl");
    if (session_.document().components().contains(controller_name)) {
        fail("Component '" + controller_name + "' already exists");
    }
    std::string error;
    const auto id = session_.create_controller(
        controller_name, translation, shape, &error);
    if (!id) {
        fail(error.empty()
            ? "Failed to create controller '" + controller_name + "'" : error);
    }
    session_.select({id});
    return make_ref(id);
}

ComponentRef OpsSession::create_ik(const std::string& end_joint) {
    const auto end_id = require_component(end_joint, ComponentKind::Joint);
    std::string error;
    const auto constraint = session_.create_ik(end_id, &error);
    if (!constraint) {
        fail(error.empty() ? "Failed to create IK constraint" : error);
    }
    session_.select({constraint});
    return make_ref(constraint);
}

bool OpsSession::attach_controller(
    const std::string& controller, const std::string& target)
{
    const auto controller_id =
        require_component(controller, ComponentKind::Controller);
    const auto* target_meta =
        session_.document().components().find(target);
    if (target_meta == nullptr) {
        fail("Unknown component '" + target + "'");
    }
    if (target_meta->kind != ComponentKind::Joint
        && target_meta->kind != ComponentKind::Locator)
    {
        fail("Attachment target must be a joint or locator");
    }
    std::string error;
    if (!session_.attach_controller(controller_id, target_meta->id, &error)) {
        fail(error.empty() ? "Failed to attach controller" : error);
    }
    return true;
}

bool OpsSession::detach_controller(const std::string& controller) {
    const auto controller_id =
        require_component(controller, ComponentKind::Controller);
    if (!session_.detach_controller(controller_id)) {
        fail("Controller '" + controller + "' has no attachment");
    }
    return true;
}

bool OpsSession::set_joint_parent(
    const std::string& child, const std::optional<std::string>& parent,
    bool maintain_world)
{
    const auto child_id = require_component(child, ComponentKind::Joint);
    ComponentId parent_id{};
    if (parent.has_value() && !parent->empty()) {
        parent_id = require_component(*parent, ComponentKind::Joint);
    }
    std::string error;
    if (!session_.set_joint_parent(
            child_id, parent_id, maintain_world, &error)) {
        fail(error.empty() ? "Failed to set joint parent" : error);
    }
    return true;
}

bool OpsSession::select(
    const std::vector<std::string>& names, bool add)
{
    std::vector<ComponentId> ids;
    ids.reserve(names.size());
    for (const auto& name : names) {
        const auto* meta = session_.document().components().find(name);
        if (meta == nullptr) {
            fail("Unknown component '" + name + "'");
        }
        ids.push_back(meta->id);
    }
    std::string error;
    if (!session_.select(ids, add, &error)) {
        fail(error.empty() ? "Failed to select components" : error);
    }
    return true;
}

void OpsSession::clear_selection() {
    session_.clear_selection();
}

std::vector<ComponentRef> OpsSession::selection() const {
    std::vector<ComponentRef> result;
    result.reserve(session_.selection().size());
    for (const auto id : session_.selection()) {
        if (session_.document().components().find(id) != nullptr) {
            result.push_back(make_ref(id));
        }
    }
    return result;
}

bool OpsSession::mirror(const std::string& axis) {
    viewer_core::MirrorAxis mirror_axis = viewer_core::MirrorAxis::X;
    std::string error;
    if (!viewer_headless::parse_mirror_axis(
            axis, mirror_axis, &error))
    {
        fail(error);
    }

    for (const auto id : session_.selection()) {
        const auto* meta = session_.document().components().find(id);
        if (meta == nullptr || meta->kind != ComponentKind::Joint) {
            fail("Mirror currently supports joint selections only");
        }
    }

    if (!session_.mirror(mirror_axis, &error)) {
        fail(error);
    }

    return true;
}

bool OpsSession::delete_names(const std::vector<std::string>& names) {
    std::vector<ComponentId> ids;
    ids.reserve(names.size());
    for (const auto& name : names) {
        const auto* meta = session_.document().components().find(name);
        if (meta == nullptr) {
            fail("Unknown component '" + name + "'");
        }
        ids.push_back(meta->id);
    }
    std::string error;
    if (!session_.delete_ids(ids, &error)) {
        fail(error.empty() ? "Failed to delete components" : error);
    }
    return true;
}

bool OpsSession::delete_selection() {
    if (session_.selection().empty()) {
        return false;
    }
    std::string error;
    const bool result = session_.delete_selection(&error);
    if (!result) {
        fail(error.empty() ? "Failed to delete selection" : error);
    }
    return result;
}

void OpsSession::clear() {
    session_.clear();
}

std::vector<ComponentRef> OpsSession::list(const std::string& kind) const {
    std::string filter = kind;
    for (char& c : filter) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }

    std::vector<ComponentRef> result;
    session_.document().components().for_each(
        [&](const orlrig::Component& meta) {
        const auto name = kind_name(meta.kind);
        if (!filter.empty() && name != filter) {
            return;
        }
        result.push_back(ComponentRef{meta.id.value, meta.name, name});
        });
    std::sort(result.begin(), result.end(),
        [](const ComponentRef& left, const ComponentRef& right) {
            return left.name < right.name;
        });
    return result;
}

std::optional<ComponentRef> OpsSession::find(
    const std::string& name) const
{
    const auto* meta = session_.document().components().find(name);
    if (meta == nullptr) {
        return std::nullopt;
    }
    return ComponentRef{meta->id.value, meta->name, kind_name(meta->kind)};
}

std::array<double, 3> OpsSession::joint_world_translation(
    const std::string& name) const
{
    const auto id = require_component(name, ComponentKind::Joint);
    const auto index = session_.document().components().joint_index(id);
    const auto packed = session_.document().components().packed_joints();
    if (index < 0 || static_cast<std::size_t>(index) >= packed.size()) {
        fail("Joint '" + name + "' is unavailable");
    }
    const glm::vec3 world = glm::vec3{
        orlrig::joint_world_matrix(packed, index)[3]};
    return {world.x, world.y, world.z};
}

std::array<double, 3> OpsSession::locator_translation(
    const std::string& name) const
{
    const auto id = require_component(name, ComponentKind::Locator);
    const auto* locator = session_.document().components().locator(id);
    if (locator == nullptr) {
        fail("Locator '" + name + "' is unavailable");
    }
    const glm::vec3 world = orlrig::locator_origin(*locator);
    return {world.x, world.y, world.z};
}

viewer_core::SceneQuerySnapshot OpsSession::scene_snapshot(
    bool include_data) const
{
    return session_.scene_snapshot(
        viewer_core::SceneQueryOptions{include_data});
}

std::vector<viewer_core::QueryComponent> OpsSession::query_components(
    const std::string& kind,
    bool include_data) const
{
    return session_.list_components(
        kind, viewer_core::SceneQueryOptions{include_data});
}

std::optional<viewer_core::QueryComponent> OpsSession::query_component(
    const std::string& selector,
    bool include_data) const
{
    return session_.get_component(
        selector, viewer_core::SceneQueryOptions{include_data});
}

std::vector<viewer_core::QueryRef> OpsSession::query_selection() const {
    return session_.get_selection();
}

std::vector<viewer_core::QueryRole> OpsSession::query_roles() const {
    return session_.get_roles();
}

std::vector<viewer_core::QuerySceneMesh> OpsSession::query_scene_meshes(
    bool include_data) const
{
    return session_.get_scene_meshes(
        viewer_core::SceneQueryOptions{include_data});
}

std::vector<viewer_core::QuerySceneObject>
OpsSession::query_scene_objects() const
{
    return session_.get_scene_objects();
}

std::vector<viewer_core::QueryGraph> OpsSession::query_graph(
    const std::string& stage) const
{
    return session_.get_graph(stage);
}

std::vector<viewer_core::QueryInputMapping>
OpsSession::query_input_mappings() const
{
    return session_.get_input_mappings();
}

} // namespace ORL::python
