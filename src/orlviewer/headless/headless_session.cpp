#include "headless_session.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <stdexcept>
#include <string_view>
#include <utility>

#include "../core/project_serialization.hpp"
#include "orlrig/graph_resources.hpp"

namespace ORL::viewer_headless
{

Session::Session(std::string backend)
    : backend_(std::move(backend))
    , commands_(document_)
{
    for (char& value : backend_) {
        value = static_cast<char>(
            std::tolower(static_cast<unsigned char>(value)));
    }
    if (backend_.empty()) {
        backend_ = "cpu";
    }
    if (backend_ != "cpu") {
        throw std::invalid_argument(
            "Headless sessions currently support only the 'cpu' backend");
    }
    std::string registry_error;
    if (!orlrig::register_rig_node_definitions(
            graph_registry_, &registry_error))
    {
        throw std::runtime_error(
            registry_error.empty()
                ? "Unable to initialize rig graph definitions"
                : registry_error);
    }
}

std::uint64_t Session::revision() const {
    // Keep this fingerprint independent of renderer/runtime state. The
    // underlying revisions are monotonic for their respective stores, while
    // the mixing makes the value useful as a single optimistic-concurrency
    // token for live clients.
    std::uint64_t value = 1469598103934665603ull;
    const auto mix = [&value](std::uint64_t part) {
        value ^= part + 0x9e3779b97f4a7c15ull + (value << 6)
            + (value >> 2);
    };
    mix(document_.revision());
    mix(document_.components().topology_revision());
    mix(document_.components().relation_revision());
    mix(document_.selection_revision());
    mix(document_.graph_revision());
    mix(document_.scene().revision());
    mix(static_cast<std::uint64_t>(document_.coordinate_frame().flag));
    return value;
}

viewer_core::SceneQuerySnapshot Session::scene_snapshot(
    viewer_core::SceneQueryOptions options) const
{
    return viewer_core::build_scene_snapshot(
        document_, backend_, epoch_, revision(), options);
}

std::vector<viewer_core::QueryComponent> Session::list_components(
    std::string_view kind,
    viewer_core::SceneQueryOptions options) const
{
    auto snapshot = scene_snapshot(options);
    std::string filter{kind};
    for (char& character : filter) {
        character = static_cast<char>(
            std::tolower(static_cast<unsigned char>(character)));
    }
    if (filter.empty()) {
        return std::move(snapshot.components);
    }
    std::vector<viewer_core::QueryComponent> result;
    for (auto& component : snapshot.components) {
        if (component.kind == filter) {
            result.push_back(std::move(component));
        }
    }
    return result;
}

std::optional<viewer_core::QueryComponent> Session::get_component(
    std::string_view selector,
    viewer_core::SceneQueryOptions options) const
{
    return viewer_core::find_component_query(
        scene_snapshot(options), selector);
}

std::vector<viewer_core::QueryRef> Session::get_selection() const {
    return scene_snapshot().selection;
}

std::vector<viewer_core::QueryRole> Session::get_roles() const {
    return scene_snapshot().roles;
}

std::vector<viewer_core::QuerySceneMesh> Session::get_scene_meshes(
    viewer_core::SceneQueryOptions options) const
{
    return scene_snapshot(options).scene_meshes;
}

std::vector<viewer_core::QuerySceneObject> Session::get_scene_objects() const {
    return scene_snapshot().scene_objects;
}

std::vector<viewer_core::QueryGraph> Session::get_graph(
    std::string_view stage) const
{
    auto graphs = scene_snapshot().graphs;
    if (stage.empty()) {
        return graphs;
    }
    std::string filter{stage};
    for (char& character : filter) {
        character = static_cast<char>(
            std::tolower(static_cast<unsigned char>(character)));
    }
    std::erase_if(graphs,
        [&filter](const viewer_core::QueryGraph& graph) {
            return graph.stage != filter;
        });
    return graphs;
}

std::vector<viewer_core::QueryGraphDefinition>
Session::get_graph_definitions(
    std::string_view stage, bool include_hidden) const
{
    return viewer_core::query_graph_definitions(
        graph_registry_, stage, include_hidden);
}

std::vector<viewer_core::QueryInputMapping>
Session::get_input_mappings() const
{
    return scene_snapshot().input_mappings;
}

void Session::new_project() {
    commands_.new_project();
    ++epoch_;
}

bool Session::set_coordinate_frame(
    const Frame& frame,
    std::string* error)
{
    return document_.set_coordinate_frame(frame, error);
}

bool Session::save(
    const std::filesystem::path& path,
    std::string* error) const
{
    return commands_.save(path, error);
}

bool Session::load(
    const std::filesystem::path& path,
    std::string* error)
{
    if (commands_.load(path, error)) {
        ++epoch_;
        return true;
    }
    return false;
}

Session::ComponentId Session::create_joint(
    std::string name,
    const glm::vec3& world,
    std::optional<ComponentId> parent,
    std::string* error)
{
    return commands_.create_joint(
        std::move(name), world, parent, error);
}

Session::ComponentId Session::create_locator(
    std::string name,
    const glm::vec3& world,
    std::string* error)
{
    return commands_.create_locator(std::move(name), world, error);
}

Session::ComponentId Session::create_controller(
    std::string name,
    const glm::vec3& world,
    std::string shape,
    std::string* error)
{
    return commands_.create_controller(
        std::move(name), world, std::move(shape), error);
}

Session::ComponentId Session::create_ik(
    ComponentId end_joint,
    std::string* error)
{
    return commands_.create_ik(end_joint, error);
}

bool Session::rename(
    ComponentId component,
    std::string new_name,
    std::string* error)
{
    return commands_.rename(component, std::move(new_name), error);
}

bool Session::attach_controller(
    ComponentId controller,
    ComponentId target,
    std::string* error)
{
    return commands_.attach_controller(controller, target, error);
}

bool Session::detach_controller(ComponentId controller) {
    return commands_.detach_controller(controller);
}

bool Session::set_joint_parent(
    ComponentId child,
    std::optional<ComponentId> parent,
    bool maintain_world,
    std::string* error)
{
    return commands_.set_joint_parent(child, parent, maintain_world, error);
}

bool Session::set_joint_world_translation(
    ComponentId joint,
    const glm::vec3& world,
    std::string* error)
{
    return commands_.set_world_translation(joint, world, error);
}

bool Session::select(
    const std::vector<ComponentId>& ids,
    bool add,
    std::string* error)
{
    return commands_.select(ids, add, error);
}

void Session::clear_selection() {
    commands_.clear_selection();
}

bool Session::mirror(
    viewer_core::MirrorAxis axis,
    std::string* error)
{
    return commands_.mirror(axis, error);
}

bool Session::delete_ids(
    const std::vector<ComponentId>& ids,
    std::string* error)
{
    return commands_.delete_ids(ids, error);
}

bool Session::delete_selection(std::string* error) {
    if (document_.selection().empty()) {
        return false;
    }
    const auto ids = document_.selection();
    commands_.clear_selection();
    return delete_ids(ids, error);
}

void Session::clear() {
    new_project();
}

bool Session::set_error(
    std::string* error,
    std::string message) const
{
    if (error != nullptr) {
        *error = std::move(message);
    }
    return false;
}

bool parse_mirror_axis(
    std::string_view text,
    viewer_core::MirrorAxis& axis,
    std::string* error)
{
    std::string value{text};
    for (char& character : value) {
        character = static_cast<char>(
            std::tolower(static_cast<unsigned char>(character)));
    }
    if (value == "x") {
        axis = viewer_core::MirrorAxis::X;
        return true;
    }
    if (value == "y") {
        axis = viewer_core::MirrorAxis::Y;
        return true;
    }
    if (value == "z") {
        axis = viewer_core::MirrorAxis::Z;
        return true;
    }
    if (error != nullptr) {
        *error = "Mirror axis must be 'x', 'y', or 'z'";
    }
    return false;
}

} // namespace ORL::viewer_headless
