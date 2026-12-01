#include "headless_session.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <stdexcept>
#include <utility>

#include "../core/project_serialization.hpp"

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
