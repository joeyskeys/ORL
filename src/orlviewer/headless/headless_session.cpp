#include "headless_session.hpp"

#include <algorithm>
#include <cctype>
#include <stdexcept>
#include <utility>

#include "../core/project_serialization.hpp"

namespace ORL::viewer_headless
{

Session::Session(std::string backend)
    : backend_(std::move(backend))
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

void Session::new_project() {
    document_.clear();
}

bool Session::save(
    const std::filesystem::path& path,
    std::string* error) const
{
    const auto result =
        viewer_core::save_project_json(path, document_);
    if (result.ok) {
        return true;
    }
    return set_error(
        error,
        result.errors.empty()
            ? "Unable to save project"
            : result.errors.front());
}

bool Session::load(
    const std::filesystem::path& path,
    std::string* error)
{
    const auto result =
        viewer_core::load_project_json(path, document_);
    if (result.ok) {
        return true;
    }
    return set_error(
        error,
        result.errors.empty()
            ? "Unable to load project"
            : result.errors.front());
}

Session::ComponentId Session::create_joint(
    std::string name,
    const glm::vec3& world,
    std::optional<ComponentId> parent,
    std::string* error)
{
    return document_.create_joint(
        std::move(name), world, parent.value_or(ComponentId{}), error);
}

Session::ComponentId Session::create_locator(
    std::string name,
    const glm::vec3& world,
    std::string* error)
{
    return document_.create_locator(std::move(name), world, error);
}

Session::ComponentId Session::create_controller(
    std::string name,
    const glm::vec3& world,
    std::string shape,
    std::string* error)
{
    return document_.create_controller(
        std::move(name), world, std::move(shape), error);
}

Session::ComponentId Session::create_ik(
    ComponentId end_joint,
    std::string* error)
{
    ComponentId constraint;
    if (!document_.create_two_bone_ik(
            end_joint, &constraint, nullptr, nullptr, error))
    {
        return {};
    }
    return constraint;
}

bool Session::attach_controller(
    ComponentId controller,
    ComponentId target,
    std::string* error)
{
    return document_.attach_controller(controller, target, error);
}

bool Session::detach_controller(ComponentId controller) {
    return document_.detach_controller(controller);
}

bool Session::set_joint_parent(
    ComponentId child,
    std::optional<ComponentId> parent,
    bool maintain_world,
    std::string* error)
{
    return document_.set_joint_parent(
        child, parent.value_or(ComponentId{}), maintain_world, error);
}

bool Session::select(
    const std::vector<ComponentId>& ids,
    bool add,
    std::string* error)
{
    return document_.select_components(ids, add, error);
}

void Session::clear_selection() {
    document_.clear_selection();
}

bool Session::mirror(
    viewer_core::MirrorAxis axis,
    std::string* error)
{
    std::vector<ComponentId> created;
    if (!document_.mirror_joints(
            document_.selection(), axis, &created, error))
    {
        return false;
    }
    document_.clear_selection();
    return document_.select_components(created, false, error);
}

bool Session::delete_ids(
    const std::vector<ComponentId>& ids,
    std::string* error)
{
    bool removed_any = false;
    for (const auto id : ids) {
        const auto* component = document_.components().find(id);
        if (component == nullptr) {
            return set_error(error, "Cannot delete an unknown component");
        }
        const bool removed =
            component->kind == orlrig::ComponentKind::Joint
            ? document_.destroy_joint_recursive(id)
            : document_.destroy(id);
        if (!removed) {
            return set_error(error, "Failed to delete component");
        }
        removed_any = true;
    }
    const auto current_selection = document_.selection();
    std::vector<ComponentId> surviving;
    surviving.reserve(current_selection.size());
    for (const auto id : current_selection) {
        if (document_.components().find(id) != nullptr) {
            surviving.push_back(id);
        }
    }
    document_.clear_selection();
    document_.select_components(surviving);
    return removed_any;
}

bool Session::delete_selection(std::string* error) {
    if (document_.selection().empty()) {
        return false;
    }
    const auto ids = document_.selection();
    document_.clear_selection();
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
