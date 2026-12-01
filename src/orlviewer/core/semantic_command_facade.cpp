#include "semantic_command_facade.hpp"

#include <algorithm>
#include <utility>

#include <glm/gtc/matrix_transform.hpp>

#include "project_serialization.hpp"

namespace ORL::viewer_core
{

SemanticCommandFacade::SemanticCommandFacade(AuthoringDocument& document)
    : document_(document)
    , last_commit_revision_(document.revision())
{
}

SemanticCommandFacade::Transaction::~Transaction() {
    commit();
}

SemanticCommandFacade::Transaction::Transaction(Transaction&& other) noexcept
    : owner_(std::exchange(other.owner_, nullptr))
{
}

SemanticCommandFacade::Transaction&
SemanticCommandFacade::Transaction::operator=(Transaction&& other) noexcept {
    if (this != &other) {
        commit();
        owner_ = std::exchange(other.owner_, nullptr);
    }
    return *this;
}

void SemanticCommandFacade::Transaction::commit() noexcept {
    if (owner_ == nullptr) {
        return;
    }
    owner_->finish_transaction();
    owner_ = nullptr;
}

SemanticCommandFacade::Transaction
SemanticCommandFacade::begin_transaction() {
    ++transaction_depth_;
    return Transaction{this};
}

void SemanticCommandFacade::finish_transaction() noexcept {
    if (transaction_depth_ == 0) {
        return;
    }
    --transaction_depth_;
    if (transaction_depth_ == 0) {
        last_commit_revision_ = document_.revision();
    }
}

void SemanticCommandFacade::new_project() {
    if (new_project_callback_) {
        new_project_callback_();
        return;
    }
    document_.clear();
}

bool SemanticCommandFacade::save(
    const std::filesystem::path& path,
    std::string* error) const
{
    const auto result = save_project_json(path, document_);
    if (result.ok) {
        return true;
    }
    return set_error(
        error,
        result.errors.empty() ? "Unable to save project" : result.errors.front());
}

bool SemanticCommandFacade::load(
    const std::filesystem::path& path,
    std::string* error)
{
    const auto result = load_project_json(path, document_);
    if (result.ok) {
        return true;
    }
    return set_error(
        error,
        result.errors.empty() ? "Unable to load project" : result.errors.front());
}

SemanticCommandFacade::ComponentId SemanticCommandFacade::create_joint(
    std::string name,
    const glm::vec3& world,
    std::optional<ComponentId> parent,
    std::string* error)
{
    return document_.create_joint(
        std::move(name), world, parent.value_or(ComponentId{}), error);
}

SemanticCommandFacade::ComponentId SemanticCommandFacade::create_locator(
    std::string name,
    const glm::vec3& world,
    std::string* error)
{
    return document_.create_locator(std::move(name), world, error);
}

SemanticCommandFacade::ComponentId SemanticCommandFacade::create_controller(
    std::string name,
    const glm::vec3& world,
    std::string shape,
    std::string* error)
{
    return document_.create_controller(
        std::move(name), world, std::move(shape), error);
}

SemanticCommandFacade::ComponentId SemanticCommandFacade::create_ik(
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

bool SemanticCommandFacade::attach_controller(
    ComponentId controller,
    ComponentId target,
    std::string* error)
{
    return document_.attach_controller(controller, target, error);
}

bool SemanticCommandFacade::detach_controller(ComponentId controller) {
    return document_.detach_controller(controller);
}

bool SemanticCommandFacade::set_joint_parent(
    ComponentId child,
    std::optional<ComponentId> parent,
    bool maintain_world,
    std::string* error)
{
    return document_.set_joint_parent(
        child, parent.value_or(ComponentId{}), maintain_world, error);
}

bool SemanticCommandFacade::set_world_translation(
    ComponentId component,
    const glm::vec3& world,
    std::string* error)
{
    const auto* meta = document_.components().find(component);
    if (meta == nullptr) {
        return set_error(error, "Transform target was not found");
    }

    if (meta->kind == orlrig::ComponentKind::Joint) {
        return document_.set_joint_world_translation(component, world, error);
    }

    if (meta->kind == orlrig::ComponentKind::Locator) {
        const auto* locator = document_.components().locator(component);
        if (locator == nullptr) {
            return set_error(error, "Locator transform is unavailable");
        }
        auto transform = locator->xform;
        transform[3] = glm::vec4{world, 1.0f};
        return document_.set_locator_world_xform(
            component, transform, false, false, error);
    }

    if (meta->kind == orlrig::ComponentKind::Controller) {
        auto transform = document_.controller_world_xform(component);
        transform[3] = glm::vec4{world, 1.0f};
        return document_.set_controller_world_xform(
            component, transform, error);
    }

    return set_error(
        error,
        "Transform target must be a joint, locator, or controller");
}

bool SemanticCommandFacade::select(
    const std::vector<ComponentId>& ids,
    bool add,
    std::string* error)
{
    return document_.select_components(ids, add, error);
}

void SemanticCommandFacade::clear_selection() {
    document_.clear_selection();
}

bool SemanticCommandFacade::mirror(
    MirrorAxis axis,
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

bool SemanticCommandFacade::delete_ids(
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

    std::vector<ComponentId> surviving;
    for (const auto id : document_.selection()) {
        if (document_.components().find(id) != nullptr) {
            surviving.push_back(id);
        }
    }
    document_.clear_selection();
    return document_.select_components(surviving, false, error)
        && removed_any;
}

bool SemanticCommandFacade::delete_selection(std::string* error) {
    if (document_.selection().empty()) {
        return false;
    }
    return delete_ids(document_.selection(), error);
}

bool SemanticCommandFacade::set_error(
    std::string* error,
    std::string message) const
{
    if (error != nullptr) {
        *error = std::move(message);
    }
    return false;
}

} // namespace ORL::viewer_core
