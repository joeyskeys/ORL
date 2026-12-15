#include "semantic_command_facade.hpp"

#include <algorithm>
#include <map>
#include <string_view>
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

bool SemanticCommandFacade::rename(
    ComponentId component,
    std::string new_name,
    std::string* error)
{
    return document_.rename(component, std::move(new_name), error);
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

bool SemanticCommandFacade::set_world_xform(
    ComponentId component,
    const glm::mat4& world,
    std::string* error)
{
    const auto* meta = document_.components().find(component);
    if (meta == nullptr) {
        return set_error(error, "Transform target was not found");
    }

    if (meta->kind == orlrig::ComponentKind::Joint) {
        return document_.set_joint_world_xform(component, world, error);
    }

    if (meta->kind == orlrig::ComponentKind::Locator) {
        return document_.set_locator_world_xform(
            component, world, false, false, error);
    }

    if (meta->kind == orlrig::ComponentKind::Controller) {
        return document_.set_controller_world_xform(
            component, world, error);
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

orlgraph::GraphModule& SemanticCommandFacade::graph(
    orlgraph::GraphStage stage)
{
    return document_.stage_graph(stage);
}

void SemanticCommandFacade::touch_graph() {
    document_.touch_graph();
}

void SemanticCommandFacade::reset_graph(
    orlgraph::GraphStage stage,
    std::string module_id)
{
    orlgraph::GraphModule replacement;
    if (module_id.empty()) {
        replacement.module_id = stage == orlgraph::GraphStage::Solver
            ? "orl.project.solver" : "orl.project.deformer";
    } else {
        replacement.module_id = std::move(module_id);
    }
    graph(stage) = std::move(replacement);
    document_.clear_input_mappings();
    touch_graph();
}

bool SemanticCommandFacade::set_graph_metadata(
    orlgraph::GraphStage stage,
    std::string module_id,
    std::string language_version,
    std::string logical_abi_version,
    std::string* error)
{
    auto& target = graph(stage);
    if (module_id.empty() && language_version.empty()
        && logical_abi_version.empty())
    {
        return set_error(error, "Graph metadata is empty");
    }
    if (!module_id.empty()) {
        target.module_id = std::move(module_id);
    }
    if (!language_version.empty()) {
        target.language_version = std::move(language_version);
    }
    if (!logical_abi_version.empty()) {
        target.logical_abi_version = std::move(logical_abi_version);
    }
    touch_graph();
    return true;
}

orlgraph::StableId SemanticCommandFacade::create_graph_node(
    orlgraph::GraphStage stage,
    std::string definition,
    std::string name,
    std::map<std::string, orlgraph::ConstantValue> parameters,
    std::optional<std::int64_t> execution_order,
    std::string* error)
{
    if (definition.empty()) {
        set_error(error, "Graph node definition is empty");
        return {};
    }
    auto& target = graph(stage);
    if (name.empty()) {
        const auto separator = definition.rfind('.');
        name = separator == std::string::npos
            ? definition : definition.substr(separator + 1);
    }
    const std::string base_name = name;
    for (std::size_t suffix = 1;
         target.node(orlgraph::StableId{name}) != nullptr
         || target.input(orlgraph::StableId{name}) != nullptr
         || target.output(orlgraph::StableId{name}) != nullptr
         || target.resource(orlgraph::StableId{name}) != nullptr;
         ++suffix)
    {
        name = base_name + "_" + std::to_string(suffix);
    }

    orlgraph::NodeInstance instance;
    instance.id = orlgraph::StableId{name};
    instance.definition = orlgraph::StableId{std::move(definition)};
    instance.name = name;
    instance.parameter_values = std::move(parameters);
    instance.execution_order = execution_order;
    if (!target.add_node(std::move(instance), error)) {
        return {};
    }
    touch_graph();
    return orlgraph::StableId{std::move(name)};
}

bool SemanticCommandFacade::delete_graph_node(
    orlgraph::GraphStage stage,
    const orlgraph::StableId& node,
    std::string* error)
{
    if (!graph(stage).remove_node(node, error)) {
        return false;
    }
    touch_graph();
    return true;
}

bool SemanticCommandFacade::create_graph_input(
    orlgraph::GraphStage stage,
    orlgraph::InterfacePort input,
    std::string* error)
{
    if (!graph(stage).add_input(std::move(input), error)) {
        return false;
    }
    touch_graph();
    return true;
}

bool SemanticCommandFacade::create_graph_output(
    orlgraph::GraphStage stage,
    orlgraph::InterfacePort output,
    std::string* error)
{
    if (!graph(stage).add_output(std::move(output), error)) {
        return false;
    }
    touch_graph();
    return true;
}

bool SemanticCommandFacade::create_graph_resource(
    orlgraph::GraphStage stage,
    orlgraph::Resource resource,
    std::string* error)
{
    if (!graph(stage).add_resource(std::move(resource), error)) {
        return false;
    }
    touch_graph();
    return true;
}

bool SemanticCommandFacade::delete_graph_input(
    orlgraph::GraphStage stage,
    const orlgraph::StableId& input,
    std::string* error)
{
    if (!graph(stage).remove_input(input, error)) {
        return false;
    }
    if (document_.input_mappings().contains(input)) {
        document_.unmap_input(input);
    }
    touch_graph();
    return true;
}

bool SemanticCommandFacade::delete_graph_output(
    orlgraph::GraphStage stage,
    const orlgraph::StableId& output,
    std::string* error)
{
    if (!graph(stage).remove_output(output, error)) {
        return false;
    }
    touch_graph();
    return true;
}

bool SemanticCommandFacade::delete_graph_resource(
    orlgraph::GraphStage stage,
    const orlgraph::StableId& resource,
    std::string* error)
{
    if (!graph(stage).remove_resource(resource, error)) {
        return false;
    }
    touch_graph();
    return true;
}

bool SemanticCommandFacade::connect_graph(
    orlgraph::GraphStage stage,
    orlgraph::Connection connection,
    std::string* error)
{
    if (!graph(stage).add_connection(std::move(connection), error)) {
        return false;
    }
    touch_graph();
    return true;
}

bool SemanticCommandFacade::disconnect_graph(
    orlgraph::GraphStage stage,
    std::size_t connection_index,
    std::string* error)
{
    if (!graph(stage).remove_connection(connection_index, error)) {
        return false;
    }
    touch_graph();
    return true;
}

bool SemanticCommandFacade::set_graph_node_parameter(
    orlgraph::GraphStage stage,
    const orlgraph::StableId& node,
    std::string parameter,
    orlgraph::ConstantValue value,
    std::string* error)
{
    if (!graph(stage).set_node_parameter(
            node, std::move(parameter), std::move(value), error))
    {
        return false;
    }
    touch_graph();
    return true;
}

bool SemanticCommandFacade::delete_graph_node_parameter(
    orlgraph::GraphStage stage,
    const orlgraph::StableId& node,
    std::string_view parameter,
    std::string* error)
{
    if (!graph(stage).remove_node_parameter(node, parameter, error)) {
        return false;
    }
    touch_graph();
    return true;
}

bool SemanticCommandFacade::set_graph_parameter_mapping(
    orlgraph::GraphStage stage,
    const orlgraph::StableId& node,
    orlgraph::ParameterMapping mapping,
    std::string* error)
{
    if (!graph(stage).set_node_parameter_mapping(
            node, std::move(mapping), error))
    {
        return false;
    }
    touch_graph();
    return true;
}

bool SemanticCommandFacade::delete_graph_parameter_mapping(
    orlgraph::GraphStage stage,
    const orlgraph::StableId& node,
    std::string_view parameter,
    std::string* error)
{
    if (!graph(stage).remove_node_parameter_mapping(
            node, parameter, error))
    {
        return false;
    }
    touch_graph();
    return true;
}

bool SemanticCommandFacade::clear_graph_parameter_mappings(
    orlgraph::GraphStage stage,
    const orlgraph::StableId& node,
    std::string* error)
{
    if (!graph(stage).clear_node_parameter_mappings(node, error)) {
        return false;
    }
    touch_graph();
    return true;
}

bool SemanticCommandFacade::map_graph_input(
    const orlgraph::StableId& graph_input,
    const orlgraph::StableId& scene_input,
    std::string* error)
{
    return document_.map_input(graph_input, scene_input, error);
}

bool SemanticCommandFacade::map_graph_input_by_binding(
    std::string_view graph_binding,
    std::string scene_binding,
    std::string* error)
{
    return document_.map_input_by_binding(
        graph_binding, std::move(scene_binding), error);
}

bool SemanticCommandFacade::unmap_graph_input(
    const orlgraph::StableId& graph_input,
    std::string* error)
{
    return document_.unmap_input(graph_input, error);
}

void SemanticCommandFacade::clear_graph_input_mappings() {
    document_.clear_input_mappings();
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
