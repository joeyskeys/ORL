#include "headless_session.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <stdexcept>
#include <string_view>
#include <utility>

#include "../headless_eval/headless_rig_runtime.hpp"

#include "../core/project_serialization.hpp"
#include "orlrig/graph_resources.hpp"
#include "orlrig/joint.hpp"
#include "orlrig/transform_hierarchy.hpp"

namespace ORL::viewer_headless
{
namespace
{

glm::mat4 parent_world_matrix(
    const viewer_core::AuthoringDocument& document,
    const viewer_core::SceneObjectParentRelation& relation)
{
    switch (relation.parent_kind) {
    case viewer_core::SceneObjectParentKind::World:
        return glm::mat4{1.0f};
    case viewer_core::SceneObjectParentKind::Joint: {
        const auto ids = document.components().packed_joint_ids();
        const auto joints = document.components().packed_joints();
        const auto index = document.components().joint_index(
            orlrig::ComponentId{relation.parent_id});
        if (index < 0
            || static_cast<std::size_t>(index) >= joints.size()
            || static_cast<std::size_t>(index) >= ids.size())
        {
            return glm::mat4{1.0f};
        }
        return orlrig::joint_world_matrix(joints, index);
    }
    case viewer_core::SceneObjectParentKind::Locator: {
        const auto* locator = document.components().locator(
            orlrig::ComponentId{relation.parent_id});
        return locator == nullptr ? glm::mat4{1.0f} : locator->xform;
    }
    case viewer_core::SceneObjectParentKind::SceneObject: {
        const auto* object =
            document.scene().find_object(relation.parent_id);
        return object == nullptr
            ? glm::mat4{1.0f} : object->evaluated_model;
    }
    }
    return glm::mat4{1.0f};
}

} // namespace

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
    if (backend_ == "gpu") {
        backend_ = "cuda";
    }
    if (backend_ != "cpu" && backend_ != "cuda") {
        throw std::invalid_argument(
            "Headless sessions support the 'cpu' and 'cuda' backends");
    }
    if (backend_ == "cuda") {
        std::string cuda_error;
        if (!cuda_device_available(&cuda_error)) {
            throw std::invalid_argument(
                cuda_error.empty()
                    ? "Headless CUDA backend is unavailable"
                    : "Headless CUDA backend is unavailable: " + cuda_error);
        }
        mesh_store_ = HeadlessMeshStore(HeadlessMeshDevice::Cuda);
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

Session::~Session() = default;

HeadlessRigRuntime& Session::runtime() {
    if (runtime_ == nullptr) {
        runtime_ = std::make_unique<HeadlessRigRuntime>(
            document_, mesh_store_,
            backend_ == "cuda" ? exec::Backend::Cuda : exec::Backend::Cpu);
    }
    return *runtime_;
}

void Session::set_preserve_ram_mesh(bool preserve) {
    mesh_store_.set_preserve_ram_mesh(preserve);
}

bool Session::sync_mesh_store(std::string* error) {
    for (const auto& mesh : document_.scene().meshes()) {
        if (auto pending =
                document_.take_pending_mesh_geometry(mesh.name);
            pending.has_value())
        {
            if (!mesh_store_.set_mesh(mesh.name, std::move(*pending), error)) {
                return false;
            }
            continue;
        }
    }
    for (const auto& mesh_id : mesh_store_.mesh_ids()) {
        if (document_.scene().find_mesh(mesh_id) == nullptr) {
            mesh_store_.remove_mesh(mesh_id);
        }
    }
    document_.clear_pending_mesh_geometry();
    return true;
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
    mix(document_.scene().pose_revision());
    mix(document_.scene().relation_revision());
    mix(static_cast<std::uint64_t>(document_.coordinate_frame().flag));
    return value;
}

viewer_core::SceneQuerySnapshot Session::scene_snapshot(
    viewer_core::SceneQueryOptions options)
{
    return viewer_core::build_scene_snapshot(
        document_, backend_, epoch_, revision(), options,
        geometry_provider());
}

std::vector<viewer_core::QueryComponent> Session::list_components(
    std::string_view kind,
    viewer_core::SceneQueryOptions options)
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
    viewer_core::SceneQueryOptions options)
{
    return viewer_core::find_component_query(
        scene_snapshot(options), selector);
}

std::vector<viewer_core::QueryRef> Session::get_selection() {
    return scene_snapshot().selection;
}

std::vector<viewer_core::QueryRole> Session::get_roles() {
    return scene_snapshot().roles;
}

std::vector<viewer_core::QuerySceneMesh> Session::get_scene_meshes(
    viewer_core::SceneQueryOptions options)
{
    return scene_snapshot(options).scene_meshes;
}

std::vector<viewer_core::QuerySceneObject> Session::get_scene_objects() {
    return scene_snapshot().scene_objects;
}

std::optional<viewer_core::QuerySceneObject> Session::get_scene_object(
    viewer_core::SceneObjectId id)
{
    const auto objects = get_scene_objects();
    const auto found = std::find_if(
        objects.begin(), objects.end(),
        [id](const viewer_core::QuerySceneObject& object) {
            return object.id == id;
        });
    if (found == objects.end()) {
        return std::nullopt;
    }
    return *found;
}

bool Session::set_scene_object_local_transform(
    viewer_core::SceneObjectId id,
    const glm::mat4& model,
    std::string* error)
{
    if (!document_.scene().set_object_local_model(id, model)) {
        return set_error(error, "Scene object local transform is invalid");
    }
    const auto* relation = document_.scene().object_parent(id);
    if (relation != nullptr && relation->enabled
        && relation->parent_kind != viewer_core::SceneObjectParentKind::World)
    {
        const auto parent_world = parent_world_matrix(
            document_, *relation);
        const auto inherited = orlrig::inherited_parent_matrix(
            parent_world, relation->inherit_translation,
            relation->inherit_rotation, relation->inherit_scale);
        if (!document_.scene().set_object_evaluated_model(
                id, inherited * relation->local_offset * model))
        {
            return set_error(
                error, "Scene object evaluated transform is invalid");
        }
    }
    return true;
}

bool Session::set_scene_object_world_transform(
    viewer_core::SceneObjectId id,
    const glm::mat4& model,
    std::string* error)
{
    auto* object = document_.scene().find_object(id);
    if (object == nullptr) {
        return set_error(error, "Scene object was not found");
    }
    const auto* relation = document_.scene().object_parent(id);
    if (relation == nullptr || !relation->enabled
        || relation->parent_kind == viewer_core::SceneObjectParentKind::World)
    {
        return set_scene_object_local_transform(id, model, error);
    }
    const auto parent_world = parent_world_matrix(document_, *relation);
    const auto inherited = orlrig::inherited_parent_matrix(
        parent_world, relation->inherit_translation,
        relation->inherit_rotation, relation->inherit_scale);
    const auto local = glm::inverse(relation->local_offset)
        * glm::inverse(inherited) * model;
    if (!document_.scene().set_object_local_model(id, local)) {
        return set_error(error, "Scene object world transform is invalid");
    }
    return document_.scene().set_object_evaluated_model(id, model)
        ? true
        : set_error(error, "Scene object evaluated transform is invalid");
}

bool Session::set_scene_object_solver_participates(
    viewer_core::SceneObjectId id,
    bool participates,
    std::string* error)
{
    if (!document_.scene().set_object_solver_participates(
            id, participates))
    {
        return set_error(error,
            "Scene object was not found or solver participation was invalid");
    }
    return true;
}

bool Session::set_scene_object_parent(
    viewer_core::SceneObjectId child,
    viewer_core::SceneObjectParentRelation relation,
    bool maintain_world,
    std::string* error)
{
    const auto parent_id =
        orlrig::ComponentId{relation.parent_id};
    switch (relation.parent_kind) {
    case viewer_core::SceneObjectParentKind::World:
        break;
    case viewer_core::SceneObjectParentKind::Joint: {
        const auto* parent = document_.components().find(parent_id);
        if (parent == nullptr
            || parent->kind != orlrig::ComponentKind::Joint)
        {
            return set_error(
                error, "Scene object joint parent was not found");
        }
        break;
    }
    case viewer_core::SceneObjectParentKind::Locator: {
        const auto* parent = document_.components().find(parent_id);
        if (parent == nullptr
            || parent->kind != orlrig::ComponentKind::Locator)
        {
            return set_error(
                error, "Scene object locator parent was not found");
        }
        break;
    }
    case viewer_core::SceneObjectParentKind::SceneObject:
        if (document_.scene().find_object(
                static_cast<viewer_core::SceneObjectId>(
                    relation.parent_id)) == nullptr)
        {
            return set_error(
                error, "Scene object parent was not found");
        }
        break;
    default:
        return set_error(error, "Scene object parent kind is invalid");
    }
    const auto parent_world = parent_world_matrix(document_, relation);
    return document_.scene().set_object_parent(
        child, std::move(relation), parent_world, maintain_world, error);
}

bool Session::clear_scene_object_parent(
    viewer_core::SceneObjectId child,
    bool maintain_world,
    std::string* error)
{
    if (!document_.scene().clear_object_parent(child, maintain_world)) {
        return set_error(error, "Scene object parent was not found");
    }
    return true;
}

std::vector<viewer_core::QueryGraph> Session::get_graph(
    std::string_view stage) const
{
    auto graphs = viewer_core::build_scene_snapshot(
        document_, backend_, epoch_, revision()).graphs;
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
    return viewer_core::build_scene_snapshot(
        document_, backend_, epoch_, revision()).input_mappings;
}

void Session::new_project() {
    commands_.new_project();
    mesh_store_.clear();
    runtime_.reset();
    ++epoch_;
}

bool Session::set_coordinate_frame(
    const Frame& frame,
    std::string* error)
{
    const Frame previous = document_.coordinate_frame();
    if (!document_.set_coordinate_frame(frame, error)) {
        return false;
    }
    if (!previous.same_basis(document_.coordinate_frame())
        && !mesh_store_.convert_coordinate_frame(
            previous, document_.coordinate_frame(), error))
    {
        return false;
    }
    runtime_.reset();
    return true;
}

bool Session::add_mesh(
    std::string name,
    orlrig::MeshData mesh,
    std::string* error)
{
    viewer_core::MeshReference reference;
    reference.name = name;
    reference.model = mesh.model;
    reference.vertex_count = mesh.positions.size();
    reference.index_count = mesh.indices.size();
    if (!document_.scene().add_mesh(std::move(reference))) {
        return set_error(error, "Unable to add headless mesh '" + name + "'");
    }
    if (!mesh_store_.set_mesh(std::move(name), std::move(mesh), error)) {
        return false;
    }
    runtime_.reset();
    return true;
}

bool Session::remove_mesh(std::string_view name, std::string* error) {
    if (!document_.scene().remove_mesh(name)) {
        return set_error(error, "Headless mesh was not found");
    }
    mesh_store_.remove_mesh(name);
    runtime_.reset();
    return true;
}

bool Session::evaluate(std::string* error) {
    if (!sync_mesh_store(error)) {
        return false;
    }
    return runtime().evaluate(error);
}

std::optional<std::vector<glm::vec3>> Session::get_mesh_positions(
    std::string_view mesh_id,
    bool evaluated,
    std::string* error)
{
    if (!sync_mesh_store(error)) {
        return std::nullopt;
    }
    if (evaluated) {
        if (runtime_ == nullptr
            || !runtime_->materialize_evaluated_positions(mesh_id, error))
        {
            if (runtime_ == nullptr) {
                set_error(error, "Headless mesh has not been evaluated");
            }
            return std::nullopt;
        }
        const auto posed = mesh_store_.evaluated_geometry(mesh_id, error);
        if (!posed.has_value()) {
            return std::nullopt;
        }
        return posed->positions;
    }
    const auto rest = mesh_store_.rest_geometry(mesh_id, false, error);
    if (!rest.has_value()) {
        if (document_.scene().find_mesh(mesh_id) != nullptr) {
            set_error(error,
                "Headless mesh geometry is unavailable for '"
                    + std::string{mesh_id} + "'");
        }
        return std::nullopt;
    }
    return rest->positions;
}

std::uint64_t Session::mesh_readback_count() const {
    return mesh_store_.readback_count();
}

std::uint64_t Session::deformer_readback_count() const {
    return runtime_ == nullptr ? 0 : runtime_->deformer_readback_count();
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
        mesh_store_.clear();
        runtime_.reset();
        if (!sync_mesh_store(error)) {
            return false;
        }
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
