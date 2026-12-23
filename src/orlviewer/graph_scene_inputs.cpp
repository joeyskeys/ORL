#include "graph_scene_inputs.hpp"

#include <algorithm>
#include <cstring>
#include <limits>
#include <regex>
#include <utility>

#include <glm/gtc/matrix_inverse.hpp>
#include <glm/vec4.hpp>

#include "asset_mgr/drawable_mgr.h"
#include "concepts/mesh.h"
#include "orlrig/abi.hpp"
#include "orlrig/controller.hpp"
#include "orlrig/graph_resources.hpp"
#include "orlrig/locator.hpp"
#include "orlrig/joint.hpp"
#include "orlrig/transform_hierarchy.hpp"
#include "orl_runtime_signature.h"

namespace ORL
{

std::string scene_joint_handle_binding(std::string_view name) {
    return "scene.rig.joint." + std::string{name} + ".handle";
}

std::string scene_locator_handle_binding(std::string_view name) {
    return "scene.rig.locator." + std::string{name} + ".handle";
}

std::string scene_mesh_handle_binding(std::string_view name) {
    return orlrig::scene_mesh_handle_binding(name);
}

namespace
{

int vertex_float_offset(const vkkk::Mesh& mesh) {
    int offset = 0;
    for (const auto component : mesh.comps) {
        if (component == vkkk::VERTEX) {
            return offset;
        }
        offset += static_cast<int>(vkkk::comp_sizes[component]);
    }
    return -1;
}

std::size_t align_up(std::size_t value, std::size_t alignment) {
    const auto remainder = value % alignment;
    if (remainder == 0) {
        return value;
    }
    const auto padding = alignment - remainder;
    return value > std::numeric_limits<std::size_t>::max() - padding
        ? std::numeric_limits<std::size_t>::max()
        : value + padding;
}

std::uint64_t combine_revisions(
    std::uint64_t first,
    std::uint64_t second,
    std::uint64_t third)
{
    std::uint64_t result = first;
    result ^= second + 0x9e3779b97f4a7c15ull
        + (result << 6) + (result >> 2);
    result ^= third + 0x9e3779b97f4a7c15ull
        + (result << 6) + (result >> 2);
    return result == 0 ? 1 : result;
}

} // namespace

SceneInputCatalog::SceneInputCatalog(vkkk::Scene& scene,
    ComponentManager& components)
    : scene_(scene)
    , components_(components)
    , joints_(orlrig::kJointOrlType, orlrig::kJointStride)
    , locators_(orlrig::kLocatorOrlType, orlrig::kLocatorStride)
    , controllers_(orlrig::kMatrixOrlType, orlrig::kMatrixStride)
    , mesh_transforms_(
        orlrig::kMeshTransformOrlType, orlrig::kMeshTransformStride)
{
    refresh();
}

void SceneInputCatalog::set_coordinate_frame_revision(
    std::uint64_t revision)
{
    if (revision == 0 || coordinate_frame_revision_ == revision) {
        return;
    }
    coordinate_frame_revision_ = revision;
    packed_joint_source_revision_ = 0;
    packed_locator_source_revision_ = 0;
    packed_controller_source_revision_ = 0;
    packed_mesh_source_revision_ = 0;
    packed_solver_inputs.ready = false;
    mesh_position_gpu_.clear();
    persistent_device_state_ = false;
    ++packed_solver_inputs.version;
    ++revision_;
    clear_computed_device_state();
}

void SceneInputCatalog::refresh() {
    descriptors_.clear();
    sources_.clear();
    // Keep per-binding buffers alive across refreshes. CUDA execution caches
    // device allocations by OrlBuffer address; destroying these buffers here
    // can make a new locator binding reuse another locator's device storage.
    pack_joints();
    pack_locators();
    pack_controllers();
    pack_mesh_transforms();
    prepare_packed_inputs();
    add_descriptors();
}

bool SceneInputCatalog::refresh_pose_values()
{
    // Keep the catalog topology and descriptor storage untouched. The pack
    // functions are revision-gated, so this path only rebuilds the source
    // values whose semantic revisions changed and then republishes the
    // changed packed ranges.
    if (!pack_joints() || !pack_locators() || !pack_controllers()
        || !pack_mesh_transforms()) {
        return false;
    }
    packed_solver_inputs.ready = false;
    return prepare_packed_inputs();
}

bool SceneInputCatalog::refresh_pose_values(
    const std::vector<ComponentId>& joints,
    const std::vector<ComponentId>& locators,
    const std::vector<ComponentId>& controllers,
    const std::vector<viewer_core::SceneObjectId>& scene_objects)
{
    const auto find_index = [](
        const std::vector<ComponentId>& ids,
        ComponentId id) -> std::optional<std::size_t> {
        const auto found = std::find(ids.begin(), ids.end(), id);
        if (found == ids.end()) {
            return std::nullopt;
        }
        return static_cast<std::size_t>(
            std::distance(ids.begin(), found));
    };

    // A value-only update is valid only while the catalog layout is stable.
    // Let the caller fall back to the full refresh if an edit changed the
    // component inventory or packed ordering.
    if (components_.rigging().packed_joint_ids() != joint_ids_
        || components_.rigging().packed_locator_ids() != locator_ids_)
    {
        return false;
    }
    for (const ComponentId id : joints) {
        if (!find_index(joint_ids_, id).has_value()
            || components_.joint(id) == nullptr)
        {
            return false;
        }
    }
    for (const ComponentId id : locators) {
        if (!find_index(locator_ids_, id).has_value()
            || components_.locator(id) == nullptr)
        {
            return false;
        }
    }
    for (const ComponentId id : controllers) {
        if (!find_index(controller_ids_, id).has_value()
            || components_.controller(id) == nullptr)
        {
            return false;
        }
    }
    if (mesh_ids_.size() != components_.document().scene().objects().size()
        || mesh_transforms_.count() != mesh_ids_.size())
    {
        return false;
    }

    bool changed = false;
    for (const ComponentId id : joints) {
        const auto index = *find_index(joint_ids_, id);
        const auto* joint = components_.joint(id);
        auto* destination = static_cast<std::byte*>(joints_.data())
            + index * orlrig::kJointStride;
        if (std::memcmp(destination, joint, orlrig::kJointStride) != 0) {
            if (computed_joints_device_.has_value()) {
                clear_computed_joints_device();
            }
            std::memcpy(destination, joint, orlrig::kJointStride);
            changed = true;
        }
    }
    for (const ComponentId id : locators) {
        const auto index = *find_index(locator_ids_, id);
        const auto* locator = components_.locator(id);
        double values[orlrig::kLocatorStride / sizeof(double)]{};
        orlrig::pack_xform(*locator, values);
        auto* destination = static_cast<std::byte*>(locators_.data())
            + index * orlrig::kLocatorStride;
        if (std::memcmp(
                destination, values, orlrig::kLocatorStride) != 0)
        {
            if (computed_locators_device_.has_value()) {
                clear_computed_locators_device();
            }
            std::memcpy(destination, values, orlrig::kLocatorStride);
            changed = true;
        }
    }
    for (const ComponentId id : controllers) {
        const auto index = *find_index(controller_ids_, id);
        const auto* controller = components_.controller(id);
        auto resolved = *controller;
        resolved.xform = components_.controller_world_xform(id);
        double values[orlrig::kMatrixStride / sizeof(double)]{};
        orlrig::pack_xform(resolved, values);
        auto* destination = static_cast<std::byte*>(controllers_.data())
            + index * orlrig::kMatrixStride;
        if (std::memcmp(
                destination, values, orlrig::kMatrixStride) != 0)
        {
            std::memcpy(destination, values, orlrig::kMatrixStride);
            changed = true;
        }
    }
    for (const viewer_core::SceneObjectId id : scene_objects) {
        const auto found = std::find(mesh_ids_.begin(), mesh_ids_.end(), id);
        const auto* object = components_.document().scene().find_object(id);
        if (found == mesh_ids_.end() || object == nullptr) {
            return false;
        }
        const auto index = static_cast<std::size_t>(
            std::distance(mesh_ids_.begin(), found));
        double values[orlrig::kMeshTransformStride / sizeof(double)]{};
        for (int row = 0; row < 4; ++row) {
            for (int column = 0; column < 4; ++column) {
                values[row * 4 + column] =
                    static_cast<double>(object->evaluated_model[column][row]);
            }
        }
        auto* destination = static_cast<std::byte*>(
            mesh_transforms_.data())
            + index * orlrig::kMeshTransformStride;
        if (std::memcmp(
                destination, values, orlrig::kMeshTransformStride) != 0)
        {
            std::memcpy(
                destination, values, orlrig::kMeshTransformStride);
            changed = true;
        }
    }

    const auto& document = components_.document();
    const auto source_revision = combine_revisions(
        document.inventory_revision(),
        document.authoring_input_revision(),
        document.runtime_pose_revision());
    packed_joint_source_revision_ = source_revision;
    packed_locator_source_revision_ = source_revision;
    packed_controller_source_revision_ = source_revision;
    packed_mesh_source_revision_ = combine_revisions(
        components_.document().scene().revision(),
        components_.document().scene().pose_revision(),
        components_.document().scene().relation_revision());
    if (!changed) {
        return packed_solver_inputs.ready || prepare_packed_inputs();
    }

    // prepare_packed_inputs compares the updated source arrays against the
    // persistent arena and emits dirty ranges for only the changed records.
    packed_solver_inputs.ready = false;
    return prepare_packed_inputs();
}

const SceneInputDescriptor* SceneInputCatalog::find(
    const orlgraph::StableId& id) const
{
    const auto found = std::find_if(descriptors_.begin(), descriptors_.end(),
        [&id](const SceneInputDescriptor& descriptor) {
            return descriptor.id == id;
        });
    return found == descriptors_.end() ? nullptr : &*found;
}

std::vector<std::string> SceneInputCatalog::element_names(
    SceneElementKind kind) const
{
    std::vector<std::string> result;
    if (kind == SceneElementKind::Mesh) {
        // `find_mesh` is the legacy ordinal mesh lookup. Keep its original
        // renderer-scene semantics; typed mesh transform handles use the
        // scene-model object catalog below in the dedicated MeshHandle path.
        scene_.for_each_object(
            [&result](const std::string& name, const vkkk::SceneObject&) {
                result.push_back(name);
            });
        std::sort(result.begin(), result.end());
        return result;
    }

    components_.for_each([&](const Component& component) {
        const bool matches = kind == SceneElementKind::Joint
            ? component.kind == ComponentKind::Joint
            : kind == SceneElementKind::Controller
                ? component.kind == ComponentKind::Controller
                : component.kind == ComponentKind::Locator;
        if (matches) {
            result.push_back(component.name);
        }
    });
    std::sort(result.begin(), result.end());
    return result;
}

std::optional<std::int64_t> SceneInputCatalog::resolve_element_handle(
    SceneElementKind kind, std::string_view name) const
{
    if (kind == SceneElementKind::Mesh) {
        const std::vector<std::string> names = element_names(kind);
        const auto found = std::find(names.begin(), names.end(), name);
        if (found == names.end()) {
            return std::nullopt;
        }
        return static_cast<std::int64_t>(
            std::distance(names.begin(), found));
    }

    const auto* component = components_.find(name);
    if (component == nullptr) {
        return std::nullopt;
    }
    if (kind == SceneElementKind::Joint) {
        return component->kind == ComponentKind::Joint
            ? std::optional<std::int64_t>{
                static_cast<std::int64_t>(component->id.value)}
            : std::nullopt;
    }
    if (kind == SceneElementKind::Controller
        && component->kind != ComponentKind::Controller)
    {
        return std::nullopt;
    }
    if (kind == SceneElementKind::Locator
        && component->kind != ComponentKind::Locator)
    {
        return std::nullopt;
    }
    return static_cast<std::int64_t>(component->id.value);
}

bool SceneInputCatalog::make_interface_port(const orlgraph::StableId& id,
    orlgraph::InterfacePort* port, std::string* error) const
{
    if (port == nullptr) {
        return set_error(error, "Scene input destination is null");
    }
    const auto* descriptor = find(id);
    if (descriptor == nullptr) {
        return set_error(error, "Unknown scene input: " + id.value);
    }
    *port = descriptor->port;
    return true;
}

bool SceneInputCatalog::set_cuda_evaluation(bool enabled)
{
    if (cuda_evaluation == enabled) {
        if (!enabled) {
            clear_computed_joints_device();
            clear_computed_locators_device();
            persistent_device_state_ = false;
        }
        return true;
    }
    cuda_evaluation = enabled;
    packed_solver_inputs.ready = false;
    if (!enabled) {
        clear_computed_joints_device();
        clear_computed_locators_device();
        mesh_position_gpu_.clear();
        persistent_device_state_ = false;
    }
    return true;
}

bool SceneInputCatalog::ensure_cuda_inputs()
{
    if (!cuda_evaluation || packed_solver_inputs.ready) {
        return true;
    }
    refresh();
    return packed_solver_inputs.ready;
}

bool SceneInputCatalog::bind_persistent_packed_arena(
    exec::OrlGraphExecution& execution, std::string* error)
{
    if (execution.backend() != exec::Backend::Cuda) {
        return true;
    }
    if (!cuda_evaluation || !ensure_cuda_inputs()) {
        return set_error(error,
            "Packed CUDA scene inputs are unavailable");
    }
    if (!execution.bind_persistent_packed_arena(packed_arena_view())) {
        return set_error(error,
            execution.errors().empty()
                ? "Unable to bind persistent packed CUDA arena"
                : execution.errors().front());
    }
    persistent_device_state_ = true;
    return true;
}

exec::PackedBufferView SceneInputCatalog::packed_arena_view()
{
    if (!packed_solver_inputs.ready) {
        prepare_packed_inputs();
    }
    return exec::PackedBufferView{
        packed_solver_inputs.storage.data(),
        packed_solver_inputs.storage.size(),
        0,
        packed_solver_inputs.storage.size(),
        packed_solver_inputs.version,
        packed_solver_inputs.dirty_ranges};
}

orlrig::HandleViewContext& SceneInputCatalog::handle_view_context()
{
    if (cuda_evaluation) {
        ensure_cuda_inputs();
    }
    // The packed arena is the CUDA ownership path. CPU evaluation must use
    // the ordinary host buffers directly; otherwise CPU handle writes land
    // in the staging copy and the component writeback would observe stale
    // locator data.
    const auto joint_device_ptr =
        handle_view_context_.joints.device_ptr;
    const auto joint_device_bytes =
        handle_view_context_.joints.device_bytes;
    const auto locator_device_ptr =
        handle_view_context_.locators.device_ptr;
    const auto locator_device_bytes =
        handle_view_context_.locators.device_bytes;
    const auto mesh_device_ptr =
        handle_view_context_.meshes.device_ptr;
    const auto mesh_device_bytes =
        handle_view_context_.meshes.device_bytes;
    if (cuda_evaluation && packed_solver_inputs.ready) {
        handle_view_context_.joints = {
            packed_solver_inputs.storage.data()
                + packed_solver_inputs.joints_offset,
            packed_solver_inputs.joint_ids.size(),
            orlrig::kJointStride,
            true,
            joint_device_ptr,
            joint_device_bytes,
        };
        handle_view_context_.locators = {
            packed_solver_inputs.storage.data()
                + packed_solver_inputs.locators_offset,
            packed_solver_inputs.locator_ids.size(),
            orlrig::kLocatorStride,
            true,
            locator_device_ptr,
            locator_device_bytes,
        };
        handle_view_context_.meshes = {
            packed_solver_inputs.storage.data()
                + packed_solver_inputs.meshes_offset,
            packed_solver_inputs.mesh_ids.size(),
            orlrig::kMeshTransformStride,
            true,
            mesh_device_ptr,
            mesh_device_bytes,
        };
    } else {
        handle_view_context_.joints = {
            const_cast<void*>(
                static_cast<const exec::OrlBuffer&>(joints_).data()),
            joints_.count(), orlrig::kJointStride, true,
            joint_device_ptr, joint_device_bytes};
        handle_view_context_.locators = {
            const_cast<void*>(
                static_cast<const exec::OrlBuffer&>(locators_).data()),
            locators_.count(), orlrig::kLocatorStride, true,
            locator_device_ptr, locator_device_bytes};
        handle_view_context_.meshes = {
            const_cast<void*>(
                static_cast<const exec::OrlBuffer&>(
                    mesh_transforms_).data()),
            mesh_transforms_.count(), orlrig::kMeshTransformStride, true,
            mesh_device_ptr, mesh_device_bytes};
    }
    handle_view_context_.topology_revision = revision_ == 0 ? 1 : revision_;
    handle_view_context_.joints_revision = joints_.version();
    handle_view_context_.locators_revision = locators_.version();
    handle_view_context_.meshes_revision = mesh_transforms_.version();
    return handle_view_context_;
}

bool SceneInputCatalog::resolve_joint_handle_collection(
    std::string_view name_regex,
    bool count_only, exec::GraphInputBinding& result,
    std::string* error)
{
    if (!count_only) {
        result = {};
    }

    std::regex matcher;
    try {
        matcher = std::regex(
            std::string{name_regex}, std::regex::ECMAScript);
    } catch (const std::regex_error& exception) {
        return set_error(error,
            "Invalid joint name regular expression '"
            + std::string{name_regex} + "': " + exception.what());
    }

    if (!pack_joints()) {
        return set_error(error,
            "Unable to pack scene joints for name collection");
    }
    std::vector<exec::HandleValue> matches;
    matches.reserve(joint_ids_.size());
    const auto joint_type =
        orlcomp::HandleTypeIdFor("orlrig::joint_handle");
    for (std::size_t slot = 0; slot < joint_ids_.size(); ++slot) {
        const auto* component = components_.find(joint_ids_[slot]);
        if (component != nullptr
            && std::regex_match(component->name, matcher))
        {
            matches.push_back({
                joint_type, static_cast<std::int64_t>(slot)});
        }
    }

    const std::string collection_binding =
        orlrig::scene_joint_handles_by_name_binding(name_regex);
    auto found = joint_handle_collections_.find(collection_binding);
    if (found == joint_handle_collections_.end()) {
        found = joint_handle_collections_.emplace(
            collection_binding,
            exec::OrlBuffer{
                "orlrig::joint_handle",
                sizeof(exec::HandleValue)})
            .first;
    }
    auto& collection = found->second;
    if (!collection.resize(matches.size())) {
        return set_error(error,
            "Unable to allocate joint name collection for '"
            + std::string{name_regex} + "'");
    }
    if (matches.empty() && !collection.reserve(1)) {
        return set_error(error,
            "Unable to reserve an empty joint name collection for '"
            + std::string{name_regex} + "'");
    }
    if (!matches.empty()) {
        std::memcpy(
            collection.data(), matches.data(),
            matches.size() * sizeof(exec::HandleValue));
    }

    if (count_only) {
        result.kind = exec::ParameterKind::Int64;
        result.int_value = static_cast<std::int64_t>(collection.count());
        return true;
    }
    result.kind = exec::ParameterKind::HandleBuffer;
    result.buffer = &collection;
    result.element_count = collection.count();
    return true;
}

bool SceneInputCatalog::resolve(const orlgraph::InterfacePort& port,
    exec::GraphInputBinding& binding, std::string* error)
{
    binding = {};
    if (cuda_evaluation && !ensure_cuda_inputs()) {
        return set_error(error, "Unable to prepare packed CUDA scene inputs");
    }
    const std::string key = port.binding.empty() ? port.id.value : port.binding;
    constexpr std::string_view joint_collection_prefix =
        "scene.rig.joints.by_name.";
    constexpr std::string_view joint_collection_count_prefix =
        "scene.rig.joints.by_name.count:";
    if (key.starts_with(joint_collection_count_prefix)) {
        const auto regex_text =
            key.substr(joint_collection_count_prefix.size());
        if (port.type != orlgraph::LogicalType::int64()
            || port.domain != orlgraph::Domain::constant()
            || !port.shape.is_scalar()
            || (!port.semantic.empty()
                && port.semantic != "scene.joint.handle_count"))
        {
            return set_error(error,
                "Joint name collection count '" + key
                + "' has incompatible graph metadata");
        }
        return resolve_joint_handle_collection(
            regex_text, true, binding, error);
    }
    if (key.starts_with(joint_collection_prefix)) {
        const auto regex_text = key.substr(joint_collection_prefix.size());
        const auto expected_type = orlgraph::LogicalType::buffer(
            orlgraph::LogicalType::handle("orlrig::joint_handle"));
        if (port.type != expected_type
            || port.domain != orlgraph::Domain::joint()
            || port.shape != orlgraph::Shape::one("joint_handle_count")
            || (!port.semantic.empty()
                && port.semantic != "scene.joint.handles"))
        {
            return set_error(error,
                "Joint name collection '" + key
                + "' has incompatible graph metadata");
        }

        return resolve_joint_handle_collection(
            regex_text, false, binding, error);
    }
    const auto descriptor = std::find_if(descriptors_.begin(), descriptors_.end(),
        [&key](const SceneInputDescriptor& candidate) {
            return candidate.port.binding == key;
        });
    if (descriptor != descriptors_.end()) {
        if (descriptor->port.type != port.type
            || descriptor->port.domain != port.domain
            || descriptor->port.shape != port.shape
            || (!descriptor->port.semantic.empty()
                && !port.semantic.empty()
                && descriptor->port.semantic != port.semantic))
        {
            return set_error(error,
                "Scene input '" + key + "' has incompatible graph metadata");
        }
        if (!port.coordinate_space.empty()
            && !descriptor->port.coordinate_space.empty()
            && port.coordinate_space != descriptor->port.coordinate_space)
        {
            return set_error(error,
                "Scene input '" + key + "' has incompatible coordinate space");
        }
    }
    const auto source = sources_.find(key);
    if (source == sources_.end()) {
        return set_error(error, "No scene input is registered for binding '" + key + "'");
    }

    const auto bind_packed = [&](std::size_t offset,
        std::size_t bytes, std::size_t element_count)
    {
        if (!packed_solver_inputs.ready) {
            return false;
        }
        binding.kind = exec::ParameterKind::Buffer;
        binding.element_count = element_count;
        binding.packed = packed_view(offset, bytes);
        return true;
    };

    switch (source->second.kind) {
    case SourceKind::MeshPositions: {
        if (!pack_mesh_positions(source->second.object_name, key)) {
            return set_error(error, "Unable to pack scene mesh positions for '" + key + "'");
        }
        if (cuda_evaluation) {
            const auto gpu = mesh_position_gpu_.find(key);
            if (gpu != mesh_position_gpu_.end()) {
                const auto view = gpu->second.device_view();
                if (view.has_value()) {
                    binding.kind = exec::ParameterKind::Buffer;
                    binding.device_ptr = view->device_ptr;
                    binding.bytes = view->bytes;
                    binding.element_count =
                        gpu->second.positions().count();
                    return true;
                }
            }
        }
        const auto found = mesh_positions_.find(key);
        if (found == mesh_positions_.end()) {
            return set_error(error, "Scene mesh position buffer is unavailable for '" + key + "'");
        }
        binding.kind = exec::ParameterKind::Buffer;
        binding.buffer = &found->second;
        binding.element_count = found->second.count();
        return true;
    }
    case SourceKind::MeshVertexCount: {
        const auto* object = scene_.find_object(source->second.object_name);
        if (object == nullptr || scene_.drawable_mgr == nullptr) {
            return set_error(error, "Scene mesh object is unavailable for '" + key + "'");
        }
        const auto* mesh = scene_.drawable_mgr->find_mesh(object->mesh_name);
        if (mesh == nullptr) {
            return set_error(error, "Scene mesh is unavailable for '" + key + "'");
        }
        binding.kind = exec::ParameterKind::Int64;
        binding.int_value = static_cast<std::int64_t>(mesh->vcnt);
        return true;
    }
    case SourceKind::Joints:
        if (!pack_joints()) {
            return set_error(error, "Unable to pack scene joints");
        }
        if (computed_joints_device_.has_value()) {
            binding.kind = exec::ParameterKind::Buffer;
            binding.device_ptr = computed_joints_device_->device_ptr;
            binding.bytes = computed_joints_device_->bytes;
            binding.element_count = computed_joints_device_count_;
            return true;
        }
        if (cuda_evaluation
            && bind_packed(
                packed_solver_inputs.joints_offset,
                packed_solver_inputs.joint_ids.size() * orlrig::kJointStride,
                packed_solver_inputs.joint_ids.size()))
        {
            return true;
        }
        binding.kind = exec::ParameterKind::Buffer;
        binding.buffer = &joints_;
        binding.element_count = joints_.count();
        return true;
    case SourceKind::ComputedJoints:
        if (computed_joints_device_.has_value()) {
            binding.kind = exec::ParameterKind::Buffer;
            binding.device_ptr = computed_joints_device_->device_ptr;
            binding.bytes = computed_joints_device_->bytes;
            binding.element_count = computed_joints_device_count_;
            return true;
        }
        if (joints_.count() == 0 && !pack_joints()) {
            return set_error(error, "Unable to pack computed scene joints");
        }
        if (cuda_evaluation
            && bind_packed(
                packed_solver_inputs.joints_offset,
                packed_solver_inputs.joint_ids.size() * orlrig::kJointStride,
                packed_solver_inputs.joint_ids.size()))
        {
            return true;
        }
        binding.kind = exec::ParameterKind::Buffer;
        binding.buffer = &joints_;
        binding.element_count = joints_.count();
        return true;
    case SourceKind::JointCount:
        binding.kind = exec::ParameterKind::Int64;
        binding.int_value = static_cast<std::int64_t>(
            components_.packed_joints().size());
        return true;
    case SourceKind::JointHandle: {
        const auto index = components_.joint_index(source->second.component);
        if (index < 0) {
            return set_error(error,
                "Joint handle identity is no longer packed");
        }
        binding.kind = exec::ParameterKind::Handle;
        binding.handle_value = {
            orlcomp::HandleTypeIdFor("orlrig::joint_handle"), index};
        return true;
    }
    case SourceKind::Locators:
        if (computed_locators_device_.has_value()) {
            binding.kind = exec::ParameterKind::Buffer;
            binding.device_ptr = computed_locators_device_->device_ptr;
            binding.bytes = computed_locators_device_->bytes;
            binding.element_count = computed_locators_device_count_;
            return true;
        }
        if (!pack_locators()) {
            return set_error(error, "Unable to pack scene locators");
        }
        if (cuda_evaluation
            && bind_packed(
                packed_solver_inputs.locators_offset,
                packed_solver_inputs.locator_ids.size() * orlrig::kLocatorStride,
                packed_solver_inputs.locator_ids.size()))
        {
            return true;
        }
        binding.kind = exec::ParameterKind::Buffer;
        binding.buffer = &locators_;
        binding.element_count = locators_.count();
        return true;
    case SourceKind::LocatorCount:
        binding.kind = exec::ParameterKind::Int64;
        binding.int_value = source->second.component
            ? 1
            : static_cast<std::int64_t>(
                components_.packed_locators().size());
        return true;
    case SourceKind::LocatorHandle: {
        const auto found = std::find(
            locator_ids_.begin(), locator_ids_.end(),
            source->second.component);
        if (found == locator_ids_.end()) {
            return set_error(error,
                "Locator handle identity is no longer packed");
        }
        binding.kind = exec::ParameterKind::Handle;
        binding.handle_value = {
            orlcomp::HandleTypeIdFor("orlrig::locator_handle"),
            static_cast<std::int64_t>(
                std::distance(locator_ids_.begin(), found))};
        return true;
    }
    case SourceKind::MeshHandle: {
        if (!pack_mesh_transforms()) {
            return set_error(error,
                "Unable to pack scene mesh transforms");
        }
        const auto* object =
            components_.document().scene().find_object(
                source->second.object_name);
        if (object == nullptr) {
            return set_error(error,
                "Mesh object handle identity is unavailable");
        }
        if (!object->solver_participates) {
            return set_error(error,
                "Mesh object is excluded from solver participation");
        }
        const auto found = std::find(
            mesh_ids_.begin(), mesh_ids_.end(), object->id);
        if (found == mesh_ids_.end()) {
            return set_error(error,
                "Mesh object handle identity is no longer packed");
        }
        binding.kind = exec::ParameterKind::Handle;
        binding.handle_value = {
            orlcomp::HandleTypeIdFor("orlrig::mesh_handle"),
            static_cast<std::int64_t>(
                std::distance(mesh_ids_.begin(), found))};
        return true;
    }
    case SourceKind::LocatorXform:
        if (!pack_locator(source->second.component, key)) {
            return set_error(error, "Unable to pack locator transform for '" + key + "'");
        }
        if (computed_locators_device_.has_value()) {
            const auto found_id = std::find(
                locator_ids_.begin(), locator_ids_.end(),
                source->second.component);
            if (found_id != locator_ids_.end()) {
                binding.kind = exec::ParameterKind::Buffer;
                binding.device_ptr =
                    computed_locators_device_->device_ptr
                    + static_cast<std::uint64_t>(
                        std::distance(locator_ids_.begin(), found_id))
                        * orlrig::kLocatorStride;
                binding.bytes = orlrig::kLocatorStride;
                binding.element_count = 1;
                return true;
            }
        }
        if (cuda_evaluation) {
            const auto found_id = std::find(
                packed_solver_inputs.locator_ids.begin(),
                packed_solver_inputs.locator_ids.end(),
                source->second.component);
            if (found_id != packed_solver_inputs.locator_ids.end()
                && bind_packed(
                    packed_solver_inputs.locators_offset
                        + static_cast<std::size_t>(
                            std::distance(
                                packed_solver_inputs.locator_ids.begin(),
                                found_id))
                            * orlrig::kLocatorStride,
                    orlrig::kLocatorStride,
                    1))
            {
                return true;
            }
        }
        if (const auto found = locator_xforms_.find(key);
            found != locator_xforms_.end())
        {
            binding.kind = exec::ParameterKind::Buffer;
            binding.buffer = &found->second;
            binding.element_count = found->second.count();
            return true;
        }
        return set_error(error, "Locator transform is unavailable for '" + key + "'");
    case SourceKind::Controllers:
        if (!pack_controllers()) {
            return set_error(error, "Unable to pack scene controllers");
        }
        if (cuda_evaluation
            && bind_packed(
                packed_solver_inputs.controllers_offset,
                packed_solver_inputs.controller_ids.size()
                    * orlrig::kMatrixStride,
                packed_solver_inputs.controller_ids.size()))
        {
            return true;
        }
        binding.kind = exec::ParameterKind::Buffer;
        binding.buffer = &controllers_;
        binding.element_count = controllers_.count();
        return true;
    case SourceKind::ControllersCount:
        binding.kind = exec::ParameterKind::Int64;
        binding.int_value = static_cast<std::int64_t>(
            components_.size(ComponentKind::Controller));
        return true;
    case SourceKind::WeightBuffer: {
        auto* weights = components_.weight(source->second.component);
        if (weights == nullptr) {
            return set_error(error, "Scene weight component is unavailable for '" + key + "'");
        }
        binding.kind = exec::ParameterKind::Buffer;
        binding.buffer = &weights->weights;
        binding.element_count = weights->weights.count();
        return true;
    }
    case SourceKind::WeightCount: {
        const auto* weights = components_.weight(source->second.component);
        if (weights == nullptr) {
            return set_error(error, "Scene weight component is unavailable for '" + key + "'");
        }
        binding.kind = exec::ParameterKind::Int64;
        binding.int_value = weights->weight_cnt;
        return true;
    }
    case SourceKind::InverseBinds: {
        auto* deformer = components_.deformer(source->second.component);
        if (deformer == nullptr) {
            return set_error(error,
                "Scene deformer component is unavailable for '" + key + "'");
        }
        binding.kind = exec::ParameterKind::Buffer;
        binding.buffer = &deformer->inverse_binds;
        binding.element_count = deformer->inverse_binds.count();
        return true;
    }
    case SourceKind::ControllerXform: {
        if (!pack_controller(source->second.component, key)) {
            return set_error(error, "Unable to pack controller transform for '" + key + "'");
        }
        if (cuda_evaluation) {
            const auto found_id = std::find(
                packed_solver_inputs.controller_ids.begin(),
                packed_solver_inputs.controller_ids.end(),
                source->second.component);
            if (found_id != packed_solver_inputs.controller_ids.end()
                && bind_packed(
                    packed_solver_inputs.controllers_offset
                        + static_cast<std::size_t>(
                            std::distance(
                                packed_solver_inputs.controller_ids.begin(),
                                found_id))
                            * orlrig::kMatrixStride,
                    orlrig::kMatrixStride,
                    1))
            {
                return true;
            }
        }
        const auto found = controller_xforms_.find(key);
        if (found == controller_xforms_.end()) {
            return set_error(error, "Controller transform is unavailable for '" + key + "'");
        }
        binding.kind = exec::ParameterKind::Buffer;
        binding.buffer = &found->second;
        binding.element_count = found->second.count();
        return true;
    }
    case SourceKind::ControllerCount:
        if (components_.controller(source->second.component) == nullptr) {
            return set_error(error,
                "Scene controller component is unavailable for '" + key + "'");
        }
        binding.kind = exec::ParameterKind::Int64;
        binding.int_value = 1;
        return true;
    }
    return set_error(error, "Unsupported scene input binding: " + key);
}

bool SceneInputCatalog::resolve_binding(std::string_view binding,
    exec::GraphInputBinding& result, std::string* error)
{
    const auto descriptor = std::find_if(descriptors_.begin(), descriptors_.end(),
        [binding](const SceneInputDescriptor& candidate) {
            return candidate.port.binding == binding;
        });
    if (descriptor == descriptors_.end()) {
        return set_error(error,
            "No scene input is registered for binding '"
                + std::string{binding} + "'");
    }
    return resolve(descriptor->port, result, error);
}

void SceneInputCatalog::set_computed_joints_device(
    std::optional<exec::DeviceBufferView> view,
    std::size_t element_count)
{
    computed_joints_device_ = view;
    computed_joints_device_count_ = view.has_value() ? element_count : 0;
    handle_view_context_.joints.device_ptr =
        view.has_value() ? view->device_ptr : 0;
    handle_view_context_.joints.device_bytes =
        view.has_value() ? view->bytes : 0;
    if (view.has_value() && joints_.byte_size() != 0) {
        const auto& host = static_cast<const exec::OrlBuffer&>(joints_);
        const auto* data = static_cast<const std::byte*>(host.data());
        packed_solver_inputs.device_host_joints_snapshot.assign(
            data, data + host.byte_size());
    } else {
        packed_solver_inputs.device_host_joints_snapshot.clear();
    }
}

void SceneInputCatalog::clear_computed_joints_device()
{
    clear_computed_device_state();
}

void SceneInputCatalog::clear_computed_device_state()
{
    computed_joints_device_.reset();
    computed_joints_device_count_ = 0;
    handle_view_context_.joints.device_ptr = 0;
    handle_view_context_.joints.device_bytes = 0;
    packed_solver_inputs.device_host_joints_snapshot.clear();
    computed_locators_device_.reset();
    computed_locators_device_count_ = 0;
    computed_solver_context_device_.reset();
    handle_view_context_.locators.device_ptr = 0;
    handle_view_context_.locators.device_bytes = 0;
    packed_solver_inputs.device_host_locators_snapshot.clear();
}

void SceneInputCatalog::set_computed_locators_device(
    std::optional<exec::DeviceBufferView> view,
    std::size_t element_count)
{
    computed_locators_device_ = view;
    computed_locators_device_count_ =
        view.has_value() ? element_count : 0;
    handle_view_context_.locators.device_ptr =
        view.has_value() ? view->device_ptr : 0;
    handle_view_context_.locators.device_bytes =
        view.has_value() ? view->bytes : 0;
    if (view.has_value() && locators_.byte_size() != 0) {
        const auto& host = static_cast<const exec::OrlBuffer&>(locators_);
        const auto* data = static_cast<const std::byte*>(host.data());
        packed_solver_inputs.device_host_locators_snapshot.assign(
            data, data + host.byte_size());
    } else {
        packed_solver_inputs.device_host_locators_snapshot.clear();
    }
}

void SceneInputCatalog::clear_computed_locators_device()
{
    clear_computed_device_state();
}

void SceneInputCatalog::set_computed_solver_context_device(
    std::optional<exec::DeviceBufferView> view)
{
    computed_solver_context_device_ = view;
}

void SceneInputCatalog::clear_computed_solver_context_device()
{
    computed_solver_context_device_.reset();
}

bool SceneInputCatalog::bind_graph_inputs(exec::OrlGraphExecution& execution,
    const orlgraph::GraphModule& module)
{
    refresh();
    if (!bind_persistent_packed_arena(execution)) {
        return false;
    }
    if (!execution.bind_graph_inputs(module,
        [this](const orlgraph::InterfacePort& port,
            exec::GraphInputBinding& binding, std::string& error) {
            return resolve(port, binding, &error);
        }))
    {
        return false;
    }
    return bind_solver_context(execution);
}

bool SceneInputCatalog::bind_solver_context(
    exec::OrlGraphExecution& execution, std::string* error)
{
    if (!packed_solver_inputs.ready && !prepare_packed_inputs()) {
        return set_error(error,
            "Unable to prepare packed solver context storage");
    }
    const auto view = exec::PackedBufferView{
        packed_solver_inputs.storage.data(),
        packed_solver_inputs.storage.size(),
        0,
        packed_solver_inputs.storage.size(),
        packed_solver_inputs.version,
        packed_solver_inputs.dirty_ranges};
    if (!execution.bind_solver_context(view)) {
        return set_error(error,
            execution.errors().empty()
                ? "Unable to bind packed solver context"
                : execution.errors().front());
    }
    if (!execution.set_solver_context(solver_context())) {
        return set_error(error,
            execution.errors().empty()
                ? "Unable to update solver context"
                : execution.errors().front());
    }
    return true;
}

orlrig::SolverContext SceneInputCatalog::solver_context() const
{
    return orlrig::SolverContext{
        static_cast<std::int64_t>(joint_ids_.size()),
        static_cast<std::int64_t>(controller_ids_.size()),
        static_cast<std::int64_t>(locator_ids_.size()),
        static_cast<std::int64_t>(mesh_ids_.size()),
        static_cast<std::int64_t>(packed_solver_inputs.joints_offset),
        static_cast<std::int64_t>(packed_solver_inputs.controllers_offset),
        static_cast<std::int64_t>(packed_solver_inputs.locators_offset),
        static_cast<std::int64_t>(packed_solver_inputs.meshes_offset),
    };
}

std::optional<exec::DeviceBufferView>
SceneInputCatalog::solver_joints_device_view(
    exec::OrlGraphExecution& execution) const
{
    const auto context = solver_context();
    const auto base = execution.device_buffer_view(
        orlcomp::kSolverContextParameterName);
    if (!base.has_value() || context.joint_count <= 0) {
        return std::nullopt;
    }
    return exec::DeviceBufferView{
        base->device_ptr + static_cast<std::uint64_t>(
            context.joints_offset),
        static_cast<std::size_t>(context.joint_count)
            * orlrig::kJointStride};
}

std::optional<exec::DeviceBufferView>
SceneInputCatalog::solver_locators_device_view(
    exec::OrlGraphExecution& execution) const
{
    const auto context = solver_context();
    const auto base = execution.device_buffer_view(
        orlcomp::kSolverContextParameterName);
    if (!base.has_value() || context.locator_count <= 0) {
        return std::nullopt;
    }
    return exec::DeviceBufferView{
        base->device_ptr + static_cast<std::uint64_t>(
            context.locators_offset),
        static_cast<std::size_t>(context.locator_count)
            * orlrig::kLocatorStride};
}

bool SceneInputCatalog::commit_joints(
    bool host_readback_complete, std::string* error)
{
    if (!host_readback_complete) {
        return set_error(error,
            "Joint writeback requires a host-readback graph evaluation");
    }
    // The packed buffer is keyed by the stable IDs captured when it was
    // packed. Resolve those IDs again instead of assuming the current array
    // order is unchanged since evaluation.
    const auto& ids = packed_joint_ids_;
    if (joints_.count() < ids.size()) {
        return set_error(error,
            "Packed joint buffer has fewer elements than the component store");
    }
    const std::byte* source_bytes = nullptr;
    const auto current_joints = components_.packed_joints();
    const bool host_buffer_was_edited =
        joints_.count() != current_joints.size()
        || (!current_joints.empty()
            && std::memcmp(
                static_cast<const exec::OrlBuffer&>(joints_).data(),
                current_joints.data(),
                current_joints.size() * orlrig::kJointStride) != 0);
    if (!host_buffer_was_edited
        && packed_solver_inputs.ready
        && packed_solver_inputs.storage.size()
            >= packed_solver_inputs.joints_offset
                + ids.size() * orlrig::kJointStride)
    {
        source_bytes = packed_solver_inputs.storage.data()
            + packed_solver_inputs.joints_offset;
    } else {
        source_bytes = static_cast<const std::byte*>(joints_.data());
    }
    const auto* source =
        reinterpret_cast<const orlviewer::Joint*>(source_bytes);
    if (source == nullptr && !ids.empty()) {
        return set_error(error, "Packed joint buffer has no host data");
    }
    for (std::size_t index = 0; index < ids.size(); ++index) {
        auto* destination = components_.joint(ids[index]);
        if (destination == nullptr) {
            // A removed component has no valid writeback target. Other
            // stable IDs in the evaluated buffer can still be committed
            // safely after the packed ordering changed.
            continue;
        }
        *destination = source[index];
    }

    const auto& locator_ids = locator_ids_;
    if (locators_.count() < locator_ids.size()) {
        return set_error(error,
            "Packed locator buffer has fewer elements than the component store");
    }
    const std::byte* locator_source_bytes = nullptr;
    if (cuda_evaluation
        && packed_solver_inputs.ready
        && packed_solver_inputs.storage.size()
            >= packed_solver_inputs.locators_offset
                + locator_ids.size() * orlrig::kLocatorStride)
    {
        locator_source_bytes = packed_solver_inputs.storage.data()
            + packed_solver_inputs.locators_offset;
    } else {
        locator_source_bytes = static_cast<const std::byte*>(
            static_cast<const exec::OrlBuffer&>(locators_).data());
    }
    if (locator_source_bytes == nullptr && !locator_ids.empty()) {
        return set_error(error, "Packed locator buffer has no host data");
    }
    const auto* locator_source =
        reinterpret_cast<const double*>(locator_source_bytes);
    for (std::size_t index = 0; index < locator_ids.size(); ++index) {
        auto* destination = components_.locator(locator_ids[index]);
        if (destination == nullptr) {
            continue;
        }
        const double* matrix = locator_source + index * 16;
        for (int row = 0; row < 4; ++row) {
            for (int column = 0; column < 4; ++column) {
                destination->xform[column][row] = static_cast<float>(
                    matrix[row * 4 + column]);
            }
        }
    }
    return true;
}

bool SceneInputCatalog::commit_mesh_transforms(
    bool host_readback_complete, std::string* error)
{
    if (!host_readback_complete) {
        return set_error(error,
            "Mesh transform writeback requires a host-readback graph "
            "evaluation");
    }
    if (mesh_transforms_.count() < mesh_ids_.size()) {
        return set_error(error,
            "Packed mesh transform buffer has fewer elements than the "
            "scene-object inventory");
    }
    const std::byte* source_bytes = nullptr;
    if (cuda_evaluation
        && packed_solver_inputs.ready
        && packed_solver_inputs.storage.size()
            >= packed_solver_inputs.meshes_offset
                + mesh_ids_.size() * orlrig::kMeshTransformStride)
    {
        source_bytes = packed_solver_inputs.storage.data()
            + packed_solver_inputs.meshes_offset;
    } else {
        source_bytes = static_cast<const std::byte*>(
            static_cast<const exec::OrlBuffer&>(
                mesh_transforms_).data());
    }
    if (source_bytes == nullptr && !mesh_ids_.empty()) {
        return set_error(error,
            "Packed mesh transform buffer has no host data");
    }
    auto& scene_model = components_.document().scene();
    const auto packed_joints = components_.rigging().packed_joints();
    const auto packed_joint_ids = components_.rigging().packed_joint_ids();
    for (std::size_t index = 0; index < mesh_ids_.size(); ++index) {
        auto* object = scene_model.find_object(mesh_ids_[index]);
        if (object == nullptr) {
            continue;
        }
        glm::mat4 world{1.0f};
        const auto* matrix = reinterpret_cast<const double*>(
            source_bytes + index * orlrig::kMeshTransformStride);
        for (int row = 0; row < 4; ++row) {
            for (int column = 0; column < 4; ++column) {
                world[column][row] = static_cast<float>(
                    matrix[row * 4 + column]);
            }
        }
        const auto* relation = scene_model.object_parent(object->id);
        if (relation == nullptr || !relation->enabled
            || relation->parent_kind
                == viewer_core::SceneObjectParentKind::World)
        {
            if (!scene_model.set_object_local_model(object->id, world))
            {
                return set_error(error,
                    "Unable to write the unparented mesh object transform");
            }
        } else {
            glm::mat4 parent_world{1.0f};
            switch (relation->parent_kind) {
            case viewer_core::SceneObjectParentKind::Joint: {
                const auto found = std::find(
                    packed_joint_ids.begin(), packed_joint_ids.end(),
                    orlrig::ComponentId{relation->parent_id});
                if (found == packed_joint_ids.end()) {
                    return set_error(error,
                        "Mesh transform parent joint is unavailable");
                }
                parent_world = orlrig::joint_world_matrix(
                    packed_joints,
                    static_cast<std::int64_t>(
                        std::distance(packed_joint_ids.begin(), found)));
                break;
            }
            case viewer_core::SceneObjectParentKind::Locator: {
                const auto* locator = components_.rigging().locator(
                    orlrig::ComponentId{relation->parent_id});
                if (locator == nullptr) {
                    return set_error(error,
                        "Mesh transform parent locator is unavailable");
                }
                parent_world = locator->xform;
                break;
            }
            case viewer_core::SceneObjectParentKind::SceneObject: {
                const auto* parent = scene_model.find_object(
                    static_cast<viewer_core::SceneObjectId>(
                        relation->parent_id));
                if (parent == nullptr) {
                    return set_error(error,
                        "Mesh transform parent object is unavailable");
                }
                parent_world = parent->evaluated_model;
                break;
            }
            case viewer_core::SceneObjectParentKind::World:
                break;
            }
            const glm::mat4 inherited = orlrig::inherited_parent_matrix(
                parent_world,
                relation->inherit_translation,
                relation->inherit_rotation,
                relation->inherit_scale);
            const glm::mat4 local = glm::inverse(relation->local_offset)
                * glm::inverse(inherited) * world;
            if (!scene_model.set_object_local_model(object->id, local)
                || !scene_model.set_object_evaluated_model(
                    object->id, world))
            {
                return set_error(error,
                    "Unable to write the parented mesh object transform");
            }
        }
        if (auto* render_object = scene_.find_object(object->name);
            render_object != nullptr)
        {
            render_object->model = world;
        }
    }
    return true;
}

void SceneInputCatalog::add_descriptors() {
    if (joints_.count() != 0) {
        add_buffer_descriptor(
            orlgraph::StableId{std::string{orlrig::kSceneJointsBinding}},
            "Scene Joints",
            orlgraph::LogicalType::struct_type("Joint"),
            orlgraph::Domain::joint(),
            orlgraph::Shape::one("joint_count"),
            "joints", "world", orlrig::kJointStride,
            std::string{orlrig::kSceneJointCountBinding},
            Source{SourceKind::Joints, {}, {}});
        add_scalar_descriptor(
            orlgraph::StableId{std::string{orlrig::kSceneJointCountBinding}},
            "Joint Count", "joint_count",
            Source{SourceKind::JointCount, {}, {}});
        add_buffer_descriptor(
            orlgraph::StableId{std::string{orlrig::kComputedJointsBinding}},
            "Computed Joints",
            orlgraph::LogicalType::struct_type("Joint"),
            orlgraph::Domain::joint(),
            orlgraph::Shape::one("joint_count"),
            "joints", "world", orlrig::kJointStride,
            std::string{orlrig::kSceneJointCountBinding},
            Source{SourceKind::ComputedJoints, {}, {}});
    }

    if (pack_locators() && locators_.count() != 0) {
        add_buffer_descriptor(
            orlgraph::StableId{
                std::string{orlrig::kSceneLocatorsBinding}},
            "Scene Locators",
            orlgraph::LogicalType::struct_type("Locator"),
            orlgraph::Domain::rig(),
            orlgraph::Shape::one("locator_count"),
            "locators", "world", orlrig::kLocatorStride,
            std::string{orlrig::kSceneLocatorsCountBinding},
            Source{SourceKind::Locators, {}, {}});
        add_scalar_descriptor(
            orlgraph::StableId{
                std::string{orlrig::kSceneLocatorsCountBinding}},
            "Locator Count", "locator_count",
            Source{SourceKind::LocatorCount, {}, {}});
    }

    if (pack_controllers() && controllers_.count() != 0) {
        add_buffer_descriptor(
            orlgraph::StableId{
                std::string{orlrig::kSceneControllersBinding}},
            "Scene Controllers",
            orlgraph::LogicalType::matrix(),
            orlgraph::Domain::rig(),
            orlgraph::Shape::one("controller_count"),
            "controllers", "world", orlrig::kMatrixStride,
            std::string{orlrig::kSceneControllersCountBinding},
            Source{SourceKind::Controllers, {}, {}});
        add_scalar_descriptor(
            orlgraph::StableId{
                std::string{orlrig::kSceneControllersCountBinding}},
            "Controller Count", "controller_count",
            Source{SourceKind::ControllersCount, {}, {}});
    }

    if (scene_.drawable_mgr != nullptr) {
        scene_.for_each_object([this](const std::string& object_name,
            const vkkk::SceneObject&) {
            const auto binding = orlrig::scene_mesh_positions_binding(object_name);
            if (!pack_mesh_positions(object_name, binding)) {
                return;
            }
            add_buffer_descriptor(
                orlgraph::StableId{binding},
                "Mesh " + object_name + " Positions",
                orlgraph::LogicalType::point(),
                orlgraph::Domain::vertex(),
                orlgraph::Shape::one("vertex_count"),
                "mesh.positions", "world", orlrig::kPointStride,
                orlrig::scene_mesh_vertex_count_binding(object_name),
                Source{SourceKind::MeshPositions, {}, object_name});
            add_scalar_descriptor(
                orlgraph::StableId{
                    orlrig::scene_mesh_vertex_count_binding(object_name)},
                "Mesh " + object_name + " Vertex Count",
                "vertex_count",
                Source{SourceKind::MeshVertexCount, {}, object_name});
        });
    }
    for (const auto& object : components_.document().scene().objects()) {
        if (!object.solver_participates) {
            continue;
        }
        add_handle_descriptor(
            orlgraph::StableId{
                scene_mesh_handle_binding(object.name)},
            "Mesh Object " + object.name + " Handle",
            "orlrig::mesh_handle",
            "scene.mesh.handle",
            Source{SourceKind::MeshHandle, {}, object.name});
    }

    components_.for_each([this](const Component& meta) {
        if (meta.kind == ComponentKind::Weight) {
            const auto* weights = components_.weight(meta.id);
            if (weights == nullptr || weights->weights.count() == 0) {
                return;
            }
            const auto binding = orlrig::scene_weight_buffer_binding(meta.name);
            add_buffer_descriptor(
                orlgraph::StableId{binding},
                "Weights " + meta.name,
                orlgraph::LogicalType::struct_type("Weight"),
                orlgraph::Domain::vertex(),
                orlgraph::Shape::one("weight_count"),
                "weights", "world", orlrig::kWeightStride,
                orlrig::scene_weight_count_binding(meta.name),
                Source{SourceKind::WeightBuffer, meta.id, {}});
            add_scalar_descriptor(
                orlgraph::StableId{orlrig::scene_weight_count_binding(meta.name)},
                "Weights " + meta.name + " Influence Count",
                "weight_count",
                Source{SourceKind::WeightCount, meta.id, {}});
        } else if (meta.kind == ComponentKind::Deformer) {
            const auto* deformer = components_.deformer(meta.id);
            if (deformer == nullptr || deformer->inverse_binds.count() == 0) {
                return;
            }
            const auto binding = orlrig::scene_inverse_bindings_binding(meta.name);
            add_buffer_descriptor(
                orlgraph::StableId{binding},
                "Deformer " + meta.name + " Inverse Binds",
                orlgraph::LogicalType::matrix(),
                orlgraph::Domain::joint(),
                orlgraph::Shape::one("joint_count"),
                "inverse_binds", "joint", orlrig::kMatrixStride,
                std::string{orlrig::kSceneJointCountBinding},
                Source{SourceKind::InverseBinds, meta.id, {}});
        } else if (meta.kind == ComponentKind::Joint) {
            add_handle_descriptor(
                orlgraph::StableId{
                    scene_joint_handle_binding(meta.name)},
                "Joint " + meta.name + " Handle",
                "orlrig::joint_handle", "scene.joint.handle",
                Source{SourceKind::JointHandle, meta.id, {}});
        } else if (meta.kind == ComponentKind::Locator) {
            const auto binding = orlrig::scene_locator_xform_binding(meta.name);
            if (!pack_locator(meta.id, binding)) {
                return;
            }
            add_buffer_descriptor(
                orlgraph::StableId{binding},
                "Locator " + meta.name + " Transform",
                orlgraph::LogicalType::struct_type("Locator"),
                orlgraph::Domain::rig(),
                orlgraph::Shape::one("one"),
                "locator.xform", "world", orlrig::kLocatorStride,
                orlrig::scene_locator_count_binding(meta.name),
                Source{SourceKind::LocatorXform, meta.id, {}});
            add_scalar_descriptor(
                orlgraph::StableId{
                    orlrig::scene_locator_count_binding(meta.name)},
                "Locator " + meta.name + " Count",
                "locator_count",
                Source{SourceKind::LocatorCount, meta.id, {}});
            add_handle_descriptor(
                orlgraph::StableId{
                    scene_locator_handle_binding(meta.name)},
                "Locator " + meta.name + " Handle",
                "orlrig::locator_handle", "scene.locator.handle",
                Source{SourceKind::LocatorHandle, meta.id, {}});
        } else if (meta.kind == ComponentKind::Controller) {
            const auto binding = orlrig::scene_controller_xform_binding(meta.name);
            if (!pack_controller(meta.id, binding)) {
                return;
            }
            add_buffer_descriptor(
                orlgraph::StableId{binding},
                "Controller " + meta.name + " Transform",
                orlgraph::LogicalType::matrix(),
                orlgraph::Domain::rig(),
                orlgraph::Shape::one("controller_count"),
                "controller.xform", "world", orlrig::kMatrixStride,
                orlrig::scene_controller_count_binding(meta.name),
                Source{SourceKind::ControllerXform, meta.id, {}});
            add_scalar_descriptor(
                orlgraph::StableId{
                    orlrig::scene_controller_count_binding(meta.name)},
                "Controller " + meta.name + " Count",
                "controller_count",
                Source{SourceKind::ControllerCount, meta.id, {}});
        }
    });

    std::sort(descriptors_.begin(), descriptors_.end(),
        [](const SceneInputDescriptor& left, const SceneInputDescriptor& right) {
            return left.id.value < right.id.value;
        });
}

void SceneInputCatalog::add_buffer_descriptor(orlgraph::StableId id,
    std::string label, orlgraph::LogicalType element,
    orlgraph::Domain domain, orlgraph::Shape shape,
    std::string semantic, std::string coordinate_space,
    std::size_t element_stride, std::string count_binding, Source source)
{
    orlgraph::InterfacePort port;
    port.id = id;
    port.name = label;
    port.direction = orlgraph::PortDirection::Input;
    port.type = orlgraph::LogicalType::buffer(std::move(element));
    port.domain = std::move(domain);
    port.shape = std::move(shape);
    port.required = true;
    port.binding = id.value;
    port.semantic = std::move(semantic);
    port.coordinate_space = std::move(coordinate_space);
    SceneInputDescriptor descriptor;
    descriptor.id = id;
    descriptor.label = label;
    descriptor.port = port;
    descriptor.kind = exec::ParameterKind::Buffer;
    descriptor.element_stride = element_stride;
    descriptor.count_binding = std::move(count_binding);
    descriptors_.push_back(std::move(descriptor));
    sources_[port.binding] = std::move(source);
}

void SceneInputCatalog::add_scalar_descriptor(orlgraph::StableId id,
    std::string label, std::string semantic, Source source)
{
    orlgraph::InterfacePort port;
    port.id = id;
    port.name = label;
    port.direction = orlgraph::PortDirection::Input;
    port.type = orlgraph::LogicalType::int64();
    port.domain = orlgraph::Domain::constant();
    port.shape = orlgraph::Shape::scalar();
    port.required = true;
    port.binding = id.value;
    port.semantic = std::move(semantic);
    SceneInputDescriptor descriptor;
    descriptor.id = id;
    descriptor.label = label;
    descriptor.port = port;
    descriptor.kind = exec::ParameterKind::Int64;
    descriptor.element_stride = sizeof(std::int64_t);
    descriptors_.push_back(std::move(descriptor));
    sources_[port.binding] = std::move(source);
}

void SceneInputCatalog::add_handle_descriptor(
    orlgraph::StableId id, std::string label,
    std::string canonical_type, std::string semantic, Source source)
{
    orlgraph::InterfacePort port;
    port.id = id;
    port.name = std::move(label);
    port.direction = orlgraph::PortDirection::Input;
    port.type = orlgraph::LogicalType::handle(canonical_type);
    port.domain = orlgraph::Domain::rig();
    port.shape = orlgraph::Shape::scalar();
    port.required = true;
    port.binding = id.value;
    port.semantic = std::move(semantic);
    SceneInputDescriptor descriptor;
    descriptor.id = id;
    descriptor.label = port.name;
    descriptor.port = port;
    descriptor.kind = exec::ParameterKind::Handle;
    descriptor.canonical_handle_type = std::move(canonical_type);
    descriptors_.push_back(std::move(descriptor));
    sources_[port.binding] = std::move(source);
}

bool SceneInputCatalog::pack_mesh_positions(const std::string& object_name,
    const std::string& binding)
{
    if (scene_.drawable_mgr == nullptr) {
        return false;
    }
    const auto* object = scene_.find_object(object_name);
    if (object == nullptr) {
        return false;
    }
    const auto* mesh = scene_.drawable_mgr->find_mesh(object->mesh_name);
    if (mesh == nullptr || mesh->vcnt == 0) {
        return false;
    }
    const int offset = vertex_float_offset(*mesh);
    if (offset < 0) {
        return false;
    }

    if (cuda_evaluation && gpu_context_ != nullptr) {
        auto [found, inserted] = mesh_position_gpu_.try_emplace(binding);
        (void)inserted;
        if (!found->second.prepare(mesh->vcnt)) {
            return false;
        }
        const auto view = found->second.device_view();
        if (!view.has_value()) {
            return false;
        }
        double model[16] = {};
        for (int column = 0; column < 4; ++column) {
            for (int row = 0; row < 4; ++row) {
                model[column * 4 + row] =
                    static_cast<double>(object->model[column][row]);
            }
        }
        if (!gpu_context_->write_mesh_positions_to_cuda(
                object->mesh_name, view->device_ptr, view->bytes,
                mesh->vcnt, mesh->comp_size,
                static_cast<uint32_t>(offset), model))
        {
            return false;
        }
        return true;
    }

    if (mesh->vbuf == nullptr) {
        return false;
    }
    auto [found, inserted] = mesh_positions_.try_emplace(
        binding, orlrig::kPointOrlType, orlrig::kPointStride);
    (void)inserted;
    auto& positions = found->second;
    if (!positions.resize(mesh->vcnt)) {
        return false;
    }
    auto* destination = static_cast<double*>(positions.data());
    for (std::uint32_t vertex = 0; vertex < mesh->vcnt; ++vertex) {
        const float* source = mesh->vbuf + vertex * mesh->comp_size + offset;
        const glm::vec4 world = object->model * glm::vec4{
            source[0], source[1], source[2], 1.0f};
        destination[vertex * 4 + 0] = world.x;
        destination[vertex * 4 + 1] = world.y;
        destination[vertex * 4 + 2] = world.z;
        destination[vertex * 4 + 3] = 0.0;
    }
    return true;
}

bool SceneInputCatalog::pack_mesh_transforms()
{
    const auto& objects = components_.document().scene().objects();
    const auto source_revision = combine_revisions(
        components_.document().scene().revision(),
        components_.document().scene().pose_revision(),
        components_.document().scene().relation_revision());
    if (packed_mesh_source_revision_ == source_revision
        && mesh_ids_.size() == objects.size()
        && mesh_transforms_.count() == objects.size())
    {
        return true;
    }
    mesh_ids_.clear();
    mesh_ids_.reserve(objects.size());
    if (!mesh_transforms_.resize(objects.size())) {
        return false;
    }
    auto* destination = static_cast<double*>(mesh_transforms_.data());
    for (std::size_t index = 0; index < objects.size(); ++index) {
        mesh_ids_.push_back(objects[index].id);
        const auto& matrix = objects[index].evaluated_model;
        for (int row = 0; row < 4; ++row) {
            for (int column = 0; column < 4; ++column) {
                destination[index * 16 + row * 4 + column] =
                    static_cast<double>(matrix[column][row]);
            }
        }
    }
    packed_mesh_source_revision_ = source_revision;
    return true;
}

bool SceneInputCatalog::prepare_packed_inputs()
{
    packed_solver_inputs.ready = false;
    constexpr std::size_t alignment = 16;
    const std::size_t joint_bytes = joints_.byte_size();
    const std::size_t locator_bytes = locators_.byte_size();
    const std::size_t controller_bytes = controllers_.byte_size();
    const std::size_t mesh_bytes = mesh_transforms_.byte_size();

    std::size_t offset = sizeof(orlrig::SolverContext);
    offset = align_up(offset, alignment);
    if (offset == std::numeric_limits<std::size_t>::max()
        || joint_bytes > std::numeric_limits<std::size_t>::max() - offset)
    {
        return false;
    }
    const std::size_t joints_offset = offset;
    offset += joint_bytes;

    offset = align_up(offset, alignment);
    if (offset == std::numeric_limits<std::size_t>::max()
        || locator_bytes > std::numeric_limits<std::size_t>::max() - offset)
    {
        return false;
    }
    const std::size_t locators_offset = offset;
    offset += locator_bytes;

    offset = align_up(offset, alignment);
    if (offset == std::numeric_limits<std::size_t>::max()
        || controller_bytes > std::numeric_limits<std::size_t>::max() - offset)
    {
        return false;
    }
    const std::size_t controllers_offset = offset;
    offset += controller_bytes;

    offset = align_up(offset, alignment);
    if (offset == std::numeric_limits<std::size_t>::max()
        || mesh_bytes > std::numeric_limits<std::size_t>::max() - offset)
    {
        return false;
    }
    const std::size_t meshes_offset = offset;
    offset += mesh_bytes;

    const bool layout_changed =
        packed_solver_inputs.storage.size() != offset
        || packed_solver_inputs.joints_offset != joints_offset
        || packed_solver_inputs.locators_offset != locators_offset
        || packed_solver_inputs.controllers_offset != controllers_offset
        || packed_solver_inputs.meshes_offset != meshes_offset
        || packed_solver_inputs.joint_ids != joint_ids_
        || packed_solver_inputs.locator_ids != locator_ids_
        || packed_solver_inputs.controller_ids != controller_ids_
        || packed_solver_inputs.mesh_ids != mesh_ids_;
    if (layout_changed) {
        // Any offset/count change invalidates published views into the old
        // packed allocation. Clear the borrowed device state before the
        // storage is resized or rebound.
        clear_computed_joints_device();
        clear_computed_locators_device();
    }

    const orlrig::SolverContext context{
        static_cast<std::int64_t>(joint_ids_.size()),
        static_cast<std::int64_t>(controller_ids_.size()),
        static_cast<std::int64_t>(locator_ids_.size()),
        static_cast<std::int64_t>(mesh_ids_.size()),
        static_cast<std::int64_t>(joints_offset),
        static_cast<std::int64_t>(controllers_offset),
        static_cast<std::int64_t>(locators_offset),
        static_cast<std::int64_t>(meshes_offset)};

    if (layout_changed) {
        packed_solver_inputs.storage.resize(offset);
        packed_solver_inputs.joint_ids = joint_ids_;
        packed_solver_inputs.locator_ids = locator_ids_;
        packed_solver_inputs.controller_ids = controller_ids_;
        packed_solver_inputs.joints_offset = joints_offset;
        packed_solver_inputs.locators_offset = locators_offset;
        packed_solver_inputs.controllers_offset = controllers_offset;
        packed_solver_inputs.meshes_offset = meshes_offset;
        packed_solver_inputs.mesh_ids = mesh_ids_;
        packed_solver_inputs.device_host_joints_snapshot.clear();
        packed_solver_inputs.device_host_locators_snapshot.clear();
    }

    if (packed_solver_inputs.storage.size() < sizeof(orlrig::SolverContext)) {
        return false;
    }

    packed_solver_inputs.dirty_ranges.clear();
    const auto mark_dirty = [&](std::size_t range_offset,
        std::size_t range_bytes) {
        if (range_bytes != 0) {
            packed_solver_inputs.dirty_ranges.push_back({
                range_offset, range_bytes});
        }
    };
    const auto source_bytes = [](
        const exec::OrlBuffer& source) -> const std::byte* {
        return static_cast<const std::byte*>(
            static_cast<const exec::OrlBuffer&>(source).data());
    };
    const auto copy_if_changed = [&](const exec::OrlBuffer& source,
        std::size_t destination_offset, std::size_t element_stride,
        bool preserve_device_state,
        const std::vector<std::byte>& device_host_snapshot) {
        const auto bytes = source.byte_size();
        if (bytes == 0) {
            return false;
        }
        const auto* source_data = source_bytes(source);
        const bool host_matches_device_snapshot =
            preserve_device_state
            && device_host_snapshot.size() == bytes
            && std::memcmp(
                source_data, device_host_snapshot.data(), bytes) == 0;
        if (host_matches_device_snapshot) {
            // The device arena is authoritative for this section. In
            // particular, do not copy the stale host mirror over a solver
            // result merely because another packed section changed.
            return false;
        }
        if (element_stride == 0 || bytes % element_stride != 0) {
            if (std::memcmp(
                    packed_solver_inputs.storage.data() + destination_offset,
                    source_data, bytes) == 0)
            {
                return false;
            }
            std::memcpy(
                packed_solver_inputs.storage.data() + destination_offset,
                source_data, bytes);
            mark_dirty(destination_offset, bytes);
            return true;
        }
        bool changed = false;
        for (std::size_t offset = 0; offset < bytes;
             offset += element_stride)
        {
            if (std::memcmp(
                    packed_solver_inputs.storage.data()
                        + destination_offset + offset,
                    source_data + offset, element_stride) == 0)
            {
                continue;
            }
            std::memcpy(
                packed_solver_inputs.storage.data()
                    + destination_offset + offset,
                source_data + offset, element_stride);
            mark_dirty(destination_offset + offset, element_stride);
            changed = true;
        }
        return changed;
    };

    bool content_changed = layout_changed;
    if (layout_changed
        || std::memcmp(
            packed_solver_inputs.storage.data(), &context,
            sizeof(context)) != 0)
    {
        std::memcpy(
            packed_solver_inputs.storage.data(), &context,
            sizeof(context));
        mark_dirty(0, sizeof(context));
        content_changed = true;
    }

    const bool preserve_joints =
        computed_joints_device_.has_value() && !layout_changed;
    const bool preserve_locators =
        computed_locators_device_.has_value() && !layout_changed;
    const bool joints_changed = copy_if_changed(
        joints_, joints_offset, orlrig::kJointStride, preserve_joints,
        packed_solver_inputs.device_host_joints_snapshot);
    const bool locators_changed = copy_if_changed(
        locators_, locators_offset, orlrig::kLocatorStride, preserve_locators,
        packed_solver_inputs.device_host_locators_snapshot);
    const bool controllers_changed = copy_if_changed(
        controllers_, controllers_offset, orlrig::kMatrixStride, false, {});
    const bool meshes_changed = copy_if_changed(
        mesh_transforms_, meshes_offset, orlrig::kMeshTransformStride,
        false, {});
    content_changed = content_changed
        || joints_changed || locators_changed || controllers_changed
        || meshes_changed;

    if (layout_changed) {
        mark_dirty(joints_offset, joint_bytes);
        mark_dirty(locators_offset, locator_bytes);
        mark_dirty(controllers_offset, controller_bytes);
        mark_dirty(meshes_offset, mesh_bytes);
    }

    if (computed_joints_device_.has_value()) {
        const auto* data = source_bytes(joints_);
        if (joint_bytes != 0) {
            packed_solver_inputs.device_host_joints_snapshot.assign(
                data, data + joint_bytes);
        } else {
            packed_solver_inputs.device_host_joints_snapshot.clear();
        }
    } else {
        packed_solver_inputs.device_host_joints_snapshot.clear();
    }
    if (computed_locators_device_.has_value()) {
        const auto* data = source_bytes(locators_);
        if (locator_bytes != 0) {
            packed_solver_inputs.device_host_locators_snapshot.assign(
                data, data + locator_bytes);
        } else {
            packed_solver_inputs.device_host_locators_snapshot.clear();
        }
    } else {
        packed_solver_inputs.device_host_locators_snapshot.clear();
    }

    if (content_changed) {
        ++packed_solver_inputs.version;
    }
    packed_solver_inputs.ready = true;
    return true;
}

exec::PackedBufferView SceneInputCatalog::packed_view(
    std::size_t offset, std::size_t bytes)
{
    return exec::PackedBufferView{
        packed_solver_inputs.storage.data(),
        packed_solver_inputs.storage.size(),
        offset,
        bytes,
        packed_solver_inputs.version,
        packed_solver_inputs.dirty_ranges};
}

bool SceneInputCatalog::pack_joints() {
    const auto& document = components_.document();
    const std::uint64_t source_revision = combine_revisions(
        document.inventory_revision(),
        document.authoring_input_revision(),
        document.runtime_pose_revision());
    if (packed_joint_source_revision_ == source_revision) {
        return true;
    }
    const auto previous_ids = joint_ids_;
    joint_ids_ = components_.packed_joint_ids();
    packed_joint_ids_ = joint_ids_;
    if (joint_ids_ != previous_ids) {
        ++revision_;
        clear_computed_joints_device();
    }
    const auto packed = components_.packed_joints();
    if (!joints_.resize(packed.size())) {
        return false;
    }
    if (packed.empty()) {
        packed_joint_source_revision_ = source_revision;
        return true;
    }
    const std::size_t bytes = packed.size() * orlrig::kJointStride;
    if (joints_.count() == packed.size()
        && std::memcmp(
            static_cast<const exec::OrlBuffer&>(joints_).data(),
            packed.data(), bytes) == 0)
    {
        packed_joint_source_revision_ = source_revision;
        return true;
    }
    // A host edit supersedes a previously published device result. Do not
    // keep exposing the old device view after repacking the authoritative
    // component store.
    if (computed_joints_device_.has_value()) {
        clear_computed_joints_device();
    }
    std::memcpy(joints_.data(), packed.data(), bytes);
    packed_joint_source_revision_ = source_revision;
    return true;
}

bool SceneInputCatalog::pack_locators() {
    const auto& document = components_.document();
    const std::uint64_t source_revision = combine_revisions(
        document.inventory_revision(),
        document.authoring_input_revision(),
        document.runtime_pose_revision());
    if (packed_locator_source_revision_ == source_revision) {
        return true;
    }
    const auto previous_ids = locator_ids_;
    locator_ids_ = components_.packed_locator_ids();
    if (locator_ids_ != previous_ids) {
        ++revision_;
        clear_computed_locators_device();
    }
    const auto packed = components_.packed_locators();
    if (!locators_.resize(packed.size())) {
        return false;
    }
    std::vector<double> values(
        packed.size() * (orlrig::kLocatorStride / sizeof(double)));
    for (std::size_t index = 0; index < packed.size(); ++index) {
        orlrig::pack_xform(packed[index],
            values.data() + index
                * (orlrig::kLocatorStride / sizeof(double)));
    }
    const std::size_t bytes = values.size() * sizeof(double);
    if (bytes == 0
        || (locators_.count() == packed.size()
            && std::memcmp(
                static_cast<const exec::OrlBuffer&>(locators_).data(),
                values.data(), bytes) == 0))
    {
        packed_locator_source_revision_ = source_revision;
        return true;
    }
    if (computed_locators_device_.has_value()) {
        clear_computed_locators_device();
    }
    std::memcpy(locators_.data(), values.data(), bytes);
    packed_locator_source_revision_ = source_revision;
    return true;
}

bool SceneInputCatalog::pack_controllers() {
    const auto& document = components_.document();
    const std::uint64_t source_revision = combine_revisions(
        document.inventory_revision(),
        document.authoring_input_revision(),
        document.runtime_pose_revision());
    if (packed_controller_source_revision_ == source_revision) {
        return true;
    }
    std::vector<std::pair<std::string, ComponentId>> controllers;
    components_.for_each([&controllers](const Component& component) {
        if (component.kind == ComponentKind::Controller) {
            controllers.emplace_back(component.name, component.id);
        }
    });
    std::sort(controllers.begin(), controllers.end(),
        [](const auto& left, const auto& right) {
            return left.first < right.first;
        });
    const auto previous_ids = controller_ids_;
    controller_ids_.clear();
    controller_ids_.reserve(controllers.size());
    for (const auto& [_, id] : controllers) {
        controller_ids_.push_back(id);
    }
    if (controller_ids_ != previous_ids) {
        ++revision_;
    }

    if (!controllers_.resize(controllers.size())) {
        return false;
    }
    std::vector<double> values(controllers.size() * 16);
    for (std::size_t index = 0; index < controllers.size(); ++index) {
        const auto* controller = components_.controller(controllers[index].second);
        if (controller == nullptr) {
            return false;
        }
        auto resolved = *controller;
        resolved.xform = components_.controller_world_xform(
            controllers[index].second);
        orlrig::pack_xform(resolved, values.data() + index * 16);
    }
    const std::size_t bytes = values.size() * sizeof(double);
    if (bytes == 0
        || (controllers_.count() == controllers.size()
            && std::memcmp(
                static_cast<const exec::OrlBuffer&>(controllers_).data(),
                values.data(), bytes) == 0))
    {
        packed_controller_source_revision_ = source_revision;
        return true;
    }
    std::memcpy(controllers_.data(), values.data(), bytes);
    packed_controller_source_revision_ = source_revision;
    return true;
}

bool SceneInputCatalog::pack_locator(ComponentId id,
    const std::string& binding)
{
    const auto* locator = components_.locator(id);
    if (locator == nullptr) {
        return false;
    }
    auto [found, inserted] = locator_xforms_.try_emplace(
        binding, orlrig::kLocatorOrlType, orlrig::kLocatorStride);
    (void)inserted;
    auto& buffer = found->second;
    if (!buffer.resize(1)) {
        return false;
    }
    orlrig::pack_xform(*locator,
        static_cast<double*>(buffer.data()));
    return true;
}

bool SceneInputCatalog::pack_controller(ComponentId id,
    const std::string& binding)
{
    const auto* controller = components_.controller(id);
    if (controller == nullptr) {
        return false;
    }
    auto [found, inserted] = controller_xforms_.try_emplace(
        binding, orlrig::kMatrixOrlType, orlrig::kMatrixStride);
    (void)inserted;
    auto& buffer = found->second;
    if (!buffer.resize(1)) {
        return false;
    }
    auto resolved = *controller;
    resolved.xform = components_.controller_world_xform(id);
    orlrig::pack_xform(resolved,
        static_cast<double*>(buffer.data()));
    return true;
}

bool SceneInputCatalog::set_error(std::string* error,
    std::string message) const
{
    if (error != nullptr) {
        *error = std::move(message);
    }
    return false;
}

} // namespace ORL
