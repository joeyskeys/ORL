#include "graph_scene_runtime.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <iostream>
#include <limits>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "asset_mgr/drawable_mgr.h"
#include "comps/joint.hpp"
#include "concepts/mesh.h"
#include "orlgraph/graph_schedule.hpp"
#include "orlrig/graph_resources.hpp"
#include "orlrig/handle_registry.hpp"
#include "orl_handle_views.hpp"
#include "runtime_config.hpp"
#include "vk_ins/context.hpp"

#if ORL_USE_QT6
#include <QMessageBox>
#include <QString>
#endif

#include <glm/gtc/matrix_inverse.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec4.hpp>

namespace ORL
{
namespace
{

constexpr std::string_view kBindOperation = "bind";
constexpr std::string_view kCaptureBindRuntime =
    "orlrig.deformer.lbs.capture_bind";
constexpr std::string_view kEvaluateRuntime =
    "orlrig.deformer.lbs.evaluate";

exec::Backend backend_from_config() {
    return runtime_config.device == ComputeDevice::Gpu
        ? exec::Backend::Cuda
        : exec::Backend::Cpu;
}

bool known_type(std::string_view name) {
    return name == "lbs";
}

bool rebuildable_scene_runtime(const orlgraph::NodeDefinition& definition) {
    if (definition.implementation.kind
            != orlgraph::ImplementationKind::Runtime)
    {
        return false;
    }
    const auto& runtime_name = definition.implementation.runtime_name;
    return runtime_name.rfind("orlrig.input.", 0) == 0
        || runtime_name
            == std::string{orlrig::kComputedJointsNodeDefinition};
}

struct FusionAssessment {
    bool eligible = false;
    std::vector<orlgraph::StableId> region_order;
    std::string diagnostic;
};

std::vector<std::vector<orlgraph::StableId>> split_dataflow_groups(
    const orlgraph::GraphModule& graph,
    const std::vector<orlgraph::StableId>& node_ids)
{
    std::map<orlgraph::StableId, orlgraph::StableId> parent;
    for (const auto& id : node_ids) {
        parent.emplace(id, id);
    }
    const auto find_root = [&](auto&& self, const orlgraph::StableId& id)
        -> orlgraph::StableId {
        auto found = parent.find(id);
        if (found == parent.end() || found->second == id) {
            return id;
        }
        found->second = self(self, found->second);
        return found->second;
    };
    const auto unite = [&](const orlgraph::StableId& left,
        const orlgraph::StableId& right) {
        const auto left_root = find_root(find_root, left);
        const auto right_root = find_root(find_root, right);
        if (left_root != right_root) {
            parent[right_root] = left_root;
        }
    };
    for (const auto& connection : graph.connections()) {
        if (connection.source.kind != orlgraph::EndpointKind::NodePort
            || connection.destination.kind
                != orlgraph::EndpointKind::NodePort)
        {
            continue;
        }
        if (parent.contains(connection.source.owner)
            && parent.contains(connection.destination.owner))
        {
            unite(connection.source.owner, connection.destination.owner);
        }
    }

    std::vector<std::vector<orlgraph::StableId>> groups;
    std::map<orlgraph::StableId, std::size_t> group_index;
    for (const auto& id : node_ids) {
        const auto root = find_root(find_root, id);
        const auto found = group_index.find(root);
        if (found == group_index.end()) {
            group_index.emplace(root, groups.size());
            groups.push_back({id});
        } else {
            groups[found->second].push_back(id);
        }
    }
    return groups;
}

FusionAssessment assess_solver_fusion(
    const orlgraph::GraphModule& graph,
    const orlgraph::NodeRegistry& registry,
    const orlrig::EvaluationPlan& plan)
{
    FusionAssessment result;
    if (plan.stateful_evaluation_required) {
        result.diagnostic =
            "evaluation plan contains stateful solver regions";
        return result;
    }
    // Parent propagation is currently a host-side base stage.  A fused
    // launch cannot safely let a solver update a parent and then have a
    // later solver read the child locator without lowering that stage into
    // the same CUDA program.  Keep this case on the segmented correctness
    // path until the hierarchy operation has a device lowering.
    for (const auto& region : plan.regions) {
        bool writes_parent = false;
        for (const auto& parent : plan.transform_children) {
            writes_parent = std::find(
                region.write_joints.begin(),
                region.write_joints.end(),
                orlrig::ComponentId{parent.first})
                != region.write_joints.end()
                || std::find(
                    region.write_locators.begin(),
                    region.write_locators.end(),
                    orlrig::ComponentId{parent.first})
                    != region.write_locators.end();
            if (writes_parent) {
                break;
            }
        }
        if (writes_parent) {
            result.diagnostic =
                "transform hierarchy parent writes require segmented "
                "base propagation";
            return result;
        }
    }

    for (const auto& connection : graph.connections()) {
        if (connection.feedback) {
            result.diagnostic =
                "graph contains feedback; fused execution has no "
                "iteration contract";
            return result;
        }
    }

    for (const auto& [node_id, instance] : graph.nodes()) {
        const auto* definition = registry.find(instance.definition);
        if (definition == nullptr) {
            result.diagnostic =
                "node '" + node_id.value + "' has no definition";
            return result;
        }
        if (definition->implementation.kind
            == orlgraph::ImplementationKind::OrlFunction)
        {
            if (!definition->fusion.has_value()) {
                result.diagnostic =
                    "node '" + node_id.value
                    + "' has no scalar/device fusion contract";
                return result;
            }
            const auto& capability = *definition->fusion;
            if (!capability.scalar_safe || !capability.device_safe) {
                result.diagnostic =
                    "node '" + node_id.value
                    + "' is not scalar/device safe for fusion";
                return result;
            }
            if (capability.stateful || capability.parallel_domain
                || capability.host_adapter || capability.requires_barrier)
            {
                result.diagnostic =
                    "node '" + node_id.value
                    + "' requires a fusion barrier or separate launch";
                return result;
            }
            continue;
        }
        if (definition->operation == "identity"
            || definition->operation == "static_value"
            || rebuildable_scene_runtime(*definition))
        {
            continue;
        }
        result.diagnostic =
            "node '" + node_id.value
            + "' requires a host/runtime execution boundary";
        return result;
    }

    std::set<orlgraph::StableId> seen;
    for (const auto& batch : plan.batches) {
        for (const auto& node_id : batch) {
            if (plan.region(node_id) != nullptr
                && seen.insert(node_id).second)
            {
                result.region_order.push_back(node_id);
            }
        }
    }
    // A plan produced by an older compiler may not have batches populated,
    // so retain its validated order as a compatibility fallback.
    for (const auto& node_id : plan.order) {
        if (plan.region(node_id) != nullptr
            && seen.insert(node_id).second)
        {
            result.region_order.push_back(node_id);
        }
    }
    if (result.region_order.size() != plan.regions.size()) {
        result.diagnostic =
            "evaluation plan does not provide a complete ordered solver "
            "region permutation";
        return result;
    }
    result.eligible = true;
    return result;
}

void print_runner_errors(const std::vector<std::string>& errors) {
    for (const auto& error : errors) {
        std::cerr << "Deformer: " << error << '\n';
    }
}

int vertex_float_offset(const vkkk::Mesh& mesh) {
    int packed = 0;
    for (const auto component : mesh.comps) {
        if (component == vkkk::VERTEX) {
            return packed;
        }
        packed += static_cast<int>(vkkk::comp_sizes[component]);
    }
    return -1;
}

bool extract_mesh(orlrig::MeshData& destination,
    const vkkk::Mesh& source,
    const glm::mat4& model)
{
    const int offset = vertex_float_offset(source);
    if (offset < 0 || source.vbuf == nullptr || source.vcnt == 0) {
        return false;
    }
    destination.positions.resize(source.vcnt);
    destination.model = model;
    for (std::uint32_t vertex = 0; vertex < source.vcnt; ++vertex) {
        const float* source_position =
            source.vbuf + vertex * source.comp_size + offset;
        destination.positions[vertex] = {
            source_position[0], source_position[1], source_position[2]};
    }
    if (source.ibuf != nullptr && source.icnt != 0) {
        destination.indices.assign(source.ibuf, source.ibuf + source.icnt * 3);
    }
    return true;
}

bool write_positions(vkkk::Mesh& mesh,
    const exec::OrlBuffer& positions,
    const glm::mat4& bind_model)
{
    const int offset = vertex_float_offset(mesh);
    if (offset < 0 || mesh.vbuf == nullptr || positions.count() < mesh.vcnt) {
        return false;
    }
    const glm::mat4 to_object = glm::inverse(bind_model);
    const auto* source = static_cast<const double*>(positions.data());
    for (std::uint32_t vertex = 0; vertex < mesh.vcnt; ++vertex) {
        float* destination = mesh.vbuf + vertex * mesh.comp_size + offset;
        const glm::vec4 world{
            static_cast<float>(source[vertex * 4 + 0]),
            static_cast<float>(source[vertex * 4 + 1]),
            static_cast<float>(source[vertex * 4 + 2]),
            1.0f};
        const glm::vec4 local = to_object * world;
        destination[0] = local.x;
        destination[1] = local.y;
        destination[2] = local.z;
    }
    return true;
}

void dump_bind_snapshot(const std::vector<orlviewer::Joint>& joints,
    const exec::OrlBuffer& inverse_binds)
{
    const auto* matrices = static_cast<const double*>(inverse_binds.data());
    std::ofstream output("orl_debug_bind.txt", std::ios::trunc);
    if (!output) {
        std::cerr << "Deformer: could not write orl_debug_bind.txt\n";
        return;
    }
    output << "# joint parent selected tx ty tz cpp_world_xyz inv_row_tx ty tz\n";
    std::cout << "Deformer: bind snapshot\n";
    for (std::size_t index = 0; index < joints.size(); ++index) {
        const auto& joint = joints[index];
        const glm::vec3 world{
            orlviewer::joint_world_matrix(joints,
                static_cast<std::int64_t>(index))[3]};
        double inverse_tx = 0.0;
        double inverse_ty = 0.0;
        double inverse_tz = 0.0;
        if (matrices != nullptr && index < inverse_binds.count()) {
            const auto* matrix = matrices + index * 16;
            inverse_tx = matrix[3];
            inverse_ty = matrix[7];
            inverse_tz = matrix[11];
        }
        output << index << '\t' << joint.parent << '\t' << joint.selected << '\t'
            << joint.translation[0] << '\t' << joint.translation[1] << '\t'
            << joint.translation[2] << '\t' << world.x << '\t' << world.y << '\t'
            << world.z << '\t' << inverse_tx << '\t' << inverse_ty << '\t'
            << inverse_tz << '\n';
    }
    std::cout << "Deformer: wrote orl_debug_bind.txt\n";
}

double max_position_delta(const exec::OrlBuffer& bind,
    const exec::OrlBuffer& posed)
{
    const auto count = std::min(bind.count(), posed.count());
    const auto* first = static_cast<const double*>(bind.data());
    const auto* second = static_cast<const double*>(posed.data());
    if (first == nullptr || second == nullptr || count == 0) {
        return 0.0;
    }
    double maximum = 0.0;
    for (std::size_t vertex = 0; vertex < count; ++vertex) {
        const double dx = first[vertex * 4 + 0] - second[vertex * 4 + 0];
        const double dy = first[vertex * 4 + 1] - second[vertex * 4 + 1];
        const double dz = first[vertex * 4 + 2] - second[vertex * 4 + 2];
        maximum = std::max(maximum, std::sqrt(dx * dx + dy * dy + dz * dz));
    }
    return maximum;
}

void dump_posed(const exec::OrlBuffer& bind,
    const exec::OrlBuffer& posed,
    const vkkk::Mesh& mesh)
{
    const auto count = std::min(bind.count(), posed.count());
    const auto* first = static_cast<const double*>(bind.data());
    const auto* second = static_cast<const double*>(posed.data());
    const int offset = vertex_float_offset(mesh);
    std::ofstream output("orl_debug_posed.txt", std::ios::trunc);
    if (!output || first == nullptr || second == nullptr) {
        std::cerr << "Deformer: could not write orl_debug_posed.txt\n";
        return;
    }
    output << "# vertex\tbind_xyz\tposed_xyz\tcpu_vbuf_xyz\n";
    const std::size_t preview = std::min<std::size_t>(count, 8);
    for (std::size_t vertex = 0; vertex < preview; ++vertex) {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
        if (mesh.vbuf != nullptr && offset >= 0) {
            const float* source = mesh.vbuf + vertex * mesh.comp_size + offset;
            x = source[0];
            y = source[1];
            z = source[2];
        }
        output << vertex << '\t'
            << first[vertex * 4 + 0] << '\t' << first[vertex * 4 + 1] << '\t'
            << first[vertex * 4 + 2] << '\t' << second[vertex * 4 + 0] << '\t'
            << second[vertex * 4 + 1] << '\t' << second[vertex * 4 + 2] << '\t'
            << x << '\t' << y << '\t' << z << '\n';
    }
    std::cout << "Deformer: wrote orl_debug_posed.txt\n";
}

std::string selected_scene_object_name(const Selection& selection) {
    for (const auto& ref : selection.refs()) {
        if (ref.kind == SelectionRef::Kind::SceneObject) {
            return ref.object_name;
        }
    }
    return {};
}

std::string constant_fingerprint(const orlgraph::ConstantValue& value) {
    std::ostringstream stream;
    stream << value.type.canonical_name() << ':' << value.value.index();
    if (const auto* text = std::get_if<std::string>(&value.value)) {
        stream << ':' << *text;
    } else if (const auto* integer = std::get_if<std::int64_t>(
                   &value.value)) {
        stream << ':' << *integer;
    } else if (const auto* floating = std::get_if<double>(&value.value)) {
        stream << ':' << *floating;
    } else if (const auto* boolean = std::get_if<bool>(&value.value)) {
        stream << ':' << (*boolean ? 1 : 0);
    } else if (const auto* floats =
                   std::get_if<std::vector<double>>(&value.value))
    {
        stream << ":[";
        for (std::size_t index = 0; index < floats->size(); ++index) {
            if (index != 0) {
                stream << ',';
            }
            stream << (*floats)[index];
        }
        stream << ']';
    } else if (const auto* integers =
                   std::get_if<std::vector<std::int64_t>>(&value.value))
    {
        stream << ":[";
        for (std::size_t index = 0; index < integers->size(); ++index) {
            if (index != 0) {
                stream << ',';
            }
            stream << (*integers)[index];
        }
        stream << ']';
    }
    return stream.str();
}

std::string runtime_identifier(std::string_view value) {
    std::string result;
    result.reserve(value.size());
    for (const char character : value) {
        result.push_back(
            std::isalnum(static_cast<unsigned char>(character))
                || character == '_'
            ? character : '_');
    }
    return result;
}

orlgraph::StableId segment_transport_input_id(
    const orlgraph::Endpoint& source)
{
    return orlgraph::StableId{
        "__orl_segment_input_" + runtime_identifier(source.owner.value)
        + "_" + runtime_identifier(source.port.value)};
}

orlgraph::StableId segment_transport_output_id(
    const orlgraph::Endpoint& source)
{
    return orlgraph::StableId{
        "__orl_segment_output_" + runtime_identifier(source.owner.value)
        + "_" + runtime_identifier(source.port.value)};
}

} // namespace

GraphSceneRuntime::GraphSceneRuntime(SceneGraphContext& graph_context,
    const Selection& selection, ComponentId deformer_id,
    ComponentId weight_id, std::optional<orlgraph::GraphStage> stage)
    : graph_context_(graph_context)
    , selection_(selection)
    , deformer_id(deformer_id)
    , weight_id(weight_id)
    , stage_(stage)
    , runner_(backend_from_config())
{
    register_runtime_adapters();
}

GraphSceneRuntime::GraphSceneRuntime(GraphSceneRuntime&& other) noexcept
    : graph_context_(other.graph_context_)
    , selection_(other.selection_)
    , deformer_id(other.deformer_id)
    , weight_id(other.weight_id)
    , stage_(std::move(other.stage_))
    , type_name(std::move(other.type_name))
    , runner_(std::move(other.runner_))
    , deformer_runners_(std::move(other.deformer_runners_))
    , deformer_values_(std::move(other.deformer_values_))
    , runtime_adapters_(std::move(other.runtime_adapters_))
    , orl_segments_(std::move(other.orl_segments_))
    , execution_plan_(std::move(other.execution_plan_))
    , planned_graph_revision_(other.planned_graph_revision_)
    , planned_scene_revision_(other.planned_scene_revision_)
    , planned_graph_fingerprint_(other.planned_graph_fingerprint_)
    , planned_evaluation_dependency_revision_(
        other.planned_evaluation_dependency_revision_)
    , planned_backend_(other.planned_backend_)
    , observed_graph_edit_revision_(other.observed_graph_edit_revision_)
    , observed_evaluation_revision_(other.observed_evaluation_revision_)
    , execution_plan_ready_(other.execution_plan_ready_)
    , force_full_rebuild_(other.force_full_rebuild_)
    , graph_active_(other.graph_active_)
    , evaluation_plan_(std::move(other.evaluation_plan_))
    , deformer_execution_plan_(std::move(other.deformer_execution_plan_))
    , active_change_set_(std::move(other.active_change_set_))
    , active_dispatch_(std::move(other.active_dispatch_))
    , active_dispatch_data_(std::move(other.active_dispatch_data_))
    , logged_rest(other.logged_rest)
    , logged_move(other.logged_move)
    , logged_fused_execution(other.logged_fused_execution)
    , reportedPlanError(std::move(other.reportedPlanError))
    , reportedPlanRevision(other.reportedPlanRevision)
    , reportedEvaluationRevision(other.reportedEvaluationRevision)
    , fusion_diagnostic_(std::move(other.fusion_diagnostic_))
    , owns_device_views_(true)
    , device_state_materialized_(other.device_state_materialized_)
    , diagnostics_(other.diagnostics_)
    , mesh_batches_(other.mesh_batches_)
{
    // Device views are borrowed by SceneInputCatalog. The moved-to runtime
    // keeps ownership of the segment allocations; the moved-from feature must
    // not clear those views from its destructor.
    other.owns_device_views_ = false;
}

bool GraphSceneRuntime::materialize_device_state(
    bool disable_cuda, std::string* error)
{
    if (!stage_.has_value()
        || *stage_ != orlgraph::GraphStage::Solver)
    {
        return true;
    }
    // Disabled evaluation is an exit from posing. Device results stay
    // discarded so the edit-mode blueprint is not replaced by the pose.
    const bool exit_pose = disable_cuda
        && runtime_config.evaluation_phase == OrlEvaluationPhase::Disabled;
    if (device_state_materialized_) {
        graph_context_.clear_computed_device_state();
        if (disable_cuda) {
            graph_context_.scene_inputs().set_cuda_evaluation(false);
        }
        if (exit_pose) {
            graph_context_.end_pose_session();
        }
        return true;
    }

    OrlSegment* owner = nullptr;
    for (auto& segment : orl_segments_) {
        if (segment.fused_solver
            && segment.execution.has_value()
            && segment.execution->backend() == exec::Backend::Cuda)
        {
            owner = &segment;
        }
    }

    if (owner != nullptr
        && graph_context_.scene_inputs().cuda_evaluation_enabled()) {
        auto& execution = *owner->execution;
        if (!execution.synchronize()) {
            if (error != nullptr) {
                *error = execution.errors().empty()
                    ? "Unable to synchronize the fused solver"
                    : execution.errors().front();
            }
            return false;
        }

        if (!exit_pose) {
            // Refresh the host-side mapping before flushing. The transform
            // hierarchy preserves the currently published solver outputs, while
            // a user-edited locator is copied into the mapped packed range.
            graph_context_.refresh_scene_inputs();
            if (!graph_context_.scene_inputs()
                    .bind_persistent_packed_arena(execution, error)
                || !execution.flush_persistent_packed_arena())
            {
                if (error != nullptr && error->empty()) {
                    *error = execution.errors().empty()
                        ? "Unable to flush the fused solver packed arena"
                        : execution.errors().front();
                }
                return false;
            }
            if (!execution.synchronize()
                || !execution.readback_persistent_packed_arena())
            {
                if (error != nullptr) {
                    *error = execution.errors().empty()
                        ? "Unable to read back the fused solver packed arena"
                        : execution.errors().front();
                }
                return false;
            }

            if (!graph_context_.commit_scene_writes(true, error)) {
                return false;
            }
            // Rebuild the host staging copy from the newly materialized
            // component state without applying the transform hierarchy a
            // second time.
            graph_context_.scene_inputs().refresh();
        }
    }

    graph_context_.clear_computed_device_state();
    if (disable_cuda) {
        graph_context_.scene_inputs().set_cuda_evaluation(false);
    }
    if (exit_pose) {
        graph_context_.end_pose_session();
    }
    device_state_materialized_ = true;
    return true;
}

GraphSceneRuntime::~GraphSceneRuntime()
{
    // SceneInputCatalog stores borrowed device views. Clear them while this
    // solver runtime still owns the allocations in orl_segments_.
    if (owns_device_views_
        && stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver)
    {
        std::string error;
        if (!materialize_device_state(true, &error)
            && !error.empty())
        {
            std::cerr << "Solver: final device-state materialization failed: "
                      << error << '\n';
        }
        graph_context_.end_pose_session();
        graph_context_.clear_computed_device_state();
    }
}

orlgraph::GraphModule& GraphSceneRuntime::active_graph() {
    return stage_.has_value()
        ? graph_context_.stage_graph(*stage_)
        : graph_context_.graph();
}

const orlgraph::GraphModule& GraphSceneRuntime::active_graph() const {
    return stage_.has_value()
        ? graph_context_.stage_graph(*stage_)
        : graph_context_.graph();
}

bool GraphSceneRuntime::has_active_graph_content() const {
    const auto& graph = active_graph();
    return !graph.nodes().empty()
        || !graph.inputs().empty()
        || !graph.outputs().empty();
}

void GraphSceneRuntime::register_runtime_adapters() {
    runtime_adapters_.emplace(
        std::string{kCaptureBindRuntime},
        &GraphSceneRuntime::execute_lbs_capture_adapter);
    runtime_adapters_.emplace(
        std::string{kEvaluateRuntime},
        &GraphSceneRuntime::execute_lbs_evaluate_adapter);
    runtime_adapters_.emplace(
        std::string{orlrig::kComputedJointsNodeDefinition},
        &GraphSceneRuntime::execute_computed_joints_adapter);
    for (const std::string_view runtime_name : {
             std::string_view{"orlrig.input.find_joint"},
             std::string_view{"orlrig.input.find_locator"},
             std::string_view{"orlrig.input.find_joints_by_name"},
             std::string_view{"orlrig.input.find_mesh"},
             std::string_view{"orlrig.input.find_mesh_handle"}})
    {
        runtime_adapters_.emplace(
            std::string{runtime_name},
            &GraphSceneRuntime::execute_scene_input_adapter);
    }
}

orlrig::LbsRunner& GraphSceneRuntime::deformer_runner(
    const orlgraph::StableId& node_id)
{
    return deformer_runners_.try_emplace(
        node_id, runner_.backend()).first->second;
}

bool GraphSceneRuntime::resolve_deformer_input(
    const orlgraph::NodeInstance& instance,
    const orlgraph::StableId& input_port,
    exec::OrlBuffer& bind_positions,
    exec::OrlBuffer** host_positions,
    std::optional<exec::DeviceBufferView>* device_positions,
    std::string* error)
{
    if (host_positions == nullptr || device_positions == nullptr) {
        if (error != nullptr) {
            *error = "Deformer position output destination is null";
        }
        return false;
    }
    *host_positions = &bind_positions;
    device_positions->reset();

    const auto& graph = active_graph();
    const auto* definition =
        graph_context_.registry().find(instance.definition);
    const auto* input = definition == nullptr
        ? nullptr : definition->input(input_port.value);
    const auto matches_input = [&](const orlgraph::Connection& connection) {
        return connection.destination.kind
                == orlgraph::EndpointKind::NodePort
            && connection.destination.owner == instance.id
            && (connection.destination.port == input_port
                || (input != nullptr
                    && input->name
                        == connection.destination.port.value));
    };

    for (const auto& connection : graph.connections()) {
        if (!matches_input(connection)) {
            continue;
        }
        if (connection.source.kind
            == orlgraph::EndpointKind::GraphInput)
        {
            const auto found_input =
                graph.inputs().find(connection.source.port);
            if (found_input == graph.inputs().end()) {
                if (error != nullptr) {
                    *error = "Deformer graph input '"
                        + connection.source.port.value
                        + "' is unavailable";
                }
                return false;
            }
            exec::GraphInputBinding binding;
            if (!graph_context_.resolve_graph_input(
                    found_input->second, binding, error))
            {
                return false;
            }
            if (binding.device_ptr != 0) {
                *device_positions = exec::DeviceBufferView{
                    binding.device_ptr, binding.bytes};
            }
            if (binding.buffer != nullptr) {
                *host_positions = binding.buffer;
            }
            return true;
        }
        if (connection.source.kind
            != orlgraph::EndpointKind::NodePort)
        {
            continue;
        }
        const auto found = deformer_values_.find(
            orlrig::deformer_value_id(connection.source));
        if (found == deformer_values_.end())
        {
            if (error != nullptr) {
                *error = "Deformer input depends on an output that "
                         "has not been evaluated: '"
                    + connection.source.owner.value + "'";
            }
            return false;
        }
        if (runner_.backend() == exec::Backend::Cuda
            && !found->second.device.has_value())
        {
            if (error != nullptr) {
                *error = "CUDA deformer input from '"
                    + connection.source.owner.value
                    + "' has no published device buffer";
            }
            return false;
        }
        if (found->second.host != nullptr) {
            *host_positions = found->second.host;
        }
        if (found->second.device.has_value()) {
            *device_positions = found->second.device;
        }
        return true;
    }
    return true;
}

void GraphSceneRuntime::publish_deformer_output(
    const orlgraph::StableId& node,
    const orlgraph::StableId& port,
    exec::OrlBuffer* host,
    std::optional<exec::DeviceBufferView> device,
    std::size_t element_count)
{
    deformer_values_[orlrig::deformer_value_id(
        orlgraph::Endpoint::node_port(node, port))] =
        DeformerValueState{
            host, std::move(device), element_count,
            std::nullopt, std::nullopt, std::nullopt};
}

bool GraphSceneRuntime::is_graph_output_source(
    const orlgraph::StableId& node,
    const orlgraph::StableId& port) const
{
    if (!deformer_execution_plan_.has_value()) {
        return false;
    }
    const auto value = deformer_execution_plan_->node_output(node, port);
    if (value == nullptr) {
        return false;
    }
    for (const auto& [_, output_value] :
         deformer_execution_plan_->graph_output_values)
    {
        if (output_value == value->id) {
            return true;
        }
    }
    return false;
}

void GraphSceneRuntime::clear_deformer_value_state()
{
    deformer_values_.clear();
    deformer_runners_.clear();
}

bool GraphSceneRuntime::set_type(std::string_view name) {
    if (!known_type(name)) {
        std::cerr << "Deformer: unknown type '" << name << "'\n";
        return false;
    }
    type_name = std::string{name};
    if (auto* deformer = graph_context_.components().deformer(deformer_id)) {
        deformer->type = type_name;
        deformer->bound = false;
    }
    return true;
}

void GraphSceneRuntime::set_mesh(std::string name) {
    if (auto* deformer = graph_context_.components().deformer(deformer_id)) {
        deformer->mesh_name = std::move(name);
        deformer->bound = false;
    }
}

void GraphSceneRuntime::set_component_ids(
    ComponentId new_deformer_id,
    ComponentId new_weight_id)
{
    // Role IDs may change when a shared project is loaded.
    if (deformer_id == new_deformer_id && weight_id == new_weight_id) {
        return;
    }
    unbind();
    deformer_id = new_deformer_id;
    weight_id = new_weight_id;
}

void GraphSceneRuntime::request_bind()
{
    graph_context_.request_operation(std::string{kBindOperation});
}

void GraphSceneRuntime::request_full_rebuild()
{
    force_full_rebuild_ = true;
    execution_plan_ready_ = false;
}

void GraphSceneRuntime::unbind() {
    if (stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver)
    {
        std::string error;
        if (!materialize_device_state(true, &error)
            && !error.empty())
        {
            std::cerr << "Solver: unbind device-state materialization failed: "
                      << error << '\n';
        }
    }
    while (graph_context_.take_operation(kBindOperation)) {
    }
    if (auto* deformer = graph_context_.components().deformer(deformer_id)) {
        deformer->bound = false;
        deformer->mesh_name.clear();
        deformer->bind_positions.clear();
        deformer->inverse_binds.clear();
        deformer->bind_model = glm::mat4{1.0f};
    }
    execution_plan_ready_ = false;
    execution_plan_.clear();
    graph_context_.clear_computed_device_state();
    orl_segments_.clear();
    clear_deformer_value_state();
    deformer_execution_plan_.reset();
    graph_active_ = false;
    logged_rest = false;
    logged_move = false;
    logged_fused_execution = false;
    reportedPlanError.clear();
    reportedPlanRevision = 0;
    reportedEvaluationRevision = 0;
}

bool GraphSceneRuntime::prepare_coordinate_frame_switch(
    vkkk::Context& context, std::string* error)
{
    // Complete both CUDA and Vulkan work before host mesh/component storage
    // is rewritten. The solver materializer also reads back the packed
    // authoritative joint/locator arena when it is currently device-owned.
    context.wait_idle();
    if (stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver
        && !materialize_device_state(false, error))
    {
        return false;
    }
    // The viewport context wait only covers graphics work. ORL graph and
    // runtime-adapter executions own their CUDA streams, so complete those
    // launches before their allocations and borrowed views are discarded.
    for (auto& segment : orl_segments_) {
        if (!segment.execution.has_value()
            || segment.execution->backend() != exec::Backend::Cuda)
        {
            continue;
        }
        if (!segment.execution->synchronize()) {
            if (error != nullptr) {
                *error = segment.execution->errors().empty()
                    ? "Unable to synchronize an ORL CUDA graph segment"
                    : segment.execution->errors().front();
            }
            return false;
        }
    }
    for (auto& [_, runner] : deformer_runners_) {
        if (runner.backend() != exec::Backend::Cuda) {
            continue;
        }
        const auto status = runner.synchronize();
        if (!status) {
            if (error != nullptr) {
                *error = status.errors.empty()
                    ? "Unable to synchronize a CUDA deformer runner"
                    : status.errors.front();
            }
            return false;
        }
    }
    context.wait_idle();

    graph_context_.clear_computed_device_state();
    execution_plan_ready_ = false;
    execution_plan_.clear();
    deformer_execution_plan_.reset();
    deformer_runners_.clear();
    clear_deformer_value_state();
    orl_segments_.clear();
    evaluation_plan_.reset();
    graph_active_ = false;
    device_state_materialized_ = true;
    logged_rest = false;
    logged_move = false;
    logged_fused_execution = false;
    reportedPlanError.clear();
    reportedPlanRevision = 0;
    reportedEvaluationRevision = 0;
    return true;
}

void GraphSceneRuntime::on_update(vkkk::Context& context) {
    diagnostics_ = {};
    graph_context_.scene_inputs().set_gpu_context(&context);
    const bool solver_stage = stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver;
    if (solver_stage && !runtime_config.evaluate_orl
        && runtime_config.evaluation_phase
            == OrlEvaluationPhase::AwaitingOrder)
    {
        std::string materialize_error;
        if (!materialize_device_state(true, &materialize_error)
            && !materialize_error.empty())
        {
            report_evaluation_failure(
                "Solver: failed to materialize device state: "
                + materialize_error);
        }
        return;
    }
    if (!runtime_config.evaluate_orl
        && (!solver_stage
            || runtime_config.evaluation_phase
                != OrlEvaluationPhase::AwaitingOrder))
    {
        if (solver_stage) {
            runtime_config.evaluation_phase =
                OrlEvaluationPhase::Disabled;
        }
        if (solver_stage) {
            std::string materialize_error;
            if (!materialize_device_state(true, &materialize_error)
                && !materialize_error.empty())
            {
                report_evaluation_failure(
                    "Solver: failed to materialize device state: "
                    + materialize_error);
            }
        } else {
            graph_context_.scene_inputs().set_cuda_evaluation(false);
        }
        return;
    }

    if (solver_stage) {
        graph_context_.begin_pose_session();
        std::string hierarchy_error;
        if (!graph_context_.ensure_hierarchy_plan(&hierarchy_error)) {
            report_compile_error("Solver: " + hierarchy_error);
            runtime_config.evaluate_orl = false;
            runtime_config.evaluation_phase = OrlEvaluationPhase::Disabled;
            std::string materialize_error;
            (void)materialize_device_state(true, &materialize_error);
            return;
        }
    }

    const bool graph_invalidated =
        observed_graph_edit_revision_
            != graph_context_.graph_edit_revision();
    const bool evaluation_requested =
        observed_evaluation_revision_
            != graph_context_.evaluation_revision();
    if (graph_invalidated || evaluation_requested) {
        observed_graph_edit_revision_ =
            graph_context_.graph_edit_revision();
        observed_evaluation_revision_ =
            graph_context_.evaluation_revision();
    }
    if (graph_invalidated) {
        if (solver_stage) {
            std::string materialize_error;
            if (!materialize_device_state(false, &materialize_error)
                && !materialize_error.empty())
            {
                report_evaluation_failure(
                    "Solver: failed to materialize device state before rebuild: "
                    + materialize_error);
            }
        }
        execution_plan_ready_ = false;
        execution_plan_.clear();
        clear_deformer_value_state();
        deformer_execution_plan_.reset();
        if (solver_stage) {
            graph_context_.clear_computed_device_state();
        }
        graph_active_ = true;
    }

    if (solver_stage) {
        if (graph_invalidated || !execution_plan_ready_) {
            runtime_config.evaluation_phase =
                OrlEvaluationPhase::Compiling;
        }
        // Keep the previous computed-joints device view alive when a partial
        // frame has no dirty solver region. A solver execution replaces this
        // view when it actually dispatches.
        const auto& graph = active_graph();
        if (graph.nodes().empty()
            && graph.inputs().empty()
            && graph.outputs().empty())
        {
            graph_context_.clear_computed_device_state();
            graph_active_ = false;
            runtime_config.evaluation_phase =
                OrlEvaluationPhase::Evaluating;
            return;
        }
        std::string input_error;
        if (!graph_context_.components().apply_controller_inputs(
                &input_error))
        {
            std::cerr << "Solver: controller input application failed: "
                      << input_error << '\n';
            runtime_config.evaluate_orl = false;
            runtime_config.evaluation_phase = OrlEvaluationPhase::Disabled;
            graph_active_ = false;
            graph_context_.end_pose_session();
            return;
        }
        if (graph_active_) {
            if (!dispatch_graph(context, false)) {
                graph_active_ = false;
                if (graph_context_.evaluation_plan_status()
                    == orlrig::EvaluationPlanStatus::UnresolvedOrder)
                {
                    std::string materialize_error;
                    (void)materialize_device_state(true, &materialize_error);
                    runtime_config.evaluate_orl = false;
                    runtime_config.evaluation_phase =
                        OrlEvaluationPhase::AwaitingOrder;
                } else {
                    runtime_config.evaluate_orl = false;
                    runtime_config.evaluation_phase =
                        OrlEvaluationPhase::Disabled;
                    std::string materialize_error;
                    (void)materialize_device_state(true, &materialize_error);
                }
            } else {
                runtime_config.evaluation_phase =
                    OrlEvaluationPhase::Evaluating;
            }
        }
        return;
    }

    if (graph_context_.take_operation(kBindOperation)) {
        auto* deformer = graph_context_.components().deformer(deformer_id);
        OrlEvaluationPause pause;
        const bool setup_ok = setup(context);
        pause.resume();
        if (setup_ok) {
            observed_graph_edit_revision_ =
                graph_context_.graph_edit_revision();
            observed_evaluation_revision_ =
                graph_context_.evaluation_revision();
        }
        if (!setup_ok
            || !dispatch_graph(context, true))
        {
            if (deformer != nullptr) {
                deformer->bound = false;
            }
            graph_active_ = false;
        } else {
            graph_active_ = true;
        }
        return;
    }

    if (graph_invalidated && has_lbs_nodes()) {
        auto* deformer = graph_context_.components().deformer(deformer_id);
        if (deformer == nullptr || !deformer->bound) {
            OrlEvaluationPause pause;
            const bool setup_ok = setup(context);
            pause.resume();
            if (setup_ok) {
                observed_graph_edit_revision_ =
                    graph_context_.graph_edit_revision();
                observed_evaluation_revision_ =
                    graph_context_.evaluation_revision();
            }
            if (!setup_ok
                || !dispatch_graph(context, true))
            {
                if (deformer != nullptr) {
                    deformer->bound = false;
                }
                graph_active_ = false;
            } else {
                graph_active_ = true;
            }
            return;
        }
    }

    const auto* deformer = graph_context_.components().deformer(deformer_id);
    const bool should_evaluate = graph_active_
        || (deformer != nullptr && deformer->bound);
    if (should_evaluate && !dispatch_graph(context, false))
    {
        graph_active_ = false;
        if (auto* active_deformer =
                graph_context_.components().deformer(deformer_id)) {
            active_deformer->bound = false;
        }
    }
}

bool GraphSceneRuntime::prepare_lbs_inputs(std::string* error)
{
    const std::string object_name = selected_scene_object_name(selection_);
    const auto* weight = graph_context_.components().weight(weight_id);
    const auto* weight_meta = graph_context_.components().find(weight_id);
    if (object_name.empty()) {
        if (error != nullptr) {
            *error = "No scene object is selected for the graph";
        }
        return false;
    }
    if (weight == nullptr || weight_meta == nullptr
        || weight->weights.count() == 0)
    {
        if (error != nullptr) {
            *error = "The graph has no populated weight input";
        }
        return false;
    }

    graph_context_.synchronize_scene_inputs();
    graph_context_.clear_input_mappings();
    if (!graph_context_.map_input_by_binding(
            "bind_positions",
            orlrig::scene_mesh_positions_binding(object_name), error)
        || !graph_context_.map_input_by_binding(
            "weights",
            orlrig::scene_weight_buffer_binding(weight_meta->name), error))
    {
        return false;
    }

    // The CUDA deformer setup must resolve the mapped mesh positions through
    // the uploaded GPU vertex resource. Do this before validating graph
    // inputs; otherwise a released DrawableMgr mesh would be mistaken for a
    // missing bind-pose input during the initial bind.
    const bool cuda = runner_.backend() == exec::Backend::Cuda;
    graph_context_.scene_inputs().set_cuda_evaluation(cuda);
    if (cuda && !graph_context_.scene_inputs().ensure_cuda_inputs()) {
        if (error != nullptr) {
            *error = "Unable to prepare CUDA mesh inputs for bind";
        }
        return false;
    }

    for (const auto& [_, input] : active_graph().inputs()) {
        exec::GraphInputBinding binding;
        if (!graph_context_.resolve_graph_input(input, binding, error)) {
            return false;
        }
    }
    return true;
}

bool GraphSceneRuntime::ensure_lbs_graph()
{
    if (stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver) {
        return true;
    }
    const auto& graph = active_graph();
    if (!graph.nodes().empty()
        || !graph.inputs().empty()
        || !graph.outputs().empty())
    {
        return true;
    }

    // Keep the editor blank on startup, but make the first bind request
    // useful without requiring users to manually rebuild the standard LBS
    // pipeline before they can inspect or save it.
    auto lbs_graph = orlrig::make_lbs_graph();
    if (graph_context_.has_stage_graphs()) {
        auto solver_graph = graph_context_.stage_graph(
            orlgraph::GraphStage::Solver);
        graph_context_.set_stage_graphs(
            std::move(solver_graph),
            std::move(lbs_graph.module),
            std::move(lbs_graph.registry));
    } else {
        graph_context_.set_graph(
            std::move(lbs_graph.module), std::move(lbs_graph.registry));
    }
    return true;
}

bool GraphSceneRuntime::has_lbs_nodes() const
{
    for (const auto& [_, instance] : active_graph().nodes()) {
        const auto* definition =
            graph_context_.registry().find(instance.definition);
        if (definition == nullptr) {
            continue;
        }
        const auto runtime_name = definition->implementation.runtime_name;
        if (runtime_name == kCaptureBindRuntime
            || runtime_name == kEvaluateRuntime)
        {
            return true;
        }
    }
    return false;
}

bool GraphSceneRuntime::has_orl_nodes() const
{
    for (const auto& [_, instance] : active_graph().nodes()) {
        const auto* definition =
            graph_context_.registry().find(instance.definition);
        if (definition != nullptr
            && definition->implementation.kind
                == orlgraph::ImplementationKind::OrlFunction)
        {
            return true;
        }
    }
    return false;
}

bool GraphSceneRuntime::setup(vkkk::Context& context) {
    if (!ensure_lbs_graph()) {
        return false;
    }
    if (!has_lbs_nodes()) {
        graph_context_.synchronize_scene_inputs();
        return true;
    }

    auto* deformer = graph_context_.components().deformer(deformer_id);
    const auto* weight = graph_context_.components().weight(weight_id);
    if (deformer == nullptr || weight == nullptr) {
        std::cerr << "Deformer: missing deformer or weight component\n";
        return false;
    }
    std::string error;
    if (!prepare_lbs_inputs(&error)) {
        std::cerr << "Deformer: graph input setup failed: " << error << '\n';
        return false;
    }

    std::string mesh_name = selection_.selected_mesh_name();
    if (mesh_name.empty()) {
        mesh_name = deformer->mesh_name;
    }
    if (mesh_name.empty() || !selection_.has_selected_joint()) {
        std::cerr << "Deformer: select a mesh and joints first\n";
        return false;
    }
    auto& scene = graph_context_.scene();
    if (scene.drawable_mgr == nullptr) {
        std::cerr << "Deformer: no mesh loaded\n";
        return false;
    }
    const auto* mesh = scene.drawable_mgr->find_mesh(mesh_name);
    if (mesh == nullptr) {
        std::cerr << "Deformer: mesh '" << mesh_name << "' not found\n";
        return false;
    }
    const auto packed = graph_context_.components().packed_joints();
    if (packed.empty()) {
        std::cerr << "Deformer: no joints\n";
        return false;
    }
    if (weight->weights.count() == 0) {
        std::cerr << "Deformer: skipped, auto-weight did not fill weight buffers\n";
        return false;
    }
    if (mesh_batches_ != nullptr) {
        // Rigging writes the original mesh buffers, so this mesh has to
        // leave the load-time batch before deformer setup continues.
        mesh_batches_->break_mesh(mesh_name);
    }
    if (runner_.backend() == exec::Backend::Cuda
        && !context.make_mesh_deformable(mesh_name, *mesh))
    {
        std::cerr << "Deformer: failed to create rest/draw GPU buffers for '"
            << mesh_name << "'\n";
        return false;
    }

    deformer->mesh_name = mesh_name;
    deformer->type = type_name;
    logged_rest = false;
    logged_move = false;

    // Keep the graph's scene mapping authoritative while the runner consumes
    // the same packed scene data through its existing ABI.
    std::cout << "Deformer: graph bind request for '" << mesh_name << "' "
        << mesh->vcnt << " verts, " << packed.size() << " joints\n";
    return true;
}

bool GraphSceneRuntime::dispatch_graph(vkkk::Context& context, bool capture)
{
    // The catalog is built when eval mode is entered. During posing this
    // updates only changed values and packed dirty ranges; clean ticks do not
    // refresh scene descriptors or graph inputs.
    graph_context_.synchronize_scene_input_values();
    const bool solver_stage = stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver;
    if (solver_stage) {
        active_change_set_ = graph_context_.take_change_set();
        diagnostics_.dirty_joint_count =
            active_change_set_.joints.size();
        diagnostics_.dirty_controller_count =
            active_change_set_.controllers.size();
        diagnostics_.dirty_locator_count =
            active_change_set_.locators.size();
        diagnostics_.dirty_mesh_object_count =
            active_change_set_.scene_objects.size();
        if (!capture && execution_plan_ready_
            && evaluation_plan_ != nullptr
            && !evaluation_plan_->stateful_evaluation_required
            && active_change_set_.empty())
        {
            diagnostics_.segment_count = orl_segments_.size();
            diagnostics_.clean_fast_path = true;
            return true;
        }
        std::string transaction_error;
        if (!graph_context_.ensure_stage_transaction_plan(
                &transaction_error))
        {
            report_compile_error(
                "Solver: stage transaction: " + transaction_error);
            return false;
        }
        std::string evaluation_error;
        if (!graph_context_.ensure_evaluation_plan(
                orlgraph::GraphStage::Solver, &evaluation_error))
        {
            report_compile_error(
                "Solver: evaluation plan: " + evaluation_error);
            return false;
        }
        evaluation_plan_ = graph_context_.evaluation_plan();
        orlrig::DirtyInputs dirty;
        const bool has_categorized_pose_change =
            !active_change_set_.joints.empty()
            || !active_change_set_.controllers.empty()
            || !active_change_set_.locators.empty()
            || !active_change_set_.scene_objects.empty();
        // A pose revision without a stable component category is still a
        // mutation. Do not let it fall through to DirtyInputs::empty() and
        // the clean fast path; use the conservative full dispatch fallback.
        dirty.full_evaluation = active_change_set_.full_evaluation
            || active_change_set_.plan_invalidated
            || (active_change_set_.pose_revision != 0
                && !has_categorized_pose_change);
        dirty.joints = active_change_set_.joints;
        dirty.controllers = active_change_set_.controllers;
        dirty.locators = active_change_set_.locators;
        dirty.mesh_objects = active_change_set_.scene_objects;
        if (evaluation_plan_ != nullptr
            && graph_context_.computed_locators_device().has_value())
        {
            const auto parent_dirty = [&](
                const std::vector<ComponentId>& ids,
                orlrig::TransformNodeKind kind) {
                return std::any_of(
                    ids.begin(), ids.end(),
                    [&](ComponentId id) {
                        return evaluation_plan_->mixed_transform_children
                            .contains(orlrig::TransformNodeKey{
                                kind, id.value});
                    });
            };
            if (parent_dirty(
                    dirty.joints, orlrig::TransformNodeKind::Joint)
                || parent_dirty(
                    dirty.locators, orlrig::TransformNodeKind::Locator))
            {
                // The previous frame's locator view is final output. A
                // changed parent invalidates that view; materialize the new
                // hierarchy base before the next solver dispatch.
                graph_context_.clear_computed_locators_device();
                std::string hierarchy_error;
                (void)graph_context_.apply_transform_hierarchy(
                    &hierarchy_error);
                (void)graph_context_.scene_inputs().refresh_pose_values();
            }
        }
        if (evaluation_plan_ == nullptr) {
            active_dispatch_ = {};
        } else if (runner_.backend() == exec::Backend::Cuda) {
            active_dispatch_ = orlrig::build_cuda_dispatch_plan(
                *evaluation_plan_, dirty);
        } else {
            active_dispatch_ = orlrig::build_dynamic_dispatch_plan(
                *evaluation_plan_, dirty);
        }
        active_dispatch_data_ =
            orlrig::pack_dynamic_dispatch_plan(active_dispatch_);
        diagnostics_.segment_count = orl_segments_.size();
        diagnostics_.full_evaluation = active_dispatch_.full_evaluation;
        diagnostics_.dispatch_region_count =
            active_dispatch_.region_indices.size();
        if (!capture && execution_plan_ready_
            && active_dispatch_.region_indices.empty())
        {
            // A clean evaluation tick preserves the previously published
            // host/device outputs. Validation and execution artifacts are
            // structural and therefore need no per-frame work.
            diagnostics_.clean_fast_path = true;
            return true;
        }
    }
    const auto validation = stage_.has_value()
        ? graph_context_.validate(*stage_)
        : graph_context_.validate();
    const char* label = stage_.has_value()
            && *stage_ == orlgraph::GraphStage::Solver
        ? "Solver" : "Deformer";
    if (!validation.ok()) {
        std::ostringstream message;
        for (const auto& diagnostic : validation.diagnostics) {
            message << label << ": graph validation: "
                    << diagnostic.message << '\n';
        }
        for (const auto& error : validation.schedule.errors) {
            message << label << ": graph schedule: " << error << '\n';
        }
        report_compile_error(message.str());
        return false;
    }

    if (!stage_.has_value()
        || *stage_ != orlgraph::GraphStage::Solver)
    {
        const auto deformer_plan =
            orlrig::compile_deformer_execution_plan(
            active_graph(), graph_context_.registry());
        if (!deformer_plan) {
            std::ostringstream message;
            message << label << ": deformer execution plan: ";
            for (std::size_t index = 0;
                 index < deformer_plan.errors.size(); ++index)
            {
                if (index != 0) {
                    message << "; ";
                }
                message << deformer_plan.errors[index];
            }
            report_compile_error(message.str());
            return false;
        }
        deformer_execution_plan_ = std::move(*deformer_plan.plan);
        deformer_execution_plan_->graph_revision =
            graph_context_.graph_revision();
        std::string transaction_error;
        if (!graph_context_.ensure_stage_transaction_plan(
                &transaction_error))
        {
            report_compile_error(std::string{label}
                + ": stage transaction: " + transaction_error);
            return false;
        }
    } else {
        deformer_execution_plan_.reset();
    }

    std::string plan_error;
    if (!ensure_execution_plan(validation, &plan_error)) {
        report_compile_error(std::string{label}
            + ": graph execution plan failed: " + plan_error);
        return false;
    }
    diagnostics_.segment_count = orl_segments_.size();

    bool saw_capture = false;
    bool saw_evaluate = false;
    for (const auto& step : execution_plan_) {
        if (step.kind == ExecutionStep::Kind::OrlSegment) {
            if (!execute_orl_segment(context, step.index)) {
                return false;
            }
            continue;
        }

        const auto* instance = active_graph().node(step.node_id);
        if (instance == nullptr) {
            report_evaluation_failure(
                std::string{label}
                + ": graph runtime node is unavailable");
            return false;
        }
        if (!execute_runtime_node(context, *instance, capture)) {
            report_evaluation_failure(
                std::string{label}
                + ": graph runtime node '" + instance->name
                + "' failed");
            return false;
        }
        const auto* definition =
            graph_context_.registry().find(instance->definition);
        if (definition != nullptr) {
            saw_capture = saw_capture
                || definition->implementation.runtime_name == kCaptureBindRuntime;
            saw_evaluate = saw_evaluate
                || definition->implementation.runtime_name == kEvaluateRuntime;
        }
    }
    if ((!stage_.has_value()
            || *stage_ != orlgraph::GraphStage::Solver)
        && has_lbs_nodes()
        && ((capture && !saw_capture) || !saw_evaluate)) {
        std::cerr << "Deformer: active graph does not contain the required "
                     "LBS capture/deform nodes\n";
        report_evaluation_failure(
            "Deformer: active graph does not contain the required "
            "LBS capture/deform nodes");
        return false;
    }
    reportedPlanError.clear();
    reportedPlanRevision = 0;
    reportedEvaluationRevision = 0;
    return true;
}

void GraphSceneRuntime::report_compile_error(const std::string& message)
{
    std::cerr << message << '\n';
    const std::size_t graph_revision =
        graph_context_.graph_edit_revision();
    const std::size_t evaluation_revision =
        graph_context_.evaluation_revision();
    if (message == reportedPlanError
        && graph_revision == reportedPlanRevision
        && evaluation_revision == reportedEvaluationRevision)
    {
        return;
    }
    reportedPlanError = message;
    reportedPlanRevision = graph_revision;
    reportedEvaluationRevision = evaluation_revision;
#if ORL_USE_QT6
    QMessageBox::warning(nullptr, QStringLiteral("ORL evaluation"),
        QString::fromStdString(message));
#endif
}

void GraphSceneRuntime::report_evaluation_failure(
    const std::string& message)
{
    std::cerr << message << '\n';
#if ORL_USE_QT6
    QMessageBox::warning(nullptr, QStringLiteral("ORL evaluation failed"),
        QString::fromStdString(message));
#endif
}

bool GraphSceneRuntime::resolve_scene_input_node(
    const orlgraph::NodeDefinition& definition,
    const orlgraph::NodeInstance& instance)
{
    const std::string_view runtime_name =
        definition.implementation.runtime_name;
    graph_context_.synchronize_scene_input_values();

    if (runtime_name
            == std::string{orlrig::kComputedJointsNodeDefinition})
    {
        exec::GraphInputBinding resolved;
        std::string error;
        if (!graph_context_.scene_inputs().resolve_binding(
                orlrig::kComputedJointsBinding, resolved, &error))
        {
            std::cerr << "Deformer: scene input node resolution failed: "
                << error << '\n';
            return false;
        }
        return true;
    }

    if (runtime_name == "orlrig.input.find_joints_by_name") {
        const auto parameter =
            instance.parameter_values.find("name_regex");
        const auto* regex = parameter == instance.parameter_values.end()
            ? nullptr
            : std::get_if<std::string>(&parameter->second.value);
        if (regex == nullptr) {
            std::cerr << "Deformer: scene joint collection node '"
                << instance.name << "' has no regular expression\n";
            return false;
        }
        orlgraph::InterfacePort port;
        port.id = orlgraph::StableId{
            "find_" + instance.name + "_joints"};
        port.name = port.id.value;
        port.type = orlgraph::LogicalType::buffer(
            orlgraph::LogicalType::handle("orlrig::joint_handle"));
        port.domain = orlgraph::Domain::joint();
        port.shape = orlgraph::Shape::one("joint_handle_count");
        port.binding = orlrig::scene_joint_handles_by_name_binding(*regex);
        port.semantic = "scene.joint.handles";
        exec::GraphInputBinding resolved;
        std::string error;
        if (!graph_context_.scene_inputs().resolve(
                port, resolved, &error))
        {
            std::cerr << "Deformer: scene joint collection node '"
                << instance.name << "' failed: " << error << '\n';
            return false;
        }
        return true;
    }

    SceneElementKind element_kind;
    const std::string_view element_name = runtime_name.substr(
        std::string_view{"orlrig.input.find_"}.size());
    if (element_name == "joint") {
        element_kind = SceneElementKind::Joint;
    } else if (element_name == "locator") {
        element_kind = SceneElementKind::Locator;
    } else if (element_name == "mesh"
        || element_name == "mesh_handle")
    {
        element_kind = SceneElementKind::Mesh;
    } else {
        return false;
    }

    const auto parameter = instance.parameter_values.find("name");
    const auto* name = parameter == instance.parameter_values.end()
        ? nullptr
        : std::get_if<std::string>(&parameter->second.value);
    if (name == nullptr || name->empty()) {
        std::cerr << "Deformer: scene find node '" << instance.name
            << "' has no selected element\n";
        return false;
    }
    if (element_name == "mesh_handle") {
        const auto* object = graph_context_.components().document()
            .scene().find_object(*name);
        if (object == nullptr) {
            std::cerr << "Deformer: scene find node '" << instance.name
                << "' cannot resolve mesh object '" << *name << "'\n";
            return false;
        }
        if (!object->solver_participates) {
            std::cerr << "Deformer: mesh object '" << *name
                << "' is excluded from solver participation\n";
            return false;
        }
        return true;
    }
    if (!graph_context_.scene_inputs().resolve_element_handle(
            element_kind, *name).has_value())
    {
        std::cerr << "Deformer: scene find node '" << instance.name
            << "' cannot resolve '" << *name << "'\n";
        return false;
    }
    return true;
}

std::size_t GraphSceneRuntime::graph_fingerprint() const
{
    std::ostringstream stream;
    const auto& graph = active_graph();
    stream << graph.module_id;
    for (const auto& [id, node] : graph.nodes()) {
        stream << "|node:" << id.value << ':' << node.definition.value
               << ':' << node.name;
        if (node.execution_order.has_value()) {
            stream << ":execution_order=" << *node.execution_order;
        }
        for (const auto& [name, value] : node.parameter_values) {
            stream << "|param:" << name << '=' << constant_fingerprint(value);
        }
    }
    for (const auto& connection : graph.connections()) {
        stream << "|connection:" << static_cast<int>(connection.source.kind)
               << ':' << connection.source.owner.value << ':'
               << connection.source.port.value << "->"
               << static_cast<int>(connection.destination.kind) << ':'
               << connection.destination.owner.value << ':'
               << connection.destination.port.value << ':'
               << connection.conversion << ':'
               << (connection.feedback ? 1 : 0);
        stream << ':' << (connection.sequence ? 1 : 0);
    }
    for (const auto& [id, input] : graph.inputs()) {
        stream << "|input:" << id.value << ':' << input.name << ':'
               << static_cast<int>(input.type.kind) << ':'
               << input.type.canonical_name() << ':'
               << input.binding << ':' << input.semantic << ':'
               << input.coordinate_space;
    }
    for (const auto& [id, output] : graph.outputs()) {
        stream << "|output:" << id.value << ':' << output.name << ':'
               << static_cast<int>(output.type.kind) << ':'
               << output.type.canonical_name() << ':'
               << output.binding << ':' << output.semantic << ':'
               << output.coordinate_space;
    }
    return std::hash<std::string>{}(stream.str());
}

std::string GraphSceneRuntime::runtime_output_key(
    const orlgraph::StableId& node, const orlgraph::StableId& port) const
{
    return node.value + ":" + port.value;
}

bool GraphSceneRuntime::add_scene_execution_input(
    orlgraph::GraphModule& module,
    std::string_view binding,
    std::string_view name,
    const orlgraph::LogicalType& element_type,
    const orlgraph::Domain& domain,
    const orlgraph::Shape& shape,
    std::string_view semantic,
    std::string_view coordinate_space,
    std::string* expression,
    std::string* error,
    bool buffer_type,
    bool scalar_value)
{
    if (expression == nullptr) {
        if (error != nullptr) {
            *error = "Scene execution input expression destination is null";
        }
        return false;
    }

    const bool scalar_handle =
        element_type.is_handle() && !buffer_type && !scalar_value;
    const auto expected_type = scalar_value
        ? element_type
        : scalar_handle
            ? element_type
            : orlgraph::LogicalType::buffer(element_type);
    const bool require_exact_binding = scalar_handle
        || ((binding.rfind("scene.rig.controller.", 0) == 0
                || binding.rfind("scene.rig.locator.", 0) == 0)
            && binding.ends_with(".xform"));
    for (const auto& [id, input] : module.inputs()) {
        if (input.binding != binding
            && (require_exact_binding
                || binding.rfind("scene.rig.joints.by_name.", 0) == 0
                || semantic.empty()
                || input.semantic != semantic))
        {
            continue;
        }
        if (input.type != expected_type
            || input.domain != domain
            || input.shape != shape)
        {
            if (error != nullptr) {
                *error = "Scene execution input '" + std::string{binding}
                    + "' has incompatible graph metadata";
            }
            return false;
        }
        if (input.binding != binding
            && active_graph().input(id) != nullptr)
        {
            if (!graph_context_.map_input(
                    id, orlgraph::StableId{std::string{binding}}, error))
            {
                return false;
            }
        }
        *expression = runtime_identifier(
            input.name.empty() ? id.value : input.name);
        if (expression->empty()
            || std::isdigit(static_cast<unsigned char>((*expression)[0])))
        {
            expression->insert(expression->begin(), '_');
        }
        return true;
    }

    std::string base = "__orl_runtime_"
        + runtime_identifier(name) + "_"
        + runtime_identifier(binding);
    std::string id_value = base;
    for (std::size_t suffix = 1;
         module.input(orlgraph::StableId{id_value}) != nullptr; ++suffix)
    {
        id_value = base + "_" + std::to_string(suffix);
    }

    orlgraph::InterfacePort input;
    input.id = orlgraph::StableId{id_value};
    input.name = id_value;
    input.direction = orlgraph::PortDirection::Input;
    input.type = expected_type;
    input.domain = domain;
    input.shape = shape;
    input.required = true;
    input.binding = std::string{binding};
    input.semantic = std::string{semantic};
    input.coordinate_space = std::string{coordinate_space};
    if (!module.add_input(input, error)) {
        return false;
    }
    *expression = input.name;
    return true;
}

bool GraphSceneRuntime::prepare_runtime_output_expressions(
    orlgraph::GraphModule& module,
    const std::set<orlgraph::StableId>& node_ids,
    std::map<std::string, std::string>* expressions,
    std::string* error)
{
    if (expressions == nullptr) {
        if (error != nullptr) {
            *error = "Runtime output expression destination is null";
        }
        return false;
    }

    const auto element_name = [](const orlgraph::NodeInstance& instance)
        -> const std::string* {
        const auto found = instance.parameter_values.find("name");
        if (found == instance.parameter_values.end()) {
            return nullptr;
        }
        return std::get_if<std::string>(&found->second.value);
    };
    const auto fail = [error](std::string message) {
        if (error != nullptr) {
            *error = std::move(message);
        }
        return false;
    };

    const auto& source_graph = active_graph();
    for (const auto& node_id : node_ids) {
        const auto* instance = source_graph.node(node_id);
        const auto* definition = instance == nullptr
            ? nullptr : graph_context_.registry().find(instance->definition);
        if (instance == nullptr || definition == nullptr
            || definition->implementation.kind
                != orlgraph::ImplementationKind::Runtime)
        {
            continue;
        }

        const auto runtime_name = definition->implementation.runtime_name;
        for (const auto& output : definition->outputs) {
            std::string output_expression;
            if (runtime_name
                    == std::string{orlrig::kComputedJointsNodeDefinition}
                && output.name == "joints")
            {
                if (!add_scene_execution_input(
                        module, orlrig::kComputedJointsBinding,
                        "computed_joints",
                        orlgraph::LogicalType::struct_type("Joint"),
                        orlgraph::Domain::joint(),
                        orlgraph::Shape::one("joint_count"),
                        "joints", "world", &output_expression, error))
                {
                    return false;
                }
            } else if (runtime_name
                == "orlrig.input.find_joints_by_name")
            {
                const auto parameter =
                    instance->parameter_values.find("name_regex");
                const auto* regex = parameter
                    == instance->parameter_values.end()
                    ? nullptr
                    : std::get_if<std::string>(&parameter->second.value);
                if (regex == nullptr) {
                    return fail("Scene joint collection node '"
                        + instance->name + "' has no regular expression");
                }
                if (output.name == "joints") {
                    const auto binding =
                        orlrig::scene_joint_handles_by_name_binding(*regex);
                    if (!add_scene_execution_input(
                            module, binding,
                            "find_" + instance->name + "_joints",
                            orlgraph::LogicalType::handle(
                                "orlrig::joint_handle"),
                            orlgraph::Domain::joint(),
                            output.shape,
                            "scene.joint.handles", {},
                            &output_expression, error, true))
                    {
                        return false;
                    }
                } else if (output.name == "count") {
                    const auto binding =
                        orlrig::scene_joint_handle_collection_count_binding(
                            *regex);
                    if (!add_scene_execution_input(
                            module, binding,
                            "find_" + instance->name + "_count",
                            orlgraph::LogicalType::int64(),
                            orlgraph::Domain::constant(),
                            orlgraph::Shape::scalar(),
                            "scene.joint.handle_count", {},
                            &output_expression, error, false, true))
                    {
                        return false;
                    }
                }
            } else if (runtime_name == "orlrig.input.find_joint"
                || runtime_name == "orlrig.input.find_locator"
                || runtime_name == "orlrig.input.find_mesh"
                || runtime_name == "orlrig.input.find_mesh_handle")
            {
                const auto* name = element_name(*instance);
                if (name == nullptr || name->empty()) {
                    return fail("Scene find node '" + instance->name
                        + "' has no selected element");
                }

                const std::string_view element_name = runtime_name.substr(
                    std::string_view{"orlrig.input.find_"}.size());
                SceneElementKind kind = SceneElementKind::Mesh;
                const auto* handle_output = definition->output("handle");
                if (handle_output != nullptr
                    && handle_output->type.is_handle()
                    && handle_output->type.name
                        == "orlrig::joint_handle")
                {
                    kind = SceneElementKind::Joint;
                } else if (handle_output != nullptr
                    && handle_output->type.is_handle()
                    && handle_output->type.name
                        == "orlrig::locator_handle")
                {
                    kind = SceneElementKind::Locator;
                } else if (handle_output != nullptr
                    && handle_output->type.is_handle()
                    && handle_output->type.name
                        == "orlrig::mesh_handle")
                {
                    kind = SceneElementKind::Mesh;
                } else if (element_name == "joint") {
                    kind = SceneElementKind::Joint;
                } else if (element_name == "locator") {
                    kind = SceneElementKind::Locator;
                }

                if (output.name == "handle") {
                    const bool typed_mesh =
                        kind == SceneElementKind::Mesh
                        && handle_output != nullptr
                        && handle_output->type.is_handle()
                        && handle_output->type.name
                            == "orlrig::mesh_handle";
                    if (kind != SceneElementKind::Mesh || typed_mesh) {
                        const std::string binding =
                            kind == SceneElementKind::Joint
                            ? scene_joint_handle_binding(*name)
                            : kind == SceneElementKind::Locator
                                ? scene_locator_handle_binding(*name)
                                : scene_mesh_handle_binding(*name);
                        const auto handle_type =
                            kind == SceneElementKind::Joint
                            ? orlgraph::LogicalType::handle(
                                "orlrig::joint_handle")
                            : kind == SceneElementKind::Locator
                                ? orlgraph::LogicalType::handle(
                                    "orlrig::locator_handle")
                                : orlgraph::LogicalType::handle(
                                    "orlrig::mesh_handle");
                        if (!add_scene_execution_input(
                                module, binding,
                                "find_" + instance->name + "_handle",
                                handle_type, orlgraph::Domain::rig(),
                                orlgraph::Shape::scalar(),
                                kind == SceneElementKind::Joint
                                    ? "scene.joint.handle"
                                    : kind == SceneElementKind::Locator
                                        ? "scene.locator.handle"
                                        : "scene.mesh.handle",
                                {}, &output_expression, error))
                        {
                            return false;
                        }
                        (*expressions)[runtime_output_key(
                            instance->id, output.id)] =
                            std::move(output_expression);
                        continue;
                    }
                    const auto handle =
                        graph_context_.scene_inputs().resolve_element_handle(
                            kind, *name);
                    if (!handle.has_value()) {
                        return fail("Scene find node '" + instance->name
                            + "' cannot resolve '" + *name + "'");
                    }
                    output_expression = std::to_string(*handle);
                }
            }

            if (!output_expression.empty()) {
                (*expressions)[runtime_output_key(
                    instance->id, output.id)] = std::move(output_expression);
            }
        }
    }
    return true;
}

bool GraphSceneRuntime::add_segment_connection(
    const orlgraph::GraphModule& source,
    OrlSegment& destination,
    const orlgraph::Connection& connection,
    const std::set<orlgraph::StableId>& node_ids,
    std::string* error)
{
    if (connection.sequence) {
        return true;
    }
    if (connection.destination.kind
            != orlgraph::EndpointKind::NodePort
        || node_ids.find(connection.destination.owner) == node_ids.end())
    {
        return true;
    }

    orlgraph::Connection segment_connection = connection;
    if (connection.source.kind == orlgraph::EndpointKind::GraphInput) {
        const auto* input = source.input(connection.source.owner);
        if (input == nullptr) {
            if (error != nullptr) {
                *error = "Graph segment references an unknown graph input";
            }
            return false;
        }
        if (destination.graph.input(input->id) == nullptr
            && !destination.graph.add_input(*input, error))
        {
            return false;
        }
        destination.input_sources[input->id] = connection.source;
    } else if (connection.source.kind
        == orlgraph::EndpointKind::NodePort)
    {
        if (node_ids.find(connection.source.owner) == node_ids.end()) {
            const auto* source_node =
                source.node(connection.source.owner);
            const auto* source_definition = source_node == nullptr
                ? nullptr
                : graph_context_.registry().find(source_node->definition);
            const orlgraph::Port* source_port = source_definition == nullptr
                ? nullptr
                : source_definition->output(connection.source.port.value);
            if (source_port == nullptr && source_definition != nullptr) {
                const auto found = std::find_if(
                    source_definition->outputs.begin(),
                    source_definition->outputs.end(),
                    [&](const orlgraph::Port& port) {
                        return port.name == connection.source.port.value;
                    });
                source_port = found == source_definition->outputs.end()
                    ? nullptr : &*found;
            }
            if (source_port == nullptr) {
                if (error != nullptr) {
                    *error = "Graph segment cannot describe the output "
                             "crossing its runtime boundary: '"
                        + connection.source.owner.value + ":"
                        + connection.source.port.value + "'";
                }
                return false;
            }
            const auto input_id =
                segment_transport_input_id(connection.source);
            if (destination.graph.input(input_id) == nullptr) {
                orlgraph::InterfacePort input;
                input.id = input_id;
                input.name = input_id.value;
                input.direction = orlgraph::PortDirection::Input;
                input.type = source_port->type;
                input.domain = source_port->domain;
                input.shape = source_port->shape;
                input.required = true;
                input.semantic = source_port->semantic;
                input.coordinate_space = source_port->coordinate_space;
                if (!destination.graph.add_input(std::move(input), error)) {
                    return false;
                }
            }
            destination.input_sources[input_id] = connection.source;
            segment_connection.source =
                orlgraph::Endpoint::graph_input(input_id);
        }
    } else {
        if (error != nullptr) {
            *error = "Graph segment has an unsupported connection source";
        }
        return false;
    }

    return destination.graph.add_connection(
        std::move(segment_connection), error);
}

bool GraphSceneRuntime::build_orl_segment(
    const std::vector<orlgraph::StableId>& node_ids,
    std::size_t segment_index,
    const std::vector<orlgraph::StableId>& evaluation_region_order,
    bool fused_solver,
    std::string* error)
{
    if (node_ids.empty()) {
        return true;
    }

    std::ostringstream segment_label;
    segment_label << "ORL segment " << segment_index << " (";
    for (std::size_t index = 0; index < node_ids.size(); ++index) {
        if (index != 0) {
            segment_label << ", ";
        }
        segment_label << node_ids[index].value;
    }
    segment_label << ")";
    const auto set_segment_error = [&](std::string detail) {
        if (error != nullptr) {
            *error = segment_label.str() + ": " + std::move(detail);
        }
        return false;
    };

    std::set<orlgraph::StableId> node_set(
        node_ids.begin(), node_ids.end());
    const auto& source_graph = active_graph();
    const auto can_rebuild_in_each_segment =
        [this](const orlgraph::NodeDefinition& definition) {
        if (definition.operation == "identity"
            || definition.operation == "static_value")
        {
            return true;
        }
        if (definition.implementation.kind
                != orlgraph::ImplementationKind::Runtime)
        {
            return false;
        }
        const auto& runtime_name =
            definition.implementation.runtime_name;
        return runtime_name.rfind("orlrig.input.", 0) == 0
            || runtime_name
                == std::string{orlrig::kComputedJointsNodeDefinition};
    };
    // A scene-input/value node can be evaluated independently in every
    // segment.  This is required when two ordered solver regions share a
    // find_* or computed-joints node: assigning that node to the first batch
    // alone would leave a dangling data dependency in later segments.
    std::vector<orlgraph::StableId> expanded_node_ids(
        node_ids.begin(), node_ids.end());
    for (std::size_t index = 0;
         index < expanded_node_ids.size(); ++index)
    {
        const auto current = expanded_node_ids[index];
        for (const auto& connection : source_graph.connections()) {
            if (connection.sequence
                || connection.destination.kind
                    != orlgraph::EndpointKind::NodePort
                || connection.destination.owner != current
                || connection.source.kind
                    != orlgraph::EndpointKind::NodePort
                || node_set.contains(connection.source.owner))
            {
                continue;
            }
            const auto* source_node =
                source_graph.node(connection.source.owner);
            const auto* source_definition = source_node == nullptr
                ? nullptr
                : graph_context_.registry().find(
                    source_node->definition);
            if (source_definition != nullptr
                && can_rebuild_in_each_segment(*source_definition))
            {
                node_set.insert(connection.source.owner);
                expanded_node_ids.push_back(connection.source.owner);
                continue;
            }
            if (!stage_.has_value()
                || *stage_ != orlgraph::GraphStage::Deformer)
            {
                return set_segment_error(
                    "Graph segment has a data dependency across a "
                    "runtime execution boundary from '"
                    + connection.source.owner.value + ":"
                    + connection.source.port.value + "' to '"
                    + connection.destination.owner.value + ":"
                    + connection.destination.port.value + "'");
            }
            // Deformer segments use the generic value lease below.  A
            // runtime node (or a preceding ORL segment) can therefore feed
            // this segment without being cloned into it.
        }
    }
    OrlSegment segment;
    segment.node_ids = expanded_node_ids;
    segment.graph.module_id = source_graph.module_id
        + ".runtime_segment." + std::to_string(segment_index);

    for (const auto& [id, resource] : source_graph.resources()) {
        if (!segment.graph.add_resource(resource, error)) {
            return false;
        }
    }
    for (const auto& node_id : expanded_node_ids) {
        const auto* node = source_graph.node(node_id);
        if (node == nullptr || !segment.graph.add_node(*node, error)) {
            return false;
        }
    }

    std::map<std::string, std::string> expressions;
    if (!prepare_runtime_output_expressions(
            segment.graph, node_set, &expressions, error))
    {
        return false;
    }

    for (const auto& connection : source_graph.connections()) {
        if (connection.destination.kind
            == orlgraph::EndpointKind::NodePort)
        {
            if (!add_segment_connection(
                    source_graph, segment,
                    connection, node_set, error))
            {
                return set_segment_error(
                    error != nullptr && !error->empty()
                    ? *error
                    : "Unable to add a graph segment connection");
            }
            continue;
        }

        if (connection.destination.kind
                == orlgraph::EndpointKind::GraphOutput
            && connection.source.kind
                == orlgraph::EndpointKind::NodePort
            && node_set.find(connection.source.owner) != node_set.end())
        {
            const auto* output =
                source_graph.output(connection.destination.owner);
            if (output == nullptr) {
                if (error != nullptr) {
                    *error = "Graph segment references an unknown output";
                }
                return false;
            }
            if (segment.graph.output(output->id) == nullptr
                && !segment.graph.add_output(*output, error))
            {
                return false;
            }
            segment.output_sources[output->id] = connection.source;
            if (!segment.graph.add_connection(connection, error)) {
                return false;
            }
        }
    }

    // Materialize graph outputs for values consumed by a later runtime
    // task/segment.  The ORL lowering contract requires a writable graph
    // input to back a buffer output; the original graph already carries that
    // storage through the node's writable parameter, so the temporary output
    // is only a typed publication point.
    for (const auto& connection : source_graph.connections()) {
        if (connection.sequence
            || connection.source.kind != orlgraph::EndpointKind::NodePort
            || node_set.find(connection.source.owner) == node_set.end()
            || connection.destination.kind
                != orlgraph::EndpointKind::NodePort
            || node_set.find(connection.destination.owner)
                != node_set.end())
        {
            continue;
        }
        const auto* source_node =
            source_graph.node(connection.source.owner);
        const auto* source_definition = source_node == nullptr
            ? nullptr
            : graph_context_.registry().find(source_node->definition);
        const orlgraph::Port* source_port = source_definition == nullptr
            ? nullptr
            : source_definition->output(connection.source.port.value);
        if (source_port == nullptr && source_definition != nullptr) {
            const auto found = std::find_if(
                source_definition->outputs.begin(),
                source_definition->outputs.end(),
                [&](const orlgraph::Port& port) {
                    return port.name == connection.source.port.value;
                });
            source_port = found == source_definition->outputs.end()
                ? nullptr : &*found;
        }
        if (source_port == nullptr) {
            return set_segment_error(
                "Graph segment cannot publish an unknown output: '"
                + connection.source.owner.value + ":"
                + connection.source.port.value + "'");
        }
        const auto output_id =
            segment_transport_output_id(connection.source);
        if (segment.graph.output(output_id) == nullptr) {
            orlgraph::InterfacePort output;
            output.id = output_id;
            output.name = output_id.value;
            output.direction = orlgraph::PortDirection::Output;
            output.type = source_port->type;
            output.domain = source_port->domain;
            output.shape = source_port->shape;
            output.required = false;
            output.semantic = source_port->semantic;
            output.coordinate_space = source_port->coordinate_space;
            if (!segment.graph.add_output(std::move(output), error)) {
                return false;
            }
            orlgraph::Connection output_connection;
            output_connection.source = connection.source;
            output_connection.destination =
                orlgraph::Endpoint::graph_output(output_id);
            output_connection.conversion = connection.conversion;
            output_connection.shape = connection.shape;
            output_connection.provenance = connection.provenance;
            if (!segment.graph.add_connection(
                    std::move(output_connection), error))
            {
                return false;
            }
        }
        segment.output_sources[output_id] = connection.source;
    }

    // The evaluation plan contains dependencies that are not represented by
    // graph dataflow (implicit handle footprints and hierarchy writers).
    // Carry that order into the temporary lowered graph as ordering-only
    // edges.  They are intentionally given no real port and are never
    // emitted as ORL arguments.
    for (std::size_t index = 1;
         index < evaluation_region_order.size(); ++index)
    {
        const auto& before = evaluation_region_order[index - 1];
        const auto& after = evaluation_region_order[index];
        if (!node_set.contains(before) || !node_set.contains(after)) {
            return set_segment_error(
                "fused evaluation order references a node outside the "
                "segment");
        }
        orlgraph::Connection sequence;
        sequence.source = orlgraph::Endpoint::node_port(
            before, orlgraph::StableId{"__orl_fused_sequence"});
        sequence.destination = orlgraph::Endpoint::node_port(
            after, orlgraph::StableId{"__orl_fused_sequence"});
        sequence.sequence = true;
        sequence.provenance.description =
            "EvaluationPlan solver order";
        if (!segment.graph.add_connection(std::move(sequence), error)) {
            return set_segment_error(
                error != nullptr && !error->empty()
                ? *error : "Unable to add fused evaluation order");
        }
    }

    const auto segment_schedule =
        orlgraph::topological_schedule(segment.graph);
    if (!segment_schedule.ok) {
        return set_segment_error(
            segment_schedule.errors.empty()
            ? "Fused evaluation order is not topologically valid"
            : segment_schedule.errors.front());
    }

    orlcomp::GraphLoweringOptions options;
    options.entry_function = "orl_graph_segment_"
        + std::to_string(segment_index);
    options.execution_order = segment_schedule.order;
    if ((!stage_.has_value()
            || *stage_ != orlgraph::GraphStage::Solver)
        && deformer_execution_plan_.has_value())
    {
        // The ordinary graph schedule contains data edges only.  The
        // deformer plan also carries resource/alias/state edges, so use its
        // deterministic order when lowering a segment.  The generated ORL
        // still contains the same DAG dataflow; this order only preserves
        // effects that are not expressible as a port connection.
        options.execution_order.clear();
        for (const auto& node_id : deformer_execution_plan_->graph_order) {
            if (segment.graph.node(node_id) != nullptr) {
                options.execution_order.push_back(node_id);
            }
        }
        for (const auto& node_id : segment_schedule.order) {
            if (std::find(
                    options.execution_order.begin(),
                    options.execution_order.end(), node_id)
                == options.execution_order.end())
            {
                options.execution_order.push_back(node_id);
            }
        }
    }
    options.scene_revision = graph_context_.scene_input_revision();
    bool device_dispatch = false;
    if (stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver
        && runner_.backend() == exec::Backend::Cuda
        && evaluation_plan_ != nullptr
        && !evaluation_region_order.empty())
    {
        device_dispatch = true;
        for (const auto& node_id : evaluation_region_order) {
            const auto* node = source_graph.node(node_id);
            const auto* definition = node == nullptr
                ? nullptr
                : graph_context_.registry().find(node->definition);
            const auto* region = evaluation_plan_->region(node_id);
            if (definition == nullptr || region == nullptr
                || !definition->fusion.has_value()
                || !definition->fusion->supports_device_dispatch)
            {
                device_dispatch = false;
                break;
            }
            const bool has_consumed_output = std::any_of(
                definition->outputs.begin(), definition->outputs.end(),
                [&](const orlgraph::Port& output) {
                    return std::any_of(
                        source_graph.connections().begin(),
                        source_graph.connections().end(),
                        [&](const orlgraph::Connection& connection) {
                            return connection.source.kind
                                    == orlgraph::EndpointKind::NodePort
                                && connection.source.owner == node_id
                                && (connection.source.port == output.id
                                    || connection.source.port.value
                                        == output.name);
                        });
                });
            if (has_consumed_output) {
                device_dispatch = false;
                break;
            }
        }
        if (device_dispatch) {
            options.dispatch_parameter = "__orl_solver_dispatch";
            for (const auto& node_id : evaluation_region_order) {
                const auto found = std::find_if(
                    evaluation_plan_->regions.begin(),
                    evaluation_plan_->regions.end(),
                    [&](const orlrig::SolverRegion& region) {
                        return region.node_id == node_id;
                    });
                if (found == evaluation_plan_->regions.end()) {
                    device_dispatch = false;
                    options.dispatch_parameter.clear();
                    options.dispatch_indices.clear();
                    break;
                }
                options.dispatch_indices.emplace(
                    node_id,
                    static_cast<std::size_t>(
                        std::distance(
                            evaluation_plan_->regions.begin(), found)));
            }
        }
    }
    segment.runtime_output_expressions = std::move(expressions);
    segment.lowering_options = std::move(options);
    segment.compile_requested = true;
    segment.fused_solver =
        fused_solver
        && stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver
        && !evaluation_region_order.empty();
    segment.device_dispatch = device_dispatch;
    if (segment.device_dispatch) {
        segment.dispatch_selection.emplace(
            orlrig::kSolverDispatchDataOrlType,
            orlrig::kSolverDispatchDataStride);
    }
    segment.compile_key = segment_compile_key(segment);
    orl_segments_.push_back(std::move(segment));
    return true;
}

bool GraphSceneRuntime::compile_orl_segment(
    OrlSegment& segment,
    std::size_t segment_index,
    std::string* error)
{
    if (!segment.compile_requested || segment.execution.has_value()) {
        return true;
    }

    std::ostringstream segment_label;
    segment_label << "ORL segment " << segment_index << " (";
    for (std::size_t index = 0; index < segment.node_ids.size(); ++index) {
        if (index != 0) {
            segment_label << ", ";
        }
        segment_label << segment.node_ids[index].value;
    }
    segment_label << ")";
    const auto set_segment_error = [&](std::string detail) {
        if (error != nullptr) {
            *error = segment_label.str() + ": " + std::move(detail);
        }
        return false;
    };

    auto options = segment.lowering_options;
    options.runtime_output_expression =
        [this, expressions = segment.runtime_output_expressions](
            const orlgraph::NodeInstance& node,
            const orlgraph::NodeDefinition&,
            const orlgraph::Port& output)
            -> std::optional<std::string> {
        const auto found = expressions.find(
            runtime_output_key(node.id, output.id));
        if (found == expressions.end()) {
            return std::nullopt;
        }
        return found->second;
    };
    auto program = exec::OrlGraphProgram::Compile(
        segment.graph, graph_context_.registry(), std::move(options));
    if (!program.valid()) {
        return set_segment_error(program.errors().empty()
                ? "ORL graph segment compilation failed"
                : program.errors().front());
    }
    auto execution = exec::OrlGraphExecution::Create(
        program, runner_.backend());
    if (!execution.valid()) {
        return set_segment_error(execution.errors().empty()
                ? "ORL graph segment execution creation failed"
                : execution.errors().front());
    }
    segment.program = std::move(program);
    segment.execution = std::move(execution);
    segment.compiled_backend = runner_.backend();
    return true;
}

bool GraphSceneRuntime::compile_prepared_orl_segments(std::string* error)
{
    if (orl_segments_.empty()) {
        return true;
    }

    std::string view_error;
    if (!orlrig::register_rig_handle_views(
            orlcomp::global_handle_view_registry(), &view_error))
    {
        if (error != nullptr) {
            *error = "ORL handle view registration failed: " + view_error;
        }
        return false;
    }

    std::size_t pending_count = 0;
    std::size_t reused_count = 0;
    for (const auto& segment : orl_segments_) {
        if (segment.execution.has_value()) {
            ++reused_count;
        } else if (segment.compile_requested) {
            ++pending_count;
        }
    }
    diagnostics_.reused_segment_count = reused_count;
    diagnostics_.compiled_segment_count = pending_count;

    const auto started = std::chrono::steady_clock::now();
    unsigned worker_count = std::thread::hardware_concurrency();
    if (worker_count == 0) {
        worker_count = 1;
    }
    if (pending_count == 0) {
        worker_count = 0;
    } else {
        worker_count = std::min(
            worker_count, static_cast<unsigned>(pending_count));
    }

    std::vector<std::string> errors(orl_segments_.size());
    std::atomic<bool> failed{false};
    const auto compile_one = [&](std::size_t index) {
        if (failed.load()) {
            return;
        }
        std::string segment_error;
        if (!compile_orl_segment(
                orl_segments_[index], index, &segment_error))
        {
            errors[index] = std::move(segment_error);
            failed.store(true);
        }
    };

    if (pending_count == 0) {
        // Every prepared segment reused a previous artifact.
    } else if (worker_count <= 1 || pending_count == 1) {
        for (std::size_t index = 0; index < orl_segments_.size(); ++index) {
            compile_one(index);
            if (failed.load()) {
                break;
            }
        }
    } else {
        std::atomic<std::size_t> next_index{0};
        std::vector<std::thread> workers;
        workers.reserve(worker_count);
        for (unsigned worker = 0; worker < worker_count; ++worker) {
            workers.emplace_back([&]() {
                while (!failed.load()) {
                    const std::size_t index = next_index.fetch_add(1);
                    if (index >= orl_segments_.size()) {
                        break;
                    }
                    compile_one(index);
                }
            });
        }
        for (auto& worker : workers) {
            worker.join();
        }
    }

    if (failed.load()) {
        if (error != nullptr) {
            for (const auto& segment_error : errors) {
                if (!segment_error.empty()) {
                    *error = segment_error;
                    break;
                }
            }
            if (error->empty()) {
                *error = "ORL graph segment compilation failed";
            }
        }
        return false;
    }

    const auto elapsed = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - started).count();
    std::cout << "ORL compiled " << pending_count << " of "
        << orl_segments_.size() << " graph segment(s) on "
        << worker_count << " thread(s) in " << elapsed
        << " ms";
    if (reused_count != 0) {
        std::cout << " (reused " << reused_count << ")";
    }
    std::cout << '\n';
    return true;
}

std::string GraphSceneRuntime::segment_compile_key(
    const OrlSegment& segment) const
{
    std::ostringstream stream;
    stream << "backend:" << static_cast<int>(runner_.backend())
           << "|fused:" << (segment.fused_solver ? 1 : 0)
           << "|dispatch:" << (segment.device_dispatch ? 1 : 0)
           << "|entry-order";
    for (const auto& node_id : segment.lowering_options.execution_order) {
        stream << ':' << node_id.value;
    }
    stream << "|dispatch-param:"
           << segment.lowering_options.dispatch_parameter;
    for (const auto& [node_id, index] :
         segment.lowering_options.dispatch_indices)
    {
        stream << "|dispatch-index:" << node_id.value << '=' << index;
    }
    for (const auto& [id, node] : segment.graph.nodes()) {
        stream << "|node:" << id.value << ':' << node.definition.value
               << ':' << node.name;
        if (node.execution_order.has_value()) {
            stream << ":execution_order=" << *node.execution_order;
        }
        for (const auto& [name, value] : node.parameter_values) {
            stream << "|param:" << name << '=' << constant_fingerprint(value);
        }
    }
    for (const auto& connection : segment.graph.connections()) {
        stream << "|connection:" << static_cast<int>(connection.source.kind)
               << ':' << connection.source.owner.value << ':'
               << connection.source.port.value << "->"
               << static_cast<int>(connection.destination.kind) << ':'
               << connection.destination.owner.value << ':'
               << connection.destination.port.value << ':'
               << connection.conversion << ':'
               << (connection.feedback ? 1 : 0) << ':'
               << (connection.sequence ? 1 : 0);
    }
    for (const auto& [id, input] : segment.graph.inputs()) {
        stream << "|input:" << id.value << ':' << input.name << ':'
               << input.type.canonical_name() << ':' << input.binding
               << ':' << input.semantic << ':' << input.coordinate_space;
    }
    for (const auto& [id, output] : segment.graph.outputs()) {
        stream << "|output:" << id.value << ':' << output.name << ':'
               << output.type.canonical_name() << ':' << output.binding
               << ':' << output.semantic << ':' << output.coordinate_space;
    }
    for (const auto& [key, expression] :
         segment.runtime_output_expressions)
    {
        stream << "|expr:" << key << '=' << expression;
    }
    return stream.str();
}

void GraphSceneRuntime::reuse_compiled_orl_segments(
    std::vector<OrlSegment>& previous)
{
    if (force_full_rebuild_ || previous.empty()) {
        return;
    }
    std::vector<bool> used(previous.size(), false);
    for (auto& segment : orl_segments_) {
        if (segment.execution.has_value() || segment.compile_key.empty()) {
            continue;
        }
        for (std::size_t index = 0; index < previous.size(); ++index) {
            auto& candidate = previous[index];
            if (used[index]
                || !candidate.execution.has_value()
                || candidate.compiled_backend != runner_.backend()
                || candidate.compile_key != segment.compile_key)
            {
                continue;
            }
            segment.program = std::move(candidate.program);
            segment.execution = std::move(candidate.execution);
            segment.compiled_backend = candidate.compiled_backend;
            used[index] = true;
            break;
        }
    }
}

bool GraphSceneRuntime::ensure_execution_plan(
    const orlgraph::ValidationResult& validation,
    std::string* error)
{
    const auto current_graph_revision = graph_context_.graph_revision();
    const auto current_scene_revision =
        graph_context_.scene_input_revision();
    const auto current_fingerprint = graph_fingerprint();
    const auto current_evaluation_dependency_revision =
        evaluation_plan_ == nullptr
        ? std::uint64_t{0}
        : evaluation_plan_->dependency_revision
            ^ evaluation_plan_->topology_revision;
    if (!force_full_rebuild_
        && execution_plan_ready_
        && planned_graph_revision_ == current_graph_revision
        && planned_scene_revision_ == current_scene_revision
        && planned_graph_fingerprint_ == current_fingerprint
        && planned_evaluation_dependency_revision_
            == current_evaluation_dependency_revision
        && planned_backend_ == runner_.backend())
    {
        return true;
    }

    diagnostics_.plan_rebuilt = true;
    execution_plan_ready_ = false;
    const bool has_solver_graph =
        graph_context_.has_stage_graphs()
        && [&] {
            const auto& solver_graph =
                graph_context_.stage_graph(orlgraph::GraphStage::Solver);
            return !solver_graph.nodes().empty()
                || !solver_graph.inputs().empty()
                || !solver_graph.outputs().empty();
        }();
    if (stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver)
    {
        std::string materialize_error;
        if (!materialize_device_state(false, &materialize_error)) {
            if (error != nullptr) {
                *error =
                    "unable to materialize the previous fused device state: "
                    + materialize_error;
            }
            return false;
        }
        // The old execution owns the published CUDA arenas. Clear their
        // borrowed views before destroying it so a failed rebuild cannot
        // leave the deformer bound to freed storage.
        graph_context_.clear_computed_device_state();
    } else if (!stage_.has_value()
        || *stage_ != orlgraph::GraphStage::Deformer
        || !has_solver_graph) {
        graph_context_.clear_computed_device_state();
    }
    execution_plan_.clear();
    if (!stage_.has_value()
        || *stage_ == orlgraph::GraphStage::Deformer)
    {
        deformer_values_.clear();
        deformer_runners_.clear();
    }
    std::vector<OrlSegment> previous_segments;
    if (force_full_rebuild_) {
        orl_segments_.clear();
    } else {
        previous_segments = std::move(orl_segments_);
    }
    fusion_diagnostic_.clear();
    logged_fused_execution = false;

    const bool contains_orl = has_orl_nodes();
    const auto& source_graph = active_graph();

    if (contains_orl
        && stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver
        && runner_.backend() == exec::Backend::Cuda
        && evaluation_plan_ != nullptr)
    {
        const auto assessment = assess_solver_fusion(
            source_graph, graph_context_.registry(), *evaluation_plan_);
        if (assessment.eligible) {
            std::vector<orlgraph::StableId> fused_nodes;
            fused_nodes.reserve(validation.schedule.order.size());
            for (const auto& node_id : validation.schedule.order) {
                fused_nodes.push_back(node_id);
            }
            const std::size_t segment_index = orl_segments_.size();
            std::string fused_error;
            if (!build_orl_segment(
                    fused_nodes, segment_index,
                    assessment.region_order, true, &fused_error))
            {
                fusion_diagnostic_ =
                    "fused artifact construction failed: " + fused_error;
                std::cerr << "Solver: fused CUDA path unavailable; using "
                             "segmented fallback: "
                          << fusion_diagnostic_ << '\n';
                orl_segments_.clear();
                execution_plan_.clear();
            } else {
                for (const auto& node_id : fused_nodes) {
                    if (evaluation_plan_->region(node_id) != nullptr) {
                        orl_segments_.back().region_nodes.push_back(node_id);
                    }
                }
                execution_plan_.push_back(ExecutionStep{
                    ExecutionStep::Kind::OrlSegment,
                    segment_index,
                    {},
                });
                reuse_compiled_orl_segments(previous_segments);
                if (!compile_prepared_orl_segments(&fused_error)) {
                    fusion_diagnostic_ =
                        "fused artifact construction failed: " + fused_error;
                    std::cerr << "Solver: fused CUDA path unavailable; using "
                                 "segmented fallback: "
                              << fusion_diagnostic_ << '\n';
                    orl_segments_.clear();
                    execution_plan_.clear();
                } else {
                    planned_graph_revision_ = current_graph_revision;
                    planned_scene_revision_ = current_scene_revision;
                    planned_graph_fingerprint_ = current_fingerprint;
                    planned_evaluation_dependency_revision_ =
                        current_evaluation_dependency_revision;
                    planned_backend_ = runner_.backend();
                    force_full_rebuild_ = false;
                    execution_plan_ready_ = true;
                    return true;
                }
            }
        }
        if (!assessment.eligible) {
            fusion_diagnostic_ = assessment.diagnostic;
            std::cerr << "Solver: fused CUDA path unavailable; using "
                         "segmented fallback: "
                      << fusion_diagnostic_ << '\n';
        }
    }

    std::vector<orlgraph::StableId> segment_nodes;
    bool segment_has_orl = false;
    const auto evaluation_order_for_nodes =
        [this](const std::vector<orlgraph::StableId>& nodes) {
        std::vector<orlgraph::StableId> result;
        if (evaluation_plan_ == nullptr) {
            return result;
        }
        const std::set<orlgraph::StableId> node_set(
            nodes.begin(), nodes.end());
        const auto append_if_present = [&](const auto& id) {
            if (node_set.contains(id)
                && evaluation_plan_->region(id) != nullptr
                && std::find(result.begin(), result.end(), id)
                    == result.end())
            {
                result.push_back(id);
            }
        };
        for (const auto& batch : evaluation_plan_->batches) {
            for (const auto& id : batch) {
                append_if_present(id);
            }
        }
        for (const auto& id : evaluation_plan_->order) {
            append_if_present(id);
        }
        return result;
    };
    const auto flush_segment = [&]() -> bool {
        if (!segment_has_orl) {
            segment_nodes.clear();
            return true;
        }
        const auto groups =
            stage_.has_value()
                && *stage_ == orlgraph::GraphStage::Solver
            ? split_dataflow_groups(active_graph(), segment_nodes)
            : std::vector<std::vector<orlgraph::StableId>>{segment_nodes};
        for (const auto& group : groups) {
            const std::size_t segment_index = orl_segments_.size();
            const auto fallback_order = evaluation_order_for_nodes(group);
            if (!build_orl_segment(
                    group, segment_index, fallback_order, false, error))
            {
                return false;
            }
            if (stage_.has_value()
                && *stage_ == orlgraph::GraphStage::Solver
                && evaluation_plan_ != nullptr)
            {
                for (const auto& node_id : group) {
                    if (evaluation_plan_->region(node_id) != nullptr) {
                        orl_segments_.back().region_nodes.push_back(node_id);
                    }
                }
            }
            execution_plan_.push_back(ExecutionStep{
                ExecutionStep::Kind::OrlSegment,
                segment_index,
                {},
            });
        }
        segment_nodes.clear();
        segment_has_orl = false;
        return true;
    };

    std::map<orlgraph::StableId, std::size_t> region_batches;
    if (stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver
        && evaluation_plan_ != nullptr)
    {
        for (std::size_t level = 0;
             level < evaluation_plan_->batches.size(); ++level)
        {
            for (const auto& id : evaluation_plan_->batches[level]) {
                region_batches.emplace(id, level);
            }
        }
    }
    const auto is_segmentable = [this](
        const orlgraph::NodeDefinition& definition) {
        if (definition.implementation.kind
                == orlgraph::ImplementationKind::OrlFunction
            || definition.operation == "identity"
            || definition.operation == "static_value")
        {
            return true;
        }
        if (definition.implementation.kind
                != orlgraph::ImplementationKind::Runtime)
        {
            return false;
        }
        const auto& runtime_name =
            definition.implementation.runtime_name;
        return runtime_name.rfind("orlrig.input.", 0) == 0
            || runtime_name
                == std::string{orlrig::kComputedJointsNodeDefinition};
    };
    std::map<orlgraph::StableId, std::size_t> node_batches =
        region_batches;
    const auto direct_consumer_batch =
        [&](const orlgraph::StableId& id)
            -> std::optional<std::size_t> {
        std::optional<std::size_t> batch;
        for (const auto& connection : source_graph.connections()) {
            if (connection.sequence
                || connection.source.kind
                    != orlgraph::EndpointKind::NodePort
                || connection.source.owner != id
                || connection.destination.kind
                    != orlgraph::EndpointKind::NodePort)
            {
                continue;
            }
            const auto found = region_batches.find(
                connection.destination.owner);
            if (found == region_batches.end()) {
                continue;
            }
            if (!batch.has_value() || found->second < *batch) {
                batch = found->second;
            }
        }
        return batch;
    };
    // Give non-region value/scene-input nodes the batch of their first
    // region consumer. Walking the schedule backwards also covers chains
    // such as scene input -> identity -> solver node.
    for (std::size_t pass = 0;
         pass < validation.schedule.order.size();
         ++pass)
    {
        bool changed = false;
        for (auto reverse = validation.schedule.order.rbegin();
             reverse != validation.schedule.order.rend(); ++reverse)
        {
            if (node_batches.contains(*reverse)) {
                continue;
            }
            const auto* node = source_graph.node(*reverse);
            const auto* definition = node == nullptr
                ? nullptr : graph_context_.registry().find(
                    node->definition);
            if (definition == nullptr || !is_segmentable(*definition)) {
                continue;
            }
            std::optional<std::size_t> batch =
                direct_consumer_batch(*reverse);
            for (const auto& connection : source_graph.connections()) {
                if (connection.sequence
                    || connection.source.kind
                        != orlgraph::EndpointKind::NodePort
                    || connection.source.owner != *reverse
                    || connection.destination.kind
                        != orlgraph::EndpointKind::NodePort)
                {
                    continue;
                }
                const auto found = node_batches.find(
                    connection.destination.owner);
                if (found != node_batches.end()
                    && (!batch.has_value() || found->second < *batch))
                {
                    batch = found->second;
                }
            }
            if (batch.has_value()) {
                node_batches.emplace(*reverse, *batch);
                changed = true;
            }
        }
        if (!changed) {
            break;
        }
    }
    // A host-readback fallback cannot carry an arbitrary ORL value from one
    // segment to another. Coalesce every segmentable data dependency into a
    // common batch before lowering; explicit sequence edges remain barriers.
    std::map<orlgraph::StableId, orlgraph::StableId> dataflow_parent;
    for (const auto& [id, _] : node_batches) {
        dataflow_parent.emplace(id, id);
    }
    const auto find_dataflow_root =
        [&](auto&& self, const orlgraph::StableId& id)
            -> orlgraph::StableId {
        auto found = dataflow_parent.find(id);
        if (found == dataflow_parent.end() || found->second == id) {
            return id;
        }
        found->second = self(self, found->second);
        return found->second;
    };
    const auto unite_dataflow =
        [&](const orlgraph::StableId& left,
            const orlgraph::StableId& right) {
        const auto left_root = find_dataflow_root(
            find_dataflow_root, left);
        const auto right_root = find_dataflow_root(
            find_dataflow_root, right);
        if (left_root != right_root) {
            dataflow_parent[right_root] = left_root;
        }
    };
    for (const auto& connection : source_graph.connections()) {
        if (connection.sequence
            || connection.source.kind != orlgraph::EndpointKind::NodePort
            || connection.destination.kind
                != orlgraph::EndpointKind::NodePort)
        {
            continue;
        }
        if (node_batches.contains(connection.source.owner)
            && node_batches.contains(connection.destination.owner))
        {
            unite_dataflow(
                connection.source.owner,
                connection.destination.owner);
        }
    }
    std::map<orlgraph::StableId, std::size_t> group_batches;
    for (const auto& [id, batch] : node_batches) {
        const auto root = find_dataflow_root(find_dataflow_root, id);
        const auto found = group_batches.find(root);
        if (found == group_batches.end() || batch < found->second) {
            group_batches[root] = batch;
        }
    }
    for (auto& [id, batch] : node_batches) {
        batch = group_batches.at(
            find_dataflow_root(find_dataflow_root, id));
    }
    for (auto& [id, batch] : region_batches) {
        const auto found = node_batches.find(id);
        if (found != node_batches.end()) {
            batch = found->second;
        }
    }
    std::optional<std::size_t> segment_batch;
    std::map<std::size_t, std::vector<orlgraph::StableId>> stashed_inputs;
    const auto consumer_batch = [&](const orlgraph::StableId& id)
        -> std::optional<std::size_t> {
        const auto node_batch = node_batches.find(id);
        if (node_batch != node_batches.end()) {
            return node_batch->second;
        }
        std::optional<std::size_t> batch;
        for (const auto& connection : source_graph.connections()) {
            if (connection.source.kind != orlgraph::EndpointKind::NodePort
                || connection.source.owner != id
                || connection.destination.kind
                    != orlgraph::EndpointKind::NodePort)
            {
                continue;
            }
            const auto found = node_batches.find(
                connection.destination.owner);
            if (found == node_batches.end()) {
                continue;
            }
            if (!batch.has_value() || found->second < *batch) {
                batch = found->second;
            }
        }
        return batch;
    };
    const auto begin_batch = [&](std::size_t batch) -> bool {
        if (segment_batch.has_value() && *segment_batch == batch) {
            return true;
        }
        if (segment_has_orl) {
            if (!flush_segment()) {
                return false;
            }
        } else if (segment_batch.has_value() && !segment_nodes.empty()) {
            auto& slot = stashed_inputs[*segment_batch];
            slot.insert(slot.end(),
                segment_nodes.begin(), segment_nodes.end());
            segment_nodes.clear();
        }
        segment_batch = batch;
        const auto stashed = stashed_inputs.find(batch);
        if (stashed != stashed_inputs.end()) {
            segment_nodes.insert(segment_nodes.end(),
                stashed->second.begin(), stashed->second.end());
            stashed_inputs.erase(stashed);
        }
        return true;
    };

    for (const auto& node_id : validation.schedule.order) {
        const auto* instance = source_graph.node(node_id);
        const auto* definition = instance == nullptr
            ? nullptr : graph_context_.registry().find(instance->definition);
        if (instance == nullptr || definition == nullptr) {
            if (error != nullptr) {
                *error = "Graph schedule contains an unknown node";
            }
            return false;
        }

        const bool has_sequence_predecessor =
            std::any_of(source_graph.connections().begin(),
                source_graph.connections().end(),
                [&](const orlgraph::Connection& connection) {
                return connection.sequence
                    && connection.destination.kind
                        == orlgraph::EndpointKind::NodePort
                    && connection.destination.owner == node_id;
            });
        const bool has_data_predecessor_in_segment =
            std::any_of(source_graph.connections().begin(),
                source_graph.connections().end(),
                [&](const orlgraph::Connection& connection) {
                return !connection.sequence
                    && connection.source.kind
                        == orlgraph::EndpointKind::NodePort
                    && connection.destination.kind
                        == orlgraph::EndpointKind::NodePort
                    && connection.destination.owner == node_id
                    && std::find(
                        segment_nodes.begin(), segment_nodes.end(),
                        connection.source.owner)
                        != segment_nodes.end();
            });
        if (has_sequence_predecessor
            && segment_has_orl
            && !has_data_predecessor_in_segment)
        {
            if (!flush_segment()) {
                return false;
            }
            segment_batch.reset();
        }

        if (definition->implementation.kind
            == orlgraph::ImplementationKind::OrlFunction)
        {
            const auto found = node_batches.find(node_id);
            if (found != node_batches.end()
                && !begin_batch(found->second))
            {
                return false;
            }
            segment_nodes.push_back(node_id);
            segment_has_orl = true;
            continue;
        }

        if (definition->implementation.kind
            == orlgraph::ImplementationKind::Runtime)
        {
            const std::string runtime_name =
                definition->implementation.runtime_name;
            if (runtime_adapters_.find(runtime_name)
                == runtime_adapters_.end())
            {
                if (error != nullptr) {
                    *error = "No runtime adapter is registered for '"
                        + runtime_name + "'";
                }
                return false;
            }
            const bool is_scene_input =
                runtime_name.rfind("orlrig.input.", 0) == 0;
            const bool is_computed_joints_source =
                runtime_name
                    == std::string{orlrig::kComputedJointsNodeDefinition};
            if (contains_orl && (is_scene_input || is_computed_joints_source)) {
                if (is_scene_input) {
                    const auto batch = consumer_batch(node_id);
                    if (batch.has_value() && !begin_batch(*batch)) {
                        return false;
                    }
                }
                segment_nodes.push_back(node_id);
                continue;
            }
            if (!flush_segment()) {
                return false;
            }
            segment_batch.reset();
            execution_plan_.push_back(ExecutionStep{
                ExecutionStep::Kind::RuntimeNode,
                0,
                node_id,
            });
            continue;
        }

        if (definition->operation == "identity"
            || definition->operation == "static_value")
        {
            if (contains_orl || definition->operation == "identity") {
                const auto batch = consumer_batch(node_id);
                if (batch.has_value() && !begin_batch(*batch)) {
                    return false;
                }
                segment_nodes.push_back(node_id);
                if (definition->operation == "identity") {
                    segment_has_orl = true;
                }
            }
            continue;
        }

        if (error != nullptr) {
            *error = "Graph node '" + definition->qualified_name
                + "' is not supported by the scene execution plan";
        }
        return false;
    }
    if (!flush_segment()) {
        return false;
    }
    if (!region_batches.empty()) {
        std::vector<std::size_t> positions;
        std::vector<ExecutionStep> segments;
        for (std::size_t index = 0; index < execution_plan_.size(); ++index) {
            const auto& step = execution_plan_[index];
            if (step.kind != ExecutionStep::Kind::OrlSegment
                || step.index >= orl_segments_.size()
                || orl_segments_[step.index].region_nodes.empty())
            {
                continue;
            }
            positions.push_back(index);
            segments.push_back(step);
        }
        std::stable_sort(segments.begin(), segments.end(),
            [&](const ExecutionStep& left, const ExecutionStep& right) {
                const auto batch_of = [&](const ExecutionStep& step) {
                    const auto& nodes =
                        orl_segments_[step.index].region_nodes;
                    const auto found = nodes.empty()
                        ? region_batches.end()
                        : region_batches.find(nodes.front());
                    return found == region_batches.end()
                        ? std::size_t{0} : found->second;
                };
                return batch_of(left) < batch_of(right);
            });
        for (std::size_t index = 0; index < positions.size(); ++index) {
            execution_plan_[positions[index]] = segments[index];
        }
    }
    if ((!stage_.has_value()
            || *stage_ != orlgraph::GraphStage::Solver)
        && deformer_execution_plan_.has_value())
    {
        std::map<orlgraph::StableId, std::size_t> plan_positions;
        for (std::size_t index = 0;
             index < deformer_execution_plan_->graph_order.size();
             ++index)
        {
            plan_positions.emplace(
                deformer_execution_plan_->graph_order[index], index);
        }
        const auto step_position = [&](const ExecutionStep& step) {
            std::size_t position = std::numeric_limits<std::size_t>::max();
            if (step.kind == ExecutionStep::Kind::RuntimeNode) {
                const auto found = plan_positions.find(step.node_id);
                return found == plan_positions.end()
                    ? position : found->second;
            }
            if (step.index >= orl_segments_.size()) {
                return position;
            }
            for (const auto& node_id :
                 orl_segments_[step.index].node_ids)
            {
                const auto found = plan_positions.find(node_id);
                if (found != plan_positions.end()) {
                    position = std::min(position, found->second);
                }
            }
            return position;
        };
        std::stable_sort(
            execution_plan_.begin(), execution_plan_.end(),
            [&](const ExecutionStep& left, const ExecutionStep& right) {
                return step_position(left) < step_position(right);
            });
    }

    reuse_compiled_orl_segments(previous_segments);
    if (!compile_prepared_orl_segments(error)) {
        return false;
    }

    planned_graph_revision_ = current_graph_revision;
    planned_scene_revision_ = current_scene_revision;
    planned_graph_fingerprint_ = current_fingerprint;
    planned_evaluation_dependency_revision_ =
        current_evaluation_dependency_revision;
    planned_backend_ = runner_.backend();
    force_full_rebuild_ = false;
    execution_plan_ready_ = true;
    return true;
}

bool GraphSceneRuntime::segment_is_clean(std::size_t segment_index) const
{
    if (stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver
        && evaluation_plan_ != nullptr
        && segment_index < orl_segments_.size()
        && !orl_segments_[segment_index].region_nodes.empty())
    {
        for (const auto& node_id : orl_segments_[segment_index].region_nodes) {
            const auto* region = evaluation_plan_->region(node_id);
            if (region == nullptr) {
                return false;
            }
            const auto region_index = static_cast<std::size_t>(
                std::distance(evaluation_plan_->regions.data(), region));
            if (std::find(active_dispatch_.region_indices.begin(),
                    active_dispatch_.region_indices.end(), region_index)
                != active_dispatch_.region_indices.end())
            {
                return false;
            }
        }
        return true;
    }
    return false;
}

bool GraphSceneRuntime::execute_orl_segment(
    vkkk::Context& context, std::size_t segment_index)
{
    const std::string stage_label =
        stage_.has_value() && *stage_ == orlgraph::GraphStage::Solver
        ? "Solver" : "Deformer";
    const auto report_failure = [this, &stage_label](
                                    std::string detail) {
        report_evaluation_failure(stage_label + ": " + std::move(detail));
        return false;
    };
    if (segment_index >= orl_segments_.size()
        || !orl_segments_[segment_index].execution.has_value())
    {
        return report_failure("ORL graph segment is unavailable");
    }
    if (segment_is_clean(segment_index)) {
        ++diagnostics_.skipped_segments;
        return true;
    }

    auto& segment = orl_segments_[segment_index];
    diagnostics_.fused_execution =
        diagnostics_.fused_execution || segment.fused_solver;
    if (stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver
        && evaluation_plan_ != nullptr)
    {
        std::vector<ComponentId> preserve_locators;
        bool current_segment_reached = false;
        for (const auto& step : execution_plan_) {
            if (step.kind != ExecutionStep::Kind::OrlSegment) {
                continue;
            }
            if (step.index == segment_index) {
                current_segment_reached = true;
                break;
            }
            if (step.index >= orl_segments_.size()) {
                continue;
            }
            for (const auto& node_id :
                 orl_segments_[step.index].region_nodes)
            {
                const auto* region = evaluation_plan_->region(node_id);
                if (region == nullptr) {
                    continue;
                }
                for (const auto id : region->write_locators) {
                    if (std::find(
                            preserve_locators.begin(),
                            preserve_locators.end(), id)
                        == preserve_locators.end())
                    {
                        preserve_locators.push_back(id);
                    }
                }
            }
        }
        if (!current_segment_reached) {
            return report_failure(
                "solver segment is not present in the execution order");
        }
        graph_context_.synchronize_scene_input_values_preserving(
            preserve_locators);
    }
    auto& execution = *segment.execution;
    const exec::GraphInputResolver deformer_input_resolver =
        [this, &segment, &execution](
            const orlgraph::InterfacePort& input,
            exec::GraphInputBinding& binding,
            std::string& error) {
        const auto source = segment.input_sources.find(input.id);
        if (source == segment.input_sources.end()
            || source->second.kind == orlgraph::EndpointKind::GraphInput)
        {
            const auto* original = source == segment.input_sources.end()
                ? &input
                : active_graph().input(source->second.owner);
            if (original == nullptr) {
                error = "ORL segment input has no source graph input: "
                    + input.id.value;
                return false;
            }
            return graph_context_.resolve_graph_input(
                *original, binding, &error);
        }
        if (source->second.kind != orlgraph::EndpointKind::NodePort) {
            error = "ORL segment input has an unsupported source endpoint: "
                + input.id.value;
            return false;
        }
        const auto found = deformer_values_.find(
            orlrig::deformer_value_id(source->second));
        if (found == deformer_values_.end()) {
            error = "ORL segment input depends on an output that has not "
                    "been evaluated: "
                + source->second.owner.value + ":"
                + source->second.port.value;
            return false;
        }
        const auto& state = found->second;
        switch (input.type.kind) {
        case orlgraph::LogicalTypeKind::Buffer:
            binding.kind = input.type.element != nullptr
                && input.type.element->is_handle()
                ? exec::ParameterKind::HandleBuffer
                : exec::ParameterKind::Buffer;
            if (execution.backend() == exec::Backend::Cuda
                && state.device.has_value())
            {
                binding.device_ptr = state.device->device_ptr;
                binding.bytes = state.device->bytes;
                binding.element_count = state.element_count;
                return binding.device_ptr != 0 && binding.bytes != 0;
            }
            if (state.host != nullptr) {
                binding.buffer = state.host;
                binding.bytes = state.host->byte_size();
                binding.element_count = state.element_count != 0
                    ? state.element_count : state.host->count();
                return true;
            }
            error = "ORL segment input has no host/device buffer: "
                + source->second.owner.value + ":"
                + source->second.port.value;
            return false;
        case orlgraph::LogicalTypeKind::Int64:
            if (!state.int_value.has_value()) {
                error = "ORL segment input has no integer value: "
                    + source->second.owner.value + ":"
                    + source->second.port.value;
                return false;
            }
            binding.kind = exec::ParameterKind::Int64;
            binding.int_value = *state.int_value;
            return true;
        case orlgraph::LogicalTypeKind::Float64:
            if (!state.float_value.has_value()) {
                error = "ORL segment input has no float value: "
                    + source->second.owner.value + ":"
                    + source->second.port.value;
                return false;
            }
            binding.kind = exec::ParameterKind::Float64;
            binding.float_value = *state.float_value;
            return true;
        case orlgraph::LogicalTypeKind::Handle:
            if (!state.handle_value.has_value()) {
                error = "ORL segment input has no handle value: "
                    + source->second.owner.value + ":"
                    + source->second.port.value;
                return false;
            }
            binding.kind = exec::ParameterKind::Handle;
            binding.handle_value = *state.handle_value;
            return true;
        default:
            error = "ORL segment input type is not bindable: "
                + input.id.value;
            return false;
        }
    };
    if (!graph_context_.bind_graph_inputs(
            execution, segment.graph, deformer_input_resolver))
    {
        for (const auto& error : execution.errors()) {
            std::cerr << "Deformer: graph input binding: "
                      << error << '\n';
        }
        return report_failure(
            "graph input binding failed: "
            + (execution.errors().empty()
                ? std::string{"unknown binding error"}
                : execution.errors().front()));
    }
    std::string hierarchy_error;
    if (!graph_context_.ensure_hierarchy_plan(&hierarchy_error)
        || !execution.set_hierarchy_context(
            graph_context_.hierarchy_context())
        || !execution.bind_hierarchy_data(
            graph_context_.hierarchy_data()))
    {
        std::cerr << "Deformer: hierarchy binding: "
                  << (hierarchy_error.empty()
                      ? (execution.errors().empty()
                          ? "unknown hierarchy binding error"
                          : execution.errors().front())
                      : hierarchy_error)
                  << '\n';
        return report_failure(
            "hierarchy binding failed: "
            + (hierarchy_error.empty()
                ? (execution.errors().empty()
                    ? std::string{"unknown hierarchy binding error"}
                    : execution.errors().front())
                : hierarchy_error));
    }

    if (!execution.bind_handle_view_context(
            graph_context_.scene_inputs().handle_view_context()))
    {
        for (const auto& error : execution.errors()) {
            std::cerr << "Deformer: handle-view binding: "
                      << error << '\n';
        }
        return report_failure(
            "handle-view binding failed: "
            + (execution.errors().empty()
                ? std::string{"unknown handle-view binding error"}
                : execution.errors().front()));
    }

    if (segment.device_dispatch) {
        if (evaluation_plan_ == nullptr
            || !segment.dispatch_selection.has_value()
            || evaluation_plan_->regions.empty())
        {
            return report_failure(
                "fused device dispatch selection is unavailable");
        }
        auto& selection = *segment.dispatch_selection;
        if (!selection.resize(evaluation_plan_->regions.size())) {
            return report_failure(
                "unable to resize fused device dispatch selection");
        }
        auto* selected = static_cast<std::int64_t*>(selection.data());
        std::fill(
            selected,
            selected + evaluation_plan_->regions.size(),
            std::int64_t{0});
        for (const std::size_t region_index :
             active_dispatch_.region_indices)
        {
            if (region_index < evaluation_plan_->regions.size()) {
                selected[region_index] = 1;
            }
        }
        if (!execution.bind_buffer(
                "__orl_solver_dispatch", selection))
        {
            return report_failure(
                "fused device dispatch binding failed: "
                + (execution.errors().empty()
                    ? std::string{"unknown dispatch binding error"}
                    : execution.errors().front()));
        }
    }

    const bool solver_device_evaluation =
        stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver
        && execution.backend() == exec::Backend::Cuda;
    const bool deformer_device_evaluation =
        stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Deformer
        && execution.backend() == exec::Backend::Cuda;
    // Only the explicitly fused solver artifact is allowed to keep its
    // handle arenas device-only. A CUDA segment produced by the conservative
    // fallback may still be a single segment, but it must retain the
    // host-readback/write-through behavior of that fallback.
    const bool segment_writes_mesh_transforms =
        stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver
        && evaluation_plan_ != nullptr
        && std::any_of(
            segment.region_nodes.begin(), segment.region_nodes.end(),
            [this](const orlgraph::StableId& node_id) {
                const auto* region = evaluation_plan_->region(node_id);
                return region != nullptr
                    && !region->write_mesh_objects.empty();
            });
    const bool fused_device_evaluation =
        solver_device_evaluation && segment.fused_solver
        && !segment_writes_mesh_transforms;
    std::optional<exec::GraphEvaluationResult> result;
    if (fused_device_evaluation || deformer_device_evaluation) {
        if (!execution.evaluate_device()) {
            for (const auto& error : execution.errors()) {
                std::cerr << (deformer_device_evaluation
                        ? "Deformer: ORL graph evaluation: "
                        : "Solver: ORL graph evaluation: ")
                          << error << '\n';
            }
            return report_failure(
                "ORL graph evaluation failed: "
                + (execution.errors().empty()
                    ? std::string{"unknown evaluation error"}
                    : execution.errors().front()));
        }
        const auto device_telemetry = execution.last_execution_telemetry();
        if (device_telemetry.download_calls != 0
            || device_telemetry.download_bytes != 0)
        {
            return report_failure(
                deformer_device_evaluation
                    ? "CUDA deformer performed an unexpected host readback"
                    : "fused CUDA solver performed an unexpected host readback");
        }
        if (fused_device_evaluation && !logged_fused_execution) {
            std::cout << "Solver: fused CUDA execution launch "
                      << device_telemetry.evaluation_count
                      << " completed with zero host readback\n";
            logged_fused_execution = true;
        }
    } else {
        // Each OrlGraphExecution owns its CUDA handle arena.  When explicit
        // ordering splits a solver into multiple segments, force a
        // readback/write-through at the boundary so the next execution sees
        // the previous segment's Joint writes instead of uploading stale
        // host data into a fresh device arena.
        result = execution.evaluate_result();
        if (!result->ok) {
            for (const auto& error : result->errors) {
                std::cerr << (stage_.has_value()
                        && *stage_ == orlgraph::GraphStage::Solver
                        ? "Solver: ORL graph evaluation: "
                        : "Deformer: ORL graph evaluation: ")
                          << error << '\n';
            }
            return report_failure(
                "ORL graph evaluation failed: "
                + (result->errors.empty()
                    ? std::string{"unknown evaluation error"}
                    : result->errors.front()));
        }
    }
    const auto telemetry = execution.last_execution_telemetry();
    ++diagnostics_.evaluated_segments;
    diagnostics_.orl_upload_ms += telemetry.upload_ms;
    diagnostics_.orl_kernel_ms += telemetry.kernel_ms;
    diagnostics_.orl_download_ms += telemetry.download_ms;
    diagnostics_.orl_total_ms += telemetry.total_ms;
    diagnostics_.orl_upload_calls += telemetry.upload_calls;
    diagnostics_.orl_upload_bytes += telemetry.upload_bytes;
    diagnostics_.orl_download_calls += telemetry.download_calls;
    diagnostics_.orl_download_bytes += telemetry.download_bytes;
    if (solver_device_evaluation) {
        device_state_materialized_ = false;
    }

    if (stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver)
    {
        if (result.has_value()) {
            for (const auto& output : result->outputs) {
                std::string output_error;
                if (!graph_context_.publish_solver_output(
                        output, &output_error))
                {
                    return report_failure(
                        "solver output publication failed: "
                        + output_error);
                }
            }
        } else if (segment.program.has_value()) {
            // Device-only evaluation does not construct a
            // GraphEvaluationResult. Publish device-backed buffer outputs
            // directly from their lowered source parameters.
            for (const auto& descriptor : segment.program->outputs()) {
                if (descriptor.source_parameter.empty()
                    || (descriptor.kind != exec::ParameterKind::Buffer
                        && descriptor.kind
                            != exec::ParameterKind::HandleBuffer))
                {
                    continue;
                }
                exec::GraphOutputValue output;
                output.descriptor = descriptor;
                output.device_view = execution.device_buffer_view(
                    descriptor.source_parameter);
                if (!output.device_view.has_value()) {
                    return report_failure(
                        "solver output device view is unavailable: "
                        + descriptor.name);
                }
                std::string output_error;
                if (!graph_context_.publish_solver_output(
                        output, &output_error))
                {
                    return report_failure(
                        "solver output publication failed: "
                        + output_error);
                }
            }
        }
    }
    const auto output_source = [&](const orlgraph::StableId& output)
        -> const orlgraph::Endpoint* {
        const auto temporary = segment.output_sources.find(output);
        if (temporary != segment.output_sources.end()) {
            return &temporary->second;
        }
        if (deformer_execution_plan_.has_value()) {
            const auto* value =
                deformer_execution_plan_->graph_output(output);
            if (value != nullptr) {
                return &value->source;
            }
        }
        return nullptr;
    };
    const auto publish_result_value =
        [&](const exec::GraphOutputDescriptor& descriptor,
            exec::OrlBuffer* host,
            std::optional<exec::DeviceBufferView> device,
            std::size_t element_count,
            const std::optional<std::int64_t>& int_value,
            const std::optional<double>& float_value,
            const std::optional<exec::HandleValue>& handle_value) {
        const auto* source = output_source(descriptor.id);
        if (source == nullptr
            || source->kind != orlgraph::EndpointKind::NodePort)
        {
            return;
        }
        if (element_count == 0
            && (descriptor.kind == exec::ParameterKind::Buffer
                || descriptor.kind == exec::ParameterKind::HandleBuffer)
            && device.has_value()
            && deformer_execution_plan_.has_value())
        {
            const auto* value =
                deformer_execution_plan_->value_for_endpoint(*source);
            if (value != nullptr && value->element_stride != 0) {
                element_count = device->bytes / value->element_stride;
            }
        }
        if (descriptor.kind == exec::ParameterKind::Buffer
            || descriptor.kind == exec::ParameterKind::HandleBuffer)
        {
            publish_deformer_output(
                source->owner, source->port, host, std::move(device),
                element_count);
            return;
        }
        deformer_values_[orlrig::deformer_value_id(*source)] =
            DeformerValueState{
                nullptr, std::move(device), element_count,
                int_value, float_value, handle_value};
    };
    const auto publish_mesh_output =
        [&](const exec::GraphOutputDescriptor& descriptor,
            exec::OrlBuffer* host,
            const std::optional<exec::DeviceBufferView>& device) {
        const auto* graph_output = active_graph().output(descriptor.id);
        if (graph_output == nullptr
            || (descriptor.semantic != "posed_positions"
                && descriptor.name != "posed_positions"))
        {
            return true;
        }
        auto* deformer =
            graph_context_.components().deformer(deformer_id);
        if (deformer == nullptr
            || graph_context_.scene().drawable_mgr == nullptr)
        {
            return true;
        }
        std::string mesh_name = deformer->mesh_name;
        if (mesh_name.empty()) {
            mesh_name = selection_.selected_mesh_name();
        }
        if (mesh_name.empty()) {
            return true;
        }
        auto* mesh = graph_context_.scene().drawable_mgr->find_mesh(
            mesh_name);
        if (mesh == nullptr) {
            return true;
        }
        const int offset = vertex_float_offset(*mesh);
        if (offset < 0) {
            return true;
        }
        if (device.has_value()) {
            double world_to_object[16] = {};
            const glm::mat4 to_object =
                glm::inverse(deformer->bind_model);
            float matrix_float[16] = {};
            std::memcpy(matrix_float, &to_object, sizeof(matrix_float));
            for (int index = 0; index < 16; ++index) {
                world_to_object[index] = matrix_float[index];
            }
            return context.write_mesh_positions_from_cuda(
                mesh_name, device->device_ptr, device->bytes,
                mesh->vcnt, mesh->comp_size,
                static_cast<std::uint32_t>(offset), world_to_object);
        }
        if (host == nullptr
            || !write_positions(*mesh, *host, deformer->bind_model))
        {
            return false;
        }
        return context.update_mesh(mesh_name, *mesh);
    };
    if (deformer_device_evaluation && segment.program.has_value()) {
        for (const auto& descriptor : segment.program->outputs()) {
            if (descriptor.source_parameter.empty()) {
                continue;
            }
            if (descriptor.kind != exec::ParameterKind::Buffer
                && descriptor.kind != exec::ParameterKind::HandleBuffer)
            {
                // Device-only scalar graph outputs are not currently
                // observable without a host transfer.  They are still
                // reported through the normal result path when the caller
                // requests host evaluation.
                continue;
            }
            const auto device = execution.device_buffer_view(
                descriptor.source_parameter);
            if (!device.has_value()) {
                return report_failure(
                    "deformer output device view is unavailable: "
                    + descriptor.name);
            }
            publish_result_value(
                descriptor, nullptr, device, 0,
                std::nullopt, std::nullopt, std::nullopt);
            if (!publish_mesh_output(descriptor, nullptr, device)) {
                return report_failure(
                    "deformer graph output could not update the mesh");
            }
        }
    } else if (result.has_value()
        && stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Deformer)
    {
        for (const auto& output : result->outputs) {
            publish_result_value(
                output.descriptor, output.buffer, output.device_view,
                output.buffer == nullptr ? 0 : output.buffer->count(),
                output.int_value, output.float_value,
                output.handle_value);
            if (!publish_mesh_output(
                    output.descriptor, output.buffer,
                    output.device_view))
            {
                return report_failure(
                    "deformer graph output could not update the mesh");
            }
        }
    }

    // Typed solver views write the internal Joint arena directly. Keep that
    // device allocation available to the deformer without forcing a
    // graph-level joints socket or a host readback.
    if (solver_device_evaluation
        && segment_index + 1 == orl_segments_.size())
    {
        auto device = execution.handle_joint_device_view();
        if (!device.has_value()) {
            // Scalar solver functions that use solver_context.joints rather
            // than typed handle views publish the same state through the
            // packed SolverContext allocation.
            device = graph_context_.scene_inputs()
                .solver_joints_device_view(execution);
        }
        if (!device.has_value()) {
            std::cerr << "Deformer: typed solver Joint device buffer is "
                         "unavailable\n";
            return report_failure(
                "typed solver Joint device buffer is unavailable");
        }
        graph_context_.set_computed_joints_device(
            device, graph_context_.scene_inputs()
                .computed_joints_buffer().count());
        // The persistent packed arena is the authoritative device state.
        // Prefer its current locator range for both downstream graph inputs
        // and viewport drawing. The handle view can refer to an older
        // per-execution allocation after a rebuild or rebind.
        std::optional<exec::DeviceBufferView> published_locator_device;
        const auto packed_device =
            execution.persistent_packed_device_view();
        const auto solver_context =
            graph_context_.scene_inputs().solver_context();
        if (packed_device.has_value()
            && solver_context.locator_count > 0
            && solver_context.locators_offset >= 0)
        {
            const auto locator_offset = static_cast<std::size_t>(
                solver_context.locators_offset);
            const auto locator_count = static_cast<std::size_t>(
                solver_context.locator_count);
            constexpr std::size_t locator_stride =
                orlrig::kLocatorStride;
            if (locator_offset <= packed_device->bytes
                && locator_count <=
                    (packed_device->bytes - locator_offset) / locator_stride)
            {
                published_locator_device = exec::DeviceBufferView{
                    packed_device->device_ptr
                        + static_cast<std::uint64_t>(locator_offset),
                    locator_count * locator_stride};
            }
        }
        if (!published_locator_device.has_value()) {
            published_locator_device =
                execution.handle_locator_device_view();
        }
        if (!published_locator_device.has_value()) {
            published_locator_device = graph_context_.scene_inputs()
                .solver_locators_device_view(execution);
        }
        const auto locator_count = solver_context.locator_count > 0
            ? static_cast<std::size_t>(solver_context.locator_count)
            : graph_context_.scene_inputs().handle_view_context()
                .locators.count;
        graph_context_.set_computed_locators_device(
            published_locator_device, locator_count);
        graph_context_.set_computed_solver_context_device(
            execution.persistent_packed_device_view());
    } else if (!solver_device_evaluation && stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver)
    {
        graph_context_.clear_computed_device_state();
    }

    if (fused_device_evaluation || deformer_device_evaluation) {
        // The solver result remains in CUDA/Vulkan-shared storage. Reading it
        // back here is unnecessary for the single fused segment.  Deformer
        // outputs are published as device leases above and are consumed by
        // later tasks or an explicit scene sink.
        return true;
    }

    std::string error;
    if (!graph_context_.commit_scene_writes(*result, true, &error)) {
        std::cerr << "Deformer: graph scene writeback failed: "
                  << error << '\n';
        return report_failure(
            "graph scene writeback failed: " + error);
    }
    if (stage_.has_value()
        && *stage_ == orlgraph::GraphStage::Solver
        && graph_context_.transform_hierarchy_plan().has_value())
    {
        bool has_parented_locator = false;
        for (const auto& node :
             graph_context_.transform_hierarchy_plan()->nodes)
        {
            if (node.kind == orlrig::ComponentKind::Locator
                && node.parent_index >= 0)
            {
                has_parented_locator = true;
                break;
            }
        }
        bool has_future_segment = false;
        bool current_segment_reached = false;
        for (const auto& step : execution_plan_) {
            if (step.kind != ExecutionStep::Kind::OrlSegment) {
                continue;
            }
            if (step.index == segment_index) {
                current_segment_reached = true;
                continue;
            }
            if (current_segment_reached) {
                has_future_segment = true;
                break;
            }
        }
        if (has_parented_locator && !has_future_segment) {
            std::vector<ComponentId> preserve_locators;
            if (evaluation_plan_ != nullptr) {
                for (const auto& region : evaluation_plan_->regions) {
                    for (const auto id : region.write_locators) {
                        if (std::find(
                                preserve_locators.begin(),
                                preserve_locators.end(), id)
                            == preserve_locators.end())
                        {
                            preserve_locators.push_back(id);
                        }
                    }
                }
            }
            graph_context_.synchronize_scene_input_values_preserving(
                preserve_locators);
            graph_context_.clear_computed_locators_device();
        }
    }
    return true;
}

bool GraphSceneRuntime::execute_runtime_node(
    vkkk::Context& context,
    const orlgraph::NodeInstance& instance,
    bool capture)
{
    const auto* definition =
        graph_context_.registry().find(instance.definition);
    if (definition == nullptr) {
        return false;
    }
    const auto runtime_name = definition->implementation.runtime_name;
    const auto found = runtime_adapters_.find(runtime_name);
    if (found == runtime_adapters_.end()) {
        std::cerr << "Deformer: unsupported runtime graph node '"
                  << definition->qualified_name << "'\n";
        return false;
    }
    return (this->*found->second)(context, instance, capture);
}

bool GraphSceneRuntime::execute_scene_input_adapter(
    vkkk::Context& context,
    const orlgraph::NodeInstance& instance,
    bool capture)
{
    (void)context;
    (void)capture;
    const auto* definition =
        graph_context_.registry().find(instance.definition);
    return definition != nullptr
        && resolve_scene_input_node(*definition, instance);
}

bool GraphSceneRuntime::execute_computed_joints_adapter(
    vkkk::Context& context,
    const orlgraph::NodeInstance& instance,
    bool capture)
{
    (void)context;
    (void)capture;
    const auto* definition =
        graph_context_.registry().find(instance.definition);
    // The computed-joints node is lowered as a read-only stage input when it
    // is connected to an ORL segment. If a graph contains only this node,
    // resolving the binding is the only runtime work required.
    return definition != nullptr
        && resolve_scene_input_node(*definition, instance);
}

bool GraphSceneRuntime::execute_lbs_capture_adapter(
    vkkk::Context& context,
    const orlgraph::NodeInstance& instance,
    bool capture)
{
    (void)context;
    if (!capture) {
        return true;
    }
    auto* deformer = graph_context_.components().deformer(deformer_id);
    std::string mesh_name = selection_.selected_mesh_name();
    if (mesh_name.empty() && deformer != nullptr) {
        mesh_name = deformer->mesh_name;
    }
    const auto* mesh = graph_context_.scene().drawable_mgr == nullptr
        ? nullptr
        : graph_context_.scene().drawable_mgr->find_mesh(mesh_name);
    const auto packed = graph_context_.components().packed_joints();
    if (deformer == nullptr || mesh == nullptr || packed.empty()) {
        return false;
    }
    auto& layer_runner = deformer_runner(instance.id);
    exec::OrlBuffer* host_input = nullptr;
    std::optional<exec::DeviceBufferView> device_input;
    std::string input_error;
    if (!resolve_deformer_input(
            instance, orlgraph::StableId{"bind_positions"},
            deformer->bind_positions, &host_input,
            &device_input, &input_error))
    {
        std::cerr << "Deformer: failed to resolve bind positions: "
                  << input_error << '\n';
        return false;
    }

    orlrig::RunnerStatus status;
    if (layer_runner.backend() == exec::Backend::Cuda
        && device_input.has_value())
    {
        status = layer_runner.capture_bind_device(
            *deformer, mesh->vcnt,
            selection_.selected_mesh_model(), packed);
    } else {
        const bool restored_for_fallback =
            layer_runner.backend() == exec::Backend::Cuda
            && !mesh->cpu_data_resident();
        if (restored_for_fallback
            && !graph_context_.scene().drawable_mgr->restore_cpu_mesh(
                &context, mesh_name))
        {
            std::cerr << "Deformer: CUDA bind fallback could not restore "
                         "mesh CPU data\n";
            return false;
        }
        orlrig::MeshData input;
        if (!extract_mesh(input, *mesh, selection_.selected_mesh_model())) {
            if (restored_for_fallback) {
                graph_context_.scene().drawable_mgr->release_cpu_mesh(
                    mesh_name);
            }
            return false;
        }
        status = layer_runner.capture_bind(*deformer, input, packed);
        if (restored_for_fallback) {
            graph_context_.scene().drawable_mgr->release_cpu_mesh(
                mesh_name);
        }
    }
    if (!status) {
        print_runner_errors(status.errors);
        return false;
    }
    deformer->bound = true;
    publish_deformer_output(
        instance.id,
        orlgraph::StableId{"inverse_binds"},
        &deformer->inverse_binds,
        std::nullopt,
        deformer->inverse_binds.count());
    dump_bind_snapshot(packed, deformer->inverse_binds);
    return true;
}

bool GraphSceneRuntime::execute_lbs_evaluate_adapter(
    vkkk::Context& context,
    const orlgraph::NodeInstance& instance,
    bool capture)
{
    (void)capture;
    auto* deformer = graph_context_.components().deformer(deformer_id);
    auto* weight = graph_context_.components().weight(weight_id);
    if (deformer == nullptr || weight == nullptr || !deformer->bound) {
        return false;
    }
    const auto packed = graph_context_.components().packed_joints();
    if (packed.empty()
        || packed.size() != deformer->inverse_binds.count())
    {
        return false;
    }
    std::string transaction_error;
    if (!graph_context_.ensure_stage_transaction_plan(&transaction_error)) {
        std::cerr << "Deformer: stage transaction unavailable: "
                  << transaction_error << '\n';
        return false;
    }
    const auto& transaction = *graph_context_.stage_transaction_plan();
    const orlgraph::StableId joints_channel{
        std::string{orlrig::kComputedJointsBinding}};
    if (!transaction.requires_channel(joints_channel)) {
        std::cerr << "Deformer: LBS requires computed joints channel\n";
        return false;
    }
    exec::OrlBuffer* host_input = nullptr;
    std::optional<exec::DeviceBufferView> device_input;
    std::string input_error;
    if (!resolve_deformer_input(
            instance, orlgraph::StableId{"bind_positions"},
            deformer->bind_positions, &host_input,
            &device_input, &input_error))
    {
        std::cerr << "Deformer: failed to resolve position input: "
                  << input_error << '\n';
        return false;
    }
    if (host_input == nullptr && !device_input.has_value()) {
        std::cerr << "Deformer: position input is unavailable\n";
        return false;
    }

    auto& layer_runner = deformer_runner(instance.id);
    const bool device_only = layer_runner.backend() == exec::Backend::Cuda;
    auto* host_joints =
        graph_context_.stage_channels().host_buffer(joints_channel);
    if (host_joints == nullptr) {
        host_joints = &graph_context_.scene_inputs().computed_joints_buffer();
    }
    auto device_joints =
        graph_context_.stage_channels().device_view(joints_channel);
    if (!device_joints.has_value()) {
        device_joints = graph_context_.computed_joints_device();
    }
    auto device_joint_count =
        graph_context_.stage_channels().element_count(joints_channel);
    if (device_joint_count == 0) {
        device_joint_count = graph_context_.computed_joints_device_count();
    }
    orlrig::RunnerStatus status;
    if (device_only) {
        if (device_input.has_value()) {
            if (device_joints.has_value()) {
                status = layer_runner.evaluate_device_from_positions(
                    *deformer, *weight, *device_input, *device_joints,
                    device_joint_count);
            } else {
                status = layer_runner.evaluate_device_from_positions(
                    *deformer, *weight, *device_input, *host_joints);
            }
        } else if (host_input == &deformer->bind_positions
            && device_joints.has_value())
        {
            status = layer_runner.evaluate_device(
                *deformer, *weight, *device_joints, device_joint_count);
        } else {
            status = layer_runner.evaluate_from_positions(
                *deformer, *weight, *host_input, *host_joints, true);
        }
    } else {
        status = layer_runner.evaluate_from_positions(
            *deformer, *weight, *host_input, *host_joints, false);
    }
    if (!status) {
        print_runner_errors(status.errors);
        return false;
    }

    std::optional<exec::DeviceBufferView> output_device;
    if (const auto found_output = layer_runner.output_device();
        found_output.has_value())
    {
        output_device = *found_output;
    }
    publish_deformer_output(
        instance.id,
        orlgraph::StableId{"posed_positions"},
        &layer_runner.output_positions(),
        output_device,
        layer_runner.output_positions().count());
    if (!is_graph_output_source(
            instance.id, orlgraph::StableId{"posed_positions"}))
    {
        return true;
    }

    auto& scene = graph_context_.scene();
    const std::string mesh_name = deformer->mesh_name;
    auto* mesh = scene.drawable_mgr == nullptr
        ? nullptr : scene.drawable_mgr->find_mesh(mesh_name);
    if (mesh == nullptr) {
        return false;
    }
    if (device_only) {
        const auto output_device = layer_runner.output_device();
        if (!output_device.has_value()) {
            std::cerr << "Deformer: CUDA output buffer is unavailable\n";
            return false;
        }
        const glm::mat4 to_object = glm::inverse(deformer->bind_model);
        float matrix_float[16] = {};
        std::memcpy(matrix_float, &to_object, sizeof(matrix_float));
        double world_to_object[16] = {};
        for (int index = 0; index < 16; ++index) {
            world_to_object[index] = static_cast<double>(matrix_float[index]);
        }
        const int offset = vertex_float_offset(*mesh);
        if (offset < 0 || !context.write_mesh_positions_from_cuda(
                mesh_name, output_device->device_ptr, output_device->bytes,
                mesh->vcnt, mesh->comp_size,
                static_cast<std::uint32_t>(offset), world_to_object))
        {
            std::cerr << "Deformer: CUDA-Vulkan mesh update failed for '"
                      << mesh_name << "'\n";
            return false;
        }
        if (!logged_rest) {
            std::cout << "Deformer: GPU-resident output committed to mesh\n";
            logged_rest = true;
        }
        return true;
    }

    const auto& output = layer_runner.output_positions();
    const bool restored_for_host_output =
        runner_.backend() == exec::Backend::Cuda
        && !mesh->cpu_data_resident();
    if (restored_for_host_output
        && !scene.drawable_mgr->restore_cpu_mesh(&context, mesh_name))
    {
        std::cerr << "Deformer: unable to restore mesh CPU data for "
                     "host-output fallback\n";
        return false;
    }
    if (!write_positions(*mesh, output, deformer->bind_model)) {
        if (restored_for_host_output) {
            scene.drawable_mgr->release_cpu_mesh(mesh_name);
        }
        std::cerr << "Deformer: failed to write mesh positions\n";
        return false;
    }
    const double delta = max_position_delta(
        deformer->bind_positions, output);
    if (!logged_rest) {
        std::cout << "Deformer: rest evaluate max |posed-bind|="
                  << delta << '\n';
        logged_rest = true;
    } else if (!logged_move && delta > 1.0e-3) {
        std::cout << "Deformer: mesh moved, max |posed-bind|="
                  << delta << '\n';
        dump_posed(deformer->bind_positions, output, *mesh);
        logged_move = true;
    }
    if (!context.update_mesh(mesh_name, *mesh)) {
        if (restored_for_host_output) {
            scene.drawable_mgr->release_cpu_mesh(mesh_name);
        }
        std::cerr << "Deformer: GPU mesh update failed for '"
                  << mesh_name << "'\n";
        return false;
    }
    if (restored_for_host_output) {
        scene.drawable_mgr->release_cpu_mesh(mesh_name);
    }
    return true;
}

bool GraphSceneRuntime::evaluate(vkkk::Context& context)
{
    if (!runtime_config.evaluate_orl) {
        return true;
    }
    return dispatch_graph(context, false);
}

} // namespace ORL
