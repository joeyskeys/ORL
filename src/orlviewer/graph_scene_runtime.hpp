#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include "scene_graph_context.hpp"
#include "selection.hpp"
#include "../orlexec/orlrig/deformer_execution_plan.hpp"
#include "../orlexec/orl_exec.hpp"
#include "../orlexec/orl_graph_exec.hpp"
#include "../orlexec/orlrig/runners.hpp"
#include "scene_mesh_batches.hpp"

namespace vkkk
{
class Context;
}

namespace ORL
{

// Executes a graph stage through backend-selected ORL segments and registered
// runtime adapters, then publishes the resulting scene state.
class GraphSceneRuntime final {
public:
    GraphSceneRuntime(SceneGraphContext& graph_context,
        const Selection& selection, ComponentId deformer_id,
    ComponentId weight_id,
    std::optional<orlgraph::GraphStage> stage = std::nullopt);
    ~GraphSceneRuntime();
    GraphSceneRuntime(const GraphSceneRuntime&) = delete;
    GraphSceneRuntime& operator=(const GraphSceneRuntime&) = delete;
    GraphSceneRuntime(GraphSceneRuntime&& other) noexcept;
    GraphSceneRuntime& operator=(GraphSceneRuntime&&) = delete;

    bool set_type(std::string_view name);
    void set_mesh(std::string name);
    void set_mesh_batches(SceneMeshBatches& batches) {
        mesh_batches_ = &batches;
    }
    // Project loads can replace role components while preserving the runtime
    // object. Rebind the runtime to the newly loaded shared data.
    void set_component_ids(ComponentId deformer_id, ComponentId weight_id);
    void request_bind();
    void unbind();
    // Discard cached segment artifacts on the next plan rebuild. Tab and
    // ordinary graph edits keep unchanged compiled segments.
    void request_full_rebuild();
    // Quiesce backend work before the scene graph changes coordinate basis.
    // The caller owns the surrounding viewer transaction and will convert
    // authoritative host data after this returns.
    bool prepare_coordinate_frame_switch(
        vkkk::Context& context, std::string* error = nullptr);
    void on_update(vkkk::Context& context);
    bool has_active_graph_content() const;

    struct Diagnostics {
        bool plan_rebuilt = false;
        bool fused_execution = false;
        bool full_evaluation = false;
        bool clean_fast_path = false;
        std::size_t dirty_joint_count = 0;
        std::size_t dirty_controller_count = 0;
        std::size_t dirty_locator_count = 0;
        std::size_t dirty_mesh_object_count = 0;
        std::size_t segment_count = 0;
        std::size_t compiled_segment_count = 0;
        std::size_t reused_segment_count = 0;
        std::size_t evaluated_segments = 0;
        std::size_t skipped_segments = 0;
        std::size_t dispatch_region_count = 0;
        double orl_upload_ms = 0.0;
        double orl_kernel_ms = 0.0;
        double orl_download_ms = 0.0;
        double orl_total_ms = 0.0;
        std::size_t orl_upload_calls = 0;
        std::size_t orl_upload_bytes = 0;
        std::size_t orl_download_calls = 0;
        std::size_t orl_download_bytes = 0;
    };

    const Diagnostics& diagnostics() const noexcept {
        return diagnostics_;
    }

private:
    struct OrlSegment {
        orlgraph::GraphModule graph;
        std::optional<exec::OrlGraphProgram> program;
        std::optional<exec::OrlGraphExecution> execution;
        std::optional<exec::OrlBuffer> dispatch_selection;
        // A segment is a lowered view of the original graph.  These maps
        // preserve the value identity at runtime when a graph edge crosses
        // an ORL/runtime segment boundary.  The temporary graph input/output
        // sockets are only transport endpoints; they are not user-visible
        // graph ports.
        std::map<orlgraph::StableId, orlgraph::Endpoint> input_sources;
        std::map<orlgraph::StableId, orlgraph::Endpoint> output_sources;
        std::vector<orlgraph::StableId> node_ids;
        std::vector<orlgraph::StableId> region_nodes;
        std::map<std::string, std::string> runtime_output_expressions;
        orlcomp::GraphLoweringOptions lowering_options;
        bool fused_solver = false;
        bool device_dispatch = false;
        bool compile_requested = false;
        exec::Backend compiled_backend = exec::Backend::Cpu;
        std::string compile_key;
    };

    struct ExecutionStep {
        enum class Kind {
            OrlSegment,
            RuntimeNode,
        };

        Kind kind = Kind::RuntimeNode;
        std::size_t index = 0;
        orlgraph::StableId node_id;
    };

    // The viewport stores features in a vector and moves them. A member
    // pointer remains valid after those moves; a lambda capturing this would
    // retain the address of the temporary feature.
    using RuntimeAdapter = bool (GraphSceneRuntime::*)(
        vkkk::Context&, const orlgraph::NodeInstance&, bool);

    bool ensure_lbs_graph();
    bool setup(vkkk::Context& context);
    bool evaluate(vkkk::Context& context);
    bool has_lbs_nodes() const;
    bool has_orl_nodes() const;
    bool ensure_execution_plan(
        const orlgraph::ValidationResult& validation,
        std::string* error);
    bool build_orl_segment(
        const std::vector<orlgraph::StableId>& node_ids,
        std::size_t segment_index,
        const std::vector<orlgraph::StableId>& evaluation_region_order,
        bool fused_solver,
        std::string* error);
    bool compile_orl_segment(
        OrlSegment& segment,
        std::size_t segment_index,
        std::string* error);
    bool compile_prepared_orl_segments(std::string* error);
    std::string segment_compile_key(const OrlSegment& segment) const;
    void reuse_compiled_orl_segments(std::vector<OrlSegment>& previous);
    bool execute_orl_segment(
        vkkk::Context& context, std::size_t segment_index);
    bool materialize_device_state(
        bool disable_cuda, std::string* error = nullptr);
    bool segment_is_clean(std::size_t segment_index) const;
    bool execute_runtime_node(
        vkkk::Context& context,
        const orlgraph::NodeInstance& instance,
        bool capture);
    bool execute_scene_input_adapter(
        vkkk::Context& context,
        const orlgraph::NodeInstance& instance,
        bool capture);
    bool execute_computed_joints_adapter(
        vkkk::Context& context,
        const orlgraph::NodeInstance& instance,
        bool capture);
    bool execute_lbs_capture_adapter(
        vkkk::Context& context,
        const orlgraph::NodeInstance& instance,
        bool capture);
    bool execute_lbs_evaluate_adapter(
        vkkk::Context& context,
        const orlgraph::NodeInstance& instance,
        bool capture);
    orlrig::LbsRunner& deformer_runner(
        const orlgraph::StableId& node_id);
    bool resolve_deformer_input(
        const orlgraph::NodeInstance& instance,
        const orlgraph::StableId& input_port,
        exec::OrlBuffer& bind_positions,
        exec::OrlBuffer** host_positions,
        std::optional<exec::DeviceBufferView>* device_positions,
        std::string* error);
    void publish_deformer_output(
        const orlgraph::StableId& node,
        const orlgraph::StableId& port,
        exec::OrlBuffer* host,
        std::optional<exec::DeviceBufferView> device,
        std::size_t element_count);
    bool is_graph_output_source(
        const orlgraph::StableId& node,
        const orlgraph::StableId& port) const;
    void clear_deformer_value_state();
    bool resolve_scene_input_node(
        const orlgraph::NodeDefinition& definition,
        const orlgraph::NodeInstance& instance);
    bool prepare_lbs_inputs(std::string* error);
    bool dispatch_graph(vkkk::Context& context, bool capture);
    void report_compile_error(const std::string& message);
    bool add_scene_execution_input(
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
        bool buffer_type = false,
        bool scalar_value = false);
    bool prepare_runtime_output_expressions(
        orlgraph::GraphModule& module,
        const std::set<orlgraph::StableId>& node_ids,
        std::map<std::string, std::string>* expressions,
        std::string* error);
    bool add_segment_connection(
        const orlgraph::GraphModule& source,
        OrlSegment& destination,
        const orlgraph::Connection& connection,
        const std::set<orlgraph::StableId>& node_ids,
        std::string* error);
    std::size_t graph_fingerprint() const;
    std::string runtime_output_key(
        const orlgraph::StableId& node,
        const orlgraph::StableId& port) const;
    void register_runtime_adapters();
    void report_evaluation_failure(const std::string& message);
    orlgraph::GraphModule& active_graph();
    const orlgraph::GraphModule& active_graph() const;

    SceneGraphContext& graph_context_;
    const Selection& selection_;
    ComponentId deformer_id;
    ComponentId weight_id;
    std::optional<orlgraph::GraphStage> stage_;
    std::string type_name{"lbs"};
    orlrig::LbsRunner runner_;
    std::map<orlgraph::StableId, orlrig::LbsRunner> deformer_runners_;
    struct DeformerValueState {
        exec::OrlBuffer* host = nullptr;
        std::optional<exec::DeviceBufferView> device;
        std::size_t element_count = 0;
        std::optional<std::int64_t> int_value;
        std::optional<double> float_value;
        std::optional<exec::HandleValue> handle_value;
    };
    std::map<orlgraph::StableId, DeformerValueState> deformer_values_;
    std::map<std::string, RuntimeAdapter> runtime_adapters_;
    std::vector<OrlSegment> orl_segments_;
    std::vector<ExecutionStep> execution_plan_;
    std::size_t planned_graph_revision_ = 0;
    std::size_t planned_scene_revision_ = 0;
    std::size_t planned_graph_fingerprint_ = 0;
    std::uint64_t planned_evaluation_dependency_revision_ = 0;
    exec::Backend planned_backend_ = exec::Backend::Cpu;
    std::size_t observed_graph_edit_revision_ = 0;
    std::size_t observed_evaluation_revision_ = 0;
    bool execution_plan_ready_ = false;
    bool force_full_rebuild_ = false;
    bool graph_active_ = false;
    std::shared_ptr<const orlrig::EvaluationPlan> evaluation_plan_;
    std::optional<orlrig::DeformerExecutionPlan> deformer_execution_plan_;
    ChangeSet active_change_set_;
    orlrig::DynamicDispatchPlan active_dispatch_;
    orlrig::SolverDispatchRuntimeData active_dispatch_data_;
    bool logged_rest = false;
    bool logged_move = false;
    bool logged_fused_execution = false;
    std::string reportedPlanError;
    std::size_t reportedPlanRevision = 0;
    std::size_t reportedEvaluationRevision = 0;
    std::string fusion_diagnostic_;
    bool owns_device_views_ = true;
    bool device_state_materialized_ = false;
    Diagnostics diagnostics_{};
    SceneMeshBatches* mesh_batches_ = nullptr;
};

} // namespace ORL
