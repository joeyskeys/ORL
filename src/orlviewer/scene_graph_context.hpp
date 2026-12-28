#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "ORL/frame.h"
#include "graph_scene_inputs.hpp"
#include "orlgraph/graph_ir.hpp"
#include "orlgraph/graph_validation.hpp"
#include "orlrig/evaluation.hpp"
#include "orlrig/hierarchy.hpp"
#include "orlrig/stage_transaction.hpp"
#include "orlrig/transform_hierarchy.hpp"

namespace ORL
{

struct ChangeSet {
    std::uint64_t generation = 0;
    std::uint64_t topology_revision = 0;
    std::uint64_t pose_revision = 0;
    bool full_evaluation = false;
    bool plan_invalidated = false;
    std::vector<ComponentId> joints;
    std::vector<ComponentId> controllers;
    std::vector<ComponentId> locators;
    std::vector<viewer_core::SceneObjectId> scene_objects;

    bool empty() const {
        return !full_evaluation && !plan_invalidated
            && pose_revision == 0
            && joints.empty() && controllers.empty() && locators.empty()
            && scene_objects.empty();
    }
};

// Runtime relationship between one viewport scene and its graph document.
// The graph IR stays scene-independent; this object owns the ephemeral
// mapping from graph interface inputs to the current scene. Staged editor
// documents keep the solver module separately while graph() remains the
// deformer/legacy runtime module.
class SceneGraphContext final {
public:
    using FrameSwitchCallback = std::function<bool(std::string*)>;
    using FrameRefreshCallback = std::function<bool(
        const Frame&, const Frame&, std::string*)>;

    SceneGraphContext(
        vkkk::Scene& scene, ComponentManager& components,
        Frame active_frame = frame_gl);

    const Frame& coordinate_frame() const {
        return components_.document().coordinate_frame();
    }
    std::uint64_t coordinate_frame_revision() const {
        return coordinate_frame_revision_;
    }
    // Convert the authoritative scene and rig representation to target while
    // preserving world-space semantics. The callbacks let the viewer quiesce
    // backend-owned state and refresh renderer resources without making the
    // core scene graph depend on a particular RHI.
    bool switch_coordinate_frame(
        const Frame& target, std::string* error = nullptr);
    void set_frame_switch_prepare_callback(FrameSwitchCallback callback) {
        frame_switch_prepare_ = std::move(callback);
    }
    void set_frame_switch_refresh_callback(FrameRefreshCallback callback) {
        frame_switch_refresh_ = std::move(callback);
    }
    // Stop execution owners before project loading replaces meshes,
    // components, or graph documents. This is required even when the
    // incoming project uses the current coordinate frame.
    bool prepare_project_load(std::string* error = nullptr);

    void set_graph(orlgraph::GraphModule module,
        orlgraph::NodeRegistry registry);
    void set_stage_graphs(orlgraph::GraphModule solver,
        orlgraph::GraphModule deformer,
        orlgraph::NodeRegistry registry);
    void ensure_stage_graphs();
    // Replace both editable stages with empty graphs while keeping the
    // registered node definitions available for a new project.
    void reset_project_graphs();
    bool has_stage_graphs() const {
        return components_.document().has_stage_graphs();
    }
    std::size_t graph_revision() const { return graph_revision_; }
    std::size_t graph_edit_revision() const { return graph_edit_revision_; }
    std::size_t evaluation_revision() const { return evaluation_revision_; }
    std::size_t scene_input_revision() const {
        return scene_inputs_.revision();
    }
    std::uint64_t inventory_revision() const {
        return document().inventory_revision();
    }
    std::uint64_t relation_revision() const {
        return document().relation_revision();
    }
    std::uint64_t authoring_input_revision() const {
        return document().authoring_input_revision();
    }
    std::uint64_t runtime_pose_revision() const {
        return document().runtime_pose_revision();
    }
    ChangeSet take_change_set();

    orlgraph::GraphModule& graph() { return graph_; }
    const orlgraph::GraphModule& graph() const { return graph_; }
    orlgraph::GraphModule& stage_graph(orlgraph::GraphStage stage);
    const orlgraph::GraphModule& stage_graph(orlgraph::GraphStage stage) const;
    // GraphModule is intentionally a lightweight value object and does not
    // maintain an edit counter. Call this after mutating either stage so
    // runtimes can invalidate their compiled plans.
    void touch_graph() {
        components_.document().touch_graph();
        observed_document_graph_revision_ =
            components_.document().graph_revision();
        ++graph_revision_;
        ++graph_edit_revision_;
        ++evaluation_revision_;
        mark_plan_invalidated();
    }
    // Detect graph edits made through the shared semantic document by a
    // headless/live/embedded client and invalidate GUI runtime plans.
    void sync_graph_revision();
    // Request evaluation without changing the graph. This is used when
    // kernels are re-enabled after authoring edits were made while disabled.
    void request_evaluation() {
        ++evaluation_revision_;
        pending_changes_.full_evaluation = true;
        pending_changes_.generation = ++change_generation_;
    }
    orlgraph::NodeRegistry& registry() { return registry_; }
    const orlgraph::NodeRegistry& registry() const { return registry_; }

    vkkk::Scene& scene() { return scene_; }
    const vkkk::Scene& scene() const { return scene_; }
    ComponentManager& components() { return components_; }
    const ComponentManager& components() const { return components_; }
    viewer_core::AuthoringDocument& document() {
        return components_.document();
    }
    const viewer_core::AuthoringDocument& document() const {
        return components_.document();
    }

    SceneInputCatalog& scene_inputs() { return scene_inputs_; }
    const SceneInputCatalog& scene_inputs() const { return scene_inputs_; }
    // Forced compatibility refresh for integrations that mutate component
    // payloads directly instead of using AuthoringDocument setters.
    void refresh_scene_inputs();
    void refresh_scene_inputs_preserving(
        const std::vector<ComponentId>& preserve_locators);
    // Revision-gated scene-input sync. Clean semantic revisions are a
    // no-op. Pose edits update packed values. Structural scene updates
    // rebuild the catalog.
    void synchronize_scene_inputs();
    void synchronize_scene_inputs_preserving(
        const std::vector<ComponentId>& preserve_locators);
    // Eval-mode value propagation. The catalog/layout and graph descriptors
    // are expected to have been built when evaluation was enabled; only pose
    // values and packed dirty ranges are updated after that point.
    void synchronize_scene_input_values();
    void synchronize_scene_input_values_preserving(
        const std::vector<ComponentId>& preserve_locators);
    bool ensure_hierarchy_plan(std::string* error = nullptr);
    const std::optional<orlrig::HierarchyPlan>& hierarchy_plan() const {
        return compiled_hierarchy_plan;
    }
    bool ensure_transform_hierarchy_plan(std::string* error = nullptr);
    const std::optional<orlrig::TransformHierarchyPlan>&
    transform_hierarchy_plan() const {
        return compiled_transform_hierarchy_plan_;
    }
    bool ensure_mixed_transform_hierarchy_plan(
        std::string* error = nullptr);
    const std::optional<orlrig::MixedTransformHierarchyPlan>&
    mixed_transform_hierarchy_plan() const {
        return compiled_mixed_transform_hierarchy_plan_;
    }
    bool apply_transform_hierarchy(std::string* error = nullptr);
    bool apply_transform_hierarchy_preserving(
        const std::vector<ComponentId>& preserve_locators,
        std::string* error = nullptr);
    const orlrig::HierarchyContext& hierarchy_context() const {
        return hierarchy_context_;
    }
    bool ensure_evaluation_plan(
        orlgraph::GraphStage stage, std::string* error = nullptr);
    std::shared_ptr<const orlrig::EvaluationPlan> evaluation_plan() const;
    orlrig::EvaluationPlanStatus evaluation_plan_status() const {
        return evaluation_plan_status_;
    }
    const std::vector<orlrig::EvaluationOrderConflict>&
    evaluation_order_conflicts() const {
        return evaluation_order_conflicts_;
    }
    bool locator_is_evaluation_destination(ComponentId id) const;
    exec::OrlBuffer& hierarchy_data() { return hierarchy_data_; }
    const exec::OrlBuffer& hierarchy_data() const {
        return hierarchy_data_;
    }
    orlrig::StageChannelRegistry& stage_channels() {
        return stage_channels_;
    }
    const orlrig::StageChannelRegistry& stage_channels() const {
        return stage_channels_;
    }
    const std::optional<orlrig::StageTransactionPlan>&
    stage_transaction_plan() const {
        return stage_transaction_plan_;
    }
    bool ensure_stage_transaction_plan(std::string* error = nullptr);
    bool publish_solver_output(
        const exec::GraphOutputValue& output,
        std::string* error = nullptr);

    void set_computed_joints_device(
        std::optional<exec::DeviceBufferView> view,
        std::size_t element_count);
    void clear_computed_joints_device();
    std::optional<exec::DeviceBufferView> computed_joints_device() const;
    std::size_t computed_joints_device_count() const;
    void set_computed_locators_device(
        std::optional<exec::DeviceBufferView> view,
        std::size_t element_count);
    void clear_computed_locators_device();
    std::optional<exec::DeviceBufferView> computed_locators_device() const;
    std::size_t computed_locators_device_count() const;
    void set_computed_solver_context_device(
        std::optional<exec::DeviceBufferView> view);
    void clear_computed_solver_context_device();
    std::optional<exec::DeviceBufferView>
    computed_solver_context_device() const;
    // Atomically invalidate every borrowed solver/deformer device view and
    // the corresponding stage publications before an execution owner is
    // rebuilt or destroyed.
    void clear_computed_device_state();

    // Map a graph interface input to a descriptor supplied by the current
    // scene. The mapping is intentionally explicit because graph bindings
    // such as "joints" are generic while scene bindings are namespaced.
    bool map_input(const orlgraph::StableId& graph_input,
        const orlgraph::StableId& scene_input,
        std::string* error = nullptr);
    bool map_input_by_binding(std::string_view graph_binding,
        std::string scene_binding, std::string* error = nullptr);
    void clear_input_mappings();
    const std::map<orlgraph::StableId, orlgraph::StableId>& input_mappings() const {
        return components_.document().input_mappings();
    }

    bool resolve_graph_input(const orlgraph::InterfacePort& graph_input,
        exec::GraphInputBinding& binding, std::string* error = nullptr);
    bool bind_graph_inputs(exec::OrlGraphExecution& execution);
    bool bind_graph_inputs(exec::OrlGraphExecution& execution,
        const orlgraph::GraphModule& module);
    bool bind_graph_inputs(exec::OrlGraphExecution& execution,
        const orlgraph::GraphModule& module,
        const exec::GraphInputResolver& resolver);
    bool commit_scene_writes(bool host_readback_complete,
        std::string* error = nullptr);
    bool commit_scene_writes(const exec::GraphEvaluationResult& result,
        bool host_readback_complete, std::string* error = nullptr);
    void acknowledge_pose_changes();

    // Evaluation is a posing session. The first call captures the edit-mode
    // rig as the blueprint. Later calls keep that blueprint. Leaving the
    // session writes it back and drops posing edits.
    void begin_pose_session();
    void end_pose_session();
    // Drop the captured blueprint without writing it. Used when the scene
    // itself is replaced, so the old snapshot cannot land on new components.
    void discard_pose_session();
    bool pose_session_active() const { return pose_blueprint_.has_value(); }

    orlgraph::ValidationResult validate() const;
    orlgraph::ValidationResult validate(orlgraph::GraphStage stage) const;
    bool has_runtime_node(std::string_view runtime_name) const;

    // Viewport operations are requested by input handlers and consumed by
    // graph runtime adapters during the ordered viewport update phase.
    bool request_operation(std::string operation);
    bool take_operation(std::string_view operation);
    // Rewrite find-node name parameters after a component rename so graph
    // nodes keep pointing at the same element.
    void retarget_element_name(std::string_view qualified_name,
        std::string_view old_name, std::string_view new_name);

private:
    bool set_error(std::string* error, std::string message) const;
    bool convert_scene_meshes(
        const Frame& from, const Frame& to, std::string* error);
    std::size_t hierarchy_signature() const;
    std::size_t evaluation_signature(orlgraph::GraphStage stage) const;
    std::map<std::uint64_t, std::size_t> capture_pose_snapshot() const;
    void invalidate_evaluation_plan();
    void update_change_set(bool force_compatibility_scan = false);
    void mark_plan_invalidated();
    void refresh_scene_inputs_impl(
        const std::vector<ComponentId>& preserve_locators,
        bool force_compatibility_scan);

    struct PoseBlueprint {
        struct JointChannel {
            ComponentId id;
            orlviewer::Joint value;
        };
        struct LocatorChannel {
            ComponentId id;
            glm::mat4 xform{1.0f};
        };
        struct ControllerChannel {
            ComponentId id;
            glm::mat4 input_xform{1.0f};
            bool has_attachment = false;
            bool input_drives_target = false;
        };

        std::vector<JointChannel> joints;
        std::vector<LocatorChannel> locators;
        std::vector<ControllerChannel> controllers;
        std::vector<orlrig::TransformParentRelation> parents;
    };

    vkkk::Scene& scene_;
    ComponentManager& components_;
    orlgraph::GraphModule& graph_;
    orlgraph::GraphModule& solver_graph_;
    SceneInputCatalog scene_inputs_;
    Frame active_frame_ = frame_gl;
    std::uint64_t coordinate_frame_revision_ = 1;
    FrameSwitchCallback frame_switch_prepare_;
    FrameRefreshCallback frame_switch_refresh_;
    orlrig::StageChannelRegistry stage_channels_;
    std::optional<orlrig::StageTransactionPlan> stage_transaction_plan_;
    std::size_t stage_transaction_graph_revision_ = 0;
    exec::OrlBuffer hierarchy_data_;
    orlrig::HierarchyContext hierarchy_context_;
    orlgraph::NodeRegistry registry_;
    std::set<std::string> pending_operations_;
    std::size_t graph_revision_ = 0;
    std::size_t graph_edit_revision_ = 0;
    std::size_t evaluation_revision_ = 0;
    std::uint64_t observed_document_graph_revision_ = 0;
    std::optional<orlrig::HierarchyPlan> compiled_hierarchy_plan;
    std::size_t compiled_hierarchy_signature = 0;
    std::optional<orlrig::TransformHierarchyPlan>
        compiled_transform_hierarchy_plan_;
    std::size_t compiled_transform_hierarchy_signature_ = 0;
    std::optional<orlrig::MixedTransformHierarchyPlan>
        compiled_mixed_transform_hierarchy_plan_;
    std::size_t compiled_mixed_transform_hierarchy_signature_ = 0;
    std::shared_ptr<const orlrig::EvaluationPlan> compiled_evaluation_plan_;
    std::size_t compiled_evaluation_signature_ = 0;
    orlrig::EvaluationPlanStatus evaluation_plan_status_ =
        orlrig::EvaluationPlanStatus::Success;
    std::vector<orlrig::EvaluationOrderConflict>
        evaluation_order_conflicts_;
    std::uint64_t topology_revision_ = 0;
    std::uint64_t pose_revision_ = 0;
    std::uint64_t change_generation_ = 0;
    ChangeSet pending_changes_;
    std::map<std::uint64_t, std::size_t> pose_snapshots_;
    std::map<viewer_core::SceneObjectId, glm::mat4>
        scene_object_pose_snapshots_;
    std::optional<PoseBlueprint> pose_blueprint_;
    std::size_t observed_topology_signature_ = 0;
    std::size_t observed_scene_input_revision_ = 0;
    std::uint64_t observed_document_revision_ = 0;
    std::uint64_t observed_scene_revision_ = 0;
    std::uint64_t observed_scene_relation_revision_ = 0;
    std::uint64_t observed_scene_pose_revision_ = 0;
    std::uint64_t observed_inventory_revision_ = 0;
    std::uint64_t observed_relation_revision_ = 0;
    std::uint64_t observed_authoring_input_revision_ = 0;
    std::uint64_t observed_runtime_pose_revision_ = 0;
    std::uint64_t synchronized_inventory_revision_ = 0;
    std::uint64_t synchronized_relation_revision_ = 0;
    std::uint64_t synchronized_authoring_input_revision_ = 0;
    std::uint64_t synchronized_runtime_pose_revision_ = 0;
    std::uint64_t synchronized_scene_revision_ = 0;
    std::uint64_t synchronized_scene_pose_revision_ = 0;
    std::uint64_t synchronized_coordinate_frame_revision_ = 0;
};

} // namespace ORL
