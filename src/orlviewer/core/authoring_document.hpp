#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

#include "ORL/frame.h"
#include "orlgraph/graph_ir.hpp"
#include "orlrig/component_store.hpp"
#include "orlrig/mesh.hpp"
#include "scene_model.hpp"

namespace ORL::viewer_core
{

enum class MirrorAxis {
    X,
    Y,
    Z,
};

enum class AttachmentTargetKind {
    None,
    Joint,
    Locator,
};

struct ControllerAttachment {
    AttachmentTargetKind target_kind = AttachmentTargetKind::None;
    orlrig::ComponentId target;
    // Joint attachments use this as the controller's target-local setup
    // offset. Locator attachments always keep it identity: a locator
    // controller is a viewport proxy for the locator's own transform.
    glm::mat4 xform{1.0f};
    bool input_drives_target = false;
    // The controller was created automatically as the viewport
    // representation of a locator. The relationship is still a normal
    // controller attachment, but its lifecycle is owned by the locator.
    bool is_default = false;
};

// Renderer-independent authoring state for a rigging session.
//
// This class deliberately owns only logical data. It does not include Qt,
// Vulkan, vkkk, a window backend, or any renderer resource handles. The GUI
// adapter may mirror this state into display resources, while batch clients
// can use it directly.
class AuthoringDocument {
public:
    using ComponentId = orlrig::ComponentId;

    struct ChangeJournal {
        std::uint64_t generation = 0;
        std::vector<ComponentId> joints;
        std::vector<ComponentId> controllers;
        std::vector<ComponentId> locators;
        bool inventory_changed = false;
        bool relations_changed = false;

        bool empty() const {
            return joints.empty() && controllers.empty()
                && locators.empty() && !inventory_changed
                && !relations_changed;
        }
    };

    AuthoringDocument() = default;

    void clear();
    // Monotonic logical-state revision. It covers semantic mutations,
    // including payload edits that do not change ComponentStore topology.
    std::uint64_t revision() const { return revision_; }
    std::uint64_t inventory_revision() const {
        return inventory_revision_;
    }
    std::uint64_t relation_revision() const {
        return relation_revision_;
    }
    std::uint64_t authoring_input_revision() const {
        return authoring_input_revision_;
    }
    std::uint64_t runtime_pose_revision() const {
        return runtime_pose_revision_;
    }
    ChangeJournal take_change_journal();

    ComponentId create_joint(
        std::string name,
        const glm::vec3& world,
        ComponentId parent = {},
        std::string* error = nullptr);
    ComponentId create_joint(
        std::string name,
        const orlrig::Joint& joint);
    ComponentId create_locator(
        std::string name,
        const glm::vec3& world,
        std::string* error = nullptr);
    // A locator is a pure transform target; its viewport control is an
    // ordinary cross-shaped controller attached by the shared core.
    ComponentId create_locator(
        std::string name,
        const orlrig::Locator& locator);
    // Project loading uses this path to restore saved component identities
    // before restoring controller attachments.
    ComponentId create_locator_without_default_controller(
        std::string name,
        const glm::vec3& world,
        std::string* error = nullptr);
    ComponentId create_locator_without_default_controller(
        std::string name,
        const orlrig::Locator& locator);
    ComponentId create_controller(
        std::string name,
        const glm::vec3& world,
        std::string shape = "circle",
        std::string* error = nullptr);
    ComponentId create_controller(
        std::string name,
        const orlrig::Controller& controller,
        std::string shape = "circle",
        std::string* error = nullptr);
    ComponentId create_curve(std::string name);
    ComponentId create_weight(
        std::string name,
        orlrig::WeightData weight = {});
    ComponentId create_constraint(
        std::string name,
        orlrig::ConstraintData constraint = {});
    ComponentId create_deformer(
        std::string name,
        orlrig::DeformerData deformer = {});

    bool rename(
        ComponentId id,
        std::string new_name,
        std::string* error = nullptr);
    bool destroy(ComponentId id);
    bool destroy_joint_recursive(ComponentId root);
    bool set_joint_parent(
        ComponentId child,
        ComponentId parent = {},
        bool maintain_world = true,
        std::string* error = nullptr);
    bool set_joint_world_translation(
        ComponentId joint,
        const glm::vec3& world,
        std::string* error = nullptr);
    bool set_joint_world_xform(
        ComponentId joint,
        const glm::mat4& world,
        std::string* error = nullptr);

    bool attach_controller(
        ComponentId controller,
        ComponentId target,
        std::string* error = nullptr);
    bool attach_default_controller(
        ComponentId controller,
        ComponentId target,
        std::string* error = nullptr);
    bool detach_controller(ComponentId controller);
    ControllerAttachment* controller_attachment(ComponentId controller);
    const ControllerAttachment* controller_attachment(
        ComponentId controller) const;
    ComponentId attached_controller(ComponentId target) const;
    ComponentId default_controller(ComponentId target) const;
    bool is_default_controller(ComponentId controller) const;
    ComponentId ensure_locator_default_controller(
        ComponentId locator,
        std::string* error = nullptr);
    bool validate_controller_attachments(
        std::string* error = nullptr) const;
    glm::mat4 controller_world_xform(ComponentId controller) const;
    bool set_controller_world_xform(
        ComponentId controller,
        const glm::mat4& world,
        std::string* error = nullptr);
    bool set_controller_setup_world_xform(
        ComponentId controller,
        const glm::mat4& world,
        std::string* error = nullptr);
    bool apply_controller_inputs(std::string* error = nullptr);
    bool set_locator_world_xform(
        ComponentId locator,
        const glm::mat4& world,
        bool driven_write = false,
        bool pose_edit = false,
        std::string* error = nullptr);
    bool bind_transform_parent(
        ComponentId child,
        ComponentId parent,
        bool maintain_world = true,
        bool inherit_translation = true,
        bool inherit_rotation = true,
        bool inherit_scale = true,
        std::string* error = nullptr);
    bool clear_transform_parent(
        ComponentId child,
        bool maintain_world = true,
        std::string* error = nullptr);
    const orlrig::TransformParentRelation* transform_parent(
        ComponentId child) const;

    bool mirror_joints(
        const std::vector<ComponentId>& selected_joints,
        MirrorAxis axis,
        std::vector<ComponentId>* created = nullptr,
        std::string* error = nullptr);
    bool create_two_bone_ik(
        ComponentId end_joint,
        ComponentId* constraint_id = nullptr,
        ComponentId* target_controller = nullptr,
        ComponentId* pole_controller = nullptr,
        std::string* error = nullptr);

    bool convert_coordinate_frame(
        const Frame& from,
        const Frame& to,
        std::string* error = nullptr);

    // Graph modules and input mappings are authored project state. Runtime
    // registries, compiled plans, execution buffers, and device views stay
    // in the GUI/headless execution adapters.
    void set_graph(orlgraph::GraphModule module);
    void set_stage_graphs(
        orlgraph::GraphModule solver,
        orlgraph::GraphModule deformer);
    void ensure_stage_graphs();
    void reset_project_graphs();
    bool has_stage_graphs() const { return staged_graphs_; }
    orlgraph::GraphModule& graph() { return deformer_graph_; }
    const orlgraph::GraphModule& graph() const { return deformer_graph_; }
    orlgraph::GraphModule& solver_graph() { return solver_graph_; }
    const orlgraph::GraphModule& solver_graph() const {
        return solver_graph_;
    }
    orlgraph::GraphModule& stage_graph(orlgraph::GraphStage stage);
    const orlgraph::GraphModule& stage_graph(
        orlgraph::GraphStage stage) const;
    void touch_graph() {
        ++graph_revision_;
        touch_revision();
    }
    std::uint64_t graph_revision() const { return graph_revision_; }
    bool map_input(
        const orlgraph::StableId& graph_input,
        const orlgraph::StableId& scene_input,
        std::string* error = nullptr);
    bool map_input_by_binding(
        std::string_view graph_binding,
        std::string scene_binding,
        std::string* error = nullptr);
    bool unmap_input(
        const orlgraph::StableId& graph_input,
        std::string* error = nullptr);
    void clear_input_mappings() {
        if (!input_mappings_.empty()) {
            input_mappings_.clear();
            touch_graph();
        }
    }
    const std::map<orlgraph::StableId, orlgraph::StableId>&
    input_mappings() const { return input_mappings_; }

    // Neutral scene/object data is shared by batch and GUI sessions. A GUI
    // adapter can mirror it into vkkk::Scene without making vkkk part of the
    // core document.
    SceneModel& scene() { return scene_; }
    const SceneModel& scene() const { return scene_; }

    // Legacy project files may still carry mesh arrays. Headless load
    // migrates them into the geometry store; the pool itself never keeps
    // this copy.
    void set_pending_mesh_geometry(std::string name, orlrig::MeshData mesh);
    std::optional<orlrig::MeshData> take_pending_mesh_geometry(
        std::string_view name);
    void clear_pending_mesh_geometry();

    void set_role(std::string role, ComponentId id);
    ComponentId role(std::string_view role) const;
    const std::unordered_map<std::string, ComponentId>& roles() const {
        return roles_;
    }
    void clear_roles() {
        if (!roles_.empty()) {
            roles_.clear();
            touch_revision();
        }
    }

    bool select_components(
        const std::vector<ComponentId>& ids,
        bool add = false,
        std::string* error = nullptr);
    void clear_selection();
    const std::vector<ComponentId>& selection() const {
        return selected_components_;
    }
    std::uint64_t selection_revision() const {
        return selection_revision_;
    }
    bool is_component_selected(ComponentId id) const;

    const std::string* controller_shape(ComponentId id) const;
    bool set_controller_shape(
        ComponentId id,
        std::string shape,
        std::string* error = nullptr);

    const orlrig::ComponentStore& components() const { return components_; }
    orlrig::ComponentStore& components() { return components_; }

    const Frame& coordinate_frame() const { return coordinate_frame_; }
    // Deserialization hook: values being loaded are already expressed in the
    // stored frame, so changing the metadata must not numerically convert
    // them a second time.
    bool adopt_coordinate_frame(
        const Frame& frame,
        std::string* error = nullptr);
    bool set_coordinate_frame(
        const Frame& frame,
        std::string* error = nullptr);

private:
    void touch_revision() { ++revision_; }
    void record_inventory_change();
    void record_relation_change();
    void record_authoring_change(ComponentId id);
    void record_runtime_pose_change();
    bool set_error(std::string* error, std::string message) const;
    ComponentId create_locator_impl(
        std::string name,
        const orlrig::Locator& locator,
        bool create_default_controller,
        std::string* error);
    bool attach_controller_impl(
        ComponentId controller,
        ComponentId target,
        bool is_default,
        std::string* error);
    bool target_world_xform(ComponentId target, glm::mat4& world) const;
    bool set_locator_world_xform_internal(
        ComponentId locator,
        const glm::mat4& world,
        bool driven_write,
        bool pose_edit,
        std::string* error);
    bool is_locator_controller_attachment(
        ComponentId controller) const;
    void sync_locator_controller(
        ComponentId controller,
        const glm::mat4& world);
    bool set_target_world_xform(
        ComponentId target,
        const glm::mat4& world,
        std::string* error);
    std::string unique_name(std::string_view prefix) const;
    bool valid_controller_shape(std::string_view shape) const;
    static std::string normalized_shape(std::string_view shape);

    orlrig::ComponentStore components_;
    std::unordered_map<std::uint64_t, std::string> controller_shapes_;
    std::unordered_map<std::uint64_t, ControllerAttachment>
        controller_attachments_;
    std::unordered_map<std::uint64_t, ComponentId> target_controllers_;
    Frame coordinate_frame_ = frame_gl;
    SceneModel scene_;
    std::unordered_map<std::string, orlrig::MeshData> pending_mesh_geometry_;
    orlgraph::GraphModule solver_graph_;
    orlgraph::GraphModule deformer_graph_;
    bool staged_graphs_ = false;
    std::map<orlgraph::StableId, orlgraph::StableId> input_mappings_;
    std::unordered_map<std::string, ComponentId> roles_;
    std::vector<ComponentId> selected_components_;
    std::uint64_t graph_revision_ = 1;
    std::uint64_t selection_revision_ = 1;
    std::uint64_t revision_ = 1;
    std::uint64_t inventory_revision_ = 1;
    std::uint64_t relation_revision_ = 1;
    std::uint64_t authoring_input_revision_ = 1;
    std::uint64_t runtime_pose_revision_ = 1;
    std::uint64_t change_generation_ = 0;
    ChangeJournal pending_changes_;
};

} // namespace ORL::viewer_core
