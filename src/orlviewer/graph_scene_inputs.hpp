#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "asset_mgr/scene.h"
#include "component_manager.hpp"
#include "orl_compute.hpp"
#include "orl_graph_exec.hpp"
#include "orlrig/handle_registry.hpp"

namespace ORL
{

std::string scene_joint_handle_binding(std::string_view name);
std::string scene_locator_handle_binding(std::string_view name);
std::string scene_mesh_handle_binding(std::string_view name);

struct SceneInputDescriptor {
    orlgraph::StableId id;
    std::string label;
    orlgraph::InterfacePort port;
    exec::ParameterKind kind = exec::ParameterKind::Unsupported;
    std::size_t element_stride = 0;
    std::string count_binding;
    bool host_backed = true;
    bool gpu_backed = false;
    std::string canonical_handle_type;
};

enum class SceneElementKind {
    Joint,
    Controller,
    Locator,
    Mesh,
};

// Resolves stable scene binding names to the current scene and rig data.
// The catalog owns packed host buffers where the viewer data does not already
// use an ORL-compatible ABI. It can be refreshed after scene edits.
class SceneInputCatalog final {
public:
    SceneInputCatalog(vkkk::Scene& scene, ComponentManager& components);

    void refresh();
    // Update only the value buffers used by an already-built catalog. This
    // deliberately does not rebuild descriptors, bindings, or scene layout;
    // it is the value propagation path used while the solver is posing.
    bool refresh_pose_values();
    bool refresh_pose_values(
        const std::vector<ComponentId>& joints,
        const std::vector<ComponentId>& locators,
        const std::vector<ComponentId>& controllers,
        const std::vector<viewer_core::SceneObjectId>&
            scene_objects = {});
    void invalidate_value_cache() {
        packed_joint_source_revision_ = 0;
        packed_locator_source_revision_ = 0;
        packed_controller_source_revision_ = 0;
        packed_mesh_source_revision_ = 0;
    }
    void set_coordinate_frame_revision(std::uint64_t revision);
    std::uint64_t coordinate_frame_revision() const {
        return coordinate_frame_revision_;
    }

    const std::vector<SceneInputDescriptor>& descriptors() const {
        return descriptors_;
    }
    const SceneInputDescriptor* find(const orlgraph::StableId& id) const;
    std::size_t revision() const { return revision_; }
    std::vector<std::string> element_names(SceneElementKind kind) const;
    std::optional<std::int64_t> resolve_element_handle(
        SceneElementKind kind, std::string_view name) const;

    bool make_interface_port(const orlgraph::StableId& id,
        orlgraph::InterfacePort* port, std::string* error = nullptr) const;
    // Enables the CUDA evaluation representation. The next refresh packs
    // scene arrays into one host arena; disabling it restores normal scene
    // buffer bindings for rig editing and CPU evaluation.
    bool set_cuda_evaluation(bool enabled);
    bool cuda_evaluation_enabled() const { return cuda_evaluation; }
    void set_gpu_context(vkkk::Context* context) { gpu_context_ = context; }
    bool ensure_cuda_inputs();
    // Binds the complete packed host arena as the persistent device state for
    // one CUDA execution. The execution retains the allocation across normal
    // graph-input rebinding.
    bool bind_persistent_packed_arena(
        exec::OrlGraphExecution& execution,
        std::string* error = nullptr);
    exec::PackedBufferView packed_arena_view();
    orlrig::HandleViewContext& handle_view_context();
    bool resolve(const orlgraph::InterfacePort& port,
        exec::GraphInputBinding& binding, std::string* error = nullptr);
    bool resolve_binding(std::string_view binding,
        exec::GraphInputBinding& result, std::string* error = nullptr);
    // The view is borrowed from the solver execution. Its owner must keep the
    // target allocation alive until the deformer has finished. Clearing either
    // typed view invalidates the complete fused device snapshot.
    void set_computed_joints_device(
        std::optional<exec::DeviceBufferView> view,
        std::size_t element_count);
    void clear_computed_joints_device();
    std::optional<exec::DeviceBufferView> computed_joints_device() const {
        return computed_joints_device_;
    }
    std::size_t computed_joints_device_count() const {
        return computed_joints_device_count_;
    }
    void set_computed_locators_device(
        std::optional<exec::DeviceBufferView> view,
        std::size_t element_count);
    void clear_computed_locators_device();
    std::optional<exec::DeviceBufferView> computed_locators_device() const {
        return computed_locators_device_;
    }
    std::size_t computed_locators_device_count() const {
        return computed_locators_device_count_;
    }
    void set_computed_solver_context_device(
        std::optional<exec::DeviceBufferView> view);
    void clear_computed_solver_context_device();
    std::optional<exec::DeviceBufferView>
    computed_solver_context_device() const {
        return computed_solver_context_device_;
    }
    exec::OrlBuffer& computed_joints_buffer() {
        return joints_;
    }
    const exec::OrlBuffer& computed_joints_buffer() const {
        return joints_;
    }
    bool bind_graph_inputs(exec::OrlGraphExecution& execution,
        const orlgraph::GraphModule& module);
    bool bind_solver_context(exec::OrlGraphExecution& execution,
        std::string* error = nullptr);
    orlrig::SolverContext solver_context() const;
    std::optional<exec::DeviceBufferView> solver_joints_device_view(
        exec::OrlGraphExecution& execution) const;
    std::optional<exec::DeviceBufferView> solver_locators_device_view(
        exec::OrlGraphExecution& execution) const;
    // Copies the host-side packed joint buffer back to component storage after
    // a graph evaluation that performed host readback. Device-only evaluation
    // must pass false and is rejected to avoid committing stale TRS values.
    bool commit_joints(bool host_readback_complete,
        std::string* error = nullptr);
    bool commit_mesh_transforms(bool host_readback_complete,
        std::string* error = nullptr);

private:
    enum class SourceKind {
        MeshPositions,
        MeshVertexCount,
        Joints,
        ComputedJoints,
        JointCount,
        WeightBuffer,
        WeightCount,
        InverseBinds,
        Locators,
        LocatorCount,
        LocatorXform,
        Controllers,
        ControllersCount,
        ControllerXform,
        ControllerCount,
        JointHandle,
        LocatorHandle,
        MeshHandle,
    };

    struct Source {
        SourceKind kind = SourceKind::Joints;
        ComponentId component;
        std::string object_name;
    };

    void add_descriptors();
    void add_buffer_descriptor(orlgraph::StableId id,
        std::string label, orlgraph::LogicalType element,
        orlgraph::Domain domain, orlgraph::Shape shape,
        std::string semantic, std::string coordinate_space,
        std::size_t element_stride, std::string count_binding,
        Source source);
    void add_scalar_descriptor(orlgraph::StableId id,
        std::string label, std::string semantic, Source source);
    void add_handle_descriptor(orlgraph::StableId id,
        std::string label, std::string canonical_type,
        std::string semantic, Source source);

    bool resolve_joint_handle_collection(
        std::string_view name_regex,
        bool count_only, exec::GraphInputBinding& result,
        std::string* error);
    bool pack_mesh_positions(const std::string& object_name,
        const std::string& binding);
    bool pack_joints();
    bool pack_locators();
    bool pack_controllers();
    bool pack_mesh_transforms();
    bool pack_locator(ComponentId id, const std::string& binding);
    bool pack_controller(ComponentId id, const std::string& binding);
    bool prepare_packed_inputs();
    exec::PackedBufferView packed_view(
        std::size_t offset, std::size_t bytes);
    void clear_computed_device_state();
    bool set_error(std::string* error, std::string message) const;

    struct PackedSolverInputs {
        std::vector<std::byte> storage;
        std::vector<ComponentId> joint_ids;
        std::vector<ComponentId> locator_ids;
        std::vector<ComponentId> controller_ids;
        std::vector<viewer_core::SceneObjectId> mesh_ids;
        std::size_t joints_offset = 0;
        std::size_t locators_offset = 0;
        std::size_t controllers_offset = 0;
        std::size_t meshes_offset = 0;
        std::uint64_t version = 1;
        std::vector<exec::PackedBufferRange> dirty_ranges;
        std::vector<std::byte> device_host_joints_snapshot;
        std::vector<std::byte> device_host_locators_snapshot;
        bool ready = false;
    };

    vkkk::Scene& scene_;
    ComponentManager& components_;
    std::vector<SceneInputDescriptor> descriptors_;
    std::unordered_map<std::string, Source> sources_;
    std::unordered_map<std::string, exec::OrlBuffer> mesh_positions_;
    std::unordered_map<std::string, exec::MeshPositionCompute>
        mesh_position_gpu_;
    std::unordered_map<std::string, exec::OrlBuffer> locator_xforms_;
    std::unordered_map<std::string, exec::OrlBuffer> controller_xforms_;
    std::unordered_map<std::string, exec::OrlBuffer>
        joint_handle_collections_;
    exec::OrlBuffer mesh_transforms_;
    exec::OrlBuffer joints_;
    std::optional<exec::DeviceBufferView> computed_joints_device_;
    std::size_t computed_joints_device_count_ = 0;
    std::optional<exec::DeviceBufferView> computed_locators_device_;
    std::size_t computed_locators_device_count_ = 0;
    std::optional<exec::DeviceBufferView> computed_solver_context_device_;
    std::uint64_t packed_joint_source_revision_ = 0;
    std::uint64_t packed_locator_source_revision_ = 0;
    std::uint64_t packed_controller_source_revision_ = 0;
    std::uint64_t packed_mesh_source_revision_ = 0;
    exec::OrlBuffer locators_;
    exec::OrlBuffer controllers_;
    std::vector<ComponentId> joint_ids_;
    std::vector<ComponentId> packed_joint_ids_;
    std::vector<ComponentId> locator_ids_;
    std::vector<ComponentId> controller_ids_;
    std::vector<viewer_core::SceneObjectId> mesh_ids_;
    PackedSolverInputs packed_solver_inputs;
    orlrig::HandleViewContext handle_view_context_;
    bool cuda_evaluation = false;
    bool persistent_device_state_ = false;
    vkkk::Context* gpu_context_ = nullptr;
    std::uint64_t coordinate_frame_revision_ = 1;
    std::size_t revision_ = 0;
};

} // namespace ORL
