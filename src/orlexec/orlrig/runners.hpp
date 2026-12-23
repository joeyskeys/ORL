#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/mat4x4.hpp>

#include "component_store.hpp"
#include "evaluation.hpp"
#include "handle_registry.hpp"
#include "hierarchy.hpp"
#include "locator.hpp"
#include "mesh.hpp"
#include "../orl_exec.hpp"
#include "runner_status.hpp"
#include "two_stage_runner.hpp"

namespace orlrig
{

class LbsRunner {
public:
    explicit LbsRunner(ORL::exec::Backend backend = ORL::exec::Backend::Cpu);

    RunnerStatus capture_bind(DeformerData& deformer,
        const MeshData& mesh,
        const std::vector<Joint>& joints);
    RunnerStatus capture_bind(DeformerData& deformer,
        const MeshData& mesh,
        ORL::exec::OrlBuffer& joints);
    // LBS capture only computes inverse joint bind matrices; the mesh
    // positions are retained as a device-resident input for the later
    // deformer evaluation.
    RunnerStatus capture_bind_device(DeformerData& deformer,
        std::size_t vertex_count, const glm::mat4& model,
        const std::vector<Joint>& joints);
    RunnerStatus capture_bind_device(DeformerData& deformer,
        std::size_t vertex_count, const glm::mat4& model,
        ORL::exec::OrlBuffer& joints);
    RunnerStatus evaluate(DeformerData& deformer,
        WeightData& weights,
        const std::vector<Joint>& joints,
        bool device_only = false);
    RunnerStatus evaluate(DeformerData& deformer,
        WeightData& weights,
        ORL::exec::OrlBuffer& joints,
        bool device_only = false);
    // Evaluates this LBS layer from an arbitrary position buffer. The input
    // may be the bind buffer or the output of a preceding deformer layer.
    RunnerStatus evaluate_from_positions(
        DeformerData& deformer,
        WeightData& weights,
        ORL::exec::OrlBuffer& input_positions,
        ORL::exec::OrlBuffer& joints,
        bool device_only = false);
    // Uses an already published CUDA Joint view from a preceding solver
    // execution. The view is borrowed and must remain alive through the
    // deformer evaluation.
    RunnerStatus evaluate_device(
        DeformerData& deformer,
        WeightData& weights,
        ORL::exec::DeviceBufferView joints,
        std::size_t joint_count);
    // Device-only chaining variants. The position view is borrowed from the
    // preceding deformer layer and remains valid while this runner lives.
    RunnerStatus evaluate_device_from_positions(
        DeformerData& deformer,
        WeightData& weights,
        ORL::exec::DeviceBufferView input_positions,
        ORL::exec::DeviceBufferView joints,
        std::size_t joint_count);
    RunnerStatus evaluate_device_from_positions(
        DeformerData& deformer,
        WeightData& weights,
        ORL::exec::DeviceBufferView input_positions,
        ORL::exec::OrlBuffer& joints);
    // Complete an asynchronous CUDA launch without forcing a host readback.
    // The caller uses this before discarding the runner or its borrowed
    // device output view during runtime reconfiguration.
    RunnerStatus synchronize();
    RunnerStatus readback();

    ORL::exec::Backend backend() const { return compute_backend; }
    ORL::exec::OrlBuffer& output_positions() { return output; }
    const ORL::exec::OrlBuffer& output_positions() const { return output; }
    std::optional<ORL::exec::DeviceBufferView> output_device();

private:
    RunnerStatus ensure_programs(const std::string& type);
    RunnerStatus bind_capture(ORL::exec::OrlBuffer& joints,
        DeformerData& deformer);
    RunnerStatus bind_deform(ORL::exec::OrlBuffer& joints,
        DeformerData& deformer,
        WeightData& weights,
        std::int64_t vertex_count,
        ORL::exec::OrlBuffer* input_positions = nullptr,
        std::optional<ORL::exec::DeviceBufferView> input_device = std::nullopt);
    RunnerStatus bind_deform_device(
        ORL::exec::DeviceBufferView joints,
        std::size_t joint_count,
        DeformerData& deformer,
        WeightData& weights,
        std::int64_t vertex_count,
        std::optional<ORL::exec::DeviceBufferView> input_positions =
            std::nullopt);

    ORL::exec::Backend compute_backend;
    std::string compiled_type;
    std::optional<ORL::exec::OrlProgram> capture_program;
    std::optional<ORL::exec::OrlExecution> capture_execution;
    std::optional<ORL::exec::OrlProgram> deform_program;
    std::optional<ORL::exec::OrlExecution> deform_execution;
    std::optional<ORL::exec::OrlProgram> deform_device_program;
    std::optional<ORL::exec::OrlExecution> deform_device_execution;
    ORL::exec::OrlBuffer joints;
    ORL::exec::OrlBuffer solver_locators;
    ORL::exec::OrlBuffer solver_controllers;
    ORL::exec::OrlBuffer solver_context_storage;
    ORL::exec::OrlBuffer output;
    std::int64_t last_vertex_count = 0;
    bool last_evaluation_used_device_joints = false;
};

class AutoWeightRunner {
public:
    AutoWeightRunner(std::string algorithm,
        ORL::exec::Backend backend = ORL::exec::Backend::Cpu);

    bool set_algorithm(std::string_view name);
    const std::string& algorithm() const { return algorithm_name; }
    // Host buffers are a copy of a standalone compute result. Device views,
    // when set, are that result's CUDA allocations and are bound instead of
    // uploaded. The producing execution must outlive this call.
    struct PublishedCsr {
        const ORL::exec::OrlBuffer* offsets = nullptr;
        const ORL::exec::OrlBuffer* neighbors = nullptr;
        std::optional<ORL::exec::DeviceBufferView> offsets_device;
        std::optional<ORL::exec::DeviceBufferView> neighbors_device;
    };

    RunnerStatus run(const MeshData& mesh,
        const std::vector<Joint>& joints,
        const MeshCsrData* csr,
        WeightData& weights,
        double dropoff,
        const PublishedCsr* published = nullptr);
    RunnerStatus run_device(
        ORL::exec::DeviceBufferView positions,
        std::size_t vertex_count,
        const std::vector<Joint>& joints,
        const MeshCsrData* csr,
        WeightData& weights,
        double dropoff,
        const PublishedCsr* published = nullptr);

private:
    RunnerStatus ensure_program();

    std::string algorithm_name;
    ORL::exec::Backend compute_backend;
    std::optional<ORL::exec::OrlProgram> program;
    std::optional<ORL::exec::OrlExecution> execution;
    ORL::exec::OrlBuffer positions;
    ORL::exec::OrlBuffer packed_joints;
    ORL::exec::OrlBuffer offsets;
    ORL::exec::OrlBuffer neighbors;
    ORL::exec::OrlBuffer radii;
    ORL::exec::OrlBuffer scratch;
};

class SolverRunner {
public:
    explicit SolverRunner(ORL::exec::Backend backend = ORL::exec::Backend::Cpu);

    RunnerStatus evaluate_two_bone(std::vector<Joint>& joints,
        std::int64_t root,
        std::int64_t mid,
        std::int64_t end,
        const Locator& target,
        const Locator& pole);
    RunnerStatus evaluate_two_bone(ORL::exec::OrlBuffer& joints,
        std::int64_t root,
        std::int64_t mid,
        std::int64_t end,
        const Locator& target,
        const Locator& pole);
    RunnerStatus evaluate_two_bone(std::vector<Joint>& joints,
        std::int64_t root,
        std::int64_t mid,
        std::int64_t end,
        const Controller& target,
        const Controller& pole);
    RunnerStatus set_hierarchy_plan(const HierarchyPlan& plan);
    const std::optional<HierarchyPlan>& hierarchy_plan() const {
        return compiled_hierarchy_plan;
    }
    RunnerStatus evaluate_two_bone(ComponentStore& components,
        ComponentId root,
        ComponentId mid,
        ComponentId end,
        const Locator& target,
        const Locator& pole);

private:
    RunnerStatus ensure_program();

    ORL::exec::Backend compute_backend;
    std::optional<ORL::exec::OrlProgram> program;
    std::optional<ORL::exec::OrlExecution> execution;
    ORL::exec::OrlBuffer packed_joints;
    ORL::exec::OrlBuffer target_xform;
    ORL::exec::OrlBuffer pole_xform;
    ORL::exec::OrlBuffer solver_locators;
    ORL::exec::OrlBuffer solver_context_storage;
    ORL::exec::OrlBuffer hierarchy_data;
    HandleViewContext handle_view_context;
    HierarchyContext hierarchy_context;
    std::optional<HierarchyPlan> compiled_hierarchy_plan;
};

using SolverRegionCallback = std::function<RunnerStatus(const SolverRegion&)>;

RunnerStatus dispatch_cpu_levels(
    const EvaluationPlan& plan,
    const DynamicDispatchPlan& dispatch,
    const SolverRegionCallback& callback);

RunnerStatus compute_world_matrices_parallel(
    const HierarchyPlan& hierarchy,
    const ComponentStore& components,
    std::vector<glm::mat4>* world_matrices);

} // namespace orlrig
