#pragma once

#include "component_store.hpp"
#include "hierarchy.hpp"
#include "graph_ir.hpp"
#include "graph_schedule.hpp"
#include "transform_hierarchy.hpp"

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace orlrig
{

struct SolverRegion {
    orlgraph::StableId node_id;
    orlgraph::StableId definition_id;
    bool declared = false;
    bool global = true;
    bool stateful = false;
    bool supports_sparse_dispatch = false;
    orlgraph::PartialPropagation propagation =
        orlgraph::PartialPropagation::Full;

    std::vector<ComponentId> read_joints;
    std::vector<ComponentId> write_joints;
    std::vector<ComponentId> affected_joints;
    std::vector<ComponentId> read_controllers;
    std::vector<ComponentId> write_controllers;
    std::vector<ComponentId> read_locators;
    std::vector<ComponentId> write_locators;
    std::vector<std::uint64_t> read_mesh_objects;
    std::vector<std::uint64_t> write_mesh_objects;
    std::vector<orlgraph::StableId> read_resources;
    std::vector<orlgraph::StableId> write_resources;

    // Backend execution artifacts. These are per-region packed indices, not
    // a retained stable-ID-to-dense hierarchy map.
    std::vector<std::int64_t> read_packed_indices;
    std::vector<std::int64_t> write_packed_indices;
    std::vector<std::int64_t> affected_packed_indices;
    std::vector<std::size_t> dependencies;
    std::optional<std::int64_t> execution_order;
};

struct DirtyInputs {
    bool full_evaluation = false;
    std::vector<ComponentId> joints;
    std::vector<ComponentId> controllers;
    std::vector<ComponentId> locators;
    std::vector<std::uint64_t> mesh_objects;

    bool empty() const {
        return !full_evaluation && joints.empty()
            && controllers.empty() && locators.empty()
            && mesh_objects.empty();
    }
};

struct DirtyDispatchRange {
    std::uint32_t first = 0;
    std::uint32_t count = 0;
};

struct DynamicDispatchPlan {
    bool full_evaluation = false;
    std::vector<std::vector<std::size_t>> levels;
    std::vector<std::uint32_t> region_indices;
    std::vector<DirtyDispatchRange> cuda_ranges;
};

struct SolverDispatchRuntimeData {
    SolverDispatchContext context;
    std::vector<std::int64_t> data;
};

struct DynamicRegionMask {
    std::vector<std::uint64_t> words;
};

struct EvaluationPlan {
    std::uint64_t topology_revision = 0;
    std::uint64_t dependency_revision = 0;
    bool full_evaluation_required = false;
    bool stateful_evaluation_required = false;

    std::vector<SolverRegion> regions;
    std::vector<orlgraph::StableId> order;
    std::vector<std::vector<orlgraph::StableId>> batches;

    std::map<std::uint64_t, std::vector<orlgraph::StableId>>
        controller_regions;
    std::map<std::uint64_t, std::vector<orlgraph::StableId>>
        locator_regions;
    std::map<std::uint64_t, std::vector<orlgraph::StableId>>
        mesh_object_regions;
    std::map<std::uint64_t, std::vector<orlgraph::StableId>>
        joint_readers;
    std::map<std::uint64_t, std::vector<orlgraph::StableId>>
        joint_writers;
    // Reverse edges for the transform base layer.  Dirty propagation uses
    // these stable component IDs to reach parented locator consumers without
    // rebuilding the evaluation plan.
    std::map<std::uint64_t, std::vector<ComponentId>>
        transform_children;
    std::unordered_map<
        TransformNodeKey,
        std::vector<TransformNodeKey>,
        TransformNodeKeyHash>
        mixed_transform_children;

    // Compiled dirty-dispatch metadata. Bits use the dense index in
    // `regions`; successor masks include the source and preserve the
    // runtime's forward-pass-then-dependency-closure semantics.
    std::map<std::uint64_t, DynamicRegionMask> joint_seed_masks;
    std::map<std::uint64_t, DynamicRegionMask> controller_seed_masks;
    std::map<std::uint64_t, DynamicRegionMask> locator_seed_masks;
    std::map<std::uint64_t, DynamicRegionMask> mesh_object_seed_masks;
    DynamicRegionMask global_region_mask;
    DynamicRegionMask stateful_region_mask;
    DynamicRegionMask sparse_unsupported_mask;
    std::vector<DynamicRegionMask> successor_closure_masks;
    std::vector<std::vector<std::size_t>> batch_region_indices;

    const SolverRegion* region(
        const orlgraph::StableId& node_id) const;
    const std::vector<orlgraph::StableId>& regions_for_controller(
        ComponentId id) const;
    const std::vector<orlgraph::StableId>& regions_for_locator(
        ComponentId id) const;
    const std::vector<orlgraph::StableId>& regions_for_mesh_object(
        std::uint64_t id) const;
};

enum class EvaluationPlanStatus {
    Success,
    InvalidGraph,
    UnresolvedOrder,
    DependencyCycle,
};

struct EvaluationOrderConflict {
    std::string destination_kind;
    ComponentId destination;
    // Resource destinations do not have a rig component ID.  This remains
    // empty for joint/locator/controller conflicts.
    orlgraph::StableId destination_resource;
    std::string destination_name;
    std::vector<orlgraph::StableId> writers;
    std::vector<std::string> writer_names;
    struct Writer {
        orlgraph::StableId node_id;
        std::string name;
        std::optional<std::int64_t> execution_order;
        std::vector<ComponentId> read_joints;
        std::vector<ComponentId> write_joints;
        std::vector<ComponentId> read_locators;
        std::vector<ComponentId> write_locators;
        std::vector<orlgraph::StableId> read_resources;
        std::vector<orlgraph::StableId> write_resources;
        std::vector<orlgraph::StableId> hard_predecessors;
        std::vector<orlgraph::StableId> hard_successors;
    };
    struct Candidate {
        orlgraph::StableId before;
        orlgraph::StableId after;
    };
    std::vector<Writer> writer_details;
    std::vector<Candidate> candidates;
    std::string reason;
    bool pairwise = false;
};

struct EvaluationPlanCompileResult {
    EvaluationPlanStatus status = EvaluationPlanStatus::Success;
    std::optional<EvaluationPlan> plan;
    std::vector<std::string> errors;
    std::vector<EvaluationOrderConflict> order_conflicts;

    explicit operator bool() const {
        return status == EvaluationPlanStatus::Success
            && plan.has_value() && errors.empty()
            && order_conflicts.empty();
    }
};

EvaluationPlanCompileResult compile_evaluation_plan(
    const orlgraph::GraphModule& graph,
    const orlgraph::NodeRegistry& registry,
    const ComponentStore& components,
    const HierarchyPlan& hierarchy,
    const TransformHierarchyPlan* transform_hierarchy = nullptr,
    const MixedTransformHierarchyPlan* mixed_transform_hierarchy = nullptr,
    const std::map<std::string, std::uint64_t>& scene_objects = {});

DynamicDispatchPlan build_dynamic_dispatch_plan(
    const EvaluationPlan& plan, const DirtyInputs& dirty,
    double full_evaluation_threshold = 0.6);
DynamicDispatchPlan build_cuda_dispatch_plan(
    const EvaluationPlan& plan, const DirtyInputs& dirty,
    double full_evaluation_threshold = 0.6);
SolverDispatchRuntimeData pack_dynamic_dispatch_plan(
    const DynamicDispatchPlan& dispatch);

} // namespace orlrig
