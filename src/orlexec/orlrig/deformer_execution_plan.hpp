#pragma once

#include "graph_ir.hpp"

#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace orlrig
{

// A stable graph-local value identity. Values are deliberately independent of
// the value's current host/device residency and of its logical name.
orlgraph::StableId deformer_value_id(const orlgraph::Endpoint& endpoint);

enum class DeformerValueResidency {
    Host,
    Device,
    HostOrDevice,
};

enum class DeformerValueLifetime {
    Input,
    Transient,
    Escaped,
};

enum class DeformerExecutionKind {
    OrlFunction,
    Runtime,
    Builtin,
    Subgraph,
};

struct DeformerValue {
    orlgraph::StableId id;
    orlgraph::Endpoint source;
    orlgraph::LogicalType type;
    orlgraph::PortCardinality cardinality =
        orlgraph::PortCardinality::Scalar;
    orlgraph::Domain domain = orlgraph::Domain::constant();
    orlgraph::Shape shape = orlgraph::Shape::scalar();
    std::size_t element_stride = 0;
    std::string semantic;
    std::string coordinate_space;
    std::optional<orlgraph::StableId> producer;
    // A public output may expose storage supplied through a writable input
    // (for example output_positions -> posed_positions). In that case the
    // output is a second graph socket for the same allocation, not a new
    // buffer value.
    std::optional<orlgraph::StableId> storage_value;
    bool graph_input = false;
    bool graph_output = false;
    DeformerValueResidency residency =
        DeformerValueResidency::HostOrDevice;
    DeformerValueLifetime lifetime =
        DeformerValueLifetime::Transient;
    std::vector<orlgraph::StableId> consumers;
};

struct DeformerExecutionTask {
    orlgraph::StableId id;
    orlgraph::StableId definition;
    std::vector<orlgraph::StableId> node_ids;
    std::vector<orlgraph::StableId> input_values;
    std::vector<orlgraph::StableId> output_values;
    std::vector<orlgraph::StableId> resource_reads;
    std::vector<orlgraph::StableId> resource_writes;
    std::vector<orlgraph::StableId> predecessors;
    std::vector<orlgraph::StableId> successors;
    std::size_t level = 0;
    DeformerExecutionKind kind = DeformerExecutionKind::Runtime;
    bool device_capable = false;
    bool stateful = false;
    bool requires_barrier = false;
};

enum class DeformerDependencyKind {
    Data,
    Resource,
    Sequence,
    State,
    Alias,
};

struct DeformerDependencyEdge {
    orlgraph::StableId predecessor;
    orlgraph::StableId successor;
    DeformerDependencyKind kind = DeformerDependencyKind::Data;
};

struct DeformerBufferRequirement {
    orlgraph::StableId value;
    orlgraph::LogicalType type;
    orlgraph::Shape shape = orlgraph::Shape::scalar();
    std::size_t element_stride = 0;
    std::size_t first_level = 0;
    std::size_t last_level = 0;
    bool persistent = false;
    bool escaped = false;
    std::optional<orlgraph::StableId> alias_of;
};

struct DeformerMemoryAllocation {
    orlgraph::StableId value;
    std::size_t slot = 0;
    bool persistent = false;
};

struct DeformerMemoryPlan {
    std::vector<DeformerBufferRequirement> requirements;
    std::vector<DeformerMemoryAllocation> allocations;
    std::size_t transient_slot_count = 0;
};

struct DeformerExecutionPlan {
    std::size_t graph_revision = 0;
    std::size_t topology_revision = 0;
    std::size_t backend_capability_revision = 0;
    std::vector<orlgraph::StableId> graph_order;
    std::vector<std::vector<orlgraph::StableId>> levels;
    std::vector<DeformerValue> values;
    std::vector<DeformerExecutionTask> tasks;
    std::vector<DeformerDependencyEdge> dependency_edges;
    std::map<orlgraph::StableId, orlgraph::StableId> graph_output_values;
    DeformerMemoryPlan memory_plan;
    std::size_t graph_fingerprint = 0;

    const DeformerValue* value(
        const orlgraph::StableId& id) const;
    const DeformerValue* value_for_endpoint(
        const orlgraph::Endpoint& endpoint) const;
    const DeformerValue* node_output(
        const orlgraph::StableId& node,
        const orlgraph::StableId& port) const;
    const DeformerExecutionTask* task(
        const orlgraph::StableId& node) const;
    const DeformerValue* graph_output(
        const orlgraph::StableId& output) const;
};

enum class DeformerExecutionPlanStatus {
    Success,
    InvalidGraph,
    DependencyCycle,
    InvalidOutput,
    InvalidResourceDependency,
};

struct DeformerExecutionPlanCompileResult {
    DeformerExecutionPlanStatus status =
        DeformerExecutionPlanStatus::Success;
    std::optional<DeformerExecutionPlan> plan;
    std::vector<std::string> errors;

    explicit operator bool() const {
        return status == DeformerExecutionPlanStatus::Success
            && plan.has_value() && errors.empty();
    }
};

// Stage classification shared by transaction demand analysis and deformer
// execution planning. This replaces the old stack-owned predicate.
bool is_deformer_definition(const orlgraph::NodeDefinition& definition);

DeformerExecutionPlanCompileResult compile_deformer_execution_plan(
    const orlgraph::GraphModule& graph,
    const orlgraph::NodeRegistry& registry);

} // namespace orlrig
