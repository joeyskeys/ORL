#pragma once

#include "graph_ir.hpp"

#include <optional>
#include <string>
#include <vector>

namespace orlrig
{

// A deformer graph is an ordered dataflow stack.  Unlike the solver
// EvaluationPlan, it does not infer component-writer conflicts: the graph
// edges already describe the order in which vertex buffers are transformed.
struct DeformerStage {
    orlgraph::StableId node_id;
    orlgraph::StableId definition_id;
    std::string name;
    bool runtime = false;
    bool capture = false;
    std::optional<orlgraph::StableId> position_input;
    std::optional<orlgraph::StableId> position_output;
};

struct DeformerStackPlan {
    // Complete graph order, including value/input nodes that surround the
    // actual deformer stages.
    std::vector<orlgraph::StableId> graph_order;
    std::vector<DeformerStage> stages;
    std::optional<orlgraph::StableId> final_position_stage;

    const DeformerStage* stage(const orlgraph::StableId& node_id) const;
    const DeformerStage* final_stage() const;
};

enum class DeformerStackStatus {
    Success,
    InvalidGraph,
    DependencyCycle,
    InvalidStack,
};

struct DeformerStackCompileResult {
    DeformerStackStatus status = DeformerStackStatus::Success;
    std::optional<DeformerStackPlan> plan;
    std::vector<std::string> errors;

    explicit operator bool() const {
        return status == DeformerStackStatus::Success
            && plan.has_value() && errors.empty();
    }
};

bool is_deformer_node(const orlgraph::NodeDefinition& definition);

DeformerStackCompileResult compile_deformer_stack(
    const orlgraph::GraphModule& graph,
    const orlgraph::NodeRegistry& registry);

} // namespace orlrig
