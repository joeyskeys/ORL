#include "deformer_stack.hpp"

#include "graph_schedule.hpp"
#include "graph_validation.hpp"

#include <algorithm>
#include <string_view>
#include <utility>

namespace orlrig
{
namespace
{

bool has_capability(const orlgraph::NodeDefinition& definition,
    std::string_view capability)
{
    return std::find(
        definition.capabilities.begin(), definition.capabilities.end(),
        capability) != definition.capabilities.end();
}

bool is_point_buffer(const orlgraph::Port& port)
{
    return port.cardinality == orlgraph::PortCardinality::Buffer
        && port.type.kind == orlgraph::LogicalTypeKind::Buffer
        && port.type.element != nullptr
        && port.type.element->kind == orlgraph::LogicalTypeKind::Point;
}

std::optional<orlgraph::StableId> find_position_input(
    const orlgraph::NodeDefinition& definition)
{
    for (const auto& port : definition.inputs) {
        if (!is_point_buffer(port)) {
            continue;
        }
        if (port.name == "input_positions"
            || port.name == "bind_positions"
            || port.semantic == "positions"
            || port.semantic == "bind_positions")
        {
            return port.id;
        }
    }
    return std::nullopt;
}

std::optional<orlgraph::StableId> find_position_output(
    const orlgraph::NodeDefinition& definition)
{
    for (const auto& port : definition.outputs) {
        if (!is_point_buffer(port)) {
            continue;
        }
        if (port.name == "output_positions"
            || port.name == "posed_positions"
            || port.semantic == "positions"
            || port.semantic == "posed_positions")
        {
            return port.id;
        }
    }
    return std::nullopt;
}

void append_validation_errors(
    const orlgraph::ValidationResult& validation,
    std::vector<std::string>* errors)
{
    for (const auto& diagnostic : validation.diagnostics) {
        if (diagnostic.severity == orlgraph::DiagnosticSeverity::Error) {
            errors->push_back(diagnostic.code + ": " + diagnostic.message);
        }
    }
    for (const auto& error : validation.schedule.errors) {
        errors->push_back("ORLGRAPH_SCHEDULE: " + error);
    }
}

} // namespace

const DeformerStage* DeformerStackPlan::stage(
    const orlgraph::StableId& node_id) const
{
    const auto found = std::find_if(
        stages.begin(), stages.end(),
        [&node_id](const DeformerStage& value) {
            return value.node_id == node_id;
        });
    return found == stages.end() ? nullptr : &*found;
}

const DeformerStage* DeformerStackPlan::final_stage() const
{
    return final_position_stage.has_value()
        ? stage(*final_position_stage) : nullptr;
}

bool is_deformer_node(const orlgraph::NodeDefinition& definition)
{
    if (!orlgraph::graph_stage_allowed(
            definition.allowed_stages, orlgraph::GraphStage::Deformer))
    {
        return false;
    }
    if (definition.operation == "deformer"
        || has_capability(definition, "deformer"))
    {
        return true;
    }
    return definition.implementation.kind
            == orlgraph::ImplementationKind::Runtime
        && definition.implementation.runtime_name.rfind(
            "orlrig.deformer.", 0) == 0;
}

DeformerStackCompileResult compile_deformer_stack(
    const orlgraph::GraphModule& graph,
    const orlgraph::NodeRegistry& registry)
{
    DeformerStackCompileResult result;
    const auto validation = orlgraph::validate(
        graph, registry, orlgraph::GraphStage::Deformer);
    if (!validation.ok()) {
        result.status = validation.schedule.ok
            ? DeformerStackStatus::InvalidGraph
            : DeformerStackStatus::DependencyCycle;
        append_validation_errors(validation, &result.errors);
        return result;
    }

    const auto schedule = orlgraph::topological_schedule(graph);
    if (!schedule.ok) {
        result.status = DeformerStackStatus::DependencyCycle;
        result.errors = schedule.errors;
        return result;
    }

    DeformerStackPlan plan;
    plan.graph_order = schedule.order;
    for (const auto& node_id : schedule.order) {
        const auto* node = graph.node(node_id);
        const auto* definition = node == nullptr
            ? nullptr : registry.find(node->definition);
        if (node == nullptr || definition == nullptr
            || !is_deformer_node(*definition))
        {
            continue;
        }

        DeformerStage stage;
        stage.node_id = node->id;
        stage.definition_id = node->definition;
        stage.name = node->name;
        stage.runtime = definition->implementation.kind
            == orlgraph::ImplementationKind::Runtime;
        stage.capture = definition->operation == "deformer.capture"
            || has_capability(*definition, "capture_bind")
            || definition->implementation.runtime_name.ends_with(
                ".capture_bind");
        stage.position_input = find_position_input(*definition);
        stage.position_output = find_position_output(*definition);
        plan.stages.push_back(std::move(stage));
    }

    for (const auto& stage : plan.stages) {
        if (!stage.position_output.has_value()) {
            continue;
        }
        for (const auto& connection : graph.connections()) {
            if (connection.source.kind != orlgraph::EndpointKind::NodePort
                || connection.source.owner != stage.node_id
                || connection.source.port != *stage.position_output
                || connection.destination.kind
                    != orlgraph::EndpointKind::GraphOutput)
            {
                continue;
            }
            if (plan.final_position_stage.has_value()
                && *plan.final_position_stage != stage.node_id)
            {
                result.status = DeformerStackStatus::InvalidStack;
                result.errors.emplace_back(
                    "Deformer stack has more than one final position output");
                return result;
            }
            plan.final_position_stage = stage.node_id;
        }
    }

    const bool has_position_stage = std::any_of(
        plan.stages.begin(), plan.stages.end(),
        [](const DeformerStage& stage) {
            return stage.position_output.has_value();
        });
    if (has_position_stage && !plan.final_position_stage.has_value()) {
        result.status = DeformerStackStatus::InvalidStack;
        result.errors.emplace_back(
            "Deformer stack has position stages but no graph position output");
        return result;
    }

    result.plan = std::move(plan);
    return result;
}

} // namespace orlrig
