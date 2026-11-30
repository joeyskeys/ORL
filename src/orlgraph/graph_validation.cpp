#include "graph_validation.hpp"

#include <cmath>
#include <map>
#include <set>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace orlgraph
{

namespace
{

bool aggregate_value_ok(const ConstantValue& value, std::string* message)
{
    if (value.type.lanes == 0) {
        return true;
    }
    const auto* floats = std::get_if<std::vector<double>>(&value.value);
    if (floats == nullptr) {
        if (message != nullptr) {
            *message = "Aggregate constant must store float64 lanes";
        }
        return false;
    }
    if (floats->size() != value.type.lanes) {
        if (message != nullptr) {
            *message = "Aggregate constant lane count mismatch: expected "
                + std::to_string(value.type.lanes) + ", got "
                + std::to_string(floats->size());
        }
        return false;
    }
    for (const double lane : *floats) {
        if (!std::isfinite(lane)) {
            if (message != nullptr) {
                *message = "Aggregate constant lanes must be finite";
            }
            return false;
        }
    }
    return true;
}

bool report_aggregate_value(ValidationResult& result,
    const ConstantValue& value, std::string_view label,
    const StableId& node = {}, const StableId& port = {})
{
    std::string message;
    if (aggregate_value_ok(value, &message)) {
        return true;
    }
    result.error("ORLGRAPH_AGGREGATE_VALUE",
        std::string{label} + ": " + message, node, port);
    return false;
}

const Port* find_port(const NodeDefinition* definition,
    StableId port_id, bool input)
{
    if (definition == nullptr) {
        return nullptr;
    }
    const auto& ports = input ? definition->inputs : definition->outputs;
    for (const auto& port : ports) {
        if (port.id == port_id || port.name == port_id.value) {
            return &port;
        }
    }
    return nullptr;
}

struct EndpointInfo {
    const Port* port = nullptr;
    LogicalType type;
    PortCardinality cardinality = PortCardinality::Scalar;
    Domain domain = Domain::constant();
    Shape shape = Shape::scalar();
    std::string semantic;
    PortDirection direction = PortDirection::Input;
    bool valid = false;
};

std::string type_mismatch_message(
    std::string_view prefix,
    const LogicalType& source,
    const LogicalType& destination)
{
    return std::string{prefix} + ": cannot use '"
        + source.canonical_name() + "' where '"
        + destination.canonical_name() + "' is required";
}

EndpointInfo endpoint_info(const GraphModule& module,
    const NodeRegistry& registry, const Endpoint& endpoint, bool source)
{
    EndpointInfo result;
    if (endpoint.kind == EndpointKind::NodePort) {
        const auto* node = module.node(endpoint.owner);
        const auto* definition = node == nullptr ? nullptr : registry.find(node->definition);
        result.port = find_port(definition, endpoint.port, !source);
        if (result.port == nullptr) {
            return result;
        }
        result.type = result.port->type;
        result.cardinality = result.port->cardinality;
        result.domain = result.port->domain;
        result.shape = result.port->shape;
        result.semantic = result.port->semantic;
        result.direction = result.port->direction;
        result.valid = true;
        return result;
    }

    if (source && endpoint.kind == EndpointKind::GraphInput) {
        const auto* input = module.input(endpoint.owner);
        if (input == nullptr) {
            return result;
        }
        result.type = input->type;
        result.cardinality = input->type.kind == LogicalTypeKind::Buffer
            ? PortCardinality::Buffer : PortCardinality::Scalar;
        result.domain = input->domain;
        result.shape = input->shape;
        result.semantic = input->semantic;
        result.direction = PortDirection::Output;
        result.valid = true;
        return result;
    }

    if (!source && endpoint.kind == EndpointKind::GraphOutput) {
        const auto* output = module.output(endpoint.owner);
        if (output == nullptr) {
            return result;
        }
        result.type = output->type;
        result.cardinality = output->type.kind == LogicalTypeKind::Buffer
            ? PortCardinality::Buffer : PortCardinality::Scalar;
        result.domain = output->domain;
        result.shape = output->shape;
        result.semantic = output->semantic;
        result.direction = PortDirection::Input;
        result.valid = true;
        return result;
    }

    return result;
}

bool shape_compatible(const Shape& source, const Shape& destination) {
    if (source == destination || source.is_scalar() || destination.is_scalar()) {
        return true;
    }
    if (source.dimensions.size() != destination.dimensions.size()) {
        return false;
    }
    for (std::size_t index = 0; index < source.dimensions.size(); ++index) {
        const auto& left = source.dimensions[index];
        const auto& right = destination.dimensions[index];
        if (left.kind != right.kind) {
            return false;
        }
        if (left.kind == ShapeDimensionKind::Constant
            && right.kind == ShapeDimensionKind::Constant
            && left.constant != right.constant)
        {
            return false;
        }
    }
    return true;
}

bool port_contract_matches(const Port& left, const Port& right) {
    return is_assignable(left.type, right.type)
        && left.cardinality == right.cardinality
        && left.domain == right.domain
        && left.shape == right.shape
        && (left.semantic.empty() || right.semantic.empty()
            || left.semantic == right.semantic);
}

bool endpoint_contract_matches(const EndpointInfo& endpoint, const Port& port) {
    return is_assignable(endpoint.type, port.type)
        && endpoint.cardinality == port.cardinality
        && endpoint.domain == port.domain
        && endpoint.shape == port.shape
        && (endpoint.semantic.empty() || port.semantic.empty()
            || endpoint.semantic == port.semantic);
}

} // namespace

bool ValidationResult::ok() const {
    if (!schedule.ok) {
        return false;
    }
    for (const auto& diagnostic : diagnostics) {
        if (diagnostic.severity == DiagnosticSeverity::Error) {
            return false;
        }
    }
    return true;
}

void ValidationResult::error(std::string code, std::string message,
    StableId node, StableId port)
{
    diagnostics.push_back(Diagnostic{
        DiagnosticSeverity::Error,
        std::move(code),
        std::move(message),
        std::move(node),
        std::move(port),
        {},
    });
}

ValidationResult validate(const GraphModule& module,
    const NodeRegistry& registry, std::optional<GraphStage> stage) {
    ValidationResult result;
    std::map<StableId, std::set<StableId>> connected_inputs;
    std::map<StableId, std::size_t> output_connections;

    for (const auto& [node_id, node] : module.nodes()) {
        const auto* definition = registry.find(node.definition);
        if (definition == nullptr) {
            result.error("ORLGRAPH_UNKNOWN_DEFINITION",
                "Node references an unknown definition: " + node.definition.value,
                node_id);
            continue;
        }
        if (stage.has_value()
            && !graph_stage_allowed(definition->allowed_stages, *stage))
        {
            result.error("ORLGRAPH_STAGE_MISMATCH",
                "Node definition is not available in the selected graph stage: "
                    + definition->qualified_name,
                node_id);
        }
        const auto validate_port = [&result, &node_id](
            const Port& port, std::string_view direction) {
            if (port.type.is_handle()
                && port.cardinality != PortCardinality::Scalar)
            {
                result.error("ORLGRAPH_HANDLE_CARDINALITY",
                    "Handle " + std::string{direction}
                        + " port must be scalar: " + port.name,
                    node_id, port.id);
            }
            if (is_exact_handle_buffer(port.type)
                && port.cardinality != PortCardinality::Buffer)
            {
                result.error("ORLGRAPH_HANDLE_CARDINALITY",
                    "Exact handle buffers must use buffer cardinality: "
                        + port.name,
                    node_id, port.id);
            }
            if (port.type.is_handle()
                && !(port.type.is_open_handle()
                    ? port.type.name == "handle"
                    : is_valid_handle_name(port.type.name)))
            {
                result.error("ORLGRAPH_INVALID_HANDLE_TYPE",
                    "Handle port has an invalid canonical type name: "
                        + port.type.name,
                    node_id, port.id);
            }
            if (contains_handle(port.type)
                && !port.type.is_handle()
                && !is_exact_handle_buffer(port.type))
            {
                result.error("ORLGRAPH_HANDLE_CARDINALITY",
                    "Only buffers of exact nominal handles are supported: "
                        + port.name,
                    node_id, port.id);
            }
            if (port.default_value.has_value()
                && contains_handle(port.default_value->type))
            {
                result.error("ORLGRAPH_HANDLE_CONSTANT",
                    "Handle constants are not supported: " + port.name,
                    node_id, port.id);
            } else if (port.default_value.has_value()) {
                report_aggregate_value(result, *port.default_value,
                    "Port default", node_id, port.id);
            }
        };
        for (const auto& port : definition->inputs) {
            validate_port(port, "input");
        }
        for (const auto& port : definition->outputs) {
            validate_port(port, "output");
        }
        for (const auto& parameter : definition->parameters) {
            if (parameter.default_value.has_value()
                && contains_handle(parameter.default_value->type))
            {
                result.error("ORLGRAPH_HANDLE_CONSTANT",
                    "Handle parameter defaults are not supported: "
                        + parameter.name,
                    node_id);
            } else if (parameter.default_value.has_value()) {
                report_aggregate_value(result, *parameter.default_value,
                    "Parameter default (" + parameter.name + ")",
                    node_id);
            }
        }

        std::set<StableId> port_ids;
        for (const auto& port : definition->inputs) {
            if (!port_ids.insert(port.id).second) {
                result.error("ORLGRAPH_DUPLICATE_PORT",
                    "Duplicate input port: " + port.id.value, node_id, port.id);
            }
        }
        for (const auto& port : definition->outputs) {
            if (!port_ids.insert(port.id).second) {
                result.error("ORLGRAPH_DUPLICATE_PORT",
                    "Duplicate port: " + port.id.value, node_id, port.id);
            }
            if (port.output_source_port.has_value()) {
                const auto* source = definition->input(
                    port.output_source_port->value);
                if (source == nullptr) {
                    result.error("ORLGRAPH_INVALID_OUTPUT_SOURCE",
                        "Output socket source input does not exist: "
                            + port.output_source_port->value,
                        node_id, port.id);
                } else {
                    const auto writable =
                        source->access == AccessMode::Write
                        || source->access == AccessMode::ReadWrite;
                    if (!writable) {
                        result.error("ORLGRAPH_OUTPUT_SOURCE_ACCESS",
                            "Output socket source input is not writable: "
                                + source->name,
                            node_id, port.id);
                    }
                    if (!is_assignable(source->type, port.type)
                        || source->cardinality != port.cardinality
                        || source->domain != port.domain
                        || source->shape != port.shape)
                    {
                        result.error("ORLGRAPH_OUTPUT_SOURCE_CONTRACT",
                            "Output socket source input has an incompatible "
                            "type, domain, shape, or cardinality",
                            node_id, port.id);
                    }
                }
            }
            if (!port.output_adapter.has_value()) {
                continue;
            }
            const auto& adapter = *port.output_adapter;
            const auto* conversion =
                registry.find_conversion(adapter.conversion);
            if (conversion == nullptr) {
                result.error("ORLGRAPH_UNKNOWN_CONVERSION",
                    "Output socket references an unknown conversion: "
                        + adapter.conversion.value,
                    node_id, port.id);
                continue;
            }
            const auto* source = definition->output(
                adapter.source_port.value);
            if (source == nullptr) {
                result.error("ORLGRAPH_INVALID_OUTPUT_ADAPTER",
                    "Output adapter source socket does not exist: "
                        + adapter.source_port.value,
                    node_id, port.id);
                continue;
            }
            if (source == &port) {
                result.error("ORLGRAPH_INVALID_OUTPUT_ADAPTER",
                    "Output adapter cannot consume its own socket",
                    node_id, port.id);
                continue;
            }
            if (!port_contract_matches(*source, conversion->source)) {
                result.error("ORLGRAPH_CONVERSION_SOURCE",
                    "Output adapter source contract does not match conversion",
                    node_id, port.id);
            }
            if (!port_contract_matches(port, conversion->output)) {
                result.error("ORLGRAPH_CONVERSION_OUTPUT",
                    "Output adapter socket contract does not match conversion",
                    node_id, port.id);
            }
            if (adapter.writeback_conversion.has_value()) {
                const auto* writeback = registry.find_conversion(
                    *adapter.writeback_conversion);
                if (writeback == nullptr) {
                    result.error("ORLGRAPH_UNKNOWN_CONVERSION",
                        "Output socket references an unknown writeback "
                        "conversion: "
                            + adapter.writeback_conversion->value,
                        node_id, port.id);
                    continue;
                }
                if (writeback->emitter
                    != ConversionEmitterKind::OrlFunctionWriteback)
                {
                    result.error("ORLGRAPH_INVALID_WRITEBACK",
                        "Writeback conversion has an incompatible emitter",
                        node_id, port.id);
                }
                if (!port_contract_matches(port, writeback->source)) {
                    result.error("ORLGRAPH_WRITEBACK_SOURCE",
                        "Writeback conversion source does not match the "
                        "adapted socket",
                        node_id, port.id);
                }
                const Port* writeback_source = source;
                if (adapter.writeback_source_port.has_value()) {
                    writeback_source = definition->output(
                        adapter.writeback_source_port->value);
                    if (writeback_source == nullptr) {
                        result.error("ORLGRAPH_INVALID_WRITEBACK",
                            "Writeback selector socket does not exist: "
                                + adapter.writeback_source_port->value,
                            node_id, port.id);
                    }
                }
                if (!writeback->selector.has_value()) {
                    result.error("ORLGRAPH_WRITEBACK_SELECTOR",
                        "Writeback conversion has no selector contract",
                        node_id, port.id);
                } else if (writeback_source != nullptr
                    && !port_contract_matches(
                        *writeback_source, *writeback->selector))
                {
                    result.error("ORLGRAPH_WRITEBACK_SELECTOR",
                        "Writeback selector does not match the selected "
                        "adapter source",
                        node_id, port.id);
                }
            }
        }

        for (const auto& [name, value] : node.parameter_values) {
            const auto* parameter = definition->parameter(name);
            if (parameter == nullptr) {
                result.error("ORLGRAPH_UNKNOWN_PARAMETER",
                    "Node parameter is not declared: " + name, node_id);
            } else if (contains_handle(value.type)) {
                result.error("ORLGRAPH_HANDLE_CONSTANT",
                    "Handle constants are not supported: " + name, node_id);
            } else if (!is_assignable(value.type, parameter->type)) {
                result.error("ORLGRAPH_PARAMETER_TYPE",
                    type_mismatch_message(
                        "Node parameter has incompatible type",
                        value.type, parameter->type) + " (" + name + ")",
                    node_id);
            } else {
                report_aggregate_value(result, value,
                    "Node parameter (" + name + ")", node_id);
            }
        }

        std::set<std::string> mapped_parameters;
        for (const auto& mapping : node.parameter_mappings) {
            const auto* parameter = definition->parameter(mapping.parameter);
            if (parameter == nullptr) {
                result.error("ORLGRAPH_UNKNOWN_PARAMETER",
                    "Parameter mapping references an undeclared parameter: "
                        + mapping.parameter, node_id);
                continue;
            }
            if (!mapped_parameters.insert(mapping.parameter).second) {
                result.error("ORLGRAPH_DUPLICATE_PARAMETER_MAPPING",
                    "Parameter has more than one mapping: " + mapping.parameter,
                    node_id);
            }
            if (mapping.source_kind == ParameterSourceKind::Constant) {
                if (!mapping.constant.has_value()) {
                    result.error("ORLGRAPH_MISSING_CONSTANT",
                        "Constant parameter mapping has no value: "
                            + mapping.parameter, node_id);
                } else if (contains_handle(mapping.constant->type)) {
                    result.error("ORLGRAPH_HANDLE_CONSTANT",
                        "Handle constants are not supported: "
                            + mapping.parameter, node_id);
                } else if (!is_assignable(
                        mapping.constant->type, parameter->type)) {
                    result.error("ORLGRAPH_PARAMETER_TYPE",
                        type_mismatch_message(
                            "Constant parameter mapping has an incompatible type",
                            mapping.constant->type, parameter->type)
                            + " (" + mapping.parameter + ")",
                        node_id);
                } else {
                    report_aggregate_value(result, *mapping.constant,
                        "Constant parameter mapping ("
                            + mapping.parameter + ")",
                        node_id);
                }
                continue;
            }
            if (mapping.source_kind == ParameterSourceKind::GraphInput
                || mapping.source_kind == ParameterSourceKind::NodeOutput)
            {
                const auto source = endpoint_info(module, registry, mapping.source, true);
                if (!source.valid) {
                    result.error("ORLGRAPH_INVALID_PARAMETER_SOURCE",
                        "Parameter mapping source does not resolve: "
                            + mapping.parameter, node_id);
                } else if (!is_assignable(source.type, parameter->type)
                    && mapping.conversion.empty())
                {
                    result.error("ORLGRAPH_PARAMETER_TYPE",
                        type_mismatch_message(
                            "Parameter mapping requires an explicit conversion",
                            source.type, parameter->type)
                            + " (" + mapping.parameter + ")",
                        node_id);
                }
                continue;
            }
            if (mapping.source_kind == ParameterSourceKind::ResourceAttribute) {
                if (mapping.source.owner.empty()
                    || module.resource(mapping.source.owner) == nullptr
                    || mapping.resource_attribute.empty())
                {
                    result.error("ORLGRAPH_INVALID_RESOURCE_MAPPING",
                        "Resource attribute mapping is incomplete: "
                            + mapping.parameter, node_id);
                }
            }
        }
    }

    for (const auto& [id, input] : module.inputs()) {
        if (input.direction != PortDirection::Input) {
            result.error("ORLGRAPH_INTERFACE_DIRECTION",
                "Graph input has invalid direction", {}, id);
        }
        if (contains_handle(input.type) && !input.type.is_handle()
            && !is_exact_handle_buffer(input.type))
        {
            result.error("ORLGRAPH_HANDLE_CARDINALITY",
                "Only buffers of exact nominal handles are supported",
                {}, id);
        }
        if (input.type.is_handle()
            && !(input.type.is_open_handle()
                ? input.type.name == "handle"
                : is_valid_handle_name(input.type.name)))
        {
            result.error("ORLGRAPH_INVALID_HANDLE_TYPE",
                "Graph input has an invalid canonical handle type name",
                {}, id);
        }
        if (input.default_value.has_value()
            && contains_handle(input.default_value->type))
        {
            result.error("ORLGRAPH_HANDLE_CONSTANT",
                "Handle constants are not supported", {}, id);
        } else if (input.default_value.has_value()) {
            report_aggregate_value(result, *input.default_value,
                "Graph input default", {}, id);
        }
    }
    for (const auto& [id, output] : module.outputs()) {
        if (output.direction != PortDirection::Output) {
            result.error("ORLGRAPH_INTERFACE_DIRECTION",
                "Graph output has invalid direction", {}, id);
        }
        if (contains_handle(output.type) && !output.type.is_handle()
            && !is_exact_handle_buffer(output.type))
        {
            result.error("ORLGRAPH_HANDLE_CARDINALITY",
                "Only buffers of exact nominal handles are supported",
                {}, id);
        }
        if (output.type.is_handle()
            && !(output.type.is_open_handle()
                ? output.type.name == "handle"
                : is_valid_handle_name(output.type.name)))
        {
            result.error("ORLGRAPH_INVALID_HANDLE_TYPE",
                "Graph output has an invalid canonical handle type name",
                {}, id);
        }
        if (output.default_value.has_value()
            && contains_handle(output.default_value->type))
        {
            result.error("ORLGRAPH_HANDLE_CONSTANT",
                "Handle constants are not supported", {}, id);
        } else if (output.default_value.has_value()) {
            report_aggregate_value(result, *output.default_value,
                "Graph output default", {}, id);
        }
    }

    for (const auto& connection : module.connections()) {
        if (connection.sequence) {
            if (connection.feedback
                || connection.source.kind != EndpointKind::NodePort
                || connection.destination.kind
                    != EndpointKind::NodePort)
            {
                result.error("ORLGRAPH_INVALID_SEQUENCE",
                    "Sequence edges must connect two node regions");
                continue;
            }
            if (connection.source.owner
                    == connection.destination.owner)
            {
                result.error("ORLGRAPH_INVALID_SEQUENCE",
                    "A sequence edge cannot target the same node");
                continue;
            }
            const auto* source_node =
                module.node(connection.source.owner);
            const auto* destination_node =
                module.node(connection.destination.owner);
            const auto* source_definition = source_node == nullptr
                ? nullptr : registry.find(source_node->definition);
            const auto* destination_definition =
                destination_node == nullptr
                ? nullptr : registry.find(destination_node->definition);
            const auto is_region = [](const NodeDefinition* definition) {
                return definition != nullptr
                    && (definition->operation == "solver"
                        || definition->operation == "constraint"
                        || definition->partial_footprint.has_value()
                        || definition->implementation.kind
                            == ImplementationKind::OrlFunction);
            };
            if (!is_region(source_definition)
                || !is_region(destination_definition))
            {
                result.error("ORLGRAPH_INVALID_SEQUENCE",
                    "Sequence edges must connect solver regions",
                    connection.source.owner,
                    connection.source.port);
            }
            continue;
        }
        const auto source = endpoint_info(module, registry, connection.source, true);
        const auto destination = endpoint_info(module, registry, connection.destination, false);
        if (!source.valid) {
            result.error("ORLGRAPH_INVALID_SOURCE",
                "Connection source does not resolve");
            continue;
        }
        if (!destination.valid) {
            result.error("ORLGRAPH_INVALID_DESTINATION",
                "Connection destination does not resolve");
            continue;
        }

        if (connection.destination.kind == EndpointKind::NodePort) {
            const auto key = connection.destination.owner;
            if (!connected_inputs[key].insert(connection.destination.port).second) {
                result.error("ORLGRAPH_MULTIPLE_INPUTS",
                    "Input port has more than one connection",
                    connection.destination.owner, connection.destination.port);
            }
        }
        if (connection.destination.kind == EndpointKind::GraphOutput) {
            ++output_connections[connection.destination.owner];
        }

        if (connection.feedback) {
            const auto* source_node = connection.source.kind == EndpointKind::NodePort
                ? module.node(connection.source.owner) : nullptr;
            const auto* destination_node = connection.destination.kind == EndpointKind::NodePort
                ? module.node(connection.destination.owner) : nullptr;
            const auto* source_definition = source_node == nullptr
                ? nullptr : registry.find(source_node->definition);
            const auto* destination_definition = destination_node == nullptr
                ? nullptr : registry.find(destination_node->definition);
            const auto feedback_capable = [](const NodeDefinition* definition) {
                return definition != nullptr
                    && (definition->stateful
                        || definition->operation == "feedback"
                        || definition->operation == "solver");
            };
            if (!feedback_capable(source_definition)
                && !feedback_capable(destination_definition))
            {
                result.error("ORLGRAPH_INVALID_FEEDBACK",
                    "Feedback edges must connect to a stateful or solver node");
            }
        }

        const auto* connection_conversion = connection.conversion.empty()
            ? nullptr : registry.find_conversion(connection.conversion);
        if (!connection.conversion.empty()
            && connection_conversion == nullptr)
        {
            result.error("ORLGRAPH_UNKNOWN_CONVERSION",
                "Connection references an unknown conversion: "
                    + connection.conversion);
        }
        if (connection_conversion != nullptr) {
            if (!endpoint_contract_matches(source,
                    connection_conversion->source)
                || !endpoint_contract_matches(destination,
                    connection_conversion->output))
            {
                result.error("ORLGRAPH_CONVERSION_CONTRACT",
                    "Connection conversion does not match its source and "
                    "destination contracts");
            }
        }
        if (!is_assignable(source.type, destination.type)
            && connection.conversion.empty()) {
            result.error("ORLGRAPH_TYPE_MISMATCH",
                type_mismatch_message(
                    "Connection requires an explicit conversion",
                    source.type, destination.type));
        }
        if (!source.semantic.empty() && !destination.semantic.empty()
            && source.semantic != destination.semantic
            && connection.conversion.empty())
        {
            result.error("ORLGRAPH_SEMANTIC_MISMATCH",
                "Connection semantic does not match its destination");
        }
        if (!shape_compatible(source.shape, destination.shape)
            && connection.conversion.empty())
        {
            result.error("ORLGRAPH_SHAPE_MISMATCH",
                "Connection shapes are incompatible");
        }
        if (source.domain != destination.domain
            && source.domain.kind != DomainKind::Constant
            && destination.domain.kind != DomainKind::Constant
            && connection.conversion.empty())
        {
            result.error("ORLGRAPH_DOMAIN_MISMATCH",
                "Connection domains are incompatible");
        }
    }

    for (const auto& [id, output] : module.outputs()) {
        if (output_connections[id] == 0 && output.required) {
            result.error("ORLGRAPH_UNCONNECTED_OUTPUT",
                "Required graph output has no connection", {}, id);
        } else if (output_connections[id] > 1) {
            result.error("ORLGRAPH_MULTIPLE_OUTPUTS",
                "Graph output has more than one connection", {}, id);
        }
    }

    for (const auto& [node_id, node] : module.nodes()) {
        const auto* definition = registry.find(node.definition);
        if (definition == nullptr) {
            continue;
        }
        for (const auto& port : definition->inputs) {
            const bool has_default = port.default_value.has_value();
            if (port.required && !has_default
                && !connected_inputs[node_id].contains(port.id))
            {
                result.error("ORLGRAPH_UNCONNECTED_INPUT",
                    "Required node input has no connection: " + port.name,
                    node_id, port.id);
            }
        }
    }

    result.schedule = topological_schedule(module);
    for (const auto& error : result.schedule.errors) {
        result.error("ORLGRAPH_SCHEDULE", error);
    }
    return result;
}

} // namespace orlgraph
