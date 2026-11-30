#include "deformer_execution_plan.hpp"

#include "abi.hpp"
#include "graph_schedule.hpp"
#include "graph_validation.hpp"

#include <algorithm>
#include <cstdint>
#include <map>
#include <set>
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
        definition.capabilities.begin(),
        definition.capabilities.end(),
        capability) != definition.capabilities.end();
}

void append_validation_errors(
    const orlgraph::ValidationResult& validation,
    std::vector<std::string>* errors)
{
    for (const auto& diagnostic : validation.diagnostics) {
        if (diagnostic.severity
            == orlgraph::DiagnosticSeverity::Error)
        {
            errors->push_back(
                diagnostic.code + ": " + diagnostic.message);
        }
    }
    for (const auto& error : validation.schedule.errors) {
        errors->push_back("ORLGRAPH_SCHEDULE: " + error);
    }
}

void add_dependency(
    std::map<orlgraph::StableId, std::set<orlgraph::StableId>>& dependencies,
    const orlgraph::StableId& node,
    const orlgraph::StableId& predecessor)
{
    if (node != predecessor) {
        dependencies[node].insert(predecessor);
    }
}

DeformerExecutionKind execution_kind(
    const orlgraph::NodeDefinition& definition)
{
    switch (definition.implementation.kind) {
    case orlgraph::ImplementationKind::OrlFunction:
        return DeformerExecutionKind::OrlFunction;
    case orlgraph::ImplementationKind::Builtin:
        return DeformerExecutionKind::Builtin;
    case orlgraph::ImplementationKind::Subgraph:
        return DeformerExecutionKind::Subgraph;
    case orlgraph::ImplementationKind::Runtime:
        return DeformerExecutionKind::Runtime;
    }
    return DeformerExecutionKind::Runtime;
}

bool device_capable(const orlgraph::NodeDefinition& definition)
{
    return has_capability(definition, "cuda")
        || has_capability(definition, "device")
        || (definition.fusion.has_value()
            && definition.fusion->device_safe);
}

std::size_t element_stride(const orlgraph::LogicalType& type)
{
    const auto* element = type.kind == orlgraph::LogicalTypeKind::Buffer
        ? type.element.get() : &type;
    if (element == nullptr) {
        return 0;
    }
    switch (element->kind) {
    case orlgraph::LogicalTypeKind::Bool:
    case orlgraph::LogicalTypeKind::Int64:
    case orlgraph::LogicalTypeKind::Float64:
        return sizeof(std::int64_t);
    case orlgraph::LogicalTypeKind::Vector:
    case orlgraph::LogicalTypeKind::Point:
    case orlgraph::LogicalTypeKind::Normal:
    case orlgraph::LogicalTypeKind::Vec4:
    case orlgraph::LogicalTypeKind::Quaternion:
        return sizeof(double) * 4;
    case orlgraph::LogicalTypeKind::Matrix:
        return kMatrixStride;
    case orlgraph::LogicalTypeKind::Struct:
        if (element->name == "Joint") {
            return kJointStride;
        }
        if (element->name == "Weight") {
            return kWeightStride;
        }
        if (element->name == "Locator") {
            return kLocatorStride;
        }
        return 0;
    default:
        return 0;
    }
}

struct ResourceState {
    std::optional<orlgraph::StableId> writer;
    std::set<orlgraph::StableId> readers;
};

void add_resource_dependency(
    const orlgraph::NodeDefinition& definition,
    const orlgraph::StableId& node,
    std::map<orlgraph::StableId, ResourceState>* resources,
    std::map<orlgraph::StableId, std::set<orlgraph::StableId>>* dependencies)
{
    const auto add_access = [&](const orlgraph::StableId& resource,
                                orlgraph::AccessMode access) {
        auto& state = (*resources)[resource];
        if (access == orlgraph::AccessMode::Read) {
            if (state.writer.has_value()) {
                add_dependency(*dependencies, node, *state.writer);
            }
            state.readers.insert(node);
            return;
        }

        if (state.writer.has_value()) {
            add_dependency(*dependencies, node, *state.writer);
        }
        for (const auto& reader : state.readers) {
            add_dependency(*dependencies, node, reader);
        }
        state.readers.clear();
        state.writer = node;
    };

    for (const auto& effect : definition.effects) {
        add_access(effect.resource, effect.access);
    }
    if (!definition.partial_footprint.has_value()) {
        return;
    }
    const auto& footprint = *definition.partial_footprint;
    for (const auto& resource : footprint.read_resources) {
        add_access(resource, orlgraph::AccessMode::Read);
    }
    for (const auto& resource : footprint.write_resources) {
        add_access(resource, orlgraph::AccessMode::Write);
    }
}

} // namespace

orlgraph::StableId deformer_value_id(
    const orlgraph::Endpoint& endpoint)
{
    std::string value{"deformer.value."};
    switch (endpoint.kind) {
    case orlgraph::EndpointKind::GraphInput:
        value += "input.";
        break;
    case orlgraph::EndpointKind::NodePort:
        value += "node.";
        break;
    case orlgraph::EndpointKind::GraphOutput:
        value += "output.";
        break;
    }
    value += endpoint.owner.value;
    if (!endpoint.port.value.empty()) {
        value += ":";
        value += endpoint.port.value;
    }
    return orlgraph::StableId{std::move(value)};
}

const DeformerValue* DeformerExecutionPlan::value(
    const orlgraph::StableId& id) const
{
    const auto found = std::find_if(
        values.begin(), values.end(),
        [&id](const DeformerValue& item) {
            return item.id == id;
        });
    return found == values.end() ? nullptr : &*found;
}

const DeformerValue* DeformerExecutionPlan::value_for_endpoint(
    const orlgraph::Endpoint& endpoint) const
{
    return value(deformer_value_id(endpoint));
}

const DeformerValue* DeformerExecutionPlan::node_output(
    const orlgraph::StableId& node,
    const orlgraph::StableId& port) const
{
    return value_for_endpoint(
        orlgraph::Endpoint::node_port(node, port));
}

const DeformerExecutionTask* DeformerExecutionPlan::task(
    const orlgraph::StableId& node) const
{
    const auto found = std::find_if(
        tasks.begin(), tasks.end(),
        [&node](const DeformerExecutionTask& item) {
            return item.id == node;
        });
    return found == tasks.end() ? nullptr : &*found;
}

const DeformerValue* DeformerExecutionPlan::graph_output(
    const orlgraph::StableId& output) const
{
    const auto found = graph_output_values.find(output);
    return found == graph_output_values.end()
        ? nullptr : value(found->second);
}

bool is_deformer_definition(
    const orlgraph::NodeDefinition& definition)
{
    if (!orlgraph::graph_stage_allowed(
            definition.allowed_stages,
            orlgraph::GraphStage::Deformer))
    {
        return false;
    }
    return definition.operation == "deformer"
        || definition.operation == "deformer.capture"
        || has_capability(definition, "deformer")
        || (definition.implementation.kind
                == orlgraph::ImplementationKind::Runtime
            && definition.implementation.runtime_name.rfind(
                "orlrig.deformer.", 0) == 0);
}

DeformerExecutionPlanCompileResult compile_deformer_execution_plan(
    const orlgraph::GraphModule& graph,
    const orlgraph::NodeRegistry& registry)
{
    DeformerExecutionPlanCompileResult result;
    const auto validation = orlgraph::validate(
        graph, registry, orlgraph::GraphStage::Deformer);
    if (!validation.ok()) {
        result.status = validation.schedule.ok
            ? DeformerExecutionPlanStatus::InvalidGraph
            : DeformerExecutionPlanStatus::DependencyCycle;
        append_validation_errors(validation, &result.errors);
        return result;
    }

    const auto schedule = orlgraph::topological_schedule(graph);
    if (!schedule.ok) {
        result.status = DeformerExecutionPlanStatus::DependencyCycle;
        result.errors = schedule.errors;
        return result;
    }

    DeformerExecutionPlan plan;

    const auto add_value = [&plan](
        const orlgraph::Endpoint& endpoint,
        const orlgraph::LogicalType& type,
        orlgraph::PortCardinality cardinality,
        const orlgraph::Domain& domain,
        const orlgraph::Shape& shape,
        std::string semantic,
        std::string coordinate_space,
        std::optional<orlgraph::StableId> producer,
        bool graph_input) -> bool {
        const auto id = deformer_value_id(endpoint);
        if (plan.value(id) != nullptr) {
            return false;
        }
        plan.values.push_back(DeformerValue{
            id,
            endpoint,
            type,
            cardinality,
            domain,
            shape,
            element_stride(type),
            std::move(semantic),
            std::move(coordinate_space),
            std::move(producer),
            std::nullopt,
            graph_input,
            false,
            DeformerValueResidency::HostOrDevice,
            graph_input
                ? DeformerValueLifetime::Input
                : DeformerValueLifetime::Transient,
            {},
        });
        return true;
    };

    for (const auto& [id, input] : graph.inputs()) {
        add_value(
            orlgraph::Endpoint::graph_input(id),
            input.type,
            input.type.kind == orlgraph::LogicalTypeKind::Buffer
                ? orlgraph::PortCardinality::Buffer
                : orlgraph::PortCardinality::Scalar,
            input.domain,
            input.shape,
            input.semantic,
            input.coordinate_space,
            std::nullopt,
            true);
    }

    for (const auto& node_id : schedule.order) {
        const auto* node = graph.node(node_id);
        const auto* definition = node == nullptr
            ? nullptr : registry.find(node->definition);
        if (node == nullptr || definition == nullptr) {
            result.status = DeformerExecutionPlanStatus::InvalidGraph;
            result.errors.emplace_back(
                "Deformer plan references an unavailable node: "
                + node_id.value);
            return result;
        }

        for (const auto& output : definition->outputs) {
            add_value(
                orlgraph::Endpoint::node_port(node_id, output.id),
                output.type,
                output.cardinality,
                output.domain,
                output.shape,
                output.semantic,
                output.coordinate_space,
                node_id,
                false);
        }

        const auto kind = execution_kind(*definition);
        DeformerExecutionTask task;
        task.id = node_id;
        task.definition = definition->id;
        task.node_ids = {node_id};
        task.kind = kind;
        task.device_capable = device_capable(*definition);
        task.stateful = definition->stateful;
        task.requires_barrier =
            definition->stateful
            || (definition->fusion.has_value()
                && definition->fusion->requires_barrier);
        for (const auto& output : definition->outputs) {
            task.output_values.push_back(
                deformer_value_id(
                    orlgraph::Endpoint::node_port(node_id, output.id)));
        }
        for (const auto& effect : definition->effects) {
            if (effect.access == orlgraph::AccessMode::Read
                || effect.access == orlgraph::AccessMode::ReadWrite)
            {
                task.resource_reads.push_back(effect.resource);
            }
            if (effect.access == orlgraph::AccessMode::Write
                || effect.access == orlgraph::AccessMode::ReadWrite)
            {
                task.resource_writes.push_back(effect.resource);
            }
        }
        if (definition->partial_footprint.has_value()) {
            for (const auto& resource :
                 definition->partial_footprint->read_resources)
            {
                task.resource_reads.push_back(resource);
            }
            for (const auto& resource :
                 definition->partial_footprint->write_resources)
            {
                task.resource_writes.push_back(resource);
            }
        }
        plan.tasks.push_back(std::move(task));
    }

    // Resolve public output sockets to the storage value supplied through
    // their writable input.  The output socket remains a distinct logical
    // endpoint (so graph connections and diagnostics stay meaningful), but
    // its allocation/lifetime is the input value's allocation.
    for (auto& value : plan.values) {
        if (!value.producer.has_value()
            || value.source.kind != orlgraph::EndpointKind::NodePort)
        {
            continue;
        }
        const auto* node = graph.node(*value.producer);
        const auto* definition = node == nullptr
            ? nullptr : registry.find(node->definition);
        const auto* output = definition == nullptr
            ? nullptr : definition->output(value.source.port.value);
        if (output == nullptr || !output->output_source_port.has_value()) {
            continue;
        }
        const auto connection = std::find_if(
            graph.connections().begin(), graph.connections().end(),
            [&](const orlgraph::Connection& item) {
                return !item.sequence
                    && item.destination.kind
                        == orlgraph::EndpointKind::NodePort
                    && item.destination.owner == *value.producer
                    && (item.destination.port
                            == *output->output_source_port
                        || item.destination.port.value
                            == definition->input(
                                output->output_source_port->value)->name);
            });
        if (connection == graph.connections().end()) {
            result.status = DeformerExecutionPlanStatus::InvalidOutput;
            result.errors.emplace_back(
                "Writable output socket has no storage connection: "
                + value.source.owner.value + ":"
                + value.source.port.value);
            return result;
        }
        const auto* storage = plan.value_for_endpoint(connection->source);
        if (storage == nullptr
            || storage->type.kind != orlgraph::LogicalTypeKind::Buffer)
        {
            result.status = DeformerExecutionPlanStatus::InvalidOutput;
            result.errors.emplace_back(
                "Writable output socket storage is not a graph buffer value: "
                + value.source.owner.value + ":"
                + value.source.port.value);
            return result;
        }
        value.storage_value = storage->id;
    }

    for (auto& value : plan.values) {
        if (!value.producer.has_value()) {
            continue;
        }
        const auto* task = plan.task(*value.producer);
        if (task != nullptr && task->device_capable) {
            value.residency = DeformerValueResidency::Device;
        }
    }

    std::map<orlgraph::StableId, std::set<orlgraph::StableId>>
        dependencies;
    for (const auto& node_id : schedule.order) {
        dependencies.emplace(node_id, std::set<orlgraph::StableId>{});
    }

    for (const auto& connection : graph.connections()) {
        if (connection.feedback && !connection.sequence) {
            continue;
        }
        if (connection.destination.kind
                == orlgraph::EndpointKind::NodePort)
        {
            const auto& destination = connection.destination.owner;
            if (connection.source.kind
                == orlgraph::EndpointKind::NodePort)
            {
                add_dependency(
                    dependencies,
                    destination,
                    connection.source.owner);
                plan.dependency_edges.push_back(
                    DeformerDependencyEdge{
                        connection.source.owner,
                        destination,
                        connection.sequence
                            ? DeformerDependencyKind::Sequence
                            : DeformerDependencyKind::Data});
                if (auto task = std::find_if(
                        plan.tasks.begin(), plan.tasks.end(),
                        [&destination](const DeformerExecutionTask& item) {
                            return item.id == destination;
                        });
                    task != plan.tasks.end())
                {
                    task->input_values.push_back(
                        deformer_value_id(connection.source));
                }
                const auto* source_value =
                    plan.value_for_endpoint(connection.source);
                if (source_value == nullptr) {
                    result.status =
                        DeformerExecutionPlanStatus::InvalidOutput;
                    result.errors.emplace_back(
                        "Connection source has no graph value: "
                        + connection.source.owner.value + ":"
                        + connection.source.port.value);
                    return result;
                }
            auto mutable_value = std::find_if(
                plan.values.begin(), plan.values.end(),
                [&](const DeformerValue& item) {
                    return item.id == source_value->id;
                });
                mutable_value->consumers.push_back(destination);
            } else if (connection.source.kind
                == orlgraph::EndpointKind::GraphInput)
            {
                if (auto task = std::find_if(
                        plan.tasks.begin(), plan.tasks.end(),
                        [&destination](const DeformerExecutionTask& item) {
                            return item.id == destination;
                        });
                    task != plan.tasks.end())
                {
                    task->input_values.push_back(
                        deformer_value_id(connection.source));
                }
                const auto* source_value =
                    plan.value_for_endpoint(connection.source);
                if (source_value == nullptr) {
                    result.status =
                        DeformerExecutionPlanStatus::InvalidGraph;
                    result.errors.emplace_back(
                        "Graph input has no graph value: "
                        + connection.source.owner.value);
                    return result;
                }
                auto mutable_value = std::find_if(
                    plan.values.begin(), plan.values.end(),
                    [&](const DeformerValue& item) {
                        return item.id == source_value->id;
                    });
                mutable_value->consumers.push_back(destination);
            }
        }
        if (connection.destination.kind
                == orlgraph::EndpointKind::GraphOutput)
        {
            const auto* source_value =
                plan.value_for_endpoint(connection.source);
            if (source_value == nullptr) {
                result.status = DeformerExecutionPlanStatus::InvalidOutput;
                result.errors.emplace_back(
                    "Graph output source has no graph value");
                return result;
            }
            auto mutable_value = std::find_if(
                plan.values.begin(), plan.values.end(),
                [&](const DeformerValue& item) {
                    return item.id == source_value->id;
                });
            mutable_value->graph_output = true;
            mutable_value->lifetime = DeformerValueLifetime::Escaped;
            plan.graph_output_values[connection.destination.owner] =
                source_value->id;
            // An aliased public output extends the lifetime of its actual
            // storage as well. Propagate through any nested alias chain.
            auto storage = mutable_value->storage_value;
            while (storage.has_value()) {
                auto storage_value = std::find_if(
                    plan.values.begin(), plan.values.end(),
                    [&](const DeformerValue& item) {
                        return item.id == *storage;
                    });
                if (storage_value == plan.values.end()) {
                    break;
                }
                storage_value->graph_output = true;
                storage_value->lifetime = DeformerValueLifetime::Escaped;
                storage = storage_value->storage_value;
            }
        }
    }

    std::map<orlgraph::StableId, ResourceState> resources;
    for (const auto& node_id : schedule.order) {
        const auto* node = graph.node(node_id);
        const auto* definition = node == nullptr
            ? nullptr : registry.find(node->definition);
        if (definition != nullptr) {
            add_resource_dependency(
                *definition, node_id, &resources, &dependencies);
        }
    }
    // A writable port is an aliasing contract, even when the node's
    // resource declarations use different logical names.  Track the source
    // value that supplies the storage so two in-place writers cannot be
    // placed in the same level.
    std::map<orlgraph::StableId, ResourceState> aliased_storage;
    const auto add_alias_access =
        [&](const orlgraph::StableId& storage,
            const orlgraph::StableId& node,
            orlgraph::AccessMode access) {
        auto& state = aliased_storage[storage];
        const auto add_alias_dependency =
            [&](const orlgraph::StableId& predecessor) {
            add_dependency(dependencies, node, predecessor);
            plan.dependency_edges.push_back(
                DeformerDependencyEdge{
                    predecessor, node,
                    DeformerDependencyKind::Alias});
        };
        if (access == orlgraph::AccessMode::Read) {
            if (state.writer.has_value()) {
                add_alias_dependency(*state.writer);
            }
            state.readers.insert(node);
            return;
        }
        if (state.writer.has_value()) {
            add_alias_dependency(*state.writer);
        }
        for (const auto& reader : state.readers) {
            add_alias_dependency(reader);
        }
        state.readers.clear();
        state.writer = node;
    };
    for (const auto& node_id : schedule.order) {
        const auto* node = graph.node(node_id);
        const auto* definition = node == nullptr
            ? nullptr : registry.find(node->definition);
        if (definition == nullptr) {
            continue;
        }
        for (const auto& input : definition->inputs) {
            if (input.access == orlgraph::AccessMode::Read) {
                continue;
            }
            const auto found = std::find_if(
                graph.connections().begin(),
                graph.connections().end(),
                [&](const orlgraph::Connection& connection) {
                    return connection.destination.kind
                            == orlgraph::EndpointKind::NodePort
                        && connection.destination.owner == node_id
                        && (connection.destination.port == input.id
                            || connection.destination.port.value
                                == input.name);
                });
            if (found == graph.connections().end()
                || (found->source.kind
                        != orlgraph::EndpointKind::NodePort
                    && found->source.kind
                        != orlgraph::EndpointKind::GraphInput))
            {
                continue;
            }
            add_alias_access(
                deformer_value_id(found->source),
                node_id,
                input.access);
        }
    }
    std::optional<orlgraph::StableId> previous_stateful;
    for (const auto& node_id : schedule.order) {
        const auto* node = graph.node(node_id);
        const auto* definition = node == nullptr
            ? nullptr : registry.find(node->definition);
        if (definition == nullptr || !definition->stateful) {
            continue;
        }
        if (previous_stateful.has_value()) {
            add_dependency(
                dependencies, node_id, *previous_stateful);
            plan.dependency_edges.push_back(
                DeformerDependencyEdge{
                    *previous_stateful, node_id,
                    DeformerDependencyKind::State});
        }
        previous_stateful = node_id;
    }
    for (const auto& [node, predecessors] : dependencies) {
        for (const auto& predecessor : predecessors) {
            const bool already_described = std::any_of(
                plan.dependency_edges.begin(),
                plan.dependency_edges.end(),
                [&](const DeformerDependencyEdge& edge) {
                    return edge.predecessor == predecessor
                        && edge.successor == node;
                });
            if (!already_described) {
                plan.dependency_edges.push_back(
                    DeformerDependencyEdge{
                        predecessor, node,
                        DeformerDependencyKind::Resource});
            }
        }
    }

    std::map<orlgraph::StableId, std::size_t> indegree;
    std::map<orlgraph::StableId, std::set<orlgraph::StableId>> outgoing;
    for (const auto& node_id : schedule.order) {
        indegree[node_id] = dependencies[node_id].size();
    }
    for (const auto& [node, predecessors] : dependencies) {
        for (const auto& predecessor : predecessors) {
            outgoing[predecessor].insert(node);
        }
    }

    std::set<orlgraph::StableId> ready;
    for (const auto& [node, count] : indegree) {
        if (count == 0) {
            ready.insert(node);
        }
    }

    std::size_t processed = 0;
    while (!ready.empty()) {
        std::vector<orlgraph::StableId> level;
        for (const auto& node : ready) {
            level.push_back(node);
        }
        ready.clear();
        const auto level_index = plan.levels.size();
        for (const auto& node : level) {
            ++processed;
            plan.graph_order.push_back(node);
            auto* task = const_cast<DeformerExecutionTask*>(
                plan.task(node));
            if (task != nullptr) {
                task->level = level_index;
                for (const auto& predecessor : dependencies[node]) {
                    task->predecessors.push_back(predecessor);
                }
                for (const auto& successor : outgoing[node]) {
                    task->successors.push_back(successor);
                }
            }
            for (const auto& successor : outgoing[node]) {
                auto& count = indegree[successor];
                if (count > 0 && --count == 0) {
                    ready.insert(successor);
                }
            }
        }
        plan.levels.push_back(std::move(level));
    }

    if (processed != graph.nodes().size()) {
        result.status = DeformerExecutionPlanStatus::DependencyCycle;
        result.errors.emplace_back(
            "Deformer execution dependencies contain a cycle");
        return result;
    }

    std::map<orlgraph::StableId, std::size_t> level_by_node;
    for (const auto& task : plan.tasks) {
        level_by_node.emplace(task.id, task.level);
    }
    for (const auto& value : plan.values) {
        if (value.type.kind != orlgraph::LogicalTypeKind::Buffer) {
            continue;
        }
        DeformerBufferRequirement requirement;
        requirement.value = value.id;
        requirement.type = value.type;
        requirement.shape = value.shape;
        requirement.element_stride = value.element_stride;
        requirement.first_level = value.graph_input ? 0 : 0;
        if (value.producer.has_value()) {
            const auto producer = level_by_node.find(*value.producer);
            if (producer != level_by_node.end()) {
                requirement.first_level = producer->second;
            }
        }
        requirement.last_level = requirement.first_level;
        for (const auto& consumer : value.consumers) {
            const auto found = level_by_node.find(consumer);
            if (found != level_by_node.end()) {
                requirement.last_level =
                    std::max(requirement.last_level, found->second);
            }
        }
        requirement.escaped = value.graph_output;
        requirement.persistent = value.graph_input || value.graph_output;
        requirement.alias_of = value.storage_value;
        plan.memory_plan.requirements.push_back(std::move(requirement));
    }
    // An escaped public alias keeps its backing value alive. The value pass
    // above already propagates graph-output state through aliases; this
    // second pass mirrors that rule in the symbolic allocation requirements
    // and also handles an alias chain supplied by a custom node definition.
    for (std::size_t pass = 0;
         pass < plan.memory_plan.requirements.size();
         ++pass)
    {
        bool changed = false;
        for (auto& requirement : plan.memory_plan.requirements) {
            if (!requirement.alias_of.has_value()) {
                continue;
            }
            const auto found = std::find_if(
                plan.memory_plan.requirements.begin(),
                plan.memory_plan.requirements.end(),
                [&](const DeformerBufferRequirement& candidate) {
                    return candidate.value == *requirement.alias_of;
                });
            if (found == plan.memory_plan.requirements.end()) {
                result.status = DeformerExecutionPlanStatus::InvalidOutput;
                result.errors.emplace_back(
                    "Deformer output aliases an unavailable buffer value");
                return result;
            }
            const bool persistent = requirement.persistent
                || found->persistent;
            const bool escaped = requirement.escaped || found->escaped;
            const auto first_level = std::min(
                found->first_level, requirement.first_level);
            const auto last_level = std::max(
                found->last_level, requirement.last_level);
            if (persistent != found->persistent
                || escaped != found->escaped
                || first_level != found->first_level
                || last_level != found->last_level)
            {
                found->persistent = persistent;
                found->escaped = escaped;
                found->first_level = first_level;
                found->last_level = last_level;
                changed = true;
            }
        }
        if (!changed) {
            break;
        }
    }
    // Assign symbolic slots using interval reuse.  The backend allocator is
    // deliberately not part of the graph compiler: it can turn these slots
    // into CUDA/CPU/Metal leases once runtime element counts are known.
    std::vector<std::size_t> transient_last_levels;
    std::size_t persistent_slot = 0;
    std::map<orlgraph::StableId, DeformerMemoryAllocation>
        allocation_by_value;
    for (const auto& requirement : plan.memory_plan.requirements) {
        if (requirement.alias_of.has_value()) {
            const auto found = allocation_by_value.find(
                *requirement.alias_of);
            if (found == allocation_by_value.end()) {
                result.status = DeformerExecutionPlanStatus::InvalidOutput;
                result.errors.emplace_back(
                    "Deformer output alias is ordered after its storage "
                    "allocation");
                return result;
            }
            auto allocation = found->second;
            allocation.value = requirement.value;
            allocation_by_value.emplace(
                requirement.value, allocation);
            plan.memory_plan.allocations.push_back(std::move(allocation));
            continue;
        }
        if (requirement.persistent) {
            DeformerMemoryAllocation allocation{
                requirement.value,
                plan.memory_plan.requirements.size()
                    + persistent_slot++,
                true};
            allocation_by_value.emplace(
                requirement.value, allocation);
            plan.memory_plan.allocations.push_back(std::move(allocation));
            continue;
        }
        std::size_t slot = 0;
        for (; slot < transient_last_levels.size(); ++slot) {
            if (transient_last_levels[slot] < requirement.first_level) {
                break;
            }
        }
        if (slot == transient_last_levels.size()) {
            transient_last_levels.push_back(requirement.last_level);
        } else {
            transient_last_levels[slot] = requirement.last_level;
        }
        DeformerMemoryAllocation allocation{
            requirement.value, slot, false};
        allocation_by_value.emplace(
            requirement.value, allocation);
        plan.memory_plan.allocations.push_back(std::move(allocation));
    }
    plan.memory_plan.transient_slot_count =
        transient_last_levels.size();

    // The graph schedule is a stable input to the plan signature. A caller
    // may hash the complete graph separately; this value still changes when
    // node order/content changes in the common path.
    std::size_t fingerprint = 1469598103934665603ull;
    const auto hash_text = [&fingerprint](std::string_view text) {
        for (const auto character : text) {
            fingerprint ^= static_cast<unsigned char>(character);
            fingerprint *= 1099511628211ull;
        }
    };
    for (const auto& [id, node] : graph.nodes()) {
        hash_text(id.value);
        hash_text(node.definition.value);
    }
    for (const auto& connection : graph.connections()) {
        hash_text(connection.source.owner.value);
        hash_text(connection.source.port.value);
        hash_text(connection.destination.owner.value);
        hash_text(connection.destination.port.value);
        hash_text(connection.sequence ? "sequence" : "data");
    }
    for (const auto& [id, input] : graph.inputs()) {
        hash_text(id.value);
        hash_text(input.type.canonical_name());
        hash_text(input.shape.canonical_name());
    }
    for (const auto& [id, output] : graph.outputs()) {
        hash_text(id.value);
        hash_text(output.type.canonical_name());
        hash_text(output.shape.canonical_name());
    }
    plan.graph_fingerprint = fingerprint;
    plan.topology_revision = fingerprint;
    plan.backend_capability_revision = 0;
    for (const auto& task : plan.tasks) {
        plan.backend_capability_revision =
            plan.backend_capability_revision * 31u
            + (task.device_capable ? 1u : 0u);
    }
    result.plan = std::move(plan);
    return result;
}

} // namespace orlrig
