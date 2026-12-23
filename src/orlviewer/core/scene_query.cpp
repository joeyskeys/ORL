#include "scene_query.hpp"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <string>
#include <tuple>
#include <type_traits>
#include <utility>

#include <glm/vec3.hpp>

#include "orlrig/deformer.hpp"
#include "orlrig/joint.hpp"
#include "orlrig/locator.hpp"
#include "orlrig/weight.hpp"

namespace ORL::viewer_core
{
namespace
{

QueryVec3 query_vec3(const glm::vec3& value) {
    return QueryVec3{{
        static_cast<double>(value.x),
        static_cast<double>(value.y),
        static_cast<double>(value.z)}};
}

QueryVec4 query_vec4(const double* value) {
    return QueryVec4{{
        value[0], value[1], value[2], value[3]}};
}

QueryMatrix query_matrix(const glm::mat4& value) {
    QueryMatrix result;
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) {
            result.values[static_cast<std::size_t>(row * 4 + column)] =
                static_cast<double>(value[column][row]);
        }
    }
    return result;
}

std::string kind_name(orlrig::ComponentKind kind) {
    switch (kind) {
    case orlrig::ComponentKind::Joint:
        return "joint";
    case orlrig::ComponentKind::Weight:
        return "weight";
    case orlrig::ComponentKind::Curve:
        return "curve";
    case orlrig::ComponentKind::Constraint:
        return "constraint";
    case orlrig::ComponentKind::Deformer:
        return "deformer";
    case orlrig::ComponentKind::Controller:
        return "controller";
    case orlrig::ComponentKind::Locator:
        return "locator";
    }
    return "unknown";
}

std::optional<QueryRef> query_ref(
    const AuthoringDocument& document,
    orlrig::ComponentId id)
{
    if (!id) {
        return std::nullopt;
    }
    const auto* component = document.components().find(id);
    if (component == nullptr) {
        return std::nullopt;
    }
    return QueryRef{id.value, component->name, kind_name(component->kind)};
}

std::string transform_parent_kind(orlrig::TransformParentKind kind) {
    switch (kind) {
    case orlrig::TransformParentKind::World:
        return "world";
    case orlrig::TransformParentKind::Joint:
        return "joint";
    case orlrig::TransformParentKind::Locator:
        return "locator";
    }
    return "unknown";
}

std::string graph_stage_name(orlgraph::GraphStage stage) {
    return stage == orlgraph::GraphStage::Solver
        ? "solver" : "deformer";
}

std::string port_direction_name(orlgraph::PortDirection direction) {
    switch (direction) {
    case orlgraph::PortDirection::Input:
        return "input";
    case orlgraph::PortDirection::Output:
        return "output";
    case orlgraph::PortDirection::InOut:
        return "inout";
    }
    return "unknown";
}

std::string port_cardinality_name(orlgraph::PortCardinality cardinality) {
    switch (cardinality) {
    case orlgraph::PortCardinality::Scalar:
        return "scalar";
    case orlgraph::PortCardinality::Array:
        return "array";
    case orlgraph::PortCardinality::Buffer:
        return "buffer";
    }
    return "unknown";
}

std::string access_mode_name(orlgraph::AccessMode access) {
    switch (access) {
    case orlgraph::AccessMode::Read:
        return "read";
    case orlgraph::AccessMode::Write:
        return "write";
    case orlgraph::AccessMode::ReadWrite:
        return "read_write";
    }
    return "unknown";
}

std::string endpoint_kind_name(orlgraph::EndpointKind kind) {
    switch (kind) {
    case orlgraph::EndpointKind::NodePort:
        return "node_port";
    case orlgraph::EndpointKind::GraphInput:
        return "graph_input";
    case orlgraph::EndpointKind::GraphOutput:
        return "graph_output";
    }
    return "unknown";
}

std::string parameter_source_kind_name(
    orlgraph::ParameterSourceKind kind)
{
    switch (kind) {
    case orlgraph::ParameterSourceKind::Constant:
        return "constant";
    case orlgraph::ParameterSourceKind::GraphInput:
        return "graph_input";
    case orlgraph::ParameterSourceKind::NodeOutput:
        return "node_output";
    case orlgraph::ParameterSourceKind::ResourceAttribute:
        return "resource_attribute";
    case orlgraph::ParameterSourceKind::Derived:
        return "derived";
    case orlgraph::ParameterSourceKind::State:
        return "state";
    }
    return "unknown";
}

std::string logical_type_name(const orlgraph::LogicalType& type) {
    return type.canonical_name();
}

QueryValue constant_value(const orlgraph::ConstantValue& constant);

QueryValue graph_value(const orlgraph::Value& value) {
    return std::visit(
        [](const auto& current) -> QueryValue {
            using ValueType = std::decay_t<decltype(current)>;
            if constexpr (std::is_same_v<ValueType, std::monostate>) {
                return QueryValue{nullptr};
            } else if constexpr (std::is_same_v<ValueType, bool>) {
                return QueryValue{current};
            } else if constexpr (std::is_same_v<ValueType, std::int64_t>) {
                return QueryValue{current};
            } else if constexpr (std::is_same_v<ValueType, double>) {
                return QueryValue{current};
            } else if constexpr (std::is_same_v<ValueType, std::string>) {
                return QueryValue{current};
            } else if constexpr (
                std::is_same_v<ValueType, std::vector<std::int64_t>>)
            {
                QueryValue::Array result;
                result.reserve(current.size());
                for (const auto value : current) {
                    result.emplace_back(value);
                }
                return QueryValue{std::move(result)};
            } else if constexpr (
                std::is_same_v<ValueType, std::vector<double>>)
            {
                QueryValue::Array result;
                result.reserve(current.size());
                for (const auto value : current) {
                    result.emplace_back(value);
                }
                return QueryValue{std::move(result)};
            } else {
                return QueryValue{nullptr};
            }
        },
        value);
}

QueryValue constant_value(const orlgraph::ConstantValue& constant) {
    QueryValue::Object result;
    result.emplace("type", constant.type.canonical_name());
    result.emplace("value", graph_value(constant.value));
    return QueryValue{std::move(result)};
}

QueryGraphEndpoint graph_endpoint(const orlgraph::Endpoint& endpoint) {
    return QueryGraphEndpoint{
        endpoint_kind_name(endpoint.kind),
        endpoint.owner.value,
        endpoint.port.value};
}

QueryGraphPort graph_port(
    const orlgraph::InterfacePort& port)
{
    QueryGraphPort result;
    result.id = port.id.value;
    result.name = port.name;
    result.direction = port_direction_name(port.direction);
    result.cardinality =
        port.type.kind == orlgraph::LogicalTypeKind::Buffer
            ? "buffer"
            : port.type.kind == orlgraph::LogicalTypeKind::Array
                ? "array" : "scalar";
    result.type = logical_type_name(port.type);
    result.domain = port.domain.canonical_name();
    result.shape = port.shape.canonical_name();
    result.access.clear();
    result.required = port.required;
    result.binding = port.binding;
    result.semantic = port.semantic;
    result.coordinate_space = port.coordinate_space;
    if (port.default_value.has_value()) {
        result.default_value = constant_value(*port.default_value);
    }
    return result;
}

QueryGraphPort graph_port(const orlgraph::Port& port) {
    QueryGraphPort result;
    result.id = port.id.value;
    result.name = port.name;
    result.direction = port_direction_name(port.direction);
    result.cardinality = port_cardinality_name(port.cardinality);
    result.type = logical_type_name(port.type);
    result.domain = port.domain.canonical_name();
    result.shape = port.shape.canonical_name();
    result.access = access_mode_name(port.access);
    result.required = port.required;
    result.semantic = port.semantic;
    result.coordinate_space = port.coordinate_space;
    if (port.default_value.has_value()) {
        result.default_value = constant_value(*port.default_value);
    }
    return result;
}

QueryGraphParameterMapping graph_mapping(
    const orlgraph::ParameterMapping& mapping)
{
    QueryGraphParameterMapping result;
    result.parameter = mapping.parameter;
    result.source_kind = parameter_source_kind_name(mapping.source_kind);
    result.source = graph_endpoint(mapping.source);
    if (mapping.constant.has_value()) {
        result.constant = constant_value(*mapping.constant);
    }
    result.resource_attribute = mapping.resource_attribute;
    result.conversion = mapping.conversion;
    result.compile_time = mapping.compile_time;
    return result;
}

QueryGraph graph_module(
    const orlgraph::GraphModule& module,
    orlgraph::GraphStage stage)
{
    QueryGraph result;
    result.stage = graph_stage_name(stage);
    result.module_id = module.module_id;
    result.version_major = module.version.major;
    result.version_minor = module.version.minor;
    result.version_patch = module.version.patch;
    result.language_version = module.language_version;
    result.logical_abi_version = module.logical_abi_version;

    for (const auto& [id, node] : module.nodes()) {
        QueryGraphNode value;
        value.id = id.value;
        value.definition = node.definition.value;
        value.name = node.name;
        value.execution_order = node.execution_order;
        for (const auto& [parameter, constant] : node.parameter_values) {
            value.parameter_values.emplace(
                parameter, constant_value(constant));
        }
        for (const auto& mapping : node.parameter_mappings) {
            value.parameter_mappings.push_back(graph_mapping(mapping));
        }
        result.nodes.push_back(std::move(value));
    }
    for (const auto& [_, input] : module.inputs()) {
        result.inputs.push_back(graph_port(input));
    }
    for (const auto& [_, output] : module.outputs()) {
        result.outputs.push_back(graph_port(output));
    }
    for (const auto& [id, resource] : module.resources()) {
        QueryGraphResource value;
        value.id = id.value;
        value.name = resource.name;
        value.type = logical_type_name(resource.type);
        value.domain = resource.domain.canonical_name();
        value.shape = resource.shape.canonical_name();
        value.access = access_mode_name(resource.access);
        value.observable = resource.observable;
        value.binding = resource.binding;
        result.resources.push_back(std::move(value));
    }
    for (const auto& connection : module.connections()) {
        QueryGraphConnection value;
        value.source = graph_endpoint(connection.source);
        value.destination = graph_endpoint(connection.destination);
        value.conversion = connection.conversion;
        value.shape = connection.shape.canonical_name();
        value.feedback = connection.feedback;
        value.sequence = connection.sequence;
        result.connections.push_back(std::move(value));
    }
    std::sort(result.connections.begin(), result.connections.end(),
        [](const QueryGraphConnection& left,
            const QueryGraphConnection& right) {
            return std::tie(
                left.source.kind, left.source.owner, left.source.port,
                left.destination.kind, left.destination.owner,
                left.destination.port)
                < std::tie(
                    right.source.kind, right.source.owner, right.source.port,
                    right.destination.kind, right.destination.owner,
                    right.destination.port);
        });
    return result;
}

QueryBufferInfo buffer_info(
    const ORL::exec::OrlBuffer& buffer)
{
    return QueryBufferInfo{
        buffer.orl_type(),
        buffer.count(),
        buffer.element_stride(),
        false};
}

QueryTransformParent transform_parent_query(
    const AuthoringDocument& document,
    const orlrig::TransformParentRelation& relation)
{
    QueryTransformParent result;
    result.child = *query_ref(document, relation.child);
    result.parent = query_ref(document, relation.parent);
    result.parent_kind = transform_parent_kind(relation.parent_kind);
    result.local_offset = query_matrix(relation.local_offset);
    result.inherit_translation = relation.inherit_translation;
    result.inherit_rotation = relation.inherit_rotation;
    result.inherit_scale = relation.inherit_scale;
    result.enabled = relation.enabled;
    return result;
}

void fill_weight_values(
    const AuthoringDocument& document,
    const orlrig::WeightData& source,
    QueryWeightPayload& destination,
    bool include_data)
{
    destination.weights = buffer_info(source.weights);
    destination.weights.data_included = include_data;
    if (!include_data) {
        return;
    }
    destination.values.reserve(source.weights.count());
    for (std::size_t index = 0; index < source.weights.count(); ++index) {
        orlrig::Weight value{};
        if (!source.weights.read(index, &value)) {
            destination.values.clear();
            destination.weights.data_included = false;
            return;
        }
        QueryWeightValue result;
        result.weight = value.weight;
        if (value.joint >= 0) {
            const auto ids = document.components().packed_joint_ids();
            if (static_cast<std::size_t>(value.joint) < ids.size()) {
                result.joint = query_ref(
                    document, ids[static_cast<std::size_t>(value.joint)]);
            }
        }
        destination.values.push_back(std::move(result));
    }
}

void fill_deformer_values(
    const orlrig::DeformerData& source,
    QueryDeformerPayload& destination,
    bool include_data)
{
    destination.bind_positions = buffer_info(source.bind_positions);
    destination.inverse_binds = buffer_info(source.inverse_binds);
    destination.bind_positions.data_included = include_data;
    destination.inverse_binds.data_included = include_data;
    if (!include_data) {
        return;
    }
    if (source.bind_positions.element_stride() < sizeof(double) * 3
        || source.inverse_binds.element_stride() < sizeof(double) * 16)
    {
        destination.bind_positions.data_included = false;
        destination.inverse_binds.data_included = false;
        return;
    }
    const auto* positions =
        static_cast<const double*>(source.bind_positions.data());
    const auto* matrices =
        static_cast<const double*>(source.inverse_binds.data());
    if ((source.bind_positions.count() != 0 && positions == nullptr)
        || (source.inverse_binds.count() != 0 && matrices == nullptr))
    {
        destination.bind_positions.data_included = false;
        destination.inverse_binds.data_included = false;
        return;
    }
    destination.bind_position_values.reserve(source.bind_positions.count());
    for (std::size_t index = 0;
        index < source.bind_positions.count(); ++index)
    {
        const auto* value = reinterpret_cast<const std::byte*>(positions)
            + index * source.bind_positions.element_stride();
        const auto* point = reinterpret_cast<const double*>(value);
        destination.bind_position_values.push_back(QueryVec3{{
            point[0], point[1], point[2]}});
    }
    destination.inverse_bind_values.reserve(source.inverse_binds.count());
    for (std::size_t index = 0;
        index < source.inverse_binds.count(); ++index)
    {
        const auto* value = reinterpret_cast<const std::byte*>(matrices)
            + index * source.inverse_binds.element_stride();
        const auto* matrix = reinterpret_cast<const double*>(value);
        QueryMatrix result;
        for (int row = 0; row < 4; ++row) {
            for (int column = 0; column < 4; ++column) {
                result.values[static_cast<std::size_t>(row * 4 + column)] =
                    matrix[row * 4 + column];
            }
        }
        destination.inverse_bind_values.push_back(std::move(result));
    }
}

std::string lowercase(std::string value) {
    for (char& character : value) {
        character = static_cast<char>(
            std::tolower(static_cast<unsigned char>(character)));
    }
    return value;
}

QueryValue vec3_value(const QueryVec3& value) {
    QueryValue::Array result;
    for (const auto current : value.values) {
        result.emplace_back(current);
    }
    return QueryValue{std::move(result)};
}

QueryValue vec4_value(const QueryVec4& value) {
    QueryValue::Array result;
    for (const auto current : value.values) {
        result.emplace_back(current);
    }
    return QueryValue{std::move(result)};
}

QueryValue matrix_value(const QueryMatrix& value) {
    QueryValue::Array rows;
    for (int row = 0; row < 4; ++row) {
        QueryValue::Array columns;
        for (int column = 0; column < 4; ++column) {
            columns.emplace_back(
                value.values[static_cast<std::size_t>(row * 4 + column)]);
        }
        rows.emplace_back(std::move(columns));
    }
    return QueryValue{std::move(rows)};
}

QueryValue optional_ref_value(const std::optional<QueryRef>& ref) {
    return ref.has_value() ? to_query_value(*ref) : QueryValue{nullptr};
}

QueryValue endpoint_value(const QueryGraphEndpoint& endpoint) {
    QueryValue::Object result;
    result.emplace("kind", endpoint.kind);
    result.emplace("owner", endpoint.owner);
    result.emplace("port", endpoint.port);
    return QueryValue{std::move(result)};
}

QueryValue graph_port_value(const QueryGraphPort& port) {
    QueryValue::Object result;
    result.emplace("id", port.id);
    result.emplace("name", port.name);
    result.emplace("direction", port.direction);
    result.emplace("cardinality", port.cardinality);
    result.emplace("type", port.type);
    result.emplace("domain", port.domain);
    result.emplace("shape", port.shape);
    result.emplace("access", port.access);
    result.emplace("required", port.required);
    result.emplace(
        "default_value",
        port.default_value.has_value()
            ? *port.default_value : QueryValue{nullptr});
    result.emplace("binding", port.binding);
    result.emplace("semantic", port.semantic);
    result.emplace("coordinate_space", port.coordinate_space);
    return QueryValue{std::move(result)};
}

QueryValue transform_parent_value(const QueryTransformParent& relation) {
    QueryValue::Object result;
    result.emplace("child", to_query_value(relation.child));
    result.emplace(
        "parent", optional_ref_value(relation.parent));
    result.emplace("parent_kind", relation.parent_kind);
    result.emplace("local_offset", matrix_value(relation.local_offset));
    result.emplace("inherit_translation", relation.inherit_translation);
    result.emplace("inherit_rotation", relation.inherit_rotation);
    result.emplace("inherit_scale", relation.inherit_scale);
    result.emplace("enabled", relation.enabled);
    return QueryValue{std::move(result)};
}

QueryValue constant_parameter_value(
    const std::map<std::string, QueryValue>& values)
{
    QueryValue::Object result;
    for (const auto& [name, value] : values) {
        result.emplace(name, value);
    }
    return QueryValue{std::move(result)};
}

} // namespace

std::vector<QueryGraphDefinition> query_graph_definitions(
    const orlgraph::NodeRegistry& registry,
    std::string_view stage,
    bool include_hidden)
{
    std::string filter{stage};
    std::transform(
        filter.begin(), filter.end(), filter.begin(),
        [](unsigned char character) {
            return static_cast<char>(std::tolower(character));
        });

    std::vector<QueryGraphDefinition> result;
    for (const auto& [id, definition] : registry.definitions()) {
        if (!include_hidden && definition.hidden) {
            continue;
        }
        const auto mask = definition.allowed_stages;
        const bool solver = graph_stage_allowed(
            mask, orlgraph::GraphStage::Solver);
        const bool deformer = graph_stage_allowed(
            mask, orlgraph::GraphStage::Deformer);
        if (!filter.empty()
            && ((filter == "solver" && !solver)
                || (filter == "deformer" && !deformer)
                || (filter != "solver" && filter != "deformer")))
        {
            continue;
        }

        QueryGraphDefinition value;
        value.id = id.value;
        value.qualified_name = definition.qualified_name;
        value.hidden = definition.hidden;
        if (solver) {
            value.stages.push_back("solver");
        }
        if (deformer) {
            value.stages.push_back("deformer");
        }
        value.version_major = definition.version.major;
        value.version_minor = definition.version.minor;
        value.version_patch = definition.version.patch;
        for (const auto& input : definition.inputs) {
            value.inputs.push_back(graph_port(input));
        }
        for (const auto& output : definition.outputs) {
            value.outputs.push_back(graph_port(output));
        }
        for (const auto& parameter : definition.parameters) {
            QueryGraphParameter query;
            query.id = parameter.id.value;
            query.name = parameter.name;
            query.type = logical_type_name(parameter.type);
            query.compile_time = parameter.compile_time;
            query.semantic = parameter.semantic;
            if (parameter.default_value.has_value()) {
                query.default_value = constant_value(
                    *parameter.default_value);
            }
            value.parameters.push_back(std::move(query));
        }
        value.capabilities = definition.capabilities;
        value.operation = definition.operation;
        value.pure = definition.pure;
        value.stateful = definition.stateful;
        result.push_back(std::move(value));
    }
    return result;
}

SceneQuerySnapshot build_scene_snapshot(
    const AuthoringDocument& document,
    std::string backend,
    std::uint64_t epoch,
    std::uint64_t revision,
    SceneQueryOptions options,
    MeshGeometryProvider* geometry)
{
    SceneQuerySnapshot result;
    result.backend = lowercase(std::move(backend));
    if (result.backend.empty()) {
        result.backend = "cpu";
    }
    result.epoch = epoch;
    result.revision = revision;
    result.document_revision = document.revision();
    result.topology_revision =
        document.components().topology_revision();
    result.relation_revision =
        document.components().relation_revision();
    result.selection_revision = document.selection_revision();
    result.graph_revision = document.graph_revision();
    result.scene_revision = document.scene().revision();
    result.scene_pose_revision = document.scene().pose_revision();
    result.coordinate_frame = QueryFrame{
        document.coordinate_frame().flag,
        document.coordinate_frame().right_handed};

    const auto packed_joints = document.components().packed_joints();
    const auto packed_joint_ids = document.components().packed_joint_ids();

    document.components().for_each(
        [&](const orlrig::Component& source) {
            QueryComponent component;
            component.id = source.id.value;
            component.name = source.name;
            component.kind = kind_name(source.kind);
            component.selected =
                document.is_component_selected(source.id);

            if (source.kind == orlrig::ComponentKind::Joint) {
                const auto index =
                    document.components().joint_index(source.id);
                const auto* value =
                    document.components().joint(source.id);
                if (value != nullptr
                    && index >= 0
                    && static_cast<std::size_t>(index) < packed_joints.size())
                {
                    QueryJointPayload joint;
                    joint.packed_index = index;
                    joint.local_translation = QueryVec3{{
                        value->translation[0],
                        value->translation[1],
                        value->translation[2]}};
                    joint.local_rotation = query_vec4(value->rotation);
                    joint.local_scale = QueryVec3{{
                        value->scale[0],
                        value->scale[1],
                        value->scale[2]}};
                    joint.local_matrix =
                        query_matrix(orlrig::joint_local_matrix(*value));
                    const auto world =
                        orlrig::joint_world_matrix(packed_joints, index);
                    joint.world_matrix = query_matrix(world);
                    joint.world_translation = query_vec3(glm::vec3{world[3]});
                    component.translation = joint.world_translation;
                    component.translation_available = true;
                    if (value->parent >= 0
                        && static_cast<std::size_t>(value->parent)
                            < packed_joint_ids.size())
                    {
                        joint.parent = query_ref(
                            document,
                            packed_joint_ids[
                                static_cast<std::size_t>(value->parent)]);
                        component.parent = joint.parent;
                    }
                    component.joint = std::move(joint);
                }
            } else if (source.kind == orlrig::ComponentKind::Locator) {
                const auto* value =
                    document.components().locator(source.id);
                if (value != nullptr) {
                    QueryLocatorPayload locator;
                    locator.world_matrix = query_matrix(value->xform);
                    locator.world_translation =
                        query_vec3(orlrig::locator_origin(*value));
                    component.translation = locator.world_translation;
                    component.translation_available = true;
                    if (const auto controller =
                            document.default_controller(source.id);
                        controller)
                    {
                        locator.default_controller =
                            query_ref(document, controller);
                    }
                    component.locator = std::move(locator);
                }
                if (const auto* relation =
                        document.transform_parent(source.id);
                    relation != nullptr)
                {
                    component.transform_parent =
                        transform_parent_query(document, *relation);
                }
            } else if (source.kind == orlrig::ComponentKind::Controller) {
                const auto* value =
                    document.components().controller(source.id);
                if (value != nullptr) {
                    QueryControllerPayload controller;
                    const auto* attachment =
                        document.controller_attachment(source.id);
                    const bool locator_attachment =
                        attachment != nullptr
                        && attachment->target_kind
                            == AttachmentTargetKind::Locator;
                    const auto effective =
                        document.controller_world_xform(source.id);
                    controller.setup_matrix = query_matrix(
                        locator_attachment ? effective : value->xform);
                    controller.input_matrix = query_matrix(
                        locator_attachment
                            ? glm::mat4{1.0f} : value->input_xform);
                    controller.effective_world_matrix =
                        query_matrix(effective);
                    controller.world_translation =
                        query_vec3(glm::vec3{effective[3]});
                    component.translation = controller.world_translation;
                    component.translation_available = true;
                    if (const auto* shape =
                            document.controller_shape(source.id);
                        shape != nullptr)
                    {
                        controller.shape = *shape;
                    }
                    if (attachment != nullptr) {
                        QueryControllerAttachment value_attachment;
                        if (const auto target =
                                query_ref(document, attachment->target);
                            target.has_value())
                        {
                            value_attachment.controller = QueryRef{
                                source.id.value,
                                source.name,
                                kind_name(source.kind)};
                            value_attachment.target = *target;
                            value_attachment.offset =
                                query_matrix(attachment->xform);
                            value_attachment.input_drives_target =
                                attachment->input_drives_target;
                            value_attachment.is_default =
                                attachment->is_default;
                            controller.attachment =
                                std::move(value_attachment);
                        }
                    }
                    component.controller = std::move(controller);
                }
            } else if (source.kind == orlrig::ComponentKind::Constraint) {
                if (const auto* value =
                        document.components().constraint(source.id);
                    value != nullptr)
                {
                    QueryConstraintPayload constraint;
                    constraint.type = value->type;
                    constraint.root = query_ref(document, value->root);
                    constraint.mid = query_ref(document, value->mid);
                    constraint.end = query_ref(document, value->end);
                    constraint.target =
                        query_ref(document, value->target);
                    constraint.pole = query_ref(document, value->pole);
                    constraint.bound = value->bound;
                    component.constraint = std::move(constraint);
                }
            } else if (source.kind == orlrig::ComponentKind::Curve) {
                component.curve_payload = true;
            } else if (source.kind == orlrig::ComponentKind::Weight) {
                if (const auto* value =
                        document.components().weight(source.id);
                    value != nullptr)
                {
                    QueryWeightPayload weight;
                    weight.weight_count =
                        static_cast<std::size_t>(
                            std::max<std::int64_t>(
                                value->weight_cnt, 0));
                    fill_weight_values(
                        document, *value, weight, options.include_data);
                    component.weight = std::move(weight);
                }
            } else if (source.kind == orlrig::ComponentKind::Deformer) {
                if (const auto* value =
                        document.components().deformer(source.id);
                    value != nullptr)
                {
                    QueryDeformerPayload deformer;
                    deformer.type = value->type;
                    deformer.mesh_name = value->mesh_name;
                    deformer.bind_model = query_matrix(value->bind_model);
                    deformer.bound = value->bound;
                    fill_deformer_values(
                        *value, deformer, options.include_data);
                    component.deformer = std::move(deformer);
                }
            }
            result.components.push_back(std::move(component));
        });

    std::sort(result.components.begin(), result.components.end(),
        [](const QueryComponent& left, const QueryComponent& right) {
            return std::tie(left.name, left.id)
                < std::tie(right.name, right.id);
        });

    for (const auto id : document.selection()) {
        if (const auto ref = query_ref(document, id); ref.has_value()) {
            result.selection.push_back(*ref);
        }
    }

    for (const auto& [name, id] : document.roles()) {
        if (const auto ref = query_ref(document, id); ref.has_value()) {
            result.roles.push_back(QueryRole{name, *ref});
        }
    }
    std::sort(result.roles.begin(), result.roles.end(),
        [](const QueryRole& left, const QueryRole& right) {
            return left.name < right.name;
        });

    for (const auto& relation : document.components().transform_parents()) {
        if (const auto child = query_ref(document, relation.child);
            child.has_value())
        {
            result.transform_parents.push_back(
                transform_parent_query(document, relation));
        }
    }

    for (const auto& component : result.components) {
        if (!component.controller.has_value()
            || !component.controller->attachment.has_value())
        {
            continue;
        }
        result.controller_attachments.push_back(
            *component.controller->attachment);
    }
    std::sort(result.controller_attachments.begin(),
        result.controller_attachments.end(),
        [](const QueryControllerAttachment& left,
            const QueryControllerAttachment& right) {
            return std::tie(left.target.id, left.target.name)
                < std::tie(right.target.id, right.target.name);
        });

    for (const auto& mesh : document.scene().meshes()) {
        QuerySceneMesh value;
        value.name = mesh.name;
        value.source_path = mesh.source_path.generic_string();
        value.model = query_matrix(mesh.model);
        value.vertex_count = mesh.vertex_count;
        value.index_count = mesh.index_count;
        if (options.include_data) {
            std::string geometry_error;
            const auto rest = geometry == nullptr
                ? std::optional<orlrig::MeshData>{}
                : geometry->rest_geometry(mesh.name, true, &geometry_error);
            if (!rest.has_value()) {
                value.data_included = false;
                value.geometry_unavailable = true;
            } else {
                value.data_included = true;
                value.positions.reserve(rest->positions.size());
                for (const auto& position : rest->positions) {
                    value.positions.push_back(query_vec3(position));
                }
                value.indices = rest->indices;
                value.vertex_count = rest->positions.size();
                value.index_count = rest->indices.size();
            }
        }
        result.scene_meshes.push_back(std::move(value));
    }
    std::sort(result.scene_meshes.begin(), result.scene_meshes.end(),
        [](const QuerySceneMesh& left, const QuerySceneMesh& right) {
            return left.name < right.name;
        });

    for (const auto& object : document.scene().objects()) {
        QuerySceneObject value;
        value.id = object.id;
        value.name = object.name;
        value.mesh_name = object.mesh_name;
        value.solver_participates = object.solver_participates;
        value.model = query_matrix(object.evaluated_model);
        value.authored_model = query_matrix(object.model);
        value.evaluated_model = query_matrix(object.evaluated_model);
        if (const auto* relation =
                document.scene().object_parent(object.id);
            relation != nullptr)
        {
            QueryTransformParent parent;
            parent.child = {
                object.id, object.name, "scene_object"};
            parent.parent_kind = relation->parent_kind
                == SceneObjectParentKind::Joint ? "joint"
                : relation->parent_kind == SceneObjectParentKind::Locator
                    ? "locator"
                    : relation->parent_kind
                        == SceneObjectParentKind::SceneObject
                        ? "scene_object" : "world";
            if (relation->parent_kind
                != SceneObjectParentKind::World)
            {
                if (relation->parent_kind
                    == SceneObjectParentKind::SceneObject)
                {
                    if (const auto* parent_object =
                            document.scene().find_object(
                                relation->parent_id);
                        parent_object != nullptr)
                    {
                        parent.parent = QueryRef{
                            parent_object->id,
                            parent_object->name,
                            "scene_object"};
                    }
                } else {
                    const auto* parent_component =
                        document.components().find(
                            orlrig::ComponentId{relation->parent_id});
                    if (parent_component != nullptr) {
                        parent.parent = QueryRef{
                            parent_component->id.value,
                            parent_component->name,
                            parent.parent_kind};
                    }
                }
            }
            parent.local_offset = query_matrix(relation->local_offset);
            parent.inherit_translation = relation->inherit_translation;
            parent.inherit_rotation = relation->inherit_rotation;
            parent.inherit_scale = relation->inherit_scale;
            parent.enabled = relation->enabled;
            value.parent = std::move(parent);
        }
        result.scene_objects.push_back(std::move(value));
    }
    std::sort(result.scene_objects.begin(), result.scene_objects.end(),
        [](const QuerySceneObject& left, const QuerySceneObject& right) {
            return std::tie(left.name, left.id)
                < std::tie(right.name, right.id);
        });

    if (document.has_stage_graphs()) {
        result.graphs.push_back(graph_module(
            document.stage_graph(orlgraph::GraphStage::Solver),
            orlgraph::GraphStage::Solver));
        result.graphs.push_back(graph_module(
            document.stage_graph(orlgraph::GraphStage::Deformer),
            orlgraph::GraphStage::Deformer));
    } else if (!document.graph().module_id.empty()
        || !document.graph().nodes().empty()
        || !document.graph().inputs().empty()
        || !document.graph().outputs().empty()
        || !document.graph().resources().empty())
    {
        result.graphs.push_back(graph_module(
            document.graph(), orlgraph::GraphStage::Deformer));
    }
    std::sort(result.graphs.begin(), result.graphs.end(),
        [](const QueryGraph& left, const QueryGraph& right) {
            return left.stage < right.stage;
        });

    for (const auto& [graph_input, scene_input] :
        document.input_mappings())
    {
        QueryInputMapping value;
        value.graph_input_id = graph_input.value;
        value.scene_input_id = scene_input.value;
        for (const auto& graph : result.graphs) {
            for (const auto& input : graph.inputs) {
                if (input.id == graph_input.value) {
                    value.graph_binding = input.binding;
                    break;
                }
            }
        }
        result.input_mappings.push_back(std::move(value));
    }
    std::sort(result.input_mappings.begin(), result.input_mappings.end(),
        [](const QueryInputMapping& left, const QueryInputMapping& right) {
            return left.graph_input_id < right.graph_input_id;
        });

    return result;
}

std::optional<QueryComponent> find_component_query(
    const SceneQuerySnapshot& snapshot,
    std::string_view selector)
{
    std::uint64_t id = 0;
    bool numeric = !selector.empty();
    for (const char character : selector) {
        if (character < '0' || character > '9') {
            numeric = false;
            break;
        }
        const auto digit = static_cast<std::uint64_t>(character - '0');
        if (id > (std::numeric_limits<std::uint64_t>::max() - digit) / 10) {
            numeric = false;
            break;
        }
        id = id * 10 + digit;
    }
    for (const auto& component : snapshot.components) {
        if (component.name == selector
            || (numeric && component.id == id))
        {
            return component;
        }
    }
    return std::nullopt;
}

QueryValue to_query_value(const QueryRef& ref) {
    QueryValue::Object result;
    result.emplace("id", ref.id);
    result.emplace("name", ref.name);
    result.emplace("kind", ref.kind);
    return QueryValue{std::move(result)};
}

QueryValue to_query_value(const QueryRole& role) {
    QueryValue::Object result;
    result.emplace("name", role.name);
    result.emplace("component", to_query_value(role.component));
    return QueryValue{std::move(result)};
}

QueryValue to_query_value(const QueryComponent& component) {
    QueryValue::Object result;
    result.emplace("id", component.id);
    result.emplace("name", component.name);
    result.emplace("kind", component.kind);
    result.emplace("selected", component.selected);
    result.emplace("translation", vec3_value(component.translation));
    result.emplace("translation_available", component.translation_available);
    result.emplace("parent", optional_ref_value(component.parent));

    if (component.joint.has_value()) {
        const auto& value = *component.joint;
        QueryValue::Object joint;
        joint.emplace("local_translation",
            vec3_value(value.local_translation));
        joint.emplace("local_rotation",
            vec4_value(value.local_rotation));
        joint.emplace("local_scale", vec3_value(value.local_scale));
        joint.emplace("local_matrix", matrix_value(value.local_matrix));
        joint.emplace("world_matrix", matrix_value(value.world_matrix));
        joint.emplace("world_translation",
            vec3_value(value.world_translation));
        joint.emplace("packed_index", value.packed_index);
        joint.emplace("parent", optional_ref_value(value.parent));
        result.emplace("joint", QueryValue{std::move(joint)});
    }
    if (component.locator.has_value()) {
        const auto& value = *component.locator;
        QueryValue::Object locator;
        locator.emplace("world_matrix", matrix_value(value.world_matrix));
        locator.emplace("world_translation",
            vec3_value(value.world_translation));
        locator.emplace(
            "default_controller",
            optional_ref_value(value.default_controller));
        result.emplace("locator", QueryValue{std::move(locator)});
    }
    if (component.controller.has_value()) {
        const auto& value = *component.controller;
        QueryValue::Object controller;
        controller.emplace("setup_matrix", matrix_value(value.setup_matrix));
        controller.emplace("input_matrix", matrix_value(value.input_matrix));
        controller.emplace(
            "effective_world_matrix",
            matrix_value(value.effective_world_matrix));
        controller.emplace(
            "world_translation", vec3_value(value.world_translation));
        controller.emplace("shape", value.shape);
        if (value.attachment.has_value()) {
            QueryValue::Object attachment;
            attachment.emplace(
                "target", to_query_value(value.attachment->target));
            attachment.emplace(
                "offset", matrix_value(value.attachment->offset));
            attachment.emplace(
                "input_drives_target",
                value.attachment->input_drives_target);
            attachment.emplace(
                "is_default", value.attachment->is_default);
            controller.emplace(
                "attachment", QueryValue{std::move(attachment)});
        } else {
            controller.emplace("attachment", QueryValue{nullptr});
        }
        result.emplace("controller", QueryValue{std::move(controller)});
    }
    if (component.constraint.has_value()) {
        const auto& value = *component.constraint;
        QueryValue::Object constraint;
        constraint.emplace("type", value.type);
        constraint.emplace("root", optional_ref_value(value.root));
        constraint.emplace("mid", optional_ref_value(value.mid));
        constraint.emplace("end", optional_ref_value(value.end));
        constraint.emplace("target", optional_ref_value(value.target));
        constraint.emplace("pole", optional_ref_value(value.pole));
        constraint.emplace("bound", value.bound);
        result.emplace("constraint", QueryValue{std::move(constraint)});
    }
    if (component.curve_payload) {
        result.emplace("curve", QueryValue{QueryValue::Object{}});
    }
    if (component.weight.has_value()) {
        const auto& value = *component.weight;
        QueryValue::Object weight;
        weight.emplace("weight_count",
            static_cast<std::uint64_t>(value.weight_count));
        QueryValue::Object buffer;
        buffer.emplace("element_type", value.weights.element_type);
        buffer.emplace("count", static_cast<std::uint64_t>(
            value.weights.count));
        buffer.emplace("stride", static_cast<std::uint64_t>(
            value.weights.stride));
        buffer.emplace("data_included", value.weights.data_included);
        QueryValue::Array values;
        values.reserve(value.values.size());
        for (const auto& entry : value.values) {
            QueryValue::Object item;
            item.emplace("weight", entry.weight);
            item.emplace("joint", optional_ref_value(entry.joint));
            values.emplace_back(std::move(item));
        }
        buffer.emplace("values", std::move(values));
        weight.emplace("weights", QueryValue{std::move(buffer)});
        result.emplace("weight", QueryValue{std::move(weight)});
    }
    if (component.deformer.has_value()) {
        const auto& value = *component.deformer;
        QueryValue::Object deformer;
        deformer.emplace("type", value.type);
        deformer.emplace("mesh_name", value.mesh_name);
        deformer.emplace("bind_model", matrix_value(value.bind_model));
        deformer.emplace("bound", value.bound);
        const auto buffer_value = [](
            const QueryBufferInfo& info) {
            QueryValue::Object result;
            result.emplace("element_type", info.element_type);
            result.emplace("count",
                static_cast<std::uint64_t>(info.count));
            result.emplace("stride",
                static_cast<std::uint64_t>(info.stride));
            result.emplace("data_included", info.data_included);
            return result;
        };
        auto positions = buffer_value(value.bind_positions);
        QueryValue::Array position_values;
        for (const auto& position : value.bind_position_values) {
            position_values.emplace_back(vec3_value(position));
        }
        positions.emplace("values", std::move(position_values));
        deformer.emplace("bind_positions",
            QueryValue{std::move(positions)});
        auto matrices = buffer_value(value.inverse_binds);
        QueryValue::Array matrix_values;
        for (const auto& matrix : value.inverse_bind_values) {
            matrix_values.emplace_back(matrix_value(matrix));
        }
        matrices.emplace("values", std::move(matrix_values));
        deformer.emplace("inverse_binds",
            QueryValue{std::move(matrices)});
        result.emplace("deformer", QueryValue{std::move(deformer)});
    }
    if (component.transform_parent.has_value()) {
        result.emplace(
            "transform_parent",
            transform_parent_value(*component.transform_parent));
    }
    return QueryValue{std::move(result)};
}

QueryValue to_query_value(const QuerySceneMesh& mesh) {
    QueryValue::Object result;
    result.emplace("name", mesh.name);
    result.emplace("source_path", mesh.source_path);
    result.emplace("model", matrix_value(mesh.model));
    result.emplace("vertex_count",
        static_cast<std::uint64_t>(mesh.vertex_count));
    result.emplace("index_count",
        static_cast<std::uint64_t>(mesh.index_count));
    result.emplace("data_included", mesh.data_included);
    result.emplace("geometry_unavailable", mesh.geometry_unavailable);
    QueryValue::Array positions;
    for (const auto& position : mesh.positions) {
        positions.emplace_back(vec3_value(position));
    }
    result.emplace("positions", std::move(positions));
    QueryValue::Array indices;
    for (const auto index : mesh.indices) {
        indices.emplace_back(static_cast<std::uint64_t>(index));
    }
    result.emplace("indices", std::move(indices));
    return QueryValue{std::move(result)};
}

QueryValue to_query_value(const QuerySceneObject& object) {
    QueryValue::Object result;
    result.emplace("id", object.id);
    result.emplace("name", object.name);
    result.emplace("mesh_name", object.mesh_name);
    result.emplace("solver_participates", object.solver_participates);
    result.emplace("model", matrix_value(object.model));
    result.emplace("authored_model", matrix_value(object.authored_model));
    result.emplace(
        "evaluated_model", matrix_value(object.evaluated_model));
    if (object.parent.has_value()) {
        result.emplace(
            "parent", transform_parent_value(*object.parent));
    }
    return QueryValue{std::move(result)};
}

QueryValue to_query_value(const QueryGraph& graph) {
    QueryValue::Object result;
    result.emplace("stage", graph.stage);
    result.emplace("module_id", graph.module_id);
    QueryValue::Object version;
    version.emplace("major",
        static_cast<std::uint64_t>(graph.version_major));
    version.emplace("minor",
        static_cast<std::uint64_t>(graph.version_minor));
    version.emplace("patch",
        static_cast<std::uint64_t>(graph.version_patch));
    result.emplace("version", QueryValue{std::move(version)});
    result.emplace("language_version", graph.language_version);
    result.emplace("logical_abi_version", graph.logical_abi_version);

    QueryValue::Array nodes;
    for (const auto& node : graph.nodes) {
        QueryValue::Object value;
        value.emplace("id", node.id);
        value.emplace("definition", node.definition);
        value.emplace("name", node.name);
        value.emplace("parameter_values",
            constant_parameter_value(node.parameter_values));
        QueryValue::Array mappings;
        for (const auto& mapping : node.parameter_mappings) {
            QueryValue::Object item;
            item.emplace("parameter", mapping.parameter);
            item.emplace("source_kind", mapping.source_kind);
            item.emplace("source", endpoint_value(mapping.source));
            item.emplace(
                "constant",
                mapping.constant.has_value()
                    ? *mapping.constant : QueryValue{nullptr});
            item.emplace("resource_attribute", mapping.resource_attribute);
            item.emplace("conversion", mapping.conversion);
            item.emplace("compile_time", mapping.compile_time);
            mappings.emplace_back(std::move(item));
        }
        value.emplace("parameter_mappings", std::move(mappings));
        if (node.execution_order.has_value()) {
            value.emplace("execution_order", *node.execution_order);
        } else {
            value.emplace("execution_order", QueryValue{nullptr});
        }
        nodes.emplace_back(std::move(value));
    }
    result.emplace("nodes", std::move(nodes));

    const auto ports_value = [](const std::vector<QueryGraphPort>& ports) {
        QueryValue::Array values;
        for (const auto& port : ports) {
            values.emplace_back(graph_port_value(port));
        }
        return values;
    };
    result.emplace("inputs", ports_value(graph.inputs));
    result.emplace("outputs", ports_value(graph.outputs));

    QueryValue::Array resources;
    for (const auto& resource : graph.resources) {
        QueryValue::Object value;
        value.emplace("id", resource.id);
        value.emplace("name", resource.name);
        value.emplace("type", resource.type);
        value.emplace("domain", resource.domain);
        value.emplace("shape", resource.shape);
        value.emplace("access", resource.access);
        value.emplace("observable", resource.observable);
        value.emplace("binding", resource.binding);
        resources.emplace_back(std::move(value));
    }
    result.emplace("resources", std::move(resources));

    QueryValue::Array connections;
    for (const auto& connection : graph.connections) {
        QueryValue::Object value;
        value.emplace("source", endpoint_value(connection.source));
        value.emplace("destination",
            endpoint_value(connection.destination));
        value.emplace("conversion", connection.conversion);
        value.emplace("shape", connection.shape);
        value.emplace("feedback", connection.feedback);
        value.emplace("sequence", connection.sequence);
        connections.emplace_back(std::move(value));
    }
    result.emplace("connections", std::move(connections));
    return QueryValue{std::move(result)};
}

QueryValue to_query_value(const QueryGraphDefinition& definition) {
    QueryValue::Object result;
    result.emplace("id", definition.id);
    result.emplace("qualified_name", definition.qualified_name);
    result.emplace("hidden", definition.hidden);
    QueryValue::Array stages;
    for (const auto& stage : definition.stages) {
        stages.emplace_back(stage);
    }
    result.emplace("stages", std::move(stages));
    QueryValue::Object version;
    version.emplace(
        "major", static_cast<std::uint64_t>(definition.version_major));
    version.emplace(
        "minor", static_cast<std::uint64_t>(definition.version_minor));
    version.emplace(
        "patch", static_cast<std::uint64_t>(definition.version_patch));
    result.emplace("version", QueryValue{std::move(version)});

    const auto ports_value = [](const std::vector<QueryGraphPort>& ports) {
        QueryValue::Array values;
        for (const auto& port : ports) {
            values.emplace_back(graph_port_value(port));
        }
        return values;
    };
    result.emplace("inputs", ports_value(definition.inputs));
    result.emplace("outputs", ports_value(definition.outputs));

    QueryValue::Array parameters;
    for (const auto& parameter : definition.parameters) {
        QueryValue::Object value;
        value.emplace("id", parameter.id);
        value.emplace("name", parameter.name);
        value.emplace("type", parameter.type);
        value.emplace("compile_time", parameter.compile_time);
        value.emplace(
            "default_value",
            parameter.default_value.has_value()
                ? *parameter.default_value : QueryValue{nullptr});
        value.emplace("semantic", parameter.semantic);
        parameters.emplace_back(std::move(value));
    }
    result.emplace("parameters", std::move(parameters));

    QueryValue::Array capabilities;
    for (const auto& capability : definition.capabilities) {
        capabilities.emplace_back(capability);
    }
    result.emplace("capabilities", std::move(capabilities));
    result.emplace("operation", definition.operation);
    result.emplace("pure", definition.pure);
    result.emplace("stateful", definition.stateful);
    return QueryValue{std::move(result)};
}

QueryValue to_query_value(const QueryInputMapping& mapping) {
    QueryValue::Object result;
    result.emplace("graph_input_id", mapping.graph_input_id);
    result.emplace("graph_binding", mapping.graph_binding);
    result.emplace("scene_input_id", mapping.scene_input_id);
    return QueryValue{std::move(result)};
}

QueryValue to_query_value(const SceneQuerySnapshot& snapshot) {
    QueryValue::Object result;
    result.emplace("schema_version",
        static_cast<std::uint64_t>(snapshot.schema_version));
    result.emplace("backend", snapshot.backend);
    result.emplace("epoch", snapshot.epoch);
    result.emplace("revision", snapshot.revision);
    result.emplace("document_revision", snapshot.document_revision);
    result.emplace("topology_revision", snapshot.topology_revision);
    result.emplace("relation_revision", snapshot.relation_revision);
    result.emplace("selection_revision", snapshot.selection_revision);
    result.emplace("graph_revision", snapshot.graph_revision);
    result.emplace("scene_revision", snapshot.scene_revision);
    result.emplace(
        "scene_pose_revision", snapshot.scene_pose_revision);
    QueryValue::Object frame;
    frame.emplace("flag",
        static_cast<std::uint64_t>(snapshot.coordinate_frame.flag));
    frame.emplace("right_handed",
        snapshot.coordinate_frame.right_handed);
    result.emplace("coordinate_frame", QueryValue{std::move(frame)});

    QueryValue::Array components;
    for (const auto& component : snapshot.components) {
        components.emplace_back(to_query_value(component));
    }
    result.emplace("components", std::move(components));
    QueryValue::Array selection;
    for (const auto& ref : snapshot.selection) {
        selection.emplace_back(to_query_value(ref));
    }
    result.emplace("selection", std::move(selection));
    QueryValue::Array roles;
    for (const auto& role : snapshot.roles) {
        roles.emplace_back(to_query_value(role));
    }
    result.emplace("roles", std::move(roles));
    QueryValue::Array relations;
    for (const auto& relation : snapshot.transform_parents) {
        relations.emplace_back(transform_parent_value(relation));
    }
    result.emplace("transform_parents", std::move(relations));
    QueryValue::Array meshes;
    for (const auto& mesh : snapshot.scene_meshes) {
        meshes.emplace_back(to_query_value(mesh));
    }
    result.emplace("scene_meshes", std::move(meshes));
    QueryValue::Array objects;
    for (const auto& object : snapshot.scene_objects) {
        objects.emplace_back(to_query_value(object));
    }
    result.emplace("scene_objects", std::move(objects));
    QueryValue::Array attachments;
    for (const auto& attachment : snapshot.controller_attachments) {
        QueryValue::Object value;
        value.emplace(
            "controller", to_query_value(attachment.controller));
        value.emplace("target", to_query_value(attachment.target));
        value.emplace("offset", matrix_value(attachment.offset));
        value.emplace(
            "input_drives_target", attachment.input_drives_target);
        attachments.emplace_back(std::move(value));
    }
    result.emplace("controller_attachments", std::move(attachments));
    QueryValue::Array graphs;
    for (const auto& graph : snapshot.graphs) {
        graphs.emplace_back(to_query_value(graph));
    }
    result.emplace("graphs", std::move(graphs));
    QueryValue::Array mappings;
    for (const auto& mapping : snapshot.input_mappings) {
        mappings.emplace_back(to_query_value(mapping));
    }
    result.emplace("input_mappings", std::move(mappings));
    return QueryValue{std::move(result)};
}

QueryValue to_session_info_value(const SceneQuerySnapshot& snapshot) {
    QueryValue::Object result;
    result.emplace("schema_version",
        static_cast<std::uint64_t>(snapshot.schema_version));
    result.emplace("backend", snapshot.backend);
    result.emplace("epoch", snapshot.epoch);
    result.emplace("revision", snapshot.revision);
    result.emplace("document_revision", snapshot.document_revision);
    result.emplace("topology_revision", snapshot.topology_revision);
    result.emplace("relation_revision", snapshot.relation_revision);
    result.emplace("selection_revision", snapshot.selection_revision);
    result.emplace("graph_revision", snapshot.graph_revision);
    result.emplace("scene_revision", snapshot.scene_revision);
    result.emplace(
        "scene_pose_revision", snapshot.scene_pose_revision);
    result.emplace("component_count",
        static_cast<std::uint64_t>(snapshot.components.size()));
    QueryValue::Array selection_names;
    QueryValue::Array selection_components;
    for (const auto& selection : snapshot.selection) {
        selection_names.emplace_back(selection.name);
        selection_components.emplace_back(to_query_value(selection));
    }
    // Keep the old live-control `selection` name list and add the canonical
    // resolved references under `selection_components`.
    result.emplace("selection", std::move(selection_names));
    result.emplace("selection_components", std::move(selection_components));
    QueryValue::Object frame;
    frame.emplace("flag",
        static_cast<std::uint64_t>(snapshot.coordinate_frame.flag));
    frame.emplace("right_handed",
        snapshot.coordinate_frame.right_handed);
    result.emplace("coordinate_frame", QueryValue{std::move(frame)});
    return QueryValue{std::move(result)};
}

} // namespace ORL::viewer_core
