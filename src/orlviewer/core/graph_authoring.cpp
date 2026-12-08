#include "graph_authoring.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <limits>
#include <type_traits>
#include <utility>
#include <vector>

namespace ORL::viewer_core
{
namespace
{

bool set_error(std::string* error, std::string message) {
    if (error != nullptr) {
        *error = std::move(message);
    }
    return false;
}

const QueryValue::Object* object_value(const QueryValue& value) {
    return std::get_if<QueryValue::Object>(&value.value);
}

bool as_string(const QueryValue& value, std::string& result) {
    const auto* current = std::get_if<std::string>(&value.value);
    if (current == nullptr) {
        return false;
    }
    result = *current;
    return true;
}

bool as_bool(const QueryValue& value, bool& result) {
    const auto* current = std::get_if<bool>(&value.value);
    if (current == nullptr) {
        return false;
    }
    result = *current;
    return true;
}

bool as_int64(const QueryValue& value, std::int64_t& result) {
    if (const auto* current = std::get_if<std::int64_t>(&value.value)) {
        result = *current;
        return true;
    }
    if (const auto* current = std::get_if<std::uint64_t>(&value.value)) {
        if (*current > static_cast<std::uint64_t>(
                std::numeric_limits<std::int64_t>::max()))
        {
            return false;
        }
        result = static_cast<std::int64_t>(*current);
        return true;
    }
    return false;
}

bool as_double(const QueryValue& value, double& result) {
    if (const auto* current = std::get_if<double>(&value.value)) {
        result = *current;
        return true;
    }
    std::int64_t integer = 0;
    if (as_int64(value, integer)) {
        result = static_cast<double>(integer);
        return true;
    }
    return false;
}

std::optional<orlgraph::LogicalType> logical_type(
    std::string_view value)
{
    if (auto parsed = orlgraph::LogicalType::from_canonical_name(value);
        parsed.has_value())
    {
        return parsed;
    }
    if (value == "int" || value == "float" || value == "double"
        || value == "vec3" || value == "dvec3"
        || value == "dvec4" || value == "mat4" || value == "dmat4")
    {
        return orlgraph::LogicalType::from_orl_name(value);
    }
    return std::nullopt;
}

std::optional<orlgraph::PortDirection> port_direction(
    std::string_view value)
{
    if (value == "input") {
        return orlgraph::PortDirection::Input;
    }
    if (value == "output") {
        return orlgraph::PortDirection::Output;
    }
    if (value == "inout") {
        return orlgraph::PortDirection::InOut;
    }
    return std::nullopt;
}

std::optional<orlgraph::PortCardinality> port_cardinality(
    std::string_view value)
{
    if (value == "scalar") {
        return orlgraph::PortCardinality::Scalar;
    }
    if (value == "array") {
        return orlgraph::PortCardinality::Array;
    }
    if (value == "buffer") {
        return orlgraph::PortCardinality::Buffer;
    }
    return std::nullopt;
}

std::optional<orlgraph::AccessMode> access_mode(std::string_view value) {
    if (value == "read") {
        return orlgraph::AccessMode::Read;
    }
    if (value == "write") {
        return orlgraph::AccessMode::Write;
    }
    if (value == "read_write" || value == "readwrite") {
        return orlgraph::AccessMode::ReadWrite;
    }
    return std::nullopt;
}

std::optional<orlgraph::EndpointKind> endpoint_kind(
    std::string_view value)
{
    if (value == "node_port") {
        return orlgraph::EndpointKind::NodePort;
    }
    if (value == "graph_input") {
        return orlgraph::EndpointKind::GraphInput;
    }
    if (value == "graph_output") {
        return orlgraph::EndpointKind::GraphOutput;
    }
    return std::nullopt;
}

std::optional<orlgraph::ParameterSourceKind> parameter_source_kind(
    std::string_view value)
{
    if (value == "constant") {
        return orlgraph::ParameterSourceKind::Constant;
    }
    if (value == "graph_input") {
        return orlgraph::ParameterSourceKind::GraphInput;
    }
    if (value == "node_output") {
        return orlgraph::ParameterSourceKind::NodeOutput;
    }
    if (value == "resource_attribute") {
        return orlgraph::ParameterSourceKind::ResourceAttribute;
    }
    if (value == "derived") {
        return orlgraph::ParameterSourceKind::Derived;
    }
    if (value == "state") {
        return orlgraph::ParameterSourceKind::State;
    }
    return std::nullopt;
}

bool type_and_value(
    const QueryValue& value,
    std::optional<std::string_view> type_hint,
    orlgraph::LogicalType& type,
    const QueryValue*& raw_value,
    std::string* error)
{
    raw_value = &value;
    if (const auto* object = object_value(value)) {
        const auto type_it = object->find("type");
        const auto value_it = object->find("value");
        if (type_it != object->end() && value_it != object->end()) {
            std::string type_name;
            if (!as_string(type_it->second, type_name)) {
                return set_error(error, "Constant type must be a string");
            }
            const auto parsed = logical_type(type_name);
            if (!parsed.has_value()) {
                return set_error(
                    error, "Unknown constant type '" + type_name + "'");
            }
            type = *parsed;
            raw_value = &value_it->second;
            return true;
        }
    }

    if (type_hint.has_value()) {
        const auto parsed = logical_type(*type_hint);
        if (!parsed.has_value()) {
            return set_error(
                error, "Unknown constant type '" + std::string{*type_hint}
                    + "'");
        }
        type = *parsed;
        return true;
    }

    if (std::holds_alternative<bool>(value.value)) {
        type = orlgraph::LogicalType::boolean();
    } else if (std::holds_alternative<std::int64_t>(value.value)
        || std::holds_alternative<std::uint64_t>(value.value))
    {
        type = orlgraph::LogicalType::int64();
    } else if (std::holds_alternative<double>(value.value)) {
        type = orlgraph::LogicalType::float64();
    } else if (std::holds_alternative<std::string>(value.value)) {
        type = orlgraph::LogicalType::string();
    } else if (const auto* array = std::get_if<QueryValue::Array>(
                   &value.value))
    {
        if (array->size() == 3) {
            type = orlgraph::LogicalType::vector();
        } else if (array->size() == 4) {
            type = orlgraph::LogicalType::vec4();
        } else if (array->size() == 16) {
            type = orlgraph::LogicalType::matrix();
        } else {
            type = orlgraph::LogicalType::array(
                orlgraph::LogicalType::float64(), array->size());
        }
    } else {
        return set_error(error, "Constant value has no supported type");
    }
    return true;
}

bool numeric_array(
    const QueryValue& value,
    std::vector<std::int64_t>& integers,
    std::vector<double>& doubles,
    bool& all_integers)
{
    const auto* array = std::get_if<QueryValue::Array>(&value.value);
    if (array == nullptr) {
        return false;
    }
    all_integers = true;
    integers.reserve(array->size());
    doubles.reserve(array->size());
    for (const auto& item : *array) {
        std::int64_t integer = 0;
        double number = 0.0;
        if (as_int64(item, integer)) {
            integers.push_back(integer);
            doubles.push_back(static_cast<double>(integer));
            continue;
        }
        if (!as_double(item, number)) {
            return false;
        }
        all_integers = false;
        doubles.push_back(number);
    }
    return true;
}

bool optional_string(
    const QueryValue& object,
    std::string_view key,
    std::string& result,
    std::string* error)
{
    const auto* value = query_member(object, key);
    if (value == nullptr) {
        return true;
    }
    if (!as_string(*value, result)) {
        return set_error(
            error, std::string{key} + " must be a string");
    }
    return true;
}

} // namespace

std::string graph_stage_name(orlgraph::GraphStage stage) {
    return stage == orlgraph::GraphStage::Solver
        ? "solver" : "deformer";
}

bool parse_graph_stage(
    std::string_view value,
    orlgraph::GraphStage& stage,
    std::string* error)
{
    std::string normalized{value};
    std::transform(
        normalized.begin(), normalized.end(), normalized.begin(),
        [](unsigned char character) {
            return static_cast<char>(std::tolower(character));
        });
    if (normalized == "solver") {
        stage = orlgraph::GraphStage::Solver;
        return true;
    }
    if (normalized == "deformer") {
        stage = orlgraph::GraphStage::Deformer;
        return true;
    }
    return set_error(
        error, "Graph stage must be 'solver' or 'deformer'");
}

const QueryValue* query_member(
    const QueryValue& value, std::string_view key)
{
    const auto* object = object_value(value);
    if (object == nullptr) {
        return nullptr;
    }
    const auto found = object->find(std::string{key});
    return found == object->end() ? nullptr : &found->second;
}

bool query_string(
    const QueryValue& value,
    std::string_view key,
    std::string& result)
{
    const auto* member = query_member(value, key);
    return member != nullptr && as_string(*member, result);
}

bool query_bool(
    const QueryValue& value,
    std::string_view key,
    bool& result)
{
    const auto* member = query_member(value, key);
    return member != nullptr && as_bool(*member, result);
}

bool query_uint64(
    const QueryValue& value,
    std::string_view key,
    std::uint64_t& result)
{
    const auto* member = query_member(value, key);
    if (member == nullptr) {
        return false;
    }
    if (const auto* current = std::get_if<std::uint64_t>(&member->value)) {
        result = *current;
        return true;
    }
    std::int64_t signed_value = 0;
    if (as_int64(*member, signed_value) && signed_value >= 0) {
        result = static_cast<std::uint64_t>(signed_value);
        return true;
    }
    return false;
}

bool query_value_to_constant(
    const QueryValue& value,
    std::optional<std::string_view> type_hint,
    orlgraph::ConstantValue& result,
    std::string* error)
{
    orlgraph::LogicalType type;
    const QueryValue* raw_value = nullptr;
    if (!type_and_value(value, type_hint, type, raw_value, error)) {
        return false;
    }

    switch (type.kind) {
    case orlgraph::LogicalTypeKind::Void:
        result = {type, std::monostate{}};
        return true;
    case orlgraph::LogicalTypeKind::Bool: {
        bool current = false;
        if (as_bool(*raw_value, current)) {
            result = {type, current};
            return true;
        }
        break;
    }
    case orlgraph::LogicalTypeKind::Int64: {
        std::int64_t current = 0;
        if (as_int64(*raw_value, current)) {
            result = {type, current};
            return true;
        }
        break;
    }
    case orlgraph::LogicalTypeKind::Float64: {
        double current = 0.0;
        if (as_double(*raw_value, current)) {
            result = {type, current};
            return true;
        }
        break;
    }
    case orlgraph::LogicalTypeKind::String: {
        std::string current;
        if (as_string(*raw_value, current)) {
            result = {type, std::move(current)};
            return true;
        }
        break;
    }
    case orlgraph::LogicalTypeKind::Vector:
    case orlgraph::LogicalTypeKind::Point:
    case orlgraph::LogicalTypeKind::Normal:
    case orlgraph::LogicalTypeKind::Vec4:
    case orlgraph::LogicalTypeKind::Quaternion:
    case orlgraph::LogicalTypeKind::Matrix: {
        std::vector<std::int64_t> integers;
        std::vector<double> doubles;
        bool all_integers = false;
        if (numeric_array(
                *raw_value, integers, doubles, all_integers))
        {
            const std::size_t expected = type.kind
                    == orlgraph::LogicalTypeKind::Matrix
                ? 16
                : type.lanes;
            if (doubles.size() == expected) {
                result = {type, std::move(doubles)};
                return true;
            }
        }
        break;
    }
    case orlgraph::LogicalTypeKind::Array:
    case orlgraph::LogicalTypeKind::Buffer: {
        if (type.element == nullptr) {
            break;
        }
        std::vector<std::int64_t> integers;
        std::vector<double> doubles;
        bool all_integers = false;
        if (!numeric_array(
                *raw_value, integers, doubles, all_integers))
        {
            break;
        }
        if (type.kind == orlgraph::LogicalTypeKind::Array
            && doubles.size() != type.extent)
        {
            break;
        }
        if (type.element->kind == orlgraph::LogicalTypeKind::Int64
            && all_integers)
        {
            result = {type, std::move(integers)};
        } else {
            result = {type, std::move(doubles)};
        }
        return true;
    }
    case orlgraph::LogicalTypeKind::Struct:
    case orlgraph::LogicalTypeKind::Handle:
    case orlgraph::LogicalTypeKind::Unknown:
        break;
    }
    return set_error(
        error, "Constant value does not match type "
            + type.canonical_name());
}

bool query_value_to_endpoint(
    const QueryValue& value,
    orlgraph::Endpoint& result,
    std::string* error)
{
    std::string kind;
    std::string owner;
    if (!query_string(value, "kind", kind)
        || !query_string(value, "owner", owner)
        || owner.empty())
    {
        return set_error(
            error, "Graph endpoint needs kind and owner strings");
    }
    const auto parsed_kind = endpoint_kind(kind);
    if (!parsed_kind.has_value()) {
        return set_error(error, "Unknown graph endpoint kind: " + kind);
    }
    std::string port;
    if (!optional_string(value, "port", port, error)) {
        return false;
    }
    result.kind = *parsed_kind;
    result.owner = orlgraph::StableId{std::move(owner)};
    result.port = orlgraph::StableId{std::move(port)};
    return true;
}

bool query_value_to_interface_port(
    const QueryValue& value,
    orlgraph::PortDirection direction,
    orlgraph::InterfacePort& result,
    std::string* error)
{
    std::string id;
    if (!query_string(value, "id", id) || id.empty()) {
        return set_error(error, "Graph interface needs a non-empty id");
    }
    result = {};
    result.id = orlgraph::StableId{std::move(id)};
    result.name = result.id.value;
    if (!optional_string(value, "name", result.name, error)) {
        return false;
    }
    if (!query_string(value, "type", id)) {
        return set_error(error, "Graph interface needs a type");
    }
    const auto parsed_type = logical_type(id);
    if (!parsed_type.has_value()) {
        return set_error(error, "Unknown graph interface type: " + id);
    }
    result.direction = direction;
    result.type = *parsed_type;

    std::string domain = "constant";
    if (!optional_string(value, "domain", domain, error)) {
        return false;
    }
    const auto parsed_domain = orlgraph::Domain::from_canonical_name(domain);
    if (!parsed_domain.has_value()) {
        return set_error(error, "Unknown graph domain: " + domain);
    }
    result.domain = *parsed_domain;

    std::string shape = "scalar";
    if (!optional_string(value, "shape", shape, error)) {
        return false;
    }
    const auto parsed_shape = orlgraph::Shape::from_canonical_name(shape);
    if (!parsed_shape.has_value()) {
        return set_error(error, "Invalid graph shape: " + shape);
    }
    result.shape = *parsed_shape;

    result.required = true;
    (void)query_bool(value, "required", result.required);
    (void)query_bool(value, "compile_time", result.compile_time);
    if (!optional_string(value, "binding", result.binding, error)
        || !optional_string(value, "semantic", result.semantic, error)
        || !optional_string(
            value, "coordinate_space", result.coordinate_space, error))
    {
        return false;
    }
    const auto* default_value = query_member(value, "default");
    if (default_value == nullptr) {
        default_value = query_member(value, "default_value");
    }
    if (default_value != nullptr) {
        orlgraph::ConstantValue constant;
        if (!query_value_to_constant(
                *default_value, result.type.canonical_name(),
                constant, error))
        {
            return false;
        }
        result.default_value = std::move(constant);
    }
    return true;
}

bool query_value_to_resource(
    const QueryValue& value,
    orlgraph::Resource& result,
    std::string* error)
{
    std::string id;
    if (!query_string(value, "id", id) || id.empty()) {
        return set_error(error, "Graph resource needs a non-empty id");
    }
    result = {};
    result.id = orlgraph::StableId{std::move(id)};
    result.name = result.id.value;
    if (!optional_string(value, "name", result.name, error)) {
        return false;
    }
    if (!query_string(value, "type", id)) {
        return set_error(error, "Graph resource needs a type");
    }
    const auto parsed_type = logical_type(id);
    if (!parsed_type.has_value()) {
        return set_error(error, "Unknown graph resource type: " + id);
    }
    result.type = *parsed_type;

    std::string domain = "buffer";
    if (!optional_string(value, "domain", domain, error)) {
        return false;
    }
    const auto parsed_domain = orlgraph::Domain::from_canonical_name(domain);
    if (!parsed_domain.has_value()) {
        return set_error(error, "Unknown graph resource domain: " + domain);
    }
    result.domain = *parsed_domain;

    std::string shape = "scalar";
    if (!optional_string(value, "shape", shape, error)) {
        return false;
    }
    const auto parsed_shape = orlgraph::Shape::from_canonical_name(shape);
    if (!parsed_shape.has_value()) {
        return set_error(error, "Invalid graph resource shape: " + shape);
    }
    result.shape = *parsed_shape;

    std::string access = "read";
    if (!optional_string(value, "access", access, error)) {
        return false;
    }
    const auto parsed_access = access_mode(access);
    if (!parsed_access.has_value()) {
        return set_error(error, "Unknown graph resource access: " + access);
    }
    result.access = *parsed_access;
    (void)query_bool(value, "observable", result.observable);
    if (!optional_string(value, "binding", result.binding, error)) {
        return false;
    }
    return true;
}

bool query_value_to_connection(
    const QueryValue& value,
    orlgraph::Connection& result,
    std::string* error)
{
    const auto* source = query_member(value, "source");
    const auto* destination = query_member(value, "destination");
    if (source == nullptr || destination == nullptr
        || !query_value_to_endpoint(*source, result.source, error)
        || !query_value_to_endpoint(
            *destination, result.destination, error))
    {
        return source == nullptr || destination == nullptr
            ? set_error(error, "Graph connection needs source and destination")
            : false;
    }
    result.conversion.clear();
    if (!optional_string(value, "conversion", result.conversion, error)) {
        return false;
    }
    std::string shape = "scalar";
    if (!optional_string(value, "shape", shape, error)) {
        return false;
    }
    const auto parsed_shape = orlgraph::Shape::from_canonical_name(shape);
    if (!parsed_shape.has_value()) {
        return set_error(error, "Invalid graph connection shape: " + shape);
    }
    result.shape = *parsed_shape;
    result.feedback = false;
    result.sequence = false;
    (void)query_bool(value, "feedback", result.feedback);
    (void)query_bool(value, "sequence", result.sequence);
    return true;
}

bool query_value_to_parameter_mapping(
    const QueryValue& value,
    orlgraph::ParameterMapping& result,
    std::string* error)
{
    std::string parameter;
    std::string source_kind;
    if (!query_string(value, "parameter", parameter)
        || parameter.empty()
        || !query_string(value, "source_kind", source_kind))
    {
        return set_error(
            error, "Parameter mapping needs parameter and source_kind");
    }
    const auto parsed_kind = parameter_source_kind(source_kind);
    if (!parsed_kind.has_value()) {
        return set_error(
            error, "Unknown parameter source kind: " + source_kind);
    }
    result = {};
    result.parameter = std::move(parameter);
    result.source_kind = *parsed_kind;
    if (const auto* source = query_member(value, "source");
        source != nullptr
        && !query_value_to_endpoint(*source, result.source, error))
    {
        return false;
    }
    if (const auto* constant = query_member(value, "constant");
        constant != nullptr)
    {
        orlgraph::ConstantValue parsed_constant;
        if (!query_value_to_constant(
                *constant, std::nullopt, parsed_constant, error))
        {
            return false;
        }
        result.constant = std::move(parsed_constant);
    }
    if (!optional_string(
            value, "resource_attribute", result.resource_attribute, error)
        || !optional_string(
            value, "conversion", result.conversion, error))
    {
        return false;
    }
    (void)query_bool(value, "compile_time", result.compile_time);
    return true;
}

} // namespace ORL::viewer_core
