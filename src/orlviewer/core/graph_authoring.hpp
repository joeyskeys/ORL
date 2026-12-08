#pragma once

#include <optional>
#include <string>
#include <string_view>

#include "scene_query.hpp"

namespace ORL::viewer_core
{

std::string graph_stage_name(orlgraph::GraphStage stage);
bool parse_graph_stage(
    std::string_view value,
    orlgraph::GraphStage& stage,
    std::string* error = nullptr);

const QueryValue* query_member(
    const QueryValue& value, std::string_view key);
bool query_string(
    const QueryValue& value,
    std::string_view key,
    std::string& result);
bool query_bool(
    const QueryValue& value,
    std::string_view key,
    bool& result);
bool query_uint64(
    const QueryValue& value,
    std::string_view key,
    std::uint64_t& result);

bool query_value_to_constant(
    const QueryValue& value,
    std::optional<std::string_view> type_hint,
    orlgraph::ConstantValue& result,
    std::string* error = nullptr);
bool query_value_to_endpoint(
    const QueryValue& value,
    orlgraph::Endpoint& result,
    std::string* error = nullptr);
bool query_value_to_interface_port(
    const QueryValue& value,
    orlgraph::PortDirection direction,
    orlgraph::InterfacePort& result,
    std::string* error = nullptr);
bool query_value_to_resource(
    const QueryValue& value,
    orlgraph::Resource& result,
    std::string* error = nullptr);
bool query_value_to_connection(
    const QueryValue& value,
    orlgraph::Connection& result,
    std::string* error = nullptr);
bool query_value_to_parameter_mapping(
    const QueryValue& value,
    orlgraph::ParameterMapping& result,
    std::string* error = nullptr);

} // namespace ORL::viewer_core
