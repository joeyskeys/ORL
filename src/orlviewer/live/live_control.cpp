#include "live_control.hpp"

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <fstream>
#include <future>
#include <iomanip>
#include <limits>
#include <map>
#include <mutex>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <type_traits>
#include <variant>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include <glm/gtc/matrix_transform.hpp>
#include <rapidjson/document.h>
#include <rapidjson/stringbuffer.h>
#include <rapidjson/writer.h>

#include "orlrig/joint.hpp"
#include "orlrig/locator.hpp"
#include "../core/graph_authoring.hpp"
#include "live_protocol.hpp"

namespace ORL::viewer_live
{
namespace
{

#ifdef _WIN32
using Socket = SOCKET;
constexpr Socket invalid_socket = INVALID_SOCKET;
#else
using Socket = int;
constexpr Socket invalid_socket = -1;
#endif

constexpr std::size_t max_message_size = kLiveMaxMessageSize;

void close_socket(Socket socket) {
    if (socket == invalid_socket) {
        return;
    }
#ifdef _WIN32
    closesocket(socket);
#else
    ::close(socket);
#endif
}

void shutdown_socket(Socket socket) {
    if (socket == invalid_socket) {
        return;
    }
#ifdef _WIN32
    ::shutdown(socket, SD_BOTH);
#else
    ::shutdown(socket, SHUT_RDWR);
#endif
}

bool send_all(Socket socket, const void* data, std::size_t size) {
    const auto* bytes = static_cast<const char*>(data);
    while (size != 0) {
#ifdef _WIN32
        const int written = ::send(
            socket, bytes, static_cast<int>(
                std::min<std::size_t>(size, std::numeric_limits<int>::max())),
            0);
#else
        const auto written = ::send(socket, bytes, size, MSG_NOSIGNAL);
#endif
        if (written <= 0) {
            return false;
        }
        bytes += written;
        size -= static_cast<std::size_t>(written);
    }
    return true;
}

bool receive_exact(Socket socket, void* data, std::size_t size) {
    auto* bytes = static_cast<char*>(data);
    while (size != 0) {
#ifdef _WIN32
        const int received = ::recv(
            socket, bytes, static_cast<int>(
                std::min<std::size_t>(size, std::numeric_limits<int>::max())),
            0);
#else
        const auto received = ::recv(socket, bytes, size, 0);
#endif
        if (received <= 0) {
            return false;
        }
        bytes += received;
        size -= static_cast<std::size_t>(received);
    }
    return true;
}

bool receive_message(Socket socket, std::string& message) {
    std::uint32_t network_size = 0;
    if (!receive_exact(socket, &network_size, sizeof(network_size))) {
        return false;
    }
    const auto size = static_cast<std::size_t>(ntohl(network_size));
    if (size == 0 || size > max_message_size) {
        return false;
    }
    message.resize(size);
    return receive_exact(socket, message.data(), size);
}

bool send_message(Socket socket, std::string_view message) {
    if (message.empty() || message.size() > max_message_size
        || message.size() > std::numeric_limits<std::uint32_t>::max())
    {
        return false;
    }
    const auto network_size = htonl(
        static_cast<std::uint32_t>(message.size()));
    return send_all(socket, &network_size, sizeof(network_size))
        && send_all(socket, message.data(), message.size());
}

std::string random_token() {
    std::random_device device;
    std::mt19937_64 generator(device());
    std::ostringstream result;
    result << std::hex << std::setfill('0');
    for (int index = 0; index < 4; ++index) {
        result << std::setw(16) << generator();
    }
    return result.str();
}

using Json = rapidjson::Value;
using JsonDocument = rapidjson::Document;
using Allocator = JsonDocument::AllocatorType;

Json json_string(std::string_view value, Allocator& allocator) {
    return Json(
        value.data(), static_cast<rapidjson::SizeType>(value.size()),
        allocator);
}

std::string serialize(JsonDocument& document) {
    rapidjson::StringBuffer buffer;
    rapidjson::Writer<rapidjson::StringBuffer> writer(buffer);
    document.Accept(writer);
    return buffer.GetString();
}

void refresh_response_state(
    std::string& text,
    std::uint64_t epoch,
    std::uint64_t revision)
{
    JsonDocument document;
    document.Parse(text.data(), text.size());
    if (document.HasParseError() || !document.IsObject()) {
        return;
    }
    document["epoch"].SetUint64(epoch);
    document["revision"].SetUint64(revision);
    text = serialize(document);
}

std::string response(
    std::uint64_t id,
    std::uint64_t epoch,
    std::uint64_t revision,
    bool ok,
    const Json& result,
    std::string_view error_code = {},
    std::string_view error_message = {})
{
    JsonDocument document;
    document.SetObject();
    auto& allocator = document.GetAllocator();
    document.AddMember("id", id, allocator);
    document.AddMember("ok", ok, allocator);
    document.AddMember(
        "schema_version",
        static_cast<std::uint64_t>(
            viewer_core::kSceneQuerySchemaVersion),
        allocator);
    document.AddMember("epoch", epoch, allocator);
    document.AddMember("revision", revision, allocator);
    if (ok) {
        // The command result is built with the request document's allocator.
        // Copy it into the response document before the request is destroyed.
        Json result_copy(result, allocator);
        document.AddMember("result", std::move(result_copy), allocator);
    } else {
        Json error(rapidjson::kObjectType);
        error.AddMember(
            "code", json_string(error_code, allocator), allocator);
        error.AddMember(
            "message", json_string(error_message, allocator), allocator);
        document.AddMember("error", std::move(error), allocator);
    }
    return serialize(document);
}

std::string error_response(
    std::uint64_t id,
    std::uint64_t epoch,
    std::uint64_t revision,
    std::string_view code,
    std::string_view message)
{
    return response(
        id, epoch, revision, false, Json{},
        code, message);
}

std::uint64_t request_id(const JsonDocument& request) {
    return request.IsObject()
        && request.HasMember("id") && request["id"].IsUint64()
        ? request["id"].GetUint64() : 0;
}

const Json* params(const JsonDocument& request) {
    if (!request.HasMember("params") || !request["params"].IsObject()) {
        return nullptr;
    }
    return &request["params"];
}

const Json* member(const Json* object, const char* name) {
    if (object == nullptr || !object->IsObject()
        || !object->HasMember(name))
    {
        return nullptr;
    }
    return &(*object)[name];
}

bool string_member(
    const Json* object, const char* name, std::string& value)
{
    const auto* entry = member(object, name);
    if (entry == nullptr || !entry->IsString()) {
        return false;
    }
    value = entry->GetString();
    return true;
}

bool vector_member(
    const Json* object, const char* name, glm::vec3& value)
{
    const auto* entry = member(object, name);
    if (entry == nullptr || !entry->IsArray() || entry->Size() != 3) {
        return false;
    }
    for (rapidjson::SizeType index = 0; index < 3; ++index) {
        if (!(*entry)[index].IsNumber()) {
            return false;
        }
    }
    value = {
        static_cast<float>((*entry)[0].GetDouble()),
        static_cast<float>((*entry)[1].GetDouble()),
        static_cast<float>((*entry)[2].GetDouble()),
    };
    return true;
}

bool matrix_member(
    const Json* object, const char* name, glm::mat4& value)
{
    const auto* entry = member(object, name);
    if (entry == nullptr || !entry->IsArray()) {
        return false;
    }

    if (entry->Size() == 16) {
        for (rapidjson::SizeType index = 0; index < 16; ++index) {
            if (!(*entry)[index].IsNumber()) {
                return false;
            }
            const auto row = index / 4;
            const auto column = index % 4;
            value[column][row] = static_cast<float>(
                (*entry)[index].GetDouble());
        }
        return true;
    }

    if (entry->Size() != 4) {
        return false;
    }
    for (rapidjson::SizeType row = 0; row < 4; ++row) {
        const auto& values = (*entry)[row];
        if (!values.IsArray() || values.Size() != 4) {
            return false;
        }
        for (rapidjson::SizeType column = 0; column < 4; ++column) {
            if (!values[column].IsNumber()) {
                return false;
            }
            value[column][row] = static_cast<float>(
                values[column].GetDouble());
        }
    }
    return true;
}

bool translation_member(
    const Json* object, glm::vec3& value)
{
    if (vector_member(object, "translation", value)) {
        return true;
    }
    const auto* x = member(object, "x");
    const auto* y = member(object, "y");
    const auto* z = member(object, "z");
    if (x == nullptr || y == nullptr || z == nullptr
        || !x->IsNumber() || !y->IsNumber() || !z->IsNumber())
    {
        return false;
    }
    value = {
        static_cast<float>(x->GetDouble()),
        static_cast<float>(y->GetDouble()),
        static_cast<float>(z->GetDouble()),
    };
    return true;
}

std::string kind_name(orlrig::ComponentKind kind) {
    switch (kind) {
    case orlrig::ComponentKind::Joint:
        return "joint";
    case orlrig::ComponentKind::Locator:
        return "locator";
    case orlrig::ComponentKind::Controller:
        return "controller";
    case orlrig::ComponentKind::Constraint:
        return "constraint";
    case orlrig::ComponentKind::Curve:
        return "curve";
    case orlrig::ComponentKind::Weight:
        return "weight";
    case orlrig::ComponentKind::Deformer:
        return "deformer";
    }
    return "unknown";
}

Json query_value_json(
    const viewer_core::QueryValue& value,
    Allocator& allocator)
{
    return std::visit(
        [&allocator](const auto& current) -> Json {
            using ValueType = std::decay_t<decltype(current)>;
            if constexpr (std::is_same_v<ValueType, std::monostate>) {
                return Json{};
            } else if constexpr (std::is_same_v<ValueType, bool>) {
                return Json{current};
            } else if constexpr (std::is_same_v<ValueType, std::int64_t>) {
                return Json{current};
            } else if constexpr (std::is_same_v<ValueType, std::uint64_t>) {
                return Json{current};
            } else if constexpr (std::is_same_v<ValueType, double>) {
                return Json{current};
            } else if constexpr (std::is_same_v<ValueType, std::string>) {
                return json_string(current, allocator);
            } else if constexpr (
                std::is_same_v<ValueType, viewer_core::QueryValue::Array>)
            {
                Json result(rapidjson::kArrayType);
                for (const auto& item : current) {
                    result.PushBack(
                        query_value_json(item, allocator), allocator);
                }
                return result;
            } else if constexpr (
                std::is_same_v<ValueType, viewer_core::QueryValue::Object>)
            {
                Json result(rapidjson::kObjectType);
                for (const auto& [key, item] : current) {
                    result.AddMember(
                        json_string(key, allocator),
                        query_value_json(item, allocator),
                        allocator);
                }
                return result;
            } else {
                return Json{};
            }
        },
        value.value);
}

bool query_value_from_json(
    const Json& value,
    viewer_core::QueryValue& result,
    std::string* error)
{
    if (value.IsNull()) {
        result = viewer_core::QueryValue{nullptr};
        return true;
    }
    if (value.IsBool()) {
        result = viewer_core::QueryValue{value.GetBool()};
        return true;
    }
    if (value.IsInt64()) {
        result = viewer_core::QueryValue{value.GetInt64()};
        return true;
    }
    if (value.IsUint64()) {
        result = viewer_core::QueryValue{value.GetUint64()};
        return true;
    }
    if (value.IsDouble() || value.IsFloat()) {
        result = viewer_core::QueryValue{value.GetDouble()};
        return true;
    }
    if (value.IsString()) {
        result = viewer_core::QueryValue{
            std::string{value.GetString(), value.GetStringLength()}};
        return true;
    }
    if (value.IsArray()) {
        viewer_core::QueryValue::Array values;
        values.reserve(value.Size());
        for (const auto& item : value.GetArray()) {
            viewer_core::QueryValue converted;
            if (!query_value_from_json(item, converted, error)) {
                return false;
            }
            values.push_back(std::move(converted));
        }
        result = viewer_core::QueryValue{std::move(values)};
        return true;
    }
    if (value.IsObject()) {
        viewer_core::QueryValue::Object values;
        // ``GetObject`` is a Windows API macro (GetObjectA/GetObjectW).
        // ``GetObj`` is RapidJSON's equivalent and avoids that collision.
        for (const auto& item : value.GetObj()) {
            viewer_core::QueryValue converted;
            if (!query_value_from_json(item.value, converted, error)) {
                return false;
            }
            values.emplace(
                std::string{item.name.GetString(), item.name.GetStringLength()},
                std::move(converted));
        }
        result = viewer_core::QueryValue{std::move(values)};
        return true;
    }
    if (error != nullptr) {
        *error = "Unsupported JSON value in graph authoring request";
    }
    return false;
}

const orlrig::Component* find_component(
    const viewer_headless::Session& session,
    const Json* object,
    const char* name_key = "name")
{
    if (const auto* name = member(object, name_key);
        name != nullptr && name->IsString())
    {
        return session.document().components().find(name->GetString());
    }
    if (const auto* id = member(object, "id");
        id != nullptr && id->IsUint64())
    {
        return session.document().components().find(
            viewer_core::AuthoringDocument::ComponentId{id->GetUint64()});
    }
    return nullptr;
}

viewer_core::AuthoringDocument::ComponentId resolve_id(
    const viewer_headless::Session& session,
    const Json* object,
    const char* name_key = "name")
{
    const auto* component = find_component(session, object, name_key);
    return component == nullptr
        ? viewer_core::AuthoringDocument::ComponentId{}
        : component->id;
}

const viewer_core::SceneObject* find_scene_object(
    const viewer_headless::Session& session,
    const Json* object,
    const char* selector_key = "object")
{
    if (const auto* selector = member(object, selector_key);
        selector != nullptr)
    {
        if (selector->IsString()) {
            return session.document().scene().find_object(
                selector->GetString());
        }
        if (selector->IsUint64()) {
            return session.document().scene().find_object(
                selector->GetUint64());
        }
    }
    if (const auto* id = member(object, "id");
        id != nullptr && id->IsUint64())
    {
        return session.document().scene().find_object(id->GetUint64());
    }
    if (const auto* name = member(object, "name");
        name != nullptr && name->IsString())
    {
        return session.document().scene().find_object(name->GetString());
    }
    return nullptr;
}

viewer_core::SceneObjectId resolve_scene_object_id(
    const viewer_headless::Session& session,
    const Json* object,
    const char* selector_key = "object")
{
    const auto* value = find_scene_object(session, object, selector_key);
    return value == nullptr ? 0 : value->id;
}

std::string unique_name(
    const viewer_headless::Session& session,
    std::string_view prefix)
{
    for (std::size_t index = 1;; ++index) {
        const auto name = std::string{prefix} + std::to_string(index);
        if (!session.document().components().contains(name)) {
            return name;
        }
    }
}

Json component_value(
    viewer_headless::Session& session,
    const orlrig::Component& component,
    Allocator& allocator,
    viewer_core::SceneQueryOptions options = {})
{
    const auto snapshot = session.scene_snapshot(options);
    for (const auto& value : snapshot.components) {
        if (value.id == component.id.value) {
            return query_value_json(
                viewer_core::to_query_value(value), allocator);
        }
    }
    return Json{rapidjson::kObjectType};
}

struct CommandResult {
    std::string text;
    bool changed = false;
};

bool graph_stage_from_params(
    const Json* arguments,
    orlgraph::GraphStage& stage,
    std::string* error)
{
    std::string value;
    if (!string_member(arguments, "stage", value)) {
        if (error != nullptr) {
            *error = "Graph stage is required";
        }
        return false;
    }
    return viewer_core::parse_graph_stage(value, stage, error);
}

bool graph_query_value_param(
    const Json* arguments,
    const char* name,
    viewer_core::QueryValue& result,
    std::string* error,
    bool required = true)
{
    const auto* value = member(arguments, name);
    if (value == nullptr) {
        if (required && error != nullptr) {
            *error = std::string{"Graph parameter is required: "} + name;
        }
        return !required;
    }
    return query_value_from_json(*value, result, error);
}

bool graph_parameter_values(
    const Json* arguments,
    std::map<std::string, orlgraph::ConstantValue>& result,
    std::string* error)
{
    viewer_core::QueryValue values;
    if (!graph_query_value_param(
            arguments, "parameters", values, error, false))
    {
        return false;
    }
    if (std::holds_alternative<std::monostate>(values.value)) {
        return true;
    }
    const auto* object = std::get_if<viewer_core::QueryValue::Object>(
        &values.value);
    if (object == nullptr) {
        if (error != nullptr) {
            *error = "Graph node parameters must be an object";
        }
        return false;
    }
    for (const auto& [name, value] : *object) {
        orlgraph::ConstantValue constant;
        if (!viewer_core::query_value_to_constant(
                value, std::nullopt, constant, error))
        {
            return false;
        }
        result.emplace(name, std::move(constant));
    }
    return true;
}

Json graph_node_value(
    const orlgraph::GraphStage stage,
    const orlgraph::StableId& id,
    const orlgraph::NodeInstance& node,
    Allocator& allocator)
{
    Json result(rapidjson::kObjectType);
    result.AddMember(
        "stage", json_string(
            viewer_core::graph_stage_name(stage), allocator), allocator);
    result.AddMember("id", json_string(id.value, allocator), allocator);
    result.AddMember(
        "definition", json_string(node.definition.value, allocator),
        allocator);
    result.AddMember(
        "name", json_string(node.name, allocator), allocator);
    if (node.execution_order.has_value()) {
        result.AddMember(
            "execution_order",
            static_cast<std::int64_t>(*node.execution_order), allocator);
    } else {
        result.AddMember("execution_order", Json{}, allocator);
    }
    return result;
}

CommandResult execute_command(
    viewer_headless::Session& session,
    std::string_view expected_token,
    std::string_view payload,
    const LiveControlBridge::MeshBatchCallbacks* mesh_batches)
{
    JsonDocument request;
    request.Parse(payload.data(), payload.size());
    const auto id = request_id(request);
    if (request.HasParseError() || !request.IsObject()) {
        return {
            error_response(
                id, session.epoch(), session.revision(),
                "invalid_request", "Request must be a JSON object"),
            false};
    }
    if (!request.HasMember("token") || !request["token"].IsString()
        || std::string_view{request["token"].GetString()}
            != expected_token)
    {
        return {
            error_response(
                id, session.epoch(), session.revision(),
                "unauthorized", "Invalid live-control token"),
            false};
    }
    if (!request.HasMember("method") || !request["method"].IsString()) {
        return {
            error_response(
                id, session.epoch(), session.revision(),
                "invalid_request", "Request method is required"),
            false};
    }

    const auto expected_epoch = request.HasMember("expected_epoch")
        && request["expected_epoch"].IsUint64()
        ? request["expected_epoch"].GetUint64() : 0;
    const auto expected_revision = request.HasMember("expected_revision")
        && request["expected_revision"].IsUint64()
        ? request["expected_revision"].GetUint64() : 0;
    if (expected_epoch != 0 && expected_epoch != session.epoch()) {
        return {
            error_response(
                id, session.epoch(), session.revision(),
                "conflict", "Session epoch no longer matches"),
            false};
    }
    if (expected_revision != 0
        && expected_revision != session.revision())
    {
        return {
            error_response(
                id, session.epoch(), session.revision(),
                "conflict", "Session revision no longer matches"),
            false};
    }

    const std::string method = request["method"].GetString();
    const auto* arguments = params(request);
    auto& allocator = request.GetAllocator();
    auto& commands = session.commands();
    Json result(rapidjson::kObjectType);
    bool changed = false;
    const auto success = [&]() {
        return CommandResult{
            response(
                id, session.epoch(), session.revision(), true,
                result),
            changed};
    };
    const auto failure = [&](std::string_view code,
                             std::string_view message) {
        return CommandResult{
            error_response(
                id, session.epoch(), session.revision(), code, message),
            false};
    };
    const auto require_component = [&](const char* key) {
        return resolve_id(session, arguments, key);
    };
    const auto include_data = [&]() {
        const auto* value = member(arguments, "include_data");
        return value != nullptr && value->IsBool() && value->GetBool();
    };

    if (method == "get_session_info") {
        result = query_value_json(
            viewer_core::to_session_info_value(
                session.scene_snapshot()),
            allocator);
        return success();
    }

    if (method == "list_components") {
        std::string filter;
        if (const auto* value = member(arguments, "kind");
            value != nullptr && value->IsString())
        {
            filter = value->GetString();
        }
        std::transform(filter.begin(), filter.end(), filter.begin(),
            [](unsigned char character) {
                return static_cast<char>(std::tolower(character));
            });
        const auto snapshot = session.scene_snapshot(
            viewer_core::SceneQueryOptions{include_data()});
        Json components(rapidjson::kArrayType);
        for (const auto& component : snapshot.components) {
            if (!filter.empty() && component.kind != filter) {
                continue;
            }
            components.PushBack(
                query_value_json(
                    viewer_core::to_query_value(component), allocator),
                allocator);
        }
        result.AddMember("components", std::move(components), allocator);
        return success();
    }

    if (method == "get_component") {
        const auto* component = find_component(session, arguments);
        if (component == nullptr) {
            if (const auto* selector = member(arguments, "selector");
                selector != nullptr && selector->IsString())
            {
                component = session.document().components().find(
                    selector->GetString());
            }
        }
        if (component == nullptr) {
            return failure("not_found", "Component was not found");
        }
        result = component_value(session, *component,
                                 allocator,
                                 viewer_core::SceneQueryOptions{
                                     include_data()});
        return success();
    }

    if (method == "get_scene_snapshot") {
        result = query_value_json(
            viewer_core::to_query_value(
                session.scene_snapshot(
                    viewer_core::SceneQueryOptions{include_data()})),
            allocator);
        return success();
    }

    if (method == "get_selection") {
        const auto snapshot = session.scene_snapshot();
        Json values(rapidjson::kArrayType);
        for (const auto& value : snapshot.selection) {
            values.PushBack(
                query_value_json(
                    viewer_core::to_query_value(value), allocator),
                allocator);
        }
        result.AddMember("selection", std::move(values), allocator);
        return success();
    }

    if (method == "get_roles") {
        const auto snapshot = session.scene_snapshot();
        Json values(rapidjson::kArrayType);
        for (const auto& value : snapshot.roles) {
            values.PushBack(
                query_value_json(
                    viewer_core::to_query_value(value), allocator),
                allocator);
        }
        result.AddMember("roles", std::move(values), allocator);
        return success();
    }

    if (method == "get_scene_meshes") {
        const auto snapshot = session.scene_snapshot(
            viewer_core::SceneQueryOptions{include_data()});
        Json values(rapidjson::kArrayType);
        for (const auto& value : snapshot.scene_meshes) {
            values.PushBack(
                query_value_json(
                    viewer_core::to_query_value(value), allocator),
                allocator);
        }
        result.AddMember("meshes", std::move(values), allocator);
        return success();
    }

    if (method == "get_scene_objects") {
        const auto snapshot = session.scene_snapshot();
        Json values(rapidjson::kArrayType);
        for (const auto& value : snapshot.scene_objects) {
            values.PushBack(
                query_value_json(
                    viewer_core::to_query_value(value), allocator),
                allocator);
        }
        result.AddMember("objects", std::move(values), allocator);
        return success();
    }

    if (method == "get_scene_object") {
        const auto id = resolve_scene_object_id(session, arguments);
        if (id == 0) {
            return failure("not_found", "Scene object was not found");
        }
        const auto snapshot = session.scene_snapshot();
        const auto found = std::find_if(
            snapshot.scene_objects.begin(), snapshot.scene_objects.end(),
            [id](const viewer_core::QuerySceneObject& object) {
                return object.id == id;
            });
        if (found == snapshot.scene_objects.end()) {
            return failure("not_found", "Scene object was not found");
        }
        result = query_value_json(
            viewer_core::to_query_value(*found), allocator);
        return success();
    }

    if (method == "get_graph") {
        std::string filter;
        if (const auto* value = member(arguments, "stage");
            value != nullptr && value->IsString())
        {
            filter = value->GetString();
            std::transform(filter.begin(), filter.end(), filter.begin(),
                [](unsigned char character) {
                    return static_cast<char>(
                        std::tolower(character));
                });
        }
        const auto snapshot = session.scene_snapshot();
        Json values(rapidjson::kArrayType);
        for (const auto& value : snapshot.graphs) {
            if (!filter.empty() && value.stage != filter) {
                continue;
            }
            values.PushBack(
                query_value_json(
                    viewer_core::to_query_value(value), allocator),
                allocator);
        }
        result.AddMember("graphs", std::move(values), allocator);
        return success();
    }

    if (method == "get_graph_definitions") {
        std::string filter;
        if (const auto* value = member(arguments, "stage");
            value != nullptr && value->IsString())
        {
            filter = value->GetString();
        }
        bool include_hidden = false;
        if (const auto* value = member(arguments, "include_hidden");
            value != nullptr && value->IsBool())
        {
            include_hidden = value->GetBool();
        }
        Json values(rapidjson::kArrayType);
        for (const auto& definition :
            session.get_graph_definitions(filter, include_hidden))
        {
            values.PushBack(
                query_value_json(
                    viewer_core::to_query_value(definition), allocator),
                allocator);
        }
        result.AddMember("definitions", std::move(values), allocator);
        return success();
    }

    if (method == "get_input_mappings") {
        const auto snapshot = session.scene_snapshot();
        Json values(rapidjson::kArrayType);
        for (const auto& value : snapshot.input_mappings) {
            values.PushBack(
                query_value_json(
                    viewer_core::to_query_value(value), allocator),
                allocator);
        }
        result.AddMember("mappings", std::move(values), allocator);
        return success();
    }

    if (method == "new_project") {
        session.new_project();
        changed = true;
        return success();
    }

    if (method == "reset_graph") {
        orlgraph::GraphStage stage;
        std::string error;
        if (!graph_stage_from_params(arguments, stage, &error)) {
            return failure("invalid_argument", error);
        }
        std::string module_id;
        if (const auto* value = member(arguments, "module_id");
            value != nullptr)
        {
            if (!value->IsString()) {
                return failure(
                    "invalid_argument", "module_id must be a string");
            }
            module_id = value->GetString();
        }
        commands.reset_graph(stage, std::move(module_id));
        changed = true;
        return success();
    }

    if (method == "set_graph_metadata") {
        orlgraph::GraphStage stage;
        std::string error;
        if (!graph_stage_from_params(arguments, stage, &error)) {
            return failure("invalid_argument", error);
        }
        std::string module_id;
        std::string language_version;
        std::string logical_abi_version;
        if (const auto* value = member(arguments, "module_id");
            value != nullptr && !value->IsNull()
            && !string_member(arguments, "module_id", module_id))
        {
            return failure(
                "invalid_argument", "module_id must be a string");
        }
        if (const auto* value = member(arguments, "language_version");
            value != nullptr && !value->IsNull()
            && !string_member(
                arguments, "language_version", language_version))
        {
            return failure(
                "invalid_argument",
                "language_version must be a string");
        }
        if (const auto* value = member(arguments, "logical_abi_version");
            value != nullptr && !value->IsNull()
            && !string_member(
                arguments, "logical_abi_version", logical_abi_version))
        {
            return failure(
                "invalid_argument",
                "logical_abi_version must be a string");
        }
        if (!commands.set_graph_metadata(
                stage, std::move(module_id),
                std::move(language_version),
                std::move(logical_abi_version), &error))
        {
            return failure("operation_failed", error);
        }
        changed = true;
        return success();
    }

    if (method == "create_graph_node") {
        orlgraph::GraphStage stage;
        std::string error;
        if (!graph_stage_from_params(arguments, stage, &error)) {
            return failure("invalid_argument", error);
        }
        std::string definition;
        if (!string_member(arguments, "definition", definition)
            || definition.empty())
        {
            return failure(
                "invalid_argument",
                "Graph node definition is required");
        }
        std::string name;
        if (const auto* value = member(arguments, "name");
            value != nullptr && !value->IsNull()
            && !string_member(arguments, "name", name))
        {
            return failure("invalid_argument", "name must be a string");
        }
        std::map<std::string, orlgraph::ConstantValue> parameters;
        if (!graph_parameter_values(arguments, parameters, &error)) {
            return failure("invalid_argument", error);
        }
        std::optional<std::int64_t> execution_order;
        if (const auto* value = member(arguments, "execution_order");
            value != nullptr && !value->IsNull())
        {
            if (value->IsInt64()) {
                execution_order = value->GetInt64();
            } else if (value->IsUint64()
                && value->GetUint64()
                    <= static_cast<std::uint64_t>(
                        std::numeric_limits<std::int64_t>::max()))
            {
                execution_order = static_cast<std::int64_t>(
                    value->GetUint64());
            } else {
                return failure(
                    "invalid_argument",
                    "execution_order must be an integer");
            }
        }
        const auto id = commands.create_graph_node(
            stage, std::move(definition), std::move(name),
            std::move(parameters), execution_order, &error);
        if (id.empty()) {
            return failure("operation_failed", error);
        }
        const auto* node =
            session.document().stage_graph(stage).node(id);
        if (node == nullptr) {
            return failure(
                "operation_failed",
                "Created graph node disappeared");
        }
        result = graph_node_value(stage, id, *node, allocator);
        changed = true;
        return success();
    }

    if (method == "delete_graph_node") {
        orlgraph::GraphStage stage;
        std::string node;
        std::string error;
        if (!graph_stage_from_params(arguments, stage, &error)
            || !string_member(arguments, "node", node)
            || node.empty())
        {
            return failure(
                "invalid_argument",
                error.empty() ? "Graph node is required" : error);
        }
        if (!commands.delete_graph_node(
                stage, orlgraph::StableId{node}, &error))
        {
            return failure("operation_failed", error);
        }
        changed = true;
        return success();
    }

    if (method == "create_graph_input"
        || method == "create_graph_output"
        || method == "create_graph_resource")
    {
        orlgraph::GraphStage stage;
        std::string error;
        const auto* spec = member(arguments, "spec");
        viewer_core::QueryValue value;
        if (!graph_stage_from_params(arguments, stage, &error)
            || spec == nullptr
            || !query_value_from_json(*spec, value, &error))
        {
            return failure(
                "invalid_argument",
                error.empty() ? "Graph spec is required" : error);
        }
        bool ok = false;
        if (method == "create_graph_input") {
            orlgraph::InterfacePort input;
            ok = viewer_core::query_value_to_interface_port(
                value, orlgraph::PortDirection::Input, input, &error)
                && commands.create_graph_input(
                    stage, std::move(input), &error);
        } else if (method == "create_graph_output") {
            orlgraph::InterfacePort output;
            ok = viewer_core::query_value_to_interface_port(
                value, orlgraph::PortDirection::Output, output, &error)
                && commands.create_graph_output(
                    stage, std::move(output), &error);
        } else {
            orlgraph::Resource resource;
            ok = viewer_core::query_value_to_resource(
                value, resource, &error)
                && commands.create_graph_resource(
                    stage, std::move(resource), &error);
        }
        if (!ok) {
            return failure("operation_failed", error);
        }
        changed = true;
        return success();
    }

    if (method == "delete_graph_input"
        || method == "delete_graph_output"
        || method == "delete_graph_resource")
    {
        orlgraph::GraphStage stage;
        std::string id;
        std::string error;
        const char* key = method == "delete_graph_input"
            ? "input"
            : method == "delete_graph_output" ? "output" : "resource";
        if (!graph_stage_from_params(arguments, stage, &error)
            || !string_member(arguments, key, id)
            || id.empty())
        {
            return failure(
                "invalid_argument",
                error.empty()
                    ? std::string{"Graph "} + key + " is required"
                    : error);
        }
        bool ok = false;
        if (method == "delete_graph_input") {
            ok = commands.delete_graph_input(
                stage, orlgraph::StableId{id}, &error);
        } else if (method == "delete_graph_output") {
            ok = commands.delete_graph_output(
                stage, orlgraph::StableId{id}, &error);
        } else {
            ok = commands.delete_graph_resource(
                stage, orlgraph::StableId{id}, &error);
        }
        if (!ok) {
            return failure("operation_failed", error);
        }
        changed = true;
        return success();
    }

    if (method == "connect_graph") {
        orlgraph::GraphStage stage;
        std::string error;
        const auto* spec = member(arguments, "spec");
        viewer_core::QueryValue value;
        orlgraph::Connection connection;
        if (!graph_stage_from_params(arguments, stage, &error)
            || spec == nullptr
            || !query_value_from_json(*spec, value, &error)
            || !viewer_core::query_value_to_connection(
                value, connection, &error)
            || !commands.connect_graph(
                stage, std::move(connection), &error))
        {
            return failure("operation_failed", error);
        }
        changed = true;
        return success();
    }

    if (method == "disconnect_graph") {
        orlgraph::GraphStage stage;
        std::uint64_t index = 0;
        std::string error;
        const auto* value = member(arguments, "connection_index");
        if (!graph_stage_from_params(arguments, stage, &error)
            || value == nullptr
            || (!value->IsUint64()
                && !(value->IsInt64() && value->GetInt64() >= 0)))
        {
            return failure(
                "invalid_argument",
                error.empty()
                    ? "connection_index must be a non-negative integer"
                    : error);
        }
        index = value->IsUint64()
            ? value->GetUint64()
            : static_cast<std::uint64_t>(value->GetInt64());
        if (index > std::numeric_limits<std::size_t>::max()) {
            return failure(
                "invalid_argument", "connection_index is too large");
        }
        if (!commands.disconnect_graph(
                stage, static_cast<std::size_t>(index), &error))
        {
            return failure("operation_failed", error);
        }
        changed = true;
        return success();
    }

    if (method == "set_graph_node_parameter") {
        orlgraph::GraphStage stage;
        std::string node;
        std::string parameter;
        std::string error;
        viewer_core::QueryValue value;
        const auto* raw_value = member(arguments, "value");
        if (!graph_stage_from_params(arguments, stage, &error)
            || !string_member(arguments, "node", node)
            || !string_member(arguments, "parameter", parameter)
            || raw_value == nullptr
            || !query_value_from_json(*raw_value, value, &error))
        {
            return failure(
                "invalid_argument",
                error.empty()
                    ? "node, parameter, and value are required"
                    : error);
        }
        orlgraph::ConstantValue constant;
        if (!viewer_core::query_value_to_constant(
                value, std::nullopt, constant, &error)
            || !commands.set_graph_node_parameter(
                stage, orlgraph::StableId{node},
                std::move(parameter), std::move(constant), &error))
        {
            return failure("operation_failed", error);
        }
        changed = true;
        return success();
    }

    if (method == "delete_graph_node_parameter"
        || method == "delete_graph_parameter_mapping")
    {
        orlgraph::GraphStage stage;
        std::string node;
        std::string parameter;
        std::string error;
        if (!graph_stage_from_params(arguments, stage, &error)
            || !string_member(arguments, "node", node)
            || !string_member(arguments, "parameter", parameter))
        {
            return failure(
                "invalid_argument",
                error.empty()
                    ? "node and parameter are required" : error);
        }
        const bool ok =
            method == "delete_graph_node_parameter"
            ? commands.delete_graph_node_parameter(
                stage, orlgraph::StableId{node}, parameter, &error)
            : commands.delete_graph_parameter_mapping(
                stage, orlgraph::StableId{node}, parameter, &error);
        if (!ok) {
            return failure("operation_failed", error);
        }
        changed = true;
        return success();
    }

    if (method == "set_graph_parameter_mapping") {
        orlgraph::GraphStage stage;
        std::string node;
        std::string error;
        const auto* spec = member(arguments, "spec");
        viewer_core::QueryValue value;
        orlgraph::ParameterMapping mapping;
        if (!graph_stage_from_params(arguments, stage, &error)
            || !string_member(arguments, "node", node)
            || spec == nullptr
            || !query_value_from_json(*spec, value, &error)
            || !viewer_core::query_value_to_parameter_mapping(
                value, mapping, &error)
            || !commands.set_graph_parameter_mapping(
                stage, orlgraph::StableId{node},
                std::move(mapping), &error))
        {
            return failure(
                "operation_failed", error.empty()
                    ? "Invalid graph parameter mapping" : error);
        }
        changed = true;
        return success();
    }

    if (method == "clear_graph_parameter_mappings") {
        orlgraph::GraphStage stage;
        std::string node;
        std::string error;
        if (!graph_stage_from_params(arguments, stage, &error)
            || !string_member(arguments, "node", node)
            || !commands.clear_graph_parameter_mappings(
                stage, orlgraph::StableId{node}, &error))
        {
            return failure(
                "operation_failed",
                error.empty() ? "Invalid graph node" : error);
        }
        changed = true;
        return success();
    }

    if (method == "map_graph_input"
        || method == "map_graph_input_by_binding")
    {
        std::string first;
        std::string second;
        std::string error;
        const char* first_key = method == "map_graph_input"
            ? "graph_input" : "graph_binding";
        const char* second_key = method == "map_graph_input"
            ? "scene_input" : "scene_binding";
        if (!string_member(arguments, first_key, first)
            || !string_member(arguments, second_key, second))
        {
            return failure(
                "invalid_argument",
                std::string{first_key} + " and " + second_key
                    + " are required");
        }
        const bool ok = method == "map_graph_input"
            ? commands.map_graph_input(
                orlgraph::StableId{first},
                orlgraph::StableId{second}, &error)
            : commands.map_graph_input_by_binding(
                first, second, &error);
        if (!ok) {
            return failure("operation_failed", error);
        }
        changed = true;
        return success();
    }

    if (method == "unmap_graph_input") {
        std::string graph_input;
        std::string error;
        if (!string_member(arguments, "graph_input", graph_input)
            || !commands.unmap_graph_input(
                orlgraph::StableId{graph_input}, &error))
        {
            return failure(
                "operation_failed",
                error.empty() ? "Graph input is required" : error);
        }
        changed = true;
        return success();
    }

    if (method == "clear_graph_input_mappings") {
        commands.clear_graph_input_mappings();
        changed = true;
        return success();
    }

    if (method == "save" || method == "load") {
        std::string path;
        if (!string_member(arguments, "path", path) || path.empty()) {
            return failure("invalid_argument", "A project path is required");
        }
        std::string error;
        const bool ok = method == "save"
            ? session.save(path, &error)
            : session.load(path, &error);
        if (!ok) {
            return failure("project_io", error);
        }
        changed = method == "load";
        return success();
    }

    if (method == "create_joint"
        || method == "create_locator"
        || method == "create_controller")
    {
        glm::vec3 translation{0.0f};
        if (!translation_member(arguments, translation)) {
            return failure(
                "invalid_argument",
                "Translation must be an array or x/y/z numbers");
        }
        std::string name;
        if (const auto* value = member(arguments, "name");
            value != nullptr && value->IsString())
        {
            name = value->GetString();
        }
        if (name.empty()) {
            name = unique_name(
                session,
                method == "create_joint"
                    ? "joint"
                    : method == "create_locator" ? "loc" : "ctrl");
        }
        std::string error;
        viewer_core::AuthoringDocument::ComponentId created;
        if (method == "create_joint") {
            const auto parent = require_component("parent");
            if (member(arguments, "parent") != nullptr && !parent) {
                return failure("not_found", "Joint parent was not found");
            }
            created = commands.create_joint(
                name, translation,
                parent ? std::optional{parent} : std::nullopt, &error);
        } else if (method == "create_locator") {
            created = commands.create_locator(name, translation, &error);
        } else {
            std::string shape = "circle";
            if (const auto* value = member(arguments, "shape");
                value != nullptr && value->IsString())
            {
                shape = value->GetString();
            }
            created = commands.create_controller(
                name, translation, shape, &error);
        }
        if (!created) {
            return failure("operation_failed", error);
        }
        commands.select({created});
        const auto* component = session.document().components().find(created);
        if (component == nullptr) {
            return failure("operation_failed", "Created component disappeared");
        }
        result = component_value(
            session, *component, allocator);
        changed = true;
        return success();
    }

    if (method == "attach_controller") {
        const auto controller = require_component("controller");
        const auto target = require_component("target");
        if (!controller || !target) {
            return failure(
                "not_found",
                "Controller and attachment target are required");
        }
        std::string error;
        if (!commands.attach_controller(controller, target, &error)) {
            return failure(
                "operation_failed",
                error.empty()
                    ? "Failed to attach controller" : error);
        }
        const auto* component =
            session.document().components().find(controller);
        if (component == nullptr) {
            return failure(
                "operation_failed",
                "Attached controller disappeared");
        }
        result = component_value(
            session, *component, allocator);
        changed = true;
        return success();
    }

    if (method == "detach_controller") {
        const auto controller = require_component("controller");
        if (!controller) {
            return failure("not_found", "Controller is required");
        }
        if (!commands.detach_controller(controller)) {
            return failure(
                "operation_failed",
                "Controller has no attachment");
        }
        const auto* component =
            session.document().components().find(controller);
        if (component != nullptr) {
            result = component_value(
                session, *component, allocator);
        }
        changed = true;
        return success();
    }

    if (method == "rename") {
        const auto component = require_component("name");
        std::string new_name;
        if (!component) {
            return failure("not_found", "Component was not found");
        }
        if (!string_member(arguments, "new_name", new_name)
            || new_name.empty())
        {
            return failure(
                "invalid_argument",
                "A non-empty new_name is required");
        }
        std::string error;
        if (!commands.rename(component, std::move(new_name), &error)) {
            return failure(
                "operation_failed",
                error.empty() ? "Failed to rename component" : error);
        }
        const auto* renamed =
            session.document().components().find(component);
        if (renamed == nullptr) {
            return failure(
                "operation_failed", "Renamed component disappeared");
        }
        result = component_value(session, *renamed, allocator);
        changed = true;
        return success();
    }

    if (method == "select") {
        const auto* values = member(arguments, "names");
        if (values == nullptr) {
            values = member(arguments, "name");
        }
        std::vector<viewer_core::AuthoringDocument::ComponentId> ids;
        if (values != nullptr && values->IsString()) {
            const auto id = resolve_id(
                session, arguments, values == member(arguments, "name")
                    ? "name" : "names");
            if (!id) {
                return failure("not_found", "Component was not found");
            }
            ids.push_back(id);
        } else if (values != nullptr && values->IsArray()) {
            for (const auto& value : values->GetArray()) {
                if (!value.IsString()) {
                    return failure(
                        "invalid_argument",
                        "Selection names must be strings");
                }
                const auto* component =
                    session.document().components().find(value.GetString());
                if (component == nullptr) {
                    return failure("not_found", "Component was not found");
                }
                ids.push_back(component->id);
            }
        } else {
            return failure("invalid_argument", "Selection names are required");
        }
        bool add = false;
        if (const auto* value = member(arguments, "add");
            value != nullptr && value->IsBool())
        {
            add = value->GetBool();
        }
        std::string error;
        if (!commands.select(ids, add, &error)) {
            return failure("operation_failed", error);
        }
        changed = true;
        return success();
    }

    if (method == "set_parent") {
        const auto child = require_component("child");
        if (!child) {
            return failure("not_found", "Child joint was not found");
        }
        std::optional<viewer_core::AuthoringDocument::ComponentId> parent;
        if (const auto* value = member(arguments, "parent");
            value != nullptr && !value->IsNull())
        {
            const auto parent_id = require_component("parent");
            if (!parent_id) {
                return failure("not_found", "Parent joint was not found");
            }
            parent = parent_id;
        }
        bool maintain_world = true;
        if (const auto* value = member(arguments, "maintain_world");
            value != nullptr && value->IsBool())
        {
            maintain_world = value->GetBool();
        }
        std::string error;
        if (!commands.set_joint_parent(
                child, parent, maintain_world, &error))
        {
            return failure("operation_failed", error);
        }
        changed = true;
        return success();
    }

    if (method == "set_transform") {
        const auto target = require_component("name");
        if (!target) {
            return failure("not_found", "Transform target was not found");
        }
        glm::mat4 world{1.0f};
        if (matrix_member(arguments, "matrix", world)
            || matrix_member(arguments, "world_matrix", world))
        {
            std::string error;
            if (!commands.set_world_xform(target, world, &error)) {
                return failure("operation_failed", error);
            }
            changed = true;
            return success();
        }
        glm::vec3 translation{0.0f};
        if (!translation_member(arguments, translation)) {
            return failure(
                "invalid_argument",
                "Transform must provide a 4x4 matrix or a translation "
                "array/x/y/z numbers");
        }
        std::string error;
        const bool ok = commands.set_world_translation(
            target, translation, &error);
        if (!ok) {
            return failure("operation_failed", error);
        }
        changed = true;
        return success();
    }

    if (method == "set_scene_object_transform") {
        const auto id = resolve_scene_object_id(session, arguments);
        if (id == 0) {
            return failure("not_found", "Scene object was not found");
        }
        const auto* matrix_value = member(arguments, "matrix");
        const auto* world_value = member(arguments, "world_matrix");
        const auto* local_value = member(arguments, "local_matrix");
        const int supplied = (matrix_value != nullptr ? 1 : 0)
            + (world_value != nullptr ? 1 : 0)
            + (local_value != nullptr ? 1 : 0);
        if (supplied != 1) {
            return failure(
                "invalid_argument",
                "Provide exactly one of matrix, world_matrix, or "
                "local_matrix");
        }
        glm::mat4 matrix{1.0f};
        const char* matrix_key = local_value != nullptr
            ? "local_matrix"
            : world_value != nullptr ? "world_matrix" : "matrix";
        if (!matrix_member(arguments, matrix_key, matrix)) {
            return failure(
                "invalid_argument",
                "Scene object transform requires matrix, world_matrix, "
                "or local_matrix");
        }
        const bool local_space = local_value != nullptr;
        std::string error;
        const bool ok = local_space
            ? session.set_scene_object_local_transform(id, matrix, &error)
            : session.set_scene_object_world_transform(id, matrix, &error);
        if (!ok) {
            return failure("operation_failed", error);
        }
        changed = true;
        const auto value = session.get_scene_object(id);
        if (value.has_value()) {
            result = query_value_json(
                viewer_core::to_query_value(*value), allocator);
        }
        return success();
    }

    if (method == "set_scene_object_solver_participates") {
        const auto id = resolve_scene_object_id(session, arguments);
        if (id == 0) {
            return failure("not_found", "Scene object was not found");
        }
        const auto* value = member(arguments, "participates");
        if (value == nullptr || !value->IsBool()) {
            return failure(
                "invalid_argument",
                "participates must be a boolean");
        }
        std::string error;
        if (!session.set_scene_object_solver_participates(
                id, value->GetBool(), &error))
        {
            return failure("operation_failed", error);
        }
        changed = true;
        const auto object = session.get_scene_object(id);
        if (object.has_value()) {
            result = query_value_json(
                viewer_core::to_query_value(*object), allocator);
        }
        return success();
    }

    if (method == "set_scene_object_parent") {
        const auto child = resolve_scene_object_id(
            session, arguments, "child");
        if (child == 0) {
            return failure("not_found", "Scene object child was not found");
        }
        std::string parent_kind{"world"};
        if (const auto* value = member(arguments, "parent_kind");
            value != nullptr && value->IsString())
        {
            parent_kind = value->GetString();
            std::transform(parent_kind.begin(), parent_kind.end(),
                parent_kind.begin(), [](unsigned char character) {
                    return static_cast<char>(std::tolower(character));
                });
        }
        viewer_core::SceneObjectParentRelation relation;
        relation.child = child;
        if (parent_kind == "world" || parent_kind.empty()) {
            relation.parent_kind =
                viewer_core::SceneObjectParentKind::World;
        } else if (parent_kind == "joint"
            || parent_kind == "locator")
        {
            relation.parent_kind = parent_kind == "joint"
                ? viewer_core::SceneObjectParentKind::Joint
                : viewer_core::SceneObjectParentKind::Locator;
            const auto parent = resolve_id(session, arguments, "parent");
            if (!parent) {
                return failure(
                    "not_found",
                    "Scene object parent component was not found");
            }
            const auto* component =
                session.document().components().find(parent);
            if (component == nullptr
                || (relation.parent_kind
                        == viewer_core::SceneObjectParentKind::Joint
                    && component->kind != orlrig::ComponentKind::Joint)
                || (relation.parent_kind
                        == viewer_core::SceneObjectParentKind::Locator
                    && component->kind != orlrig::ComponentKind::Locator))
            {
                return failure(
                    "invalid_argument",
                    "Scene object parent kind does not match the component");
            }
            relation.parent_id = parent.value;
        } else if (parent_kind == "scene_object"
            || parent_kind == "object")
        {
            relation.parent_kind =
                viewer_core::SceneObjectParentKind::SceneObject;
            const auto parent = resolve_scene_object_id(
                session, arguments, "parent");
            if (parent == 0) {
                return failure(
                    "not_found",
                    "Scene object parent was not found");
            }
            relation.parent_id = parent;
        } else {
            return failure(
                "invalid_argument",
                "parent_kind must be world, joint, locator, or "
                "scene_object");
        }
        if (!matrix_member(arguments, "local_offset",
                relation.local_offset))
        {
            relation.local_offset = glm::mat4{1.0f};
        }
        const auto read_bool = [&](const char* key, bool& target) {
            if (const auto* value = member(arguments, key);
                value != nullptr)
            {
                if (!value->IsBool()) {
                    return false;
                }
                target = value->GetBool();
            }
            return true;
        };
        if (!read_bool("inherit_translation",
                relation.inherit_translation)
            || !read_bool("inherit_rotation",
                relation.inherit_rotation)
            || !read_bool("inherit_scale", relation.inherit_scale))
        {
            return failure(
                "invalid_argument",
                "Inheritance flags must be booleans");
        }
        bool maintain_world = true;
        if (const auto* value = member(arguments, "maintain_world");
            value != nullptr)
        {
            if (!value->IsBool()) {
                return failure(
                    "invalid_argument",
                    "maintain_world must be a boolean");
            }
            maintain_world = value->GetBool();
        }
        std::string error;
        if (!session.set_scene_object_parent(
                child, relation, maintain_world, &error))
        {
            return failure("operation_failed", error);
        }
        changed = true;
        const auto value = session.get_scene_object(child);
        if (value.has_value()) {
            result = query_value_json(
                viewer_core::to_query_value(*value), allocator);
        }
        return success();
    }

    if (method == "clear_scene_object_parent") {
        const auto child = resolve_scene_object_id(session, arguments);
        if (child == 0) {
            return failure("not_found", "Scene object was not found");
        }
        bool maintain_world = true;
        if (const auto* value = member(arguments, "maintain_world");
            value != nullptr)
        {
            if (!value->IsBool()) {
                return failure(
                    "invalid_argument",
                    "maintain_world must be a boolean");
            }
            maintain_world = value->GetBool();
        }
        std::string error;
        if (!session.clear_scene_object_parent(
                child, maintain_world, &error))
        {
            return failure("operation_failed", error);
        }
        changed = true;
        const auto value = session.get_scene_object(child);
        if (value.has_value()) {
            result = query_value_json(
                viewer_core::to_query_value(*value), allocator);
        }
        return success();
    }

    if (method == "create_ik") {
        const auto end = require_component("end_joint");
        if (!end) {
            return failure("not_found", "End joint was not found");
        }
        std::string error;
        const auto constraint = commands.create_ik(end, &error);
        if (!constraint) {
            return failure("operation_failed", error);
        }
        const auto* component =
            session.document().components().find(constraint);
        result = component_value(
            session, *component, allocator);
        changed = true;
        return success();
    }

    if (method == "mirror") {
        std::string axis;
        if (!string_member(arguments, "axis", axis)) {
            return failure("invalid_argument", "Mirror axis is required");
        }
        viewer_core::MirrorAxis parsed;
        std::string error;
        if (!viewer_headless::parse_mirror_axis(axis, parsed, &error)
            || !commands.mirror(parsed, &error))
        {
            return failure("operation_failed", error);
        }
        changed = true;
        return success();
    }

    if (method == "break_mesh_batch"
        || method == "allow_mesh_batch"
        || method == "rebuild_mesh_batches")
    {
        if (mesh_batches == nullptr) {
            return failure(
                "unsupported",
                "Mesh batching is not connected to this viewer");
        }
        std::string error;
        if (method == "rebuild_mesh_batches") {
            if (!mesh_batches->rebuild
                || !mesh_batches->rebuild(&error))
            {
                return failure(
                    "operation_failed",
                    error.empty()
                        ? "Unable to rebuild mesh batches" : error);
            }
            return success();
        }
        std::string mesh_name;
        if (!string_member(arguments, "mesh", mesh_name) || mesh_name.empty()) {
            return failure("invalid_argument", "Mesh name is required");
        }
        const auto& callback = method == "break_mesh_batch"
            ? mesh_batches->break_mesh : mesh_batches->allow_mesh;
        if (!callback || !callback(mesh_name, &error)) {
            return failure(
                "operation_failed",
                error.empty() ? "Unable to update mesh batching" : error);
        }
        return success();
    }

    if (method == "delete") {
        const auto* values = member(arguments, "names");
        if (values == nullptr) {
            values = member(arguments, "name");
        }
        std::vector<viewer_core::AuthoringDocument::ComponentId> ids;
        if (values != nullptr && values->IsString()) {
            const auto* component =
                session.document().components().find(values->GetString());
            if (component == nullptr) {
                return failure("not_found", "Component was not found");
            }
            ids.push_back(component->id);
        } else if (values != nullptr && values->IsArray()) {
            for (const auto& value : values->GetArray()) {
                if (!value.IsString()) {
                    return failure(
                        "invalid_argument", "Delete names must be strings");
                }
                const auto* component =
                    session.document().components().find(value.GetString());
                if (component == nullptr) {
                    return failure("not_found", "Component was not found");
                }
                ids.push_back(component->id);
            }
        } else {
            return failure("invalid_argument", "Delete names are required");
        }
        std::string error;
        if (!commands.delete_ids(ids, &error)) {
            return failure("operation_failed", error);
        }
        changed = true;
        return success();
    }

    return failure("unknown_method", "Unsupported live-control method");
}

bool write_endpoint_file(
    const std::filesystem::path& path,
    const LiveControlEndpoint& endpoint,
    std::string* error)
{
    if (path.empty()) {
        return true;
    }
    std::ofstream output(path, std::ios::binary);
    if (!output.is_open()) {
        if (error != nullptr) {
            *error = "Unable to write live-control endpoint file: "
                + path.string();
        }
        return false;
    }
    JsonDocument document;
    document.SetObject();
    auto& allocator = document.GetAllocator();
    document.AddMember(
        "host", json_string(endpoint.host, allocator), allocator);
    document.AddMember("port", endpoint.port, allocator);
    document.AddMember(
        "token", json_string(endpoint.token, allocator), allocator);
    output << serialize(document) << '\n';
    if (!output) {
        if (error != nullptr) {
            *error = "Unable to finish live-control endpoint file: "
                + path.string();
        }
        return false;
    }
    return true;
}

} // namespace

struct LiveControlBridge::Impl {
    struct Pending {
        std::string payload;
        std::promise<std::string> result;
    };

    LiveControlBridge& owner;
    viewer_headless::Session& session;
    LiveControlEndpoint endpoint;
    std::filesystem::path endpoint_file;
    Callback wake_callback;
    Callback changed_callback;
    LiveControlBridge::MeshBatchCallbacks mesh_batch_callbacks;
    mutable std::mutex callback_mutex;
    mutable std::mutex queue_mutex;
    std::deque<Pending> queue;
    std::size_t max_pending_requests = 256;
    std::atomic_bool stopping = false;
    std::atomic_bool running = false;
    std::mutex startup_mutex;
    std::condition_variable startup_condition;
    bool startup_complete = false;
    std::string startup_error;
    Socket listener = invalid_socket;
    Socket active_client = invalid_socket;
    std::thread server_thread;
#ifdef _WIN32
    bool winsock_started = false;
#endif

    explicit Impl(LiveControlBridge& owner_value)
        : owner(owner_value)
        , session(owner_value.session_)
    {
    }

    ~Impl() {
        stop();
    }

    void notify_wake() {
        Callback callback;
        {
            std::scoped_lock lock(callback_mutex);
            callback = wake_callback;
        }
        if (callback) {
            callback();
        }
    }

    std::future<std::string> enqueue(std::string payload) {
        Pending pending;
        auto future = pending.result.get_future();
        {
            std::scoped_lock lock(queue_mutex);
            if (stopping.load()) {
                pending.result.set_value(error_response(
                    0, session.epoch(), session.revision(),
                    "stopped", "Live-control bridge is stopping"));
                return future;
            }
            if (queue.size() >= max_pending_requests) {
                JsonDocument request;
                request.Parse(payload.data(), payload.size());
                pending.result.set_value(error_response(
                    request_id(request), session.epoch(), session.revision(),
                    "queue_full", "Live-control request queue is full"));
                return future;
            }
            pending.payload = std::move(payload);
            queue.push_back(std::move(pending));
        }
        notify_wake();
        return future;
    }

    std::size_t process() {
        std::deque<Pending> pending;
        {
            std::scoped_lock lock(queue_mutex);
            pending.swap(queue);
        }
        std::size_t processed = 0;
        while (!pending.empty()) {
            auto item = std::move(pending.front());
            pending.pop_front();
            auto transaction = session.commands().begin_transaction();
            auto command = execute_command(
                session, endpoint.token, item.payload,
                &mesh_batch_callbacks);
            transaction.commit();
            if (command.changed) {
                Callback callback;
                {
                    std::scoped_lock lock(callback_mutex);
                    callback = changed_callback;
                }
                if (callback) {
                    callback();
                }
                refresh_response_state(
                    command.text, session.epoch(), session.revision());
            }
            item.result.set_value(std::move(command.text));
            ++processed;
        }
        return processed;
    }

    bool open_listener(
        std::uint16_t requested_port,
        std::string* error)
    {
#ifdef _WIN32
        WSADATA data{};
        if (WSAStartup(MAKEWORD(2, 2), &data) != 0) {
            if (error != nullptr) {
                *error = "Unable to initialize Winsock";
            }
            return false;
        }
        winsock_started = true;
#endif
        listener = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (listener == invalid_socket) {
            if (error != nullptr) {
                *error = "Unable to create live-control socket";
            }
            return false;
        }
        int reuse = 1;
        (void)setsockopt(
            listener, SOL_SOCKET, SO_REUSEADDR,
            reinterpret_cast<const char*>(&reuse), sizeof(reuse));
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(requested_port);
        if (::bind(
                listener, reinterpret_cast<const sockaddr*>(&address),
                sizeof(address)) != 0
            || ::listen(listener, 4) != 0)
        {
            close_socket(listener);
            listener = invalid_socket;
            if (error != nullptr) {
                *error = "Unable to bind the live-control socket";
            }
            return false;
        }
        sockaddr_in actual{};
#ifdef _WIN32
        int length = sizeof(actual);
#else
        socklen_t length = sizeof(actual);
#endif
        if (::getsockname(
                listener, reinterpret_cast<sockaddr*>(&actual), &length)
            != 0)
        {
            close_socket(listener);
            listener = invalid_socket;
            if (error != nullptr) {
                *error = "Unable to query the live-control socket";
            }
            return false;
        }
        endpoint.port = ntohs(actual.sin_port);
        return true;
    }

    void complete_startup(std::string error = {}) {
        {
            std::scoped_lock lock(startup_mutex);
            startup_error = std::move(error);
            startup_complete = true;
        }
        startup_condition.notify_one();
    }

    void server_loop() {
        std::string error;
        if (!open_listener(endpoint.port, &error)) {
            complete_startup(std::move(error));
            return;
        }
        complete_startup();
        running.store(true);

        while (!stopping.load()) {
            sockaddr_in client_address{};
#ifdef _WIN32
            int length = sizeof(client_address);
#else
            socklen_t length = sizeof(client_address);
#endif
            const auto client = ::accept(
                listener, reinterpret_cast<sockaddr*>(&client_address),
                &length);
            if (client == invalid_socket) {
                if (stopping.load()) {
                    break;
                }
                continue;
            }
            {
                std::scoped_lock lock(startup_mutex);
                active_client = client;
            }
            while (!stopping.load()) {
                std::string payload;
                if (!receive_message(client, payload)) {
                    break;
                }
                auto result = enqueue(std::move(payload));
                const auto response_text = result.get();
                if (!send_message(client, response_text)) {
                    break;
                }
            }
            shutdown_socket(client);
            close_socket(client);
            {
                std::scoped_lock lock(startup_mutex);
                if (active_client == client) {
                    active_client = invalid_socket;
                }
            }
        }
        running.store(false);
    }

    bool start(const LiveControlOptions& options, std::string* error) {
        if (running.load() || server_thread.joinable()) {
            if (error != nullptr) {
                *error = "Live-control bridge is already running";
            }
            return false;
        }
        endpoint.host = "127.0.0.1";
        endpoint.port = options.port;
        endpoint.token = options.token.empty()
            ? random_token() : options.token;
        endpoint_file = options.endpoint_file;
        max_pending_requests = std::max<std::size_t>(
            options.max_pending_requests, 1);
        stopping.store(false);
        startup_complete = false;
        startup_error.clear();
        server_thread = std::thread([this] { server_loop(); });
        {
            std::unique_lock lock(startup_mutex);
            startup_condition.wait(lock, [this] {
                return startup_complete;
            });
        }
        if (!startup_error.empty()) {
            if (server_thread.joinable()) {
                server_thread.join();
            }
#ifdef _WIN32
            if (winsock_started) {
                WSACleanup();
                winsock_started = false;
            }
#endif
            if (error != nullptr) {
                *error = startup_error;
            }
            return false;
        }
        if (!write_endpoint_file(endpoint_file, endpoint, error)) {
            stop();
            return false;
        }
        return true;
    }

    std::size_t pending_count() const {
        std::scoped_lock lock(queue_mutex);
        return queue.size();
    }

    void stop() {
        stopping.store(true);
        shutdown_socket(listener);
        close_socket(listener);
        listener = invalid_socket;
        Socket client = invalid_socket;
        {
            std::scoped_lock lock(startup_mutex);
            client = active_client;
        }
        shutdown_socket(client);
        close_socket(client);
        {
            std::deque<Pending> pending;
            {
                std::scoped_lock lock(queue_mutex);
                pending.swap(queue);
            }
            while (!pending.empty()) {
                auto item = std::move(pending.front());
                pending.pop_front();
                item.result.set_value(error_response(
                    0, session.epoch(), session.revision(),
                    "stopped", "Live-control bridge is stopping"));
            }
        }
        if (server_thread.joinable()) {
            server_thread.join();
        }
#ifdef _WIN32
        if (winsock_started) {
            WSACleanup();
            winsock_started = false;
        }
#endif
        if (!endpoint_file.empty()) {
            std::error_code remove_error;
            std::filesystem::remove(endpoint_file, remove_error);
            endpoint_file.clear();
        }
        running.store(false);
    }
};

LiveControlBridge::LiveControlBridge(viewer_headless::Session& session)
    : session_(session)
    , impl_(std::make_unique<Impl>(*this))
{
}

LiveControlBridge::~LiveControlBridge() = default;

bool LiveControlBridge::start(
    const LiveControlOptions& options,
    std::string* error)
{
    return impl_->start(options, error);
}

void LiveControlBridge::stop() {
    impl_->stop();
}

bool LiveControlBridge::running() const {
    return impl_->running.load();
}

const LiveControlEndpoint& LiveControlBridge::endpoint() const {
    return impl_->endpoint;
}

void LiveControlBridge::set_wake_callback(Callback callback) {
    std::scoped_lock lock(impl_->callback_mutex);
    impl_->wake_callback = std::move(callback);
}

void LiveControlBridge::set_changed_callback(Callback callback) {
    std::scoped_lock lock(impl_->callback_mutex);
    impl_->changed_callback = std::move(callback);
}

void LiveControlBridge::set_mesh_batch_callbacks(MeshBatchCallbacks callbacks) {
    impl_->mesh_batch_callbacks = std::move(callbacks);
}

std::size_t LiveControlBridge::process_pending() {
    return impl_->process();
}

std::size_t LiveControlBridge::pending_requests() const {
    return impl_->pending_count();
}

} // namespace ORL::viewer_live
