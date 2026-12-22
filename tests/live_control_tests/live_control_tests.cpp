#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <string_view>
#include <thread>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <rapidjson/document.h>

#include "live_control.hpp"
#include "live_protocol.hpp"

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
using TestSocket = SOCKET;
constexpr TestSocket invalid_test_socket = INVALID_SOCKET;
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
using TestSocket = int;
constexpr TestSocket invalid_test_socket = -1;
#endif

namespace
{

void close_socket(TestSocket socket) {
    if (socket == invalid_test_socket) {
        return;
    }
#ifdef _WIN32
    closesocket(socket);
#else
    close(socket);
#endif
}

bool send_all(TestSocket socket, std::string_view data) {
    while (!data.empty()) {
#ifdef _WIN32
        const int written = ::send(
            socket, data.data(), static_cast<int>(data.size()), 0);
#else
        const auto written = ::send(socket, data.data(), data.size(), 0);
#endif
        if (written <= 0) {
            return false;
        }
        data.remove_prefix(static_cast<std::size_t>(written));
    }
    return true;
}

bool receive_exact(TestSocket socket, char* data, std::size_t size) {
    while (size != 0) {
#ifdef _WIN32
        const int received = ::recv(
            socket, data, static_cast<int>(size), 0);
#else
        const auto received = ::recv(socket, data, size, 0);
#endif
        if (received <= 0) {
            return false;
        }
        data += received;
        size -= static_cast<std::size_t>(received);
    }
    return true;
}

std::string request(
    const ORL::viewer_live::LiveControlEndpoint& endpoint,
    std::string_view token,
    std::uint64_t id,
    std::string_view method,
    std::string_view params = "{}",
    std::uint64_t expected_revision = 0)
{
    std::string payload = "{\"id\":" + std::to_string(id)
        + ",\"token\":\"" + std::string{token}
        + "\",\"method\":\"" + std::string{method}
        + "\",\"params\":" + std::string{params};
    if (expected_revision != 0) {
        payload += ",\"expected_revision\":"
            + std::to_string(expected_revision);
    }
    payload += "}";

    TestSocket socket = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (socket == invalid_test_socket) {
        return {};
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(endpoint.port);
    inet_pton(AF_INET, endpoint.host.c_str(), &address.sin_addr);
    if (::connect(
            socket, reinterpret_cast<const sockaddr*>(&address),
            sizeof(address)) != 0)
    {
        close_socket(socket);
        return {};
    }
    std::string framed;
    if (!ORL::viewer_live::encode_message(payload, framed)
        || !send_all(socket, framed))
    {
        close_socket(socket);
        return {};
    }
    char header[4]{};
    if (!receive_exact(socket, header, sizeof(header))) {
        close_socket(socket);
        return {};
    }
    std::string response;
    // Decode by reading one byte at a time after the fixed header. This test
    // intentionally uses the public codec rather than duplicating byte order.
    std::string frame(header, sizeof(header));
    frame.reserve(4 + 1024);
    std::uint32_t size =
        (static_cast<std::uint32_t>(
             static_cast<unsigned char>(header[0])) << 24)
        | (static_cast<std::uint32_t>(
             static_cast<unsigned char>(header[1])) << 16)
        | (static_cast<std::uint32_t>(
             static_cast<unsigned char>(header[2])) << 8)
        | static_cast<std::uint32_t>(
             static_cast<unsigned char>(header[3]));
    if (size == 0 || size > ORL::viewer_live::kLiveMaxMessageSize) {
        close_socket(socket);
        return {};
    }
    frame.resize(4 + size);
    if (!receive_exact(socket, frame.data() + 4, size)
        || !ORL::viewer_live::decode_message(frame, response))
    {
        close_socket(socket);
        return {};
    }
    close_socket(socket);
    return response;
}

rapidjson::Document parse_response(const std::string& text) {
    rapidjson::Document result;
    result.Parse(text.data(), text.size());
    return result;
}

} // namespace

TEST_CASE("live protocol round trips bounded length frames", "[live][protocol]") {
    std::string framed;
    REQUIRE(ORL::viewer_live::encode_message("{}", framed));
    std::string payload;
    REQUIRE(ORL::viewer_live::decode_message(framed, payload));
    REQUIRE(payload == "{}");

    std::string error;
    REQUIRE_FALSE(ORL::viewer_live::decode_message("\0\0\0\0", payload, &error));
    REQUIRE_FALSE(error.empty());
}

TEST_CASE("live bridge dispatches on the owner thread and checks revisions",
    "[live][bridge][conflict]")
{
    ORL::viewer_headless::Session session;
    ORL::viewer_live::LiveControlBridge bridge(session);
    ORL::viewer_live::LiveControlOptions options;
    options.token = "test-token";
    options.max_pending_requests = 4;
    REQUIRE(session.document().scene().add_mesh({"body", {}, {}}));
    REQUIRE(session.document().scene().add_object(
        "body_object", "body",
        glm::translate(glm::mat4{1.0f}, glm::vec3{1.0f, 2.0f, 3.0f}))
        != 0);
    std::string error;
    REQUIRE(bridge.start(options, &error));

    const auto dispatch = [&](std::string_view token,
                              std::uint64_t id,
                              std::string_view method,
                              std::string_view params = "{}",
                              std::uint64_t expected_revision = 0) {
        std::string response;
        std::thread client([&] {
            response = request(
                bridge.endpoint(), token, id, method,
                params, expected_revision);
        });
        for (int attempt = 0; attempt < 1000
            && bridge.pending_requests() == 0; ++attempt)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds{1});
        }
        REQUIRE(bridge.process_pending() == 1);
        client.join();
        return parse_response(response);
    };

    auto info = dispatch("test-token", 1, "get_session_info");
    REQUIRE(info.IsObject());
    if (!info["ok"].GetBool()) {
        UNSCOPED_INFO(info["error"]["code"].GetString());
        UNSCOPED_INFO(info["error"]["message"].GetString());
    }
    REQUIRE(info["ok"].GetBool());
    REQUIRE(info["schema_version"].GetUint()
        == ORL::viewer_core::kSceneQuerySchemaVersion);
    const auto revision = info["revision"].GetUint64();

    auto unauthorized = dispatch("wrong-token", 2, "create_joint",
        R"({"name":"blocked","translation":[0,0,0]})");
    REQUIRE_FALSE(unauthorized["ok"].GetBool());
    REQUIRE(unauthorized["error"]["code"].GetString()
        == std::string{"unauthorized"});

    auto created = dispatch("test-token", 3, "create_joint",
        R"({"name":"root","translation":[0,0,0]})", revision);
    REQUIRE(created["ok"].GetBool());

    auto info_after_create =
        dispatch("test-token", 5, "get_session_info");
    REQUIRE(info_after_create["ok"].GetBool());
    REQUIRE(info_after_create["result"]["schema_version"].GetUint()
        == ORL::viewer_core::kSceneQuerySchemaVersion);
    REQUIRE(info_after_create["result"]["epoch"].GetUint64()
        == session.epoch());

    auto objects = dispatch("test-token", 26, "get_scene_objects");
    REQUIRE(objects["ok"].GetBool());
    REQUIRE(objects["result"]["objects"].Size() == 1);
    REQUIRE(objects["result"]["objects"][0]["name"].GetString()
        == std::string{"body_object"});
    REQUIRE(objects["result"]["objects"][0]["solver_participates"].GetBool());

    auto object_transform = dispatch(
        "test-token", 27, "set_scene_object_transform",
        R"({"object":"body_object","world_matrix":[[1,0,0,4],[0,1,0,5],[0,0,1,6],[0,0,0,1]]})");
    REQUIRE(object_transform["ok"].GetBool());
    REQUIRE(object_transform["result"]["evaluated_model"][0][3].GetDouble()
        == Catch::Approx(4.0));
    REQUIRE(object_transform["result"]["evaluated_model"][1][3].GetDouble()
        == Catch::Approx(5.0));
    REQUIRE(object_transform["result"]["evaluated_model"][2][3].GetDouble()
        == Catch::Approx(6.0));

    auto object_parent = dispatch(
        "test-token", 29, "set_scene_object_parent",
        R"({"child":"body_object","parent_kind":"joint","parent":"root","maintain_world":true})");
    REQUIRE(object_parent["ok"].GetBool());
    REQUIRE(object_parent["result"]["parent"]["parent_kind"].GetString()
        == std::string{"joint"});
    REQUIRE(object_parent["result"]["parent"]["parent"]["name"].GetString()
        == std::string{"root"});

    auto object_participation = dispatch(
        "test-token", 30, "set_scene_object_solver_participates",
        R"({"object":"body_object","participates":false})");
    REQUIRE(object_participation["ok"].GetBool());
    REQUIRE_FALSE(
        object_participation["result"]["solver_participates"].GetBool());

    auto listed = dispatch("test-token", 6, "list_components",
        R"({"kind":"joint"})");
    REQUIRE(listed["ok"].GetBool());
    REQUIRE(listed["result"]["components"].Size() == 1);
    REQUIRE(listed["result"]["components"][0]["kind"].GetString()
        == std::string{"joint"});
    REQUIRE(listed["result"]["components"][0]["translation_available"]
        .GetBool());
    REQUIRE(listed["result"]["components"][0]["joint"]["world_matrix"]
        .IsArray());

    auto component = dispatch("test-token", 7, "get_component",
        R"({"name":"root"})");
    REQUIRE(component["ok"].GetBool());
    REQUIRE(component["result"]["id"].GetUint64()
        == created["result"]["id"].GetUint64());

    auto matrix_locator = dispatch("test-token", 23, "create_locator",
        R"({"name":"matrix_locator","translation":[0,0,0]})");
    REQUIRE(matrix_locator["ok"].GetBool());
    auto matrix_transform = dispatch("test-token", 24, "set_transform",
        R"({"name":"matrix_locator","matrix":[[1,0,0,2],[0,0,-1,3],[0,1,0,4],[0,0,0,1]]})");
    REQUIRE(matrix_transform["ok"].GetBool());
    auto matrix_component = dispatch("test-token", 25, "get_component",
        R"({"name":"matrix_locator","include_data":true})");
    REQUIRE(matrix_component["ok"].GetBool());
    REQUIRE(matrix_component["result"]["locator"]["world_matrix"][0][3]
        .GetDouble() == Catch::Approx(2.0));
    REQUIRE(matrix_component["result"]["locator"]["world_matrix"][1][2]
        .GetDouble() == Catch::Approx(-1.0));
    REQUIRE(matrix_component["result"]["locator"]["world_matrix"][2][1]
        .GetDouble() == Catch::Approx(1.0));

    auto selection = dispatch("test-token", 8, "get_selection");
    REQUIRE(selection["ok"].GetBool());
    REQUIRE(selection["result"]["selection"].IsArray());

    auto snapshot = dispatch("test-token", 9, "get_scene_snapshot");
    REQUIRE(snapshot["ok"].GetBool());
    REQUIRE(snapshot["result"]["components"].IsArray());

    auto conflict = dispatch("test-token", 4, "create_joint",
        R"({"name":"stale","translation":[0,1,0]})", revision);
    REQUIRE_FALSE(conflict["ok"].GetBool());
    REQUIRE(conflict["error"]["code"].GetString()
        == std::string{"conflict"});

    auto definitions = dispatch(
        "test-token", 10, "get_graph_definitions",
        R"({"stage":"solver"})");
    REQUIRE(definitions["ok"].GetBool());
    REQUIRE(definitions["result"]["definitions"].IsArray());
    REQUIRE(definitions["result"]["definitions"].Size() > 0);

    auto reset_graph = dispatch(
        "test-token", 11, "reset_graph",
        R"({"stage":"solver","module_id":"test.solver"})");
    REQUIRE(reset_graph["ok"].GetBool());

    auto input = dispatch(
        "test-token", 12, "create_graph_input",
        R"({"stage":"solver","spec":{"id":"value","name":"Value","type":"float64","binding":"scene.value"}})");
    REQUIRE(input["ok"].GetBool());

    auto node = dispatch(
        "test-token", 13, "create_graph_node",
        R"({"stage":"solver","definition":"test.node","name":"node","parameters":{"amount":1.5}})");
    REQUIRE(node["ok"].GetBool());
    REQUIRE(node["result"]["id"].GetString() == std::string{"node"});

    auto output = dispatch(
        "test-token", 14, "create_graph_output",
        R"({"stage":"solver","spec":{"id":"result","name":"Result","type":"float64"}})");
    REQUIRE(output["ok"].GetBool());

    auto input_connection = dispatch(
        "test-token", 15, "connect_graph",
        R"({"stage":"solver","spec":{"source":{"kind":"graph_input","owner":"value"},"destination":{"kind":"node_port","owner":"node","port":"input"}}})");
    REQUIRE(input_connection["ok"].GetBool());

    auto output_connection = dispatch(
        "test-token", 16, "connect_graph",
        R"({"stage":"solver","spec":{"source":{"kind":"node_port","owner":"node","port":"output"},"destination":{"kind":"graph_output","owner":"result"}}})");
    REQUIRE(output_connection["ok"].GetBool());

    auto graph = dispatch(
        "test-token", 17, "get_graph",
        R"({"stage":"solver"})");
    REQUIRE(graph["ok"].GetBool());
    REQUIRE(graph["result"]["graphs"].IsArray());
    REQUIRE(graph["result"]["graphs"].Size() == 1);
    REQUIRE(graph["result"]["graphs"][0]["module_id"].GetString()
        == std::string{"test.solver"});
    REQUIRE(graph["result"]["graphs"][0]["nodes"].Size() == 1);
    REQUIRE(graph["result"]["graphs"][0]["connections"].Size() == 2);

    auto set_parameter = dispatch(
        "test-token", 18, "set_graph_node_parameter",
        R"({"stage":"solver","node":"node","parameter":"amount","value":2.5})");
    REQUIRE(set_parameter["ok"].GetBool());

    auto parameter_mapping = dispatch(
        "test-token", 19, "set_graph_parameter_mapping",
        R"({"stage":"solver","node":"node","spec":{"parameter":"target","source_kind":"graph_input","source":{"kind":"graph_input","owner":"value"}}})");
    REQUIRE(parameter_mapping["ok"].GetBool());

    auto graph_after_edit = dispatch(
        "test-token", 20, "get_graph",
        R"({"stage":"solver"})");
    REQUIRE(graph_after_edit["ok"].GetBool());
    REQUIRE(graph_after_edit["result"]["graphs"][0]["nodes"][0]
        ["parameter_values"]["amount"]["value"].GetDouble()
        == Catch::Approx(2.5));
    REQUIRE(graph_after_edit["result"]["graphs"][0]["nodes"][0]
        ["parameter_mappings"].Size() == 1);

    auto deleted_node = dispatch(
        "test-token", 21, "delete_graph_node",
        R"({"stage":"solver","node":"node"})");
    REQUIRE(deleted_node["ok"].GetBool());

    auto graph_after_delete = dispatch(
        "test-token", 22, "get_graph",
        R"({"stage":"solver"})");
    REQUIRE(graph_after_delete["ok"].GetBool());
    REQUIRE(graph_after_delete["result"]["graphs"][0]["nodes"].Size() == 0);
    REQUIRE(graph_after_delete["result"]["graphs"][0]["connections"].Size() == 0);

    bridge.stop();
    REQUIRE_FALSE(bridge.running());
}

TEST_CASE("live bridge publishes escaped endpoint metadata and cleans up",
    "[live][lifecycle]")
{
    ORL::viewer_headless::Session session;
    ORL::viewer_live::LiveControlBridge bridge(session);
    ORL::viewer_live::LiveControlOptions options;
    options.token = "token-with-quote-\"-and-slash-\\";
    options.endpoint_file =
        std::filesystem::temp_directory_path() / "orl_live_endpoint_test.json";
    std::filesystem::remove(options.endpoint_file);

    std::string error;
    REQUIRE(bridge.start(options, &error));
    REQUIRE(std::filesystem::exists(options.endpoint_file));

    std::ifstream endpoint_file(options.endpoint_file);
    std::string endpoint_text(
        std::istreambuf_iterator<char>{endpoint_file}, {});
    rapidjson::Document endpoint;
    endpoint.Parse(endpoint_text.data(), endpoint_text.size());
    REQUIRE(endpoint.IsObject());
    REQUIRE(endpoint["host"].GetString() == std::string{"127.0.0.1"});
    REQUIRE(endpoint["port"].GetUint() == bridge.endpoint().port);
    REQUIRE(endpoint["token"].GetString() == options.token);

    endpoint_file.close();
    bridge.stop();
    REQUIRE_FALSE(std::filesystem::exists(options.endpoint_file));
}
