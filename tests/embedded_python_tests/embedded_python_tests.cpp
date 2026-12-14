#include <cstdint>
#include <string>
#include <utility>

#include <catch2/catch_test_macros.hpp>

#include "embedded_python.hpp"

TEST_CASE("embedded Python uses the shared semantic document",
    "[embedded][python][isolation]")
{
    ORL::viewer_headless::Session session;
    auto& document = session.document();
    ORL::python::EmbeddedPythonHost host(session);
    std::string error;
    REQUIRE(host.initialize(&error));
    const bool script_ok = host.run_string(
        "import orlviewer_live as orl\n"
        "root = orl.create_joint('root', (0, 1, 0))\n"
        "assert root['name'] == 'root'\n"
        "renamed = orl.rename('root', 'root_named')\n"
        "assert renamed['name'] == 'root_named'\n"
        "assert orl.get_session_info()['component_count'] == 1\n"
        "snapshot = orl.get_scene_snapshot()\n"
        "assert snapshot['schema_version'] == 2\n"
        "assert snapshot['components'][0]['joint']['world_translation'] == [0.0, 1.0, 0.0]\n"
        "assert orl.get_component('root_named')['kind'] == 'joint'\n"
        "assert orl.get_selection() == []\n"
        "assert orl.get_roles() == []\n"
        "assert orl.get_graph_definitions('solver')\n"
        "orl.reset_graph('solver', module_id='test.solver')\n"
        "orl.create_graph_input('solver', {'id': 'value', 'type': 'float64'})\n"
        "node = orl.create_graph_node(\n"
        "    'solver', 'test.node', name='node',\n"
        "    parameters={'amount': 1.5})\n"
        "assert node['id'] == 'node'\n"
        "orl.create_graph_output('solver', {'id': 'result', 'type': 'float64'})\n"
        "orl.connect_graph('solver', {\n"
        "    'source': {'kind': 'graph_input', 'owner': 'value'},\n"
        "    'destination': {\n"
        "        'kind': 'node_port', 'owner': 'node', 'port': 'input'}})\n"
        "orl.connect_graph('solver', {\n"
        "    'source': {\n"
        "        'kind': 'node_port', 'owner': 'node', 'port': 'output'},\n"
        "    'destination': {'kind': 'graph_output', 'owner': 'result'}})\n"
        "assert len(orl.get_graph('solver')[0]['connections']) == 2\n"
        "assert not orl.live_control_status()['available']\n",
        &error);
    INFO("Embedded Python error: " << error);
    REQUIRE(script_ok);
    REQUIRE(document.components().find("root_named") != nullptr);
    std::string output;
    REQUIRE(host.run_repl("print(root['name'])", &error, &output));
    REQUIRE(output.find("root") != std::string::npos);
    REQUIRE(host.run_repl("1 + 2", &error, &output));
    REQUIRE(output.find("3") != std::string::npos);
    REQUIRE_FALSE(host.run_repl(
        "raise RuntimeError('repl failure')", &error, &output));
    REQUIRE(error.find("repl failure") != std::string::npos);

    bool started = false;
    bool stopped = false;
    bool running = false;
    ORL::python::EmbeddedLiveControlEndpoint endpoint;
    ORL::python::EmbeddedLiveControlCallbacks callbacks;
    callbacks.start = [&](
        std::uint16_t port,
        const std::string& token,
        const std::filesystem::path& endpoint_file,
        std::string*) {
        CHECK(port == 4567);
        CHECK(token == "test-token");
        CHECK(endpoint_file == std::filesystem::path{"live.json"});
        endpoint.host = "127.0.0.1";
        endpoint.port = port;
        endpoint.token = token;
        started = true;
        running = true;
        return true;
    };
    callbacks.stop = [&] {
        stopped = true;
        running = false;
    };
    callbacks.running = [&] {
        return running;
    };
    callbacks.endpoint = [&] {
        return endpoint;
    };
    host.set_live_control_callbacks(std::move(callbacks));
    REQUIRE(host.run_string(
        "info = orl.start_live_control(\n"
        "    port=4567, token='test-token', endpoint_file='live.json')\n"
        "assert info['running']\n"
        "assert info['port'] == 4567\n"
        "assert info['token'] == 'test-token'\n"
        "assert orl.live_control_status()['running']\n",
        &error));
    REQUIRE(started);
    REQUIRE(host.run_string(
        "orl.stop_live_control()\n"
        "assert not orl.live_control_status()['running']\n",
        &error));
    REQUIRE(stopped);
    host.shutdown();
}
