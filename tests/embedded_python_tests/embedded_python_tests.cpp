#include <string>

#include <catch2/catch_test_macros.hpp>

#include "embedded_python.hpp"

TEST_CASE("embedded Python uses the shared semantic document",
    "[embedded][python][isolation]")
{
    ORL::viewer_core::AuthoringDocument document;
    ORL::viewer_core::SemanticCommandFacade commands(document);
    ORL::python::EmbeddedPythonHost host(commands);
    std::string error;
    REQUIRE(host.initialize(&error));
    REQUIRE(host.run_string(
        "import orlviewer_live as orl\n"
        "root = orl.create_joint('root', (0, 1, 0))\n"
        "assert root['name'] == 'root'\n"
        "assert orl.get_session_info()['component_count'] == 1\n",
        &error));
    REQUIRE(document.components().find("root") != nullptr);
    host.shutdown();
}
