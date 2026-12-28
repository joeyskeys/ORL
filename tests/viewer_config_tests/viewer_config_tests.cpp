#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "viewer_config.hpp"

TEST_CASE("viewer config defaults to event-driven updates",
    "[viewer-config]")
{
    const ORL::ViewerConfig config;
    REQUIRE(config.update_mode == ORL::ViewerUpdateMode::EventDriven);
    REQUIRE_FALSE(config.mesh_batching);
    REQUIRE(std::string{
        ORL::ViewerConfig::update_mode_name(config.update_mode)}
        == "event_driven");
}

TEST_CASE("viewer config accepts vim-style set commands",
    "[viewer-config]")
{
    const auto path = std::filesystem::temp_directory_path()
        / "orl_viewer_config_tests.orlviewerrc";
    {
        std::ofstream output(path);
        REQUIRE(output.good());
        output << "# comments are ignored\n"
               << "set update_mode=always_hot\n"
               << "set viewport.update_mode event-driven\n"
               << "set mesh_batching on\n";
    }

    ORL::ViewerConfig config;
    std::vector<std::string> diagnostics;
    REQUIRE(config.load_file(path, &diagnostics));
    REQUIRE(diagnostics.empty());
    REQUIRE(config.update_mode == ORL::ViewerUpdateMode::EventDriven);
    REQUIRE(config.mesh_batching);

    std::error_code error;
    std::filesystem::remove(path, error);
}

TEST_CASE("viewer config reports unknown options without aborting",
    "[viewer-config]")
{
    const auto path = std::filesystem::temp_directory_path()
        / "orl_viewer_config_unknown_tests.orlviewerrc";
    {
        std::ofstream output(path);
        REQUIRE(output.good());
        output << "set future_option enabled\n";
    }

    ORL::ViewerConfig config;
    std::vector<std::string> diagnostics;
    REQUIRE(config.load_file(path, &diagnostics));
    REQUIRE(diagnostics.size() == 1);
    REQUIRE(config.update_mode == ORL::ViewerUpdateMode::EventDriven);

    std::error_code error;
    std::filesystem::remove(path, error);
}
