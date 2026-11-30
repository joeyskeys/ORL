#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include "authoring_document.hpp"

namespace ORL::viewer_core
{

struct CoreProjectIoResult {
    bool ok = false;
    std::vector<std::string> errors;
    std::vector<std::string> warnings;
    Frame coordinate_frame = frame_gl;
    bool coordinate_frame_present = false;
};

CoreProjectIoResult save_project_json(
    const std::filesystem::path& path,
    const AuthoringDocument& document);

CoreProjectIoResult load_project_json(
    const std::filesystem::path& path,
    AuthoringDocument& document);

} // namespace ORL::viewer_core
