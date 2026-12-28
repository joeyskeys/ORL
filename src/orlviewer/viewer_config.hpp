#pragma once

#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace ORL
{

enum class ViewerUpdateMode {
    EventDriven,
    AlwaysHot,
};

class ViewerConfig final {
public:
    ViewerUpdateMode update_mode = ViewerUpdateMode::EventDriven;
    bool mesh_batching = false;

    // Load a vim-style rc file. Unknown or malformed options are reported in
    // diagnostics and do not prevent the viewer from starting.
    bool load_file(const std::filesystem::path& path,
        std::vector<std::string>* diagnostics = nullptr);

    // Apply one normalized or user-facing option. This is the extension point
    // for future viewer settings.
    bool apply_option(std::string_view key, std::string_view value,
        std::string* diagnostic = nullptr);

    static std::optional<std::filesystem::path> user_home_directory();
    static std::optional<std::filesystem::path> user_config_path();
    static const char* update_mode_name(ViewerUpdateMode mode) noexcept;

private:
    static void add_diagnostic(std::vector<std::string>* diagnostics,
        std::size_t line, std::string message);
};

} // namespace ORL
