#include "viewer_config.hpp"

#include <cctype>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <utility>

namespace ORL
{
namespace
{

std::string trim(std::string_view value)
{
    std::size_t first = 0;
    while (first < value.size()
        && std::isspace(static_cast<unsigned char>(value[first])) != 0)
    {
        ++first;
    }
    std::size_t last = value.size();
    while (last > first
        && std::isspace(static_cast<unsigned char>(value[last - 1])) != 0)
    {
        --last;
    }
    return std::string{value.substr(first, last - first)};
}

std::string lower(std::string value)
{
    for (char& character : value) {
        character = static_cast<char>(
            std::tolower(static_cast<unsigned char>(character)));
    }
    return value;
}

std::string normalize_key(std::string value)
{
    value = lower(std::move(value));
    for (char& character : value) {
        if (character == '.' || character == '-') {
            character = '_';
        }
    }
    return value;
}

std::string unquote(std::string value)
{
    if (value.size() >= 2
        && ((value.front() == '"' && value.back() == '"')
            || (value.front() == '\'' && value.back() == '\'')))
    {
        return value.substr(1, value.size() - 2);
    }
    return value;
}

const char* environment_value(const char* name)
{
    const char* value = std::getenv(name);
    return value == nullptr || *value == '\0' ? nullptr : value;
}

bool parse_set_command(std::string_view command,
    std::string& key, std::string& value)
{
    const std::string rest = trim(command);
    if (rest.empty()) {
        return false;
    }

    const auto equals = rest.find('=');
    if (equals != std::string::npos) {
        key = trim(std::string_view{rest}.substr(0, equals));
        value = unquote(trim(
            std::string_view{rest}.substr(equals + 1)));
        return !key.empty() && !value.empty();
    }

    std::size_t separator = 0;
    while (separator < rest.size()
        && std::isspace(static_cast<unsigned char>(rest[separator])) == 0)
    {
        ++separator;
    }
    key = rest.substr(0, separator);
    value = separator == rest.size()
        ? std::string{}
        : unquote(trim(std::string_view{rest}.substr(separator)));
    return !key.empty() && !value.empty();
}

} // namespace

const char* ViewerConfig::update_mode_name(ViewerUpdateMode mode) noexcept
{
    return mode == ViewerUpdateMode::AlwaysHot
        ? "always_hot" : "event_driven";
}

bool ViewerConfig::apply_option(
    std::string_view key, std::string_view value, std::string* diagnostic)
{
    const std::string normalized_key = normalize_key(std::string{key});
    const std::string normalized_value =
        normalize_key(std::string{value});

    if (normalized_key == "update_mode"
        || normalized_key == "viewport_update_mode"
        || normalized_key == "viewport_update")
    {
        if (normalized_value == "event"
            || normalized_value == "event_driven"
            || normalized_value == "lazy")
        {
            update_mode = ViewerUpdateMode::EventDriven;
            return true;
        }
        if (normalized_value == "always"
            || normalized_value == "always_hot"
            || normalized_value == "continuous")
        {
            update_mode = ViewerUpdateMode::AlwaysHot;
            return true;
        }
        if (diagnostic != nullptr) {
            *diagnostic = "invalid update mode '" + std::string{value}
                + "'; expected event_driven or always_hot";
        }
        return false;
    }

    if (normalized_key == "mesh_batching"
        || normalized_key == "mesh_batches"
        || normalized_key == "batch_meshes")
    {
        if (normalized_value == "on"
            || normalized_value == "true"
            || normalized_value == "1"
            || normalized_value == "enabled"
            || normalized_value == "yes")
        {
            mesh_batching = true;
            return true;
        }
        if (normalized_value == "off"
            || normalized_value == "false"
            || normalized_value == "0"
            || normalized_value == "disabled"
            || normalized_value == "no")
        {
            mesh_batching = false;
            return true;
        }
        if (diagnostic != nullptr) {
            *diagnostic = "invalid mesh_batching value '" + std::string{value}
                + "'; expected on or off";
        }
        return false;
    }

    if (diagnostic != nullptr) {
        *diagnostic = "unknown viewer option '" + std::string{key} + "'";
    }
    return false;
}

void ViewerConfig::add_diagnostic(
    std::vector<std::string>* diagnostics,
    std::size_t line, std::string message)
{
    if (diagnostics == nullptr) {
        return;
    }
    std::ostringstream formatted;
    formatted << "line " << line << ": " << message;
    diagnostics->push_back(formatted.str());
}

bool ViewerConfig::load_file(
    const std::filesystem::path& path,
    std::vector<std::string>* diagnostics)
{
    std::ifstream input(path);
    if (!input) {
        add_diagnostic(diagnostics, 0,
            "unable to read '" + path.string() + "'");
        return false;
    }

    std::string line;
    std::size_t line_number = 0;
    while (std::getline(input, line)) {
        ++line_number;
        const auto comment = line.find('#');
        if (comment != std::string::npos) {
            line.resize(comment);
        }
        const std::string command = trim(line);
        if (command.empty()) {
            continue;
        }
        if (command.size() < 3
            || command.compare(0, 3, "set") != 0
            || (command.size() > 3
                && std::isspace(static_cast<unsigned char>(command[3])) == 0))
        {
            add_diagnostic(diagnostics, line_number,
                "expected a vim-style 'set option value' command");
            continue;
        }

        std::string key;
        std::string value;
        if (!parse_set_command(
                std::string_view{command}.substr(3), key, value))
        {
            add_diagnostic(diagnostics, line_number,
                "expected 'set option value' or 'set option=value'");
            continue;
        }

        std::string option_diagnostic;
        if (!apply_option(key, value, &option_diagnostic)) {
            add_diagnostic(
                diagnostics, line_number, std::move(option_diagnostic));
        }
    }
    return true;
}

std::optional<std::filesystem::path>
ViewerConfig::user_home_directory()
{
#ifdef _WIN32
    if (const char* profile = environment_value("USERPROFILE");
        profile != nullptr)
    {
        return std::filesystem::path{profile};
    }
    const char* drive = environment_value("HOMEDRIVE");
    const char* path = environment_value("HOMEPATH");
    if (drive != nullptr && path != nullptr) {
        return std::filesystem::path{std::string{drive} + path};
    }
#endif
    if (const char* home = environment_value("HOME"); home != nullptr) {
        return std::filesystem::path{home};
    }
    return std::nullopt;
}

std::optional<std::filesystem::path> ViewerConfig::user_config_path()
{
    const auto home = user_home_directory();
    if (!home.has_value()) {
        return std::nullopt;
    }
    return *home / ".orlviewerrc";
}

} // namespace ORL
