#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <thread>

#include "../headless/headless_session.hpp"
#include "../core/semantic_command_facade.hpp"

namespace ORL::python
{

struct EmbeddedLiveControlEndpoint {
    std::string host = "127.0.0.1";
    std::uint16_t port = 0;
    std::string token;
};

struct EmbeddedLiveControlCallbacks {
    using Start = std::function<bool(
        std::uint16_t port,
        const std::string& token,
        const std::filesystem::path& endpoint_file,
        std::string* error)>;
    using Stop = std::function<void()>;
    using Running = std::function<bool()>;
    using Endpoint = std::function<EmbeddedLiveControlEndpoint()>;

    Start start;
    Stop stop;
    Running running;
    Endpoint endpoint;
};

// Optional trusted in-process Python host. It is deliberately a small
// scripting surface over the same semantic façade used by the GUI and live
// command protocol; it does not create another document/session.
class EmbeddedPythonHost {
public:
    explicit EmbeddedPythonHost(
        viewer_headless::Session& session);
    explicit EmbeddedPythonHost(
        viewer_core::SemanticCommandFacade& commands);
    ~EmbeddedPythonHost();

    EmbeddedPythonHost(const EmbeddedPythonHost&) = delete;
    EmbeddedPythonHost& operator=(const EmbeddedPythonHost&) = delete;

    bool initialize(std::string* error = nullptr);
    bool run_string(
        const std::string& script,
        std::string* error = nullptr,
        std::string* output = nullptr);
    bool run_repl(
        const std::string& command,
        std::string* error = nullptr,
        std::string* output = nullptr);
    bool run_file(
        const std::filesystem::path& path,
        std::string* error = nullptr,
        std::string* output = nullptr);
    void set_live_control_callbacks(
        EmbeddedLiveControlCallbacks callbacks);
    void shutdown();

    bool initialized() const { return initialized_; }

private:
    viewer_core::SemanticCommandFacade& commands_;
    viewer_headless::Session* session_ = nullptr;
    void* main_thread_state_ = nullptr;
    std::thread::id owner_thread_;
    EmbeddedLiveControlCallbacks live_control_callbacks_;
    bool initialized_ = false;
};

} // namespace ORL::python
