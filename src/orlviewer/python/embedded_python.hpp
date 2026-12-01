#pragma once

#include <filesystem>
#include <string>
#include <thread>

#include "../core/semantic_command_facade.hpp"

namespace ORL::python
{

// Optional trusted in-process Python host. It is deliberately a small
// scripting surface over the same semantic façade used by the GUI and live
// command protocol; it does not create another document/session.
class EmbeddedPythonHost {
public:
    explicit EmbeddedPythonHost(
        viewer_core::SemanticCommandFacade& commands);
    ~EmbeddedPythonHost();

    EmbeddedPythonHost(const EmbeddedPythonHost&) = delete;
    EmbeddedPythonHost& operator=(const EmbeddedPythonHost&) = delete;

    bool initialize(std::string* error = nullptr);
    bool run_string(
        const std::string& script,
        std::string* error = nullptr);
    bool run_file(
        const std::filesystem::path& path,
        std::string* error = nullptr);
    void shutdown();

    bool initialized() const { return initialized_; }

private:
    viewer_core::SemanticCommandFacade& commands_;
    void* main_thread_state_ = nullptr;
    std::thread::id owner_thread_;
    bool initialized_ = false;
};

} // namespace ORL::python
