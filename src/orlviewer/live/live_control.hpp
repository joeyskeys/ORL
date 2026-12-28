#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <string_view>

#include "../headless/headless_session.hpp"

namespace ORL::viewer_live
{

struct LiveControlOptions {
    std::uint16_t port = 0;
    std::string token;
    std::filesystem::path endpoint_file;
    std::size_t max_pending_requests = 256;
};

struct LiveControlEndpoint {
    std::string host = "127.0.0.1";
    std::uint16_t port = 0;
    std::string token;
};

// Owns the local transport and the GUI-thread command queue. The transport
// thread never touches the session; callers must invoke process_pending() at
// a safe point on the owning GUI thread.
class LiveControlBridge {
public:
    using Callback = std::function<void()>;

    explicit LiveControlBridge(viewer_headless::Session& session);
    ~LiveControlBridge();

    LiveControlBridge(const LiveControlBridge&) = delete;
    LiveControlBridge& operator=(const LiveControlBridge&) = delete;

    bool start(
        const LiveControlOptions& options,
        std::string* error = nullptr);
    void stop();

    bool running() const;
    const LiveControlEndpoint& endpoint() const;
    std::size_t pending_requests() const;

    void set_wake_callback(Callback callback);
    void set_changed_callback(Callback callback);

    struct MeshBatchCallbacks {
        std::function<bool(std::string_view mesh_name, std::string* error)>
            break_mesh;
        std::function<bool(std::string_view mesh_name, std::string* error)>
            allow_mesh;
        std::function<bool(std::string* error)> rebuild;
    };
    void set_mesh_batch_callbacks(MeshBatchCallbacks callbacks);

    // Execute all requests that have arrived since the previous frame.
    // This must be called by the thread that owns the session and renderer.
    std::size_t process_pending();

private:
    struct Impl;

    viewer_headless::Session& session_;
    std::unique_ptr<Impl> impl_;
};

} // namespace ORL::viewer_live
