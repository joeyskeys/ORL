#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

#include "authoring_document.hpp"

namespace ORL::viewer_core
{

// Renderer-independent semantic operations. GUI gestures, batch clients,
// embedded Python, and the live protocol all use this boundary; none of them
// need to know about a window, a renderer, or a display-resource handle.
class SemanticCommandFacade {
public:
    using ComponentId = AuthoringDocument::ComponentId;

    class Transaction {
    public:
        Transaction() = default;
        ~Transaction();

        Transaction(const Transaction&) = delete;
        Transaction& operator=(const Transaction&) = delete;
        Transaction(Transaction&& other) noexcept;
        Transaction& operator=(Transaction&& other) noexcept;

        // A transaction is a command-dispatch boundary. Individual façade
        // operations are atomic; commit marks the boundary at which a GUI
        // adapter may refresh its display cache.
        void commit() noexcept;
        bool active() const { return owner_ != nullptr; }

    private:
        friend class SemanticCommandFacade;
        explicit Transaction(SemanticCommandFacade* owner)
            : owner_(owner) {}

        SemanticCommandFacade* owner_ = nullptr;
    };

    explicit SemanticCommandFacade(AuthoringDocument& document);

    AuthoringDocument& document() { return document_; }
    const AuthoringDocument& document() const { return document_; }

    std::uint64_t revision() const { return document_.revision(); }
    std::uint64_t last_commit_revision() const {
        return last_commit_revision_;
    }
    Transaction begin_transaction();

    // A GUI adapter may install a display-aware reset hook. The default
    // behavior remains a complete renderer-independent document reset for
    // headless sessions.
    void set_new_project_callback(std::function<void()> callback) {
        new_project_callback_ = std::move(callback);
    }
    void new_project();
    bool save(
        const std::filesystem::path& path,
        std::string* error = nullptr) const;
    bool load(
        const std::filesystem::path& path,
        std::string* error = nullptr);

    ComponentId create_joint(
        std::string name,
        const glm::vec3& world,
        std::optional<ComponentId> parent = std::nullopt,
        std::string* error = nullptr);
    ComponentId create_locator(
        std::string name,
        const glm::vec3& world,
        std::string* error = nullptr);
    ComponentId create_controller(
        std::string name,
        const glm::vec3& world,
        std::string shape = "circle",
        std::string* error = nullptr);
    ComponentId create_ik(
        ComponentId end_joint,
        std::string* error = nullptr);

    bool attach_controller(
        ComponentId controller,
        ComponentId target,
        std::string* error = nullptr);
    bool detach_controller(ComponentId controller);
    bool set_joint_parent(
        ComponentId child,
        std::optional<ComponentId> parent = std::nullopt,
        bool maintain_world = true,
        std::string* error = nullptr);
    bool set_world_translation(
        ComponentId component,
        const glm::vec3& world,
        std::string* error = nullptr);

    bool select(
        const std::vector<ComponentId>& ids,
        bool add = false,
        std::string* error = nullptr);
    void clear_selection();
    bool mirror(MirrorAxis axis, std::string* error = nullptr);
    bool delete_ids(
        const std::vector<ComponentId>& ids,
        std::string* error = nullptr);
    bool delete_selection(std::string* error = nullptr);

private:
    void finish_transaction() noexcept;
    bool set_error(std::string* error, std::string message) const;

    AuthoringDocument& document_;
    std::size_t transaction_depth_ = 0;
    std::uint64_t last_commit_revision_ = 0;
    std::function<void()> new_project_callback_;
};

} // namespace ORL::viewer_core
