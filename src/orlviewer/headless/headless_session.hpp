#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/vec3.hpp>

#include "../core/authoring_document.hpp"

namespace ORL::viewer_headless
{

// Batch/session façade over the renderer-independent authoring document.
// This is the C++ boundary used by Python and future command-line clients.
class Session {
public:
    using ComponentId = viewer_core::AuthoringDocument::ComponentId;

    explicit Session(std::string backend = "cpu");

    const std::string& backend() const { return backend_; }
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

    bool select(
        const std::vector<ComponentId>& ids,
        bool add = false,
        std::string* error = nullptr);
    void clear_selection();
    const std::vector<ComponentId>& selection() const {
        return document_.selection();
    }

    bool mirror(
        viewer_core::MirrorAxis axis,
        std::string* error = nullptr);
    bool delete_ids(
        const std::vector<ComponentId>& ids,
        std::string* error = nullptr);
    bool delete_selection(std::string* error = nullptr);
    void clear();

    const viewer_core::AuthoringDocument& document() const {
        return document_;
    }
    viewer_core::AuthoringDocument& document() { return document_; }

private:
    bool set_error(std::string* error, std::string message) const;

    std::string backend_;
    viewer_core::AuthoringDocument document_;
};

bool parse_mirror_axis(
    std::string_view text,
    viewer_core::MirrorAxis& axis,
    std::string* error = nullptr);

} // namespace ORL::viewer_headless
