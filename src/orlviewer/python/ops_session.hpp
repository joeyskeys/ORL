#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/vec3.hpp>

#include "../headless/headless_session.hpp"

namespace ORL::python
{

using ComponentId = orlrig::ComponentId;
using ComponentKind = orlrig::ComponentKind;

struct ComponentRef {
    std::uint64_t id = 0;
    std::string name;
    std::string kind;
};

// Script-facing facade over the viewer component store. Interactive ops stay
// in the viewport; this session exposes the same authoring actions with
// Python-native arguments and without requiring a live window.
class OpsSession {
public:
    OpsSession();
    explicit OpsSession(std::string backend);

    const std::string& backend() const { return session_.backend(); }
    void new_project();
    void save(const std::string& path) const;
    void load(const std::string& path);

    ComponentRef create_joint(
        const std::optional<std::string>& name,
        const glm::vec3& translation,
        const std::optional<std::string>& parent);
    ComponentRef create_locator(
        const std::optional<std::string>& name,
        const glm::vec3& translation);
    ComponentRef create_controller(
        const std::optional<std::string>& name,
        const glm::vec3& translation,
        const std::string& shape = "circle");
    ComponentRef create_ik(const std::string& end_joint);

    bool attach_controller(
        const std::string& controller, const std::string& target);
    bool detach_controller(const std::string& controller);

    bool set_joint_parent(
        const std::string& child, const std::optional<std::string>& parent,
        bool maintain_world = true);

    bool select(const std::vector<std::string>& names, bool add = false);
    void clear_selection();
    std::vector<ComponentRef> selection() const;

    bool mirror(const std::string& axis);
    bool delete_names(const std::vector<std::string>& names);
    bool delete_selection();
    void clear();

    std::vector<ComponentRef> list(const std::string& kind = {}) const;
    std::optional<ComponentRef> find(const std::string& name) const;
    std::array<double, 3> joint_world_translation(
        const std::string& name) const;
    std::array<double, 3> locator_translation(
        const std::string& name) const;

    viewer_core::SceneQuerySnapshot scene_snapshot(
        bool include_data = false) const;
    std::vector<viewer_core::QueryComponent> query_components(
        const std::string& kind = {},
        bool include_data = false) const;
    std::optional<viewer_core::QueryComponent> query_component(
        const std::string& selector,
        bool include_data = false) const;
    std::vector<viewer_core::QueryRef> query_selection() const;
    std::vector<viewer_core::QueryRole> query_roles() const;
    std::vector<viewer_core::QuerySceneMesh> query_scene_meshes(
        bool include_data = false) const;
    std::vector<viewer_core::QuerySceneObject> query_scene_objects() const;
    std::vector<viewer_core::QueryGraph> query_graph(
        const std::string& stage = {}) const;
    std::vector<viewer_core::QueryInputMapping>
    query_input_mappings() const;

    viewer_core::AuthoringDocument& document() {
        return session_.document();
    }
    const viewer_core::AuthoringDocument& document() const {
        return session_.document();
    }

private:
    std::string unique_name(std::string_view prefix) const;
    ComponentId require_component(
        const std::string& name, ComponentKind kind) const;
    ComponentId resolve_component(const std::string& name) const;
    ComponentRef make_ref(ComponentId id) const;
    static std::string kind_name(ComponentKind kind);

    viewer_headless::Session session_;
};

} // namespace ORL::python
