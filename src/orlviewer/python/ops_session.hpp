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

struct GraphNodeRef {
    std::string stage;
    std::string id;
    std::string definition;
    std::string name;
};

// Script-facing facade over the viewer component store. Interactive ops stay
// in the viewport; this session exposes the same authoring actions with
// Python-native arguments and without requiring a live window.
class OpsSession {
public:
    OpsSession();
    explicit OpsSession(std::string backend);

    const std::string& backend() const { return session_.backend(); }
    void set_preserve_ram_mesh(bool preserve);
    bool preserve_ram_mesh() const;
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
    bool rename(
        const std::string& name,
        const std::string& new_name);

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
        bool include_data = false);
    std::vector<viewer_core::QueryComponent> query_components(
        const std::string& kind = {},
        bool include_data = false);
    std::optional<viewer_core::QueryComponent> query_component(
        const std::string& selector,
        bool include_data = false);
    std::vector<viewer_core::QueryRef> query_selection();
    std::vector<viewer_core::QueryRole> query_roles();
    std::vector<viewer_core::QuerySceneMesh> query_scene_meshes(
        bool include_data = false);
    void add_mesh(
        const std::string& name,
        const std::vector<std::array<float, 3>>& positions,
        const std::vector<std::uint32_t>& indices);
    void evaluate();
    std::vector<std::array<double, 3>> mesh_positions(
        const std::string& mesh_id,
        bool evaluated = false);
    std::vector<viewer_core::QuerySceneObject> query_scene_objects();
    std::vector<viewer_core::QueryGraph> query_graph(
        const std::string& stage = {}) const;
    std::vector<viewer_core::QueryGraphDefinition>
    query_graph_definitions(
        const std::string& stage = {},
        bool include_hidden = false) const;
    std::vector<viewer_core::QueryInputMapping>
    query_input_mappings() const;

    void reset_graph(
        const std::string& stage,
        const std::optional<std::string>& module_id = std::nullopt);
    bool set_graph_metadata(
        const std::string& stage,
        const std::optional<std::string>& module_id,
        const std::optional<std::string>& language_version,
        const std::optional<std::string>& logical_abi_version);
    GraphNodeRef create_graph_node(
        const std::string& stage,
        const std::string& definition,
        const std::optional<std::string>& name,
        const viewer_core::QueryValue& parameters,
        const std::optional<std::int64_t>& execution_order);
    bool delete_graph_node(
        const std::string& stage, const std::string& node);
    bool create_graph_input(
        const std::string& stage, const viewer_core::QueryValue& spec);
    bool create_graph_output(
        const std::string& stage, const viewer_core::QueryValue& spec);
    bool create_graph_resource(
        const std::string& stage, const viewer_core::QueryValue& spec);
    bool delete_graph_input(
        const std::string& stage, const std::string& input);
    bool delete_graph_output(
        const std::string& stage, const std::string& output);
    bool delete_graph_resource(
        const std::string& stage, const std::string& resource);
    bool connect_graph(
        const std::string& stage, const viewer_core::QueryValue& spec);
    bool disconnect_graph(
        const std::string& stage, std::size_t connection_index);
    bool set_graph_node_parameter(
        const std::string& stage,
        const std::string& node,
        const std::string& parameter,
        const viewer_core::QueryValue& value);
    bool delete_graph_node_parameter(
        const std::string& stage,
        const std::string& node,
        const std::string& parameter);
    bool set_graph_parameter_mapping(
        const std::string& stage,
        const std::string& node,
        const viewer_core::QueryValue& spec);
    bool delete_graph_parameter_mapping(
        const std::string& stage,
        const std::string& node,
        const std::string& parameter);
    bool clear_graph_parameter_mappings(
        const std::string& stage, const std::string& node);
    bool map_graph_input(
        const std::string& graph_input,
        const std::string& scene_input);
    bool map_graph_input_by_binding(
        const std::string& graph_binding,
        const std::string& scene_binding);
    bool unmap_graph_input(const std::string& graph_input);
    void clear_graph_input_mappings();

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
    static orlgraph::GraphStage require_stage(
        const std::string& stage);
    static std::optional<std::string> optional_string(
        const viewer_core::QueryValue& value,
        std::string_view key);

    viewer_headless::Session session_;
};

} // namespace ORL::python
