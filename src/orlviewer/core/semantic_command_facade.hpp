#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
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
    bool rename(
        ComponentId component,
        std::string new_name,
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
    bool set_world_xform(
        ComponentId component,
        const glm::mat4& world,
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

    // Graph authoring uses the same semantic boundary as component
    // operations. The graph IR remains renderer-independent; runtime
    // registries and compiled plans belong to the GUI/headless adapters.
    void reset_graph(
        orlgraph::GraphStage stage,
        std::string module_id = {});
    bool set_graph_metadata(
        orlgraph::GraphStage stage,
        std::string module_id,
        std::string language_version = {},
        std::string logical_abi_version = {},
        std::string* error = nullptr);
    orlgraph::StableId create_graph_node(
        orlgraph::GraphStage stage,
        std::string definition,
        std::string name = {},
        std::map<std::string, orlgraph::ConstantValue> parameters = {},
        std::optional<std::int64_t> execution_order = std::nullopt,
        std::string* error = nullptr);
    bool delete_graph_node(
        orlgraph::GraphStage stage,
        const orlgraph::StableId& node,
        std::string* error = nullptr);
    bool create_graph_input(
        orlgraph::GraphStage stage,
        orlgraph::InterfacePort input,
        std::string* error = nullptr);
    bool create_graph_output(
        orlgraph::GraphStage stage,
        orlgraph::InterfacePort output,
        std::string* error = nullptr);
    bool create_graph_resource(
        orlgraph::GraphStage stage,
        orlgraph::Resource resource,
        std::string* error = nullptr);
    bool delete_graph_input(
        orlgraph::GraphStage stage,
        const orlgraph::StableId& input,
        std::string* error = nullptr);
    bool delete_graph_output(
        orlgraph::GraphStage stage,
        const orlgraph::StableId& output,
        std::string* error = nullptr);
    bool delete_graph_resource(
        orlgraph::GraphStage stage,
        const orlgraph::StableId& resource,
        std::string* error = nullptr);
    bool connect_graph(
        orlgraph::GraphStage stage,
        orlgraph::Connection connection,
        std::string* error = nullptr);
    bool disconnect_graph(
        orlgraph::GraphStage stage,
        std::size_t connection_index,
        std::string* error = nullptr);
    bool set_graph_node_parameter(
        orlgraph::GraphStage stage,
        const orlgraph::StableId& node,
        std::string parameter,
        orlgraph::ConstantValue value,
        std::string* error = nullptr);
    bool delete_graph_node_parameter(
        orlgraph::GraphStage stage,
        const orlgraph::StableId& node,
        std::string_view parameter,
        std::string* error = nullptr);
    bool set_graph_parameter_mapping(
        orlgraph::GraphStage stage,
        const orlgraph::StableId& node,
        orlgraph::ParameterMapping mapping,
        std::string* error = nullptr);
    bool delete_graph_parameter_mapping(
        orlgraph::GraphStage stage,
        const orlgraph::StableId& node,
        std::string_view parameter,
        std::string* error = nullptr);
    bool clear_graph_parameter_mappings(
        orlgraph::GraphStage stage,
        const orlgraph::StableId& node,
        std::string* error = nullptr);
    bool map_graph_input(
        const orlgraph::StableId& graph_input,
        const orlgraph::StableId& scene_input,
        std::string* error = nullptr);
    bool map_graph_input_by_binding(
        std::string_view graph_binding,
        std::string scene_binding,
        std::string* error = nullptr);
    bool unmap_graph_input(
        const orlgraph::StableId& graph_input,
        std::string* error = nullptr);
    void clear_graph_input_mappings();

private:
    orlgraph::GraphModule& graph(orlgraph::GraphStage stage);
    void touch_graph();
    void finish_transaction() noexcept;
    bool set_error(std::string* error, std::string message) const;

    AuthoringDocument& document_;
    std::size_t transaction_depth_ = 0;
    std::uint64_t last_commit_revision_ = 0;
    std::function<void()> new_project_callback_;
};

} // namespace ORL::viewer_core
