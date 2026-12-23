#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/vec3.hpp>
#include <glm/mat4x4.hpp>

#include "../core/authoring_document.hpp"
#include "../core/semantic_command_facade.hpp"
#include "../core/scene_query.hpp"
#include "headless_mesh_store.hpp"

namespace ORL::viewer_headless
{

class HeadlessRigRuntime;

// Batch/session façade over the renderer-independent authoring document.
// This is the C++ boundary used by Python and future command-line clients.
class Session {
public:
    using ComponentId = viewer_core::AuthoringDocument::ComponentId;

    explicit Session(std::string backend = "cpu");
    ~Session();
    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;
    Session(Session&&) = delete;
    Session& operator=(Session&&) = delete;

    const std::string& backend() const { return backend_; }
    // CUDA sessions only. Default is false: release the RAM mesh after upload.
    void set_preserve_ram_mesh(bool preserve);
    bool preserve_ram_mesh() const {
        return mesh_store_.preserve_ram_mesh();
    }
    // A session epoch identifies the current logical project instance. It
    // changes when a project is reset or loaded, so external clients can
    // reject stale component references after those operations.
    std::uint64_t epoch() const { return epoch_; }
    // This is a deterministic logical-state fingerprint, not a renderer
    // frame counter. It is used by live clients for optimistic concurrency.
    std::uint64_t revision() const;

    viewer_core::SemanticCommandFacade& commands() { return commands_; }
    const viewer_core::SemanticCommandFacade& commands() const {
        return commands_;
    }
    const orlgraph::NodeRegistry& graph_registry() const {
        return graph_registry_;
    }
    orlgraph::NodeRegistry& graph_registry() { return graph_registry_; }

    void new_project();
    bool set_coordinate_frame(
        const Frame& frame,
        std::string* error = nullptr);
    bool add_mesh(
        std::string name,
        orlrig::MeshData mesh,
        std::string* error = nullptr);
    bool remove_mesh(std::string_view name, std::string* error = nullptr);
    bool evaluate(std::string* error = nullptr);
    std::optional<std::vector<glm::vec3>> get_mesh_positions(
        std::string_view mesh_id,
        bool evaluated = false,
        std::string* error = nullptr);
    HeadlessMeshStore& mesh_store() { return mesh_store_; }
    const HeadlessMeshStore& mesh_store() const { return mesh_store_; }
    void set_geometry_provider(viewer_core::MeshGeometryProvider* provider) {
        geometry_provider_override_ = provider;
    }
    viewer_core::MeshGeometryProvider* geometry_provider() {
        return geometry_provider_override_ != nullptr
            ? geometry_provider_override_ : &mesh_store_;
    }
    std::uint64_t mesh_upload_count() const {
        return mesh_store_.upload_count();
    }
    std::uint64_t mesh_readback_count() const;
    std::uint64_t deformer_readback_count() const;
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
    bool set_joint_world_translation(
        ComponentId joint,
        const glm::vec3& world,
        std::string* error = nullptr);

    bool select(
        const std::vector<ComponentId>& ids,
        bool add = false,
        std::string* error = nullptr);
    void clear_selection();
    const std::vector<ComponentId>& selection() const {
        return document_.selection();
    }

    viewer_core::SceneQuerySnapshot scene_snapshot(
        viewer_core::SceneQueryOptions options = {});
    std::vector<viewer_core::QueryComponent> list_components(
        std::string_view kind = {},
        viewer_core::SceneQueryOptions options = {});
    std::optional<viewer_core::QueryComponent> get_component(
        std::string_view selector,
        viewer_core::SceneQueryOptions options = {});
    std::vector<viewer_core::QueryRef> get_selection();
    std::vector<viewer_core::QueryRole> get_roles();
    std::vector<viewer_core::QuerySceneMesh> get_scene_meshes(
        viewer_core::SceneQueryOptions options = {});
    std::vector<viewer_core::QuerySceneObject> get_scene_objects();
    std::optional<viewer_core::QuerySceneObject> get_scene_object(
        viewer_core::SceneObjectId id);
    bool set_scene_object_local_transform(
        viewer_core::SceneObjectId id,
        const glm::mat4& model,
        std::string* error = nullptr);
    bool set_scene_object_world_transform(
        viewer_core::SceneObjectId id,
        const glm::mat4& model,
        std::string* error = nullptr);
    bool set_scene_object_solver_participates(
        viewer_core::SceneObjectId id,
        bool participates,
        std::string* error = nullptr);
    bool set_scene_object_parent(
        viewer_core::SceneObjectId child,
        viewer_core::SceneObjectParentRelation relation,
        bool maintain_world = true,
        std::string* error = nullptr);
    bool clear_scene_object_parent(
        viewer_core::SceneObjectId child,
        bool maintain_world = true,
        std::string* error = nullptr);
    std::vector<viewer_core::QueryGraph> get_graph(
        std::string_view stage = {}) const;
    std::vector<viewer_core::QueryGraphDefinition>
    get_graph_definitions(
        std::string_view stage = {},
        bool include_hidden = false) const;
    std::vector<viewer_core::QueryInputMapping> get_input_mappings() const;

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

    bool sync_mesh_store(std::string* error = nullptr);
    HeadlessRigRuntime& runtime();

    std::string backend_;
    viewer_core::AuthoringDocument document_;
    viewer_core::SemanticCommandFacade commands_;
    orlgraph::NodeRegistry graph_registry_;
    HeadlessMeshStore mesh_store_;
    viewer_core::MeshGeometryProvider* geometry_provider_override_ = nullptr;
    std::unique_ptr<HeadlessRigRuntime> runtime_;
    std::uint64_t epoch_ = 1;
};

bool parse_mirror_axis(
    std::string_view text,
    viewer_core::MirrorAxis& axis,
    std::string* error = nullptr);

} // namespace ORL::viewer_headless
