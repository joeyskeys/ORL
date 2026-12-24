#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <unordered_map>
#include <vector>

#include <glm/mat4x4.hpp>

#include "ORL/frame.h"
#include "component_manager.hpp"
#include "../orlexec/orlrig/mesh.hpp"
#include "scene_graph_context.hpp"

namespace ORL
{

// Viewer-only node-graph layout. Not part of GraphModule / orlgraph.
struct NodeGraphFrameLayout {
    std::string id;
    std::string title;
    double x = 0.0;
    double y = 0.0;
    double width = 0.0;
    double height = 0.0;
    bool collapsed = false;
    std::vector<std::string> members;
};

struct NodeGraphStageLayout {
    double pan_x = 48.0;
    double pan_y = 48.0;
    double zoom = 1.0;
    std::unordered_map<std::string, std::array<double, 2>> nodes;
    std::vector<NodeGraphFrameLayout> frames;
};

struct NodeGraphLayout {
    NodeGraphStageLayout solver;
    NodeGraphStageLayout deformer;
};

struct ProjectMeshReference {
    std::string name;
    std::filesystem::path path;
    std::uint32_t source_submesh = 0;
    std::string source_prim;
    glm::mat4 model{1.0f};
    std::size_t vertex_count = 0;
    std::size_t index_count = 0;
};

struct ProjectSceneObject {
    std::uint64_t id = 0;
    std::string name;
    std::string mesh_name;
    bool solver_participates = true;
    glm::mat4 model{1.0f};
    glm::mat4 evaluated_model{1.0f};
};

struct ProjectSceneData {
    std::vector<ProjectMeshReference> meshes;
    std::vector<ProjectSceneObject> objects;
    std::vector<viewer_core::SceneObjectParentRelation> object_parents;
    // Older project files omitted scene.objects entirely. An explicit,
    // possibly empty array represents the current pool/instance split.
    bool objects_present = false;
};

using ProjectSceneLoader = std::function<bool(
    const ProjectSceneData& scene,
    std::vector<std::string>& errors,
    std::vector<std::string>& warnings)>;

struct ProjectIoResult {
    bool ok = false;
    std::vector<std::string> errors;
    std::vector<std::string> warnings;
    NodeGraphLayout node_graph_layout;
    ProjectSceneData scene;
    Frame coordinate_frame = frame_gl;
    bool coordinate_frame_present = false;
};

ProjectIoResult save_project_json(
    const std::string& path,
    SceneGraphContext& graph_context,
    const ComponentManager& components,
    ComponentId weight_id,
    ComponentId deformer_id,
    const NodeGraphLayout* node_graph_layout = nullptr,
    const ProjectSceneData* scene = nullptr);

ProjectIoResult load_project_json(
    const std::string& path,
    SceneGraphContext& graph_context,
    ComponentManager& components,
    ComponentId weight_id,
    ComponentId deformer_id,
    ProjectSceneLoader scene_loader = {});

} // namespace ORL
