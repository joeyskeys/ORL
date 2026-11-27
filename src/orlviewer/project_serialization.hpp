#pragma once

#include <array>
#include <filesystem>
#include <functional>
#include <string>
#include <unordered_map>
#include <vector>

#include <glm/mat4x4.hpp>

#include "component_manager.hpp"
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
};

struct ProjectSceneObject {
    std::string name;
    std::string mesh_name;
    glm::mat4 model{1.0f};
};

struct ProjectSceneData {
    std::vector<ProjectMeshReference> meshes;
    std::vector<ProjectSceneObject> objects;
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
