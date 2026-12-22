#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include "ORL/frame.h"
#include "asset_mgr/scene.h"
#include "gui/window_backend.hpp"
#include "../core/scene_model.hpp"
#include "../mesh_source_registry.hpp"
#include "vk_ins/context.hpp"
#include "vp_operation.hpp"

namespace ORL
{

class LoadModelOp : public VpOperation<LoadModelOp> {
public:
    LoadModelOp(vkkk::Scene& scene, vkkk::Context& context, vkkk::WindowBackend* window,
        Frame world_frame, Frame file_frame, MeshSourceMap& mesh_sources,
        viewer_core::SceneModel* scene_model = nullptr);

    void on_eval(const InputEvent& event);
    bool load_file(const std::filesystem::path& path,
        std::vector<std::string>* added_meshes = nullptr,
        std::string* error = nullptr,
        bool create_scene_objects = false);
    void set_world_frame(Frame frame) { world_frame = frame; }
    const Frame& world_frame_value() const { return world_frame; }

private:
    std::filesystem::path open_obj_dialog() const;
    std::string unique_object_name(std::string base) const;

    vkkk::Scene& scene;
    vkkk::Context& context;
    vkkk::WindowBackend* window = nullptr;
    Frame world_frame = frame_gl;
    Frame file_frame = frame_gl;
    MeshSourceMap& mesh_sources;
    viewer_core::SceneModel* scene_model = nullptr;
    bool busy = false;
};

} // namespace ORL
