#pragma once

#include <functional>
#include <utility>

#include "component_manager.hpp"
#include "../core/scene_model.hpp"
#include "vp_operation.hpp"
#include "../scene_mesh_batches.hpp"

namespace vkkk
{
class Scene;
class Context;
}

namespace ORL
{

class Selection;
class MeshCsrFeature;
class DeformerFeature;
class AutoWeightFeature;
class CreateJointOp;
class CreateLocatorOp;
class MoveOp;
class RotateOp;
class ScaleOp;

// Immediate reset used by Ctrl+N: drop the current scene and project state.
class ClearSceneOp : public VpOperation<ClearSceneOp> {
public:
    ClearSceneOp(vkkk::Scene& scene, vkkk::Context& context, ComponentManager& components,
        Selection& selection, ComponentId weight_id, ComponentId deformer_id,
        viewer_core::SceneModel* scene_model = nullptr);

    void set_csr(MeshCsrFeature& feature) { csr = &feature; }
    void set_deformer(DeformerFeature& feature) { deformer = &feature; }
    void set_auto_weight(AutoWeightFeature& feature) { auto_weight = &feature; }
    void set_create_joint(CreateJointOp& op) { create_joint = &op; }
    void set_create_locator(CreateLocatorOp& op) { create_locator = &op; }
    void set_move(MoveOp& op) { move = &op; }
    void set_rotate(RotateOp& op) { rotate = &op; }
    void set_scale(ScaleOp& op) { scale = &op; }
    void set_role_ids(ComponentId new_weight_id, ComponentId new_deformer_id) {
        weight_id = new_weight_id;
        deformer_id = new_deformer_id;
    }
    // Ctrl+N is a new-project action in the viewer. The callback resets
    // graph/editor state after the viewport scene has been cleared.
    void set_new_project_reset(std::function<void()> callback) {
        new_project_reset = std::move(callback);
    }
    void set_mesh_batches(SceneMeshBatches& batches) { mesh_batches = &batches; }

    void on_eval(const InputEvent& event);

private:
    vkkk::Scene& scene;
    vkkk::Context& context;
    ComponentManager& components;
    Selection& selection;
    ComponentId weight_id;
    ComponentId deformer_id;
    viewer_core::SceneModel* scene_model = nullptr;
    MeshCsrFeature* csr = nullptr;
    DeformerFeature* deformer = nullptr;
    AutoWeightFeature* auto_weight = nullptr;
    CreateJointOp* create_joint = nullptr;
    CreateLocatorOp* create_locator = nullptr;
    MoveOp* move = nullptr;
    RotateOp* rotate = nullptr;
    ScaleOp* scale = nullptr;
    std::function<void()> new_project_reset;
    SceneMeshBatches* mesh_batches = nullptr;
};

} // namespace ORL
