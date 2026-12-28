#include "clear_scene_op.hpp"

#include <iostream>

#include "asset_mgr/drawable_mgr.h"
#include "../usd/usd_mesh_store.hpp"
#include "asset_mgr/scene.h"
#include "ops/create_joint_op.hpp"
#include "ops/create_locator_op.hpp"
#include "ops/move_op.hpp"
#include "ops/rotate_op.hpp"
#include "ops/scale_op.hpp"
#include "selection.hpp"
#include "vk_ins/context.hpp"
#include "vp/auto_weight_feature.hpp"
#include "vp/deformer_feature.hpp"
#include "vp/mesh_csr_feature.hpp"

namespace ORL
{

ClearSceneOp::ClearSceneOp(vkkk::Scene& scene, vkkk::Context& context, ComponentManager& components,
    Selection& selection, ComponentId weight_id, ComponentId deformer_id,
    viewer_core::SceneModel* scene_model)
    : scene(scene)
    , context(context)
    , components(components)
    , selection(selection)
    , weight_id(weight_id)
    , deformer_id(deformer_id)
    , scene_model(scene_model)
{
}

void ClearSceneOp::on_eval(const InputEvent&) {
    if (create_joint != nullptr) {
        create_joint->cancel();
    }
    if (create_locator != nullptr) {
        create_locator->cancel();
    }
    if (move != nullptr) {
        move->cancel();
    }
    if (rotate != nullptr) {
        rotate->cancel();
    }
    if (scale != nullptr) {
        scale->cancel();
    }
    if (auto_weight != nullptr) {
        auto_weight->cancel_request();
    }
    if (deformer != nullptr) {
        deformer->unbind();
    }

    selection.clear();
    components.destroy_kind(ComponentKind::Joint);
    components.destroy_kind(ComponentKind::Controller);
    components.destroy_kind(ComponentKind::Locator);
    components.destroy_kind(ComponentKind::Curve);
    components.destroy_kind(ComponentKind::Constraint);

    if (auto* weight = components.weight(weight_id)) {
        weight->weights.clear();
        weight->weight_cnt = orlviewer::kDefaultWeightCount;
    }
    if (deformer == nullptr) {
        if (auto* data = components.deformer(deformer_id)) {
            *data = DeformerData{};
        }
    }

    scene.clear_objects();
    if (scene_model != nullptr) {
        scene_model->clear();
    }
    if (mesh_batches != nullptr) {
        mesh_batches->clear();
    }
    if (scene.drawable_mgr != nullptr) {
        for (const auto& name : scene.drawable_mgr->mesh_names()) {
            context.remove_mesh(name);
        }
        scene.drawable_mgr->clear_meshes();
    }
    UsdMeshStore::instance().forget_all();
    if (csr != nullptr) {
        csr->clear();
    }
    if (new_project_reset) {
        new_project_reset();
    }
    std::cout << "Cleared scene\n";
}

} // namespace ORL
