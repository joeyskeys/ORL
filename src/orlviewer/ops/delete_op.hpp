#pragma once

#include "asset_mgr/scene.h"
#include "component_manager.hpp"
#include "../core/scene_model.hpp"
#include "selection.hpp"
#include "vp_operation.hpp"

namespace ORL
{

// Deletes the current viewer selection. Scene objects are removed from the
// scene, joints remove their complete descendant subtree, and component
// deletion goes through ComponentManager so controller attachments are
// detached before their targets or controllers disappear.
class DeleteOp : public VpOperation<DeleteOp> {
public:
    DeleteOp(ComponentManager& components, vkkk::Scene& scene,
        Selection& selection,
        viewer_core::SceneModel* scene_model = nullptr)
        : components(components)
        , scene(scene)
        , selection(selection)
        , scene_model(scene_model)
    {
    }

    void on_eval(const InputEvent& event);

private:
    ComponentManager& components;
    vkkk::Scene& scene;
    Selection& selection;
    viewer_core::SceneModel* scene_model = nullptr;
};

} // namespace ORL
