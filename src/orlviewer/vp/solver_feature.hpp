#pragma once

#include "component_manager.hpp"
#include "../../orlexec/orlrig/runners.hpp"
#include "../graph_scene_runtime.hpp"
#include "../selection.hpp"
#include "vp/feature.hpp"

namespace ORL
{

// Evaluates the staged solver graph before deformation. The legacy component
// constraint runner remains as a compatibility fallback for older scenes.
class SolverFeature final : public vkkk::vp::ViewportFeature<vkkk::vp::ViewportPhase::Scene> {
public:
    struct Diagnostics {
        double graph_update_ms = 0.0;
        GraphSceneRuntime::Diagnostics graph;
    };

    SolverFeature(SceneGraphContext& graph_context,
        ComponentManager& components, const Selection& selection);

    bool prepare_coordinate_frame_switch(
        vkkk::Context& context, std::string* error = nullptr);
    void request_full_rebuild();
    void on_update(vkkk::Context&, const vkkk::Context::Frame&);
    const Diagnostics& diagnostics() const noexcept { return diagnostics_; }

private:
    bool evaluate_two_bone(ConstraintData& constraint);

    SceneGraphContext& graph_context;
    ComponentManager& components;
    orlrig::SolverRunner runner;
    GraphSceneRuntime graph_runtime;
    Diagnostics diagnostics_{};
};

} // namespace ORL
