#pragma once

#include "component_manager.hpp"
#include "../scene_graph_context.hpp"
#include "selection.hpp"
#include "vp/rhi_feature.hpp"

namespace ORL
{

class LocatorFeature final : public RhiFeature {
public:
    LocatorFeature(SceneGraphContext&,
        const ComponentManager&, const Selection&)
    {
    }

    // Kept as a source-compatible no-op for integrations that still mention
    // the old feature. Locator viewport geometry is now emitted by
    // ControllerFeature through each locator's automatic controller.
    void on_attach(ViewerAdapter&, Rhi::Extent2D) {}
    void on_submit(ViewerAdapter&, const Rhi::FrameState&) {}

};

} // namespace ORL
