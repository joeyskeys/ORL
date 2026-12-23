#pragma once

#include <string>
#include <string_view>

#include "asset_mgr/scene.h"
#include "component_manager.hpp"
#include "../../orlexec/orlrig/runners.hpp"
#include "selection.hpp"
#include "vp/mesh_csr_feature.hpp"
#include "vp/rhi_feature.hpp"

namespace ORL
{

// Runs an ORL stdlib auto-weight entry against the scene mesh and joints,
// writing into a Weight component. Default is Maya Closest Distance.
class AutoWeightFeature final : public RhiFeature {
public:
    AutoWeightFeature(vkkk::Scene& scene, ComponentManager& components, ComponentId weight_id,
        const Selection& selection, vkkk::Context* context = nullptr);

    void set_weight_id(ComponentId id) { weight_id = id; }
    void set_csr(MeshCsrFeature& feature);
    bool set_algorithm(std::string_view name);
    bool cycle_algorithm();
    std::string_view algorithm() const { return algorithm_name; }
    void set_dropoff(double value) { dropoff = value; }

    void request();
    void cancel_request() { pending = false; }
    // A pending bind request and any cached mesh-derived state belong to the
    // old coordinate representation. The actual runner is synchronous, but
    // cancelling here prevents an event queued before a frame switch from
    // consuming converted data with stale assumptions.
    void prepare_coordinate_frame_switch() { cancel_request(); }
    void on_update(ViewerAdapter& adapter, const Rhi::FrameState&);

private:
    bool run();

    vkkk::Scene& scene;
    ComponentManager& components;
    ComponentId weight_id;
    const Selection& selection;
    vkkk::Context* gpu_context = nullptr;
    MeshCsrFeature* csr = nullptr;
    std::string algorithm_name{"closest_distance"};
    double dropoff = 4.0;
    orlrig::AutoWeightRunner runner;
    exec::MeshPositionCompute gpu_positions;
    bool pending = false;
};

} // namespace ORL
