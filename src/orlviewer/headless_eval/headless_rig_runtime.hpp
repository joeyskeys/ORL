#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <string_view>

#include "headless_mesh_store.hpp"
#include "orl_compute.hpp"
#include "orl_exec.hpp"
#include "orlrig/runners.hpp"
#include "orlrig/weight.hpp"

namespace ORL::viewer_core
{
class AuthoringDocument;
}

namespace ORL::viewer_headless
{

// Renderer-independent rig evaluation for headless sessions. Mesh inputs come
// only from HeadlessMeshStore. CUDA evaluation keeps deformer output on the
// device until a query asks for positions.
class HeadlessRigRuntime {
public:
    HeadlessRigRuntime(
        viewer_core::AuthoringDocument& document,
        HeadlessMeshStore& meshes,
        exec::Backend backend);

    bool evaluate(std::string* error = nullptr);
    bool materialize_evaluated_positions(
        std::string_view mesh_id, std::string* error = nullptr);

    std::uint64_t deformer_readback_count() const {
        return deformer_readback_count_;
    }

private:
    struct MeshEvalState {
        std::unique_ptr<orlrig::LbsRunner> lbs;
        std::unique_ptr<exec::MeshCsrCompute> csr;
        orlrig::WeightData weights;
        std::uint64_t geometry_revision = 0;
        bool bound = false;
        bool evaluated_on_device = false;
    };

    bool set_error(std::string* error, std::string message) const;
    bool sync_meshes(std::string* error);
    bool solve_constraints(std::string* error);
    bool evaluate_deformers(std::string* error);
    bool ensure_weights(const std::string& mesh_id, MeshEvalState& state,
        std::size_t vertex_count, const orlrig::MeshData* rest,
        std::string* error);
    bool build_csr(const std::string& mesh_id, MeshEvalState& state,
        std::size_t vertex_count, const orlrig::MeshData* rest,
        std::string* error);

    viewer_core::AuthoringDocument& document_;
    HeadlessMeshStore& meshes_;
    exec::Backend backend_;
    orlrig::SolverRunner solver_;
    exec::OrlBuffer packed_joints_;
    std::map<std::string, MeshEvalState> mesh_states_;
    std::uint64_t synced_scene_revision_ = 0;
    std::uint64_t deformer_readback_count_ = 0;
};

} // namespace ORL::viewer_headless
