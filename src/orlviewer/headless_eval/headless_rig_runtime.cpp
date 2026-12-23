#include "headless_rig_runtime.hpp"

#include <algorithm>
#include <cstring>
#include <utility>

#include "authoring_document.hpp"
#include "orlrig/component_store.hpp"
#include "orlrig/hierarchy.hpp"
#include "orlrig/abi.hpp"
#include "orlrig/joint.hpp"
#include "orlrig/mesh.hpp"

namespace ORL::viewer_headless
{
namespace
{

std::string runner_error(const orlrig::RunnerStatus& status) {
    return status.errors.empty() ? "Headless rig evaluation failed"
                                 : status.errors.front();
}

bool fill_csr_data(const exec::MeshCsrCompute& compute,
    orlrig::MeshCsrData& csr)
{
    const auto& offsets = compute.offsets();
    const auto& neighbors = compute.neighbors();
    csr.offsets.resize(offsets.count());
    csr.neighbors.resize(neighbors.count());
    const auto* offset_values = static_cast<const std::int64_t*>(offsets.data());
    const auto* neighbor_values =
        static_cast<const std::int64_t*>(neighbors.data());
    for (std::size_t index = 0; index < csr.offsets.size(); ++index) {
        csr.offsets[index] = static_cast<std::uint32_t>(offset_values[index]);
    }
    for (std::size_t index = 0; index < csr.neighbors.size(); ++index) {
        csr.neighbors[index] =
            static_cast<std::uint32_t>(neighbor_values[index]);
    }
    return true;
}

orlrig::MeshData positions_from_point_buffer(const exec::OrlBuffer& buffer,
    const orlrig::MeshData& rest)
{
    orlrig::MeshData result;
    result.model = rest.model;
    result.indices = rest.indices;
    result.positions.resize(buffer.count());
    const auto* points = static_cast<const double*>(buffer.data());
    for (std::size_t index = 0; index < result.positions.size(); ++index) {
        result.positions[index] = glm::vec3{
            static_cast<float>(points[index * 4 + 0]),
            static_cast<float>(points[index * 4 + 1]),
            static_cast<float>(points[index * 4 + 2])};
    }
    return result;
}

} // namespace

HeadlessRigRuntime::HeadlessRigRuntime(
    viewer_core::AuthoringDocument& document,
    HeadlessMeshStore& meshes,
    exec::Backend backend)
    : document_(document)
    , meshes_(meshes)
    , backend_(backend)
    , solver_(backend)
    , packed_joints_(orlrig::kJointOrlType, orlrig::kJointStride)
{
}

bool HeadlessRigRuntime::set_error(
    std::string* error, std::string message) const
{
    if (error != nullptr) {
        *error = std::move(message);
    }
    return false;
}

bool HeadlessRigRuntime::sync_meshes(std::string* error) {
    const auto revision = document_.scene().revision();
    if (revision == synced_scene_revision_ && synced_scene_revision_ != 0) {
        return true;
    }

    for (const auto& mesh : document_.scene().meshes()) {
        if (mesh.vertex_count == 0) {
            continue;
        }
        if (!meshes_.contains(mesh.name)) {
            continue;
        }
    }

    for (const auto& mesh_id : meshes_.mesh_ids()) {
        if (document_.scene().find_mesh(mesh_id) == nullptr) {
            meshes_.remove_mesh(mesh_id);
            mesh_states_.erase(mesh_id);
        }
    }
    synced_scene_revision_ = revision;
    return true;
}

bool HeadlessRigRuntime::solve_constraints(std::string* error) {
    if (!document_.apply_controller_inputs(error)) {
        return false;
    }

    const auto compiled = orlrig::compile_hierarchy_plan(
        document_.components());
    if (!compiled) {
        return set_error(error, compiled.errors.empty()
            ? "Unable to compile the headless solver hierarchy"
            : compiled.errors.front());
    }
    if (const auto status = solver_.set_hierarchy_plan(*compiled.plan);
        !status)
    {
        return set_error(error, runner_error(status));
    }

    bool solved = true;
    document_.components().for_each([&](const orlrig::Component& component) {
        if (!solved || component.kind != orlrig::ComponentKind::Constraint) {
            return;
        }
        const auto* constraint = document_.components().constraint(component.id);
        if (constraint == nullptr || !constraint->bound
            || constraint->type != "ik_two_bone")
        {
            return;
        }
        const auto* target = document_.components().locator(constraint->target);
        const auto* pole = document_.components().locator(constraint->pole);
        if (target == nullptr || pole == nullptr) {
            solved = set_error(error, "Headless IK constraint is missing a locator");
            return;
        }
        const auto status = solver_.evaluate_two_bone(
            document_.components(), constraint->root, constraint->mid,
            constraint->end, *target, *pole);
        if (!status) {
            solved = set_error(error, runner_error(status));
        }
    });
    return solved;
}

bool HeadlessRigRuntime::build_csr(
    const std::string& mesh_id, MeshEvalState& state,
    std::size_t vertex_count, const orlrig::MeshData* rest,
    std::string* error)
{
    if (state.csr != nullptr
        && state.geometry_revision == meshes_.geometry_revision(mesh_id))
    {
        return true;
    }
    state.csr = std::make_unique<exec::MeshCsrCompute>(backend_);
    if (backend_ == exec::Backend::Cuda) {
        const auto indices = meshes_.device_indices(mesh_id, error);
        if (!indices.has_value()
            || !state.csr->build_device(
                indices->device_ptr, indices->bytes,
                static_cast<std::int64_t>(vertex_count)))
        {
            return set_error(error, state.csr->errors().empty()
                ? "Unable to build headless CUDA mesh CSR"
                : state.csr->errors().front());
        }
        return true;
    }
    if (rest == nullptr
        || !state.csr->build(rest->indices,
            static_cast<std::int64_t>(vertex_count)))
    {
        return set_error(error, state.csr->errors().empty()
            ? "Unable to build headless mesh CSR"
            : state.csr->errors().front());
    }
    return true;
}

bool HeadlessRigRuntime::ensure_weights(
    const std::string& mesh_id, MeshEvalState& state,
    std::size_t vertex_count, const orlrig::MeshData* rest,
    std::string* error)
{
    if (state.weights.weights.count()
        == vertex_count
            * static_cast<std::size_t>(std::max<std::int64_t>(
                state.weights.weight_cnt, 1)))
    {
        return true;
    }
    if (!build_csr(mesh_id, state, vertex_count, rest, error)) {
        return false;
    }

    orlrig::AutoWeightRunner weights("heat", backend_);
    const auto joints = document_.components().packed_joints();
    orlrig::RunnerStatus status;
    if (backend_ == exec::Backend::Cuda) {
        const auto positions = meshes_.device_rest_positions(mesh_id, error);
        if (!positions.has_value()) {
            return false;
        }
        orlrig::AutoWeightRunner::PublishedCsr published;
        published.offsets_device = state.csr->offsets_device();
        published.neighbors_device = state.csr->neighbors_device();
        status = weights.run_device(*positions, vertex_count,
            joints, nullptr, state.weights, 2.0, &published);
    } else {
        if (rest == nullptr) {
            return set_error(error, "Headless mesh geometry is unavailable");
        }
        orlrig::MeshCsrData csr;
        fill_csr_data(*state.csr, csr);
        status = weights.run(*rest, joints, &csr, state.weights, 2.0);
    }
    if (!status) {
        return set_error(error, runner_error(status));
    }
    return true;
}

bool HeadlessRigRuntime::evaluate_deformers(std::string* error) {
    const auto joints = document_.components().packed_joints();
    bool evaluated = true;
    document_.components().for_each([&](const orlrig::Component& component) {
        if (!evaluated || component.kind != orlrig::ComponentKind::Deformer) {
            return;
        }
        auto* deformer = document_.components().deformer(component.id);
        if (deformer == nullptr) {
            return;
        }
        std::string mesh_id = deformer->mesh_name;
        if (mesh_id.empty() && !document_.scene().meshes().empty()) {
            mesh_id = document_.scene().meshes().front().name;
        }
        if (mesh_id.empty()) {
            evaluated = set_error(error, "Headless deformer has no mesh");
            return;
        }
        std::optional<orlrig::MeshData> rest;
        const orlrig::MeshData* rest_ptr = nullptr;
        if (backend_ == exec::Backend::Cpu) {
            rest = meshes_.rest_geometry(mesh_id, true, error);
            if (!rest.has_value()) {
                evaluated = false;
                return;
            }
            rest_ptr = &*rest;
        }
        const auto vertex_count = meshes_.vertex_count(mesh_id);
        const auto* metadata = meshes_.metadata(mesh_id);
        if (vertex_count == 0 || metadata == nullptr) {
            evaluated = set_error(error, "Headless mesh geometry is unavailable");
            return;
        }

        auto& state = mesh_states_[mesh_id];
        if (state.lbs == nullptr
            || state.geometry_revision != meshes_.geometry_revision(mesh_id))
        {
            state.lbs = std::make_unique<orlrig::LbsRunner>(backend_);
            state.bound = false;
            state.geometry_revision = meshes_.geometry_revision(mesh_id);
            state.weights = {};
        }
        if (!ensure_weights(mesh_id, state, vertex_count, rest_ptr, error)) {
            evaluated = false;
            return;
        }

        orlrig::RunnerStatus status;
        if (!state.bound) {
            if (backend_ == exec::Backend::Cuda) {
                status = state.lbs->capture_bind_device(
                    *deformer, vertex_count, metadata->model, joints);
            } else {
                status = state.lbs->capture_bind(*deformer, *rest, joints);
            }
            if (!status) {
                evaluated = set_error(error, runner_error(status));
                return;
            }
            state.bound = true;
        }

        if (backend_ == exec::Backend::Cuda) {
            const auto positions = meshes_.device_rest_positions(mesh_id, error);
            if (!positions.has_value()) {
                evaluated = false;
                return;
            }
            if (!packed_joints_.resize(joints.size())) {
                evaluated = set_error(error, "Unable to pack headless LBS joints");
                return;
            }
            if (!joints.empty()) {
                std::memcpy(packed_joints_.data(), joints.data(),
                    joints.size() * orlrig::kJointStride);
            }
            packed_joints_.mark_modified();
            status = state.lbs->evaluate_device_from_positions(
                *deformer, state.weights, *positions, packed_joints_);
            state.evaluated_on_device = static_cast<bool>(status);
        } else {
            status = state.lbs->evaluate(
                *deformer, state.weights, joints, false);
            state.evaluated_on_device = false;
        }
        if (!status) {
            evaluated = set_error(error, runner_error(status));
            return;
        }

        if (backend_ == exec::Backend::Cpu) {
            const auto posed = positions_from_point_buffer(
                state.lbs->output_positions(), *rest);
            viewer_core::EvaluatedPositionSource source;
            source.host = &posed;
            if (!meshes_.write_evaluated_positions(mesh_id, source, error)) {
                evaluated = false;
            }
        }
    });
    return evaluated;
}

bool HeadlessRigRuntime::evaluate(std::string* error) {
    if (!sync_meshes(error) || !solve_constraints(error)
        || !evaluate_deformers(error))
    {
        return false;
    }
    return true;
}

bool HeadlessRigRuntime::materialize_evaluated_positions(
    std::string_view mesh_id, std::string* error)
{
    const auto found = mesh_states_.find(std::string{mesh_id});
    if (found == mesh_states_.end() || found->second.lbs == nullptr) {
        return set_error(error, "Headless mesh has not been evaluated");
    }
    auto& state = found->second;
    if (state.evaluated_on_device) {
        const auto status = state.lbs->readback();
        if (!status) {
            return set_error(error, runner_error(status));
        }
        ++deformer_readback_count_;
        state.evaluated_on_device = false;
    }
    const auto* metadata = meshes_.metadata(mesh_id);
    if (metadata == nullptr) {
        return set_error(error, "Headless mesh geometry is unavailable");
    }
    orlrig::MeshData rest;
    rest.model = metadata->model;
    const auto posed = positions_from_point_buffer(
        state.lbs->output_positions(), rest);
    viewer_core::EvaluatedPositionSource source;
    source.host = &posed;
    return meshes_.write_evaluated_positions(mesh_id, source, error);
}

} // namespace ORL::viewer_headless
