#include "vp/mesh_csr_feature.hpp"

#include <iostream>
#include <span>

#include "asset_mgr/drawable_mgr.h"
#include "orl_exec.hpp"
#include "runtime_config.hpp"

namespace ORL
{

MeshCsrFeature::MeshCsrFeature(vkkk::Scene& scene,
    vkkk::Context* context)
    : scene(scene)
    , gpu_context(context)
    , backend(runtime_config.device == ComputeDevice::Gpu
        ? exec::Backend::Cuda
        : exec::Backend::Cpu)
    , compute(backend)
{
}

void MeshCsrFeature::on_update(ViewerAdapter&, const Rhi::FrameState&) {
    if (scene.drawable_mgr == nullptr) {
        return;
    }
    for (const auto& name : scene.drawable_mgr->mesh_names()) {
        if (csrs.contains(name) || failed.contains(name)) {
            continue;
        }
        const auto* mesh = scene.drawable_mgr->find_mesh(name);
        if (mesh == nullptr || !build(name, *mesh)) {
            failed.insert(name);
        }
    }
}

MeshCsrBuffers MeshCsrFeature::find(const std::string& mesh_name) {
    const auto it = csrs.find(mesh_name);
    if (it == csrs.end()) {
        return {};
    }
    MeshCsrBuffers result;
    result.offsets = &it->second->offsets;
    result.neighbors = &it->second->neighbors;
    if (it->second->device_compute != nullptr) {
        result.offsets_device =
            it->second->device_compute->offsets_device();
        result.neighbors_device =
            it->second->device_compute->neighbors_device();
    } else if (mesh_name == device_mesh) {
        result.offsets_device = compute.offsets_device();
        result.neighbors_device = compute.neighbors_device();
    }
    return result;
}

void MeshCsrFeature::clear() {
    csrs.clear();
    failed.clear();
    device_mesh.clear();
}

bool MeshCsrFeature::prepare_coordinate_frame_switch(std::string* error)
{
    if (!compute.synchronize()) {
        if (error != nullptr) {
            *error = compute.errors().empty()
                ? "Unable to synchronize mesh CSR compute"
                : compute.errors().front();
        }
        return false;
    }
    for (const auto& [_, cached] : csrs) {
        if (cached->device_compute != nullptr
            && !cached->device_compute->synchronize())
        {
            if (error != nullptr) {
                *error = cached->device_compute->errors().empty()
                    ? "Unable to synchronize mesh CSR compute"
                    : cached->device_compute->errors().front();
            }
            return false;
        }
    }
    clear();
    return true;
}

bool MeshCsrFeature::build(const std::string& mesh_name, const vkkk::Mesh& mesh)
{
    if (csrs.contains(mesh_name)) {
        return true;
    }
    if (!mesh.indexed || mesh.vcnt == 0 || mesh.icnt == 0) {
        return false;
    }

    auto cached = std::make_unique<Cached>();
    if (backend == exec::Backend::Cuda && gpu_context != nullptr) {
        vkkk::CudaDeviceBuffer indices{};
        if (gpu_context->mesh_cuda_index_int64_ptr(mesh_name, indices)
            && indices.device_ptr != 0 && indices.bytes != 0)
        {
            cached->device_compute =
                std::make_unique<exec::MeshCsrCompute>(exec::Backend::Cuda);
            if (cached->device_compute->build_device(
                    indices.device_ptr, indices.bytes, mesh.vcnt))
            {
                std::cout << "Mesh CSR: '" << mesh_name << "' "
                    << mesh.vcnt << " verts, device adjacency\n";
                csrs.emplace(mesh_name, std::move(cached));
                return true;
            }
            cached->device_compute.reset();
        }
    }

    const bool restored_for_fallback = mesh.ibuf == nullptr;
    if (restored_for_fallback && gpu_context != nullptr
        && scene.drawable_mgr != nullptr
        && !scene.drawable_mgr->restore_cpu_mesh(gpu_context, mesh_name))
    {
        return false;
    }
    const auto release_fallback_cpu = [&] {
        if (restored_for_fallback && scene.drawable_mgr != nullptr) {
            scene.drawable_mgr->release_cpu_mesh(mesh_name);
        }
    };
    if (mesh.ibuf == nullptr) {
        return false;
    }

    const std::span<const std::uint32_t> indices{
        mesh.ibuf, static_cast<std::size_t>(mesh.icnt) * 3u};
    bool built = false;
    if (backend == exec::Backend::Cuda) {
        // Keep CUDA CSR ownership per mesh. A shared compute object would
        // invalidate the device view published for the previous mesh.
        cached->device_compute =
            std::make_unique<exec::MeshCsrCompute>(exec::Backend::Cuda);
        built = cached->device_compute->build(indices, mesh.vcnt);
        if (!built) {
            std::cerr << "Mesh CSR: CUDA host-index fallback failed\n";
            for (const auto& error : cached->device_compute->errors()) {
                std::cerr << "Mesh CSR: " << error << '\n';
            }
            cached->device_compute.reset();
        }
    } else {
        built = compute.build(indices, mesh.vcnt);
    }
    if (!built && backend == exec::Backend::Cuda) {
        std::cerr << "Mesh CSR: CUDA compute failed, retrying on CPU\n";
        for (const auto& error : compute.errors()) {
            std::cerr << "Mesh CSR: " << error << '\n';
        }
        compute = exec::MeshCsrCompute(exec::Backend::Cpu);
        device_mesh.clear();
        built = compute.build(indices, mesh.vcnt);
    }
    if (!built) {
        release_fallback_cpu();
        for (const auto& error : compute.errors()) {
            std::cerr << "Mesh CSR: " << error << '\n';
        }
        return false;
    }

    auto& result_compute = cached->device_compute != nullptr
        ? *cached->device_compute : compute;
    if (!exec::transfer_host_buffer(
            result_compute.offsets(), cached->offsets)
        || !exec::transfer_host_buffer(
            result_compute.neighbors(), cached->neighbors))
    {
        release_fallback_cpu();
        std::cerr << "Mesh CSR: failed to transfer '" << mesh_name << "'\n";
        return false;
    }
    device_mesh = result_compute.offsets_device().has_value()
        ? mesh_name : std::string{};
    release_fallback_cpu();
    std::cout << "Mesh CSR: '" << mesh_name << "' " << mesh.vcnt
        << " verts, " << cached->neighbors.count()
        << " unique directed edges\n";
    csrs.emplace(mesh_name, std::move(cached));
    return true;
}

} // namespace ORL
