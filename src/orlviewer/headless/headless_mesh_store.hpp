#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "ORL/frame.h"
#include "mesh_geometry_provider.hpp"
#include "orl_exec.hpp"
#include <glm/mat4x4.hpp>

#include "orlrig/mesh.hpp"

namespace ORL::viewer_headless
{

enum class HeadlessMeshDevice {
    Cpu,
    Cuda,
};

// Rest-mesh metadata kept for the whole session, including after a GPU
// upload releases the RAM geometry copy.
struct HeadlessMeshMetadata {
    std::size_t vertex_count = 0;
    std::size_t index_count = 0;
    glm::mat4 model{1.0f};
    std::uint64_t content_hash = 0;
};

// Headless mesh memory. CPU sessions keep rest geometry in RAM. CUDA
// sessions upload converted buffers and, unless preserve_ram_mesh is set,
// release the RAM copy after that upload. Metadata stays resident either way.
class HeadlessMeshStore final : public viewer_core::MeshGeometryProvider {
public:
    HeadlessMeshStore();
    explicit HeadlessMeshStore(HeadlessMeshDevice device);

    HeadlessMeshDevice device() const { return device_; }
    // GPU sessions only. Default is false: release the RAM mesh after upload.
    void set_preserve_ram_mesh(bool preserve);
    bool preserve_ram_mesh() const { return preserve_ram_mesh_; }
    bool ram_mesh_resident(std::string_view mesh_id) const;
    const HeadlessMeshMetadata* metadata(std::string_view mesh_id) const;
    bool matches_mesh(std::string_view mesh_id, const orlrig::MeshData& mesh) const;

    bool set_mesh(std::string mesh_id, orlrig::MeshData mesh,
        std::string* error = nullptr);
    bool remove_mesh(std::string_view mesh_id);
    void clear();
    bool contains(std::string_view mesh_id) const;
    std::vector<std::string> mesh_ids() const;

    // Converts resident RAM geometry and marks any CUDA copies stale.
    bool convert_coordinate_frame(const Frame& from, const Frame& to,
        std::string* error = nullptr);

    std::optional<orlrig::MeshData> rest_geometry(
        std::string_view mesh_id,
        bool need_indices,
        std::string* error = nullptr) override;
    std::optional<exec::DeviceBufferView> device_rest_positions(
        std::string_view mesh_id,
        std::string* error = nullptr) override;
    std::optional<exec::DeviceBufferView> device_indices(
        std::string_view mesh_id,
        std::string* error = nullptr) override;
    bool write_evaluated_positions(
        std::string_view mesh_id,
        const viewer_core::EvaluatedPositionSource& source,
        std::string* error = nullptr) override;
    std::optional<orlrig::MeshData> evaluated_geometry(
        std::string_view mesh_id,
        std::string* error = nullptr) override;

    std::size_t vertex_count(std::string_view mesh_id) const override;
    std::size_t index_count(std::string_view mesh_id) const override;
    std::uint64_t geometry_revision(std::string_view mesh_id) const override;

    // Host copies of the converted ORL layout. These do not upload.
    const exec::OrlBuffer* host_rest_points(std::string_view mesh_id) const;
    const exec::OrlBuffer* host_indices(std::string_view mesh_id) const;

    bool download_device_rest_points(std::string_view mesh_id,
        std::vector<double>& points, std::string* error = nullptr);
    bool download_device_indices(std::string_view mesh_id,
        std::vector<std::int64_t>& indices, std::string* error = nullptr);

    std::uint64_t upload_count() const { return upload_count_; }
    std::uint64_t readback_count() const { return readback_count_; }
    bool device_resident(std::string_view mesh_id) const;

private:
    struct MeshRecord {
        HeadlessMeshMetadata metadata;
        orlrig::MeshData rest;
        exec::OrlBuffer rest_points;
        exec::OrlBuffer indices;
        exec::OrlBuffer evaluated_points;
        bool ram_resident = false;
        bool evaluated_valid = false;
        bool device_stale = true;
        std::uint64_t revision = 1;
        std::optional<exec::OrlProgram> upload_program;
        std::optional<exec::OrlExecution> upload_execution;

        MeshRecord();
    };

    bool set_error(std::string* error, std::string message) const;
    MeshRecord* find_record(std::string_view mesh_id);
    const MeshRecord* find_record(std::string_view mesh_id) const;
    bool convert_host_layout(MeshRecord& record, std::string* error);
    bool ensure_device_buffers(MeshRecord& record, std::string* error);
    bool readback_uploaded_buffers(MeshRecord& record, std::string* error);
    bool restore_ram_mesh(MeshRecord& record, std::string* error);
    void release_ram_mesh(MeshRecord& record);
    void release_ram_mesh_if_unpreserved(MeshRecord& record);

    HeadlessMeshDevice device_;
    bool preserve_ram_mesh_ = false;
    std::unordered_map<std::string, MeshRecord> meshes_;
    std::uint64_t upload_count_ = 0;
    std::uint64_t readback_count_ = 0;
};

bool cuda_device_available(std::string* error = nullptr);

} // namespace ORL::viewer_headless
