#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "orl_exec.hpp"
#include "orlrig/mesh.hpp"

namespace ORL::viewer_core
{

// Host or device source for one evaluated mesh result. A device view is
// borrowed and must stay valid for the duration of the write.
struct EvaluatedPositionSource {
    const orlrig::MeshData* host = nullptr;
    std::optional<exec::DeviceBufferView> device;
};

// Renderer-independent access to mesh geometry. Viewer and headless runtimes
// both resolve mesh IDs through this interface so evaluation code does not
// branch on the run mode.
class MeshGeometryProvider {
public:
    virtual ~MeshGeometryProvider() = default;

    virtual std::optional<orlrig::MeshData> rest_geometry(
        std::string_view mesh_id,
        bool need_indices,
        std::string* error = nullptr) = 0;

    // GPU device only. Positions are ORL points: model-transformed xyz and w=0.
    virtual std::optional<exec::DeviceBufferView> device_rest_positions(
        std::string_view mesh_id,
        std::string* error = nullptr) = 0;

    // GPU device only. Flat triangle indices widened to int64.
    virtual std::optional<exec::DeviceBufferView> device_indices(
        std::string_view mesh_id,
        std::string* error = nullptr) = 0;

    virtual bool write_evaluated_positions(
        std::string_view mesh_id,
        const EvaluatedPositionSource& source,
        std::string* error = nullptr) = 0;

    virtual std::optional<orlrig::MeshData> evaluated_geometry(
        std::string_view mesh_id,
        std::string* error = nullptr) = 0;

    virtual std::size_t vertex_count(std::string_view mesh_id) const = 0;
    virtual std::size_t index_count(std::string_view mesh_id) const = 0;
    virtual std::uint64_t geometry_revision(std::string_view mesh_id) const = 0;
};

} // namespace ORL::viewer_core
