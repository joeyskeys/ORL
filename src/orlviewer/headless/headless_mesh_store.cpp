#include "headless_mesh_store.hpp"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <utility>

#include <glm/gtc/type_ptr.hpp>

#include <glm/geometric.hpp>
#include <glm/gtc/matrix_inverse.hpp>
#include <glm/vec4.hpp>

#include "ORL/frame_glm.h"
#include "orlrig/abi.hpp"

namespace ORL::viewer_headless
{
namespace
{

bool set_store_error(std::string* error, std::string message) {
    if (error != nullptr) {
        *error = std::move(message);
    }
    return false;
}

void mix_hash(std::uint64_t& hash, std::uint64_t value) {
    hash ^= value + 0x9e3779b97f4a7c15ull + (hash << 6) + (hash >> 2);
}

std::uint64_t mesh_content_hash(const orlrig::MeshData& mesh) {
    std::uint64_t hash = 1469598103934665603ull;
    mix_hash(hash, mesh.positions.size());
    mix_hash(hash, mesh.indices.size());
    for (const auto& position : mesh.positions) {
        std::uint32_t bits[3]{};
        std::memcpy(bits, &position.x, sizeof(bits));
        mix_hash(hash, bits[0]);
        mix_hash(hash, bits[1]);
        mix_hash(hash, bits[2]);
    }
    for (const auto index : mesh.indices) {
        mix_hash(hash, index);
    }
    const float* model = glm::value_ptr(mesh.model);
    for (int index = 0; index < 16; ++index) {
        std::uint32_t bits = 0;
        std::memcpy(&bits, model + index, sizeof(bits));
        mix_hash(hash, bits);
    }
    return hash;
}

bool same_mesh_data(const orlrig::MeshData& left, const orlrig::MeshData& right) {
    if (left.positions.size() != right.positions.size()
        || left.indices != right.indices)
    {
        return false;
    }
    for (std::size_t index = 0; index < left.positions.size(); ++index) {
        if (left.positions[index] != right.positions[index]) {
            return false;
        }
    }
    return left.model == right.model;
}

} // namespace

HeadlessMeshStore::MeshRecord::MeshRecord()
    : rest_points(orlrig::kPointOrlType, orlrig::kPointStride)
    , indices("int", sizeof(std::int64_t))
    , evaluated_points(orlrig::kPointOrlType, orlrig::kPointStride)
{
}

HeadlessMeshStore::HeadlessMeshStore()
    : HeadlessMeshStore(HeadlessMeshDevice::Cpu)
{
}

HeadlessMeshStore::HeadlessMeshStore(HeadlessMeshDevice device)
    : device_(device)
{
}

void HeadlessMeshStore::set_preserve_ram_mesh(bool preserve) {
    preserve_ram_mesh_ = preserve;
    if (device_ != HeadlessMeshDevice::Cuda || preserve_ram_mesh_) {
        return;
    }
    for (auto& [_, record] : meshes_) {
        if (!record.device_stale && record.upload_execution.has_value()) {
            release_ram_mesh(record);
        }
    }
}

bool HeadlessMeshStore::ram_mesh_resident(std::string_view mesh_id) const {
    const auto* record = find_record(mesh_id);
    return record != nullptr && record->ram_resident;
}

const HeadlessMeshMetadata* HeadlessMeshStore::metadata(
    std::string_view mesh_id) const
{
    const auto* record = find_record(mesh_id);
    return record == nullptr ? nullptr : &record->metadata;
}

bool HeadlessMeshStore::matches_mesh(
    std::string_view mesh_id, const orlrig::MeshData& mesh) const
{
    const auto* record = find_record(mesh_id);
    if (record == nullptr) {
        return false;
    }
    if (record->ram_resident) {
        return same_mesh_data(record->rest, mesh);
    }
    return record->metadata.vertex_count == mesh.positions.size()
        && record->metadata.index_count == mesh.indices.size()
        && record->metadata.model == mesh.model
        && record->metadata.content_hash == mesh_content_hash(mesh);
}

bool HeadlessMeshStore::set_error(
    std::string* error, std::string message) const
{
    return set_store_error(error, std::move(message));
}

HeadlessMeshStore::MeshRecord* HeadlessMeshStore::find_record(
    std::string_view mesh_id)
{
    const auto found = meshes_.find(std::string{mesh_id});
    return found == meshes_.end() ? nullptr : &found->second;
}

const HeadlessMeshStore::MeshRecord* HeadlessMeshStore::find_record(
    std::string_view mesh_id) const
{
    const auto found = meshes_.find(std::string{mesh_id});
    return found == meshes_.end() ? nullptr : &found->second;
}

bool HeadlessMeshStore::convert_host_layout(
    MeshRecord& record, std::string* error)
{
    if (!record.rest_points.resize(record.rest.positions.size())
        || !record.indices.resize(record.rest.indices.size()))
    {
        return set_error(error, "Unable to allocate headless mesh layout buffers");
    }
    auto* points = static_cast<double*>(record.rest_points.data());
    for (std::size_t index = 0; index < record.rest.positions.size(); ++index) {
        const glm::vec4 world = record.rest.model
            * glm::vec4{record.rest.positions[index], 1.0f};
        points[index * 4 + 0] = world.x;
        points[index * 4 + 1] = world.y;
        points[index * 4 + 2] = world.z;
        points[index * 4 + 3] = 0.0;
    }
    record.rest_points.mark_modified();
    auto* indices = static_cast<std::int64_t*>(record.indices.data());
    for (std::size_t index = 0; index < record.rest.indices.size(); ++index) {
        indices[index] = static_cast<std::int64_t>(record.rest.indices[index]);
    }
    record.indices.mark_modified();
    return true;
}

bool HeadlessMeshStore::set_mesh(
    std::string mesh_id, orlrig::MeshData mesh, std::string* error)
{
    if (mesh_id.empty()) {
        return set_error(error, "Headless mesh ID is empty");
    }
    if (mesh.indices.size() % 3 != 0) {
        return set_error(error, "Headless mesh indices must form triangles");
    }
    for (const auto index : mesh.indices) {
        if (index >= mesh.positions.size()) {
            return set_error(error, "Headless mesh index is out of range");
        }
    }

    auto& record = meshes_[mesh_id];
    record.metadata.vertex_count = mesh.positions.size();
    record.metadata.index_count = mesh.indices.size();
    record.metadata.model = mesh.model;
    record.metadata.content_hash = mesh_content_hash(mesh);
    record.rest = std::move(mesh);
    record.ram_resident = true;
    record.evaluated_valid = false;
    record.device_stale = true;
    record.upload_execution.reset();
    record.upload_program.reset();
    ++record.revision;
    return convert_host_layout(record, error);
}

void HeadlessMeshStore::release_ram_mesh(MeshRecord& record) {
    record.rest.positions.clear();
    record.rest.positions.shrink_to_fit();
    record.rest.indices.clear();
    record.rest.indices.shrink_to_fit();
    record.rest.model = record.metadata.model;
    record.rest_points.release_storage();
    record.indices.release_storage();
    record.ram_resident = false;
}

void HeadlessMeshStore::release_ram_mesh_if_unpreserved(MeshRecord& record) {
    if (device_ == HeadlessMeshDevice::Cuda && !preserve_ram_mesh_
        && !record.device_stale && record.upload_execution.has_value())
    {
        release_ram_mesh(record);
    }
}

bool HeadlessMeshStore::remove_mesh(std::string_view mesh_id) {
    return meshes_.erase(std::string{mesh_id}) != 0;
}

void HeadlessMeshStore::clear() {
    meshes_.clear();
}

bool HeadlessMeshStore::contains(std::string_view mesh_id) const {
    return find_record(mesh_id) != nullptr;
}

std::vector<std::string> HeadlessMeshStore::mesh_ids() const {
    std::vector<std::string> ids;
    ids.reserve(meshes_.size());
    for (const auto& [id, _] : meshes_) {
        ids.push_back(id);
    }
    return ids;
}

bool HeadlessMeshStore::convert_coordinate_frame(
    const Frame& from, const Frame& to, std::string* error)
{
    if (!from.valid() || !to.valid()) {
        return set_error(error, "Cannot convert headless meshes through an invalid frame");
    }
    if (from.same_basis(to)) {
        return true;
    }
    const glm::mat3 linear = frame_linear_matrix_glm(from, to);
    const bool flip_winding = glm::determinant(linear) < 0.0f;
    for (auto& [_, record] : meshes_) {
        // Frame conversion edits RAM geometry. A released GPU mesh is read
        // back first and kept until the next upload, because the device copy
        // is about to become stale.
        if (!record.ram_resident && !restore_ram_mesh(record, error)) {
            return false;
        }
        for (auto& position : record.rest.positions) {
            position = frame_convert_vector(from, to, position);
        }
        if (flip_winding) {
            for (std::size_t index = 0;
                index + 2 < record.rest.indices.size(); index += 3)
            {
                std::swap(record.rest.indices[index + 1],
                    record.rest.indices[index + 2]);
            }
        }
        record.rest.model = frame_convert_matrix(from, to, record.rest.model);
        record.metadata.model = record.rest.model;
        record.metadata.vertex_count = record.rest.positions.size();
        record.metadata.index_count = record.rest.indices.size();
        record.metadata.content_hash = mesh_content_hash(record.rest);
        record.evaluated_valid = false;
        record.device_stale = true;
        record.upload_execution.reset();
        ++record.revision;
        if (!convert_host_layout(record, error)) {
            return false;
        }
    }
    return true;
}

bool HeadlessMeshStore::restore_ram_mesh(
    MeshRecord& record, std::string* error)
{
    if (record.ram_resident) {
        return true;
    }
    if (!readback_uploaded_buffers(record, error)) {
        return false;
    }
    const glm::mat4 inverse_model = glm::inverse(record.metadata.model);
    record.rest.model = record.metadata.model;
    record.rest.positions.resize(record.metadata.vertex_count);
    const auto* points = static_cast<const double*>(record.rest_points.data());
    for (std::size_t index = 0; index < record.rest.positions.size(); ++index) {
        const glm::vec4 world{
            static_cast<float>(points[index * 4 + 0]),
            static_cast<float>(points[index * 4 + 1]),
            static_cast<float>(points[index * 4 + 2]),
            1.0f};
        record.rest.positions[index] = glm::vec3{inverse_model * world};
    }
    record.rest.indices.resize(record.metadata.index_count);
    const auto* indices = static_cast<const std::int64_t*>(record.indices.data());
    for (std::size_t index = 0; index < record.rest.indices.size(); ++index) {
        record.rest.indices[index] =
            static_cast<std::uint32_t>(indices[index]);
    }
    record.ram_resident = true;
    return true;
}

std::optional<orlrig::MeshData> HeadlessMeshStore::rest_geometry(
    std::string_view mesh_id, bool need_indices, std::string* error)
{
    auto* record = find_record(mesh_id);
    if (record == nullptr) {
        set_error(error, "Headless mesh geometry is unavailable");
        return std::nullopt;
    }
    if (!record->ram_resident && !restore_ram_mesh(*record, error)) {
        return std::nullopt;
    }
    orlrig::MeshData result = record->rest;
    if (!need_indices) {
        result.indices.clear();
    }
    release_ram_mesh_if_unpreserved(*record);
    return result;
}

bool HeadlessMeshStore::ensure_device_buffers(
    MeshRecord& record, std::string* error)
{
    if (device_ != HeadlessMeshDevice::Cuda) {
        return set_error(error, "Headless device buffers require the CUDA backend");
    }
    if (!record.device_stale && record.upload_execution.has_value()
        && record.upload_execution->valid())
    {
        return true;
    }
    if (!record.ram_resident && !restore_ram_mesh(record, error)) {
        return false;
    }
    if (record.rest.positions.empty()) {
        return set_error(error, "Headless mesh has no rest positions to upload");
    }
    if (!convert_host_layout(record, error)) {
        return false;
    }

    if (!record.upload_program.has_value() || !record.upload_program->valid()) {
        auto compiled = exec::OrlProgram::Compile(R"orl(
export int headless_mesh_upload(
    point positions[], int indices[], int vertex_count, int index_count)
{
    parallel for (int id = 0; id < vertex_count; id = id + 1) {
        positions[id] = positions[id];
    }
    parallel for (int id = 0; id < index_count; id = id + 1) {
        indices[id] = indices[id];
    }
    return vertex_count;
}
)orl", {
            .entry_function = "headless_mesh_upload",
            .source_name = "orl_headless_mesh_upload",
        });
        if (!compiled.valid()) {
            return set_error(error, compiled.errors().empty()
                ? "Unable to compile headless mesh upload"
                : compiled.errors().front());
        }
        record.upload_program = std::move(compiled);
    }

    auto created = exec::OrlExecution::Create(
        *record.upload_program, exec::Backend::Cuda);
    if (!created.valid()) {
        return set_error(error, created.errors().empty()
            ? "Unable to create headless CUDA upload execution"
            : created.errors().front());
    }
    record.upload_execution = std::move(created);

    const auto launch = static_cast<std::uint32_t>(std::max(
        record.rest_points.count(),
        std::max<std::size_t>(record.indices.count(), 1)));
    if (!record.upload_execution->bind_buffer("positions", record.rest_points)
        || !record.upload_execution->bind_buffer("indices", record.indices)
        || !record.upload_execution->bind_int(
            "vertex_count",
            static_cast<std::int64_t>(record.rest_points.count()))
        || !record.upload_execution->bind_int(
            "index_count",
            static_cast<std::int64_t>(record.indices.count()))
        || !record.upload_execution->evaluate_device(launch)
        || !record.upload_execution->synchronize())
    {
        return set_error(error, record.upload_execution->errors().empty()
            ? "Unable to upload headless mesh buffers"
            : record.upload_execution->errors().front());
    }
    record.device_stale = false;
    ++upload_count_;
    release_ram_mesh_if_unpreserved(record);
    return true;
}

std::optional<exec::DeviceBufferView>
HeadlessMeshStore::device_rest_positions(
    std::string_view mesh_id, std::string* error)
{
    auto* record = find_record(mesh_id);
    if (record == nullptr) {
        set_error(error, "Headless mesh geometry is unavailable");
        return std::nullopt;
    }
    if (!ensure_device_buffers(*record, error)) {
        return std::nullopt;
    }
    auto view = record->upload_execution->device_buffer_view("positions");
    if (!view.has_value()) {
        set_error(error, "Headless mesh position device view is unavailable");
    }
    return view;
}

std::optional<exec::DeviceBufferView> HeadlessMeshStore::device_indices(
    std::string_view mesh_id, std::string* error)
{
    auto* record = find_record(mesh_id);
    if (record == nullptr) {
        set_error(error, "Headless mesh geometry is unavailable");
        return std::nullopt;
    }
    if (!ensure_device_buffers(*record, error)) {
        return std::nullopt;
    }
    auto view = record->upload_execution->device_buffer_view("indices");
    if (!view.has_value()) {
        set_error(error, "Headless mesh index device view is unavailable");
    }
    return view;
}

bool HeadlessMeshStore::readback_uploaded_buffers(
    MeshRecord& record, std::string* error)
{
    if (!record.upload_execution.has_value()) {
        return set_error(error, "Headless CUDA upload execution is unavailable");
    }
    // Host buffers may have been released after upload. Restore their logical
    // size, then download the existing CUDA allocations without uploading the
    // empty host contents back over the device data.
    if (!record.rest_points.resize(record.metadata.vertex_count)
        || !record.indices.resize(record.metadata.index_count))
    {
        return set_error(error, "Unable to restore headless mesh readback buffers");
    }
    record.upload_execution->clear_bindings();
    if (!record.upload_execution->bind_buffer("positions", record.rest_points)
        || !record.upload_execution->bind_buffer("indices", record.indices)
        || (record.metadata.vertex_count != 0
            && !record.upload_execution->download_buffer("positions"))
        || (record.metadata.index_count != 0
            && !record.upload_execution->download_buffer("indices")))
    {
        return set_error(error, record.upload_execution->errors().empty()
            ? "Unable to read back headless CUDA mesh buffers"
            : record.upload_execution->errors().front());
    }
    ++readback_count_;
    return true;
}

bool HeadlessMeshStore::write_evaluated_positions(
    std::string_view mesh_id,
    const viewer_core::EvaluatedPositionSource& source,
    std::string* error)
{
    auto* record = find_record(mesh_id);
    if (record == nullptr) {
        return set_error(error, "Headless mesh geometry is unavailable");
    }
    if (!record->evaluated_points.resize(record->metadata.vertex_count)) {
        return set_error(error, "Unable to allocate evaluated mesh positions");
    }

    if (source.device.has_value() && source.host == nullptr) {
        return set_error(error,
            "Headless evaluated device positions must be read back before they are stored");
    }

    if (source.host == nullptr
        || source.host->positions.size() != record->metadata.vertex_count)
    {
        return set_error(error, "Evaluated host positions do not match the mesh");
    }
    auto* points = static_cast<double*>(record->evaluated_points.data());
    for (std::size_t index = 0; index < source.host->positions.size(); ++index) {
        const auto& position = source.host->positions[index];
        points[index * 4 + 0] = position.x;
        points[index * 4 + 1] = position.y;
        points[index * 4 + 2] = position.z;
        points[index * 4 + 3] = 0.0;
    }
    record->evaluated_points.mark_modified();
    record->evaluated_valid = true;
    return true;
}

std::optional<orlrig::MeshData> HeadlessMeshStore::evaluated_geometry(
    std::string_view mesh_id, std::string* error)
{
    const auto* record = find_record(mesh_id);
    if (record == nullptr || !record->evaluated_valid) {
        set_error(error, "Evaluated mesh geometry is unavailable");
        return std::nullopt;
    }
    orlrig::MeshData result;
    result.model = record->metadata.model;
    if (record->ram_resident) {
        result.indices = record->rest.indices;
    }
    result.positions.resize(record->evaluated_points.count());
    const auto* points = static_cast<const double*>(
        record->evaluated_points.data());
    for (std::size_t index = 0; index < result.positions.size(); ++index) {
        result.positions[index] = glm::vec3{
            static_cast<float>(points[index * 4 + 0]),
            static_cast<float>(points[index * 4 + 1]),
            static_cast<float>(points[index * 4 + 2])};
    }
    return result;
}

std::size_t HeadlessMeshStore::vertex_count(std::string_view mesh_id) const {
    const auto* record = find_record(mesh_id);
    return record == nullptr ? 0 : record->metadata.vertex_count;
}

std::size_t HeadlessMeshStore::index_count(std::string_view mesh_id) const {
    const auto* record = find_record(mesh_id);
    return record == nullptr ? 0 : record->metadata.index_count;
}

std::uint64_t HeadlessMeshStore::geometry_revision(
    std::string_view mesh_id) const
{
    const auto* record = find_record(mesh_id);
    return record == nullptr ? 0 : record->revision;
}

const exec::OrlBuffer* HeadlessMeshStore::host_rest_points(
    std::string_view mesh_id) const
{
    const auto* record = find_record(mesh_id);
    return record == nullptr ? nullptr : &record->rest_points;
}

const exec::OrlBuffer* HeadlessMeshStore::host_indices(
    std::string_view mesh_id) const
{
    const auto* record = find_record(mesh_id);
    return record == nullptr ? nullptr : &record->indices;
}

bool HeadlessMeshStore::download_device_rest_points(
    std::string_view mesh_id, std::vector<double>& points, std::string* error)
{
    auto* record = find_record(mesh_id);
    if (record == nullptr || !ensure_device_buffers(*record, error)) {
        if (record == nullptr) {
            set_error(error, "Headless mesh geometry is unavailable");
        }
        return false;
    }
    if (!readback_uploaded_buffers(*record, error)) {
        return false;
    }
    points.resize(record->rest_points.count() * 4);
    std::memcpy(points.data(), record->rest_points.data(),
        points.size() * sizeof(double));
    release_ram_mesh_if_unpreserved(*record);
    return true;
}

bool HeadlessMeshStore::download_device_indices(
    std::string_view mesh_id, std::vector<std::int64_t>& indices,
    std::string* error)
{
    auto* record = find_record(mesh_id);
    if (record == nullptr || !ensure_device_buffers(*record, error)) {
        if (record == nullptr) {
            set_error(error, "Headless mesh geometry is unavailable");
        }
        return false;
    }
    if (!readback_uploaded_buffers(*record, error)) {
        return false;
    }
    indices.resize(record->indices.count());
    if (!indices.empty()) {
        std::memcpy(indices.data(), record->indices.data(),
            indices.size() * sizeof(std::int64_t));
    }
    release_ram_mesh_if_unpreserved(*record);
    return true;
}

bool HeadlessMeshStore::device_resident(std::string_view mesh_id) const {
    const auto* record = find_record(mesh_id);
    return record != nullptr && !record->device_stale
        && record->upload_execution.has_value();
}

bool cuda_device_available(std::string* error) {
    auto program = exec::OrlProgram::Compile(R"orl(
export int headless_cuda_probe(int value) {
    return value;
}
)orl", {
        .entry_function = "headless_cuda_probe",
        .source_name = "orl_headless_cuda_probe",
    });
    if (!program.valid()) {
        return set_store_error(error, program.errors().empty()
            ? "Unable to compile the CUDA availability probe"
            : program.errors().front());
    }
    auto execution = exec::OrlExecution::Create(program, exec::Backend::Cuda);
    if (!execution.valid()
        || !execution.bind_int("value", 1)
        || !execution.evaluate(1).has_value())
    {
        return set_store_error(error, execution.errors().empty()
            ? "CUDA device is unavailable"
            : execution.errors().front());
    }
    return true;
}

} // namespace ORL::viewer_headless
