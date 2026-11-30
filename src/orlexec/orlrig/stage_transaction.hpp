#pragma once

#include "abi.hpp"
#include "graph_resources.hpp"

#include "../orl_exec.hpp"
#include "graph_ir.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace orlrig
{

enum class ChannelRole : std::uint8_t {
    Transaction,
    Asset,
    Scratch,
};

enum class ChannelOwnership : std::uint8_t {
    BorrowedFromProducer,
    RegistryOwned,
    SceneOwned,
};

enum class ChannelLifetime : std::uint8_t {
    Frame,
    BindSession,
    Project,
};

enum class ChannelResidency : std::uint8_t {
    Host,
    Device,
    Dual,
};

enum class ChannelIdentityScheme : std::uint8_t {
    None,
    PackedIndex,
    StableComponentId,
    MeshLocal,
};

struct StageChannelDescriptor {
    orlgraph::StableId id;
    std::string name;
    ChannelRole role = ChannelRole::Transaction;
    orlgraph::GraphStage producer_stage = orlgraph::GraphStage::Solver;
    orlgraph::GraphStageMask consumer_stages = orlgraph::GraphStageMask::Deformer;
    orlgraph::LogicalType logical_type;
    std::size_t element_stride = 0;
    orlgraph::Domain domain = orlgraph::Domain::rig();
    orlgraph::Shape shape = orlgraph::Shape::scalar();
    std::string semantic;
    std::string coordinate_space;
    ChannelIdentityScheme identity_scheme = ChannelIdentityScheme::None;
    orlgraph::AccessMode access = orlgraph::AccessMode::Read;
    ChannelResidency residency = ChannelResidency::Dual;
    ChannelOwnership ownership = ChannelOwnership::BorrowedFromProducer;
    ChannelLifetime lifetime = ChannelLifetime::Frame;
    std::uint32_t abi_version = 1;
};

struct StageChannelPublish {
    std::optional<ORL::exec::DeviceBufferView> device_view;
    ORL::exec::OrlBuffer* host_buffer = nullptr;
    std::size_t element_count = 0;
    std::optional<std::int64_t> int_value;
    std::optional<double> float_value;
    std::vector<ORL::exec::PackedBufferRange> dirty_ranges;
    std::uint64_t sync_token = 0;
    // Zero means the registry assigns the next revision.
    std::uint64_t revision = 0;
    // Zero means the publication belongs to the registry's current frame.
    std::uint64_t coordinate_frame_revision = 0;
};

struct StageChannelState {
    StageChannelDescriptor descriptor;
    ORL::exec::OrlBuffer* host_buffer = nullptr;
    std::optional<ORL::exec::DeviceBufferView> device_view;
    std::size_t element_count = 0;
    std::optional<std::int64_t> int_value;
    std::optional<double> float_value;
    std::vector<ORL::exec::PackedBufferRange> dirty_ranges;
    std::uint64_t sync_token = 0;
    std::uint64_t revision = 0;
    std::uint64_t coordinate_frame_revision = 1;
    bool published = false;
};

class StageChannelRegistry {
public:
    void seed_builtins();
    void reset_to_builtins();
    void set_coordinate_frame_revision(std::uint64_t revision);
    std::uint64_t coordinate_frame_revision() const {
        return coordinate_frame_revision_;
    }
    bool register_channel(StageChannelDescriptor descriptor,
        std::string* error = nullptr);
    // Register solver graph outputs as transaction schemas. This is setup
    // metadata only; it does not publish a frame value.
    bool register_graph_outputs(const orlgraph::GraphModule& solver_graph,
        std::string* error = nullptr);
    bool contains(const orlgraph::StableId& id) const;
    const StageChannelDescriptor* find_descriptor(
        const orlgraph::StableId& id) const;
    const StageChannelState* find(const orlgraph::StableId& id) const;
    StageChannelState* find_mutable(const orlgraph::StableId& id);
    const StageChannelState* find_by_semantic(
        std::string_view semantic) const;
    const StageChannelState* find_by_binding_or_semantic(
        std::string_view key) const;

    bool publish(const orlgraph::StableId& id,
        StageChannelPublish value,
        std::string* error = nullptr);
    bool publish_device(const orlgraph::StableId& id,
        std::optional<ORL::exec::DeviceBufferView> view,
        std::size_t element_count,
        std::string* error = nullptr);
    bool clear(const orlgraph::StableId& id);
    void clear_transaction_channels();

    std::optional<ORL::exec::DeviceBufferView> device_view(
        const orlgraph::StableId& id) const;
    std::optional<double> float_value(
        const orlgraph::StableId& id) const;
    std::optional<std::int64_t> int_value(
        const orlgraph::StableId& id) const;
    std::size_t element_count(const orlgraph::StableId& id) const;
    ORL::exec::OrlBuffer* host_buffer(const orlgraph::StableId& id);

    const std::vector<StageChannelState>& channels() const {
        return channels_;
    }
    std::size_t schema_revision() const { return schema_revision_; }

private:
    bool set_error(std::string* error, std::string message) const;

    std::vector<StageChannelState> channels_;
    std::unordered_map<std::string, std::size_t> index_by_id_;
    std::size_t schema_revision_ = 0;
    std::uint64_t publish_generation_ = 0;
    std::uint64_t coordinate_frame_revision_ = 1;
};

struct StageTransactionChannel {
    orlgraph::StableId channel_id;
    std::string consumer_parameter;
    bool required = true;
};

struct StageTransactionAsset {
    orlgraph::StableId channel_id;
    std::string consumer_parameter;
};

struct StageTransactionPlan {
    orlgraph::GraphStage producer_stage = orlgraph::GraphStage::Solver;
    orlgraph::GraphStage consumer_stage = orlgraph::GraphStage::Deformer;
    std::vector<StageTransactionChannel> channels;
    std::vector<StageTransactionAsset> assets;
    std::size_t abi_fingerprint = 0;

    bool requires_channel(const orlgraph::StableId& id) const;
    const StageTransactionChannel* channel(
        const orlgraph::StableId& id) const;
};

struct StageTransactionFrame {
    std::size_t plan_revision = 0;
    std::vector<StageChannelState> channel_states;
};

enum class StageTransactionStatus {
    Success,
    InvalidGraph,
    MissingProducer,
    TypeMismatch,
};

struct StageTransactionCompileResult {
    StageTransactionStatus status = StageTransactionStatus::Success;
    std::optional<StageTransactionPlan> plan;
    std::vector<std::string> errors;

    explicit operator bool() const {
        return status == StageTransactionStatus::Success
            && plan.has_value() && errors.empty();
    }
};

StageChannelDescriptor make_computed_joints_channel();
StageChannelDescriptor make_computed_locators_channel();
StageChannelDescriptor make_solver_context_channel();
StageChannelDescriptor make_scene_joints_asset_channel();
StageChannelDescriptor make_weights_asset_channel(std::string_view name);
StageChannelDescriptor make_inverse_binds_asset_channel(
    std::string_view name);
StageChannelDescriptor make_float_transaction_channel(
    std::string_view id,
    std::string_view name,
    std::string_view semantic);

// Compiles the solver->deformer transaction from deformer-graph demand.
// When available_channels is null, only built-in seed ids are considered
// satisfiable producers.
StageTransactionCompileResult compile_stage_transaction(
    const orlgraph::GraphModule& deformer_graph,
    const orlgraph::NodeRegistry& registry,
    const StageChannelRegistry* available_channels = nullptr);

} // namespace orlrig
