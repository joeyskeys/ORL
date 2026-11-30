#include "stage_transaction.hpp"

#include "deformer_execution_plan.hpp"

#include <algorithm>
#include <functional>
#include <utility>

namespace orlrig
{
namespace
{

bool set_error(std::string* error, std::string message)
{
    if (error != nullptr && error->empty()) {
        *error = std::move(message);
    }
    return false;
}

bool semantic_is_joints(std::string_view semantic)
{
    return semantic == "joints"
        || semantic == "posed_joints"
        || semantic == "computed_joints";
}

bool binding_is_computed_joints(std::string_view binding)
{
    return binding == kComputedJointsBinding
        || binding == "computed_joints"
        || binding == "joints";
}

bool semantic_is_weights(std::string_view semantic)
{
    return semantic == "weights" || semantic == "weight_buffer";
}

bool semantic_is_inverse_binds(std::string_view semantic)
{
    return semantic == "inverse_binds";
}

bool semantic_is_bind_positions(std::string_view semantic)
{
    return semantic == "bind_positions"
        || semantic == "positions"
        || semantic == "rest_positions";
}

std::string channel_key(
    const orlgraph::StableId& id,
    const std::string& binding,
    const std::string& semantic)
{
    if (!binding.empty()) {
        return binding;
    }
    if (!semantic.empty()) {
        return semantic;
    }
    return id.value;
}

std::size_t element_stride(const orlgraph::LogicalType& type)
{
    const auto* element = type.kind == orlgraph::LogicalTypeKind::Buffer
        ? type.element.get() : &type;
    if (element == nullptr) {
        return 0;
    }
    switch (element->kind) {
    case orlgraph::LogicalTypeKind::Bool:
    case orlgraph::LogicalTypeKind::Int64:
    case orlgraph::LogicalTypeKind::Float64:
        return sizeof(std::int64_t);
    case orlgraph::LogicalTypeKind::Vector:
    case orlgraph::LogicalTypeKind::Point:
    case orlgraph::LogicalTypeKind::Normal:
    case orlgraph::LogicalTypeKind::Vec4:
    case orlgraph::LogicalTypeKind::Quaternion:
        return sizeof(double) * 4;
    case orlgraph::LogicalTypeKind::Matrix:
        return kMatrixStride;
    case orlgraph::LogicalTypeKind::Struct:
        if (element->name == "Joint") {
            return kJointStride;
        }
        if (element->name == "Weight") {
            return kWeightStride;
        }
        if (element->name == "Locator") {
            return kLocatorStride;
        }
        if (element->name == "SolverContext") {
            return kSolverContextStride;
        }
        return 0;
    default:
        return 0;
    }
}

ChannelIdentityScheme identity_for_domain(const orlgraph::Domain& domain)
{
    switch (domain.kind) {
    case orlgraph::DomainKind::Joint:
        return ChannelIdentityScheme::PackedIndex;
    case orlgraph::DomainKind::Vertex:
    case orlgraph::DomainKind::Edge:
    case orlgraph::DomainKind::Face:
        return ChannelIdentityScheme::MeshLocal;
    default:
        return ChannelIdentityScheme::None;
    }
}

bool compatible_descriptor(
    const StageChannelDescriptor& left,
    const StageChannelDescriptor& right)
{
    return left.logical_type == right.logical_type
        && left.domain == right.domain
        && left.shape == right.shape
        && (left.semantic.empty() || right.semantic.empty()
            || left.semantic == right.semantic)
        && (left.coordinate_space.empty()
            || right.coordinate_space.empty()
            || left.coordinate_space == right.coordinate_space);
}

bool compatible_request(
    const StageChannelDescriptor& channel,
    const orlgraph::LogicalType& type,
    const orlgraph::Domain& domain,
    const orlgraph::Shape& shape,
    std::string_view semantic,
    std::string_view coordinate_space)
{
    return channel.logical_type == type
        && channel.domain == domain
        && channel.shape == shape
        && (channel.semantic.empty() || semantic.empty()
            || channel.semantic == semantic)
        && (channel.coordinate_space.empty()
            || coordinate_space.empty()
            || channel.coordinate_space == coordinate_space);
}

void add_unique_channel(
    std::vector<StageTransactionChannel>* channels,
    StageTransactionChannel channel)
{
    if (channels == nullptr) {
        return;
    }
    const auto found = std::find_if(
        channels->begin(), channels->end(),
        [&channel](const StageTransactionChannel& existing) {
            return existing.channel_id == channel.channel_id;
        });
    if (found == channels->end()) {
        channels->push_back(std::move(channel));
        return;
    }
    if (found->consumer_parameter.empty()
        && !channel.consumer_parameter.empty())
    {
        found->consumer_parameter = std::move(channel.consumer_parameter);
    }
    found->required = found->required || channel.required;
}

void add_unique_asset(
    std::vector<StageTransactionAsset>* assets,
    StageTransactionAsset asset)
{
    if (assets == nullptr) {
        return;
    }
    const auto found = std::find_if(
        assets->begin(), assets->end(),
        [&asset](const StageTransactionAsset& existing) {
            return existing.channel_id == asset.channel_id;
        });
    if (found == assets->end()) {
        assets->push_back(std::move(asset));
        return;
    }
    if (found->consumer_parameter.empty()
        && !asset.consumer_parameter.empty())
    {
        found->consumer_parameter = std::move(asset.consumer_parameter);
    }
}

bool producer_available(
    const StageChannelRegistry* available,
    const orlgraph::StableId& id)
{
    if (available == nullptr) {
        return id.value == kComputedJointsBinding
            || id.value == "stage.rig.computed_locators"
            || id.value == "stage.rig.solver_context"
            || id.value == kSceneJointsBinding;
    }
    return available->contains(id);
}

std::size_t fingerprint_plan(const StageTransactionPlan& plan)
{
    std::size_t value = 0;
    const auto mix = [&value](std::size_t part) {
        value ^= part + 0x9e3779b97f4a7c15ull + (value << 6) + (value >> 2);
    };
    mix(static_cast<std::size_t>(plan.producer_stage));
    mix(static_cast<std::size_t>(plan.consumer_stage));
    for (const auto& channel : plan.channels) {
        mix(std::hash<std::string>{}(channel.channel_id.value));
        mix(std::hash<std::string>{}(channel.consumer_parameter));
        mix(channel.required ? 1u : 0u);
    }
    for (const auto& asset : plan.assets) {
        mix(std::hash<std::string>{}(asset.channel_id.value));
        mix(std::hash<std::string>{}(asset.consumer_parameter));
    }
    return value;
}

} // namespace

bool StageChannelRegistry::set_error(
    std::string* error, std::string message) const
{
    return ::orlrig::set_error(error, std::move(message));
}

void StageChannelRegistry::seed_builtins()
{
    register_channel(make_computed_joints_channel());
    register_channel(make_computed_locators_channel());
    register_channel(make_solver_context_channel());
    register_channel(make_scene_joints_asset_channel());
}

void StageChannelRegistry::reset_to_builtins()
{
    const auto frame_revision = coordinate_frame_revision_;
    channels_.clear();
    index_by_id_.clear();
    schema_revision_ = 0;
    publish_generation_ = 0;
    seed_builtins();
    coordinate_frame_revision_ = frame_revision;
}

void StageChannelRegistry::set_coordinate_frame_revision(
    std::uint64_t revision)
{
    if (revision == 0 || coordinate_frame_revision_ == revision) {
        return;
    }
    coordinate_frame_revision_ = revision;
    clear_transaction_channels();
}

bool StageChannelRegistry::register_channel(
    StageChannelDescriptor descriptor, std::string* error)
{
    if (descriptor.id.value.empty()) {
        return set_error(error, "Stage channel id is empty");
    }
    if (contains(descriptor.id)) {
        return set_error(error,
            "Stage channel already registered: " + descriptor.id.value);
    }
    StageChannelState state;
    state.descriptor = std::move(descriptor);
    state.coordinate_frame_revision = coordinate_frame_revision_;
    index_by_id_[state.descriptor.id.value] = channels_.size();
    channels_.push_back(std::move(state));
    ++schema_revision_;
    return true;
}

bool StageChannelRegistry::register_graph_outputs(
    const orlgraph::GraphModule& solver_graph,
    std::string* error)
{
    for (const auto& [id, output] : solver_graph.outputs()) {
        StageChannelDescriptor descriptor;
        descriptor.id = orlgraph::StableId{
            channel_key(id, output.binding, output.semantic)};
        descriptor.name = output.name;
        descriptor.role = ChannelRole::Transaction;
        descriptor.producer_stage = orlgraph::GraphStage::Solver;
        descriptor.consumer_stages = orlgraph::GraphStageMask::Deformer;
        descriptor.logical_type = output.type;
        descriptor.element_stride = element_stride(output.type);
        descriptor.domain = output.domain;
        descriptor.shape = output.shape;
        descriptor.semantic = output.semantic;
        descriptor.coordinate_space = output.coordinate_space;
        descriptor.identity_scheme = identity_for_domain(output.domain);
        descriptor.access = orlgraph::AccessMode::Read;
        descriptor.residency = ChannelResidency::Dual;
        descriptor.ownership = ChannelOwnership::BorrowedFromProducer;
        descriptor.lifetime = ChannelLifetime::Frame;

        if (const auto* existing = find_descriptor(descriptor.id);
            existing != nullptr)
        {
            if (!compatible_descriptor(*existing, descriptor)) {
                return set_error(error,
                    "Solver output conflicts with stage channel '"
                    + descriptor.id.value + "'");
            }
            continue;
        }
        if (!register_channel(std::move(descriptor), error)) {
            return false;
        }
    }
    return true;
}

bool StageChannelRegistry::contains(const orlgraph::StableId& id) const
{
    return index_by_id_.find(id.value) != index_by_id_.end();
}

const StageChannelDescriptor* StageChannelRegistry::find_descriptor(
    const orlgraph::StableId& id) const
{
    const auto* state = find(id);
    return state == nullptr ? nullptr : &state->descriptor;
}

const StageChannelState* StageChannelRegistry::find(
    const orlgraph::StableId& id) const
{
    const auto found = index_by_id_.find(id.value);
    if (found == index_by_id_.end() || found->second >= channels_.size()) {
        return nullptr;
    }
    return &channels_[found->second];
}

StageChannelState* StageChannelRegistry::find_mutable(
    const orlgraph::StableId& id)
{
    const auto found = index_by_id_.find(id.value);
    if (found == index_by_id_.end() || found->second >= channels_.size()) {
        return nullptr;
    }
    return &channels_[found->second];
}

const StageChannelState* StageChannelRegistry::find_by_semantic(
    std::string_view semantic) const
{
    if (semantic.empty()) {
        return nullptr;
    }
    for (const auto& channel : channels_) {
        if (channel.descriptor.semantic == semantic) {
            return &channel;
        }
    }
    return nullptr;
}

const StageChannelState* StageChannelRegistry::find_by_binding_or_semantic(
    std::string_view key) const
{
    if (key.empty()) {
        return nullptr;
    }
    if (const auto* by_id = find(orlgraph::StableId{std::string{key}})) {
        return by_id;
    }
    return find_by_semantic(key);
}

bool StageChannelRegistry::publish(
    const orlgraph::StableId& id,
    StageChannelPublish value,
    std::string* error)
{
    auto* state = find_mutable(id);
    if (state == nullptr) {
        return set_error(error,
            "Unknown stage channel: " + id.value);
    }
    if (value.coordinate_frame_revision != 0
        && value.coordinate_frame_revision != coordinate_frame_revision_)
    {
        return set_error(error,
            "Stage channel publication belongs to an obsolete coordinate "
            "frame revision");
    }
    state->host_buffer = value.host_buffer;
    state->device_view = std::move(value.device_view);
    state->element_count = value.element_count;
    state->int_value = value.int_value;
    state->float_value = value.float_value;
    state->dirty_ranges = std::move(value.dirty_ranges);
    state->sync_token = value.sync_token;
    if (state->element_count == 0 && state->host_buffer != nullptr) {
        state->element_count = state->host_buffer->count();
    }
    if (state->element_count == 0
        && (state->int_value.has_value() || state->float_value.has_value()))
    {
        state->element_count = 1;
    }
    state->revision = value.revision == 0
        ? ++publish_generation_
        : value.revision;
    state->coordinate_frame_revision = coordinate_frame_revision_;
    state->published = state->host_buffer != nullptr
        || state->device_view.has_value()
        || state->int_value.has_value()
        || state->float_value.has_value();
    return true;
}

bool StageChannelRegistry::publish_device(
    const orlgraph::StableId& id,
    std::optional<ORL::exec::DeviceBufferView> view,
    std::size_t element_count,
    std::string* error)
{
    StageChannelPublish value;
    value.device_view = std::move(view);
    value.element_count = element_count;
    if (auto* state = find_mutable(id); state != nullptr) {
        value.host_buffer = state->host_buffer;
    }
    return publish(id, std::move(value), error);
}

bool StageChannelRegistry::clear(const orlgraph::StableId& id)
{
    auto* state = find_mutable(id);
    if (state == nullptr) {
        return false;
    }
    state->device_view.reset();
    state->int_value.reset();
    state->float_value.reset();
    state->dirty_ranges.clear();
    state->sync_token = 0;
    if (state->descriptor.role == ChannelRole::Transaction) {
        // Keep scene-owned host pointers for assets; transaction host
        // pointers are frame-local and cleared with the publish state.
        if (state->descriptor.ownership
            != ChannelOwnership::SceneOwned)
        {
            state->host_buffer = nullptr;
        }
    }
    state->element_count = state->host_buffer == nullptr
        ? 0 : state->host_buffer->count();
    state->published = state->host_buffer != nullptr;
    state->revision = ++publish_generation_;
    state->coordinate_frame_revision = coordinate_frame_revision_;
    return true;
}

void StageChannelRegistry::clear_transaction_channels()
{
    for (auto& channel : channels_) {
        if (channel.descriptor.role != ChannelRole::Transaction
            && channel.descriptor.lifetime != ChannelLifetime::Frame)
        {
            continue;
        }
        channel.device_view.reset();
        channel.dirty_ranges.clear();
        channel.sync_token = 0;
        channel.int_value.reset();
        channel.float_value.reset();
        if (channel.descriptor.ownership != ChannelOwnership::SceneOwned) {
            channel.host_buffer = nullptr;
            channel.element_count = 0;
            channel.published = false;
        } else {
            channel.element_count = channel.host_buffer == nullptr
                ? 0 : channel.host_buffer->count();
            channel.published = channel.host_buffer != nullptr;
        }
        channel.revision = ++publish_generation_;
        channel.coordinate_frame_revision = coordinate_frame_revision_;
    }
}

std::optional<ORL::exec::DeviceBufferView>
StageChannelRegistry::device_view(const orlgraph::StableId& id) const
{
    const auto* state = find(id);
    return state == nullptr ? std::nullopt : state->device_view;
}

std::optional<double> StageChannelRegistry::float_value(
    const orlgraph::StableId& id) const
{
    const auto* state = find(id);
    return state == nullptr ? std::nullopt : state->float_value;
}

std::optional<std::int64_t> StageChannelRegistry::int_value(
    const orlgraph::StableId& id) const
{
    const auto* state = find(id);
    return state == nullptr ? std::nullopt : state->int_value;
}

std::size_t StageChannelRegistry::element_count(
    const orlgraph::StableId& id) const
{
    const auto* state = find(id);
    return state == nullptr ? 0 : state->element_count;
}

ORL::exec::OrlBuffer* StageChannelRegistry::host_buffer(
    const orlgraph::StableId& id)
{
    auto* state = find_mutable(id);
    return state == nullptr ? nullptr : state->host_buffer;
}

bool StageTransactionPlan::requires_channel(
    const orlgraph::StableId& id) const
{
    return channel(id) != nullptr;
}

const StageTransactionChannel* StageTransactionPlan::channel(
    const orlgraph::StableId& id) const
{
    const auto found = std::find_if(
        channels.begin(), channels.end(),
        [&id](const StageTransactionChannel& value) {
            return value.channel_id == id;
        });
    return found == channels.end() ? nullptr : &*found;
}

StageChannelDescriptor make_computed_joints_channel()
{
    StageChannelDescriptor channel;
    channel.id = orlgraph::StableId{std::string{kComputedJointsBinding}};
    channel.name = "Computed Joints";
    channel.role = ChannelRole::Transaction;
    channel.producer_stage = orlgraph::GraphStage::Solver;
    channel.consumer_stages = orlgraph::GraphStageMask::Deformer;
    channel.logical_type = orlgraph::LogicalType::buffer(
        orlgraph::LogicalType::struct_type("Joint"));
    channel.element_stride = kJointStride;
    channel.domain = orlgraph::Domain::joint();
    channel.shape = orlgraph::Shape::one("joint_count");
    channel.semantic = "joints";
    channel.coordinate_space = "world";
    channel.identity_scheme = ChannelIdentityScheme::PackedIndex;
    channel.access = orlgraph::AccessMode::Read;
    channel.residency = ChannelResidency::Dual;
    channel.ownership = ChannelOwnership::BorrowedFromProducer;
    channel.lifetime = ChannelLifetime::Frame;
    return channel;
}

StageChannelDescriptor make_computed_locators_channel()
{
    StageChannelDescriptor channel;
    channel.id = orlgraph::StableId{"stage.rig.computed_locators"};
    channel.name = "Computed Locators";
    channel.role = ChannelRole::Transaction;
    channel.producer_stage = orlgraph::GraphStage::Solver;
    channel.consumer_stages = orlgraph::GraphStageMask::Deformer;
    channel.logical_type = orlgraph::LogicalType::buffer(
        orlgraph::LogicalType::struct_type("Locator"));
    channel.element_stride = kLocatorStride;
    channel.domain = orlgraph::Domain::rig();
    channel.shape = orlgraph::Shape::one("locator_count");
    channel.semantic = "locators";
    channel.coordinate_space = "world";
    channel.identity_scheme = ChannelIdentityScheme::PackedIndex;
    channel.access = orlgraph::AccessMode::Read;
    channel.residency = ChannelResidency::Dual;
    channel.ownership = ChannelOwnership::BorrowedFromProducer;
    channel.lifetime = ChannelLifetime::Frame;
    return channel;
}

StageChannelDescriptor make_solver_context_channel()
{
    StageChannelDescriptor channel;
    channel.id = orlgraph::StableId{"stage.rig.solver_context"};
    channel.name = "Solver Context";
    channel.role = ChannelRole::Transaction;
    channel.producer_stage = orlgraph::GraphStage::Solver;
    channel.consumer_stages = orlgraph::GraphStageMask::Deformer;
    channel.logical_type =
        orlgraph::LogicalType::struct_type("SolverContext");
    channel.element_stride = kSolverContextStride;
    channel.domain = orlgraph::Domain::rig();
    channel.shape = orlgraph::Shape::scalar();
    channel.semantic = "solver_context";
    channel.coordinate_space = "none";
    channel.identity_scheme = ChannelIdentityScheme::None;
    channel.access = orlgraph::AccessMode::Read;
    channel.residency = ChannelResidency::Dual;
    channel.ownership = ChannelOwnership::BorrowedFromProducer;
    channel.lifetime = ChannelLifetime::Frame;
    return channel;
}

StageChannelDescriptor make_scene_joints_asset_channel()
{
    StageChannelDescriptor channel;
    channel.id = orlgraph::StableId{std::string{kSceneJointsBinding}};
    channel.name = "Scene Joints";
    channel.role = ChannelRole::Asset;
    channel.producer_stage = orlgraph::GraphStage::Solver;
    channel.consumer_stages = orlgraph::GraphStageMask::All;
    channel.logical_type = orlgraph::LogicalType::buffer(
        orlgraph::LogicalType::struct_type("Joint"));
    channel.element_stride = kJointStride;
    channel.domain = orlgraph::Domain::joint();
    channel.shape = orlgraph::Shape::one("joint_count");
    channel.semantic = "joints";
    channel.coordinate_space = "world";
    channel.identity_scheme = ChannelIdentityScheme::PackedIndex;
    channel.access = orlgraph::AccessMode::ReadWrite;
    channel.residency = ChannelResidency::Dual;
    channel.ownership = ChannelOwnership::SceneOwned;
    channel.lifetime = ChannelLifetime::Project;
    return channel;
}

StageChannelDescriptor make_weights_asset_channel(std::string_view name)
{
    StageChannelDescriptor channel;
    channel.id = orlgraph::StableId{scene_weight_buffer_binding(name)};
    channel.name = "Weights " + std::string{name};
    channel.role = ChannelRole::Asset;
    channel.producer_stage = orlgraph::GraphStage::Deformer;
    channel.consumer_stages = orlgraph::GraphStageMask::Deformer;
    channel.logical_type = orlgraph::LogicalType::buffer(
        orlgraph::LogicalType::struct_type("Weight"));
    channel.element_stride = kWeightStride;
    channel.domain = orlgraph::Domain::vertex();
    channel.shape = orlgraph::Shape::one("weight_count");
    channel.semantic = "weights";
    channel.coordinate_space = "world";
    channel.identity_scheme = ChannelIdentityScheme::PackedIndex;
    channel.access = orlgraph::AccessMode::Read;
    channel.residency = ChannelResidency::Host;
    channel.ownership = ChannelOwnership::SceneOwned;
    channel.lifetime = ChannelLifetime::BindSession;
    return channel;
}

StageChannelDescriptor make_inverse_binds_asset_channel(
    std::string_view name)
{
    StageChannelDescriptor channel;
    channel.id = orlgraph::StableId{scene_inverse_bindings_binding(name)};
    channel.name = "Inverse Binds " + std::string{name};
    channel.role = ChannelRole::Asset;
    channel.producer_stage = orlgraph::GraphStage::Deformer;
    channel.consumer_stages = orlgraph::GraphStageMask::Deformer;
    channel.logical_type = orlgraph::LogicalType::buffer(
        orlgraph::LogicalType::matrix());
    channel.element_stride = kMatrixStride;
    channel.domain = orlgraph::Domain::joint();
    channel.shape = orlgraph::Shape::one("joint_count");
    channel.semantic = "inverse_binds";
    channel.coordinate_space = "joint";
    channel.identity_scheme = ChannelIdentityScheme::PackedIndex;
    channel.access = orlgraph::AccessMode::Read;
    channel.residency = ChannelResidency::Host;
    channel.ownership = ChannelOwnership::SceneOwned;
    channel.lifetime = ChannelLifetime::BindSession;
    return channel;
}

StageChannelDescriptor make_float_transaction_channel(
    std::string_view id,
    std::string_view name,
    std::string_view semantic)
{
    StageChannelDescriptor channel;
    channel.id = orlgraph::StableId{std::string{id}};
    channel.name = std::string{name};
    channel.role = ChannelRole::Transaction;
    channel.producer_stage = orlgraph::GraphStage::Solver;
    channel.consumer_stages = orlgraph::GraphStageMask::Deformer;
    channel.logical_type = orlgraph::LogicalType::float64();
    channel.element_stride = sizeof(double);
    channel.domain = orlgraph::Domain::rig();
    channel.shape = orlgraph::Shape::scalar();
    channel.semantic = std::string{semantic};
    channel.coordinate_space = "none";
    channel.identity_scheme = ChannelIdentityScheme::None;
    channel.access = orlgraph::AccessMode::Read;
    channel.residency = ChannelResidency::Dual;
    channel.ownership = ChannelOwnership::BorrowedFromProducer;
    channel.lifetime = ChannelLifetime::Frame;
    return channel;
}

StageTransactionCompileResult compile_stage_transaction(
    const orlgraph::GraphModule& deformer_graph,
    const orlgraph::NodeRegistry& registry,
    const StageChannelRegistry* available_channels)
{
    StageTransactionCompileResult result;
    StageTransactionPlan plan;
    plan.producer_stage = orlgraph::GraphStage::Solver;
    plan.consumer_stage = orlgraph::GraphStage::Deformer;

    bool needs_computed_joints = false;

    for (const auto& [_, input] : deformer_graph.inputs()) {
        if (binding_is_computed_joints(input.binding)
            || semantic_is_joints(input.semantic)
            || input.id.value == kComputedJointsBinding)
        {
            needs_computed_joints = true;
            if (available_channels != nullptr) {
                const auto* channel = available_channels->find(
                    orlgraph::StableId{
                        std::string{kComputedJointsBinding}});
                if (channel != nullptr
                    && !compatible_request(
                        channel->descriptor, input.type, input.domain,
                        input.shape, input.semantic,
                        input.coordinate_space))
                {
                    result.status = StageTransactionStatus::TypeMismatch;
                    result.errors.push_back(
                        "Deformer input '" + input.name
                        + "' is incompatible with computed joints");
                }
            }
            add_unique_channel(&plan.channels, {
                orlgraph::StableId{std::string{kComputedJointsBinding}},
                input.binding.empty() ? input.name : input.binding,
                input.required});
        } else if (semantic_is_weights(input.semantic)
            || input.binding.find("weights") != std::string::npos)
        {
            add_unique_asset(&plan.assets, {
                orlgraph::StableId{
                    input.binding.empty() ? input.id.value : input.binding},
                input.binding.empty() ? input.name : input.binding});
        } else if (semantic_is_inverse_binds(input.semantic)
            || input.binding.find("inverse_binds") != std::string::npos)
        {
            add_unique_asset(&plan.assets, {
                orlgraph::StableId{
                    input.binding.empty() ? input.id.value : input.binding},
                input.binding.empty() ? input.name : input.binding});
        } else if (semantic_is_bind_positions(input.semantic)
            || input.binding.find("positions") != std::string::npos)
        {
            add_unique_asset(&plan.assets, {
                orlgraph::StableId{
                    input.binding.empty() ? input.id.value : input.binding},
                input.binding.empty() ? input.name : input.binding});
        } else if (available_channels != nullptr) {
            if (const auto* channel =
                    available_channels->find_by_binding_or_semantic(
                        input.binding.empty() ? input.semantic : input.binding);
                channel != nullptr
                && channel->descriptor.role == ChannelRole::Transaction)
            {
                if (!compatible_request(
                        channel->descriptor, input.type, input.domain,
                        input.shape, input.semantic,
                        input.coordinate_space))
                {
                    result.status = StageTransactionStatus::TypeMismatch;
                    result.errors.push_back(
                        "Deformer input '" + input.name
                        + "' is incompatible with stage channel '"
                        + channel->descriptor.id.value + "'");
                    continue;
                }
                add_unique_channel(&plan.channels, {
                    channel->descriptor.id,
                    input.binding.empty() ? input.name : input.binding,
                    input.required});
            }
        }
    }

    for (const auto& [_, resource] : deformer_graph.resources()) {
        if (resource.id.value == "joints"
            || semantic_is_joints(resource.binding)
            || resource.name == "joints")
        {
            needs_computed_joints = true;
            add_unique_channel(&plan.channels, {
                orlgraph::StableId{std::string{kComputedJointsBinding}},
                "joints",
                true});
        } else if (resource.id.value == "weights"
            || semantic_is_weights(resource.binding)
            || resource.name == "weights")
        {
            add_unique_asset(&plan.assets, {
                orlgraph::StableId{"weights"}, "weights"});
        } else if (resource.id.value == "inverse_binds"
            || semantic_is_inverse_binds(resource.binding)
            || resource.name == "inverse_binds")
        {
            add_unique_asset(&plan.assets, {
                orlgraph::StableId{"inverse_binds"}, "inverse_binds"});
        } else if (resource.id.value == "bind_positions"
            || semantic_is_bind_positions(resource.binding)
            || resource.name == "bind_positions")
        {
            add_unique_asset(&plan.assets, {
                orlgraph::StableId{"bind_positions"}, "bind_positions"});
        }
    }

    for (const auto& [node_id, node] : deformer_graph.nodes()) {
        const auto* definition = registry.find(node.definition);
        if (definition == nullptr) {
            continue;
        }
        if (definition->qualified_name == kComputedJointsNodeDefinition
            || definition->operation == "computed_joints")
        {
            needs_computed_joints = true;
            add_unique_channel(&plan.channels, {
                orlgraph::StableId{std::string{kComputedJointsBinding}},
                "joints",
                true});
        }
        if (is_deformer_definition(*definition)) {
            for (const auto& effect : definition->effects) {
                if (effect.resource.value == "joints") {
                    needs_computed_joints = true;
                    add_unique_channel(&plan.channels, {
                        orlgraph::StableId{
                            std::string{kComputedJointsBinding}},
                        "joints",
                        true});
                } else if (effect.resource.value == "weights") {
                    add_unique_asset(&plan.assets, {
                        orlgraph::StableId{"weights"}, "weights"});
                } else if (effect.resource.value == "inverse_binds") {
                    add_unique_asset(&plan.assets, {
                        orlgraph::StableId{"inverse_binds"},
                        "inverse_binds"});
                } else if (effect.resource.value == "bind_positions") {
                    add_unique_asset(&plan.assets, {
                        orlgraph::StableId{"bind_positions"},
                        "bind_positions"});
                }
            }
            for (const auto& port : definition->inputs) {
                if (semantic_is_joints(port.semantic)
                    || port.name == "joints")
                {
                    needs_computed_joints = true;
                    add_unique_channel(&plan.channels, {
                        orlgraph::StableId{
                            std::string{kComputedJointsBinding}},
                        port.name,
                        port.required});
                } else if (available_channels != nullptr) {
                    const auto key = port.semantic.empty()
                        ? port.name : port.semantic;
                    if (const auto* channel =
                            available_channels->find_by_binding_or_semantic(
                                key);
                        channel != nullptr
                        && channel->descriptor.role
                            == ChannelRole::Transaction
                        && channel->descriptor.id.value
                            != kComputedJointsBinding)
                    {
                        if (!compatible_request(
                                channel->descriptor, port.type,
                                port.domain, port.shape, port.semantic,
                                port.coordinate_space))
                        {
                            result.status =
                                StageTransactionStatus::TypeMismatch;
                            result.errors.push_back(
                                "Deformer port '" + port.name
                                + "' is incompatible with stage channel '"
                                + channel->descriptor.id.value + "'");
                            continue;
                        }
                        add_unique_channel(&plan.channels, {
                            channel->descriptor.id,
                            port.name,
                            port.required});
                    }
                }
            }
        }
    }

    // Legacy LBS graphs declare a joints resource and deformer effects, so
    // the default transaction remains joints-only when no custom channels
    // are demanded.
    if (needs_computed_joints && !plan.requires_channel(
            orlgraph::StableId{std::string{kComputedJointsBinding}}))
    {
        add_unique_channel(&plan.channels, {
            orlgraph::StableId{std::string{kComputedJointsBinding}},
            "joints",
            true});
    }

    for (const auto& channel : plan.channels) {
        if (!producer_available(available_channels, channel.channel_id)) {
            result.status = StageTransactionStatus::MissingProducer;
            result.errors.push_back(
                "Stage transaction requires channel '"
                + channel.channel_id.value
                + "' but no producer is registered");
        }
    }

    if (!result.errors.empty()) {
        return result;
    }

    plan.abi_fingerprint = fingerprint_plan(plan);
    result.plan = std::move(plan);
    return result;
}

} // namespace orlrig
