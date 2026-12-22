#include "vkkk_adapter.hpp"

#include <cstring>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "built_in_shader/fixed_color.h"
#include "concepts/mesh.h"
#include "vkkk_adapter_impl.hpp"

namespace ORL::Rhi {
namespace {

constexpr const char* kPipelineName = "orl_rhi_fixed_color";
constexpr const char* kInstanceBlockName = "FixedColorInstanceAttrs";
constexpr const char* kCameraBlockName = "CameraUBO";

FramebufferPixelFormat to_framebuffer_format(vk::Format format) {
    switch (format) {
    case vk::Format::eR8G8B8A8Unorm:
        return FramebufferPixelFormat::rgba8_unorm;
    case vk::Format::eR8G8B8A8Srgb:
        return FramebufferPixelFormat::rgba8_srgb;
    case vk::Format::eB8G8R8A8Unorm:
        return FramebufferPixelFormat::bgra8_unorm;
    case vk::Format::eB8G8R8A8Srgb:
        return FramebufferPixelFormat::bgra8_srgb;
    default:
        return FramebufferPixelFormat::unknown;
    }
}

} // namespace

VkkkAdapter::Impl::~Impl() {
    release_hud();
    if (context != nullptr) {
        try {
            context->wait_idle();
        }
        catch (...) {
            // Destruction must not throw after a partially initialized
            // native context has already reported its failure.
        }
    }
    frame_axis.reset();
    world_grid.reset();
    context.reset();
    window.reset();
}

Status VkkkAdapter::Impl::create_pipeline() {
    vkkk_detail::PipelineDesc desc;
    desc.name = kPipelineName;
    desc.vertex = {vkkk::fixed_color_vert, "orl_rhi_fixed_color_vert"};
    desc.fragment = {vkkk::fixed_color_frag, "orl_rhi_fixed_color_frag"};
    if (!vkkk_detail::create_pipeline(*context, desc)) {
        return Status::failure(
            StatusCode::resource_failure,
            "vkkk could not create the RHI fixed-color pipeline");
    }
    if (!context->resize_pipeline_ssbo(kPipelineName, kInstanceBlockName, 1)
        || !context->alloc_pipeline_ssbo(kPipelineName, kInstanceBlockName))
    {
        return Status::failure(
            StatusCode::resource_failure,
            "vkkk could not allocate the RHI instance buffer");
    }

    camera_ubo.view = glm::mat4{1.0f};
    camera_ubo.proj = glm::mat4{1.0f};
    pipeline_ready = true;
    return Status::success();
}

VkkkAdapter::VkkkAdapter()
    : impl_(std::make_unique<Impl>()) {}

VkkkAdapter::~VkkkAdapter() = default;

VkkkAdapter::VkkkAdapter(VkkkAdapter&&) noexcept = default;

VkkkAdapter& VkkkAdapter::operator=(VkkkAdapter&&) noexcept = default;

Status VkkkAdapter::initialize(const AdapterConfig& config) {
    if (!config.initial_extent.valid()) {
        return Status::failure(
            StatusCode::invalid_argument,
            "vkkk requires a non-zero initial extent");
    }
    if (config.offscreen) {
        return Status::failure(
            StatusCode::unsupported,
            "vkkk RHI adapter currently requires a window surface");
    }

    try {
        impl_->config = config;
#if ORL_USE_QT6
        impl_->window = std::make_unique<VkkkWindow>(
            static_cast<int>(config.initial_extent.width),
            static_cast<int>(config.initial_extent.height),
            config.window_title.c_str());
#else
        impl_->window = std::make_unique<VkkkWindow>(
            static_cast<int>(config.initial_extent.width),
            static_cast<int>(config.initial_extent.height),
            config.window_title.c_str(),
            true);
#endif
        impl_->context = std::make_unique<vkkk::Context>();
        if (!config.shader_cache_directory.empty()) {
            impl_->context->set_shader_cache(
                std::filesystem::path{config.shader_cache_directory},
                config.force_shader_recompile);
        }
        if (!config.pipeline_cache_path.empty()) {
            impl_->context->set_pipeline_cache_path(
                std::filesystem::path{config.pipeline_cache_path},
                config.force_shader_recompile);
        }
        impl_->context->init(
            *impl_->window,
            config.application_name.c_str(),
            VK_MAKE_VERSION(0, 1, 0),
            config.window_title.c_str(),
            vk::ApiVersion13,
            config.validation,
            {},
            {});

        const auto pipeline_status = impl_->create_pipeline();
        if (!pipeline_status) {
            return pipeline_status;
        }
        impl_->caps.framebuffer_capture =
            impl_->context->supports_swapchain_framebuffer_readback();
        impl_->initialized = true;
        return Status::success();
    }
    catch (const std::exception& error) {
        return exception_status(StatusCode::device_failure, error);
    }
}

Capabilities VkkkAdapter::capabilities() const noexcept {
    return impl_->caps;
}

FrameDiagnostics VkkkAdapter::last_frame_diagnostics() const noexcept {
    if (impl_ == nullptr || impl_->context == nullptr) {
        return {};
    }
    auto result = impl_->frame_diagnostics;
    const auto& timing = impl_->context->last_frame_timing();
    result.fence_wait_ms = timing.fence_wait_ms;
    result.acquire_ms = timing.acquire_ms;
    result.image_fence_wait_ms = timing.image_fence_wait_ms;
    result.command_record_ms = timing.command_record_ms;
    result.submit_present_ms = timing.submit_present_ms;
    return result;
}

void VkkkAdapter::poll_events() {
    if (impl_->window != nullptr) {
        impl_->window->poll_events();
    }
}

void VkkkAdapter::wait_events() {
    if (impl_->window != nullptr) {
        impl_->window->wait_events();
    }
}

bool VkkkAdapter::should_close() const {
    return impl_->window == nullptr || impl_->window->should_close();
}

Status VkkkAdapter::set_camera(const CameraState& camera) {
    static_assert(sizeof(glm::mat4) == sizeof(camera.view));
    std::memcpy(&impl_->camera_ubo.view, camera.view.data(), sizeof(glm::mat4));
    std::memcpy(
        &impl_->camera_ubo.proj, camera.projection.data(), sizeof(glm::mat4));
    impl_->camera_mirror.ubo_data = impl_->camera_ubo;
    return Status::success();
}

Status VkkkAdapter::begin_frame(FrameState& frame) {
    if (!impl_->initialized || impl_->context == nullptr) {
        return Status::failure(
            StatusCode::not_initialized,
            "vkkk RHI adapter has not been initialized");
    }
    if (impl_->active_frame.has_value()) {
        return Status::failure(
            StatusCode::invalid_argument,
            "vkkk RHI frame is already active");
    }

    try {
        impl_->frame_diagnostics = {};
        impl_->active_frame.emplace();
        if (!impl_->context->begin_frame(*impl_->active_frame)) {
            impl_->active_frame.reset();
            frame.drawable = false;
            frame.extent = {
                impl_->context->extent().width,
                impl_->context->extent().height};
            return Status::failure(
                StatusCode::drawable_unavailable,
                "vkkk could not acquire a swapchain image");
        }
        frame.serial = impl_->active_frame->serial;
        frame.dt = impl_->active_frame->dt;
        const auto extent = impl_->context->extent();
        frame.extent = {extent.width, extent.height};
        frame.drawable = true;
        return Status::success();
    }
    catch (const std::exception& error) {
        impl_->active_frame.reset();
        return exception_status(StatusCode::device_failure, error);
    }
}

Status VkkkAdapter::resize(Extent2D extent) {
    if (!impl_->initialized || impl_->context == nullptr) {
        return Status::failure(
            StatusCode::not_initialized,
            "vkkk RHI adapter has not been initialized");
    }
    if (!extent.valid()) {
        return Status::failure(
            StatusCode::invalid_argument,
            "vkkk resize requires a non-zero extent");
    }
    if (impl_->active_frame.has_value()) {
        return Status::failure(
            StatusCode::invalid_argument,
            "vkkk resize cannot run during an active frame");
    }

    try {
        impl_->context->recreate_swapchain();
        return Status::success();
    }
    catch (const std::exception& error) {
        return exception_status(StatusCode::device_failure, error);
    }
}

Status VkkkAdapter::upload_indexed_mesh(
    MeshToken& token,
    const IndexedMeshUpload& upload)
{
    if (!impl_->initialized || impl_->context == nullptr) {
        return Status::failure(
            StatusCode::not_initialized,
            "vkkk RHI adapter has not been initialized");
    }
    if (upload.vertex_count == 0
        || upload.vertex_stride != sizeof(float) * 3
        || upload.vertex_bytes.size()
            != static_cast<std::size_t>(upload.vertex_count)
                * upload.vertex_stride
        || upload.indices.empty()
        || upload.indices.size() % 3 != 0)
    {
        return Status::failure(
            StatusCode::invalid_argument,
            "vkkk RHI indexed mesh expects tightly packed float3 vertices "
            "and triangle indices");
    }

    const auto record_id = token ? token.value : impl_->next_mesh_token++;
    const std::string name = "orl_rhi_mesh_" + std::to_string(record_id);
    try {
        vkkk::Mesh mesh({vkkk::VERTEX});
        mesh.load(
            upload.vertex_count,
            reinterpret_cast<const char*>(upload.vertex_bytes.data()),
            static_cast<std::uint32_t>(upload.vertex_bytes.size()),
            static_cast<std::uint32_t>(upload.indices.size() / 3),
            reinterpret_cast<const char*>(upload.indices.data()),
            static_cast<std::uint32_t>(
                upload.indices.size() * sizeof(std::uint32_t)));
        if (!impl_->context->load_mesh(name, mesh)) {
            return Status::failure(
                StatusCode::resource_failure,
                "vkkk rejected the RHI mesh upload");
        }
        token.value = record_id;
        impl_->meshes[record_id] = {
            name,
            static_cast<std::uint32_t>(upload.indices.size())};
        return Status::success();
    }
    catch (const std::exception& error) {
        return exception_status(StatusCode::resource_failure, error);
    }
}

Status VkkkAdapter::draw_indexed(MeshToken mesh, std::uint32_t index_count) {
    if (!impl_->initialized || impl_->context == nullptr) {
        return Status::failure(
            StatusCode::not_initialized,
            "vkkk RHI adapter has not been initialized");
    }
    if (!impl_->active_frame.has_value()) {
        return Status::failure(
            StatusCode::invalid_argument,
            "vkkk draw must be submitted between begin_frame and end_frame");
    }
    const auto found = impl_->meshes.find(mesh.value);
    if (found == impl_->meshes.end()) {
        return Status::failure(
            StatusCode::invalid_argument,
            "vkkk draw referenced an unknown RHI mesh token");
    }
    if (index_count == 0) {
        index_count = found->second.index_count;
    }
    if (index_count == 0 || index_count > found->second.index_count) {
        return Status::failure(
            StatusCode::invalid_argument,
            "vkkk draw index count is outside the uploaded mesh");
    }
    impl_->pending_draws.emplace_back(mesh, index_count);
    return Status::success();
}

Status VkkkAdapter::end_frame(FrameState& frame, bool present) {
    if (!impl_->initialized || impl_->context == nullptr) {
        return Status::failure(
            StatusCode::not_initialized,
            "vkkk RHI adapter has not been initialized");
    }
    if (!impl_->active_frame.has_value()
        || frame.serial != impl_->active_frame->serial)
    {
        return Status::failure(
            StatusCode::invalid_argument,
            "vkkk end_frame does not match the active frame");
    }

    try {
        const auto native_frame = *impl_->active_frame;
        impl_->context->record_frame(
            native_frame,
            [this, present](vk::raii::CommandBuffer& command_buffer,
                            std::uint32_t image_index) {
                const auto& hooks = impl_->pass_hooks;
                for (const auto& command : impl_->picking_commands) {
                    command(command_buffer, image_index);
                }
                if (hooks.before_scene) {
                    hooks.before_scene(command_buffer, image_index);
                }

                const bool has_overlay =
                    hooks.overlay || !impl_->overlay_commands.empty();
                vkkk::PassDesc pass;
                pass.present = present && !has_overlay;
                const auto& clear = impl_->config.clear_color;
                pass.colors[0].clear = {clear[0], clear[1], clear[2], clear[3]};
                impl_->context->begin_pass(
                    command_buffer,
                    image_index,
                    pass);
                if (!impl_->pending_draws.empty()) {
                    impl_->context->sync_ubo(
                        kPipelineName,
                        kCameraBlockName,
                        &impl_->camera_ubo,
                        image_index);
                }
                vkkk::FixedColorInstanceAttrs instance;
                for (const auto& [token, index_count] : impl_->pending_draws) {
                    const auto found = impl_->meshes.find(token.value);
                    if (found == impl_->meshes.end()) {
                        continue;
                    }
                    impl_->context->sync_ssbo(
                        kPipelineName,
                        kInstanceBlockName,
                        &instance,
                        image_index,
                        sizeof(instance));
                    if (impl_->context->bind(
                            *command_buffer,
                            kPipelineName,
                            image_index))
                    {
                        impl_->context->draw(
                            *command_buffer,
                            kPipelineName,
                            found->second.name,
                            1,
                            0,
                            index_count);
                    }
                }
                for (const auto& command : impl_->scene_commands) {
                    command(command_buffer, image_index);
                }
                if (hooks.scene) {
                    hooks.scene(command_buffer, image_index);
                }
                impl_->context->end_pass(
                    command_buffer,
                    image_index,
                    pass);

                if (has_overlay) {
                    vkkk::PassDesc overlay_pass;
                    overlay_pass.colors.front().load = vkkk::PassLoadOp::Load;
                    overlay_pass.depth_index = vkkk::kNoDepth;
                    overlay_pass.present = present;
                    impl_->context->begin_pass(
                        command_buffer,
                        image_index,
                        overlay_pass);
                    for (const auto& command : impl_->overlay_commands) {
                        command(command_buffer, image_index);
                    }
                    if (hooks.overlay) {
                        hooks.overlay(command_buffer, image_index);
                    }
                    impl_->context->end_pass(
                        command_buffer,
                        image_index,
                        overlay_pass);
                }
            });
        impl_->context->end_frame(native_frame);
        impl_->clear_frame_commands();
        impl_->active_frame.reset();
        frame.drawable = false;
        return Status::success();
    }
    catch (const std::exception& error) {
        impl_->clear_frame_commands();
        impl_->active_frame.reset();
        return exception_status(StatusCode::device_failure, error);
    }
}

Status VkkkAdapter::capture_viewport(FramebufferReadback& readback) {
    readback = {};
    if (!impl_->initialized || impl_->context == nullptr) {
        return Status::failure(
            StatusCode::not_initialized,
            "vkkk RHI adapter has not been initialized");
    }
    if (impl_->active_frame.has_value()) {
        return Status::failure(
            StatusCode::invalid_argument,
            "vkkk viewport capture cannot run during an active frame");
    }
    if (!impl_->context->supports_swapchain_framebuffer_readback()) {
        return Status::failure(
            StatusCode::unsupported,
            "vkkk swapchain does not support transfer-source readback");
    }

    try {
        vkkk::Context::FramebufferReadback native_readback;
        if (!impl_->context->read_swapchain_framebuffer(native_readback)) {
            return Status::failure(
                StatusCode::drawable_unavailable,
                "vkkk has no completed swapchain frame to capture");
        }
        readback.extent = {
            native_readback.width, native_readback.height};
        readback.bytes_per_pixel = native_readback.bytes_per_pixel;
        readback.row_pitch = native_readback.row_pitch;
        readback.format = to_framebuffer_format(native_readback.format);
        readback.native_format =
            static_cast<std::uint32_t>(native_readback.format);
        readback.frame_serial = native_readback.frame_serial;
        readback.pixels.resize(native_readback.pixels.size());
        if (!native_readback.pixels.empty()) {
            std::memcpy(
                readback.pixels.data(),
                native_readback.pixels.data(),
                native_readback.pixels.size());
        }
        return Status::success();
    }
    catch (const std::exception& error) {
        return exception_status(StatusCode::resource_failure, error);
    }
}

void VkkkAdapter::wait_idle() noexcept {
    if (impl_ != nullptr && impl_->context != nullptr) {
        try {
            impl_->context->wait_idle();
        }
        catch (...) {
        }
    }
}

Status VkkkAdapter::shutdown() {
    if (!impl_->initialized || impl_->context == nullptr) {
        return Status::failure(
            StatusCode::not_initialized,
            "vkkk RHI adapter has not been initialized");
    }
    if (impl_->shut_down) {
        return Status::success();
    }
    if (impl_->active_frame.has_value()) {
        return Status::failure(
            StatusCode::invalid_argument,
            "vkkk shutdown cannot run during an active frame");
    }

    impl_->shut_down = true;
    impl_->pass_hooks = {};
    try {
        impl_->context->wait_idle();
        impl_->release_hud();
        if (!impl_->config.pipeline_cache_path.empty()
            && !impl_->context->save_pipeline_cache(
                std::filesystem::path{impl_->config.pipeline_cache_path}))
        {
            return Status::failure(
                StatusCode::resource_failure,
                "vkkk could not save the pipeline cache to "
                    + impl_->config.pipeline_cache_path);
        }
        return Status::success();
    }
    catch (const std::exception& error) {
        return exception_status(StatusCode::device_failure, error);
    }
}

VkkkWindow& VkkkNative::window(VkkkAdapter& adapter) {
    if (adapter.impl_->window == nullptr) {
        throw std::logic_error("vkkk RHI adapter has no window before initialize");
    }
    return *adapter.impl_->window;
}

vkkk::Context& VkkkNative::context(VkkkAdapter& adapter) {
    if (adapter.impl_->context == nullptr) {
        throw std::logic_error("vkkk RHI adapter has no context before initialize");
    }
    return *adapter.impl_->context;
}

const vkkk::Context::Frame* VkkkNative::active_frame(const VkkkAdapter& adapter) {
    const auto& frame = adapter.impl_->active_frame;
    return frame.has_value() ? &*frame : nullptr;
}

void VkkkNative::set_pass_hooks(VkkkAdapter& adapter, VkkkPassHooks hooks) {
    adapter.impl_->pass_hooks = std::move(hooks);
}

} // namespace ORL::Rhi
