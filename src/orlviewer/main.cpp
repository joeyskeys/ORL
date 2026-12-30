#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <glm/geometric.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "ORL/frame.h"

#include "asset_mgr/drawable_mgr.h"
#include "asset_mgr/scene.h"
#include "camera_navigator.hpp"
#include "component_manager.hpp"
#include "concepts/camera.h"
#include "control_map.hpp"
#include "headless/headless_session.hpp"
#include "viewer_mesh_geometry_provider.hpp"
#include "live/live_control.hpp"
#include "selection.hpp"
#include "scene_graph_context.hpp"
#include "scene_mesh_batches.hpp"
#include "orlrig/graph_resources.hpp"
#include "orlviewer/rhi/selected_adapter.hpp"
#include "orlviewer/rhi/vkkk_native.hpp"
#if ORL_USE_QT6
#include <QApplication>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFile>
#include <QFileInfo>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QStyleFactory>
#include <QVBoxLayout>
#include <QWidget>
#include "qt/node_color_theme.hpp"
#include "qt/hierarchy_outliner.hpp"
#include "qt/node_graph_editor.hpp"
#include "qt/property_editor.hpp"
#if ORL_HAS_EMBEDDED_PYTHON
#include "qt/script_editor_window.hpp"
#endif
#endif
#include "ops/camera_switch_op.hpp"
#include "ops/clear_scene_op.hpp"
#include "ops/create_ik_op.hpp"
#include "ops/create_joint_op.hpp"
#include "ops/create_locator_op.hpp"
#include "ops/cycle_controller_curve_op.hpp"
#include "ops/delete_op.hpp"
#include "ops/display_mode_switch.hpp"
#include "ops/load_model_op.hpp"
#include "usd/usd_mesh_store.hpp"
#include "ops/mirror_op.hpp"
#include "ops/move_op.hpp"
#include "ops/rotate_op.hpp"
#include "ops/scale_op.hpp"
#include "ops/select_op.hpp"
#include "ops/toggle_controller_attachment_op.hpp"
#if ORL_HAS_EMBEDDED_PYTHON
#include "python/embedded_python.hpp"
#endif
#include "runtime_config.hpp"
#include "viewer_config.hpp"
#include "vp/auto_weight_feature.hpp"
#include "vp/controller_feature.hpp"
#include "vp/deformer_feature.hpp"
#include "vp/solver_feature.hpp"
#include "vp/joint_feature.hpp"
#include "vp/joint_picking_feature.hpp"
#include "vp/mesh_csr_feature.hpp"
#include "vp/mesh_picking_feature.hpp"
#include "vp/pick_timing.hpp"
#include "vp/ortho_grid_feature.hpp"
#include "vp/reference_features.hpp"
#include "vp/rig_picking_feature.hpp"
#include "vp/runtime_hud_feature.hpp"
#include "vp/scene_mesh_feature.hpp"
#include "vp/transform_guide_feature.hpp"
#include "vp/viewport_host.hpp"

namespace {

constexpr std::uint32_t kViewportWidth = 1200;
constexpr std::uint32_t kViewportHeight = 800;
constexpr const char* kQtThemeName = "dark";

// Semantic directions encoded by ORL::Frame, expressed in a shared world:
// +X right, +Y up, +Z in (toward the viewer), matching frame_gl / OpenGL / Maya.
glm::vec3 direction_from_frame_axis(std::uint32_t dir) {
    switch (dir) {
    case ORL::Frame::dir_right:
        return {1.0f, 0.0f, 0.0f};
    case ORL::Frame::dir_left:
        return {-1.0f, 0.0f, 0.0f};
    case ORL::Frame::dir_up:
        return {0.0f, 1.0f, 0.0f};
    case ORL::Frame::dir_down:
        return {0.0f, -1.0f, 0.0f};
    case ORL::Frame::dir_in:
        return {0.0f, 0.0f, 1.0f};
    case ORL::Frame::dir_out:
        return {0.0f, 0.0f, -1.0f};
    default:
        return {0.0f, 0.0f, 0.0f};
    }
}

struct ViewportFrame {
    std::array<glm::vec3, 3> axes{};
    glm::vec3 camera_pos{0.0f};
    glm::vec3 camera_front{0.0f, 0.0f, -1.0f};
    glm::vec3 camera_up{0.0f, 1.0f, 0.0f};
    bool right_handed = true;
};

ViewportFrame make_viewport_frame(const ORL::Frame& frame) {
    // Handedness is measured in the shared semantic space (right/up/in).
    // The viewport itself uses the Frame's local XYZ, so the gizmo axes stay
    // +X/+Y/+Z of that Frame and the camera sits in its +++ octant. Embedding
    // dir_out as (0,0,-1) *and* moving the camera to that flipped octant
    // cancels, so a left-handed Frame still looks right-handed on screen.
    const glm::vec3 semantic_x = direction_from_frame_axis(ORL::Frame::get_axis_x_index(frame.flag));
    const glm::vec3 semantic_y = direction_from_frame_axis(ORL::Frame::get_axis_y_index(frame.flag));
    const glm::vec3 semantic_z = direction_from_frame_axis(ORL::Frame::get_axis_z_index(frame.flag));

    ViewportFrame viewport_frame;
    viewport_frame.axes = {
        glm::vec3{1.0f, 0.0f, 0.0f},
        glm::vec3{0.0f, 1.0f, 0.0f},
        glm::vec3{0.0f, 0.0f, 1.0f},
    };
    viewport_frame.right_handed = glm::dot(glm::cross(semantic_x, semantic_y), semantic_z) > 0.0f;
    viewport_frame.camera_pos = glm::vec3{3.0f, 3.0f, 3.0f};
    viewport_frame.camera_front = glm::normalize(-viewport_frame.camera_pos);
    viewport_frame.camera_up = glm::vec3{0.0f, 1.0f, 0.0f};
    return viewport_frame;
}

ORL::Rhi::FrameAxisSetup make_frame_axis_setup(const ViewportFrame& viewport_frame,
    const std::filesystem::path& font_path)
{
    ORL::Rhi::FrameAxisSetup setup;
    for (std::size_t axis = 0; axis < setup.axes.size(); ++axis) {
        setup.axes[axis] = ORL::to_rhi(viewport_frame.axes[axis]);
    }
    setup.labels = {"x", "y", "z"};
    setup.font_path = font_path.string();
    return setup;
}

ORL::Rhi::CameraState make_camera_state(const vkkk::Camera& camera) {
    ORL::Rhi::CameraState state;
    static_assert(sizeof(state.view) == sizeof(camera.ubo_data.view));
    std::memcpy(state.view.data(), &camera.ubo_data.view, sizeof(state.view));
    std::memcpy(
        state.projection.data(), &camera.ubo_data.proj, sizeof(state.projection));
    return state;
}

struct StartupOptions {
    bool force_recompile = false;
    bool live_control = false; // The network listener is always opt-in.
    bool embedded_python = false;
    std::uint16_t live_control_port = 0;
    std::string live_control_token;
    std::filesystem::path live_control_file;
    std::filesystem::path embedded_python_script;
};

struct FrameTimingSample {
    double whole_frame_ms = 0.0;
    double frame_interval_ms = 0.0;
    double rhi_phase_ms = 0.0;
    double scene_input_refresh_ms = 0.0;
    double node_graph_refresh_ms = 0.0;
    double hierarchy_refresh_ms = 0.0;
    double property_refresh_ms = 0.0;
    double begin_frame_ms = 0.0;
    double viewport_update_ms = 0.0;
    double end_frame_ms = 0.0;
    ORL::Rhi::FrameDiagnostics rhi;
    ORL::SolverFeature::Diagnostics solver;
};

class FrameTimingReporter {
public:
    void record(const FrameTimingSample& sample) {
        ++frame_count_;
        whole_frame_total_ms_ += sample.whole_frame_ms;
        frame_interval_total_ms_ += sample.frame_interval_ms;
        rhi_phase_total_ms_ += sample.rhi_phase_ms;
        scene_input_refresh_total_ms_ += sample.scene_input_refresh_ms;
        node_graph_refresh_total_ms_ += sample.node_graph_refresh_ms;
        hierarchy_refresh_total_ms_ += sample.hierarchy_refresh_ms;
        property_refresh_total_ms_ += sample.property_refresh_ms;
        begin_frame_total_ms_ += sample.begin_frame_ms;
        viewport_update_total_ms_ += sample.viewport_update_ms;
        end_frame_total_ms_ += sample.end_frame_ms;
        whole_frame_max_ms_ =
            std::max(whole_frame_max_ms_, sample.whole_frame_ms);
        rhi_phase_max_ms_ =
            std::max(rhi_phase_max_ms_, sample.rhi_phase_ms);
        last_frame_ms_ = sample.whole_frame_ms;

        fence_wait_total_ms_ += sample.rhi.fence_wait_ms;
        acquire_total_ms_ += sample.rhi.acquire_ms;
        image_fence_wait_total_ms_ += sample.rhi.image_fence_wait_ms;
        command_record_total_ms_ += sample.rhi.command_record_ms;
        submit_present_total_ms_ += sample.rhi.submit_present_ms;
        joint_device_upload_total_ms_ +=
            sample.rhi.joint_device_upload_ms;
        joint_device_upload_calls_ += sample.rhi.joint_device_upload_calls;
        joint_device_upload_bytes_ += sample.rhi.joint_device_upload_bytes;
        controller_draw_calls_ += sample.rhi.controller_draw_calls;
        controller_ssbo_upload_calls_ +=
            sample.rhi.controller_ssbo_upload_calls;
        controller_ssbo_upload_bytes_ +=
            sample.rhi.controller_ssbo_upload_bytes;

        solver_graph_update_total_ms_ += sample.solver.graph_update_ms;
        solver_plan_rebuilds_ += sample.solver.graph.plan_rebuilt ? 1 : 0;
        solver_fused_frames_ += sample.solver.graph.fused_execution ? 1 : 0;
        solver_full_evaluation_frames_ +=
            sample.solver.graph.full_evaluation ? 1 : 0;
        solver_segments_ += sample.solver.graph.segment_count;
        solver_evaluated_segments_ +=
            sample.solver.graph.evaluated_segments;
        solver_skipped_segments_ += sample.solver.graph.skipped_segments;
        solver_dispatch_regions_ +=
            sample.solver.graph.dispatch_region_count;
        solver_clean_fast_paths_ +=
            sample.solver.graph.clean_fast_path ? 1 : 0;
        solver_dirty_joints_ += sample.solver.graph.dirty_joint_count;
        solver_dirty_controllers_ +=
            sample.solver.graph.dirty_controller_count;
        solver_dirty_locators_ +=
            sample.solver.graph.dirty_locator_count;
        solver_orl_upload_total_ms_ += sample.solver.graph.orl_upload_ms;
        solver_orl_kernel_total_ms_ += sample.solver.graph.orl_kernel_ms;
        solver_orl_download_total_ms_ += sample.solver.graph.orl_download_ms;
        solver_orl_total_ms_ += sample.solver.graph.orl_total_ms;
        solver_orl_upload_calls_ += sample.solver.graph.orl_upload_calls;
        solver_orl_upload_bytes_ += sample.solver.graph.orl_upload_bytes;
        solver_orl_download_calls_ +=
            sample.solver.graph.orl_download_calls;
        solver_orl_download_bytes_ +=
            sample.solver.graph.orl_download_bytes;

        if (frame_count_ < kReportFrameCount) {
            return;
        }

        const auto flags = std::cout.flags();
        const auto precision = std::cout.precision();
        const double frame_count =
            static_cast<double>(frame_count_);
        const auto average = [frame_count](double value) {
            return value / frame_count;
        };
        std::cout << std::fixed << std::setprecision(2)
                  << "Viewer frame timing (" << frame_count_
                  << " frames): last=" << last_frame_ms_
                  << " ms, whole_avg=" << average(whole_frame_total_ms_)
                  << " ms, whole_max=" << whole_frame_max_ms_
                  << " ms, frame_interval_avg="
                  << average(frame_interval_total_ms_)
                  << " ms, paced_fps="
                  << (1000.0 / average(frame_interval_total_ms_))
                  << ", rhi_phase_avg=" << average(rhi_phase_total_ms_)
                  << " ms, rhi_phase_max=" << rhi_phase_max_ms_
                  << " ms, fps="
                  << (1000.0 / average(whole_frame_total_ms_))
                  << '\n'
                  << "  phases_avg_ms: scene_inputs="
                  << average(scene_input_refresh_total_ms_)
                  << ", node_graph=" << average(node_graph_refresh_total_ms_)
                  << ", hierarchy=" << average(hierarchy_refresh_total_ms_)
                  << ", property=" << average(property_refresh_total_ms_)
                  << ", begin_frame=" << average(begin_frame_total_ms_)
                  << ", viewport_update="
                  << average(viewport_update_total_ms_)
                  << ", end_frame=" << average(end_frame_total_ms_)
                  << '\n'
                  << "  vkkk_avg_ms: fence_wait="
                  << average(fence_wait_total_ms_)
                  << ", acquire=" << average(acquire_total_ms_)
                  << ", image_fence_wait="
                  << average(image_fence_wait_total_ms_)
                  << ", command_record="
                  << average(command_record_total_ms_)
                  << ", submit_present="
                  << average(submit_present_total_ms_)
                  << '\n'
                  << "  transfers: joint_cuda="
                  << average(joint_device_upload_total_ms_)
                  << " ms (calls_avg="
                  << average(static_cast<double>(
                      joint_device_upload_calls_))
                  << ", bytes_avg="
                  << average(static_cast<double>(
                      joint_device_upload_bytes_))
                  << "), controller_draws_avg="
                  << average(static_cast<double>(controller_draw_calls_))
                  << ", controller_ssbo_uploads_avg="
                  << average(static_cast<double>(
                      controller_ssbo_upload_calls_))
                  << " (bytes_avg="
                  << average(static_cast<double>(
                      controller_ssbo_upload_bytes_))
                  << ")"
                  << '\n'
                  << "  solver: graph_update_avg="
                  << average(solver_graph_update_total_ms_)
                  << " ms, plan_rebuilds=" << solver_plan_rebuilds_
                  << ", clean_fast_paths=" << solver_clean_fast_paths_
                  << ", fused_frames=" << solver_fused_frames_
                  << ", full_eval_frames="
                  << solver_full_evaluation_frames_
                  << ", segments=" << solver_segments_
                  << " (evaluated=" << solver_evaluated_segments_
                  << ", skipped=" << solver_skipped_segments_
                  << "), dispatch_regions="
                  << solver_dispatch_regions_
                  << ", dirty_inputs=(joints=" << solver_dirty_joints_
                  << ", controllers=" << solver_dirty_controllers_
                  << ", locators=" << solver_dirty_locators_ << ")\n"
                  << "  orl_avg_ms: total="
                  << average(solver_orl_total_ms_)
                  << ", upload=" << average(solver_orl_upload_total_ms_)
                  << ", kernel=" << average(solver_orl_kernel_total_ms_)
                  << ", download="
                  << average(solver_orl_download_total_ms_)
                  << " (upload_calls=" << solver_orl_upload_calls_
                  << ", upload_bytes=" << solver_orl_upload_bytes_
                  << ", download_calls="
                  << solver_orl_download_calls_
                  << ", download_bytes=" << solver_orl_download_bytes_
                  << ")\n";
        std::cout.flags(flags);
        std::cout.precision(precision);

        frame_count_ = 0;
        whole_frame_total_ms_ = 0.0;
        frame_interval_total_ms_ = 0.0;
        rhi_phase_total_ms_ = 0.0;
        scene_input_refresh_total_ms_ = 0.0;
        node_graph_refresh_total_ms_ = 0.0;
        hierarchy_refresh_total_ms_ = 0.0;
        property_refresh_total_ms_ = 0.0;
        begin_frame_total_ms_ = 0.0;
        viewport_update_total_ms_ = 0.0;
        end_frame_total_ms_ = 0.0;
        whole_frame_max_ms_ = 0.0;
        rhi_phase_max_ms_ = 0.0;
        last_frame_ms_ = 0.0;
        fence_wait_total_ms_ = 0.0;
        acquire_total_ms_ = 0.0;
        image_fence_wait_total_ms_ = 0.0;
        command_record_total_ms_ = 0.0;
        submit_present_total_ms_ = 0.0;
        joint_device_upload_total_ms_ = 0.0;
        joint_device_upload_calls_ = 0;
        joint_device_upload_bytes_ = 0;
        controller_draw_calls_ = 0;
        controller_ssbo_upload_calls_ = 0;
        controller_ssbo_upload_bytes_ = 0;
        solver_graph_update_total_ms_ = 0.0;
        solver_plan_rebuilds_ = 0;
        solver_fused_frames_ = 0;
        solver_full_evaluation_frames_ = 0;
        solver_segments_ = 0;
        solver_evaluated_segments_ = 0;
        solver_skipped_segments_ = 0;
        solver_dispatch_regions_ = 0;
        solver_clean_fast_paths_ = 0;
        solver_dirty_joints_ = 0;
        solver_dirty_controllers_ = 0;
        solver_dirty_locators_ = 0;
        solver_orl_upload_total_ms_ = 0.0;
        solver_orl_kernel_total_ms_ = 0.0;
        solver_orl_download_total_ms_ = 0.0;
        solver_orl_total_ms_ = 0.0;
        solver_orl_upload_calls_ = 0;
        solver_orl_upload_bytes_ = 0;
        solver_orl_download_calls_ = 0;
        solver_orl_download_bytes_ = 0;
    }

private:
    static constexpr std::uint32_t kReportFrameCount = 30;
    std::uint32_t frame_count_ = 0;
    double whole_frame_total_ms_ = 0.0;
    double frame_interval_total_ms_ = 0.0;
    double rhi_phase_total_ms_ = 0.0;
    double scene_input_refresh_total_ms_ = 0.0;
    double node_graph_refresh_total_ms_ = 0.0;
    double hierarchy_refresh_total_ms_ = 0.0;
    double property_refresh_total_ms_ = 0.0;
    double begin_frame_total_ms_ = 0.0;
    double viewport_update_total_ms_ = 0.0;
    double end_frame_total_ms_ = 0.0;
    double whole_frame_max_ms_ = 0.0;
    double rhi_phase_max_ms_ = 0.0;
    double last_frame_ms_ = 0.0;
    double fence_wait_total_ms_ = 0.0;
    double acquire_total_ms_ = 0.0;
    double image_fence_wait_total_ms_ = 0.0;
    double command_record_total_ms_ = 0.0;
    double submit_present_total_ms_ = 0.0;
    double joint_device_upload_total_ms_ = 0.0;
    std::uint64_t joint_device_upload_calls_ = 0;
    std::uint64_t joint_device_upload_bytes_ = 0;
    std::uint64_t controller_draw_calls_ = 0;
    std::uint64_t controller_ssbo_upload_calls_ = 0;
    std::uint64_t controller_ssbo_upload_bytes_ = 0;
    double solver_graph_update_total_ms_ = 0.0;
    std::uint64_t solver_plan_rebuilds_ = 0;
    std::uint64_t solver_fused_frames_ = 0;
    std::uint64_t solver_full_evaluation_frames_ = 0;
    std::uint64_t solver_segments_ = 0;
    std::uint64_t solver_evaluated_segments_ = 0;
    std::uint64_t solver_skipped_segments_ = 0;
    std::uint64_t solver_dispatch_regions_ = 0;
    std::uint64_t solver_clean_fast_paths_ = 0;
    std::uint64_t solver_dirty_joints_ = 0;
    std::uint64_t solver_dirty_controllers_ = 0;
    std::uint64_t solver_dirty_locators_ = 0;
    double solver_orl_upload_total_ms_ = 0.0;
    double solver_orl_kernel_total_ms_ = 0.0;
    double solver_orl_download_total_ms_ = 0.0;
    double solver_orl_total_ms_ = 0.0;
    std::uint64_t solver_orl_upload_calls_ = 0;
    std::uint64_t solver_orl_upload_bytes_ = 0;
    std::uint64_t solver_orl_download_calls_ = 0;
    std::uint64_t solver_orl_download_bytes_ = 0;
};

StartupOptions parse_startup_options(int argc, char** argv) {
    StartupOptions options;
    for (int index = 1; index < argc; ++index) {
        const std::string_view argument{argv[index]};
        if (argument == "--recompile"
            || argument == "--recompile-shaders")
        {
            options.force_recompile = true;
        } else if (argument == "--live-control") {
            options.live_control = true;
        } else if (argument == "--embedded-python") {
            options.embedded_python = true;
        } else if (argument.starts_with("--python-script=")) {
            options.embedded_python = true;
            options.embedded_python_script = std::filesystem::path(
                argument.substr(
                    std::string_view{"--python-script="}.size()));
        } else if (argument.starts_with("--live-control-port=")) {
            const auto value = argument.substr(
                std::string_view{"--live-control-port="}.size());
            unsigned int port = 0;
            const auto parsed = std::from_chars(
                value.data(), value.data() + value.size(), port);
            if (parsed.ec == std::errc{} && port <= 65535) {
                options.live_control_port =
                    static_cast<std::uint16_t>(port);
            }
        } else if (argument.starts_with("--live-control-token=")) {
            options.live_control_token = std::string(argument.substr(
                std::string_view{"--live-control-token="}.size()));
        } else if (argument.starts_with("--live-control-file=")) {
            options.live_control_file = std::filesystem::path(
                argument.substr(
                    std::string_view{"--live-control-file="}.size()));
        }
    }
    return options;
}

#if ORL_USE_QT6
std::filesystem::path qt_theme_file_path(std::string_view suffix) {
    return std::filesystem::path{ORL_RESOURCE_DIR} / "theme"
        / (std::string{kQtThemeName} + std::string{suffix});
}

void setup_qt_theme(QApplication& application) {
    if (auto* fusion_style = QStyleFactory::create(
            QStringLiteral("Fusion")); fusion_style != nullptr)
    {
        application.setStyle(fusion_style);
    }

    const auto theme_path = qt_theme_file_path(".qss");
    QFile theme_file(QString::fromStdString(theme_path.string()));
    if (!theme_file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        std::cerr << "Failed to load Qt theme: "
                  << theme_path << ": "
                  << theme_file.errorString().toStdString() << '\n';
        return;
    }
    application.setStyleSheet(QString::fromUtf8(theme_file.readAll()));
}

void show_frame_conversion_dialog(
    QWidget* parent, ORL::SceneGraphContext& scene_graph)
{
    QDialog dialog(parent);
    dialog.setWindowTitle(QStringLiteral("Convert Coordinate Frame"));
    dialog.setModal(true);

    auto* layout = new QVBoxLayout(&dialog);
    layout->addWidget(new QLabel(
        QStringLiteral("Choose the coordinate frame for the scene:"),
        &dialog));

    auto* presets = new QListWidget(&dialog);
    presets->addItem(QStringLiteral(
        "OpenGL / Maya (right-handed, +Z in)"));
    presets->addItem(QStringLiteral(
        "DirectX (left-handed, +Z out)"));
    presets->setCurrentRow(
        scene_graph.coordinate_frame().same_basis(ORL::frame_dx) ? 1 : 0);
    layout->addWidget(presets);

    auto* buttons = new QDialogButtonBox(
        QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    layout->addWidget(buttons);

    QObject::connect(buttons, &QDialogButtonBox::rejected,
        &dialog, &QDialog::reject);
    QObject::connect(buttons, &QDialogButtonBox::accepted,
        &dialog, [&dialog, presets, &scene_graph] {
            const auto row = presets->currentRow();
            if (row < 0 || row > 1) {
                QMessageBox::warning(&dialog,
                    QStringLiteral("Convert Coordinate Frame"),
                    QStringLiteral("Select a coordinate-frame preset."));
                return;
            }
            const ORL::Frame target =
                row == 0 ? ORL::frame_gl : ORL::frame_dx;
            if (scene_graph.coordinate_frame().same_basis(target)) {
                dialog.accept();
                return;
            }

            std::string error;
            if (!scene_graph.switch_coordinate_frame(target, &error)) {
                QMessageBox::warning(&dialog,
                    QStringLiteral("Convert Coordinate Frame"),
                    QString::fromStdString(
                        error.empty()
                            ? std::string{"Unable to convert coordinate frame."}
                            : error));
                return;
            }
            dialog.accept();
        });

    dialog.resize(420, 190);
    dialog.exec();
}

#endif

} // namespace

int main(int argc, char** argv) {
    const auto startup = parse_startup_options(argc, argv);
    ORL::ViewerConfig viewer_config;
    if (const auto config_path = ORL::ViewerConfig::user_config_path();
        config_path.has_value())
    {
        std::error_code config_error;
        if (std::filesystem::exists(*config_path, config_error)
            && !config_error)
        {
            std::vector<std::string> diagnostics;
            viewer_config.load_file(*config_path, &diagnostics);
            for (const auto& diagnostic : diagnostics) {
                std::cerr << "Viewer config: " << *config_path
                          << ": " << diagnostic << '\n';
            }
        } else if (config_error) {
            std::cerr << "Viewer config: unable to inspect "
                      << *config_path << ": "
                      << config_error.message() << '\n';
        }
    }
    const auto working_directory = std::filesystem::current_path();
    const auto spirv_cache_directory =
        working_directory / ".orlviewer_spirv_cache";
    const auto pipeline_cache_path =
        working_directory / "orlviewer.pipeline.cache";
#if ORL_USE_QT6
    QApplication application(argc, argv);
    setup_qt_theme(application);
#endif
    ORL::Rhi::AdapterConfig adapter_config;
    adapter_config.initial_extent = {kViewportWidth, kViewportHeight};
    adapter_config.validation = true;
    adapter_config.force_shader_recompile = startup.force_recompile;
    adapter_config.application_name = "ORL";
    adapter_config.window_title = "ORL Viewport - untitled";
    adapter_config.shader_directory =
        (std::filesystem::path{ORL_RESOURCE_DIR} / "shaders").string();
    adapter_config.shader_cache_directory = spirv_cache_directory.string();
    adapter_config.pipeline_cache_path = pipeline_cache_path.string();
    adapter_config.clear_color = {0.38f, 0.38f, 0.38f, 1.0f};

    ORL::Rhi::SelectedAdapter adapter;
    if (const auto status = adapter.initialize(adapter_config); !status) {
        std::cerr << "Failed to initialize the "
                  << ORL::Rhi::SelectedAdapter::backend_name()
                  << " RHI adapter: " << status.message << '\n';
        return 1;
    }
    // Legacy vkkk features and operations still consume the adapter-owned
    // native window and context until they move onto adapter calls.
    auto& window_backend = ORL::Rhi::VkkkNative::window(adapter);
    auto& context = ORL::Rhi::VkkkNative::context(adapter);
    ORL::SceneMeshBatches scene_mesh_batches(context);
    scene_mesh_batches.set_enabled(viewer_config.mesh_batching);
#if ORL_USE_QT6
    const auto refresh_window_title = [&window_backend](const QString& project_path) {
        const QString file_info = project_path.isEmpty()
            ? QStringLiteral("untitled")
            : QFileInfo(project_path).fileName();
        if (QWidget* window = window_backend.main_window(); window != nullptr) {
            window->setWindowTitle(
                QStringLiteral("ORL Viewport - ") + file_info);
        }
    };
    refresh_window_title(QString());
#endif

    // Viewport world follows the provided ORL Frame. frame_dx is left-handed:
    // +X right, +Y up, +Z out (DirectX-style).
    const ORL::Frame world_frame = ORL::frame_dx;
    const ViewportFrame viewport_frame = make_viewport_frame(world_frame);

    vkkk::Camera camera{
        viewport_frame.camera_pos,
        viewport_frame.camera_front,
        viewport_frame.camera_up,
        45.0f,
        kViewportWidth / static_cast<float>(kViewportHeight),
        0.1f,
        100.0f,
    };

    vkkk::Scene scene;
    scene.camera = &camera;
    ORL::MeshSourceMap mesh_sources;
    // The GUI is a presentation adapter over the same C++ session façade
    // used by headless clients. Renderer resources remain in this function;
    // logical project state is owned by the session.
    ORL::viewer_headless::Session session("cpu");
    auto& document = session.document();
    document.set_coordinate_frame(world_frame);
    ORL::ComponentManager components(document);
    auto weight_id = components.create_weight("weights");
    auto deformer_id = components.create_deformer("deformer");
    document.set_role("weights", weight_id);
    document.set_role("deformer", deformer_id);
    ORL::SceneGraphContext scene_graph(scene, components, world_frame);
    orlgraph::GraphModule empty_graph;
    empty_graph.module_id = "orlrig.scene";
    scene_graph.set_graph(
        std::move(empty_graph), session.graph_registry());
#if ORL_USE_QT6
    std::string node_color_theme_error;
    auto node_color_theme = ORL::NodeColorTheme::from_file(
        qt_theme_file_path("_node_colors.json"), &node_color_theme_error);
    if (!node_color_theme_error.empty()) {
        std::cerr << "Qt node color theme warning: "
                  << node_color_theme_error
                  << "; using built-in fallback colors\n";
    }
    auto* node_graph_editor = new ORL::NodeGraphEditor();
    node_graph_editor->set_node_color_theme(std::move(node_color_theme));
    node_graph_editor->set_scene_graph_context(&scene_graph);
    node_graph_editor->set_project_context(
        &components, weight_id, deformer_id);
    node_graph_editor->set_project_file_changed_callback(
        [node_graph_editor, &refresh_window_title] {
            refresh_window_title(
                node_graph_editor->project_file_path().value_or(QString()));
        });
    if (window_backend.add_dock_panel(node_graph_editor, "Node Graph") < 0) {
        delete node_graph_editor;
        node_graph_editor = nullptr;
    }
#endif
    ORL::Selection selection(components, scene);
    selection.set_scene_model(&document.scene());
    selection.set_locator_edit_predicate(
        [&scene_graph](ORL::ComponentId id) {
            return !ORL::runtime_config.evaluate_orl
                || !scene_graph.locator_is_evaluation_destination(id);
        });
    ORL::SelectionModeRegistry selection_modes;
    ORL::register_default_selection_modes(selection_modes);
    if (const auto* mode = selection_modes.active(); mode != nullptr) {
        selection.set_mode(*mode);
    }
#if ORL_USE_QT6
    if (node_graph_editor != nullptr) {
        node_graph_editor->set_selection(&selection);
    }
    auto* hierarchy_outliner = new ORL::HierarchyOutliner(
        selection, components, document.scene());
    if (window_backend.add_dock_panel(
            hierarchy_outliner, "Hierarchy",
            Qt::LeftDockWidgetArea) < 0)
    {
        delete hierarchy_outliner;
        hierarchy_outliner = nullptr;
    }
    auto* property_editor = new ORL::PropertyEditor(
        selection, components, &scene_graph);
    property_editor->set_node_graph_editor(node_graph_editor);
    if (window_backend.set_hud_panel(property_editor, "Inspector") < 0) {
        delete property_editor;
        property_editor = nullptr;
    }
#endif
#if ORL_USE_QT6
    window_backend.set_right_dock_ratio(0.30);
#endif

    using Viewport = ORL::ViewportHost<
        ORL::WorldGridFeature,
        ORL::OrthoGridFeature,
        ORL::SceneMeshFeature,
        ORL::JointFeature,
        ORL::ControllerFeature,
        ORL::MeshPickingFeature,
        ORL::RigPickingFeature,
        ORL::MeshCsrFeature,
        ORL::AutoWeightFeature,
        ORL::SolverFeature,
        ORL::JointPickingFeature,
        ORL::DeformerFeature,
        ORL::FrameAxisFeature,
        ORL::RuntimeHudFeature,
        ORL::TransformGuideFeature>;
    Viewport viewport(adapter);
    const std::filesystem::path font_path =
        std::filesystem::path{ORL_VKKK_SOURCE_DIR} / "resource/font/Roboto-Light.ttf";
    const auto grid_handle = viewport.add_feature<ORL::WorldGridFeature>();
    const auto mesh_handle = viewport.add_feature<ORL::SceneMeshFeature>(
        scene, viewport_frame.right_handed, selection);
    const auto csr_handle = viewport.add_feature<ORL::MeshCsrFeature>(
        scene, &context);
    const auto auto_weight_handle = viewport.add_feature<ORL::AutoWeightFeature>(
        scene, components, weight_id, selection, &context);
    if (auto* auto_weight = viewport.find_feature(auto_weight_handle)) {
        if (auto* csr = viewport.find_feature(csr_handle)) {
            auto_weight->set_csr(*csr);
        }
    }
    const auto solver_handle = viewport.add_feature<ORL::SolverFeature>(
        scene_graph, components, selection);
    const auto deformer_handle = viewport.add_feature<ORL::DeformerFeature>(
        scene_graph, deformer_id, weight_id, selection);
    if (auto* deformer = viewport.find_feature(deformer_handle)) {
        deformer->set_mesh_batches(scene_mesh_batches);
    }
    const auto joint_feature_handle = viewport.add_feature<ORL::JointFeature>(
        scene_graph, components);
    viewport.add_feature<ORL::ControllerFeature>(components, selection);
    const auto axis_handle = viewport.add_feature<ORL::FrameAxisFeature>(
        make_frame_axis_setup(viewport_frame, font_path));
    viewport.add_feature<ORL::RuntimeHudFeature>();

    ORL::CameraNavigator navigator(camera, world_frame, viewport_frame.right_handed);
    navigator.update_ubo();
    bool show_grid = true;
    const auto ortho_grid_handle = viewport.add_feature<ORL::OrthoGridFeature>(navigator);

    ORL::LoadModelOp load_model(
        scene, context, &window_backend, world_frame, ORL::frame_gl,
        mesh_sources, &document.scene());
    load_model.set_mesh_batches(scene_mesh_batches);
#if ORL_USE_QT6
    if (hierarchy_outliner != nullptr) {
        hierarchy_outliner->set_mesh_geometry_prepare_handler(
            [&load_model](const std::vector<std::string>& mesh_names) {
                std::string error;
                if (!load_model.ensure_meshes_geometry(mesh_names, &error)) {
                    if (!error.empty()) {
                        std::cerr << "LoadModelOp: " << error << '\n';
                    }
                    return false;
                }
                return true;
            });
        hierarchy_outliner->set_mesh_object_create_handler(
            [&scene, &load_model](
                std::string_view object_name,
                std::string_view mesh_name,
                const glm::mat4& model) {
                std::string error;
                if (!load_model.ensure_mesh_geometry(mesh_name, &error)) {
                    if (!error.empty()) {
                        std::cerr << "LoadModelOp: " << error << '\n';
                    }
                    return false;
                }
                return scene.add_object(
                    std::string{object_name},
                    std::string{mesh_name},
                    model);
            });
    }
#endif
    std::unique_ptr<ORL::ViewerMeshGeometryProvider> viewer_geometry;
    if (scene.drawable_mgr != nullptr) {
        viewer_geometry = std::make_unique<ORL::ViewerMeshGeometryProvider>(
            *scene.drawable_mgr, document.scene(), &context);
        session.set_geometry_provider(viewer_geometry.get());
    }
    ORL::MeshPickingFeature* mesh_pick_feature = nullptr;
    ORL::RigPickingFeature* rig_pick_feature = nullptr;
    ORL::JointPickingFeature* joint_pick_feature = nullptr;
    auto* solver_feature = viewport.find_feature(solver_handle);
    if (solver_feature != nullptr)
    {
        auto* solver = solver_feature;
        auto* deformer = viewport.find_feature(deformer_handle);
        auto* scene_mesh = viewport.find_feature(mesh_handle);
        auto* csr = viewport.find_feature(csr_handle);
        auto* auto_weight = viewport.find_feature(auto_weight_handle);
        auto* world_grid = viewport.find_feature(grid_handle);
        auto* frame_axis = viewport.find_feature(axis_handle);
        scene_graph.set_frame_switch_prepare_callback(
            [solver, deformer, csr, auto_weight, &context, &scene](
                std::string* error) {
                if (auto_weight != nullptr) {
                    auto_weight->prepare_coordinate_frame_switch();
                }
                if (!solver->prepare_coordinate_frame_switch(
                        context, error))
                {
                    return false;
                }
                if (deformer != nullptr
                    && !deformer->prepare_coordinate_frame_switch(
                        context, error))
                {
                    return false;
                }
                if (csr != nullptr
                    && !csr->prepare_coordinate_frame_switch(error))
                {
                    return false;
                }
                // CUDA mode normally drops CPU mesh geometry. Coordinate
                // frame editing is an explicit host-side operation, so
                // restore an exact copy from the uploaded GPU resources
                // before SceneGraphContext rewrites it.
                if (scene.drawable_mgr != nullptr
                    && !scene.drawable_mgr->restore_cpu_meshes(&context))
                {
                    if (error != nullptr) {
                        *error = "Unable to restore mesh geometry for "
                            "coordinate-frame conversion";
                    }
                    return false;
                }
                return true;
            });
        scene_graph.set_frame_switch_refresh_callback(
            [&adapter, &context, &scene, &navigator, &load_model,
                scene_mesh, world_grid, frame_axis, &font_path,
                &mesh_pick_feature, &rig_pick_feature, &joint_pick_feature,
                &scene_mesh_batches](
                const ORL::Frame& from, const ORL::Frame& to,
                std::string* error) {
                navigator.convert_coordinate_frame(from, to);
                navigator.update_ubo();
                load_model.set_world_frame(to);
                if (world_grid != nullptr
                    && !world_grid->refresh(adapter))
                {
                    if (error != nullptr) {
                        *error = "Unable to refresh world-grid state";
                    }
                    return false;
                }
                if (scene_mesh != nullptr
                    && !scene_mesh->set_coordinate_frame(
                        adapter, to.is_right_handed()))
                {
                    if (error != nullptr) {
                        *error = "Unable to refresh scene mesh frame state";
                    }
                    return false;
                }
                if (frame_axis != nullptr
                    && !frame_axis->set_coordinate_frame(
                        adapter, make_frame_axis_setup(
                            make_viewport_frame(to), font_path)))
                {
                    if (error != nullptr) {
                        *error = "Unable to refresh frame-axis state";
                    }
                    return false;
                }
                if (mesh_pick_feature != nullptr
                    && !mesh_pick_feature->prepare_coordinate_frame_switch(
                        adapter))
                {
                    if (error != nullptr) {
                        *error = "Unable to refresh mesh-picking state";
                    }
                    return false;
                }
                if (rig_pick_feature != nullptr
                    && !rig_pick_feature->prepare_coordinate_frame_switch(
                        adapter))
                {
                    if (error != nullptr) {
                        *error = "Unable to refresh rig-picking state";
                    }
                    return false;
                }
                if (joint_pick_feature != nullptr
                    && !joint_pick_feature->prepare_coordinate_frame_switch(
                        adapter))
                {
                    if (error != nullptr) {
                        *error = "Unable to refresh joint-picking state";
                    }
                    return false;
                }
                if (scene.drawable_mgr != nullptr) {
                    scene.drawable_mgr->sync_to_gpu(&context);
                    if (ORL::runtime_config.device
                        == ORL::ComputeDevice::Gpu) {
                        for (const auto& mesh_name :
                            scene.drawable_mgr->mesh_names())
                        {
                            scene.drawable_mgr->release_cpu_mesh(mesh_name);
                        }
                    }
                    scene_mesh_batches.rebuild(*scene.drawable_mgr);
                }
                (void)error;
                return true;
            });
    }
#if ORL_USE_QT6
    window_backend.add_menu_action(
        "File", "Open...",
        [node_graph_editor] {
            if (node_graph_editor != nullptr) {
                node_graph_editor->load_project_file();
            }
        });
    window_backend.add_menu_action(
        "File", "Save",
        [node_graph_editor] {
            if (node_graph_editor != nullptr) {
                node_graph_editor->save_project_file(false);
            }
        });
    window_backend.add_menu_action(
        "File", "Save As...",
        [node_graph_editor] {
            if (node_graph_editor != nullptr) {
                node_graph_editor->save_project_file(true);
            }
        });
    window_backend.add_menu_action(
        "Edit", "Convert Frame...",
        [&scene_graph, &window_backend] {
            show_frame_conversion_dialog(
                window_backend.main_window(), scene_graph);
        });
#endif
#if ORL_USE_QT6
    if (node_graph_editor != nullptr) {
        node_graph_editor->set_project_scene_provider(
        [&document] {
                ORL::ProjectSceneData data;
                for (const auto& mesh : document.scene().meshes()) {
                    ORL::ProjectMeshReference reference;
                    reference.name = mesh.name;
                    reference.path = mesh.source_path;
                    reference.source_submesh = mesh.source_submesh;
                    reference.source_prim = mesh.source_prim;
                    reference.model = mesh.model;
                    reference.vertex_count = mesh.vertex_count;
                    reference.index_count = mesh.index_count;
                    data.meshes.push_back(std::move(reference));
                }
                for (const auto& object : document.scene().objects()) {
                    data.objects.push_back({
                        object.id, object.name, object.mesh_name,
                        object.solver_participates,
                        object.model, object.evaluated_model});
                }
                data.object_parents = document.scene().object_parents();
                return data;
            });
        node_graph_editor->set_project_scene_loader(
            [&scene, &context, &scene_graph, &load_model,
                &mesh_sources, &document, &scene_mesh_batches](
                const ORL::ProjectSceneData& data,
                std::vector<std::string>& errors,
                std::vector<std::string>&) {
                load_model.set_world_frame(scene_graph.coordinate_frame());
                scene.clear_objects();
                scene_mesh_batches.clear();
                if (scene.drawable_mgr != nullptr) {
                    context.wait_idle();
                    for (const auto& mesh_name :
                        scene.drawable_mgr->mesh_names())
                    {
                        context.remove_mesh(mesh_name);
                    }
                    scene.drawable_mgr->clear_meshes();
                }
                ORL::UsdMeshStore::instance().forget_all();
                mesh_sources.clear();
                document.scene().clear();

                std::map<std::filesystem::path, std::vector<std::string>>
                    source_paths;
                for (const auto& mesh : data.meshes) {
                    source_paths[mesh.path.lexically_normal()].push_back(
                        mesh.name);
                }
                for (const auto& [source_path, expected_meshes] :
                    source_paths)
                {
                    if (source_path.empty()) {
                        for (const auto& expected_name : expected_meshes) {
                            const auto source = std::find_if(
                                data.meshes.begin(), data.meshes.end(),
                                [&expected_name](
                                    const ORL::ProjectMeshReference& mesh) {
                                    return mesh.name == expected_name;
                                });
                            ORL::viewer_core::MeshReference reference;
                            reference.name = expected_name;
                            if (source != data.meshes.end()) {
                                reference.source_submesh =
                                    source->source_submesh;
                                reference.source_prim = source->source_prim;
                                reference.model = source->model;
                                reference.vertex_count = source->vertex_count;
                                reference.index_count = source->index_count;
                            }
                            document.scene().add_mesh(std::move(reference));
                            errors.push_back(
                                "Project mesh '" + expected_name
                                + "' has no source path; geometry was not restored");
                        }
                        continue;
                    }
                    std::vector<std::string> added;
                    std::string error;
                    if (!load_model.load_file(
                            source_path, &added, &error, false))
                    {
                        errors.push_back(
                            "Unable to load project mesh '" +
                            source_path.string() + "': " + error);
                        continue;
                    }
                    for (const auto& expected_name : expected_meshes) {
                        if (document.scene().find_mesh(expected_name)
                            == nullptr)
                        {
                            errors.push_back(
                                "Project mesh '" + expected_name
                                + "' was not produced by '"
                                + source_path.string() + "'");
                        }
                        if (document.scene().find_mesh(expected_name)
                            != nullptr)
                        {
                            document.scene().set_mesh_source_path(
                                expected_name, source_path);
                        } else {
                            const auto source = std::find_if(
                                data.meshes.begin(), data.meshes.end(),
                                [&expected_name](
                                    const ORL::ProjectMeshReference& mesh) {
                                    return mesh.name == expected_name;
                                });
                            ORL::viewer_core::MeshReference reference;
                            reference.name = expected_name;
                            reference.source_path = source_path;
                            if (source != data.meshes.end()) {
                                reference.source_submesh =
                                    source->source_submesh;
                                reference.source_prim = source->source_prim;
                                reference.model = source->model;
                                reference.vertex_count = source->vertex_count;
                                reference.index_count = source->index_count;
                            }
                            document.scene().add_mesh(std::move(reference));
                        }
                    }
                }

                if (scene.drawable_mgr == nullptr) {
                    return errors.empty();
                }
                std::vector<std::string> restore_mesh_names;
                if (!data.objects_present) {
                    restore_mesh_names.reserve(data.meshes.size());
                    for (const auto& mesh : data.meshes) {
                        restore_mesh_names.push_back(mesh.name);
                    }
                } else {
                    restore_mesh_names.reserve(data.objects.size());
                    for (const auto& object : data.objects) {
                        if (document.scene().find_mesh(object.mesh_name)
                            != nullptr)
                        {
                            restore_mesh_names.push_back(object.mesh_name);
                        }
                    }
                }
                std::string restore_geometry_error;
                if (!restore_mesh_names.empty()
                    && !load_model.ensure_meshes_geometry(
                        restore_mesh_names, &restore_geometry_error))
                {
                    errors.push_back(
                        restore_geometry_error.empty()
                            ? "Unable to upload restored mesh geometry"
                            : restore_geometry_error);
                }
                if (!data.objects_present) {
                    // Legacy projects did not serialize scene-object
                    // instances. Preserve their old behavior by creating
                    // one instance per imported mesh; current projects
                    // serialize an explicit (possibly empty) objects array.
                    for (const auto& mesh : data.meshes) {
                        std::string geometry_error;
                        if (!load_model.ensure_mesh_geometry(
                                mesh.name, &geometry_error)
                            || !scene.add_object(mesh.name, mesh.name))
                        {
                            errors.push_back(
                                geometry_error.empty()
                                    ? "Unable to create scene object for mesh '"
                                        + mesh.name + "'"
                                    : geometry_error);
                            continue;
                        }
                        document.scene().add_object(
                            mesh.name, mesh.name);
                    }
                } else {
                    for (const auto& object : data.objects) {
                        std::string geometry_error;
                        if (document.scene().find_mesh(object.mesh_name)
                                == nullptr
                            || !load_model.ensure_mesh_geometry(
                                object.mesh_name, &geometry_error)
                            || !scene.add_object(
                                object.name, object.mesh_name, object.model))
                        {
                            errors.push_back(
                                geometry_error.empty()
                                    ? "Unable to restore scene object '"
                                        + object.name + "'"
                                    : geometry_error);
                        }
                        if (document.scene().find_mesh(object.mesh_name)
                                != nullptr
                            && scene.drawable_mgr->find_mesh(object.mesh_name)
                                != nullptr)
                        {
                            document.scene().add_object(
                                object.name, object.mesh_name, object.model,
                                object.id);
                            document.scene().set_object_evaluated_model(
                                object.id, object.evaluated_model);
                            document.scene().set_object_solver_participates(
                                object.id, object.solver_participates);
                        }
                    }
                }
                for (const auto& relation : data.object_parents) {
                    if (!document.scene().set_object_parent(
                            relation.child, relation,
                            glm::mat4{1.0f}, false))
                    {
                        errors.push_back(
                            "Unable to restore mesh-object parent relation");
                    }
                }
                if (scene.drawable_mgr != nullptr) {
                    scene_mesh_batches.rebuild(*scene.drawable_mgr);
                }
                return errors.empty();
            });
    }
#endif
    ORL::ClearSceneOp clear_scene(
        scene, context, components, selection, weight_id, deformer_id,
        &document.scene());
    ORL::CreateJointOp create_joint(components, camera, navigator.target, &window_backend, selection);
    ORL::ExtendJointChainOp extend_joint_chain(create_joint);
    if (auto* joint_feature = viewport.find_feature(joint_feature_handle)) {
        joint_feature->set_preview_source(create_joint);
    }
    ORL::CreateLocatorOp create_locator(
        components, navigator, &window_backend, selection);
    ORL::DeleteOp delete_op(
        components, scene, selection, &document.scene());
    ORL::MirrorOp mirror_op(components, selection);
    ORL::ToggleControllerAttachmentOp toggle_controller_attachment(
        components, selection);
    ORL::CycleControllerCurveOp cycle_controller_curve(components, selection);
    ORL::CreateIkOp create_ik(components, selection);
    ORL::SelectOp select_op(
        selection, components, scene, camera, &window_backend, create_joint);
    const auto joint_pick_handle = viewport.add_feature<ORL::JointPickingFeature>(
        scene_graph, components);
    if (auto* gpu_pick = viewport.find_feature(joint_pick_handle)) {
        select_op.set_gpu_picking(*gpu_pick);
    }
    const auto mesh_pick_handle = viewport.add_feature<ORL::MeshPickingFeature>(scene);
    if (auto* mesh_pick = viewport.find_feature(mesh_pick_handle)) {
        mesh_pick_feature = mesh_pick;
        select_op.set_mesh_picking(*mesh_pick);
    }
    const auto rig_pick_handle = viewport.add_feature<ORL::RigPickingFeature>(
        components);
    if (auto* rig_pick = viewport.find_feature(rig_pick_handle)) {
        rig_pick_feature = rig_pick;
        select_op.set_rig_picking(*rig_pick);
    }
    joint_pick_feature = viewport.find_feature(joint_pick_handle);
    ORL::MoveOp move_op(selection, navigator, &window_backend);
    ORL::RotateOp rotate_op(selection, navigator, &window_backend);
    ORL::ScaleOp scale_op(selection, navigator, &window_backend);
    viewport.add_feature<ORL::TransformGuideFeature>(
        move_op, rotate_op, scale_op, camera);
    if (auto* csr = viewport.find_feature(csr_handle)) {
        clear_scene.set_csr(*csr);
    }
    if (auto* deformer = viewport.find_feature(deformer_handle)) {
        clear_scene.set_deformer(*deformer);
    }
    if (auto* auto_weight = viewport.find_feature(auto_weight_handle)) {
        clear_scene.set_auto_weight(*auto_weight);
    }
    clear_scene.set_create_joint(create_joint);
    clear_scene.set_create_locator(create_locator);
    clear_scene.set_move(move_op);
    clear_scene.set_rotate(rotate_op);
    clear_scene.set_scale(scale_op);
    clear_scene.set_mesh_batches(scene_mesh_batches);
#if ORL_USE_QT6
    clear_scene.set_new_project_reset(
        [node_graph_editor, &scene_graph, &mesh_sources] {
            mesh_sources.clear();
            if (node_graph_editor != nullptr) {
                node_graph_editor->new_project();
            } else {
                scene_graph.reset_project_graphs();
            }
        });
#else
    clear_scene.set_new_project_reset(
        [&scene_graph, &mesh_sources] {
            mesh_sources.clear();
            scene_graph.reset_project_graphs();
        });
#endif
    // Core project files may come from a headless session and therefore may
    // not contain the GUI's runtime buffer roles. Re-establish those roles
    // after a replacement and rebind the display/runtime adapters to the
    // newly created logical components.
    const auto refresh_gui_roles = [&] {
        const auto ensure_role = [&](std::string_view role_name,
                                      orlrig::ComponentKind kind,
                                      std::string base_name) {
            auto id = document.role(role_name);
            const auto* current = id ? document.components().find(id) : nullptr;
            if (current != nullptr && current->kind == kind) {
                return id;
            }
            while (components.contains(base_name)) {
                base_name += "_";
            }
            if (kind == orlrig::ComponentKind::Weight) {
                id = components.create_weight(std::move(base_name));
            } else {
                id = components.create_deformer(std::move(base_name));
            }
            if (id) {
                document.set_role(std::string{role_name}, id);
            }
            return id;
        };

        weight_id = ensure_role(
            "weights", orlrig::ComponentKind::Weight, "weights");
        deformer_id = ensure_role(
            "deformer", orlrig::ComponentKind::Deformer, "deformer");
        if (auto* auto_weight = viewport.find_feature(auto_weight_handle)) {
            auto_weight->set_weight_id(weight_id);
        }
        if (auto* deformer = viewport.find_feature(deformer_handle)) {
            deformer->set_component_ids(deformer_id, weight_id);
        }
        clear_scene.set_role_ids(weight_id, deformer_id);
#if ORL_USE_QT6
        if (node_graph_editor != nullptr) {
            node_graph_editor->set_project_role_ids(weight_id, deformer_id);
        }
#endif
    };
    refresh_gui_roles();
    // Route programmatic project resets through the same display-aware path
    // used by Ctrl+N. This preserves the GUI's weight/deformer role objects
    // and clears their renderer-side scene resources without giving the
    // shared semantic façade any vkkk dependency.
    session.commands().set_new_project_callback(
        [&clear_scene] {
            clear_scene.eval(ORL::InputEvent{});
        });
    ORL::CameraSwitchOp camera_switch(navigator);
    ORL::DisplayModeSwitch display_mode;
    display_mode.register_mode("phong", [&] {
        if (auto* mesh = viewport.find_feature(mesh_handle)) {
            mesh->set_display_mode("phong");
        }
    });
    display_mode.register_mode("xray", [&] {
        if (auto* mesh = viewport.find_feature(mesh_handle)) {
            mesh->set_display_mode("xray");
        }
    });
    ORL::ControlMap controls;
    std::size_t edit_scope_depth = 0;
    bool edit_scope_was_enabled = false;
#if ORL_USE_QT6
    const auto panel_has_focus = [](QWidget* panel) {
        auto* focused = QApplication::focusWidget();
        return panel != nullptr && focused != nullptr
            && (focused == panel || panel->isAncestorOf(focused));
    };
    QWidget* script_editor_focus_root = nullptr;
    controls.set_active_panel_provider(
        [node_graph_editor, hierarchy_outliner, property_editor,
            panel_has_focus, &script_editor_focus_root] {
            if (panel_has_focus(script_editor_focus_root)) {
                return std::string{ORL::kScriptEditorPanel};
            }
            if (panel_has_focus(node_graph_editor)) {
                return std::string{"node_graph"};
            }
            if (panel_has_focus(hierarchy_outliner)) {
                if (hierarchy_outliner != nullptr
                    && hierarchy_outliner->mesh_pool_has_focus())
                {
                    return std::string{"mesh_pool"};
                }
                return std::string{"hierarchy"};
            }
            if (panel_has_focus(property_editor)) {
                return std::string{"properties"};
            }
            return std::string{"viewport"};
        });
#else
    controls.set_active_panel("viewport");
#endif
    controls.set_operation_scope_handler(
        [&](std::string_view, bool entering) {
            if (entering) {
                if (edit_scope_depth++ == 0) {
                    edit_scope_was_enabled =
                        ORL::runtime_config.evaluate_orl;
                    if (edit_scope_was_enabled) {
                        // Keep controller editing in animation mode while
                        // only the kernel pass is paused.
                        ORL::runtime_config.evaluate_orl = false;
                    }
                }
                return;
            }
            if (edit_scope_depth == 0) {
                return;
            }
            if (--edit_scope_depth == 0 && edit_scope_was_enabled) {
                ORL::runtime_config.evaluate_orl = true;
                selection.set_controller_input_mode(true);
                scene_graph.refresh_scene_inputs();
#if ORL_USE_QT6
                if (node_graph_editor != nullptr) {
                    node_graph_editor->refresh_scene_inputs();
                }
                if (hierarchy_outliner != nullptr) {
                    hierarchy_outliner->refresh();
                }
                if (property_editor != nullptr) {
                    property_editor->refresh();
                }
#endif
                scene_graph.request_evaluation();
            }
        });
#if ORL_USE_QT6
    const auto sync_graph_editor_evaluation_state =
        [node_graph_editor] {
        if (node_graph_editor == nullptr) {
            return;
        }
        ORL::GraphEvaluationUiState state =
            ORL::GraphEvaluationUiState::Editing;
        switch (ORL::runtime_config.evaluation_phase) {
        case ORL::OrlEvaluationPhase::Disabled:
            state = ORL::GraphEvaluationUiState::Editing;
            break;
        case ORL::OrlEvaluationPhase::Compiling:
            state = ORL::GraphEvaluationUiState::Compiling;
            break;
        case ORL::OrlEvaluationPhase::AwaitingOrder:
            state = ORL::GraphEvaluationUiState::AwaitingOrder;
            break;
        case ORL::OrlEvaluationPhase::Evaluating:
            state = ORL::GraphEvaluationUiState::Evaluating;
            break;
        }
        node_graph_editor->set_evaluation_ui_state(state);
    };
    controls.bind_op_variant("graph_stage_solver",
        [node_graph_editor, panel_has_focus](const ORL::InputEvent& event) {
            return node_graph_editor != nullptr
                && panel_has_focus(node_graph_editor)
                && event.key == vkkk::Key::Digit1;
        },
        [node_graph_editor](const ORL::InputEvent&) {
            if (node_graph_editor != nullptr) {
                node_graph_editor->set_stage(orlgraph::GraphStage::Solver);
            }
        });
    controls.bind_op_variant("graph_stage_deformer",
        [node_graph_editor, panel_has_focus](const ORL::InputEvent& event) {
            return node_graph_editor != nullptr
                && panel_has_focus(node_graph_editor)
                && event.key == vkkk::Key::Digit2;
        },
        [node_graph_editor](const ORL::InputEvent&) {
            if (node_graph_editor != nullptr) {
                node_graph_editor->set_stage(orlgraph::GraphStage::Deformer);
            }
        });
    controls.bind_op_variant("create_node_frame",
        [node_graph_editor, panel_has_focus](const ORL::InputEvent&) {
            return node_graph_editor != nullptr
                && panel_has_focus(node_graph_editor);
        },
        [node_graph_editor](const ORL::InputEvent&) {
            if (node_graph_editor != nullptr) {
                node_graph_editor->create_frame_from_selection();
            }
        });
    controls.bind_op_variant("copy_node_graph",
        [node_graph_editor, panel_has_focus](const ORL::InputEvent&) {
            return node_graph_editor != nullptr
                && panel_has_focus(node_graph_editor);
        },
        [node_graph_editor](const ORL::InputEvent&) {
            if (node_graph_editor != nullptr) {
                node_graph_editor->copy_selected_nodes();
            }
        });
    controls.bind_op_variant("paste_node_graph",
        [node_graph_editor, panel_has_focus](const ORL::InputEvent&) {
            return node_graph_editor != nullptr
                && panel_has_focus(node_graph_editor);
        },
        [node_graph_editor](const ORL::InputEvent&) {
            if (node_graph_editor != nullptr) {
                node_graph_editor->paste_nodes();
            }
        });
    controls.bind_op_variant("display_mode_switch",
        [node_graph_editor, panel_has_focus](const ORL::InputEvent&) {
            return node_graph_editor == nullptr
                || !panel_has_focus(node_graph_editor);
        },
        [&](const ORL::InputEvent& event) {
            display_mode.eval(event);
        });
#else
    controls.bind_op("display_mode_switch", display_mode);
#endif
    controls.bind_op("toggle_grid", [&](const ORL::InputEvent&) {
        show_grid = !show_grid;
        if (auto* ortho_grid = viewport.find_feature(ortho_grid_handle)) {
            ortho_grid->visible = show_grid;
        }
    });
    controls.bind_op("toggle_frame_axis", [&](const ORL::InputEvent&) {
        if (auto* axes = viewport.find_feature(axis_handle)) {
            axes->visible = !axes->visible;
        }
    });
    controls.bind_op("camera_orbit", [&](const ORL::InputEvent& event) {
        navigator.orbit(static_cast<float>(event.dx), static_cast<float>(event.dy));
    });
    controls.bind_op("camera_pan", [&](const ORL::InputEvent& event) {
        navigator.pan(static_cast<float>(event.dx), static_cast<float>(event.dy));
    });
    controls.bind_op("camera_zoom", [&](const ORL::InputEvent& event) {
        navigator.zoom(static_cast<float>(event.scroll_y));
    });
#if ORL_USE_QT6
    controls.bind_op("open_project",
        [node_graph_editor](const ORL::InputEvent&) {
            if (node_graph_editor != nullptr) {
                node_graph_editor->load_project_file();
            }
        });
    controls.bind_op("save_project",
        [node_graph_editor](const ORL::InputEvent&) {
            if (node_graph_editor != nullptr) {
                node_graph_editor->save_project_file(false);
            }
        });
    controls.bind_op("save_project_as",
        [node_graph_editor](const ORL::InputEvent&) {
            if (node_graph_editor != nullptr) {
                node_graph_editor->save_project_file(true);
            }
        });
#endif
    controls.bind_edit_op("load_model", load_model);
    controls.bind_edit_op("clear_scene", clear_scene);
    controls.bind_edit_op("create_joint", create_joint);
    controls.bind_edit_op("extend_joint_chain", extend_joint_chain);
    controls.bind_edit_op("create_locator", create_locator);
    controls.bind_edit_op("delete_selection", delete_op);
    controls.bind_edit_op("mirror", mirror_op);
    const auto has_target_for_controller_toggle =
        [&selection](const ORL::InputEvent& event) {
            if (event.key != vkkk::Key::C
                || !selection.selected_mesh_name().empty())
            {
                return false;
            }
            bool has_target = false;
            for (const auto& ref : selection.refs()) {
                if (ref.kind == ORL::SelectionRef::Kind::Joint
                    || ref.kind == ORL::SelectionRef::Kind::Locator)
                {
                    if (has_target) {
                        return false;
                    }
                    has_target = true;
                }
                else if (ref.kind == ORL::SelectionRef::Kind::SceneObject
                    || ref.kind == ORL::SelectionRef::Kind::Vector)
                {
                    return false;
                }
            }
            return has_target;
        };
    const auto has_controller_and_target =
        [&selection](const ORL::InputEvent& event) {
            if (event.key != vkkk::Key::B) {
                return false;
            }
            if (!selection.selected_mesh_name().empty()
                || !selection.has_selected_controller())
            {
                return false;
            }
            bool has_target = false;
            for (const auto& ref : selection.refs()) {
                if (ref.kind == ORL::SelectionRef::Kind::Joint
                    || ref.kind == ORL::SelectionRef::Kind::Locator)
                {
                    if (has_target) {
                        return false;
                    }
                    has_target = true;
                }
            }
            return has_target;
        };
    controls.bind_edit_op_variant("toggle_controller_attachment",
        has_target_for_controller_toggle,
        [&](const ORL::InputEvent& event) {
            toggle_controller_attachment.eval(event);
        });
    controls.bind_edit_op_variant("toggle_controller_attachment",
        has_controller_and_target,
        [&](const ORL::InputEvent& event) {
            toggle_controller_attachment.eval(event);
        });
    controls.bind_edit_op("cycle_controller_curve", cycle_controller_curve);
    controls.bind_edit_op("create_ik", create_ik);
    controls.bind_op("toggle_orl_evaluation", [&](const ORL::InputEvent&) {
        const bool enabling = !ORL::runtime_config.evaluate_orl;
        ORL::runtime_config.evaluate_orl = enabling;
        ORL::runtime_config.evaluation_phase =
            ORL::runtime_config.evaluate_orl
            ? ORL::OrlEvaluationPhase::Compiling
            : ORL::OrlEvaluationPhase::Disabled;
        selection.set_controller_input_mode(ORL::runtime_config.evaluate_orl);
        if (enabling) {
            // Freeze the authored scene/catalog boundary once when posing
            // starts. Later eval frames update only pose values.
            scene_graph.refresh_scene_inputs();
            scene_graph.request_evaluation();
        }
        std::cout << "ORL evaluation: "
                  << (ORL::runtime_config.evaluate_orl
                        ? "enabled (incremental compile)"
                        : "disabled")
                  << '\n';
#if ORL_USE_QT6
        sync_graph_editor_evaluation_state();
        if (enabling) {
            if (node_graph_editor != nullptr) {
                node_graph_editor->refresh_scene_inputs();
            }
            if (hierarchy_outliner != nullptr) {
                hierarchy_outliner->refresh();
            }
            if (property_editor != nullptr) {
                property_editor->refresh();
            }
        }
        if (ORL::runtime_config.evaluation_phase
                == ORL::OrlEvaluationPhase::Compiling
            && node_graph_editor != nullptr)
        {
            node_graph_editor->repaint();
        }
#endif
    });
    controls.bind_op("rebuild_orl_evaluation", [&](const ORL::InputEvent&) {
        if (auto* solver = viewport.find_feature(solver_handle)) {
            solver->request_full_rebuild();
        }
        if (auto* deformer = viewport.find_feature(deformer_handle)) {
            deformer->request_full_rebuild();
        }
        const bool enabling = !ORL::runtime_config.evaluate_orl;
        ORL::runtime_config.evaluate_orl = true;
        ORL::runtime_config.evaluation_phase =
            ORL::OrlEvaluationPhase::Compiling;
        selection.set_controller_input_mode(true);
        scene_graph.refresh_scene_inputs();
        scene_graph.request_evaluation();
        std::cout << "ORL evaluation: full rebuild requested"
                  << (enabling ? " and enabled" : "") << '\n';
#if ORL_USE_QT6
        sync_graph_editor_evaluation_state();
        if (node_graph_editor != nullptr) {
            node_graph_editor->refresh_scene_inputs();
            node_graph_editor->repaint();
        }
        if (hierarchy_outliner != nullptr) {
            hierarchy_outliner->refresh();
        }
        if (property_editor != nullptr) {
            property_editor->refresh();
        }
#endif
    });
    controls.bind_op("select", select_op);
    // Transform edits are continuous pose/input edits. Keep the solver
    // running while the modal drag updates controller or locator inputs.
    // Structural edits remain bind_edit_op operations and still pause
    // evaluation while their scene/graph state is being rebuilt.
    controls.bind_op("move", move_op);
    controls.bind_op("rotate", rotate_op);
    controls.bind_op("scale", scale_op);
    controls.bind_op("camera_switch", camera_switch);
    const auto has_mesh_and_joint_selection =
        [&selection](const ORL::InputEvent&) {
            return selection.valid_for_bind();
        };
    controls.bind_edit_op_variant("auto_weight",
        has_mesh_and_joint_selection,
        [&](const ORL::InputEvent&) {
            if (auto* auto_weight = viewport.find_feature(auto_weight_handle)) {
                auto_weight->request();
            }
        });
    controls.bind_op("auto_weight_cycle", [&](const ORL::InputEvent&) {
        if (auto* auto_weight = viewport.find_feature(auto_weight_handle)) {
            auto_weight->cycle_algorithm();
        }
    });
    controls.bind_edit_op_variant("setup_deformer",
        has_mesh_and_joint_selection,
        [&](const ORL::InputEvent&) {
            scene_graph.request_operation("bind");
        });

    try {
        controls.load_config(
            std::filesystem::path{ORL_RESOURCE_DIR} / "config" / "control_map.json");
    }
    catch (const std::exception& error) {
        std::cerr << "Failed to load control map: " << error.what() << '\n';
        return 1;
    }
    controls.attach(window_backend);

    ORL::viewer_live::LiveControlBridge live_control(session);
    std::atomic_bool live_wake_requested = false;
    live_control.set_wake_callback(
        [&window_backend, &live_wake_requested] {
        live_wake_requested.store(true, std::memory_order_release);
        // Interrupt a blocked native event wait without touching the
        // session or renderer from the transport thread.
        window_backend.wake_events();
    });
    live_control.set_mesh_batch_callbacks({
        .break_mesh = [&scene_mesh_batches](
            std::string_view mesh_name, std::string* error) {
            if (!scene_mesh_batches.break_mesh(mesh_name)) {
                if (error != nullptr) {
                    *error = "Unable to break mesh batch for '"
                        + std::string{mesh_name} + "'";
                }
                return false;
            }
            return true;
        },
        .allow_mesh = [&scene, &scene_mesh_batches](
            std::string_view mesh_name, std::string* error) {
            if (scene.drawable_mgr == nullptr
                || !scene_mesh_batches.allow_mesh(
                    mesh_name, *scene.drawable_mgr))
            {
                if (error != nullptr) {
                    *error = "Unable to restore mesh batching for '"
                        + std::string{mesh_name} + "'";
                }
                return false;
            }
            return true;
        },
        .rebuild = [&scene, &scene_mesh_batches](std::string* error) {
            if (scene.drawable_mgr == nullptr
                || !scene_mesh_batches.rebuild(*scene.drawable_mgr))
            {
                if (error != nullptr) {
                    *error = "Unable to rebuild scene mesh batches";
                }
                return false;
            }
            return true;
        },
    });
    live_control.set_changed_callback(
        [&scene_graph, &selection, &components,
            &refresh_gui_roles, &live_wake_requested] {
            // Commands are already executing on this GUI thread. In eval
            // mode only propagate posing values; catalog and GUI refreshes
            // belong to edit mode or eval activation.
            if (ORL::runtime_config.evaluate_orl) {
                scene_graph.synchronize_scene_input_values();
            } else {
                refresh_gui_roles();
                components.prune_display_state();
                scene_graph.sync_graph_revision();
                scene_graph.refresh_scene_inputs();
                selection.sync_from_document();
            }
            live_wake_requested.store(
                true, std::memory_order_release);
        });

#if ORL_HAS_EMBEDDED_PYTHON
    std::unique_ptr<ORL::python::EmbeddedPythonHost> embedded_python;
    const auto attach_embedded_live_control = [&] {
        if (embedded_python == nullptr) {
            return;
        }
        ORL::python::EmbeddedLiveControlCallbacks callbacks;
        callbacks.start = [&live_control](
            std::uint16_t port,
            const std::string& token,
            const std::filesystem::path& endpoint_file,
            std::string* error) {
            ORL::viewer_live::LiveControlOptions options;
            options.port = port;
            options.token = token;
            options.endpoint_file = endpoint_file;
            return live_control.start(options, error);
        };
        callbacks.stop = [&live_control] {
            live_control.stop();
        };
        callbacks.running = [&live_control] {
            return live_control.running();
        };
        callbacks.endpoint = [&live_control] {
            const auto& endpoint = live_control.endpoint();
            ORL::python::EmbeddedLiveControlEndpoint result;
            result.host = endpoint.host;
            result.port = endpoint.port;
            result.token = endpoint.token;
            return result;
        };
        embedded_python->set_live_control_callbacks(
            std::move(callbacks));

        ORL::python::EmbeddedViewportCaptureCallbacks capture_callbacks;
        capture_callbacks.capture =
            [&adapter](
                ORL::python::EmbeddedViewportCapture& capture,
                std::string* error) {
                ORL::Rhi::FramebufferReadback readback;
                const auto status = adapter.capture_viewport(readback);
                if (!status) {
                    if (error != nullptr) {
                        *error = status.message;
                    }
                    return false;
                }

                const auto format_name =
                    [](ORL::Rhi::FramebufferPixelFormat format) {
                        switch (format) {
                        case ORL::Rhi::FramebufferPixelFormat::rgba8_unorm:
                            return std::string{"rgba8_unorm"};
                        case ORL::Rhi::FramebufferPixelFormat::rgba8_srgb:
                            return std::string{"rgba8_srgb"};
                        case ORL::Rhi::FramebufferPixelFormat::bgra8_unorm:
                            return std::string{"bgra8_unorm"};
                        case ORL::Rhi::FramebufferPixelFormat::bgra8_srgb:
                            return std::string{"bgra8_srgb"};
                        default:
                            return std::string{"unknown"};
                        }
                    };
                capture.width = readback.extent.width;
                capture.height = readback.extent.height;
                capture.bytes_per_pixel = readback.bytes_per_pixel;
                capture.row_pitch = readback.row_pitch;
                capture.format = format_name(readback.format);
                capture.native_format = readback.native_format;
                capture.frame_serial = readback.frame_serial;
                capture.pixels.resize(readback.pixels.size());
                if (!readback.pixels.empty()) {
                    std::memcpy(
                        capture.pixels.data(),
                        readback.pixels.data(),
                        readback.pixels.size());
                }
                return true;
            };
        embedded_python->set_viewport_capture_callbacks(
            std::move(capture_callbacks));

        ORL::python::EmbeddedMeshBatchCallbacks batch_callbacks;
        batch_callbacks.break_mesh =
            [&scene_mesh_batches](std::string_view mesh_name, std::string* error) {
                if (!scene_mesh_batches.break_mesh(mesh_name)) {
                    if (error != nullptr) {
                        *error = "Unable to break mesh batch for '"
                            + std::string{mesh_name} + "'";
                    }
                    return false;
                }
                return true;
            };
        batch_callbacks.allow_mesh =
            [&scene, &scene_mesh_batches](
                std::string_view mesh_name, std::string* error) {
                if (scene.drawable_mgr == nullptr
                    || !scene_mesh_batches.allow_mesh(
                        mesh_name, *scene.drawable_mgr))
                {
                    if (error != nullptr) {
                        *error = "Unable to restore mesh batching for '"
                            + std::string{mesh_name} + "'";
                    }
                    return false;
                }
                return true;
            };
        batch_callbacks.rebuild =
            [&scene, &scene_mesh_batches](std::string* error) {
                if (scene.drawable_mgr == nullptr
                    || !scene_mesh_batches.rebuild(*scene.drawable_mgr))
                {
                    if (error != nullptr) {
                        *error = "Unable to rebuild scene mesh batches";
                    }
                    return false;
                }
                return true;
            };
        embedded_python->set_mesh_batch_callbacks(std::move(batch_callbacks));
    };
    if (startup.embedded_python) {
        embedded_python = std::make_unique<ORL::python::EmbeddedPythonHost>(
            session);
        std::string python_error;
        if (!embedded_python->initialize(&python_error)) {
            std::cerr << "Failed to initialize embedded Python: "
                      << python_error << '\n';
            controls.detach();
            return 1;
        }
        attach_embedded_live_control();
        if (!startup.embedded_python_script.empty()
            && !embedded_python->run_file(
                startup.embedded_python_script, &python_error))
        {
            std::cerr << "Embedded Python script failed: "
                      << python_error << '\n';
            embedded_python->shutdown();
            controls.detach();
            return 1;
        }
        refresh_gui_roles();
        components.prune_display_state();
        scene_graph.sync_graph_revision();
        scene_graph.refresh_scene_inputs();
        selection.sync_from_document();
    }
#elif !defined(ORL_HAS_EMBEDDED_PYTHON)
    if (startup.embedded_python) {
        std::cerr
            << "This viewer was built without ORL_BUILD_EMBEDDED_PYTHON\n";
        controls.detach();
        return 1;
    }
#endif

#if ORL_USE_QT6 && ORL_HAS_EMBEDDED_PYTHON
    std::unique_ptr<ORL::ScriptEditorWindow> script_editor;
#endif

    if (startup.live_control) {
        ORL::viewer_live::LiveControlOptions live_options;
        live_options.port = startup.live_control_port;
        live_options.token = startup.live_control_token;
        live_options.endpoint_file = startup.live_control_file;
        std::string live_error;
        if (!live_control.start(live_options, &live_error)) {
            std::cerr << "Failed to start live control: "
                      << live_error << '\n';
            controls.detach();
            return 1;
        }
        std::cout << "ORL_LIVE_CONTROL host="
                  << live_control.endpoint().host
                  << " port=" << live_control.endpoint().port
                  << " token=" << live_control.endpoint().token << '\n'
                  << std::flush;
    }

    const bool always_hot =
        viewer_config.update_mode == ORL::ViewerUpdateMode::AlwaysHot;
    bool frame_requested = true;
#if ORL_USE_QT6
    window_backend.add_menu_action(
        "Window", "Script Editor",
        [&] {
#if ORL_HAS_EMBEDDED_PYTHON
            if (embedded_python == nullptr) {
                embedded_python =
                    std::make_unique<ORL::python::EmbeddedPythonHost>(
                        session);
                std::string python_error;
                if (!embedded_python->initialize(&python_error)) {
                    QMessageBox::critical(
                        window_backend.main_window(),
                        QStringLiteral("Embedded Python"),
                        QStringLiteral("Unable to start embedded Python:\n")
                            + QString::fromStdString(python_error));
                    embedded_python.reset();
                    return;
                }
                attach_embedded_live_control();
            }
            if (script_editor == nullptr) {
                script_editor = std::make_unique<ORL::ScriptEditorWindow>(
                    *embedded_python,
                    [&] {
                        if (ORL::runtime_config.evaluate_orl) {
                            scene_graph.synchronize_scene_input_values();
                        } else {
                            refresh_gui_roles();
                            components.prune_display_state();
                            scene_graph.sync_graph_revision();
                            scene_graph.refresh_scene_inputs();
                            selection.sync_from_document();
                        }
                        frame_requested = true;
                    },
                    window_backend.main_window());
                script_editor_focus_root = script_editor.get();
            }
            script_editor->show_and_focus();
            frame_requested = true;
#else
            QMessageBox::information(
                window_backend.main_window(),
                QStringLiteral("Embedded Python"),
                QStringLiteral(
                    "This viewer was built without "
                    "ORL_BUILD_EMBEDDED_PYTHON."));
#endif
        });
#endif
    int exit_code = 0;
    FrameTimingReporter frame_timing;
    while (!adapter.should_close()) {
        if (live_wake_requested.exchange(
                false, std::memory_order_acq_rel))
        {
            frame_requested = true;
        }
        if (live_control.process_pending() != 0) {
            frame_requested = true;
        }
        bool woke_for_event = false;
        if (!always_hot && !frame_requested
            && !controls.has_active_input())
        {
            adapter.wait_events();
            woke_for_event = true;
        }
        if (adapter.should_close()) {
            break;
        }
        adapter.poll_events();
        controls.poll();
        if (live_control.process_pending() != 0) {
            frame_requested = true;
        }
        const bool active_input = controls.has_active_input();
        if (!always_hot && !frame_requested
            && !woke_for_event && !active_input)
        {
            continue;
        }
        frame_requested = false;
        const auto whole_frame_start = std::chrono::steady_clock::now();
        FrameTimingSample timing_sample;
        if (ORL::PickTiming::instance().active()) {
            ORL::PickTiming::instance().begin_pick_frame();
        }

#if ORL_USE_QT6
        const auto scene_input_refresh_start = std::chrono::steady_clock::now();
        // The active graph runtime synchronizes after controller inputs are
        // applied. Authoring mode keeps the catalog current from scene
        // revisions, and rebuilds it only after a structural scene update.
        if (!ORL::runtime_config.evaluate_orl) {
            scene_graph.synchronize_scene_inputs();
        }
        timing_sample.scene_input_refresh_ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now()
                    - scene_input_refresh_start).count();

        const auto node_graph_refresh_start = std::chrono::steady_clock::now();
        if (!ORL::runtime_config.evaluate_orl) {
            if (node_graph_editor != nullptr
                && ORL::runtime_config.evaluation_phase
                    == ORL::OrlEvaluationPhase::AwaitingOrder)
            {
                node_graph_editor->resolve_order_conflicts();
            }
            if (node_graph_editor != nullptr) {
                node_graph_editor->refresh_scene_inputs();
            }
        }
        timing_sample.node_graph_refresh_ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now()
                    - node_graph_refresh_start).count();

        const auto hierarchy_refresh_start = std::chrono::steady_clock::now();
        if (!ORL::runtime_config.evaluate_orl
            && hierarchy_outliner != nullptr)
        {
            hierarchy_outliner->refresh();
        }
        timing_sample.hierarchy_refresh_ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now()
                    - hierarchy_refresh_start).count();

        const auto property_refresh_start = std::chrono::steady_clock::now();
        if (!ORL::runtime_config.evaluate_orl
            && property_editor != nullptr)
        {
            if (panel_has_focus(node_graph_editor)) {
                property_editor->set_context(
                    ORL::PropertyEditor::Context::NodeGraph);
            } else if (panel_has_focus(window_backend.viewport_panel())
                || panel_has_focus(hierarchy_outliner))
            {
                property_editor->set_context(
                    ORL::PropertyEditor::Context::Scene);
            }
            property_editor->refresh();
        }
        timing_sample.property_refresh_ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now()
                    - property_refresh_start).count();
        if (ORL::PickTiming::instance().active()) {
            ORL::PickTiming::instance().note_frame_ui(
                timing_sample.scene_input_refresh_ms,
                timing_sample.node_graph_refresh_ms,
                timing_sample.hierarchy_refresh_ms,
                timing_sample.property_refresh_ms);
        }
        if (ORL::PickTiming::instance().awaiting_ui()) {
            ORL::PickTiming::instance().note_ui_refresh(
                timing_sample.scene_input_refresh_ms,
                timing_sample.node_graph_refresh_ms,
                timing_sample.hierarchy_refresh_ms,
                timing_sample.property_refresh_ms);
        }
#else
        if (ORL::PickTiming::instance().active()) {
            ORL::PickTiming::instance().note_frame_ui(0.0, 0.0, 0.0, 0.0);
        }
        if (ORL::PickTiming::instance().awaiting_ui()) {
            ORL::PickTiming::instance().note_ui_refresh(0.0, 0.0, 0.0, 0.0);
        }
#endif
        ORL::Rhi::FrameState frame;
        const auto rhi_phase_start = std::chrono::steady_clock::now();
        const auto begin_frame_start = rhi_phase_start;
        if (const auto status = viewport.begin_frame(frame); !status) {
            if (status.code == ORL::Rhi::StatusCode::drawable_unavailable) {
                continue;
            }
            std::cerr << "Viewer frame could not begin: " << status.message << '\n';
            exit_code = 1;
            break;
        }
        timing_sample.begin_frame_ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now()
                    - begin_frame_start).count();
        if (ORL::PickTiming::instance().active()) {
            const auto begin_diagnostics = adapter.last_frame_diagnostics();
            ORL::PickTiming::instance().note_begin_frame(
                timing_sample.begin_frame_ms,
                begin_diagnostics.fence_wait_ms,
                begin_diagnostics.acquire_ms,
                begin_diagnostics.image_fence_wait_ms);
        }
        timing_sample.frame_interval_ms =
            static_cast<double>(frame.dt) * 1000.0;

        camera.ratio = static_cast<float>(frame.extent.width) /
                       static_cast<float>(frame.extent.height == 0 ? 1 : frame.extent.height);
        navigator.update_ubo();
        if (const auto status = adapter.set_camera(make_camera_state(camera)); !status) {
            std::cerr << "Viewer camera update failed: " << status.message << '\n';
        }
        if (create_joint.is_active()) {
            create_joint.refresh_preview();
        }
        if (auto* grid = viewport.find_feature(grid_handle)) {
            grid->visible = show_grid && !navigator.orthographic;
        }

        const auto viewport_update_start = std::chrono::steady_clock::now();
        viewport.update(frame);
        timing_sample.viewport_update_ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now()
                    - viewport_update_start).count();
        if (solver_feature != nullptr) {
            timing_sample.solver = solver_feature->diagnostics();
        }
#if ORL_USE_QT6
        sync_graph_editor_evaluation_state();
        if (ORL::runtime_config.evaluation_phase
            == ORL::OrlEvaluationPhase::AwaitingOrder)
        {
            // The next iteration must run the node-graph order resolver
            // before the event-driven loop goes idle.
            frame_requested = true;
        }
#endif
        const auto end_frame_start = std::chrono::steady_clock::now();
        if (const auto status = viewport.end_frame(frame); !status) {
            std::cerr << "Viewer frame could not be submitted: " << status.message << '\n';
            exit_code = 1;
            break;
        }
        timing_sample.end_frame_ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now()
                    - end_frame_start).count();
        timing_sample.rhi = adapter.last_frame_diagnostics();
        const auto frame_end = std::chrono::steady_clock::now();
        timing_sample.whole_frame_ms =
            std::chrono::duration<double, std::milli>(
                frame_end - whole_frame_start).count();
        // vkkk begin_frame waits for the prior Vulkan fence and end_frame
        // records, submits, and presents the current command buffer.
        timing_sample.rhi_phase_ms =
            std::chrono::duration<double, std::milli>(
                frame_end - rhi_phase_start).count();
        frame_timing.record(timing_sample);
        if (ORL::PickTiming::instance().active()) {
            ORL::PickTiming::instance().note_frame(
                timing_sample.viewport_update_ms,
                timing_sample.end_frame_ms,
                timing_sample.whole_frame_ms);
        }
        if (always_hot || active_input
            || ORL::PickTiming::instance().active())
        {
            frame_requested = true;
        }
    }

    live_control.stop();
#if ORL_HAS_EMBEDDED_PYTHON
    if (embedded_python != nullptr) {
        embedded_python->shutdown();
    }
#endif
    if (const auto status = adapter.shutdown(); !status) {
        std::cerr << "Viewer RHI shutdown: " << status.message << '\n';
    }
    controls.detach();
    return exit_code;
}
