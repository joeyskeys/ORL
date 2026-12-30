#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <glm/gtc/matrix_transform.hpp>

#include <ORL/frame_glm.h>
#include "camera_navigator.hpp"
#include "component_manager.hpp"
#include "control_map.hpp"
#include "graph_scene_runtime.hpp"
#include "mesh_frame_conversion.hpp"
#include "ops/create_joint_op.hpp"
#include "ops/delete_op.hpp"
#include "ops/mirror_op.hpp"
#include "ops/transform_mode.hpp"
#include "ops/toggle_controller_attachment_op.hpp"
#include "orlrig/abi.hpp"
#include "orlrig/graph_resources.hpp"
#include "orlrig/locator.hpp"
#include "project_serialization.hpp"
#include "runtime_config.hpp"
#include "scene_graph_context.hpp"

namespace
{

TEST_CASE("camera orbit crosses the pole without a singular basis",
    "[camera][orbit]")
{
    vkkk::Camera diagonal_camera{};
    diagonal_camera.pos = glm::vec3{0.0f, 0.0f, 5.0f};
    diagonal_camera.front = glm::vec3{0.0f, 0.0f, -1.0f};
    diagonal_camera.up = glm::vec3{0.0f, 1.0f, 0.0f};
    ORL::CameraNavigator diagonal_navigator(
        diagonal_camera, ORL::frame_gl, true);
    diagonal_navigator.orbit(30.0f, 20.0f);
    const glm::vec3 semantic_up =
        ORL::frame_world_direction(ORL::frame_gl, ORL::Frame::dir_up);
    const glm::vec3 diagonal_horizon = glm::normalize(
        semantic_up
        - diagonal_camera.front
            * glm::dot(semantic_up, diagonal_camera.front));
    REQUIRE(glm::dot(diagonal_camera.up, diagonal_horizon)
        == Catch::Approx(1.0f).margin(1.0e-4f));
    REQUIRE(std::abs(glm::dot(
        diagonal_camera.front, diagonal_camera.up)) < 1.0e-4f);

    vkkk::Camera camera{};
    camera.pos = glm::vec3{0.0f, 0.0f, 5.0f};
    camera.front = glm::vec3{0.0f, 0.0f, -1.0f};
    camera.up = glm::vec3{0.0f, 1.0f, 0.0f};
    ORL::CameraNavigator navigator(camera, ORL::frame_gl, true);

    for (int step = 0; step < 200; ++step) {
        navigator.orbit(0.0f, 10.0f);
        REQUIRE(std::isfinite(camera.pos.x));
        REQUIRE(std::isfinite(camera.pos.y));
        REQUIRE(std::isfinite(camera.pos.z));
        REQUIRE(std::isfinite(camera.front.x));
        REQUIRE(std::isfinite(camera.front.y));
        REQUIRE(std::isfinite(camera.front.z));
        REQUIRE(std::isfinite(camera.up.x));
        REQUIRE(std::isfinite(camera.up.y));
        REQUIRE(std::isfinite(camera.up.z));
    }

    const glm::vec3 view_direction =
        glm::normalize(navigator.target - camera.pos);
    REQUIRE(glm::length(camera.front) == Catch::Approx(1.0f));
    REQUIRE(glm::length(camera.up) == Catch::Approx(1.0f));
    REQUIRE(glm::length(camera.pos - navigator.target)
        == Catch::Approx(5.0f));
    REQUIRE(glm::dot(camera.front, view_direction)
        == Catch::Approx(1.0f).margin(1.0e-4f));
    REQUIRE(std::abs(glm::dot(camera.front, camera.up))
        < 1.0e-4f);
}

static_assert(requires(ORL::CreateJointOp& operation) {
    operation.enter();
});

struct ModalControlTestOp : ORL::VpOperation<ModalControlTestOp> {
    static constexpr ORL::OpMode kMode = ORL::OpMode::Modal;
    bool engaged = false;
    int evals = 0;

    void on_enter() { engaged = true; }
    void on_eval(const ORL::InputEvent&) { ++evals; }
    bool is_active() const { return engaged; }
    void on_confirm() { engaged = false; }
    void on_cancel() { engaged = false; }
};

class TestWindowBackend final : public vkkk::WindowBackend {
public:
    TestWindowBackend() {
        pointer_state.window_size = size;
        pointer_state.framebuffer_size = size;
    }

    std::vector<const char*> instance_extensions(bool) const override {
        return {};
    }
    VkSurfaceKHR create_surface(VkInstance) override {
        return VK_NULL_HANDLE;
    }
    VkExtent2D framebuffer_size() const override {
        return size;
    }
    VkExtent2D window_size() const override {
        return size;
    }
    void wait_until_visible() override {}
    bool should_close() const override {
        return false;
    }
    void poll_events() override {}
    void wait_events() override {}
    void set_resize_flag(bool*) override {}
    void* native_handle() const override {
        return nullptr;
    }
    vkkk::InputPointer pointer() const override {
        return pointer_state;
    }
    bool mouse_down(vkkk::MouseButton) const override {
        return false;
    }
    bool key_down(vkkk::Key) const override {
        return false;
    }
    std::uint32_t modifiers() const override {
        return 0;
    }

    VkExtent2D size{100, 100};
    vkkk::InputPointer pointer_state{50.0, 50.0};
};

orlgraph::GraphModule make_typed_two_bone_solver_graph()
{
    orlgraph::GraphModule graph;
    graph.module_id = "scene.typed_two_bone_solver";
    graph.add_output(orlgraph::InterfacePort{
        orlgraph::StableId{"status"}, "status",
        orlgraph::PortDirection::Output, orlgraph::LogicalType::int64(),
        orlgraph::Domain::constant(), orlgraph::Shape::scalar(), true,
        std::nullopt, false, "status", {}, {}});

    const auto add_find = [&graph](
        std::string id, std::string definition, std::string name) {
        graph.add_node(orlgraph::NodeInstance{
            orlgraph::StableId{id},
            orlgraph::StableId{definition},
            id,
            {{"name", orlgraph::ConstantValue{
                orlgraph::LogicalType::string(), std::move(name)}}},
            {}, orlgraph::InlinePolicy::Default});
    };
    add_find("root", "orlrig.input.find_joint", "root");
    add_find("mid", "orlrig.input.find_joint", "mid");
    add_find("end", "orlrig.input.find_joint", "end");
    add_find("target", "orlrig.input.find_locator", "target");
    add_find("pole", "orlrig.input.find_locator", "pole");
    graph.add_node(orlgraph::NodeInstance{
        orlgraph::StableId{"solver"},
        orlgraph::StableId{"orlrig.solver.ik_two_bone"},
        "solver", {}, {}, orlgraph::InlinePolicy::Default});

    const auto connect = [&graph](
        std::string source, std::string destination) {
        graph.add_connection(orlgraph::Connection{
            orlgraph::Endpoint::node_port(
                orlgraph::StableId{source},
                orlgraph::StableId{"handle"}),
            orlgraph::Endpoint::node_port(
                orlgraph::StableId{"solver"},
                orlgraph::StableId{destination})});
    };
    connect("root", "root");
    connect("mid", "mid");
    connect("end", "end");
    connect("target", "target");
    connect("pole", "pole");
    graph.add_connection(orlgraph::Connection{
        orlgraph::Endpoint::node_port(
            orlgraph::StableId{"solver"},
            orlgraph::StableId{"status"}),
        orlgraph::Endpoint::graph_output(
            orlgraph::StableId{"status"})});
    return graph;
}

orlgraph::GraphModule make_mesh_copy_solver_graph(
    std::string source_name, std::string destination_name)
{
    orlgraph::GraphModule graph;
    graph.module_id = "scene.mesh_copy_solver";
    graph.add_output(orlgraph::InterfacePort{
        orlgraph::StableId{"status"}, "status",
        orlgraph::PortDirection::Output, orlgraph::LogicalType::int64(),
        orlgraph::Domain::constant(), orlgraph::Shape::scalar(), true,
        std::nullopt, false, "status", {}, {}});

    const auto add_find = [&graph](
        std::string id, std::string name) {
        graph.add_node(orlgraph::NodeInstance{
            orlgraph::StableId{id},
            orlgraph::StableId{"orlrig.input.find_mesh_handle"},
            id,
            {{"name", orlgraph::ConstantValue{
                orlgraph::LogicalType::string(), std::move(name)}}},
            {}, orlgraph::InlinePolicy::Default});
    };
    add_find("source", std::move(source_name));
    add_find("destination", std::move(destination_name));
    graph.add_node(orlgraph::NodeInstance{
        orlgraph::StableId{"copy"},
        orlgraph::StableId{"orlrig.constraint.copy_xform"},
        "copy", {}, {}, orlgraph::InlinePolicy::Default});

    const auto connect_handle = [&graph](
        std::string source, std::string destination) {
        graph.add_connection(orlgraph::Connection{
            orlgraph::Endpoint::node_port(
                orlgraph::StableId{std::move(source)},
                orlgraph::StableId{"handle"}),
            orlgraph::Endpoint::node_port(
                orlgraph::StableId{"copy"},
                orlgraph::StableId{std::move(destination)})});
    };
    connect_handle("source", "source");
    connect_handle("destination", "destination");
    graph.add_connection(orlgraph::Connection{
        orlgraph::Endpoint::node_port(
            orlgraph::StableId{"copy"},
            orlgraph::StableId{"status"}),
        orlgraph::Endpoint::graph_output(
            orlgraph::StableId{"status"})});
    return graph;
}

} // namespace

TEST_CASE("scene graph context owns the active LBS graph",
    "[scene-graph][context]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    const auto joint_id = components.create_joint("root");
    const auto controller_id = components.create_controller("ctrl");
    const auto locator_id = components.create_locator("loc");
    const auto weight_id = components.create_weight("weights");
    const auto deformer_id = components.create_deformer("deformer");
    REQUIRE(scene.add_object("body", "body_mesh"));

    ORL::SceneGraphContext context(scene, components);
    auto graph = orlrig::make_lbs_graph();
    context.set_graph(
        std::move(graph.module), std::move(graph.registry));
    REQUIRE(context.validate().ok());
    REQUIRE(context.has_runtime_node("orlrig.deformer.lbs.capture_bind"));
    REQUIRE(context.has_runtime_node("orlrig.deformer.lbs.evaluate"));
    REQUIRE(context.registry().find("orlrig.input.find_mesh") != nullptr);
    const auto* find_joint =
        context.registry().find("orlrig.input.find_joint");
    const auto* find_locator =
        context.registry().find("orlrig.input.find_locator");
    REQUIRE(context.registry().find("orlrig.input.find_controller")
        == nullptr);
    REQUIRE(context.registry().find("orlrig.input.legacy_find_joint")
        == nullptr);
    REQUIRE(context.registry().find("orlrig.input.legacy_find_locator")
        == nullptr);
    REQUIRE(find_joint != nullptr);
    REQUIRE(find_locator != nullptr);
    REQUIRE(find_joint->outputs.size() == 1);
    REQUIRE(find_locator->outputs.size() == 1);
    REQUIRE(find_joint->output("handle") != nullptr);
    REQUIRE(find_locator->output("handle") != nullptr);
    REQUIRE(find_joint->output("index") == nullptr);
    REQUIRE(find_joint->output("xform") == nullptr);
    REQUIRE(find_locator->output("index") == nullptr);
    REQUIRE(find_locator->output("xform") == nullptr);
    REQUIRE(find_joint->output("handle")->semantic
        == std::string{orlrig::kSceneJointHandleSemantic});
    REQUIRE(find_joint->output("handle")->type
        == orlgraph::LogicalType::handle("orlrig::joint_handle"));
    REQUIRE(find_locator->output("handle")->semantic
        == std::string{orlrig::kSceneLocatorHandleSemantic});
    REQUIRE(find_locator->output("handle")->type
        == orlgraph::LogicalType::handle("orlrig::locator_handle"));

    const auto* copy_xform =
        context.registry().find("orlrig.constraint.copy_xform");
    const auto* auto_weight =
        context.registry().find("orlrig.auto_weight.closest_joint");
    REQUIRE(copy_xform != nullptr);
    REQUIRE(auto_weight != nullptr);
    REQUIRE(copy_xform->output("status") != nullptr);
    REQUIRE(copy_xform->output("result") == nullptr);
    REQUIRE(auto_weight->output("status") != nullptr);

    const auto validation = context.validate();
    const auto capture = std::find(
        validation.schedule.order.begin(), validation.schedule.order.end(),
        orlgraph::StableId{"capture_bind"});
    const auto deform = std::find(
        validation.schedule.order.begin(), validation.schedule.order.end(),
        orlgraph::StableId{"deform"});
    REQUIRE(capture != validation.schedule.order.end());
    REQUIRE(deform != validation.schedule.order.end());
    REQUIRE(capture < deform);

    context.refresh_scene_inputs();
    std::string error;
    REQUIRE(context.graph().input(orlgraph::StableId{"joints"}) == nullptr);
    ORL::exec::GraphInputBinding binding;
    REQUIRE(context.scene_inputs().resolve_binding(
        orlrig::kSceneJointsBinding, binding, &error));
    REQUIRE(binding.kind == ORL::exec::ParameterKind::Buffer);
    REQUIRE(binding.element_count == 1);
    REQUIRE(context.scene_inputs().resolve_element_handle(
        ORL::SceneElementKind::Mesh, "body") == 0);
    REQUIRE(context.scene_inputs().resolve_element_handle(
        ORL::SceneElementKind::Controller, "ctrl").has_value());
    REQUIRE(context.scene_inputs().resolve_element_handle(
        ORL::SceneElementKind::Locator, "loc").has_value());
    ORL::exec::GraphInputBinding controllers;
    REQUIRE(context.scene_inputs().resolve_binding(
        orlrig::kSceneControllersBinding, controllers, &error));
    REQUIRE(controllers.kind == ORL::exec::ParameterKind::Buffer);
    REQUIRE(controllers.element_count == 2);
    ORL::exec::GraphInputBinding locators;
    REQUIRE(context.scene_inputs().resolve_binding(
        orlrig::kSceneLocatorsBinding, locators, &error));
    REQUIRE(locators.kind == ORL::exec::ParameterKind::Buffer);
    REQUIRE(locators.element_count == 1);
    orlgraph::InterfacePort joint_collection;
    joint_collection.id = orlgraph::StableId{"joint_collection"};
    joint_collection.name = "joint_collection";
    joint_collection.type = orlgraph::LogicalType::buffer(
        orlgraph::LogicalType::handle("orlrig::joint_handle"));
    joint_collection.domain = orlgraph::Domain::joint();
    joint_collection.shape = orlgraph::Shape::one("joint_handle_count");
    joint_collection.binding =
        orlrig::scene_joint_handles_by_name_binding("^root$");
    joint_collection.semantic = "scene.joint.handles";
    ORL::exec::GraphInputBinding collection;
    REQUIRE(context.scene_inputs().resolve(
        joint_collection, collection, &error));
    REQUIRE(collection.kind == ORL::exec::ParameterKind::HandleBuffer);
    REQUIRE(collection.element_count == 1);
    const auto* handle_values =
        static_cast<const ORL::exec::HandleValue*>(
            collection.buffer->data());
    REQUIRE(handle_values[0].type_id
        == orlcomp::HandleTypeIdFor("orlrig::joint_handle"));
    REQUIRE(handle_values[0].slot == 0);
    orlgraph::InterfacePort joint_collection_count;
    joint_collection_count.id =
        orlgraph::StableId{"joint_collection_count"};
    joint_collection_count.name = "joint_collection_count";
    joint_collection_count.type = orlgraph::LogicalType::int64();
    joint_collection_count.domain = orlgraph::Domain::constant();
    joint_collection_count.shape = orlgraph::Shape::scalar();
    joint_collection_count.binding =
        orlrig::scene_joint_handle_collection_count_binding("^root$");
    joint_collection_count.semantic = "scene.joint.handle_count";
    ORL::exec::GraphInputBinding collection_count;
    REQUIRE(context.scene_inputs().resolve(
        joint_collection_count, collection_count, &error));
    REQUIRE(collection_count.kind == ORL::exec::ParameterKind::Int64);
    REQUIRE(collection_count.int_value == 1);
    ORL::exec::GraphInputBinding locator_xform;
    REQUIRE(context.scene_inputs().resolve_binding(
        orlrig::scene_locator_xform_binding("loc"),
        locator_xform, &error));
    REQUIRE(locator_xform.kind == ORL::exec::ParameterKind::Buffer);
    REQUIRE(locator_xform.element_count == 1);
    REQUIRE(static_cast<const double*>(locator_xform.buffer->data())[3]
        == Catch::Approx(0.0));

    REQUIRE_FALSE(context.map_input_by_binding(
        "missing", "scene.rig.missing", &error));

    ORL::Selection selection(components, scene);
    ORL::GraphSceneRuntime runtime(
        context, selection, deformer_id, weight_id);
    runtime.request_bind();
    REQUIRE(context.take_operation("bind"));
    REQUIRE_FALSE(context.take_operation("bind"));

    REQUIRE(components.find(joint_id) != nullptr);
    REQUIRE(components.find(controller_id) != nullptr);
    REQUIRE(components.find(locator_id) != nullptr);
}

TEST_CASE("solver graph executes typed IK handles",
    "[scene-graph][runtime][solver][handles]")
{
    const auto previous_device = ORL::runtime_config.device;
    const auto previous_evaluation = ORL::runtime_config.evaluate_orl;
    ORL::runtime_config.device = ORL::ComputeDevice::Cpu;
    ORL::runtime_config.evaluate_orl = true;
    struct EvaluationRestore {
        bool& value;
        bool previous;
        ~EvaluationRestore() { value = previous; }
    } evaluation_restore{
        ORL::runtime_config.evaluate_orl, previous_evaluation};

    vkkk::Scene scene;
    ORL::ComponentManager components;
    auto root_joint = orlviewer::make_identity_joint();
    auto mid_joint = orlviewer::make_identity_joint();
    mid_joint.parent = 0;
    mid_joint.translation[0] = 1.0;
    auto end_joint = orlviewer::make_identity_joint();
    end_joint.parent = 1;
    end_joint.translation[0] = 1.0;
    const auto root = components.create_joint("root", root_joint);
    components.create_joint("mid", mid_joint);
    components.create_joint("end", end_joint);
    components.create_locator(
        "target", orlrig::make_locator(glm::vec3{0.0f, 1.5f, 0.0f}));
    components.create_locator(
        "pole", orlrig::make_locator(glm::vec3{0.0f, 0.0f, 1.0f}));

    ORL::SceneGraphContext context(scene, components);
    orlgraph::NodeRegistry registry;
    std::string registry_error;
    REQUIRE(orlrig::register_rig_node_definitions(
        registry, &registry_error));
    orlgraph::GraphModule deformer;
    deformer.module_id = "scene.empty_deformer";
    context.set_stage_graphs(
        make_typed_two_bone_solver_graph(), std::move(deformer),
        std::move(registry));

    ORL::Selection selection(components, scene);
    ORL::GraphSceneRuntime runtime(
        context, selection, {}, {}, orlgraph::GraphStage::Solver);
    vkkk::Context backend(false);
    runtime.on_update(backend);

    REQUIRE(components.joint(root)->rotation[3]
        != Catch::Approx(1.0));
    ORL::runtime_config.device = previous_device;
}

TEST_CASE("solver graph copies transforms between mesh object handles",
    "[scene-graph][runtime][solver][mesh-handles]")
{
    const auto previous_device = ORL::runtime_config.device;
    const auto previous_evaluation = ORL::runtime_config.evaluate_orl;
    ORL::runtime_config.device = ORL::ComputeDevice::Cpu;
    ORL::runtime_config.evaluate_orl = true;
    struct EvaluationRestore {
        bool& value;
        bool previous;
        ~EvaluationRestore() { value = previous; }
    } evaluation_restore{
        ORL::runtime_config.evaluate_orl, previous_evaluation};

    vkkk::Scene scene;
    ORL::ComponentManager components;
    auto& document = components.document();
    REQUIRE(document.scene().add_mesh({"shared", {}}));
    const auto source = document.scene().add_object(
        "source", "shared",
        glm::translate(glm::mat4{1.0f}, glm::vec3{4.0f, 2.0f, 0.0f}));
    const auto destination = document.scene().add_object(
        "destination", "shared",
        glm::translate(glm::mat4{1.0f}, glm::vec3{-3.0f, 0.0f, 0.0f}));
    REQUIRE(source != 0);
    REQUIRE(destination != 0);

    ORL::SceneGraphContext context(scene, components);
    orlgraph::NodeRegistry registry;
    std::string registry_error;
    REQUIRE(orlrig::register_rig_node_definitions(
        registry, &registry_error));
    orlgraph::GraphModule deformer;
    deformer.module_id = "scene.empty_deformer";
    context.set_stage_graphs(
        make_mesh_copy_solver_graph("source", "destination"),
        std::move(deformer), std::move(registry));

    ORL::Selection selection(components, scene);
    ORL::GraphSceneRuntime runtime(
        context, selection, {}, {}, orlgraph::GraphStage::Solver);
    vkkk::Context backend(false);
    runtime.on_update(backend);

    const auto* result = document.scene().find_object(destination);
    REQUIRE(result != nullptr);
    REQUIRE(result->evaluated_model[3].x == Catch::Approx(4.0f));
    REQUIRE(result->evaluated_model[3].y == Catch::Approx(2.0f));
    REQUIRE(result->model[3].x == Catch::Approx(4.0f));
}

TEST_CASE("independent solver chains compile as separate segments",
    "[scene-graph][runtime][solver][compile]")
{
    const auto previous_device = ORL::runtime_config.device;
    const auto previous_evaluation = ORL::runtime_config.evaluate_orl;
    ORL::runtime_config.device = ORL::ComputeDevice::Cpu;
    ORL::runtime_config.evaluate_orl = true;
    struct EvaluationRestore {
        bool& value;
        bool previous;
        ~EvaluationRestore() { value = previous; }
    } evaluation_restore{
        ORL::runtime_config.evaluate_orl, previous_evaluation};

    vkkk::Scene scene;
    ORL::ComponentManager components;
    auto& document = components.document();
    REQUIRE(document.scene().add_mesh({"shared", {}}));
    const auto source_a = document.scene().add_object(
        "source_a", "shared",
        glm::translate(glm::mat4{1.0f}, glm::vec3{4.0f, 2.0f, 0.0f}));
    const auto destination_a = document.scene().add_object(
        "destination_a", "shared",
        glm::translate(glm::mat4{1.0f}, glm::vec3{-3.0f, 0.0f, 0.0f}));
    const auto source_b = document.scene().add_object(
        "source_b", "shared",
        glm::translate(glm::mat4{1.0f}, glm::vec3{1.0f, 5.0f, 0.0f}));
    const auto destination_b = document.scene().add_object(
        "destination_b", "shared",
        glm::translate(glm::mat4{1.0f}, glm::vec3{0.0f, -2.0f, 0.0f}));
    REQUIRE(source_a != 0);
    REQUIRE(destination_a != 0);
    REQUIRE(source_b != 0);
    REQUIRE(destination_b != 0);

    orlgraph::GraphModule graph;
    graph.module_id = "scene.independent_mesh_copy_solver";
    const auto add_find = [&graph](std::string id, std::string name) {
        graph.add_node(orlgraph::NodeInstance{
            orlgraph::StableId{id},
            orlgraph::StableId{"orlrig.input.find_mesh_handle"},
            id,
            {{"name", orlgraph::ConstantValue{
                orlgraph::LogicalType::string(), std::move(name)}}},
            {}, orlgraph::InlinePolicy::Default});
    };
    const auto add_copy = [&graph](std::string id) {
        graph.add_node(orlgraph::NodeInstance{
            orlgraph::StableId{id},
            orlgraph::StableId{"orlrig.constraint.copy_xform"},
            id, {}, {}, orlgraph::InlinePolicy::Default});
    };
    const auto connect_handle = [&graph](
        std::string source, std::string copy, std::string destination) {
        graph.add_connection(orlgraph::Connection{
            orlgraph::Endpoint::node_port(
                orlgraph::StableId{std::move(source)},
                orlgraph::StableId{"handle"}),
            orlgraph::Endpoint::node_port(
                orlgraph::StableId{std::move(copy)},
                orlgraph::StableId{std::move(destination)})});
    };
    add_find("source_a", "source_a");
    add_find("destination_a", "destination_a");
    add_copy("copy_a");
    connect_handle("source_a", "copy_a", "source");
    connect_handle("destination_a", "copy_a", "destination");
    add_find("source_b", "source_b");
    add_find("destination_b", "destination_b");
    add_copy("copy_b");
    connect_handle("source_b", "copy_b", "source");
    connect_handle("destination_b", "copy_b", "destination");

    ORL::SceneGraphContext context(scene, components);
    orlgraph::NodeRegistry registry;
    std::string registry_error;
    REQUIRE(orlrig::register_rig_node_definitions(
        registry, &registry_error));
    orlgraph::GraphModule deformer;
    deformer.module_id = "scene.empty_deformer";
    context.set_stage_graphs(
        std::move(graph), std::move(deformer), std::move(registry));

    ORL::Selection selection(components, scene);
    ORL::GraphSceneRuntime runtime(
        context, selection, {}, {}, orlgraph::GraphStage::Solver);
    vkkk::Context backend(false);
    runtime.on_update(backend);

    REQUIRE(runtime.diagnostics().segment_count == 2);
    const auto* result_a = document.scene().find_object(destination_a);
    const auto* result_b = document.scene().find_object(destination_b);
    REQUIRE(result_a != nullptr);
    REQUIRE(result_b != nullptr);
    REQUIRE(result_a->evaluated_model[3].x == Catch::Approx(4.0f));
    REQUIRE(result_a->evaluated_model[3].y == Catch::Approx(2.0f));
    REQUIRE(result_b->evaluated_model[3].x == Catch::Approx(1.0f));
    REQUIRE(result_b->evaluated_model[3].y == Catch::Approx(5.0f));
    REQUIRE(runtime.diagnostics().compiled_segment_count == 2);
    REQUIRE(runtime.diagnostics().reused_segment_count == 0);

    const auto source_c = document.scene().add_object(
        "source_c", "shared",
        glm::translate(glm::mat4{1.0f}, glm::vec3{7.0f, 3.0f, 0.0f}));
    const auto destination_c = document.scene().add_object(
        "destination_c", "shared",
        glm::translate(glm::mat4{1.0f}, glm::vec3{-1.0f, -4.0f, 0.0f}));
    REQUIRE(source_c != 0);
    REQUIRE(destination_c != 0);
    context.refresh_scene_inputs();

    auto& solver_graph = context.stage_graph(orlgraph::GraphStage::Solver);
    const auto add_find_c = [&solver_graph](std::string id, std::string name) {
        REQUIRE(solver_graph.add_node(orlgraph::NodeInstance{
            orlgraph::StableId{id},
            orlgraph::StableId{"orlrig.input.find_mesh_handle"},
            id,
            {{"name", orlgraph::ConstantValue{
                orlgraph::LogicalType::string(), std::move(name)}}},
            {}, orlgraph::InlinePolicy::Default}));
    };
    add_find_c("source_c", "source_c");
    add_find_c("destination_c", "destination_c");
    REQUIRE(solver_graph.add_node(orlgraph::NodeInstance{
        orlgraph::StableId{"copy_c"},
        orlgraph::StableId{"orlrig.constraint.copy_xform"},
        "copy_c", {}, {}, orlgraph::InlinePolicy::Default}));
    REQUIRE(solver_graph.add_connection(orlgraph::Connection{
        orlgraph::Endpoint::node_port(
            orlgraph::StableId{"source_c"},
            orlgraph::StableId{"handle"}),
        orlgraph::Endpoint::node_port(
            orlgraph::StableId{"copy_c"},
            orlgraph::StableId{"source"})}));
    REQUIRE(solver_graph.add_connection(orlgraph::Connection{
        orlgraph::Endpoint::node_port(
            orlgraph::StableId{"destination_c"},
            orlgraph::StableId{"handle"}),
        orlgraph::Endpoint::node_port(
            orlgraph::StableId{"copy_c"},
            orlgraph::StableId{"destination"})}));
    context.touch_graph();
    runtime.on_update(backend);

    REQUIRE(runtime.diagnostics().segment_count == 3);
    REQUIRE(runtime.diagnostics().reused_segment_count == 2);
    REQUIRE(runtime.diagnostics().compiled_segment_count == 1);
    const auto* result_c = document.scene().find_object(destination_c);
    REQUIRE(result_c != nullptr);
    REQUIRE(result_c->evaluated_model[3].x == Catch::Approx(7.0f));
    REQUIRE(result_c->evaluated_model[3].y == Catch::Approx(3.0f));

    runtime.request_full_rebuild();
    context.request_evaluation();
    runtime.on_update(backend);
    REQUIRE(runtime.diagnostics().segment_count == 3);
    REQUIRE(runtime.diagnostics().reused_segment_count == 0);
    REQUIRE(runtime.diagnostics().compiled_segment_count == 3);
    ORL::runtime_config.device = previous_device;
}

TEST_CASE("control map selects the first matching operation overload",
    "[controls][polymorphism]")
{
    ORL::ControlMap controls;
    std::string selected;
    controls.bind_op_variant("contextual_bind",
        [](const ORL::InputEvent& event) {
            return event.key == vkkk::Key::A;
        },
        [&selected](const ORL::InputEvent&) {
            selected = "deformer";
        });
    controls.bind_op_variant("contextual_bind",
        [](const ORL::InputEvent& event) {
            return event.key == vkkk::Key::B;
        },
        [&selected](const ORL::InputEvent&) {
            selected = "constraint";
        });

    controls.map(ORL::InputSpec{
        ORL::InputSpec::Type::Key,
        static_cast<int>(vkkk::Key::A),
        static_cast<int>(vkkk::InputAction::Press),
        0,
    }, "contextual_bind");
    controls.map(ORL::InputSpec{
        ORL::InputSpec::Type::Key,
        static_cast<int>(vkkk::Key::B),
        static_cast<int>(vkkk::InputAction::Press),
        0,
    }, "contextual_bind");

    ORL::InputEvent event;
    event.kind = ORL::InputEvent::Kind::Key;
    event.action = vkkk::InputAction::Press;
    event.key = vkkk::Key::A;
    controls.dispatch_event(event);
    REQUIRE(selected == "deformer");

    event.key = vkkk::Key::B;
    controls.dispatch_event(event);
    REQUIRE(selected == "constraint");
}

TEST_CASE("control map scopes viewport edits",
    "[controls][evaluation]")
{
    ORL::ControlMap controls;
    int evaluations = 0;
    int scope_enters = 0;
    int scope_exits = 0;
    struct EditOperation {
        int* evaluations = nullptr;

        void eval(const ORL::InputEvent&) {
            ++*evaluations;
        }
    } operation{&evaluations};

    controls.set_operation_scope_handler(
        [&scope_enters, &scope_exits](std::string_view, bool entering) {
            if (entering) {
                ++scope_enters;
            } else {
                ++scope_exits;
            }
        });
    controls.bind_edit_op("edit", operation);
    controls.map(ORL::InputSpec{
        ORL::InputSpec::Type::Key,
        static_cast<int>(vkkk::Key::A),
        static_cast<int>(vkkk::InputAction::Press),
        0,
    }, "edit");

    ORL::InputEvent event;
    event.kind = ORL::InputEvent::Kind::Key;
    event.action = vkkk::InputAction::Press;
    event.key = vkkk::Key::A;
    controls.dispatch_event(event);

    REQUIRE(evaluations == 1);
    REQUIRE(scope_enters == 1);
    REQUIRE(scope_exits == 1);
}

TEST_CASE("transform axis keys cycle screen world and local spaces",
    "[controls][transform]")
{
    ORL::TransformConstraint constraint;
    ORL::InputEvent event;
    event.kind = ORL::InputEvent::Kind::Key;
    event.action = vkkk::InputAction::Press;

    event.key = vkkk::Key::X;
    REQUIRE(constraint.handle_axis_key(event));
    REQUIRE(constraint.space == ORL::TransformSpace::World);
    REQUIRE(constraint.axis == ORL::TransformAxis::X);

    REQUIRE(constraint.handle_axis_key(event));
    REQUIRE(constraint.space == ORL::TransformSpace::Local);
    REQUIRE(constraint.axis == ORL::TransformAxis::X);

    event.key = vkkk::Key::Y;
    REQUIRE(constraint.handle_axis_key(event));
    REQUIRE(constraint.space == ORL::TransformSpace::Local);
    REQUIRE(constraint.axis == ORL::TransformAxis::Y);

    REQUIRE(constraint.handle_axis_key(event));
    REQUIRE(constraint.space == ORL::TransformSpace::Screen);
    REQUIRE(constraint.axis == ORL::TransformAxis::None);
}

TEST_CASE("control map separates window and panel bindings",
    "[controls][scope]")
{
    ORL::ControlMap controls;
    int window_calls = 0;
    int graph_calls = 0;
    controls.bind_op("window_action",
        [&window_calls](const ORL::InputEvent&) { ++window_calls; });
    controls.bind_op("graph_action",
        [&graph_calls](const ORL::InputEvent&) { ++graph_calls; });

    const ORL::InputSpec input{
        ORL::InputSpec::Type::Key,
        static_cast<int>(vkkk::Key::A),
        static_cast<int>(vkkk::InputAction::Press),
        0,
    };
    controls.map(input, "window_action",
        ORL::BindingScope::Window);
    controls.map(input, "graph_action",
        ORL::BindingScope::Panel, "node_graph");

    ORL::InputEvent event;
    event.kind = ORL::InputEvent::Kind::Key;
    event.action = vkkk::InputAction::Press;
    event.key = vkkk::Key::A;

    controls.set_active_panel("properties");
    controls.dispatch_event(event);
    REQUIRE(window_calls == 1);
    REQUIRE(graph_calls == 0);

    controls.set_active_panel("node_graph");
    controls.dispatch_event(event);
    REQUIRE(window_calls == 2);
    REQUIRE(graph_calls == 1);

    controls.set_active_panel("viewport");
    controls.dispatch_event(event);
    REQUIRE(window_calls == 3);
    REQUIRE(graph_calls == 1);

    controls.set_active_panel(std::string{ORL::kScriptEditorPanel});
    controls.dispatch_event(event);
    REQUIRE(window_calls == 3);
    REQUIRE(graph_calls == 1);
}

TEST_CASE("control map keeps camera navigation live during modal ops",
    "[controls][modal]")
{
    ModalControlTestOp modal;

    int pans = 0;
    int others = 0;
    ORL::ControlMap controls;
    controls.bind_op("create_joint", modal);
    controls.bind_op("camera_pan",
        [&pans](const ORL::InputEvent&) { ++pans; });
    controls.bind_op("select",
        [&others](const ORL::InputEvent&) { ++others; });

    controls.map(ORL::InputSpec{
        ORL::InputSpec::Type::Key,
        static_cast<int>(vkkk::Key::J),
        static_cast<int>(vkkk::InputAction::Press),
        0,
    }, "create_joint");
    const ORL::InputSpec drag{
        ORL::InputSpec::Type::MouseDrag,
        static_cast<int>(vkkk::MouseButton::Middle),
        static_cast<int>(vkkk::InputAction::Press),
        0,
    };
    controls.map(drag, "camera_pan");
    controls.map(drag, "select");

    ORL::InputEvent enter;
    enter.kind = ORL::InputEvent::Kind::Key;
    enter.action = vkkk::InputAction::Press;
    enter.key = vkkk::Key::J;
    controls.dispatch_event(enter);
    REQUIRE(modal.engaged);

    ORL::InputEvent move;
    move.kind = ORL::InputEvent::Kind::MouseDrag;
    move.button = vkkk::MouseButton::Middle;
    controls.dispatch_event(move);
    REQUIRE(pans == 1);
    REQUIRE(others == 0);
    REQUIRE(modal.evals == 1);
}

TEST_CASE("controller attachments preserve target-local transforms",
    "[scene-graph][attachment]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    auto root = orlviewer::make_identity_joint();
    root.translation[0] = 2.0;
    const auto joint_id = components.create_joint("root", root);
    const auto locator_id = components.create_locator(
        "loc", orlrig::make_locator(glm::vec3{10.0f, 0.0f, 0.0f}));
    const auto controller_id = components.create_controller(
        "ctrl", orlrig::make_controller(glm::vec3{4.0f, 0.0f, 0.0f}));
    const auto second_controller = components.create_controller("ctrl2");

    std::string error;
    REQUIRE(components.attach_controller(controller_id, joint_id, &error));
    const auto* attachment =
        components.controller_attachment(controller_id);
    REQUIRE(attachment != nullptr);
    REQUIRE(attachment->target_kind == ORL::AttachmentTargetKind::Joint);
    REQUIRE(attachment->xform[3].x == Catch::Approx(2.0f));
    REQUIRE(components.controller(controller_id)->xform[3].x
        == Catch::Approx(4.0f));
    REQUIRE(components.controller(controller_id)->input_xform[3].x
        == Catch::Approx(0.0f));
    REQUIRE(components.controller_world_xform(controller_id)[3].x
        == Catch::Approx(4.0f));

    glm::mat4 desired{1.0f};
    desired[3] = glm::vec4{5.0f, 0.0f, 0.0f, 1.0f};
    REQUIRE(components.set_controller_world_xform(
        controller_id, desired, &error));
    REQUIRE(components.joint(joint_id)->translation[0]
        == Catch::Approx(2.0));
    REQUIRE(components.controller(controller_id)->xform[3].x
        == Catch::Approx(4.0f));
    REQUIRE(components.controller(controller_id)->input_xform[3].x
        == Catch::Approx(1.0f));
    REQUIRE(components.apply_controller_inputs(&error));
    REQUIRE(components.joint(joint_id)->translation[0]
        == Catch::Approx(3.0));
    REQUIRE(components.controller_world_xform(controller_id)[3].x
        == Catch::Approx(5.0f));

    REQUIRE_FALSE(components.attach_controller(
        second_controller, joint_id, &error));
    REQUIRE_FALSE(components.attach_controller(
        controller_id, second_controller, &error));
    REQUIRE(components.attach_controller(controller_id, locator_id, &error));
    REQUIRE(components.controller_attachment(
        controller_id)->target_kind == ORL::AttachmentTargetKind::Locator);
    REQUIRE(components.controller_attachment(controller_id)->xform
        == glm::mat4{1.0f});
    REQUIRE(components.controller(controller_id)->xform[3].x
        == Catch::Approx(10.0f));
    REQUIRE(components.controller(controller_id)->input_xform
        == glm::mat4{1.0f});
    REQUIRE(components.controller_world_xform(controller_id)[3].x
        == Catch::Approx(10.0f));
    REQUIRE(components.controller_display_world_xform(controller_id)[3].x
        == Catch::Approx(10.0f));
    REQUIRE(components.validate_controller_attachments(&error));

    REQUIRE(components.destroy(locator_id));
    REQUIRE(components.controller_attachment(controller_id) == nullptr);
    REQUIRE(components.controller(controller_id)->xform[3].x
        == Catch::Approx(10.0f));
    REQUIRE(components.attach_controller(controller_id, joint_id, &error));
    REQUIRE(components.detach_controller(controller_id));
    REQUIRE(components.validate_controller_attachments(&error));
}

TEST_CASE("controlled locators reject direct transform edits",
    "[scene-graph][attachment][transform]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    const auto locator = components.create_locator(
        "locator", orlrig::make_locator(glm::vec3{2.0f, 0.0f, 0.0f}));
    const auto controller = components.create_controller(
        "controller", orlrig::make_controller(glm::vec3{2.0f, 0.0f, 0.0f}));
    std::string error;
    REQUIRE(components.attach_controller(controller, locator, &error));
    ORL::SceneGraphContext context(scene, components);
    context.refresh_scene_inputs();
    (void)context.take_change_set();

    glm::mat4 direct_edit{1.0f};
    direct_edit[3] = glm::vec4{8.0f, 0.0f, 0.0f, 1.0f};
    REQUIRE_FALSE(components.set_locator_world_xform(locator, direct_edit));
    REQUIRE(components.locator(locator)->xform[3].x
        == Catch::Approx(2.0f));

    REQUIRE(components.set_controller_world_xform(
        controller, direct_edit, &error));
    REQUIRE(components.locator(locator)->xform[3].x
        == Catch::Approx(8.0f));
    REQUIRE(components.controller(controller)->input_xform
        == glm::mat4{1.0f});
    REQUIRE(components.controller_attachment(controller)->xform
        == glm::mat4{1.0f});
    REQUIRE(components.apply_controller_inputs(&error));
    REQUIRE(components.locator(locator)->xform[3].x
        == Catch::Approx(8.0f));
    context.synchronize_scene_input_values();
    const auto pose_change = context.take_change_set();
    REQUIRE(std::find(
        pose_change.locators.begin(), pose_change.locators.end(), locator)
        != pose_change.locators.end());
    ORL::exec::GraphInputBinding locator_binding;
    REQUIRE(context.scene_inputs().resolve_binding(
        orlrig::kSceneLocatorsBinding, locator_binding, &error));
    REQUIRE(locator_binding.buffer != nullptr);
    const auto* packed_locator =
        static_cast<const double*>(locator_binding.buffer->data());
    REQUIRE(packed_locator != nullptr);
    REQUIRE(packed_locator[3] == Catch::Approx(8.0));

    glm::mat4 setup_edit{1.0f};
    setup_edit[3] = glm::vec4{11.0f, 0.0f, 0.0f, 1.0f};
    REQUIRE(components.set_controller_setup_world_xform(
        controller, setup_edit, &error));
    REQUIRE(components.locator(locator)->xform[3].x
        == Catch::Approx(11.0f));
    REQUIRE_FALSE(components.controller_attachment(
        controller)->input_drives_target);

    const auto parent = components.create_joint("parent");
    const auto parented = components.create_locator(
        "parented", orlrig::make_locator(glm::vec3{3.0f, 0.0f, 0.0f}));
    REQUIRE(components.bind_transform_parent(
        parented, parent, true, true, true, true, &error));
    REQUIRE_FALSE(components.set_locator_world_xform(
        parented, direct_edit));
    REQUIRE(components.locator(parented)->xform[3].x
        == Catch::Approx(3.0f));
}

TEST_CASE("eval posing moves parented locators without editing the blueprint",
    "[scene-graph][transform][evaluation]")
{
    struct EvaluationGuard {
        bool previous = ORL::runtime_config.evaluate_orl;
        explicit EvaluationGuard(bool enabled) {
            ORL::runtime_config.evaluate_orl = enabled;
        }
        ~EvaluationGuard() {
            ORL::runtime_config.evaluate_orl = previous;
        }
    };

    vkkk::Scene scene;
    ORL::ComponentManager components;
    ORL::SceneGraphContext graph(scene, components);
    auto joint_value = orlviewer::make_identity_joint();
    joint_value.translation[0] = 2.0;
    const auto joint = components.create_joint("joint", joint_value);
    const auto locator = components.create_locator(
        "locator", orlrig::make_locator(glm::vec3{1.0f, 0.0f, 0.0f}));
    const auto controller = components.create_controller(
        "controller", orlrig::make_controller(glm::vec3{0.0f, 0.0f, 0.0f}));
    std::string error;
    REQUIRE(components.bind_transform_parent(
        locator, joint, true, true, true, true, &error));
    const float rest_locator_x = components.locator(locator)->xform[3].x;
    const float rest_offset_x =
        components.transform_parent(locator)->local_offset[3].x;
    const auto relation_revision =
        components.rigging().relation_revision();

    graph.begin_pose_session();
    REQUIRE(graph.pose_session_active());

    {
        EvaluationGuard posing(true);
        components.joint(joint)->translation[0] = 9.0;
        glm::mat4 moved{1.0f};
        moved[3] = glm::vec4{6.0f, 0.0f, 0.0f, 1.0f};
        REQUIRE(components.set_locator_world_xform(locator, moved));
        REQUIRE(components.rigging().relation_revision()
            == relation_revision);
        REQUIRE(components.locator(locator)->xform[3].x
            == Catch::Approx(6.0f));
        REQUIRE(components.transform_parent(locator)->local_offset[3].x
            != Catch::Approx(rest_offset_x));

        glm::mat4 controller_world{1.0f};
        controller_world[3] = glm::vec4{4.0f, 0.0f, 0.0f, 1.0f};
        REQUIRE(components.set_controller_world_xform(
            controller, controller_world, &error));
        REQUIRE(components.controller(controller)->input_xform[3].x
            == Catch::Approx(4.0f));

        graph.begin_pose_session();
        REQUIRE(graph.pose_session_active());
    }

    graph.end_pose_session();
    REQUIRE_FALSE(graph.pose_session_active());
    REQUIRE(components.joint(joint)->translation[0] == Catch::Approx(2.0));
    REQUIRE(components.locator(locator)->xform[3].x
        == Catch::Approx(rest_locator_x));
    REQUIRE(components.transform_parent(locator)->local_offset[3].x
        == Catch::Approx(rest_offset_x));
    REQUIRE(components.controller(controller)->input_xform[3].x
        == Catch::Approx(0.0f));
    graph.end_pose_session();
    REQUIRE(components.joint(joint)->translation[0] == Catch::Approx(2.0));
}

TEST_CASE("selection rejects graph-constrained locator edits",
    "[scene-graph][selection][transform]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    const auto locator = components.create_locator(
        "locator", orlrig::make_locator(glm::vec3{2.0f, 0.0f, 0.0f}));
    ORL::Selection selection(components, scene);
    selection.set_locator_edit_predicate(
        [locator](ORL::ComponentId id) { return id != locator; });

    auto attr = selection.dest(ORL::SelectionRef::locator(locator));
    REQUIRE(attr);
    REQUIRE_FALSE(attr.writable());

    glm::mat4 attempted{1.0f};
    attempted[3] = glm::vec4{9.0f, 0.0f, 0.0f, 1.0f};
    REQUIRE_FALSE(attr.set_world_position(glm::vec3{9.0f, 0.0f, 0.0f}));
    REQUIRE_FALSE(attr.set_world_matrix(attempted));
    REQUIRE(components.locator(locator)->xform[3].x
        == Catch::Approx(2.0f));
}

TEST_CASE("attachment toggle accepts controller plus joint context",
    "[scene-graph][attachment][controls]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    const auto joint = components.create_joint("joint");
    const auto controller = components.create_controller("controller");
    ORL::Selection selection(components, scene);
    selection.add(ORL::SelectionRef::controller(controller));
    selection.add(ORL::SelectionRef::joint(joint));

    ORL::ToggleControllerAttachmentOp toggle(components, selection);
    ORL::InputEvent event;
    event.kind = ORL::InputEvent::Kind::Key;
    event.key = vkkk::Key::B;
    event.action = vkkk::InputAction::Press;
    toggle.eval(event);
    REQUIRE(components.controller_attachment(controller) != nullptr);
    toggle.eval(event);
    REQUIRE(components.controller_attachment(controller) == nullptr);
}

TEST_CASE("controller setup scale is not applied to attachment target",
    "[scene-graph][attachment][controller-input]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    const auto joint = components.create_joint("joint");
    orlrig::Controller controller = orlrig::make_controller(
        glm::vec3{4.0f, 0.0f, 0.0f});
    controller.xform[0][0] = 3.0f;
    controller.xform[1][1] = 3.0f;
    controller.xform[2][2] = 3.0f;
    const auto controller_id = components.create_controller(
        "controller", controller);

    std::string error;
    REQUIRE(components.attach_controller(controller_id, joint, &error));
    REQUIRE(components.joint(joint)->scale[0] == Catch::Approx(1.0));
    REQUIRE(components.joint(joint)->scale[1] == Catch::Approx(1.0));
    REQUIRE(components.joint(joint)->scale[2] == Catch::Approx(1.0));
    REQUIRE(components.controller(controller_id)->xform[0][0]
        == Catch::Approx(3.0f));
    REQUIRE(components.controller(controller_id)->input_xform[0][0]
        == Catch::Approx(1.0f));

    ORL::Selection selection(components, scene);
    selection.set(ORL::SelectionRef::controller(controller_id));
    selection.set_controller_input_mode(false);
    glm::mat4 setup_world =
        components.controller_world_xform(controller_id);
    setup_world[0][0] = 5.0f;
    setup_world[1][1] = 5.0f;
    setup_world[2][2] = 5.0f;
    auto setup_attr = selection.dest();
    REQUIRE(setup_attr.set_world_matrix(setup_world));
    REQUIRE(components.joint(joint)->scale[0] == Catch::Approx(1.0));
    REQUIRE(components.controller(controller_id)->input_xform[0][0]
        == Catch::Approx(1.0f));
}

TEST_CASE("C toggles controller attachments from joint or locator selection",
    "[scene-graph][attachment][controls]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    const auto joint = components.create_joint("joint");
    const auto locator = components.create_locator(
        "locator", orlrig::make_locator(glm::vec3{2.0f, 0.0f, 0.0f}));
    ORL::Selection selection(components, scene);
    ORL::ToggleControllerAttachmentOp toggle(components, selection);

    ORL::InputEvent event;
    event.kind = ORL::InputEvent::Kind::Key;
    event.key = vkkk::Key::C;
    event.action = vkkk::InputAction::Press;

    selection.add(ORL::SelectionRef::joint(joint));
    toggle.eval(event);
    const auto joint_controller = components.attached_controller(joint);
    REQUIRE(joint_controller);
    REQUIRE(components.controller_shape(joint_controller)
        == orlviewer::ControllerShape::Circle);
    REQUIRE(components.controller_attachment(joint_controller) != nullptr);
    toggle.eval(event);
    REQUIRE_FALSE(components.attached_controller(joint));
    REQUIRE(components.controller(joint_controller) != nullptr);

    selection.clear();
    selection.add(ORL::SelectionRef::locator(locator));
    toggle.eval(event);
    const auto locator_controller = components.attached_controller(locator);
    REQUIRE(locator_controller);
    REQUIRE(components.controller_attachment(locator_controller) != nullptr);
    toggle.eval(event);
    REQUIRE_FALSE(components.attached_controller(locator));
}

TEST_CASE("control map preserves contextual attachment and curve controls",
    "[controls][attachment]")
{
    ORL::ControlMap controls;
    controls.load_config("resource/config/control_map.json");
    const auto find_key = [&controls](
                              vkkk::Key key, std::uint32_t mods) {
        return std::find_if(controls.bindings().begin(),
            controls.bindings().end(), [key, mods](
                const ORL::ControlBinding& binding) {
            return binding.input.type == ORL::InputSpec::Type::Key
                && binding.input.code == static_cast<int>(key)
                && binding.input.action
                    == static_cast<int>(vkkk::InputAction::Press)
                && binding.input.mods == mods;
        });
    };

    const auto b = find_key(vkkk::Key::B, 0);
    REQUIRE(b != controls.bindings().end());
    REQUIRE(std::find(b->ops.begin(), b->ops.end(),
        "toggle_controller_attachment") != b->ops.end());

    const auto c = find_key(vkkk::Key::C, 0);
    REQUIRE(c != controls.bindings().end());
    REQUIRE(std::find(c->ops.begin(), c->ops.end(),
        "toggle_controller_attachment") != c->ops.end());
    REQUIRE(std::find(c->ops.begin(), c->ops.end(),
        "create_controller") == c->ops.end());

    const auto shift_c = find_key(vkkk::Key::C, vkkk::input_mod::shift);
    REQUIRE(shift_c != controls.bindings().end());
    REQUIRE(std::find(shift_c->ops.begin(), shift_c->ops.end(),
        "cycle_controller_curve") != shift_c->ops.end());

    const auto tab = find_key(vkkk::Key::Tab, 0);
    REQUIRE(tab != controls.bindings().end());
    REQUIRE(std::find(tab->ops.begin(), tab->ops.end(),
        "toggle_orl_evaluation") != tab->ops.end());

    const auto ctrl_tab = find_key(vkkk::Key::Tab, vkkk::input_mod::ctrl);
    REQUIRE(ctrl_tab != controls.bindings().end());
    REQUIRE(std::find(ctrl_tab->ops.begin(), ctrl_tab->ops.end(),
        "rebuild_orl_evaluation") != ctrl_tab->ops.end());

    const auto delete_key = find_key(vkkk::Key::Delete, 0);
    REQUIRE(delete_key != controls.bindings().end());
    REQUIRE(std::find(delete_key->ops.begin(), delete_key->ops.end(),
        "delete_selection") != delete_key->ops.end());
    REQUIRE(delete_key->scope == ORL::BindingScope::Panel);
    REQUIRE(delete_key->panel == "viewport");
    const auto backspace = find_key(vkkk::Key::Backspace, 0);
    REQUIRE(backspace != controls.bindings().end());
    REQUIRE(std::find(backspace->ops.begin(), backspace->ops.end(),
        "delete_selection") != backspace->ops.end());
    const auto hierarchy_delete = std::find_if(
        controls.bindings().begin(), controls.bindings().end(),
        [](const ORL::ControlBinding& binding) {
            return binding.input.type == ORL::InputSpec::Type::Key
                && binding.input.code
                    == static_cast<int>(vkkk::Key::Delete)
                && binding.panel == "hierarchy"
                && std::find(binding.ops.begin(), binding.ops.end(),
                    "delete_selection") != binding.ops.end();
        });
    REQUIRE(hierarchy_delete != controls.bindings().end());
    const auto hierarchy_backspace = std::find_if(
        controls.bindings().begin(), controls.bindings().end(),
        [](const ORL::ControlBinding& binding) {
            return binding.input.type == ORL::InputSpec::Type::Key
                && binding.input.code
                    == static_cast<int>(vkkk::Key::Backspace)
                && binding.panel == "hierarchy"
                && std::find(binding.ops.begin(), binding.ops.end(),
                    "delete_selection") != binding.ops.end();
        });
    REQUIRE(hierarchy_backspace != controls.bindings().end());
    const auto m = find_key(vkkk::Key::M, 0);
    REQUIRE(m != controls.bindings().end());
    REQUIRE(std::find(m->ops.begin(), m->ops.end(), "mirror")
        != m->ops.end());

    const auto j = find_key(vkkk::Key::J, 0);
    REQUIRE(j != controls.bindings().end());
    REQUIRE(std::find(j->ops.begin(), j->ops.end(),
        "create_joint") != j->ops.end());
    const auto e = find_key(vkkk::Key::E, 0);
    REQUIRE(e != controls.bindings().end());
    REQUIRE(std::find(e->ops.begin(), e->ops.end(),
        "extend_joint_chain") != e->ops.end());
    for (const auto& binding : controls.bindings()) {
        if (binding.input.type == ORL::InputSpec::Type::MouseButton
            && binding.input.code
                == static_cast<int>(vkkk::MouseButton::Left))
        {
            REQUIRE(std::find(binding.ops.begin(), binding.ops.end(),
                "create_joint") == binding.ops.end());
        }
    }
}

TEST_CASE("joint chain extension requires exactly one existing joint",
    "[controls][joint-creation]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    const auto joint = components.create_joint("root");
    const auto controller = components.create_controller("controller");
    vkkk::Camera camera{};
    ORL::Selection selection(components, scene);
    ORL::CreateJointOp create_joint(
        components, camera, glm::vec3{}, nullptr, selection);
    ORL::ExtendJointChainOp extend_joint_chain(create_joint);

    selection.set(ORL::SelectionRef::joint(joint));
    extend_joint_chain.enter();
    REQUIRE(extend_joint_chain.active());
    extend_joint_chain.cancel();
    REQUIRE_FALSE(extend_joint_chain.active());

    selection.clear();
    extend_joint_chain.enter();
    REQUIRE_FALSE(extend_joint_chain.active());

    selection.set(ORL::SelectionRef::controller(controller));
    extend_joint_chain.enter();
    REQUIRE_FALSE(extend_joint_chain.active());

    selection.set(ORL::SelectionRef::joint(joint));
    selection.add(ORL::SelectionRef::controller(controller));
    extend_joint_chain.enter();
    REQUIRE_FALSE(extend_joint_chain.active());
}

TEST_CASE("joint creation exposes a cursor preview for J and E modes",
    "[controls][joint-creation]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    const auto root = components.create_joint("root");
    ORL::Selection selection(components, scene);
    vkkk::Camera camera{};
    camera.pos = {0.0f, 0.0f, 5.0f};
    camera.front = {0.0f, 0.0f, -1.0f};
    camera.up = {0.0f, 1.0f, 0.0f};
    camera.ubo_data.view = glm::lookAt(
        camera.pos, camera.pos + camera.front, camera.up);
    camera.ubo_data.proj = glm::perspective(
        glm::radians(60.0f), 1.0f, 0.1f, 100.0f);
    camera.ubo_data.proj[1][1] *= -1.0f;
    TestWindowBackend window;

    ORL::CreateJointOp create_joint(
        components, camera, glm::vec3{}, &window, selection);
    create_joint.enter();
    REQUIRE(create_joint.active());
    REQUIRE(create_joint.preview().visible);
    REQUIRE_FALSE(create_joint.preview().parent);

    ORL::InputEvent move;
    move.kind = ORL::InputEvent::Kind::MouseMove;
    move.x = 75.0;
    move.y = 50.0;
    create_joint.eval(move);
    REQUIRE(create_joint.preview().visible);

    create_joint.cancel();
    REQUIRE_FALSE(create_joint.preview().visible);

    ORL::ExtendJointChainOp extend_joint_chain(create_joint);
    selection.set(ORL::SelectionRef::joint(root));
    extend_joint_chain.enter();
    REQUIRE(extend_joint_chain.active());
    REQUIRE(extend_joint_chain.preview().visible);
    REQUIRE(extend_joint_chain.preview().parent == root);
    extend_joint_chain.cancel();
    REQUIRE_FALSE(extend_joint_chain.preview().visible);
}

TEST_CASE("recursive joint deletion preserves packed hierarchy and detaches controllers",
    "[components][delete]")
{
    ORL::ComponentManager components;

    const auto removed_root = components.create_joint("removed_root");
    auto removed_child_data = orlviewer::make_identity_joint();
    removed_child_data.parent = 0;
    const auto removed_child = components.create_joint(
        "removed_child", removed_child_data);
    auto removed_grandchild_data = orlviewer::make_identity_joint();
    removed_grandchild_data.parent = 1;
    const auto removed_grandchild = components.create_joint(
        "removed_grandchild", removed_grandchild_data);

    const auto surviving_root = components.create_joint("surviving_root");
    auto surviving_child_data = orlviewer::make_identity_joint();
    surviving_child_data.parent = 3;
    const auto surviving_child = components.create_joint(
        "surviving_child", surviving_child_data);

    const auto child_controller = components.create_controller(
        "child_controller");
    REQUIRE(components.attach_controller(child_controller, removed_child));
    REQUIRE(components.destroy_joint_recursive(removed_root));

    REQUIRE(components.find(removed_root) == nullptr);
    REQUIRE(components.find(removed_child) == nullptr);
    REQUIRE(components.find(removed_grandchild) == nullptr);
    REQUIRE(components.joint(surviving_root) != nullptr);
    REQUIRE(components.joint(surviving_child) != nullptr);
    REQUIRE(components.joint(surviving_root)->parent == -1);
    REQUIRE(components.joint(surviving_child)->parent
        == components.joint_index(surviving_root));
    REQUIRE(components.controller(child_controller) != nullptr);
    REQUIRE(components.controller_attachment(child_controller) == nullptr);
    REQUIRE(components.validate_controller_attachments());

    const auto locator = components.create_locator("locator");
    const auto locator_controller = components.create_controller(
        "locator_controller");
    REQUIRE(components.attach_controller(locator_controller, locator));
    REQUIRE(components.destroy(locator));
    REQUIRE(components.controller(locator_controller) != nullptr);
    REQUIRE(components.controller_attachment(locator_controller) == nullptr);
    REQUIRE_FALSE(components.attached_controller(locator));
    REQUIRE(components.validate_controller_attachments());
}

TEST_CASE("delete operation removes selected scene and component elements",
    "[controls][delete]")
{
    vkkk::Scene scene;
    REQUIRE(scene.add_object("mesh_instance", "mesh"));
    ORL::ComponentManager components;

    const auto root = components.create_joint("root");
    auto child_data = orlviewer::make_identity_joint();
    child_data.parent = 0;
    const auto child = components.create_joint("child", child_data);
    const auto locator = components.create_locator("locator");
    const auto controller = components.create_controller("controller");
    REQUIRE(components.attach_controller(controller, locator));

    ORL::Selection selection(components, scene);
    ORL::DeleteOp delete_op(components, scene, selection);
    ORL::InputEvent event;
    event.kind = ORL::InputEvent::Kind::Key;
    event.key = vkkk::Key::Delete;
    event.action = vkkk::InputAction::Press;

    selection.add(ORL::SelectionRef::scene_object("mesh_instance"));
    selection.add(ORL::SelectionRef::controller(controller));
    delete_op.eval(event);

    REQUIRE(scene.find_object("mesh_instance") == nullptr);
    REQUIRE(components.find(controller) == nullptr);
    REQUIRE(components.find(locator) != nullptr);
    REQUIRE_FALSE(components.attached_controller(locator));
    REQUIRE(components.validate_controller_attachments());

    selection.set(ORL::SelectionRef::locator(locator));
    delete_op.eval(event);
    REQUIRE(components.find(locator) == nullptr);

    selection.set(ORL::SelectionRef::joint(root));
    delete_op.eval(event);
    REQUIRE(components.find(root) == nullptr);
    REQUIRE(components.find(child) == nullptr);
    REQUIRE(selection.empty());
}

TEST_CASE("mirror operation copies the selected joint subtree across X",
    "[controls][mirror]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;

    auto root_data = orlviewer::make_identity_joint();
    root_data.translation[0] = 2.0;
    const auto root = components.create_joint("root", root_data);

    auto child_data = orlviewer::make_identity_joint();
    child_data.parent = 0;
    child_data.translation[0] = 1.0;
    const auto child = components.create_joint("child", child_data);

    ORL::Selection selection(components, scene);
    selection.set(ORL::SelectionRef::joint(root));
    ORL::MirrorOp mirror(components, selection);
    mirror.enter();
    REQUIRE(mirror.active());

    ORL::InputEvent event;
    event.kind = ORL::InputEvent::Kind::Key;
    event.action = vkkk::InputAction::Press;
    event.key = vkkk::Key::X;
    mirror.eval(event);

    REQUIRE_FALSE(mirror.active());
    const auto* mirrored_root = components.find("root_mirror");
    const auto* mirrored_child = components.find("child_mirror");
    REQUIRE(mirrored_root != nullptr);
    REQUIRE(mirrored_child != nullptr);
    REQUIRE(components.joint(mirrored_root->id)->parent == -1);
    REQUIRE(components.joint(mirrored_child->id)->parent
        == components.joint_index(mirrored_root->id));

    const auto packed = components.packed_joints();
    const auto root_world = orlviewer::joint_world_matrix(
        packed, components.joint_index(root));
    const auto child_world = orlviewer::joint_world_matrix(
        packed, components.joint_index(child));
    const auto mirrored_root_world = orlviewer::joint_world_matrix(
        packed, components.joint_index(mirrored_root->id));
    const auto mirrored_child_world = orlviewer::joint_world_matrix(
        packed, components.joint_index(mirrored_child->id));
    REQUIRE(glm::vec3{mirrored_root_world[3]}.x
        == Catch::Approx(-glm::vec3{root_world[3]}.x));
    REQUIRE(glm::vec3{mirrored_child_world[3]}.x
        == Catch::Approx(-glm::vec3{child_world[3]}.x));

    REQUIRE(selection.refs().size() == 2);
    REQUIRE(selection.focus() != nullptr);
    REQUIRE(selection.focus()->component == mirrored_root->id);
    for (const auto& ref : selection.refs()) {
        REQUIRE(ref.kind == ORL::SelectionRef::Kind::Joint);
        REQUIRE((ref.component == mirrored_root->id
            || ref.component == mirrored_child->id));
    }
}

TEST_CASE("scene graph commits host-readback joint writeback",
    "[scene-graph][writeback]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    const auto joint_id = components.create_joint("root");
    REQUIRE(scene.add_object("body", "body_mesh"));

    ORL::SceneGraphContext context(scene, components);
    auto graph = orlrig::make_lbs_graph();
    context.set_graph(
        std::move(graph.module), std::move(graph.registry));
    context.refresh_scene_inputs();

    std::string error;
    auto* packed = static_cast<orlrig::Joint*>(
        context.scene_inputs().computed_joints_buffer().data());
    REQUIRE(packed != nullptr);
    packed[0].translation[0] = 3.0;

    REQUIRE_FALSE(context.commit_scene_writes(false, &error));
    REQUIRE(components.joint(joint_id)->translation[0]
        == 0.0);
    REQUIRE(context.commit_scene_writes(true, &error));
    REQUIRE(components.joint(joint_id)->translation[0]
        == 3.0);
}

TEST_CASE("computed joints resolves the shared device buffer",
    "[scene-graph][stages][computed-joints]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    components.create_joint("root");
    components.create_locator("target");

    ORL::SceneGraphContext context(scene, components);
    context.refresh_scene_inputs();
    const auto* descriptor = context.scene_inputs().find(
        orlgraph::StableId{std::string{orlrig::kComputedJointsBinding}});
    REQUIRE(descriptor != nullptr);

    ORL::exec::GraphInputBinding binding;
    std::string error;
    REQUIRE(context.scene_inputs().resolve(
        descriptor->port, binding, &error));
    REQUIRE(binding.buffer != nullptr);
    REQUIRE(binding.device_ptr == 0);

    context.set_computed_joints_device(
        ORL::exec::DeviceBufferView{
            0x1234, orlrig::kJointStride},
        1);
    REQUIRE(context.scene_inputs().resolve(
        descriptor->port, binding, &error));
    REQUIRE(binding.buffer == nullptr);
    REQUIRE(binding.device_ptr == 0x1234);
    REQUIRE(binding.bytes == orlrig::kJointStride);
    REQUIRE(binding.element_count == 1);

    context.clear_computed_joints_device();
    REQUIRE(context.scene_inputs().resolve(
        descriptor->port, binding, &error));
    REQUIRE(binding.buffer != nullptr);
    REQUIRE(binding.device_ptr == 0);

    const auto* locator_descriptor = context.scene_inputs().find(
        orlgraph::StableId{std::string{orlrig::kSceneLocatorsBinding}});
    REQUIRE(locator_descriptor != nullptr);
    ORL::exec::GraphInputBinding locator_binding;
    REQUIRE(context.scene_inputs().resolve(
        locator_descriptor->port, locator_binding, &error));
    REQUIRE(locator_binding.buffer != nullptr);

    context.set_computed_locators_device(
        ORL::exec::DeviceBufferView{
            0x5678, orlrig::kLocatorStride},
        1);
    REQUIRE(context.scene_inputs().resolve(
        locator_descriptor->port, locator_binding, &error));
    REQUIRE(locator_binding.buffer == nullptr);
    REQUIRE(locator_binding.device_ptr == 0x5678);
    REQUIRE(locator_binding.bytes == orlrig::kLocatorStride);
    REQUIRE(locator_binding.element_count == 1);

    context.clear_computed_locators_device();
    REQUIRE(context.scene_inputs().resolve(
        locator_descriptor->port, locator_binding, &error));
    REQUIRE(locator_binding.buffer != nullptr);
    REQUIRE(locator_binding.device_ptr == 0);

    // Joint and locator views are published from one fused device snapshot.
    // Invalidating either arena must invalidate both before the next launch.
    context.set_computed_joints_device(
        ORL::exec::DeviceBufferView{
            0x1234, orlrig::kJointStride},
        1);
    context.set_computed_locators_device(
        ORL::exec::DeviceBufferView{
            0x5678, orlrig::kLocatorStride},
        1);
    context.clear_computed_locators_device();
    REQUIRE(context.scene_inputs().resolve(
        descriptor->port, binding, &error));
    REQUIRE(binding.buffer != nullptr);
    REQUIRE(binding.device_ptr == 0);
}

TEST_CASE("CUDA scene inputs share one packed arena",
    "[scene-graph][inputs][cuda][packed]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    components.create_joint("root");
    components.create_joint("end");
    components.create_locator("target");
    components.create_locator("pole");
    components.create_controller("z_ctrl");
    components.create_controller("a_ctrl");

    ORL::SceneGraphContext context(scene, components);
    context.refresh_scene_inputs();
    REQUIRE(context.scene_inputs().set_cuda_evaluation(true));
    REQUIRE(context.scene_inputs().ensure_cuda_inputs());

    std::string error;
    ORL::exec::GraphInputBinding joints;
    ORL::exec::GraphInputBinding locators;
    ORL::exec::GraphInputBinding target;
    ORL::exec::GraphInputBinding controllers;
    REQUIRE(context.scene_inputs().resolve_binding(
        orlrig::kSceneJointsBinding, joints, &error));
    REQUIRE(context.scene_inputs().resolve_binding(
        orlrig::kSceneLocatorsBinding, locators, &error));
    REQUIRE(context.scene_inputs().resolve_binding(
        orlrig::scene_locator_xform_binding("target"),
        target, &error));
    REQUIRE(context.scene_inputs().resolve_binding(
        orlrig::kSceneControllersBinding, controllers, &error));

    REQUIRE(joints.packed.has_value());
    REQUIRE(locators.packed.has_value());
    REQUIRE(target.packed.has_value());
    REQUIRE(controllers.packed.has_value());
    REQUIRE(joints.packed->data == locators.packed->data);
    REQUIRE(joints.packed->data == target.packed->data);
    REQUIRE(joints.packed->data == controllers.packed->data);
    REQUIRE(joints.packed->storage_bytes
        == sizeof(orlrig::SolverContext)
            + 2 * orlrig::kJointStride
            + 2 * orlrig::kLocatorStride
            + 4 * orlrig::kMatrixStride);
    REQUIRE(joints.packed->bytes == 2 * orlrig::kJointStride);
    REQUIRE(locators.packed->bytes == 2 * orlrig::kLocatorStride);
    REQUIRE(controllers.packed->bytes == 4 * orlrig::kMatrixStride);
    REQUIRE(target.packed->bytes == orlrig::kLocatorStride);
    REQUIRE(target.packed->offset == locators.packed->offset);

    const auto target_id = components.find("target")->id;
    context.set_computed_joints_device(
        ORL::exec::DeviceBufferView{
            0x12340000, 2 * orlrig::kJointStride},
        2);
    context.set_computed_locators_device(
        ORL::exec::DeviceBufferView{
            0x56780000, 2 * orlrig::kLocatorStride},
        2);
    components.locator(target_id)->xform[3][0] += 1.0f;
    context.refresh_scene_inputs();
    REQUIRE(context.scene_inputs().resolve_binding(
        orlrig::kSceneLocatorsBinding, locators, &error));
    REQUIRE(locators.packed.has_value());
    // The target locator and its automatic controller are one logical
    // representation, so both packed sections must be invalidated.
    REQUIRE(locators.packed->dirty_ranges.size() == 2);
    bool locator_dirty = false;
    bool controller_dirty = false;
    for (const auto& range : locators.packed->dirty_ranges) {
        locator_dirty = locator_dirty
            || (range.offset >= locators.packed->offset
                && range.offset < locators.packed->offset
                    + locators.packed->bytes
                && range.bytes == orlrig::kLocatorStride);
        controller_dirty = controller_dirty
            || (range.offset >= controllers.packed->offset
                && range.offset < controllers.packed->offset
                    + controllers.packed->bytes
                && range.bytes == orlrig::kMatrixStride);
    }
    REQUIRE(locator_dirty);
    REQUIRE(controller_dirty);

    REQUIRE(context.scene_inputs().set_cuda_evaluation(false));
    REQUIRE(context.scene_inputs().resolve_binding(
        orlrig::kSceneJointsBinding, joints, &error));
    REQUIRE_FALSE(joints.packed.has_value());
    REQUIRE(joints.buffer != nullptr);
}

TEST_CASE("scene graph context packs the compiled hierarchy layout",
    "[scene-graph][hierarchy][abi]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    const auto root = components.create_joint("root");
    auto child_joint = orlviewer::make_identity_joint();
    child_joint.parent = 0;
    const auto child = components.create_joint("child", child_joint);
    REQUIRE(root);
    REQUIRE(child);

    ORL::SceneGraphContext context(scene, components);
    std::string error;
    REQUIRE(context.ensure_hierarchy_plan(&error));
    REQUIRE(context.hierarchy_context().joint_count == 2);
    REQUIRE(context.hierarchy_data().count() > 0);
    REQUIRE(context.hierarchy_context().data_count
        == static_cast<std::int64_t>(context.hierarchy_data().count()));

    const auto first_signature = context.hierarchy_plan()
        ->topology_revision;
    REQUIRE(context.ensure_hierarchy_plan(&error));
    REQUIRE(context.hierarchy_plan()->topology_revision == first_signature);

    auto replacement = orlviewer::make_identity_joint();
    replacement.parent = -1;
    REQUIRE(components.joint(child) != nullptr);
    *components.joint(child) = replacement;
    REQUIRE(context.ensure_hierarchy_plan(&error));
    REQUIRE(context.hierarchy_plan()->topology_revision != first_signature);
    REQUIRE(context.hierarchy_context().joint_count == 2);
}

TEST_CASE("scene graph change sets separate pose edits from topology edits",
    "[scene-graph][partial][changes]")
{
    ORL::ChangeSet uncategorized_pose;
    uncategorized_pose.pose_revision = 1;
    REQUIRE_FALSE(uncategorized_pose.empty());

    vkkk::Scene scene;
    ORL::ComponentManager components;
    const auto root = components.create_joint("root");
    const auto locator = components.create_locator("target");
    ORL::SceneGraphContext context(scene, components);
    std::string error;
    REQUIRE(context.ensure_hierarchy_plan(&error));
    (void)context.take_change_set();

    const auto before = context.take_change_set().generation;
    REQUIRE(components.locator(locator) != nullptr);
    components.locator(locator)->xform[3].x = 2.0f;
    context.refresh_scene_inputs();
    const auto pose_change = context.take_change_set();
    REQUIRE(std::find(pose_change.locators.begin(),
        pose_change.locators.end(), locator) != pose_change.locators.end());
    REQUIRE_FALSE(pose_change.plan_invalidated);
    REQUIRE(pose_change.generation > before);

    auto child = orlviewer::make_identity_joint();
    child.parent = 0;
    REQUIRE(components.create_joint("child", child));
    context.refresh_scene_inputs();
    const auto topology_change = context.take_change_set();
    REQUIRE(topology_change.plan_invalidated);
    REQUIRE(topology_change.full_evaluation);
    REQUIRE(topology_change.topology_revision
        > pose_change.topology_revision);
    REQUIRE(root);
}

TEST_CASE("eval value sync updates packed pose without rebuilding catalog",
    "[scene-graph][eval][pose-sync]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    const auto locator = components.create_locator("target");
    ORL::SceneGraphContext context(scene, components);
    context.refresh_scene_inputs();
    (void)context.take_change_set();

    const auto catalog_revision = context.scene_input_revision();
    glm::mat4 moved{1.0f};
    moved[3].x = 2.0f;
    REQUIRE(components.set_locator_world_xform(locator, moved));

    context.synchronize_scene_input_values();
    REQUIRE(context.scene_input_revision() == catalog_revision);
    const auto pose_change = context.take_change_set();
    REQUIRE(std::find(
        pose_change.locators.begin(), pose_change.locators.end(), locator)
        != pose_change.locators.end());

    std::string error;
    ORL::exec::GraphInputBinding binding;
    REQUIRE(context.scene_inputs().resolve_binding(
        orlrig::kSceneLocatorsBinding, binding, &error));
    REQUIRE(binding.buffer != nullptr);
    const auto* packed =
        static_cast<const double*>(binding.buffer->data());
    REQUIRE(packed != nullptr);
    REQUIRE(packed[3] == Catch::Approx(2.0));

    context.synchronize_scene_input_values();
    REQUIRE(context.take_change_set().empty());
    REQUIRE(context.scene_input_revision() == catalog_revision);
}

TEST_CASE("edit-mode scene input sync rebuilds only after scene updates",
    "[scene-graph][edit][scene-inputs]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    const auto locator = components.create_locator("target");
    REQUIRE(locator);

    ORL::SceneGraphContext context(scene, components);
    context.refresh_scene_inputs();
    (void)context.take_change_set();

    const auto catalog_revision = context.scene_input_revision();
    context.synchronize_scene_inputs();
    REQUIRE(context.scene_input_revision() == catalog_revision);
    REQUIRE(context.take_change_set().empty());

    glm::mat4 moved{1.0f};
    moved[3].x = 4.0f;
    REQUIRE(components.set_locator_world_xform(locator, moved));
    context.synchronize_scene_inputs();
    REQUIRE(context.scene_input_revision() == catalog_revision);

    std::string error;
    ORL::exec::GraphInputBinding locator_binding;
    REQUIRE(context.scene_inputs().resolve_binding(
        orlrig::kSceneLocatorsBinding, locator_binding, &error));
    REQUIRE(locator_binding.buffer != nullptr);
    const auto* packed_locator =
        static_cast<const double*>(locator_binding.buffer->data());
    REQUIRE(packed_locator != nullptr);
    REQUIRE(packed_locator[3] == Catch::Approx(4.0));

    const auto added = components.create_locator("added");
    REQUIRE(added);
    REQUIRE(context.scene_input_revision() == catalog_revision);
    context.synchronize_scene_inputs();
    REQUIRE(context.scene_input_revision() > catalog_revision);
    REQUIRE(context.scene_inputs().resolve_binding(
        orlrig::kSceneLocatorsBinding, locator_binding, &error));
    REQUIRE(locator_binding.element_count == 2);

    auto& document = components.document();
    REQUIRE(document.scene().add_mesh({"body_mesh", {}}));
    REQUIRE(scene.add_object("body", "body_mesh"));
    REQUIRE(document.scene().add_object("body", "body_mesh") != 0);
    REQUIRE(context.scene_inputs().find(orlgraph::StableId{
        ORL::scene_mesh_handle_binding("body")}) == nullptr);
    context.synchronize_scene_inputs();
    REQUIRE(context.scene_inputs().find(orlgraph::StableId{
        ORL::scene_mesh_handle_binding("body")}) != nullptr);
    const auto after_mesh_revision = context.scene_input_revision();
    context.synchronize_scene_inputs();
    REQUIRE(context.scene_input_revision() == after_mesh_revision);
    REQUIRE(context.scene_inputs().find(orlgraph::StableId{
        ORL::scene_mesh_handle_binding("body")}) != nullptr);
}

TEST_CASE("stable scene handles survive packed index changes",
    "[scene-graph][handles]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    const auto first_joint = components.create_joint("first");
    const auto second_joint = components.create_joint("second");
    const auto first_controller = components.create_controller("z_ctrl");
    const auto second_controller = components.create_controller("a_ctrl");

    ORL::SceneGraphContext context(scene, components);
    const auto initial_revision = context.scene_input_revision();
    const auto second_handle =
        context.scene_inputs().resolve_element_handle(
            ORL::SceneElementKind::Joint, "second");
    REQUIRE(second_handle.has_value());

    std::string error;
    ORL::exec::GraphInputBinding binding;
    REQUIRE(context.scene_inputs().resolve_binding(
        orlrig::kSceneJointsBinding, binding, &error));
    REQUIRE(binding.buffer != nullptr);
    auto* packed = static_cast<orlrig::Joint*>(binding.buffer->data());
    REQUIRE(packed != nullptr);
    packed[1].translation[0] = 9.0;

    REQUIRE(components.destroy(first_joint));
    REQUIRE(context.scene_inputs().resolve_element_handle(
        ORL::SceneElementKind::Joint, "second") == *second_handle);

    // The buffer still carries the old stable-ID order, so writeback must
    // resolve its entries by ID rather than using the new packed positions.
    REQUIRE(context.commit_scene_writes(true, &error));
    REQUIRE(components.joint(second_joint)->translation[0] == 9.0);

    REQUIRE(components.rename(first_controller, "b_ctrl"));
    REQUIRE(components.rename(second_controller, "z_ctrl_2"));
    context.refresh_scene_inputs();
    REQUIRE(context.scene_input_revision() > initial_revision);
}

TEST_CASE("joint reparenting preserves world transform and rejects cycles",
    "[components][hierarchy][reparent]")
{
    ORL::ComponentManager components;
    auto root_data = orlviewer::make_identity_joint();
    root_data.translation[0] = 2.0;
    const auto root = components.create_joint("root", root_data);

    auto child_data = orlviewer::make_identity_joint();
    child_data.parent = 0;
    child_data.translation[0] = 1.0;
    const auto child = components.create_joint("child", child_data);

    auto alternate_data = orlviewer::make_identity_joint();
    alternate_data.translation[0] = 5.0;
    const auto alternate = components.create_joint(
        "alternate", alternate_data);

    REQUIRE(root);
    REQUIRE(child);
    REQUIRE(alternate);

    const auto before = components.packed_joints();
    const auto child_index = components.joint_index(child);
    REQUIRE(child_index >= 0);
    const auto world_before = orlviewer::joint_world_matrix(
        before, child_index);

    std::string error;
    REQUIRE(components.set_joint_parent(
        child, alternate, true, &error));
    const auto after = components.packed_joints();
    const auto world_after = orlviewer::joint_world_matrix(
        after, components.joint_index(child));
    REQUIRE(world_after[3].x == Catch::Approx(world_before[3].x));
    REQUIRE(components.joint(child)->parent
        == components.joint_index(alternate));
    REQUIRE(components.joint(child)->translation[0]
        == Catch::Approx(-2.0));

    REQUIRE_FALSE(components.set_joint_parent(
        alternate, child, true, &error));
    REQUIRE(error.find("cycle") != std::string::npos);
}

TEST_CASE("clearing a locator parent preserves its current world transform",
    "[components][hierarchy][reparent]")
{
    ORL::ComponentManager components;
    auto parent_data = orlviewer::make_identity_joint();
    parent_data.translation[0] = 5.0;
    const auto parent = components.create_joint("parent", parent_data);
    const auto locator = components.create_locator(
        "locator", orlrig::make_locator(glm::vec3{7.0f, 0.0f, 0.0f}));

    std::string error;
    REQUIRE(components.bind_transform_parent(
        locator, parent, true, true, true, true, &error));
    REQUIRE(components.clear_transform_parent(locator, true));
    REQUIRE(components.locator(locator)->xform[3].x
        == Catch::Approx(7.0f));
    REQUIRE(components.transform_parent(locator) == nullptr);
}

TEST_CASE("new project reset clears both staged graph documents",
    "[scene-graph][project]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    ORL::SceneGraphContext context(scene, components);

    orlgraph::GraphModule solver;
    solver.module_id = "old.solver";
    REQUIRE(solver.add_node(orlgraph::NodeInstance{
        orlgraph::StableId{"solver_node"},
        orlgraph::StableId{"test.node"},
        "solver_node", {}, {}, orlgraph::InlinePolicy::Default}));

    orlgraph::GraphModule deformer;
    deformer.module_id = "old.deformer";
    REQUIRE(deformer.add_node(orlgraph::NodeInstance{
        orlgraph::StableId{"deformer_node"},
        orlgraph::StableId{"test.node"},
        "deformer_node", {}, {}, orlgraph::InlinePolicy::Default}));

    context.set_stage_graphs(
        std::move(solver), std::move(deformer), orlgraph::NodeRegistry{});
    context.request_operation("bind");
    context.begin_pose_session();

    context.reset_project_graphs();

    REQUIRE(context.has_stage_graphs());
    REQUIRE(context.stage_graph(orlgraph::GraphStage::Solver)
        .nodes().empty());
    REQUIRE(context.stage_graph(orlgraph::GraphStage::Deformer)
        .nodes().empty());
    REQUIRE(context.stage_graph(orlgraph::GraphStage::Solver).module_id
        == "orl.project.solver");
    REQUIRE(context.stage_graph(orlgraph::GraphStage::Deformer).module_id
        == "orl.project.deformer");
    REQUIRE_FALSE(context.take_operation("bind"));
    REQUIRE_FALSE(context.pose_session_active());
}

TEST_CASE("runtime coordinate-frame switch converts all authoritative rig data",
    "[scene-graph][coordinate-frame]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    REQUIRE(scene.add_object("object", "mesh"));
    scene.find_object("object")->model =
        glm::translate(glm::mat4{1.0f}, glm::vec3{1.0f, 2.0f, 3.0f});

    auto root_value = orlviewer::make_identity_joint();
    root_value.translation[0] = 2.0;
    root_value.translation[1] = 1.0;
    const auto root = components.create_joint("root", root_value);
    auto child_value = orlviewer::make_identity_joint();
    child_value.parent = 0;
    child_value.translation[0] = 1.5;
    const auto child = components.create_joint("child", child_value);
    const auto locator = components.create_locator(
        "locator", orlrig::make_locator(glm::vec3{4.0f, 2.0f, 3.0f}));
    const auto parented_locator = components.create_locator(
        "parented", orlrig::make_locator(glm::vec3{5.0f, 2.0f, 3.0f}));
    const auto controller = components.create_controller(
        "controller", orlrig::make_controller(glm::vec3{3.0f, 2.0f, 1.0f}));
    REQUIRE(components.bind_transform_parent(
        parented_locator, root, true, true, true, true));
    std::string error;
    REQUIRE(components.attach_controller(controller, root, &error));

    const auto deformer = components.create_deformer("deformer");
    auto* deformer_data = components.deformer(deformer);
    REQUIRE(deformer_data != nullptr);
    REQUIRE(deformer_data->bind_positions.resize(1));
    auto* bind_point = static_cast<double*>(
        deformer_data->bind_positions.data());
    bind_point[0] = 1.0;
    bind_point[1] = 2.0;
    bind_point[2] = 3.0;
    bind_point[3] = 0.0;
    REQUIRE(deformer_data->inverse_binds.resize(1));
    auto* inverse_bind = static_cast<double*>(
        deformer_data->inverse_binds.data());
    for (int index = 0; index < 16; ++index) {
        inverse_bind[index] = index % 5 == 0 ? 1.0 : 0.0;
    }
    deformer_data->bind_model =
        glm::translate(glm::mat4{1.0f}, glm::vec3{2.0f, 0.0f, 1.0f});

    const auto before_joints = components.packed_joints();
    const auto before_root_world = orlviewer::joint_world_matrix(
        before_joints, components.joint_index(root));
    const auto before_child_world = orlviewer::joint_world_matrix(
        before_joints, components.joint_index(child));
    const auto before_locator = components.locator(locator)->xform;
    const auto before_parent_offset =
        components.transform_parent(parented_locator)->local_offset;
    const auto before_controller =
        components.controller(controller)->xform;
    const auto before_controller_input =
        components.controller(controller)->input_xform;
    const auto before_attachment =
        components.controller_attachment(controller)->xform;
    const auto before_object =
        scene.find_object("object")->model;
    const auto before_bind_model = deformer_data->bind_model;
    glm::mat4 before_inverse_bind{1.0f};
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) {
            before_inverse_bind[column][row] = static_cast<float>(
                inverse_bind[row * 4 + column]);
        }
    }
    const glm::vec3 before_bind_point{
        static_cast<float>(bind_point[0]),
        static_cast<float>(bind_point[1]),
        static_cast<float>(bind_point[2])};

    ORL::SceneGraphContext context(scene, components, ORL::frame_gl);
    REQUIRE(context.ensure_hierarchy_plan(&error));
    REQUIRE(context.ensure_transform_hierarchy_plan(&error));
    REQUIRE(context.transform_hierarchy_plan().has_value());
    const auto scene_input_revision = context.scene_input_revision();
    bool prepared = false;
    bool refreshed = false;
    context.set_frame_switch_prepare_callback(
        [&prepared](std::string*) {
            prepared = true;
            return true;
        });
    context.set_frame_switch_refresh_callback(
        [&refreshed](const ORL::Frame& from, const ORL::Frame& to,
            std::string*) {
            refreshed = from.same_basis(ORL::frame_gl)
                && to.same_basis(ORL::frame_dx);
            return true;
        });
    context.set_computed_joints_device(
        ORL::exec::DeviceBufferView{0x1234, orlrig::kJointStride}, 1);
    context.set_computed_locators_device(
        ORL::exec::DeviceBufferView{0x5678, orlrig::kLocatorStride}, 1);
    context.set_computed_solver_context_device(
        ORL::exec::DeviceBufferView{0x9abc, orlrig::kSolverContextStride});
    REQUIRE(context.switch_coordinate_frame(ORL::frame_dx, &error));
    REQUIRE(prepared);
    REQUIRE(refreshed);
    REQUIRE(context.coordinate_frame().same_basis(ORL::frame_dx));
    REQUIRE(context.scene_input_revision() != scene_input_revision);
    REQUIRE_FALSE(context.transform_hierarchy_plan().has_value());
    REQUIRE(context.stage_channels().coordinate_frame_revision()
        == context.coordinate_frame_revision());
    REQUIRE_FALSE(context.computed_joints_device().has_value());
    REQUIRE_FALSE(context.computed_locators_device().has_value());
    REQUIRE_FALSE(context.computed_solver_context_device().has_value());
    REQUIRE_FALSE(context.stage_channels().device_view(
        orlgraph::StableId{std::string{orlrig::kComputedJointsBinding}})
        .has_value());
    REQUIRE_FALSE(context.stage_channels().device_view(
        orlgraph::StableId{"stage.rig.computed_locators"}).has_value());
    REQUIRE_FALSE(context.stage_channels().device_view(
        orlgraph::StableId{"stage.rig.solver_context"}).has_value());
    REQUIRE(context.ensure_transform_hierarchy_plan(&error));

    const auto expected_root = ORL::frame_convert_matrix(
        ORL::frame_gl, ORL::frame_dx, before_root_world);
    const auto expected_child = ORL::frame_convert_matrix(
        ORL::frame_gl, ORL::frame_dx, before_child_world);
    const auto after_joints = components.packed_joints();
    REQUIRE(glm::length(glm::vec3{
        orlviewer::joint_world_matrix(
            after_joints, components.joint_index(root))[3]
        - expected_root[3]}) < 1.0e-4f);
    REQUIRE(glm::length(glm::vec3{
        orlviewer::joint_world_matrix(
            after_joints, components.joint_index(child))[3]
        - expected_child[3]}) < 1.0e-4f);
    REQUIRE(glm::length(
        glm::vec3{components.locator(locator)->xform[3]}
        - glm::vec3{ORL::frame_convert_matrix(
            ORL::frame_gl, ORL::frame_dx, before_locator)[3]})
        < 1.0e-4f);
    REQUIRE(components.controller(controller)->xform
        == ORL::frame_convert_matrix(
            ORL::frame_gl, ORL::frame_dx, before_controller));
    REQUIRE(components.controller(controller)->input_xform
        == ORL::frame_convert_matrix(
            ORL::frame_gl, ORL::frame_dx, before_controller_input));
    REQUIRE(components.controller_attachment(controller)->xform
        == ORL::frame_convert_matrix(
            ORL::frame_gl, ORL::frame_dx, before_attachment));
    REQUIRE(components.transform_parent(parented_locator)->local_offset
        == ORL::frame_convert_matrix(
            ORL::frame_gl, ORL::frame_dx, before_parent_offset));
    REQUIRE(deformer_data->bind_model
        == ORL::frame_convert_matrix(
            ORL::frame_gl, ORL::frame_dx, before_bind_model));
    REQUIRE(scene.find_object("object")->model
        == ORL::frame_convert_matrix(
            ORL::frame_gl, ORL::frame_dx, before_object));
    glm::mat4 after_inverse_bind{1.0f};
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) {
            after_inverse_bind[column][row] = static_cast<float>(
                inverse_bind[row * 4 + column]);
        }
    }
    REQUIRE(after_inverse_bind
        == ORL::frame_convert_matrix(
            ORL::frame_gl, ORL::frame_dx, before_inverse_bind));
    REQUIRE(glm::length(glm::vec3{
        static_cast<float>(bind_point[0]),
        static_cast<float>(bind_point[1]),
        static_cast<float>(bind_point[2])}
        - ORL::frame_convert_point(
            ORL::frame_gl, ORL::frame_dx, before_bind_point))
        < 1.0e-4f);

    REQUIRE(context.switch_coordinate_frame(ORL::frame_gl, &error));
    REQUIRE(context.coordinate_frame().same_basis(ORL::frame_gl));
    REQUIRE(glm::length(glm::vec3{
        components.locator(locator)->xform[3]
        - before_locator[3]}) < 1.0e-4f);
    REQUIRE(components.controller(controller)->xform
        == before_controller);
    REQUIRE(deformer_data->bind_model == before_bind_model);
}

TEST_CASE("coordinate-frame switch rolls back when viewer refresh fails",
    "[scene-graph][coordinate-frame][rollback]")
{
    vkkk::Scene scene;
    ORL::ComponentManager components;
    REQUIRE(scene.add_object("object", "mesh"));
    const glm::mat4 before_object =
        glm::translate(glm::mat4{1.0f}, glm::vec3{1.0f, 2.0f, 3.0f});
    scene.find_object("object")->model = before_object;
    const auto locator = components.create_locator(
        "locator", orlrig::make_locator(glm::vec3{4.0f, 2.0f, 3.0f}));
    const glm::mat4 before_locator = components.locator(locator)->xform;

    ORL::SceneGraphContext context(scene, components, ORL::frame_gl);
    std::size_t refresh_calls = 0;
    context.set_frame_switch_refresh_callback(
        [&refresh_calls](const ORL::Frame& from, const ORL::Frame& to,
            std::string* error) {
            ++refresh_calls;
            if (from.same_basis(ORL::frame_gl)
                && to.same_basis(ORL::frame_dx))
            {
                if (error != nullptr) {
                    *error = "test viewer refresh failure";
                }
                return false;
            }
            return from.same_basis(ORL::frame_dx)
                && to.same_basis(ORL::frame_gl);
        });

    std::string error;
    REQUIRE_FALSE(context.switch_coordinate_frame(
        ORL::frame_dx, &error));
    REQUIRE(error.find("test viewer refresh failure") != std::string::npos);
    REQUIRE(context.coordinate_frame().same_basis(ORL::frame_gl));
    REQUIRE(scene.find_object("object")->model == before_object);
    REQUIRE(components.locator(locator)->xform == before_locator);
    REQUIRE(refresh_calls == 2);
}

TEST_CASE("mesh frame conversion updates positions normals and winding",
    "[scene-graph][coordinate-frame][mesh]")
{
    vkkk::Mesh mesh({vkkk::VERTEX, vkkk::NORMAL});
    mesh.vcnt = 3;
    mesh.icnt = 1;
    mesh.vbuf = new float[mesh.vcnt * mesh.comp_size]{
        1.0f, 2.0f, 3.0f, 0.0f, 0.0f, 1.0f,
        4.0f, 5.0f, 6.0f, 0.0f, 1.0f, 0.0f,
        7.0f, 8.0f, 9.0f, 1.0f, 0.0f, 0.0f,
    };
    mesh.ibuf = new std::uint32_t[3]{0, 1, 2};
    mesh.loaded = true;

    REQUIRE(ORL::convert_mesh_to_frame(
        mesh, ORL::frame_gl, ORL::frame_dx));
    REQUIRE(mesh.vbuf[2] == Catch::Approx(-3.0f));
    REQUIRE(mesh.vbuf[5] == Catch::Approx(-1.0f));
    REQUIRE(mesh.ibuf[0] == 0);
    REQUIRE(mesh.ibuf[1] == 2);
    REQUIRE(mesh.ibuf[2] == 1);

    REQUIRE(ORL::convert_mesh_to_frame(
        mesh, ORL::frame_dx, ORL::frame_gl));
    REQUIRE(mesh.vbuf[2] == Catch::Approx(3.0f));
    REQUIRE(mesh.vbuf[5] == Catch::Approx(1.0f));
    REQUIRE(mesh.ibuf[0] == 0);
    REQUIRE(mesh.ibuf[1] == 1);
    REQUIRE(mesh.ibuf[2] == 2);
}

TEST_CASE("project persistence restores the active coordinate frame",
    "[scene-graph][project][coordinate-frame]")
{
    const auto path = std::filesystem::temp_directory_path()
        / "orl_coordinate_frame_project_test.json";

    vkkk::Scene source_scene;
    ORL::ComponentManager source_components;
    const auto source_weight = source_components.create_weight("weights");
    const auto source_deformer =
        source_components.create_deformer("deformer");
    ORL::SceneGraphContext source_context(
        source_scene, source_components, ORL::frame_dx);
    source_context.set_stage_graphs(
        orlgraph::GraphModule{}, orlgraph::GraphModule{},
        orlgraph::NodeRegistry{});

    const auto saved = ORL::save_project_json(
        path.string(), source_context, source_components,
        source_weight, source_deformer);
    REQUIRE(saved.ok);
    REQUIRE(saved.coordinate_frame_present);
    REQUIRE(saved.coordinate_frame.same_basis(ORL::frame_dx));

    vkkk::Scene loaded_scene;
    ORL::ComponentManager loaded_components;
    const auto loaded_weight = loaded_components.create_weight("weights");
    const auto loaded_deformer =
        loaded_components.create_deformer("deformer");
    ORL::SceneGraphContext loaded_context(
        loaded_scene, loaded_components, ORL::frame_gl);
    std::string error;
    const auto loaded = ORL::load_project_json(
        path.string(), loaded_context, loaded_components,
        loaded_weight, loaded_deformer);
    REQUIRE(loaded.ok);
    REQUIRE(loaded.coordinate_frame_present);
    REQUIRE(loaded.coordinate_frame.same_basis(ORL::frame_dx));
    REQUIRE(loaded_context.coordinate_frame().same_basis(ORL::frame_dx));

    std::error_code remove_error;
    std::filesystem::remove(path, remove_error);
    REQUIRE_FALSE(remove_error);
}

TEST_CASE("locators can be created without a default controller",
    "[scene-graph][locators][controllers]")
{
    ORL::ComponentManager components;
    const auto locator = components.create_locator_without_default_controller(
        "hierarchy_root",
        orlrig::make_locator(glm::vec3{1.0f, 2.0f, 3.0f}));
    REQUIRE(locator);
    REQUIRE_FALSE(components.attached_controller(locator));
    REQUIRE_FALSE(components.default_controller(locator));
    REQUIRE(components.size(ORL::ComponentKind::Controller) == 0);
    REQUIRE(components.locator(locator) != nullptr);
    REQUIRE(components.locator(locator)->xform[3].x == Catch::Approx(1.0f));
}

TEST_CASE("project persistence keeps locators without default controllers",
    "[scene-graph][project][locators]")
{
    const auto path = std::filesystem::temp_directory_path()
        / "orl_locator_without_default_project_test.json";

    vkkk::Scene source_scene;
    ORL::ComponentManager source_components;
    const auto source_locator =
        source_components.create_locator_without_default_controller(
            "hierarchy_root",
            orlrig::make_locator(glm::vec3{1.0f, 2.0f, 3.0f}));
    REQUIRE(source_locator);
    REQUIRE_FALSE(source_components.attached_controller(source_locator));
    const auto source_weight = source_components.create_weight("weights");
    const auto source_deformer =
        source_components.create_deformer("deformer");
    ORL::SceneGraphContext source_context(
        source_scene, source_components, ORL::frame_gl);
    source_context.set_stage_graphs(
        orlgraph::GraphModule{}, orlgraph::GraphModule{},
        orlgraph::NodeRegistry{});

    const auto saved = ORL::save_project_json(
        path.string(), source_context, source_components,
        source_weight, source_deformer);
    REQUIRE(saved.ok);

    vkkk::Scene loaded_scene;
    ORL::ComponentManager loaded_components;
    const auto loaded_weight = loaded_components.create_weight("weights");
    const auto loaded_deformer =
        loaded_components.create_deformer("deformer");
    ORL::SceneGraphContext loaded_context(
        loaded_scene, loaded_components, ORL::frame_gl);
    const auto loaded = ORL::load_project_json(
        path.string(), loaded_context, loaded_components,
        loaded_weight, loaded_deformer);
    REQUIRE(loaded.ok);

    const auto* locator = loaded_components.find("hierarchy_root");
    REQUIRE(locator != nullptr);
    REQUIRE_FALSE(loaded_components.attached_controller(locator->id));
    REQUIRE_FALSE(loaded_components.default_controller(locator->id));
    REQUIRE(loaded_components.size(ORL::ComponentKind::Controller) == 0);

    std::error_code remove_error;
    std::filesystem::remove(path, remove_error);
    REQUIRE_FALSE(remove_error);
}

TEST_CASE("project persistence restores locator default controllers",
    "[scene-graph][project][locators]")
{
    const auto path = std::filesystem::temp_directory_path()
        / "orl_locator_default_project_test.json";

    vkkk::Scene source_scene;
    ORL::ComponentManager source_components;
    const auto source_locator = source_components.create_locator(
        "target", orlrig::make_locator(glm::vec3{3.0f, 4.0f, 5.0f}));
    REQUIRE(source_locator);
    const auto source_weight = source_components.create_weight("weights");
    const auto source_deformer =
        source_components.create_deformer("deformer");
    ORL::SceneGraphContext source_context(
        source_scene, source_components, ORL::frame_gl);
    source_context.set_stage_graphs(
        orlgraph::GraphModule{}, orlgraph::GraphModule{},
        orlgraph::NodeRegistry{});

    const auto saved = ORL::save_project_json(
        path.string(), source_context, source_components,
        source_weight, source_deformer);
    REQUIRE(saved.ok);

    vkkk::Scene loaded_scene;
    ORL::ComponentManager loaded_components;
    const auto loaded_weight = loaded_components.create_weight("weights");
    const auto loaded_deformer =
        loaded_components.create_deformer("deformer");
    ORL::SceneGraphContext loaded_context(
        loaded_scene, loaded_components, ORL::frame_gl);
    const auto loaded = ORL::load_project_json(
        path.string(), loaded_context, loaded_components,
        loaded_weight, loaded_deformer);
    REQUIRE(loaded.ok);

    const auto* locator = loaded_components.find("target");
    REQUIRE(locator != nullptr);
    const auto controller =
        loaded_components.default_controller(locator->id);
    REQUIRE(controller);
    REQUIRE(loaded_components.controller_shape(controller)
        == orlviewer::ControllerShape::Cross);
    const auto* attachment =
        loaded_components.controller_attachment(controller);
    REQUIRE(attachment != nullptr);
    REQUIRE(attachment->is_default);
    REQUIRE(loaded_components.size(ORL::ComponentKind::Controller) == 1);

    std::error_code remove_error;
    std::filesystem::remove(path, remove_error);
    REQUIRE_FALSE(remove_error);
}

TEST_CASE("project persistence preserves locator controller proxy semantics",
    "[scene-graph][project][attachments][locators]")
{
    const auto path = std::filesystem::temp_directory_path()
        / "orl_locator_controller_proxy_project_test.json";

    vkkk::Scene source_scene;
    ORL::ComponentManager source_components;
    const auto source_locator = source_components.create_locator(
        "target", orlrig::make_locator(glm::vec3{3.0f, 4.0f, 5.0f}));
    const auto source_controller = source_components.create_controller(
        "target_control",
        orlrig::make_controller(glm::vec3{80.0f, 0.0f, 0.0f}));
    REQUIRE(source_locator);
    REQUIRE(source_controller);
    std::string error;
    REQUIRE(source_components.attach_controller(
        source_controller, source_locator, &error));
    REQUIRE(source_components.controller_attachment(
        source_controller)->xform == glm::mat4{1.0f});
    REQUIRE(source_components.controller(source_controller)->xform[3].x
        == Catch::Approx(3.0f));

    const auto source_weight = source_components.create_weight("weights");
    const auto source_deformer =
        source_components.create_deformer("deformer");
    ORL::SceneGraphContext source_context(
        source_scene, source_components, ORL::frame_gl);
    source_context.set_stage_graphs(
        orlgraph::GraphModule{}, orlgraph::GraphModule{},
        orlgraph::NodeRegistry{});

    const auto saved = ORL::save_project_json(
        path.string(), source_context, source_components,
        source_weight, source_deformer);
    REQUIRE(saved.ok);

    vkkk::Scene loaded_scene;
    ORL::ComponentManager loaded_components;
    const auto loaded_weight = loaded_components.create_weight("weights");
    const auto loaded_deformer =
        loaded_components.create_deformer("deformer");
    ORL::SceneGraphContext loaded_context(
        loaded_scene, loaded_components, ORL::frame_gl);
    const auto loaded = ORL::load_project_json(
        path.string(), loaded_context, loaded_components,
        loaded_weight, loaded_deformer);
    REQUIRE(loaded.ok);

    const auto* locator = loaded_components.find("target");
    REQUIRE(locator != nullptr);
    const auto controller =
        loaded_components.attached_controller(locator->id);
    REQUIRE(controller);
    REQUIRE_FALSE(loaded_components.is_default_controller(controller));
    REQUIRE(loaded_components.controller_attachment(controller)->xform
        == glm::mat4{1.0f});
    REQUIRE(loaded_components.controller(controller)->xform[3].x
        == Catch::Approx(3.0f));
    REQUIRE(loaded_components.controller(controller)->input_xform
        == glm::mat4{1.0f});
    REQUIRE(loaded_components.controller_world_xform(controller)[3].x
        == Catch::Approx(3.0f));
    REQUIRE(loaded_components.validate_controller_attachments(&error));

    std::error_code remove_error;
    std::filesystem::remove(path, remove_error);
    REQUIRE_FALSE(remove_error);
}

TEST_CASE("project load quiesces runtime even when frame is unchanged",
    "[scene-graph][project][runtime]")
{
    const auto path = std::filesystem::temp_directory_path()
        / "orl_same_frame_project_load_test.json";

    vkkk::Scene source_scene;
    ORL::ComponentManager source_components;
    const auto source_weight = source_components.create_weight("weights");
    const auto source_deformer =
        source_components.create_deformer("deformer");
    ORL::SceneGraphContext source_context(
        source_scene, source_components, ORL::frame_gl);
    const auto saved = ORL::save_project_json(
        path.string(), source_context, source_components,
        source_weight, source_deformer);
    REQUIRE(saved.ok);

    vkkk::Scene loaded_scene;
    ORL::ComponentManager loaded_components;
    const auto loaded_weight = loaded_components.create_weight("weights");
    const auto loaded_deformer =
        loaded_components.create_deformer("deformer");
    ORL::SceneGraphContext loaded_context(
        loaded_scene, loaded_components, ORL::frame_gl);
    bool prepared = false;
    loaded_context.set_frame_switch_prepare_callback(
        [&prepared](std::string*) {
            prepared = true;
            return true;
        });

    const auto loaded = ORL::load_project_json(
        path.string(), loaded_context, loaded_components,
        loaded_weight, loaded_deformer);
    REQUIRE(loaded.ok);
    REQUIRE(prepared);

    std::error_code remove_error;
    std::filesystem::remove(path, remove_error);
    REQUIRE_FALSE(remove_error);
}

TEST_CASE("project load remaps mesh-object parents onto new component ids",
    "[scene-graph][project][mesh-transform-node]")
{
    const auto path = std::filesystem::temp_directory_path()
        / "orl_scene_graph_mesh_object_parent_remap_test.json";

    vkkk::Scene source_scene;
    ORL::ComponentManager source_components;
    const auto source_weight = source_components.create_weight("weights");
    const auto source_deformer =
        source_components.create_deformer("deformer");
    const auto discarded_joint = source_components.create_joint(
        "discarded_joint");
    const auto discarded_locator =
        source_components.create_locator_without_default_controller(
            "discarded_locator",
            orlrig::make_locator(glm::vec3{0.0f}));
    const auto drive = source_components.create_joint("drive");
    const auto group =
        source_components.create_locator_without_default_controller(
            "group", orlrig::make_locator(glm::vec3{0.0f}));
    REQUIRE(discarded_joint);
    REQUIRE(discarded_locator);
    REQUIRE(drive);
    REQUIRE(group);
    REQUIRE(source_components.destroy(discarded_joint));
    REQUIRE(source_components.destroy(discarded_locator));

    auto& source_model = source_components.document().scene();
    REQUIRE(source_model.add_mesh({"body", std::filesystem::path{"body.obj"}}));
    const auto joint_child = source_model.add_object("joint_child", "body");
    const auto locator_child =
        source_model.add_object("locator_child", "body");
    REQUIRE(joint_child != 0);
    REQUIRE(locator_child != 0);

    ORL::viewer_core::SceneObjectParentRelation joint_relation;
    joint_relation.child = joint_child;
    joint_relation.parent_kind =
        ORL::viewer_core::SceneObjectParentKind::Joint;
    joint_relation.parent_id = drive.value;
    joint_relation.local_offset = glm::translate(
        glm::mat4{1.0f}, glm::vec3{0.5f, 0.0f, 0.0f});
    ORL::viewer_core::SceneObjectParentRelation locator_relation;
    locator_relation.child = locator_child;
    locator_relation.parent_kind =
        ORL::viewer_core::SceneObjectParentKind::Locator;
    locator_relation.parent_id = group.value;
    locator_relation.local_offset = glm::translate(
        glm::mat4{1.0f}, glm::vec3{0.0f, 0.25f, 0.0f});
    REQUIRE(source_model.set_object_parent(
        joint_child, joint_relation, glm::mat4{1.0f}, false));
    REQUIRE(source_model.set_object_parent(
        locator_child, locator_relation, glm::mat4{1.0f}, false));

    ORL::SceneGraphContext source_context(
        source_scene, source_components, ORL::frame_gl);
    source_context.set_stage_graphs(
        orlgraph::GraphModule{}, orlgraph::GraphModule{},
        orlgraph::NodeRegistry{});

    ORL::ProjectSceneData source_scene_data;
    source_scene_data.objects_present = true;
    source_scene_data.meshes.push_back(
        {"body", std::filesystem::path{"body.obj"}});
    for (const auto& object : source_model.objects()) {
        source_scene_data.objects.push_back({
            object.id, object.name, object.mesh_name,
            object.solver_participates, object.model,
            object.evaluated_model});
    }
    source_scene_data.object_parents = source_model.object_parents();

    const auto saved = ORL::save_project_json(
        path.string(), source_context, source_components,
        source_weight, source_deformer, nullptr, &source_scene_data);
    REQUIRE(saved.ok);

    vkkk::Scene loaded_scene;
    ORL::ComponentManager loaded_components;
    const auto loaded_weight = loaded_components.create_weight("weights");
    const auto loaded_deformer =
        loaded_components.create_deformer("deformer");
    ORL::SceneGraphContext loaded_context(
        loaded_scene, loaded_components, ORL::frame_gl);
    const auto loaded = ORL::load_project_json(
        path.string(), loaded_context, loaded_components,
        loaded_weight, loaded_deformer,
        [&loaded_components](
            const ORL::ProjectSceneData& data,
            std::vector<std::string>& errors,
            std::vector<std::string>&) {
            auto& scene = loaded_components.document().scene();
            scene.clear();
            for (const auto& mesh : data.meshes) {
                ORL::viewer_core::MeshReference reference;
                reference.name = mesh.name;
                reference.source_path = mesh.path;
                if (!scene.add_mesh(std::move(reference))) {
                    errors.emplace_back("Unable to restore mesh");
                    return false;
                }
            }
            for (const auto& object : data.objects) {
                if (scene.add_object(
                        object.name, object.mesh_name, object.model,
                        object.id)
                    == 0)
                {
                    errors.emplace_back("Unable to restore scene object");
                    return false;
                }
            }
            for (const auto& relation : data.object_parents) {
                if (!scene.set_object_parent(
                        relation.child, relation, glm::mat4{1.0f}, false))
                {
                    errors.emplace_back(
                        "Unable to restore mesh-object parent relation");
                    return false;
                }
            }
            return true;
        });
    REQUIRE(loaded.ok);

    const auto* restored_drive = loaded_components.find("drive");
    const auto* restored_group = loaded_components.find("group");
    REQUIRE(restored_drive != nullptr);
    REQUIRE(restored_group != nullptr);
    REQUIRE(restored_drive->id != drive);
    REQUIRE(restored_group->id != group);

    const auto* restored_joint_parent =
        loaded_components.document().scene().object_parent(joint_child);
    const auto* restored_locator_parent =
        loaded_components.document().scene().object_parent(locator_child);
    REQUIRE(restored_joint_parent != nullptr);
    REQUIRE(restored_locator_parent != nullptr);
    REQUIRE(restored_joint_parent->parent_id == restored_drive->id.value);
    REQUIRE(restored_locator_parent->parent_id == restored_group->id.value);
    REQUIRE(restored_joint_parent->local_offset[3].x
        == Catch::Approx(0.5f));
    REQUIRE(restored_locator_parent->local_offset[3].y
        == Catch::Approx(0.25f));

    std::error_code remove_error;
    std::filesystem::remove(path, remove_error);
    REQUIRE_FALSE(remove_error);
}