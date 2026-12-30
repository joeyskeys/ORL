#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <stdexcept>

#include <glm/mat4x4.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/vec4.hpp>

#include "ORL/frame.h"
#include "headless_mesh_store.hpp"
#include "headless_session.hpp"
#include "orlrig/deformer.hpp"
#include "orlrig/joint.hpp"
#include "project_serialization.hpp"

namespace
{

using ORL::frame_dx;
using ORL::frame_gl;
using ORL::viewer_core::MirrorAxis;
using ORL::viewer_headless::Session;

orlrig::MeshData make_triangle_mesh() {
    orlrig::MeshData mesh;
    mesh.positions = {
        {0.0f, 0.0f, 0.0f},
        {1.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f}};
    mesh.indices = {0, 1, 2};
    return mesh;
}

} // namespace

TEST_CASE("headless sessions own independent authoring state",
    "[headless][session]")
{
    Session first;
    Session second;

    const auto first_root = first.create_joint(
        "root", glm::vec3{1.0f, 0.0f, 0.0f});
    REQUIRE(first_root);
    REQUIRE(first.document().components().find("root") != nullptr);
    std::string rename_error;
    REQUIRE(first.rename(first_root, "root_named", &rename_error));
    REQUIRE(rename_error.empty());
    REQUIRE(first.document().components().find("root") == nullptr);
    REQUIRE(first.document().components().find("root_named")->id
        == first_root);
    REQUIRE(second.document().components().find("root") == nullptr);

    const auto second_root = second.create_joint(
        "root", glm::vec3{4.0f, 0.0f, 0.0f});
    REQUIRE(second_root);
    REQUIRE(second.document().components().find("root") != nullptr);
    REQUIRE(second.document().components().find("root")->id == second_root);
}

TEST_CASE("authoring document journals semantic input changes once",
    "[headless][core][dirty]")
{
    ORL::viewer_core::AuthoringDocument document;
    const auto joint = document.create_joint(
        "root", glm::vec3{0.0f, 0.0f, 0.0f});
    REQUIRE(joint);
    auto changes = document.take_change_journal();
    REQUIRE(changes.inventory_changed);
    REQUIRE(document.take_change_journal().empty());

    const auto before_authoring = document.authoring_input_revision();
    REQUIRE(document.set_joint_world_translation(
        joint, glm::vec3{0.0f, 0.0f, 0.0f}));
    REQUIRE(document.authoring_input_revision() == before_authoring);
    REQUIRE(document.take_change_journal().empty());

    REQUIRE(document.set_joint_world_translation(
        joint, glm::vec3{1.0f, 2.0f, 3.0f}));
    changes = document.take_change_journal();
    REQUIRE(changes.joints == std::vector{joint});
    REQUIRE(document.authoring_input_revision() > before_authoring);

    const auto controller = document.create_controller(
        "root_ctrl", glm::vec3{1.0f, 2.0f, 3.0f});
    REQUIRE(controller);
    REQUIRE(document.attach_controller(controller, joint));
    (void)document.take_change_journal();
    const auto runtime_before = document.runtime_pose_revision();
    glm::mat4 controller_world{1.0f};
    controller_world[3] = glm::vec4{2.0f, 3.0f, 4.0f, 1.0f};
    REQUIRE(document.set_controller_world_xform(
        controller, controller_world));
    changes = document.take_change_journal();
    REQUIRE(changes.controllers == std::vector{controller});
    REQUIRE(document.apply_controller_inputs());
    REQUIRE(document.runtime_pose_revision() > runtime_before);
    REQUIRE(document.take_change_journal().empty());
}

TEST_CASE("headless and core APIs preserve equivalent logical state",
    "[headless][core][equivalence]")
{
    Session session;
    ORL::viewer_core::AuthoringDocument direct;

    const auto session_root = session.create_joint(
        "root", glm::vec3{1.0f, 2.0f, 3.0f});
    const auto session_child = session.create_joint(
        "child", glm::vec3{1.0f, 4.0f, 3.0f}, session_root);
    const auto direct_root = direct.create_joint(
        "root", glm::vec3{1.0f, 2.0f, 3.0f});
    const auto direct_child = direct.create_joint(
        "child", glm::vec3{1.0f, 4.0f, 3.0f}, direct_root);

    REQUIRE(session_root);
    REQUIRE(session_child);
    REQUIRE(direct_root);
    REQUIRE(direct_child);

    REQUIRE(session.document().components().size()
        == direct.components().size());
    REQUIRE(session.document().components().packed_joint_ids().size()
        == direct.components().packed_joint_ids().size());
    const auto session_joints =
        session.document().components().packed_joints();
    const auto direct_joints =
        direct.components().packed_joints();
    REQUIRE(session_joints.size() == direct_joints.size());
    for (std::size_t index = 0; index < session_joints.size(); ++index) {
        REQUIRE(session_joints[index].parent == direct_joints[index].parent);
        for (std::size_t lane = 0; lane < 4; ++lane) {
            REQUIRE(session_joints[index].translation[lane]
                == direct_joints[index].translation[lane]);
            REQUIRE(session_joints[index].rotation[lane]
                == direct_joints[index].rotation[lane]);
            REQUIRE(session_joints[index].scale[lane]
                == direct_joints[index].scale[lane]);
        }
    }

    REQUIRE(session.select({session_child}));
    REQUIRE(direct.select_components({direct_child}));
    REQUIRE(session.document().selection().size()
        == direct.selection().size());
    REQUIRE(session.document().is_component_selected(session_child));
    REQUIRE(direct.is_component_selected(direct_child));

    REQUIRE(session.document().set_coordinate_frame(frame_dx));
    REQUIRE(direct.set_coordinate_frame(frame_dx));
    REQUIRE(session.document().coordinate_frame().same_basis(
        direct.coordinate_frame()));
    const auto session_world = glm::vec3{
        orlrig::joint_world_matrix(
            session.document().components().packed_joints(),
            session.document().components().joint_index(session_child))[3]};
    const auto direct_world = glm::vec3{
        orlrig::joint_world_matrix(
            direct.components().packed_joints(),
            direct.components().joint_index(direct_child))[3]};
    REQUIRE(session_world.x == Catch::Approx(direct_world.x));
    REQUIRE(session_world.y == Catch::Approx(direct_world.y));
    REQUIRE(session_world.z == Catch::Approx(direct_world.z));
}

TEST_CASE("headless session isolates graph, frame, scene, and selection state",
    "[headless][isolation]")
{
    Session first;
    Session second;

    const auto root = first.create_joint(
        "root", glm::vec3{0.0f, 0.0f, 0.0f});
    REQUIRE(root);
    REQUIRE(first.select({root}));
    first.document().reset_project_graphs();
    REQUIRE(first.document().set_coordinate_frame(frame_dx));
    REQUIRE(first.document().scene().add_mesh({
        "body", std::filesystem::path{"models/body.obj"}}));
    REQUIRE(first.document().scene().add_object("body_object", "body") != 0);

    REQUIRE(first.document().has_stage_graphs());
    REQUIRE(first.document().coordinate_frame().same_basis(frame_dx));
    REQUIRE(first.document().selection().size() == 1);
    REQUIRE(first.document().scene().find_mesh("body") != nullptr);

    REQUIRE_FALSE(second.document().has_stage_graphs());
    REQUIRE(second.document().coordinate_frame().same_basis(frame_gl));
    REQUIRE(second.document().selection().empty());
    REQUIRE(second.document().scene().find_mesh("body") == nullptr);
    REQUIRE(second.document().scene().find_object("body_object") == nullptr);
}

TEST_CASE("scene mesh pool is explicit inventory separate from hierarchy",
    "[headless][scene][mesh-pool]")
{
    ORL::viewer_core::SceneModel scene;

    ORL::viewer_core::MeshReference body;
    body.name = "body";
    body.source_path = std::filesystem::path{"assets/body.obj"};
    body.vertex_count = 3;
    body.index_count = 3;
    REQUIRE(scene.add_mesh(std::move(body)));
    REQUIRE(scene.mesh_pool().contains("body"));
    REQUIRE(scene.mesh_pool().find("body") == scene.find_mesh("body"));
    REQUIRE(scene.find_mesh("body")->vertex_count == 3);
    REQUIRE(scene.find_mesh("body")->index_count == 3);
    REQUIRE(scene.objects().empty());

    ORL::viewer_core::MeshReference duplicate;
    duplicate.name = "body";
    REQUIRE_FALSE(scene.add_mesh(std::move(duplicate)));
    REQUIRE(scene.mesh_pool().meshes().size() == 1);

    REQUIRE(scene.add_object("body_object", "body") != 0);
    REQUIRE(scene.remove_mesh("body"));
    REQUIRE(scene.mesh_pool().meshes().empty());
    REQUIRE(scene.objects().empty());
    REQUIRE_FALSE(scene.remove_mesh("body"));
}

TEST_CASE("scene objects have typed transform relations with safe reparenting",
    "[headless][scene][mesh-transform-node]")
{
    ORL::viewer_core::SceneModel scene;
    REQUIRE(scene.add_mesh({"shared", {}}));
    const auto parent = scene.add_object(
        "parent", "shared",
        glm::translate(glm::mat4{1.0f}, glm::vec3{10.0f, 0.0f, 0.0f}));
    const auto child = scene.add_object(
        "child", "shared",
        glm::translate(glm::mat4{1.0f}, glm::vec3{2.0f, 0.0f, 0.0f}));
    REQUIRE(parent != 0);
    REQUIRE(child != 0);
    REQUIRE(scene.set_object_evaluated_model(
        parent,
        glm::translate(glm::mat4{1.0f}, glm::vec3{10.0f, 0.0f, 0.0f})));

    ORL::viewer_core::SceneObjectParentRelation relation;
    relation.child = child;
    relation.parent_kind =
        ORL::viewer_core::SceneObjectParentKind::SceneObject;
    relation.parent_id = parent;
    REQUIRE(scene.set_object_parent(
        child, relation,
        glm::translate(glm::mat4{1.0f}, glm::vec3{10.0f, 0.0f, 0.0f}),
        true));
    REQUIRE(scene.object_parent(child) != nullptr);
    REQUIRE(scene.object_parent(child)->local_offset[3].x
        == Catch::Approx(-10.0f));

    ORL::viewer_core::SceneObjectParentRelation cycle;
    cycle.child = parent;
    cycle.parent_kind =
        ORL::viewer_core::SceneObjectParentKind::SceneObject;
    cycle.parent_id = child;
    REQUIRE_FALSE(scene.set_object_parent(parent, cycle, glm::mat4{1.0f}));

    REQUIRE(scene.clear_object_parent(child, true));
    REQUIRE(scene.object_parent(child) == nullptr);
    REQUIRE(scene.find_object(child)->model[3].x == Catch::Approx(2.0f));

    REQUIRE(scene.remove_object(parent));
    REQUIRE(scene.find_object(child) != nullptr);
    REQUIRE(scene.object_parent(child) == nullptr);
    REQUIRE(scene.remove_mesh("shared"));
    REQUIRE(scene.objects().empty());
}

TEST_CASE("headless scene-object transform APIs preserve hierarchy state",
    "[headless][scene][mesh-transform-node][api]")
{
    Session session;
    REQUIRE(session.document().scene().add_mesh(
        {"shared", std::filesystem::path{"shared.obj"}}));
    const auto parent = session.document().scene().add_object(
        "parent", "shared",
        glm::translate(glm::mat4{1.0f}, glm::vec3{10.0f, 0.0f, 0.0f}));
    const auto child = session.document().scene().add_object(
        "child", "shared",
        glm::translate(glm::mat4{1.0f}, glm::vec3{2.0f, 0.0f, 0.0f}));
    REQUIRE(parent != 0);
    REQUIRE(child != 0);

    ORL::viewer_core::SceneObjectParentRelation relation;
    relation.parent_kind =
        ORL::viewer_core::SceneObjectParentKind::SceneObject;
    relation.parent_id = parent;
    std::string error;
    REQUIRE(session.set_scene_object_parent(
        child, relation, true, &error));
    REQUIRE(error.empty());
    const auto parent_value = session.get_scene_object(child);
    REQUIRE(parent_value.has_value());
    REQUIRE(parent_value->parent.has_value());
    REQUIRE(parent_value->parent->parent_kind == "scene_object");
    REQUIRE(parent_value->parent->parent->id == parent);

    const auto before = session.revision();
    const auto world = glm::translate(
        glm::mat4{1.0f}, glm::vec3{20.0f, 3.0f, 0.0f});
    REQUIRE(session.set_scene_object_world_transform(
        child, world, &error));
    REQUIRE(session.revision() != before);
    REQUIRE(session.document().scene().find_object(child)
        ->evaluated_model[3].x == Catch::Approx(20.0f));

    const auto snapshot = session.scene_snapshot();
    REQUIRE(snapshot.scene_pose_revision
        == session.document().scene().pose_revision());
    REQUIRE(snapshot.scene_objects.size() == 2);
    const auto found = std::find_if(
        snapshot.scene_objects.begin(), snapshot.scene_objects.end(),
        [child](const auto& value) { return value.id == child; });
    REQUIRE(found != snapshot.scene_objects.end());
    REQUIRE(found->authored_model.values[3] == Catch::Approx(20.0));
    REQUIRE(found->solver_participates);

    REQUIRE(session.set_scene_object_solver_participates(
        child, false, &error));
    const auto excluded = session.get_scene_object(child);
    REQUIRE(excluded.has_value());
    REQUIRE_FALSE(excluded->solver_participates);

    REQUIRE(session.clear_scene_object_parent(child, true, &error));
    REQUIRE(session.document().scene().object_parent(child) == nullptr);
    REQUIRE(session.document().scene().find_object(child)
        ->model[3].x == Catch::Approx(20.0f));
}

TEST_CASE("scene query snapshot covers authored data and gates large buffers",
    "[headless][query]")
{
    Session session;
    const auto root = session.create_joint(
        "root", glm::vec3{1.0f, 2.0f, 3.0f});
    const auto child = session.create_joint(
        "child", glm::vec3{1.0f, 4.0f, 3.0f}, root);
    const auto locator = session.create_locator(
        "target", glm::vec3{5.0f, 0.0f, 0.0f});
    const auto controller = session.create_controller(
        "ctrl", glm::vec3{5.0f, 0.0f, 0.0f}, "diamond");
    const auto curve = session.document().create_curve("curve");
    REQUIRE(root);
    REQUIRE(child);
    REQUIRE(locator);
    REQUIRE(controller);
    REQUIRE(curve);
    REQUIRE(session.attach_controller(controller, locator));
    REQUIRE(session.document().bind_transform_parent(
        locator, root, true, true, true, true));

    orlrig::ConstraintData constraint_data;
    constraint_data.type = "test_constraint";
    constraint_data.root = root;
    constraint_data.end = child;
    constraint_data.target = locator;
    constraint_data.bound = true;
    const auto constraint = session.document().create_constraint(
        "constraint", std::move(constraint_data));
    REQUIRE(constraint);

    orlrig::WeightData weights;
    REQUIRE(weights.weights.resize(1));
    orlrig::Weight weight_value{0.75, 0};
    REQUIRE(weights.weights.write(0, weight_value));
    weights.weight_cnt = 1;
    const auto weight = session.document().create_weight(
        "weights", std::move(weights));

    orlrig::DeformerData deformer;
    deformer.type = "lbs";
    deformer.mesh_name = "body";
    REQUIRE(deformer.bind_positions.resize(1));
    REQUIRE(deformer.inverse_binds.resize(1));
    const double position[4] = {1.0, 2.0, 3.0, 0.0};
    const double identity[16] = {
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0};
    REQUIRE(deformer.bind_positions.write(0, position, sizeof(position)));
    REQUIRE(deformer.inverse_binds.write(
        0, identity, sizeof(identity)));
    deformer.bound = true;
    const auto deformer_id = session.document().create_deformer(
        "deformer", std::move(deformer));
    REQUIRE(weight);
    REQUIRE(deformer_id);

    REQUIRE(session.add_mesh("body", make_triangle_mesh()));
    REQUIRE(session.document().scene().add_object(
        "body_object", "body") != 0);
    session.document().set_role("root", root);
    REQUIRE(session.select({child, controller}));

    orlgraph::GraphModule graph;
    graph.module_id = "test.graph";
    orlgraph::InterfacePort input;
    input.id = orlgraph::StableId{"input"};
    input.name = "input";
    input.binding = "scene.input";
    input.type = orlgraph::LogicalType::float64();
    REQUIRE(graph.add_input(std::move(input)));
    session.document().set_graph(std::move(graph));
    std::string map_error;
    REQUIRE(session.document().map_input(
        orlgraph::StableId{"input"},
        orlgraph::StableId{"scene.value"},
        &map_error));

    const auto metadata = session.scene_snapshot();
    REQUIRE(metadata.schema_version
        == ORL::viewer_core::kSceneQuerySchemaVersion);
    REQUIRE(metadata.epoch == session.epoch());
    REQUIRE(metadata.revision == session.revision());
    REQUIRE(metadata.components.size() == 8);
    REQUIRE(metadata.scene_meshes.size() == 1);
    REQUIRE(metadata.scene_meshes[0].vertex_count == 3);
    REQUIRE_FALSE(metadata.scene_meshes[0].data_included);
    REQUIRE(metadata.scene_meshes[0].positions.empty());
    REQUIRE(metadata.scene_objects.size() == 1);
    REQUIRE(metadata.roles.size() == 1);
    REQUIRE(metadata.selection.size() == 2);
    REQUIRE(metadata.graphs.size() == 1);
    REQUIRE(metadata.input_mappings.size() == 1);

    for (std::size_t index = 1; index < metadata.components.size();
        ++index)
    {
        REQUIRE(std::tie(
            metadata.components[index - 1].name,
            metadata.components[index - 1].id)
            <= std::tie(
                metadata.components[index].name,
                metadata.components[index].id));
    }
    const auto child_query =
        ORL::viewer_core::find_component_query(metadata, "child");
    REQUIRE(child_query.has_value());
    REQUIRE(child_query->joint.has_value());
    REQUIRE(child_query->joint->parent.has_value());
    REQUIRE(child_query->joint->parent->name == "root");
    REQUIRE(child_query->translation_available);
    REQUIRE(child_query->translation.values[0] == Catch::Approx(1.0));
    REQUIRE(child_query->translation.values[1] == Catch::Approx(4.0));

    const auto metadata_weight =
        ORL::viewer_core::find_component_query(metadata, "weights");
    REQUIRE(metadata_weight.has_value());
    REQUIRE(metadata_weight->weight.has_value());
    REQUIRE_FALSE(metadata_weight->weight->weights.data_included);
    REQUIRE(metadata_weight->weight->values.empty());

    const auto full = session.scene_snapshot(
        ORL::viewer_core::SceneQueryOptions{true});
    REQUIRE(full.scene_meshes[0].data_included);
    REQUIRE(full.scene_meshes[0].positions.size() == 3);
    const auto full_weight =
        ORL::viewer_core::find_component_query(full, "weights");
    REQUIRE(full_weight.has_value());
    REQUIRE(full_weight->weight->weights.data_included);
    REQUIRE(full_weight->weight->values.size() == 1);
    const auto full_deformer =
        ORL::viewer_core::find_component_query(full, "deformer");
    REQUIRE(full_deformer.has_value());
    REQUIRE(full_deformer->deformer->bind_position_values.size() == 1);
    REQUIRE(full_deformer->deformer->inverse_bind_values.size() == 1);
}

TEST_CASE("headless joint operations preserve world transforms",
    "[headless][joints]")
{
    Session session;
    const auto root = session.create_joint(
        "root", glm::vec3{2.0f, 0.0f, 0.0f});
    const auto child = session.create_joint(
        "child", glm::vec3{3.0f, 0.0f, 0.0f}, root);
    REQUIRE(root);
    REQUIRE(child);

    const auto before = session.document().components().packed_joints();
    REQUIRE(glm::vec3{
        orlrig::joint_world_matrix(
            before, session.document().components().joint_index(child))[3]}
        .x == Catch::Approx(3.0f));

    const auto alternate = session.create_joint(
        "alternate", glm::vec3{10.0f, 0.0f, 0.0f});
    REQUIRE(session.set_joint_parent(child, alternate));
    const auto after = session.document().components().packed_joints();
    REQUIRE(glm::vec3{
        orlrig::joint_world_matrix(
            after, session.document().components().joint_index(child))[3]}
        .x == Catch::Approx(3.0f));

    REQUIRE(session.select({root}));
    REQUIRE(session.mirror(MirrorAxis::X));
    REQUIRE(session.document().components().find("root_mirror") != nullptr);
}

TEST_CASE("locators own cross controllers in the shared core",
    "[headless][locators][controllers]")
{
    Session session;
    const auto locator = session.create_locator(
        "target", glm::vec3{2.0f, 3.0f, 4.0f});
    REQUIRE(locator);

    const auto controller =
        session.document().default_controller(locator);
    REQUIRE(controller);
    REQUIRE(session.document().components().size(
        orlrig::ComponentKind::Controller) == 1);
    REQUIRE(session.document().controller_shape(controller) != nullptr);
    REQUIRE(*session.document().controller_shape(controller) == "cross");
    const auto* attachment =
        session.document().controller_attachment(controller);
    REQUIRE(attachment != nullptr);
    REQUIRE(attachment->target == locator);
    REQUIRE(attachment->is_default);

    glm::mat4 moved{1.0f};
    moved[3] = glm::vec4{6.0f, 7.0f, 8.0f, 1.0f};
    REQUIRE(session.document().set_locator_world_xform(
        locator, moved, false, false));
    REQUIRE(session.document().components().locator(locator)->xform[3].x
        == Catch::Approx(6.0f));
    REQUIRE(session.document().controller_world_xform(controller)[3].y
        == Catch::Approx(7.0f));
    const auto snapshot = session.scene_snapshot();
    const auto locator_query =
        ORL::viewer_core::find_component_query(snapshot, "target");
    REQUIRE(locator_query.has_value());
    REQUIRE(locator_query->locator.has_value());
    REQUIRE(locator_query->locator->default_controller.has_value());
    REQUIRE(locator_query->locator->default_controller->name
        == session.document().components().find(controller)->name);
    const auto controller_query =
        ORL::viewer_core::find_component_query(snapshot,
            session.document().components().find(controller)->name);
    REQUIRE(controller_query.has_value());
    REQUIRE(controller_query->controller.has_value());
    REQUIRE(controller_query->controller->attachment.has_value());
    REQUIRE(controller_query->controller->attachment->is_default);

    REQUIRE(session.document().destroy(locator));
    REQUIRE(session.document().components().find(locator) == nullptr);
    REQUIRE(session.document().components().find(controller) == nullptr);
    REQUIRE(session.document().validate_controller_attachments());
}

TEST_CASE("headless IK creation is data-only",
    "[headless][ik]")
{
    Session session;
    const auto root = session.create_joint(
        "root", glm::vec3{0.0f, 0.0f, 0.0f});
    const auto mid = session.create_joint(
        "mid", glm::vec3{0.0f, 1.0f, 0.0f}, root);
    const auto end = session.create_joint(
        "end", glm::vec3{0.0f, 2.0f, 0.0f}, mid);
    REQUIRE(root);
    REQUIRE(mid);
    REQUIRE(end);

    const auto constraint = session.create_ik(end);
    REQUIRE(constraint);
    REQUIRE(session.document().components().size(
        orlrig::ComponentKind::Constraint) == 1);
    REQUIRE(session.document().components().size(
        orlrig::ComponentKind::Locator) == 2);
    REQUIRE(session.document().components().size(
        orlrig::ComponentKind::Controller) == 2);
    const auto* ik = session.document().components().constraint(constraint);
    REQUIRE(ik != nullptr);
    const auto target_controller =
        session.document().default_controller(ik->target);
    const auto pole_controller =
        session.document().default_controller(ik->pole);
    REQUIRE(target_controller);
    REQUIRE(pole_controller);
    REQUIRE(*session.document().controller_shape(target_controller)
        == "circle");
    REQUIRE(*session.document().controller_shape(pole_controller)
        == "polygon");
}

TEST_CASE("headless graph authoring uses the shared graph query schema",
    "[headless][graph][authoring]")
{
    Session session;
    const auto definitions = session.get_graph_definitions("solver");
    REQUIRE_FALSE(definitions.empty());

    auto& commands = session.commands();
    commands.reset_graph(orlgraph::GraphStage::Solver, "test.solver");

    orlgraph::InterfacePort input;
    input.id = orlgraph::StableId{"value"};
    input.name = "Value";
    input.type = orlgraph::LogicalType::float64();
    input.binding = "scene.value";
    REQUIRE(commands.create_graph_input(
        orlgraph::GraphStage::Solver, std::move(input)));

    const auto node = commands.create_graph_node(
        orlgraph::GraphStage::Solver,
        "test.node", "node",
        {{"amount", orlgraph::ConstantValue{
            orlgraph::LogicalType::float64(), 1.5}}},
        std::nullopt);
    REQUIRE(node);

    orlgraph::InterfacePort output;
    output.id = orlgraph::StableId{"result"};
    output.name = "Result";
    output.direction = orlgraph::PortDirection::Output;
    output.type = orlgraph::LogicalType::float64();
    REQUIRE(commands.create_graph_output(
        orlgraph::GraphStage::Solver, std::move(output)));

    REQUIRE(commands.connect_graph(
        orlgraph::GraphStage::Solver,
        orlgraph::Connection{
            orlgraph::Endpoint::graph_input(
                orlgraph::StableId{"value"}),
            orlgraph::Endpoint::node_port(
                node, orlgraph::StableId{"input"})}));
    REQUIRE(commands.connect_graph(
        orlgraph::GraphStage::Solver,
        orlgraph::Connection{
            orlgraph::Endpoint::node_port(
                node, orlgraph::StableId{"output"}),
            orlgraph::Endpoint::graph_output(
                orlgraph::StableId{"result"})}));

    const auto graphs = session.get_graph("solver");
    REQUIRE(graphs.size() == 1);
    REQUIRE(graphs.front().module_id == "test.solver");
    REQUIRE(graphs.front().nodes.size() == 1);
    REQUIRE(graphs.front().connections.size() == 2);
    const auto& amount =
        graphs.front().nodes.front().parameter_values.at("amount");
    REQUIRE(std::holds_alternative<
        ORL::viewer_core::QueryValue::Object>(amount.value));
    const auto& amount_object =
        std::get<ORL::viewer_core::QueryValue::Object>(amount.value);
    REQUIRE(std::holds_alternative<double>(
        amount_object.at("value").value));

    REQUIRE(commands.delete_graph_node(
        orlgraph::GraphStage::Solver, node));
    REQUIRE(session.get_graph("solver").front().connections.empty());
}

TEST_CASE("shared core project state round-trips without a GUI",
    "[headless][project]")
{
    Session source;
    const auto root = source.create_joint(
        "root", glm::vec3{1.0f, 2.0f, 3.0f});
    const auto child = source.create_joint(
        "child", glm::vec3{1.0f, 4.0f, 3.0f}, root);
    const auto locator = source.create_locator(
        "target", glm::vec3{2.0f, 0.0f, 0.0f});
    const auto controller = source.create_controller(
        "ctrl", glm::vec3{2.0f, 1.0f, 0.0f}, "diamond");
    REQUIRE(root);
    REQUIRE(child);
    REQUIRE(locator);
    REQUIRE(controller);
    REQUIRE(source.attach_controller(controller, locator));
    REQUIRE(source.select({child, controller}));

    source.document().set_role("root", root);
    source.document().ensure_stage_graphs();
    REQUIRE(source.document().scene().add_mesh({
        "body", std::filesystem::path{"assets/body.obj"}}));
    const auto body_object = source.document().scene().add_object(
        "body_object", "body");
    REQUIRE(body_object != 0);
    REQUIRE(source.document().scene().set_object_solver_participates(
        body_object, false));

    const auto path =
        std::filesystem::temp_directory_path() / "orl_shared_core_test.json";
    std::filesystem::remove(path);
    std::string error;
    REQUIRE(source.save(path, &error));

    Session restored;
    const bool loaded = restored.load(path, &error);
    INFO(error);
    REQUIRE(loaded);
    std::filesystem::remove(path);

    REQUIRE(restored.document().components().size()
        == source.document().components().size());
    REQUIRE(restored.document().components().find("root") != nullptr);
    REQUIRE(restored.document().components().find("child") != nullptr);
    REQUIRE(restored.document().components().find("target") != nullptr);
    REQUIRE(restored.document().components().find("ctrl") != nullptr);
    REQUIRE(restored.document().selection().size() == 2);
    REQUIRE(restored.document().role("root"));
    REQUIRE(restored.document().scene().find_mesh("body") != nullptr);
    const auto* restored_object =
        restored.document().scene().find_object("body_object");
    REQUIRE(restored_object != nullptr);
    REQUIRE_FALSE(restored_object->solver_participates);
    REQUIRE(restored.document().has_stage_graphs());

    const auto restored_controller =
        restored.document().components().find("ctrl")->id;
    REQUIRE(restored.document().controller_attachment(
        restored_controller) != nullptr);
}

TEST_CASE("project load remaps mesh-object parents onto new component ids",
    "[headless][project][mesh-transform-node]")
{
    Session source;
    const auto discarded_joint = source.create_joint(
        "discarded_joint", glm::vec3{0.0f, 0.0f, 0.0f});
    const auto discarded_locator = source.create_locator(
        "discarded_locator", glm::vec3{0.0f, 0.0f, 0.0f});
    const auto drive = source.create_joint(
        "drive", glm::vec3{1.0f, 2.0f, 3.0f});
    const auto group = source.create_locator(
        "group", glm::vec3{4.0f, 5.0f, 6.0f});
    REQUIRE(discarded_joint);
    REQUIRE(discarded_locator);
    REQUIRE(drive);
    REQUIRE(group);
    REQUIRE(source.document().destroy(discarded_joint));
    REQUIRE(source.document().destroy(discarded_locator));

    REQUIRE(source.document().scene().add_mesh(
        {"body", std::filesystem::path{"assets/body.obj"}}));
    const auto joint_child = source.document().scene().add_object(
        "joint_child", "body");
    const auto locator_child = source.document().scene().add_object(
        "locator_child", "body");
    REQUIRE(joint_child != 0);
    REQUIRE(locator_child != 0);

    ORL::viewer_core::SceneObjectParentRelation joint_relation;
    joint_relation.parent_kind =
        ORL::viewer_core::SceneObjectParentKind::Joint;
    joint_relation.parent_id = drive.value;
    joint_relation.local_offset = glm::translate(
        glm::mat4{1.0f}, glm::vec3{0.5f, 0.0f, 0.0f});
    ORL::viewer_core::SceneObjectParentRelation locator_relation;
    locator_relation.parent_kind =
        ORL::viewer_core::SceneObjectParentKind::Locator;
    locator_relation.parent_id = group.value;
    locator_relation.local_offset = glm::translate(
        glm::mat4{1.0f}, glm::vec3{0.0f, 0.25f, 0.0f});
    std::string error;
    REQUIRE(source.set_scene_object_parent(
        joint_child, joint_relation, false, &error));
    REQUIRE(source.set_scene_object_parent(
        locator_child, locator_relation, false, &error));

    const auto path = std::filesystem::temp_directory_path()
        / "orl_mesh_object_parent_remap_test.json";
    std::filesystem::remove(path);
    REQUIRE(source.save(path, &error));

    Session restored;
    REQUIRE(restored.load(path, &error));
    std::filesystem::remove(path);

    const auto* restored_drive =
        restored.document().components().find("drive");
    const auto* restored_group =
        restored.document().components().find("group");
    REQUIRE(restored_drive != nullptr);
    REQUIRE(restored_group != nullptr);
    REQUIRE(restored_drive->id != drive);
    REQUIRE(restored_group->id != group);

    const auto* restored_joint_parent =
        restored.document().scene().object_parent(joint_child);
    const auto* restored_locator_parent =
        restored.document().scene().object_parent(locator_child);
    REQUIRE(restored_joint_parent != nullptr);
    REQUIRE(restored_locator_parent != nullptr);
    REQUIRE(restored_joint_parent->parent_kind
        == ORL::viewer_core::SceneObjectParentKind::Joint);
    REQUIRE(restored_locator_parent->parent_kind
        == ORL::viewer_core::SceneObjectParentKind::Locator);
    REQUIRE(restored_joint_parent->parent_id == restored_drive->id.value);
    REQUIRE(restored_locator_parent->parent_id == restored_group->id.value);
    REQUIRE(restored_joint_parent->local_offset[3].x
        == Catch::Approx(0.5f));
    REQUIRE(restored_locator_parent->local_offset[3].y
        == Catch::Approx(0.25f));
}

TEST_CASE("core destruction and renaming preserve relationship invariants",
    "[headless][core][invariants]")
{
    Session session;
    const auto root = session.create_joint(
        "root", glm::vec3{0.0f, 0.0f, 0.0f});
    const auto child = session.create_joint(
        "child", glm::vec3{0.0f, 1.0f, 0.0f}, root);
    const auto locator = session.create_locator(
        "target", glm::vec3{1.0f, 0.0f, 0.0f});
    const auto controller = session.create_controller(
        "ctrl", glm::vec3{1.0f, 0.0f, 0.0f});
    REQUIRE(root);
    REQUIRE(child);
    REQUIRE(locator);
    REQUIRE(controller);
    REQUIRE(session.attach_controller(controller, locator));
    REQUIRE(session.select({child, controller}));
    session.document().set_role("target", locator);
    REQUIRE(session.document().validate_controller_attachments());

    REQUIRE(session.document().components().rename(
        controller, "renamed_ctrl"));
    REQUIRE(session.document().components().find("renamed_ctrl") != nullptr);
    REQUIRE(session.document().components().find("ctrl") == nullptr);
    REQUIRE(session.document().role("target") == locator);
    REQUIRE(session.document().is_component_selected(controller));
    REQUIRE(session.document().validate_controller_attachments());

    REQUIRE(session.document().destroy(locator));
    REQUIRE(session.document().controller_attachment(controller) == nullptr);
    REQUIRE(session.document().components().find(locator) == nullptr);
    REQUIRE(session.document().components().find(controller) != nullptr);
    REQUIRE(session.document().validate_controller_attachments());

    REQUIRE(session.document().destroy_joint_recursive(root));
    REQUIRE(session.document().components().find(root) == nullptr);
    REQUIRE(session.document().components().find(child) == nullptr);
    REQUIRE_FALSE(session.document().is_component_selected(child));
}

TEST_CASE("project round-trips locator default controllers",
    "[headless][project][locators]")
{
    Session source;
    const auto locator = source.create_locator(
        "target", glm::vec3{3.0f, 4.0f, 5.0f});
    REQUIRE(locator);
    const auto source_controller =
        source.document().default_controller(locator);
    REQUIRE(source_controller);

    const auto path =
        std::filesystem::temp_directory_path()
        / "orl_locator_default_controller_test.json";
    std::filesystem::remove(path);
    std::string error;
    REQUIRE(source.save(path, &error));

    Session restored;
    REQUIRE(restored.load(path, &error));
    std::filesystem::remove(path);

    const auto restored_locator =
        restored.document().components().find("target");
    REQUIRE(restored_locator != nullptr);
    const auto restored_controller =
        restored.document().default_controller(restored_locator->id);
    REQUIRE(restored_controller);
    REQUIRE(*restored.document().controller_shape(restored_controller)
        == "cross");
    const auto* attachment =
        restored.document().controller_attachment(restored_controller);
    REQUIRE(attachment != nullptr);
    REQUIRE(attachment->is_default);
    REQUIRE(restored.document().components().size(
        orlrig::ComponentKind::Controller) == 1);
}

namespace
{

std::string read_text_file(const std::filesystem::path& path) {
    std::ifstream input(path);
    std::ostringstream buffer;
    buffer << input.rdbuf();
    return buffer.str();
}

void write_text_file(
    const std::filesystem::path& path, const std::string& text)
{
    std::ofstream output(path);
    output << text;
}

class FakeGeometryProvider final
    : public ORL::viewer_core::MeshGeometryProvider {
public:
    int rest_calls = 0;
    orlrig::MeshData mesh = make_triangle_mesh();

    std::optional<orlrig::MeshData> rest_geometry(
        std::string_view,
        bool,
        std::string* = nullptr) override
    {
        ++rest_calls;
        return mesh;
    }

    std::optional<ORL::exec::DeviceBufferView> device_rest_positions(
        std::string_view, std::string* = nullptr) override
    {
        return std::nullopt;
    }

    std::optional<ORL::exec::DeviceBufferView> device_indices(
        std::string_view, std::string* = nullptr) override
    {
        return std::nullopt;
    }

    bool write_evaluated_positions(
        std::string_view,
        const ORL::viewer_core::EvaluatedPositionSource&,
        std::string* = nullptr) override
    {
        return false;
    }

    std::optional<orlrig::MeshData> evaluated_geometry(
        std::string_view, std::string* = nullptr) override
    {
        return mesh;
    }

    std::size_t vertex_count(std::string_view) const override {
        return mesh.positions.size();
    }
    std::size_t index_count(std::string_view) const override {
        return mesh.indices.size();
    }
    std::uint64_t geometry_revision(std::string_view) const override {
        return 1;
    }
};

void require_headless_rig(Session& session) {
    const auto root = session.create_joint(
        "root", glm::vec3{0.0f, 0.0f, 0.0f});
    REQUIRE(root);
    REQUIRE(session.create_joint(
        "tip", glm::vec3{0.0f, 1.0f, 0.0f}, root));
    REQUIRE(session.add_mesh("body", make_triangle_mesh()));
    orlrig::DeformerData deformer;
    deformer.mesh_name = "body";
    REQUIRE(session.document().create_deformer("skin", std::move(deformer)));
}

} // namespace

TEST_CASE("headless sessions accept cpu cuda and gpu backends",
    "[headless][backend]")
{
    Session cpu;
    REQUIRE(cpu.backend() == "cpu");

    REQUIRE_THROWS_AS(Session("opengl"), std::invalid_argument);

    std::string cuda_error;
    if (!ORL::viewer_headless::cuda_device_available(&cuda_error)) {
        try {
            Session unavailable("cuda");
            FAIL("CUDA session creation should fail without a device");
        } catch (const std::invalid_argument& error) {
            REQUIRE(std::string{error.what()}.find("CUDA")
                != std::string::npos);
        }
        SKIP("CUDA device is unavailable");
    }

    Session cuda("cuda");
    Session gpu("gpu");
    REQUIRE(cuda.backend() == "cuda");
    REQUIRE(gpu.backend() == "cuda");
}

TEST_CASE("headless mesh store keeps ram geometry and converts layout",
    "[headless][mesh-store]")
{
    ORL::viewer_headless::HeadlessMeshStore store;
    REQUIRE(store.set_mesh("body", make_triangle_mesh()));
    REQUIRE(store.ram_mesh_resident("body"));
    REQUIRE(store.metadata("body") != nullptr);
    REQUIRE(store.metadata("body")->vertex_count == 3);
    REQUIRE(store.metadata("body")->index_count == 3);
    const auto rest = store.rest_geometry("body", true);
    REQUIRE(rest.has_value());
    REQUIRE(rest->positions.size() == 3);
    REQUIRE(store.vertex_count("body") == 3);
    REQUIRE(store.index_count("body") == 3);
    REQUIRE(store.ram_mesh_resident("body"));

    const auto* points = store.host_rest_points("body");
    const auto* indices = store.host_indices("body");
    REQUIRE(points != nullptr);
    REQUIRE(indices != nullptr);
    REQUIRE(points->count() == 3);
    double point[4]{};
    REQUIRE(points->read(1, point, sizeof(point)));
    REQUIRE(point[0] == Catch::Approx(1.0));
    REQUIRE(point[3] == Catch::Approx(0.0));
    std::int64_t index = -1;
    REQUIRE(indices->read(2, &index));
    REQUIRE(index == 2);
    REQUIRE(store.upload_count() == 0);

    const auto revision = store.geometry_revision("body");
    REQUIRE(store.convert_coordinate_frame(frame_gl, frame_dx));
    REQUIRE(store.geometry_revision("body") > revision);
    const auto converted = store.rest_geometry("body", true);
    REQUIRE(converted.has_value());
    REQUIRE(converted->positions.size() == 3);
    REQUIRE(store.contains("body"));

    REQUIRE(store.remove_mesh("body"));
    REQUIRE_FALSE(store.contains("body"));
}

TEST_CASE("headless metadata queries do not upload mesh buffers",
    "[headless][mesh-store][query]")
{
    Session session;
    REQUIRE(session.add_mesh("body", make_triangle_mesh()));
    const auto metadata = session.get_scene_meshes();
    REQUIRE(metadata.size() == 1);
    REQUIRE_FALSE(metadata.front().data_included);
    REQUIRE(session.mesh_upload_count() == 0);
    REQUIRE(session.mesh_readback_count() == 0);
    const auto rest = session.get_mesh_positions("body", false);
    REQUIRE(rest.has_value());
    REQUIRE(rest->size() == 3);
    REQUIRE(session.mesh_upload_count() == 0);
}

TEST_CASE("headless cpu evaluation deforms a bound mesh",
    "[headless][eval][cpu]")
{
    Session session;
    require_headless_rig(session);
    std::string error;
    REQUIRE(session.evaluate(&error));
    REQUIRE(error.empty());
    const auto posed = session.get_mesh_positions("body", true, &error);
    REQUIRE(posed.has_value());
    REQUIRE(posed->size() == 3);
    const auto rest = session.get_mesh_positions("body", false);
    REQUIRE(rest.has_value());
    REQUIRE(session.mesh_store().rest_geometry("body", true)->positions[1].x
        == Catch::Approx(1.0f));
}

TEST_CASE("headless cuda mesh upload and evaluation stay on the gpu path",
    "[headless][eval][cuda]")
{
    std::string cuda_error;
    if (!ORL::viewer_headless::cuda_device_available(&cuda_error)) {
        SKIP("CUDA device is unavailable");
    }

    Session cuda("cuda");
    require_headless_rig(cuda);
    REQUIRE(cuda.mesh_upload_count() == 0);
    REQUIRE(cuda.get_scene_meshes().front().vertex_count == 3);
    REQUIRE(cuda.mesh_upload_count() == 0);

    std::string error;
    const auto device_positions =
        cuda.mesh_store().device_rest_positions("body", &error);
    REQUIRE(device_positions.has_value());
    REQUIRE(device_positions->device_ptr != 0);
    REQUIRE(cuda.mesh_upload_count() == 1);
    REQUIRE(cuda.mesh_store().device_resident("body"));

    std::vector<double> uploaded_points;
    REQUIRE(cuda.mesh_store().download_device_rest_points(
        "body", uploaded_points, &error));
    REQUIRE(uploaded_points.size() == 12);
    REQUIRE(uploaded_points[4] == Catch::Approx(1.0));
    std::vector<std::int64_t> uploaded_indices;
    REQUIRE(cuda.mesh_store().download_device_indices(
        "body", uploaded_indices, &error));
    REQUIRE(uploaded_indices == std::vector<std::int64_t>{0, 1, 2});

    const auto uploads_before_eval = cuda.mesh_upload_count();
    REQUIRE(cuda.evaluate(&error));
    REQUIRE(error.empty());
    REQUIRE(cuda.deformer_readback_count() == 0);
    REQUIRE(cuda.mesh_upload_count() >= uploads_before_eval);

    const auto posed = cuda.get_mesh_positions("body", true, &error);
    REQUIRE(posed.has_value());
    REQUIRE(posed->size() == 3);
    REQUIRE(cuda.deformer_readback_count() == 1);
    const auto posed_again = cuda.get_mesh_positions("body", true, &error);
    REQUIRE(posed_again.has_value());
    REQUIRE(cuda.deformer_readback_count() == 1);

    Session cpu;
    require_headless_rig(cpu);
    REQUIRE(cpu.evaluate(&error));
    const auto cpu_posed = cpu.get_mesh_positions("body", true, &error);
    REQUIRE(cpu_posed.has_value());
    REQUIRE(cpu_posed->size() == posed->size());
    for (std::size_t index = 0; index < posed->size(); ++index) {
        REQUIRE((*posed)[index].x == Catch::Approx((*cpu_posed)[index].x).margin(1.0e-4));
        REQUIRE((*posed)[index].y == Catch::Approx((*cpu_posed)[index].y).margin(1.0e-4));
        REQUIRE((*posed)[index].z == Catch::Approx((*cpu_posed)[index].z).margin(1.0e-4));
    }

    const auto revision = cuda.mesh_store().geometry_revision("body");
    REQUIRE(cuda.set_coordinate_frame(frame_dx, &error));
    REQUIRE(cuda.mesh_store().geometry_revision("body") > revision);
    REQUIRE_FALSE(cuda.mesh_store().device_resident("body"));
    REQUIRE(cuda.mesh_store().device_rest_positions("body", &error).has_value());
    REQUIRE(cuda.mesh_store().device_resident("body"));

    cuda.new_project();
    REQUIRE_FALSE(cuda.mesh_store().contains("body"));
}

TEST_CASE("headless cuda releases ram mesh unless preserve is set",
    "[headless][mesh-store][cuda]")
{
    std::string cuda_error;
    if (!ORL::viewer_headless::cuda_device_available(&cuda_error)) {
        SKIP("CUDA device is unavailable");
    }

    auto mesh = make_triangle_mesh();
    mesh.model = glm::translate(glm::mat4{1.0f}, glm::vec3{2.0f, 0.0f, 0.0f});

    Session cuda("cuda");
    REQUIRE_FALSE(cuda.preserve_ram_mesh());
    REQUIRE(cuda.add_mesh("body", mesh));
    REQUIRE(cuda.mesh_store().ram_mesh_resident("body"));
    REQUIRE(cuda.mesh_store().metadata("body") != nullptr);
    REQUIRE(cuda.mesh_store().metadata("body")->vertex_count == 3);
    REQUIRE(cuda.mesh_store().vertex_count("body") == 3);
    REQUIRE(cuda.mesh_store().index_count("body") == 3);

    std::string error;
    REQUIRE(cuda.mesh_store().device_rest_positions("body", &error).has_value());
    REQUIRE(cuda.mesh_store().device_resident("body"));
    REQUIRE_FALSE(cuda.mesh_store().ram_mesh_resident("body"));
    REQUIRE(cuda.mesh_store().metadata("body")->vertex_count == 3);
    REQUIRE(cuda.mesh_store().vertex_count("body") == 3);
    REQUIRE(cuda.mesh_readback_count() == 0);

    const auto rest = cuda.mesh_store().rest_geometry("body", true, &error);
    REQUIRE(rest.has_value());
    REQUIRE(rest->positions.size() == 3);
    REQUIRE(rest->indices == mesh.indices);
    REQUIRE(rest->positions[0].x == Catch::Approx(0.0f).margin(1.0e-5));
    REQUIRE(rest->positions[1].x == Catch::Approx(1.0f).margin(1.0e-5));
    REQUIRE(rest->positions[2].y == Catch::Approx(1.0f).margin(1.0e-5));
    REQUIRE(cuda.mesh_readback_count() == 1);
    REQUIRE_FALSE(cuda.mesh_store().ram_mesh_resident("body"));

    const auto rest_positions = cuda.get_mesh_positions("body", false, &error);
    REQUIRE(rest_positions.has_value());
    REQUIRE(rest_positions->size() == 3);
    REQUIRE((*rest_positions)[1].x == Catch::Approx(1.0f).margin(1.0e-5));
    REQUIRE_FALSE(cuda.mesh_store().ram_mesh_resident("body"));

    Session evaluated("cuda");
    require_headless_rig(evaluated);
    REQUIRE(evaluated.mesh_store().device_rest_positions("body", &error).has_value());
    REQUIRE_FALSE(evaluated.mesh_store().ram_mesh_resident("body"));
    const auto readbacks_before_eval = evaluated.mesh_readback_count();
    REQUIRE(evaluated.evaluate(&error));
    REQUIRE(error.empty());
    REQUIRE(evaluated.mesh_readback_count() == readbacks_before_eval);
    REQUIRE_FALSE(evaluated.mesh_store().ram_mesh_resident("body"));
    const auto posed = evaluated.get_mesh_positions("body", true, &error);
    REQUIRE(posed.has_value());
    REQUIRE(posed->size() == 3);
    REQUIRE(evaluated.mesh_readback_count() == readbacks_before_eval);
    REQUIRE_FALSE(evaluated.mesh_store().ram_mesh_resident("body"));

    Session preserved("cuda");
    preserved.set_preserve_ram_mesh(true);
    REQUIRE(preserved.preserve_ram_mesh());
    REQUIRE(preserved.add_mesh("body", mesh));
    REQUIRE(preserved.mesh_store().device_rest_positions("body", &error).has_value());
    REQUIRE(preserved.mesh_store().ram_mesh_resident("body"));
    const auto kept = preserved.mesh_store().rest_geometry("body", true, &error);
    REQUIRE(kept.has_value());
    REQUIRE(kept->positions[1].x == Catch::Approx(1.0f));
    REQUIRE(preserved.mesh_store().ram_mesh_resident("body"));
    REQUIRE(preserved.mesh_readback_count() == 0);
}

TEST_CASE("mesh pool stores references without geometry copies",
    "[headless][mesh-pool][reference]")
{
    Session session;
    REQUIRE(session.add_mesh("body", make_triangle_mesh()));
    const auto* reference = session.document().scene().find_mesh("body");
    REQUIRE(reference != nullptr);
    REQUIRE(reference->name == "body");
    REQUIRE(reference->vertex_count == 3);
    REQUIRE(reference->index_count == 3);
    REQUIRE(session.mesh_store().contains("body"));
    const auto rest = session.mesh_store().rest_geometry("body", true);
    REQUIRE(rest.has_value());
    REQUIRE(rest->positions.size() == 3);
}

TEST_CASE("new project files omit mesh positions and indices",
    "[headless][mesh-pool][serialization]")
{
    Session source;
    REQUIRE(source.add_mesh("body", make_triangle_mesh()));
    const auto path =
        std::filesystem::temp_directory_path()
        / "orl_reference_mesh_pool_v6.json";
    std::filesystem::remove(path);
    std::string error;
    REQUIRE(source.save(path, &error));
    const auto text = read_text_file(path);
    REQUIRE(text.find("\"format_version\": 6") != std::string::npos);
    REQUIRE(text.find("\"vertex_count\": 3") != std::string::npos);
    REQUIRE(text.find("\"index_count\": 3") != std::string::npos);
    REQUIRE(text.find("\"positions\"") == std::string::npos);
    REQUIRE(text.find("\"indices\"") == std::string::npos);

    Session restored;
    REQUIRE(restored.load(path, &error));
    std::filesystem::remove(path);
    const auto* reference = restored.document().scene().find_mesh("body");
    REQUIRE(reference != nullptr);
    REQUIRE(reference->vertex_count == 3);
    REQUIRE(reference->index_count == 3);
    REQUIRE_FALSE(restored.mesh_store().contains("body"));
    const auto meshes = restored.get_scene_meshes(
        ORL::viewer_core::SceneQueryOptions{true});
    REQUIRE(meshes.size() == 1);
    REQUIRE_FALSE(meshes.front().data_included);
    REQUIRE(meshes.front().geometry_unavailable);
    REQUIRE(meshes.front().positions.empty());
}

TEST_CASE("legacy version 5 mesh arrays migrate into the headless store",
    "[headless][mesh-pool][serialization][legacy]")
{
    Session source;
    REQUIRE(source.add_mesh("body", make_triangle_mesh()));
    const auto path =
        std::filesystem::temp_directory_path()
        / "orl_reference_mesh_pool_v5.json";
    std::filesystem::remove(path);
    std::string error;
    REQUIRE(source.save(path, &error));
    auto text = read_text_file(path);
    const auto version = text.find("\"format_version\": 6");
    REQUIRE(version != std::string::npos);
    text.replace(version, std::string("\"format_version\": 6").size(),
        "\"format_version\": 5");
    const auto counts = text.find("\"index_count\": 3");
    REQUIRE(counts != std::string::npos);
    text.insert(counts + std::string("\"index_count\": 3").size(),
        ",\n      \"positions\": [\n"
        "        [0.0, 0.0, 0.0],\n"
        "        [1.0, 0.0, 0.0],\n"
        "        [0.0, 1.0, 0.0]\n"
        "      ],\n"
        "      \"indices\": [0, 1, 2]");
    write_text_file(path, text);

    Session restored;
    REQUIRE(restored.load(path, &error));
    std::filesystem::remove(path);
    REQUIRE(restored.mesh_store().contains("body"));
    const auto rest = restored.mesh_store().rest_geometry("body", true);
    REQUIRE(rest.has_value());
    REQUIRE(rest->positions.size() == 3);
    REQUIRE(rest->positions[1].x == Catch::Approx(1.0f));
    REQUIRE(rest->indices == std::vector<std::uint32_t>{0, 1, 2});
    const auto meshes = restored.get_scene_meshes(
        ORL::viewer_core::SceneQueryOptions{true});
    REQUIRE(meshes.size() == 1);
    REQUIRE(meshes.front().data_included);
    REQUIRE_FALSE(meshes.front().geometry_unavailable);
    REQUIRE(meshes.front().positions.size() == 3);
}

TEST_CASE("scene mesh queries request geometry only when include_data is set",
    "[headless][mesh-pool][query]")
{
    Session session;
    ORL::viewer_core::MeshReference reference;
    reference.name = "body";
    reference.vertex_count = 3;
    reference.index_count = 3;
    REQUIRE(session.document().scene().add_mesh(std::move(reference)));

    FakeGeometryProvider fake;
    session.set_geometry_provider(&fake);

    const auto metadata = session.get_scene_meshes();
    REQUIRE(metadata.size() == 1);
    REQUIRE(metadata.front().vertex_count == 3);
    REQUIRE_FALSE(metadata.front().data_included);
    REQUIRE_FALSE(metadata.front().geometry_unavailable);
    REQUIRE(fake.rest_calls == 0);

    const auto from_fake = session.get_scene_meshes(
        ORL::viewer_core::SceneQueryOptions{true});
    REQUIRE(fake.rest_calls == 1);
    REQUIRE(from_fake.front().data_included);
    REQUIRE_FALSE(from_fake.front().geometry_unavailable);
    REQUIRE(from_fake.front().positions.size() == 3);
    REQUIRE(from_fake.front().indices.size() == 3);

    session.set_geometry_provider(nullptr);
    const auto unavailable = session.get_scene_meshes(
        ORL::viewer_core::SceneQueryOptions{true});
    REQUIRE_FALSE(unavailable.front().data_included);
    REQUIRE(unavailable.front().geometry_unavailable);
    REQUIRE(unavailable.front().positions.empty());

    const auto no_provider = ORL::viewer_core::build_scene_snapshot(
        session.document(), "cpu", session.epoch(), session.revision(),
        ORL::viewer_core::SceneQueryOptions{true});
    REQUIRE(no_provider.scene_meshes.size() == 1);
    REQUIRE_FALSE(no_provider.scene_meshes.front().data_included);
    REQUIRE(no_provider.scene_meshes.front().geometry_unavailable);

    Session headless;
    REQUIRE(headless.add_mesh("body", make_triangle_mesh()));
    const auto from_store = headless.get_scene_meshes(
        ORL::viewer_core::SceneQueryOptions{true});
    REQUIRE(from_store.size() == 1);
    REQUIRE(from_store.front().data_included);
    REQUIRE_FALSE(from_store.front().geometry_unavailable);
    REQUIRE(from_store.front().positions.size() == 3);
    REQUIRE(from_store.front().positions[1].values[0]
        == Catch::Approx(1.0));
}
