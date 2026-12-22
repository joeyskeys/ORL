#include <algorithm>
#include <filesystem>
#include <string>
#include <tuple>
#include <utility>
#include <variant>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <glm/mat4x4.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/vec4.hpp>

#include "ORL/frame.h"
#include "headless_session.hpp"
#include "orlrig/joint.hpp"
#include "project_serialization.hpp"

namespace
{

using ORL::frame_dx;
using ORL::frame_gl;
using ORL::viewer_core::MirrorAxis;
using ORL::viewer_headless::Session;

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
        "body", std::filesystem::path{"models/body.obj"}, {}}));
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

    ORL::viewer_core::MeshAsset body;
    body.name = "body";
    body.source_path = std::filesystem::path{"assets/body.obj"};
    REQUIRE(scene.add_mesh(std::move(body)));
    REQUIRE(scene.mesh_pool().contains("body"));
    REQUIRE(scene.mesh_pool().find("body") == scene.find_mesh("body"));
    REQUIRE(scene.objects().empty());

    ORL::viewer_core::MeshAsset duplicate;
    duplicate.name = "body";
    REQUIRE_FALSE(scene.add_mesh(std::move(duplicate)));
    REQUIRE(scene.mesh_pool().meshes().size() == 1);

    REQUIRE(scene.remove_mesh("body"));
    REQUIRE(scene.mesh_pool().meshes().empty());
    REQUIRE_FALSE(scene.remove_mesh("body"));
}

TEST_CASE("scene objects have typed transform relations with safe reparenting",
    "[headless][scene][mesh-transform-node]")
{
    ORL::viewer_core::SceneModel scene;
    REQUIRE(scene.add_mesh({"shared", {}, {}}));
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
        {"shared", std::filesystem::path{"shared.obj"}, {}}));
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

    ORL::viewer_core::MeshAsset body_mesh;
    body_mesh.name = "body";
    body_mesh.source_path = std::filesystem::path{"body.obj"};
    body_mesh.data.positions = {
        {0.0f, 0.0f, 0.0f},
        {1.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f}};
    body_mesh.data.indices = {0, 1, 2};
    REQUIRE(session.document().scene().add_mesh(std::move(body_mesh)));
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
        "body", std::filesystem::path{"assets/body.obj"}, {}}));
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
