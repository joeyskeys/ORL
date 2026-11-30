#include <filesystem>
#include <string>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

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
    REQUIRE(second.document().components().find("root") == nullptr);

    const auto second_root = second.create_joint(
        "root", glm::vec3{4.0f, 0.0f, 0.0f});
    REQUIRE(second_root);
    REQUIRE(second.document().components().find("root") != nullptr);
    REQUIRE(second.document().components().find("root")->id == second_root);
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
    REQUIRE(source.document().scene().add_object(
        "body_object", "body") != 0);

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
    REQUIRE(restored.document().scene().find_object("body_object") != nullptr);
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
