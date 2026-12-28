#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "usd/usd_scene_loader.hpp"

namespace
{

std::filesystem::path fixture_path() {
    return std::filesystem::path{ORL_USD_TEST_DIR} / "cube.usda";
}

const ORL::viewer_core::MeshPoolNode* find_node(
    const ORL::viewer_core::MeshPoolNode& node,
    std::string_view name)
{
    if (node.name == name) {
        return &node;
    }
    for (const auto& child : node.children) {
        if (const auto* found = find_node(child, name)) {
            return found;
        }
    }
    return nullptr;
}

} // namespace

TEST_CASE("usd loader keeps direct meshes and hierarchy",
    "[usd][mesh-pool]")
{
    REQUIRE(ORL::usd_support_enabled());
    const auto loaded = ORL::load_usd_scene(fixture_path());
    INFO(loaded.error);
    REQUIRE(loaded.ok);
    REQUIRE(loaded.tree.name == "cube.usda");
    REQUIRE(loaded.meshes.size() == 1);
    REQUIRE(loaded.meshes.front().prim_path == "/World/Triangle");
    REQUIRE_FALSE(loaded.meshes.front().mesh_name.empty());

    ORL::UsdMeshGeometry geometry;
    std::string geometry_error;
    REQUIRE(ORL::read_usd_mesh_geometry(
        fixture_path(), loaded.meshes.front().prim_path,
        geometry, &geometry_error));
    INFO(geometry_error);
    REQUIRE(geometry.vertex_count == 3);
    REQUIRE(geometry.index_count == 3);
    REQUIRE(geometry.packed_vertices.size() == 18);
    REQUIRE(geometry.packed_vertices[0] == 0.0f);
    REQUIRE(geometry.packed_vertices[6] == 1.0f);

    std::vector<ORL::UsdMeshGeometry> batched;
    REQUIRE(ORL::read_usd_meshes_geometry(
        fixture_path(), {loaded.meshes.front().prim_path},
        batched, &geometry_error));
    REQUIRE(batched.size() == 1);
    REQUIRE(batched.front().vertex_count == geometry.vertex_count);
    REQUIRE(batched.front().index_count == geometry.index_count);

    const auto* world = find_node(loaded.tree.root, "World");
    REQUIRE(world != nullptr);
    REQUIRE(world->kind == ORL::viewer_core::MeshPoolNodeKind::Prim);
    REQUIRE(world->world_model[3][0] == 0.0f);
    REQUIRE(world->world_model[3][1] == 0.0f);
    REQUIRE(world->world_model[3][2] == 0.0f);
    const auto* triangle = find_node(loaded.tree.root, "Triangle");
    REQUIRE(triangle != nullptr);
    REQUIRE(triangle->kind == ORL::viewer_core::MeshPoolNodeKind::Mesh);
    REQUIRE_FALSE(triangle->mesh_name.empty());
    REQUIRE(triangle->prim_path == "/World/Triangle");
    REQUIRE(ORL::viewer_core::find_mesh_pool_node(
        loaded.tree.root, "/World/Triangle") == triangle);
    const auto* instancer = find_node(loaded.tree.root, "Instances");
    REQUIRE(instancer != nullptr);
    REQUIRE(instancer->kind == ORL::viewer_core::MeshPoolNodeKind::Prim);
    const auto* proto_mesh = find_node(loaded.tree.root, "ProtoMesh");
    REQUIRE(proto_mesh != nullptr);
    REQUIRE(proto_mesh->kind == ORL::viewer_core::MeshPoolNodeKind::Prim);
}
