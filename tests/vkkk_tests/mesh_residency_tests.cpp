#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <vector>

#include "concepts/mesh.h"

TEST_CASE("vkkk mesh CPU release preserves GPU upload metadata",
    "[vkkk][mesh-residency]")
{
    vkkk::Mesh mesh({vkkk::VERTEX, vkkk::NORMAL});
    const std::vector<float> vertices{
        0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,
        1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f,
    };
    const std::vector<std::uint32_t> indices{0, 1, 2};
    mesh.load(
        3, reinterpret_cast<const char*>(vertices.data()),
        static_cast<std::uint32_t>(vertices.size() * sizeof(float)),
        1, reinterpret_cast<const char*>(indices.data()),
        static_cast<std::uint32_t>(indices.size() * sizeof(std::uint32_t)));

    REQUIRE(mesh.cpu_data_resident());
    REQUIRE(mesh.vcnt == 3);
    REQUIRE(mesh.icnt == 1);
    REQUIRE(mesh.comp_size == 6);
    REQUIRE(mesh.strides == std::vector<std::uint32_t>{0, 3});

    mesh.release_cpu_data();

    REQUIRE_FALSE(mesh.cpu_data_resident());
    REQUIRE(mesh.vbuf == nullptr);
    REQUIRE(mesh.ibuf == nullptr);
    REQUIRE(mesh.vcnt == 3);
    REQUIRE(mesh.icnt == 1);
    REQUIRE(mesh.comp_size == 6);
    REQUIRE(mesh.comps.size() == 2);
    // After the CPU copy is released, counts remain so a metadata-only
    // mesh reference can still describe the mesh without vertex arrays.
    REQUIRE(mesh.vcnt != 0);
    REQUIRE(static_cast<std::size_t>(mesh.icnt) * 3u == 3);
}
