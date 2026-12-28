#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <vector>

#include "vk_ins/mesh_batch.hpp"

TEST_CASE("vkkk mesh batch planning packs concatenated ranges",
    "[vkkk][mesh-batch]")
{
    std::vector<vkkk::MeshBatchMember> members;
    REQUIRE(vkkk::plan_mesh_batch(
        {
            {"body", 4, 6},
            {"arm", 3, 3},
        },
        members));
    REQUIRE(members.size() == 2);
    REQUIRE(members[0].mesh_name == "body");
    REQUIRE(members[0].vertex_offset == 0);
    REQUIRE(members[0].first_index == 0);
    REQUIRE(members[0].index_count == 6);
    REQUIRE(members[0].vertex_count == 4);
    REQUIRE(members[1].mesh_name == "arm");
    REQUIRE(members[1].vertex_offset == 4);
    REQUIRE(members[1].first_index == 6);
    REQUIRE(members[1].index_count == 3);
    REQUIRE(members[1].vertex_count == 3);
}

TEST_CASE("vkkk mesh batch planning rejects empty sources",
    "[vkkk][mesh-batch]")
{
    std::vector<vkkk::MeshBatchMember> members;
    REQUIRE_FALSE(vkkk::plan_mesh_batch({{"body", 0, 3}}, members));
    REQUIRE(members.empty());
}

TEST_CASE("vkkk mesh batch index rebase shifts packed members",
    "[vkkk][mesh-batch]")
{
    std::vector<std::uint32_t> indices{0, 1, 2, 0, 2, 3};
    vkkk::rebase_mesh_batch_indices(indices.data() + 3, 3, 4);
    REQUIRE(indices == std::vector<std::uint32_t>{0, 1, 2, 4, 6, 7});
}
