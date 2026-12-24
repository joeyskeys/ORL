#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include <glm/mat4x4.hpp>

#include "../core/mesh_pool.hpp"

namespace ORL
{

struct UsdMeshGeometry {
    std::string mesh_name;
    std::string prim_path;
    glm::mat4 model{1.0f};
    std::vector<float> packed_vertices;
    std::vector<std::uint32_t> indices;
    std::size_t vertex_count = 0;
    std::size_t index_count = 0;
};

// Hierarchy catalog entry. Import records identity and placement only;
// packed vertex and index arrays are read later, when the mesh is placed.
struct UsdMeshCatalogEntry {
    std::string mesh_name;
    std::string prim_path;
    glm::mat4 model{1.0f};
};

struct UsdSceneLoadResult {
    bool ok = false;
    std::string error;
    viewer_core::MeshPoolAssetTree tree;
    std::vector<UsdMeshCatalogEntry> meshes;
};

bool is_usd_path(const std::filesystem::path& path);
bool usd_support_enabled();

// Opens a USD stage and records the prim hierarchy plus direct mesh
// identity. Vertex and index arrays stay unread until
// read_usd_mesh_geometry(). The stage remains alive in UsdMeshStore.
UsdSceneLoadResult load_usd_scene(const std::filesystem::path& path);

// Reads one catalogued USD mesh through the USD API and packs VERTEX+NORMAL
// staging buffers for the current GPU upload path. The stage remains the
// owner of the source arrays.
bool read_usd_mesh_geometry(
    const std::filesystem::path& path,
    std::string_view prim_path,
    UsdMeshGeometry& geometry,
    std::string* error = nullptr);

// Reads many catalogued meshes from one stage. Independent prim reads run
// concurrently; the stage remains the owner of the source arrays.
bool read_usd_meshes_geometry(
    const std::filesystem::path& path,
    const std::vector<std::string>& prim_paths,
    std::vector<UsdMeshGeometry>& geometries,
    std::string* error = nullptr);

} // namespace ORL
