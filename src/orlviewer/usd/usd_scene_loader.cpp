#include "usd_scene_loader.hpp"

#include "usd_mesh_store.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdlib>
#include <mutex>
#include <system_error>
#include <string>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>

#if ORL_USE_USD
#include "usd_mesh_store_internal.hpp"

#include <pxr/base/gf/matrix4d.h>
#include <pxr/base/tf/token.h>
#include <pxr/base/vt/array.h>
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usd/primRange.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usdGeom/mesh.h>
#include <pxr/usd/usdGeom/pointInstancer.h>
#include <pxr/usd/usdGeom/xformable.h>

PXR_NAMESPACE_USING_DIRECTIVE
#endif

namespace ORL
{
namespace
{

std::string lowercase_extension(const std::filesystem::path& path) {
    auto extension = path.extension().string();
    for (char& character : extension) {
        character = static_cast<char>(
            std::tolower(static_cast<unsigned char>(character)));
    }
    return extension;
}

#if ORL_USE_USD
void ensure_usd_plugins() {
    static std::once_flag once;
    std::call_once(once, [] {
#ifdef ORL_USD_PLUGIN_DIR
#ifdef _WIN32
        _putenv_s("PXR_PLUGINPATH_NAME", ORL_USD_PLUGIN_DIR);
#else
        setenv("PXR_PLUGINPATH_NAME", ORL_USD_PLUGIN_DIR, 0);
#endif
#endif
    });
}

std::string unique_mesh_name(
    const std::filesystem::path& path, const std::string& prim_path)
{
    std::string name = path.stem().string();
    for (const char character : prim_path) {
        if (character == '/') {
            if (!name.empty() && name.back() != '_') {
                name.push_back('_');
            }
            continue;
        }
        name.push_back(character);
    }
    if (name.empty()) {
        name = "usd_mesh";
    }
    return name;
}
#endif

#if ORL_USE_USD

glm::mat4 to_glm(const GfMatrix4d& matrix) {
    glm::mat4 result{1.0f};
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) {
            result[column][row] = static_cast<float>(matrix[row][column]);
        }
    }
    return result;
}

void collect_point_instancer_prototypes(
    const UsdStageRefPtr& stage, std::unordered_set<std::string>& prototypes)
{
    for (const auto& prim : stage->Traverse()) {
        if (!prim.IsA<UsdGeomPointInstancer>()) {
            continue;
        }
        UsdGeomPointInstancer instancer{prim};
        SdfPathVector targets;
        instancer.GetPrototypesRel().GetTargets(&targets);
        for (const auto& target : targets) {
            prototypes.insert(target.GetString());
        }
    }
}

bool under_prototype(
    const SdfPath& path, const std::unordered_set<std::string>& prototypes)
{
    for (const auto& prototype : prototypes) {
        if (path.HasPrefix(SdfPath{prototype})) {
            return true;
        }
    }
    return false;
}

bool read_mesh_geometry(
    const UsdPrim& prim,
    const std::filesystem::path& source_path,
    UsdMeshGeometry& geometry,
    std::string* error)
{
    UsdGeomMesh mesh{prim};
    VtVec3fArray points;
    VtIntArray counts;
    VtIntArray indices;
    if (!mesh.GetPointsAttr().Get(&points) || points.empty()) {
        if (error != nullptr) {
            *error = "USD mesh '" + prim.GetPath().GetString()
                + "' has no points";
        }
        return false;
    }
    mesh.GetFaceVertexCountsAttr().Get(&counts);
    mesh.GetFaceVertexIndicesAttr().Get(&indices);

    VtVec3fArray normals;
    TfToken interpolation = UsdGeomTokens->vertex;
    const bool has_normals = mesh.GetNormalsAttr().Get(&normals)
        && !normals.empty();
    if (has_normals) {
        interpolation = mesh.GetNormalsInterpolation();
    }

    geometry.mesh_name = unique_mesh_name(
        source_path, prim.GetPath().GetString());
    geometry.prim_path = prim.GetPath().GetString();
    UsdGeomXformable xform{prim};
    geometry.model = to_glm(
        xform.ComputeLocalToWorldTransform(UsdTimeCode::Default()));
    geometry.vertex_count = points.size();
    geometry.packed_vertices.resize(points.size() * 6u);
    for (std::size_t index = 0; index < points.size(); ++index) {
        float* destination = geometry.packed_vertices.data() + index * 6u;
        destination[0] = points[index][0];
        destination[1] = points[index][1];
        destination[2] = points[index][2];
        GfVec3f normal{0.0f, 1.0f, 0.0f};
        if (has_normals
            && (interpolation == UsdGeomTokens->vertex
                || interpolation == UsdGeomTokens->varying)
            && index < normals.size())
        {
            normal = normals[index];
        } else if (has_normals && interpolation == UsdGeomTokens->constant) {
            normal = normals[0];
        }
        destination[3] = normal[0];
        destination[4] = normal[1];
        destination[5] = normal[2];
    }

    geometry.indices.clear();
    std::size_t cursor = 0;
    for (const int count : counts) {
        if (count < 3
            || cursor + static_cast<std::size_t>(count) > indices.size())
        {
            if (error != nullptr) {
                *error = "USD mesh '" + prim.GetPath().GetString()
                    + "' has invalid face indices";
            }
            return false;
        }
        const auto first = static_cast<std::uint32_t>(indices[cursor]);
        for (int corner = 1; corner + 1 < count; ++corner) {
            geometry.indices.push_back(first);
            geometry.indices.push_back(
                static_cast<std::uint32_t>(indices[cursor + corner]));
            geometry.indices.push_back(
                static_cast<std::uint32_t>(indices[cursor + corner + 1]));
        }
        cursor += static_cast<std::size_t>(count);
    }
    geometry.index_count = geometry.indices.size();
    return true;
}

viewer_core::MeshPoolNode make_node(
    const UsdPrim& prim,
    const std::filesystem::path& source_path,
    const std::unordered_set<std::string>& loaded_meshes)
{
    viewer_core::MeshPoolNode node;
    node.name = prim.GetName().GetString();
    node.prim_path = prim.GetPath().GetString();
    if (UsdGeomXformable xform{prim}; xform) {
        GfMatrix4d local{1.0};
        bool resets_xform_stack = false;
        if (xform.GetLocalTransformation(
                &local, &resets_xform_stack, UsdTimeCode::Default()))
        {
            node.local_model = to_glm(local);
        }
        node.world_model = to_glm(
            xform.ComputeLocalToWorldTransform(UsdTimeCode::Default()));
    }
    if (prim.IsA<UsdGeomMesh>()
        && loaded_meshes.contains(node.prim_path))
    {
        node.kind = viewer_core::MeshPoolNodeKind::Mesh;
        node.mesh_name = unique_mesh_name(source_path, node.prim_path);
    } else {
        node.kind = viewer_core::MeshPoolNodeKind::Prim;
    }
    for (const auto& child : prim.GetChildren()) {
        node.children.push_back(
            make_node(child, source_path, loaded_meshes));
    }
    return node;
}

#endif

} // namespace

bool is_usd_path(const std::filesystem::path& path) {
    const auto extension = lowercase_extension(path);
    return extension == ".usd" || extension == ".usda"
        || extension == ".usdc" || extension == ".usdz";
}

bool usd_support_enabled() {
#if ORL_USE_USD
    return true;
#else
    return false;
#endif
}

UsdSceneLoadResult load_usd_scene(const std::filesystem::path& path) {
    UsdSceneLoadResult result;
#if !ORL_USE_USD
    result.error = "OpenUSD support is disabled in this build";
    return result;
#else
    std::error_code path_error;
    auto source_path = std::filesystem::absolute(path, path_error);
    if (path_error) {
        source_path = path;
    } else {
        source_path = source_path.lexically_normal();
    }
    if (!std::filesystem::exists(source_path)) {
        result.error = "USD file does not exist: " + source_path.string();
        return result;
    }

    ensure_usd_plugins();
    auto stage = UsdStage::Open(source_path.string());
    if (!stage) {
        result.error = "Unable to open USD stage '"
            + source_path.string() + "'";
        return result;
    }

    std::unordered_set<std::string> prototypes;
    collect_point_instancer_prototypes(stage, prototypes);

    std::unordered_set<std::string> loaded_meshes;
    for (const auto& prim : stage->Traverse()) {
        if (!prim.IsA<UsdGeomMesh>()) {
            continue;
        }
        if (under_prototype(prim.GetPath(), prototypes)) {
            continue;
        }
        UsdMeshCatalogEntry entry;
        entry.prim_path = prim.GetPath().GetString();
        entry.mesh_name = unique_mesh_name(source_path, entry.prim_path);
        UsdGeomXformable xform{prim};
        entry.model = to_glm(
            xform.ComputeLocalToWorldTransform(UsdTimeCode::Default()));
        loaded_meshes.insert(entry.prim_path);
        result.meshes.push_back(std::move(entry));
    }
    if (result.meshes.empty()) {
        result.error = "no direct USD mesh loaded from '"
            + source_path.string() + "'";
        return result;
    }

    result.tree.name = source_path.filename().string();
    result.tree.source_path = source_path;
    result.tree.root.name = result.tree.name;
    result.tree.root.kind = viewer_core::MeshPoolNodeKind::Asset;
    for (const auto& child : stage->GetPseudoRoot().GetChildren()) {
        result.tree.root.children.push_back(
            make_node(child, source_path, loaded_meshes));
    }

    usd_mesh_store_keep_stage(source_path, stage);
    for (const auto& mesh : result.meshes) {
        UsdMeshStore::instance().remember_mesh(mesh.mesh_name);
    }
    result.ok = true;
    return result;
#endif
}

bool read_usd_mesh_geometry(
    const std::filesystem::path& path,
    std::string_view prim_path,
    UsdMeshGeometry& geometry,
    std::string* error)
{
    std::vector<UsdMeshGeometry> geometries;
    if (!read_usd_meshes_geometry(
            path, {std::string{prim_path}}, geometries, error))
    {
        return false;
    }
    geometry = std::move(geometries.front());
    return true;
}

bool read_usd_meshes_geometry(
    const std::filesystem::path& path,
    const std::vector<std::string>& prim_paths,
    std::vector<UsdMeshGeometry>& geometries,
    std::string* error)
{
    geometries.clear();
#if !ORL_USE_USD
    if (error != nullptr) {
        *error = "OpenUSD support is disabled in this build";
    }
    return false;
#else
    if (prim_paths.empty()) {
        return true;
    }

    std::error_code path_error;
    auto source_path = std::filesystem::absolute(path, path_error);
    if (path_error) {
        source_path = path;
    } else {
        source_path = source_path.lexically_normal();
    }

    ensure_usd_plugins();
    auto stage = usd_mesh_store_stage(source_path);
    if (!stage) {
        stage = UsdStage::Open(source_path.string());
        if (!stage) {
            if (error != nullptr) {
                *error = "Unable to open USD stage '"
                    + source_path.string() + "'";
            }
            return false;
        }
        usd_mesh_store_keep_stage(source_path, stage);
    }

    geometries.resize(prim_paths.size());
    auto read_one = [&](std::size_t index, std::string* local_error) {
        const UsdPrim prim = stage->GetPrimAtPath(SdfPath{prim_paths[index]});
        if (!prim || !prim.IsA<UsdGeomMesh>()) {
            if (local_error != nullptr) {
                *local_error = "USD mesh prim '" + prim_paths[index]
                    + "' was not found in '" + source_path.string() + "'";
            }
            return false;
        }
        return read_mesh_geometry(
            prim, source_path, geometries[index], local_error);
    };

    if (prim_paths.size() == 1) {
        return read_one(0, error);
    }

    const unsigned int hardware = std::max(1u, std::thread::hardware_concurrency());
    const unsigned int worker_count = std::min(
        hardware, static_cast<unsigned int>(prim_paths.size()));
    std::atomic<std::size_t> next{0};
    std::atomic<bool> failed{false};
    std::mutex error_mutex;
    std::string first_error;

    auto worker = [&]() {
        while (!failed.load(std::memory_order_relaxed)) {
            const std::size_t index = next.fetch_add(1, std::memory_order_relaxed);
            if (index >= prim_paths.size()) {
                return;
            }
            std::string local_error;
            if (!read_one(index, &local_error)) {
                failed.store(true, std::memory_order_relaxed);
                std::lock_guard<std::mutex> lock(error_mutex);
                if (first_error.empty()) {
                    first_error = std::move(local_error);
                }
                return;
            }
        }
    };

    std::vector<std::thread> workers;
    workers.reserve(worker_count > 0 ? worker_count - 1 : 0);
    for (unsigned int index = 1; index < worker_count; ++index) {
        workers.emplace_back(worker);
    }
    worker();
    for (auto& thread : workers) {
        thread.join();
    }
    if (failed.load(std::memory_order_relaxed)) {
        geometries.clear();
        if (error != nullptr) {
            *error = first_error.empty()
                ? "failed to read USD mesh geometry"
                : first_error;
        }
        return false;
    }
    return true;
#endif
}

} // namespace ORL
