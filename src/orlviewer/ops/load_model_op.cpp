#include "load_model_op.hpp"

#include <cstdint>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>

#include <glm/geometric.hpp>
#include <glm/matrix.hpp>
#include <glm/vec3.hpp>

#include "asset_mgr/drawable_mgr.h"
#include "../mesh_frame_conversion.hpp"
#include "../runtime_config.hpp"
#include "../usd/usd_mesh_store.hpp"
#include "../usd/usd_scene_loader.hpp"
#include "vk_ins/types.h"

#if ORL_USE_QT6
#include <QFileDialog>
#include <QString>
#include <QWidget>

#include "gui/qt_backend.hpp"
#elif defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <commdlg.h>
#endif

namespace ORL
{
namespace
{

constexpr unsigned int kObjImportFlags =
    aiProcess_Triangulate | aiProcess_JoinIdenticalVertices
    | aiProcess_GenSmoothNormals | aiProcess_OptimizeMeshes
    | aiProcess_OptimizeGraph;

struct ObjMeshCatalogEntry {
    std::string name;
    std::uint32_t submesh = 0;
};

std::filesystem::path normalized_path(const std::filesystem::path& path) {
    std::error_code path_error;
    auto source_path = std::filesystem::absolute(path, path_error);
    if (path_error) {
        return path;
    }
    return source_path.lexically_normal();
}

struct ObjSceneCache {
    std::filesystem::path path;
    std::unique_ptr<Assimp::Importer> importer;
};

ObjSceneCache& obj_scene_cache() {
    static ObjSceneCache cache;
    return cache;
}

const aiScene* cached_obj_scene(
    const std::filesystem::path& path, std::string* error)
{
    const auto normalized = normalized_path(path);
    auto& cache = obj_scene_cache();
    if (cache.importer != nullptr && cache.path == normalized) {
        return cache.importer->GetScene();
    }

    auto importer = std::make_unique<Assimp::Importer>();
    const aiScene* imported = importer->ReadFile(
        normalized.string().c_str(), kObjImportFlags);
    if (imported == nullptr
        || (imported->mFlags & AI_SCENE_FLAGS_INCOMPLETE) != 0
        || imported->mRootNode == nullptr)
    {
        if (error != nullptr) {
            *error = std::string{"failed to import model: "}
                + importer->GetErrorString();
        }
        return nullptr;
    }
    cache.path = normalized;
    cache.importer = std::move(importer);
    return cache.importer->GetScene();
}

std::size_t known_mesh_count(
    const vkkk::Scene& scene,
    const viewer_core::SceneModel* scene_model,
    const MeshSourceMap& mesh_sources)
{
    std::unordered_set<std::string> names;
    for (const auto& [name, _] : mesh_sources) {
        names.insert(name);
    }
    if (scene_model != nullptr) {
        for (const auto& mesh : scene_model->meshes()) {
            names.insert(mesh.name);
        }
    }
    if (scene.drawable_mgr != nullptr) {
        for (const auto& name : scene.drawable_mgr->mesh_names()) {
            names.insert(name);
        }
    }
    return names.size();
}

bool catalog_obj_meshes(
    const std::filesystem::path& path,
    const std::string& base_name,
    const vkkk::Scene& scene,
    const viewer_core::SceneModel* scene_model,
    const MeshSourceMap& mesh_sources,
    std::vector<ObjMeshCatalogEntry>& entries,
    std::string* error)
{
    if (!std::filesystem::exists(std::filesystem::absolute(path))) {
        if (error != nullptr) {
            *error = "model file does not exist";
        }
        return false;
    }

    const aiScene* imported = cached_obj_scene(path, error);
    if (imported == nullptr) {
        return false;
    }

    std::unordered_set<std::string> reserved;
    for (const auto& [name, _] : mesh_sources) {
        reserved.insert(name);
    }
    if (scene_model != nullptr) {
        for (const auto& mesh : scene_model->meshes()) {
            reserved.insert(mesh.name);
        }
    }
    if (scene.drawable_mgr != nullptr) {
        for (const auto& name : scene.drawable_mgr->mesh_names()) {
            reserved.insert(name);
        }
    }

    const auto visit = [&](auto&& self, const aiNode* node) -> void {
        for (unsigned int index = 0; index < node->mNumMeshes; ++index) {
            std::string mesh_name = base_name;
            if (reserved.contains(mesh_name)) {
                mesh_name = base_name + "_"
                    + std::to_string(known_mesh_count(
                        scene, scene_model, mesh_sources) + entries.size());
            }
            reserved.insert(mesh_name);
            entries.push_back(
                {std::move(mesh_name), node->mMeshes[index]});
        }
        for (unsigned int index = 0; index < node->mNumChildren; ++index) {
            self(self, node->mChildren[index]);
        }
    };
    visit(visit, imported->mRootNode);
    if (entries.empty()) {
        if (error != nullptr) {
            *error = "no mesh loaded from '" + path.string() + "'";
        }
        return false;
    }
    return true;
}

bool load_obj_submesh(
    const std::filesystem::path& path,
    std::uint32_t submesh,
    vkkk::Mesh& mesh,
    std::string* error)
{
    const aiScene* imported = cached_obj_scene(path, error);
    if (imported == nullptr) {
        return false;
    }
    if (submesh >= imported->mNumMeshes || imported->mMeshes[submesh] == nullptr) {
        if (error != nullptr) {
            *error = "OBJ mesh index is out of range";
        }
        return false;
    }
    mesh.load(imported->mMeshes[submesh]);
    return true;
}

} // namespace

LoadModelOp::LoadModelOp(vkkk::Scene& scene, vkkk::Context& context, vkkk::WindowBackend* window,
    Frame world_frame, Frame file_frame, MeshSourceMap& mesh_sources,
    viewer_core::SceneModel* scene_model)
    : scene(scene)
    , context(context)
    , window(window)
    , world_frame(world_frame)
    , file_frame(file_frame)
    , mesh_sources(mesh_sources)
    , scene_model(scene_model)
{
}

void LoadModelOp::on_eval(const InputEvent&) {
    if (busy) {
        return;
    }
    busy = true;
    struct BusyGuard {
        bool& flag;
        ~BusyGuard() { flag = false; }
    } guard{busy};

    const auto path = open_obj_dialog();
    if (path.empty()) {
        return;
    }
    std::string error;
    if (!load_file(path, nullptr, &error, false)) {
        std::cerr << "LoadModelOp: " << error << '\n';
    }
}

bool LoadModelOp::load_file(const std::filesystem::path& path,
    std::vector<std::string>* added_meshes,
    std::string* error,
    bool create_scene_objects)
{
    if (added_meshes != nullptr) {
        added_meshes->clear();
    }
    if (scene.drawable_mgr == nullptr) {
        if (error != nullptr) {
            *error = "scene has no DrawableMgr";
        }
        return false;
    }

    const std::string base_name = path.stem().string();
    const bool usd_file = is_usd_path(path);
    const auto source_path = normalized_path(path);
    std::vector<std::string> added;

    if (usd_file) {
        const auto usd_loaded = load_usd_scene(path);
        if (!usd_loaded.ok) {
            if (error != nullptr) {
                *error = usd_loaded.error;
            }
            return false;
        }
        if (scene_model != nullptr) {
            scene_model->add_mesh_asset_tree(usd_loaded.tree);
        }
        for (const auto& mesh : usd_loaded.meshes) {
            if (scene_model != nullptr) {
                viewer_core::MeshReference reference;
                reference.name = mesh.mesh_name;
                reference.source_path = source_path;
                reference.source_prim = mesh.prim_path;
                reference.model = mesh.model;
                scene_model->remove_mesh(mesh.mesh_name);
                if (!scene_model->add_mesh(std::move(reference))) {
                    if (error != nullptr) {
                        *error = "failed to add neutral mesh '"
                            + mesh.mesh_name + "'";
                    }
                    return false;
                }
            }
            mesh_sources[mesh.mesh_name] = source_path;
            added.push_back(mesh.mesh_name);
        }
    } else {
        std::vector<ObjMeshCatalogEntry> entries;
        if (!catalog_obj_meshes(
                path, base_name, scene, scene_model, mesh_sources,
                entries, error))
        {
            return false;
        }
        for (const auto& entry : entries) {
            if (scene_model != nullptr) {
                viewer_core::MeshReference reference;
                reference.name = entry.name;
                reference.source_path = source_path;
                reference.source_submesh = entry.submesh;
                scene_model->remove_mesh(entry.name);
                if (!scene_model->add_mesh(std::move(reference))) {
                    if (error != nullptr) {
                        *error = "failed to add neutral mesh '"
                            + entry.name + "'";
                    }
                    return false;
                }
            }
            mesh_sources[entry.name] = source_path;
            added.push_back(entry.name);
        }
    }

    if (added.empty()) {
        if (error != nullptr) {
            *error = "no mesh loaded from '" + path.string() + "'";
        }
        return false;
    }
    if (added_meshes != nullptr) {
        *added_meshes = added;
    }

    if (create_scene_objects) {
        if (!ensure_meshes_geometry(added, error)) {
            return false;
        }
        for (const auto& mesh_name : added) {
            const std::string object_name = unique_object_name(mesh_name);
            if (!scene.add_object(object_name, mesh_name)) {
                if (error != nullptr) {
                    *error = "failed to add scene object '" + object_name + "'";
                }
                return false;
            }
            if (scene_model != nullptr
                && scene_model->add_object(object_name, mesh_name) == 0)
            {
                if (error != nullptr) {
                    *error = "failed to add neutral scene object '"
                        + object_name + "'";
                }
                return false;
            }
            std::cout << "Loaded model '" << object_name << "' from "
                      << path.string() << '\n';
        }
    }
    return true;
}

bool LoadModelOp::ensure_mesh_geometry(
    std::string_view mesh_name, std::string* error)
{
    return ensure_meshes_geometry({std::string{mesh_name}}, error);
}

bool LoadModelOp::ensure_meshes_geometry(
    const std::vector<std::string>& mesh_names, std::string* error)
{
    if (scene.drawable_mgr == nullptr) {
        if (error != nullptr) {
            *error = "scene has no DrawableMgr";
        }
        return false;
    }

    std::vector<std::string> names;
    names.reserve(mesh_names.size());
    std::unordered_set<std::string> seen;
    for (const auto& mesh_name : mesh_names) {
        if (mesh_name.empty() || !seen.insert(mesh_name).second) {
            continue;
        }
        names.push_back(mesh_name);
    }
    if (names.empty()) {
        return true;
    }

    struct UsdReadJob {
        std::string name;
        std::string prim_path;
    };
    std::unordered_map<std::string, std::vector<UsdReadJob>> usd_jobs;

    try {
        for (const auto& name : names) {
            if (scene.drawable_mgr->find_mesh(name) != nullptr) {
                continue;
            }

            const viewer_core::MeshReference* reference = nullptr;
            if (scene_model != nullptr) {
                reference = scene_model->find_mesh(name);
            }
            const auto source = mesh_sources.find(name);
            const std::filesystem::path source_path = reference != nullptr
                ? reference->source_path
                : (source != mesh_sources.end()
                    ? source->second
                    : std::filesystem::path{});
            if (source_path.empty()) {
                if (error != nullptr) {
                    *error = "mesh '" + name + "' has no source path";
                }
                return false;
            }

            if (is_usd_path(source_path)) {
                if (reference == nullptr || reference->source_prim.empty()) {
                    if (error != nullptr) {
                        *error = "USD mesh '" + name + "' has no source prim";
                    }
                    return false;
                }
                usd_jobs[source_path.lexically_normal().generic_string()]
                    .push_back({name, reference->source_prim});
                continue;
            }

            const std::uint32_t submesh = reference != nullptr
                ? reference->source_submesh
                : 0;
            vkkk::Mesh mesh({vkkk::VERTEX, vkkk::NORMAL});
            if (!load_obj_submesh(source_path, submesh, mesh, error)) {
                return false;
            }
            std::string mesh_error;
            if (!convert_mesh_to_frame(
                    mesh, file_frame, world_frame, &mesh_error))
            {
                if (error != nullptr) {
                    *error = std::move(mesh_error);
                }
                return false;
            }
            scene.drawable_mgr->load_mesh(
                name,
                {vkkk::VERTEX, vkkk::NORMAL},
                mesh.vcnt,
                reinterpret_cast<const char*>(mesh.vbuf),
                mesh.vcnt * mesh.comp_size
                    * static_cast<std::uint32_t>(sizeof(float)),
                mesh.icnt,
                reinterpret_cast<const char*>(mesh.ibuf),
                mesh.icnt * 3u
                    * static_cast<std::uint32_t>(sizeof(std::uint32_t)));
            if (scene_model != nullptr) {
                scene_model->set_mesh_counts(
                    name,
                    mesh.vcnt,
                    static_cast<std::size_t>(mesh.icnt) * 3u);
            }
        }

        for (auto& [source_key, jobs] : usd_jobs) {
            std::vector<std::string> prim_paths;
            prim_paths.reserve(jobs.size());
            for (const auto& job : jobs) {
                prim_paths.push_back(job.prim_path);
            }
            std::vector<UsdMeshGeometry> geometries;
            if (!read_usd_meshes_geometry(
                    source_key, prim_paths, geometries, error))
            {
                return false;
            }
            if (geometries.size() != jobs.size()) {
                if (error != nullptr) {
                    *error = "USD geometry count does not match requested meshes";
                }
                return false;
            }
            for (std::size_t index = 0; index < jobs.size(); ++index) {
                const auto& geometry = geometries[index];
                scene.drawable_mgr->load_mesh(
                    jobs[index].name,
                    {vkkk::VERTEX, vkkk::NORMAL},
                    static_cast<std::uint32_t>(geometry.vertex_count),
                    reinterpret_cast<const char*>(
                        geometry.packed_vertices.data()),
                    static_cast<std::uint32_t>(
                        geometry.packed_vertices.size() * sizeof(float)),
                    static_cast<std::uint32_t>(geometry.indices.size() / 3u),
                    reinterpret_cast<const char*>(geometry.indices.data()),
                    static_cast<std::uint32_t>(
                        geometry.indices.size() * sizeof(std::uint32_t)));
                if (scene_model != nullptr) {
                    scene_model->set_mesh_counts(
                        jobs[index].name,
                        geometry.vertex_count,
                        geometry.index_count);
                }
            }
        }
    }
    catch (const std::exception& exception) {
        if (error != nullptr) {
            *error = exception.what();
        }
        return false;
    }

    std::vector<std::pair<std::string, const vkkk::Mesh*>> uploads;
    uploads.reserve(names.size());
    for (const auto& name : names) {
        auto* mesh = scene.drawable_mgr->find_mesh(name);
        if (mesh == nullptr) {
            if (error != nullptr) {
                *error = "mesh '" + name + "' has no geometry to upload";
            }
            return false;
        }
        if (!mesh->cpu_data_resident()) {
            continue;
        }
        uploads.emplace_back(name, mesh);
    }

    try {
        if (!uploads.empty() && !context.load_meshes(uploads)) {
            if (error != nullptr) {
                *error = "GPU rejected one or more meshes";
            }
            return false;
        }
    }
    catch (const std::exception& exception) {
        if (error != nullptr) {
            *error = exception.what();
        }
        return false;
    }

    if (runtime_config.device == ComputeDevice::Gpu) {
        // USD keeps its own stage memory. Only the packed GPU staging
        // copy is released after upload.
        for (const auto& [name, _] : uploads) {
            scene.drawable_mgr->release_cpu_mesh(name);
        }
    }
    // Rebuild once after this upload group. Callers that restore many
    // objects one by one must not pay a full batch rebuild per object.
    if (!uploads.empty()
        && mesh_batches != nullptr
        && scene.drawable_mgr != nullptr)
    {
        mesh_batches->rebuild(*scene.drawable_mgr);
    }
    return true;
}

std::string LoadModelOp::unique_object_name(std::string base) const {
    if (base.empty()) {
        base = "model";
    }
    if (scene.find_object(base) == nullptr) {
        return base;
    }
    for (int index = 1;; ++index) {
        std::string candidate = base + "_" + std::to_string(index);
        if (scene.find_object(candidate) == nullptr) {
            return candidate;
        }
    }
}

std::filesystem::path LoadModelOp::open_obj_dialog() const {
#if ORL_USE_QT6
    QWidget* parent = nullptr;
    if (auto* qt = dynamic_cast<vkkk::QtBackend*>(window)) {
        parent = qt->main_window();
    }
    const QString selected = QFileDialog::getOpenFileName(parent, QStringLiteral("Open Model"),
        QString(),
        usd_support_enabled()
            ? QStringLiteral(
                "Models (*.obj *.usd *.usda *.usdc *.usdz);;"
                "Wavefront OBJ (*.obj);;"
                "USD (*.usd *.usda *.usdc *.usdz);;"
                "All Files (*)")
            : QStringLiteral("Wavefront OBJ (*.obj);;All Files (*)"));
    if (selected.isEmpty()) {
        return {};
    }
#ifdef _WIN32
    return std::filesystem::path(selected.toStdWString());
#else
    return std::filesystem::path(selected.toStdString());
#endif
#elif defined(_WIN32)
    wchar_t file_buffer[32768] = {};
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = window != nullptr ? reinterpret_cast<HWND>(window->native_handle()) : nullptr;
    ofn.lpstrFilter = usd_support_enabled()
        ? L"Models (*.obj;*.usd;*.usda;*.usdc;*.usdz)\0*.obj;*.usd;*.usda;*.usdc;*.usdz\0"
          L"Wavefront OBJ (*.obj)\0*.obj\0"
          L"USD (*.usd;*.usda;*.usdc;*.usdz)\0*.usd;*.usda;*.usdc;*.usdz\0"
        : L"Wavefront OBJ (*.obj)\0*.obj\0";
    ofn.lpstrFile = file_buffer;
    ofn.nMaxFile = static_cast<DWORD>(sizeof(file_buffer) / sizeof(file_buffer[0]));
    ofn.lpstrTitle = L"Open Model";
    ofn.lpstrDefExt = L"obj";
    ofn.Flags = OFN_EXPLORER | OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    if (GetOpenFileNameW(&ofn) != TRUE) {
        return {};
    }
    return std::filesystem::path(file_buffer);
#else
    std::cerr << "LoadModelOp: file dialog is only implemented on Windows\n";
    return {};
#endif
}

} // namespace ORL
