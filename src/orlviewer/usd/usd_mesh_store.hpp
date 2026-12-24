#pragma once

#include <filesystem>
#include <string>
#include <string_view>
#include <unordered_set>

namespace ORL
{

// Keeps opened USD stages alive for the viewer session. Mesh CPU memory
// stays owned by USD; this store never releases those arrays.
class UsdMeshStore {
public:
    static UsdMeshStore& instance();

    void remember_stage(const std::filesystem::path& path);
    void remember_mesh(std::string mesh_name);
    bool contains_mesh(std::string_view mesh_name) const;
    void forget_all();

private:
    UsdMeshStore() = default;

    std::unordered_set<std::string> stages_;
    std::unordered_set<std::string> meshes_;
};

} // namespace ORL
