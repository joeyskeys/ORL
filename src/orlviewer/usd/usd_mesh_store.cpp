#include "usd_mesh_store.hpp"

#if ORL_USE_USD
#include "usd_mesh_store_internal.hpp"

#include <unordered_map>
#endif

namespace ORL
{
#if ORL_USE_USD
namespace
{

std::unordered_map<std::string, PXR_NS::UsdStageRefPtr>& stages() {
    static std::unordered_map<std::string, PXR_NS::UsdStageRefPtr> value;
    return value;
}

} // namespace
#endif

UsdMeshStore& UsdMeshStore::instance() {
    static UsdMeshStore store;
    return store;
}

void UsdMeshStore::remember_stage(const std::filesystem::path& path) {
    stages_.insert(path.lexically_normal().generic_string());
}

void UsdMeshStore::remember_mesh(std::string mesh_name) {
    meshes_.insert(std::move(mesh_name));
}

bool UsdMeshStore::contains_mesh(std::string_view mesh_name) const {
    return meshes_.contains(std::string{mesh_name});
}

void UsdMeshStore::forget_all() {
#if ORL_USE_USD
    stages().clear();
#endif
    stages_.clear();
    meshes_.clear();
}

#if ORL_USE_USD
void usd_mesh_store_keep_stage(
    const std::filesystem::path& path, PXR_NS::UsdStageRefPtr stage)
{
    stages()[path.lexically_normal().generic_string()] = std::move(stage);
    UsdMeshStore::instance().remember_stage(path);
}

PXR_NS::UsdStageRefPtr usd_mesh_store_stage(
    const std::filesystem::path& path)
{
    const auto found = stages().find(path.lexically_normal().generic_string());
    if (found == stages().end()) {
        return {};
    }
    return found->second;
}
#endif

} // namespace ORL
