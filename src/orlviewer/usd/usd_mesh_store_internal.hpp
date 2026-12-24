#pragma once

#include <filesystem>

#include <pxr/usd/usd/stage.h>

namespace ORL
{

void usd_mesh_store_keep_stage(
    const std::filesystem::path& path, PXR_NS::UsdStageRefPtr stage);

PXR_NS::UsdStageRefPtr usd_mesh_store_stage(
    const std::filesystem::path& path);

} // namespace ORL
