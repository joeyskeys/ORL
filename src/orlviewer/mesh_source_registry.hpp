#pragma once

#include <filesystem>
#include <string>
#include <unordered_map>

namespace ORL
{

// Session-local mapping from a DrawableMgr mesh name to the file that
// produced it. Mesh geometry remains owned by vkkk; this map is only the
// project-persistence source record.
using MeshSourceMap =
    std::unordered_map<std::string, std::filesystem::path>;

} // namespace ORL
