#pragma once

#include <string>
#include <string_view>
#include <unordered_set>

namespace vkkk
{
class Context;
class DrawableMgr;
}

namespace ORL
{

// Builds same-layout scene mesh batches after geometry is uploaded, and
// keeps a caller-controlled exclusion list so rigging can draw a mesh from
// its original buffers.
class SceneMeshBatches {
public:
    explicit SceneMeshBatches(vkkk::Context& context);

    void set_enabled(bool enabled);
    bool enabled() const noexcept { return enabled_; }

    bool rebuild(const vkkk::DrawableMgr& meshes);
    bool break_mesh(std::string_view mesh_name);
    bool allow_mesh(std::string_view mesh_name, const vkkk::DrawableMgr& meshes);
    void clear();
    bool is_excluded(std::string_view mesh_name) const;

private:
    vkkk::Context& context_;
    std::unordered_set<std::string> excluded_;
    bool enabled_ = false;
};

} // namespace ORL
