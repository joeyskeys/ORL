#pragma once

#if ORL_USE_QT6

#include <cstdint>

#include <QWidget>

#include "../core/mesh_pool.hpp"

class QTreeWidget;

namespace ORL
{

inline constexpr char kMeshPoolMimeType[] =
    "application/x-orl-mesh-pool";

// GUI view of the shared mesh inventory. Ordinary meshes are top-level
// draggable items. USD files appear as a hierarchy tree; only mesh nodes
// can be dragged into the outliner.
class MeshPoolWidget final : public QWidget {
public:
    explicit MeshPoolWidget(
        const viewer_core::MeshPool& mesh_pool, QWidget* parent = nullptr);

    void refresh();

private:
    const viewer_core::MeshPool& mesh_pool_;
    QTreeWidget* tree_ = nullptr;
    std::uint64_t revision_ = 0;
};

} // namespace ORL

#endif
