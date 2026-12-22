#pragma once

#if ORL_USE_QT6

#include <cstdint>

#include <QWidget>

#include "../core/mesh_pool.hpp"

class QListWidget;

namespace ORL
{

inline constexpr char kMeshPoolMimeType[] =
    "application/x-orl-mesh-pool";

// GUI view of the shared mesh inventory.  It deliberately has no hierarchy
// editing behavior: meshes are assets in MeshPool and become hierarchy
// members only through explicit authoring operations added elsewhere.
class MeshPoolWidget final : public QWidget {
public:
    explicit MeshPoolWidget(
        const viewer_core::MeshPool& mesh_pool, QWidget* parent = nullptr);

    void refresh();

private:
    const viewer_core::MeshPool& mesh_pool_;
    QListWidget* list_ = nullptr;
    std::uint64_t revision_ = 0;
};

} // namespace ORL

#endif
