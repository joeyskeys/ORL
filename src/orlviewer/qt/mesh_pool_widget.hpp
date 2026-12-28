#pragma once

#if ORL_USE_QT6

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include <QPoint>
#include <QWidget>

#include "../core/mesh_pool.hpp"

class QTreeWidget;

namespace ORL
{

inline constexpr char kMeshPoolMimeType[] =
    "application/x-orl-mesh-pool";

struct MeshPoolSelectionRef {
    std::string source_path;
    std::string prim_path;
    std::string mesh_name;
};

// GUI view of the shared mesh inventory. Ordinary meshes are top-level
// draggable items. USD files appear as a hierarchy tree; only mesh nodes
// can be dragged into the outliner. Right-click exposes hierarchy import.
class MeshPoolWidget final : public QWidget {
public:
    using AddHierarchyHandler = std::function<void()>;

    explicit MeshPoolWidget(
        const viewer_core::MeshPool& mesh_pool, QWidget* parent = nullptr);

    void refresh();
    void set_add_hierarchy_handler(AddHierarchyHandler handler);
    std::vector<MeshPoolSelectionRef> selected_hierarchy_roots() const;

private:
    void show_context_menu(const QPoint& pos);

    const viewer_core::MeshPool& mesh_pool_;
    QTreeWidget* tree_ = nullptr;
    std::uint64_t revision_ = 0;
    AddHierarchyHandler add_hierarchy_handler_;
};

} // namespace ORL

#endif
