#pragma once

#if ORL_USE_QT6

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include <QPoint>
#include <QString>
#include <QStringList>
#include <QWidget>

#include "../component_manager.hpp"
#include "../core/scene_model.hpp"
#include "../selection.hpp"

class QSplitter;
class QTreeWidget;
class QTreeWidgetItem;
class QDragEnterEvent;
class QDragLeaveEvent;
class QDragMoveEvent;
class QDropEvent;

namespace ORL
{

class MeshPoolWidget;

// Displays the authored joint hierarchy together with locator transform-parent
// relations.  The tree uses stable component IDs, so rebuilding it does not
// depend on unordered ComponentManager metadata iteration.
class HierarchyOutliner final : public QWidget {
public:
    using MeshObjectCreateHandler = std::function<bool(
        std::string_view object_name,
        std::string_view mesh_name,
        const glm::mat4& model)>;
    using MeshGeometryPrepareHandler = std::function<bool(
        const std::vector<std::string>& mesh_names)>;

    HierarchyOutliner(Selection& selection,
        ComponentManager& components, viewer_core::SceneModel& scene_model,
        QWidget* parent = nullptr);

    void set_mesh_object_create_handler(
        MeshObjectCreateHandler handler)
    {
        mesh_object_create_handler_ = std::move(handler);
    }
    void set_mesh_geometry_prepare_handler(
        MeshGeometryPrepareHandler handler)
    {
        mesh_geometry_prepare_handler_ = std::move(handler);
    }

    void refresh();
    bool mesh_pool_has_focus() const;

private:
    struct Entry {
        ComponentId id;
        ComponentId parent;
        ComponentKind kind = ComponentKind::Joint;
        std::string name;
    };

    struct DropProposal {
        enum class Action {
            None,
            World,
            ParentUnder,
            Reparent,
        };

        Action action = Action::None;
        ComponentId parent;
        viewer_core::SceneObjectId scene_object_parent = 0;
        bool parent_is_scene_object = false;
        QTreeWidgetItem* item = nullptr;
        bool before = false;
    };

    std::vector<Entry> collect_entries() const;
    bool entries_equal(const std::vector<Entry>& entries) const;
    void rebuild(std::vector<Entry> entries);
    void sync_selection();
    void apply_tree_selection();
    void begin_hierarchy_drag();
    void begin_mesh_pool_drag();
    void update_drop_proposal(const QPoint& viewport_pos, bool inside);
    void finish_hierarchy_drag(bool canceled);
    void finish_mesh_pool_drop(
        const QPoint& viewport_pos, const QStringList& mesh_names);
    void add_mesh_pool_hierarchy();
    void apply_hierarchy_drop();
    void clear_drop_visuals();
    DropProposal propose_drop(const QPoint& viewport_pos) const;
    bool add_mesh_object_instance(
        std::string_view mesh_name, const DropProposal& proposal);
    bool authoring_enabled() const;
    std::string unique_hierarchy_name(std::string_view base) const;
    ComponentId parent_of(ComponentId id) const;
    viewer_core::SceneObjectId scene_object_parent_of(
        viewer_core::SceneObjectId id) const;
    std::vector<ComponentId> selection_roots(
        const std::vector<ComponentId>& ids) const;
    static std::optional<viewer_core::SceneObjectId>
    item_scene_object_id(const QTreeWidgetItem* item);
    void report_drop_error(const QString& message);
    static QString kind_label(ComponentKind kind);
    static bool is_supported_kind(ComponentKind kind);

    Selection& selection_;
    ComponentManager& components_;
    viewer_core::SceneModel& scene_model_;
    QSplitter* splitter_ = nullptr;
    QTreeWidget* tree_ = nullptr;
    MeshPoolWidget* mesh_pool_widget_ = nullptr;
    QWidget* drop_line_ = nullptr;
    std::vector<Entry> entries_;
    std::vector<ComponentId> drag_ids_;
    std::vector<viewer_core::SceneObjectId> drag_scene_object_ids_;
    std::unordered_map<std::uint64_t, QTreeWidgetItem*> items_;
    std::unordered_map<std::uint64_t, QTreeWidgetItem*> mesh_items_;
    DropProposal drop_;
    std::uint64_t selection_revision_ = 0;
    std::uint64_t inventory_revision_ = 0;
    std::uint64_t relation_revision_ = 0;
    std::uint64_t scene_revision_ = 0;
    MeshObjectCreateHandler mesh_object_create_handler_;
    MeshGeometryPrepareHandler mesh_geometry_prepare_handler_;
    QStringList drag_mesh_names_;
    bool syncing_ = false;
    bool dragging_ = false;
    bool external_dragging_ = false;
};

} // namespace ORL

#endif
