#include "mesh_pool_widget.hpp"

#if ORL_USE_QT6

#include <unordered_set>

#include <QAbstractItemView>
#include <QLabel>
#include <QMenu>
#include <QMimeData>
#include <QStyle>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QVBoxLayout>

namespace ORL
{
namespace
{

constexpr int kMeshNameRole = Qt::UserRole;
constexpr int kMeshNodeRole = Qt::UserRole + 1;
constexpr int kPrimPathRole = Qt::UserRole + 2;
constexpr int kSourcePathRole = Qt::UserRole + 3;

QIcon mesh_icon(const QWidget* widget) {
    return widget->style()->standardIcon(QStyle::SP_FileIcon);
}

QIcon prim_icon(const QWidget* widget) {
    return widget->style()->standardIcon(QStyle::SP_DirIcon);
}

QIcon asset_icon(const QWidget* widget) {
    return widget->style()->standardIcon(QStyle::SP_DriveHDIcon);
}

class MeshPoolTreeWidget final : public QTreeWidget {
public:
    explicit MeshPoolTreeWidget(QWidget* parent = nullptr)
        : QTreeWidget(parent)
    {
        setDragEnabled(true);
        setDragDropMode(QAbstractItemView::DragOnly);
        setDefaultDropAction(Qt::CopyAction);
        setHeaderHidden(true);
        setRootIsDecorated(true);
        setUniformRowHeights(true);
    }

protected:
    QMimeData* mimeData(
        const QList<QTreeWidgetItem*>& items) const override
    {
        auto* data = new QMimeData;
        QStringList names;
        for (const auto* item : items) {
            if (item == nullptr
                || !item->data(0, kMeshNodeRole).toBool())
            {
                continue;
            }
            const auto name = item->data(0, kMeshNameRole).toString();
            if (!name.isEmpty()) {
                names.push_back(name);
            }
        }
        if (!names.isEmpty()) {
            data->setData(
                QByteArray{kMeshPoolMimeType},
                names.join(QLatin1Char('\n')).toUtf8());
        }
        return data;
    }

    QStringList mimeTypes() const override {
        return {QString::fromLatin1(kMeshPoolMimeType)};
    }
};

void set_item_identity(
    QTreeWidgetItem* item,
    const QString& source_path,
    const QString& prim_path,
    const QString& mesh_name)
{
    item->setData(0, kSourcePathRole, source_path);
    item->setData(0, kPrimPathRole, prim_path);
    item->setData(0, kMeshNameRole, mesh_name);
}

void set_mesh_item(
    QTreeWidgetItem* item,
    const QString& label,
    const QString& mesh_name,
    const QString& source_path,
    const QString& prim_path,
    const QIcon& icon)
{
    item->setText(0, label);
    item->setIcon(0, icon);
    item->setData(0, kMeshNodeRole, true);
    set_item_identity(item, source_path, prim_path, mesh_name);
    item->setFlags(
        Qt::ItemIsEnabled | Qt::ItemIsSelectable | Qt::ItemIsDragEnabled);
    if (!source_path.isEmpty()) {
        item->setToolTip(0, source_path);
    }
}

void set_structure_item(
    QTreeWidgetItem* item,
    const QString& label,
    const QString& source_path,
    const QString& prim_path,
    const QIcon& icon)
{
    item->setText(0, label);
    item->setIcon(0, icon);
    item->setData(0, kMeshNodeRole, false);
    set_item_identity(item, source_path, prim_path, {});
    item->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable);
    if (!prim_path.isEmpty()) {
        item->setToolTip(0, prim_path);
    } else if (!source_path.isEmpty()) {
        item->setToolTip(0, source_path);
    }
}

void add_tree_node(
    QTreeWidgetItem* parent,
    QTreeWidget* tree,
    const viewer_core::MeshPoolNode& node,
    const QString& source,
    const QWidget* widget)
{
    auto* item = parent == nullptr
        ? new QTreeWidgetItem(tree)
        : new QTreeWidgetItem(parent);
    if (node.kind == viewer_core::MeshPoolNodeKind::Mesh) {
        set_mesh_item(
            item,
            QString::fromStdString(node.name),
            QString::fromStdString(node.mesh_name),
            source,
            QString::fromStdString(node.prim_path),
            mesh_icon(widget));
    } else {
        set_structure_item(
            item,
            QString::fromStdString(node.name),
            source,
            QString::fromStdString(node.prim_path),
            node.kind == viewer_core::MeshPoolNodeKind::Asset
                ? asset_icon(widget) : prim_icon(widget));
    }
    for (const auto& child : node.children) {
        add_tree_node(item, tree, child, source, widget);
    }
    item->setExpanded(true);
}

} // namespace

MeshPoolWidget::MeshPoolWidget(
    const viewer_core::MeshPool& mesh_pool, QWidget* parent)
    : QWidget(parent)
    , mesh_pool_(mesh_pool)
{
    setMinimumHeight(100);
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(4, 4, 4, 4);
    layout->setSpacing(2);

    auto* title = new QLabel(
        QStringLiteral("Mesh Pool (drag into Hierarchy)"), this);
    title->setObjectName(QStringLiteral("meshPoolTitle"));
    layout->addWidget(title);

    tree_ = new MeshPoolTreeWidget(this);
    tree_->setSelectionMode(QAbstractItemView::ExtendedSelection);
    tree_->setAlternatingRowColors(true);
    tree_->setContextMenuPolicy(Qt::CustomContextMenu);
    QObject::connect(
        tree_, &QTreeWidget::customContextMenuRequested,
        this, [this](const QPoint& pos) { show_context_menu(pos); });
    layout->addWidget(tree_);

    refresh();
}

void MeshPoolWidget::set_add_hierarchy_handler(AddHierarchyHandler handler)
{
    add_hierarchy_handler_ = std::move(handler);
}

std::vector<MeshPoolSelectionRef>
MeshPoolWidget::selected_hierarchy_roots() const
{
    std::vector<MeshPoolSelectionRef> roots;
    if (tree_ == nullptr) {
        return roots;
    }
    const auto selected = tree_->selectedItems();
    for (auto* item : selected) {
        if (item == nullptr) {
            continue;
        }
        bool ancestor_selected = false;
        for (auto* parent = item->parent(); parent != nullptr;
             parent = parent->parent())
        {
            if (parent->isSelected()) {
                ancestor_selected = true;
                break;
            }
        }
        if (ancestor_selected) {
            continue;
        }
        roots.push_back({
            item->data(0, kSourcePathRole).toString().toStdString(),
            item->data(0, kPrimPathRole).toString().toStdString(),
            item->data(0, kMeshNameRole).toString().toStdString(),
        });
    }
    return roots;
}

void MeshPoolWidget::show_context_menu(const QPoint& pos)
{
    if (tree_ == nullptr) {
        return;
    }
    if (auto* item = tree_->itemAt(pos);
        item != nullptr && !item->isSelected())
    {
        tree_->clearSelection();
        item->setSelected(true);
        tree_->setCurrentItem(item);
    }
    if (tree_->selectedItems().isEmpty()) {
        return;
    }

    QMenu menu(this);
    auto* add_hierarchy = menu.addAction(QStringLiteral("add hierarchy"));
    add_hierarchy->setEnabled(static_cast<bool>(add_hierarchy_handler_));
    if (menu.exec(tree_->viewport()->mapToGlobal(pos)) == add_hierarchy
        && add_hierarchy_handler_)
    {
        add_hierarchy_handler_();
    }
}

void MeshPoolWidget::refresh() {
    if (tree_ == nullptr || revision_ == mesh_pool_.revision()) {
        return;
    }

    tree_->clear();
    std::unordered_set<std::string> grouped;
    for (const auto& asset : mesh_pool_.asset_trees()) {
        add_tree_node(
            nullptr, tree_, asset.root,
            QString::fromStdString(asset.source_path.generic_string()),
            this);
        const auto collect = [&](auto&& self,
            const viewer_core::MeshPoolNode& node) -> void {
            if (node.kind == viewer_core::MeshPoolNodeKind::Mesh
                && !node.mesh_name.empty())
            {
                grouped.insert(node.mesh_name);
            }
            for (const auto& child : node.children) {
                self(self, child);
            }
        };
        collect(collect, asset.root);
    }

    for (const auto& mesh : mesh_pool_.meshes()) {
        if (grouped.contains(mesh.name)) {
            continue;
        }
        auto* item = new QTreeWidgetItem(tree_);
        const auto source = mesh.source_path.generic_string();
        set_mesh_item(
            item,
            QString::fromStdString(mesh.name),
            QString::fromStdString(mesh.name),
            QString::fromStdString(source),
            QString::fromStdString(mesh.source_prim),
            mesh_icon(this));
    }
    revision_ = mesh_pool_.revision();
}

} // namespace ORL

#endif
