#include "mesh_pool_widget.hpp"

#if ORL_USE_QT6

#include <unordered_set>

#include <QAbstractItemView>
#include <QLabel>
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

void set_mesh_item(
    QTreeWidgetItem* item,
    const QString& label,
    const QString& mesh_name,
    const QString& tooltip,
    const QIcon& icon)
{
    item->setText(0, label);
    item->setIcon(0, icon);
    item->setData(0, kMeshNameRole, mesh_name);
    item->setData(0, kMeshNodeRole, true);
    item->setFlags(
        Qt::ItemIsEnabled | Qt::ItemIsSelectable | Qt::ItemIsDragEnabled);
    if (!tooltip.isEmpty()) {
        item->setToolTip(0, tooltip);
    }
}

void set_structure_item(
    QTreeWidgetItem* item,
    const QString& label,
    const QString& tooltip,
    const QIcon& icon)
{
    item->setText(0, label);
    item->setIcon(0, icon);
    item->setData(0, kMeshNodeRole, false);
    item->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable);
    if (!tooltip.isEmpty()) {
        item->setToolTip(0, tooltip);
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
            mesh_icon(widget));
    } else {
        set_structure_item(
            item,
            QString::fromStdString(node.name),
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
    layout->addWidget(tree_);

    refresh();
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
            mesh_icon(this));
    }
    revision_ = mesh_pool_.revision();
}

} // namespace ORL

#endif
