#include "mesh_pool_widget.hpp"

#if ORL_USE_QT6

#include <QLabel>
#include <QListWidget>
#include <QListWidgetItem>
#include <QVBoxLayout>

namespace ORL
{

MeshPoolWidget::MeshPoolWidget(
    const viewer_core::MeshPool& mesh_pool, QWidget* parent)
    : QWidget(parent)
    , mesh_pool_(mesh_pool)
{
    setMinimumHeight(100);
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(4, 4, 4, 4);
    layout->setSpacing(2);

    auto* title = new QLabel(QStringLiteral("Mesh Pool"), this);
    title->setObjectName(QStringLiteral("meshPoolTitle"));
    layout->addWidget(title);

    list_ = new QListWidget(this);
    list_->setSelectionMode(QAbstractItemView::SingleSelection);
    list_->setAlternatingRowColors(true);
    list_->setUniformItemSizes(true);
    layout->addWidget(list_);

    refresh();
}

void MeshPoolWidget::refresh() {
    if (list_ == nullptr || revision_ == mesh_pool_.revision()) {
        return;
    }

    list_->clear();
    for (const auto& mesh : mesh_pool_.meshes()) {
        auto* item = new QListWidgetItem(
            QString::fromStdString(mesh.name), list_);
        const auto source = mesh.source_path.generic_string();
        if (!source.empty()) {
            item->setToolTip(QString::fromStdString(source));
        }
    }
    revision_ = mesh_pool_.revision();
}

} // namespace ORL

#endif
