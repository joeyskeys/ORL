#include "hierarchy_outliner.hpp"

#if ORL_USE_QT6

#include "mesh_pool_widget.hpp"
#include "../comps/joint.hpp"
#include "../runtime_config.hpp"

#include <algorithm>
#include <functional>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <QAbstractItemView>
#include <QApplication>
#include <QBrush>
#include <QColor>
#include <QCursor>
#include <QDragEnterEvent>
#include <QDragLeaveEvent>
#include <QDragMoveEvent>
#include <QEvent>
#include <QHeaderView>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QMimeData>
#include <QSignalBlocker>
#include <QString>
#include <QStringList>
#include <QSplitter>
#include <QToolTip>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QVariant>
#include <QVBoxLayout>
#include <QDropEvent>

namespace ORL
{

namespace
{

constexpr int kKindRole = Qt::UserRole;
constexpr int kIdRole = Qt::UserRole + 1;
constexpr int kSceneObjectNameRole = Qt::UserRole + 2;

class HierarchyTreeWidget final : public QTreeWidget {
public:
    using DragBeginHandler = std::function<void()>;
    using TargetHandler = std::function<void(const QPoint&, bool)>;
    using DropHandler = std::function<void(bool)>;
    using ExternalTargetHandler = std::function<void(const QPoint&, bool)>;
    using ExternalDropHandler =
        std::function<void(const QPoint&, const QStringList&)>;

    explicit HierarchyTreeWidget(QWidget* parent = nullptr)
        : QTreeWidget(parent)
    {
    }

    ~HierarchyTreeWidget() override {
        end_middle_drag(true);
    }

    void set_drag_begin_handler(DragBeginHandler handler) {
        drag_begin_handler_ = std::move(handler);
    }

    void set_target_handler(TargetHandler handler) {
        target_handler_ = std::move(handler);
    }

    void set_drop_handler(DropHandler handler) {
        drop_handler_ = std::move(handler);
    }

    void set_external_target_handler(ExternalTargetHandler handler) {
        external_target_handler_ = std::move(handler);
    }

    void set_external_drop_handler(ExternalDropHandler handler) {
        external_drop_handler_ = std::move(handler);
    }

protected:
    void mousePressEvent(QMouseEvent* event) override {
        if (event->button() == Qt::MiddleButton) {
            const auto viewport_pos = viewport_point(event);
            auto* item = itemAt(viewport_pos);
            if (item != nullptr) {
                if (!item->isSelected()) {
                    clearSelection();
                    item->setSelected(true);
                    setCurrentItem(item);
                }
                begin_middle_drag(viewport_pos);
                event->accept();
                return;
            }
        }
        QTreeWidget::mousePressEvent(event);
    }

    void mouseMoveEvent(QMouseEvent* event) override {
        if (update_middle_drag(event)) {
            event->accept();
            return;
        }
        QTreeWidget::mouseMoveEvent(event);
    }

    void mouseReleaseEvent(QMouseEvent* event) override {
        if (event->button() == Qt::MiddleButton
            && finish_middle_drag(event, false))
        {
            event->accept();
            return;
        }
        QTreeWidget::mouseReleaseEvent(event);
    }

    void keyPressEvent(QKeyEvent* event) override {
        if (event->key() == Qt::Key_Escape && end_middle_drag(true)) {
            event->accept();
            return;
        }
        QTreeWidget::keyPressEvent(event);
    }

    void dragEnterEvent(QDragEnterEvent* event) override {
        if (is_mesh_pool_drag(event)) {
            if (external_target_handler_) {
                external_target_handler_(
                    event->position().toPoint(), true);
            }
            event->acceptProposedAction();
            return;
        }
        QTreeWidget::dragEnterEvent(event);
    }

    void dragMoveEvent(QDragMoveEvent* event) override {
        if (is_mesh_pool_drag(event)) {
            if (external_target_handler_) {
                external_target_handler_(
                    event->position().toPoint(), true);
            }
            event->acceptProposedAction();
            return;
        }
        QTreeWidget::dragMoveEvent(event);
    }

    void dragLeaveEvent(QDragLeaveEvent* event) override {
        if (external_target_handler_) {
            external_target_handler_({}, false);
        }
        QTreeWidget::dragLeaveEvent(event);
    }

    void dropEvent(QDropEvent* event) override {
        if (is_mesh_pool_drag(event)) {
            if (external_drop_handler_) {
                external_drop_handler_(
                    event->position().toPoint(),
                    mesh_pool_names(event->mimeData()));
            }
            event->setDropAction(Qt::CopyAction);
            event->accept();
            return;
        }
        QTreeWidget::dropEvent(event);
    }

    bool eventFilter(QObject* watched, QEvent* event) override {
        if (middle_drag_ && event != nullptr) {
            switch (event->type()) {
            case QEvent::MouseMove:
                update_middle_drag(static_cast<QMouseEvent*>(event));
                return false;
            case QEvent::MouseButtonRelease:
                if (static_cast<QMouseEvent*>(event)->button()
                    == Qt::MiddleButton)
                {
                    finish_middle_drag(
                        static_cast<QMouseEvent*>(event), false);
                    return true;
                }
                break;
            case QEvent::KeyPress:
                if (static_cast<QKeyEvent*>(event)->key() == Qt::Key_Escape) {
                    end_middle_drag(true);
                    return true;
                }
                break;
            case QEvent::ApplicationDeactivate:
                end_middle_drag(true);
                break;
            default:
                break;
            }
        }
        return QTreeWidget::eventFilter(watched, event);
    }

private:
    static bool is_mesh_pool_drag(const QDropEvent* event) {
        return event != nullptr
            && event->mimeData() != nullptr
            && event->mimeData()->hasFormat(kMeshPoolMimeType);
    }

    static bool is_mesh_pool_drag(const QDragMoveEvent* event) {
        return event != nullptr
            && event->mimeData() != nullptr
            && event->mimeData()->hasFormat(kMeshPoolMimeType);
    }

    static QStringList mesh_pool_names(const QMimeData* data) {
        if (data == nullptr || !data->hasFormat(kMeshPoolMimeType)) {
            return {};
        }
        return QString::fromUtf8(
            data->data(kMeshPoolMimeType)).split(
                QLatin1Char('\n'), Qt::SkipEmptyParts);
    }

    QPoint viewport_point(const QMouseEvent* event) const {
        return viewport()->mapFromGlobal(event->globalPosition().toPoint());
    }

    void set_drag_cursor(bool dragging) {
        auto* view = viewport() != nullptr ? viewport() : static_cast<QWidget*>(this);
        if (dragging) {
            view->setCursor(Qt::ClosedHandCursor);
            setCursor(Qt::ClosedHandCursor);
        } else {
            view->unsetCursor();
            unsetCursor();
        }
    }

    void begin_middle_drag(const QPoint& viewport_pos) {
        middle_drag_ = true;
        setFocus(Qt::MouseFocusReason);
        if (auto* app = QApplication::instance();
            app != nullptr && !filter_installed_)
        {
            app->installEventFilter(this);
            filter_installed_ = true;
        }
        set_drag_cursor(true);
        if (drag_begin_handler_) {
            drag_begin_handler_();
        }
        if (target_handler_) {
            target_handler_(viewport_pos, true);
        }
    }

    bool update_middle_drag(const QMouseEvent* event) {
        if (!middle_drag_ || event == nullptr) {
            return false;
        }
        const auto viewport_pos = viewport_point(event);
        if (target_handler_) {
            target_handler_(
                viewport_pos, viewport()->rect().contains(viewport_pos));
        }
        return true;
    }

    bool finish_middle_drag(const QMouseEvent* event, bool canceled) {
        if (!middle_drag_) {
            return false;
        }
        bool inside = false;
        QPoint viewport_pos;
        if (event != nullptr) {
            viewport_pos = viewport_point(event);
            inside = viewport()->rect().contains(viewport_pos);
        }
        if (!canceled && target_handler_) {
            target_handler_(viewport_pos, inside);
        }
        return end_middle_drag(canceled || !inside);
    }

    bool end_middle_drag(bool canceled) {
        if (!middle_drag_) {
            return false;
        }
        middle_drag_ = false;
        if (filter_installed_) {
            if (auto* app = QApplication::instance()) {
                app->removeEventFilter(this);
            }
            filter_installed_ = false;
        }
        set_drag_cursor(false);
        if (drop_handler_) {
            drop_handler_(canceled);
        }
        return true;
    }

    DragBeginHandler drag_begin_handler_;
    TargetHandler target_handler_;
    DropHandler drop_handler_;
    ExternalTargetHandler external_target_handler_;
    ExternalDropHandler external_drop_handler_;
    bool middle_drag_ = false;
    bool filter_installed_ = false;
};

int item_depth(const QTreeWidgetItem* item)
{
    int depth = 0;
    for (auto* parent = item != nullptr ? item->parent() : nullptr;
         parent != nullptr; parent = parent->parent())
    {
        ++depth;
    }
    return depth;
}

QTreeWidgetItem* ancestor_at_depth(QTreeWidgetItem* item, int depth)
{
    auto current_depth = item_depth(item);
    while (item != nullptr && current_depth > depth) {
        item = item->parent();
        --current_depth;
    }
    return item;
}

std::optional<ComponentId> item_id(const QTreeWidgetItem* item)
{
    if (item == nullptr) {
        return std::nullopt;
    }
    const ComponentId id{item->data(0, kIdRole).toULongLong()};
    return id ? std::optional<ComponentId>{id} : std::nullopt;
}

std::optional<viewer_core::SceneObjectId>
scene_object_id(const QTreeWidgetItem* item)
{
    if (item == nullptr) {
        return std::nullopt;
    }
    const auto value = item->data(0, kSceneObjectNameRole);
    if (value.isValid() && !value.toString().isEmpty()) {
        return item->data(0, kIdRole).toULongLong();
    }
    return std::nullopt;
}

ComponentKind item_kind(const QTreeWidgetItem* item)
{
    return item == nullptr
        ? ComponentKind::Joint
        : static_cast<ComponentKind>(item->data(0, kKindRole).toInt());
}

bool joint_target_is_descendant(
    const ComponentManager& components,
    ComponentId child, ComponentId target)
{
    const auto ids = components.packed_joint_ids();
    const auto joints = components.packed_joints();
    auto index = components.joint_index(target);
    std::size_t steps = 0;
    while (index >= 0 && static_cast<std::size_t>(index) < joints.size()
        && steps++ <= joints.size())
    {
        if (static_cast<std::size_t>(index) >= ids.size()) {
            return false;
        }
        if (ids[static_cast<std::size_t>(index)] == child) {
            return true;
        }
        index = joints[static_cast<std::size_t>(index)].parent;
    }
    return false;
}

bool locator_target_is_descendant(
    const ComponentManager& components,
    ComponentId child, ComponentId target)
{
    ComponentId current = target;
    const std::size_t limit = components.packed_locator_ids().size() + 1;
    for (std::size_t step = 0; step < limit && current; ++step) {
        if (current == child) {
            return true;
        }
        const auto* relation = components.transform_parent(current);
        if (relation == nullptr || !relation->enabled
            || relation->parent_kind == orlrig::TransformParentKind::World)
        {
            return false;
        }
        current = relation->parent;
    }
    return false;
}

} // namespace

HierarchyOutliner::HierarchyOutliner(
    Selection& selection, ComponentManager& components,
    viewer_core::SceneModel& scene_model, QWidget* parent)
    : QWidget(parent)
    , selection_(selection)
    , components_(components)
    , scene_model_(scene_model)
{
    setMinimumSize(220, 240);
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);

    splitter_ = new QSplitter(Qt::Vertical, this);
    tree_ = new HierarchyTreeWidget(this);
    tree_->setColumnCount(2);
    tree_->setHeaderLabels({
        QStringLiteral("Hierarchy"),
        QStringLiteral("Type"),
    });
    tree_->setSelectionMode(QAbstractItemView::ExtendedSelection);
    tree_->setSelectionBehavior(QAbstractItemView::SelectRows);
    tree_->setUniformRowHeights(true);
    tree_->setRootIsDecorated(true);
    tree_->setDragEnabled(false);
    tree_->setAcceptDrops(true);
    tree_->setDragDropMode(QAbstractItemView::DropOnly);
    tree_->header()->setStretchLastSection(false);
    tree_->header()->setSectionResizeMode(
        0, QHeaderView::Stretch);
    tree_->header()->setSectionResizeMode(
        1, QHeaderView::ResizeToContents);
    splitter_->addWidget(tree_);
    mesh_pool_widget_ = new MeshPoolWidget(
        scene_model_.mesh_pool(), splitter_);
    mesh_pool_widget_->set_add_hierarchy_handler(
        [this] { add_mesh_pool_hierarchy(); });
    splitter_->addWidget(mesh_pool_widget_);
    splitter_->setStretchFactor(0, 3);
    splitter_->setStretchFactor(1, 1);
    splitter_->setSizes({360, 180});
    layout->addWidget(splitter_);

    drop_line_ = new QWidget(tree_->viewport());
    drop_line_->setAttribute(Qt::WA_TransparentForMouseEvents);
    drop_line_->setStyleSheet(
        QStringLiteral("background-color: rgb(120, 180, 255);"));
    drop_line_->hide();

    auto* hierarchy_tree = static_cast<HierarchyTreeWidget*>(tree_);
    hierarchy_tree->set_drag_begin_handler(
        [this] { begin_hierarchy_drag(); });
    hierarchy_tree->set_target_handler(
        [this](const QPoint& pos, bool inside) {
            update_drop_proposal(pos, inside);
        });
    hierarchy_tree->set_drop_handler(
        [this](bool canceled) { finish_hierarchy_drag(canceled); });
    hierarchy_tree->set_external_target_handler(
        [this](const QPoint& pos, bool inside) {
            if (inside) {
                begin_mesh_pool_drag();
                update_drop_proposal(pos, true);
            } else if (external_dragging_) {
                external_dragging_ = false;
                dragging_ = false;
                drag_mesh_names_.clear();
                clear_drop_visuals();
            }
        });
    hierarchy_tree->set_external_drop_handler(
        [this](const QPoint& pos, const QStringList& mesh_names) {
            finish_mesh_pool_drop(pos, mesh_names);
        });
    QObject::connect(tree_, &QTreeWidget::itemSelectionChanged,
        this, [this] { apply_tree_selection(); });
    refresh();
}

std::vector<HierarchyOutliner::Entry>
HierarchyOutliner::collect_entries() const
{
    std::vector<Entry> result;
    const auto joint_ids = components_.packed_joint_ids();
    const auto joints = components_.packed_joints();
    result.reserve(
        joint_ids.size() + components_.packed_locator_ids().size());

    for (std::size_t index = 0;
         index < joint_ids.size() && index < joints.size(); ++index)
    {
        ComponentId parent;
        const auto parent_index = joints[index].parent;
        if (parent_index >= 0
            && static_cast<std::size_t>(parent_index) < joint_ids.size())
        {
            parent = joint_ids[static_cast<std::size_t>(parent_index)];
        }
        const auto* component = components_.find(joint_ids[index]);
        if (component == nullptr) {
            continue;
        }
        result.push_back({
            joint_ids[index], parent, ComponentKind::Joint, component->name});
    }

    for (const ComponentId id : components_.packed_locator_ids()) {
        const auto* component = components_.find(id);
        if (component == nullptr) {
            continue;
        }
        ComponentId parent;
        if (const auto* relation = components_.transform_parent(id);
            relation != nullptr && relation->enabled
                && relation->parent_kind
                    != orlrig::TransformParentKind::World)
        {
            const auto* parent_component =
                components_.find(relation->parent);
            if (parent_component != nullptr
                && is_supported_kind(parent_component->kind))
            {
                parent = relation->parent;
            }
        }
        result.push_back({
            id, parent, ComponentKind::Locator, component->name});
    }
    return result;
}

bool HierarchyOutliner::entries_equal(
    const std::vector<Entry>& entries) const
{
    if (entries.size() != entries_.size()) {
        return false;
    }
    for (std::size_t index = 0; index < entries.size(); ++index) {
        const auto& first = entries[index];
        const auto& second = entries_[index];
        if (first.id != second.id
            || first.parent != second.parent
            || first.kind != second.kind
            || first.name != second.name)
        {
            return false;
        }
    }
    return true;
}

std::optional<viewer_core::SceneObjectId>
HierarchyOutliner::item_scene_object_id(const QTreeWidgetItem* item)
{
    return scene_object_id(item);
}

void HierarchyOutliner::rebuild(std::vector<Entry> entries)
{
    clear_drop_visuals();
    syncing_ = true;
    QSignalBlocker tree_blocker(tree_);
    if (tree_->selectionModel() != nullptr) {
        QSignalBlocker selection_blocker(tree_->selectionModel());
        tree_->clear();
    } else {
        tree_->clear();
    }
    syncing_ = false;

    entries_ = std::move(entries);
    items_.clear();
    mesh_items_.clear();

    std::unordered_map<std::uint64_t, std::size_t> indices;
    indices.reserve(entries_.size());
    for (std::size_t index = 0; index < entries_.size(); ++index) {
        indices.emplace(entries_[index].id.value, index);
    }

    std::vector<std::vector<std::size_t>> children(entries_.size());
    std::vector<std::size_t> roots;
    roots.reserve(entries_.size());
    for (std::size_t index = 0; index < entries_.size(); ++index) {
        const auto parent = entries_[index].parent;
        const auto found = indices.find(parent.value);
        if (!parent || found == indices.end() || found->second == index) {
            roots.push_back(index);
        } else {
            children[found->second].push_back(index);
        }
    }

    std::vector<bool> visited(entries_.size(), false);
    const std::function<void(std::size_t, QTreeWidgetItem*)> add =
        [&](std::size_t index, QTreeWidgetItem* parent) {
            if (index >= entries_.size() || visited[index]) {
                return;
            }
            visited[index] = true;
            const auto& entry = entries_[index];
            auto* item = parent == nullptr
                ? new QTreeWidgetItem(tree_)
                : new QTreeWidgetItem(parent);
            item->setText(0, QString::fromStdString(entry.name));
            item->setText(1, kind_label(entry.kind));
            item->setData(
                0, kKindRole, static_cast<int>(entry.kind));
            item->setData(
                0, kIdRole,
                QVariant::fromValue<qulonglong>(entry.id.value));
            items_[entry.id.value] = item;
            for (const auto child : children[index]) {
                add(child, item);
            }
        };

    for (const auto root : roots) {
        add(root, nullptr);
    }
    for (std::size_t index = 0; index < entries_.size(); ++index) {
        add(index, nullptr);
    }
    std::unordered_map<std::uint64_t,
        const viewer_core::SceneObject*> objects;
    objects.reserve(scene_model_.objects().size());
    for (const auto& object : scene_model_.objects()) {
        objects.emplace(object.id, &object);
    }
    const std::function<QTreeWidgetItem*(viewer_core::SceneObjectId)>
        add_object = [&](viewer_core::SceneObjectId id) -> QTreeWidgetItem* {
            const auto found = objects.find(id);
            if (found == objects.end()) {
                return nullptr;
            }
            const auto existing = mesh_items_.find(id);
            if (existing != mesh_items_.end()) {
                return existing->second;
            }
            const auto* object = found->second;
            QTreeWidgetItem* parent_item = nullptr;
            if (const auto* relation = scene_model_.object_parent(id);
                relation != nullptr && relation->enabled)
            {
                if (relation->parent_kind
                    == viewer_core::SceneObjectParentKind::SceneObject)
                {
                    if (relation->parent_id == id)
                    {
                        parent_item = nullptr;
                    } else {
                        parent_item = add_object(relation->parent_id);
                    }
                } else if (relation->parent_kind
                    == viewer_core::SceneObjectParentKind::Joint
                    || relation->parent_kind
                        == viewer_core::SceneObjectParentKind::Locator)
                {
                    const auto component = items_.find(relation->parent_id);
                    if (component != items_.end()) {
                        parent_item = component->second;
                    }
                }
            }
            auto* item = parent_item == nullptr
                ? new QTreeWidgetItem(tree_)
                : new QTreeWidgetItem(parent_item);
            item->setText(0, QString::fromStdString(object->name));
            item->setText(1, QStringLiteral("Mesh Object"));
            item->setData(
                0, kKindRole, static_cast<int>(ComponentKind::Weight));
            item->setData(
                0, kIdRole,
                QVariant::fromValue<qulonglong>(object->id));
            item->setData(
                0, kSceneObjectNameRole,
                QString::fromStdString(object->name));
            mesh_items_[object->id] = item;
            return item;
        };
    for (const auto& object : scene_model_.objects()) {
        add_object(object.id);
    }
    tree_->expandAll();
}

bool HierarchyOutliner::mesh_pool_has_focus() const
{
    if (mesh_pool_widget_ == nullptr) {
        return false;
    }
    auto* focused = QApplication::focusWidget();
    return focused != nullptr
        && (focused == mesh_pool_widget_
            || mesh_pool_widget_->isAncestorOf(focused));
}

void HierarchyOutliner::refresh()
{
    if (mesh_pool_widget_ != nullptr) {
        mesh_pool_widget_->refresh();
    }
    if (dragging_) {
        return;
    }
    const auto& document = components_.document();
    const bool scene_structure_changed =
        scene_revision_ != scene_model_.revision();
    const bool structure_changed =
        inventory_revision_ != document.inventory_revision()
        || relation_revision_ != document.relation_revision()
        || scene_structure_changed;
    bool rebuilt = false;
    if (structure_changed) {
        const auto current = collect_entries();
        rebuilt = scene_structure_changed || !entries_equal(current);
        if (rebuilt) {
            rebuild(current);
        }
        inventory_revision_ = document.inventory_revision();
        relation_revision_ = document.relation_revision();
        scene_revision_ = scene_model_.revision();
    }
    if (rebuilt || selection_revision_ != selection_.revision()) {
        sync_selection();
        selection_revision_ = selection_.revision();
    }
}

void HierarchyOutliner::sync_selection()
{
    if (tree_ == nullptr) {
        return;
    }
    syncing_ = true;
    QSignalBlocker tree_blocker(tree_);
    std::optional<QSignalBlocker> selection_blocker;
    if (tree_->selectionModel() != nullptr) {
        selection_blocker.emplace(tree_->selectionModel());
    }
    tree_->clearSelection();
    QTreeWidgetItem* current = nullptr;
    for (const auto& ref : selection_.refs()) {
        if (ref.kind != SelectionRef::Kind::Joint
            && ref.kind != SelectionRef::Kind::Locator
            && ref.kind != SelectionRef::Kind::SceneObject)
        {
            continue;
        }
        if (ref.kind == SelectionRef::Kind::SceneObject) {
            const auto* object = scene_model_.find_object(ref.object_name);
            if (object == nullptr) {
                continue;
            }
            const auto found = mesh_items_.find(object->id);
            if (found == mesh_items_.end()) {
                continue;
            }
            found->second->setSelected(true);
            current = found->second;
            continue;
        }
        const auto found = items_.find(ref.component.value);
        if (found == items_.end()) {
            continue;
        }
        found->second->setSelected(true);
        current = found->second;
    }
    if (current != nullptr) {
        tree_->setCurrentItem(current);
    }
    syncing_ = false;
}

void HierarchyOutliner::apply_tree_selection()
{
    if (syncing_ || tree_ == nullptr) {
        return;
    }
    const auto selected = tree_->selectedItems();
    if (selected.isEmpty()) {
        selection_.clear(SelectionChangeReason::Pick);
        selection_revision_ = selection_.revision();
        return;
    }

    std::vector<SelectionRef> refs;
    refs.reserve(static_cast<std::size_t>(selected.size()));
    for (auto* item : selected) {
        if (item == nullptr) {
            continue;
        }
        const auto kind = item_kind(item);
        const auto scene_name =
            item->data(0, kSceneObjectNameRole).toString();
        if (!scene_name.isEmpty()) {
            refs.push_back(
                SelectionRef::scene_object(scene_name.toStdString()));
            continue;
        }
        const auto id = item_id(item);
        if (!id.has_value()) {
            continue;
        }
        if (kind == ComponentKind::Joint) {
            refs.push_back(SelectionRef::joint(*id));
        } else if (kind == ComponentKind::Locator) {
            refs.push_back(SelectionRef::locator(*id));
        }
    }
    if (refs.empty()) {
        return;
    }

    selection_.replace(
        refs.front(), SelectionChangeReason::Pick);
    for (std::size_t index = 1; index < refs.size(); ++index) {
        selection_.apply(
            SelectionAction::Add, refs[index],
            SelectionChangeReason::Pick);
    }
    selection_revision_ = selection_.revision();
}

void HierarchyOutliner::begin_hierarchy_drag()
{
    dragging_ = true;
    external_dragging_ = false;
    drag_mesh_names_.clear();
    drag_ids_.clear();
    drag_scene_object_ids_.clear();
    drop_ = {};
    if (tree_ == nullptr) {
        return;
    }
    std::vector<ComponentId> selected;
    for (auto* item : tree_->selectedItems()) {
        if (const auto object_id = item_scene_object_id(item);
            object_id.has_value())
        {
            drag_scene_object_ids_.push_back(*object_id);
            continue;
        }
        const auto id = item_id(item);
        const auto* component = id.has_value()
            ? components_.find(*id) : nullptr;
        if (component == nullptr || !is_supported_kind(component->kind)) {
            continue;
        }
        if (std::find(selected.begin(), selected.end(), *id)
            == selected.end())
        {
            selected.push_back(*id);
        }
    }
    drag_ids_ = selection_roots(selected);
}

void HierarchyOutliner::begin_mesh_pool_drag()
{
    if (external_dragging_) {
        return;
    }
    external_dragging_ = true;
    dragging_ = true;
    drag_mesh_names_.clear();
    drag_ids_.clear();
    drag_scene_object_ids_.clear();
    drop_ = {};
}

ComponentId HierarchyOutliner::parent_of(ComponentId id) const
{
    const auto* component = components_.find(id);
    if (component == nullptr) {
        return {};
    }
    if (component->kind == ComponentKind::Joint) {
        const auto ids = components_.packed_joint_ids();
        const auto joints = components_.packed_joints();
        const auto index = components_.joint_index(id);
        if (index < 0 || static_cast<std::size_t>(index) >= joints.size()) {
            return {};
        }
        const auto parent_index = joints[static_cast<std::size_t>(index)].parent;
        if (parent_index >= 0
            && static_cast<std::size_t>(parent_index) < ids.size())
        {
            return ids[static_cast<std::size_t>(parent_index)];
        }
        return {};
    }
    if (const auto* relation = components_.transform_parent(id);
        relation != nullptr && relation->enabled
            && relation->parent_kind != orlrig::TransformParentKind::World)
    {
        return relation->parent;
    }
    return {};
}

viewer_core::SceneObjectId HierarchyOutliner::scene_object_parent_of(
    viewer_core::SceneObjectId id) const
{
    const auto* relation = scene_model_.object_parent(id);
    if (relation == nullptr || !relation->enabled) {
        return 0;
    }
    return relation->parent_kind
        == viewer_core::SceneObjectParentKind::SceneObject
        ? relation->parent_id : 0;
}

std::vector<ComponentId> HierarchyOutliner::selection_roots(
    const std::vector<ComponentId>& ids) const
{
    std::unordered_set<std::uint64_t> selected;
    selected.reserve(ids.size());
    for (const ComponentId id : ids) {
        selected.insert(id.value);
    }

    std::vector<ComponentId> roots;
    roots.reserve(ids.size());
    for (const ComponentId id : ids) {
        ComponentId current = parent_of(id);
        bool ancestor_selected = false;
        const std::size_t limit = entries_.size() + 1;
        for (std::size_t step = 0; step < limit && current; ++step) {
            if (selected.contains(current.value)) {
                ancestor_selected = true;
                break;
            }
            current = parent_of(current);
        }
        if (!ancestor_selected) {
            roots.push_back(id);
        }
    }
    return roots;
}

HierarchyOutliner::DropProposal HierarchyOutliner::propose_drop(
    const QPoint& viewport_pos) const
{
    DropProposal proposal;
    if (tree_ == nullptr) {
        return proposal;
    }

    auto* item = tree_->itemAt(viewport_pos);
    if (item == nullptr) {
        proposal.action = DropProposal::Action::World;
        return proposal;
    }

    const auto index = tree_->indexFromItem(item);
    const QRect row = tree_->visualRect(index);
    if (!row.isValid()) {
        proposal.action = DropProposal::Action::World;
        return proposal;
    }

    const int depth = item_depth(item);
    const int indent = std::max(1, tree_->indentation());
    const int levels_left = std::max(0, (row.left() - viewport_pos.x()) / indent);
    const int target_depth = std::max(0, depth - levels_left);
    const int y_inset = std::max(2, row.height() / 4);
    const bool onto_band = viewport_pos.y() > row.top() + y_inset
        && viewport_pos.y() < row.bottom() - y_inset
        && levels_left == 0;

    if (onto_band) {
        proposal.action = DropProposal::Action::ParentUnder;
        if (const auto id = item_scene_object_id(item);
            id.has_value())
        {
            proposal.parent_is_scene_object = true;
            proposal.scene_object_parent = *id;
        } else if (const auto id = item_id(item); id.has_value()) {
            proposal.parent = *id;
        }
        proposal.item = item;
        return proposal;
    }

    auto* sibling = ancestor_at_depth(item, target_depth);
    if (sibling == nullptr) {
        proposal.action = DropProposal::Action::World;
        proposal.item = item;
        proposal.before = viewport_pos.y() < row.center().y();
        return proposal;
    }

    proposal.action = DropProposal::Action::Reparent;
    if (sibling->parent() != nullptr) {
        if (const auto id = item_scene_object_id(sibling->parent());
            id.has_value())
        {
            proposal.parent_is_scene_object = true;
            proposal.scene_object_parent = *id;
        } else if (const auto id = item_id(sibling->parent());
            id.has_value())
        {
            proposal.parent = *id;
        } else {
            proposal.action = DropProposal::Action::World;
        }
    } else {
        proposal.action = DropProposal::Action::World;
    }
    proposal.item = sibling;
    proposal.before = viewport_pos.y() < tree_->visualRect(
        tree_->indexFromItem(sibling)).center().y();
    return proposal;
}

void HierarchyOutliner::clear_drop_visuals()
{
    if (drop_.item != nullptr) {
        drop_.item->setBackground(0, QBrush{});
        drop_.item->setBackground(1, QBrush{});
    }
    if (drop_line_ != nullptr) {
        drop_line_->hide();
    }
    drop_ = {};
}

void HierarchyOutliner::update_drop_proposal(
    const QPoint& viewport_pos, bool inside)
{
    if (!dragging_) {
        return;
    }
    if (drop_.item != nullptr) {
        drop_.item->setBackground(0, QBrush{});
        drop_.item->setBackground(1, QBrush{});
    }

    if (!inside) {
        if (drop_line_ != nullptr) {
            drop_line_->hide();
        }
        drop_ = {};
        return;
    }

    drop_ = propose_drop(viewport_pos);
    if (drop_.action == DropProposal::Action::ParentUnder
        && drop_.item != nullptr)
    {
        const QColor highlight(70, 105, 155, 180);
        drop_.item->setBackground(0, highlight);
        drop_.item->setBackground(1, highlight);
        if (drop_line_ != nullptr) {
            drop_line_->hide();
        }
        return;
    }

    if (drop_line_ == nullptr || tree_ == nullptr) {
        return;
    }
    if (drop_.item == nullptr) {
        const int y = std::clamp(
            viewport_pos.y(), 0, std::max(0, tree_->viewport()->height() - 2));
        drop_line_->setGeometry(
            4, y, std::max(8, tree_->viewport()->width() - 8), 2);
        drop_line_->show();
        drop_line_->raise();
        return;
    }

    const QRect row = tree_->visualRect(tree_->indexFromItem(drop_.item));
    const int y = drop_.before
        ? std::max(0, row.top())
        : std::max(0, row.bottom() - 1);
    const int x = std::max(4, row.left());
    drop_line_->setGeometry(
        x, y, std::max(8, tree_->viewport()->width() - x - 4), 2);
    drop_line_->show();
    drop_line_->raise();
}

void HierarchyOutliner::report_drop_error(const QString& message)
{
    if (tree_ != nullptr) {
        QToolTip::showText(QCursor::pos(), message, tree_);
    }
}

void HierarchyOutliner::finish_hierarchy_drag(bool canceled)
{
    dragging_ = false;
    external_dragging_ = false;
    if (canceled) {
        drag_ids_.clear();
        drag_scene_object_ids_.clear();
        clear_drop_visuals();
        return;
    }
    apply_hierarchy_drop();
    drag_ids_.clear();
    drag_scene_object_ids_.clear();
    clear_drop_visuals();
}

bool HierarchyOutliner::add_mesh_object_instance(
    std::string_view mesh_name, const DropProposal& proposal)
{
    if (mesh_name.empty()
        || scene_model_.find_mesh(mesh_name) == nullptr)
    {
        report_drop_error(QStringLiteral("Mesh pool item is unavailable."));
        return false;
    }
    if (!mesh_object_create_handler_) {
        report_drop_error(
            QStringLiteral("Mesh hierarchy authoring is unavailable."));
        return false;
    }

    std::string object_name{mesh_name};
    for (int index = 1;
         scene_model_.find_object(object_name) != nullptr; ++index)
    {
        object_name = std::string{mesh_name}
            + "_" + std::to_string(index);
    }

    const auto object_id = scene_model_.add_object(
        object_name, std::string{mesh_name});
    if (object_id == 0) {
        report_drop_error(
            QStringLiteral("Unable to create mesh-transform node."));
        return false;
    }

    const ComponentId parent_component = proposal.parent;
    const auto* parent_object = proposal.parent_is_scene_object
        ? scene_model_.find_object(proposal.scene_object_parent)
        : nullptr;
    const auto parent_world = [&]() {
        if (parent_object != nullptr) {
            return parent_object->evaluated_model;
        }
        if (!parent_component) {
            return glm::mat4{1.0f};
        }
        const auto* component = components_.find(parent_component);
        if (component == nullptr) {
            return glm::mat4{1.0f};
        }
        if (component->kind == ComponentKind::Joint) {
            const auto ids = components_.packed_joint_ids();
            const auto joints = components_.packed_joints();
            const auto index = components_.joint_index(parent_component);
            if (index >= 0
                && static_cast<std::size_t>(index) < joints.size()
                && static_cast<std::size_t>(index) < ids.size())
            {
                return orlviewer::joint_world_matrix(joints, index);
            }
        } else if (component->kind == ComponentKind::Locator) {
            if (const auto* locator =
                    components_.rigging().locator(parent_component);
                locator != nullptr)
            {
                return locator->xform;
            }
        }
        return glm::mat4{1.0f};
    };

    if (parent_object != nullptr || parent_component) {
        viewer_core::SceneObjectParentRelation relation;
        relation.child = object_id;
        relation.local_offset = glm::mat4{1.0f};
        relation.inherit_translation = true;
        relation.inherit_rotation = true;
        relation.inherit_scale = true;
        if (parent_object != nullptr) {
            relation.parent_kind =
                viewer_core::SceneObjectParentKind::SceneObject;
            relation.parent_id = parent_object->id;
        } else {
            const auto* component = components_.find(parent_component);
            if (component == nullptr
                || !is_supported_kind(component->kind))
            {
                scene_model_.remove_object(object_id);
                report_drop_error(
                    QStringLiteral("Invalid mesh-transform parent."));
                return false;
            }
            relation.parent_kind = component->kind == ComponentKind::Joint
                ? viewer_core::SceneObjectParentKind::Joint
                : viewer_core::SceneObjectParentKind::Locator;
            relation.parent_id = parent_component.value;
        }

        std::string error;
        if (!scene_model_.set_object_parent(
                object_id, relation, parent_world(), true, &error))
        {
            scene_model_.remove_object(object_id);
            report_drop_error(
                error.empty()
                    ? QStringLiteral("Unable to parent mesh-transform node.")
                    : QString::fromStdString(error));
            return false;
        }
    }

    const auto* object = scene_model_.find_object(object_id);
    if (object == nullptr
        || !mesh_object_create_handler_(
            object->name, object->mesh_name, object->evaluated_model))
    {
        scene_model_.remove_object(object_id);
        report_drop_error(
            QStringLiteral("Unable to create the viewport mesh instance."));
        return false;
    }

    selection_.replace(
        SelectionRef::scene_object(object->name),
        SelectionChangeReason::Pick);
    return true;
}

bool HierarchyOutliner::authoring_enabled() const
{
    return !runtime_config.evaluate_orl
        && runtime_config.evaluation_phase
            == OrlEvaluationPhase::Disabled;
}

std::string HierarchyOutliner::unique_hierarchy_name(
    std::string_view base) const
{
    std::string name = base.empty() ? "node" : std::string{base};
    if (!components_.contains(name)
        && scene_model_.find_object(name) == nullptr)
    {
        return name;
    }
    for (int index = 1;; ++index) {
        const auto candidate = std::string{base.empty() ? "node" : base}
            + "_" + std::to_string(index);
        if (!components_.contains(candidate)
            && scene_model_.find_object(candidate) == nullptr)
        {
            return candidate;
        }
    }
}

void HierarchyOutliner::add_mesh_pool_hierarchy()
{
    if (mesh_pool_widget_ == nullptr) {
        return;
    }
    if (!authoring_enabled()) {
        report_drop_error(
            QStringLiteral("Disable evaluation before authoring hierarchy."));
        return;
    }

    const auto roots = mesh_pool_widget_->selected_hierarchy_roots();
    if (roots.empty()) {
        return;
    }

    struct ResolvedRoot {
        viewer_core::MeshPoolNode node;
    };
    std::vector<ResolvedRoot> resolved;
    resolved.reserve(roots.size());
    std::vector<std::string> mesh_names;
    const auto collect_meshes = [&](auto&& self,
        const viewer_core::MeshPoolNode& node) -> void {
        if (node.kind == viewer_core::MeshPoolNodeKind::Mesh
            && !node.mesh_name.empty())
        {
            mesh_names.push_back(node.mesh_name);
        }
        for (const auto& child : node.children) {
            self(self, child);
        }
    };

    for (const auto& root : roots) {
        viewer_core::MeshPoolNode node;
        bool found = false;
        if (!root.source_path.empty()) {
            for (const auto& asset : scene_model_.mesh_asset_trees()) {
                if (asset.source_path.generic_string() != root.source_path
                    && asset.source_path.string() != root.source_path)
                {
                    continue;
                }
                if (root.prim_path.empty()) {
                    node = asset.root;
                    found = true;
                    break;
                }
                if (const auto* match = viewer_core::find_mesh_pool_node(
                        asset.root, root.prim_path);
                    match != nullptr)
                {
                    node = *match;
                    found = true;
                    break;
                }
            }
        }
        if (!found && !root.mesh_name.empty()) {
            const auto* mesh = scene_model_.find_mesh(root.mesh_name);
            if (mesh == nullptr) {
                report_drop_error(
                    QStringLiteral("Mesh pool item is unavailable."));
                return;
            }
            node.name = mesh->name;
            node.mesh_name = mesh->name;
            node.prim_path = mesh->source_prim;
            node.kind = viewer_core::MeshPoolNodeKind::Mesh;
            node.local_model = mesh->model;
            node.world_model = mesh->model;
            found = true;
        }
        if (!found) {
            report_drop_error(
                QStringLiteral("Mesh pool hierarchy item is unavailable."));
            return;
        }
        collect_meshes(collect_meshes, node);
        resolved.push_back({std::move(node)});
    }

    std::vector<std::string> unique_meshes;
    std::unordered_set<std::string> seen_meshes;
    for (const auto& mesh_name : mesh_names) {
        if (seen_meshes.insert(mesh_name).second) {
            unique_meshes.push_back(mesh_name);
        }
    }
    if (!unique_meshes.empty()
        && mesh_geometry_prepare_handler_
        && !mesh_geometry_prepare_handler_(unique_meshes))
    {
        report_drop_error(
            QStringLiteral("Unable to upload the hierarchy mesh geometry."));
        return;
    }
    if (!mesh_object_create_handler_ && !unique_meshes.empty()) {
        report_drop_error(
            QStringLiteral("Mesh hierarchy authoring is unavailable."));
        return;
    }

    struct CreatedParent {
        ComponentId locator;
        viewer_core::SceneObjectId object = 0;
        glm::mat4 world{1.0f};
    };
    std::vector<ComponentId> created_locators;
    std::vector<viewer_core::SceneObjectId> created_objects;

    const auto rollback = [&] {
        for (auto it = created_objects.rbegin();
             it != created_objects.rend(); ++it)
        {
            scene_model_.remove_object(*it);
        }
        for (auto it = created_locators.rbegin();
             it != created_locators.rend(); ++it)
        {
            components_.destroy(*it);
        }
    };

    const auto parent_locator = [&](ComponentId child, const CreatedParent* parent)
        -> bool {
        if (parent == nullptr || !parent->locator) {
            return true;
        }
        std::string error;
        if (!components_.bind_transform_parent(
                child, parent->locator, true, true, true, true, &error))
        {
            report_drop_error(
                error.empty()
                    ? QStringLiteral("Unable to parent hierarchy locator.")
                    : QString::fromStdString(error));
            return false;
        }
        return true;
    };

    const auto parent_object = [&](viewer_core::SceneObjectId child,
        const CreatedParent* parent) -> bool {
        if (parent == nullptr) {
            return true;
        }
        viewer_core::SceneObjectParentRelation relation;
        relation.child = child;
        relation.local_offset = glm::mat4{1.0f};
        relation.inherit_translation = true;
        relation.inherit_rotation = true;
        relation.inherit_scale = true;
        glm::mat4 parent_world = parent->world;
        if (parent->object != 0) {
            relation.parent_kind =
                viewer_core::SceneObjectParentKind::SceneObject;
            relation.parent_id = parent->object;
            if (const auto* object = scene_model_.find_object(parent->object);
                object != nullptr)
            {
                parent_world = object->evaluated_model;
            }
        } else if (parent->locator) {
            relation.parent_kind =
                viewer_core::SceneObjectParentKind::Locator;
            relation.parent_id = parent->locator.value;
            if (const auto* locator = components_.locator(parent->locator);
                locator != nullptr)
            {
                parent_world = locator->xform;
            }
        } else {
            return true;
        }
        std::string error;
        if (!scene_model_.set_object_parent(
                child, relation, parent_world, true, &error))
        {
            report_drop_error(
                error.empty()
                    ? QStringLiteral("Unable to parent hierarchy mesh.")
                    : QString::fromStdString(error));
            return false;
        }
        return true;
    };

    const auto create_locator_node = [&](std::string_view base_name,
        const glm::mat4& world, const CreatedParent* parent,
        CreatedParent& created) -> bool {
        orlrig::Locator locator;
        locator.xform = world;
        const auto id = components_.create_locator_without_default_controller(
            unique_hierarchy_name(base_name), locator);
        if (!id) {
            report_drop_error(
                QStringLiteral("Unable to create hierarchy locator."));
            return false;
        }
        created_locators.push_back(id);
        if (!parent_locator(id, parent)) {
            return false;
        }
        created.locator = id;
        created.world = world;
        return true;
    };

    const auto create_mesh_node = [&](const viewer_core::MeshPoolNode& node,
        const CreatedParent* parent) -> bool {
        if (node.mesh_name.empty()
            || scene_model_.find_mesh(node.mesh_name) == nullptr)
        {
            report_drop_error(QStringLiteral("Mesh pool item is unavailable."));
            return false;
        }
        const auto object_name = unique_hierarchy_name(
            node.name.empty() ? node.mesh_name : node.name);
        const auto object_id = scene_model_.add_object(
            object_name, node.mesh_name, node.world_model);
        if (object_id == 0) {
            report_drop_error(
                QStringLiteral("Unable to create mesh-transform node."));
            return false;
        }
        created_objects.push_back(object_id);
        if (!parent_object(object_id, parent)) {
            return false;
        }
        const auto* object = scene_model_.find_object(object_id);
        if (object == nullptr
            || !mesh_object_create_handler_(
                object->name, object->mesh_name, object->evaluated_model))
        {
            report_drop_error(
                QStringLiteral("Unable to create the viewport mesh instance."));
            return false;
        }
        return true;
    };

    const std::function<bool(const viewer_core::MeshPoolNode&,
        const CreatedParent*)> instantiate =
        [&](const viewer_core::MeshPoolNode& node,
            const CreatedParent* parent) -> bool {
            if (node.kind == viewer_core::MeshPoolNodeKind::Mesh) {
                if (node.children.empty()) {
                    return create_mesh_node(node, parent);
                }
                CreatedParent wrap;
                if (!create_locator_node(
                        node.name, node.world_model, parent, wrap))
                {
                    return false;
                }
                if (!create_mesh_node(node, &wrap)) {
                    return false;
                }
                for (const auto& child : node.children) {
                    if (!instantiate(child, &wrap)) {
                        return false;
                    }
                }
                return true;
            }

            CreatedParent created;
            if (!create_locator_node(
                    node.name, node.world_model, parent, created))
            {
                return false;
            }
            for (const auto& child : node.children) {
                if (!instantiate(child, &created)) {
                    return false;
                }
            }
            return true;
        };

    for (const auto& root : resolved) {
        if (!instantiate(root.node, nullptr)) {
            rollback();
            refresh();
            return;
        }
    }
    refresh();
}

void HierarchyOutliner::finish_mesh_pool_drop(
    const QPoint& viewport_pos, const QStringList& mesh_names)
{
    if (!external_dragging_) {
        return;
    }
    external_dragging_ = false;
    dragging_ = false;

    const auto names = mesh_names;
    if (names.isEmpty()) {
        drag_mesh_names_.clear();
        clear_drop_visuals();
        return;
    }
    if (runtime_config.evaluate_orl
        || runtime_config.evaluation_phase
            != OrlEvaluationPhase::Disabled)
    {
        report_drop_error(
            QStringLiteral("Disable evaluation before authoring hierarchy."));
        drag_mesh_names_.clear();
        clear_drop_visuals();
        return;
    }

    const auto proposal = propose_drop(viewport_pos);
    if (proposal.action == DropProposal::Action::None) {
        drag_mesh_names_.clear();
        clear_drop_visuals();
        return;
    }

    std::vector<std::string> unique_mesh_names;
    unique_mesh_names.reserve(static_cast<std::size_t>(names.size()));
    std::unordered_set<std::string> unique_names;
    unique_names.reserve(static_cast<std::size_t>(names.size()));
    for (const auto& name : names) {
        const auto mesh_name = name.toStdString();
        if (!unique_names.insert(mesh_name).second) {
            continue;
        }
        unique_mesh_names.push_back(mesh_name);
    }
    if (mesh_geometry_prepare_handler_
        && !mesh_geometry_prepare_handler_(unique_mesh_names))
    {
        report_drop_error(
            QStringLiteral("Unable to upload the dropped mesh geometry."));
        drag_mesh_names_.clear();
        clear_drop_visuals();
        return;
    }
    for (const auto& mesh_name : unique_mesh_names) {
        if (!add_mesh_object_instance(mesh_name, proposal)) {
            break;
        }
    }
    drag_mesh_names_.clear();
    clear_drop_visuals();
    refresh();
}

void HierarchyOutliner::apply_hierarchy_drop()
{
    if ((drag_ids_.empty() && drag_scene_object_ids_.empty())
        || drop_.action == DropProposal::Action::None)
    {
        return;
    }
    if (runtime_config.evaluate_orl
        || runtime_config.evaluation_phase
            != OrlEvaluationPhase::Disabled)
    {
        report_drop_error(
            QStringLiteral("Disable evaluation before changing hierarchy."));
        return;
    }

    const ComponentId new_parent = drop_.parent;
    const auto scene_parent = drop_.parent_is_scene_object
        ? scene_model_.find_object(drop_.scene_object_parent)
        : nullptr;
    if (drop_.parent_is_scene_object && scene_parent == nullptr) {
        report_drop_error(QStringLiteral("Invalid mesh-object target."));
        return;
    }
    if (new_parent) {
        const auto* target_component = components_.find(new_parent);
        if (target_component == nullptr
            || !is_supported_kind(target_component->kind))
        {
            report_drop_error(QStringLiteral("Invalid hierarchy target."));
            return;
        }
    }
    if (drop_.parent_is_scene_object && !drag_ids_.empty()) {
        report_drop_error(
            QStringLiteral(
                "Joints and locators cannot be parented under a mesh "
                "object."));
        return;
    }

    std::unordered_set<std::uint64_t> selected_ids;
    selected_ids.reserve(drag_ids_.size());
    for (const ComponentId id : drag_ids_) {
        selected_ids.insert(id.value);
    }
    if (new_parent && selected_ids.contains(new_parent.value)) {
        report_drop_error(
            QStringLiteral("An item cannot be parented to itself."));
        return;
    }

    const auto parent_world = [&]() {
        if (drop_.parent_is_scene_object && scene_parent != nullptr) {
            return scene_parent->evaluated_model;
        }
        if (!new_parent) {
            return glm::mat4{1.0f};
        }
        const auto* parent_component = components_.find(new_parent);
        if (parent_component == nullptr) {
            return glm::mat4{1.0f};
        }
        if (parent_component->kind == ComponentKind::Joint) {
            const auto ids = components_.packed_joint_ids();
            const auto joints = components_.packed_joints();
            const auto index = components_.joint_index(new_parent);
            if (index >= 0
                && static_cast<std::size_t>(index) < joints.size()
                && static_cast<std::size_t>(index) < ids.size())
            {
                return orlviewer::joint_world_matrix(joints, index);
            }
        } else if (parent_component->kind == ComponentKind::Locator) {
            const auto* locator = components_.rigging().locator(new_parent);
            if (locator != nullptr) {
                return locator->xform;
            }
        }
        return glm::mat4{1.0f};
    };

    for (const ComponentId id : drag_ids_) {
        const auto* component = components_.find(id);
        if (component == nullptr || !is_supported_kind(component->kind)) {
            report_drop_error(QStringLiteral("Invalid hierarchy child."));
            return;
        }
        if (component->kind == ComponentKind::Joint) {
            if (new_parent) {
                const auto* parent_component = components_.find(new_parent);
                if (parent_component == nullptr
                    || parent_component->kind != ComponentKind::Joint)
                {
                    report_drop_error(
                        QStringLiteral("Joints can only be parented to joints."));
                    return;
                }
                if (joint_target_is_descendant(
                        components_, id, new_parent))
                {
                    report_drop_error(
                        QStringLiteral("That drop would create a joint cycle."));
                    return;
                }
            }
        } else if (new_parent) {
            const auto* parent_component = components_.find(new_parent);
            if (parent_component == nullptr
                || !is_supported_kind(parent_component->kind))
            {
                report_drop_error(
                    QStringLiteral(
                        "Locators require a joint or locator parent."));
                return;
            }
            if (parent_component->kind == ComponentKind::Locator
                && locator_target_is_descendant(
                    components_, id, new_parent))
            {
                report_drop_error(
                    QStringLiteral("That drop would create a locator cycle."));
                return;
            }
        }
    }

    bool changed = false;
    for (const ComponentId id : drag_ids_) {
        if (parent_of(id) == new_parent) {
            continue;
        }
        const auto* component = components_.find(id);
        std::string error;
        bool applied = false;
        if (component->kind == ComponentKind::Joint) {
            applied = components_.set_joint_parent(
                id, new_parent, true, &error);
        } else if (new_parent) {
            applied = components_.bind_transform_parent(
                id, new_parent, true, true, true, true, &error);
        } else if (components_.transform_parent(id) != nullptr) {
            applied = components_.clear_transform_parent(id, true);
            if (!applied) {
                error = "Unable to clear the locator parent";
            }
        } else {
            applied = true;
        }
        if (!applied) {
            report_drop_error(
                error.empty()
                    ? QStringLiteral("Unable to change hierarchy.")
                    : QString::fromStdString(error));
            if (changed) {
                refresh();
            }
            return;
        }
        changed = true;
    }
    for (const auto id : drag_scene_object_ids_) {
        auto* object = scene_model_.find_object(id);
        if (object == nullptr) {
            report_drop_error(
                QStringLiteral("Invalid mesh-object child."));
            return;
        }
        if (drop_.parent_is_scene_object
            && drop_.scene_object_parent == id)
        {
            report_drop_error(
                QStringLiteral("A mesh object cannot parent itself."));
            return;
        }
        const auto* current = scene_model_.object_parent(id);
        const bool current_world = current == nullptr
            || !current->enabled
            || current->parent_kind
                == viewer_core::SceneObjectParentKind::World;
        bool applied = true;
        std::string error;
        if (!drop_.parent_is_scene_object && !new_parent) {
            if (!current_world) {
                applied = scene_model_.clear_object_parent(id, true);
                if (!applied) {
                    error = "Unable to clear the mesh object parent";
                }
            }
        } else if (current != nullptr
            && current->enabled
            && ((drop_.parent_is_scene_object
                    && current->parent_kind
                        == viewer_core::SceneObjectParentKind::SceneObject
                    && current->parent_id == drop_.scene_object_parent)
                || (!drop_.parent_is_scene_object && new_parent
                    && ((new_parent
                            && current->parent_kind
                                == viewer_core::SceneObjectParentKind::Joint
                            && components_.find(new_parent)->kind
                                == ComponentKind::Joint
                            && current->parent_id == new_parent.value)
                        || (new_parent
                            && current->parent_kind
                                == viewer_core::SceneObjectParentKind::Locator
                            && components_.find(new_parent)->kind
                                == ComponentKind::Locator
                            && current->parent_id == new_parent.value)))))
        {
            applied = true;
        } else {
            viewer_core::SceneObjectParentRelation relation;
            relation.child = id;
            relation.local_offset = glm::mat4{1.0f};
            relation.inherit_translation = true;
            relation.inherit_rotation = true;
            relation.inherit_scale = true;
            if (drop_.parent_is_scene_object) {
                relation.parent_kind =
                    viewer_core::SceneObjectParentKind::SceneObject;
                relation.parent_id = drop_.scene_object_parent;
            } else {
                const auto* parent_component =
                    components_.find(new_parent);
                relation.parent_kind = parent_component->kind
                    == ComponentKind::Joint
                    ? viewer_core::SceneObjectParentKind::Joint
                    : viewer_core::SceneObjectParentKind::Locator;
                relation.parent_id = new_parent.value;
            }
            applied = scene_model_.set_object_parent(
                id, relation, parent_world(), true, &error);
        }
        if (!applied) {
            report_drop_error(
                error.empty()
                    ? QStringLiteral("Unable to change mesh hierarchy.")
                    : QString::fromStdString(error));
            if (changed) {
                refresh();
            }
            return;
        }
        changed = true;
    }
    if (changed) {
        refresh();
    }
}

QString HierarchyOutliner::kind_label(ComponentKind kind)
{
    return kind == ComponentKind::Joint
        ? QStringLiteral("Joint")
        : QStringLiteral("Locator");
}

bool HierarchyOutliner::is_supported_kind(ComponentKind kind)
{
    return kind == ComponentKind::Joint
        || kind == ComponentKind::Locator;
}

} // namespace ORL

#endif
