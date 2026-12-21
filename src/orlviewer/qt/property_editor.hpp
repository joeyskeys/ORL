#pragma once

#if ORL_USE_QT6

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include <QString>
#include <QWidget>

#include <glm/vec3.hpp>

#include "../selection.hpp"
#include "orlgraph/orlgraph.hpp"

class QGroupBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QScrollArea;
class QToolButton;

namespace ORL
{

class ComponentManager;
class NodeGraphEditor;
class SceneGraphContext;

class PropertyEditor final : public QWidget {
public:
    enum class Context {
        Scene,
        NodeGraph,
    };

    PropertyEditor(const Selection& selection,
        ComponentManager& components, SceneGraphContext* graph_context,
        QWidget* parent = nullptr);

    void set_context(Context context) { context_ = context; }
    void set_node_graph_editor(NodeGraphEditor* editor) {
        node_graph_editor_ = editor;
    }
    void refresh();

private:
    enum class VectorProperty {
        Translation,
        Rotation,
        Scale,
    };

    struct TransformValues {
        glm::vec3 translation{0.0f};
        glm::vec3 rotation_degrees{0.0f};
        glm::vec3 scale{1.0f};
    };

    struct VectorEditor {
        QWidget* widget = nullptr;
        std::array<QLineEdit*, 3> fields{};
    };

    struct AggregateEditor {
        QGroupBox* group = nullptr;
        QWidget* fields_widget = nullptr;
        std::vector<QLineEdit*> fields;
        QPushButton* relative_button = nullptr;
        std::optional<orlgraph::LogicalTypeKind> kind;
        QString node_id;
    };

    struct AttachmentSelection {
        ComponentId controller;
        ComponentId target;
        bool ambiguous_controller = false;
        bool ambiguous_target = false;
    };

    void refresh_scene_context();
    void refresh_node_graph_context();
    AttachmentSelection controller_attachment_selection() const;
    void refresh_controller_attachment();
    void apply_controller_attachment();
    void refresh_static_value_editor(
        const std::optional<orlgraph::ConstantValue>& value,
        const QString& node_id);
    void apply_static_value_edit();
    void apply_relative_xform();
    void bind_selected_transform_parent();
    void clear_selected_transform_parent();
    bool make_transform(const SelectionRef& ref,
        TransformValues& values, QString& source) const;
    bool read_vector_component(const VectorEditor& editor,
        int component, float& value) const;
    void set_vector_editor(const VectorEditor& editor,
        const glm::vec3& value, bool enabled,
        bool preserve_focus = true);
    void apply_vector_edit(VectorProperty property, int component);
    void apply_component_name();
    static glm::vec3& vector_value(
        TransformValues& values, VectorProperty property);
    static QString kind_name(SelectionRef::Kind kind);
    static QString component_name(const SelectionRef& ref,
        const ComponentManager& components);

    const Selection& selection_;
    ComponentManager& components_;
    SceneGraphContext* graphContext = nullptr;
    NodeGraphEditor* node_graph_editor_ = nullptr;
    Context context_ = Context::Scene;
    QGroupBox* selection_group_ = nullptr;
    QLabel* selection_summary_ = nullptr;
    QLabel* selected_items_ = nullptr;
    QGroupBox* node_group_ = nullptr;
    QLabel* node_stage_ = nullptr;
    QLabel* node_kind_ = nullptr;
    QLabel* node_id_ = nullptr;
    QLabel* node_definition_ = nullptr;
    QLabel* node_ports_ = nullptr;
    AggregateEditor static_value_editor_;
    QGroupBox* nameGroup = nullptr;
    QLineEdit* nameField = nullptr;
    QGroupBox* controller_attachment_group_ = nullptr;
    QLabel* controller_attachment_info_ = nullptr;
    QPushButton* controller_attachment_button_ = nullptr;
    QGroupBox* controller_group_ = nullptr;
    QToolButton* controller_shape_button_ = nullptr;
    QLabel* controller_binding_info_ = nullptr;
    QGroupBox* transform_group_ = nullptr;
    QLabel* transform_source_ = nullptr;
    VectorEditor translation_editor_;
    VectorEditor rotation_editor_;
    VectorEditor scale_editor_;
    QGroupBox* transform_parent_group_ = nullptr;
    QLabel* transform_parent_source_ = nullptr;
    QPushButton* bind_transform_parent_button_ = nullptr;
    QPushButton* clear_transform_parent_button_ = nullptr;
    QLabel* draft_note_ = nullptr;
    QScrollArea* scroll_area_ = nullptr;
    std::uint64_t observed_selection_revision_ = 0;
    std::uint64_t observed_inventory_revision_ = 0;
    std::uint64_t observed_relation_revision_ = 0;
    std::uint64_t observed_authoring_input_revision_ = 0;
    std::uint64_t observed_runtime_pose_revision_ = 0;
};

} // namespace ORL

#endif
