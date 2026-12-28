#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include <glm/mat4x4.hpp>

#include "ORL/frame.h"
#include "core/authoring_document.hpp"
#include "../orlexec/orlrig/component_store.hpp"
#include "comps/controller.hpp"
#include "comps/joint.hpp"
#include "comps/weight.hpp"
#include "comps/deformer.hpp"
#include "concepts/curve.hpp"

namespace ORL
{

using ComponentId = orlrig::ComponentId;
using ComponentKind = orlrig::ComponentKind;
using ConstraintData = orlrig::ConstraintData;

// Named handle into vkkk draw storage. ComponentManager never owns GPU
// resources; it only records which draw object (if any) represents this
// CPU component.
//
//   SceneObject -> vkkk::Scene objects
//   Mesh        -> DrawableMgr / Context meshes
//   Lines       -> DrawableMgr / Context lines
//   Points      -> Context points
enum class DisplayResourceKind {
    None,
    SceneObject,
    Mesh,
    Lines,
    Points,
};

struct DisplayLink {
    DisplayResourceKind kind = DisplayResourceKind::None;
    std::string name;

    bool bound() const {
        return kind != DisplayResourceKind::None && !name.empty();
    }
};

// Non-owning pointer to a vkkk curve. Control points and evaluation stay in
// vkkk; the viewport component only keeps this link. Tessellated draw data
// (if any) is a separate DisplayLink, typically DisplayResourceKind::Lines.
struct CurveLink {
    using Handle = std::variant<
        std::monostate,
        const vkkk::BezierCurve*,
        const vkkk::BSplineCurve*,
        const vkkk::NurbsCurve*,
        const vkkk::CatmullRomCurve*>;

    Handle handle;

    CurveLink() = default;
    CurveLink(const vkkk::BezierCurve& curve) : handle(&curve) {}
    CurveLink(const vkkk::BSplineCurve& curve) : handle(&curve) {}
    CurveLink(const vkkk::NurbsCurve& curve) : handle(&curve) {}
    CurveLink(const vkkk::CatmullRomCurve& curve) : handle(&curve) {}

    bool empty() const { return std::holds_alternative<std::monostate>(handle); }
};

// Core component metadata is owned by AuthoringDocument/ComponentStore.
// Renderer state is kept separately in ComponentManager::display_links.
using Component = orlrig::Component;

using AttachmentTargetKind = viewer_core::AttachmentTargetKind;

// Shared logical controller relationship. Joint attachments use xform as a
// target-local setup offset; controller animation input is stored on
// Controller::input_xform. Locator attachments are a direct proxy for the
// locator transform and keep an identity offset/input. Controllers are
// resolved to world transforms for interaction, display, and scene-input
// packing.
using ControllerAttachment = viewer_core::ControllerAttachment;

// Viewer adapter around the standalone authoring document. Logical rigging
// data, controller relationships, and semantic shapes live in the document;
// display links and curve handles stay in this GUI-only adapter.
class ComponentManager {
public:
    ComponentManager();
    explicit ComponentManager(viewer_core::AuthoringDocument& document);

    viewer_core::AuthoringDocument& document() { return *document_; }
    const viewer_core::AuthoringDocument& document() const {
        return *document_;
    }

    ComponentId create_joint(std::string name, orlviewer::Joint joint = orlviewer::make_identity_joint());
    ComponentId create_controller(std::string name,
        orlrig::Controller controller = orlrig::Controller{},
        orlviewer::ControllerShape shape = orlviewer::ControllerShape::Curve);
    ComponentId create_locator(std::string name,
        orlrig::Locator locator = orlrig::Locator{});
    // Hierarchy import and other structural locators can omit the automatic
    // cross controller that ordinary locator creation attaches.
    ComponentId create_locator_without_default_controller(std::string name,
        orlrig::Locator locator = orlrig::Locator{});
    ComponentId create_curve(std::string name, CurveLink curve = {});
    ComponentId create_weight(std::string name, WeightData weight = {});
    ComponentId create_constraint(std::string name, ConstraintData constraint = {});
    ComponentId create_deformer(std::string name, DeformerData deformer = {});

    bool destroy(ComponentId id);
    bool destroy(std::string_view name);
    bool destroy_joint_recursive(ComponentId root);
    void destroy_kind(ComponentKind kind);
    bool rename(ComponentId id, std::string new_name);

    bool bind_display(ComponentId id, DisplayLink display);
    bool unbind_display(ComponentId id);
    // External semantic commands mutate the shared document directly. Drop
    // any renderer-only links whose logical components no longer exist.
    void prune_display_state();

    const Component* find(ComponentId id) const;
    Component* find(ComponentId id);
    const Component* find(std::string_view name) const;
    Component* find(std::string_view name);

    orlviewer::Joint* joint(ComponentId id);
    const orlviewer::Joint* joint(ComponentId id) const;
    orlrig::Controller* controller(ComponentId id);
    const orlrig::Controller* controller(ComponentId id) const;
    orlrig::Locator* locator(ComponentId id);
    const orlrig::Locator* locator(ComponentId id) const;
    orlviewer::ControllerShape controller_shape(ComponentId id) const;
    bool set_controller_shape(ComponentId id, orlviewer::ControllerShape shape);
    CurveLink* curve(ComponentId id);
    const CurveLink* curve(ComponentId id) const;
    WeightData* weight(ComponentId id);
    const WeightData* weight(ComponentId id) const;
    ConstraintData* constraint(ComponentId id);
    const ConstraintData* constraint(ComponentId id) const;
    DeformerData* deformer(ComponentId id);
    const DeformerData* deformer(ComponentId id) const;

    std::size_t size() const { return document_->components().size(); }
    std::size_t size(ComponentKind kind) const;
    bool contains(std::string_view name) const;

    // Joints in creation order, suitable for packing into Joint joints[].
    std::vector<orlviewer::Joint> packed_joints() const;
    std::vector<ComponentId> packed_joint_ids() const;
    std::int64_t joint_index(ComponentId id) const;
    std::vector<orlrig::Locator> packed_locators() const;
    std::vector<ComponentId> packed_locator_ids() const;
    std::int64_t locator_index(ComponentId id) const;

    bool attach_controller(ComponentId controller, ComponentId target,
        std::string* error = nullptr);
    bool detach_controller(ComponentId controller);
    ControllerAttachment* controller_attachment(ComponentId controller);
    const ControllerAttachment* controller_attachment(
        ComponentId controller) const;
    ComponentId attached_controller(ComponentId target) const;
    ComponentId default_controller(ComponentId target) const;
    bool is_default_controller(ComponentId controller) const;
    bool validate_controller_attachments(std::string* error = nullptr) const;
    // Effective controller transform used by runtime scene inputs. For a
    // locator attachment, the locator is the canonical transform.
    glm::mat4 controller_world_xform(ComponentId controller) const;
    // Viewport transform. It shares the runtime resolver so every locator
    // controller represents the locator's current transform.
    glm::mat4 controller_display_world_xform(ComponentId controller) const;
    // Animation mode: record input. Runtime evaluation applies it to an
    // attached target before solver/deformer kernels run.
    bool set_controller_world_xform(ComponentId controller,
        const glm::mat4& world, std::string* error = nullptr);
    // Rigging mode: update setup placement without changing the target.
    bool set_controller_setup_world_xform(ComponentId controller,
        const glm::mat4& world, std::string* error = nullptr);
    bool apply_controller_inputs(std::string* error = nullptr);
    bool set_locator_world_xform(ComponentId locator,
        const glm::mat4& world);
    bool set_joint_parent(ComponentId child, ComponentId parent,
        bool maintain_world = true,
        std::string* error = nullptr);
    bool bind_transform_parent(ComponentId child, ComponentId parent,
        bool maintain_world = true,
        bool inherit_translation = true,
        bool inherit_rotation = true,
        bool inherit_scale = true,
        std::string* error = nullptr);
    bool clear_transform_parent(ComponentId child,
        bool maintain_world = true);
    const orlrig::TransformParentRelation* transform_parent(
        ComponentId child) const;
    // Convert every coordinate-bearing authoring value owned by the rig
    // store. Stable IDs, parent indices, weights, and topology are preserved.
    bool convert_coordinate_frame(
        const Frame& from, const Frame& to,
        std::string* error = nullptr);

    orlrig::ComponentStore& rigging() { return document_->components(); }
    const orlrig::ComponentStore& rigging() const {
        return document_->components();
    }

    template <typename Fn>
    void for_each(Fn&& fn) const {
        document_->components().for_each(std::forward<Fn>(fn));
    }

private:
    bool set_error(std::string* error, std::string message) const;

    // Everything below this boundary is a display adapter cache. It is
    // intentionally not part of AuthoringDocument and is safe to discard and
    // rebuild when the renderer or project changes.
    struct DisplayState {
        std::unordered_map<std::uint64_t, DisplayLink> links;
        std::unordered_map<std::uint64_t, CurveLink> curves;
    };

    std::unique_ptr<viewer_core::AuthoringDocument> owned_document_;
    viewer_core::AuthoringDocument* document_ = nullptr;
    DisplayState display_;
};

} // namespace ORL
