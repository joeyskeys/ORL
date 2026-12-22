#include "scene_graph_context.hpp"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <utility>
#include <variant>
#include <vector>

#include "asset_mgr/drawable_mgr.h"
#include "mesh_frame_conversion.hpp"
#include "ORL/frame_glm.h"

namespace ORL
{

SceneGraphContext::SceneGraphContext(vkkk::Scene& scene,
    ComponentManager& components, Frame active_frame)
    : scene_(scene)
    , components_(components)
    , graph_(components.document().graph())
    , solver_graph_(components.document().solver_graph())
    , scene_inputs_(scene, components)
    , active_frame_(active_frame.valid()
        ? active_frame : components.document().coordinate_frame())
    , hierarchy_data_(
        orlrig::kHierarchyDataOrlType,
        orlrig::kHierarchyDataStride)
{
    if (!components.document().coordinate_frame().same_basis(active_frame_)) {
        std::string frame_error;
        components.document().set_coordinate_frame(
            active_frame_, &frame_error);
    }
    scene_inputs_.set_coordinate_frame_revision(
        coordinate_frame_revision_);
    stage_channels_.seed_builtins();
    observed_document_graph_revision_ =
        components_.document().graph_revision();
    observed_topology_signature_ = hierarchy_signature();
    observed_scene_input_revision_ = scene_inputs_.revision();
    update_change_set();
}

bool SceneGraphContext::convert_scene_meshes(
    const Frame& from, const Frame& to, std::string* error)
{
    std::vector<std::string> mesh_names;
    if (scene_.drawable_mgr != nullptr) {
        mesh_names = scene_.drawable_mgr->mesh_names();
        // Validate the complete scene inventory before changing any mesh.
        // This prevents a later missing resource from leaving a partially
        // converted scene.
        for (const auto& name : mesh_names) {
            auto* mesh = scene_.drawable_mgr->find_mesh(name);
            if (mesh == nullptr) {
                return set_error(error,
                    "Mesh disappeared during coordinate-frame conversion: "
                    + name);
            }
            if (mesh->vbuf != nullptr && mesh->vcnt != 0
                && std::find(
                    mesh->comps.begin(), mesh->comps.end(),
                    vkkk::VERTEX) == mesh->comps.end())
            {
                return set_error(error,
                    "Mesh has no vertex component during coordinate-frame "
                    "conversion: " + name);
            }
        }
    }

    std::vector<std::string> object_names;
    scene_.for_each_object(
        [&object_names](const std::string& name, const vkkk::SceneObject&) {
            object_names.push_back(name);
        });
    for (const auto& name : object_names) {
        if (scene_.find_object(name) == nullptr) {
            return set_error(error,
                "Scene object disappeared during coordinate-frame conversion: "
                + name);
        }
    }

    std::vector<std::string> converted_mesh_names;
    std::vector<std::string> converted_object_names;
    const auto rollback_partial_conversion =
        [&](std::string reason) {
            std::string rollback_error;
            for (auto it = converted_object_names.rbegin();
                it != converted_object_names.rend(); ++it)
            {
                auto* object = scene_.find_object(*it);
                if (object != nullptr) {
                    object->model = frame_convert_matrix(
                        to, from, object->model);
                }
            }
            for (auto it = converted_mesh_names.rbegin();
                it != converted_mesh_names.rend(); ++it)
            {
                auto* mesh = scene_.drawable_mgr == nullptr
                    ? nullptr
                    : scene_.drawable_mgr->find_mesh(*it);
                if (mesh != nullptr
                    && !convert_mesh_to_frame(
                        *mesh, to, from, &rollback_error))
                {
                    reason += "; partial mesh rollback failed: "
                        + rollback_error;
                    rollback_error.clear();
                }
            }
            return set_error(error, std::move(reason));
        };

    for (const auto& name : mesh_names) {
        auto* mesh = scene_.drawable_mgr->find_mesh(name);
        if (mesh == nullptr) {
            return rollback_partial_conversion(
                "Mesh disappeared during coordinate-frame conversion: "
                + name);
        }
        if (!convert_mesh_to_frame(*mesh, from, to, error)) {
            return rollback_partial_conversion(
                error == nullptr || error->empty()
                    ? "Unable to convert mesh: " + name
                    : *error);
        }
        converted_mesh_names.push_back(name);
    }

    for (const auto& name : object_names) {
        auto* object = scene_.find_object(name);
        if (object == nullptr) {
            return rollback_partial_conversion(
                "Scene object disappeared during coordinate-frame conversion: "
                + name);
        }
        object->model = frame_convert_matrix(from, to, object->model);
        converted_object_names.push_back(name);
    }
    return true;
}

bool SceneGraphContext::switch_coordinate_frame(
    const Frame& target, std::string* error)
{
    if (!target.valid()) {
        return set_error(error,
            "Cannot switch to an invalid coordinate frame");
    }
    const Frame previous = components_.document().coordinate_frame();
    if (previous.same_basis(target)) {
        active_frame_ = previous;
        return true;
    }

    const auto previous_coordinate_revision = coordinate_frame_revision_;
    bool scene_state_converted = false;
    bool components_converted = false;
    bool refresh_started = false;

    const auto rollback = [&](std::string reason) {
        std::string rollback_error;
        if (components_converted) {
            if (!components_.convert_coordinate_frame(
                    target, previous, &rollback_error))
            {
                reason += "; component rollback failed: " + rollback_error;
                rollback_error.clear();
            }
        }
        if (scene_state_converted) {
            if (!convert_scene_meshes(
                    target, previous, &rollback_error))
            {
                reason += "; scene rollback failed: " + rollback_error;
                rollback_error.clear();
            }
        }

        active_frame_ = previous;
        coordinate_frame_revision_ = previous_coordinate_revision;
        scene_inputs_.set_coordinate_frame_revision(
            coordinate_frame_revision_);
        stage_channels_.set_coordinate_frame_revision(
            coordinate_frame_revision_);
        stage_transaction_plan_.reset();
        stage_transaction_graph_revision_ = 0;
        scene_inputs_.refresh();

        // Runtime owners were quiesced before conversion. Force them to
        // rebuild even though the public frame value has been restored.
        ++graph_revision_;
        ++graph_edit_revision_;
        ++evaluation_revision_;
        mark_plan_invalidated();
        pending_changes_.full_evaluation = true;
        pending_changes_.generation = ++change_generation_;
        pending_changes_.topology_revision = topology_revision_;
        observed_topology_signature_ = hierarchy_signature();
        observed_scene_input_revision_ = scene_inputs_.revision();
        update_change_set();

        if (refresh_started && frame_switch_refresh_) {
            std::string refresh_error;
            if (!frame_switch_refresh_(
                    target, previous, &refresh_error)
                && !refresh_error.empty())
            {
                reason += "; viewer rollback failed: " + refresh_error;
            }
        }
        return set_error(error, std::move(reason));
    };

    // Device views are borrowed by SceneInputCatalog and may be authoritative
    // while a graph is evaluating. Materialize them before any host value is
    // converted, otherwise an old-frame CUDA snapshot could overwrite the
    // converted scene on the next update.
    if (frame_switch_prepare_
        && !frame_switch_prepare_(error))
    {
        return false;
    }
    clear_computed_device_state();

    // PoseBlueprint contains a second copy of authoring transforms. End the
    // current posing session after device materialization so that the
    // blueprint is restored in the old frame and converted exactly once with
    // the authoritative component store.
    if (pose_session_active()) {
        end_pose_session();
    }

    if (!convert_scene_meshes(previous, target, error)) {
        return rollback(
            error == nullptr || error->empty()
                ? "Unable to convert scene meshes"
                : *error);
    }
    scene_state_converted = true;
    components_converted = true;
    if (!components_.convert_coordinate_frame(
            previous, target, error))
    {
        return rollback(
            error == nullptr || error->empty()
                ? "Unable to convert component storage"
                : *error);
    }
    active_frame_ = target;
    ++coordinate_frame_revision_;
    scene_inputs_.set_coordinate_frame_revision(
        coordinate_frame_revision_);
    stage_channels_.set_coordinate_frame_revision(
        coordinate_frame_revision_);
    stage_transaction_plan_.reset();
    stage_transaction_graph_revision_ = 0;
    scene_inputs_.refresh();

    // Numeric graph inputs, hierarchy packets, stage publications, and
    // backend plans all refer to the old basis and must be rebuilt.
    ++graph_revision_;
    ++graph_edit_revision_;
    ++evaluation_revision_;
    mark_plan_invalidated();
    pending_changes_.full_evaluation = true;
    pending_changes_.generation = ++change_generation_;
    pending_changes_.topology_revision = topology_revision_;
    observed_topology_signature_ = hierarchy_signature();
    observed_scene_input_revision_ = scene_inputs_.revision();
    update_change_set();

    if (frame_switch_refresh_) {
        refresh_started = true;
        if (!frame_switch_refresh_(previous, active_frame_, error)) {
            return rollback(
                error == nullptr || error->empty()
                    ? "Unable to refresh viewer for coordinate-frame switch"
                    : *error);
        }
    }
    return true;
}

bool SceneGraphContext::prepare_project_load(std::string* error)
{
    if (frame_switch_prepare_
        && !frame_switch_prepare_(error))
    {
        return false;
    }
    clear_computed_device_state();
    stage_transaction_plan_.reset();
    stage_transaction_graph_revision_ = 0;
    discard_pose_session();
    return true;
}

void SceneGraphContext::set_graph(orlgraph::GraphModule module,
    orlgraph::NodeRegistry registry)
{
    components_.document().set_graph(std::move(module));
    observed_document_graph_revision_ =
        components_.document().graph_revision();
    registry_ = std::move(registry);
    scene_inputs_.clear_computed_joints_device();
    scene_inputs_.clear_computed_locators_device();
    scene_inputs_.clear_computed_solver_context_device();
    stage_channels_.reset_to_builtins();
    stage_transaction_plan_.reset();
    stage_transaction_graph_revision_ = 0;
    components_.document().clear_input_mappings();
    observed_document_graph_revision_ =
        components_.document().graph_revision();
    pending_operations_.clear();
    ++graph_revision_;
    ++graph_edit_revision_;
    ++evaluation_revision_;
    pending_changes_ = {};
    mark_plan_invalidated();
    pose_snapshots_.clear();
    observed_topology_signature_ = hierarchy_signature();
    update_change_set();
}

void SceneGraphContext::set_stage_graphs(
    orlgraph::GraphModule solver,
    orlgraph::GraphModule deformer,
    orlgraph::NodeRegistry registry)
{
    components_.document().set_stage_graphs(
        std::move(solver), std::move(deformer));
    observed_document_graph_revision_ =
        components_.document().graph_revision();
    registry_ = std::move(registry);
    scene_inputs_.clear_computed_joints_device();
    scene_inputs_.clear_computed_locators_device();
    scene_inputs_.clear_computed_solver_context_device();
    stage_channels_.reset_to_builtins();
    stage_transaction_plan_.reset();
    stage_transaction_graph_revision_ = 0;
    components_.document().clear_input_mappings();
    observed_document_graph_revision_ =
        components_.document().graph_revision();
    pending_operations_.clear();
    ++graph_revision_;
    ++graph_edit_revision_;
    ++evaluation_revision_;
    pending_changes_ = {};
    mark_plan_invalidated();
    pose_snapshots_.clear();
    observed_topology_signature_ = hierarchy_signature();
    update_change_set();
}

void SceneGraphContext::reset_project_graphs()
{
    // Keep the runtime registry, but do not carry module metadata or any
    // user-authored graph content into the new project.
    orlgraph::GraphModule solver;
    solver.module_id = "orl.project.solver";

    orlgraph::GraphModule deformer;
    deformer.module_id = "orl.project.deformer";

    components_.document().set_stage_graphs(
        std::move(solver), std::move(deformer));
    components_.document().clear_input_mappings();
    observed_document_graph_revision_ =
        components_.document().graph_revision();
    pending_operations_.clear();
    ++graph_revision_;
    ++graph_edit_revision_;
    ++evaluation_revision_;
    pending_changes_ = {};
    mark_plan_invalidated();
    pose_snapshots_.clear();
    observed_topology_signature_ = hierarchy_signature();
    update_change_set();
    discard_pose_session();
}

void SceneGraphContext::ensure_stage_graphs()
{
    if (components_.document().has_stage_graphs()) {
        return;
    }
    components_.document().ensure_stage_graphs();
    observed_document_graph_revision_ =
        components_.document().graph_revision();
    ++graph_revision_;
    ++graph_edit_revision_;
    ++evaluation_revision_;
    mark_plan_invalidated();
}

void SceneGraphContext::sync_graph_revision()
{
    const auto document_revision =
        components_.document().graph_revision();
    if (document_revision == observed_document_graph_revision_) {
        return;
    }
    observed_document_graph_revision_ = document_revision;
    ++graph_revision_;
    ++graph_edit_revision_;
    ++evaluation_revision_;
    mark_plan_invalidated();
}

orlgraph::GraphModule& SceneGraphContext::stage_graph(
    orlgraph::GraphStage stage)
{
    if (stage == orlgraph::GraphStage::Solver) {
        ensure_stage_graphs();
        return solver_graph_;
    }
    return graph_;
}

const orlgraph::GraphModule& SceneGraphContext::stage_graph(
    orlgraph::GraphStage stage) const
{
    return stage == orlgraph::GraphStage::Solver
        ? solver_graph_ : graph_;
}

void SceneGraphContext::refresh_scene_inputs()
{
    refresh_scene_inputs_impl({}, true);
}

void SceneGraphContext::refresh_scene_inputs_preserving(
    const std::vector<ComponentId>& preserve_locators)
{
    refresh_scene_inputs_impl(preserve_locators, true);
}

void SceneGraphContext::synchronize_scene_inputs()
{
    synchronize_scene_input_values();
}

void SceneGraphContext::synchronize_scene_inputs_preserving(
    const std::vector<ComponentId>& preserve_locators)
{
    synchronize_scene_input_values_preserving(preserve_locators);
}

void SceneGraphContext::synchronize_scene_input_values()
{
    synchronize_scene_input_values_preserving({});
}

void SceneGraphContext::synchronize_scene_input_values_preserving(
    const std::vector<ComponentId>& preserve_locators)
{
    const auto& authored_document = components_.document();
    const bool layout_changed =
        synchronized_inventory_revision_
            != authored_document.inventory_revision()
        || synchronized_relation_revision_
            != authored_document.relation_revision()
        || synchronized_scene_revision_ != authored_document.scene().revision()
        || synchronized_coordinate_frame_revision_
            != coordinate_frame_revision_;
    if (layout_changed) {
        // A structural edit is outside the eval-mode posing contract. Keep a
        // safe compatibility path for integrations that mutate the document
        // directly, but do the expensive catalog rebuild only in that case.
        refresh_scene_inputs_impl(preserve_locators, false);
        return;
    }

    const bool authoring_changed =
        synchronized_authoring_input_revision_
            != authored_document.authoring_input_revision();
    const bool runtime_changed =
        synchronized_runtime_pose_revision_
            != authored_document.runtime_pose_revision();
    const bool scene_pose_changed =
        synchronized_scene_pose_revision_
            != authored_document.scene().pose_revision();
    if (!authoring_changed && !runtime_changed && !scene_pose_changed) {
        update_change_set();
        return;
    }

    std::vector<ComponentId> effective_preserve = preserve_locators;
    if (scene_inputs_.computed_locators_device().has_value()) {
        for (const ComponentId id :
             components_.rigging().packed_locator_ids())
        {
            if (std::find(
                    effective_preserve.begin(),
                    effective_preserve.end(), id)
                == effective_preserve.end())
            {
                effective_preserve.push_back(id);
            }
        }
    }
    std::string hierarchy_error;
    (void)apply_transform_hierarchy_preserving(
        effective_preserve, &hierarchy_error);

    // Consume the journal after the hierarchy base is current. This keeps
    // the dirty component set aligned with the value buffers while avoiding
    // the old full pose snapshot scan on every clean eval frame.
    update_change_set();

    std::vector<ComponentId> dirty_joints = pending_changes_.joints;
    std::vector<ComponentId> dirty_locators = pending_changes_.locators;
    std::vector<ComponentId> dirty_controllers = pending_changes_.controllers;
    bool values_refreshed = false;
    if (runtime_changed || (dirty_joints.empty()
            && dirty_locators.empty() && dirty_controllers.empty()
            && pending_changes_.scene_objects.empty()))
    {
        values_refreshed = scene_inputs_.refresh_pose_values();
    } else {
        // A hierarchy edit can change the world-space value of every
        // descendant locator. Locator-attached controllers resolve that
        // value too, so refresh those value sections together while keeping
        // the catalog descriptors and graph topology untouched.
        if (!dirty_joints.empty() || !dirty_locators.empty()) {
            dirty_locators = components_.rigging().packed_locator_ids();
            components_.for_each(
                [&dirty_controllers](const Component& component) {
                if (component.kind == ComponentKind::Controller) {
                    dirty_controllers.push_back(component.id);
                }
            });
        }
        const auto sort_component_ids =
            [](ComponentId left, ComponentId right) {
            return left.value < right.value;
        };
        std::sort(
            dirty_locators.begin(), dirty_locators.end(),
            sort_component_ids);
        dirty_locators.erase(
            std::unique(dirty_locators.begin(), dirty_locators.end()),
            dirty_locators.end());
        std::sort(
            dirty_controllers.begin(), dirty_controllers.end(),
            sort_component_ids);
        dirty_controllers.erase(
            std::unique(
                dirty_controllers.begin(), dirty_controllers.end()),
            dirty_controllers.end());
        values_refreshed = scene_inputs_.refresh_pose_values(
            dirty_joints, dirty_locators, dirty_controllers,
            pending_changes_.scene_objects);
    }
    if (!values_refreshed) {
        // The component ordering changed behind the revision gate or a
        // packed allocation failed. Rebuild once and retain the same
        // pending change set.
        refresh_scene_inputs_impl(preserve_locators, false);
        return;
    }

    synchronized_inventory_revision_ =
        authored_document.inventory_revision();
    synchronized_relation_revision_ =
        authored_document.relation_revision();
    synchronized_authoring_input_revision_ =
        authored_document.authoring_input_revision();
    synchronized_runtime_pose_revision_ =
        authored_document.runtime_pose_revision();
    synchronized_scene_revision_ = authored_document.scene().revision();
    synchronized_scene_pose_revision_ =
        authored_document.scene().pose_revision();
    synchronized_coordinate_frame_revision_ =
        coordinate_frame_revision_;
}

void SceneGraphContext::refresh_scene_inputs_impl(
    const std::vector<ComponentId>& preserve_locators,
    bool force_compatibility_scan)
{
    const auto& authored_document = components_.document();
    const bool needs_sync =
        force_compatibility_scan
        ||
        synchronized_inventory_revision_
            != authored_document.inventory_revision()
        || synchronized_relation_revision_
            != authored_document.relation_revision()
        || synchronized_authoring_input_revision_
            != authored_document.authoring_input_revision()
        || synchronized_runtime_pose_revision_
            != authored_document.runtime_pose_revision()
        || synchronized_scene_revision_ != authored_document.scene().revision()
        || synchronized_scene_pose_revision_
            != authored_document.scene().pose_revision()
        || synchronized_coordinate_frame_revision_
            != coordinate_frame_revision_;
    if (!needs_sync) {
        update_change_set();
        return;
    }

    if (force_compatibility_scan) {
        scene_inputs_.invalidate_value_cache();
    }
    std::vector<ComponentId> effective_preserve = preserve_locators;
    if (scene_inputs_.computed_locators_device().has_value()) {
        for (const ComponentId id :
             components_.rigging().packed_locator_ids())
        {
            if (std::find(
                    effective_preserve.begin(),
                    effective_preserve.end(), id)
                == effective_preserve.end())
            {
                effective_preserve.push_back(id);
            }
        }
    }
    std::string hierarchy_error;
    (void)apply_transform_hierarchy_preserving(
        effective_preserve, &hierarchy_error);
    const auto previous_revision = scene_inputs_.revision();
    scene_inputs_.refresh();
    if (scene_inputs_.revision() != previous_revision) {
        ++graph_revision_;
        mark_plan_invalidated();
    }
    synchronized_inventory_revision_ =
        authored_document.inventory_revision();
    synchronized_relation_revision_ =
        authored_document.relation_revision();
    synchronized_authoring_input_revision_ =
        authored_document.authoring_input_revision();
    synchronized_runtime_pose_revision_ =
        authored_document.runtime_pose_revision();
    synchronized_scene_revision_ = authored_document.scene().revision();
    synchronized_scene_pose_revision_ =
        authored_document.scene().pose_revision();
    synchronized_coordinate_frame_revision_ =
        coordinate_frame_revision_;
    update_change_set(force_compatibility_scan);
}

ChangeSet SceneGraphContext::take_change_set()
{
    ChangeSet result = pending_changes_;
    pending_changes_ = {};
    return result;
}

std::size_t SceneGraphContext::hierarchy_signature() const
{
    const auto ids = components_.rigging().packed_joint_ids();
    const auto joints = components_.rigging().packed_joints();
    std::size_t signature = ids.size()
        ^ std::hash<std::uint32_t>{}(
            components_.document().coordinate_frame().flag)
        ^ std::hash<std::uint64_t>{}(coordinate_frame_revision_);
    for (std::size_t index = 0;
         index < ids.size() && index < joints.size();
         ++index)
    {
        signature ^= std::hash<std::uint64_t>{}(ids[index].value)
            + static_cast<std::size_t>(0x9e3779b9)
            + (signature << 6)
            + (signature >> 2);
        signature ^= std::hash<std::int64_t>{}(joints[index].parent)
            + static_cast<std::size_t>(0x9e3779b9)
            + (signature << 6)
            + (signature >> 2);
    }
    signature ^= std::hash<std::uint64_t>{}(
            components_.rigging().relation_revision())
        + static_cast<std::size_t>(0x9e3779b9)
        + (signature << 6) + (signature >> 2);
    for (const auto& relation : components_.rigging().transform_parents()) {
        signature ^= std::hash<std::uint64_t>{}(relation.child.value)
            + (signature << 6) + (signature >> 2);
        signature ^= std::hash<std::uint64_t>{}(relation.parent.value)
            + (signature << 6) + (signature >> 2);
        signature ^= std::hash<int>{}(
                static_cast<int>(relation.parent_kind))
            + (signature << 6) + (signature >> 2);
        signature ^= std::hash<bool>{}(relation.inherit_translation)
            + (signature << 6) + (signature >> 2);
        signature ^= std::hash<bool>{}(relation.inherit_rotation)
            + (signature << 6) + (signature >> 2);
        signature ^= std::hash<bool>{}(relation.inherit_scale)
            + (signature << 6) + (signature >> 2);
        signature ^= std::hash<bool>{}(relation.enabled)
            + (signature << 6) + (signature >> 2);
        // local_offset is pose data. It is read from the store when the
        // hierarchy evaluates, so a posing edit must not invalidate the plan.
    }
    for (const ComponentId id : components_.rigging().packed_locator_ids()) {
        signature ^= std::hash<std::uint64_t>{}(id.value)
            + static_cast<std::size_t>(0x9e3779b9)
            + (signature << 6) + (signature >> 2);
    }
    const auto& scene_model = components_.document().scene();
    signature ^= std::hash<std::uint64_t>{}(scene_model.revision())
        + static_cast<std::size_t>(0x9e3779b9)
        + (signature << 6) + (signature >> 2);
    signature ^= std::hash<std::uint64_t>{}(scene_model.relation_revision())
        + static_cast<std::size_t>(0x9e3779b9)
        + (signature << 6) + (signature >> 2);
    for (const auto& object : scene_model.objects()) {
        signature ^= std::hash<std::uint64_t>{}(object.id)
            + static_cast<std::size_t>(0x9e3779b9)
            + (signature << 6) + (signature >> 2);
        signature ^= std::hash<std::string>{}(object.name)
            + static_cast<std::size_t>(0x9e3779b9)
            + (signature << 6) + (signature >> 2);
    }
    for (const auto& relation : scene_model.object_parents()) {
        signature ^= std::hash<std::uint64_t>{}(relation.child)
            + (signature << 6) + (signature >> 2);
        signature ^= std::hash<std::uint64_t>{}(relation.parent_id)
            + (signature << 6) + (signature >> 2);
        signature ^= std::hash<int>{}(
                static_cast<int>(relation.parent_kind))
            + (signature << 6) + (signature >> 2);
        signature ^= std::hash<bool>{}(relation.inherit_translation)
            + (signature << 6) + (signature >> 2);
        signature ^= std::hash<bool>{}(relation.inherit_rotation)
            + (signature << 6) + (signature >> 2);
        signature ^= std::hash<bool>{}(relation.inherit_scale)
            + (signature << 6) + (signature >> 2);
        signature ^= std::hash<bool>{}(relation.enabled)
            + (signature << 6) + (signature >> 2);
    }
    return signature;
}

std::size_t SceneGraphContext::evaluation_signature(
    orlgraph::GraphStage stage) const
{
    const auto& graph = stage_graph(stage);
    std::size_t signature = hierarchy_signature()
        ^ (static_cast<std::size_t>(stage) << 24);
    signature ^= std::hash<std::string>{}(graph.module_id)
        + static_cast<std::size_t>(0x9e3779b9)
        + (signature << 6) + (signature >> 2);
    for (const auto& [id, node] : graph.nodes()) {
        signature ^= std::hash<std::string>{}(id.value)
            + std::hash<std::string>{}(node.definition.value)
            + (signature << 6) + (signature >> 2);
        if (node.execution_order.has_value()) {
            signature ^= std::hash<std::int64_t>{}(
                    *node.execution_order)
                + (signature << 6) + (signature >> 2);
        }
        for (const auto& [name, value] : node.parameter_values) {
            signature ^= std::hash<std::string>{}(name)
                + (signature << 6) + (signature >> 2);
            if (const auto* text = std::get_if<std::string>(&value.value)) {
                signature ^= std::hash<std::string>{}(*text)
                    + (signature << 6) + (signature >> 2);
            } else if (const auto* integer =
                           std::get_if<std::int64_t>(&value.value))
            {
                signature ^= std::hash<std::int64_t>{}(*integer)
                    + (signature << 6) + (signature >> 2);
            } else if (const auto* floating =
                           std::get_if<double>(&value.value))
            {
                signature ^= std::hash<double>{}(*floating)
                    + (signature << 6) + (signature >> 2);
            } else if (const auto* boolean =
                           std::get_if<bool>(&value.value))
            {
                signature ^= std::hash<bool>{}(*boolean)
                    + (signature << 6) + (signature >> 2);
            } else if (const auto* floats =
                           std::get_if<std::vector<double>>(&value.value))
            {
                for (const double lane : *floats) {
                    signature ^= std::hash<double>{}(lane)
                        + (signature << 6) + (signature >> 2);
                }
            } else if (const auto* integers =
                           std::get_if<std::vector<std::int64_t>>(
                               &value.value))
            {
                for (const std::int64_t lane : *integers) {
                    signature ^= std::hash<std::int64_t>{}(lane)
                        + (signature << 6) + (signature >> 2);
                }
            }
        }
    }
    for (const auto& connection : graph.connections()) {
        signature ^= std::hash<std::string>{}(
                connection.source.owner.value
                + connection.source.port.value
                + connection.destination.owner.value
                + connection.destination.port.value
                + (connection.sequence ? ":sequence" : ":data"))
            + (signature << 6) + (signature >> 2);
    }
    return signature;
}

void SceneGraphContext::invalidate_evaluation_plan()
{
    std::atomic_store(&compiled_evaluation_plan_,
        std::shared_ptr<const orlrig::EvaluationPlan>{});
    compiled_evaluation_signature_ = 0;
    compiled_transform_hierarchy_plan_.reset();
    compiled_transform_hierarchy_signature_ = 0;
    compiled_mixed_transform_hierarchy_plan_.reset();
    compiled_mixed_transform_hierarchy_signature_ = 0;
    evaluation_plan_status_ = orlrig::EvaluationPlanStatus::Success;
    evaluation_order_conflicts_.clear();
}

void SceneGraphContext::mark_plan_invalidated()
{
    invalidate_evaluation_plan();
    ++topology_revision_;
    pending_changes_.topology_revision = topology_revision_;
    pending_changes_.plan_invalidated = true;
    pending_changes_.full_evaluation = true;
    pending_changes_.generation = ++change_generation_;
}

namespace
{

template <typename T>
void hash_value(std::size_t* result, T value)
{
    const auto bits = std::hash<T>{}(value);
    *result ^= bits + static_cast<std::size_t>(0x9e3779b9)
        + (*result << 6) + (*result >> 2);
}

void hash_matrix(std::size_t* result, const glm::mat4& matrix)
{
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 4; ++row) {
            hash_value(result, matrix[column][row]);
        }
    }
}

bool same_matrix(const glm::mat4& left, const glm::mat4& right)
{
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 4; ++row) {
            if (left[column][row] != right[column][row]) {
                return false;
            }
        }
    }
    return true;
}

} // namespace

std::map<std::uint64_t, std::size_t>
SceneGraphContext::capture_pose_snapshot() const
{
    std::map<std::uint64_t, std::size_t> current;
    components_.rigging().for_each([&](const orlrig::Component& component) {
        std::size_t value = 0;
        if (component.kind == ComponentKind::Joint) {
            const auto* joint = components_.rigging().joint(component.id);
            if (joint == nullptr) {
                return;
            }
            hash_value(&value, joint->parent);
            for (int index = 0; index < 4; ++index) {
                hash_value(&value, joint->translation[index]);
                hash_value(&value, joint->rotation[index]);
                hash_value(&value, joint->scale[index]);
            }
        } else if (component.kind == ComponentKind::Controller) {
            const auto* controller =
                components_.rigging().controller(component.id);
            if (controller == nullptr) {
                return;
            }
            hash_matrix(&value, controller->xform);
            hash_matrix(&value, controller->input_xform);
        } else if (component.kind == ComponentKind::Locator) {
            const auto* locator = components_.rigging().locator(component.id);
            if (locator == nullptr) {
                return;
            }
            hash_matrix(&value, locator->xform);
        } else {
            return;
        }
        current.emplace(component.id.value, value);
    });
    return current;
}

void SceneGraphContext::update_change_set(bool force_compatibility_scan)
{
    auto& authored_document = components_.document();
    const auto journal = authored_document.take_change_journal();
    const auto inventory_revision =
        authored_document.inventory_revision();
    const auto relation_revision =
        authored_document.relation_revision();
    const auto& scene_model = authored_document.scene();
    const auto scene_revision = scene_model.revision();
    const auto scene_relation_revision = scene_model.relation_revision();
    const auto scene_pose_revision = scene_model.pose_revision();
    const bool structural_change =
        (observed_inventory_revision_ != 0
            && observed_inventory_revision_ != inventory_revision)
        || (observed_relation_revision_ != 0
            && observed_relation_revision_ != relation_revision)
        || (observed_scene_revision_ != 0
            && observed_scene_revision_ != scene_revision)
        || (observed_scene_relation_revision_ != 0
            && observed_scene_relation_revision_
                != scene_relation_revision)
        || journal.inventory_changed || journal.relations_changed;
    observed_inventory_revision_ = inventory_revision;
    observed_relation_revision_ = relation_revision;
    observed_scene_revision_ = scene_revision;
    observed_scene_relation_revision_ = scene_relation_revision;

    const bool scene_pose_changed =
        observed_scene_pose_revision_ != 0
        && observed_scene_pose_revision_ != scene_pose_revision;
    observed_scene_pose_revision_ = scene_pose_revision;

    if (structural_change) {
        mark_plan_invalidated();
        observed_topology_signature_ = hierarchy_signature();
    } else if (observed_topology_signature_ == 0) {
        observed_topology_signature_ = hierarchy_signature();
    }

    if (observed_scene_input_revision_ != scene_inputs_.revision()) {
        observed_scene_input_revision_ = scene_inputs_.revision();
        mark_plan_invalidated();
    }

    const auto append_unique = [](std::vector<ComponentId>& destination,
                                   const std::vector<ComponentId>& source) {
        for (const ComponentId id : source) {
            if (std::find(destination.begin(), destination.end(), id)
                == destination.end())
            {
                destination.push_back(id);
            }
        }
    };
    append_unique(pending_changes_.joints, journal.joints);
    append_unique(pending_changes_.controllers, journal.controllers);
    append_unique(pending_changes_.locators, journal.locators);
    bool scene_object_pose_changed = false;
    if (structural_change) {
        for (const auto& object : scene_model.objects()) {
            if (std::find(
                    pending_changes_.scene_objects.begin(),
                    pending_changes_.scene_objects.end(), object.id)
                == pending_changes_.scene_objects.end())
            {
                pending_changes_.scene_objects.push_back(object.id);
            }
            scene_object_pose_changed = true;
        }
    } else if (scene_pose_changed) {
        for (const auto& object : scene_model.objects()) {
            const auto previous =
                scene_object_pose_snapshots_.find(object.id);
            if (previous == scene_object_pose_snapshots_.end()
                || !same_matrix(previous->second, object.evaluated_model))
            {
                scene_object_pose_changed = true;
                if (std::find(
                        pending_changes_.scene_objects.begin(),
                        pending_changes_.scene_objects.end(), object.id)
                    == pending_changes_.scene_objects.end())
                {
                    pending_changes_.scene_objects.push_back(object.id);
                }
            }
        }
    }

    const auto document_revision = authored_document.revision();
    const auto runtime_pose_revision =
        authored_document.runtime_pose_revision();
    const bool runtime_only_change =
        observed_runtime_pose_revision_ != 0
        && observed_runtime_pose_revision_ != runtime_pose_revision
        && journal.empty();
    const bool needs_compatibility_scan =
        force_compatibility_scan
        || (observed_document_revision_ != 0
            && observed_document_revision_ != document_revision
            && journal.empty() && !runtime_only_change);

    bool compatibility_pose_changed = false;
    if (needs_compatibility_scan) {
        const auto current = capture_pose_snapshot();
        for (const auto& [component_value, value] : current) {
            const ComponentId id{component_value};
            const auto previous = pose_snapshots_.find(id.value);
            if (previous == pose_snapshots_.end()
                || previous->second == value)
            {
                continue;
            }
            const auto* component = components_.rigging().find(id);
            if (component == nullptr) {
                continue;
            }
            if (component->kind == ComponentKind::Joint) {
                append_unique(pending_changes_.joints, {id});
                compatibility_pose_changed = true;
            } else if (component->kind == ComponentKind::Controller) {
                append_unique(pending_changes_.controllers, {id});
                compatibility_pose_changed = true;
            } else if (component->kind == ComponentKind::Locator) {
                append_unique(pending_changes_.locators, {id});
                compatibility_pose_changed = true;
            }
        }
        if (current.size() != pose_snapshots_.size()) {
            mark_plan_invalidated();
        }
        pose_snapshots_ = current;
    } else if (structural_change || !journal.empty()
        || pose_snapshots_.empty())
    {
        // Keep the compatibility baseline current, but do not hash the
        // complete scene on clean evaluation frames.
        pose_snapshots_ = capture_pose_snapshot();
    }
    if (structural_change || scene_pose_changed
        || scene_object_pose_snapshots_.empty())
    {
        scene_object_pose_snapshots_.clear();
        for (const auto& object : scene_model.objects()) {
            scene_object_pose_snapshots_.emplace(
                object.id, object.evaluated_model);
        }
    }

    const bool authored_pose_change = !journal.joints.empty()
        || !journal.controllers.empty() || !journal.locators.empty()
        || compatibility_pose_changed || scene_object_pose_changed;
    if (authored_pose_change)
    {
        ++pose_revision_;
        pending_changes_.pose_revision = pose_revision_;
        pending_changes_.generation = ++change_generation_;
    }
    observed_document_revision_ = document_revision;
    observed_authoring_input_revision_ =
        authored_document.authoring_input_revision();
    observed_runtime_pose_revision_ = runtime_pose_revision;
    pending_changes_.topology_revision = topology_revision_;
}

void SceneGraphContext::acknowledge_pose_changes()
{
    pose_snapshots_ = capture_pose_snapshot();
    scene_object_pose_snapshots_.clear();
    for (const auto& object :
         components_.document().scene().objects())
    {
        scene_object_pose_snapshots_.emplace(
            object.id, object.evaluated_model);
    }
    // Solver writeback updates the neutral scene after the synchronization
    // pass that prepared the current frame. Advance the observed revisions
    // here so the next clean eval tick does not reinterpret our own
    // writeback as a fresh external pose edit.
    const auto& document = components_.document();
    synchronized_scene_revision_ = document.scene().revision();
    synchronized_scene_pose_revision_ =
        document.scene().pose_revision();
    observed_scene_revision_ = synchronized_scene_revision_;
    observed_scene_relation_revision_ =
        document.scene().relation_revision();
    observed_scene_pose_revision_ = synchronized_scene_pose_revision_;
    synchronized_runtime_pose_revision_ =
        document.runtime_pose_revision();
    synchronized_authoring_input_revision_ =
        document.authoring_input_revision();
    observed_runtime_pose_revision_ =
        synchronized_runtime_pose_revision_;
    observed_authoring_input_revision_ =
        synchronized_authoring_input_revision_;
}

void SceneGraphContext::begin_pose_session()
{
    if (pose_blueprint_.has_value()) {
        return;
    }
    PoseBlueprint blueprint;
    components_.for_each([&](const Component& component) {
        if (component.kind == ComponentKind::Joint) {
            const auto* joint = components_.joint(component.id);
            if (joint == nullptr) {
                return;
            }
            blueprint.joints.push_back(
                PoseBlueprint::JointChannel{component.id, *joint});
        } else if (component.kind == ComponentKind::Locator) {
            const auto* locator = components_.locator(component.id);
            if (locator == nullptr) {
                return;
            }
            blueprint.locators.push_back(
                PoseBlueprint::LocatorChannel{component.id, locator->xform});
        } else if (component.kind == ComponentKind::Controller) {
            const auto* controller = components_.controller(component.id);
            if (controller == nullptr) {
                return;
            }
            PoseBlueprint::ControllerChannel channel;
            channel.id = component.id;
            channel.input_xform = controller->input_xform;
            if (const auto* attachment =
                    components_.controller_attachment(component.id))
            {
                channel.has_attachment = true;
                channel.input_drives_target = attachment->input_drives_target;
            }
            blueprint.controllers.push_back(channel);
        }
    });
    blueprint.parents = components_.rigging().transform_parents();
    pose_blueprint_ = std::move(blueprint);
}

void SceneGraphContext::end_pose_session()
{
    if (!pose_blueprint_.has_value()) {
        return;
    }
    const PoseBlueprint blueprint = std::move(*pose_blueprint_);
    pose_blueprint_.reset();

    for (const auto& channel : blueprint.joints) {
        auto* joint = components_.joint(channel.id);
        if (joint == nullptr) {
            continue;
        }
        const auto parent = joint->parent;
        const auto selected = joint->selected;
        *joint = channel.value;
        joint->parent = parent;
        joint->selected = selected;
    }
    const auto blueprint_parent = [&blueprint](ComponentId child) {
        for (const auto& relation : blueprint.parents) {
            if (relation.child == child) {
                return true;
            }
        }
        return false;
    };
    const auto current_parents = components_.rigging().transform_parents();
    for (const auto& relation : current_parents) {
        if (!blueprint_parent(relation.child)) {
            (void)components_.rigging().clear_transform_parent(relation.child);
        }
    }
    for (const auto& relation : blueprint.parents) {
        (void)components_.rigging().set_transform_parent(relation);
    }
    for (const auto& channel : blueprint.locators) {
        auto* locator = components_.locator(channel.id);
        if (locator == nullptr) {
            continue;
        }
        locator->xform = channel.xform;
    }
    for (const auto& channel : blueprint.controllers) {
        auto* controller = components_.controller(channel.id);
        if (controller != nullptr) {
            controller->input_xform = channel.input_xform;
        }
        if (!channel.has_attachment) {
            continue;
        }
        if (auto* attachment = components_.controller_attachment(channel.id)) {
            attachment->input_drives_target = channel.input_drives_target;
        }
    }
    refresh_scene_inputs();
}

void SceneGraphContext::discard_pose_session()
{
    pose_blueprint_.reset();
}

bool SceneGraphContext::ensure_evaluation_plan(
    orlgraph::GraphStage stage, std::string* error)
{
    if (!ensure_hierarchy_plan(error)) {
        return false;
    }
    if (!ensure_mixed_transform_hierarchy_plan(error)) {
        return false;
    }
    const auto signature = evaluation_signature(stage);
    if (compiled_evaluation_plan_ != nullptr
        && compiled_evaluation_signature_ == signature)
    {
        return true;
    }
    const auto result = orlrig::compile_evaluation_plan(
        stage_graph(stage), registry_, components_.rigging(),
        *compiled_hierarchy_plan,
        compiled_transform_hierarchy_plan_
            ? &*compiled_transform_hierarchy_plan_ : nullptr,
        compiled_mixed_transform_hierarchy_plan_
            ? &*compiled_mixed_transform_hierarchy_plan_ : nullptr,
        [&] {
            std::map<std::string, std::uint64_t> objects;
            for (const auto& object : document().scene().objects()) {
                objects.emplace(object.name, object.id);
            }
            return objects;
        }());
    if (!result.plan.has_value() || !result.errors.empty()
        || !result.order_conflicts.empty()) {
        std::atomic_store(&compiled_evaluation_plan_,
            std::shared_ptr<const orlrig::EvaluationPlan>{});
        compiled_evaluation_signature_ = 0;
        evaluation_plan_status_ = result.status;
        evaluation_order_conflicts_ = result.order_conflicts;
        std::string message = result.plan.has_value()
            ? "Evaluation plan contains invalid regions"
            : "Evaluation plan compilation failed";
        for (const auto& detail : result.errors) {
            message += ": " + detail;
        }
        for (const auto& conflict : result.order_conflicts) {
            message += ": unresolved "
                + conflict.destination_kind + " '"
                + conflict.destination_name + "' writers";
            for (std::size_t index = 0;
                 index < conflict.writers.size(); ++index)
            {
                const auto& writer = index < conflict.writer_names.size()
                    ? conflict.writer_names[index]
                    : conflict.writers[index].value;
                message += " '" + writer + "'";
            }
        }
        return set_error(error, std::move(message));
    }
    auto plan = std::make_shared<const orlrig::EvaluationPlan>(
        std::move(*result.plan));
    std::atomic_store(&compiled_evaluation_plan_, std::move(plan));
    compiled_evaluation_signature_ = signature;
    evaluation_plan_status_ = orlrig::EvaluationPlanStatus::Success;
    evaluation_order_conflicts_.clear();
    return true;
}

std::shared_ptr<const orlrig::EvaluationPlan>
SceneGraphContext::evaluation_plan() const
{
    return std::atomic_load(&compiled_evaluation_plan_);
}

bool SceneGraphContext::locator_is_evaluation_destination(
    ComponentId id) const
{
    const auto plan = evaluation_plan();
    if (plan == nullptr) {
        return false;
    }
    for (const auto& region : plan->regions) {
        if (std::find(
                region.write_locators.begin(),
                region.write_locators.end(), id)
            != region.write_locators.end())
        {
            return true;
        }
    }
    return false;
}

bool SceneGraphContext::ensure_hierarchy_plan(std::string* error)
{
    const auto signature = hierarchy_signature();
    if (compiled_hierarchy_plan.has_value()
        && compiled_hierarchy_signature == signature)
    {
        return ensure_transform_hierarchy_plan(error);
    }
    if (compiled_hierarchy_plan.has_value()) {
        mark_plan_invalidated();
    }

    orlrig::HierarchyCompileOptions options;
    options.topology_revision = topology_revision_;
    const auto result = orlrig::compile_hierarchy_plan(
        components_.rigging(), options);
    if (!result) {
        compiled_hierarchy_plan.reset();
        compiled_hierarchy_signature = 0;
        hierarchy_context_ = {};
        hierarchy_data_.clear();
        std::string message = "Hierarchy compilation failed";
        for (const auto& detail : result.errors) {
            message += ": " + detail;
        }
        return set_error(error, std::move(message));
    }

    compiled_hierarchy_plan = result.plan;
    const auto packed = orlrig::pack_hierarchy_plan(*compiled_hierarchy_plan);
    hierarchy_context_ = packed.context;
    if (!hierarchy_data_.resize(packed.data.size())) {
        compiled_hierarchy_plan.reset();
        compiled_hierarchy_signature = 0;
        hierarchy_context_ = {};
        hierarchy_data_.clear();
        return set_error(error,
            "Failed to allocate packed hierarchy data buffer");
    }
    for (std::size_t index = 0; index < packed.data.size(); ++index) {
        if (!hierarchy_data_.write(index, packed.data[index])) {
            compiled_hierarchy_plan.reset();
            compiled_hierarchy_signature = 0;
            hierarchy_context_ = {};
            hierarchy_data_.clear();
            return set_error(error,
                "Failed to populate packed hierarchy data buffer");
        }
    }
    compiled_hierarchy_signature = signature;
    return ensure_transform_hierarchy_plan(error);
}

bool SceneGraphContext::ensure_transform_hierarchy_plan(
    std::string* error)
{
    if (!compiled_hierarchy_plan.has_value()) {
        return set_error(error,
            "Joint hierarchy must be compiled before transform hierarchy");
    }
    const auto signature = hierarchy_signature();
    if (compiled_transform_hierarchy_plan_.has_value()
        && compiled_transform_hierarchy_signature_ == signature)
    {
        return true;
    }
    const auto result = orlrig::compile_transform_hierarchy_plan(
        components_.rigging(), *compiled_hierarchy_plan);
    if (!result) {
        compiled_transform_hierarchy_plan_.reset();
        compiled_transform_hierarchy_signature_ = 0;
        std::string message = "Transform hierarchy compilation failed";
        for (const auto& detail : result.errors) {
            message += ": " + detail;
        }
        return set_error(error, std::move(message));
    }
    compiled_transform_hierarchy_plan_ = result.plan;
    compiled_transform_hierarchy_signature_ = signature;
    return true;
}

bool SceneGraphContext::ensure_mixed_transform_hierarchy_plan(
    std::string* error)
{
    if (!compiled_hierarchy_plan.has_value()
        && !ensure_hierarchy_plan(error))
    {
        return false;
    }
    const auto signature = hierarchy_signature();
    if (compiled_mixed_transform_hierarchy_plan_.has_value()
        && compiled_mixed_transform_hierarchy_signature_ == signature)
    {
        return true;
    }

    std::vector<orlrig::MixedTransformNodeSpec> specs;
    const auto joint_ids = components_.rigging().packed_joint_ids();
    const auto joints = components_.rigging().packed_joints();
    specs.reserve(
        joint_ids.size()
        + components_.rigging().packed_locator_ids().size()
        + components_.document().scene().objects().size());

    for (std::size_t index = 0;
         index < joint_ids.size() && index < joints.size();
         ++index)
    {
        orlrig::MixedTransformNodeSpec spec;
        spec.key = {
            orlrig::TransformNodeKind::Joint, joint_ids[index].value};
        if (joints[index].parent >= 0
            && static_cast<std::size_t>(joints[index].parent)
                < joint_ids.size())
        {
            spec.parent = orlrig::TransformNodeKey{
                orlrig::TransformNodeKind::Joint,
                joint_ids[static_cast<std::size_t>(
                    joints[index].parent)].value};
        }
        specs.push_back(spec);
    }

    const auto locator_ids = components_.rigging().packed_locator_ids();
    for (const ComponentId id : locator_ids) {
        orlrig::MixedTransformNodeSpec spec;
        spec.key = {orlrig::TransformNodeKind::Locator, id.value};
        if (const auto* relation =
                components_.rigging().transform_parent(id);
            relation != nullptr && relation->enabled
                && relation->parent_kind != orlrig::TransformParentKind::World)
        {
            spec.local_offset = relation->local_offset;
            spec.inherit_translation = relation->inherit_translation;
            spec.inherit_rotation = relation->inherit_rotation;
            spec.inherit_scale = relation->inherit_scale;
            spec.parent = orlrig::TransformNodeKey{
                relation->parent_kind == orlrig::TransformParentKind::Joint
                    ? orlrig::TransformNodeKind::Joint
                    : orlrig::TransformNodeKind::Locator,
                relation->parent.value};
        }
        specs.push_back(spec);
    }

    const auto& scene_model = components_.document().scene();
    for (const auto& object : scene_model.objects()) {
        orlrig::MixedTransformNodeSpec spec;
        spec.key = {
            orlrig::TransformNodeKind::SceneObject, object.id};
        if (const auto* relation = scene_model.object_parent(object.id);
            relation != nullptr && relation->enabled
                && relation->parent_kind
                    != viewer_core::SceneObjectParentKind::World)
        {
            spec.local_offset = relation->local_offset;
            spec.inherit_translation = relation->inherit_translation;
            spec.inherit_rotation = relation->inherit_rotation;
            spec.inherit_scale = relation->inherit_scale;
            orlrig::TransformNodeKind parent_kind =
                orlrig::TransformNodeKind::SceneObject;
            if (relation->parent_kind
                == viewer_core::SceneObjectParentKind::Joint)
            {
                parent_kind = orlrig::TransformNodeKind::Joint;
            } else if (relation->parent_kind
                == viewer_core::SceneObjectParentKind::Locator)
            {
                parent_kind = orlrig::TransformNodeKind::Locator;
            }
            spec.parent = orlrig::TransformNodeKey{
                parent_kind, relation->parent_id};
        }
        specs.push_back(spec);
    }

    const auto result =
        orlrig::compile_mixed_transform_hierarchy_plan(
            std::move(specs), topology_revision_,
            scene_model.relation_revision()
                ^ components_.rigging().relation_revision());
    if (!result) {
        compiled_mixed_transform_hierarchy_plan_.reset();
        compiled_mixed_transform_hierarchy_signature_ = 0;
        std::string message = "Mixed transform hierarchy compilation failed";
        for (const auto& detail : result.errors) {
            message += ": " + detail;
        }
        return set_error(error, std::move(message));
    }
    compiled_mixed_transform_hierarchy_plan_ = result.plan;
    compiled_mixed_transform_hierarchy_signature_ = signature;
    return true;
}

bool SceneGraphContext::apply_transform_hierarchy(std::string* error)
{
    return apply_transform_hierarchy_preserving({}, error);
}

bool SceneGraphContext::apply_transform_hierarchy_preserving(
    const std::vector<ComponentId>& preserve_locators,
    std::string* error)
{
    if (!ensure_mixed_transform_hierarchy_plan(error)
        || !compiled_mixed_transform_hierarchy_plan_.has_value())
    {
        return false;
    }
    const auto& plan = *compiled_mixed_transform_hierarchy_plan_;
    std::vector<glm::mat4> local_matrices(
        plan.nodes.size(), glm::mat4{1.0f});
    std::vector<orlrig::TransformNodeKey> preserve_keys;
    preserve_keys.reserve(preserve_locators.size());
    for (const ComponentId id : preserve_locators) {
        preserve_keys.push_back({
            orlrig::TransformNodeKind::Locator, id.value});
    }
    auto& scene_model = components_.document().scene();
    for (std::size_t index = 0; index < plan.nodes.size(); ++index) {
        const auto& node = plan.nodes[index];
        switch (node.key.kind) {
        case orlrig::TransformNodeKind::Joint: {
            const auto* joint = components_.rigging().joint(
                ComponentId{node.key.value});
            if (joint == nullptr) {
                return set_error(error,
                    "Mixed transform joint input is unavailable");
            }
            local_matrices[index] = orlrig::joint_local_matrix(*joint);
            break;
        }
        case orlrig::TransformNodeKind::Locator: {
            const ComponentId id{node.key.value};
            const auto* locator = components_.rigging().locator(id);
            if (locator == nullptr) {
                return set_error(error,
                    "Mixed transform locator input is unavailable");
            }
            const auto* relation =
                components_.rigging().transform_parent(id);
            const bool parented = relation != nullptr && relation->enabled
                && relation->parent_kind
                    != orlrig::TransformParentKind::World;
            local_matrices[index] = parented
                ? glm::mat4{1.0f} : locator->xform;
            break;
        }
        case orlrig::TransformNodeKind::SceneObject: {
            const auto* object = scene_model.find_object(node.key.value);
            if (object == nullptr) {
                return set_error(error,
                    "Mixed transform scene-object input is unavailable");
            }
            local_matrices[index] = object->model;
            break;
        }
        }
    }

    std::vector<glm::mat4> world_matrices;
    if (!orlrig::evaluate_mixed_transform_hierarchy(
            plan, local_matrices, preserve_keys,
            &world_matrices, error))
    {
        return false;
    }
    for (std::size_t index = 0; index < plan.nodes.size(); ++index) {
        const auto& node = plan.nodes[index];
        const bool preserved = std::find(
            preserve_keys.begin(), preserve_keys.end(), node.key)
            != preserve_keys.end();
        if (preserved) {
            continue;
        }
        switch (node.key.kind) {
        case orlrig::TransformNodeKind::Joint:
            break;
        case orlrig::TransformNodeKind::Locator:
            if (auto* locator = components_.rigging().locator(
                    ComponentId{node.key.value});
                locator != nullptr)
            {
                locator->xform = world_matrices[index];
            }
            break;
        case orlrig::TransformNodeKind::SceneObject: {
            const auto object_id =
                static_cast<viewer_core::SceneObjectId>(node.key.value);
            auto* object = scene_model.find_object(object_id);
            if (object == nullptr
                || !components_.document().scene().set_object_evaluated_model(
                    object_id, world_matrices[index]))
            {
                return set_error(error,
                    "Mixed transform scene-object writeback failed");
            }
            if (auto* render_object = scene_.find_object(object->name);
                render_object != nullptr)
            {
                render_object->model = world_matrices[index];
            }
            break;
        }
        }
    }
    return true;
}

bool SceneGraphContext::ensure_stage_transaction_plan(std::string* error)
{
    if (stage_transaction_plan_.has_value()
        && stage_transaction_graph_revision_ == graph_revision_)
    {
        return true;
    }
    if (components_.document().has_stage_graphs()
        && !stage_channels_.register_graph_outputs(
            solver_graph_, error))
    {
        return false;
    }
    const auto compiled = orlrig::compile_stage_transaction(
        graph_, registry_, &stage_channels_);
    if (!compiled) {
        return set_error(error,
            compiled.errors.empty()
                ? "Unable to compile solver-deformer stage transaction"
                : compiled.errors.front());
    }
    stage_transaction_plan_ = std::move(*compiled.plan);
    stage_transaction_graph_revision_ = graph_revision_;
    return true;
}

bool SceneGraphContext::publish_solver_output(
    const exec::GraphOutputValue& output,
    std::string* error)
{
    const auto key = !output.descriptor.binding.empty()
        ? output.descriptor.binding
        : (!output.descriptor.semantic.empty()
            ? output.descriptor.semantic
            : output.descriptor.id.value);
    const auto* state =
        stage_channels_.find_by_binding_or_semantic(key);
    if (state == nullptr) {
        return set_error(error,
            "Solver output has no registered stage channel: " + key);
    }

    orlrig::StageChannelPublish publish;
    publish.host_buffer = output.buffer;
    publish.device_view = output.device_view;
    publish.int_value = output.int_value;
    publish.float_value = output.float_value;
    publish.element_count = output.buffer == nullptr
        ? ((output.int_value.has_value() || output.float_value.has_value())
            ? 1 : 0)
        : output.buffer->count();
    return stage_channels_.publish(
        state->descriptor.id, std::move(publish), error);
}

void SceneGraphContext::set_computed_joints_device(
    std::optional<exec::DeviceBufferView> view,
    std::size_t element_count)
{
    scene_inputs_.set_computed_joints_device(view, element_count);
    orlrig::StageChannelPublish publish;
    publish.device_view = std::move(view);
    publish.host_buffer = &scene_inputs_.computed_joints_buffer();
    publish.element_count = element_count == 0
        ? scene_inputs_.computed_joints_buffer().count()
        : element_count;
    stage_channels_.publish(
        orlgraph::StableId{std::string{orlrig::kComputedJointsBinding}},
        std::move(publish));
}

void SceneGraphContext::clear_computed_joints_device()
{
    scene_inputs_.clear_computed_joints_device();
    stage_channels_.clear(
        orlgraph::StableId{std::string{orlrig::kComputedJointsBinding}});
}

std::optional<exec::DeviceBufferView>
SceneGraphContext::computed_joints_device() const
{
    if (const auto view = stage_channels_.device_view(
            orlgraph::StableId{std::string{orlrig::kComputedJointsBinding}});
        view.has_value())
    {
        return view;
    }
    return scene_inputs_.computed_joints_device();
}

std::size_t SceneGraphContext::computed_joints_device_count() const
{
    const auto count = stage_channels_.element_count(
        orlgraph::StableId{std::string{orlrig::kComputedJointsBinding}});
    if (count != 0) {
        return count;
    }
    return scene_inputs_.computed_joints_device_count();
}

void SceneGraphContext::set_computed_locators_device(
    std::optional<exec::DeviceBufferView> view,
    std::size_t element_count)
{
    scene_inputs_.set_computed_locators_device(view, element_count);
    orlrig::StageChannelPublish publish;
    publish.device_view = std::move(view);
    publish.element_count = element_count;
    stage_channels_.publish(
        orlgraph::StableId{"stage.rig.computed_locators"},
        std::move(publish));
}

void SceneGraphContext::clear_computed_locators_device()
{
    scene_inputs_.clear_computed_locators_device();
    stage_channels_.clear(
        orlgraph::StableId{"stage.rig.computed_locators"});
}

std::optional<exec::DeviceBufferView>
SceneGraphContext::computed_locators_device() const
{
    if (const auto view = stage_channels_.device_view(
            orlgraph::StableId{"stage.rig.computed_locators"});
        view.has_value())
    {
        return view;
    }
    return scene_inputs_.computed_locators_device();
}

std::size_t SceneGraphContext::computed_locators_device_count() const
{
    const auto count = stage_channels_.element_count(
        orlgraph::StableId{"stage.rig.computed_locators"});
    if (count != 0) {
        return count;
    }
    return scene_inputs_.computed_locators_device_count();
}

void SceneGraphContext::set_computed_solver_context_device(
    std::optional<exec::DeviceBufferView> view)
{
    const auto element_count = view.has_value() ? std::size_t{1} : 0;
    scene_inputs_.set_computed_solver_context_device(view);
    orlrig::StageChannelPublish publish;
    publish.device_view = std::move(view);
    publish.element_count = element_count;
    stage_channels_.publish(
        orlgraph::StableId{"stage.rig.solver_context"},
        std::move(publish));
}

void SceneGraphContext::clear_computed_solver_context_device()
{
    scene_inputs_.clear_computed_solver_context_device();
    stage_channels_.clear(
        orlgraph::StableId{"stage.rig.solver_context"});
}

void SceneGraphContext::clear_computed_device_state()
{
    scene_inputs_.clear_computed_joints_device();
    scene_inputs_.clear_computed_locators_device();
    scene_inputs_.clear_computed_solver_context_device();
    // Dynamic stage channels borrow the same execution-owned allocations as
    // the built-in computed channels. Clear their publications in the same
    // operation so no stage consumer can retain a stale device view.
    stage_channels_.clear_transaction_channels();
}

std::optional<exec::DeviceBufferView>
SceneGraphContext::computed_solver_context_device() const
{
    if (const auto view = stage_channels_.device_view(
            orlgraph::StableId{"stage.rig.solver_context"});
        view.has_value())
    {
        return view;
    }
    return scene_inputs_.computed_solver_context_device();
}

bool SceneGraphContext::map_input(
    const orlgraph::StableId& graph_input,
    const orlgraph::StableId& scene_input,
    std::string* error)
{
    return components_.document().map_input(
        graph_input, scene_input, error);
}

bool SceneGraphContext::map_input_by_binding(
    std::string_view graph_binding,
    std::string scene_binding,
    std::string* error)
{
    return components_.document().map_input_by_binding(
        graph_binding, std::move(scene_binding), error);
}

void SceneGraphContext::clear_input_mappings()
{
    components_.document().clear_input_mappings();
}

bool SceneGraphContext::resolve_graph_input(
    const orlgraph::InterfacePort& graph_input,
    exec::GraphInputBinding& binding,
    std::string* error)
{
    const auto previous_scene_revision = scene_inputs_.revision();
    const auto& mappings = components_.document().input_mappings();
    const auto mapped = mappings.find(graph_input.id);
    if (mapped == mappings.end()) {
        const bool resolved = scene_inputs_.resolve(graph_input, binding, error);
        if (scene_inputs_.revision() != previous_scene_revision) {
            ++graph_revision_;
        }
        return resolved;
    }

    orlgraph::InterfacePort scene_input;
    if (!scene_inputs_.make_interface_port(
            mapped->second, &scene_input, error))
    {
        return false;
    }
    const bool resolved = scene_inputs_.resolve(scene_input, binding, error);
    if (scene_inputs_.revision() != previous_scene_revision) {
        ++graph_revision_;
    }
    return resolved;
}

bool SceneGraphContext::bind_graph_inputs(exec::OrlGraphExecution& execution)
{
    const auto previous_scene_revision = scene_inputs_.revision();
    scene_inputs_.refresh();
    if (scene_inputs_.revision() != previous_scene_revision) {
        ++graph_revision_;
    }
    return bind_graph_inputs(execution, graph_);
}

bool SceneGraphContext::bind_graph_inputs(
    exec::OrlGraphExecution& execution,
    const orlgraph::GraphModule& module)
{
    return bind_graph_inputs(
        execution, module,
        [this](const orlgraph::InterfacePort& graph_input,
            exec::GraphInputBinding& binding, std::string& error) {
            return resolve_graph_input(graph_input, binding, &error);
        });
}

bool SceneGraphContext::bind_graph_inputs(
    exec::OrlGraphExecution& execution,
    const orlgraph::GraphModule& module,
    const exec::GraphInputResolver& resolver)
{
    scene_inputs_.set_cuda_evaluation(
        execution.backend() == exec::Backend::Cuda);
    if (!scene_inputs_.ensure_cuda_inputs()) {
        return false;
    }
    if (!scene_inputs_.bind_persistent_packed_arena(execution)) {
        return false;
    }
    if (!execution.bind_graph_inputs(module, resolver)) {
        return false;
    }
    if (!scene_inputs_.bind_solver_context(execution)) {
        return false;
    }
    return execution.bind_handle_view_context(
        scene_inputs_.handle_view_context());
}

bool SceneGraphContext::commit_scene_writes(
    bool host_readback_complete, std::string* error)
{
    if (!scene_inputs_.commit_joints(host_readback_complete, error)) {
        return false;
    }
    if (!scene_inputs_.commit_mesh_transforms(
            host_readback_complete, error))
    {
        return false;
    }
    // CPU / host-readback solver results publish the shared joints buffer as
    // the current stage transaction value when no device view is active.
    if (!computed_joints_device().has_value()) {
        orlrig::StageChannelPublish publish;
        publish.host_buffer = &scene_inputs_.computed_joints_buffer();
        publish.element_count =
            scene_inputs_.computed_joints_buffer().count();
        stage_channels_.publish(
            orlgraph::StableId{
                std::string{orlrig::kComputedJointsBinding}},
            std::move(publish));
    }
    acknowledge_pose_changes();
    return true;
}

bool SceneGraphContext::commit_scene_writes(
    const exec::GraphEvaluationResult& result,
    bool host_readback_complete, std::string* error)
{
    if (!result.ok) {
        return set_error(error,
            result.errors.empty()
                ? "Graph evaluation did not complete"
                : result.errors.front());
    }
    return commit_scene_writes(host_readback_complete, error);
}

orlgraph::ValidationResult SceneGraphContext::validate() const
{
    return orlgraph::validate(graph_, registry_);
}

orlgraph::ValidationResult SceneGraphContext::validate(
    orlgraph::GraphStage stage) const
{
    return orlgraph::validate(stage_graph(stage), registry_, stage);
}

bool SceneGraphContext::has_runtime_node(
    std::string_view runtime_name) const
{
    for (const auto& [_, instance] : graph_.nodes()) {
        const auto* definition = registry_.find(instance.definition);
        if (definition != nullptr
            && definition->implementation.runtime_name == runtime_name)
        {
            return true;
        }
    }
    return false;
}

bool SceneGraphContext::request_operation(std::string operation)
{
    if (operation.empty()) {
        return false;
    }
    pending_operations_.insert(std::move(operation));
    return true;
}

bool SceneGraphContext::take_operation(std::string_view operation)
{
    const auto found = pending_operations_.find(std::string{operation});
    if (found == pending_operations_.end()) {
        return false;
    }
    pending_operations_.erase(found);
    return true;
}

void SceneGraphContext::retarget_element_name(
    std::string_view qualified_name,
    std::string_view old_name, std::string_view new_name)
{
    if (old_name.empty() || old_name == new_name) {
        return;
    }
    ensure_stage_graphs();
    bool changed = false;
    const auto retarget = [&](orlgraph::GraphModule& graph) {
        for (auto& [_, node] : graph.mutable_nodes()) {
            const auto* definition = registry_.find(node.definition);
            if (definition == nullptr
                || definition->qualified_name != qualified_name)
            {
                continue;
            }
            const auto parameter = node.parameter_values.find("name");
            if (parameter == node.parameter_values.end()) {
                continue;
            }
            auto* value = std::get_if<std::string>(&parameter->second.value);
            if (value == nullptr || *value != old_name) {
                continue;
            }
            *value = std::string{new_name};
            changed = true;
        }
    };
    retarget(solver_graph_);
    retarget(graph_);
    if (changed) {
        touch_graph();
    }
}

bool SceneGraphContext::set_error(
    std::string* error, std::string message) const
{
    if (error != nullptr) {
        *error = std::move(message);
    }
    return false;
}

} // namespace ORL
