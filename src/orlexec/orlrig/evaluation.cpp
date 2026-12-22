#include "evaluation.hpp"

#include "graph_validation.hpp"

#include <algorithm>
#include <bit>
#include <functional>
#include <iterator>
#include <utility>

namespace orlrig
{

namespace
{

template <typename T>
void append_unique(std::vector<T>* values, T value) {
    if (std::find(values->begin(), values->end(), value) == values->end()) {
        values->push_back(std::move(value));
    }
}

void append_unique_stable_ids(std::vector<orlgraph::StableId>* values,
    const std::vector<orlgraph::StableId>& additions)
{
    for (const auto& id : additions) {
        append_unique(values, id);
    }
}

const std::vector<orlgraph::StableId>& empty_regions() {
    static const std::vector<orlgraph::StableId> result;
    return result;
}

enum class ExpectedKind {
    Joint,
    Controller,
    Locator,
    MeshObject,
};

bool is_kind(const ComponentStore& components, ComponentId id,
    ExpectedKind expected)
{
    const Component* component = components.find(id);
    if (component == nullptr) {
        return false;
    }
    switch (expected) {
    case ExpectedKind::Joint:
        return component->kind == ComponentKind::Joint;
    case ExpectedKind::Controller:
        return component->kind == ComponentKind::Controller;
    case ExpectedKind::Locator:
        return component->kind == ComponentKind::Locator;
    case ExpectedKind::MeshObject:
        return false;
    }
    return false;
}

std::optional<ExpectedKind> expected_kind_for_handle(
    std::string_view canonical_type)
{
    if (canonical_type == "orlrig::joint_handle") {
        return ExpectedKind::Joint;
    }
    if (canonical_type == "orlrig::locator_handle") {
        return ExpectedKind::Locator;
    }
    if (canonical_type == "orlrig::mesh_handle") {
        return ExpectedKind::MeshObject;
    }
    return std::nullopt;
}

std::optional<ComponentId> constant_component(
    const orlgraph::NodeInstance& node,
    const orlgraph::NodeDefinition& definition,
    const ComponentStore& components,
    ExpectedKind expected)
{
    // The input adapter nodes use a "name" parameter. Keeping this resolver
    // deliberately narrow makes unresolved symbolic selectors conservative.
    if (definition.qualified_name != "orlrig.input.find_joint"
        && definition.qualified_name != "orlrig.input.find_locator")
    {
        return std::nullopt;
    }
    const auto parameter = node.parameter_values.find("name");
    if (parameter == node.parameter_values.end()) {
        return std::nullopt;
    }
    const auto* name = std::get_if<std::string>(&parameter->second.value);
    if (name == nullptr) {
        return std::nullopt;
    }
    const Component* component = components.find(*name);
    if (component == nullptr) {
        return std::nullopt;
    }
    const ComponentId id = component->id;
    return is_kind(components, id, expected)
        ? std::optional<ComponentId>{id} : std::nullopt;
}

enum class ConnectedKind {
    Absent,
    Joint,
    Controller,
    Locator,
    MeshObject,
};

struct ConnectedElement {
    ConnectedKind kind = ConnectedKind::Absent;
    ComponentId id;
    std::uint64_t object_id = 0;
};

ConnectedElement connected_element(
    const orlgraph::GraphModule& graph,
    const orlgraph::NodeRegistry& registry,
    const ComponentStore& components,
    const orlgraph::StableId& node_id,
    std::string_view port_name,
    const std::map<std::string, std::uint64_t>* scene_objects = nullptr)
{
    for (const auto& connection : graph.connections()) {
        if (connection.destination.kind != orlgraph::EndpointKind::NodePort
            || connection.destination.owner != node_id
            || connection.destination.port.value != port_name)
        {
            continue;
        }
        ConnectedElement absent;
        if (connection.source.kind != orlgraph::EndpointKind::NodePort) {
            return absent;
        }
        const auto* source = graph.node(connection.source.owner);
        if (source == nullptr) {
            return absent;
        }
        const auto* definition = registry.find(source->definition);
        if (definition == nullptr) {
            return absent;
        }
        ConnectedElement found;
        if (const auto joint = constant_component(
                *source, *definition, components, ExpectedKind::Joint))
        {
            found.kind = ConnectedKind::Joint;
            found.id = *joint;
            return found;
        }
        if (const auto controller = constant_component(
                *source, *definition, components, ExpectedKind::Controller))
        {
            found.kind = ConnectedKind::Controller;
            found.id = *controller;
            return found;
        }
        if (const auto locator = constant_component(
                *source, *definition, components, ExpectedKind::Locator))
        {
            found.kind = ConnectedKind::Locator;
            found.id = *locator;
            return found;
        }
        const auto* handle_output = definition->output("handle");
        if (scene_objects != nullptr
            && handle_output != nullptr
            && handle_output->type.is_handle()
            && handle_output->type.name == "orlrig::mesh_handle")
        {
            const auto parameter = source->parameter_values.find("name");
            if (parameter != source->parameter_values.end()) {
                if (const auto* name =
                        std::get_if<std::string>(
                            &parameter->second.value);
                    name != nullptr)
                {
                    const auto object = scene_objects->find(*name);
                    if (object != scene_objects->end()) {
                        found.kind = ConnectedKind::MeshObject;
                        found.object_id = object->second;
                        return found;
                    }
                }
            }
        }
        return absent;
    }
    return {};
}

void resolve_handle_effects(
    const orlgraph::GraphModule& graph,
    const orlgraph::NodeRegistry& registry,
    const ComponentStore& components,
    const orlgraph::StableId& node_id,
    const std::vector<orlgraph::PartialEvaluationFootprint::HandleEffect>&
        effects,
    SolverRegion* region,
    bool* global,
    const std::map<std::string, std::uint64_t>* scene_objects = nullptr)
{
    for (const auto& effect : effects) {
        const auto expected =
            expected_kind_for_handle(effect.handle_type);
        const auto connected = connected_element(
            graph, registry, components, node_id,
            effect.parameter.value, scene_objects);
        if (!expected.has_value()
            || (connected.kind == ConnectedKind::Joint
                && *expected != ExpectedKind::Joint)
            || (connected.kind == ConnectedKind::Locator
                && *expected != ExpectedKind::Locator)
            || (connected.kind == ConnectedKind::MeshObject
                && *expected != ExpectedKind::MeshObject)
            || (connected.kind != ConnectedKind::Joint
                && connected.kind != ConnectedKind::Locator
                && connected.kind != ConnectedKind::MeshObject))
        {
            *global = true;
            continue;
        }
        const bool reads = effect.access == orlgraph::AccessMode::Read
            || effect.access == orlgraph::AccessMode::ReadWrite;
        const bool writes = effect.access == orlgraph::AccessMode::Write
            || effect.access == orlgraph::AccessMode::ReadWrite;
        if (connected.kind == ConnectedKind::Joint) {
            if (reads) {
                append_unique(&region->read_joints, connected.id);
            }
            if (writes) {
                append_unique(&region->write_joints, connected.id);
            }
        } else if (connected.kind == ConnectedKind::MeshObject) {
            if (reads) {
                append_unique(
                    &region->read_mesh_objects,
                    connected.object_id);
            }
            if (writes) {
                append_unique(
                    &region->write_mesh_objects,
                    connected.object_id);
            }
        } else {
            if (reads) {
                append_unique(&region->read_locators, connected.id);
            }
            if (writes) {
                append_unique(&region->write_locators, connected.id);
            }
        }
    }
}

bool is_ancestor(const HierarchyPlan& hierarchy,
    ComponentId ancestor, ComponentId joint);

void resolve_handle_walks(
    const orlgraph::GraphModule& graph,
    const orlgraph::NodeRegistry& registry,
    const ComponentStore& components,
    const HierarchyPlan& hierarchy,
    const orlgraph::StableId& node_id,
    const std::vector<orlgraph::PartialEvaluationFootprint::HandleWalk>&
        walks,
    SolverRegion* region,
    bool* global,
    std::vector<std::string>* errors)
{
    for (const auto& walk : walks) {
        const auto expected =
            expected_kind_for_handle(walk.handle_type);
        const auto connected = connected_element(
            graph, registry, components, node_id,
            walk.parameter.value);
        if (!expected.has_value()
            || *expected != ExpectedKind::Joint
            || connected.kind != ConnectedKind::Joint)
        {
            *global = true;
            continue;
        }

        std::optional<ComponentId> stop;
        if (!walk.stop_parameter.empty()) {
            const auto stop_connected = connected_element(
                graph, registry, components, node_id,
                walk.stop_parameter.value);
            if (stop_connected.kind != ConnectedKind::Joint) {
                *global = true;
                continue;
            }
            stop = stop_connected.id;
        }

        std::vector<ComponentId> ids;
        if (walk.kind == orlgraph::HandleWalkKind::Parent) {
            if (const auto parent =
                    hierarchy.parent_of(connected.id);
                parent.has_value() && *parent)
            {
                ids.push_back(*parent);
            }
        } else if (walk.kind
            == orlgraph::HandleWalkKind::Ancestors)
        {
            if (stop.has_value()
                && *stop != connected.id
                && !is_ancestor(hierarchy, *stop, connected.id))
            {
                if (errors != nullptr) {
                    errors->push_back(
                        "Handle walk root is not an ancestor at node '"
                        + node_id.value + "'");
                }
                *global = true;
                continue;
            }
            ids.push_back(connected.id);
            auto current = connected.id;
            while (true) {
                const auto parent = hierarchy.parent_of(current);
                if (!parent.has_value() || !*parent) {
                    break;
                }
                ids.push_back(*parent);
                current = *parent;
                if (stop.has_value() && current == *stop) {
                    break;
                }
            }
            if (stop.has_value() && ids.back() != *stop) {
                *global = true;
                continue;
            }
        } else {
            *global = true;
            continue;
        }

        const bool reads = walk.access == orlgraph::AccessMode::Read
            || walk.access == orlgraph::AccessMode::ReadWrite;
        const bool writes = walk.access == orlgraph::AccessMode::Write
            || walk.access == orlgraph::AccessMode::ReadWrite;
        for (const auto id : ids) {
            if (reads) {
                append_unique(&region->read_joints, id);
            }
            if (writes) {
                append_unique(&region->write_joints, id);
            }
        }
    }
}

bool is_ancestor(const HierarchyPlan& hierarchy,
    ComponentId ancestor, ComponentId joint)
{
    auto current = hierarchy.parent_of(joint);
    while (current.has_value() && *current) {
        if (*current == ancestor) {
            return true;
        }
        current = hierarchy.parent_of(*current);
    }
    return false;
}

bool reaches(const std::vector<std::vector<std::size_t>>& precedes,
    std::size_t from, std::size_t to)
{
    std::vector<bool> seen(precedes.size(), false);
    std::vector<std::size_t> pending{from};
    while (!pending.empty()) {
        const std::size_t current = pending.back();
        pending.pop_back();
        if (current == to) {
            return true;
        }
        if (current >= seen.size() || seen[current]) {
            continue;
        }
        seen[current] = true;
        for (const std::size_t next : precedes[current]) {
            pending.push_back(next);
        }
    }
    return false;
}

std::string component_label(const ComponentStore& components, ComponentId id)
{
    const Component* component = components.find(id);
    if (component == nullptr || component->name.empty()) {
        return std::to_string(id.value);
    }
    return component->name;
}

void append_ancestors(const HierarchyPlan& hierarchy,
    ComponentId joint, std::vector<ComponentId>* output)
{
    const auto position = hierarchy.preorder_position(joint);
    if (!position.has_value()) {
        return;
    }
    if (hierarchy.ancestor_storage == AncestorStorageMode::Flattened
        && position.value() + 1 < hierarchy.ancestor_offsets.size())
    {
        const auto begin = hierarchy.ancestor_offsets[*position];
        const auto end = hierarchy.ancestor_offsets[*position + 1];
        for (std::size_t i = begin; i < end; ++i) {
            append_unique(output, hierarchy.ancestor_joints[i]);
        }
        return;
    }
    auto current = hierarchy.parent_of(joint);
    while (current.has_value() && *current) {
        append_unique(output, *current);
        current = hierarchy.parent_of(*current);
    }
}

void append_descendants(const HierarchyPlan& hierarchy,
    ComponentId joint, std::vector<ComponentId>* output)
{
    const auto position = hierarchy.preorder_position(joint);
    if (!position.has_value() || *position >= hierarchy.subtree_end.size()) {
        return;
    }
    for (std::size_t i = hierarchy.subtree_begin[*position];
         i < hierarchy.subtree_end[*position]; ++i)
    {
        append_unique(output, hierarchy.preorder_joints[i]);
    }
}

bool intersects(const std::vector<ComponentId>& left,
    const std::vector<ComponentId>& right)
{
    for (const ComponentId id : left) {
        if (std::find(right.begin(), right.end(), id) != right.end()) {
            return true;
        }
    }
    return false;
}

bool resource_intersects(const SolverRegion& left,
    const SolverRegion& right)
{
    for (const auto& id : left.write_resources) {
        if (std::find(right.read_resources.begin(), right.read_resources.end(),
                id) != right.read_resources.end()
            || std::find(right.write_resources.begin(),
                right.write_resources.end(), id) != right.write_resources.end())
        {
            return true;
        }
    }
    for (const auto& id : right.write_resources) {
        if (std::find(left.read_resources.begin(), left.read_resources.end(),
                id) != left.read_resources.end())
        {
            return true;
        }
    }
    return false;
}

DynamicRegionMask make_region_mask(std::size_t region_count)
{
    return DynamicRegionMask{
        std::vector<std::uint64_t>((region_count + 63) / 64, 0)};
}

void set_region_bit(DynamicRegionMask* mask, std::size_t index)
{
    const std::size_t word = index / 64;
    if (word >= mask->words.size()) {
        mask->words.resize(word + 1, 0);
    }
    mask->words[word] |= std::uint64_t{1} << (index % 64);
}

bool region_bit(const DynamicRegionMask& mask, std::size_t index)
{
    const std::size_t word = index / 64;
    return word < mask.words.size()
        && (mask.words[word] & (std::uint64_t{1} << (index % 64))) != 0;
}

void union_region_mask(
    DynamicRegionMask* destination, const DynamicRegionMask& source)
{
    if (destination->words.size() < source.words.size()) {
        destination->words.resize(source.words.size(), 0);
    }
    for (std::size_t word = 0; word < source.words.size(); ++word) {
        destination->words[word] |= source.words[word];
    }
}

std::size_t region_bit_count(const DynamicRegionMask& mask)
{
    std::size_t result = 0;
    for (const std::uint64_t word : mask.words) {
        result += static_cast<std::size_t>(std::popcount(word));
    }
    return result;
}

void add_seed(std::map<std::uint64_t, DynamicRegionMask>* seeds,
    ComponentId id, std::size_t region_index, std::size_t region_count)
{
    auto found = seeds->try_emplace(
        id.value, make_region_mask(region_count)).first;
    set_region_bit(&found->second, region_index);
}

void add_seed(std::map<std::uint64_t, DynamicRegionMask>* seeds,
    std::uint64_t id, std::size_t region_index, std::size_t region_count)
{
    auto found = seeds->try_emplace(
        id, make_region_mask(region_count)).first;
    set_region_bit(&found->second, region_index);
}

void compile_dirty_dispatch_metadata(EvaluationPlan* plan)
{
    const std::size_t region_count = plan->regions.size();
    plan->joint_seed_masks.clear();
    plan->controller_seed_masks.clear();
    plan->locator_seed_masks.clear();
    plan->mesh_object_seed_masks.clear();
    plan->global_region_mask = make_region_mask(region_count);
    plan->stateful_region_mask = make_region_mask(region_count);
    plan->sparse_unsupported_mask = make_region_mask(region_count);

    for (std::size_t index = 0; index < region_count; ++index) {
        const auto& region = plan->regions[index];
        for (const ComponentId id : region.read_joints) {
            add_seed(
                &plan->joint_seed_masks, id, index, region_count);
        }
        for (const ComponentId id : region.affected_joints) {
            add_seed(
                &plan->joint_seed_masks, id, index, region_count);
        }
        for (const ComponentId id : region.read_controllers) {
            add_seed(
                &plan->controller_seed_masks, id, index, region_count);
        }
        for (const ComponentId id : region.read_locators) {
            add_seed(
                &plan->locator_seed_masks, id, index, region_count);
        }
        for (const ComponentId id : region.write_locators) {
            add_seed(
                &plan->locator_seed_masks, id, index, region_count);
        }
        for (const std::uint64_t id : region.read_mesh_objects) {
            add_seed(
                &plan->mesh_object_seed_masks, id,
                index, region_count);
        }
        for (const std::uint64_t id : region.write_mesh_objects) {
            add_seed(
                &plan->mesh_object_seed_masks, id,
                index, region_count);
        }
        if (region.global) {
            set_region_bit(&plan->global_region_mask, index);
        }
        if (region.stateful) {
            set_region_bit(&plan->stateful_region_mask, index);
        }
        if (!region.supports_sparse_dispatch) {
            set_region_bit(&plan->sparse_unsupported_mask, index);
        }
    }

    // A dirty transform parent makes all descendant locators dirty. Fold
    // those locator seeds into both input categories because the caller's
    // dirty list determines whether a parent is presented as a joint or
    // locator.
    for (const auto& [parent_value, children] : plan->transform_children) {
        DynamicRegionMask descendants = make_region_mask(region_count);
        std::vector<ComponentId> pending = children;
        for (std::size_t cursor = 0; cursor < pending.size(); ++cursor) {
            const ComponentId child = pending[cursor];
            const auto locator_seed =
                plan->locator_seed_masks.find(child.value);
            if (locator_seed != plan->locator_seed_masks.end()) {
                union_region_mask(&descendants, locator_seed->second);
            }
            const auto nested = plan->transform_children.find(child.value);
            if (nested == plan->transform_children.end()) {
                continue;
            }
            for (const ComponentId nested_child : nested->second) {
                if (std::find(
                        pending.begin(), pending.end(), nested_child)
                    == pending.end())
                {
                    pending.push_back(nested_child);
                }
            }
        }
        auto joint = plan->joint_seed_masks.try_emplace(parent_value,
            make_region_mask(region_count)).first;
        union_region_mask(&joint->second, descendants);
        auto locator = plan->locator_seed_masks.try_emplace(parent_value,
            make_region_mask(region_count)).first;
        union_region_mask(&locator->second, descendants);
    }
    const auto union_seed_for_key = [plan](
        const TransformNodeKey& key,
        DynamicRegionMask* destination) {
        const auto union_from = [destination](
            const auto& seeds, std::uint64_t value) {
            const auto found = seeds.find(value);
            if (found != seeds.end()) {
                union_region_mask(destination, found->second);
            }
        };
        switch (key.kind) {
        case TransformNodeKind::Joint:
            union_from(plan->joint_seed_masks, key.value);
            break;
        case TransformNodeKind::Locator:
            union_from(plan->locator_seed_masks, key.value);
            break;
        case TransformNodeKind::SceneObject:
            union_from(plan->mesh_object_seed_masks, key.value);
            break;
        }
    };
    for (const auto& [parent, children] :
         plan->mixed_transform_children)
    {
        DynamicRegionMask descendants = make_region_mask(region_count);
        std::vector<TransformNodeKey> pending = children;
        for (std::size_t cursor = 0; cursor < pending.size(); ++cursor) {
            union_seed_for_key(pending[cursor], &descendants);
            const auto nested =
                plan->mixed_transform_children.find(pending[cursor]);
            if (nested == plan->mixed_transform_children.end()) {
                continue;
            }
            for (const TransformNodeKey child : nested->second) {
                if (std::find(
                        pending.begin(), pending.end(), child)
                    == pending.end())
                {
                    pending.push_back(child);
                }
            }
        }
        switch (parent.kind) {
        case TransformNodeKind::Joint: {
            auto seed = plan->joint_seed_masks.try_emplace(
                parent.value, make_region_mask(region_count)).first;
            union_region_mask(&seed->second, descendants);
            break;
        }
        case TransformNodeKind::Locator: {
            auto seed = plan->locator_seed_masks.try_emplace(
                parent.value, make_region_mask(region_count)).first;
            union_region_mask(&seed->second, descendants);
            break;
        }
        case TransformNodeKind::SceneObject: {
            auto seed = plan->mesh_object_seed_masks.try_emplace(
                parent.value, make_region_mask(region_count)).first;
            union_region_mask(&seed->second, descendants);
            break;
        }
        }
    }

    std::vector<DynamicRegionMask> forward_closure(
        region_count, make_region_mask(region_count));
    std::vector<DynamicRegionMask> dependency_closure(
        region_count, make_region_mask(region_count));
    for (std::size_t index = 0; index < region_count; ++index) {
        set_region_bit(&forward_closure[index], index);
        set_region_bit(&dependency_closure[index], index);
        for (const std::size_t dependency :
             plan->regions[index].dependencies)
        {
            if (dependency < region_count) {
                set_region_bit(&dependency_closure[dependency], index);
                if (dependency < index) {
                    set_region_bit(&forward_closure[dependency], index);
                }
            }
        }
        for (std::size_t previous = 0; previous < index; ++previous) {
            const auto& prior = plan->regions[previous];
            const auto& region = plan->regions[index];
            if (intersects(prior.affected_joints, region.read_joints)
                || intersects(
                    prior.affected_joints, region.affected_joints)
                || resource_intersects(prior, region))
            {
                set_region_bit(&forward_closure[previous], index);
            }
        }
    }
    for (std::size_t via = 0; via < region_count; ++via) {
        for (std::size_t source = 0; source < region_count; ++source) {
            if (region_bit(forward_closure[source], via)) {
                union_region_mask(
                    &forward_closure[source], forward_closure[via]);
            }
            if (region_bit(dependency_closure[source], via)) {
                union_region_mask(&dependency_closure[source],
                    dependency_closure[via]);
            }
        }
    }
    plan->successor_closure_masks.assign(
        region_count, make_region_mask(region_count));
    for (std::size_t source = 0; source < region_count; ++source) {
        for (std::size_t forward = 0; forward < region_count; ++forward) {
            if (region_bit(forward_closure[source], forward)) {
                union_region_mask(
                    &plan->successor_closure_masks[source],
                    dependency_closure[forward]);
            }
        }
    }

    std::map<orlgraph::StableId, std::size_t> indices;
    for (std::size_t index = 0; index < region_count; ++index) {
        indices.emplace(plan->regions[index].node_id, index);
    }
    plan->batch_region_indices.clear();
    plan->batch_region_indices.reserve(plan->batches.size());
    for (const auto& batch : plan->batches) {
        std::vector<std::size_t> dense_batch;
        dense_batch.reserve(batch.size());
        for (const auto& node_id : batch) {
            const auto found = indices.find(node_id);
            if (found != indices.end()) {
                dense_batch.push_back(found->second);
            }
        }
        plan->batch_region_indices.push_back(std::move(dense_batch));
    }
}

void build_packed_indices(const ComponentStore& components,
    const std::vector<ComponentId>& ids,
    std::vector<std::int64_t>* result,
    std::vector<std::string>* errors,
    std::string_view label)
{
    for (const ComponentId id : ids) {
        const std::int64_t index = components.joint_index(id);
        if (index < 0) {
            errors->push_back(
                std::string{label} + " contains a non-joint component");
            continue;
        }
        result->push_back(index);
    }
}

} // namespace

const SolverRegion* EvaluationPlan::region(
    const orlgraph::StableId& node_id) const
{
    const auto found = std::find_if(regions.begin(), regions.end(),
        [&](const SolverRegion& value) { return value.node_id == node_id; });
    return found == regions.end() ? nullptr : &*found;
}

const std::vector<orlgraph::StableId>&
EvaluationPlan::regions_for_controller(ComponentId id) const
{
    const auto found = controller_regions.find(id.value);
    return found == controller_regions.end() ? empty_regions() : found->second;
}

const std::vector<orlgraph::StableId>&
EvaluationPlan::regions_for_locator(ComponentId id) const
{
    const auto found = locator_regions.find(id.value);
    return found == locator_regions.end() ? empty_regions() : found->second;
}

const std::vector<orlgraph::StableId>&
EvaluationPlan::regions_for_mesh_object(std::uint64_t id) const
{
    const auto found = mesh_object_regions.find(id);
    return found == mesh_object_regions.end()
        ? empty_regions() : found->second;
}

EvaluationPlanCompileResult compile_evaluation_plan(
    const orlgraph::GraphModule& graph,
    const orlgraph::NodeRegistry& registry,
    const ComponentStore& components,
    const HierarchyPlan& hierarchy,
    const TransformHierarchyPlan* transform_hierarchy,
    const MixedTransformHierarchyPlan* mixed_transform_hierarchy,
    const std::map<std::string, std::uint64_t>& scene_objects)
{
    EvaluationPlanCompileResult result;
    EvaluationPlan plan;
    plan.topology_revision = hierarchy.topology_revision;

    const auto validation = orlgraph::validate(graph, registry);
    if (!validation.ok()) {
        result.status = EvaluationPlanStatus::InvalidGraph;
        for (const auto& diagnostic : validation.diagnostics) {
            if (diagnostic.severity == orlgraph::DiagnosticSeverity::Error) {
                result.errors.push_back(
                    diagnostic.code + ": " + diagnostic.message);
            }
        }
        return result;
    }

    const auto schedule = orlgraph::topological_schedule(graph);
    if (!schedule.ok) {
        result.status = EvaluationPlanStatus::DependencyCycle;
        result.errors = schedule.errors;
        return result;
    }
    plan.order = schedule.order;

    for (const auto& node_id : schedule.order) {
        const auto* node = graph.node(node_id);
        if (node == nullptr) {
            result.errors.push_back("Scheduled node is missing: " + node_id.value);
            continue;
        }
        const auto* definition = registry.find(node->definition);
        if (definition == nullptr) {
            result.errors.push_back("Node definition is missing: "
                + node->definition.value);
            continue;
        }
        const bool solver_node = definition->operation == "solver"
            || definition->operation == "constraint"
            || definition->partial_footprint.has_value()
            || (definition->implementation.kind
                    == orlgraph::ImplementationKind::OrlFunction
                && definition->operation != "identity");
        if (!solver_node) {
            if (node->execution_order.has_value()) {
                result.errors.push_back(
                    "Execution order is only valid on solver or constraint "
                    "nodes: '" + node_id.value + "'");
            }
            continue;
        }

        SolverRegion region;
        region.node_id = node_id;
        region.execution_order = node->execution_order;
        region.definition_id = definition->id;
        region.stateful = definition->stateful;
        if (definition->partial_footprint.has_value()) {
            const auto& footprint = *definition->partial_footprint;
            region.declared = footprint.declared;
            region.global = footprint.global;
            region.stateful = footprint.stateful || definition->stateful;
            region.supports_sparse_dispatch =
                footprint.supports_sparse_dispatch;
            region.propagation = footprint.propagation;
            append_unique_stable_ids(&region.read_resources,
                footprint.read_resources);
            append_unique_stable_ids(&region.write_resources,
                footprint.write_resources);

            resolve_handle_effects(
                graph, registry, components, node_id,
                footprint.handle_effects, &region, &region.global,
                &scene_objects);
            resolve_handle_walks(
                graph, registry, components, hierarchy, node_id,
                footprint.handle_walks, &region, &region.global,
                &result.errors);
            if (definition->qualified_name
                == "orlrig.solver.ik_two_bone")
            {
                const auto connected_joint = [&](std::string_view port) {
                    return connected_element(
                        graph, registry, components, node_id, port);
                };
                const auto root = connected_joint("root");
                const auto mid = connected_joint("mid");
                const auto end = connected_joint("end");
                if (root.kind == ConnectedKind::Joint
                    && mid.kind == ConnectedKind::Joint
                    && end.kind == ConnectedKind::Joint)
                {
                    const auto root_index =
                        components.joint_index(root.id);
                    const auto mid_index =
                        components.joint_index(mid.id);
                    const auto end_index =
                        components.joint_index(end.id);
                    const auto* mid_data = components.joint(mid.id);
                    const auto* end_data = components.joint(end.id);
                    if (root_index < 0 || mid_index < 0 || end_index < 0
                        || mid_data == nullptr || end_data == nullptr
                        || mid_data->parent != root_index
                        || end_data->parent != mid_index)
                    {
                        result.errors.push_back(
                            "Two-bone solver handles do not form a "
                            "root-mid-end hierarchy at node '"
                            + node_id.value + "'");
                    }
                }
            }
        } else {
            // Missing metadata is deliberately opaque. It can never silently
            // become a sparse region.
            region.global = true;
        }

        for (const auto& effect : definition->effects) {
            if (effect.access == orlgraph::AccessMode::Read
                || effect.access == orlgraph::AccessMode::ReadWrite)
            {
                append_unique(&region.read_resources, effect.resource);
            }
            if (effect.access == orlgraph::AccessMode::Write
                || effect.access == orlgraph::AccessMode::ReadWrite)
            {
                append_unique(&region.write_resources, effect.resource);
            }
        }
        if (region.stateful) {
            region.global = true;
            plan.stateful_evaluation_required = true;
        }
        if (definition->operation == "constraint") {
            region.propagation = region.write_joints.empty()
                ? orlgraph::PartialPropagation::None
                : orlgraph::PartialPropagation::Descendants;
        }
        const std::vector<ComponentId> initial_read_joints =
            region.read_joints;
        for (const ComponentId id : initial_read_joints) {
            append_ancestors(hierarchy, id, &region.read_joints);
        }
        for (const ComponentId id : region.write_joints) {
            append_unique(&region.affected_joints, id);
            if (region.propagation == orlgraph::PartialPropagation::Descendants
                || region.propagation
                    == orlgraph::PartialPropagation::AncestorsAndDescendants
                || region.propagation == orlgraph::PartialPropagation::Full)
            {
                append_descendants(hierarchy, id, &region.affected_joints);
            }
        }
        if (region.propagation == orlgraph::PartialPropagation::Ancestors
            || region.propagation
                == orlgraph::PartialPropagation::AncestorsAndDescendants)
        {
            for (const ComponentId id : region.write_joints) {
                append_ancestors(hierarchy, id, &region.affected_joints);
            }
        }
        if (region.propagation == orlgraph::PartialPropagation::Full) {
            region.global = true;
        }
        if (region.global) {
            region.affected_joints = hierarchy.preorder_joints;
            plan.full_evaluation_required = true;
        }

        build_packed_indices(components, region.read_joints,
            &region.read_packed_indices, &result.errors, "read joints");
        build_packed_indices(components, region.write_joints,
            &region.write_packed_indices, &result.errors, "write joints");
        build_packed_indices(components, region.affected_joints,
            &region.affected_packed_indices, &result.errors,
            "affected joints");
        if (!region.declared && !region.global) {
            region.global = true;
            plan.full_evaluation_required = true;
        }

        for (const ComponentId id : region.read_controllers) {
            plan.controller_regions[id.value].push_back(region.node_id);
        }
        for (const ComponentId id : region.read_locators) {
            plan.locator_regions[id.value].push_back(region.node_id);
        }
        for (const ComponentId id : region.read_joints) {
            plan.joint_readers[id.value].push_back(region.node_id);
        }
        for (const ComponentId id : region.write_joints) {
            plan.joint_writers[id.value].push_back(region.node_id);
        }
        for (const std::uint64_t id : region.read_mesh_objects) {
            plan.mesh_object_regions[id].push_back(region.node_id);
        }
        for (const std::uint64_t id : region.write_mesh_objects) {
            append_unique(
                &plan.mesh_object_regions[id], region.node_id);
        }
        plan.regions.push_back(std::move(region));
    }

    std::map<orlgraph::StableId, std::size_t> region_indices;
    for (std::size_t index = 0; index < plan.regions.size(); ++index) {
        region_indices.emplace(plan.regions[index].node_id, index);
    }
    for (const auto& connection : graph.connections()) {
        if (connection.source.kind != orlgraph::EndpointKind::NodePort
            || connection.destination.kind
                != orlgraph::EndpointKind::NodePort)
        {
            continue;
        }
        const auto source = region_indices.find(connection.source.owner);
        const auto destination =
            region_indices.find(connection.destination.owner);
        if (source == region_indices.end()
            || destination == region_indices.end()
            || source->second == destination->second)
        {
            continue;
        }
        append_unique(&plan.regions[destination->second].dependencies,
            source->second);
    }

    std::hash<std::string> hash;
    plan.dependency_revision = hash(graph.module_id)
        ^ (static_cast<std::uint64_t>(plan.regions.size()) << 32);
    for (const auto& region : plan.regions) {
        plan.dependency_revision ^= hash(region.node_id.value)
            + 0x9e3779b97f4a7c15ULL
            + (plan.dependency_revision << 6)
            + (plan.dependency_revision >> 2);
        if (region.execution_order.has_value()) {
            plan.dependency_revision ^= std::hash<std::int64_t>{}(
                    *region.execution_order)
                + 0x9e3779b97f4a7c15ULL
                + (plan.dependency_revision << 6)
                + (plan.dependency_revision >> 2);
        }
    }
    for (const auto& connection : graph.connections()) {
        plan.dependency_revision ^= hash(
                connection.source.owner.value
                + connection.source.port.value
                + connection.destination.owner.value
                + connection.destination.port.value
                + (connection.sequence ? ":sequence" : ""))
            + 0x9e3779b97f4a7c15ULL
            + (plan.dependency_revision << 6)
            + (plan.dependency_revision >> 2);
    }
    if (mixed_transform_hierarchy != nullptr) {
        plan.dependency_revision ^= std::hash<std::uint64_t>{}(
                mixed_transform_hierarchy->relation_revision)
            + 0x9e3779b97f4a7c15ULL
            + (plan.dependency_revision << 6)
            + (plan.dependency_revision >> 2);
        for (const auto& node : mixed_transform_hierarchy->nodes) {
            plan.dependency_revision ^= std::hash<std::uint64_t>{}(
                    node.key.value)
                + 0x9e3779b97f4a7c15ULL
                + (plan.dependency_revision << 6)
                + (plan.dependency_revision >> 2);
            plan.dependency_revision ^= std::hash<std::uint8_t>{}(
                    static_cast<std::uint8_t>(node.key.kind))
                + 0x9e3779b97f4a7c15ULL
                + (plan.dependency_revision << 6)
                + (plan.dependency_revision >> 2);
            plan.dependency_revision ^= std::hash<std::int64_t>{}(
                    node.parent_index)
                + 0x9e3779b97f4a7c15ULL
                + (plan.dependency_revision << 6)
                + (plan.dependency_revision >> 2);
        }
        const auto contains_component = [](
            const std::vector<ComponentId>& values, std::uint64_t id) {
            return std::find_if(
                values.begin(), values.end(),
                [id](ComponentId value) { return value.value == id; })
                != values.end();
        };
        const auto contains_object = [](
            const std::vector<std::uint64_t>& values, std::uint64_t id) {
            return std::find(values.begin(), values.end(), id)
                != values.end();
        };
        const auto writes_node = [&](
            const SolverRegion& region,
            const TransformNodeKey& key) {
            switch (key.kind) {
            case TransformNodeKind::Joint:
                return contains_component(region.write_joints, key.value);
            case TransformNodeKind::Locator:
                return contains_component(
                    region.write_locators, key.value);
            case TransformNodeKind::SceneObject:
                return contains_object(
                    region.write_mesh_objects, key.value);
            }
            return false;
        };
        const auto touches_node = [&](
            const SolverRegion& region,
            const TransformNodeKey& key) {
            switch (key.kind) {
            case TransformNodeKind::Joint:
                return contains_component(region.read_joints, key.value)
                    || contains_component(region.write_joints, key.value);
            case TransformNodeKind::Locator:
                return contains_component(region.read_locators, key.value)
                    || contains_component(region.write_locators, key.value);
            case TransformNodeKind::SceneObject:
                return contains_object(
                           region.read_mesh_objects, key.value)
                    || contains_object(
                           region.write_mesh_objects, key.value);
            }
            return false;
        };
        for (const auto& child_node : mixed_transform_hierarchy->nodes) {
            if (child_node.parent_index < 0
                || static_cast<std::size_t>(child_node.parent_index)
                    >= mixed_transform_hierarchy->nodes.size())
            {
                continue;
            }
            const auto& parent_node =
                mixed_transform_hierarchy->nodes[static_cast<std::size_t>(
                    child_node.parent_index)];
            append_unique(
                &plan.mixed_transform_children[parent_node.key],
                child_node.key);
            for (std::size_t parent_region = 0;
                 parent_region < plan.regions.size(); ++parent_region)
            {
                if (!writes_node(
                        plan.regions[parent_region], parent_node.key))
                {
                    continue;
                }
                for (std::size_t child_region = 0;
                     child_region < plan.regions.size(); ++child_region)
                {
                    if (!touches_node(
                            plan.regions[child_region], child_node.key))
                    {
                        continue;
                    }
                    if (parent_region == child_region) {
                        continue;
                    }
                    append_unique(
                        &plan.regions[child_region].dependencies,
                        parent_region);
                }
            }
        }
    }
    if (transform_hierarchy != nullptr) {
        plan.dependency_revision ^= std::hash<std::uint64_t>{}(
                transform_hierarchy->relation_revision)
            + 0x9e3779b97f4a7c15ULL
            + (plan.dependency_revision << 6)
            + (plan.dependency_revision >> 2);
        for (const auto& node : transform_hierarchy->nodes) {
            plan.dependency_revision ^= std::hash<std::uint64_t>{}(
                    node.id.value)
                + 0x9e3779b97f4a7c15ULL
                + (plan.dependency_revision << 6)
                + (plan.dependency_revision >> 2);
            plan.dependency_revision ^= std::hash<std::int64_t>{}(
                    node.parent_index)
                + 0x9e3779b97f4a7c15ULL
                + (plan.dependency_revision << 6)
                + (plan.dependency_revision >> 2);
        }
    }

    const auto add_element_edges = [](
        const std::map<std::uint64_t, std::vector<std::size_t>>& writers,
        const std::map<std::uint64_t, std::vector<std::size_t>>& readers,
        std::vector<SolverRegion>* regions) {
        for (const auto& [id, writer_list] : writers) {
            const auto found = readers.find(id);
            if (found == readers.end()) {
                continue;
            }
            for (const std::size_t reader : found->second) {
                for (const std::size_t writer : writer_list) {
                    // A read/write region is itself a competing writer for
                    // this destination. Treating every other writer as a
                    // hard read-after-write edge would manufacture A->B and
                    // B->A cycles before stack resolution can apply an
                    // explicit order.
                    if (reader == writer
                        || std::find(
                            writer_list.begin(), writer_list.end(), reader)
                            != writer_list.end())
                    {
                        continue;
                    }
                    append_unique(&(*regions)[reader].dependencies, writer);
                }
            }
        }
    };
    std::map<std::uint64_t, std::vector<std::size_t>> joint_writer_regions;
    std::map<std::uint64_t, std::vector<std::size_t>> joint_reader_regions;
    std::map<std::uint64_t, std::vector<std::size_t>> controller_writer_regions;
    std::map<std::uint64_t, std::vector<std::size_t>> controller_reader_regions;
    std::map<std::uint64_t, std::vector<std::size_t>> locator_writer_regions;
    std::map<std::uint64_t, std::vector<std::size_t>> locator_reader_regions;
    std::map<std::uint64_t, std::vector<std::size_t>>
        mesh_writer_regions;
    std::map<std::uint64_t, std::vector<std::size_t>>
        mesh_reader_regions;
    std::map<orlgraph::StableId, std::vector<std::size_t>>
        resource_writer_regions;
    std::map<orlgraph::StableId, std::vector<std::size_t>>
        resource_reader_regions;
    const auto note_regions = [](
        const std::vector<ComponentId>& ids,
        std::size_t region_index,
        std::map<std::uint64_t, std::vector<std::size_t>>* output) {
        for (const ComponentId id : ids) {
            append_unique(&(*output)[id.value], region_index);
        }
    };
    for (std::size_t index = 0; index < plan.regions.size(); ++index) {
        const auto& region = plan.regions[index];
        note_regions(region.write_joints, index, &joint_writer_regions);
        note_regions(region.read_joints, index, &joint_reader_regions);
        note_regions(region.write_controllers, index,
            &controller_writer_regions);
        note_regions(region.read_controllers, index,
            &controller_reader_regions);
        note_regions(region.write_locators, index, &locator_writer_regions);
        note_regions(region.read_locators, index, &locator_reader_regions);
        for (const std::uint64_t id : region.write_mesh_objects) {
            append_unique(&mesh_writer_regions[id], index);
        }
        for (const std::uint64_t id : region.read_mesh_objects) {
            append_unique(&mesh_reader_regions[id], index);
        }
        for (const auto& resource : region.write_resources) {
            append_unique(&resource_writer_regions[resource], index);
        }
        for (const auto& resource : region.read_resources) {
            append_unique(&resource_reader_regions[resource], index);
        }
    }
    add_element_edges(joint_writer_regions, joint_reader_regions,
        &plan.regions);
    add_element_edges(controller_writer_regions, controller_reader_regions,
        &plan.regions);
    add_element_edges(locator_writer_regions, locator_reader_regions,
        &plan.regions);
    add_element_edges(mesh_writer_regions, mesh_reader_regions,
        &plan.regions);
    for (const auto& [resource, writers] : resource_writer_regions) {
        const auto found = resource_reader_regions.find(resource);
        if (found == resource_reader_regions.end()) {
            continue;
        }
        for (const std::size_t reader : found->second) {
            for (const std::size_t writer : writers) {
                if (reader != writer
                    && std::find(
                        writers.begin(), writers.end(), reader)
                        == writers.end())
                {
                    append_unique(
                        &plan.regions[reader].dependencies, writer);
                }
            }
        }
    }
    for (std::size_t left = 0; left < plan.regions.size(); ++left) {
        for (std::size_t right = 0; right < plan.regions.size(); ++right) {
            if (left == right) {
                continue;
            }
            for (const ComponentId parent : plan.regions[left].write_joints) {
                for (const ComponentId child : plan.regions[right].write_joints) {
                    const bool right_writes_parent =
                        std::find(
                            plan.regions[right].write_joints.begin(),
                            plan.regions[right].write_joints.end(),
                            parent)
                        != plan.regions[right].write_joints.end();
                    const bool left_writes_child =
                        std::find(
                            plan.regions[left].write_joints.begin(),
                            plan.regions[left].write_joints.end(),
                            child)
                        != plan.regions[left].write_joints.end();
                    if (!right_writes_parent && !left_writes_child
                        && is_ancestor(hierarchy, parent, child))
                    {
                        append_unique(&plan.regions[right].dependencies, left);
                    }
                }
            }
        }
    }
    if (transform_hierarchy != nullptr) {
        const auto contains = [](const std::vector<ComponentId>& values,
                                  ComponentId id) {
            return std::find(values.begin(), values.end(), id)
                != values.end();
        };
        for (const auto& child_node : transform_hierarchy->nodes) {
            if (child_node.kind != ComponentKind::Locator
                || child_node.parent_index < 0
                || static_cast<std::size_t>(child_node.parent_index)
                    >= transform_hierarchy->nodes.size())
            {
                continue;
            }
            const auto& parent_node =
                transform_hierarchy->nodes[static_cast<std::size_t>(
                    child_node.parent_index)];
            append_unique(
                &plan.transform_children[parent_node.id.value],
                child_node.id);
            for (std::size_t parent_region = 0;
                 parent_region < plan.regions.size(); ++parent_region)
            {
                const auto& parent_writes =
                    parent_node.kind == ComponentKind::Joint
                    ? plan.regions[parent_region].write_joints
                    : plan.regions[parent_region].write_locators;
                if (!contains(parent_writes, parent_node.id)) {
                    continue;
                }
                for (std::size_t child_region = 0;
                     child_region < plan.regions.size(); ++child_region)
                {
                    const auto& child_value = plan.regions[child_region];
                    if (!contains(child_value.read_locators,
                            child_node.id)
                        && !contains(child_value.write_locators,
                            child_node.id))
                    {
                        continue;
                    }
                    if (parent_region == child_region) {
                        continue;
                    }
                    append_unique(
                        &plan.regions[child_region].dependencies,
                        parent_region);
                }
            }
        }
    }

    std::vector<std::vector<std::size_t>> precedes(plan.regions.size());
    for (std::size_t index = 0; index < plan.regions.size(); ++index) {
        for (const std::size_t dependency : plan.regions[index].dependencies) {
            if (dependency < precedes.size() && dependency != index) {
                append_unique(&precedes[dependency], index);
            }
        }
    }
    const auto add_order_edge = [&](
        std::size_t before, std::size_t after) {
        if (before == after) {
            return;
        }
        append_unique(&plan.regions[after].dependencies, before);
        append_unique(&precedes[before], after);
    };
    const auto hard_precedes = precedes;
    const auto make_conflict = [&](
        std::string kind,
        ComponentId destination,
        orlgraph::StableId destination_resource,
        std::string destination_name,
        const std::vector<std::size_t>& unordered,
        std::string reason) {
        EvaluationOrderConflict conflict;
        conflict.destination_kind = std::move(kind);
        conflict.destination = destination;
        conflict.destination_resource = std::move(destination_resource);
        conflict.destination_name = std::move(destination_name);
        conflict.reason = std::move(reason);
        conflict.pairwise = unordered.size() == 2;
        for (const std::size_t index : unordered) {
            if (index >= plan.regions.size()) {
                continue;
            }
            const auto& region = plan.regions[index];
            conflict.writers.push_back(region.node_id);
            const auto* writer = graph.node(region.node_id);
            const std::string name = writer == nullptr || writer->name.empty()
                ? region.node_id.value : writer->name;
            conflict.writer_names.push_back(name);

            EvaluationOrderConflict::Writer detail;
            detail.node_id = region.node_id;
            detail.name = name;
            detail.execution_order = region.execution_order;
            detail.read_joints = region.read_joints;
            detail.write_joints = region.write_joints;
            detail.read_locators = region.read_locators;
            detail.write_locators = region.write_locators;
            detail.read_resources = region.read_resources;
            detail.write_resources = region.write_resources;
            for (const std::size_t other : unordered) {
                if (other == index || other >= plan.regions.size()) {
                    continue;
                }
                if (reaches(hard_precedes, other, index)) {
                    detail.hard_predecessors.push_back(
                        plan.regions[other].node_id);
                }
                if (reaches(hard_precedes, index, other)) {
                    detail.hard_successors.push_back(
                        plan.regions[other].node_id);
                }
            }
            conflict.writer_details.push_back(std::move(detail));
        }
        for (std::size_t first = 0; first < unordered.size(); ++first) {
            for (std::size_t second = first + 1;
                 second < unordered.size(); ++second)
            {
                if (unordered[first] >= plan.regions.size()
                    || unordered[second] >= plan.regions.size())
                {
                    continue;
                }
                conflict.candidates.push_back({
                    plan.regions[unordered[first]].node_id,
                    plan.regions[unordered[second]].node_id});
                conflict.candidates.push_back({
                    plan.regions[unordered[second]].node_id,
                    plan.regions[unordered[first]].node_id});
            }
        }
        return conflict;
    };
    const auto report_competing = [&](
        std::string_view kind,
        const std::map<std::uint64_t, std::vector<std::size_t>>& writers) {
        for (const auto& [id, writer_list] : writers) {
            if (writer_list.size() < 2) {
                continue;
            }
            std::vector<std::size_t> unordered;
            for (std::size_t first = 0; first < writer_list.size(); ++first) {
                for (std::size_t second = first + 1;
                     second < writer_list.size(); ++second)
                {
                    const std::size_t left = writer_list[first];
                    const std::size_t right = writer_list[second];
                    const bool forward = reaches(precedes, left, right);
                    const bool backward = reaches(precedes, right, left);
                    if (forward != backward) {
                        if (plan.regions[left].execution_order.has_value()
                            && plan.regions[right]
                                .execution_order.has_value()
                            && *plan.regions[left].execution_order
                                != *plan.regions[right].execution_order)
                        {
                            const bool requested_forward =
                                *plan.regions[left].execution_order
                                < *plan.regions[right].execution_order;
                            if ((requested_forward && backward)
                                || (!requested_forward && forward))
                            {
                                result.status =
                                    EvaluationPlanStatus::InvalidGraph;
                                result.errors.push_back(
                                    "Execution order contradicts a "
                                    "dependency for " + std::string{kind}
                                    + " '"
                                    + component_label(
                                        components, ComponentId{id}) + "'");
                            }
                        }
                        continue;
                    }
                    append_unique(&unordered, left);
                    append_unique(&unordered, right);
                }
            }
            if (unordered.empty()) {
                continue;
            }

            const bool all_have_order = std::all_of(
                unordered.begin(), unordered.end(),
                [&](std::size_t index) {
                    return plan.regions[index].execution_order.has_value();
                });
            if (all_have_order) {
                std::sort(unordered.begin(), unordered.end(),
                    [&](std::size_t left, std::size_t right) {
                        if (*plan.regions[left].execution_order
                            != *plan.regions[right].execution_order)
                        {
                            return *plan.regions[left].execution_order
                                < *plan.regions[right].execution_order;
                        }
                        return plan.regions[left].node_id
                            < plan.regions[right].node_id;
                    });
                bool duplicate_order = false;
                for (std::size_t index = 1;
                     index < unordered.size(); ++index)
                {
                    if (*plan.regions[unordered[index - 1]]
                            .execution_order
                        == *plan.regions[unordered[index]]
                            .execution_order)
                    {
                        duplicate_order = true;
                        break;
                    }
                }
                if (!duplicate_order) {
                    for (std::size_t index = 1;
                         index < unordered.size(); ++index)
                    {
                        const std::size_t before = unordered[index - 1];
                        const std::size_t after = unordered[index];
                        if (reaches(precedes, after, before)) {
                            result.status =
                                EvaluationPlanStatus::InvalidGraph;
                            result.errors.push_back(
                                "Execution order contradicts a dependency "
                                "for " + std::string{kind} + " '"
                                + component_label(
                                    components, ComponentId{id}) + "'");
                            continue;
                        }
                        add_order_edge(before, after);
                    }
                    continue;
                }
            }

            result.status = EvaluationPlanStatus::UnresolvedOrder;
            std::string legacy_message =
                "Competing writers of " + std::string{kind} + " '"
                + component_label(components, ComponentId{id}) + "':";
            for (const std::size_t index : unordered) {
                legacy_message += " " + plan.regions[index].node_id.value;
            }
            result.errors.push_back(std::move(legacy_message));
            result.order_conflicts.push_back(make_conflict(
                std::string{kind},
                ComponentId{id},
                {},
                component_label(components, ComponentId{id}),
                unordered,
                "Competing writers have no unique dependency or execution "
                "order"));
        }
    };
    report_competing("joint", joint_writer_regions);
    report_competing("controller", controller_writer_regions);
    report_competing("locator", locator_writer_regions);
    const auto report_resource_competing =
        [&](const std::map<orlgraph::StableId, std::vector<std::size_t>>&
                writers) {
            for (const auto& [resource, writer_list] : writers) {
                if (writer_list.size() < 2) {
                    continue;
                }
                std::vector<std::size_t> unordered;
                for (std::size_t first = 0;
                     first < writer_list.size(); ++first)
                {
                    for (std::size_t second = first + 1;
                         second < writer_list.size(); ++second)
                    {
                        const std::size_t left = writer_list[first];
                        const std::size_t right = writer_list[second];
                        const bool forward = reaches(precedes, left, right);
                        const bool backward =
                            reaches(precedes, right, left);
                        if (forward != backward) {
                            if (plan.regions[left].execution_order
                                    .has_value()
                                && plan.regions[right]
                                    .execution_order.has_value()
                                && *plan.regions[left].execution_order
                                    != *plan.regions[right]
                                        .execution_order)
                            {
                                const bool requested_forward =
                                    *plan.regions[left].execution_order
                                    < *plan.regions[right].execution_order;
                                if ((requested_forward && backward)
                                    || (!requested_forward && forward))
                                {
                                    result.status =
                                        EvaluationPlanStatus::InvalidGraph;
                                    result.errors.push_back(
                                        "Execution order contradicts a "
                                        "dependency for resource '"
                                        + resource.value + "'");
                                }
                            }
                            continue;
                        }
                        append_unique(&unordered, left);
                        append_unique(&unordered, right);
                    }
                }
                if (unordered.empty()) {
                    continue;
                }
                const bool all_have_order = std::all_of(
                    unordered.begin(), unordered.end(),
                    [&](std::size_t index) {
                        return plan.regions[index].execution_order
                            .has_value();
                    });
                if (all_have_order) {
                    std::sort(unordered.begin(), unordered.end(),
                        [&](std::size_t left, std::size_t right) {
                            if (*plan.regions[left].execution_order
                                != *plan.regions[right].execution_order)
                            {
                                return *plan.regions[left].execution_order
                                    < *plan.regions[right].execution_order;
                            }
                            return plan.regions[left].node_id
                                < plan.regions[right].node_id;
                        });
                    bool duplicate_order = false;
                    for (std::size_t index = 1;
                         index < unordered.size(); ++index)
                    {
                        if (*plan.regions[unordered[index - 1]]
                                .execution_order
                            == *plan.regions[unordered[index]]
                                .execution_order)
                        {
                            duplicate_order = true;
                            break;
                        }
                    }
                    if (!duplicate_order) {
                        for (std::size_t index = 1;
                             index < unordered.size(); ++index)
                        {
                            const std::size_t before = unordered[index - 1];
                            const std::size_t after = unordered[index];
                            if (reaches(precedes, after, before)) {
                                result.status =
                                    EvaluationPlanStatus::InvalidGraph;
                                result.errors.push_back(
                                    "Execution order contradicts a "
                                    "dependency for resource '"
                                    + resource.value + "'");
                            } else {
                                add_order_edge(before, after);
                            }
                        }
                        continue;
                    }
                }
                result.status = EvaluationPlanStatus::UnresolvedOrder;
                result.errors.push_back(
                    "Competing writers of resource '" + resource.value + "'");
                result.order_conflicts.push_back(make_conflict(
                    "resource", {}, resource, resource.value, unordered,
                    "Competing writers have no unique dependency or "
                    "execution order"));
            }
        };
    report_resource_competing(resource_writer_regions);
    for (std::size_t left = 0; left < plan.regions.size(); ++left) {
        if (!plan.regions[left].global) {
            continue;
        }
        for (std::size_t right = 0; right < plan.regions.size(); ++right) {
            if (left == right || plan.regions[right].global) {
                continue;
            }
            if (reaches(precedes, left, right)
                || reaches(precedes, right, left))
            {
                continue;
            }
            result.errors.push_back(
                "Unresolved order between '"
                + plan.regions[left].node_id.value + "' and '"
                + plan.regions[right].node_id.value + "'");
            result.status = EvaluationPlanStatus::UnresolvedOrder;
        }
    }

    std::vector<std::size_t> indegree(plan.regions.size(), 0);
    for (std::size_t index = 0; index < plan.regions.size(); ++index) {
        indegree[index] = plan.regions[index].dependencies.size();
    }
    std::vector<bool> placed(plan.regions.size(), false);
    std::size_t placed_count = 0;
    while (placed_count < plan.regions.size()) {
        std::vector<orlgraph::StableId> level;
        std::vector<std::size_t> level_indices;
        for (std::size_t index = 0; index < plan.regions.size(); ++index) {
            if (!placed[index] && indegree[index] == 0) {
                level.push_back(plan.regions[index].node_id);
                level_indices.push_back(index);
            }
        }
        std::sort(level_indices.begin(), level_indices.end(),
            [&](std::size_t left, std::size_t right) {
                return plan.regions[left].node_id
                    < plan.regions[right].node_id;
            });
        std::sort(level.begin(), level.end());
        if (level.empty()) {
            std::string message = "Evaluation dependency cycle involving";
            for (std::size_t index = 0; index < plan.regions.size(); ++index) {
                if (!placed[index]) {
                    message += " '" + plan.regions[index].node_id.value + "'";
                }
            }
            result.errors.push_back(std::move(message));
            result.status = EvaluationPlanStatus::DependencyCycle;
            break;
        }
        for (const std::size_t index : level_indices) {
            placed[index] = true;
            ++placed_count;
            for (const std::size_t dependent : precedes[index]) {
                if (indegree[dependent] > 0) {
                    --indegree[dependent];
                }
            }
        }
        plan.batches.push_back(std::move(level));
    }

    // `order` is the executable solver-region order.  The graph schedule
    // captured above also contains input adapters and other non-region
    // nodes, so it cannot be used as the runtime stack order.
    plan.order.clear();
    for (const auto& batch : plan.batches) {
        plan.order.insert(
            plan.order.end(), batch.begin(), batch.end());
    }

    if (!result.errors.empty() || !result.order_conflicts.empty()) {
        if (result.status == EvaluationPlanStatus::Success) {
            result.status = EvaluationPlanStatus::InvalidGraph;
        }
        return result;
    }
    compile_dirty_dispatch_metadata(&plan);
    result.plan = std::move(plan);
    return result;
}

DynamicDispatchPlan build_dynamic_dispatch_plan(
    const EvaluationPlan& plan, const DirtyInputs& dirty,
    double full_evaluation_threshold)
{
    DynamicDispatchPlan result;
    if (dirty.empty() && !plan.stateful_evaluation_required) {
        return result;
    }
    DynamicRegionMask selected = make_region_mask(plan.regions.size());
    if (dirty.empty() || dirty.full_evaluation
        || plan.full_evaluation_required
        || plan.stateful_evaluation_required)
    {
        result.full_evaluation = true;
        for (std::size_t index = 0; index < plan.regions.size(); ++index) {
            set_region_bit(&selected, index);
        }
    } else {
        selected = plan.global_region_mask;
        const auto add_component_seeds = [&](
            const auto& masks, const std::vector<ComponentId>& ids) {
            for (const ComponentId id : ids) {
                const auto found = masks.find(id.value);
                if (found != masks.end()) {
                    union_region_mask(&selected, found->second);
                }
            }
        };
        add_component_seeds(plan.joint_seed_masks, dirty.joints);
        add_component_seeds(
            plan.controller_seed_masks, dirty.controllers);
        add_component_seeds(plan.locator_seed_masks, dirty.locators);
        for (const std::uint64_t id : dirty.mesh_objects) {
            const auto found = plan.mesh_object_seed_masks.find(id);
            if (found != plan.mesh_object_seed_masks.end()) {
                union_region_mask(&selected, found->second);
            }
        }

        const DynamicRegionMask seeds = selected;
        for (std::size_t index = 0;
             index < plan.successor_closure_masks.size(); ++index)
        {
            if (region_bit(seeds, index)) {
                union_region_mask(
                    &selected, plan.successor_closure_masks[index]);
            }
        }
        const std::size_t selected_count = region_bit_count(selected);
        const double density = plan.regions.empty()
            ? 0.0
            : static_cast<double>(selected_count)
                / static_cast<double>(plan.regions.size());
        if (selected_count != 0
            && density > std::clamp(full_evaluation_threshold, 0.0, 1.0))
        {
            result.full_evaluation = true;
            for (std::size_t index = 0;
                 index < plan.regions.size(); ++index)
            {
                set_region_bit(&selected, index);
            }
        }
    }

    for (const auto& batch : plan.batch_region_indices) {
        std::vector<std::size_t> level;
        for (const std::size_t index : batch) {
            if (index < plan.regions.size()
                && region_bit(selected, index)) {
                level.push_back(index);
            }
        }
        if (!level.empty()) {
            result.levels.push_back(std::move(level));
        }
    }
    for (const auto& level : result.levels) {
        const auto first = static_cast<std::uint32_t>(
            result.region_indices.size());
        for (const auto index : level) {
            result.region_indices.push_back(
                static_cast<std::uint32_t>(index));
        }
        result.cuda_ranges.push_back({
            first,
            static_cast<std::uint32_t>(level.size()),
        });
    }
    return result;
}

DynamicDispatchPlan build_cuda_dispatch_plan(
    const EvaluationPlan& plan, const DirtyInputs& dirty,
    double full_evaluation_threshold)
{
    auto result = build_dynamic_dispatch_plan(
        plan, dirty, full_evaluation_threshold);
    if (result.region_indices.empty()) {
        return result;
    }
    const bool sparse_unsupported = std::any_of(
        result.region_indices.begin(), result.region_indices.end(),
        [&](std::uint32_t index) {
            return index >= plan.regions.size()
                || region_bit(plan.sparse_unsupported_mask, index);
        });
    if (!sparse_unsupported) {
        return result;
    }

    result.full_evaluation = true;
    result.levels.clear();
    result.region_indices.clear();
    result.cuda_ranges.clear();
    for (const auto& batch : plan.batch_region_indices) {
        std::vector<std::size_t> level;
        for (const std::size_t index : batch) {
            if (index < plan.regions.size()) {
                level.push_back(index);
            }
        }
        if (!level.empty()) {
            const auto first = static_cast<std::uint32_t>(
                result.region_indices.size());
            for (const auto index : level) {
                result.region_indices.push_back(
                    static_cast<std::uint32_t>(index));
            }
            result.levels.push_back(std::move(level));
            result.cuda_ranges.push_back({
                first,
                static_cast<std::uint32_t>(
                    result.levels.back().size()),
            });
        }
    }
    return result;
}

SolverDispatchRuntimeData pack_dynamic_dispatch_plan(
    const DynamicDispatchPlan& dispatch)
{
    SolverDispatchRuntimeData result;
    result.context.level_count =
        static_cast<std::int64_t>(dispatch.levels.size());
    result.context.range_count =
        static_cast<std::int64_t>(dispatch.cuda_ranges.size());
    result.context.index_count =
        static_cast<std::int64_t>(dispatch.region_indices.size());
    result.context.range_offset = 0;
    result.context.index_offset =
        static_cast<std::int64_t>(dispatch.cuda_ranges.size() * 2);
    result.context.full_evaluation = dispatch.full_evaluation ? 1 : 0;
    result.data.reserve(dispatch.cuda_ranges.size() * 2
        + dispatch.region_indices.size());
    for (const auto& range : dispatch.cuda_ranges) {
        result.data.push_back(static_cast<std::int64_t>(range.first));
        result.data.push_back(static_cast<std::int64_t>(range.count));
    }
    for (const std::uint32_t index : dispatch.region_indices) {
        result.data.push_back(static_cast<std::int64_t>(index));
    }
    if (result.data.empty()) {
        result.data.push_back(0);
    }
    return result;
}

} // namespace orlrig
