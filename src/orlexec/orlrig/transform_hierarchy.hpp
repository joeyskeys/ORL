#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <glm/mat4x4.hpp>

#include "component_store.hpp"
#include "hierarchy.hpp"

namespace orlrig
{

// A transform node key deliberately keeps the component and scene-object
// namespaces separate.  Scene-object IDs are owned by the viewer document;
// this neutral key lets the reusable runtime planner consume them without
// depending on SceneModel or the renderer.
enum class TransformNodeKind : std::uint8_t {
    Joint,
    Locator,
    SceneObject,
};

struct TransformNodeKey {
    TransformNodeKind kind = TransformNodeKind::Locator;
    std::uint64_t value = 0;

    friend bool operator==(const TransformNodeKey&,
        const TransformNodeKey&) = default;
};

struct TransformNodeKeyHash {
    std::size_t operator()(const TransformNodeKey& key) const noexcept {
        return std::hash<std::uint64_t>{}(key.value)
            ^ (std::hash<std::uint8_t>{}(
                static_cast<std::uint8_t>(key.kind))
                + 0x9e3779b97f4a7c15ULL
                + (key.value << 6) + (key.value >> 2));
    }
};

struct MixedTransformNodeSpec {
    TransformNodeKey key;
    std::optional<TransformNodeKey> parent;
    glm::mat4 local_offset{1.0f};
    bool inherit_translation = true;
    bool inherit_rotation = true;
    bool inherit_scale = true;
};

struct MixedTransformNode {
    TransformNodeKey key;
    std::int64_t parent_index = -1;
    glm::mat4 local_offset{1.0f};
    bool inherit_translation = true;
    bool inherit_rotation = true;
    bool inherit_scale = true;
};

struct MixedTransformHierarchyPlan {
    std::uint64_t topology_revision = 0;
    std::uint64_t relation_revision = 0;
    std::vector<MixedTransformNode> nodes;
    std::vector<std::size_t> order;
    std::vector<std::uint32_t> level_offsets;
    std::vector<std::size_t> level_nodes;

    std::optional<std::size_t> node_index(TransformNodeKey key) const;
};

struct MixedTransformHierarchyCompileResult {
    std::optional<MixedTransformHierarchyPlan> plan;
    std::vector<std::string> errors;

    explicit operator bool() const {
        return plan.has_value() && errors.empty();
    }
};

struct TransformNode {
    ComponentId id;
    ComponentKind kind = ComponentKind::Locator;
    std::int64_t packed_index = -1;
    std::int64_t parent_index = -1;
    glm::mat4 local_offset{1.0f};
    bool inherit_translation = true;
    bool inherit_rotation = true;
    bool inherit_scale = true;
};

struct TransformHierarchyPlan {
    std::uint64_t topology_revision = 0;
    std::uint64_t relation_revision = 0;
    std::vector<TransformNode> nodes;
    std::vector<std::size_t> order;
    std::vector<std::uint32_t> level_offsets;
    std::vector<std::size_t> level_nodes;

    std::optional<std::size_t> node_index(ComponentId id) const;
};

struct TransformHierarchyCompileResult {
    std::optional<TransformHierarchyPlan> plan;
    std::vector<std::string> errors;

    explicit operator bool() const {
        return plan.has_value() && errors.empty();
    }
};

// Selects the part of a parent transform that a child inherits.  Keeping
// this operation shared by authoring (maintain-world bind) and runtime
// evaluation avoids subtly different offset semantics for partial
// translation/rotation/scale inheritance.
glm::mat4 inherited_parent_matrix(
    const glm::mat4& parent,
    bool inherit_translation,
    bool inherit_rotation,
    bool inherit_scale);

TransformHierarchyCompileResult compile_transform_hierarchy_plan(
    const ComponentStore& components,
    const HierarchyPlan& joints);

MixedTransformHierarchyCompileResult compile_mixed_transform_hierarchy_plan(
    std::vector<MixedTransformNodeSpec> specs,
    std::uint64_t topology_revision = 0,
    std::uint64_t relation_revision = 0);

// Evaluate a mixed plan from local/world input matrices in plan-node order.
// The caller supplies joint local matrices, locator local values, and scene
// object authored local transforms; the planner only applies parent relations
// and inheritance.  It therefore remains usable by headless and GUI hosts.
bool evaluate_mixed_transform_hierarchy(
    const MixedTransformHierarchyPlan& plan,
    const std::vector<glm::mat4>& local_matrices,
    std::vector<glm::mat4>* world_matrices,
    std::string* error = nullptr);

bool evaluate_mixed_transform_hierarchy(
    const MixedTransformHierarchyPlan& plan,
    const std::vector<glm::mat4>& local_matrices,
    const std::vector<TransformNodeKey>& preserve_world,
    std::vector<glm::mat4>* world_matrices,
    std::string* error = nullptr);

// Materializes the final base transform for every locator.  Joint matrices
// are returned in packed-joint order and locator matrices in
// packed-locator order.  The caller may then refresh the scene input arena;
// no relation metadata is written into either runtime ABI.
bool evaluate_transform_hierarchy(
    const TransformHierarchyPlan& plan,
    const HierarchyPlan& joints,
    const ComponentStore& components,
    std::vector<glm::mat4>* joint_world,
    std::vector<glm::mat4>* locator_world,
    std::string* error = nullptr);

// Variant used by segmented runtime evaluation.  Locators already finalized
// by an earlier constraint segment are preserved as parent inputs while
// their not-yet-written descendants receive a fresh hierarchy base result.
bool evaluate_transform_hierarchy(
    const TransformHierarchyPlan& plan,
    const HierarchyPlan& joints,
    const ComponentStore& components,
    const std::vector<ComponentId>& preserve_locators,
    std::vector<glm::mat4>* joint_world,
    std::vector<glm::mat4>* locator_world,
    std::string* error = nullptr);

} // namespace orlrig
