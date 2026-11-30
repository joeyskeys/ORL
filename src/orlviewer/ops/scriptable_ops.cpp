#include "scriptable_ops.hpp"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include <glm/geometric.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

#include "../../orlexec/orlrig/ik.hpp"
#include "comps/controller.hpp"

namespace ORL
{
namespace
{

bool set_error(std::string* error, std::string message) {
    if (error != nullptr) {
        *error = std::move(message);
    }
    return false;
}

glm::vec3 mirrored_position(const glm::vec3& position, MirrorAxis axis) {
    glm::vec3 mirrored = position;
    switch (axis) {
    case MirrorAxis::X:
        mirrored.x = -mirrored.x;
        break;
    case MirrorAxis::Y:
        mirrored.y = -mirrored.y;
        break;
    case MirrorAxis::Z:
        mirrored.z = -mirrored.z;
        break;
    }
    return mirrored;
}

std::string unique_joint_name(
    const ComponentManager& components, std::string_view source)
{
    const std::string base = std::string{source} + "_mirror";
    for (std::size_t suffix = 1;; ++suffix) {
        const std::string candidate = suffix == 1
            ? base
            : base + std::to_string(suffix);
        if (!components.contains(candidate)) {
            return candidate;
        }
    }
}

std::string unique_name(
    const ComponentManager& components, std::string prefix)
{
    for (std::size_t index = 1;; ++index) {
        const std::string name = prefix + std::to_string(index);
        if (!components.contains(name)) {
            return name;
        }
    }
}

struct IkHandle {
    ComponentId locator;
    ComponentId controller;
};

IkHandle create_ik_handle(
    ComponentManager& components,
    const char* prefix,
    const glm::vec3& world,
    orlviewer::ControllerShape shape)
{
    const auto locator = components.create_locator(
        unique_name(components, std::string{prefix} + "_locator"),
        orlrig::make_locator(world));
    if (!locator) {
        return {};
    }
    const auto controller = components.create_controller(
        unique_name(components, prefix),
        orlrig::make_controller(world),
        shape);
    if (!controller
        || !components.attach_controller(controller, locator))
    {
        if (controller) {
            components.destroy(controller);
        }
        components.destroy(locator);
        return {};
    }
    return {locator, controller};
}

bool has_ik(const ComponentManager& components, ComponentId end) {
    bool found = false;
    components.for_each([&](const Component& meta) {
        if (meta.kind != ComponentKind::Constraint) {
            return;
        }
        const auto* data = components.constraint(meta.id);
        if (data != nullptr && data->bound && data->end == end) {
            found = true;
        }
    });
    return found;
}

} // namespace

bool parse_mirror_axis(std::string_view text, MirrorAxis& axis,
    std::string* error)
{
    std::string value(text);
    for (char& c : value) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    if (value == "x") {
        axis = MirrorAxis::X;
        return true;
    }
    if (value == "y") {
        axis = MirrorAxis::Y;
        return true;
    }
    if (value == "z") {
        axis = MirrorAxis::Z;
        return true;
    }
    return set_error(error,
        "Mirror axis must be 'x', 'y', or 'z'");
}

bool mirror_joints(
    ComponentManager& components,
    const std::vector<ComponentId>& selected_joints,
    MirrorAxis axis,
    std::vector<ComponentId>* created,
    std::string* error)
{
    if (selected_joints.empty()) {
        return set_error(error, "Select one or more joints first");
    }

    std::vector<ComponentId> selected_ids;
    selected_ids.reserve(selected_joints.size());
    for (const auto id : selected_joints) {
        if (components.joint(id) == nullptr) {
            return set_error(error, "Selection contains an unavailable joint");
        }
        if (std::find(selected_ids.begin(), selected_ids.end(), id)
            == selected_ids.end())
        {
            selected_ids.push_back(id);
        }
    }

    const auto packed = components.packed_joints();
    const auto ids = components.packed_joint_ids();
    if (packed.empty() || packed.size() != ids.size()) {
        return set_error(error, "No valid joints are selected");
    }

    std::vector<bool> copied(packed.size(), false);
    for (const auto id : selected_ids) {
        const auto found = std::find(ids.begin(), ids.end(), id);
        if (found == ids.end()) {
            return set_error(error, "Selection contains an unavailable joint");
        }
        copied[static_cast<std::size_t>(
            std::distance(ids.begin(), found))] = true;
    }

    bool changed = true;
    while (changed) {
        changed = false;
        for (std::size_t index = 0; index < packed.size(); ++index) {
            if (copied[index]) {
                continue;
            }
            const auto parent = packed[index].parent;
            if (parent >= 0
                && static_cast<std::size_t>(parent) < copied.size()
                && copied[static_cast<std::size_t>(parent)])
            {
                copied[index] = true;
                changed = true;
            }
        }
    }

    std::vector<std::size_t> copy_indices;
    copy_indices.reserve(packed.size());
    for (std::size_t index = 0; index < packed.size(); ++index) {
        if (copied[index]) {
            copy_indices.push_back(index);
        }
    }

    std::vector<ComponentId> copied_ids(packed.size());
    std::vector<ComponentId> created_ids;
    created_ids.reserve(copy_indices.size());

    const auto rollback = [&] {
        for (auto it = created_ids.rbegin(); it != created_ids.rend(); ++it) {
            components.destroy_joint_recursive(*it);
        }
    };

    std::vector<std::size_t> pending = copy_indices;
    while (!pending.empty()) {
        bool progress = false;
        for (auto it = pending.begin(); it != pending.end();) {
            const std::size_t index = *it;
            const auto original_parent = packed[index].parent;
            if (original_parent >= 0
                && static_cast<std::size_t>(original_parent) < copied.size()
                && copied[static_cast<std::size_t>(original_parent)]
                && !copied_ids[static_cast<std::size_t>(original_parent)])
            {
                ++it;
                continue;
            }

            std::int64_t parent_index = -1;
            if (original_parent >= 0
                && static_cast<std::size_t>(original_parent) < packed.size())
            {
                if (copied[static_cast<std::size_t>(original_parent)]) {
                    const auto parent_id =
                        copied_ids[static_cast<std::size_t>(original_parent)];
                    parent_index = components.joint_index(parent_id);
                    if (parent_index < 0) {
                        rollback();
                        return set_error(error,
                            "Mirrored parent joint is unavailable");
                    }
                }
                else {
                    parent_index = original_parent;
                }
            }

            auto current = components.packed_joints();
            if (parent_index >= 0
                && static_cast<std::size_t>(parent_index) >= current.size())
            {
                rollback();
                return set_error(error, "Mirrored joint parent is invalid");
            }

            const glm::vec3 original_world = glm::vec3{
                orlviewer::joint_world_matrix(packed, index)[3]};
            const glm::vec3 mirrored_world =
                mirrored_position(original_world, axis);
            const glm::vec3 local = orlviewer::world_to_local(
                current, parent_index, mirrored_world);

            auto joint = packed[index];
            joint.parent = parent_index;
            joint.selected = 0;
            joint.translation[0] = local.x;
            joint.translation[1] = local.y;
            joint.translation[2] = local.z;
            joint.translation[3] = 0.0;

            const auto* meta = components.find(ids[index]);
            const std::string source_name = meta != nullptr
                ? meta->name : std::string{"joint"};
            const auto id = components.create_joint(
                unique_joint_name(components, source_name), std::move(joint));
            if (!id) {
                rollback();
                return set_error(error, "Failed to create mirrored joint");
            }

            copied_ids[index] = id;
            created_ids.push_back(id);
            it = pending.erase(it);
            progress = true;
        }

        if (!progress) {
            rollback();
            return set_error(error,
                "Joint hierarchy contains an invalid cycle");
        }
    }

    if (created != nullptr) {
        *created = std::move(created_ids);
    }
    return true;
}

bool create_two_bone_ik(
    ComponentManager& components,
    ComponentId end_joint,
    ComponentId* constraint_id,
    ComponentId* target_controller,
    ComponentId* pole_controller,
    std::string* error)
{
    if (components.joint(end_joint) == nullptr) {
        return set_error(error, "End joint is unavailable");
    }
    if (has_ik(components, end_joint)) {
        return set_error(error, "That end already has a two-bone solver");
    }

    const auto end_index = components.joint_index(end_joint);
    const auto packed = components.packed_joints();
    if (end_index < 0
        || static_cast<std::size_t>(end_index) >= packed.size())
    {
        return set_error(error, "End joint is unavailable");
    }

    const auto chain = orlrig::make_two_bone_chain(packed, end_index);
    if (!chain.has_value()) {
        return set_error(error, "End joint needs a parent and grandparent");
    }

    const auto ids = components.packed_joint_ids();
    const ComponentId root_id = ids[static_cast<std::size_t>(chain->root)];
    const ComponentId mid_id = ids[static_cast<std::size_t>(chain->mid)];

    const auto target = create_ik_handle(
        components, "ik_target", chain->end_world,
        orlviewer::ControllerShape::Curve);
    const auto pole = create_ik_handle(
        components, "ik_pole",
        orlrig::pole_position(
            chain->root_world, chain->mid_world, chain->end_world),
        orlviewer::ControllerShape::Polygon);
    if (!target.locator || !pole.locator) {
        if (target.controller) {
            components.destroy(target.controller);
        }
        if (target.locator) {
            components.destroy(target.locator);
        }
        if (pole.controller) {
            components.destroy(pole.controller);
        }
        if (pole.locator) {
            components.destroy(pole.locator);
        }
        return set_error(error, "Failed to create IK controllers");
    }

    ConstraintData data;
    data.type = "ik_two_bone";
    data.root = root_id;
    data.mid = mid_id;
    data.end = end_joint;
    data.target = target.locator;
    data.pole = pole.locator;
    data.bound = true;

    const auto created = components.create_constraint(
        unique_name(components, "ik_two_bone"), data);
    if (!created) {
        components.destroy(target.controller);
        components.destroy(target.locator);
        components.destroy(pole.controller);
        components.destroy(pole.locator);
        return set_error(error, "Failed to create IK constraint");
    }

    if (constraint_id != nullptr) {
        *constraint_id = created;
    }
    if (target_controller != nullptr) {
        *target_controller = target.controller;
    }
    if (pole_controller != nullptr) {
        *pole_controller = pole.controller;
    }
    return true;
}

} // namespace ORL
