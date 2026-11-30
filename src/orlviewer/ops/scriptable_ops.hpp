#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "component_manager.hpp"

namespace ORL
{

enum class MirrorAxis {
    X,
    Y,
    Z,
};

bool parse_mirror_axis(std::string_view text, MirrorAxis& axis,
    std::string* error = nullptr);

// Mirror the listed joints and their descendant subtrees across a world axis.
// Returns the newly created joint ids in creation order.
bool mirror_joints(
    ComponentManager& components,
    const std::vector<ComponentId>& selected_joints,
    MirrorAxis axis,
    std::vector<ComponentId>* created = nullptr,
    std::string* error = nullptr);

// Create a Maya-style two-bone IK setup for the selected end joint.
bool create_two_bone_ik(
    ComponentManager& components,
    ComponentId end_joint,
    ComponentId* constraint_id = nullptr,
    ComponentId* target_controller = nullptr,
    ComponentId* pole_controller = nullptr,
    std::string* error = nullptr);

} // namespace ORL
