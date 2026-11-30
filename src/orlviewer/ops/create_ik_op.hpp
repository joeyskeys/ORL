#pragma once

#include <iostream>

#include "component_manager.hpp"
#include "scriptable_ops.hpp"
#include "selection.hpp"
#include "vp_operation.hpp"

namespace ORL
{

// Immediate two-bone IK: select the end joint, press I. Creates a curve
// target and polygon pole the user can move with G. The solver owns
// root/mid rotation.
class CreateIkOp : public VpOperation<CreateIkOp> {
public:
    CreateIkOp(ComponentManager& components, Selection& selection)
        : components(components)
        , selection(selection)
    {
    }

    void on_eval(const InputEvent&) {
        const ComponentId end_id = selected_joint();
        if (!end_id) {
            std::cerr << "IK: select the end joint of a two-bone chain\n";
            return;
        }

        ComponentId constraint;
        ComponentId target_controller;
        ComponentId pole_controller;
        std::string error;
        if (!create_two_bone_ik(
                components, end_id, &constraint, &target_controller,
                &pole_controller, &error))
        {
            std::cerr << "IK: " << error << '\n';
            return;
        }

        selection.replace(SelectionRef::controller(target_controller));
        const auto* end_meta = components.find(end_id);
        const auto* target_meta = components.find(target_controller);
        const auto* pole_meta = components.find(pole_controller);
        std::cout << "IK two-bone: "
            << (end_meta != nullptr ? end_meta->name : "?")
            << " -> " << (target_meta != nullptr ? target_meta->name : "?")
            << " (pole " << (pole_meta != nullptr ? pole_meta->name : "?")
            << ")\n";
        (void)constraint;
    }

private:
    ComponentId selected_joint() const {
        const auto* focus = selection.focus();
        if (focus != nullptr && focus->kind == SelectionRef::Kind::Joint) {
            return focus->component;
        }
        ComponentId id{};
        for (const auto& ref : selection.refs()) {
            if (ref.kind == SelectionRef::Kind::Joint) {
                id = ref.component;
            }
        }
        return id;
    }

    ComponentManager& components;
    Selection& selection;
};

} // namespace ORL
