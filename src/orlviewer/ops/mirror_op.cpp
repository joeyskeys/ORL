#include "mirror_op.hpp"

#include <iostream>
#include <vector>

#include "scriptable_ops.hpp"

namespace ORL
{

MirrorOp::Axis MirrorOp::axis_for_key(vkkk::Key key) {
    switch (key) {
    case vkkk::Key::X:
        return Axis::X;
    case vkkk::Key::Y:
        return Axis::Y;
    case vkkk::Key::Z:
        return Axis::Z;
    default:
        return Axis::None;
    }
}

void MirrorOp::on_enter() {
    active_ = true;
    std::cout << "Mirror: press X, Y, or Z to choose the mirror plane\n";
}

void MirrorOp::on_eval(const InputEvent& event) {
    if (!active_
        || event.kind != InputEvent::Kind::Key
        || event.action != vkkk::InputAction::Press)
    {
        return;
    }

    const auto axis = axis_for_key(event.key);
    if (axis == Axis::None) {
        return;
    }
    mirror(axis);
    active_ = false;
}

void MirrorOp::on_confirm() {
    // Mirroring is confirmed by the axis key, not by a mouse click.
}

void MirrorOp::on_cancel() {
    if (active_) {
        std::cout << "Mirror: cancelled\n";
    }
    active_ = false;
}

bool MirrorOp::mirror(Axis axis) {
    MirrorAxis scriptable_axis = MirrorAxis::X;
    switch (axis) {
    case Axis::X:
        scriptable_axis = MirrorAxis::X;
        break;
    case Axis::Y:
        scriptable_axis = MirrorAxis::Y;
        break;
    case Axis::Z:
        scriptable_axis = MirrorAxis::Z;
        break;
    case Axis::None:
        return false;
    }

    std::vector<ComponentId> selected_ids;
    for (const auto& ref : selection.refs()) {
        if (ref.kind != SelectionRef::Kind::Joint) {
            std::cout << "Mirror: only joint selections are supported\n";
            return false;
        }
        selected_ids.push_back(ref.component);
    }

    std::vector<ComponentId> created;
    std::string error;
    if (!mirror_joints(
            components, selected_ids, scriptable_axis, &created, &error))
    {
        std::cout << "Mirror: " << error << '\n';
        return false;
    }

    selection.clear();
    // Keep the mirrored root as the active focus while retaining the whole
    // copied hierarchy in the selection.
    for (auto it = created.rbegin(); it != created.rend(); ++it) {
        const auto id = *it;
        selection.add(SelectionRef::joint(id));
    }

    std::cout << "Mirrored " << created.size() << " joint"
              << (created.size() == 1 ? "" : "s") << '\n';
    return true;
}

} // namespace ORL
