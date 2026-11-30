#include <optional>
#include <string>
#include <vector>

#include <nanobind/nanobind.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include "convert.hpp"
#include "ops_session.hpp"

namespace nb = nanobind;
using namespace ORL::python;

NB_MODULE(_orlviewer, m) {
    m.doc() = "ORL viewer ops bindings. Core ORL types stay internal; "
              "scripts pass Python floats, lists, and tuples.";

    nb::class_<ComponentRef>(m, "ComponentRef")
        .def_ro("id", &ComponentRef::id)
        .def_ro("name", &ComponentRef::name)
        .def_ro("kind", &ComponentRef::kind)
        .def("__repr__", [](const ComponentRef& value) {
            return "ComponentRef(id=" + std::to_string(value.id)
                + ", name='" + value.name
                + "', kind='" + value.kind + "')";
        });

    nb::class_<OpsSession>(m, "Session")
        .def(nb::init<>(),
            "Create an in-memory viewer ops session.")
        .def(nb::init<std::string>(),
            nb::arg("backend") = "cpu",
            "Create a renderer-independent batch session.")
        .def_prop_ro("backend",
            [](const OpsSession& self) { return self.backend(); })
        .def("new_project", &OpsSession::new_project,
            "Reset the headless session to an empty project.")
        .def("save", &OpsSession::save, nb::arg("path"),
            "Save the shared logical project state to JSON.")
        .def("load", &OpsSession::load, nb::arg("path"),
            "Load shared logical project state from JSON.")

        .def("create_joint",
            [](OpsSession& self,
                const std::optional<std::string>& name,
                const std::optional<nb::object>& translation,
                const std::optional<float>& x,
                const std::optional<float>& y,
                const std::optional<float>& z,
                const std::optional<std::string>& parent)
            {
                return self.create_joint(
                    name,
                    vec3_from_args(translation, x, y, z),
                    parent);
            },
            nb::arg("name") = nb::none(),
            nb::arg("translation") = nb::none(),
            nb::arg("x") = nb::none(),
            nb::arg("y") = nb::none(),
            nb::arg("z") = nb::none(),
            nb::arg("parent") = nb::none(),
            "Create a joint.\n\n"
            "Examples:\n"
            "  session.create_joint()\n"
            "  session.create_joint(name='root', translation=(0, 1, 0))\n"
            "  session.create_joint(name='spine', x=0, y=2, z=0, parent='root')")
        .def("create_joint",
            [](OpsSession& self, float x, float y, float z,
                const std::optional<std::string>& parent)
            {
                return self.create_joint(std::nullopt, {x, y, z}, parent);
            },
            nb::arg("x"), nb::arg("y"), nb::arg("z"),
            nb::arg("parent") = nb::none())
        .def("create_joint",
            [](OpsSession& self, const std::string& name,
                float x, float y, float z,
                const std::optional<std::string>& parent)
            {
                return self.create_joint(name, {x, y, z}, parent);
            },
            nb::arg("name"), nb::arg("x"), nb::arg("y"), nb::arg("z"),
            nb::arg("parent") = nb::none())
        .def("create_joint",
            [](OpsSession& self, const nb::object& translation,
                const std::optional<std::string>& parent)
            {
                return self.create_joint(
                    std::nullopt, vec3_from_object(translation), parent);
            },
            nb::arg("translation"), nb::arg("parent") = nb::none())
        .def("create_joint",
            [](OpsSession& self, const std::string& name,
                const nb::object& translation,
                const std::optional<std::string>& parent)
            {
                return self.create_joint(
                    name, vec3_from_object(translation), parent);
            },
            nb::arg("name"), nb::arg("translation"),
            nb::arg("parent") = nb::none())

        .def("create_locator",
            [](OpsSession& self,
                const std::optional<std::string>& name,
                const std::optional<nb::object>& translation,
                const std::optional<float>& x,
                const std::optional<float>& y,
                const std::optional<float>& z)
            {
                return self.create_locator(
                    name, vec3_from_args(translation, x, y, z));
            },
            nb::arg("name") = nb::none(),
            nb::arg("translation") = nb::none(),
            nb::arg("x") = nb::none(),
            nb::arg("y") = nb::none(),
            nb::arg("z") = nb::none(),
            "Create a locator at a world-space position.")
        .def("create_locator",
            [](OpsSession& self, float x, float y, float z)
            {
                return self.create_locator(std::nullopt, {x, y, z});
            },
            nb::arg("x"), nb::arg("y"), nb::arg("z"))
        .def("create_locator",
            [](OpsSession& self, const std::string& name,
                float x, float y, float z)
            {
                return self.create_locator(name, {x, y, z});
            },
            nb::arg("name"), nb::arg("x"), nb::arg("y"), nb::arg("z"))
        .def("create_locator",
            [](OpsSession& self, const nb::object& translation)
            {
                return self.create_locator(
                    std::nullopt, vec3_from_object(translation));
            },
            nb::arg("translation"))
        .def("create_locator",
            [](OpsSession& self, const std::string& name,
                const nb::object& translation)
            {
                return self.create_locator(
                    name, vec3_from_object(translation));
            },
            nb::arg("name"), nb::arg("translation"))

        .def("create_controller",
            [](OpsSession& self,
                const std::optional<std::string>& name,
                const std::optional<nb::object>& translation,
                const std::optional<float>& x,
                const std::optional<float>& y,
                const std::optional<float>& z,
                const std::string& shape)
            {
                return self.create_controller(
                    name, vec3_from_args(translation, x, y, z), shape);
            },
            nb::arg("name") = nb::none(),
            nb::arg("translation") = nb::none(),
            nb::arg("x") = nb::none(),
            nb::arg("y") = nb::none(),
            nb::arg("z") = nb::none(),
            nb::arg("shape") = "circle",
            "Create a controller. shape: circle|curve|polygon.")
        .def("create_controller",
            [](OpsSession& self, float x, float y, float z,
                const std::string& shape)
            {
                return self.create_controller(
                    std::nullopt, {x, y, z}, shape);
            },
            nb::arg("x"), nb::arg("y"), nb::arg("z"),
            nb::arg("shape") = "circle")
        .def("create_controller",
            [](OpsSession& self, const std::string& name,
                float x, float y, float z, const std::string& shape)
            {
                return self.create_controller(name, {x, y, z}, shape);
            },
            nb::arg("name"), nb::arg("x"), nb::arg("y"), nb::arg("z"),
            nb::arg("shape") = "circle")
        .def("create_controller",
            [](OpsSession& self, const nb::object& translation,
                const std::string& shape)
            {
                return self.create_controller(
                    std::nullopt, vec3_from_object(translation), shape);
            },
            nb::arg("translation"), nb::arg("shape") = "circle")
        .def("create_controller",
            [](OpsSession& self, const std::string& name,
                const nb::object& translation, const std::string& shape)
            {
                return self.create_controller(
                    name, vec3_from_object(translation), shape);
            },
            nb::arg("name"), nb::arg("translation"),
            nb::arg("shape") = "circle")

        .def("create_ik", &OpsSession::create_ik,
            nb::arg("end_joint"),
            "Create a two-bone IK setup for the given end joint name.")
        .def("attach_controller", &OpsSession::attach_controller,
            nb::arg("controller"), nb::arg("target"))
        .def("detach_controller", &OpsSession::detach_controller,
            nb::arg("controller"))
        .def("set_joint_parent", &OpsSession::set_joint_parent,
            nb::arg("child"),
            nb::arg("parent") = nb::none(),
            nb::arg("maintain_world") = true,
            "Reparent a joint. Pass parent=None to unparent.")
        .def("select",
            [](OpsSession& self, const std::string& name, bool add) {
                return self.select({name}, add);
            },
            nb::arg("names"), nb::arg("add") = false)
        .def("select",
            [](OpsSession& self, const std::vector<std::string>& names,
                bool add) {
                return self.select(names, add);
            },
            nb::arg("names"), nb::arg("add") = false,
            "Select components by name. names may be a string or list.")
        .def("clear_selection", &OpsSession::clear_selection)
        .def("selection", &OpsSession::selection)
        .def("mirror", &OpsSession::mirror,
            nb::arg("axis"),
            "Mirror the selected joints across 'x', 'y', or 'z'.")
        .def("delete",
            [](OpsSession& self) {
                return self.delete_selection();
            },
            "Delete the current selection.")
        .def("delete",
            [](OpsSession& self, const std::string& name) {
                return self.delete_names({name});
            },
            nb::arg("names"))
        .def("delete",
            [](OpsSession& self, const std::vector<std::string>& names) {
                return self.delete_names(names);
            },
            nb::arg("names"),
            "Delete by name or name list.")
        .def("delete_selection", &OpsSession::delete_selection)
        .def("clear", &OpsSession::clear,
            "Clear joints, locators, controllers, constraints, and curves.")
        .def("list", &OpsSession::list,
            nb::arg("kind") = "",
            "List components. Optional kind filter: joint|locator|controller|...")
        .def("find", &OpsSession::find, nb::arg("name"))
        .def("joint_world_translation",
            &OpsSession::joint_world_translation, nb::arg("name"),
            "Return (x, y, z) world translation for a joint.")
        .def("locator_translation",
            &OpsSession::locator_translation, nb::arg("name"),
            "Return (x, y, z) world translation for a locator.");
}
