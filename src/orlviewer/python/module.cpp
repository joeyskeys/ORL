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
#include "scene_query_python.hpp"

namespace nb = nanobind;
using namespace ORL::python;

namespace
{

ORL::viewer_core::QueryValue python_to_query_value(const nb::handle& value) {
    if (value.is_none()) {
        return ORL::viewer_core::QueryValue{nullptr};
    }
    if (nb::isinstance<nb::bool_>(value)) {
        return ORL::viewer_core::QueryValue{nb::cast<bool>(value)};
    }
    if (nb::isinstance<nb::int_>(value)) {
        return ORL::viewer_core::QueryValue{
            static_cast<std::int64_t>(nb::cast<long long>(value))};
    }
    if (nb::isinstance<nb::float_>(value)) {
        return ORL::viewer_core::QueryValue{
            static_cast<double>(nb::cast<double>(value))};
    }
    if (nb::isinstance<nb::str>(value)) {
        return ORL::viewer_core::QueryValue{
            nb::cast<std::string>(value)};
    }
    if (nb::isinstance<nb::dict>(value)) {
        ORL::viewer_core::QueryValue::Object result;
        const nb::dict dictionary = nb::borrow<nb::dict>(value);
        for (auto item : dictionary) {
            result.emplace(
                nb::cast<std::string>(item.first),
                python_to_query_value(item.second));
        }
        return ORL::viewer_core::QueryValue{std::move(result)};
    }
    if (nb::isinstance<nb::list>(value)
        || nb::isinstance<nb::tuple>(value))
    {
        ORL::viewer_core::QueryValue::Array result;
        const nb::sequence sequence = nb::borrow<nb::sequence>(value);
        result.reserve(static_cast<std::size_t>(nb::len(sequence)));
        for (const auto item : sequence) {
            result.emplace_back(python_to_query_value(item));
        }
        return ORL::viewer_core::QueryValue{std::move(result)};
    }
    throw nb::type_error(
        "Expected a Python scalar, list, tuple, or dictionary");
}

} // namespace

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

    nb::class_<GraphNodeRef>(m, "GraphNodeRef")
        .def_ro("stage", &GraphNodeRef::stage)
        .def_ro("id", &GraphNodeRef::id)
        .def_ro("definition", &GraphNodeRef::definition)
        .def_ro("name", &GraphNodeRef::name)
        .def("__repr__", [](const GraphNodeRef& value) {
            return "GraphNodeRef(stage='" + value.stage
                + "', id='" + value.id
                + "', definition='" + value.definition + "')";
        });

    nb::class_<OpsSession>(m, "Session")
        .def(nb::init<>(),
            "Create an in-memory viewer ops session.")
        .def(nb::init<std::string>(),
            nb::arg("backend") = "cpu",
            "Create a renderer-independent batch session.")
        .def_prop_ro("backend",
            [](const OpsSession& self) { return self.backend(); })
        .def_prop_rw("preserve_ram_mesh",
            [](const OpsSession& self) { return self.preserve_ram_mesh(); },
            [](OpsSession& self, bool preserve) {
                self.set_preserve_ram_mesh(preserve);
            },
            "Keep the CUDA rest-mesh RAM copy after GPU upload. Default is false.")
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
        .def("rename", &OpsSession::rename,
            nb::arg("name"), nb::arg("new_name"),
            "Rename a component while preserving its stable ID.")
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
            "Return (x, y, z) world translation for a locator.")

    // Canonical scene-query surface. These methods intentionally return only
    // Python-native dictionaries/lists; the C++ DTOs and matrix convention
    // stay private to the binding/core boundary.
        .def("get_session_info",
            [](OpsSession& self) {
                return query_value_to_python(
                    ORL::viewer_core::to_session_info_value(
                        self.scene_snapshot()));
            },
            "Return canonical session metadata, including epoch and revision.")
        .def("get_scene_snapshot",
            [](OpsSession& self, bool include_data) {
                return query_value_to_python(
                    ORL::viewer_core::to_query_value(
                        self.scene_snapshot(include_data)));
            },
            nb::arg("include_data") = false,
            "Return the complete renderer-independent scene snapshot.")
        .def("list_components",
            [](OpsSession& self,
                const std::string& kind,
                bool include_data) {
                nb::list result;
                for (const auto& component :
                    self.query_components(kind, include_data))
                {
                    result.append(query_value_to_python(
                        ORL::viewer_core::to_query_value(component)));
                }
                return result;
            },
            nb::arg("kind") = "",
            nb::arg("include_data") = false,
            "List rich component payloads in deterministic name/ID order.")
        .def("get_component",
            [](OpsSession& self,
                const std::string& selector,
                bool include_data) -> nb::object {
                const auto component =
                    self.query_component(selector, include_data);
                if (!component.has_value()) {
                    return nb::none();
                }
                return query_value_to_python(
                    ORL::viewer_core::to_query_value(*component));
            },
            nb::arg("selector"),
            nb::arg("include_data") = false,
            "Get a rich component by name or stable numeric ID.")
        .def("get_selection",
            [](OpsSession& self) {
                nb::list result;
                for (const auto& ref : self.query_selection()) {
                    result.append(query_value_to_python(
                        ORL::viewer_core::to_query_value(ref)));
                }
                return result;
            },
            "Return the current selection as resolved component references.")
        .def("get_roles",
            [](OpsSession& self) {
                nb::list result;
                for (const auto& role : self.query_roles()) {
                    result.append(query_value_to_python(
                        ORL::viewer_core::to_query_value(role)));
                }
                return result;
            },
            "Return named component roles in deterministic order.")
        .def("get_scene_meshes",
            [](OpsSession& self, bool include_data) {
                nb::list result;
                for (const auto& mesh :
                    self.query_scene_meshes(include_data))
                {
                    result.append(query_value_to_python(
                        ORL::viewer_core::to_query_value(mesh)));
                }
                return result;
            },
            nb::arg("include_data") = false,
            "Return scene mesh metadata and optional mesh arrays.")
        .def("add_mesh", &OpsSession::add_mesh,
            nb::arg("name"), nb::arg("positions"), nb::arg("indices"),
            "Add a mesh from rest positions and triangle indices.")
        .def("evaluate", &OpsSession::evaluate,
            "Evaluate solvers, weights, and deformers for this session.")
        .def("get_mesh_positions", &OpsSession::mesh_positions,
            nb::arg("mesh_id"), nb::arg("evaluated") = false,
            "Return rest or evaluated mesh positions.")
        .def("get_scene_objects",
            [](OpsSession& self) {
                nb::list result;
                for (const auto& object : self.query_scene_objects()) {
                    result.append(query_value_to_python(
                        ORL::viewer_core::to_query_value(object)));
                }
                return result;
            },
            "Return logical scene objects and model matrices.")
        .def("get_graph",
            [](const OpsSession& self, const std::string& stage) {
                nb::list result;
                for (const auto& graph : self.query_graph(stage)) {
                    result.append(query_value_to_python(
                        ORL::viewer_core::to_query_value(graph)));
                }
                return result;
            },
            nb::arg("stage") = "",
            "Return authored solver/deformer graph metadata.")
        .def("get_graph_definitions",
            [](const OpsSession& self,
                const std::string& stage,
                bool include_hidden) {
                nb::list result;
                for (const auto& definition :
                    self.query_graph_definitions(stage, include_hidden))
                {
                    result.append(query_value_to_python(
                        ORL::viewer_core::to_query_value(definition)));
                }
                return result;
            },
            nb::arg("stage") = "",
            nb::arg("include_hidden") = false,
            "Return registered graph node definitions and ports.")
        .def("get_input_mappings",
            [](const OpsSession& self) {
                nb::list result;
                for (const auto& mapping :
                    self.query_input_mappings())
                {
                    result.append(query_value_to_python(
                        ORL::viewer_core::to_query_value(mapping)));
                }
                return result;
            },
            "Return authored graph-to-scene input mappings.")
        .def("reset_graph",
            &OpsSession::reset_graph,
            nb::arg("stage"),
            nb::arg("module_id") = nb::none(),
            "Reset one authored graph stage.")
        .def("set_graph_metadata",
            &OpsSession::set_graph_metadata,
            nb::arg("stage"),
            nb::arg("module_id") = nb::none(),
            nb::arg("language_version") = nb::none(),
            nb::arg("logical_abi_version") = nb::none(),
            "Update authored graph metadata.")
        .def("create_graph_node",
            [](OpsSession& self,
                const std::string& stage,
                const std::string& definition,
                const std::optional<std::string>& name,
                const std::optional<nb::object>& parameters,
                const std::optional<std::int64_t>& execution_order) {
                const auto values = parameters.has_value()
                    ? python_to_query_value(*parameters)
                    : ORL::viewer_core::QueryValue{
                        ORL::viewer_core::QueryValue::Object{}};
                return self.create_graph_node(
                    stage, definition, name, values, execution_order);
            },
            nb::arg("stage"),
            nb::arg("definition"),
            nb::arg("name") = nb::none(),
            nb::arg("parameters") = nb::none(),
            nb::arg("execution_order") = nb::none(),
            "Create a graph node from Python-native parameter values.")
        .def("delete_graph_node",
            &OpsSession::delete_graph_node,
            nb::arg("stage"), nb::arg("node"))
        .def("create_graph_input",
            [](OpsSession& self,
                const std::string& stage, const nb::object& spec) {
                return self.create_graph_input(
                    stage, python_to_query_value(spec));
            },
            nb::arg("stage"), nb::arg("spec"))
        .def("create_graph_output",
            [](OpsSession& self,
                const std::string& stage, const nb::object& spec) {
                return self.create_graph_output(
                    stage, python_to_query_value(spec));
            },
            nb::arg("stage"), nb::arg("spec"))
        .def("create_graph_resource",
            [](OpsSession& self,
                const std::string& stage, const nb::object& spec) {
                return self.create_graph_resource(
                    stage, python_to_query_value(spec));
            },
            nb::arg("stage"), nb::arg("spec"))
        .def("delete_graph_input",
            &OpsSession::delete_graph_input,
            nb::arg("stage"), nb::arg("input"))
        .def("delete_graph_output",
            &OpsSession::delete_graph_output,
            nb::arg("stage"), nb::arg("output"))
        .def("delete_graph_resource",
            &OpsSession::delete_graph_resource,
            nb::arg("stage"), nb::arg("resource"))
        .def("connect_graph",
            [](OpsSession& self,
                const std::string& stage, const nb::object& spec) {
                return self.connect_graph(
                    stage, python_to_query_value(spec));
            },
            nb::arg("stage"), nb::arg("spec"),
            "Add a typed graph connection.")
        .def("disconnect_graph",
            &OpsSession::disconnect_graph,
            nb::arg("stage"), nb::arg("connection_index"))
        .def("set_graph_node_parameter",
            [](OpsSession& self,
                const std::string& stage,
                const std::string& node,
                const std::string& parameter,
                const nb::object& value) {
                return self.set_graph_node_parameter(
                    stage, node, parameter,
                    python_to_query_value(value));
            },
            nb::arg("stage"), nb::arg("node"),
            nb::arg("parameter"), nb::arg("value"))
        .def("delete_graph_node_parameter",
            &OpsSession::delete_graph_node_parameter,
            nb::arg("stage"), nb::arg("node"),
            nb::arg("parameter"))
        .def("set_graph_parameter_mapping",
            [](OpsSession& self,
                const std::string& stage,
                const std::string& node,
                const nb::object& spec) {
                return self.set_graph_parameter_mapping(
                    stage, node, python_to_query_value(spec));
            },
            nb::arg("stage"), nb::arg("node"), nb::arg("spec"))
        .def("delete_graph_parameter_mapping",
            &OpsSession::delete_graph_parameter_mapping,
            nb::arg("stage"), nb::arg("node"),
            nb::arg("parameter"))
        .def("clear_graph_parameter_mappings",
            &OpsSession::clear_graph_parameter_mappings,
            nb::arg("stage"), nb::arg("node"))
        .def("map_graph_input",
            &OpsSession::map_graph_input,
            nb::arg("graph_input"), nb::arg("scene_input"))
        .def("map_graph_input_by_binding",
            &OpsSession::map_graph_input_by_binding,
            nb::arg("graph_binding"), nb::arg("scene_binding"))
        .def("unmap_graph_input",
            &OpsSession::unmap_graph_input,
            nb::arg("graph_input"))
        .def("clear_graph_input_mappings",
            &OpsSession::clear_graph_input_mappings);
}
