#include "embedded_python.hpp"

#include <array>
#include <cctype>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

// The conda environment ships python311.lib but not python311_d.lib. The
// Python Windows headers select the debug import library solely from
// _DEBUG, so hide that macro while importing the public declarations. The
// surrounding C++ translation unit remains a normal Debug build.
#if defined(_DEBUG)
#define ORL_PYTHON_DEBUG_WAS_DEFINED 1
#undef _DEBUG
#endif
#include <Python.h>
#if defined(ORL_PYTHON_DEBUG_WAS_DEFINED)
#define _DEBUG 1
#undef ORL_PYTHON_DEBUG_WAS_DEFINED
#endif

#include "../core/scene_query.hpp"
#include "../core/graph_authoring.hpp"

namespace ORL::python
{
namespace
{

using Commands = viewer_core::SemanticCommandFacade;
using ComponentId = Commands::ComponentId;

Commands* g_commands = nullptr;
viewer_headless::Session* g_session = nullptr;
bool g_module_registered = false;
EmbeddedLiveControlCallbacks* g_live_control_callbacks = nullptr;
EmbeddedViewportCaptureCallbacks* g_viewport_capture_callbacks = nullptr;
EmbeddedMeshBatchCallbacks* g_mesh_batch_callbacks = nullptr;

struct ModuleState {
    Commands* commands = nullptr;
    viewer_headless::Session* session = nullptr;
};

ModuleState* module_state(PyObject* self) {
    return static_cast<ModuleState*>(PyModule_GetState(self));
}

Commands* commands_from_module(PyObject* self) {
    auto* state = module_state(self);
    return state == nullptr ? nullptr : state->commands;
}

PyObject* runtime_error(const std::string& message) {
    PyErr_SetString(PyExc_RuntimeError, message.c_str());
    return nullptr;
}

PyObject* query_value_to_python(
    const viewer_core::QueryValue& value)
{
    return std::visit(
        [](const auto& current) -> PyObject* {
            using ValueType = std::decay_t<decltype(current)>;
            if constexpr (std::is_same_v<ValueType, std::monostate>) {
                Py_INCREF(Py_None);
                return Py_None;
            } else if constexpr (std::is_same_v<ValueType, bool>) {
                return PyBool_FromLong(current ? 1 : 0);
            } else if constexpr (std::is_same_v<ValueType, std::int64_t>) {
                return PyLong_FromLongLong(
                    static_cast<long long>(current));
            } else if constexpr (std::is_same_v<ValueType, std::uint64_t>) {
                return PyLong_FromUnsignedLongLong(
                    static_cast<unsigned long long>(current));
            } else if constexpr (std::is_same_v<ValueType, double>) {
                return PyFloat_FromDouble(current);
            } else if constexpr (std::is_same_v<ValueType, std::string>) {
                return PyUnicode_FromStringAndSize(
                    current.data(),
                    static_cast<Py_ssize_t>(current.size()));
            } else if constexpr (
                std::is_same_v<ValueType, viewer_core::QueryValue::Array>)
            {
                PyObject* result = PyList_New(0);
                if (result == nullptr) {
                    return nullptr;
                }
                for (const auto& item : current) {
                    PyObject* converted = query_value_to_python(item);
                    if (converted == nullptr
                        || PyList_Append(result, converted) != 0)
                    {
                        Py_XDECREF(converted);
                        Py_DECREF(result);
                        return nullptr;
                    }
                    Py_DECREF(converted);
                }
                return result;
            } else if constexpr (
                std::is_same_v<ValueType, viewer_core::QueryValue::Object>)
            {
                PyObject* result = PyDict_New();
                if (result == nullptr) {
                    return nullptr;
                }
                for (const auto& [key, item] : current) {
                    PyObject* converted = query_value_to_python(item);
                    if (converted == nullptr
                        || PyDict_SetItemString(
                            result, key.c_str(), converted) != 0)
                    {
                        Py_XDECREF(converted);
                        Py_DECREF(result);
                        return nullptr;
                    }
                    Py_DECREF(converted);
                }
                return result;
            } else {
                Py_INCREF(Py_None);
                return Py_None;
            }
        },
        value.value);
}

bool python_to_query_value(
    PyObject* value,
    viewer_core::QueryValue& result)
{
    if (value == Py_None) {
        result = viewer_core::QueryValue{nullptr};
        return true;
    }
    if (PyBool_Check(value)) {
        result = viewer_core::QueryValue{value == Py_True};
        return true;
    }
    if (PyLong_Check(value)) {
        const auto current = PyLong_AsLongLong(value);
        if (PyErr_Occurred()) {
            return false;
        }
        result = viewer_core::QueryValue{
            static_cast<std::int64_t>(current)};
        return true;
    }
    if (PyFloat_Check(value)) {
        result = viewer_core::QueryValue{PyFloat_AsDouble(value)};
        return !PyErr_Occurred();
    }
    if (PyUnicode_Check(value)) {
        const char* text = PyUnicode_AsUTF8(value);
        if (text == nullptr) {
            return false;
        }
        result = viewer_core::QueryValue{std::string{text}};
        return true;
    }
    if (PyDict_Check(value)) {
        viewer_core::QueryValue::Object object;
        PyObject* key = nullptr;
        PyObject* item = nullptr;
        Py_ssize_t position = 0;
        while (PyDict_Next(value, &position, &key, &item)) {
            if (!PyUnicode_Check(key)) {
                PyErr_SetString(
                    PyExc_TypeError,
                    "Graph dictionaries must use string keys");
                return false;
            }
            const char* key_text = PyUnicode_AsUTF8(key);
            if (key_text == nullptr) {
                return false;
            }
            viewer_core::QueryValue converted;
            if (!python_to_query_value(item, converted)) {
                return false;
            }
            object.emplace(key_text, std::move(converted));
        }
        result = viewer_core::QueryValue{std::move(object)};
        return true;
    }
    if (PyList_Check(value) || PyTuple_Check(value)) {
        PyObject* sequence = PySequence_Fast(
            value, "Graph arrays must be lists or tuples");
        if (sequence == nullptr) {
            return false;
        }
        viewer_core::QueryValue::Array array;
        const auto count = PySequence_Fast_GET_SIZE(sequence);
        array.reserve(static_cast<std::size_t>(count));
        for (Py_ssize_t index = 0; index < count; ++index) {
            viewer_core::QueryValue converted;
            if (!python_to_query_value(
                    PySequence_Fast_GET_ITEM(sequence, index),
                    converted))
            {
                Py_DECREF(sequence);
                return false;
            }
            array.push_back(std::move(converted));
        }
        Py_DECREF(sequence);
        result = viewer_core::QueryValue{std::move(array)};
        return true;
    }
    PyErr_SetString(
        PyExc_TypeError,
        "Expected a Python scalar, list, tuple, or dictionary");
    return false;
}

bool query_value_add(
    PyObject* result,
    const char* key,
    const viewer_core::QueryValue& value)
{
    PyObject* converted = query_value_to_python(value);
    if (converted == nullptr) {
        return false;
    }
    const int status = PyDict_SetItemString(result, key, converted);
    Py_DECREF(converted);
    return status == 0;
}

viewer_core::SceneQuerySnapshot module_scene_snapshot(
    PyObject* self,
    bool include_data)
{
    auto* state = module_state(self);
    if (state == nullptr || state->commands == nullptr) {
        return {};
    }
    if (state->session != nullptr) {
        return state->session->scene_snapshot(
            viewer_core::SceneQueryOptions{include_data});
    }
    return viewer_core::build_scene_snapshot(
        state->commands->document(), "cpu", 1,
        state->commands->revision(),
        viewer_core::SceneQueryOptions{include_data});
}

PyObject* live_endpoint_dict(
    const EmbeddedLiveControlEndpoint& endpoint,
    bool available,
    bool running)
{
    PyObject* result = PyDict_New();
    if (result == nullptr) {
        return nullptr;
    }
    const auto add = [&](const char* key, PyObject* value) {
        if (value == nullptr || PyDict_SetItemString(result, key, value) != 0) {
            Py_XDECREF(value);
            return false;
        }
        Py_DECREF(value);
        return true;
    };
    if (!add("available", PyBool_FromLong(available ? 1 : 0))
        || !add("running", PyBool_FromLong(running ? 1 : 0))
        || !add("host", PyUnicode_FromString(endpoint.host.c_str()))
        || !add("port", PyLong_FromUnsignedLong(endpoint.port))
        || !add("token", PyUnicode_FromString(endpoint.token.c_str())))
    {
        Py_DECREF(result);
        return nullptr;
    }
    return result;
}

PyObject* component_dict(
    const Commands& commands,
    ComponentId id)
{
    const auto* component = commands.document().components().find(id);
    if (component == nullptr) {
        return runtime_error("Component disappeared after the operation");
    }
    PyObject* result = PyDict_New();
    if (result == nullptr) {
        return nullptr;
    }
    const auto add = [&](const char* key, PyObject* value) {
        if (value == nullptr || PyDict_SetItemString(result, key, value) != 0) {
            Py_XDECREF(value);
            return false;
        }
        Py_DECREF(value);
        return true;
    };
    if (!add("id", PyLong_FromUnsignedLongLong(id.value))
        || !add("name", PyUnicode_FromString(component->name.c_str()))
        || !add(
            "kind",
            PyUnicode_FromString(
                component->kind == orlrig::ComponentKind::Joint
                    ? "joint"
                    : component->kind == orlrig::ComponentKind::Locator
                        ? "locator"
                        : component->kind == orlrig::ComponentKind::Controller
                            ? "controller"
                            : component->kind == orlrig::ComponentKind::Constraint
                                ? "constraint"
                                : component->kind == orlrig::ComponentKind::Curve
                                    ? "curve"
                                    : component->kind == orlrig::ComponentKind::Weight
                                        ? "weight"
                                        : "deformer")))
    {
        Py_DECREF(result);
        return nullptr;
    }
    return result;
}

bool parse_graph_stage_text(
    const char* text,
    orlgraph::GraphStage& stage,
    std::string& error)
{
    return viewer_core::parse_graph_stage(
        text == nullptr ? std::string_view{} : std::string_view{text},
        stage, &error);
}

bool graph_parameter_values(
    PyObject* object,
    std::map<std::string, orlgraph::ConstantValue>& result,
    std::string& error)
{
    if (object == nullptr || object == Py_None) {
        return true;
    }
    viewer_core::QueryValue values;
    if (!python_to_query_value(object, values)) {
        error = "Invalid Python graph parameter value";
        return false;
    }
    const auto* parameters =
        std::get_if<viewer_core::QueryValue::Object>(&values.value);
    if (parameters == nullptr) {
        error = "parameters must be a Python dictionary";
        return false;
    }
    for (const auto& [name, value] : *parameters) {
        orlgraph::ConstantValue constant;
        if (!viewer_core::query_value_to_constant(
                value, std::nullopt, constant, &error))
        {
            return false;
        }
        result.emplace(name, std::move(constant));
    }
    return true;
}

PyObject* graph_node_dict(
    const Commands& commands,
    orlgraph::GraphStage stage,
    const orlgraph::StableId& id)
{
    const auto& graph = commands.document().stage_graph(stage);
    const auto* node = graph.node(id);
    if (node == nullptr) {
        return runtime_error("Created graph node disappeared");
    }
    PyObject* result = PyDict_New();
    if (result == nullptr) {
        return nullptr;
    }
    const auto add = [&](const char* key, PyObject* value) {
        if (value == nullptr
            || PyDict_SetItemString(result, key, value) != 0)
        {
            Py_XDECREF(value);
            return false;
        }
        Py_DECREF(value);
        return true;
    };
    if (!add(
            "stage",
            PyUnicode_FromString(
                viewer_core::graph_stage_name(stage).c_str()))
        || !add("id", PyUnicode_FromString(id.value.c_str()))
        || !add(
            "definition",
            PyUnicode_FromString(node->definition.value.c_str()))
        || !add("name", PyUnicode_FromString(node->name.c_str())))
    {
        Py_DECREF(result);
        return nullptr;
    }
    if (node->execution_order.has_value()) {
        if (!add(
                "execution_order",
                PyLong_FromLongLong(
                    static_cast<long long>(*node->execution_order))))
        {
            Py_DECREF(result);
            return nullptr;
        }
    } else {
        Py_INCREF(Py_None);
        if (!add("execution_order", Py_None)) {
            Py_DECREF(result);
            return nullptr;
        }
    }
    return result;
}

bool parse_vec3(PyObject* object, glm::vec3& value) {
    PyObject* sequence = PySequence_Fast(
        object, "position must be a Python list or tuple of three numbers");
    if (sequence == nullptr) {
        return false;
    }
    if (PySequence_Fast_GET_SIZE(sequence) != 3) {
        Py_DECREF(sequence);
        PyErr_SetString(
            PyExc_ValueError, "position must contain exactly three numbers");
        return false;
    }
    std::array<float, 3> values{};
    for (Py_ssize_t index = 0; index < 3; ++index) {
        const auto number = PyFloat_AsDouble(
            PySequence_Fast_GET_ITEM(sequence, index));
        if (PyErr_Occurred()) {
            Py_DECREF(sequence);
            return false;
        }
        values[static_cast<std::size_t>(index)] =
            static_cast<float>(number);
    }
    Py_DECREF(sequence);
    value = {values[0], values[1], values[2]};
    return true;
}

bool parse_mat4(PyObject* object, glm::mat4& value) {
    PyObject* sequence = PySequence_Fast(
        object, "matrix must be a 4x4 or flat 16-number sequence");
    if (sequence == nullptr) {
        return false;
    }
    const auto count = PySequence_Fast_GET_SIZE(sequence);
    if (count == 16) {
        for (Py_ssize_t index = 0; index < count; ++index) {
            const auto number = PyFloat_AsDouble(
                PySequence_Fast_GET_ITEM(sequence, index));
            if (PyErr_Occurred()) {
                Py_DECREF(sequence);
                return false;
            }
            const auto row = static_cast<int>(index / 4);
            const auto column = static_cast<int>(index % 4);
            value[column][row] = static_cast<float>(number);
        }
        Py_DECREF(sequence);
        return true;
    }
    if (count != 4) {
        Py_DECREF(sequence);
        PyErr_SetString(
            PyExc_ValueError,
            "matrix must contain four rows or exactly 16 numbers");
        return false;
    }
    for (Py_ssize_t row = 0; row < 4; ++row) {
        PyObject* row_sequence = PySequence_Fast(
            PySequence_Fast_GET_ITEM(sequence, row),
            "matrix rows must be Python lists or tuples of four numbers");
        if (row_sequence == nullptr) {
            Py_DECREF(sequence);
            return false;
        }
        if (PySequence_Fast_GET_SIZE(row_sequence) != 4) {
            Py_DECREF(row_sequence);
            Py_DECREF(sequence);
            PyErr_SetString(
                PyExc_ValueError,
                "matrix rows must contain exactly four numbers");
            return false;
        }
        for (Py_ssize_t column = 0; column < 4; ++column) {
            const auto number = PyFloat_AsDouble(
                PySequence_Fast_GET_ITEM(row_sequence, column));
            if (PyErr_Occurred()) {
                Py_DECREF(row_sequence);
                Py_DECREF(sequence);
                return false;
            }
            value[static_cast<int>(column)][static_cast<int>(row)] =
                static_cast<float>(number);
        }
        Py_DECREF(row_sequence);
    }
    Py_DECREF(sequence);
    return true;
}

Commands* require_commands(PyObject* self) {
    auto* commands = commands_from_module(self);
    if (commands == nullptr) {
        PyErr_SetString(
            PyExc_RuntimeError,
            "Embedded ORL Python module is not attached to a session");
    }
    return commands;
}

viewer_headless::Session* require_session(PyObject* self) {
    auto* state = module_state(self);
    if (state == nullptr || state->session == nullptr) {
        PyErr_SetString(
            PyExc_RuntimeError,
            "Embedded ORL Python module is not attached to a session");
        return nullptr;
    }
    return state->session;
}

std::optional<viewer_core::SceneObjectId>
parse_scene_object_id(
    viewer_headless::Session& session, PyObject* selector)
{
    if (PyUnicode_Check(selector)) {
        const char* name = PyUnicode_AsUTF8(selector);
        if (name == nullptr) {
            return std::nullopt;
        }
        const auto* object = session.document().scene().find_object(name);
        return object == nullptr
            ? std::nullopt
            : std::optional<viewer_core::SceneObjectId>{object->id};
    }
    if (PyLong_Check(selector)) {
        const auto id = PyLong_AsUnsignedLongLong(selector);
        if (PyErr_Occurred()) {
            return std::nullopt;
        }
        const auto* object = session.document().scene().find_object(
            static_cast<viewer_core::SceneObjectId>(id));
        return object == nullptr
            ? std::nullopt
            : std::optional<viewer_core::SceneObjectId>{object->id};
    }
    PyErr_SetString(
        PyExc_TypeError,
        "scene object selector must be a name or numeric stable ID");
    return std::nullopt;
}

PyObject* scene_object_result(
    viewer_headless::Session& session,
    viewer_core::SceneObjectId id)
{
    const auto value = session.get_scene_object(id);
    if (!value.has_value()) {
        return runtime_error("Scene object was not found");
    }
    return query_value_to_python(
        viewer_core::to_query_value(*value));
}

PyObject* py_new_project(PyObject* self, PyObject*) {
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    commands->new_project();
    Py_RETURN_NONE;
}

PyObject* py_save(PyObject* self, PyObject* args) {
    const char* path = nullptr;
    if (!PyArg_ParseTuple(args, "s:save", &path)) {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    std::string error;
    if (!commands->save(path, &error)) {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_load(PyObject* self, PyObject* args) {
    const char* path = nullptr;
    if (!PyArg_ParseTuple(args, "s:load", &path)) {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    std::string error;
    if (!commands->load(path, &error)) {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_create_joint(
    PyObject* self,
    PyObject* args,
    PyObject* kwargs)
{
    const char* name = nullptr;
    PyObject* position = nullptr;
    const char* parent = nullptr;
    static const char* keywords[] = {"name", "position", "parent", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "sO|z:create_joint",
            const_cast<char**>(keywords),
            &name, &position, &parent))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    glm::vec3 value;
    if (!parse_vec3(position, value)) {
        return nullptr;
    }
    std::optional<ComponentId> parent_id;
    if (parent != nullptr) {
        const auto* component =
            commands->document().components().find(parent);
        if (component == nullptr) {
            return runtime_error("Joint parent was not found");
        }
        parent_id = component->id;
    }
    std::string error;
    const auto id = commands->create_joint(name, value, parent_id, &error);
    if (!id) {
        return runtime_error(error);
    }
    return component_dict(*commands, id);
}

PyObject* py_create_locator(
    PyObject* self,
    PyObject* args,
    PyObject* kwargs)
{
    const char* name = nullptr;
    PyObject* position = nullptr;
    static const char* keywords[] = {"name", "position", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "sO:create_locator",
            const_cast<char**>(keywords),
            &name, &position))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    glm::vec3 value;
    if (!parse_vec3(position, value)) {
        return nullptr;
    }
    std::string error;
    const auto id = commands->create_locator(name, value, &error);
    if (!id) {
        return runtime_error(error);
    }
    return component_dict(*commands, id);
}

PyObject* py_create_controller(
    PyObject* self,
    PyObject* args,
    PyObject* kwargs)
{
    const char* name = nullptr;
    PyObject* position = nullptr;
    const char* shape = "circle";
    static const char* keywords[] = {
        "name", "position", "shape", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "sO|s:create_controller",
            const_cast<char**>(keywords),
            &name, &position, &shape))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    glm::vec3 value;
    if (!parse_vec3(position, value)) {
        return nullptr;
    }
    std::string error;
    const auto id = commands->create_controller(
        name, value, shape, &error);
    if (!id) {
        return runtime_error(error);
    }
    return component_dict(*commands, id);
}

PyObject* py_create_ik(PyObject* self, PyObject* args) {
    const char* name = nullptr;
    if (!PyArg_ParseTuple(args, "s:create_ik", &name)) {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    const auto* component = commands->document().components().find(name);
    if (component == nullptr) {
        return runtime_error("End joint was not found");
    }
    std::string error;
    const auto id = commands->create_ik(component->id, &error);
    if (!id) {
        return runtime_error(error);
    }
    return component_dict(*commands, id);
}

PyObject* py_rename(
    PyObject* self,
    PyObject* args,
    PyObject* kwargs)
{
    const char* name = nullptr;
    const char* new_name = nullptr;
    static const char* keywords[] = {"name", "new_name", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "ss:rename",
            const_cast<char**>(keywords), &name, &new_name))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    const auto* component = commands->document().components().find(name);
    if (component == nullptr) {
        return runtime_error("Component was not found");
    }
    std::string error;
    if (!commands->rename(component->id, new_name, &error)) {
        return runtime_error(error);
    }
    return component_dict(*commands, component->id);
}

PyObject* py_select(PyObject* self, PyObject* args, PyObject* kwargs) {
    PyObject* names = nullptr;
    int add = 0;
    static const char* keywords[] = {"names", "add", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "O|p:select",
            const_cast<char**>(keywords), &names, &add))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    std::vector<ComponentId> ids;
    PyObject* sequence = nullptr;
    if (PyUnicode_Check(names)) {
        sequence = PyTuple_Pack(1, names);
    } else {
        sequence = PySequence_Fast(
            names, "names must be a string, list, or tuple");
    }
    if (sequence == nullptr) {
        return nullptr;
    }
    const Py_ssize_t count = PySequence_Fast_GET_SIZE(sequence);
    ids.reserve(static_cast<std::size_t>(count));
    for (Py_ssize_t index = 0; index < count; ++index) {
        PyObject* name = PySequence_Fast_GET_ITEM(sequence, index);
        if (!PyUnicode_Check(name)) {
            Py_DECREF(sequence);
            PyErr_SetString(PyExc_TypeError, "selection names must be strings");
            return nullptr;
        }
        const auto text = PyUnicode_AsUTF8(name);
        const auto* component =
            commands->document().components().find(text);
        if (component == nullptr) {
            Py_DECREF(sequence);
            return runtime_error("Selection component was not found");
        }
        ids.push_back(component->id);
    }
    Py_DECREF(sequence);
    std::string error;
    if (!commands->select(ids, add != 0, &error)) {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_set_transform(
    PyObject* self,
    PyObject* args,
    PyObject* kwargs)
{
    const char* name = nullptr;
    PyObject* position = nullptr;
    PyObject* matrix = nullptr;
    static const char* keywords[] = {
        "name", "position", "matrix", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "s|OO:set_transform",
            const_cast<char**>(keywords),
            &name, &position, &matrix))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    const auto* component = commands->document().components().find(name);
    if (component == nullptr) {
        return runtime_error("Transform target was not found");
    }
    std::string error;
    if (position != nullptr && matrix != nullptr) {
        PyErr_SetString(
            PyExc_ValueError,
            "set_transform accepts either position or matrix, not both");
        return nullptr;
    }
    if (matrix != nullptr) {
        glm::mat4 value{1.0f};
        if (!parse_mat4(matrix, value)) {
            return nullptr;
        }
        if (!commands->set_world_xform(component->id, value, &error)) {
            return runtime_error(error);
        }
    } else {
        if (position == nullptr) {
            PyErr_SetString(
                PyExc_TypeError,
                "set_transform requires position or matrix");
            return nullptr;
        }
        glm::vec3 value;
        if (!parse_vec3(position, value)) {
            return nullptr;
        }
        if (!commands->set_world_translation(
                component->id, value, &error))
        {
            return runtime_error(error);
        }
    }
    Py_RETURN_NONE;
}

PyObject* py_list_components(
    PyObject* self,
    PyObject* args,
    PyObject* kwargs)
{
    const char* kind = "";
    int include_data = 0;
    static const char* keywords[] = {"kind", "include_data", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "|sp:list_components",
            const_cast<char**>(keywords), &kind, &include_data))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    const auto snapshot = module_scene_snapshot(self, include_data != 0);
    std::string filter{kind};
    for (char& character : filter) {
        character = static_cast<char>(
            std::tolower(static_cast<unsigned char>(character)));
    }
    PyObject* result = PyList_New(0);
    if (result == nullptr) {
        return nullptr;
    }
    for (const auto& component : snapshot.components) {
        if (!filter.empty() && component.kind != filter) {
            continue;
        }
        PyObject* value = query_value_to_python(
            viewer_core::to_query_value(component));
        if (value == nullptr || PyList_Append(result, value) != 0) {
            Py_XDECREF(value);
            Py_DECREF(result);
            return nullptr;
        }
        Py_DECREF(value);
    }
    return result;
}

PyObject* py_get_session_info(PyObject* self, PyObject*) {
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    return query_value_to_python(
        viewer_core::to_session_info_value(
            module_scene_snapshot(self, false)));
}

PyObject* py_get_scene_snapshot(
    PyObject* self,
    PyObject* args,
    PyObject* kwargs)
{
    int include_data = 0;
    static const char* keywords[] = {"include_data", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "|p:get_scene_snapshot",
            const_cast<char**>(keywords), &include_data))
    {
        return nullptr;
    }
    if (require_commands(self) == nullptr) {
        return nullptr;
    }
    return query_value_to_python(
        viewer_core::to_query_value(
            module_scene_snapshot(self, include_data != 0)));
}

PyObject* py_get_component(
    PyObject* self,
    PyObject* args,
    PyObject* kwargs)
{
    const char* selector = nullptr;
    int include_data = 0;
    static const char* keywords[] = {
        "selector", "include_data", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "s|p:get_component",
            const_cast<char**>(keywords), &selector, &include_data))
    {
        return nullptr;
    }
    if (require_commands(self) == nullptr) {
        return nullptr;
    }
    const auto snapshot = module_scene_snapshot(self, include_data != 0);
    const auto component =
        viewer_core::find_component_query(snapshot, selector);
    if (!component.has_value()) {
        Py_RETURN_NONE;
    }
    return query_value_to_python(
        viewer_core::to_query_value(*component));
}

PyObject* py_get_selection(PyObject* self, PyObject*) {
    if (require_commands(self) == nullptr) {
        return nullptr;
    }
    const auto snapshot = module_scene_snapshot(self, false);
    PyObject* result = PyList_New(0);
    if (result == nullptr) {
        return nullptr;
    }
    for (const auto& ref : snapshot.selection) {
        PyObject* value = query_value_to_python(
            viewer_core::to_query_value(ref));
        if (value == nullptr || PyList_Append(result, value) != 0) {
            Py_XDECREF(value);
            Py_DECREF(result);
            return nullptr;
        }
        Py_DECREF(value);
    }
    return result;
}

PyObject* py_get_roles(PyObject* self, PyObject*) {
    if (require_commands(self) == nullptr) {
        return nullptr;
    }
    const auto snapshot = module_scene_snapshot(self, false);
    PyObject* result = PyList_New(0);
    if (result == nullptr) {
        return nullptr;
    }
    for (const auto& role : snapshot.roles) {
        PyObject* value = query_value_to_python(
            viewer_core::to_query_value(role));
        if (value == nullptr || PyList_Append(result, value) != 0) {
            Py_XDECREF(value);
            Py_DECREF(result);
            return nullptr;
        }
        Py_DECREF(value);
    }
    return result;
}

PyObject* py_get_scene_meshes(
    PyObject* self,
    PyObject* args,
    PyObject* kwargs)
{
    int include_data = 0;
    static const char* keywords[] = {"include_data", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "|p:get_scene_meshes",
            const_cast<char**>(keywords), &include_data))
    {
        return nullptr;
    }
    if (require_commands(self) == nullptr) {
        return nullptr;
    }
    const auto snapshot = module_scene_snapshot(self, include_data != 0);
    PyObject* result = PyList_New(0);
    if (result == nullptr) {
        return nullptr;
    }
    for (const auto& mesh : snapshot.scene_meshes) {
        PyObject* value = query_value_to_python(
            viewer_core::to_query_value(mesh));
        if (value == nullptr || PyList_Append(result, value) != 0) {
            Py_XDECREF(value);
            Py_DECREF(result);
            return nullptr;
        }
        Py_DECREF(value);
    }
    return result;
}

PyObject* py_get_scene_objects(PyObject* self, PyObject*) {
    if (require_commands(self) == nullptr) {
        return nullptr;
    }
    const auto snapshot = module_scene_snapshot(self, false);
    PyObject* result = PyList_New(0);
    if (result == nullptr) {
        return nullptr;
    }
    for (const auto& object : snapshot.scene_objects) {
        PyObject* value = query_value_to_python(
            viewer_core::to_query_value(object));
        if (value == nullptr || PyList_Append(result, value) != 0) {
            Py_XDECREF(value);
            Py_DECREF(result);
            return nullptr;
        }
        Py_DECREF(value);
    }
    return result;
}

PyObject* py_get_scene_object(
    PyObject* self, PyObject* args, PyObject* kwargs)
{
    PyObject* selector = nullptr;
    static const char* keywords[] = {"object", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "O:get_scene_object",
            const_cast<char**>(keywords), &selector))
    {
        return nullptr;
    }
    auto* session = require_session(self);
    if (session == nullptr) {
        return nullptr;
    }
    const auto id = parse_scene_object_id(*session, selector);
    if (!id.has_value()) {
        if (!PyErr_Occurred()) {
            return runtime_error("Scene object was not found");
        }
        return nullptr;
    }
    return scene_object_result(*session, *id);
}

PyObject* py_set_scene_object_transform(
    PyObject* self, PyObject* args, PyObject* kwargs)
{
    PyObject* selector = nullptr;
    PyObject* matrix = nullptr;
    int local = 0;
    static const char* keywords[] = {
        "object", "matrix", "local", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "OO|p:set_scene_object_transform",
            const_cast<char**>(keywords),
            &selector, &matrix, &local))
    {
        return nullptr;
    }
    auto* session = require_session(self);
    if (session == nullptr) {
        return nullptr;
    }
    const auto id = parse_scene_object_id(*session, selector);
    if (!id.has_value()) {
        if (!PyErr_Occurred()) {
            return runtime_error("Scene object was not found");
        }
        return nullptr;
    }
    glm::mat4 value{1.0f};
    if (!parse_mat4(matrix, value)) {
        return nullptr;
    }
    std::string error;
    const bool ok = local
        ? session->set_scene_object_local_transform(*id, value, &error)
        : session->set_scene_object_world_transform(*id, value, &error);
    if (!ok) {
        return runtime_error(error);
    }
    return scene_object_result(*session, *id);
}

PyObject* py_set_scene_object_solver_participates(
    PyObject* self, PyObject* args, PyObject* kwargs)
{
    PyObject* selector = nullptr;
    int participates = 1;
    static const char* keywords[] = {
        "object", "participates", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "O|p:set_scene_object_solver_participates",
            const_cast<char**>(keywords),
            &selector, &participates))
    {
        return nullptr;
    }
    auto* session = require_session(self);
    if (session == nullptr) {
        return nullptr;
    }
    const auto id = parse_scene_object_id(*session, selector);
    if (!id.has_value()) {
        if (!PyErr_Occurred()) {
            return runtime_error("Scene object was not found");
        }
        return nullptr;
    }
    std::string error;
    if (!session->set_scene_object_solver_participates(
            *id, participates != 0, &error))
    {
        return runtime_error(error);
    }
    return scene_object_result(*session, *id);
}

PyObject* py_set_scene_object_parent(
    PyObject* self, PyObject* args, PyObject* kwargs)
{
    PyObject* child_selector = nullptr;
    PyObject* parent_selector = Py_None;
    const char* parent_kind = "world";
    PyObject* local_offset = nullptr;
    int maintain_world = 1;
    int inherit_translation = 1;
    int inherit_rotation = 1;
    int inherit_scale = 1;
    static const char* keywords[] = {
        "child", "parent", "parent_kind", "local_offset",
        "maintain_world", "inherit_translation", "inherit_rotation",
        "inherit_scale", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "O|OsOpppp:set_scene_object_parent",
            const_cast<char**>(keywords), &child_selector,
            &parent_selector, &parent_kind, &local_offset,
            &maintain_world, &inherit_translation,
            &inherit_rotation, &inherit_scale))
    {
        return nullptr;
    }
    auto* session = require_session(self);
    if (session == nullptr) {
        return nullptr;
    }
    const auto child = parse_scene_object_id(*session, child_selector);
    if (!child.has_value()) {
        if (!PyErr_Occurred()) {
            return runtime_error("Scene object child was not found");
        }
        return nullptr;
    }
    std::string kind{parent_kind == nullptr ? "world" : parent_kind};
    for (char& value : kind) {
        value = static_cast<char>(
            std::tolower(static_cast<unsigned char>(value)));
    }
    viewer_core::SceneObjectParentRelation relation;
    relation.child = *child;
    if (kind == "world" || kind.empty()) {
        relation.parent_kind = viewer_core::SceneObjectParentKind::World;
    } else if (kind == "scene_object" || kind == "object") {
        relation.parent_kind =
            viewer_core::SceneObjectParentKind::SceneObject;
        const auto parent = parse_scene_object_id(
            *session, parent_selector);
        if (!parent.has_value()) {
            if (!PyErr_Occurred()) {
                return runtime_error("Scene object parent was not found");
            }
            return nullptr;
        }
        relation.parent_id = *parent;
    } else if (kind == "joint" || kind == "locator") {
        if (!PyUnicode_Check(parent_selector)
            && !PyLong_Check(parent_selector))
        {
            PyErr_SetString(
                PyExc_TypeError,
                "component parent must be a name or numeric ID");
            return nullptr;
        }
        const orlrig::Component* component = nullptr;
        if (PyUnicode_Check(parent_selector)) {
            const char* name = PyUnicode_AsUTF8(parent_selector);
            if (name != nullptr) {
                component =
                    session->document().components().find(name);
            }
        } else {
            const auto id = PyLong_AsUnsignedLongLong(parent_selector);
            if (PyErr_Occurred()) {
                return nullptr;
            }
            component = session->document().components().find(
                ComponentId{static_cast<std::uint64_t>(id)});
        }
        if (component == nullptr
            || (kind == "joint"
                && component->kind != orlrig::ComponentKind::Joint)
            || (kind == "locator"
                && component->kind != orlrig::ComponentKind::Locator))
        {
            return runtime_error(
                "Component parent was not found or has the wrong kind");
        }
        relation.parent_kind = kind == "joint"
            ? viewer_core::SceneObjectParentKind::Joint
            : viewer_core::SceneObjectParentKind::Locator;
        relation.parent_id = component->id.value;
    } else {
        return runtime_error(
            "parent_kind must be world, joint, locator, or scene_object");
    }
    if (local_offset != nullptr && local_offset != Py_None) {
        if (!parse_mat4(local_offset, relation.local_offset)) {
            return nullptr;
        }
    }
    relation.inherit_translation = inherit_translation != 0;
    relation.inherit_rotation = inherit_rotation != 0;
    relation.inherit_scale = inherit_scale != 0;
    std::string error;
    if (!session->set_scene_object_parent(
            *child, relation, maintain_world != 0, &error))
    {
        return runtime_error(error);
    }
    return scene_object_result(*session, *child);
}

PyObject* py_clear_scene_object_parent(
    PyObject* self, PyObject* args, PyObject* kwargs)
{
    PyObject* selector = nullptr;
    int maintain_world = 1;
    static const char* keywords[] = {
        "object", "maintain_world", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "O|p:clear_scene_object_parent",
            const_cast<char**>(keywords),
            &selector, &maintain_world))
    {
        return nullptr;
    }
    auto* session = require_session(self);
    if (session == nullptr) {
        return nullptr;
    }
    const auto id = parse_scene_object_id(*session, selector);
    if (!id.has_value()) {
        if (!PyErr_Occurred()) {
            return runtime_error("Scene object was not found");
        }
        return nullptr;
    }
    std::string error;
    if (!session->clear_scene_object_parent(
            *id, maintain_world != 0, &error))
    {
        return runtime_error(error);
    }
    return scene_object_result(*session, *id);
}

PyObject* py_get_graph(
    PyObject* self,
    PyObject* args,
    PyObject* kwargs)
{
    const char* stage = "";
    static const char* keywords[] = {"stage", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "|s:get_graph",
            const_cast<char**>(keywords), &stage))
    {
        return nullptr;
    }
    if (require_commands(self) == nullptr) {
        return nullptr;
    }
    auto snapshot = module_scene_snapshot(self, false);
    std::string filter{stage};
    for (char& character : filter) {
        character = static_cast<char>(
            std::tolower(static_cast<unsigned char>(character)));
    }
    PyObject* result = PyList_New(0);
    if (result == nullptr) {
        return nullptr;
    }
    for (const auto& graph : snapshot.graphs) {
        if (!filter.empty() && graph.stage != filter) {
            continue;
        }
        PyObject* value = query_value_to_python(
            viewer_core::to_query_value(graph));
        if (value == nullptr || PyList_Append(result, value) != 0) {
            Py_XDECREF(value);
            Py_DECREF(result);
            return nullptr;
        }
        Py_DECREF(value);
    }
    return result;
}

PyObject* py_get_input_mappings(PyObject* self, PyObject*) {
    if (require_commands(self) == nullptr) {
        return nullptr;
    }
    const auto snapshot = module_scene_snapshot(self, false);
    PyObject* result = PyList_New(0);
    if (result == nullptr) {
        return nullptr;
    }
    for (const auto& mapping : snapshot.input_mappings) {
        PyObject* value = query_value_to_python(
            viewer_core::to_query_value(mapping));
        if (value == nullptr || PyList_Append(result, value) != 0) {
            Py_XDECREF(value);
            Py_DECREF(result);
            return nullptr;
        }
        Py_DECREF(value);
    }
    return result;
}

PyObject* py_get_graph_definitions(
    PyObject* self,
    PyObject* args,
    PyObject* kwargs)
{
    const char* stage = "";
    int include_hidden = 0;
    static const char* keywords[] = {
        "stage", "include_hidden", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "|sp:get_graph_definitions",
            const_cast<char**>(keywords), &stage, &include_hidden))
    {
        return nullptr;
    }
    if (require_commands(self) == nullptr) {
        return nullptr;
    }
    const auto* state = module_state(self);
    PyObject* result = PyList_New(0);
    if (result == nullptr) {
        return nullptr;
    }
    if (state == nullptr || state->session == nullptr) {
        return result;
    }
    for (const auto& definition :
        state->session->get_graph_definitions(
            stage, include_hidden != 0))
    {
        PyObject* value = query_value_to_python(
            viewer_core::to_query_value(definition));
        if (value == nullptr || PyList_Append(result, value) != 0) {
            Py_XDECREF(value);
            Py_DECREF(result);
            return nullptr;
        }
        Py_DECREF(value);
    }
    return result;
}

PyObject* py_reset_graph(
    PyObject* self,
    PyObject* args,
    PyObject* kwargs)
{
    const char* stage = nullptr;
    const char* module_id = nullptr;
    static const char* keywords[] = {
        "stage", "module_id", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "s|z:reset_graph",
            const_cast<char**>(keywords), &stage, &module_id))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    orlgraph::GraphStage parsed_stage;
    std::string error;
    if (!parse_graph_stage_text(stage, parsed_stage, error)) {
        return runtime_error(error);
    }
    commands->reset_graph(
        parsed_stage, module_id == nullptr ? "" : module_id);
    Py_RETURN_NONE;
}

PyObject* py_set_graph_metadata(
    PyObject* self,
    PyObject* args,
    PyObject* kwargs)
{
    const char* stage = nullptr;
    const char* module_id = nullptr;
    const char* language_version = nullptr;
    const char* logical_abi_version = nullptr;
    static const char* keywords[] = {
        "stage", "module_id", "language_version",
        "logical_abi_version", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "s|zzz:set_graph_metadata",
            const_cast<char**>(keywords),
            &stage, &module_id, &language_version,
            &logical_abi_version))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    orlgraph::GraphStage parsed_stage;
    std::string error;
    if (!parse_graph_stage_text(stage, parsed_stage, error)
        || !commands->set_graph_metadata(
            parsed_stage,
            module_id == nullptr ? "" : module_id,
            language_version == nullptr ? "" : language_version,
            logical_abi_version == nullptr ? "" : logical_abi_version,
            &error))
    {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_create_graph_node(
    PyObject* self,
    PyObject* args,
    PyObject* kwargs)
{
    const char* stage = nullptr;
    const char* definition = nullptr;
    const char* name = nullptr;
    PyObject* parameters = Py_None;
    PyObject* execution_order_object = Py_None;
    static const char* keywords[] = {
        "stage", "definition", "name", "parameters",
        "execution_order", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "ss|zOO:create_graph_node",
            const_cast<char**>(keywords),
            &stage, &definition, &name, &parameters,
            &execution_order_object))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    orlgraph::GraphStage parsed_stage;
    std::string error;
    if (!parse_graph_stage_text(stage, parsed_stage, error)) {
        return runtime_error(error);
    }
    std::map<std::string, orlgraph::ConstantValue> values;
    if (!graph_parameter_values(parameters, values, error)) {
        return runtime_error(error);
    }
    std::optional<std::int64_t> execution_order;
    if (execution_order_object != Py_None) {
        if (!PyLong_Check(execution_order_object)) {
            return runtime_error("execution_order must be an integer");
        }
        const auto value = PyLong_AsLongLong(execution_order_object);
        if (PyErr_Occurred()) {
            return nullptr;
        }
        execution_order = static_cast<std::int64_t>(value);
    }
    const auto id = commands->create_graph_node(
        parsed_stage, definition, name == nullptr ? "" : name,
        std::move(values), execution_order, &error);
    if (id.empty()) {
        return runtime_error(error);
    }
    return graph_node_dict(*commands, parsed_stage, id);
}

PyObject* py_delete_graph_node(
    PyObject* self,
    PyObject* args)
{
    const char* stage = nullptr;
    const char* node = nullptr;
    if (!PyArg_ParseTuple(
            args, "ss:delete_graph_node", &stage, &node))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    orlgraph::GraphStage parsed_stage;
    std::string error;
    if (!parse_graph_stage_text(stage, parsed_stage, error)
        || !commands->delete_graph_node(
            parsed_stage, orlgraph::StableId{node}, &error))
    {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_create_graph_interface(
    PyObject* self,
    PyObject* args,
    const bool output,
    const char* function_name)
{
    const char* stage = nullptr;
    PyObject* spec = nullptr;
    if (!PyArg_ParseTuple(
            args, "sO", &stage, &spec))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    viewer_core::QueryValue value;
    if (!python_to_query_value(spec, value)) {
        return nullptr;
    }
    orlgraph::InterfacePort port;
    std::string error;
    if (!viewer_core::query_value_to_interface_port(
            value,
            output ? orlgraph::PortDirection::Output
                   : orlgraph::PortDirection::Input,
            port, &error))
    {
        return runtime_error(error);
    }
    orlgraph::GraphStage parsed_stage;
    if (!parse_graph_stage_text(stage, parsed_stage, error)) {
        return runtime_error(error);
    }
    const bool ok = output
        ? commands->create_graph_output(
            parsed_stage, std::move(port), &error)
        : commands->create_graph_input(
            parsed_stage, std::move(port), &error);
    if (!ok) {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_create_graph_input(PyObject* self, PyObject* args) {
    return py_create_graph_interface(
        self, args, false, "create_graph_input");
}

PyObject* py_create_graph_output(PyObject* self, PyObject* args) {
    return py_create_graph_interface(
        self, args, true, "create_graph_output");
}

PyObject* py_create_graph_resource(
    PyObject* self,
    PyObject* args)
{
    const char* stage = nullptr;
    PyObject* spec = nullptr;
    if (!PyArg_ParseTuple(
            args, "sO:create_graph_resource", &stage, &spec))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    viewer_core::QueryValue value;
    if (!python_to_query_value(spec, value)) {
        return nullptr;
    }
    orlgraph::Resource resource;
    std::string error;
    if (!viewer_core::query_value_to_resource(
            value, resource, &error))
    {
        return runtime_error(error);
    }
    orlgraph::GraphStage parsed_stage;
    if (!parse_graph_stage_text(stage, parsed_stage, error)
        || !commands->create_graph_resource(
            parsed_stage, std::move(resource), &error))
    {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_delete_graph_item(
    PyObject* self,
    PyObject* args,
    const char* function_name,
    const char* item_name)
{
    const char* stage = nullptr;
    const char* item = nullptr;
    if (!PyArg_ParseTuple(
            args, "ss", &stage, &item))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    orlgraph::GraphStage parsed_stage;
    std::string error;
    if (!parse_graph_stage_text(stage, parsed_stage, error)) {
        return runtime_error(error);
    }
    bool ok = false;
    if (std::string_view{item_name} == "input") {
        ok = commands->delete_graph_input(
            parsed_stage, orlgraph::StableId{item}, &error);
    } else if (std::string_view{item_name} == "output") {
        ok = commands->delete_graph_output(
            parsed_stage, orlgraph::StableId{item}, &error);
    } else {
        ok = commands->delete_graph_resource(
            parsed_stage, orlgraph::StableId{item}, &error);
    }
    if (!ok) {
        return runtime_error(
            error.empty()
                ? std::string{"Failed to delete graph "} + item_name
                : error);
    }
    Py_RETURN_NONE;
}

PyObject* py_delete_graph_input(PyObject* self, PyObject* args) {
    return py_delete_graph_item(
        self, args, "delete_graph_input", "input");
}

PyObject* py_delete_graph_output(PyObject* self, PyObject* args) {
    return py_delete_graph_item(
        self, args, "delete_graph_output", "output");
}

PyObject* py_delete_graph_resource(PyObject* self, PyObject* args) {
    return py_delete_graph_item(
        self, args, "delete_graph_resource", "resource");
}

PyObject* py_connect_graph(
    PyObject* self,
    PyObject* args)
{
    const char* stage = nullptr;
    PyObject* spec = nullptr;
    if (!PyArg_ParseTuple(args, "sO:connect_graph", &stage, &spec)) {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    viewer_core::QueryValue value;
    orlgraph::Connection connection;
    std::string error;
    if (!python_to_query_value(spec, value)
        || !viewer_core::query_value_to_connection(
            value, connection, &error))
    {
        return runtime_error(
            error.empty() ? "Invalid graph connection" : error);
    }
    orlgraph::GraphStage parsed_stage;
    if (!parse_graph_stage_text(stage, parsed_stage, error)
        || !commands->connect_graph(
            parsed_stage, std::move(connection), &error))
    {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_disconnect_graph(
    PyObject* self,
    PyObject* args)
{
    const char* stage = nullptr;
    PyObject* index_object = nullptr;
    if (!PyArg_ParseTuple(
            args, "sO:disconnect_graph", &stage, &index_object))
    {
        return nullptr;
    }
    if (!PyLong_Check(index_object)) {
        return runtime_error("connection_index must be an integer");
    }
    const auto index = PyLong_AsUnsignedLongLong(index_object);
    if (PyErr_Occurred()) {
        return nullptr;
    }
    if (index > std::numeric_limits<std::size_t>::max()) {
        return runtime_error("connection_index is too large");
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    orlgraph::GraphStage parsed_stage;
    std::string error;
    if (!parse_graph_stage_text(stage, parsed_stage, error)
        || !commands->disconnect_graph(
            parsed_stage, static_cast<std::size_t>(index), &error))
    {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_set_graph_node_parameter(
    PyObject* self,
    PyObject* args)
{
    const char* stage = nullptr;
    const char* node = nullptr;
    const char* parameter = nullptr;
    PyObject* value_object = nullptr;
    if (!PyArg_ParseTuple(
            args, "sssO:set_graph_node_parameter",
            &stage, &node, &parameter, &value_object))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    viewer_core::QueryValue value;
    orlgraph::ConstantValue constant;
    std::string error;
    if (!python_to_query_value(value_object, value)
        || !viewer_core::query_value_to_constant(
            value, std::nullopt, constant, &error))
    {
        return runtime_error(
            error.empty() ? "Invalid graph constant" : error);
    }
    orlgraph::GraphStage parsed_stage;
    if (!parse_graph_stage_text(stage, parsed_stage, error)
        || !commands->set_graph_node_parameter(
            parsed_stage, orlgraph::StableId{node}, parameter,
            std::move(constant), &error))
    {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_delete_graph_node_parameter(
    PyObject* self,
    PyObject* args)
{
    const char* stage = nullptr;
    const char* node = nullptr;
    const char* parameter = nullptr;
    if (!PyArg_ParseTuple(
            args, "sss:delete_graph_node_parameter",
            &stage, &node, &parameter))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    orlgraph::GraphStage parsed_stage;
    std::string error;
    if (!parse_graph_stage_text(stage, parsed_stage, error)
        || !commands->delete_graph_node_parameter(
            parsed_stage, orlgraph::StableId{node}, parameter, &error))
    {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_set_graph_parameter_mapping(
    PyObject* self,
    PyObject* args)
{
    const char* stage = nullptr;
    const char* node = nullptr;
    PyObject* spec = nullptr;
    if (!PyArg_ParseTuple(
            args, "ssO:set_graph_parameter_mapping",
            &stage, &node, &spec))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    viewer_core::QueryValue value;
    orlgraph::ParameterMapping mapping;
    std::string error;
    if (!python_to_query_value(spec, value)
        || !viewer_core::query_value_to_parameter_mapping(
            value, mapping, &error))
    {
        return runtime_error(
            error.empty() ? "Invalid graph parameter mapping" : error);
    }
    orlgraph::GraphStage parsed_stage;
    if (!parse_graph_stage_text(stage, parsed_stage, error)
        || !commands->set_graph_parameter_mapping(
            parsed_stage, orlgraph::StableId{node},
            std::move(mapping), &error))
    {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_delete_graph_parameter_mapping(
    PyObject* self,
    PyObject* args)
{
    const char* stage = nullptr;
    const char* node = nullptr;
    const char* parameter = nullptr;
    if (!PyArg_ParseTuple(
            args, "sss:delete_graph_parameter_mapping",
            &stage, &node, &parameter))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    orlgraph::GraphStage parsed_stage;
    std::string error;
    if (!parse_graph_stage_text(stage, parsed_stage, error)
        || !commands->delete_graph_parameter_mapping(
            parsed_stage, orlgraph::StableId{node}, parameter, &error))
    {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_clear_graph_parameter_mappings(
    PyObject* self,
    PyObject* args)
{
    const char* stage = nullptr;
    const char* node = nullptr;
    if (!PyArg_ParseTuple(
            args, "ss:clear_graph_parameter_mappings",
            &stage, &node))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    orlgraph::GraphStage parsed_stage;
    std::string error;
    if (!parse_graph_stage_text(stage, parsed_stage, error)
        || !commands->clear_graph_parameter_mappings(
            parsed_stage, orlgraph::StableId{node}, &error))
    {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_map_graph_input(
    PyObject* self,
    PyObject* args,
    const bool by_binding)
{
    const char* first = nullptr;
    const char* second = nullptr;
    const char* function_name = by_binding
        ? "map_graph_input_by_binding" : "map_graph_input";
    if (!PyArg_ParseTuple(
            args, "ss", &first, &second))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    std::string error;
    const bool ok = by_binding
        ? commands->map_graph_input_by_binding(first, second, &error)
        : commands->map_graph_input(
            orlgraph::StableId{first},
            orlgraph::StableId{second}, &error);
    if (!ok) {
        return runtime_error(
            error.empty()
                ? std::string{"Failed to "} + function_name : error);
    }
    Py_RETURN_NONE;
}

PyObject* py_map_graph_input_by_id(PyObject* self, PyObject* args) {
    return py_map_graph_input(self, args, false);
}

PyObject* py_map_graph_input_by_binding(
    PyObject* self, PyObject* args)
{
    return py_map_graph_input(self, args, true);
}

PyObject* py_unmap_graph_input(
    PyObject* self,
    PyObject* args)
{
    const char* graph_input = nullptr;
    if (!PyArg_ParseTuple(
            args, "s:unmap_graph_input", &graph_input))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    std::string error;
    if (!commands->unmap_graph_input(
            orlgraph::StableId{graph_input}, &error))
    {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_clear_graph_input_mappings(
    PyObject* self, PyObject*)
{
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    commands->clear_graph_input_mappings();
    Py_RETURN_NONE;
}

PyObject* py_start_live_control(
    PyObject*,
    PyObject* args,
    PyObject* kwargs)
{
    int port = 0;
    PyObject* token_object = Py_None;
    PyObject* endpoint_file_object = Py_None;
    static const char* keywords[] = {
        "port", "token", "endpoint_file", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "|iOO:start_live_control",
            const_cast<char**>(keywords),
            &port, &token_object, &endpoint_file_object))
    {
        return nullptr;
    }
    if (port < 0 || port > 65535) {
        PyErr_SetString(
            PyExc_ValueError, "port must be between 0 and 65535");
        return nullptr;
    }

    std::string token;
    if (token_object != Py_None) {
        if (!PyUnicode_Check(token_object)) {
            PyErr_SetString(
                PyExc_TypeError, "token must be a string or None");
            return nullptr;
        }
        const char* value = PyUnicode_AsUTF8(token_object);
        if (value == nullptr) {
            return nullptr;
        }
        token = value;
    }

    std::filesystem::path endpoint_file;
    if (endpoint_file_object != Py_None) {
        if (!PyUnicode_Check(endpoint_file_object)) {
            PyErr_SetString(
                PyExc_TypeError,
                "endpoint_file must be a string or None");
            return nullptr;
        }
        const char* value = PyUnicode_AsUTF8(endpoint_file_object);
        if (value == nullptr) {
            return nullptr;
        }
        endpoint_file = value;
    }

    auto* callbacks = g_live_control_callbacks;
    if (callbacks == nullptr || !callbacks->start) {
        return runtime_error(
            "Live control is not connected to the current viewer");
    }
    std::string error;
    if (!callbacks->start(
            static_cast<std::uint16_t>(port),
            token, endpoint_file, &error))
    {
        return runtime_error(
            error.empty() ? "Unable to start live control" : error);
    }
    const auto endpoint = callbacks->endpoint
        ? callbacks->endpoint() : EmbeddedLiveControlEndpoint{};
    const bool running = callbacks->running
        ? callbacks->running() : true;
    return live_endpoint_dict(endpoint, true, running);
}

PyObject* py_stop_live_control(PyObject*, PyObject*) {
    auto* callbacks = g_live_control_callbacks;
    if (callbacks == nullptr || !callbacks->stop) {
        return runtime_error(
            "Live control is not connected to the current viewer");
    }
    callbacks->stop();
    Py_RETURN_NONE;
}

PyObject* py_live_control_status(PyObject*, PyObject*) {
    auto* callbacks = g_live_control_callbacks;
    const bool available =
        callbacks != nullptr && static_cast<bool>(callbacks->start)
        && static_cast<bool>(callbacks->stop);
    const bool running = available && callbacks->running
        ? callbacks->running() : false;
    const auto endpoint = available && callbacks->endpoint
        ? callbacks->endpoint() : EmbeddedLiveControlEndpoint{};
    return live_endpoint_dict(endpoint, available, running);
}

PyObject* py_mesh_batch_name_call(
    PyObject* args,
    const std::function<bool(std::string_view, std::string*)>& callback,
    const char* missing)
{
    const char* mesh_name = nullptr;
    if (!PyArg_ParseTuple(args, "s", &mesh_name) || mesh_name == nullptr) {
        return nullptr;
    }
    if (!callback) {
        return runtime_error(missing);
    }
    std::string error;
    if (!callback(mesh_name, &error)) {
        return runtime_error(
            error.empty() ? "Unable to update mesh batching" : error);
    }
    Py_RETURN_NONE;
}

PyObject* py_break_mesh_batch(PyObject*, PyObject* args) {
    auto* callbacks = g_mesh_batch_callbacks;
    return py_mesh_batch_name_call(
        args,
        callbacks == nullptr
            ? std::function<bool(std::string_view, std::string*)>{}
            : callbacks->break_mesh,
        "Mesh batching is not connected to the current viewer");
}

PyObject* py_allow_mesh_batch(PyObject*, PyObject* args) {
    auto* callbacks = g_mesh_batch_callbacks;
    return py_mesh_batch_name_call(
        args,
        callbacks == nullptr
            ? std::function<bool(std::string_view, std::string*)>{}
            : callbacks->allow_mesh,
        "Mesh batching is not connected to the current viewer");
}

PyObject* py_rebuild_mesh_batches(PyObject*, PyObject*) {
    auto* callbacks = g_mesh_batch_callbacks;
    if (callbacks == nullptr || !callbacks->rebuild) {
        return runtime_error(
            "Mesh batching is not connected to the current viewer");
    }
    std::string error;
    if (!callbacks->rebuild(&error)) {
        return runtime_error(
            error.empty() ? "Unable to rebuild mesh batches" : error);
    }
    Py_RETURN_NONE;
}

PyObject* py_capture_viewport(PyObject*, PyObject*) {
    auto* callbacks = g_viewport_capture_callbacks;
    if (callbacks == nullptr || !callbacks->capture) {
        return runtime_error(
            "Viewport capture is not connected to the current viewer");
    }

    EmbeddedViewportCapture capture;
    std::string error;
    if (!callbacks->capture(capture, &error)) {
        return runtime_error(
            error.empty() ? "Unable to capture the current viewport" : error);
    }

    PyObject* result = PyDict_New();
    if (result == nullptr) {
        return nullptr;
    }
    const auto add = [&](const char* key, PyObject* value) {
        if (value == nullptr || PyDict_SetItemString(result, key, value) != 0) {
            Py_XDECREF(value);
            return false;
        }
        Py_DECREF(value);
        return true;
    };
    if (!add("width", PyLong_FromUnsignedLong(capture.width))
        || !add("height", PyLong_FromUnsignedLong(capture.height))
        || !add(
            "bytes_per_pixel",
            PyLong_FromUnsignedLong(capture.bytes_per_pixel))
        || !add("row_pitch", PyLong_FromUnsignedLong(capture.row_pitch))
        || !add("format", PyUnicode_FromString(capture.format.c_str()))
        || !add(
            "native_format",
            PyLong_FromUnsignedLong(capture.native_format))
        || !add(
            "frame_serial",
            PyLong_FromUnsignedLongLong(capture.frame_serial))
        || !add(
            "pixels",
            PyBytes_FromStringAndSize(
                reinterpret_cast<const char*>(capture.pixels.data()),
                static_cast<Py_ssize_t>(capture.pixels.size()))))
    {
        Py_DECREF(result);
        return nullptr;
    }
    return result;
}

PyMethodDef module_methods[] = {
    {"start_live_control",
        reinterpret_cast<PyCFunction>(py_start_live_control),
        METH_VARARGS | METH_KEYWORDS,
        "Start the authenticated local live-control bridge."},
    {"stop_live_control", py_stop_live_control, METH_NOARGS,
        "Stop the local live-control bridge."},
    {"live_control_status", py_live_control_status, METH_NOARGS,
        "Return local live-control availability and endpoint metadata."},
    {"capture_viewport", py_capture_viewport, METH_NOARGS,
        "Return raw pixels from the most recently completed viewport frame."},
    {"break_mesh_batch", py_break_mesh_batch, METH_VARARGS,
        "Remove one mesh from load-time draw batching."},
    {"allow_mesh_batch", py_allow_mesh_batch, METH_VARARGS,
        "Allow one mesh to rejoin load-time draw batching."},
    {"rebuild_mesh_batches", py_rebuild_mesh_batches, METH_NOARGS,
        "Rebuild same-shader scene mesh batches."},
    {"new_project", py_new_project, METH_NOARGS,
        "Reset the shared GUI document."},
    {"save", py_save, METH_VARARGS, "Save the shared project."},
    {"load", py_load, METH_VARARGS, "Load the shared project."},
    {"create_joint",
        reinterpret_cast<PyCFunction>(py_create_joint),
        METH_VARARGS | METH_KEYWORDS, "Create a joint."},
    {"create_locator",
        reinterpret_cast<PyCFunction>(py_create_locator),
        METH_VARARGS | METH_KEYWORDS, "Create a locator."},
    {"create_controller",
        reinterpret_cast<PyCFunction>(py_create_controller),
        METH_VARARGS | METH_KEYWORDS, "Create a controller."},
    {"create_ik", py_create_ik, METH_VARARGS, "Create a two-bone IK setup."},
    {"rename",
        reinterpret_cast<PyCFunction>(py_rename),
        METH_VARARGS | METH_KEYWORDS, "Rename a component."},
    {"select",
        reinterpret_cast<PyCFunction>(py_select),
        METH_VARARGS | METH_KEYWORDS, "Select components."},
    {"set_transform",
        reinterpret_cast<PyCFunction>(py_set_transform),
        METH_VARARGS | METH_KEYWORDS,
        "Set a world-space translation or 4x4 transform matrix."},
    {"list_components",
        reinterpret_cast<PyCFunction>(py_list_components),
        METH_VARARGS | METH_KEYWORDS, "List shared components."},
    {"get_session_info", py_get_session_info, METH_NOARGS,
        "Return shared session metadata."},
    {"get_scene_snapshot",
        reinterpret_cast<PyCFunction>(py_get_scene_snapshot),
        METH_VARARGS | METH_KEYWORDS,
        "Return the complete shared scene snapshot."},
    {"get_component",
        reinterpret_cast<PyCFunction>(py_get_component),
        METH_VARARGS | METH_KEYWORDS,
        "Return a rich component by name or numeric ID."},
    {"get_selection", py_get_selection, METH_NOARGS,
        "Return the current selection as component references."},
    {"get_roles", py_get_roles, METH_NOARGS,
        "Return named component roles."},
    {"get_scene_meshes",
        reinterpret_cast<PyCFunction>(py_get_scene_meshes),
        METH_VARARGS | METH_KEYWORDS,
        "Return scene meshes and optional mesh arrays."},
    {"get_scene_objects", py_get_scene_objects, METH_NOARGS,
        "Return scene objects and model matrices."},
    {"get_scene_object",
        reinterpret_cast<PyCFunction>(py_get_scene_object),
        METH_VARARGS | METH_KEYWORDS,
        "Return one scene object by name or stable ID."},
    {"set_scene_object_transform",
        reinterpret_cast<PyCFunction>(py_set_scene_object_transform),
        METH_VARARGS | METH_KEYWORDS,
        "Set a scene object world or local transform."},
    {"set_scene_object_solver_participates",
        reinterpret_cast<PyCFunction>(
            py_set_scene_object_solver_participates),
        METH_VARARGS | METH_KEYWORDS,
        "Enable or disable typed solver-handle participation for a scene "
        "object."},
    {"set_scene_object_parent",
        reinterpret_cast<PyCFunction>(py_set_scene_object_parent),
        METH_VARARGS | METH_KEYWORDS,
        "Set a typed scene object parent relation."},
    {"clear_scene_object_parent",
        reinterpret_cast<PyCFunction>(py_clear_scene_object_parent),
        METH_VARARGS | METH_KEYWORDS,
        "Clear a scene object parent relation."},
    {"get_graph",
        reinterpret_cast<PyCFunction>(py_get_graph),
        METH_VARARGS | METH_KEYWORDS,
        "Return authored graph metadata."},
    {"get_graph_definitions",
        reinterpret_cast<PyCFunction>(py_get_graph_definitions),
        METH_VARARGS | METH_KEYWORDS,
        "Return registered graph node definitions and ports."},
    {"get_input_mappings", py_get_input_mappings, METH_NOARGS,
        "Return authored graph input mappings."},
    {"reset_graph", reinterpret_cast<PyCFunction>(py_reset_graph),
        METH_VARARGS | METH_KEYWORDS, "Reset one authored graph stage."},
    {"set_graph_metadata",
        reinterpret_cast<PyCFunction>(py_set_graph_metadata),
        METH_VARARGS | METH_KEYWORDS, "Update authored graph metadata."},
    {"create_graph_node",
        reinterpret_cast<PyCFunction>(py_create_graph_node),
        METH_VARARGS | METH_KEYWORDS, "Create an authored graph node."},
    {"delete_graph_node", py_delete_graph_node, METH_VARARGS,
        "Delete an authored graph node."},
    {"create_graph_input", py_create_graph_input, METH_VARARGS,
        "Create an authored graph input."},
    {"create_graph_output", py_create_graph_output, METH_VARARGS,
        "Create an authored graph output."},
    {"create_graph_resource", py_create_graph_resource, METH_VARARGS,
        "Create an authored graph resource."},
    {"delete_graph_input", py_delete_graph_input, METH_VARARGS,
        "Delete an authored graph input."},
    {"delete_graph_output", py_delete_graph_output, METH_VARARGS,
        "Delete an authored graph output."},
    {"delete_graph_resource", py_delete_graph_resource, METH_VARARGS,
        "Delete an authored graph resource."},
    {"connect_graph", py_connect_graph, METH_VARARGS,
        "Add an authored graph connection."},
    {"disconnect_graph", py_disconnect_graph, METH_VARARGS,
        "Delete an authored graph connection by index."},
    {"set_graph_node_parameter", py_set_graph_node_parameter, METH_VARARGS,
        "Set an authored graph node constant."},
    {"delete_graph_node_parameter",
        py_delete_graph_node_parameter, METH_VARARGS,
        "Delete an authored graph node constant."},
    {"set_graph_parameter_mapping",
        py_set_graph_parameter_mapping, METH_VARARGS,
        "Set an authored graph parameter mapping."},
    {"delete_graph_parameter_mapping",
        py_delete_graph_parameter_mapping, METH_VARARGS,
        "Delete an authored graph parameter mapping."},
    {"clear_graph_parameter_mappings",
        py_clear_graph_parameter_mappings, METH_VARARGS,
        "Clear authored graph parameter mappings."},
    {"map_graph_input", py_map_graph_input_by_id, METH_VARARGS,
        "Map a graph input to a scene input."},
    {"map_graph_input_by_binding",
        py_map_graph_input_by_binding, METH_VARARGS,
        "Map a graph input binding to a scene input binding."},
    {"unmap_graph_input", py_unmap_graph_input, METH_VARARGS,
        "Remove a graph input mapping."},
    {"clear_graph_input_mappings",
        py_clear_graph_input_mappings, METH_NOARGS,
        "Clear all graph input mappings."},
    {nullptr, nullptr, 0, nullptr},
};

PyModuleDef module_definition = {
    PyModuleDef_HEAD_INIT,
    "orlviewer_live",
    "Trusted in-process ORL viewer scripting API.",
    sizeof(ModuleState),
    module_methods,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
};

PyMODINIT_FUNC PyInit_orlviewer_live() {
    PyObject* module = PyModule_Create(&module_definition);
    if (module != nullptr) {
        module_state(module)->commands = g_commands;
        module_state(module)->session = g_session;
    }
    return module;
}

std::string fetch_python_error() {
    PyObject* type = nullptr;
    PyObject* value = nullptr;
    PyObject* traceback = nullptr;
    PyErr_Fetch(&type, &value, &traceback);
    PyErr_NormalizeException(&type, &value, &traceback);
    PyObject* text = value == nullptr ? nullptr : PyObject_Str(value);
    std::string result = "Embedded Python script failed";
    if (text != nullptr) {
        const char* utf8 = PyUnicode_AsUTF8(text);
        if (utf8 != nullptr) {
            result = utf8;
        }
    }
    Py_XDECREF(type);
    Py_XDECREF(value);
    Py_XDECREF(traceback);
    Py_XDECREF(text);
    return result;
}

enum class PythonInputMode {
    File,
    Single,
};

bool run_python_code(
    const std::string& script,
    PythonInputMode mode,
    std::string* error,
    std::string* output)
{
    std::string source = script;
    if (mode == PythonInputMode::Single
        && (source.empty() || source.back() != '\n'))
    {
        source.push_back('\n');
    }

    PyObject* main_module = PyImport_AddModule("__main__");
    PyObject* globals = main_module == nullptr
        ? nullptr : PyModule_GetDict(main_module);
    if (output == nullptr) {
        PyObject* result = globals == nullptr
            ? nullptr
            : PyRun_StringFlags(
                source.c_str(),
                mode == PythonInputMode::Single
                    ? Py_single_input : Py_file_input,
                globals, globals, nullptr);
        if (result != nullptr) {
            Py_DECREF(result);
            return true;
        }
        const auto run_error = fetch_python_error();
        if (error != nullptr) {
            *error = run_error;
        }
        return false;
    }

    PyObject* sys_module = PyImport_ImportModule("sys");
    PyObject* io_module = PyImport_ImportModule("io");
    PyObject* old_stdout = sys_module == nullptr
        ? nullptr : PyObject_GetAttrString(sys_module, "stdout");
    PyObject* old_stderr = sys_module == nullptr
        ? nullptr : PyObject_GetAttrString(sys_module, "stderr");
    PyObject* captured_stdout = io_module == nullptr
        ? nullptr : PyObject_CallMethod(io_module, "StringIO", nullptr);
    PyObject* captured_stderr = io_module == nullptr
        ? nullptr : PyObject_CallMethod(io_module, "StringIO", nullptr);

    const bool setup_ok =
        globals != nullptr
        && sys_module != nullptr
        && old_stdout != nullptr
        && old_stderr != nullptr
        && captured_stdout != nullptr
        && captured_stderr != nullptr
        && PyObject_SetAttrString(
            sys_module, "stdout", captured_stdout) == 0
        && PyObject_SetAttrString(
            sys_module, "stderr", captured_stderr) == 0;
    if (!setup_ok) {
        const auto setup_error = fetch_python_error();
        if (sys_module != nullptr && old_stdout != nullptr) {
            if (PyObject_SetAttrString(
                    sys_module, "stdout", old_stdout) != 0)
            {
                PyErr_Clear();
            }
        }
        if (sys_module != nullptr && old_stderr != nullptr) {
            if (PyObject_SetAttrString(
                    sys_module, "stderr", old_stderr) != 0)
            {
                PyErr_Clear();
            }
        }
        Py_XDECREF(captured_stderr);
        Py_XDECREF(captured_stdout);
        Py_XDECREF(old_stderr);
        Py_XDECREF(old_stdout);
        Py_XDECREF(io_module);
        Py_XDECREF(sys_module);
        if (error != nullptr) {
            *error = setup_error;
        }
        return false;
    }

    PyObject* result = PyRun_StringFlags(
        source.c_str(),
        mode == PythonInputMode::Single ? Py_single_input : Py_file_input,
        globals, globals, nullptr);
    std::string run_error;
    if (result == nullptr) {
        run_error = fetch_python_error();
    } else {
        Py_DECREF(result);
    }

    const auto read_capture = [](PyObject* stream) {
        std::string value;
        PyObject* text = PyObject_CallMethod(stream, "getvalue", nullptr);
        if (text != nullptr) {
            if (const char* utf8 = PyUnicode_AsUTF8(text);
                utf8 != nullptr)
            {
                value = utf8;
            } else {
                PyErr_Clear();
            }
        } else {
            PyErr_Clear();
        }
        Py_XDECREF(text);
        return value;
    };
    std::string captured = read_capture(captured_stdout);
    captured += read_capture(captured_stderr);

    if (PyObject_SetAttrString(sys_module, "stdout", old_stdout) != 0) {
        PyErr_Clear();
    }
    if (PyObject_SetAttrString(sys_module, "stderr", old_stderr) != 0) {
        PyErr_Clear();
    }
    Py_DECREF(captured_stderr);
    Py_DECREF(captured_stdout);
    Py_DECREF(old_stderr);
    Py_DECREF(old_stdout);
    Py_DECREF(io_module);
    Py_DECREF(sys_module);

    if (output != nullptr) {
        *output = std::move(captured);
    }
    const bool ok = run_error.empty();
    if (!run_error.empty() && error != nullptr) {
        *error = run_error;
    }
    return ok;
}

} // namespace

EmbeddedPythonHost::EmbeddedPythonHost(
    viewer_headless::Session& session)
    : commands_(session.commands())
    , session_(&session)
    , owner_thread_(std::this_thread::get_id())
{
}

EmbeddedPythonHost::EmbeddedPythonHost(
    viewer_core::SemanticCommandFacade& commands)
    : commands_(commands)
    , owner_thread_(std::this_thread::get_id())
{
}

EmbeddedPythonHost::~EmbeddedPythonHost() {
    shutdown();
}

bool EmbeddedPythonHost::initialize(std::string* error) {
    if (initialized_) {
        return true;
    }
    if (std::this_thread::get_id() != owner_thread_) {
        if (error != nullptr) {
            *error = "Embedded Python must be initialized on its owner thread";
        }
        return false;
    }
    if (Py_IsInitialized()) {
        if (error != nullptr) {
            *error = "Python was initialized before the embedded host";
        }
        return false;
    }
    g_commands = &commands_;
    g_session = session_;
    g_live_control_callbacks = &live_control_callbacks_;
    g_viewport_capture_callbacks = &viewport_capture_callbacks_;
    g_mesh_batch_callbacks = &mesh_batch_callbacks_;
    if (!g_module_registered) {
        if (PyImport_AppendInittab(
                "orlviewer_live", &PyInit_orlviewer_live) == -1)
        {
            g_commands = nullptr;
            g_session = nullptr;
            g_live_control_callbacks = nullptr;
            g_viewport_capture_callbacks = nullptr;
            g_mesh_batch_callbacks = nullptr;
            if (error != nullptr) {
                *error = "Unable to register the embedded ORL Python module";
            }
            return false;
        }
        g_module_registered = true;
    }
    Py_Initialize();
    if (!Py_IsInitialized()) {
        g_commands = nullptr;
        g_session = nullptr;
        g_live_control_callbacks = nullptr;
        g_viewport_capture_callbacks = nullptr;
        g_mesh_batch_callbacks = nullptr;
        if (error != nullptr) {
            *error = "Unable to initialize CPython";
        }
        return false;
    }
    main_thread_state_ = PyEval_SaveThread();
    initialized_ = true;
    return true;
}

bool EmbeddedPythonHost::run_string(
    const std::string& script,
    std::string* error,
    std::string* output)
{
    if (std::this_thread::get_id() != owner_thread_) {
        if (error != nullptr) {
            *error = "Embedded Python scripts must run on the owner thread";
        }
        return false;
    }
    if (!initialized_ || main_thread_state_ == nullptr) {
        if (error != nullptr) {
            *error = "Embedded Python is not initialized";
        }
        return false;
    }
    PyEval_RestoreThread(
        static_cast<PyThreadState*>(main_thread_state_));
    main_thread_state_ = nullptr;

    const bool ok = run_python_code(
        script, PythonInputMode::File, error, output);
    main_thread_state_ = PyEval_SaveThread();
    return ok;
}

bool EmbeddedPythonHost::run_repl(
    const std::string& command,
    std::string* error,
    std::string* output)
{
    if (std::this_thread::get_id() != owner_thread_) {
        if (error != nullptr) {
            *error = "Embedded Python scripts must run on the owner thread";
        }
        return false;
    }
    if (!initialized_ || main_thread_state_ == nullptr) {
        if (error != nullptr) {
            *error = "Embedded Python is not initialized";
        }
        return false;
    }
    PyEval_RestoreThread(
        static_cast<PyThreadState*>(main_thread_state_));
    main_thread_state_ = nullptr;

    const bool ok = run_python_code(
        command, PythonInputMode::Single, error, output);
    main_thread_state_ = PyEval_SaveThread();
    return ok;
}

bool EmbeddedPythonHost::run_file(
    const std::filesystem::path& path,
    std::string* error,
    std::string* output)
{
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) {
        if (error != nullptr) {
            *error = "Unable to open embedded Python script: "
                + path.string();
        }
        return false;
    }
    std::ostringstream contents;
    contents << input.rdbuf();
    return run_string(contents.str(), error, output);
}

void EmbeddedPythonHost::set_live_control_callbacks(
    EmbeddedLiveControlCallbacks callbacks)
{
    live_control_callbacks_ = std::move(callbacks);
    if (initialized_) {
        g_live_control_callbacks = &live_control_callbacks_;
    }
}

void EmbeddedPythonHost::set_viewport_capture_callbacks(
    EmbeddedViewportCaptureCallbacks callbacks)
{
    viewport_capture_callbacks_ = std::move(callbacks);
    if (initialized_) {
        g_viewport_capture_callbacks = &viewport_capture_callbacks_;
    }
}

void EmbeddedPythonHost::set_mesh_batch_callbacks(
    EmbeddedMeshBatchCallbacks callbacks)
{
    mesh_batch_callbacks_ = std::move(callbacks);
    if (initialized_) {
        g_mesh_batch_callbacks = &mesh_batch_callbacks_;
    }
}

void EmbeddedPythonHost::shutdown() {
    if (!initialized_) {
        return;
    }
    // Python finalization and the command façade both require the owner
    // thread. The GUI owns this object and shuts it down before destroying
    // the session; silently skipping a cross-thread finalization is safer
    // than calling into CPython with an unrelated thread state.
    if (std::this_thread::get_id() != owner_thread_) {
        return;
    }
    PyEval_RestoreThread(
        static_cast<PyThreadState*>(main_thread_state_));
    main_thread_state_ = nullptr;
    initialized_ = false;
    g_commands = nullptr;
    g_session = nullptr;
    if (g_live_control_callbacks == &live_control_callbacks_) {
        g_live_control_callbacks = nullptr;
    }
    if (g_viewport_capture_callbacks == &viewport_capture_callbacks_) {
        g_viewport_capture_callbacks = nullptr;
    }
    if (g_mesh_batch_callbacks == &mesh_batch_callbacks_) {
        g_mesh_batch_callbacks = nullptr;
    }
    Py_FinalizeEx();
}

} // namespace ORL::python
