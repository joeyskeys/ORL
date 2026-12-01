#include "embedded_python.hpp"

#include <array>
#include <fstream>
#include <sstream>
#include <string>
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

namespace ORL::python
{
namespace
{

using Commands = viewer_core::SemanticCommandFacade;
using ComponentId = Commands::ComponentId;

Commands* g_commands = nullptr;
bool g_module_registered = false;
EmbeddedLiveControlCallbacks* g_live_control_callbacks = nullptr;

struct ModuleState {
    Commands* commands = nullptr;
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

Commands* require_commands(PyObject* self) {
    auto* commands = commands_from_module(self);
    if (commands == nullptr) {
        PyErr_SetString(
            PyExc_RuntimeError,
            "Embedded ORL Python module is not attached to a session");
    }
    return commands;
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
    static const char* keywords[] = {"name", "position", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "sO:set_transform",
            const_cast<char**>(keywords),
            &name, &position))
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
    glm::vec3 value;
    if (!parse_vec3(position, value)) {
        return nullptr;
    }
    std::string error;
    if (!commands->set_world_translation(component->id, value, &error)) {
        return runtime_error(error);
    }
    Py_RETURN_NONE;
}

PyObject* py_list_components(
    PyObject* self,
    PyObject* args,
    PyObject* kwargs)
{
    const char* kind = "";
    static const char* keywords[] = {"kind", nullptr};
    if (!PyArg_ParseTupleAndKeywords(
            args, kwargs, "|s:list_components",
            const_cast<char**>(keywords), &kind))
    {
        return nullptr;
    }
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    PyObject* result = PyList_New(0);
    if (result == nullptr) {
        return nullptr;
    }
    commands->document().components().for_each(
        [&](const orlrig::Component& component) {
            // Keep filtering in Python-friendly terms without exposing the
            // C++ enum.
            const char* component_kind =
                component.kind == orlrig::ComponentKind::Joint ? "joint"
                : component.kind == orlrig::ComponentKind::Locator ? "locator"
                : component.kind == orlrig::ComponentKind::Controller
                    ? "controller"
                : component.kind == orlrig::ComponentKind::Constraint
                    ? "constraint"
                : component.kind == orlrig::ComponentKind::Curve ? "curve"
                : component.kind == orlrig::ComponentKind::Weight ? "weight"
                : "deformer";
            if (*kind != '\0' && std::string{kind} != component_kind) {
                return;
            }
            PyObject* value = component_dict(*commands, component.id);
            if (value != nullptr) {
                PyList_Append(result, value);
                Py_DECREF(value);
            }
        });
    if (PyErr_Occurred()) {
        Py_DECREF(result);
        return nullptr;
    }
    return result;
}

PyObject* py_get_session_info(PyObject* self, PyObject*) {
    auto* commands = require_commands(self);
    if (commands == nullptr) {
        return nullptr;
    }
    PyObject* result = PyDict_New();
    if (result == nullptr) {
        return nullptr;
    }
    if (PyDict_SetItemString(
            result, "revision",
            PyLong_FromUnsignedLongLong(commands->revision())) != 0
        || PyDict_SetItemString(
            result, "component_count",
            PyLong_FromSize_t(commands->document().components().size())) != 0)
    {
        Py_DECREF(result);
        return nullptr;
    }
    return result;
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

PyMethodDef module_methods[] = {
    {"start_live_control",
        reinterpret_cast<PyCFunction>(py_start_live_control),
        METH_VARARGS | METH_KEYWORDS,
        "Start the authenticated local live-control bridge."},
    {"stop_live_control", py_stop_live_control, METH_NOARGS,
        "Stop the local live-control bridge."},
    {"live_control_status", py_live_control_status, METH_NOARGS,
        "Return local live-control availability and endpoint metadata."},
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
    {"select",
        reinterpret_cast<PyCFunction>(py_select),
        METH_VARARGS | METH_KEYWORDS, "Select components."},
    {"set_transform",
        reinterpret_cast<PyCFunction>(py_set_transform),
        METH_VARARGS | METH_KEYWORDS, "Set a world-space translation."},
    {"list_components",
        reinterpret_cast<PyCFunction>(py_list_components),
        METH_VARARGS | METH_KEYWORDS, "List shared components."},
    {"get_session_info", py_get_session_info, METH_NOARGS,
        "Return shared session metadata."},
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
    g_live_control_callbacks = &live_control_callbacks_;
    if (!g_module_registered) {
        if (PyImport_AppendInittab(
                "orlviewer_live", &PyInit_orlviewer_live) == -1)
        {
            g_commands = nullptr;
            g_live_control_callbacks = nullptr;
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
        g_live_control_callbacks = nullptr;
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
    if (g_live_control_callbacks == &live_control_callbacks_) {
        g_live_control_callbacks = nullptr;
    }
    Py_FinalizeEx();
}

} // namespace ORL::python
