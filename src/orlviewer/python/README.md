# orlviewer headless Python bindings

Nanobind module that exposes renderer-independent authoring ops as a
scriptable `Session`. It does not create a viewer or native window. ORL/glm
core types stay internal; scripts pass Python `float` / `list` / `tuple`.

## Configure

```bash
cmake -S . -B build \
  -DORL_BUILD_VIEWER=OFF \
  -DORL_BUILD_RHI_ADAPTERS=OFF \
  -DORL_BUILD_HEADLESS=ON \
  -DORL_BUILD_PYTHON_BINDINGS=ON \
  -DPython_ROOT_DIR=/path/to/conda/envs/py311 \
  -DPython_EXECUTABLE=/path/to/conda/envs/py311/python \
  -DORL_NANOBIND_DIR=/path/to/nanobind \
  -DORL_PYTHON_DLL_DIRS=/path/to/runtime/libs
```

`ORL_NANOBIND_DIR` and `ORL_PYTHON_DLL_DIRS` are optional; the latter is
especially useful for Windows Debug builds.

Useful cache variables:

| Variable | Purpose |
|---|---|
| `ORL_BUILD_PYTHON_BINDINGS` | Enable the binding target |
| `Python_ROOT_DIR` / `ORL_PYTHON_ROOT` | Conda/env prefix |
| `ORL_NANOBIND_DIR` / `ORL_NANOBIND_ROOT` | nanobind cmake dir or source tree |
| `ORL_PYTHON_DLL_DIRS` | Extra Windows DLL dirs (semicolon-separated) |

For a Windows Debug build using vcpkg and conda, for example:

```powershell
-DORL_PYTHON_DLL_DIRS="E:/vcpkg/installed/x64-windows/debug/bin;E:/vcpkg/installed/x64-windows/bin;E:/conda/envs/py311;E:/conda/envs/py311/Library/bin"
```

The value is written beside the package as `_dll_dirs.txt`; importing
`orlviewer` registers those directories before loading the native extension.

## Build

```bash
cmake --build build --target _orlviewer --config Release
```

The package is written to `build/python/orlviewer/`.

## Use

```python
import sys
sys.path.insert(0, r"E:\repo\ORL\build\python")

import orlviewer

s = orlviewer.Session()
s.new_project()
s.create_joint("root", (0, 0, 0))
s.create_joint("mid", [0, 1, 0], parent="root")
s.create_joint(name="end", x=0, y=2, z=0, parent="mid")
s.create_locator(1.0, 0.0, 0.0)
s.rename("mid", "elbow_r")
s.select(["root", "elbow_r"])
s.mirror("x")
s.create_ik("end")
print(s.list("joint"))
```

`rename(name, new_name)` changes a component's display/name key while
preserving its stable component ID. The same operation is available through
embedded `orlviewer_live.rename(...)` and `LiveSession.rename(...)`.

`LiveSession.set_transform(name, translation=...)` keeps the compact
translation form. To author a complete world transform, pass a nested
row-major matrix instead:

```python
viewer.set_transform(
    "ik_target_locator1_l",
    matrix=[
        [1.0, 0.0, 0.0, -0.94],
        [0.0, 0.0, -1.0, -0.44],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ],
)
```

## Unified scene queries

The headless binding, the embedded `orlviewer_live` module, and
`LiveSession` use the same read-only query schema:

```python
print(s.get_session_info())
print(s.get_component("mid"))
print(s.get_selection())
print(s.get_roles())
print(s.get_scene_meshes())
print(s.get_scene_objects())
print(s.get_graph())
print(s.get_input_mappings())
snapshot = s.get_scene_snapshot()
```

Component results always contain `id`, `name`, `kind`, `selected`,
`translation`, `translation_available`, and `parent`. Typed payloads are
available under `joint`, `locator`, `controller`, `constraint`, `weight`, or
`deformer`. References contain both stable `id` and resolved `name`.
Creating a locator also creates one attached cross-shaped default controller;
the locator payload exposes its `default_controller` reference. Components,
roles, meshes, objects, and graph lists are deterministic.

Matrices are normalized to nested 4x4 lists in row-major order:
`matrix[row][column]`. This avoids exposing GLM's column-major storage
layout. `schema_version`, `epoch`, and `revision` identify the schema and
logical session state.

Large arrays are metadata-only by default. Request mesh, weight, or deformer
contents explicitly with `include_data=True`. Mesh arrays are materialized
through the active geometry provider. If that geometry is unavailable,
`data_included` is false and `geometry_unavailable` is true:

```python
mesh_metadata = s.get_scene_meshes()
mesh_with_vertices = s.get_scene_meshes(include_data=True)
component_with_weights = s.get_component("weights", include_data=True)
```

## Graph queries and authoring

`Session` and `LiveSession` expose the same graph API. Use
`get_graph_definitions(stage)` to discover registered node definitions and
their typed ports before authoring a solver or deformer graph:

```python
stage = "solver"
s.reset_graph(stage, module_id="example.solver")
s.create_graph_input(stage, {
    "id": "joints",
    "type": "buffer<handle:orlrig::joint_handle>",
    "domain": "joint",
    "shape": "joint_count",
    "binding": "scene.rig.joints",
})
node_name = "arm_ik"
s.create_graph_node(
    stage,
    "orlrig.solver.ik_two_bone",
    name=node_name,
)
s.create_graph_output(stage, {
    "id": "status",
    "type": "int64",
})
s.connect_graph(stage, {
    "source": {"kind": "graph_input", "owner": "joints"},
    "destination": {
        "kind": "node_port", "owner": node_name, "port": "root",
    },
})
print(s.get_graph(stage))
```

Graph specs use Python-native dictionaries, lists, strings, numbers, and
booleans. The authoring methods include graph metadata, nodes, inputs,
outputs, resources, typed connections, node constants, parameter mappings,
and graph-input mappings. Deleting a node or interface also removes authored
connections that reference it. `get_graph(stage)` returns the canonical
serialized graph state, so the same script can be used locally or against a
running GUI through `LiveSession`.

The live client exposes the same methods and fields; it only unwraps the
named response arrays from the authenticated wire protocol.

## Control a running GUI

Start the viewer with the optional, loopback-only bridge:

```powershell
.\orl_viewer.exe --live-control --live-control-file=orl-live.json
```

The endpoint file contains the per-process token. An external Python process
can attach without creating a second document:

```python
import orlviewer

with orlviewer.LiveSession.from_endpoint_file("orl-live.json") as gui:
    gui.create_joint("root", (0, 1, 0))
    print(gui.list_components("joint"))
```

The bridge allowlists semantic operations and dispatches them on the GUI
thread. It does not expose arbitrary remote Python evaluation.

The bridge is off by default. In a Qt viewer with embedded Python, it can
instead be started explicitly from the Script Editor:

```python
info = orl.start_live_control(
    endpoint_file="orl-live.json",
    # port=0 selects an available local port
)
print(info)
```

Use `orl.stop_live_control()` to stop it. `start_live_control()` returns the
host, selected port, and authentication token; the optional endpoint file
contains the same information for an external `LiveSession`.

For trusted in-process DCC-style scripts, configure
`ORL_BUILD_EMBEDDED_PYTHON=ON` and launch
`orl_viewer.exe --python-script=script.py`. The script imports
`orlviewer_live` and uses the same semantic operations. This is intentionally
separate from the external client and is disabled by default.

When the Qt viewer is built with `ORL_BUILD_EMBEDDED_PYTHON=ON`, the
`Window > Script Editor` menu opens a standalone editor window. Its script
editor and persistent REPL run on the GUI thread against the current viewer
session, and display captured stdout/stderr in the output pane. Opening the
window lazily starts the embedded interpreter when the viewer was not started
with `--embedded-python`; the REPL starts with `orlviewer_live` available as
`orl`.
