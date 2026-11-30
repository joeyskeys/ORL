# Headless ORL session and data/GUI separation plan

## Status and decision

Status: Phase 1 headless vertical slice implemented; Phases 2-5 remain.

The Python binding should not try to drive the existing `orl_viewer`
executable. A nanobind module loaded by an external Python process cannot
reach the viewer's in-memory `ComponentManager`, graph state, or renderer.
The correct first product is a headless `Session` that owns the same
renderer-independent authoring/runtime model that the GUI will later consume.

Live control of an already-running GUI is a separate process-boundary problem.
It should be added later through an embedded interpreter or a command port /
JSON-RPC layer, not by pretending that an external nanobind module is attached
to the viewer.

## Goals

1. Run rig authoring and evaluation from Python without `QApplication`,
   GLFW, a window, Vulkan, vkkk, or a swapchain.
2. Keep the logical state used by batch Python and the interactive viewer
   identical: components, scene objects, graphs, coordinate frame, weights,
   deformation data, and revisions.
3. Make GUI and rendering optional adapters over that state.
4. Support project load/save and deterministic CPU evaluation first.
5. Leave a well-defined path for headless CUDA and later live GUI control.
6. Keep Python arguments native (`float`, `list`, `tuple`, `str`, `dict`) and
   keep ORL/GLM implementation types inside the binding layer.

## Non-goals for the first slice

- Do not add offscreen Vulkan rendering just to make Python usable.
- Do not make a null or fake `WindowBackend` satisfy GUI operations.
- Do not make the Python extension attach to another process.
- Do not port the full interactive mouse/picking workflow to batch mode.
- Do not expose `glm`, `vkkk`, Vulkan, Qt, or ORL ABI structs as the public
  Python API.
- Do not make CUDA/Vulkan zero-copy mesh interop a prerequisite for the first
  headless release.

## Investigation findings

### The existing renderer-independent foundation

`src/orlexec/orlrig/component_store.hpp/.cpp` is already a standalone data
store. `orlrig::ComponentStore` owns stable component IDs, payloads, names,
creation-order packing, joint parent indices, locator order, transform-parent
relations, revisions, and coordinate-frame conversion. It has no window,
renderer, Vulkan, or vkkk ownership.

The following pieces are also suitable foundations:

- `src/orlexec/orlrig/hierarchy.*` for deterministic hierarchy planning;
- `src/orlexec/orlrig/evaluation.*` for graph evaluation planning;
- `src/orlexec/orlrig/runners.*` for CPU-capable solver, LBS, and auto-weight
  runners;
- `src/orlexec/orl_exec.*` and `orl_graph_exec.*` for host/CPU execution;
- `src/orlexec/orlrig/mesh.hpp`, whose `MeshData` is already a neutral
  positions/indices/model representation;
- `src/orlexec/orlrig/graph_resources.*` for renderer-independent graph
  definitions and registry construction.

The current `exec::Backend::Cpu` path does not mean a completely dependency-
free build: when LLVM is found, `src/orlcomp/CMakeLists.txt` currently also
requires CUDA Toolkit and TBB. That configure-time issue is separate from
runtime Vulkan/window dependence and should be tracked independently.

### Current coupling points

#### `ComponentManager` is not a pure data class

`src/orlviewer/component_manager.hpp` wraps `orlrig::ComponentStore`, but its
public header also owns:

- `DisplayLink` names for vkkk scene/mesh/line/point resources;
- `CurveLink` pointers to vkkk curve classes;
- controller display shapes;
- controller attachments and target lookup.

The vkkk curve include chain reaches Vulkan headers. This is why the current
Python target compiles viewer/vkkk headers even though it does not link a
window or create a context.

The component payload and controller attachment behavior are useful in batch
mode. Display links, curve pointers, and renderer shape state are not.

#### `Selection` mixes authoring selection and a vkkk scene

`src/orlviewer/selection.hpp` requires `vkkk::Scene&` so it can validate and
transform scene-object selections. Component selection is data-oriented, but
the current type cannot be used without the vkkk scene type.

#### `SceneGraphContext` and `SceneInputCatalog` are hard-bound to vkkk

`SceneGraphContext` takes `vkkk::Scene&`. `SceneInputCatalog` reads
`vkkk::Scene`, `DrawableMgr`, `vkkk::Mesh`, and scene-object data to pack
graph inputs. The context also owns graph revisions, hierarchy/evaluation
plans, stage transactions, pose sessions, coordinate-frame conversion, and
project-load quiescing.

Most of that state is logical and should be retained. The scene and mesh
access should be replaced with a neutral scene/model provider. Renderer
quiescing and display refresh should remain callbacks supplied by the GUI
adapter.

#### `GraphSceneRuntime` is CPU-capable but not headless

`src/orlviewer/graph_scene_runtime.*` supports CPU ORL execution, but its
public update path requires `vkkk::Context&`. It extracts input from
`vkkk::Mesh` and writes deformer output back into `vkkk::Mesh`. It also
contains CUDA device-view lifetime and CUDA/Vulkan interop handling. On Qt
builds it includes Qt diagnostic types.

Therefore changing the runtime device from CUDA to CPU is not sufficient.
The neutral evaluator must publish host `MeshData` / buffer results, while a
vkkk-specific runtime adapter may continue to synchronize those results into
GPU meshes.

#### Operations are split inconsistently

The existing interactive operation classes are mostly input/viewport shells:

- `LoadModelOp` combines file dialogs, Assimp/vkkk loading, frame conversion,
  GPU upload, and scene-object creation;
- `ClearSceneOp` owns context/features and project-editor reset callbacks;
- `SelectOp`, `CreateJointOp`, `CreateLocatorOp`, `MoveOp`, `RotateOp`, and
  `ScaleOp` depend on camera/window input;
- `ControlMap` consumes vkkk input and is strictly a host concern.

The recent `ops/scriptable_ops.*` extraction is the correct direction:
`mirror_joints()` and `create_two_bone_ik()` are reusable semantic mutations.
The same extraction is needed for creation, transforms, deletion, binding,
loading, evaluation, and project operations.

#### Project I/O is close, but still orchestration-bound

`project_serialization.*` already serializes the important logical data:
components, attachments, constraints, weights, deformer state, staged graphs,
coordinate frame, external mesh references, and scene objects.

It still requires `SceneGraphContext` and `ComponentManager`, and loading uses
a `ProjectSceneLoader` callback supplied by `main.cpp`. The callback currently
clears `DrawableMgr`, calls `LoadModelOp`, uploads meshes, and recreates
vkkk scene objects. The neutral project document should be parsed/applied
without that callback; asset loading and renderer synchronization should be
optional post-load steps.

Project geometry is external. Batch mode must resolve mesh paths relative to
the project file and return structured missing-asset diagnostics.

#### The original build graph made Python depend on the viewer

Before this implementation, the Python CMake file explicitly required the
viewer, the VKKK RHI backend, vkkk headers, and viewer-side
`component_manager.cpp`. The root viewer target was also monolithic.

The first headless slice now builds `orlviewer_core`,
`orlviewer_headless`, and the nanobind module independently of
`ORL_BUILD_VIEWER` and `ORL_BUILD_RHI_ADAPTERS`. The legacy executable still
has its original vkkk-coupled ownership and is not yet backed by the same
`AuthoringDocument`.

The RHI contract already has an `offscreen` capability, but
`VkkkAdapter::initialize()` explicitly rejects offscreen mode. That is
relevant for offscreen rendering, but it should not block a data-only batch
session.

## Target architecture

The dependency direction should become:

```text
orlgraph / orlexec / orlrig
              |
              v
     orlviewer_core
     ----------------
     AuthoringDocument
     SceneModel / MeshRepository
     SelectionModel
     GraphSession
     CPU GraphEvaluator
     ProjectDocument / Project I/O
     Semantic authoring commands
          |                 |
          v                 v
   HeadlessSession      GUI presentation
   Python / batch       Qt + input + RHI
                         vkkk/GLFW/Vulkan
```

The core must not include `gui/*`, `WindowBackend`, `vkkk::Context`,
`vkkk::Scene`, Vulkan, Qt, ImGui, or RHI adapter headers.

### Proposed target split

Use names that make the dependency boundary visible. Exact names may change,
but the direction should remain:

1. `orlviewer_core`
   - neutral authoring/session data;
   - graph context and CPU evaluation;
   - project document and core serialization;
   - semantic commands and structured diagnostics;
   - no vkkk/Qt/Vulkan/window dependency.

2. `orlviewer_assets`
   - neutral mesh asset representation and file loading;
   - frame conversion over neutral mesh data;
   - optional Assimp dependency;
   - no GPU upload or scene renderer ownership.

3. `orlviewer_gui`
   - current `orl_viewer` composition;
   - Qt/GLFW input, panels, camera, picking, display features;
   - vkkk scene/resource cache and selected RHI adapter;
   - synchronization from `orlviewer_core` change sets to display resources.

4. `orlviewer_headless`
   - a small C++ batch/session façade over `orlviewer_core`;
   - default CPU backend;
   - optional asset loading through `orlviewer_assets`;
   - no GUI initialization.

5. `orlviewer_python`
   - nanobind module built against `orlviewer_headless` and
     `orlviewer_core`;
   - does not imply `ORL_BUILD_VIEWER`, `ORL_BUILD_RHI_ADAPTERS`, or VKKK.

The existing executable target may remain named `orl_viewer`; the reusable
library should not be hidden inside that executable.

## Core types and ownership changes

### 1. Make the authoring document the shared owner

Introduce an `AuthoringDocument` / `SessionState` that owns:

- one authoritative `orlrig::ComponentStore`;
- viewer-neutral metadata and names;
- controller attachments and transform-parent authoring state;
- weights, constraints, deformers, and graph documents;
- coordinate frame and per-session revisions;
- optional neutral scene objects and mesh references;
- selection IDs as user/session state.

Prefer keeping `orlrig::ComponentStore` authoritative rather than copying
joint/controller/locator payloads into a second store.

Move `ComponentManager` responsibilities into two layers:

- a core authoring manager for metadata, attachments, transforms, and
  semantic shapes if shapes are considered part of the authoring contract;
- a GUI display registry for `DisplayLink`, curve pointers, GPU names, and
  renderer-only shape geometry.

Do not solve the problem by leaving vkkk display pointers in a nominally
headless `ComponentManager`; that preserves the include and ownership leak.

### 2. Introduce a neutral scene/model abstraction

The core needs scene objects independent of `vkkk::Scene`:

- stable object name;
- mesh asset name/reference;
- model transform;
- optional loaded neutral mesh data;
- source path and frame metadata.

For rigging/deformation, expose neutral `orlrig::MeshData` or a richer
`MeshAsset` with positions, normals/UVs when needed by rendering, indices,
model transform, and source path. The GUI adapter converts this to vkkk mesh
storage; the headless evaluator reads/writes the same neutral data.

The neutral scene must be instance-owned. Do not reuse the global
`DrawableMgr` singleton in batch mode.

### 3. Split selection

Create a core selection model keyed by `ComponentId` and neutral scene-object
IDs. It should provide focus, ordered selections, validity, and revision
tracking without a renderer scene.

The GUI selection/picking layer can add viewport-only state and translate
pick results into core selection IDs. Existing transform attribute behavior
should be refactored to operate on core model objects, not on a vkkk scene.

### 4. Split graph inputs and evaluation

Refactor `SceneInputCatalog` to use a neutral scene/input provider. It should
pack host joints, locators, controllers, weights, inverse binds, mesh
positions, and handles without knowing how a mesh is displayed.

Extract a `GraphEvaluator` / `GraphExecutionSession` from
`GraphSceneRuntime`:

- graph validation and schedule/plan construction;
- runtime node registration and ORL segment compilation;
- CPU `OrlGraphExecution`;
- host result publication to the neutral model;
- structured errors, phase, telemetry, and revision handling.

Keep a separate `VkkkGraphRuntime` or renderer bridge for:

- CUDA device view ownership;
- CUDA/Vulkan synchronization;
- vkkk mesh buffer writes;
- `vkkk::Context::wait_idle()`;
- display/backend-specific failure handling.

The first headless implementation should use host/CPU buffers. Headless CUDA
can be added after the lifetime contract is explicit and tested independently.

### 5. Replace process-global runtime state

`runtime_config` is currently an inline process-global object used by
components, graph runtime, and the GUI. That prevents safe multiple Python
sessions and makes tests order-dependent.

Introduce a per-session `SessionConfig` and `EvaluationState`, for example:

```cpp
struct SessionConfig {
    exec::Backend backend = exec::Backend::Cpu;
    bool evaluate_orl = false;
    Frame coordinate_frame = frame_gl;
};
```

The GUI may mirror this state into UI widgets. It must not be the owner of
the evaluator's configuration. A compatibility shim can temporarily map the
old global setting while the viewer migration is in progress.

## Headless API shape

The Python object should represent a complete session, not an isolated
`ComponentManager`:

```python
import orlviewer

session = orlviewer.Session(backend="cpu")
session.new_project()

session.create_joint("root", (0, 0, 0))
session.create_joint("mid", (0, 1, 0), parent="root")
session.create_joint("end", x=0, y=2, z=0, parent="mid")
session.create_ik("end")

session.evaluate()
session.save("robot.orlproj")
```

The first public session surface should include:

- `new_project()`, `load(path)`, `save(path)`;
- component creation, deletion, parenting, attachments, mirroring, IK;
- selection by stable name/ID;
- mesh import by path and scene-object creation;
- graph stage access only through a deliberate high-level API initially;
- `evaluate()` / `evaluate_frame()` with structured diagnostics;
- world transforms and neutral mesh/joint result queries;
- `backend`, evaluation phase, telemetry, warnings, and errors.

The binding should translate Python values at the edge. It should return
stable lightweight references or Python dictionaries/tuples, not C++ core
types.

`python::OpsSession` now wraps `viewer_headless::Session`, which owns an
`AuthoringDocument` and has no relationship to a running viewer process.
This is intentionally an in-process batch document. Live control of an
already-running GUI still needs the IPC or embedded-interpreter design
described below.

## GUI integration plan

Refactor `main.cpp` into two startup phases:

1. Construct/configure the shared core session:
   - document;
   - registry;
   - graph session/evaluator;
   - neutral scene/assets;
   - semantic command services.

2. Construct the optional GUI host:
   - `QApplication` or GLFW/WindowBackend;
   - selected RHI adapter;
   - vkkk scene/resource cache;
   - panels, camera, picking, and control map;
   - a synchronization bridge subscribed to core `ChangeSet`s.

Interactive operations should convert input gestures into semantic core
commands. For example, the GUI's screen-space joint placement computes a
world-space position, then calls the same `create_joint(name, position,
parent)` operation used by Python. The core must not know that the position
came from a mouse click.

The GUI may keep modal state, previews, display mode, camera navigation, and
pick buffers. Those are presentation state, not project state.

## Project and asset loading

Split current project loading into:

1. Parse JSON into a neutral `ProjectDocument`;
2. Validate header/version/graph/IDs and report diagnostics;
3. Apply authoring/graph data to a session;
4. Resolve external mesh references through an injected neutral asset loader;
5. Let the GUI optionally upload the loaded assets and rebuild display links.

Keep node graph layout under an optional editor extension. Batch mode should
not need Qt layout objects, but it should preserve layout data on round-trip
when requested.

Create a neutral asset loader from the logic currently combined in
`LoadModelOp`:

- input: path, source frame, target frame;
- output: neutral mesh assets and stable asset names;
- no file dialog;
- no `DrawableMgr`;
- no GPU synchronization.

The GUI wrapper can retain file dialogs and call the same loader.

## CMake/build plan

Change the root build options to express independent products:

```text
ORL_BUILD_CORE              ON/OFF
ORL_BUILD_ASSETS            ON/OFF
ORL_BUILD_HEADLESS          ON/OFF
ORL_BUILD_PYTHON_BINDINGS   ON/OFF
ORL_BUILD_VIEWER            ON/OFF
ORL_BUILD_RHI_ADAPTERS      ON/OFF
```

Recommended dependency rules:

- `ORL_BUILD_PYTHON_BINDINGS` implies core and headless;
- headless does not imply viewer, RHI adapters, vkkk, Vulkan, Qt, GLFW, or
  ImGui;
- viewer implies core and the selected RHI adapter;
- asset loading is independently configurable;
- nanobind discovery remains user-configurable through the existing
  `Python_ROOT_DIR` / `ORL_NANOBIND_DIR` mechanism.

`src/orlviewer/python/CMakeLists.txt` now lives on the headless build path and
does not check `ORL_BUILD_VIEWER` or `ORL_RHI_BACKEND=VKKK`.

The current vkkk-based scene tests should be split so that core/headless tests
can configure and build without adding `thirdparty/vkkk`.

## Phased implementation sequence

### Phase 0 — freeze the boundary and add dependency tests

- Document the core/GUI ownership rule.
- Add a core CMake target, initially containing only the smallest neutral
  pieces that already compile without vkkk.
- Add a build test with `ORL_BUILD_VIEWER=OFF` and no vkkk target.
- Add a source/dependency check that core headers do not include Vulkan, Qt,
  `gui/*`, `WindowBackend`, or `vkkk::Context`.

### Phase 1 — extract authoring and semantic operations

Implemented first slice:

- `orlviewer_core` owns renderer-independent `AuthoringDocument` state;
- `orlviewer_headless` owns the CPU-only batch `Session` façade;
- Python `Session` binds to the headless façade and accepts native Python
  numbers and sequences at the boundary;
- joint, locator, controller, parenting, selection, mirror, attachment,
  two-bone IK, deletion, reset, and coordinate-frame data operations are
  covered by headless C++ tests;
- the headless/Python build works with `ORL_BUILD_VIEWER=OFF` and
  `ORL_BUILD_RHI_ADAPTERS=OFF`.

- Split `ComponentManager` display state from authoring state.
- Add neutral selection and scene-object data.
- Move creation, transform, delete, attachment, mirror, IK, and parenting
  logic behind data-facing commands.
- Make Python bind a real session/document.
- Preserve GUI operations as thin input adapters.

Deliverable: Python can build and inspect a rig in a process that has no GUI
or vkkk library.

### Phase 2 — neutral assets and project I/O

- Add neutral mesh assets and path-based loading.
- Extract frame conversion from vkkk mesh storage.
- Split `ProjectDocument` parsing/application from GUI resource upload.
- Add project round-trip and missing-external-asset diagnostics.

Deliverable: Python can load a project, resolve meshes, edit it, and save it
without opening a window.

### Phase 3 — CPU graph/evaluation session

- Extract CPU graph execution from `GraphSceneRuntime`.
- Refactor input packing to the neutral scene provider.
- Publish solver/deformer results into neutral host buffers/mesh data.
- Move runtime configuration from global state to the session.
- Expose `evaluate()` and structured telemetry/errors.

Deliverable: a batch script can create/load a rig, evaluate it, and query
joint/mesh results deterministically.

### Phase 4 — reconnect the GUI

- Make `orl_viewer` construct the same core session.
- Add the vkkk/RHI display and synchronization bridge.
- Adapt current picking/modal operations to issue core commands.
- Keep renderer-only display links and curves outside the core.
- Run existing GUI behavior against the shared session and preserve project
  compatibility.

Deliverable: opening a project in the GUI and running it through Python use
the same logical document semantics.

### Phase 5 — optional headless CUDA and live control

- Add a headless CUDA execution owner with explicit device-buffer leases and
  synchronization.
- Keep CUDA/Vulkan interop in the GUI adapter only.
- Add either embedded Python in `orl_viewer` or a local command port for
  controlling a running GUI.
- Define command serialization, error responses, and ownership rules before
  exposing remote control.

## Testing and acceptance criteria

### Core/headless tests

- Build with viewer/RHI disabled and no vkkk target.
- Instantiate two independent sessions in one process; mutations and
  evaluation state do not cross-contaminate.
- Create/parent/mirror/delete joints and verify packed indices and world
  transforms.
- Create IK and attachments through the same API used by Python.
- Convert coordinate frames and preserve world-space semantics.
- Load/save project JSON and preserve components, graphs, frame, and external
  asset references.
- Run CPU solver/LBS/auto-weight against neutral `MeshData`.
- Verify deterministic component ordering, diagnostics, and output.

### GUI regression tests

- The existing viewer starts and renders with the core session.
- GUI-created joints/locators/controllers are visible in core queries.
- Python-independent project files open with the same transforms and graph
  state.
- Renderer synchronization updates after core `ChangeSet`s.
- Coordinate-frame switching still quiesces GPU owners before conversion.

### Build acceptance

The minimal headless configuration should be conceptually equivalent to:

```text
ORL_BUILD_VIEWER=OFF
ORL_BUILD_RHI_ADAPTERS=OFF
ORL_BUILD_HEADLESS=ON
ORL_BUILD_PYTHON_BINDINGS=ON
```

It must not require `thirdparty/vkkk`, Vulkan SDK, Qt, GLFW, ImGui, or a
window/display server. The Python import must create no native window and no
`QApplication`.

## Risks and decisions to preserve

- Stable component IDs, project file IDs, packed indices, and runtime handle
  slots are different identities and must remain distinct.
- External project meshes need path resolution and explicit diagnostics.
- `DrawableMgr` is a global singleton and must not be the batch scene owner.
- Device views are borrowed resources; project loads, frame conversion, graph
  rebuilds, and session destruction must invalidate them in a strict order.
- Controller shape/display curve state must not accidentally become required
  project data.
- The existing runtime is specialized around LBS and registered runtime
  adapters; do not promise a generic headless graph executor beyond supported
  node contracts.
- CPU runtime support and CUDA/Vulkan interop should remain separate products.
- A headless session and a live GUI controller are different deployment modes:
  in-process Python shares memory; external Python needs IPC.

## Current implementation boundary and next steps

The first slice delivered items 1-4 above for the supported authoring data:
`AuthoringDocument`, `HeadlessSession`, Python-native argument conversion,
headless CMake targets, and no-vkkk C++ tests. Neutral project I/O,
mesh/assets, CPU graph evaluation, and GUI synchronization remain the next
phases.

The next implementation step should be neutral project load/save. Only after
that boundary is stable should the CPU graph evaluator and mesh loading be
extracted, so the Python API does not accumulate viewer-specific workarounds.
