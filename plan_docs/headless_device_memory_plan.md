# Headless Device Memory Plan

Status: proposed, awaiting review. No code has been changed for this plan.

## Goal

Headless sessions evaluate rigs on the CPU or the GPU without a viewer, a Vulkan
device, or vkkk. Memory management is split by run mode:

- **Viewer mode** keeps today's design unchanged. vkkk owns mesh memory
  (`DrawableMgr` on the CPU, Vulkan buffers on the GPU), CUDA imports the Vulkan
  buffers, and the GPU residency policy releases the CPU copy in GPU mode.
- **Headless mode** uses a program-managed mesh store. Mesh data is always loaded
  into RAM first and stays resident. When the evaluation device is the GPU, the
  store uploads it into CUDA allocations owned by ORL. There is no Vulkan, so no
  CUDA–Vulkan memory sharing, external-memory layout, or cross-API sync exists in
  this mode.

Rig evaluation code does not branch on the run mode. It reaches mesh geometry
through one provider interface that has a viewer implementation and a headless
implementation.

```mermaid
flowchart TB
  Eval["Rig evaluation: solvers, CSR, auto-weights, LBS"] --> Provider["Mesh geometry provider"]
  Provider --> ViewerImpl["Viewer: DrawableMgr and vkkk GPU Context"]
  Provider --> HeadlessImpl["Headless: HeadlessMeshStore"]
  HeadlessImpl --> Ram["RAM: MeshData, always resident"]
  HeadlessImpl -->|"device is GPU"| Cuda["CUDA buffers owned by ORL"]
  ViewerImpl --> Vulkan["Vulkan buffers imported into CUDA"]
```

## Current state

- `viewer_headless::Session` rejects every backend except `"cpu"`
  (`src/orlviewer/headless/headless_session.cpp`), and Python `Session(backend=...)`
  forwards to it.
- Headless sessions only author and query the document. No graph evaluation,
  solver, CSR, auto-weight, or deformer path runs in headless mode, even on the CPU.
- The viewer graph runtime (`graph_scene_runtime.*`, `graph_scene_inputs.*`,
  `vp/mesh_csr_feature.*`, `vp/auto_weight_feature.*`, `vp/deformer_feature.*`,
  `vp/solver_feature.*`) lives in the `orl_viewer` executable. It reaches mesh
  data through `DrawableMgr` and vkkk `Context`, for example
  `mesh_cuda_index_int64_ptr`, `write_mesh_positions_to_cuda`, and
  `restore_cpu_mesh`.
- The `orlexec` rig runners (`LbsRunner`, `AutoWeightRunner`, `SolverRunner`,
  `MeshCsrCompute`) do not depend on vkkk. They support `Backend::Cpu` and
  `Backend::Cuda`, take host `MeshData` or borrowed `DeviceBufferView`s, and
  allocate their own CUDA memory through `orl_gpu.cpp` (`cuMemAlloc`).
- `orlviewer_core` and `orlviewer_headless` do not link vkkk, Vulkan, or Assimp.
  `orlviewer_core` links `orlrig`, `orlgraph`, and `orlgraph_io`, but not `orlexec`.
- `orlrig::MeshData` holds float `positions`, `uint32` `indices`, and `model`.
  ORL kernels use `point` (double4) and int64 indices. In the viewer, conversion
  happens on the GPU in vkkk PTX kernels.

## Design

### Run modes and devices

| Run mode | Device | Mesh memory owner | CPU mesh copy |
| --- | --- | --- | --- |
| Viewer | CPU | `DrawableMgr` | resident |
| Viewer | GPU | vkkk Vulkan buffers | released, restored on demand |
| Headless | CPU | `HeadlessMeshStore` | resident |
| Headless | GPU | `HeadlessMeshStore` CUDA buffers | resident |

`Session(backend)` accepts `"cpu"` and `"cuda"` (alias `"gpu"`). `"cuda"` fails
with a clear message when the CUDA driver or device is unavailable. It never
silently falls back to the CPU. The device is fixed for the session lifetime, the
same way `runtime_config.device` is fixed for the viewer process.

### Mesh geometry provider

Define a core-level interface, `MeshGeometryProvider`, with no vkkk dependency.
It is the same provider as in `reference_only_mesh_pool_plan.md`, extended with
device access:

- `rest_geometry(mesh_id, need_indices)`: host `MeshData` for the rest pose.
- `device_rest_positions(mesh_id)`: `DeviceBufferView` of rest positions in ORL
  `point` layout. GPU device only.
- `device_indices(mesh_id)`: `DeviceBufferView` of int64 indices. GPU device only.
- `write_evaluated_positions(mesh_id, host or device source)`: store the deformed
  result for display or query.
- `evaluated_geometry(mesh_id)`: host copy of the deformed result, read back on
  demand.
- `vertex_count` and `index_count`.

Implementations:

- `ViewerMeshGeometryProvider` wraps today's code: `DrawableMgr`,
  `restore_cpu_mesh`, `mesh_cuda_index_int64_ptr`, `write_mesh_positions_to_cuda`,
  and `write_mesh_positions_from_cuda`. Viewer behavior does not change.
- `HeadlessMeshStore` owns the headless memory described below.

### HeadlessMeshStore

Per mesh ID it holds:

- `MeshData` in RAM: rest positions, uint32 indices, and model. It stays resident
  for the session.
- Lazily created CUDA allocations when the device is the GPU:
  - rest positions converted to `point` on the CPU and uploaded once;
  - indices widened to int64 on the CPU and uploaded once;
  - an evaluated-position buffer written by deformers.
- A host evaluated-position cache that is filled only when a query or Python call
  asks for deformed data.

Rules:

- Conversion to the ORL layout happens on the CPU before upload, because the data
  is already in RAM. No vkkk PTX kernels are needed in headless mode.
- The CPU rest copy is never overwritten by evaluation results.
- CUDA allocations go through the `orlexec` GPU layer (`OrlBuffer` device storage
  or a small owned-allocation helper over `orl_gpu.cpp`). They are freed when the
  mesh is removed, the project is cleared or loaded, or the session is destroyed.
- Frame conversion transforms the RAM copy (positions and winding) and marks the
  device copies stale, so they are re-uploaded on the next GPU use.
- Changing geometry (import, legacy migration, frame conversion) bumps a per-mesh
  geometry revision. Runners and CSR caches use it to invalidate.

### Mesh loading in headless mode

Headless needs geometry in RAM, but it does not link Assimp today. Supported
sources, in order:

1. Legacy `positions` and `indices` arrays in version 5 project files, migrated
   into the store.
2. Programmatic meshes added through the session or Python API (positions,
   indices, model).
3. Source-file import through an optional Assimp-backed loader. It is linked into
   `orlviewer_headless` only when Assimp is available and reuses the viewer import
   conversion (vertex dedupe, flat indices, submesh selection). Without it, a mesh
   reference with only a source path is reported as geometry unavailable.

### Headless evaluation runtime

Add a renderer-independent evaluation driver, `HeadlessRigRuntime`, in a new
`orlviewer_headless_eval` target that links `orlviewer_core`, `orlviewer_headless`,
and `orlexec`. Keep it out of `orlviewer_headless` so authoring-only users avoid
the `orlexec` dependency.

- It owns runners created with the session backend (`Backend::Cpu` or
  `Backend::Cuda`).
- It compiles the document graphs with the same `orlrig` graph compilation the
  viewer uses and evaluates them with dirty propagation from document revisions.
- It gets mesh inputs only through `MeshGeometryProvider`:
  - CPU: host `MeshData` into `LbsRunner::capture_bind` and evaluation, and
    `AutoWeightRunner::run`;
  - GPU: `DeviceBufferView`s into `capture_bind_device`, `evaluate_device*`,
    `AutoWeightRunner::run_device`, and the CSR device path.
- Deformer output is written back through `write_evaluated_positions`. On the GPU
  it stays in the ORL device buffer until it is read back.
- Execution is synchronous per `evaluate()` call. A device-side readback only
  happens when results are requested.

The session API gains `evaluate(frame or time)`, `get_mesh_positions(mesh_id,
evaluated=True)`, and the matching Python bindings. Scene queries with
`include_data=True` and `evaluated=True` return the read-back result.

### Sharing code with the viewer runtime

Graph compilation, input resolution, and runner orchestration are currently
mixed with vkkk calls in `graph_scene_runtime.cpp` and the `vp/*_feature.cpp`
files. Steps:

1. Move each mesh-touching call behind `MeshGeometryProvider` while the code still
   lives in the viewer. Behavior stays the same and the viewer provider is the only
   implementation.
2. Extract the renderer-free orchestration (graph compile, dirty propagation,
   runner calls) into a shared runtime library used by both the viewer and
   `HeadlessRigRuntime`. Viewer-only steps such as draw-buffer updates, picking,
   and debug display stay in the viewer.
3. Add `HeadlessMeshStore` as the second provider.

If step 2 is too large at first, `HeadlessRigRuntime` may start with its own
orchestration for the supported node set (solvers, CSR, auto-weights, LBS). The
parity tests must then cover every supported node, and the shared extraction
follows.

## Implementation steps

1. Add `MeshGeometryProvider` to `orlviewer_core` and route viewer mesh access
   through `ViewerMeshGeometryProvider` with no behavior change.
2. Add `HeadlessMeshStore` with RAM storage, legacy and programmatic loading, frame
   conversion, and revisions.
3. Add CUDA residency to `HeadlessMeshStore`: CPU-side layout conversion, upload,
   evaluated buffers, readback, and lifetime cleanup.
4. Accept `"cuda"` and `"gpu"` in `Session` and Python, with a clear failure when
   CUDA is unavailable.
5. Add `orlviewer_headless_eval` with `HeadlessRigRuntime` and the session and
   Python evaluation APIs.
6. Extract the shared orchestration from the viewer runtime (or start with the
   reduced headless orchestration and extract afterwards).
7. Optional Assimp loader for headless source-file import.
8. Tests and verification.

## Tests

- Session creation: `"cpu"`, `"cuda"`, and `"gpu"` accepted; unknown backends
  rejected; `"cuda"` without a device fails with a clear message.
- `HeadlessMeshStore`: RAM copy stays resident; layout conversion of points and
  int64 indices; upload, re-upload after frame conversion, and cleanup on mesh
  removal, project load, and session destruction.
- Provider contract tests run against the headless store and a fake provider.
- Parity: the same project evaluated by headless CPU, headless CUDA, and (where a
  GPU test runner exists) the viewer runtime produces matching joint transforms,
  CSR, weights, and deformed positions within tolerance.
- Queries: metadata-only queries never upload or read back; `evaluated=True`
  triggers exactly one readback.
- CUDA tests skip cleanly when no CUDA device is present.

Verification uses only the existing `E:/repo/ORL/build` directory. Do not create
another build directory.

## Risks

- **Runtime drift between modes.** Two providers and possibly two orchestration
  paths can diverge. The provider interface and the parity tests are the main
  guard, and the shared orchestration extraction removes most of the risk.
- **Extraction size.** `graph_scene_runtime.cpp` and the features are tightly tied
  to vkkk. Routing through the provider first keeps each step small and testable.
- **Headless geometry sources.** Without an Assimp loader, projects that reference
  only source files cannot evaluate meshes in headless mode.
- **GPU memory use.** Headless GPU mode keeps both RAM and VRAM copies. This is
  intentional, but large batch jobs may need an explicit unload API later.
- **CUDA context ownership.** Headless relies only on the `orl_gpu.cpp` driver
  context. The viewer keeps using the context shared with vkkk interop. The two
  must not be mixed in one process without an explicit decision.
