# Reference-only Mesh Pool Plan

Status: proposed, awaiting review. No code has been changed for this plan.

## Goal

`SceneModel::MeshPool` becomes the single, global mesh inventory. Each entry is a
reference: a stable mesh ID plus the metadata needed for UI, queries, and project
persistence. The pool never owns vertex or index geometry.

Geometry is owned by a separate store that depends on the run mode. Memory
management is split by run mode as described in `headless_device_memory_plan.md`:

- Viewer/GUI: the existing vkkk `DrawableMgr` and GPU `Context`. The GPU residency
  policy decides when the CPU copy is released. This mode does not change.
- Headless: `HeadlessMeshStore`, which keeps the mesh copy resident in RAM for the
  whole session and, when the device is the GPU, also owns CUDA copies uploaded
  from RAM.

Both stores are reached through one `MeshGeometryProvider` interface, shared with
the headless device memory plan.

```mermaid
flowchart LR
  ImportedMesh --> MeshPool["MeshPool: MeshReference"]
  ImportedMesh --> ViewerStore["Viewer: DrawableMgr and GPU"]
  ImportedMesh --> HeadlessStore["Headless: HeadlessMeshStore, RAM and optional CUDA"]
  MeshPool --> QueryApi["Query, Python and live APIs"]
  QueryApi --> GeometryProvider["MeshGeometryProvider"]
  GeometryProvider --> ViewerStore
  GeometryProvider --> HeadlessStore
```

## Relationship to the headless device memory plan

- This plan owns the `MeshReference` pool, persistence, and the query APIs.
- `headless_device_memory_plan.md` owns headless GPU support, CUDA residency in
  `HeadlessMeshStore`, and headless evaluation.
- `MeshGeometryProvider` and the RAM part of `HeadlessMeshStore` are shared. Build
  them once, in whichever plan is implemented first, using the full interface from
  the headless device memory plan (host rest geometry, device views, evaluated
  positions). The other plan then only adds its own parts.
- Recommended order: this plan first, so the pool stops copying geometry before
  headless evaluation starts reading meshes through the provider.

## Current state

- `MeshAsset { name, source_path, orlrig::MeshData data }` in
  `src/orlviewer/core/mesh_pool.hpp` keeps a full copy of positions and indices.
- `LoadModelOp::load_file` (`src/orlviewer/ops/load_model_op.cpp`) copies the
  converted vkkk vertices and indices into that pool entry. In GPU mode the vkkk
  CPU buffers are released, but this second copy is never freed.
- Only these places read `MeshAsset::data`:
  - `SceneModel::convert_coordinate_frame` (`core/scene_model.cpp`);
  - both project serializers;
  - `build_scene_snapshot` (`core/scene_query.cpp`);
  - the scene provider and loader in `main.cpp`;
  - two headless tests.
- Render, deformer, CSR, auto-weight, and graph input paths already use
  `DrawableMgr` and the GPU `Context`, not the pool geometry.
- `orlviewer_core` and `orlviewer_headless` do not link vkkk or Assimp.

## Design

### MeshReference

Replace `MeshAsset` with a metadata-only entry in
`src/orlviewer/core/mesh_pool.hpp` and `.cpp`:

- `id`: stable mesh ID. In this step it equals the current unique mesh name, so
  scene objects, deformers, caches, and JSON `mesh_name` fields keep working.
- `source_path` and `source_submesh`: where the mesh was imported from.
- `model`: asset model matrix.
- `vertex_count`.
- `index_count`: flat index count, equal to vkkk `icnt * 3`.

`MeshPool` API:

- keep `clear`, `add`, `remove`, `find`, `contains`, `revision`, and the const
  entry list;
- remove mutable access to the entry list;
- add explicit mutators for source path and counts, bumping `revision`.

`SceneModel` keeps its mesh/object validation and the cascade that removes objects
when a mesh is removed.

### Mesh geometry provider

Add `MeshGeometryProvider` to `orlviewer_core`, with no vkkk dependency. This plan
needs only its host part: materialize `orlrig::MeshData` for a mesh ID on explicit
request, stating whether indices are needed. It always returns the rest pose. The
device-view and evaluated-position members are defined in
`headless_device_memory_plan.md`. Declare them now so the interface does not change
later, and implement them in that plan.

Implementations:

- `ViewerMeshGeometryProvider`: reads `DrawableMgr` if the CPU copy is resident.
  Otherwise it restores the rest geometry from the GPU through the existing
  `restore_cpu_mesh` path and releases it again afterwards. It always returns the
  rest pose, not the current posed vertices.
- `HeadlessMeshStore`: owns `MeshData` per mesh ID in RAM, resident for the
  session. Its CUDA residency is added by the headless device memory plan.
- No provider available: the caller gets a defined "geometry unavailable" result.

The duplicated local `extract_mesh` helpers in `graph_scene_runtime.cpp` and
`auto_weight_feature.cpp` can later share the viewer provider. That cleanup is
optional for this step.

### Frame conversion

- `SceneModel::convert_coordinate_frame` stops touching mesh geometry and only
  converts object and model matrices.
- Viewer geometry conversion remains in `SceneGraphContext::convert_scene_meshes`
  and `mesh_frame_conversion.hpp`, so geometry is converted exactly once.
- `HeadlessMeshStore` converts its own RAM geometry (positions and winding) when
  the frame changes, and marks any device copies stale.

### Persistence

Both serializers (`core/project_serialization.cpp` and `project_serialization.*`)
change as follows:

- New writes save name/ID, `path`, submesh index, model, `vertex_count`, and
  `index_count`. They do not write `positions` or `indices`.
- Readers keep accepting the legacy `positions` and `indices` arrays:
  - headless: migrate them into `HeadlessMeshStore`;
  - viewer: ignore them when the mesh reloads from its source file.
- `ProjectMeshReference::data` and `SavedMesh::data` are removed.
- Bump the project format version and keep reading version 5.
- A headless project whose mesh has no source path and no legacy arrays loads with
  its geometry marked unavailable, with a clear message.

### Query, Python, embedded, and live APIs

- `build_scene_snapshot` and `get_scene_meshes` take counts and `model` from the
  reference. They never load geometry for metadata-only queries.
- With `include_data=True`, geometry is materialized through the active provider.
  If none is available, `data_included` is false and the response states that the
  geometry is unavailable. It must not return empty arrays with `data_included`
  true.
- Wire the provider through:
  - `headless/headless_session.*`;
  - `python/ops_session.*`, `python/module.cpp`, `python/embedded_python.cpp`;
  - `live/live_control.cpp` and `python/package/live.py`;
  - `python/README.md` wording for `include_data`.

## Implementation steps

1. Replace `MeshAsset` with `MeshReference` in the pool and `SceneModel`, and remove
   geometry conversion from the pool.
2. Add `MeshGeometryProvider` (full interface, host part implemented),
   `ViewerMeshGeometryProvider`, and the RAM part of `HeadlessMeshStore`.
3. Change `LoadModelOp::load_file` to register a reference from vkkk counts and
   stop copying `vbuf` and `ibuf`. Headless imports and programmatic meshes
   register geometry with `HeadlessMeshStore`.
4. Update both serializers and the `main.cpp` provider/loader, including legacy
   migration and the format version bump.
5. Route scene queries and the headless, Python, embedded, and live entry points
   through the provider.
6. Update tests and verify.

## Tests

Update `tests/headless_session_tests/headless_session_tests.cpp` (the explicit
inventory test and the snapshot test that currently expects three positions) and
add coverage for:

- pool entries hold no geometry, only ID, source, model, and counts;
- new project files contain no `positions` or `indices`;
- legacy version 5 files with arrays migrate into `HeadlessMeshStore`;
- metadata-only queries never request geometry;
- `include_data=True` returns data through a headless provider and a fake provider;
- `include_data=True` without a provider reports geometry unavailable;
- viewer provider returns rest-pose geometry after the vkkk CPU copy was released
  (extend `tests/vkkk_tests/mesh_residency_tests.cpp` where it needs no Vulkan
  runtime);
- removing a mesh still cascades to its objects.

Verification uses only the existing `E:/repo/ORL/build` directory. Build the
affected core, headless, viewer, and test targets, then run the focused test
executables. Do not create another build directory.

## Risks

- Geometry in CPU evaluation mode is overwritten by posed positions in
  `DrawableMgr`. The viewer provider must return the rest pose, from the GPU rest
  buffer or the deformer bind positions, not current vertices.
- Meshes added by code without a source path can only be restored through legacy
  arrays or the headless store. The viewer save path will warn for them.
- Using the name as the ID keeps this change small. A rename-safe ID that is
  decoupled from the display name is a possible later step.
- Headless evaluation that needs mesh geometry depends on `HeadlessMeshStore`
  being populated at import, programmatic creation, or legacy load time.
- Headless sessions currently have no graph evaluation at all. Evaluation and GPU
  support come from `headless_device_memory_plan.md`, not from this plan.
