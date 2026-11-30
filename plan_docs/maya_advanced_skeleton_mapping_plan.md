# Maya Advanced Skeleton as an ORL-native behavioral reference

Status: capability reassessment against the current ORL graph and deformer
implementation

Source scene: `E:\proj\maya\powder.mb`

This document does not define a Maya-to-ORL graph conversion format. The Maya
scene is a behavioral reference used to discover which rig behaviors ORL still
needs to express. The target is an ORL-authored rig that produces the same
observable behavior, not an ORL copy of Maya's dependency graph.

## 1. Reframed goal

The important distinction is:

```text
wrong target:
    Maya DG -> one-to-one ORL node graph

correct target:
    Maya rig behavior and assets
        -> behavioral analysis
        -> ORL-native solver and deformer graphs
        -> equivalent controls, joint poses, weights, and mesh results
```

Maya node names, connections, and intermediate values are evidence. They are
not the ORL schema. A Maya `multMatrix` network may become one ORL expression
inside a space-switch module; a group of IK, constraint, and blending nodes
may become one ORL solver module with a different interface. The ORL module
must be designed around the behavior users author and consume.

In this document, “converter” means a reference extractor and ORL project
scaffolder:

1. extract reusable scene assets and source provenance;
2. recognize likely behavioral patterns;
3. propose or generate ORL-native component data and graph nodes;
4. preserve unresolved behavior as semantic diagnostics;
5. never claim that an unimplemented Maya subgraph is executable merely
   because its node names were copied into a project.

The resulting ORL project has four cooperating layers:

1. **Scene and authoring data**: joints, locators, controls, meshes, curves,
   topology, weights, targets, bind data, and source provenance.
2. **Solver graph**: user-authored control logic, constraints, IK, space
   behavior, attachments, pose drivers, and corrective values.
3. **Deformer graph**: typed mesh buffers and geometric kernels such as skinning,
   blend shapes, and delta mush.
4. **Execution contract**: automatically inferred stage channels, graph
   outputs, residency, and device/host ownership.

The core ORL language remains neutral. Rig-specific concepts belong in
`orlrig`, standard ORL modules, or user modules. The reference process must
not turn Maya conventions into mandatory core-language concepts.

The acceptance target is observable behavior:

- equivalent control responses;
- equivalent joint and locator world transforms;
- equivalent solver-produced deformer values;
- equivalent deformed mesh positions, and later normals/tangents where needed.

Identical Maya node counts, names, intermediate matrices, or evaluation order
are not acceptance requirements.

## 2. Evidence from the Maya scene

The scene was opened with Maya 2026's `mayapy`. Maya reported an unknown
saved-node-editor attribute, a deprecated `distanceBetweenDL` node, and a
general scene-read/data-loss warning. The counts below are therefore
structural evidence for module planning and should be validated again when
exact numerical comparison is implemented.

The scene contains:

- 8,795 total nodes;
- 2,826 transforms;
- 556 joints;
- 194 Maya locator nodes;
- 387 NURBS curves;
- 59 meshes;
- 44 NURBS surfaces;
- 111 node types.

The major rig groups are:

- `FitSkeleton`;
- `MotionSystem`;
- `DeformationSystem`;
- `Geometry`;
- `FaceGroup`.

`MotionSystem` contains `MainSystem`, `FKSystem`, `IKSystem`,
`FKIKSystem`, `BendSystem`, `AimSystem`, `RootSystem`, `TwistSystem`,
`GlobalSystem`, `ConstraintSystem`, `DynamicSystem`, `DrivingSystem`,
`buildPose`, and `CustomSystem`.

The scene has nine IK handles:

- four `ikRPsolver` handles for arms and legs;
- four `ikSCsolver` handles for ankles and toes;
- one `ikSplineSolver` handle for the spine.

It also contains:

- 47 `skinCluster` nodes;
- 12 `blendShape` nodes;
- 7 `deltaMush` nodes;
- 36 follicles;
- 28 motion paths;
- 173 `pointOnCurveInfo` nodes;
- 1 `curveInfo` node;
- 1 `ramp` node;
- 695 animation curves across the `animCurve*` types;
- 403 `blendWeighted` nodes.

The `FKSystem` contains 302 transforms and 63 joints. The `IKSystem`
contains the nine IK handles plus pole-vector and constraint networks.
`FKIKSystem` contains five FK/IK switching constraint networks. The face
systems contain dense motion, surface-attachment, corrective, and deformer
networks.

## 3. Current ORL baseline

The current source already contains much of the infrastructure needed to build
an ORL-native version of this rig. The remaining work is mainly semantic
coverage, asset binding, and completing the generic runtime contracts.

### 3.1 Core language and compiler

The ORL compiler currently provides:

- scalar, vector, point, normal, quaternion, matrix, buffer, and data-only
  struct types;
- fixed arrays and runtime buffers;
- matrix/quaternion and target-independent math intrinsics;
- typed rig handles and handle-view operations through the `orlrig` registry;
- `parallel for` lowering for CPU and CUDA targets;
- atomic integer operations such as `atomic_add`;
- CPU JIT execution and CUDA-oriented LLVM/PTX execution.

The language intentionally does not contain Maya's timeline, animation-curve
database, DG node catalog, or transform-node class hierarchy. It also does
not currently provide methods/inheritance, a general graph-owned struct ABI,
or a generic runtime stride for every user-defined struct buffer. Those are
runtime/authoring decisions, not reasons to recreate Maya nodes in the core
language.

### 3.2 Graph IR and staged authoring

`src/orlgraph` currently supports:

- typed node definitions, inputs, outputs, parameters, and resources;
- `Solver` and `Deformer` graph stages;
- data connections, explicit sequence edges, feedback flags, and resource
  effects;
- stage metadata, semantic/domain/shape declarations, partial-evaluation
  footprints, and provenance;
- validation, deterministic topological scheduling, optimization,
  reflection, and staged JSON serialization.

Chainable deformer outputs now have explicit graph sockets. A writable ORL
buffer can publish a separate public output socket through
`Port::output_source_port`, so the logical output is explicitly associated
with its storage rather than inferred from a name.

### 3.3 `orlrig` solver and stage boundary

The `orlrig` module currently provides:

- stable component storage for joints, locators, controllers, meshes, weights,
  constraints, and deformers;
- hierarchy compilation with validation, ancestor/subtree ranges, level
  buckets, and packed runtime context;
- typed joint, locator, and world-transform handle views;
- solver `EvaluationPlan` dependency analysis, dirty propagation, CPU level
  batches, and conservative CUDA dispatch ranges;
- ORL modules for FK, two-bone IK, spline IK, full-body IK, and basic copy/aim
  constraints;
- `StageChannelRegistry` and `StageTransactionPlan` for computed joints,
  locators, solver context, scene assets, and registered solver graph outputs.

The transaction compiler already infers the normal joints-only handoff and
can recognize registered non-joint channels by binding/semantic metadata.
This is a foundation, not yet a fully connection-aware arbitrary channel
compiler: many paths still use built-in semantic/resource heuristics, and
generic custom scalar/vector/buffer publication, revision, synchronization,
and device ownership are not complete.

### 3.4 Current graph-based deformer implementation

The old `DeformerStackPlan` and stack source files have been removed.
`DeformerExecutionPlan` now compiles:

- typed graph values independent of position-buffer names;
- producer/consumer relationships;
- data, resource, sequence, state, and alias dependencies;
- deterministic topological order and candidate parallel levels;
- graph-output mapping;
- symbolic buffer lifetimes and reusable allocation slots;
- writable-output aliasing for ORL deformer functions.

The standard library currently includes ORL source for:

- single-mesh LBS;
- CUDA-oriented LBS;
- packed multi-mesh LBS;
- blend-shape deformation;
- delta-mush capture, smoothing, and evaluation;
- auto-weight algorithms and solver/constraint helpers.

The important remaining distinction is between **plan compilation** and
**runtime execution**. `GraphSceneRuntime` compiles the generic deformer plan,
but its active execution path still walks serial `ExecutionStep` entries
through ORL segments and runtime adapters. Candidate levels are not yet a
general asynchronous task scheduler, and LBS remains the most complete
runtime adapter.

CUDA device execution is already used for device-safe ORL deformer segments
and is checked for unexpected host readback. LBS also exposes device chaining.
However, the full plan described in
`plan_docs/deformer_graph_execution_plan.md` is not finished: there is no
general completion-aware task scheduler, backend-neutral device memory pool,
or complete adapter contract for every deformer node. The current device
views are borrowed and the viewer still has position/mesh-sink assumptions.

### 3.5 Current Maya plugin direction

`plugins/maya/scripts/maya_export.py` extracts a Maya snapshot and
`converter.py` currently drafts joints, locators, controllers, simple
constraints, selected two-bone patterns, and placeholder diagnostics. That
draft is useful for evidence collection and test fixtures, but its final
role should be changed from “convert Maya into an ORL rig” to “extract Maya
reference data and scaffold an ORL-native rig.” Placeholder records should
describe missing behavior clusters, not become a fake Maya compatibility
runtime.

## 4. ORL's two-stage boundary

Maya presents the rig as one dependency graph. ORL must split that graph at a
semantic boundary:

1. The solver stage evaluates controls, animation, constraints, IK, space
   switching, attachments, and corrective drivers. Its primary outputs are
   posed joint transforms, locator/target transforms, and scalar or vector
   values that control deformation.
2. The deformer stage consumes the solver outputs together with rest mesh
   data, topology, bind matrices, weights, and shape targets. Its primary
   output is the final deformed vertex buffer.

The split is not a claim that Maya has two independent graphs. It is an ORL
execution contract. A Maya behavior that crosses this boundary must be
re-expressed as explicit solver outputs and deformer inputs. In particular,
pose-driven values that eventually affect a `blendShape`, `deltaMush`, or
other deformer belong to the solver-to-deformer interface even when their
Maya source nodes are interleaved with deformation nodes.

The reference extractor should preserve enough information to author the
following ORL dataflow:

```text
Maya controls / animation / rig networks
    -> ORL solver stage
       -> joint and locator transforms
       -> deformer weights, envelopes, and masks
    -> ORL deformer stage
       -> final mesh positions (and later normals/tangents if required)
```

The solver must not write vertex positions, and the deformer must not invent
or modify rig controls. Any unavoidable feedback needs an explicit state or
iteration contract; it must not be hidden in an accidental cross-stage link.

## 5. Missing or partial solver-stage modules

The following modules are missing or only partially covered on the solver
side. They should produce rig state or deformer parameters, not mesh vertices.

### 5.1 Animation and pose-driver evaluation

The scene contains 695 animation curves and 403 `blendWeighted` nodes. ORL
does not yet have a dedicated time/key/driver layer that can evaluate:

- keyed scalar, vector, and transform channels;
- weighted accumulation and layered overrides;
- remap/ramp response curves;
- condition, clamp, and mode selection;
- outputs to joint transforms, locator targets, and deformer weights.

This should be one reusable `pose_driver` or `pose_corrective_layer` module.
It is a solver-stage module even when one of its outputs is consumed only by
the deformer stage. The Maya `animCurve*`, `blendWeighted`, `ramp`, and
similar nodes are inputs to this module, not one-for-one ORL node types.
The module does not require a timeline in core ORL: a viewer or another
animation host may evaluate time samples and feed the resulting control
values into the solver graph.

### 5.2 Integrated limb, foot, and single-chain IK

The existing `orlrig.solver.ik_two_bone` covers the core `ikRPsolver`
calculation, but the Maya limb networks additionally implement:

- FK/IK switching and mode visibility;
- stretch, limits, and soft IK;
- anti-pop and pole-vector locking;
- foot roll and toe roll;
- volume compensation;
- switchable ankle and toe behavior.

The first ORL-native semantic layer is now present:

- `resource/stdlib/solver/limb_ik.orl` wraps the two-bone kernel with setup
  offsets, bounded stretch, and optional volume compensation;
- `resource/stdlib/solver/single_chain_ik.orl` provides a bounded
  cyclic-coordinate-descent solve for a validated root-to-end handle buffer;
- `resource/stdlib/solver/foot_ik.orl` provides the same single-chain
  position behavior plus a terminal foot-orientation input.

These are behavior-oriented ORL modules, not Maya node emulations. FK/IK
selection, matching/anti-pop policy, control visibility, and heel/toe roll
composition remain authored graph or viewer behavior. Soft limits, explicit
pole locking, richer ankle/toe pivot policies, and production-quality
distribution still need to be added around these kernels.

### 5.3 Maya-style spline spine

The old low-level `solver/spline_ik` module is no longer part of the
stdlib. The spine behavior is now self-contained in
`resource/stdlib/solver/spine_ik.orl`, which provides the compound module for:

- curve parameterization and arc-length normalization;
- twist and world-up matrices;
- flip handling;
- stiffness and joint distribution;
- stretch;
- FK/IK or hybrid switching.

`resource/stdlib/solver/spine_ik.orl` now supplies the first compound
module: it validates the chain, performs approximate arc-length
parameterization, applies optional bounded stretch, and builds world-up
tangent frames while reusing the existing spline sampler. Flip handling,
stiffness profiles, richer twist distribution, and hybrid switching remain
open behavior modules rather than hidden Maya compatibility logic.

### 5.4 Space switching, follow, and advanced constraints

ORL has basic copy and aim constraints, but Maya networks such as the
`FKGlobalHead` chain implement a larger space/follow contract:

- multiple source spaces and maintain-offset values;
- independent translation, rotation, and scale inheritance;
- axis filtering and weighted blending;
- world-up and local-space conventions;
- switching without visible pops.

Add a `space_switch` or `transform_space` module. Matrix products,
compose/decompose operations, and channel filtering can remain inline ORL
code inside that module. The two observed `aimConstraint` networks should
also be mapped through a semantic aim module with explicit axes and offsets.

### 5.5 Twist, bend, roll, stretch, and volume distribution

The `TwistSystem`, `BendSystem`, and limb networks contain reusable chain
behavior that is not represented by the current low-level nodes:

- relative twist extraction and axis-specific roll;
- twist distribution over a joint chain;
- bend/falloff distribution;
- stretch ratios and limits;
- volume or "fatness" compensation;
- anti-pop smoothing.

Implement this as a shared `twist_stretch_distribution`/chain-distribution
module used by limb, spine, and torso systems.

### 5.6 Surface and curve attachments

The face uses 36 follicles, 28 motion paths, 173 `pointOnCurveInfo` nodes,
and NURBS-surface networks. The solver needs an attachment module that
produces stable locator or joint transforms from:

- surface and curve parameters;
- closest-point lookup;
- tangent, normal, and binormal frames;
- follicle-like surface attachment;
- motion-path orientation and travel.

`pointOnCurveInfo`, `follicle`, `motionPath`, `curveInfo`,
`closestPointOnSurface`, and `nearestPointOnCurve` should normally be
internal operations of this module.

### 5.7 Solver-side facial and body behavior

The facial and body systems also need compound modules that consume controls
and emit pose values for the solver hierarchy:

- eyelid, eye, finger, emotion, and phoneme control logic;
- FK/IK and visibility state;
- corrective joint rotations and translations;
- locator targets used by downstream constraints;
- named scalar/vector outputs for deformer weights.

These are solver responsibilities. The actual blend-shape deltas and mesh
smoothing belong to the deformer stage.

### 5.8 Solver work that is not missing

The existing graph scheduler, dependency analysis, dirty propagation, handle
inputs, hierarchy support, and parallel solver dispatch are the right
foundation for these modules. They should be reused rather than replaced by
a Maya-specific execution model.

## 6. Missing deformer-stage modules

The following modules operate on mesh data and are separate from the solver
stage.

### 6.1 SkinCluster behavioral reference and multi-mesh LBS data

The 47 Maya `skinCluster` nodes should map to LBS deformer data:

```text
rest mesh + influences + weights + bind matrices
    -> LBS deformer layer
    -> posed positions
```

ORL already has LBS capture/evaluation and the deformer graph can represent
typed position-buffer chaining. The remaining work is representation and
coverage:

- group each skin cluster by its driven mesh;
- preserve influence order, weights, bind-pre matrices, envelopes, and masks;
- support all driven meshes rather than the viewer's current selected-mesh
  runtime path;
- verify the Maya skinning method and add dual-quaternion behavior if the
  source uses it;
- keep mesh source paths and deformer identity in the project.

### 6.2 BlendShape evaluation

The ORL source module `resource/stdlib/deformer/blend_shape.orl` now covers
the basic parallel weighted-delta kernel. The 12 Maya `blendShape` nodes
still require a complete asset and graph integration with:

- target delta storage, including in-between targets;
- target weights and envelope;
- per-vertex masks;
- normalization and additive/relative modes;
- solver-provided driver values;
- topology and target-mesh validation.

Basic arithmetic and weight accumulation can be inline ORL code, and the
parallel vertex kernel already exists. The missing work is the target-buffer
representation, Maya mode fidelity, solver-weight binding, and execution
integration.

### 6.3 DeltaMush smoothing

The ORL source module `resource/stdlib/deformer/delta_mush.orl` now provides
capture, smoothing, copy, and evaluation kernels. The seven Maya `deltaMush`
nodes still require:

- smoothing adjacency/topology data;
- iteration count and smoothing step;
- envelope and per-vertex masks;
- pinning or bulge-preservation behavior where authored;
- graph-declared interaction with skinning and blend shapes.

This is not a single matrix or scalar expression. The mesh-aware kernels
exist, but their setup assets, Maya parameter fidelity, graph registration,
and device/runtime adapter path are incomplete.

### 6.4 General deformer-layer contracts

The deformer stage is a DAG, not a forced linear stack. Its compile-time
execution plan provides typed values, dependency analysis, candidate levels,
explicit output sockets, alias tracking, and symbolic memory slots. The
active viewer runtime still needs:

- a registry/runtime adapter contract for blendShape, deltaMush, and future
  mesh kernels;
- per-layer capture/setup data separate from per-frame evaluation;
- per-mesh graphs and multiple deformer instances;
- explicit envelopes, masks, and parameter bindings;
- device-resident chaining for every supported layer;
- explicit sink policies for positions and, if required, normals/tangents.

A deformer may consume any connected value and must not write the viewport
directly unless it is the declared graph output/sink.

### 6.5 Solver-to-deformer weight bridge

Pose drivers and corrective modules produce values that Maya routes into
blendShape weights, envelopes, and masks. ORL needs a typed stage interface
for those values:

- scalar/vector controls or buffers from the solver;
- stable mapping to deformer parameters;
- optional per-vertex weight/mask buffers;
- CPU and device buffer ownership rules;
- no implicit readback solely to cross the stage boundary.

This bridge is the most important interaction between the two stages. It
should carry values and buffers, not embed deformer implementation into the
solver.

### 6.6 Deformer work that is not missing

Matrix algebra, scalar/vector arithmetic, conditionals, and simple remapping
do not need standalone Maya-compatible deformer nodes. They can remain inline
ORL code or shared utility functions. `skinCluster` itself is also not a new
algorithm requirement for classic LBS; the missing work is its complete
reference extraction, asset storage, and integration with the graph.

## 7. Utility nodes that are not missing as standalone ORL concepts

The following Maya nodes can generally be represented as inline ORL
expressions or private implementation details of compound modules:

- `multMatrix`;
- `decomposeMatrix`;
- `composeMatrix`;
- `multiplyDivide`;
- `plusMinusAverage`;
- `pickMatrix`;
- `blendMatrix`;
- `aimMatrix`;
- `setRange`;
- `reverse`;
- `clamp`;
- `blendColors`;
- `blendTwoAttr`;
- `condition`;
- `quatToEuler`;
- `distanceBetweenDL`;
- `remapValue`.

Their parameters and ordering still must be preserved. In particular,
`remapValue` needs its authored ranges, interpolation behavior, and ramp
points; it must not be replaced by an arbitrary linear or exponential
approximation.

Some operations are more substantial than a single expression but still do
not need to be exposed as Maya-compatible nodes. Curve sampling, weighted
accumulation, and transform blending should be implemented inside the
semantic modules that use them.

The useful distinction is:

- basic algebra and value routing -> inline ORL code;
- reusable geometric or stateful behavior -> standard ORL module;
- unresolved behavior -> diagnostic placeholder.

## 8. Proposed ORL-native behavioral mapping

The ORL-native implementation should use the following mappings. The Maya
plugin may suggest these mappings, but it should not force the generated graph
to retain Maya's node topology:

- Maya joint transform -> ORL joint component;
- Maya locator transform -> ORL locator component;
- Maya control curve -> ORL controller authoring component;
- `parentConstraint` -> existing copy-transform behavior;
- `pointConstraint` -> existing copy-translation behavior;
- `orientConstraint` -> existing copy-rotation behavior;
- `scaleConstraint` -> existing copy-scale behavior;
- `ikRPsolver` arm/leg -> existing two-bone solver plus
  `solver/limb_ik`;
- `ikSCsolver` ankle/toe -> `solver/single_chain_ik` or
  `solver/foot_ik`;
- `ikSplineSolver` spine -> existing spline sampler plus
  `solver/spine_ik`;
- matrix follow networks -> space-switch module;
- SDK and corrective networks -> pose-driver module;
- follicle and motion-path networks -> surface/curve attachment module;
- `skinCluster` -> existing LBS deformer data;
- `blendShape` -> blend-shape deformer module;
- `deltaMush` -> delta-mush deformer module.

The reference package should retain Maya node names, source paths, authored
parameters, and original connections as provenance for every semantic module.
The generated ORL graph should contain the smaller behaviorally complete
representation, with ORL ports, domains, stage placement, and module
contracts.

## 9. Reference extraction and ORL-native scaffolding requirements

The old `powder.json` placeholder report is incomplete. It reported
placeholders for common nodes such as `multMatrix`, `decomposeMatrix`,
`multiplyDivide`, `plusMinusAverage`, `blendColors`, `skinCluster`,
`composeMatrix`, `ikHandle`, `remapValue`, `condition`, and
`aimConstraint`, but the actual Maya scene also contains important types that
were not fully recorded:

- `blendMatrix`;
- `pickMatrix`;
- `aimMatrix`;
- `pointOnCurveInfo`;
- `setRange`;
- `reverse`;
- `clamp`;
- `blendTwoAttr`;
- `quatToEuler`;
- `distanceBetweenDL`;
- `animCurve*`;
- `blendWeighted`;
- `follicle`;
- `motionPath`;
- `blendShape`;
- `deltaMush`;
- `ramp`;
- `curveInfo`;
- `inverseMatrix`;
- `closestPointOnSurface`;
- `nearestPointOnCurve`.

The exporter must record every unsupported node type and every relevant
connection. Unsupported behavior must never disappear silently. Each
diagnostic should include:

- Maya node type and full name;
- source and destination attributes;
- authored values;
- referenced scene components;
- the suggested ORL semantic module;
- unresolved features, if any.

Mesh extraction must also preserve the mesh source path, weights, inverse
bind matrices, graph-relevant deformer relationships, and the identity of
each driven mesh.

The next exporter revision should produce three distinct outputs:

1. **Reference assets**: joints, controls, meshes, topology, skin data, shape
   targets, curves/surfaces, bind transforms, and source paths.
2. **ORL implementation hints**: proposed solver/deformer module instances,
   typed parameters, stage-crossing channels, and likely graph connections.
3. **Behavior diagnostics**: unresolved high-level behavior clusters,
   numerical assumptions, unsupported Maya settings, and provenance.

It should not emit a fake executable node for every unresolved Maya type.
Basic utility nodes can be retained only as provenance or folded into the
proposed semantic module. A diagnostic is complete only when it says what
observable behavior is missing and which ORL extension would implement it.

## 10. Implementation priority

The implementation order should follow the ORL architecture, not the
historical order of Maya node types:

### Phase 0 — Freeze the reference/scaffolding contract

1. Change the Maya plugin terminology and output contract from “conversion” to
   “reference extraction and ORL scaffolding.”
2. Preserve source provenance, assets, and behavior-cluster diagnostics.
3. Define a small set of observable reference fixtures from `powder.mb`:
   bind pose, representative FK, arm/leg IK, spline spine, space switching,
   facial/corrective poses, and deformer samples.
4. Decide which Maya animation data is sampled by the viewer and which
   solver-driver inputs are stored in the project. Do not add a timeline to
   core ORL as part of this work.

### Phase 1 — Finish the ORL-native solver contract

1. Make control/locator/joint authoring data sufficiently expressive for
   control shapes, limits, spaces, offsets, and channel visibility.
2. Implement a user-authored `pose_driver`/corrective module that emits
   typed scalar/vector/mask values.
3. Implement space switching, weighted transform composition, and maintain
   offset behavior.
4. Add semantic limb, single-chain/foot, spline-spine, twist/stretch, and
   volume-distribution modules.
5. Add curve/surface attachment modules for follicle-like and motion-path
   behavior.

### Phase 2 — Complete automatic stage transactions

1. Infer solver-to-deformer channels from actual graph connections and typed
   output/input contracts, not only built-in names such as `joints` and
   `weights`.
2. Support arbitrary user scalar, vector, matrix, aggregate, and buffer
   channels with stable identity, revision, residency, and synchronization.
3. Keep bind assets separate from frame-time transaction values.
4. Bind pose-driver outputs to blend-shape weights, envelopes, and masks
   without requiring a manually maintained protocol list.

### Phase 3 — Complete deformer behavior and assets

1. Import all skin clusters into explicit per-mesh or packed multi-mesh LBS
   assets, preserving influence order, bind matrices, envelopes, and masks.
2. Add the blend-shape target asset model, in-betweens, normalization modes,
   sparse/dense target storage, and topology validation.
3. Complete delta-mush setup assets, iterations, pin/border policy, and
   capture/evaluation parity.
4. Author the deformer graph explicitly as a DAG for each mesh, including
   branches, joins, output sinks, and reference-derived graph dependencies.
5. Add per-mesh identity/scatter metadata and non-position output contracts.

### Phase 4 — Finish graph execution

1. Replace the viewer's serial deformer `ExecutionStep` fallback with the
   generic task graph while retaining a deterministic serial debug mode.
2. Add generic runtime adapters for LBS, blend shape, delta mush, and custom
   deformer modules.
3. Execute independent levels in parallel when effects, aliases, residency,
   and backend capabilities permit.
4. Add completion-aware device views, explicit transfer tasks, transient
   device allocation leases, and completion-safe lifetime reuse.
5. Keep CUDA device chains free of accidental readback. Metal remains a later
   backend, but the contracts must not encode CUDA-only semantics.

### Phase 5 — Behavioral verification and iteration

1. Compare Maya and ORL at the control, solver, transaction, and final mesh
   levels.
2. Classify differences as numerical tolerance, missing asset, missing
   semantic module, stage-contract error, or backend/runtime error.
3. Add the missing ORL module or asset contract at the correct layer instead
   of adding a Maya-compatible utility node solely to match the reference
   graph.

The implementation should favor standard ORL modules, ORL source functions,
and user-authored graph composition. It must not clone Maya's dependency
graph node-for-node.

## 11. Re-evaluated implementation gap summary

### 11.1 Already sufficient or substantially present

- Joint hierarchy storage, packed indices, parent validation, world-transform
  views, and hierarchy-level parallel preparation.
- Basic control/locator authoring payloads and typed joint/locator handles.
- Basic copy, aim, FK, two-bone IK, spline IK, and full-body solver source
  modules, plus the semantic limb, single-chain, foot, and spine IK modules.
- Graph stages, typed ports, outputs, resource effects, sequence edges,
  validation, staged serialization, and deterministic scheduling.
- Solver dependency/dirty planning and the initial stage-channel registry.
- LBS capture/evaluation, a CUDA LBS entry point, packed multi-mesh LBS
  source, blend-shape source, and delta-mush source kernels.
- Generic deformer value planning, output aliases, dependency edges, candidate
  parallel levels, and symbolic buffer lifetime analysis.

### 11.2 Missing on the solver side

1. **Control semantics and authoring fidelity**: imported control shapes,
   limits, channel masks, space metadata, rotate-order/shear conventions,
   visibility, and stable control-to-solver bindings.
2. **Pose-driver/corrective evaluation**: user-authored remapping, weighted
   layered responses, driven-key style functions, condition selection, and
   named outputs for deformer weights and masks. This is a solver module or
   user module, not a fixed Maya node emulation and not a core timeline.
3. **Integrated limb behavior**: semantic `limb_ik`,
   `single_chain_ik`, and `foot_ik` baselines now exist, including bounded
   stretch, volume compensation, chain validation, and terminal foot
   orientation. Remaining work is FK/IK blending, pole-vector locking,
   soft limits, anti-pop, foot/toe pivot composition, richer ankle behavior,
   and production-quality distribution.
4. **Spline-spine behavior**: semantic `spine_ik` now provides
   arc-length approximation, world-up tangent frames, and bounded stretch.
   Remaining work is flip handling, stiffness, richer twist/up distribution,
   and hybrid FK/IK switching around the existing spline primitive.
5. **Space and transform behavior**: multiple weighted spaces, maintain
   offset, component-wise inheritance, axis filtering, and pop-free switching.
6. **Chain distribution**: reusable twist, bend, roll, stretch, and
   volume/fatness distribution.
7. **Curve/surface attachments**: stable curve/surface parameterization,
   closest-point queries, tangent/normal/binormal frames, follicle-like
   attachments, and motion-path orientation.
8. **High-level face/body modules**: eyelid, eye, finger, phoneme/emotion,
   visibility, and corrective pose behavior that turns controls into solver
   transforms and deformer parameters.
9. **Stateful/dynamic behavior where required**: the scene contains a
   `DynamicSystem`; ORL graph feedback is not a complete iteration,
   convergence, or persistent-state model, so any required dynamics must be
   explicitly designed rather than hidden in a feedback edge.

### 11.3 Missing on the deformer side

1. **Asset ingestion and ownership**: complete project/runtime storage for
   target deltas, in-betweens, masks, topology CSR, bind matrices, per-mesh
   offsets, deformer parameters, and source file identities.
2. **Full skinCluster parity**: per-mesh extraction, influence remapping,
   bind-pre matrices, envelope/mask behavior, normalization, influence
   limits, skinning method selection, and dual-quaternion support if the
   reference uses it.
3. **Blend-shape parity**: target indexing, in-between selection, absolute or
   relative mode, normalization, target envelopes, sparse target storage,
   topology checks, and binding solver-produced weights.
4. **Delta-mush parity**: repeated iterations, smoothing policy, border/pin
   behavior, bulge/detail preservation, envelopes/masks, and setup assets.
5. **Graph runtime integration**: standard output schemas exist, but
   blend-shape and delta-mush are not yet complete generic runtime tasks with
   setup/evaluation, host/device publication, and sink integration.
6. **Actual graph scheduling**: the compiler produces candidate levels, while
   the viewer still executes serial steps. Independent deformer branches are
   not yet dynamically scheduled or fused by a general JIT/task runtime.
7. **Device memory contract**: borrowed views exist, but completion tokens,
   allocation ownership, transfer tasks, transient pooling, and safe
   plan-generation retirement are incomplete.
8. **Output coverage**: the current viewer sink is centered on posed
   positions. Normals, tangents, masks, custom mesh attributes, and multiple
   per-mesh sinks need explicit graph/output policies.
9. **Multi-mesh scene integration**: `multi_bind.orl` can process a packed
   batch, but mesh packing, per-mesh deformer assets, scatter identity,
   project reload, and GUI ownership are not yet a complete workflow.

### 11.4 Missing in shared authoring and infrastructure

- A connection-aware stage transaction compiler for arbitrary user-defined
  channels, including type/domain/shape/coordinate-space checking.
- A generic runtime ABI for user-defined aggregate buffers and computed
  non-aliased graph outputs.
- Explicit coordinate-space and symbolic shape validation strong enough to
  catch common rig authoring mistakes before evaluation.
- A complete graph/runtime capability and adapter registry for setup-only,
  host-only, device-only, asynchronous, stateful, and multi-output nodes.
- Reference-pose and sample comparison tooling that reports behavioral
  differences at stage boundaries rather than only node-level diagnostics.
- A clear project asset policy so opening an ORL project does not require Maya
  and does not silently lose external mesh, skin, or shape references.

### 11.5 Deliberately not missing

The following should not be added merely because they exist in the Maya DG:

- standalone ORL equivalents for `multMatrix`, `plusMinusAverage`,
  `decomposeMatrix`, `composeMatrix`, `condition`, `clamp`, or similar
  algebraic utility nodes;
- a Maya DG compatibility layer or one-to-one node naming scheme;
- a timeline/keyframe database in core ORL for the first blend-shape milestone;
- a new pose-interface language feature when a solver/deformer module can
  expose ordinary typed ports;
- a linear deformer stack that would discard graph branches and joins;
- Metal implementation in this milestone.

Those behaviors should be represented by ORL expressions, compound modules,
user-authored graph composition, viewer animation input, or backend-neutral
runtime contracts as appropriate.

## 12. Validation criteria

For each reference scenario and ORL-native implementation:

- evaluate the Maya and ORL rigs at the bind pose;
- sample representative FK, IK, spine, facial, and corrective poses;
- compare joint world transforms;
- compare locator and controller target transforms;
- compare deformed mesh positions;
- compare deformer weights and stage ordering;
- report tolerances and unresolved behaviors;
- verify that all executable ORL definitions are registered;
- reopen the project without requiring Maya.

The acceptance target is observable rig behavior. Identical intermediate
node values, node names, or node counts are not required.

