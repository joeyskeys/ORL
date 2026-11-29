# Maya Advanced Skeleton to ORL representation plan

Status: mayapy scene analysis and semantic module plan

Source scene: `E:\proj\maya\powder.mb`

This document describes the behavior that must be represented when converting
the Maya rig into ORL. The goal is behavioral equivalence, not a one-to-one
copy of Maya's dependency graph. Maya utility nodes are implementation
details; the ORL representation should expose the larger rig functions that
users actually reason about.

## 1. Guiding decision

A group of Maya nodes such as `multMatrix`, `plusMinusAverage`, and
`decomposeMatrix` may implement one meaningful rig operation. The converter
should therefore emit:

- an existing ORL node when the semantics already exist;
- a compound ORL function with typed inputs;
- a solver or deformer kernel for stateful or geometric behavior; or
- an explicit diagnostic placeholder when behavior is not yet supported.

The converter must map behavior and dataflow, not Maya node names. Maya names
and connections remain useful provenance and diagnostics, but they are not the
target ORL schema.

The representation has four cooperating layers:

1. Scene components: joints, locators, controllers, meshes, weights, and bind
   data.
2. Solver graph: typed scene handles and nodes that modify rig state.
3. Deformer graph: mesh buffers, weights, inverse binds, and posed output.
4. Authoring metadata: controller shapes, attachments, source names, and
   conversion diagnostics.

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

## 3. Existing ORL capabilities

The current ORL library already provides useful foundations:

- joints, locators, controllers, and attachments;
- copy-transform, copy-translation, copy-rotation, copy-scale, and aim
  constraints;
- `orlrig.solver.ik_two_bone`;
- `orlrig.solver.spline_ik`;
- `orlrig.solver.full_body_ik`;
- matrix and arithmetic intrinsics;
- LBS capture and evaluation;
- an ordered deformer-stack plan with chained position buffers;
- shared scene and GPU buffer representations.

These capabilities mean the conversion is not missing every Maya feature.
The main work is to provide the higher-level behavior modules that combine
them.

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
execution contract. A Maya subgraph that crosses this boundary must be
converted into explicit solver outputs and deformer inputs. In particular,
pose-driven values that eventually affect a `blendShape`, `deltaMush`, or
other deformer belong to the solver-to-deformer interface even when their
Maya source nodes are interleaved with deformation nodes.

The converter should preserve the following dataflow:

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

## 5. Missing solver-stage modules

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

### 5.2 Integrated limb, foot, and single-chain IK

The existing `orlrig.solver.ik_two_bone` covers the core `ikRPsolver`
calculation, but the Maya limb networks additionally implement:

- FK/IK switching and mode visibility;
- stretch, limits, and soft IK;
- anti-pop and pole-vector locking;
- foot roll and toe roll;
- volume compensation;
- switchable ankle and toe behavior.

The four `ikSCsolver` ankle/toe chains have no direct ORL equivalent. Add
semantic `limb_ik`, `single_chain_ik`, and/or `foot_ik` modules that compose
the existing two-bone solve with these behaviors.

### 5.3 Maya-style spline spine

`orlrig.solver.spline_ik` is a low-level base, but the spine needs a compound
module for:

- curve parameterization and arc-length normalization;
- twist and world-up matrices;
- flip handling;
- stiffness and joint distribution;
- stretch;
- FK/IK or hybrid switching.

The one `ikSplineSolver` chain should map to this semantic module rather than
to a collection of curve utility nodes.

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

### 6.1 SkinCluster conversion and multi-mesh LBS data

The 47 Maya `skinCluster` nodes should map to LBS deformer data:

```text
rest mesh + influences + weights + bind matrices
    -> LBS deformer layer
    -> posed positions
```

ORL already has LBS capture/evaluation and the deformer stack now supports
ordered position-buffer chaining. The remaining work is representation and
coverage:

- group each skin cluster by its driven mesh;
- preserve influence order, weights, bind-pre matrices, envelopes, and masks;
- support all driven meshes rather than the viewer's current selected-mesh
  runtime path;
- verify the Maya skinning method and add dual-quaternion behavior if the
  source uses it;
- keep mesh source paths and deformer identity in the project.

### 6.2 BlendShape evaluation

The 12 Maya `blendShape` nodes require a `blend_shape` deformer module with:

- target delta storage, including in-between targets;
- target weights and envelope;
- per-vertex masks;
- normalization and additive/relative modes;
- solver-provided driver values;
- topology and target-mesh validation.

Basic arithmetic and weight accumulation can be inline ORL code, but the
target-buffer representation and parallel vertex evaluation are a distinct
deformer capability.

### 6.3 DeltaMush smoothing

The seven `deltaMush` nodes require a `delta_mush` deformer module with:

- smoothing adjacency/topology data;
- iteration count and smoothing step;
- envelope and per-vertex masks;
- pinning or bulge-preservation behavior where authored;
- ordered interaction with skinning and blend shapes.

This is not a single matrix or scalar expression. It needs a mesh-aware
kernel and explicit buffer resources.

### 6.4 General deformer-layer contracts

The current deformer stack is a foundation, not complete Maya coverage. It
already provides graph scheduling, final-output detection, chained position
buffers, and CPU/CUDA handoff for LBS layers. It still needs:

- a registry/runtime adapter contract for blendShape, deltaMush, and future
  mesh kernels;
- per-layer capture/setup data separate from per-frame evaluation;
- per-mesh stacks and multiple deformer instances;
- explicit envelopes, masks, and parameter bindings;
- device-resident chaining for every supported layer;
- final output policies for positions and, if required, normals/tangents.

The stack must remain an ordered dataflow pipeline. A deformer may consume
the previous layer's position buffer and must not write the viewport directly
unless it is the declared final output.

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
conversion, storage, and integration with the stack.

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

## 8. Proposed semantic mapping

The converter should use the following mappings:

- Maya joint transform -> ORL joint component;
- Maya locator transform -> ORL locator component;
- Maya control curve -> ORL controller authoring component;
- `parentConstraint` -> existing copy-transform behavior;
- `pointConstraint` -> existing copy-translation behavior;
- `orientConstraint` -> existing copy-rotation behavior;
- `scaleConstraint` -> existing copy-scale behavior;
- `ikRPsolver` arm/leg -> existing two-bone solver plus limb module;
- `ikSCsolver` ankle/toe -> new single-chain or foot module;
- `ikSplineSolver` spine -> existing spline solver plus spine module;
- matrix follow networks -> space-switch module;
- SDK and corrective networks -> pose-driver module;
- follicle and motion-path networks -> surface/curve attachment module;
- `skinCluster` -> existing LBS deformer data;
- `blendShape` -> blend-shape deformer module;
- `deltaMush` -> delta-mush deformer module.

The converter should retain the Maya node names, source paths, parameters,
and original connections as provenance for every semantic module. The
generated ORL graph should contain the smaller behaviorally complete
representation.

## 9. Exporter requirements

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

Mesh conversion must also preserve the mesh source path, weights, inverse
bind matrices, deformer ordering, and the identity of each driven mesh.

## 10. Implementation priority

The ordered deformer-stack foundation is now present: graph scheduling,
position-buffer chaining, final-output selection, and CPU/CUDA handoff for
LBS layers. The remaining work should proceed across the stage boundary:

1. Define and serialize the solver-to-deformer contract for transforms,
   scalar/vector values, envelopes, masks, and device buffers.
2. Implement the solver-side pose-driver/corrective layer.
3. Add integrated limb IK, including single-chain, foot, stretch, and
   FK/IK-switch behavior.
4. Add space switching, surface/curve attachments, spine extensions, and
   shared twist/stretch distribution.
5. Complete multi-mesh skinCluster/LBS conversion and bind-data export.
6. Implement `blend_shape` and `delta_mush` deformer kernels and register
   them with the ordered stack.
7. Add device-resident chaining and output policies for all supported
   deformer layers.
8. Expand converter diagnostics so no unsupported behavior is silently
   omitted.

The implementation should favor standard ORL modules and ORL source
functions. It should not clone Maya's dependency graph node-for-node.

## 11. Validation criteria

For each converted rig:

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

