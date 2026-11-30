# Solver–Deformer Stage Transaction Protocol

Status: design plan

Related:

- current viewer stage boundary: `SceneGraphContext`, `SceneInputCatalog`,
  `GraphSceneRuntime`
- low-level transport already present: `orlrig::TwoStageRunner`
- graph-based deformer planning: `orlrig::DeformerExecutionPlan`
- evaluation footprints: `PartialEvaluationFootprint`, `ResourceEffect`
- prior analysis of the current handoff gap in the solver/deformer contract
  discussion

Implementation status:

- Phase A registry and compatibility wrappers are implemented.
- The joints-only transaction plan is compiled automatically for the current
  LBS path.
- Solver graph output schemas are registered automatically from graph output
  metadata; custom scalar channels can be published into the registry.
- The deformer stage is now planned as a typed DAG; device leases and
  additional runtime adapter types remain planned work.

## 1. Goal

Define a formal, general transaction protocol for the boundary between the
solver stage and the deformer stage.

The protocol must:

- keep the current LBS / fused-CUDA / host-readback paths working;
- make the boundary general enough for every future custom solver and
  deformer channel a user may invent;
- infer the transferred data automatically from the authored rig graph and
  scene setup;
- avoid asking the user to maintain a separate “what is in the protocol”
  checklist.

ORL is a user-customizable rig/animation system. The stage boundary should
therefore behave like a compiled data contract between two stages of one
rig, not like a fixed API that only knows about joints.

## 2. Design principles

1. **Preserve current behavior.**
   Today’s `computed_joints`, packed `SolverContext`, locator device views,
   LBS host/CUDA adapters, and deformer position chaining remain valid. The
   new protocol wraps and generalizes them; it does not replace them in one
   cutover.

2. **Infer first, override rarely.**
   The transaction set is compiled from graph ports, connections, declared
   resource effects, footprints, and scene bindings. Manual channel
   configuration is an advanced escape hatch, not the normal authoring
   path.

3. **Channels are typed values, not hard-coded scene pointers.**
   Joints remain the most important channel, but they are one registered
   channel among many. Floats, matrices, masks, envelopes, blendshape
   weights, corrective values, and custom user structs must use the same
   mechanism.

4. **Separate identity from residency.**
   A channel has a stable logical identity and metadata. Host buffers,
   CUDA device views, and future Metal/Vulkan compute views are residency
   projections of that same channel.

5. **Separate bind-time assets from frame-time pose data.**
   Inverse binds, rest positions, topology, and weight tables are bind /
   setup assets. Posed joints and solver-generated controls are frame-time
   transaction data. The protocol must distinguish them so deformers can
   consume both without confusing their lifetimes.

6. **No silent host round-trip.**
   If both stages can stay on device, the transaction must allow
   device-to-device handoff. Host materialization remains available for
   writeback, debugging, and non-fused paths.

## 3. Non-goals

This plan does not:

- force users to author a protocol node for every project;
- require a one-to-one Maya DG socket model;
- merge solver and deformer into one stage;
- invent a Metal backend here;
- make animation timelines part of core ORL;
- prescribe a linear position stack inside the deformer stage;
- change the 128-byte `Joint` ABI or packed weight layout.

## 4. Current state and why it is insufficient

### 4.1 What already works

The current system already transfers the data needed for basic skinning:

```text
controllers / locators / joints
        |
        v
   solver stage
        |
        +--> host Joint[] writeback
        |
        +--> borrowed CUDA Joint / Locator / SolverContext views
        |
        v
   deformer stage (graph task DAG)
        |
        v
   posed mesh positions
```

Useful existing pieces:

- `TwoStageRunner` already supports named varyings and CUDA device handoff.
- `SceneInputCatalog` already describes scene inputs with type, domain,
  shape, semantic, and coordinate space.
- `GraphSceneRuntime` already publishes `computed_joints_device` and
  `computed_locators_device`.
- `DeformerExecutionPlan` derives typed values, dependencies, and execution
  levels for the deformer graph.

### 4.2 What is missing

The viewer path still treats the stage boundary as a few special cases:

- `computed_joints` is a hardcoded pointer, not a registry channel;
- solver-produced scalars / custom buffers have no publish path;
- deformers other than LBS have no common consumer API;
- ownership, revision, and synchronization are implicit comments;
- bind-time assets and frame-time pose data share informal component
  storage rather than an explicit contract;
- multi-mesh assets are not first-class in the handoff.

That is enough for today’s LBS demo path. It is not enough for a
user-extensible Maya Advanced Skeleton–class rig.

## 5. Core concept: Stage Transaction

A stage transaction is the compiled set of channels that must cross from the
producer stage to the consumer stage for one evaluation.

```text
Solver graph                Stage Transaction              Deformer graph
-----------                -----------------              --------------
writes Joint[]      --->   channel: computed_joints  ---> reads posed joints
writes float w      --->   channel: face.blink       ---> reads blink weight
writes matrix[]     --->   channel: corrective.x     ---> reads corrective
reads scene bind    - - -  asset: inverse_binds      ---> reads inverse binds
```

Important distinction:

- **Transaction channels** are evaluation results produced by the solver
  (or an earlier stage) and consumed by the next stage.
- **Shared assets** are setup/bind resources already owned by the scene /
  component store. They are visible to both stages, but they are not
  “produced” every frame by the solver.

Both appear in the contract. Only transaction channels need producer
revision and residency handoff. Assets need identity, ABI, and lifetime
guarantees, but not frame production.

## 6. Channel descriptor

Every transferred or shared value is described by one descriptor.

```text
StageChannelDescriptor
    id                  stable channel id
    name                human-readable name
    role                Transaction | Asset | Scratch
    producer_stage      Solver | Deformer | Scene | Compute
    consumer_stages     bitset of stages that may read it
    logical_type        Joint / point / matrix / float / Weight / user struct
    element_stride      ABI bytes
    domain              joint / vertex / rig / custom
    shape               count expression or fixed count
    semantic            joints / weights / envelope / blendshape.weight / ...
    coordinate_space    world / object / joint / none
    identity_scheme     PackedIndex | StableComponentId | MeshLocal | None
    access              Read | Write | ReadWrite
    residency           Host | Device | Dual
    ownership           BorrowedFromProducer | RegistryOwned | SceneOwned
    lifetime            Frame | BindSession | Project
    revision            monotonic generation
    dirty_ranges        optional sparse update ranges
    sync_token          optional fence / completion handle
    abi_version         descriptor schema version
```

### 6.1 Built-in seed channels

The first implementation seeds the registry with today’s working set:

| Channel id | Role | Meaning |
| --- | --- | --- |
| `stage.rig.computed_joints` | Transaction | posed `Joint[]` |
| `stage.rig.computed_locators` | Transaction | posed locator transforms |
| `stage.rig.solver_context` | Transaction / view | packed counts + offsets |
| `scene.rig.joints` | Asset / input | pre-solve scene joints |
| `scene.rig.controllers` | Asset / input | controller matrices |
| `scene.mesh.<name>.positions` | Asset | rest or current mesh positions |
| `scene.weight.<name>` | Asset | skin weights |
| `scene.deformer.<name>.inverse_binds` | Asset | inverse bind matrices |

Existing bindings keep their names. The new registry is the owner of those
names; the old special-case setters become thin adapters.

### 6.2 User channels

Any ORL node output that crosses the stage boundary becomes a channel.

Examples:

- `face.blink_weight : float`
- `arm.envelope : float[]` over vertices
- `spine.corrective_deltas : point[]`
- `custom.solver.debug_error : float`

The user does not register these in a separate protocol UI. They appear
because the deformer graph reads them, or because a node declares an
observable stage-crossing effect.

## 7. Automatic contract compilation

### 7.1 Primary rule

```text
required_channels =
    union over deformer nodes of
        ports and resources they read that are produced by the solver stage
        or published as stage outputs
```

The compiler builds the transaction from demand, not from a user-authored
whitelist.

### 7.2 Inference sources

Contract compilation reads, in order:

1. **Explicit graph connections** across stage-visible ports.
2. **Node port metadata** from ORL import: type, semantic, domain, shape,
   coordinate space.
3. **`ResourceEffect` and `PartialEvaluationFootprint`** declarations.
4. **Scene input catalog descriptors** for assets and scene-backed buffers.
5. **Built-in role defaults**, for example any deformer that declares
   semantic `joints` consumes `stage.rig.computed_joints`.

### 7.3 Why this matches ORL’s customization model

Users already express intent by writing nodes and wiring them. That is the
protocol.

- If a custom solver writes `blink_weight` and a BlendShape deformer reads
  `blink_weight`, the channel is required.
- If no deformer reads it, it is not transferred.
- If a new deformer later reads it, the next contract compile includes it.

Manual protocol editing would fight that model. The only optional manual
controls should be rare annotations:

- `[[ stage_publish ]]` force-publish a value for external hosts / debug;
- `[[ stage_private ]]` keep a solver temp out of the transaction;
- `[[ stage_asset ]]` mark a buffer as bind-time asset rather than
  frame-time production.

These annotations refine inference. They do not replace it.

### 7.4 Setup-time versus frame-time compile

There are two related compile moments:

1. **Rig setup / graph edit compile**
   Builds the stable channel set, ABI checks, and consumer/producer maps.
   Invalid contracts fail closed before evaluation.

2. **Frame evaluation bind**
   Resolves residency, revisions, and device views for the already compiled
   channel set. This is cheap and must not re-discover the whole schema.

This mirrors the existing evaluation-plan / deformer-stack split:

- plan compile on graph change;
- bind/evaluate on frame update.

## 8. Runtime objects

### 8.1 `StageChannelRegistry`

Owned by `SceneGraphContext` (or a child object it owns).

Responsibilities:

- store descriptors;
- map stable channel ids to current host buffers and device views;
- publish producer results after a stage finishes;
- resolve consumer bindings before the next stage starts;
- track revisions and ownership.

Compatibility adapters:

```text
set_computed_joints_device(...)
    -> registry.publish("stage.rig.computed_joints", device_view, ...)

computed_joints_device()
    -> registry.device_view("stage.rig.computed_joints")
```

### 8.2 `StageTransactionPlan`

Compiled artifact, analogous to `EvaluationPlan` /
`DeformerExecutionPlan`.

```text
StageTransactionPlan
    producer_stage
    consumer_stage
    channels[]              ordered required channels
    assets[]                shared assets visible to consumer
    producer_to_index
    consumer_parameter_map  channel id -> deformer/solver parameter names
    abi_fingerprint
```

`GraphSceneRuntime` uses this plan instead of special-casing joints when
binding deformer inputs.

### 8.3 `StageTransactionFrame`

Per-evaluation instance:

```text
StageTransactionFrame
    plan_revision
    channel_states[]
        host_buffer?
        device_view?
        revision
        dirty_ranges
        sync_token?
```

This is the object both stages actually bind against.

### 8.4 Transport reuse

`TwoStageRunner` remains the low-level transport for standalone / test
execution:

```text
logical channel
    -> varying name
    -> solver parameter
    -> deformer parameter
    -> host buffer and/or device view
```

The viewer path should eventually bind through the same varying semantics,
even if it continues to use staged `GraphSceneRuntime` execution rather
than literally calling `TwoStageRunner`.

## 9. Compatibility strategy

The migration must keep current scenes and runtime adapters alive.

### Phase A — registry behind old APIs

1. Introduce `StageChannelRegistry` and seed it with current joints /
   locators / solver-context channels.
2. Reimplement `set_computed_joints_device`,
   `set_computed_locators_device`, and related getters as registry wrappers.
3. Keep LBS adapters unchanged at the call sites.

Result: no behavior change, but one ownership place.

### Phase B — compiled transaction plan

1. Compile `StageTransactionPlan` from the deformer graph’s required solver
   outputs plus seeded defaults.
2. Make deformer ORL segments and LBS adapters resolve joints through the
   plan.
3. Keep default inference equivalent to today’s implicit joints-only
   handoff when no custom channels exist.

Result: old projects keep working; new channels become possible.

### Phase C — general consumer binding

1. Any deformer node parameter with a matching channel semantic / binding
   can resolve through the registry.
2. BlendShape weights, envelopes, masks, and user channels stop needing
   one-off runtime pointers.
3. Runtime adapters for non-LBS deformers consume the same contract.

### Phase D — retire special cases

1. Hardcoded joint-only publish paths become optional fast-paths or
   disappear.
2. Docs and tests treat the registry as the only public stage boundary.

At no phase should an existing LBS CUDA zero-copy path regress to host
readback.

## 10. Authoring UX

### 10.1 Default experience

For ordinary users:

1. Create solver nodes and deformer nodes.
2. Wire deformer inputs to solver outputs or scene assets.
3. Bind / capture mesh and weights as today.
4. Evaluate.

The transaction is compiled automatically. There is no protocol editor in
the critical path.

### 10.2 What the UI may show later

A read-only inspector is useful:

- required channels;
- producer node / stage;
- consumer nodes;
- host vs device residency for the last evaluation;
- revision / dirty state.

This is diagnostics, not authoring. Users should not have to tick
“include joints in transaction.”

### 10.3 Customization points that are allowed

Users customize by:

- writing ORL nodes with typed ports;
- declaring footprints / effects;
- choosing which scene assets a deformer reads;
- optional stage annotations on rare outputs.

They do not customize by maintaining a second parallel protocol graph.

## 11. Data classes the protocol must support

### 11.1 Frame-time transaction data

- posed `Joint[]`
- posed locator transforms
- solver-produced floats / vectors / matrices
- per-vertex envelopes and masks produced by solvers
- blendshape weight vectors produced by solvers or controllers
- corrective deltas / slide values
- custom user structs / buffers

### 11.2 Bind / setup assets

- rest positions
- inverse-bind matrices
- weight tables
- mesh offsets / counts for multi-mesh packs
- topology / CSR when required by a deformer or auto-bind result
- bind model transforms

### 11.3 Identity helpers

- stable component ids
- packed-index maps valid for the current topology revision
- mesh-local vertex ranges

These helpers are part of the contract because weights and joint parents
currently depend on packed indices. The protocol must make the active
index map explicit whenever packed indices cross the boundary.

## 12. Multi-mesh and multi-channel consequences

Once the contract is channel-based, multi-mesh support becomes data
organization rather than a new special path:

```text
asset: mesh.A.positions
asset: mesh.B.positions
asset: mesh.pack.offsets
asset: mesh.pack.counts
transaction: computed_joints
transaction: deformer.output.positions   # may be packed or per-mesh
```

Auto-bind can still operate on concatenated positions. The contract must
carry enough offset/count identity to scatter results back per mesh and to
prevent cross-mesh topology edges from being invented accidentally.

## 13. Validation rules

Contract compile fails closed when:

- a deformer requires a channel no producer can supply;
- producer and consumer disagree on logical type, stride, domain, or
  coordinate space;
- a packed-index consumer has no matching identity map for the current
  topology revision;
- a device-only consumer is paired with a host-only producer and no
  materialization path exists;
- a borrowed device view would outlive its producer execution.

Warnings are allowed for:

- published-but-unused channels;
- forced host materialization that may hurt performance;
- deprecated compatibility aliases.

## 14. Implementation plan

### Step 1. Describe and seed

Add:

- `StageChannelDescriptor`
- `StageChannelRegistry`
- seed channels for joints / locators / solver_context / current scene
  assets

Wrap existing computed-device setters/getters.

Tests:

- registry publish/resolve for joints;
- old API wrappers remain equivalent;
- CPU and CUDA LBS still evaluate.

### Step 2. Compile a joints-only transaction plan

Infer the current implicit contract from the deformer graph:

- if any deformer reads posed joints / semantic `joints`, require
  `stage.rig.computed_joints`.

Bind LBS through the plan while keeping adapters.

Tests:

- empty custom-channel graphs produce the legacy joints transaction;
- missing joints producer fails closed.

### Step 3. General parameter binding

Allow deformer ORL parameters to resolve by:

1. exact channel id / binding;
2. semantic match;
3. compatibility alias.

Add one non-joint pilot channel, for example a float envelope or
blendshape weight buffer produced by a solver node and consumed by a
deformer node.

Tests:

- host transfer;
- CUDA device-only transfer;
- unused producer channel is not required;
- type mismatch fails closed.

### Step 4. Asset versus transaction split

Mark inverse binds, weights, and rest positions as assets in the plan.
Keep them scene-owned. Do not pretend the solver produces them every
frame.

Tests:

- bind capture still fills assets;
- frame evaluation binds assets without republishing them as solver
  outputs.

### Step 5. Broaden runtime adapters

Move BlendShape / DeltaMush / MultiBind runtime integration onto the same
resolve path. Position stack chaining remains deformer-internal; solver
outputs arrive only through the transaction/asset contract.

### Step 6. Diagnostics and docs

- read-only channel inspector;
- update `docs/orlexec.md` and system workflow docs;
- mark old special-case pointers as compatibility APIs.

## 15. Test matrix

Minimum coverage:

1. Legacy LBS CPU path unchanged.
2. Legacy LBS CUDA zero-copy joints path unchanged.
3. Host readback solver fallback still writebacks components correctly.
4. Custom float channel host transfer.
5. Custom buffer channel device-only transfer.
6. Asset binding for weights / inverse binds.
7. Contract compile failure on type mismatch.
8. Contract compile omits unused producer outputs.
9. Topology revision invalidates packed-index consumers.
10. Multi-consumer: two deformer layers read the same joints channel.
11. Multi-mesh offsets preserved across packed evaluation.
12. Project reload restores enough graph/scene data for contract recompile;
    transaction frame state itself is not serialized.

## 16. Recommended public mental model

For users and module authors, the rule should be simple:

```text
Wire the rig.
Declare what a node reads and writes.
The stage boundary transfers exactly what the next stage needs.
```

For runtime engineers, the rule is:

```text
Compile a StageTransactionPlan from demand.
Publish producer channels into StageChannelRegistry.
Bind consumers from the registry with explicit residency and revision.
Keep TwoStageRunner as the low-level transport semantics.
```

## 17. Immediate next coding slice

Do not start by inventing a user-facing protocol editor.

Start with:

1. `StageChannelRegistry` seeded from current joints/locator handoff;
2. compatibility wrappers around the existing computed-device APIs;
3. a compiled joints-only `StageTransactionPlan` that preserves today’s
   LBS behavior;
4. one custom float/buffer pilot channel to prove generality.

That sequence keeps the current logic alive while making the boundary
ready for BlendShape weights, envelopes, correctives, multi-mesh packs,
and arbitrary user modules without forcing manual protocol configuration.
)
