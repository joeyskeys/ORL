# Graph-Based Deformer Execution Plan

Status: implementation plan

This plan replaces the earlier `DeformerStackPlan` design. The deformer
stage is a general dataflow graph, not an ordered list of position-changing
layers. The graph compiler and runtime must preserve that fact all the way
through scheduling, JIT lowering, device execution, and memory management.

Related current code:

- `src/orlexec/orlrig/deformer_stack.hpp/.cpp`
- `src/orlviewer/graph_scene_runtime.hpp/.cpp`
- `src/orlexec/orl_graph_exec.hpp/.cpp`
- `src/orlcomp/orl_graph_lowering.h/.cpp`
- `src/orlexec/orlrig/runners.hpp/.cpp`
- `src/orlexec/orlrig/stage_transaction.hpp/.cpp`
- `src/orlgraph/graph_ir.hpp`
- `plan_docs/solver_deformer_transaction_plan.md`
- `plan_docs/fused_cuda_solver_kernel.md`

The existing stage-transaction registry and solver execution plan are useful
foundations. This plan does not replace the solver/deformer transaction
protocol or `TwoStageRunner`; it replaces only the deformer-stage execution
model.

## 1. Decision summary

The old deformer stack implementation must be removed rather than extended.
It is not an acceptable intermediate abstraction for the intended system.

The replacement is:

```text
deformer GraphModule
        |
        v
validate graph + infer dependencies
        |
        v
DeformerExecutionPlan
  - value edges
  - resource hazards
  - sequence barriers
  - parallel levels
  - backend capabilities
  - kernel/fusion groups
  - buffer lifetime plan
        |
        v
compiled task graph
  - ORL JIT tasks
  - runtime deformer tasks
  - explicit host/device transfer tasks when unavoidable
        |
        v
device/CPU scheduler
  - launches ready tasks
  - waits only on actual dependencies
  - publishes typed value views
        |
        v
graph outputs / mesh sink / stage publication
```

The graph remains the source of truth. The scheduler derives an executable
plan from graph connections, port metadata, resource effects, node execution
capabilities, stage channels, and runtime shape information. Users do not
maintain a second execution-order or buffer-allocation graph.

The first implementation backend remains CPU and CUDA. The contracts must be
backend-neutral so that Metal can be added later without redesigning the graph
planner or adding CUDA-specific assumptions to ORL.

## 2. Goals

The implementation must:

1. Remove the linear deformer-stack abstraction and its position heuristics.
2. Treat the deformer stage as a full DAG with arbitrary typed values,
   branches, joins, multiple outputs, and explicit barriers.
3. Infer safe parallel execution levels from data dependencies and resource
   effects.
4. Dynamically choose between separate parallel kernels and compatible fused
   kernels.
5. Compile ORL deformer work for the selected execution backend.
6. Execute device-capable deformer work without implicit GPU-to-CPU-to-GPU
   transfers.
7. Give runtime deformer adapters the same device/host data contract as ORL
   deformer nodes.
8. Track all graph values through typed host/device views rather than maps
   specific to position buffers.
9. Allocate, reuse, and retire transient device buffers from graph-derived
   lifetime information.
10. Keep bind-time assets separate from frame-time deformer values.
11. Preserve the current CPU path, LBS capture/evaluation behavior, solver
    transaction channels, and final mesh publication while migrating.
12. Make unavoidable host-only execution explicit and measurable.
13. Keep graph-plan compilation separate from per-frame value binding and
    scheduling.
14. Make custom ORL modules and runtime adapters usable without hard-coded
    knowledge of Maya or LBS.

## 3. Non-goals

This plan does not:

- add a timeline, keyframe, or animation system to core ORL;
- implement Metal compute in this change;
- redesign the solver's rig semantics or replace `EvaluationPlan`;
- remove `TwoStageRunner` from standalone two-stage tests or applications;
- require a user-facing execution-plan editor;
- require users to manually list transaction channels or intermediate buffers;
- merge the solver and deformer stages into one graph;
- make every node parallel when its declared effects require ordering;
- silently copy device data to the host for convenience;
- introduce a second scene/resource ownership system in the viewer;
- make a single mesh or a single position buffer the universal deformer ABI;
- preserve the old `DeformerStackPlan` API for compatibility.

The last point is intentional. The old type encodes the wrong mental model and
must not remain as a hidden fallback that future code continues to depend on.

## 4. Current implementation and exact migration gap

### 4.1 Existing graph representation

`GraphModule` already represents node ports, graph inputs/outputs,
connections, sequence edges, resource declarations, and stage legality.
Validation and `topological_schedule()` provide graph correctness and one
deterministic dependency order.

That order is sufficient for correctness when nodes execute serially. It is
not an optimization plan:

- `ScheduleResult` contains an order, not parallel levels;
- it does not include resource read/write hazard edges;
- it does not describe backend execution capabilities;
- it does not describe output-buffer lifetimes;
- it does not describe asynchronous completion or ownership.

The new planner must build on graph validation but produce a richer artifact.

### 4.2 Existing deformer stack code to remove

`DeformerStackPlan` currently stores:

- one complete graph order;
- detected deformer stages;
- one guessed point-buffer input per stage;
- one guessed point-buffer output per stage;
- one final position stage.

`compile_deformer_stack()` validates the graph and finds a final position
output, but it does not:

- construct a general value graph;
- model branches or joins;
- analyze non-position values;
- analyze resource hazards;
- compute parallel levels;
- select kernel groups;
- allocate intermediate buffers;
- publish device views;
- represent multiple terminal outputs.

`GraphSceneRuntime` then uses:

- `deformer_host_outputs_`;
- `deformer_device_outputs_`;
- `resolve_deformer_position_input()`;
- `is_final_deformer_output()`.

These are all position-specific runtime state and must be replaced by a
generic frame value store and output sink.

### 4.3 Graph-facing deformer node output gap

The graph IR already supports a `NodePort -> NodePort` connection. The
missing piece is that a writable ORL function parameter is not automatically a
graph output socket.

There are currently three different kinds of deformer definitions:

1. **Manually defined runtime LBS nodes.** The LBS runtime definition already
   exposes a `posed_positions` output port, but its value is published through
   LBS-specific host/device maps.
2. **Imported ORL functions.** A writable buffer such as
   `output_positions[]` is represented as an input parameter to the ORL call.
   The importer only creates a graph output socket when the function metadata
   contains `port_output_<parameter>`.
3. **The imported `multi_bind` node.** This is currently the main ORL example
   that declares an output socket, but its logical output name
   (`posed_positions`) differs from the writable parameter name
   (`output_positions`). The source-storage relationship is not explicit
   enough for a general lowerer.

Consequently, the current BlendShape, Delta Mush, and ORL LBS functions can
write output buffers at the kernel ABI level while still appearing to the
graph compiler as nodes with only a returned status value. They cannot be
reliably chained as graph values.

The plan must therefore include a node-definition/output-schema migration,
not just a scheduler migration:

- every chainable value must have an output port;
- every output port must have a logical type, domain, shape, semantic, and
  coordinate-space declaration;
- every writable-buffer output must explicitly identify its storage source or
  allocation policy;
- runtime adapters must publish the same output port/value contract;
- graph validation must type-check output-to-input connections;
- lowering must bind the output storage to the corresponding `ValueId`;
- the execution plan must treat the output as a value with a lifetime and
  residency, not as an implicit side effect.

The returned `int` status of current ORL functions may remain an output for
diagnostics, but it is not a substitute for the deformed buffer output.

### 4.4 Existing sequential execution

`GraphSceneRuntime::dispatch_graph()` iterates `execution_plan_` one step at a
time. Runtime nodes and ORL segments cannot be submitted as independent ready
tasks.

The segment builder can coalesce ORL nodes, but this is a compilation grouping
mechanism, not a general DAG scheduler. Within a lowered ORL segment, the
lowerer emits node calls in the supplied order. Independent graph nodes are
therefore not automatically launched concurrently.

Explicit sequence edges remain useful and must continue to be treated as hard
barriers. They must not be confused with an implicit global stack order.

### 4.5 Existing device execution

`OrlExecution::evaluate_device()` already provides a CUDA no-host-readback
primitive. However, `GraphSceneRuntime::execute_orl_segment()` currently uses
that path only for fused solver segments. Generic deformer ORL segments use
`evaluate_result()`, whose CUDA execution performs host readback for ordinary
host-bound buffers.

Therefore the current code does not provide a generic device-resident
deformer path.

LBS is a special case:

- `LbsRunner::evaluate_device_from_positions()` accepts a device position view;
- `LbsRunner::output_device()` publishes a device output view;
- the next LBS layer can consume that view;
- the final mesh write can use the CUDA-to-renderer path.

That behavior must become an instance of the general task contract, not remain
an LBS-only side channel.

### 4.6 Existing memory behavior

`OrlBuffer` owns host storage. `DeviceBufferView` is a borrowed
`device_ptr + bytes` pair. `OrlExecution` internally caches CUDA allocations
for host-bound buffers and can bind borrowed device pointers, but there is no
graph-level owner for:

- intermediate output allocations;
- allocation reuse;
- lifetime intervals;
- completion tokens;
- aliasing rules;
- retirement after graph rebuild;
- backend-neutral device ownership.

The new memory layer must preserve the current borrowed-buffer ABI while
adding explicit lifetime and synchronization ownership around it.

### 4.7 Existing stage transaction

`StageChannelRegistry` and `StageTransactionPlan` already represent the
solver-to-deformer boundary. They must remain the source for:

- computed joints;
- computed locators;
- solver context;
- custom solver-produced channels;
- bind-time assets such as weights and inverse binds.

The deformer execution plan consumes stage channels as graph inputs. It must
not create a second, deformer-specific solver handoff protocol.

## 5. Target architecture

### 5.1 Compile-time plan versus frame state

Separate stable graph compilation from per-frame execution:

```text
graph edit / module change / topology ABI change
    -> validate
    -> compile DeformerExecutionPlan
    -> compile or retrieve JIT artifacts
    -> compile DeviceMemoryPlan
    -> atomically publish executable plan

each frame
    -> bind StageTransactionFrame and scene assets
    -> resolve runtime sizes and device views
    -> acquire transient allocations
    -> schedule ready tasks
    -> publish value views
    -> commit graph outputs
    -> retire frame allocations after completion
```

The plan must be immutable while a frame uses it. A graph edit creates a new
plan/artifact set; it must not mutate the active frame's dependency or memory
records.

### 5.2 `DeformerExecutionPlan`

Add a new plan type, initially under:

```text
src/orlexec/orlrig/deformer_execution_plan.hpp
src/orlexec/orlrig/deformer_execution_plan.cpp
```

The proposed plan contains:

```text
DeformerExecutionPlan
    graph_revision
    graph_fingerprint
    topology_revision
    backend_capability_revision

    nodes[]
        node_id
        definition_id
        execution_kind
        input_value_ids[]
        output_value_ids[]
        capability
        resource_reads[]
        resource_writes[]
        setup_only / frame_time

    values[]
        value_id
        source endpoint
        logical type
        element stride
        domain
        shape expression
        semantic
        coordinate space
        producer task
        consumer tasks
        residency requirement
        lifetime class

    dependency_edges[]
        data
        resource
        explicit_sequence
        state
        host_device_barrier

    levels[]
        ready tasks that may run after the previous level

    tasks[]
        node or fused group
        predecessor task ids
        backend implementation
        launch policy
        input/output value ids
        barrier policy

    terminal_outputs[]
        graph output -> value id
        output semantic
        mesh/scene sink policy

    memory_plan
    artifact_keys[]
```

The plan must not contain a `final_position_stage`. A graph can expose
positions, normals, tangents, masks, weights, blendshape values, or custom
buffers. A viewer mesh sink can require a positions output, but that
requirement belongs to the sink contract rather than the graph scheduler.

### 5.3 Generic value identity

Every graph input, node output, and graph output receives a stable internal
`ValueId`. The value identity is independent of:

- the port's human-readable name;
- whether it is a point buffer;
- whether its producer is ORL or a runtime adapter;
- whether it is currently host or device resident.

The value record must retain the original endpoint for diagnostics, but all
runtime maps use `ValueId`.

This supports:

- multiple branches reading one immutable value;
- multiple outputs from one node;
- merge nodes with several predecessors;
- scalar, aggregate, and buffer outputs;
- output values that are not mesh positions;
- device views and host buffers for the same logical value.

### 5.4 Dependency construction

The planner builds hard dependencies from:

1. ordinary data connections;
2. explicit `Connection::sequence` edges;
3. `ResourceEffect` read/write conflicts;
4. `Port::access` declarations;
5. partial evaluation read/write resources;
6. stateful node declarations;
7. runtime adapter barriers;
8. aliasing and in-place restrictions;
9. bind/setup dependencies;
10. stage transaction availability.

The graph's data edges are always authoritative. A resource-effect edge is
needed when two nodes communicate through a declared resource rather than a
port. An opaque or undeclared write must conservatively create a barrier
according to the node capability.

A topological order remains useful for deterministic compilation and
diagnostics. It is no longer the execution plan by itself.

### 5.5 Parallel levels

After hard edges are built, compute levels using a ready-set algorithm:

```text
level 0 = nodes with no unsatisfied predecessors
level N = nodes whose predecessors are complete in levels < N
```

Nodes in one level are only candidates for parallel execution. Before placing
them in the same launch group, the planner must verify:

- no conflicting resource writes;
- no in-place alias hazard;
- no explicit sequence edge;
- compatible backend and execution domain;
- compatible residency;
- compatible synchronization policy.

The planner may still serialize small tasks according to a backend cost
policy. That is a performance choice, not a semantic dependency.

The CPU backend may execute a level serially when task sizes are too small,
while retaining the same task graph. The CUDA backend may submit independent
tasks to separate streams when the device and task capabilities allow it.

### 5.6 Branches and joins

Branches are ordinary graph dataflow:

```text
input
  |\
  | \
  v  v
 A  B       A and B can run in parallel if their effects permit
  \ /
   v
 merge      merge waits for both values
```

The planner must not infer a merge operation from two position outputs. A
merge must be represented by a graph node or an explicitly declared
composition rule.

Fan-out of a read-only value shares one allocation/view. Fan-out into
in-place-writing nodes requires either distinct output allocations or an
explicitly declared safe alias.

## 6. Node execution and capability contract

### 6.1 Generalize execution capabilities

The current `FusionCapability` is solver-oriented and describes scalar
single-launch fusion. Deformer planning needs a general execution capability.

Add a reusable capability record, or generalize `FusionCapability` without
breaking existing solver definitions:

```text
ExecutionCapability
    backend_mask                 CPU | CUDA | future Metal
    execution_domain             scalar | vertex | face | edge | custom
    device_safe
    async_safe
    fusible
    stateful
    host_adapter
    requires_barrier
    supports_device_dispatch
    supports_in_place
    supports_output_aliasing
    supports_sparse_dispatch
    deterministic
    estimated_launch_cost
    estimated_work_scale
```

The exact field names may change, but the information must be explicit.
Missing metadata must not be interpreted as device-safe or fusible.

ORL node definitions should derive the safe portion of this metadata from
function analysis where possible. Runtime node definitions and custom modules
must provide their adapter capability explicitly.

### 6.2 Port and resource memory effects

Existing `Port::access`, `ResourceEffect`, and
`PartialEvaluationFootprint` remain the input to dependency analysis. Extend
them only where required to describe:

- whether a port may alias another port;
- whether an output is written in-place;
- required alignment;
- required element count or shape;
- whether an output is fully initialized;
- whether a read is sampling or consumes ownership;
- whether a node retains a view after completion.

These declarations are module metadata, not per-project manual scheduler
settings.

### 6.3 Explicit graph output and storage contract

Add an explicit output-storage relationship to the graph node definition. The
current lowerer tries to infer this relationship by matching an output
semantic/name to an input name. That is not sufficient for a general graph,
especially when a public socket is named `posed_positions` while the ORL ABI
parameter is named `output_positions`.

Conceptually, every output port needs metadata equivalent to:

```text
DeformerOutputBinding
    output_port
    logical_type
    domain
    shape
    semantic
    coordinate_space
    storage_policy
        AliasInput
        AllocateValue
        AdapterOwned
        ExternalChannel
    storage_source_input       # required for AliasInput
    initialized_elements
    supports_device_view
    supports_host_view
```

The exact representation may be fields on `orlgraph::Port` rather than a new
struct. It must be serialized in compiled node definitions and available to
the lowerer and execution planner.

#### ORL function declarations

The existing `port_output_<parameter>` metadata remains a convenient authoring
syntax. The importer must use it to create both:

```text
public graph output: posed_positions
storage source:      output_positions
```

The source parameter must be recorded explicitly when the output port is
created. It must not be recovered later from output semantic matching.

The standard ORL deformer modules must declare their writable outputs:

- `deformer/lbs.orl`: `output_positions -> posed_positions`;
- `deformer/lbs_device.orl`: `output_positions -> posed_positions`;
- `deformer/blend_shape.orl`: `output_positions -> posed_positions`;
- `deformer/delta_mush.orl`:
  - `smooth`: `output_positions -> smoothed_positions`;
  - `copy`: `output_positions -> copied/smoothed positions`;
  - `capture`: `output_smoothed_bind_positions ->
    smoothed_bind_positions` and `deltas`;
  - `delta_mush`: `output_positions -> posed_positions`;
- `deformer/multi_bind.orl`: retain the public
  `posed_positions` socket and make its source `output_positions` explicit.

The importer should inherit type, domain, and shape from the source buffer
parameter unless the metadata deliberately overrides them. Output semantic
metadata may describe the public meaning, but it must not be used as the
storage lookup key.

#### Runtime node declarations

Manually defined runtime nodes must declare the same contract. For LBS:

- `posed_positions` is an adapter-owned output;
- `inverse_binds` from capture is a bind-session asset;
- the adapter provides the host/device value view;
- the output value is associated with the node's `ValueId`.

A runtime node may have multiple outputs. The adapter must publish every
declared output or fail with a structured diagnostic; it may not silently
publish only the position output.

#### Registration

`register_compiled_stdlib_nodes()` currently registers only
`deformer/multi_bind.orl` from the deformer directory. The registration plan
must add the other graph-usable deformer modules while avoiding duplicate
definitions for the legacy runtime LBS nodes.

The registration policy must make clear which implementation owns each node:

- legacy LBS capture/evaluation may remain runtime-backed during migration;
- BlendShape, Delta Mush, and MultiBind should become ordinary ORL graph
  nodes with explicit output ports;
- a future ORL LBS device node may replace the runtime adapter only after
  parity tests pass.

#### Validation rules

The graph compiler must reject:

- a connection to an undeclared output;
- an output whose source storage parameter is missing;
- a source/output type or shape mismatch;
- an output that is declared device-capable but has no device binding policy;
- an adapter that fails to publish a declared output;
- an output alias that violates an in-place or lifetime rule.

It must allow:

- one output feeding multiple read-only consumers;
- a writable output feeding a later deformer;
- multiple outputs from one node;
- status/diagnostic outputs that are not part of the mesh deformation path.

### 6.4 Runtime deformer adapter contract

Replace the current LBS-specific runtime boundary with a generic deformer
adapter registry. A runtime deformer adapter must provide:

```text
definition/capability description
bind/setup operation
host evaluation operation
device evaluation operation, when supported
input value requirements
output value requirements
asset requirements
completion/synchronization result
optional capture/unbind operations
```

Conceptually:

```text
DeformerTaskContext
    node instance
    input value views
    output allocation views
    stage transaction frame
    bind assets
    backend execution context
    task synchronization dependencies

DeformerTaskResult
    output value views
    completion token
    host/device residency
    diagnostics
```

The first adapter wraps `LbsRunner`. Later adapters use the same contract for
BlendShape, Delta Mush, MultiBind, and custom runtime modules.

The contract must not require a deformer to expose only one position input and
one position output.

### 6.5 Setup-time capture versus frame-time evaluation

Capture/bind operations are setup tasks:

- capture rest positions;
- calculate inverse binds;
- upload or prepare weights;
- build topology/CSR assets;
- allocate persistent deformer assets.

Frame evaluation consumes those assets but does not recapture them. The graph
may describe capture nodes for authoring, but the runtime plan must classify
them separately and prevent setup-only nodes from being scheduled as ordinary
frame tasks.

## 7. JIT compilation and optimization

### 7.1 Compiled task artifacts

Add a deformer JIT compilation layer, either beside `OrlGraphProgram` or as a
thin planner-owned artifact cache:

```text
DeformerKernelArtifact
    task_id
    backend
    source/module fingerprint
    lowered graph or runtime adapter handle
    input binding schema
    output binding schema
    launch domain
    fusion members
    memory requirements
```

An ORL task artifact owns an `OrlGraphProgram` and a reusable execution object
or equivalent backend object. A runtime task artifact owns its registered
adapter and prepared backend program.

Artifacts are cached by:

- graph and node-definition fingerprints;
- ORL module/source fingerprints;
- backend and device capability revision;
- logical type and ABI layout;
- resolved fusion group;
- shape/domain policy;
- compiler options;
- relevant stage-transaction schema revision.

Changing graph topology, node implementation, ABI, backend, or required
fusion group invalidates the affected artifact. A pose value change does not
recompile the artifact.

### 7.2 ORL graph lowering changes

The current graph lowerer accepts one execution order and emits node calls in
that order. Extend it for deformer task compilation:

1. Lower a task-local subgraph rather than assuming the entire stage is one
   linear segment.
2. Preserve all task-local data edges and interface ports.
3. Emit storage/binding for every required output, not only a position output
   or the first returned value.
4. Support multiple buffer outputs and explicit writable output parameters.
5. Preserve scalar, vector, matrix, aggregate, and buffer value identity.
6. Keep runtime-backed input/output expressions typed and device-bindable.
7. Reject a task if an output is used but has no legal device or host storage.
8. Keep sequence and resource barriers in the plan rather than encoding
   unrelated nodes into one source file.

The lowerer may still emit calls in a deterministic topological order inside a
fused task. The scheduler decides whether independent tasks are fused or
launched separately.

### 7.3 Fusion policy

Fusion is an optimization, not the semantic model.

Two or more nodes may be fused when:

- all members support the selected backend;
- all members are device-safe;
- their execution domains and element counts are compatible;
- there is no host adapter or required barrier;
- all data/resource dependencies can be represented in one task;
- output and in-place aliasing are safe;
- the fused memory footprint is acceptable;
- the estimated cost is better than separate launches.

Do not fuse independent branches merely because they are adjacent in a
topological order. Separate device tasks may run concurrently and can be
better than a single serialized fused task.

The initial cost policy can be deterministic and metadata-driven:

- fuse short same-domain chains to reduce launch overhead;
- separate large independent branches when concurrent execution is supported;
- separate tasks with incompatible domains or lifetimes;
- preserve explicit sequence barriers;
- never fuse a host-only node into a device-only task.

Later profiling may refine cost estimates, but profiling must not change
correctness dependencies.

### 7.4 Dirty and partial evaluation

The deformer plan should initially evaluate all tasks whose inputs or assets
are dirty. A later incremental mode can use:

- value revision tracking;
- changed mesh ranges;
- changed weight ranges;
- solver transaction dirty ranges;
- node capability for sparse dispatch.

Partial dispatch is only legal when all dependent outputs remain valid and the
node declares sparse behavior. Otherwise the scheduler promotes the task to a
full-domain evaluation.

The solver's existing dirty dispatch remains solver-owned. The deformer plan
must consume the resulting transaction revisions rather than duplicate solver
dirty analysis.

## 8. Full device execution

### 8.1 Device execution policy

For a CUDA-capable deformer plan:

1. resolve inputs as device views whenever they are available;
2. allocate outputs in the device memory plan;
3. bind device views directly to ORL/runtime kernels;
4. launch without host readback;
5. publish output device views with completion tokens;
6. synchronize only when a dependent task or final sink requires it.

Host buffers are optional mirrors. They are not the authoritative path for a
device-only frame.

For a CPU plan, host buffers remain authoritative. For a mixed plan, every
host/device transition is represented as an explicit transfer task.

### 8.2 Extend `OrlGraphExecution`

The existing `evaluate_device()` is synchronous and CUDA-specific. Preserve
it as a compatibility wrapper, but add an execution-context path with:

```text
evaluate_device_async(...)
    -> DeviceCompletionToken

wait(token)
device_buffer_view(parameter, token/lease)
```

The actual API may be named differently. It must support:

- a backend-owned stream/queue;
- nonblocking launch;
- dependency waits;
- completion events;
- output view validity until completion;
- no implicit host readback;
- explicit error reporting.

The synchronous method calls the asynchronous method and waits. Existing
standalone callers remain valid while the graph scheduler uses the async path.

`evaluate_result()` remains a host-visible operation. It must not be used by a
device-only deformer task.

### 8.3 Device synchronization

Introduce an execution abstraction for:

- command stream/queue selection;
- event creation;
- event wait;
- event completion;
- backend synchronization;
- optional concurrent-launch capability.

CUDA implementation:

- use CUDA streams/events or the existing GPU engine's equivalent;
- launch independent ready tasks on compatible streams;
- insert event waits for graph dependencies;
- avoid unconditional global synchronization after each task;
- retain a one-stream/synchronous fallback for unsupported devices.

Future Metal implementation can map the same semantics to command buffers,
fences, or shared events without changing the plan model.

### 8.4 Explicit transfer tasks

The planner inserts transfer tasks only when required:

```text
Device -> Host materialize
Host -> Device upload
Device -> Device backend copy
```

Each transfer records:

- source and destination residency;
- byte range;
- reason;
- producer and consumer task;
- timing and byte telemetry.

Host-only runtime adapters do not force the entire graph to host if they are
isolated. The planner may:

```text
device task -> materialize host -> host adapter
            -> upload device -> device task
```

If the application requests device-only execution and no legal transfer policy
exists, plan compilation fails rather than silently falling back.

### 8.5 Stage transaction integration

The deformer planner resolves solver outputs through `StageTransactionFrame`:

- a device-published solver channel binds directly;
- a host-only solver channel is uploaded once if the deformer plan is CUDA;
- a dual channel may use the existing host/device view according to policy;
- channel revisions and completion tokens become task dependencies.

Computed joints must continue to reach LBS without a host round trip in the
normal CUDA path. Custom solver channels must use the same mechanism.

## 9. Device memory and lifetime management

### 9.1 Memory classes

Separate allocations into four classes:

1. **Persistent scene assets**
   - rest positions;
   - weights;
   - inverse binds;
   - topology and CSR data;
   - mesh packing metadata.

2. **Stage transaction allocations**
   - solver-produced device channels;
   - published joint/locator/context views;
   - allocations owned by the stage transaction registry or producer.

3. **Frame transient values**
   - node outputs;
   - branch intermediates;
   - fused-task scratch;
   - temporary conversion buffers.

4. **Host mirrors/debug storage**
   - CPU evaluation buffers;
   - explicit readback destinations;
   - optional inspection snapshots.

Persistent assets and stage channels must not be recycled as ordinary frame
temporaries. A graph rebuild may retire them only after all dependent work has
completed.

### 9.2 `DeviceBufferView` compatibility and ownership

Keep `DeviceBufferView` as a lightweight view for existing APIs, but add an
internal ownership layer:

```text
DeviceAllocation
    backend
    allocation_id
    native handle/pointer
    capacity
    alignment
    usage
    owner
    generation
    completion state

DeviceBufferLease
    allocation reference
    offset
    bytes
    value id
    producer completion token
```

The exact native handle must remain backend-specific. CUDA may expose a
`CUdeviceptr`; Metal may expose an opaque buffer/resource handle later.

`DeviceBufferView` can be projected from a lease for current CUDA APIs.
Borrowed external pointers remain supported and are never freed by ORL.

### 9.3 Compile-time lifetime plan

For each internal value, compute:

- first write task;
- last read task;
- whether it escapes as a graph output;
- whether it is published to a later stage;
- whether it can alias an input;
- required bytes/alignment;
- backend and usage class;
- host mirror requirement.

Values with non-overlapping lifetimes may reuse one allocation slot when:

- backend and usage are compatible;
- alignment is sufficient;
- no completion token is outstanding;
- no escaped view references the slot;
- no in-place or branch alias rule is violated.

Values that fan out remain alive through the last consumer. A graph output or
stage channel extends lifetime beyond the plan until its consumer or sink
releases it.

### 9.4 Runtime memory pool

Add a backend-owned `DeviceMemoryPool` or equivalent execution allocator:

- acquire a slot by compiled requirement;
- grow capacity when a runtime shape exceeds the previous capacity;
- reuse completed slots;
- defer reuse until completion tokens signal;
- retire allocations by plan/device generation;
- report allocation failure without partially publishing outputs.

The pool should provide telemetry:

- active bytes;
- reserved bytes;
- peak frame bytes;
- allocation/reuse count;
- alias/reuse decisions;
- deferred-retirement bytes;
- upload/download bytes.

### 9.5 Dynamic shapes

Shapes such as vertex count and joint count may be runtime values. The plan
stores symbolic requirements and the frame allocator resolves them.

Reallocate when capacity is insufficient. Do not recompile the ORL artifact
when only a count changes if the kernel accepts `element_count` dynamically.
Recompile only when ABI, layout, domain, or code generation depends on the
shape.

A topology or mesh-packing revision invalidates allocations whose identity
depends on that topology.

### 9.6 Host materialization rules

A host mirror is created or retained only when:

- the selected backend is CPU;
- a host-only adapter requires it;
- the final sink requires host data;
- the user explicitly requests a snapshot/debug readback;
- a backend cannot import the producer's device allocation.

The normal CUDA deformer path must not call `evaluate_result()` just to make
an output available to the next node. Device output publication is the
default.

## 10. Runtime integration

### 10.1 Replace `GraphSceneRuntime` state

Remove:

- `#include "orlrig/deformer_stack.hpp"`;
- `deformer_stack_plan_`;
- `deformer_host_outputs_`;
- `deformer_device_outputs_`;
- `resolve_deformer_position_input()`;
- `is_final_deformer_output()`;
- `clear_deformer_stack_state()`;
- position-specific final-output checks.

Add:

```text
optional<DeformerExecutionPlan> deformer_plan_
optional<DeformerCompiledGraph> deformer_artifacts_
DeformerFrameValueStore frame_values_
DeformerTaskScheduler task_scheduler_
DeviceMemorySession device_memory_
```

The names may differ, but the responsibilities must be separated.

`frame_values_` maps generic `ValueId` records to:

- host buffer/value;
- device lease/view;
- element count;
- revision;
- completion token;
- producer task;
- residency.

### 10.2 Replace execution steps

Replace the current `ExecutionStep` vector with the compiled task graph:

```text
for each ready task level:
    submit device-capable tasks according to scheduler policy
    execute host tasks through the same value store
    publish outputs and completion tokens
    release values whose lifetimes end
```

The CPU scheduler may run this loop serially first. It must still use the
same dependency graph and memory plan so that the CPU and CUDA paths share
semantics.

### 10.3 Generic graph input/output resolution

Graph input resolution must use:

1. stage transaction channels;
2. scene asset registry;
3. graph-local values;
4. runtime adapter assets;
5. explicit host/device conversion policy.

Graph output publication must use output descriptors and semantic sinks:

- mesh positions;
- mesh normals/tangents;
- deformer masks;
- stage channels;
- debug/inspection outputs;
- custom consumer callbacks.

There is no special `final_position_stage`.

### 10.4 Runtime boundary removal

Remove the current `add_segment_connection()` rule that rejects every data
dependency crossing a runtime execution boundary. Replace it with a task edge:

```text
producer task output ValueId
        -> consumer task input ValueId
```

The scheduler decides whether the edge is:

- a direct device view;
- a host pointer;
- an upload/download;
- a backend copy;
- a synchronization-only dependency.

### 10.5 LBS compatibility

Wrap `LbsRunner` as the first generic runtime deformer adapter:

- capture remains a setup task;
- bind positions, inverse binds, weights, and computed joints are declared
  values/assets;
- CPU evaluation uses host views;
- CUDA evaluation consumes device input views and publishes a device lease;
- final mesh output uses the existing device-to-renderer path;
- the old public `LbsRunner` methods remain as compatibility helpers while
  the graph runtime calls the generic adapter contract.

The current standard LBS graph must compile to a dependency graph equivalent
to its existing behavior:

```text
capture/setup assets -> LBS evaluation -> mesh output
```

No linear stack object is required to preserve it.

### 10.6 Standalone `TwoStageRunner`

`TwoStageRunner` remains valid for standalone execution and tests. Its named
varying and device-buffer semantics should be reused where useful, but the
viewer deformer scheduler must not route every graph node through a forced
two-stage loop.

The common concept is:

```text
logical value -> typed binding -> host/device view -> completion token
```

Both `TwoStageRunner` and the deformer task graph can implement that concept
without sharing a linear execution model.

## 11. Removal and migration inventory

The implementation must remove the old stack symbols rather than leave them
as dormant compatibility code.

### 11.1 Files and build targets

Delete from the build and then remove:

- `src/orlexec/orlrig/deformer_stack.cpp`
- `src/orlexec/orlrig/deformer_stack.hpp`

Remove those files from:

- `src/orlexec/CMakeLists.txt`;
- `src/orlexec/orlrig/orlrig.hpp`;
- all viewer and rig headers.

Add the new deformer execution-plan, task, scheduler, and memory sources to
the appropriate `orlexec`/`orlrig` targets.

### 11.2 Symbols and fields

Remove:

- `DeformerStage`;
- `DeformerStackPlan`;
- `DeformerStackStatus`;
- `DeformerStackCompileResult`;
- `is_deformer_node()` when it is only provided by the old stack file;
- `compile_deformer_stack()`;
- `final_position_stage`;
- `position_input` / `position_output` heuristics;
- `deformer_stack_plan_`;
- `deformer_host_outputs_`;
- `deformer_device_outputs_`;
- `resolve_deformer_position_input()`;
- `is_final_deformer_output()`;
- `clear_deformer_stack_state()`.

Move the generic “is this definition legal in the deformer stage?” helper to
the new plan/compiler or a neutral graph-stage utility so
`stage_transaction.cpp` does not depend on the deleted stack header.

### 11.3 Tests

Delete tests whose only assertion is that a stack exists. Replace them with:

- graph-plan validation;
- task dependency and level assertions;
- generic value/output assertions;
- LBS compatibility assertions;
- host/device execution assertions.

No public test should import `orlrig/deformer_stack.hpp` after migration.

### 11.4 Documentation

Update:

- `plan_docs/solver_deformer_transaction_plan.md`;
- `plan_docs/maya_advanced_skeleton_mapping_plan.md`;
- execution/runtime documentation;
- comments that call the deformer graph a stack.

The transaction plan should state that it feeds a graph-based deformer
execution plan, not a position stack.

## 12. Implementation phases

### Phase 0 — Baseline and graph fixtures

Before changing execution:

1. Capture current LBS CPU behavior.
2. Capture current LBS CUDA device chaining and transfer telemetry.
3. Add graph fixtures for:
   - linear LBS;
   - two independent branches;
   - branch/merge;
   - multiple graph outputs;
   - shared read-only input;
   - conflicting resource writes;
   - explicit sequence barrier;
   - host-only runtime node between device nodes;
   - mixed scalar and buffer values.
4. Record expected dependency edges and outputs.
5. Add a test helper that reports scheduled tasks, levels, transfers, and
   memory allocations.

Exit criteria:

- current tests pass;
- fixtures demonstrate the old stack assumptions that the new plan must
  eliminate;
- current CUDA LBS transfer counts are recorded as a regression baseline.

### Phase 1 — New graph plan, no runtime replacement yet

Add `DeformerExecutionPlan` and compile it beside the old path:

1. validate the deformer graph;
2. collect all typed graph values;
3. audit every chainable deformer definition for declared output ports;
4. resolve output ports to explicit source storage or allocation policies;
5. collect port/resource/state effects;
6. build hard dependency edges;
7. compute topological levels;
8. identify graph outputs;
9. record backend capability requirements;
10. create symbolic buffer requirements;
11. compile a plan signature.

Do not execute the new plan yet. Compare its dependency/output model with the
legacy LBS graph in tests.

Exit criteria:

- no position-specific data structure is needed by the new plan;
- branches and joins are represented correctly;
- multiple terminal outputs compile;
- BlendShape/Delta Mush/MultiBind output schemas are visible to the graph;
- missing output declarations and source-storage mappings fail clearly;
- explicit sequence edges and resource hazards are visible;
- ambiguous or unsupported nodes fail with structured diagnostics.

### Phase 2 — Generic values and runtime adapter contract

Add:

- `ValueId` and value descriptors;
- `DeformerFrameValueStore`;
- generic host/device value views;
- runtime adapter capability and execution contracts;
- task completion/synchronization types;
- LBS adapter wrapper.

Bind stage transaction channels and persistent assets into the value store.
Keep the old viewer execution active, but add a shadow binding path in tests.

Exit criteria:

- the LBS adapter can consume computed joints through the transaction registry;
- values are addressable without `position_input`/`position_output`;
- CPU evaluation produces the same output as the old adapter;
- a runtime adapter can expose multiple typed outputs.

### Phase 3 — ORL task lowering and device output binding

Extend ORL graph lowering and graph execution:

1. compile task-local ORL subgraphs;
2. support all declared output ports;
3. bind explicit writable output buffers from output-storage metadata;
4. preserve logical value identity;
5. expose device output leases/views;
6. add an async-capable launch wrapper;
7. keep synchronous `evaluate_device()` as a compatibility API.

At this stage, execute one deformer task at a time but use device bindings for
all device-safe ORL tasks.

Exit criteria:

- a CUDA ORL deformer task performs zero host readback;
- a device output can feed another ORL task directly;
- CPU and CUDA numerical results agree;
- `evaluate_result()` is not used for a device-only task.

### Phase 4 — Device memory plan and allocator

Implement:

1. symbolic `BufferRequirement`;
2. value lifetime analysis;
3. transient allocation slots;
4. backend-owned allocation pool;
5. leases and completion-aware retirement;
6. persistent asset allocation separation;
7. host-mirror policy;
8. memory/transfer telemetry.

First implement the CUDA pool and keep CPU storage simple. Keep ownership out
of `DeviceBufferView` compatibility callers until the lease path is proven.

Exit criteria:

- independent temporary values reuse non-overlapping allocations;
- fan-out values stay alive through the last consumer;
- escaped outputs are not recycled early;
- graph rebuilds retire old allocations safely;
- no implicit host readback is introduced by allocation reuse.

### Phase 5 — Scheduler and parallel task execution

Replace serial deformer execution with the task scheduler:

1. create ready queues from plan levels;
2. run CPU tasks through the same dependency graph;
3. submit CUDA tasks asynchronously;
4. use events for task dependencies;
5. launch independent branches concurrently where supported;
6. synchronize only at joins and final sinks;
7. record task and transfer telemetry.

Implement deterministic serial fallback for debugging and unsupported devices.
It must use the same plan and value store.

Exit criteria:

- independent branches are not artificially serialized;
- joins wait for all required predecessors;
- sequence/resource barriers are respected;
- CUDA task telemetry proves no unnecessary global sync;
- serial and parallel modes produce identical results.

### Phase 6 — JIT grouping and optimization

Add the fusion/grouping compiler:

1. classify compatible ORL/runtime tasks;
2. estimate work and launch cost;
3. choose fused task versus independent tasks;
4. lower fused ORL groups;
5. keep branch concurrency when it is cheaper;
6. cache artifacts by plan/backend/code signature;
7. invalidate only affected groups on graph changes.

Add an optional debug policy:

- force serial;
- force no fusion;
- force device-only;
- force host-visible;
- report why a fusion or device path was rejected.

Exit criteria:

- fused and unfused plans are numerically equivalent;
- optimized plan never violates the dependency plan;
- cache invalidation follows graph/ABI/backend revisions;
- launch count and peak memory improve on representative graphs.

### Phase 7 — Replace viewer runtime and remove stack

Switch `GraphSceneRuntime` to the new plan:

1. compile and publish `DeformerExecutionPlan`;
2. bind stage transaction and assets;
3. execute task graph;
4. publish generic graph outputs;
5. route mesh output through an explicit sink;
6. preserve capture/bind setup behavior;
7. remove legacy position maps and resolver;
8. remove the old stack files and CMake entries;
9. migrate tests and documentation.

Do not leave a hidden fallback to `compile_deformer_stack()`. If a graph
cannot compile under the new planner, report the actual missing capability or
contract.

Exit criteria:

- no source includes `deformer_stack.hpp`;
- no `DeformerStackPlan` symbol remains;
- standard LBS projects still work on CPU and CUDA;
- generic ORL deformer tasks can chain device-to-device;
- graph branches and multiple outputs work;
- host-only boundaries are explicit.

### Phase 8 — Broaden deformer modules

Move deformer modules onto the generic contract:

- BlendShape;
- Delta Mush;
- MultiBind skinning;
- future corrective/mask/envelope modules;
- custom runtime modules.

For each module:

1. declare every graph input and output port;
2. declare output source storage or adapter ownership;
3. declare ports, domains, effects, and capabilities;
4. register the node definition;
5. provide ORL device implementation or runtime adapter;
6. declare bind assets;
7. add CPU/CUDA parity tests;
8. verify output publication and memory lifetime.

No module should need a new viewer-level position map.

### Phase 9 — Harden and prepare future backends

1. Extract backend-neutral scheduler and memory contracts.
2. Keep CUDA implementation behind the execution backend.
3. Define the requirements for a future Metal device allocator and event
   implementation.
4. Verify no graph-plan type mentions CUDA-only pointer semantics.
5. Add backend capability diagnostics and a CPU fallback policy.
6. Update architecture and contributor documentation.

Metal implementation is a later project. This phase only ensures the
deformer architecture does not block it.

## 13. Error and fallback policy

Plan compilation must fail closed for:

- malformed graph or dependency cycle;
- missing required input/output binding;
- incompatible logical type, domain, stride, or shape;
- undeclared conflicting resource access;
- missing runtime adapter;
- no legal backend implementation;
- device-only requirement with no device path;
- invalid alias or in-place declaration;
- multiple graph outputs mapped to one exclusive sink;
- unavailable persistent asset.

The planner may choose a host fallback when policy permits, but it must emit:

- the node/task that forced the fallback;
- the source and destination residency;
- expected transfer bytes;
- whether the fallback blocks parallel device work;
- whether a custom adapter could remove the boundary.

There must be no silent `evaluate_result()` call inside an otherwise
device-only deformer plan.

If a new graph plan or artifact fails to compile, the currently active plan
may remain active for the current frame only if its input and asset revisions
are still valid. The new plan is published atomically only after all artifacts
and memory requirements validate.

## 14. Revision and invalidation rules

Invalidate the deformer plan and relevant artifacts when:

- graph topology changes;
- node definitions or ORL source changes;
- port type/domain/shape/semantic changes;
- resource effects or execution capabilities change;
- graph output mappings change;
- stage transaction schema changes;
- mesh topology or packed identity changes;
- backend/device capability changes;
- memory ABI changes.

Do not recompile the plan for:

- ordinary pose/controller edits;
- unchanged graph input values;
- a runtime count change that the kernel accepts dynamically;
- a dirty-range upload that does not change ABI or allocation capacity.

Invalidate frame values and device leases when:

- their producer revision changes;
- their allocation generation is retired;
- their completion token is no longer valid;
- the plan they belong to is replaced.

## 15. Test matrix

### 15.1 Plan/compiler tests

- one-node deformer graph;
- legacy linear LBS graph;
- two independent branches share one read-only input;
- branch/merge waits for both branches;
- multiple graph outputs;
- scalar, vector, matrix, aggregate, and buffer values;
- resource read/write conflict creates a dependency;
- disjoint resource writes remain parallel;
- explicit sequence edge creates a barrier;
- stateful/opaque node creates a barrier;
- writable ORL buffer without an output declaration is rejected as
  unchainable;
- output socket source-storage mapping is explicit and type-checked;
- BlendShape, Delta Mush, MultiBind, and LBS output schemas round-trip
  through node registration;
- missing capability produces a structured diagnostic;
- host-only node creates an explicit transfer boundary;
- device-only graph rejects a host-only node;
- no old stack API is required.

### 15.2 Lowering/JIT tests

- all output ports are mapped;
- a public `posed_positions` socket resolves explicitly to the
  `output_positions` storage parameter;
- multiple writable output parameters produce multiple graph values;
- task-local graph lowering preserves data edges;
- fused chain and separate tasks agree;
- independent branches can be compiled as separate artifacts;
- artifact cache hits when only pose values change;
- graph/ABI/backend changes invalidate artifacts;
- runtime output expressions support device bindings;
- ORL function calls do not rely on map iteration order.

### 15.3 Device execution tests

- CUDA ORL task has zero download calls/bytes;
- device output feeds the next ORL task directly;
- solver-published computed joints feed LBS without host materialization;
- LBS output feeds another runtime deformer through a device lease;
- independent CUDA tasks use dependency events rather than global ordering;
- joins wait for all required events;
- final mesh sink consumes device output without CPU copy when supported;
- explicit host-only node reports exactly one materialize/upload boundary;
- synchronous compatibility execution matches asynchronous execution.

### 15.4 Memory tests

- transient allocation reuse for non-overlapping values;
- no reuse while a completion token is outstanding;
- fan-out lifetime extends through the final consumer;
- graph output lifetime extends through the sink;
- persistent assets are not returned to transient pool;
- capacity growth does not invalidate active leases;
- plan rebuild retires old allocations after completion;
- allocation failure does not publish partial output;
- memory telemetry reports peak and transfer bytes.

### 15.5 Compatibility tests

- existing LBS CPU bind/evaluate;
- existing LBS CUDA bind/evaluate;
- multi-layer LBS device chaining;
- solver fused CUDA to deformer LBS;
- solver fallback to deformer host/device policy;
- existing stage transaction registry tests;
- standalone `TwoStageRunner` tests;
- project reload and graph recompilation;
- existing graph validation and graph serialization tests.

### 15.6 Performance benchmarks

Measure at least:

- linear LBS graph launch count and total time;
- two independent large deformer branches;
- branch/merge graph;
- host-bound versus device-resident chain;
- fused versus unfused ORL tasks;
- peak transient memory with and without alias reuse;
- transfer bytes and synchronization count;
- CPU serial versus CPU parallel scheduling.

Performance results are acceptance evidence, not correctness dependencies.

## 16. Acceptance criteria

This migration is complete when:

1. `DeformerStackPlan` and `compile_deformer_stack()` are removed.
2. The deformer stage compiles into a general typed task DAG.
3. No runtime code assumes one position input/output per node.
4. Every chainable deformer value has a declared output socket.
5. Every writable output has an explicit source-storage or allocation policy.
6. Branches, joins, multiple outputs, and resource hazards are represented.
7. Independent tasks can execute in parallel when capabilities permit.
8. ORL deformer tasks use device execution without implicit host readback.
9. Runtime deformer adapters expose the same host/device value contract.
10. LBS remains correct and preserves its current CUDA device chaining.
11. Solver transaction channels bind directly into the deformer value graph.
12. Intermediate device buffers are allocated and reused from lifetime analysis.
13. Allocation reuse is completion-safe and plan-generation-safe.
14. Host/device transfers occur only at explicit planned boundaries.
15. CPU serial, CPU parallel, CUDA serial, and CUDA parallel paths agree.
16. JIT artifacts are cached and invalidated by the correct revisions.
17. The viewer publishes graph outputs through explicit sinks rather than a
    hard-coded final position stage.
18. No Metal implementation is required for this milestone, but the scheduler,
    value, memory, and synchronization contracts do not assume CUDA pointers.
19. Existing standalone `TwoStageRunner` behavior remains intact.

## 17. Final mental model

For graph/module authors:

```text
Declare typed inputs, outputs, effects, and backend capabilities.
Wire the deformer graph.
The compiler derives dependencies, parallelism, kernels, and storage.
```

For runtime engineers:

```text
Compile a task DAG.
Bind stage channels and persistent assets.
Allocate values according to lifetime.
Launch ready device/CPU tasks.
Publish typed views with explicit completion.
Materialize host data only at a planned boundary.
```

The important invariant is:

```text
The graph defines meaning.
The execution plan defines legal ordering.
The JIT decides efficient kernel grouping.
The memory plan defines residency and lifetime.
The scheduler performs only the work permitted by all three.
```
