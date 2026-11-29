# Maya Advanced Skeleton converter (draft)

This directory is the first ORL DCC plugin template.  It keeps Maya API code
separate from the project-file converter so the mapping can be tested without
Maya and reused by a future Maya UI or batch exporter.

## Workflow

Inside Maya:

```python
import sys
sys.path.append(r"E:/repo/ORL/plugins/maya/scripts")
from maya_export import export_current_scene
export_current_scene(r"E:/tmp/adv_rig.orlmaya.json")
```

The module is discovered by Maya through `orl_maya.mod`, which adds
`scripts/` and `scripts/startup/` to the Maya Python/script paths. After Maya
starts, the module adds an `ORL` menu to the main menu bar. Choose
`ORL > Export ORL Project...`, select an output JSON path, and the current
scene is converted directly into an ORL viewer project.

The same operation is available from Maya's Script Editor:

```text
from orl_menu import export_current_project
export_current_project()
```

For a snapshot-only export, run `maya_export.py` from Maya's Script Editor:

```text
maya_export.py E:/tmp/adv_rig.orlmaya.json --project E:/tmp/adv_rig.orlproj
```

Outside Maya, convert a previously exported snapshot:

```text
python plugins/maya/scripts/converter.py \
  E:/tmp/adv_rig.orlmaya.json \
  E:/tmp/adv_rig.orlproj \
  --diagnostics E:/tmp/adv_rig.orlmaya.report.json
```

The snapshot contract is described by `resource/snapshot_schema.json`.

## Current draft mapping

The converter writes the existing `ORL_PROJECT` JSON format:

- Maya joints become ORL joints with parent-local translation, quaternion
  rotation, and scale.
- Maya locators become ORL world-space locators.
- NURBS-curve controls become ORL controller authoring objects.
- Explicit `orlTarget` metadata becomes a controller attachment.
- Three-joint IK chains become `orlrig.solver.ik_two_bone` graph nodes and
  fallback `ik_two_bone` component records.
- Parent, point, orient, and scale constraints map to the existing
  `orlrig.constraint.copy_*` nodes when their source and destination are
  joint/locator handles.
- The deformer stage is intentionally empty. Mesh extraction, skin weights,
  bind matrices, and Maya deformer networks are next work.

The generated solver graph is authoritative in the viewer when it contains
nodes. Use `--no-graph` to leave the graph empty and preserve the viewer's
legacy two-bone fallback path.

Unsupported Maya nodes are not silently dropped. The generated project
contains a `maya_conversion` extension block with `placeholders`, and the
optional report contains diagnostics. Placeholder definitions currently use
names such as `maya.placeholder.multMatrix`; they are metadata only until a
corresponding standard ORL node or runtime adapter is implemented.

## Extension points

1. Extend `resource/advanced_skeleton_profile.json` with host-specific Maya node types
   and metadata attributes.
2. Add snapshot extraction in `scripts/maya_export.py` without changing project
   serialization.
3. Add a pure mapping in `scripts/converter.py` and a fixture/test for it.
4. When a placeholder becomes a common rig operation, add its ORL stdlib
   function and registered graph definition, then replace the placeholder
   mapping with real nodes.

This module is deliberately a draft: an Advanced Skeleton scene can contain
custom network nodes, spaces, animation layers, and deformers that cannot be
represented by the current standard ORL node set yet.
