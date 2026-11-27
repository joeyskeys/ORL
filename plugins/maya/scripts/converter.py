"""Convert a Maya rig snapshot into an ORL viewer project.

This is deliberately a host-independent first draft.  The Maya-side exporter
(:mod:`maya_export`) only collects scene facts; this module owns the mapping
to the ORL project format.  Keeping the two halves separate makes the mapping
testable on machines that do not have Maya installed.

The converter currently handles:

* joint hierarchy and local transforms;
* locator and controller authoring objects;
* two-bone IK systems;
* common one-source Maya constraints through ORL constraint nodes;
* explicit conversion diagnostics and placeholder records for unsupported
  Maya nodes.

Unsupported Maya behavior is never silently discarded.  It is recorded in
the project's ``maya_conversion`` extension block and in the optional
diagnostics report.  Placeholder records are metadata for now; registering
executable ``maya.placeholder.*`` node definitions is a later ORL standard
library task.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, MutableMapping, Optional, Sequence, Tuple


SNAPSHOT_MAGIC = "ORL_MAYA_SNAPSHOT"
SNAPSHOT_FORMAT_VERSION = 1
PROJECT_MAGIC = "ORL_PROJECT"
PROJECT_FORMAT_VERSION = 2
GRAPH_STAGES_MAGIC = "ORL_GRAPH_STAGES"
GRAPH_STAGES_FORMAT_VERSION = 2
LANGUAGE_VERSION = "orl-0"
LOGICAL_ABI_VERSION = "orlgraph-1"

IDENTITY_MATRIX: List[float] = [
    1.0,
    0.0,
    0.0,
    0.0,
    0.0,
    1.0,
    0.0,
    0.0,
    0.0,
    0.0,
    1.0,
    0.0,
    0.0,
    0.0,
    0.0,
    1.0,
]
IDENTITY_ROTATION = [0.0, 0.0, 0.0, 1.0]
IDENTITY_SCALE = [1.0, 1.0, 1.0]

CONSTRAINT_DEFINITIONS: Dict[str, str] = {
    "parentconstraint": "orlrig.constraint.copy_xform",
    "parent_constraint": "orlrig.constraint.copy_xform",
    "pointconstraint": "orlrig.constraint.copy_translation",
    "point_constraint": "orlrig.constraint.copy_translation",
    "orientconstraint": "orlrig.constraint.copy_rotation",
    "orient_constraint": "orlrig.constraint.copy_rotation",
    "scaleconstraint": "orlrig.constraint.copy_scale",
    "scale_constraint": "orlrig.constraint.copy_scale",
}

PLACEHOLDER_SUGGESTIONS: Dict[str, str] = {
    "blendcolors": "Expose a scalar/vector blend node with keyed weights.",
    "condition": "Expose a conditional select node with typed branches.",
    "multiplydivide": "Expose component-wise multiply/divide/power.",
    "plusminusaverage": "Expose typed sum/subtract/average operations.",
    "remapvalue": "Expose a curve/scalar mapping node.",
    "multmatrix": "Expose a matrix multiply node.",
    "decomposematrix": "Expose matrix-to-translation/rotation/scale views.",
    "composematrix": "Expose translation/rotation/scale-to-matrix.",
    "pairblend": "Expose weighted transform blending.",
    "distancebetween": "Expose a distance utility node.",
    "vectorproduct": "Expose dot/cross/normalize/vector-product modes.",
    "aimconstraint": "Use or extend the existing aim constraint node.",
    "polevectorconstraint": "Map to a two-bone pole control.",
    "ikhandle": "Map an explicit Maya IK chain to solver.ik_two_bone.",
    "skincluster": "Map mesh bindings to the ORL deformer stage.",
}


@dataclass
class ConversionDiagnostic:
    """A warning or error produced during conversion."""

    severity: str
    code: str
    message: str
    source: str = ""

    def as_dict(self) -> Dict[str, str]:
        result = {
            "severity": self.severity,
            "code": self.code,
            "message": self.message,
        }
        if self.source:
            result["source"] = self.source
        return result


@dataclass(frozen=True)
class ConversionOptions:
    """Controls the draft mapping without changing the snapshot schema."""

    module_id: str = "maya.advanced_skeleton"
    emit_graph: bool = True
    include_placeholders: bool = True
    strict: bool = False


@dataclass
class ConversionResult:
    """Generated project plus diagnostics and placeholder inventory."""

    project: Dict[str, Any]
    diagnostics: List[ConversionDiagnostic] = field(default_factory=list)
    placeholders: List[Dict[str, Any]] = field(default_factory=list)

    @property
    def errors(self) -> List[ConversionDiagnostic]:
        return [item for item in self.diagnostics if item.severity == "error"]

    @property
    def warnings(self) -> List[ConversionDiagnostic]:
        return [item for item in self.diagnostics if item.severity == "warning"]

    @property
    def ok(self) -> bool:
        return not self.errors

    def report(self) -> Dict[str, Any]:
        return {
            "ok": self.ok,
            "diagnostics": [item.as_dict() for item in self.diagnostics],
            "placeholders": self.placeholders,
        }


def _diagnostic(
    result: ConversionResult,
    severity: str,
    code: str,
    message: str,
    source: str = "",
) -> None:
    result.diagnostics.append(
        ConversionDiagnostic(severity, code, message, source)
    )


def _slug(value: str) -> str:
    result = re.sub(r"[^A-Za-z0-9_]+", "_", value).strip("_")
    return result or "node"


def _as_list(value: Any, count: int, default: Sequence[float]) -> List[float]:
    if isinstance(value, (list, tuple)) and len(value) == count:
        try:
            return [float(item) for item in value]
        except (TypeError, ValueError):
            pass
    return [float(item) for item in default]


def _matrix(value: Any) -> List[float]:
    return _as_list(value, 16, IDENTITY_MATRIX)


def _identity_value(value: Any, fallback: Sequence[float]) -> List[float]:
    if isinstance(value, (list, tuple)) and value:
        return [float(item) for item in value]
    return [float(item) for item in fallback]


def _string(value: Any, fallback: str = "") -> str:
    return value.strip() if isinstance(value, str) else fallback


def _first(mapping: Mapping[str, Any], *keys: str, default: Any = None) -> Any:
    for key in keys:
        if key in mapping and mapping[key] is not None:
            return mapping[key]
    return default


def _safe_name(
    value: Any,
    fallback: str,
    result: ConversionResult,
    source: str,
) -> str:
    name = _string(value, fallback)
    if not name:
        _diagnostic(
            result,
            "error",
            "MAYA_MISSING_NAME",
            "A Maya element has no usable name.",
            source,
        )
        return fallback
    return name


def _constant_type(kind: int, name: str) -> Dict[str, Any]:
    return {
        "kind": kind,
        "name": name,
        "lanes": 0,
        "extent": 0,
        "element": None,
    }


def _string_parameter(value: str) -> Dict[str, Any]:
    return {
        "type": _constant_type(4, "string"),
        "value": {"kind": "string", "value": value},
    }


def _provenance(description: str = "") -> Dict[str, Any]:
    return {
        "locations": [],
        "source_nodes": [],
        "description": description,
    }


def _node(
    node_id: str,
    definition: str,
    name: str,
    parameters: Optional[Mapping[str, Dict[str, Any]]] = None,
) -> Dict[str, Any]:
    return {
        "id": node_id,
        "definition": definition,
        "name": name,
        "parameters": dict(parameters or {}),
        "mappings": [],
        "provenance": _provenance("Generated by plugins/maya."),
        "inline_policy": 0,
    }


def _endpoint(owner: str, port: str) -> Dict[str, Any]:
    return {"kind": 0, "owner": owner, "port": port}


def _connection(
    source_owner: str,
    source_port: str,
    destination_owner: str,
    destination_port: str,
    sequence: int,
) -> Dict[str, Any]:
    return {
        "source": _endpoint(source_owner, source_port),
        "destination": _endpoint(destination_owner, destination_port),
        "conversion": "",
        "shape": [],
        "provenance": _provenance("Generated by plugins/maya."),
        "feedback": False,
        "sequence": sequence,
    }


def _empty_graph(module_id: str) -> Dict[str, Any]:
    return {
        "module_id": module_id,
        "version": {"major": 0, "minor": 1, "patch": 0},
        "language_version": LANGUAGE_VERSION,
        "logical_abi_version": LOGICAL_ABI_VERSION,
        "inputs": [],
        "outputs": [],
        "resources": [],
        "nodes": [],
        "connections": [],
    }


def _stage_document(
    solver: Dict[str, Any], deformer: Dict[str, Any]
) -> Dict[str, Any]:
    return {
        "header": {
            "magic": GRAPH_STAGES_MAGIC,
            "format_version": GRAPH_STAGES_FORMAT_VERSION,
            "language_version": LANGUAGE_VERSION,
            "logical_abi_version": LOGICAL_ABI_VERSION,
            "module_id": solver["module_id"],
            # Empty hashes are accepted by the viewer for hand-authored files.
            "content_hash": "",
        },
        "stages": {"solver": solver, "deformer": deformer},
    }


def _empty_components() -> Dict[str, Any]:
    return {
        "joints": [],
        "locators": [],
        "controllers": [],
        "constraints": [],
        "attachments": [],
    }


def _matrix_from_item(item: Mapping[str, Any]) -> List[float]:
    return _matrix(
        _first(
            item,
            "matrix",
            "xform",
            "world_matrix",
            "worldMatrix",
            default=IDENTITY_MATRIX,
        )
    )


def _reference_name(item: Mapping[str, Any], *keys: str) -> str:
    value = _first(item, *keys, default="")
    return _string(value)


def _normalise_constraint_type(value: Any) -> str:
    return re.sub(r"[^a-z0-9]", "", _string(value).lower())


def _add_placeholder(
    result: ConversionResult,
    source_type: str,
    name: str,
    reason: str,
    suggested_definition: str = "",
) -> None:
    normalized = _normalise_constraint_type(source_type)
    placeholder = {
        "kind": "node",
        "source_name": name,
        "source_type": source_type,
        "definition": "maya.placeholder." + (_slug(source_type).lower() or "unknown"),
        "status": "not_implemented",
        "reason": reason,
    }
    suggestion = suggested_definition or PLACEHOLDER_SUGGESTIONS.get(normalized)
    if suggestion:
        placeholder["suggestion"] = suggestion
    result.placeholders.append(placeholder)
    _diagnostic(
        result,
        "warning",
        "MAYA_PLACEHOLDER",
        f"Preserved unsupported Maya node '{name}' ({source_type}) as a "
        "conversion placeholder.",
        name,
    )


def _allocate_component(
    name: str,
    kind: str,
    ids_by_name: MutableMapping[str, int],
    used_names: MutableMapping[str, str],
    result: ConversionResult,
    next_id: List[int],
) -> int:
    if name in used_names:
        _diagnostic(
            result,
            "error",
            "MAYA_DUPLICATE_COMPONENT_NAME",
            f"'{name}' is used by both {used_names[name]} and {kind}.",
            name,
        )
    else:
        used_names[name] = kind
    value = next_id[0]
    next_id[0] += 1
    ids_by_name[name] = value
    return value


def _resolve_id(
    reference: Any,
    ids_by_name: Mapping[str, int],
    result: ConversionResult,
    source: str,
) -> Optional[int]:
    if isinstance(reference, int) and reference > 0:
        return reference
    name = _string(reference)
    if name and name in ids_by_name:
        return ids_by_name[name]
    _diagnostic(
        result,
        "warning",
        "MAYA_UNRESOLVED_REFERENCE",
        f"Unable to resolve Maya reference '{reference}'.",
        source,
    )
    return None


def _kind_for_name(
    name: str,
    joints: Mapping[str, int],
    locators: Mapping[str, int],
    controllers: Mapping[str, int],
) -> str:
    if name in joints:
        return "joint"
    if name in locators:
        return "locator"
    if name in controllers:
        return "controller"
    return ""


def _make_graph(
    snapshot: Mapping[str, Any],
    result: ConversionResult,
    options: ConversionOptions,
    ids_by_name: Mapping[str, int],
    joint_names: Mapping[str, int],
    locator_names: Mapping[str, int],
    controller_names: Mapping[str, int],
) -> Dict[str, Any]:
    """Build the supported solver subset and leave the rest in placeholders."""

    solver = _empty_graph(options.module_id + ".solver")
    if not options.emit_graph:
        # Generic Maya constraints have no component-file fallback in the
        # current viewer. Keep them visible in the report when the caller
        # explicitly asks for the empty-graph compatibility path.
        constraints = snapshot.get("constraints", [])
        if isinstance(constraints, list):
            for index, item in enumerate(constraints):
                if not isinstance(item, Mapping):
                    continue
                name = _string(item.get("name"), f"constraint_{index + 1}")
                source_type = _string(
                    _first(
                        item,
                        "type",
                        "maya_type",
                        "node_type",
                        default="constraint",
                    )
                )
                normalized = _normalise_constraint_type(source_type)
                _add_placeholder(
                    result,
                    source_type,
                    name,
                    "The empty-graph mode has no generic constraint "
                    "fallback; enable graph emission to use the mapped ORL "
                    "node.",
                    CONSTRAINT_DEFINITIONS.get(normalized, ""),
                )
        elif constraints is not None:
            _diagnostic(
                result,
                "error",
                "MAYA_INVALID_CONSTRAINTS",
                "The snapshot field 'constraints' must be an array.",
            )
        return solver

    nodes: List[Dict[str, Any]] = []
    connections: List[Dict[str, Any]] = []
    node_ids: Dict[Tuple[str, str], str] = {}
    used_node_ids: Dict[str, int] = {}

    def make_node_id(prefix: str, name: str) -> str:
        base = _slug(prefix + "_" + name)
        count = used_node_ids.get(base, 0)
        used_node_ids[base] = count + 1
        return base if count == 0 else f"{base}_{count + 1}"

    def find_node(kind: str, name: str) -> Optional[str]:
        key = (kind, name)
        if key in node_ids:
            return node_ids[key]
        if kind == "joint":
            definition = "orlrig.input.find_joint"
        elif kind == "locator":
            definition = "orlrig.input.find_locator"
        else:
            _diagnostic(
                result,
                "warning",
                "MAYA_GRAPH_UNSUPPORTED_HANDLE",
                f"No ORL scene handle node exists for {kind} '{name}'.",
                name,
            )
            return None
        node_id = make_node_id("find_" + kind, name)
        nodes.append(
            _node(
                node_id,
                definition,
                node_id,
                {"name": _string_parameter(name)},
            )
        )
        node_ids[key] = node_id
        return node_id

    def connect_handle(
        source_kind: str,
        source_name: str,
        destination_node: str,
        destination_port: str,
    ) -> None:
        source_node = find_node(source_kind, source_name)
        if source_node is None:
            return
        connections.append(
            _connection(
                source_node,
                "handle",
                destination_node,
                destination_port,
                len(connections),
            )
        )

    ik_systems = snapshot.get("ik_systems", [])
    if not isinstance(ik_systems, list):
        ik_systems = []
        _diagnostic(
            result,
            "error",
            "MAYA_INVALID_IK_SYSTEMS",
            "The snapshot field 'ik_systems' must be an array.",
        )

    for index, item in enumerate(ik_systems):
        if not isinstance(item, Mapping):
            _diagnostic(
                result,
                "error",
                "MAYA_INVALID_IK_SYSTEM",
                "Each IK system must be an object.",
                f"ik_systems[{index}]",
            )
            continue
        name = _string(item.get("name"), f"ik_{index + 1}")
        refs = {
            key: _string(item.get(key))
            for key in ("root", "mid", "end", "target", "pole")
        }
        missing = [key for key, value in refs.items() if not value]
        if missing:
            _add_placeholder(
                result,
                "ikHandle",
                name,
                "The IK system is missing: " + ", ".join(missing),
                "orlrig.solver.ik_two_bone",
            )
            continue
        expected_kinds = {
            "root": (joint_names, "joint"),
            "mid": (joint_names, "joint"),
            "end": (joint_names, "joint"),
            "target": (locator_names, "locator"),
            "pole": (locator_names, "locator"),
        }
        invalid = [
            key
            for key, (names, _) in expected_kinds.items()
            if refs[key] not in names
        ]
        if invalid:
            _add_placeholder(
                result,
                "ikHandle",
                name,
                "IK references are not mapped to the required joint/locator "
                "components: " + ", ".join(invalid),
                "orlrig.solver.ik_two_bone",
            )
            continue

        node_id = make_node_id("ik_two_bone", name)
        nodes.append(
            _node(
                node_id,
                "orlrig.solver.ik_two_bone",
                node_id,
            )
        )
        for key in ("root", "mid", "end"):
            connect_handle("joint", refs[key], node_id, key)
        for key in ("target", "pole"):
            connect_handle("locator", refs[key], node_id, key)

    constraints = snapshot.get("constraints", [])
    if not isinstance(constraints, list):
        constraints = []
        _diagnostic(
            result,
            "error",
            "MAYA_INVALID_CONSTRAINTS",
            "The snapshot field 'constraints' must be an array.",
        )

    for index, item in enumerate(constraints):
        if not isinstance(item, Mapping):
            _diagnostic(
                result,
                "error",
                "MAYA_INVALID_CONSTRAINT",
                "Each constraint must be an object.",
                f"constraints[{index}]",
            )
            continue
        name = _string(item.get("name"), f"constraint_{index + 1}")
        constraint_type = _normalise_constraint_type(
            _first(item, "type", "maya_type", "node_type", default="")
        )
        definition = CONSTRAINT_DEFINITIONS.get(constraint_type)
        source_name = _reference_name(item, "source", "driver", "target")
        destination_name = _reference_name(
            item, "destination", "driven", "subject"
        )
        if definition is None:
            _add_placeholder(
                result,
                _string(
                    _first(item, "type", "maya_type", "node_type", default="")
                )
                or "unknownConstraint",
                name,
                "No standard ORL constraint mapping is available yet.",
            )
            continue
        source_kind = _string(item.get("source_kind")) or _kind_for_name(
            source_name, joint_names, locator_names, controller_names
        )
        destination_kind = _string(
            _first(item, "destination_kind", "subject_kind", default="")
        ) or _kind_for_name(
            destination_name, joint_names, locator_names, controller_names
        )
        if not source_name or not destination_name:
            _add_placeholder(
                result,
                constraint_type,
                name,
                "The mapped constraint is missing source or destination.",
                definition,
            )
            continue
        if source_kind not in ("joint", "locator") or destination_kind not in (
            "joint",
            "locator",
        ):
            _add_placeholder(
                result,
                constraint_type,
                name,
                "ORL transform constraints currently operate on joint or "
                "locator handles; controller authoring objects need an "
                "explicit target mapping.",
                definition,
            )
            continue
        node_id = make_node_id("constraint", name)
        nodes.append(_node(node_id, definition, node_id))
        connect_handle(source_kind, source_name, node_id, "source")
        connect_handle(destination_kind, destination_name, node_id, "destination")

    solver["nodes"] = nodes
    solver["connections"] = connections
    if nodes:
        _diagnostic(
            result,
            "warning",
            "MAYA_GRAPH_AUTHORITATIVE",
            "The generated solver graph is non-empty.  The viewer will use "
            "this graph instead of its legacy attachment/constraint fallback.",
        )
    return solver


def convert_snapshot(
    snapshot: Mapping[str, Any],
    options: Optional[ConversionOptions] = None,
) -> ConversionResult:
    """Convert one ``ORL_MAYA_SNAPSHOT`` mapping into project JSON."""

    options = options or ConversionOptions()
    empty_project: Dict[str, Any] = {
        "header": {
            "magic": PROJECT_MAGIC,
            "format_version": PROJECT_FORMAT_VERSION,
        },
        "evaluation": {"evaluate_orl": True},
        "graph": _stage_document(
            _empty_graph(options.module_id + ".solver"),
            _empty_graph(options.module_id + ".deformer"),
        ),
        "components": _empty_components(),
    }
    result = ConversionResult(empty_project)

    if not isinstance(snapshot, Mapping):
        _diagnostic(
            result,
            "error",
            "MAYA_INVALID_SNAPSHOT",
            "The snapshot root must be a JSON object.",
        )
        return result

    snapshot_magic = _string(
        _first(snapshot, "format", "magic", "snapshot_format", default="")
    )
    if snapshot_magic and snapshot_magic != SNAPSHOT_MAGIC:
        _diagnostic(
            result,
            "error",
            "MAYA_SNAPSHOT_MAGIC",
            f"Unsupported snapshot format '{snapshot_magic}'.",
        )
    version = snapshot.get("format_version", SNAPSHOT_FORMAT_VERSION)
    if version != SNAPSHOT_FORMAT_VERSION:
        _diagnostic(
            result,
            "error",
            "MAYA_SNAPSHOT_VERSION",
            f"Unsupported Maya snapshot version {version}; expected "
            f"{SNAPSHOT_FORMAT_VERSION}.",
        )

    components = _empty_components()
    result.project["components"] = components
    ids_by_name: Dict[str, int] = {}
    joint_names: Dict[str, int] = {}
    locator_names: Dict[str, int] = {}
    controller_names: Dict[str, int] = {}
    used_names: Dict[str, str] = {}
    next_id = [1]

    def entries(key: str) -> List[Mapping[str, Any]]:
        value = snapshot.get(key, [])
        if not isinstance(value, list):
            _diagnostic(
                result,
                "error",
                "MAYA_INVALID_SECTION",
                f"The snapshot field '{key}' must be an array.",
            )
            return []
        return [item for item in value if isinstance(item, Mapping)]

    joint_items = entries("joints")
    joint_records: List[Tuple[str, int, Mapping[str, Any]]] = []
    for index, item in enumerate(joint_items):
        name = _safe_name(item.get("name"), f"joint_{index + 1}", result, "joints")
        identifier = _allocate_component(
            name, "joint", ids_by_name, used_names, result, next_id
        )
        joint_names[name] = identifier
        joint_records.append((name, identifier, item))

    # Allocate every joint before resolving parents. Maya scene listings are
    # not required to be in hierarchy order.
    for name, identifier, item in joint_records:
        parent = _first(item, "parent", "parent_name", default=None)
        parent_id: Any = -1
        if parent not in (None, "", -1):
            parent_id = _resolve_id(parent, ids_by_name, result, name)
            if parent_id is None:
                parent_id = -1
        components["joints"].append(
            {
                "id": identifier,
                "name": name,
                "value": {
                    "parent": parent_id,
                    "selected": int(item.get("selected", 0) or 0),
                    "translation": _as_list(
                        item.get("translation"), 3, [0.0, 0.0, 0.0]
                    ),
                    "rotation": _as_list(
                        item.get("rotation"), 4, IDENTITY_ROTATION
                    ),
                    "scale": _as_list(item.get("scale"), 3, IDENTITY_SCALE),
                },
            }
        )

    locator_items = entries("locators")
    for index, item in enumerate(locator_items):
        name = _safe_name(
            item.get("name"), f"locator_{index + 1}", result, "locators"
        )
        identifier = _allocate_component(
            name, "locator", ids_by_name, used_names, result, next_id
        )
        locator_names[name] = identifier
        components["locators"].append(
            {"id": identifier, "name": name, "xform": _matrix_from_item(item)}
        )

    controller_items = entries("controllers")
    pending_attachments: List[Tuple[int, str, Mapping[str, Any]]] = []
    for index, item in enumerate(controller_items):
        name = _safe_name(
            item.get("name"), f"controller_{index + 1}", result, "controllers"
        )
        identifier = _allocate_component(
            name, "controller", ids_by_name, used_names, result, next_id
        )
        controller_names[name] = identifier
        shape = item.get("shape", 0)
        try:
            shape = int(shape)
        except (TypeError, ValueError):
            shape = 0
        if shape < 0 or shape > 7:
            _diagnostic(
                result,
                "warning",
                "MAYA_CONTROLLER_SHAPE",
                f"Controller '{name}' has unsupported shape {shape}; using 0.",
                name,
            )
            shape = 0
        components["controllers"].append(
            {
                "id": identifier,
                "name": name,
                "value": {
                    "xform": _matrix_from_item(item),
                    "input_xform": _matrix(
                        item.get("input_matrix", IDENTITY_MATRIX)
                    ),
                },
                "shape": shape,
            }
        )
        target = _first(
            item,
            "target",
            "target_name",
            "orl_target",
            "attachment_target",
            default=None,
        )
        if target not in (None, ""):
            pending_attachments.append((identifier, _string(target), item))

    for controller_id, target_name, item in pending_attachments:
        target_id = _resolve_id(target_name, ids_by_name, result, target_name)
        if target_id is None:
            continue
        target_kind = _string(
            _first(item, "target_kind", "attachment_kind", default="")
        ).lower()
        if not target_kind:
            target_kind = _kind_for_name(
                target_name, joint_names, locator_names, controller_names
            )
        if target_kind not in ("joint", "locator"):
            _diagnostic(
                result,
                "warning",
                "MAYA_ATTACHMENT_KIND",
                f"Controller attachment target '{target_name}' is not a "
                "joint or locator.",
                target_name,
            )
            continue
        components["attachments"].append(
            {
                "controller": controller_id,
                "target": target_id,
                "target_kind": 1 if target_kind == "joint" else 2,
                "xform": _matrix(item.get("attachment_matrix", IDENTITY_MATRIX)),
                "input_drives_target": bool(
                    item.get("input_drives_target", True)
                ),
            }
        )

    # The fallback solver only understands two-bone IK component records.
    ik_systems = snapshot.get("ik_systems", [])
    if isinstance(ik_systems, list):
        for index, item in enumerate(ik_systems):
            if not isinstance(item, Mapping):
                continue
            name = _safe_name(
                item.get("name"), f"ik_{index + 1}", result, "ik_systems"
            )
            references = {
                key: _resolve_id(item.get(key), ids_by_name, result, name)
                for key in ("root", "mid", "end", "target", "pole")
            }
            if any(value is None for value in references.values()):
                _add_placeholder(
                    result,
                    "ikHandle",
                    name,
                    "Could not create the fallback two-bone constraint "
                    "because one or more references are unresolved.",
                    "orlrig.solver.ik_two_bone",
                )
                continue
            identifier = _allocate_component(
                name,
                "constraint",
                ids_by_name,
                used_names,
                result,
                next_id,
            )
            components["constraints"].append(
                {
                    "id": identifier,
                    "name": name,
                    "type": "ik_two_bone",
                    "root": references["root"],
                    "mid": references["mid"],
                    "end": references["end"],
                    "target": references["target"],
                    "pole": references["pole"],
                    "bound": True,
                }
            )
    elif ik_systems is not None:
        _diagnostic(
            result,
            "error",
            "MAYA_INVALID_IK_SYSTEMS",
            "The snapshot field 'ik_systems' must be an array.",
        )

    unsupported_nodes = snapshot.get("unsupported_nodes", [])
    if unsupported_nodes is not None and not isinstance(unsupported_nodes, list):
        _diagnostic(
            result,
            "error",
            "MAYA_INVALID_UNSUPPORTED_NODES",
            "The snapshot field 'unsupported_nodes' must be an array.",
        )
        unsupported_nodes = []
    if options.include_placeholders:
        for index, item in enumerate(unsupported_nodes or []):
            if not isinstance(item, Mapping):
                _diagnostic(
                    result,
                    "warning",
                    "MAYA_INVALID_PLACEHOLDER",
                    "Unsupported-node entries must be objects.",
                    f"unsupported_nodes[{index}]",
                )
                continue
            source_type = _string(
                _first(item, "type", "node_type", "maya_type", default="")
            ) or "unknown"
            source_name = _string(
                _first(item, "name", "source_name", default="")
            ) or f"unsupported_{index + 1}"
            _add_placeholder(
                result,
                source_type,
                source_name,
                "The Maya exporter marked this node as outside the current "
                "standard ORL mapping.",
            )

    solver_graph = _make_graph(
        snapshot,
        result,
        options,
        ids_by_name,
        joint_names,
        locator_names,
        controller_names,
    )
    deformer_graph = _empty_graph(options.module_id + ".deformer")
    result.project["graph"] = _stage_document(solver_graph, deformer_graph)

    scene = snapshot.get("scene", {})
    if not isinstance(scene, Mapping):
        scene = {}
    result.project["maya_conversion"] = {
        "plugin": "orl.plugin.maya",
        "profile": _string(
            _first(snapshot, "profile", "maya_profile", default="advanced_skeleton")
        ),
        "source_scene": _string(
            _first(scene, "name", "path", default=snapshot.get("source_scene", ""))
        ),
        "snapshot_format": SNAPSHOT_MAGIC,
        "snapshot_version": SNAPSHOT_FORMAT_VERSION,
        "placeholders": result.placeholders,
        "notes": [
            "Mesh objects, skin weights, and deformer buffers are not "
            "exported by this draft.",
            "Placeholder entries identify Maya behavior that needs a standard "
            "ORL node or runtime adapter.",
        ],
    }
    if options.strict and result.placeholders:
        _diagnostic(
            result,
            "error",
            "MAYA_STRICT_PLACEHOLDER",
            "Strict conversion mode rejects unsupported Maya operations.",
        )
    return result


def convert_file(
    input_path: Path | str,
    output_path: Path | str,
    options: Optional[ConversionOptions] = None,
    diagnostics_path: Optional[Path | str] = None,
) -> ConversionResult:
    """Read a snapshot and write a project plus an optional report."""

    input_path = Path(input_path)
    output_path = Path(output_path)
    try:
        with input_path.open("r", encoding="utf-8") as stream:
            snapshot = json.load(stream)
    except (OSError, json.JSONDecodeError) as error:
        result = ConversionResult({})
        _diagnostic(
            result,
            "error",
            "MAYA_SNAPSHOT_READ",
            f"Unable to read snapshot '{input_path}': {error}",
        )
        if diagnostics_path is not None:
            _write_json(Path(diagnostics_path), result.report())
        return result

    result = convert_snapshot(snapshot, options)
    if result.ok:
        output_path.parent.mkdir(parents=True, exist_ok=True)
        _write_json(output_path, result.project)
    if diagnostics_path is not None:
        _write_json(Path(diagnostics_path), result.report())
    return result


def _write_json(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="\n") as stream:
        json.dump(value, stream, indent=2)
        stream.write("\n")


def _print_diagnostics(result: ConversionResult) -> None:
    for diagnostic in result.diagnostics:
        source = f" [{diagnostic.source}]" if diagnostic.source else ""
        print(
            f"{diagnostic.severity}: {diagnostic.code}{source}: "
            f"{diagnostic.message}",
            file=sys.stderr if diagnostic.severity == "error" else sys.stdout,
        )


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Convert an ORL Maya snapshot into an ORL viewer project."
    )
    parser.add_argument("snapshot", type=Path, help="Input ORL_MAYA_SNAPSHOT JSON")
    parser.add_argument("project", type=Path, help="Output .orlproj JSON")
    parser.add_argument(
        "--diagnostics",
        type=Path,
        help="Optional JSON conversion report",
    )
    parser.add_argument(
        "--module-id",
        default="maya.advanced_skeleton",
        help="Stable module prefix for generated graph stages",
    )
    parser.add_argument(
        "--no-graph",
        action="store_true",
        help="Leave the solver graph empty and use the legacy IK fallback",
    )
    parser.add_argument(
        "--strict",
        action="store_true",
        help="Return failure for conversion errors",
    )
    args = parser.parse_args(argv)

    options = ConversionOptions(
        module_id=args.module_id,
        emit_graph=not args.no_graph,
        strict=args.strict,
    )
    result = convert_file(
        args.snapshot,
        args.project,
        options,
        args.diagnostics,
    )
    _print_diagnostics(result)
    if not result.ok:
        return 2
    print(f"Wrote ORL project: {args.project}")
    if result.placeholders:
        print(
            f"Preserved {len(result.placeholders)} unsupported Maya "
            "operation(s) as placeholders."
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
