"""Maya-side exporter for the ORL Maya snapshot format.

Run this file from Maya's Python environment (or import
``export_current_scene`` from a shelf/tool script).  It intentionally exports
a portable JSON snapshot instead of importing ORL code into Maya.  The
host-independent :mod:`converter` then turns that snapshot into a viewer
project and can be tested without Maya.

Advanced Skeleton installations vary in naming and graph structure.  The
exporter therefore uses a small profile file and optional ``orl*`` attributes
for explicit mappings, while keeping conservative shape/type heuristics as a
fallback.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple


try:  # Maya is only available inside Maya's Python interpreter.
    import maya.cmds as _maya_cmds
    import maya.api.OpenMaya as _maya_om
except ImportError:  # pragma: no cover - exercised outside Maya by design.
    _maya_cmds = None
    _maya_om = None


SNAPSHOT_MAGIC = "ORL_MAYA_SNAPSHOT"
SNAPSHOT_FORMAT_VERSION = 1


@dataclass
class MayaExportOptions:
    """Host-side extraction options."""

    profile_path: Path = field(
        default_factory=lambda: Path(__file__).resolve().parents[1]
        / "resource"
        / "advanced_skeleton_profile.json"
    )
    include_constraints: bool = True
    include_ik_handles: bool = True
    include_placeholder_nodes: bool = True


def _read_profile(path: Path) -> Dict[str, Any]:
    try:
        with path.open("r", encoding="utf-8") as stream:
            value = json.load(stream)
    except (OSError, json.JSONDecodeError):
        return {}
    return value if isinstance(value, dict) else {}


def _short_name(value: str) -> str:
    return value.rsplit("|", 1)[-1].lstrip("|")


def _safe_name(value: str) -> str:
    return value or "maya_node"


def _column_major_matrix(row_major: Sequence[float]) -> List[float]:
    if len(row_major) != 16:
        return [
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
    # Maya returns a row-major mathematical matrix.  ORL project matrices
    # use GLM's column-major serialized order.
    return [
        float(row_major[row * 4 + column])
        for column in range(4)
        for row in range(4)
    ]


def _as_float_list(value: Any, count: int, default: Sequence[float]) -> List[float]:
    if isinstance(value, (list, tuple)) and len(value) == count:
        try:
            return [float(item) for item in value]
        except (TypeError, ValueError):
            pass
    return [float(item) for item in default]


class MayaSceneExporter:
    """Extract a Maya scene using a small, injectable cmds/OpenMaya surface."""

    def __init__(
        self,
        cmds_module: Any = None,
        om_module: Any = None,
        options: Optional[MayaExportOptions] = None,
    ) -> None:
        self.cmds = cmds_module if cmds_module is not None else _maya_cmds
        self.om = om_module if om_module is not None else _maya_om
        self.options = options or MayaExportOptions()
        self.profile = _read_profile(self.options.profile_path)
        self._names: Dict[str, str] = {}
        self._used_names: Dict[str, str] = {}

    def _require_maya(self) -> None:
        if self.cmds is None:
            raise RuntimeError(
                "Maya Python modules are unavailable. Run maya_export.py "
                "inside Maya or inject a cmds module for testing."
            )

    def _node_name(self, node: str) -> str:
        if node in self._names:
            return self._names[node]
        base = _safe_name(_short_name(node))
        name = base
        suffix = 2
        while name in self._used_names and self._used_names[name] != node:
            name = f"{base}_{suffix}"
            suffix += 1
        self._names[node] = name
        self._used_names[name] = node
        return name

    def _role(self, node: str) -> str:
        attribute = str(
            self.profile.get("metadata_attributes", {}).get("role", "orlRole")
        )
        try:
            if self.cmds.attributeQuery(attribute, node=node, exists=True):
                return str(self.cmds.getAttr(f"{node}.{attribute}") or "").lower()
        except Exception:
            pass
        return ""

    def _custom_attribute(self, node: str, key: str, default: Any = None) -> Any:
        attribute = str(
            self.profile.get("metadata_attributes", {}).get(key, key)
        )
        try:
            if self.cmds.attributeQuery(attribute, node=node, exists=True):
                return self.cmds.getAttr(f"{node}.{attribute}")
        except Exception:
            pass
        return default

    def _shapes(self, node: str) -> List[str]:
        try:
            return list(
                self.cmds.listRelatives(
                    node,
                    shapes=True,
                    noIntermediate=True,
                    fullPath=True,
                )
                or []
            )
        except Exception:
            return []

    def _shape_types(self, node: str) -> List[str]:
        types: List[str] = []
        for shape in self._shapes(node):
            try:
                types.append(str(self.cmds.nodeType(shape)))
            except Exception:
                continue
        return types

    def _matrix(self, node: str, world_space: bool = True) -> List[float]:
        try:
            value = self.cmds.xform(
                node,
                query=True,
                worldSpace=world_space,
                matrix=True,
            )
            return _column_major_matrix(value)
        except Exception:
            return _column_major_matrix([])

    def _attribute_vector(
        self,
        node: str,
        attribute: str,
        count: int,
        default: Sequence[float],
    ) -> List[float]:
        try:
            value = self.cmds.getAttr(f"{node}.{attribute}")
            if isinstance(value, (list, tuple)) and len(value) == 1:
                value = value[0]
            return _as_float_list(value, count, default)
        except Exception:
            return [float(item) for item in default]

    def _joint_rotation(self, node: str) -> List[float]:
        euler = self._attribute_vector(node, "rotate", 3, [0.0, 0.0, 0.0])
        try:
            order = int(self.cmds.getAttr(f"{node}.rotateOrder"))
        except Exception:
            order = 0
        if self.om is not None:
            try:
                radians = [math.radians(value) for value in euler]
                rotation = self.om.MEulerRotation(
                    radians[0], radians[1], radians[2], order
                ).asQuaternion()
                return [
                    float(rotation.x),
                    float(rotation.y),
                    float(rotation.z),
                    float(rotation.w),
                ]
            except Exception:
                pass
        # A quaternion is required by the project format.  Keeping identity
        # is safer than pretending XYZ Euler degrees are quaternion lanes.
        return [0.0, 0.0, 0.0, 1.0]

    def _joint_record(self, node: str, joint_nodes: set[str]) -> Dict[str, Any]:
        parent = None
        try:
            parents = self.cmds.listRelatives(node, parent=True, fullPath=True) or []
            if parents and parents[0] in joint_nodes:
                parent = self._node_name(parents[0])
        except Exception:
            pass
        return {
            "name": self._node_name(node),
            "source_path": node,
            "parent": parent,
            "translation": self._attribute_vector(
                node, "translate", 3, [0.0, 0.0, 0.0]
            ),
            "rotation": self._joint_rotation(node),
            "scale": self._attribute_vector(node, "scale", 3, [1.0, 1.0, 1.0]),
        }

    def _is_controller(self, node: str) -> bool:
        role = self._role(node)
        if role in ("controller", "control", "ctrl"):
            return True
        return "nurbsCurve" in self._shape_types(node)

    def _is_locator(self, node: str) -> bool:
        role = self._role(node)
        if role in ("locator", "loc"):
            return True
        return "locator" in self._shape_types(node)

    def _transform_nodes(self) -> List[str]:
        try:
            return list(self.cmds.ls(type="transform", long=True) or [])
        except Exception:
            return []

    def _export_locators(self, transform_nodes: Iterable[str]) -> List[Dict[str, Any]]:
        records: List[Dict[str, Any]] = []
        for node in transform_nodes:
            if self._is_locator(node):
                records.append(
                    {
                        "name": self._node_name(node),
                        "source_path": node,
                        "matrix": self._matrix(node),
                    }
                )
        return records

    def _export_controllers(
        self, transform_nodes: Iterable[str]
    ) -> List[Dict[str, Any]]:
        records: List[Dict[str, Any]] = []
        target_attribute = str(
            self.profile.get("metadata_attributes", {}).get(
                "target", "orlTarget"
            )
        )
        for node in transform_nodes:
            if not self._is_controller(node):
                continue
            record: Dict[str, Any] = {
                "name": self._node_name(node),
                "source_path": node,
                "matrix": self._matrix(node),
                "shape": self._custom_attribute(node, "shape", 0),
            }
            target = self._custom_attribute(node, "target", None)
            if target:
                record["target"] = _short_name(str(target))
                record["input_drives_target"] = True
            # Keep the attribute name in the snapshot for debugging profile
            # mismatches even if Maya returned no value.
            record["target_attribute"] = target_attribute
            records.append(record)
        return records

    def _nearest_joint(self, node: str, joint_nodes: set[str]) -> Optional[str]:
        current = node
        for _ in range(64):
            try:
                if current in joint_nodes:
                    return current
                parents = self.cmds.listRelatives(
                    current, parent=True, fullPath=True
                ) or []
            except Exception:
                return None
            if not parents:
                return None
            current = parents[0]
        return None

    def _query_constraint_targets(self, node: str, kind: str) -> List[str]:
        try:
            query_function = getattr(self.cmds, kind)
            return list(
                query_function(node, query=True, targetList=True) or []
            )
        except Exception:
            return []

    def _constraint_driven(self, node: str, kind: str) -> Optional[str]:
        attributes = {
            "parentConstraint": "constraintTranslateX",
            "pointConstraint": "constraintTranslateX",
            "orientConstraint": "constraintRotateX",
            "scaleConstraint": "constraintScaleX",
            "aimConstraint": "constraintRotateX",
        }
        attribute = attributes.get(kind, "constraintTranslateX")
        try:
            driven = self.cmds.listConnections(
                f"{node}.{attribute}",
                source=False,
                destination=True,
                type="transform",
            )
            return driven[0] if driven else None
        except Exception:
            return None

    def _export_constraints(self) -> List[Dict[str, Any]]:
        if not self.options.include_constraints:
            return []
        result: List[Dict[str, Any]] = []
        types = self.profile.get("constraint_types", [])
        if not isinstance(types, list):
            types = []
        for kind in types:
            try:
                nodes = self.cmds.ls(type=kind, long=True) or []
            except Exception:
                nodes = []
            for node in nodes:
                targets = self._query_constraint_targets(node, kind)
                driven = self._constraint_driven(node, kind)
                if not targets or driven is None:
                    result.append(
                        {
                            "name": self._node_name(node),
                            "type": kind,
                            "source": "",
                            "destination": self._node_name(node),
                        }
                    )
                    continue
                result.append(
                    {
                        "name": self._node_name(node),
                        "type": kind,
                        "source": self._node_name(targets[0]),
                        "destination": self._node_name(driven),
                        "source_kind": (
                            "locator"
                            if self._is_locator(targets[0])
                            else "joint"
                        ),
                        "destination_kind": (
                            "locator" if self._is_locator(driven) else "joint"
                        ),
                    }
                )
        return result

    def _pole_targets(self, handle: str) -> List[str]:
        try:
            return list(
                self.cmds.poleVectorConstraint(
                    handle, query=True, targetList=True
                )
                or []
            )
        except Exception:
            return []

    def _export_ik_systems(
        self,
        joint_nodes: set[str],
        locators: List[Dict[str, Any]],
    ) -> List[Dict[str, Any]]:
        if not self.options.include_ik_handles:
            return []
        systems: List[Dict[str, Any]] = []
        known_locators = {item["name"] for item in locators}
        try:
            handles = self.cmds.ls(type="ikHandle", long=True) or []
        except Exception:
            handles = []
        for handle in handles:
            name = self._node_name(handle)
            try:
                start = self.cmds.ikHandle(
                    handle, query=True, startJoint=True
                )
                effector = self.cmds.ikHandle(
                    handle, query=True, endEffector=True
                )
            except Exception:
                start = None
                effector = None
            end = (
                self._nearest_joint(effector, joint_nodes)
                if effector is not None
                else None
            )
            chain: List[str] = []
            current = end
            for _ in range(64):
                if current is None:
                    break
                chain.append(current)
                if current == start:
                    break
                try:
                    parents = self.cmds.listRelatives(
                        current, parent=True, fullPath=True
                    ) or []
                except Exception:
                    break
                current = parents[0] if parents else None
            target_name = f"{name}_target_LOC"
            if target_name not in known_locators:
                locators.append(
                    {
                        "name": target_name,
                        "source_path": handle,
                        "matrix": self._matrix(handle),
                        "generated_from": "ikHandle",
                    }
                )
                known_locators.add(target_name)
            poles = self._pole_targets(handle)
            pole_name = ""
            if poles:
                pole_name = f"{name}_pole_LOC"
                if pole_name not in known_locators:
                    locators.append(
                        {
                            "name": pole_name,
                            "source_path": poles[0],
                            "matrix": self._matrix(poles[0]),
                            "generated_from": "poleVectorConstraint",
                        }
                    )
                    known_locators.add(pole_name)
            systems.append(
                {
                    "name": name,
                    "source_handle": handle,
                    "root": self._node_name(chain[2]) if len(chain) >= 3 else "",
                    "mid": self._node_name(chain[1]) if len(chain) >= 3 else "",
                    "end": self._node_name(chain[0]) if len(chain) >= 1 else "",
                    "target": target_name,
                    "pole": pole_name,
                    "chain_length": len(chain),
                }
            )
        return systems

    def _export_placeholders(self) -> List[Dict[str, str]]:
        if not self.options.include_placeholder_nodes:
            return []
        result: List[Dict[str, str]] = []
        types = self.profile.get("placeholder_node_types", [])
        if not isinstance(types, list):
            types = []
        for kind in types:
            try:
                nodes = self.cmds.ls(type=kind, long=True) or []
            except Exception:
                nodes = []
            for node in nodes:
                result.append(
                    {
                        "name": self._node_name(node),
                        "type": str(kind),
                        "source_path": node,
                    }
                )
        return result

    def export(self) -> Dict[str, Any]:
        """Return the portable snapshot for the current Maya scene."""

        self._require_maya()
        try:
            joint_nodes = set(
                self.cmds.ls(type="joint", long=True) or []
            )
        except Exception:
            joint_nodes = set()
        transform_nodes = self._transform_nodes()
        joints = [
            self._joint_record(node, joint_nodes)
            for node in sorted(joint_nodes, key=self._node_name)
        ]
        locators = self._export_locators(transform_nodes)
        controllers = self._export_controllers(transform_nodes)
        ik_systems = self._export_ik_systems(joint_nodes, locators)

        try:
            scene_path = str(self.cmds.file(query=True, sceneName=True) or "")
        except Exception:
            scene_path = ""
        scene_name = _short_name(scene_path) if scene_path else "untitled"
        snapshot: Dict[str, Any] = {
            "format": SNAPSHOT_MAGIC,
            "format_version": SNAPSHOT_FORMAT_VERSION,
            "profile": "advanced_skeleton",
            "scene": {"name": scene_name, "path": scene_path},
            "joints": joints,
            "locators": sorted(locators, key=lambda item: item["name"]),
            "controllers": sorted(
                controllers, key=lambda item: item["name"]
            ),
            "ik_systems": ik_systems,
            "constraints": self._export_constraints(),
            "unsupported_nodes": self._export_placeholders(),
        }
        return snapshot


def export_current_scene(
    output_path: Path | str,
    options: Optional[MayaExportOptions] = None,
) -> Dict[str, Any]:
    """Export the current Maya scene to a snapshot JSON file."""

    snapshot = MayaSceneExporter(options=options).export()
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w", encoding="utf-8", newline="\n") as stream:
        json.dump(snapshot, stream, indent=2)
        stream.write("\n")
    return snapshot


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Export a Maya scene for the ORL Maya converter."
    )
    parser.add_argument("snapshot", type=Path, help="Output snapshot JSON")
    parser.add_argument(
        "--project",
        type=Path,
        help="Also convert the snapshot to an ORL viewer project",
    )
    parser.add_argument(
        "--diagnostics",
        type=Path,
        help="Optional converter report when --project is used",
    )
    args = parser.parse_args(argv)

    try:
        snapshot = export_current_scene(args.snapshot)
    except RuntimeError as error:
        print(str(error), file=sys.stderr)
        return 2
    print(f"Wrote Maya snapshot: {args.snapshot}")

    if args.project is not None:
        try:
            from .converter import convert_snapshot
        except ImportError:  # Supports running this file directly in Maya.
            from converter import convert_snapshot

        result = convert_snapshot(snapshot)
        if args.diagnostics is not None:
            args.diagnostics.parent.mkdir(parents=True, exist_ok=True)
            with args.diagnostics.open(
                "w", encoding="utf-8", newline="\n"
            ) as stream:
                json.dump(result.report(), stream, indent=2)
                stream.write("\n")
        if not result.ok:
            for item in result.diagnostics:
                print(
                    f"{item.severity}: {item.code}: {item.message}",
                    file=sys.stderr,
                )
            return 2
        args.project.parent.mkdir(parents=True, exist_ok=True)
        with args.project.open("w", encoding="utf-8", newline="\n") as stream:
            json.dump(result.project, stream, indent=2)
            stream.write("\n")
        print(f"Wrote ORL project: {args.project}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
