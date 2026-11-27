import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from converter import (
    ConversionOptions,
    convert_file,
    convert_snapshot,
)


def _snapshot():
    identity = [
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
    return {
        "format": "ORL_MAYA_SNAPSHOT",
        "format_version": 1,
        "profile": "advanced_skeleton",
        "scene": {"name": "arm.ma"},
        "joints": [
            {"name": "arm_root_JNT", "parent": None},
            {"name": "arm_mid_JNT", "parent": "arm_root_JNT"},
            {"name": "arm_end_JNT", "parent": "arm_mid_JNT"},
        ],
        "locators": [
            {"name": "arm_target_LOC", "matrix": identity},
            {"name": "arm_pole_LOC", "matrix": identity},
        ],
        "controllers": [
            {
                "name": "arm_IK_CTL",
                "matrix": identity,
                "target": "arm_target_LOC",
                "target_kind": "locator",
            }
        ],
        "ik_systems": [
            {
                "name": "arm_IK",
                "root": "arm_root_JNT",
                "mid": "arm_mid_JNT",
                "end": "arm_end_JNT",
                "target": "arm_target_LOC",
                "pole": "arm_pole_LOC",
            }
        ],
        "constraints": [
            {
                "name": "arm_space",
                "type": "pointConstraint",
                "source": "arm_target_LOC",
                "destination": "arm_end_JNT",
            }
        ],
        "unsupported_nodes": [
            {"name": "arm_blend", "type": "blendColors"}
        ],
    }


class MayaConverterTests(unittest.TestCase):
    def test_generates_project_components_graph_and_placeholders(self):
        result = convert_snapshot(_snapshot())

        self.assertTrue(result.ok)
        self.assertEqual(result.project["header"]["magic"], "ORL_PROJECT")
        self.assertEqual(result.project["header"]["format_version"], 2)

        joints = result.project["components"]["joints"]
        self.assertEqual([item["value"]["parent"] for item in joints], [-1, 1, 2])
        self.assertEqual(len(result.project["components"]["attachments"]), 1)
        self.assertEqual(
            result.project["components"]["constraints"][0]["type"],
            "ik_two_bone",
        )

        solver = result.project["graph"]["stages"]["solver"]
        definitions = {node["definition"] for node in solver["nodes"]}
        self.assertIn("orlrig.solver.ik_two_bone", definitions)
        self.assertIn("orlrig.constraint.copy_translation", definitions)
        self.assertGreaterEqual(len(solver["connections"]), 7)

        self.assertEqual(len(result.placeholders), 1)
        self.assertEqual(result.placeholders[0]["source_type"], "blendColors")
        self.assertEqual(
            result.project["maya_conversion"]["placeholders"],
            result.placeholders,
        )

    def test_no_graph_keeps_fallback_constraint_path(self):
        result = convert_snapshot(
            _snapshot(),
            ConversionOptions(emit_graph=False),
        )

        self.assertTrue(result.ok)
        solver = result.project["graph"]["stages"]["solver"]
        self.assertEqual(solver["nodes"], [])
        self.assertEqual(
            len(result.project["components"]["constraints"]),
            1,
        )
        self.assertEqual(
            {item["source_type"] for item in result.placeholders},
            {"pointConstraint", "blendColors"},
        )

    def test_file_conversion_writes_project_and_report(self):
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            snapshot_path = directory / "scene.json"
            project_path = directory / "scene.orlproj"
            report_path = directory / "scene.report.json"
            snapshot_path.write_text(
                json.dumps(_snapshot()),
                encoding="utf-8",
            )

            result = convert_file(
                snapshot_path,
                project_path,
                diagnostics_path=report_path,
            )

            self.assertTrue(result.ok)
            self.assertTrue(project_path.is_file())
            self.assertTrue(report_path.is_file())
            project = json.loads(project_path.read_text(encoding="utf-8"))
            report = json.loads(report_path.read_text(encoding="utf-8"))
            self.assertEqual(project["header"]["magic"], "ORL_PROJECT")
            self.assertTrue(report["ok"])


if __name__ == "__main__":
    unittest.main()
