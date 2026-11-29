"""Maya menu entry points for the ORL plugin."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Optional, Sequence

import maya.cmds as cmds


_MENU_NAME = "orlMainMenu"


def _workspace_directory() -> Optional[str]:
    try:
        value = cmds.workspace(query=True, rootDirectory=True)
    except Exception:
        return None
    return str(value) if value else None


def _choose_project_path() -> Optional[Path]:
    options = {
        "fileMode": 0,
        "caption": "Export ORL Project",
        "fileFilter": "ORL Project (*.json)",
        "dialogStyle": 2,
    }
    workspace = _workspace_directory()
    if workspace:
        options["startingDirectory"] = workspace
    selected = cmds.fileDialog2(**options) or []
    if not selected:
        return None

    path = Path(selected[0])
    if path.suffix.lower() != ".json":
        path = Path(str(path) + ".json")
    return path


def _write_json(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="\n") as stream:
        json.dump(value, stream, indent=2)
        stream.write("\n")


def _conversion_message(result: Any) -> str:
    diagnostics = getattr(result, "diagnostics", [])
    messages = [
        f"{item.severity}: {item.code}: {item.message}"
        for item in diagnostics
    ]
    return "\n".join(messages) or "The Maya scene could not be converted."


def _notify(message: str) -> None:
    try:
        cmds.inViewMessage(amg=message, pos="topCenter", fade=True)
    except Exception:
        print(message)


def _show_error(message: str) -> None:
    cmds.warning(message)
    try:
        cmds.confirmDialog(
            title="ORL Export",
            message=message,
            button=["OK"],
            icon="critical",
        )
    except Exception:
        print(message)


def export_current_project(*_args: Sequence[Any]) -> Optional[Path]:
    """Export the current Maya scene directly to an ORL viewer project."""

    output_path = _choose_project_path()
    if output_path is None:
        return None

    try:
        from converter import convert_snapshot
        from maya_export import MayaSceneExporter

        snapshot = MayaSceneExporter().export()
        result = convert_snapshot(snapshot)
        if not result.ok:
            _show_error(_conversion_message(result))
            return None
        _write_json(output_path, result.project)
    except Exception as error:
        _show_error(f"Unable to export ORL project:\n{error}")
        return None

    _notify(f"ORL project exported: {output_path}")
    return output_path


def add_orl_menu() -> str:
    """Create or replace the ORL menu in Maya's main menu bar."""

    if cmds.menu(_MENU_NAME, exists=True):
        cmds.deleteUI(_MENU_NAME, menu=True)
    menu = cmds.menu(
        _MENU_NAME,
        parent="MayaWindow",
        label="ORL",
        tearOff=True,
    )
    cmds.menuItem(
        parent=menu,
        label="Export ORL Project...",
        command=export_current_project,
    )
    return menu


def initialize_orl() -> None:
    """Initialize the Maya UI after Maya has created its main window."""

    try:
        add_orl_menu()
        print("ORL Maya menu initialized.")
    except Exception:
        cmds.warning("Unable to initialize the ORL Maya menu.")

